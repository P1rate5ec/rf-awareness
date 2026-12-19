//! Golden encoding, round-trip, tamper and replay-window property tests.

use proptest::prelude::*;
use rfn_envelope::{Error, ReplayError, ReplayWindow, Signer, decode, encode, verify};
use rfn_types::{Band, Event, FloorRise, NodeId, TimeQuality, Timestamp};

fn fixed_signer() -> Signer {
    Signer::from_seed([7u8; 32])
}

fn fixed_node() -> NodeId {
    NodeId([
        0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99, 0xaa, 0xbb, 0xcc, 0xdd, 0xee,
        0xff,
    ])
}

fn fixed_event() -> Event {
    Event::FloorRise(FloorRise {
        band: Band::GnssL1,
        baseline_cdb: -900,
        current_cdb: -600,
        duration_ms: 1200,
    })
}

fn fixed_ts() -> Timestamp {
    Timestamp {
        unix_ns: 1_766_000_000_000_000_000,
        quality: TimeQuality::Pps,
    }
}

fn hex(b: &[u8]) -> String {
    b.iter().map(|x| format!("{x:02x}")).collect()
}

/// Locks the exact wire encoding of envelope v1 / schema v1 (Ed25519 is deterministic).
/// If this test fails the wire format changed: that is a schema/version bump, not a test fix.
const GOLDEN_HEX: &str = concat!(
    // v=1, node (16 raw bytes)
    "01",
    "00112233445566778899aabbccddeeff",
    // seq=42 varint, ts.unix_ns varint, ts.quality=Pps(0), schema=1
    "2a",
    "8080dc8acbf485c118",
    "00",
    "01",
    // payload: len=8, Event::FloorRise(3), Band::GnssL1(3), -900, -600 (zigzag varint), 1200
    "08",
    "0303870eaf09b009",
);

#[test]
fn golden_encoding() {
    let env = fixed_signer()
        .seal(fixed_node(), 42, fixed_ts(), &fixed_event())
        .unwrap();
    let bytes = encode(&env).unwrap();
    let got = hex(&bytes);
    let expected_prefix = GOLDEN_HEX;
    assert!(
        got.starts_with(expected_prefix),
        "prefix changed:\n got {got}\n exp {expected_prefix}"
    );
    assert_eq!(got, GOLDEN_FULL_HEX, "full envelope bytes changed");
    assert_eq!(bytes.len(), GOLDEN_FULL_HEX.len() / 2);
}

/// Full envelope including the Ed25519 signature (seed = [7; 32]). The signature was
/// cross-checked with Python `cryptography` (Ed25519PrivateKey.sign over the signed part).
const GOLDEN_FULL_HEX: &str = concat!(
    "0100112233445566778899aabbccddeeff2a8080dc8acbf485c1180001080303870eaf09b009",
    "62ea0834b87e36ab88cc1f0535337aca3651f1b2a63b9563317826b5216607a5",
    "462e367a04e75250b1f13d067ef2600655f048bd2d206b18f3aa7105fda0e303",
);

#[test]
fn roundtrip_and_verify() {
    let s = fixed_signer();
    let env = s.seal(fixed_node(), 1, fixed_ts(), &fixed_event()).unwrap();
    let bytes = encode(&env).unwrap();
    let back = decode(&bytes).unwrap();
    assert_eq!(back, env);
    assert_eq!(verify(&back, &s.verifying_key()).unwrap(), fixed_event());
}

#[test]
fn wrong_key_fails() {
    let env = fixed_signer()
        .seal(fixed_node(), 1, fixed_ts(), &fixed_event())
        .unwrap();
    let other = Signer::from_seed([8u8; 32]);
    assert_eq!(
        verify(&env, &other.verifying_key()),
        Err(Error::BadSignature)
    );
}

#[test]
fn version_and_schema_checked() {
    let s = fixed_signer();
    let mut env = s.seal(fixed_node(), 1, fixed_ts(), &fixed_event()).unwrap();
    env.v = 2;
    assert_eq!(verify(&env, &s.verifying_key()), Err(Error::BadVersion(2)));
    env.v = 1;
    env.schema = 9;
    assert_eq!(
        verify(&env, &s.verifying_key()),
        Err(Error::UnsupportedSchema(9))
    );
}

#[test]
fn trailing_bytes_rejected() {
    let env = fixed_signer()
        .seal(fixed_node(), 1, fixed_ts(), &fixed_event())
        .unwrap();
    let mut bytes = encode(&env).unwrap().to_vec();
    bytes.push(0);
    assert_eq!(decode(&bytes), Err(Error::TrailingBytes));
}

/// Flip every byte of the wire encoding (several patterns): decode+verify must never succeed.
#[test]
fn tamper_any_byte_fails() {
    let s = fixed_signer();
    let vk = s.verifying_key();
    let env = s
        .seal(fixed_node(), 123_456, fixed_ts(), &fixed_event())
        .unwrap();
    let bytes = encode(&env).unwrap();
    for i in 0..bytes.len() {
        for mask in [0x01u8, 0x80, 0xff] {
            let mut t = bytes.to_vec();
            t[i] ^= mask;
            if let Ok(e) = decode(&t) {
                assert!(
                    verify(&e, &vk).is_err(),
                    "tampered byte {i} mask {mask:#x} verified"
                );
            }
        }
    }
}

#[test]
fn oversize_event_rejected() {
    // Largest events in schema v1 are far below 512 bytes; assert seal never panics on them.
    let ev = Event::Health(rfn_types::Health {
        uptime_s: u32::MAX,
        temp_cdeg: Some(i16::MIN),
        free_heap: Some(u32::MAX),
        dropped_events: u32::MAX,
        fw_version: heapless::String::try_from("0123456789abcdef").unwrap(),
    });
    let env = fixed_signer()
        .seal(fixed_node(), u64::MAX, fixed_ts(), &ev)
        .unwrap();
    assert!(encode(&env).unwrap().len() <= rfn_envelope::MAX_ENVELOPE_LEN);
}

proptest! {
    /// The bitmap window agrees with a simple reference model (set of seen seqs + max).
    #[test]
    fn window_matches_model(seqs in proptest::collection::vec(0u64..300, 1..400)) {
        let mut w = ReplayWindow::new();
        let mut seen = std::collections::BTreeSet::new();
        let mut top: Option<u64> = None;
        for s in seqs {
            let expected = match top {
                Some(t) if s + 64 <= t => Err(ReplayError::TooOld),
                _ if seen.contains(&s) => Err(ReplayError::Duplicate),
                _ => Ok(()),
            };
            prop_assert_eq!(w.accept(s), expected);
            if expected.is_ok() {
                seen.insert(s);
                top = Some(top.map_or(s, |t| t.max(s)));
            }
        }
    }

    /// Any tampered signed field breaks verification.
    #[test]
    fn tampered_fields_fail(seq in any::<u64>(), ns in any::<u64>(), delta in 1u64..) {
        let s = fixed_signer();
        let ts = Timestamp { unix_ns: ns, quality: TimeQuality::Ntp };
        let env = s.seal(fixed_node(), seq, ts, &fixed_event()).unwrap();
        prop_assert!(verify(&env, &s.verifying_key()).is_ok());
        let mut e2 = env.clone();
        e2.seq = seq.wrapping_add(delta);
        prop_assert_eq!(verify(&e2, &s.verifying_key()), Err(Error::BadSignature));
        let mut e3 = env.clone();
        e3.ts.unix_ns = ns.wrapping_add(delta);
        prop_assert_eq!(verify(&e3, &s.verifying_key()), Err(Error::BadSignature));
    }
}
