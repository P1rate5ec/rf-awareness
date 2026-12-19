//! Hand-built known vectors with expected decoded values. Bytes were computed
//! independently (Python `struct.pack`) from the opendroneid-core-c field layouts.

use rfn_types::{RidTransport, UasIdType};
use rid_codec::transport::{self, NAN_SERVICE_ID};
use rid_codec::*;
use sha2::{Digest, Sha256};

const LOC: [u8; 25] = [
    0x12, 0x26, 0x5A, 0x32, 0xFB, 0x94, 0x21, 0x60, 0x1C, 0x84, 0x9B, 0x15, 0xB7, 0xC1, 0x08, 0xD4,
    0x08, 0x34, 0x08, 0x4A, 0x43, 0x39, 0x30, 0x02, 0x00,
];
const BID: [u8; 25] = [
    0x02, 0x12, 0x41, 0x42, 0x43, 0x44, 0x31, 0x32, 0x33, 0x34, 0x45, 0x46, 0x47, 0x48, 0x35, 0x36,
    0x37, 0x38, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
];
const SYS: [u8; 25] = [
    0x42, 0x05, 0x00, 0x2F, 0x5F, 0x1C, 0x60, 0xEC, 0x15, 0xB7, 0x01, 0x00, 0x05, 0x60, 0x09, 0x6C,
    0x07, 0x12, 0xE4, 0x07, 0x80, 0xB2, 0xE6, 0x0E, 0x00,
];
const OP: [u8; 25] = [
    0x52, 0x00, 0x46, 0x49, 0x4E, 0x38, 0x37, 0x61, 0x73, 0x74, 0x72, 0x64, 0x67, 0x65, 0x31, 0x32,
    0x6B, 0x38, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
];
const SID: [u8; 25] = [
    0x32, 0x00, 0x53, 0x75, 0x72, 0x76, 0x65, 0x79, 0x20, 0x66, 0x6C, 0x69, 0x67, 0x68, 0x74, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
];
const AUTH: [u8; 25] = [
    0x22, 0x10, 0x02, 0x33, 0x78, 0x56, 0x34, 0x12, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08,
    0x09, 0x0A, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F, 0x10, 0x11,
];

fn pack_bytes(msgs: &[[u8; 25]]) -> Vec<u8> {
    let mut v = vec![0xF2, 25, msgs.len() as u8];
    for m in msgs {
        v.extend_from_slice(m);
    }
    v
}

#[test]
fn location_vector() {
    let Message::Location(l) = Message::parse(&LOC).unwrap() else {
        panic!("not location")
    };
    assert_eq!(l.status, Status::Airborne);
    assert_eq!(l.height_ref, HeightRef::OverGround);
    assert_eq!(l.direction_deg(), Some(270));
    assert_eq!(l.speed_cms(), Some(1250));
    assert_eq!(l.vspeed_cms(), Some(-250));
    assert_eq!(l.position(), Some((476_062_100, -1_223_320_700)));
    assert_eq!(l.alt_baro.decimetres(), Some(1205));
    assert_eq!(l.alt_geo.decimetres(), Some(1300));
    assert_eq!(l.height.decimetres(), Some(500));
    assert_eq!(
        (
            l.horiz_accuracy,
            l.vert_accuracy,
            l.baro_accuracy,
            l.speed_accuracy
        ),
        (10, 4, 4, 3)
    );
    assert_eq!(l.timestamp(), Some(12345));
    assert_eq!(l.timestamp_accuracy, 2);
    assert_eq!(Message::Location(l).encode().unwrap(), LOC);
}

#[test]
fn basic_id_vector() {
    let Message::BasicId(b) = Message::parse(&BID).unwrap() else {
        panic!()
    };
    assert_eq!(b.id_type, IdType::SerialNumber);
    assert_eq!(b.ua_type, UaType::HelicopterOrMultirotor);
    assert_eq!(b.id_bytes(), b"ABCD1234EFGH5678");
    assert_eq!(Message::BasicId(b).encode().unwrap(), BID);
}

#[test]
fn system_vector() {
    let Message::System(s) = Message::parse(&SYS).unwrap() else {
        panic!()
    };
    assert_eq!(s.operator_location_type, 1);
    assert_eq!(s.classification_type, 1);
    let op = s.operator.expose();
    assert_eq!(
        (op.lat_e7, op.lon_e7, op.alt_geo.decimetres()),
        (476_000_000, -1_223_300_000, Some(100))
    );
    assert_eq!(s.area_count, 1);
    assert_eq!(s.area_radius_m(), 50);
    assert_eq!(s.area_ceiling.decimetres(), Some(2000));
    assert_eq!(s.area_floor.decimetres(), Some(-500));
    assert_eq!((s.category_eu, s.class_eu), (1, 2));
    assert_eq!(s.timestamp, 250_000_000);
    assert_eq!(Message::System(s).encode().unwrap(), SYS);
}

#[test]
fn operator_self_auth_vectors() {
    let Message::OperatorId(o) = Message::parse(&OP).unwrap() else {
        panic!()
    };
    assert_eq!(o.id_type, 0);
    assert_eq!(&o.id.expose()[..16], b"FIN87astrdge12k8");
    assert_eq!(Message::OperatorId(o).encode().unwrap(), OP);

    let Message::SelfId(s) = Message::parse(&SID).unwrap() else {
        panic!()
    };
    assert_eq!((s.desc_type, s.desc_bytes()), (0, &b"Survey flight"[..]));
    assert_eq!(Message::SelfId(s).encode().unwrap(), SID);

    let Message::Auth(a) = Message::parse(&AUTH).unwrap() else {
        panic!()
    };
    assert_eq!(a.auth_type, 1);
    assert_eq!(a.page, 0);
    assert_eq!(
        a.page0,
        Some(AuthPage0 {
            last_page_index: 2,
            length: 51,
            timestamp: 0x1234_5678
        })
    );
}

#[test]
fn nan_service_id_is_sha256_prefix() {
    let d = Sha256::digest(b"org.opendroneid.remoteid");
    assert_eq!(&d[..6], &NAN_SERVICE_ID);
}

#[test]
fn ble_legacy_vector() {
    let mut adv = vec![0x1E, 0x16, 0xFA, 0xFF, 0x0D, 0x2A];
    adv.extend_from_slice(&LOC);
    assert_eq!(adv.len(), 31);
    let p = transport::unwrap_ble_legacy(&adv).unwrap();
    assert_eq!((p.transport, p.counter), (RidTransport::BleLegacy, 0x2A));
    assert!(matches!(p.decode().unwrap()[0], Message::Location(_)));
}

#[test]
fn ble_long_range_vector() {
    let pack = pack_bytes(&[BID, LOC, SYS, OP]);
    let mut adv = vec![
        0x02,
        0x01,
        0x06,
        (5 + pack.len()) as u8,
        0x16,
        0xFA,
        0xFF,
        0x0D,
        0x07,
    ];
    adv.extend_from_slice(&pack);
    let p = transport::unwrap_ble_long_range(&adv).unwrap();
    assert_eq!((p.transport, p.counter), (RidTransport::BleLongRange, 7));
    assert_eq!(p.decode().unwrap().len(), 4);
}

fn beacon_frame(pack: &[u8]) -> Vec<u8> {
    let mut f = vec![0x80, 0x00, 0x00, 0x00];
    f.extend_from_slice(&[0xFF; 6]);
    f.extend_from_slice(&[0x02, 0x11, 0x22, 0x33, 0x44, 0x55]);
    f.extend_from_slice(&[0x02, 0x11, 0x22, 0x33, 0x44, 0x55]);
    f.extend_from_slice(&[0x00, 0x00]);
    f.extend_from_slice(&[0; 8]); // TSF
    f.extend_from_slice(&[0x64, 0x00, 0x01, 0x00]);
    f.extend_from_slice(&[0x00, 0x04, b'R', b'I', b'D', b'!']); // SSID
    f.extend_from_slice(&[0x01, 0x01, 0x8C]);
    f.extend_from_slice(&[0xDD, 0x05, 0x00, 0x50, 0xF2, 0x02, 0x01]); // unrelated vendor IE
    f.extend_from_slice(&[0xDD, (5 + pack.len()) as u8, 0xFA, 0x0B, 0xBC, 0x0D, 0x63]);
    f.extend_from_slice(pack);
    f.extend_from_slice(&[0xDE, 0xAD, 0xBE, 0xEF]); // trailing FCS
    f
}

#[test]
fn wifi_beacon_vector_and_obs() {
    let f = beacon_frame(&pack_bytes(&[BID, LOC, SID, SYS, OP, AUTH]));
    let FilterResult::RemoteId(rf) = filter_wifi_mgmt(&f) else {
        panic!("not RID")
    };
    assert_eq!(
        (rf.transport, rf.counter, rf.messages.len()),
        (RidTransport::WifiBeacon, 0x63, 6)
    );

    let mut uas = UasData::default();
    uas.ingest_all(&rf.messages);
    let obs = to_rid_obs(&uas, rf.transport, -71, 6);
    assert_eq!(obs.uas_id_type, UasIdType::SerialNumber);
    assert_eq!(obs.uas_id.as_str(), "ABCD1234EFGH5678");
    let p = obs.ua_position.unwrap();
    assert_eq!(
        (p.lat_e7, p.lon_e7, p.alt_dm),
        (476_062_100, -1_223_320_700, Some(1300))
    );
    assert_eq!(obs.speed_cms, Some(1250));
    assert_eq!(obs.track_cdeg, Some(27_000));
    assert_eq!(obs.vertical_speed_cms, Some(-250));
    assert_eq!(
        obs.operator_id.as_ref().unwrap().expose().as_str(),
        "FIN87astrdge12k8"
    );
    let op = obs.operator_position.as_ref().unwrap().expose();
    assert_eq!(
        (op.lat_e7, op.lon_e7, op.alt_dm),
        (476_000_000, -1_223_300_000, Some(100))
    );
    // R5: Debug output of the observation never reveals operator data.
    let dbg = format!("{obs:?}");
    assert!(!dbg.contains("FIN87") && !dbg.contains("476000000") && !dbg.contains("-1223300000"));
}

#[test]
fn wifi_nan_vector() {
    // Laid out per opendroneid-core-c's NAN sender; built by hand here.
    let pack = pack_bytes(&[BID, LOC]);
    let info_len = 1 + pack.len();
    let mut f = vec![0xD0, 0x00, 0x00, 0x00];
    f.extend_from_slice(&[0x51, 0x6F, 0x9A, 0x01, 0x00, 0x00]);
    f.extend_from_slice(&[0x02, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE]);
    f.extend_from_slice(&[0x50, 0x6F, 0x9A, 0x01, 0x00, 0xFF]);
    f.extend_from_slice(&[0x00, 0x00]);
    f.extend_from_slice(&[0x04, 0x09, 0x50, 0x6F, 0x9A, 0x13]);
    f.push(0x03);
    f.extend_from_slice(&((10 + info_len) as u16).to_le_bytes());
    f.extend_from_slice(&[
        0x88,
        0x69,
        0x19,
        0x9D,
        0x92,
        0x09,
        0x01,
        0x00,
        0x10,
        info_len as u8,
        0x05,
    ]);
    f.extend_from_slice(&pack);
    f.extend_from_slice(&[0x0E, 0x04, 0x00, 0x01, 0x00, 0x02, 0x05]);

    let p = transport::unwrap_wifi_nan(&f).unwrap();
    assert_eq!((p.transport, p.counter), (RidTransport::WifiNan, 5));
    assert_eq!(p.decode().unwrap().len(), 2);

    // Our builder must produce the identical frame.
    let mut buf = [0u8; 300];
    let n =
        transport::write_wifi_nan_sdf(&mut buf, &[0x02, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE], 5, &pack)
            .unwrap();
    assert_eq!(&buf[..n], &f[..]);

    // Wrong service ID -> counters only.
    let mut g = f.clone();
    g[33] ^= 1;
    assert_eq!(
        filter_wifi_mgmt(&g),
        FilterResult::Counters {
            frame_type: 0,
            subtype: 13
        }
    );
}

#[test]
fn beacon_without_rid_ie_is_counters() {
    let mut f = beacon_frame(&pack_bytes(&[BID]));
    // Corrupt the ASTM OUI.
    let pos = f
        .windows(4)
        .position(|w| w == [0xFA, 0x0B, 0xBC, 0x0D])
        .unwrap();
    f[pos] = 0xFB;
    assert_eq!(
        filter_wifi_mgmt(&f),
        FilterResult::Counters {
            frame_type: 0,
            subtype: 8
        }
    );
}

#[test]
fn binary_uas_id_is_hex() {
    let mut uuid = [0u8; 16];
    uuid.iter_mut()
        .enumerate()
        .for_each(|(i, b)| *b = 0xA0 + i as u8);
    let mut uas = UasData::default();
    uas.ingest(&Message::BasicId(BasicId::new(
        IdType::UtmAssigned,
        UaType::None,
        &uuid,
    )));
    let obs = to_rid_obs(&uas, RidTransport::BleLegacy, -80, 37);
    assert_eq!(obs.uas_id_type, UasIdType::UtmAssigned);
    assert_eq!(obs.uas_id.as_str(), "a0a1a2a3a4a5a6a7a8a9");
    assert_eq!(obs.ua_position, None);
    assert_eq!(obs.operator_id, None);
}

#[test]
fn truncated_inputs_error_not_panic() {
    for n in 0..25 {
        assert!(Message::parse(&LOC[..n]).is_err());
    }
    let pack = pack_bytes(&[BID, LOC]);
    for n in 0..pack.len() {
        assert!(decode_payload(&pack[..n]).is_err());
    }
    let f = beacon_frame(&pack);
    for n in 0..f.len() {
        let _ = filter_wifi_mgmt(&f[..n]);
        let _ = transport::unwrap_wifi_beacon(&f[..n]);
    }
}
