//! Serial uplink framing (node -> hub over USB-Serial-JTAG / UART).
//!
//! Wire format of one frame:
//!
//! ```text
//! 0x00 | COBS( postcard(Envelope) || CRC-32/ISO-HDLC(postcard bytes), little-endian ) | 0x00
//! ```
//!
//! COBS removes every `0x00` from the body, so `0x00` is an unambiguous delimiter and a
//! receiver can resynchronise after garbage, a reset mid-frame or a dropped byte by
//! waiting for the next `0x00`. The leading delimiter terminates any partial frame left
//! on the line by a node reboot. The CRC catches corruption that COBS alone would turn
//! into a different (but well-formed) byte string.

use crc::{CRC_32_ISO_HDLC, Crc};
use rfn_types::Envelope;

const CRC32: Crc<u32> = Crc::<u32>::new(&CRC_32_ISO_HDLC);

/// Max postcard size of an [`Envelope`]:
/// v(1) + node(16) + seq(varint u64, 10) + ts(10 + 1) + schema(varint u16, 3)
/// + payload(len varint 2 + `MAX_PAYLOAD` 512) + sig(64) = 619.
pub const MAX_ENVELOPE: usize = 1 + 16 + 10 + 11 + 3 + 2 + rfn_types::MAX_PAYLOAD + 64;
/// Max unencoded frame body: envelope plus CRC.
pub const MAX_RAW: usize = MAX_ENVELOPE + 4;
/// Max bytes on the wire for one frame, both delimiters included.
pub const MAX_FRAME: usize = cobs::max_encoding_length(MAX_RAW) + 2;

/// Framing errors (encode and decode side).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FrameError {
    /// Output buffer too small for the encoded frame.
    BufferTooSmall,
    /// postcard could not serialise the envelope.
    Encode,
    /// A frame exceeded the deframer buffer; bytes up to the next delimiter were discarded.
    Overflow,
    /// Body is not valid COBS.
    Cobs,
    /// Decoded body shorter than the CRC.
    TooShort,
    /// CRC mismatch.
    Crc,
    /// CRC ok but the body is not a valid postcard `Envelope` (or has trailing bytes).
    Decode,
}

/// Encode `env` as one delimited frame into `out`; returns the number of bytes written.
pub fn encode_frame(env: &Envelope, out: &mut [u8]) -> Result<usize, FrameError> {
    let mut raw = [0u8; MAX_RAW];
    let n = postcard::to_slice(env, &mut raw[..MAX_ENVELOPE])
        .map_err(|_| FrameError::Encode)?
        .len();
    encode_raw_in_place(&mut raw, n, out)
}

/// Frame arbitrary bytes (CRC + COBS + delimiters). Exposed for tests and tools.
pub fn encode_raw(body: &[u8], out: &mut [u8]) -> Result<usize, FrameError> {
    let mut raw = [0u8; MAX_RAW];
    raw.get_mut(..body.len())
        .ok_or(FrameError::BufferTooSmall)?
        .copy_from_slice(body);
    encode_raw_in_place(&mut raw, body.len(), out)
}

fn encode_raw_in_place(
    raw: &mut [u8; MAX_RAW],
    n: usize,
    out: &mut [u8],
) -> Result<usize, FrameError> {
    let crc = CRC32.checksum(&raw[..n]);
    raw[n..n + 4].copy_from_slice(&crc.to_le_bytes());
    let body = &raw[..n + 4];
    if out.len() < 2 {
        return Err(FrameError::BufferTooSmall);
    }
    let end = out.len() - 1;
    out[0] = 0;
    let enc = cobs::try_encode(body, &mut out[1..end]).map_err(|_| FrameError::BufferTooSmall)?;
    out[1 + enc] = 0;
    Ok(enc + 2)
}

/// Deframer statistics.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct DeframerStats {
    pub frames_ok: u32,
    pub errors: u32,
}

/// Streaming deframer: feed bytes as they arrive, get envelopes out. Robust to garbage,
/// partial frames, oversize frames and corruption: every error costs at most the bytes
/// up to the next delimiter. `N` is the buffer size (default fits the largest frame).
pub struct Deframer<const N: usize = MAX_FRAME> {
    buf: [u8; N],
    len: usize,
    overflow: bool,
    stats: DeframerStats,
}

impl<const N: usize> Default for Deframer<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> Deframer<N> {
    pub const fn new() -> Self {
        Self {
            buf: [0; N],
            len: 0,
            overflow: false,
            stats: DeframerStats {
                frames_ok: 0,
                errors: 0,
            },
        }
    }

    pub fn stats(&self) -> DeframerStats {
        self.stats
    }

    /// Feed one byte of raw frame body. Returns the verified body (without CRC) when a
    /// delimiter completes a frame.
    pub fn push_raw(&mut self, byte: u8) -> Option<Result<&[u8], FrameError>> {
        if byte != 0 {
            if self.overflow {
                return None;
            }
            if self.len == N {
                self.overflow = true;
                return None;
            }
            self.buf[self.len] = byte;
            self.len += 1;
            return None;
        }
        let len = core::mem::take(&mut self.len);
        if core::mem::take(&mut self.overflow) {
            self.stats.errors = self.stats.errors.saturating_add(1);
            return Some(Err(FrameError::Overflow));
        }
        if len == 0 {
            return None; // back-to-back delimiters
        }
        let r = Self::check(&mut self.buf[..len]);
        match r {
            Ok(_) => self.stats.frames_ok = self.stats.frames_ok.saturating_add(1),
            Err(_) => self.stats.errors = self.stats.errors.saturating_add(1),
        }
        Some(r)
    }

    fn check(enc: &mut [u8]) -> Result<&[u8], FrameError> {
        let n = cobs::decode_in_place(enc).map_err(|_| FrameError::Cobs)?;
        if n < 4 {
            return Err(FrameError::TooShort);
        }
        let (body, crc) = enc[..n].split_at(n - 4);
        let crc = u32::from_le_bytes([crc[0], crc[1], crc[2], crc[3]]);
        if CRC32.checksum(body) != crc {
            return Err(FrameError::Crc);
        }
        Ok(body)
    }

    /// Feed one byte; returns a decoded envelope (or an error) when a frame completes.
    pub fn push(&mut self, byte: u8) -> Option<Result<Envelope, FrameError>> {
        let r = match self.push_raw(byte)? {
            Ok(body) => match postcard::take_from_bytes::<Envelope>(body) {
                Ok((env, [])) => Ok(env),
                _ => Err(FrameError::Decode),
            },
            Err(e) => return Some(Err(e)),
        };
        if r.is_err() {
            // push_raw counted the CRC-valid body as ok; it is not a valid envelope.
            self.stats.frames_ok = self.stats.frames_ok.saturating_sub(1);
            self.stats.errors = self.stats.errors.saturating_add(1);
        }
        Some(r)
    }

    /// Feed a chunk of bytes, calling `f` for every completed frame.
    pub fn feed(&mut self, bytes: &[u8], mut f: impl FnMut(Result<Envelope, FrameError>)) {
        for &b in bytes {
            if let Some(r) = self.push(b) {
                f(r);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use rfn_types::{NodeId, TimeQuality, Timestamp};
    use std::vec::Vec;

    fn env(seq: u64, payload: &[u8]) -> Envelope {
        Envelope {
            v: rfn_types::ENVELOPE_VERSION,
            node: NodeId([0xA5; 16]),
            seq,
            ts: Timestamp {
                unix_ns: 1_765_000_000_000_000_000u64.wrapping_add(seq),
                quality: TimeQuality::Free,
            },
            schema: rfn_types::SCHEMA_VERSION,
            payload: heapless::Vec::from_slice(payload).unwrap(),
            sig: [0x5A; 64],
        }
    }

    fn frame(e: &Envelope) -> Vec<u8> {
        let mut out = [0u8; MAX_FRAME];
        let n = encode_frame(e, &mut out).unwrap();
        out[..n].to_vec()
    }

    fn decode_all(bytes: &[u8]) -> (Vec<Envelope>, Vec<FrameError>) {
        let mut d: Deframer = Deframer::new();
        let (mut ok, mut err) = (Vec::new(), Vec::new());
        d.feed(bytes, |r| match r {
            Ok(e) => ok.push(e),
            Err(e) => err.push(e),
        });
        (ok, err)
    }

    #[test]
    fn roundtrip_single() {
        let e = env(7, b"\x02\x06hello");
        let f = frame(&e);
        assert_eq!(f[0], 0);
        assert_eq!(*f.last().unwrap(), 0);
        assert!(!f[1..f.len() - 1].contains(&0));
        assert_eq!(decode_all(&f), (vec![e], vec![]));
    }

    #[test]
    fn max_size_envelope_fits() {
        let e = Envelope {
            seq: u64::MAX,
            ts: Timestamp {
                unix_ns: u64::MAX,
                quality: TimeQuality::Pps,
            },
            schema: u16::MAX,
            ..env(0, &[0u8; rfn_types::MAX_PAYLOAD])
        };
        let n = postcard::to_slice(&e, &mut [0u8; 1024]).unwrap().len();
        assert_eq!(n, MAX_ENVELOPE);
        let f = frame(&e);
        assert!(f.len() <= MAX_FRAME);
        assert_eq!(decode_all(&f).0, vec![e]);
    }

    #[test]
    fn small_output_buffer_is_error() {
        let mut out = [0u8; 16];
        assert_eq!(
            encode_frame(&env(1, &[1; 32]), &mut out),
            Err(FrameError::BufferTooSmall)
        );
        assert_eq!(
            encode_raw(&[1; 1000], &mut [0u8; 2000]),
            Err(FrameError::BufferTooSmall)
        );
    }

    #[test]
    fn corruption_is_detected_and_next_frame_survives() {
        let a = frame(&env(1, &[1, 2, 3]));
        let b = frame(&env(2, &[4, 5, 6]));
        let mut bad = a.clone();
        bad[10] ^= 0x01;
        if bad[10] == 0 {
            bad[10] = 0x55;
        }
        let mut stream = bad;
        stream.extend_from_slice(&b);
        let (ok, err) = decode_all(&stream);
        assert_eq!(ok, vec![env(2, &[4, 5, 6])]);
        assert_eq!(err.len(), 1);
        assert!(matches!(err[0], FrameError::Crc | FrameError::Cobs));
    }

    #[test]
    fn crc_valid_non_envelope_is_decode_error() {
        let mut out = [0u8; 64];
        let n = encode_raw(&[0xFF, 0xFF], &mut out).unwrap();
        let mut d: Deframer = Deframer::new();
        let mut errs = Vec::new();
        d.feed(&out[..n], |r| errs.push(r.unwrap_err()));
        assert_eq!(errs, vec![FrameError::Decode]);
        assert_eq!(
            d.stats(),
            DeframerStats {
                frames_ok: 0,
                errors: 1
            }
        );
    }

    #[test]
    fn oversize_frame_is_overflow_then_recovers() {
        let mut d: Deframer<64> = Deframer::new();
        let mut res = Vec::new();
        let mut stream = vec![0x11u8; 200];
        let mut out = [0u8; 64];
        let n = encode_raw(&[1, 2, 3], &mut out).unwrap();
        stream.extend_from_slice(&out[..n]);
        for b in stream {
            if let Some(r) = d.push_raw(b) {
                res.push(r.map(|s| s.to_vec()));
            }
        }
        assert_eq!(res, vec![Err(FrameError::Overflow), Ok(vec![1, 2, 3])]);
    }

    #[test]
    fn split_delivery_any_chunking() {
        let e = env(42, &[9; 300]);
        let f = frame(&e);
        let mut d: Deframer = Deframer::new();
        let mut got = Vec::new();
        for chunk in f.chunks(7) {
            d.feed(chunk, |r| got.push(r.unwrap()));
        }
        assert_eq!(got, vec![e]);
    }

    fn arb_env() -> impl Strategy<Value = Envelope> {
        (
            any::<u64>(),
            proptest::collection::vec(any::<u8>(), 0..=rfn_types::MAX_PAYLOAD),
            any::<[u8; 16]>(),
        )
            .prop_map(|(seq, p, node)| Envelope {
                node: NodeId(node),
                ..env(seq, &p)
            })
    }

    #[derive(Debug, Clone)]
    enum Chunk {
        Frame(Envelope),
        Garbage(Vec<u8>),
        /// A truncated frame (prefix of a real frame, without its trailing delimiter).
        Partial(Envelope, usize),
    }

    fn arb_chunk() -> impl Strategy<Value = Chunk> {
        prop_oneof![
            3 => arb_env().prop_map(Chunk::Frame),
            1 => proptest::collection::vec(any::<u8>(), 0..300).prop_map(Chunk::Garbage),
            1 => (arb_env(), any::<usize>()).prop_map(|(e, n)| Chunk::Partial(e, n)),
        ]
    }

    proptest! {
        #![proptest_config(ProptestConfig { cases: 512, ..ProptestConfig::default() })]

        #[test]
        fn roundtrip_any_envelope(e in arb_env()) {
            let f = frame(&e);
            prop_assert!(f.len() <= MAX_FRAME);
            prop_assert_eq!(decode_all(&f), (vec![e], vec![]));
        }

        /// Random garbage and truncated frames interleaved with valid frames: every valid
        /// frame is recovered, in order, and nothing that was not sent is ever accepted.
        /// Because each real frame starts with a delimiter, preceding garbage can at worst
        /// produce an error report, never swallow the frame.
        #[test]
        fn garbage_interleaved(chunks in proptest::collection::vec(arb_chunk(), 0..12)) {
            let mut stream = Vec::new();
            let mut sent = Vec::new();
            for c in &chunks {
                match c {
                    Chunk::Frame(e) => { stream.extend(frame(e)); sent.push(e.clone()); }
                    Chunk::Garbage(g) => stream.extend_from_slice(g),
                    Chunk::Partial(e, n) => {
                        let f = frame(e);
                        // Keep the leading delimiter, lose at least the last body byte.
                        let cut = 1 + n % (f.len() - 2);
                        stream.extend_from_slice(&f[..cut]);
                    }
                }
            }
            let (ok, _errs) = decode_all(&stream);
            prop_assert_eq!(ok, sent);
        }

        /// Pure noise never panics and (with CRC-32) is practically never accepted.
        #[test]
        fn random_bytes_never_panic(bytes in proptest::collection::vec(any::<u8>(), 0..2000)) {
            let mut d: Deframer = Deframer::new();
            d.feed(&bytes, |_| {});
            let s = d.stats();
            prop_assert_eq!(s.frames_ok, 0);
        }
    }
}
