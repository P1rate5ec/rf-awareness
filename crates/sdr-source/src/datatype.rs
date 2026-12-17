//! On-disk complex sample formats and their conversion to/from `Complex32`.
//!
//! Scaling conventions (decode):
//! * `cf32_le`: values as stored.
//! * `ci16_le`: `x / 32768`.
//! * `ci8`: `x / 128`.
//! * `cu8` (RTL-SDR): `(x - 127.5) / 127.5`, so 0 -> -1.0 and 255 -> +1.0.
//!
//! Encoding is the inverse, rounded to nearest and clamped to the integer range.

use num_complex::Complex32;

use crate::error::{Result, SourceError};

/// Complex interleaved sample formats (SigMF names).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum DataType {
    /// 32-bit little-endian float I, Q.
    Cf32Le,
    /// 16-bit little-endian signed I, Q.
    Ci16Le,
    /// 8-bit signed I, Q.
    Ci8,
    /// 8-bit unsigned I, Q, offset 127.5 (RTL-SDR native).
    Cu8,
}

impl DataType {
    pub const ALL: [DataType; 4] = [
        DataType::Cf32Le,
        DataType::Ci16Le,
        DataType::Ci8,
        DataType::Cu8,
    ];

    /// SigMF `core:datatype` string.
    pub fn sigmf_name(self) -> &'static str {
        match self {
            DataType::Cf32Le => "cf32_le",
            DataType::Ci16Le => "ci16_le",
            DataType::Ci8 => "ci8",
            DataType::Cu8 => "cu8",
        }
    }

    /// Parse a SigMF `core:datatype` string. Single-byte types may carry an
    /// (irrelevant) `_le`/`_be` suffix in the wild; accept that.
    pub fn from_sigmf(s: &str) -> Result<Self> {
        match s {
            "cf32_le" => Ok(DataType::Cf32Le),
            "ci16_le" => Ok(DataType::Ci16Le),
            "ci8" | "ci8_le" | "ci8_be" => Ok(DataType::Ci8),
            "cu8" | "cu8_le" | "cu8_be" => Ok(DataType::Cu8),
            other => Err(SourceError::Format(format!(
                "unsupported SigMF datatype {other:?} (supported: cf32_le, ci16_le, ci8, cu8)"
            ))),
        }
    }

    /// Bytes per complex sample.
    pub fn bytes_per_sample(self) -> usize {
        match self {
            DataType::Cf32Le => 8,
            DataType::Ci16Le => 4,
            DataType::Ci8 | DataType::Cu8 => 2,
        }
    }

    /// Decode whole samples from `bytes` and append them to `out`.
    /// Trailing bytes that do not form a whole sample are ignored.
    pub fn decode_into(self, bytes: &[u8], out: &mut Vec<Complex32>) {
        let bps = self.bytes_per_sample();
        out.reserve(bytes.len() / bps);
        for c in bytes.chunks_exact(bps) {
            let s = match self {
                DataType::Cf32Le => Complex32::new(
                    f32::from_le_bytes([c[0], c[1], c[2], c[3]]),
                    f32::from_le_bytes([c[4], c[5], c[6], c[7]]),
                ),
                DataType::Ci16Le => Complex32::new(
                    f32::from(i16::from_le_bytes([c[0], c[1]])) / 32768.0,
                    f32::from(i16::from_le_bytes([c[2], c[3]])) / 32768.0,
                ),
                DataType::Ci8 => {
                    Complex32::new(f32::from(c[0] as i8) / 128.0, f32::from(c[1] as i8) / 128.0)
                }
                DataType::Cu8 => Complex32::new(
                    (f32::from(c[0]) - 127.5) / 127.5,
                    (f32::from(c[1]) - 127.5) / 127.5,
                ),
            };
            out.push(s);
        }
    }

    /// Decode a byte slice into a new vector.
    pub fn decode(self, bytes: &[u8]) -> Vec<Complex32> {
        let mut v = Vec::new();
        self.decode_into(bytes, &mut v);
        v
    }

    /// Encode samples and append the bytes to `out` (rounding and clamping).
    pub fn encode_into(self, samples: &[Complex32], out: &mut Vec<u8>) {
        out.reserve(samples.len() * self.bytes_per_sample());
        for s in samples {
            match self {
                DataType::Cf32Le => {
                    out.extend_from_slice(&s.re.to_le_bytes());
                    out.extend_from_slice(&s.im.to_le_bytes());
                }
                DataType::Ci16Le => {
                    let q = |x: f32| (x * 32768.0).round().clamp(-32768.0, 32767.0) as i16;
                    out.extend_from_slice(&q(s.re).to_le_bytes());
                    out.extend_from_slice(&q(s.im).to_le_bytes());
                }
                DataType::Ci8 => {
                    let q = |x: f32| (x * 128.0).round().clamp(-128.0, 127.0) as i8 as u8;
                    out.push(q(s.re));
                    out.push(q(s.im));
                }
                DataType::Cu8 => {
                    let q = |x: f32| (x * 127.5 + 127.5).round().clamp(0.0, 255.0) as u8;
                    out.push(q(s.re));
                    out.push(q(s.im));
                }
            }
        }
    }

    /// Encode samples into a new byte vector.
    pub fn encode(self, samples: &[Complex32]) -> Vec<u8> {
        let mut v = Vec::new();
        self.encode_into(samples, &mut v);
        v
    }

    /// Worst-case absolute error per component of an encode/decode round trip
    /// for in-range values (half a quantisation step).
    pub fn quantisation_step(self) -> f32 {
        match self {
            DataType::Cf32Le => 0.0,
            DataType::Ci16Le => 1.0 / 32768.0,
            DataType::Ci8 => 1.0 / 128.0,
            DataType::Cu8 => 1.0 / 127.5,
        }
    }
}

impl std::fmt::Display for DataType {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.sigmf_name())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cu8_decoding_values() {
        // RTL-SDR convention: 127.5 is zero.
        let v = DataType::Cu8.decode(&[0, 255, 127, 128, 64, 191]);
        assert_eq!(v.len(), 3);
        assert_eq!(v[0], Complex32::new(-1.0, 1.0));
        assert!((v[1].re - (-0.5 / 127.5)).abs() < 1e-7);
        assert!((v[1].im - (0.5 / 127.5)).abs() < 1e-7);
        assert!((v[2].re - (64.0 - 127.5) / 127.5).abs() < 1e-7);
        assert!((v[2].im - (191.0 - 127.5) / 127.5).abs() < 1e-7);
        // Odd trailing byte ignored.
        assert_eq!(DataType::Cu8.decode(&[1, 2, 3]).len(), 1);
    }

    #[test]
    fn cu8_encode_inverse() {
        let bytes: Vec<u8> = (0..=255u8).collect();
        let s = DataType::Cu8.decode(&bytes);
        assert_eq!(DataType::Cu8.encode(&s), bytes);
    }

    #[test]
    fn ci8_and_ci16_values() {
        let v = DataType::Ci8.decode(&[0x80, 0x7f]);
        assert_eq!(v[0], Complex32::new(-1.0, 127.0 / 128.0));
        let mut b = Vec::new();
        b.extend_from_slice(&i16::MIN.to_le_bytes());
        b.extend_from_slice(&16384i16.to_le_bytes());
        let v = DataType::Ci16Le.decode(&b);
        assert_eq!(v[0], Complex32::new(-1.0, 0.5));
    }

    #[test]
    fn clamping() {
        let s = [Complex32::new(4.0, -4.0)];
        assert_eq!(DataType::Ci8.encode(&s), vec![127, 0x80]);
        assert_eq!(DataType::Cu8.encode(&s), vec![255, 0]);
        assert_eq!(
            DataType::Ci16Le.decode(&DataType::Ci16Le.encode(&s))[0],
            Complex32::new(32767.0 / 32768.0, -1.0)
        );
    }

    #[test]
    fn names_round_trip() {
        for dt in DataType::ALL {
            assert_eq!(DataType::from_sigmf(dt.sigmf_name()).unwrap(), dt);
        }
        assert!(DataType::from_sigmf("cf64_le").is_err());
    }
}
