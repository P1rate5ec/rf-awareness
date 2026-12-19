//! Raw interleaved IQ files (no metadata): RTL-SDR `cu8` dumps
//! (`rtl_sdr -f 915e6 -s 2.4e6 out.bin`) and public datasets.
//!
//! Because raw files carry no metadata, the caller supplies the centre
//! frequency, sample rate and format in [`RawParams`].

use std::fs::File;
use std::io::{BufReader, Read, Seek, SeekFrom};
use std::path::Path;

use crate::datatype::DataType;
use crate::error::{Result, SourceError};
use crate::{IqBlock, IqSource, SourceInfo, SourceKind, sample_offset_ns};

/// Parameters for a raw interleaved file.
#[derive(Debug, Clone, PartialEq)]
pub struct RawParams {
    pub datatype: DataType,
    pub center_hz: u64,
    pub sample_rate: f64,
    /// Bytes to skip at the start of the file (dataset headers).
    pub header_bytes: u64,
    /// Time of the first sample, Unix nanoseconds (0 if unknown).
    pub t0_ns: u64,
}

impl RawParams {
    /// RTL-SDR native `cu8` at the given centre and rate.
    pub fn rtl_cu8(center_hz: u64, sample_rate: f64) -> Self {
        Self {
            datatype: DataType::Cu8,
            center_hz,
            sample_rate,
            header_bytes: 0,
            t0_ns: 0,
        }
    }
}

/// Replays a raw interleaved IQ stream.
pub struct RawFileSource {
    reader: Box<dyn Read + Send>,
    params: RawParams,
    description: String,
    total_samples: Option<u64>,
    pos: u64,
    buf: Vec<u8>,
    eof: bool,
}

impl std::fmt::Debug for RawFileSource {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("RawFileSource")
            .field("params", &self.params)
            .field("description", &self.description)
            .field("pos", &self.pos)
            .finish_non_exhaustive()
    }
}

impl RawFileSource {
    /// Open a raw file.
    pub fn open(path: impl AsRef<Path>, params: RawParams) -> Result<Self> {
        validate_rate(params.sample_rate)?;
        let path = path.as_ref();
        let mut f = File::open(path)?;
        let len = f.metadata()?.len();
        if params.header_bytes > len {
            return Err(SourceError::Format(format!(
                "header_bytes {} larger than file ({len} bytes)",
                params.header_bytes
            )));
        }
        f.seek(SeekFrom::Start(params.header_bytes))?;
        let total = (len - params.header_bytes) / params.datatype.bytes_per_sample() as u64;
        let mut s = Self::from_reader(BufReader::new(f), params, path.display().to_string())?;
        s.total_samples = Some(total);
        Ok(s)
    }

    /// Open an RTL-SDR `cu8` dump.
    pub fn open_rtl_cu8(path: impl AsRef<Path>, center_hz: u64, sample_rate: f64) -> Result<Self> {
        Self::open(path, RawParams::rtl_cu8(center_hz, sample_rate))
    }

    /// Wrap any reader positioned at the first sample. `header_bytes` is
    /// ignored here (the reader is assumed already past any header).
    pub fn from_reader<R: Read + Send + 'static>(
        reader: R,
        params: RawParams,
        description: String,
    ) -> Result<Self> {
        validate_rate(params.sample_rate)?;
        Ok(Self {
            reader: Box::new(reader),
            params,
            description,
            total_samples: None,
            pos: 0,
            buf: Vec::new(),
            eof: false,
        })
    }
}

fn validate_rate(fs: f64) -> Result<()> {
    if fs.is_finite() && fs > 0.0 {
        Ok(())
    } else {
        Err(SourceError::Config(format!("invalid sample rate {fs}")))
    }
}

/// Read as many bytes as possible into `buf` (stops early only at EOF).
pub(crate) fn read_full(r: &mut dyn Read, buf: &mut [u8]) -> Result<usize> {
    let mut got = 0;
    while got < buf.len() {
        match r.read(&mut buf[got..]) {
            Ok(0) => break,
            Ok(k) => got += k,
            Err(e) if e.kind() == std::io::ErrorKind::Interrupted => {}
            Err(e) => return Err(e.into()),
        }
    }
    Ok(got)
}

impl IqSource for RawFileSource {
    fn info(&self) -> SourceInfo {
        SourceInfo {
            kind: SourceKind::RawFile,
            center_hz: self.params.center_hz,
            sample_rate: self.params.sample_rate,
            datatype: Some(self.params.datatype),
            total_samples: self.total_samples,
            description: self.description.clone(),
        }
    }

    fn next_block(&mut self, n: usize) -> Result<Option<IqBlock>> {
        if n == 0 || self.eof {
            return Ok(None);
        }
        let bps = self.params.datatype.bytes_per_sample();
        self.buf.resize(n * bps, 0);
        let got = read_full(&mut *self.reader, &mut self.buf)?;
        let whole = got / bps;
        if got < self.buf.len() {
            self.eof = true;
        }
        if whole == 0 {
            return Ok(None);
        }
        let samples = self.params.datatype.decode(&self.buf[..whole * bps]);
        let t0_ns = self
            .params
            .t0_ns
            .saturating_add(sample_offset_ns(self.pos, self.params.sample_rate));
        self.pos += whole as u64;
        Ok(Some(IqBlock {
            center_hz: self.params.center_hz,
            sample_rate: self.params.sample_rate,
            t0_ns,
            samples,
        }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use num_complex::Complex32;
    use std::io::Cursor;

    #[test]
    fn rtl_cu8_stream_values_and_timing() {
        let bytes = vec![255u8, 0, 127, 128, 0, 255, 200]; // 3 samples + 1 stray byte
        let mut src = RawFileSource::from_reader(
            Cursor::new(bytes),
            RawParams {
                t0_ns: 1_000,
                ..RawParams::rtl_cu8(915_000_000, 2_000_000.0)
            },
            "mem".into(),
        )
        .unwrap();
        let b = src.next_block(2).unwrap().unwrap();
        assert_eq!(
            b.samples,
            vec![
                Complex32::new(1.0, -1.0),
                Complex32::new(-0.5 / 127.5, 0.5 / 127.5)
            ]
        );
        assert_eq!(b.t0_ns, 1_000);
        assert_eq!(b.center_hz, 915_000_000);
        let b = src.next_block(10).unwrap().unwrap();
        assert_eq!(b.samples, vec![Complex32::new(-1.0, 1.0)]);
        assert_eq!(b.t0_ns, 1_000 + 1_000); // 2 samples at 2 MS/s = 1 us
        assert!(src.next_block(10).unwrap().is_none());
    }

    #[test]
    fn file_with_header() {
        let dir = tempfile::tempdir().unwrap();
        let p = dir.path().join("x.ci16");
        let mut bytes = vec![0xAA; 16];
        bytes.extend(DataType::Ci16Le.encode(&[Complex32::new(0.5, -0.25); 5]));
        std::fs::write(&p, bytes).unwrap();
        let mut src = RawFileSource::open(
            &p,
            RawParams {
                datatype: DataType::Ci16Le,
                center_hz: 1,
                sample_rate: 1e6,
                header_bytes: 16,
                t0_ns: 0,
            },
        )
        .unwrap();
        assert_eq!(src.info().total_samples, Some(5));
        let b = src.next_block(100).unwrap().unwrap();
        assert_eq!(b.samples, vec![Complex32::new(0.5, -0.25); 5]);
        assert!(src.next_block(100).unwrap().is_none());
    }

    #[test]
    fn bad_params() {
        assert!(
            RawFileSource::from_reader(
                Cursor::new(vec![]),
                RawParams::rtl_cu8(1, 0.0),
                String::new()
            )
            .is_err()
        );
    }
}
