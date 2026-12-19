//! Minimal SigMF reader and writer (`.sigmf-meta` JSON + `.sigmf-data`).
//!
//! Supported: datatypes `cf32_le`, `ci16_le`, `ci8`, `cu8`; single-channel
//! recordings; `captures` (centre frequency, datetime, segment boundaries);
//! `annotations`; unknown keys are preserved on read/write.
//!
//! Project extension keys (namespace `rfn`, in `global`):
//! * `rfn:created`  — RFC 3339 time the file was written.
//! * `rfn:expires`  — RFC 3339 deletion deadline (R7: created + 72 h) on real captures.
//! * `rfn:synthetic` — `true` for synthetic/lab-generated content (no real RF).
//! * `rfn:capture_band` — the R7 band the capture was permitted in.
//! * `rfn:label` — optional provenance label (e.g. `own-drone`, `public-dataset`).
//!
//! The writer has two constructors and no others:
//! [`SigmfWriter::create_synthetic`] (synthetic/lab IQ) and
//! [`SigmfWriter::create_capture`] (real receiver IQ; needs an R7
//! [`CapturePermit`]).
//!
//! Expired captures are deleted by [`crate::retention::purge_expired`].
//!
//! TODO(phase1): `core:header_bytes` capture offsets, multi-file archives
//! (`.sigmf` tar), `core:sha512` verification, memory-mapped data reads.

use std::ffi::OsString;
use std::fs::File;
use std::io::{BufReader, BufWriter, Read, Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};

use num_complex::Complex32;
use serde::{Deserialize, Serialize};
use serde_json::{Map, Value};

use crate::datatype::DataType;
use crate::error::{Result, SourceError};
use crate::policy::{CapturePermit, CapturePolicy};
use crate::raw::read_full;
use crate::timefmt::{format_ns, parse_ns};
use crate::{IqBlock, IqSource, SourceInfo, SourceKind, sample_offset_ns};

/// SigMF spec version written by this crate.
pub const SIGMF_VERSION: &str = "1.2.0";

fn is_false(b: &Option<bool>) -> bool {
    !matches!(b, Some(true))
}

/// The `global` object.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Global {
    #[serde(rename = "core:datatype")]
    pub datatype: String,
    #[serde(
        rename = "core:sample_rate",
        default,
        skip_serializing_if = "Option::is_none"
    )]
    pub sample_rate: Option<f64>,
    #[serde(rename = "core:version", default)]
    pub version: String,
    #[serde(
        rename = "core:num_channels",
        default,
        skip_serializing_if = "Option::is_none"
    )]
    pub num_channels: Option<u32>,
    #[serde(
        rename = "core:description",
        default,
        skip_serializing_if = "Option::is_none"
    )]
    pub description: Option<String>,
    #[serde(
        rename = "core:author",
        default,
        skip_serializing_if = "Option::is_none"
    )]
    pub author: Option<String>,
    #[serde(rename = "core:hw", default, skip_serializing_if = "Option::is_none")]
    pub hw: Option<String>,
    #[serde(
        rename = "core:recorder",
        default,
        skip_serializing_if = "Option::is_none"
    )]
    pub recorder: Option<String>,
    #[serde(
        rename = "rfn:created",
        default,
        skip_serializing_if = "Option::is_none"
    )]
    pub rfn_created: Option<String>,
    #[serde(
        rename = "rfn:expires",
        default,
        skip_serializing_if = "Option::is_none"
    )]
    pub rfn_expires: Option<String>,
    #[serde(rename = "rfn:synthetic", default, skip_serializing_if = "is_false")]
    pub rfn_synthetic: Option<bool>,
    #[serde(
        rename = "rfn:capture_band",
        default,
        skip_serializing_if = "Option::is_none"
    )]
    pub rfn_capture_band: Option<String>,
    #[serde(rename = "rfn:label", default, skip_serializing_if = "Option::is_none")]
    pub rfn_label: Option<String>,
    /// Any other keys, preserved.
    #[serde(flatten)]
    pub extra: Map<String, Value>,
}

/// One `captures` segment.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Capture {
    #[serde(rename = "core:sample_start", default)]
    pub sample_start: u64,
    #[serde(
        rename = "core:frequency",
        default,
        skip_serializing_if = "Option::is_none"
    )]
    pub frequency: Option<f64>,
    #[serde(
        rename = "core:datetime",
        default,
        skip_serializing_if = "Option::is_none"
    )]
    pub datetime: Option<String>,
    #[serde(
        rename = "core:global_index",
        default,
        skip_serializing_if = "Option::is_none"
    )]
    pub global_index: Option<u64>,
    #[serde(flatten)]
    pub extra: Map<String, Value>,
}

/// One `annotations` entry.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct Annotation {
    #[serde(rename = "core:sample_start", default)]
    pub sample_start: u64,
    #[serde(
        rename = "core:sample_count",
        default,
        skip_serializing_if = "Option::is_none"
    )]
    pub sample_count: Option<u64>,
    #[serde(
        rename = "core:freq_lower_edge",
        default,
        skip_serializing_if = "Option::is_none"
    )]
    pub freq_lower_edge: Option<f64>,
    #[serde(
        rename = "core:freq_upper_edge",
        default,
        skip_serializing_if = "Option::is_none"
    )]
    pub freq_upper_edge: Option<f64>,
    #[serde(
        rename = "core:label",
        default,
        skip_serializing_if = "Option::is_none"
    )]
    pub label: Option<String>,
    #[serde(
        rename = "core:comment",
        default,
        skip_serializing_if = "Option::is_none"
    )]
    pub comment: Option<String>,
    #[serde(
        rename = "core:generator",
        default,
        skip_serializing_if = "Option::is_none"
    )]
    pub generator: Option<String>,
    #[serde(flatten)]
    pub extra: Map<String, Value>,
}

/// Largest `.sigmf-meta` file [`SigmfMeta::read`] accepts (64 MiB).
pub const MAX_META_BYTES: u64 = 64 << 20;

/// A whole `.sigmf-meta` document.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SigmfMeta {
    pub global: Global,
    #[serde(default)]
    pub captures: Vec<Capture>,
    #[serde(default)]
    pub annotations: Vec<Annotation>,
}

impl SigmfMeta {
    /// Read and parse a `.sigmf-meta` file.
    ///
    /// Files larger than [`MAX_META_BYTES`] are refused before parsing, so an
    /// untrusted recording cannot make the reader allocate without bound.
    pub fn read(path: impl AsRef<Path>) -> Result<Self> {
        let f = File::open(path)?;
        let len = f.metadata()?.len();
        if len > MAX_META_BYTES {
            return Err(SourceError::Format(format!(
                "metadata file is {len} bytes, more than the {MAX_META_BYTES} byte limit"
            )));
        }
        Ok(serde_json::from_reader(BufReader::new(
            f.take(MAX_META_BYTES),
        ))?)
    }

    /// Write as pretty JSON.
    pub fn write(&self, path: impl AsRef<Path>) -> Result<()> {
        let mut f = BufWriter::new(File::create(path)?);
        serde_json::to_writer_pretty(&mut f, self)?;
        f.write_all(b"\n")?;
        f.flush()?;
        Ok(())
    }

    /// Parsed datatype.
    pub fn datatype(&self) -> Result<DataType> {
        DataType::from_sigmf(&self.global.datatype)
    }

    /// `rfn:expires` as Unix nanoseconds, if present.
    pub fn expires_ns(&self) -> Result<Option<u64>> {
        self.global.rfn_expires.as_deref().map(parse_ns).transpose()
    }

    /// True if `rfn:expires` is present and at or before `now_ns`.
    pub fn is_expired(&self, now_ns: u64) -> Result<bool> {
        Ok(self.expires_ns()?.is_some_and(|e| e <= now_ns))
    }
}

/// `(meta, data)` paths for a recording given its base path or either file.
pub fn sigmf_paths(path: impl AsRef<Path>) -> (PathBuf, PathBuf) {
    let p = path.as_ref();
    let s = p.as_os_str().to_string_lossy();
    let base: OsString = match s
        .strip_suffix(".sigmf-meta")
        .or_else(|| s.strip_suffix(".sigmf-data"))
    {
        Some(b) => b.into(),
        None => p.as_os_str().to_owned(),
    };
    let mut meta = base.clone();
    meta.push(".sigmf-meta");
    let mut data = base;
    data.push(".sigmf-data");
    (meta.into(), data.into())
}

fn now_ns() -> u64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_nanos() as u64)
        .unwrap_or(0)
}

// ---------------------------------------------------------------- reader

#[derive(Debug, Clone)]
struct Segment {
    start: u64,
    center_hz: u64,
    t_base_ns: u64,
}

/// Replays a SigMF recording.
#[derive(Debug)]
pub struct SigmfReader {
    meta: SigmfMeta,
    datatype: DataType,
    sample_rate: f64,
    data: BufReader<File>,
    total: u64,
    pos: u64,
    segments: Vec<Segment>,
    description: String,
    buf: Vec<u8>,
}

impl SigmfReader {
    /// Open a recording by base path or by either file's path.
    pub fn open(path: impl AsRef<Path>) -> Result<Self> {
        let (meta_path, data_path) = sigmf_paths(path);
        let meta = SigmfMeta::read(&meta_path)?;
        let datatype = meta.datatype()?;
        if meta.global.num_channels.unwrap_or(1) != 1 {
            return Err(SourceError::Format(
                "multi-channel SigMF not supported (TODO(phase2))".into(),
            ));
        }
        let sample_rate = meta
            .global
            .sample_rate
            .ok_or_else(|| SourceError::Format("missing core:sample_rate".into()))?;
        if !(sample_rate.is_finite() && sample_rate > 0.0) {
            return Err(SourceError::Format(format!(
                "bad core:sample_rate {sample_rate}"
            )));
        }
        let mut caps = meta.captures.clone();
        caps.sort_by_key(|c| c.sample_start);
        let mut segments: Vec<Segment> = Vec::with_capacity(caps.len().max(1));
        for c in &caps {
            if c.extra.contains_key("core:header_bytes") {
                return Err(SourceError::Format(
                    "core:header_bytes not supported (TODO(phase1))".into(),
                ));
            }
            let prev = segments.last();
            let center_hz = match c.frequency {
                Some(f) if f.is_finite() && f >= 0.0 => f.round() as u64,
                Some(f) => return Err(SourceError::Format(format!("bad core:frequency {f}"))),
                None => prev.map_or(0, |p| p.center_hz),
            };
            let t_base_ns = match &c.datetime {
                Some(dt) => parse_ns(dt)?,
                None => prev.map_or(0, |p| {
                    p.t_base_ns
                        .saturating_add(sample_offset_ns(c.sample_start - p.start, sample_rate))
                }),
            };
            segments.push(Segment {
                start: c.sample_start,
                center_hz,
                t_base_ns,
            });
        }
        if segments.first().is_none_or(|s| s.start != 0) {
            segments.insert(
                0,
                Segment {
                    start: 0,
                    center_hz: 0,
                    t_base_ns: 0,
                },
            );
        }
        let f = File::open(&data_path)?;
        let total = f.metadata()?.len() / datatype.bytes_per_sample() as u64;
        Ok(Self {
            meta,
            datatype,
            sample_rate,
            data: BufReader::with_capacity(1 << 16, f),
            total,
            pos: 0,
            segments,
            description: data_path.display().to_string(),
            buf: Vec::new(),
        })
    }

    pub fn meta(&self) -> &SigmfMeta {
        &self.meta
    }

    /// Current sample index.
    pub fn position(&self) -> u64 {
        self.pos
    }

    /// Seek to an absolute sample index.
    pub fn seek_sample(&mut self, index: u64) -> Result<()> {
        let index = index.min(self.total);
        self.data.seek(SeekFrom::Start(
            index * self.datatype.bytes_per_sample() as u64,
        ))?;
        self.pos = index;
        Ok(())
    }

    fn segment_at(&self, pos: u64) -> (usize, &Segment) {
        let i = self.segments.partition_point(|s| s.start <= pos) - 1;
        (i, &self.segments[i])
    }
}

impl IqSource for SigmfReader {
    fn info(&self) -> SourceInfo {
        SourceInfo {
            kind: SourceKind::SigmfFile,
            center_hz: self.segment_at(self.pos).1.center_hz,
            sample_rate: self.sample_rate,
            datatype: Some(self.datatype),
            total_samples: Some(self.total),
            description: self.description.clone(),
        }
    }

    fn next_block(&mut self, n: usize) -> Result<Option<IqBlock>> {
        if n == 0 || self.pos >= self.total {
            return Ok(None);
        }
        let (i, seg) = self.segment_at(self.pos);
        let seg = seg.clone();
        let seg_end = self
            .segments
            .get(i + 1)
            .map_or(self.total, |s| s.start.min(self.total));
        let want = (n as u64).min(seg_end - self.pos) as usize;
        let bps = self.datatype.bytes_per_sample();
        self.buf.resize(want * bps, 0);
        let got = read_full(&mut self.data, &mut self.buf)? / bps;
        if got == 0 {
            self.pos = self.total;
            return Ok(None);
        }
        let samples = self.datatype.decode(&self.buf[..got * bps]);
        // Saturating: a hostile `core:datetime` near the end of the u64 range or a
        // tiny `core:sample_rate` must not panic (debug) or wrap (release).
        let t0_ns = seg
            .t_base_ns
            .saturating_add(sample_offset_ns(self.pos - seg.start, self.sample_rate));
        self.pos += got as u64;
        Ok(Some(IqBlock {
            center_hz: seg.center_hz,
            sample_rate: self.sample_rate,
            t0_ns,
            samples,
        }))
    }
}

// ---------------------------------------------------------------- writer

/// Settings common to both writer constructors.
#[derive(Debug, Clone, PartialEq)]
pub struct WriterConfig {
    pub datatype: DataType,
    pub sample_rate: f64,
    pub description: Option<String>,
    pub author: Option<String>,
    pub hw: Option<String>,
    /// Provenance label (`rfn:label`), e.g. `own-drone` or `public-dataset`.
    pub label: Option<String>,
}

impl WriterConfig {
    pub fn new(datatype: DataType, sample_rate: f64) -> Self {
        Self {
            datatype,
            sample_rate,
            description: None,
            author: None,
            hw: None,
            label: None,
        }
    }
}

/// Writes a SigMF recording. Synthetic/lab content via
/// [`create_synthetic`](Self::create_synthetic); real receiver IQ only via
/// [`create_capture`](Self::create_capture) with an R7 permit.
///
/// This writes files only; it never sends samples to a device (R4).
#[derive(Debug)]
pub struct SigmfWriter {
    meta: SigmfMeta,
    meta_path: PathBuf,
    data: Option<BufWriter<File>>,
    datatype: DataType,
    sample_rate: f64,
    written: u64,
    /// `Some` for real captures: every capture segment is re-checked.
    capture_policy: Option<CapturePolicy>,
    cur_center_hz: u64,
    buf: Vec<u8>,
}

impl SigmfWriter {
    /// Create a writer for synthetic or lab-generated IQ (no real RF).
    /// Marks the file `rfn:synthetic: true`. No band restriction and no expiry.
    pub fn create_synthetic(
        base: impl AsRef<Path>,
        cfg: WriterConfig,
        center_hz: u64,
        t0_ns: u64,
    ) -> Result<Self> {
        Self::create(base, cfg, center_hz, t0_ns, None, None)
    }

    /// Create a writer for IQ from a real receiver. Requires an R7 permit
    /// (see [`CapturePolicy::check`]); the file carries `rfn:expires`.
    pub fn create_capture(
        base: impl AsRef<Path>,
        cfg: WriterConfig,
        permit: &CapturePermit,
        t0_ns: u64,
    ) -> Result<Self> {
        if cfg.sample_rate != permit.sample_rate() {
            return Err(SourceError::Config(format!(
                "writer sample rate {} differs from permitted rate {}",
                cfg.sample_rate,
                permit.sample_rate()
            )));
        }
        Self::create(
            base,
            cfg,
            permit.center_hz(),
            t0_ns,
            Some(permit),
            Some(CapturePolicy::r7()),
        )
    }

    fn create(
        base: impl AsRef<Path>,
        cfg: WriterConfig,
        center_hz: u64,
        t0_ns: u64,
        permit: Option<&CapturePermit>,
        capture_policy: Option<CapturePolicy>,
    ) -> Result<Self> {
        if !(cfg.sample_rate.is_finite() && cfg.sample_rate > 0.0) {
            return Err(SourceError::Config(format!(
                "invalid sample rate {}",
                cfg.sample_rate
            )));
        }
        let (meta_path, data_path) = sigmf_paths(base);
        let meta = SigmfMeta {
            global: Global {
                datatype: cfg.datatype.sigmf_name().into(),
                sample_rate: Some(cfg.sample_rate),
                version: SIGMF_VERSION.into(),
                num_channels: None,
                description: cfg.description,
                author: cfg.author,
                hw: cfg.hw,
                recorder: Some(concat!("sdr-source ", env!("CARGO_PKG_VERSION")).into()),
                rfn_created: Some(format_ns(now_ns())),
                rfn_expires: permit.map(|p| format_ns(p.expires_ns())),
                rfn_synthetic: permit.is_none().then_some(true),
                rfn_capture_band: permit.map(|p| p.band().into()),
                rfn_label: cfg.label,
                extra: Map::new(),
            },
            captures: vec![Capture {
                sample_start: 0,
                frequency: Some(center_hz as f64),
                datetime: Some(format_ns(t0_ns)),
                global_index: None,
                extra: Map::new(),
            }],
            annotations: Vec::new(),
        };
        // Write metadata first so a crashed capture still carries its expiry.
        meta.write(&meta_path)?;
        let data = BufWriter::with_capacity(1 << 16, File::create(&data_path)?);
        Ok(Self {
            meta,
            meta_path,
            data: Some(data),
            datatype: cfg.datatype,
            sample_rate: cfg.sample_rate,
            written: 0,
            capture_policy,
            cur_center_hz: center_hz,
            buf: Vec::new(),
        })
    }

    /// Samples written so far.
    pub fn samples_written(&self) -> u64 {
        self.written
    }

    pub fn meta(&self) -> &SigmfMeta {
        &self.meta
    }

    /// Append samples to the current capture segment.
    pub fn write(&mut self, samples: &[Complex32]) -> Result<()> {
        let data = self
            .data
            .as_mut()
            .ok_or_else(|| SourceError::Config("writer already finished".into()))?;
        self.buf.clear();
        self.datatype.encode_into(samples, &mut self.buf);
        data.write_all(&self.buf)?;
        self.written += samples.len() as u64;
        Ok(())
    }

    /// Start a new capture segment at the current write position.
    /// For real captures the new centre is re-checked against R7.
    pub fn start_segment(&mut self, center_hz: u64, t0_ns: u64) -> Result<()> {
        if let Some(policy) = &self.capture_policy {
            policy.check(center_hz, self.sample_rate, now_ns())?;
        }
        let cap = Capture {
            sample_start: self.written,
            frequency: Some(center_hz as f64),
            datetime: Some(format_ns(t0_ns)),
            global_index: None,
            extra: Map::new(),
        };
        match self.meta.captures.last_mut() {
            Some(last) if last.sample_start == self.written => *last = cap,
            _ => self.meta.captures.push(cap),
        }
        self.cur_center_hz = center_hz;
        Ok(())
    }

    /// Write a block, starting a new segment if its centre frequency changed.
    pub fn write_block(&mut self, block: &IqBlock) -> Result<()> {
        if block.sample_rate != self.sample_rate {
            return Err(SourceError::Config(format!(
                "block sample rate {} differs from file rate {}",
                block.sample_rate, self.sample_rate
            )));
        }
        if block.center_hz != self.cur_center_hz {
            self.start_segment(block.center_hz, block.t0_ns)?;
        }
        self.write(&block.samples)
    }

    /// Add an annotation (e.g. synthetic ground truth).
    pub fn annotate(&mut self, a: Annotation) {
        self.meta.annotations.push(a);
    }

    /// Flush data and write final metadata.
    pub fn finish(mut self) -> Result<SigmfMeta> {
        self.finish_inner()?;
        Ok(self.meta.clone())
    }

    fn finish_inner(&mut self) -> Result<()> {
        if let Some(mut d) = self.data.take() {
            d.flush()?;
            self.meta.annotations.sort_by_key(|a| a.sample_start);
            self.meta.write(&self.meta_path)?;
        }
        Ok(())
    }
}

impl Drop for SigmfWriter {
    fn drop(&mut self) {
        // Best effort; call `finish` to see errors.
        let _ = self.finish_inner();
    }
}

/// Record `n_samples` from `src` to a SigMF file.
///
/// Synthetic sources are written with [`SigmfWriter::create_synthetic`].
/// Every other source is real RF and goes through the R7 policy: refused
/// outside the allowed bands, and stamped with a 72 h expiry.
pub fn record(
    src: &mut dyn IqSource,
    base: impl AsRef<Path>,
    datatype: DataType,
    n_samples: u64,
    policy: &CapturePolicy,
) -> Result<SigmfMeta> {
    let info = src.info();
    let mut cfg = WriterConfig::new(datatype, info.sample_rate);
    cfg.description = Some(format!("recorded from {}", info.description));
    let first = src.next_block((n_samples.min(1 << 16)) as usize)?;
    let t0 = first.as_ref().map_or(0, |b| b.t0_ns);
    let center = first.as_ref().map_or(info.center_hz, |b| b.center_hz);
    let mut w = if info.kind == SourceKind::Synthetic {
        SigmfWriter::create_synthetic(base, cfg, center, t0)?
    } else {
        let permit = policy.check(center, info.sample_rate, now_ns())?;
        SigmfWriter::create_capture(base, cfg, &permit, t0)?
    };
    let mut next = first;
    while let Some(b) = next {
        let take = ((n_samples - w.samples_written()) as usize).min(b.samples.len());
        if take < b.samples.len() {
            let mut b = b;
            b.samples.truncate(take);
            w.write_block(&b)?;
        } else {
            w.write_block(&b)?;
        }
        let left = n_samples - w.samples_written();
        if left == 0 {
            break;
        }
        next = src.next_block(left.min(1 << 16) as usize)?;
    }
    w.finish()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn paths() {
        let want = (
            PathBuf::from("/a/b.sigmf-meta"),
            PathBuf::from("/a/b.sigmf-data"),
        );
        assert_eq!(sigmf_paths("/a/b"), want);
        assert_eq!(sigmf_paths("/a/b.sigmf-meta"), want);
        assert_eq!(sigmf_paths("/a/b.sigmf-data"), want);
    }

    #[test]
    fn parses_external_meta_and_keeps_unknown_keys() {
        let json = r#"{
          "global": {"core:datatype": "ci16_le", "core:sample_rate": 2048000,
                     "core:version": "1.0.0", "vendor:thing": 7},
          "captures": [{"core:sample_start": 0, "core:frequency": 915000000.0,
                        "core:datetime": "2026-01-01T00:00:00Z"}],
          "annotations": [{"core:sample_start": 10, "core:sample_count": 5, "core:label": "burst"}]
        }"#;
        let m: SigmfMeta = serde_json::from_str(json).unwrap();
        assert_eq!(m.datatype().unwrap(), DataType::Ci16Le);
        assert_eq!(m.global.extra.get("vendor:thing"), Some(&Value::from(7)));
        let back: SigmfMeta = serde_json::from_str(&serde_json::to_string(&m).unwrap()).unwrap();
        assert_eq!(back, m);
        assert!(!m.is_expired(u64::MAX).unwrap());
    }
}
