//! Reads a vehicle's **own** flight logs into one time-aligned link table (plan 14,
//! stage A week 6) and converts it into the events `link-health` consumes.
//!
//! Supported inputs (see `README.md` for what is verified and what is not):
//!
//! | Format | Module | What is read |
//! |---|---|---|
//! | PX4 ULog (`.ulg`) | [`ulog`] | `input_rc`, `radio_status`, `sensor_gps` / `vehicle_gps_position`, `satellite_info` |
//! | ArduPilot DataFlash (`.bin`) | [`dataflash`] | `RSSI`, `RAD`, `GPS`, `UBX1` |
//! | MAVLink telemetry log (`.tlog`) | [`tlog`] | `RADIO_STATUS`, `RC_CHANNELS(_RAW)`, `GPS_RAW_INT`, `GPS_STATUS`, `GNSS_INTEGRITY`, sequence-number loss |
//! | EdgeTX/OpenTX telemetry CSV | [`edgetx`] | ExpressLRS/Crossfire `1RSS 2RSS RQly RSNR TRSS TQly TSNR`, `Sats` |
//! | Raw CRSF byte stream | [`crsf`] | `LINK_STATISTICS` frames (decoder only, no time base) |
//!
//! Every input is untrusted: parsers never panic, never index out of bounds, cap the
//! input size and the number of records, and stop with a warning on corrupt data,
//! keeping what was read up to that point. Nothing here transmits anything.

#![deny(
    clippy::indexing_slicing,
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic
)]

pub mod convert;
pub mod crsf;
pub mod dataflash;
pub mod edgetx;
mod read;
pub mod table;
pub mod tlog;
pub mod ulog;

pub use convert::{ConvertOptions, ConvertStats, run_link_health, to_events};
pub use table::{
    AlignedRow, GnssSample, LinkSample, LinkTable, LogFormat, Record, RecordData, TableBuilder,
};

use std::io::Read;
use std::path::Path;

/// Resource caps applied while parsing. Defaults suit flight logs of a few hours.
#[derive(Clone, Debug, PartialEq)]
pub struct Limits {
    /// Largest input accepted, bytes.
    pub max_input_bytes: u64,
    /// Most link/GNSS records kept; parsing stops (with a warning) beyond this.
    pub max_records: usize,
    /// Most format/message definitions accepted (ULog `F`, DataFlash `FMT`).
    pub max_formats: usize,
    /// Most flattened fields in one ULog format.
    pub max_fields_per_format: usize,
    /// Most warnings kept (further ones are counted only).
    pub max_warnings: usize,
    /// Most rows produced by [`LinkTable::aligned`].
    pub max_aligned_rows: usize,
}

impl Default for Limits {
    fn default() -> Self {
        Self {
            max_input_bytes: 1 << 30,
            max_records: 4_000_000,
            max_formats: 4096,
            max_fields_per_format: 1024,
            max_warnings: 64,
            max_aligned_rows: 500_000,
        }
    }
}

/// Errors that stop ingestion before any record could be read.
#[derive(Debug, thiserror::Error)]
pub enum IngestError {
    #[error("input is {size} bytes, above the {max}-byte limit")]
    TooLarge { size: u64, max: u64 },
    #[error("input format not recognised")]
    UnknownFormat,
    #[error("bad {format} header: {reason}")]
    BadHeader {
        format: &'static str,
        reason: &'static str,
    },
    #[error("{0}")]
    Unsupported(&'static str),
    #[error("reading the log: {0}")]
    Io(#[from] std::io::Error),
}

/// Guess the format from the first bytes. `None` when nothing matches.
pub fn detect(b: &[u8]) -> Option<LogFormat> {
    if b.starts_with(&ulog::MAGIC) {
        return Some(LogFormat::ULog);
    }
    if b.starts_with(&[dataflash::HEAD1, dataflash::HEAD2, dataflash::FMT_TYPE]) {
        return Some(LogFormat::DataFlash);
    }
    let head = b.get(..b.len().min(64)).unwrap_or_default();
    if head.starts_with(b"Date,Time") || head.starts_with(b"\xEF\xBB\xBFDate,Time") {
        return Some(LogFormat::EdgeTxCsv);
    }
    if tlog::looks_like_tlog(b) {
        return Some(LogFormat::Tlog);
    }
    None
}

/// Parse a whole log held in memory. `format` overrides detection.
pub fn ingest_bytes(
    b: &[u8],
    format: Option<LogFormat>,
    lim: &Limits,
) -> Result<LinkTable, IngestError> {
    let len = b.len() as u64;
    if len > lim.max_input_bytes {
        return Err(IngestError::TooLarge {
            size: len,
            max: lim.max_input_bytes,
        });
    }
    let format = format
        .or_else(|| detect(b))
        .ok_or(IngestError::UnknownFormat)?;
    let mut out = TableBuilder::new(format, lim.clone());
    match format {
        LogFormat::ULog => ulog::parse(b, &mut out)?,
        LogFormat::DataFlash => dataflash::parse(b, &mut out),
        LogFormat::Tlog => tlog::parse(b, &mut out),
        LogFormat::EdgeTxCsv => edgetx::parse(b, &mut out),
    }
    Ok(out.finish())
}

/// Read a log file (at most `lim.max_input_bytes`) and parse it.
pub fn ingest_file(
    path: &Path,
    format: Option<LogFormat>,
    lim: &Limits,
) -> Result<LinkTable, IngestError> {
    let f = std::fs::File::open(path)?;
    let size = f.metadata()?.len();
    if size > lim.max_input_bytes {
        return Err(IngestError::TooLarge {
            size,
            max: lim.max_input_bytes,
        });
    }
    let mut buf = Vec::new();
    // The metadata length can change under us; the `take` keeps the cap regardless.
    f.take(lim.max_input_bytes.saturating_add(1))
        .read_to_end(&mut buf)?;
    ingest_bytes(&buf, format, lim)
}
