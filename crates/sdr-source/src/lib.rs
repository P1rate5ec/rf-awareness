//! Receive-only IQ source abstraction for the RF awareness hub.
//!
//! Everything that produces complex baseband samples implements [`IqSource`]:
//!
//! * [`sigmf::SigmfReader`]: SigMF recordings (`.sigmf-meta` + `.sigmf-data`).
//! * [`raw::RawFileSource`]: raw interleaved files (RTL-SDR `cu8` dumps, public datasets).
//! * [`synthetic::SyntheticSource`]: deterministic, seeded test scenarios.
//! * `soapy::SoapyRxSource` (feature `soapy`): live SDR **receive** streams.
//!
//! # Legal lines enforced here
//!
//! * **R4 never transmit.** This crate wraps receive streams only. No function
//!   accepts IQ destined for a device; synthetic IQ lives in memory or in files.
//!   The SoapySDR TX API is neither called nor re-exported.
//! * **R7 raw IQ is research data.** Writing raw IQ captured from a real receiver
//!   requires a [`policy::CapturePermit`], which only [`policy::CapturePolicy`]
//!   hands out for the drone ISM bands and GNSS L1. Captures carry a 72 h expiry
//!   (`rfn:expires` in the SigMF metadata); [`retention::purge_expired`] deletes
//!   expired captures.
//! * **R1 metadata only.** Nothing here demodulates anything.

pub mod datatype;
pub mod error;
pub mod policy;
pub mod raw;
pub mod retention;
pub mod sigmf;
#[cfg(feature = "soapy")]
pub mod soapy;
pub mod synthetic;
mod timefmt;

pub use num_complex::Complex32;

pub use datatype::DataType;
pub use error::{Result, SourceError};
pub use policy::{CapturePermit, CapturePolicy, PolicyError};
pub use raw::{RawFileSource, RawParams};
pub use retention::{PurgeReport, purge_expired};
pub use sigmf::{SigmfMeta, SigmfReader, SigmfWriter};
pub use synthetic::{Component, SyntheticConfig, SyntheticSource};

/// A block of contiguous complex baseband samples.
///
/// Field names and types are shared with the DSP crate (which defines an
/// identical struct); keep them in sync.
#[derive(Debug, Clone, PartialEq)]
pub struct IqBlock {
    /// RF centre frequency of the samples, in Hz.
    pub center_hz: u64,
    /// Complex sample rate, in samples per second.
    pub sample_rate: f64,
    /// Time of the first sample, nanoseconds since the Unix epoch (UTC).
    pub t0_ns: u64,
    /// The samples, scaled so that full scale is roughly magnitude 1.0.
    pub samples: Vec<Complex32>,
}

/// What kind of source produced the samples.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SourceKind {
    /// Replay of a SigMF recording.
    SigmfFile,
    /// Replay of a raw interleaved IQ file.
    RawFile,
    /// Deterministic synthetic scenario (no real RF involved).
    Synthetic,
    /// Live receiver (SoapySDR RX stream).
    LiveRx,
}

/// Static description of a source.
#[derive(Debug, Clone, PartialEq)]
pub struct SourceInfo {
    pub kind: SourceKind,
    /// Centre frequency of the first (or current) segment, Hz.
    pub center_hz: u64,
    /// Complex sample rate, samples per second.
    pub sample_rate: f64,
    /// On-disk sample format, for file sources.
    pub datatype: Option<DataType>,
    /// Total number of samples, when known.
    pub total_samples: Option<u64>,
    /// Free-form description (file path, device args, scenario name).
    pub description: String,
}

/// A receive-only source of IQ samples.
pub trait IqSource {
    /// Describe the source.
    fn info(&self) -> SourceInfo;

    /// Return up to `n` samples. Returns `Ok(None)` at end of stream.
    ///
    /// Blocks may be shorter than `n` (end of file, or a SigMF capture-segment
    /// boundary where the centre frequency changes); they are never empty.
    fn next_block(&mut self, n: usize) -> Result<Option<IqBlock>>;
}

impl<S: IqSource + ?Sized> IqSource for Box<S> {
    fn info(&self) -> SourceInfo {
        (**self).info()
    }
    fn next_block(&mut self, n: usize) -> Result<Option<IqBlock>> {
        (**self).next_block(n)
    }
}

/// Nanosecond offset of sample `index` at `sample_rate`.
pub(crate) fn sample_offset_ns(index: u64, sample_rate: f64) -> u64 {
    // f64 keeps ~1 ns precision for ~100 days at 20 MS/s; good enough for replay.
    ((index as f64) * 1e9 / sample_rate).round() as u64
}
