//! Live SDR receive via SoapySDR (feature `soapy`).
//!
//! **R4: receive only.** This module opens an RX stream and nothing else. It
//! never calls the SoapySDR transmit API and does not re-export the
//! `soapysdr` crate or its `Device`, so callers cannot reach the TX API
//! through `sdr-source`. The workspace `clippy.toml` additionally denies
//! `soapysdr::Device::tx_stream*`. On field hardware, also disable TX in
//! hardware where the radio supports it (HackRF Pro).
//!
//! TODO(phase1): PPS-disciplined timestamps (now: host clock at read time),
//! retune with settling, gain tables per device, `rtl-sdr-rs` backend.

use std::time::{SystemTime, UNIX_EPOCH};

use num_complex::Complex32;
use soapysdr::{Device, Direction, ErrorCode, RxStream};

use crate::error::{Result, SourceError};
use crate::{IqBlock, IqSource, SourceInfo, SourceKind, sample_offset_ns};

/// Gain setting for [`SoapyRxSource::open`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Gain {
    /// Hardware AGC, if the device has one.
    Auto,
    /// Overall gain in dB.
    Manual(f64),
}

/// Parameters for opening a receiver.
#[derive(Debug, Clone, PartialEq)]
pub struct SoapyRxConfig {
    /// SoapySDR device args, e.g. `"driver=rtlsdr"` or `"driver=hackrf"`.
    pub args: String,
    pub channel: usize,
    pub center_hz: u64,
    pub sample_rate: f64,
    pub gain: Gain,
    /// Per-read timeout, microseconds.
    pub timeout_us: i64,
}

impl SoapyRxConfig {
    pub fn new(args: impl Into<String>, center_hz: u64, sample_rate: f64) -> Self {
        Self {
            args: args.into(),
            channel: 0,
            center_hz,
            sample_rate,
            gain: Gain::Auto,
            timeout_us: 1_000_000,
        }
    }
}

fn dev_err(e: soapysdr::Error) -> SourceError {
    SourceError::Device(e.to_string())
}

/// A live SoapySDR receive stream.
pub struct SoapyRxSource {
    cfg: SoapyRxConfig,
    // Field order matters: the stream must drop before the device.
    stream: RxStream<Complex32>,
    _device: Device,
    /// Samples lost to overflows since open.
    overflows: u64,
}

impl std::fmt::Debug for SoapyRxSource {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("SoapyRxSource")
            .field("cfg", &self.cfg)
            .field("overflows", &self.overflows)
            .finish_non_exhaustive()
    }
}

impl SoapyRxSource {
    /// Open the device, tune, and activate an RX stream.
    pub fn open(cfg: SoapyRxConfig) -> Result<Self> {
        if !(cfg.sample_rate.is_finite() && cfg.sample_rate > 0.0) {
            return Err(SourceError::Config(format!(
                "invalid sample rate {}",
                cfg.sample_rate
            )));
        }
        let dev = Device::new(cfg.args.as_str()).map_err(dev_err)?;
        let ch = cfg.channel;
        dev.set_sample_rate(Direction::Rx, ch, cfg.sample_rate)
            .map_err(dev_err)?;
        dev.set_frequency(Direction::Rx, ch, cfg.center_hz as f64, ())
            .map_err(dev_err)?;
        match cfg.gain {
            Gain::Auto => {
                if dev.has_gain_mode(Direction::Rx, ch).map_err(dev_err)? {
                    dev.set_gain_mode(Direction::Rx, ch, true)
                        .map_err(dev_err)?;
                }
            }
            Gain::Manual(db) => {
                if dev.has_gain_mode(Direction::Rx, ch).map_err(dev_err)? {
                    dev.set_gain_mode(Direction::Rx, ch, false)
                        .map_err(dev_err)?;
                }
                dev.set_gain(Direction::Rx, ch, db).map_err(dev_err)?;
            }
        }
        let mut stream = dev.rx_stream::<Complex32>(&[ch]).map_err(dev_err)?;
        stream.activate(None).map_err(dev_err)?;
        Ok(Self {
            cfg,
            stream,
            _device: dev,
            overflows: 0,
        })
    }

    /// Number of overflow events reported by the driver since open.
    pub fn overflows(&self) -> u64 {
        self.overflows
    }
}

impl IqSource for SoapyRxSource {
    fn info(&self) -> SourceInfo {
        SourceInfo {
            kind: SourceKind::LiveRx,
            center_hz: self.cfg.center_hz,
            sample_rate: self.cfg.sample_rate,
            datatype: None,
            total_samples: None,
            description: format!("soapysdr rx {} ch{}", self.cfg.args, self.cfg.channel),
        }
    }

    fn next_block(&mut self, n: usize) -> Result<Option<IqBlock>> {
        if n == 0 {
            return Ok(None);
        }
        let mut buf = vec![Complex32::new(0.0, 0.0); n];
        let mut got = 0;
        while got < n {
            match self
                .stream
                .read(&mut [&mut buf[got..]], self.cfg.timeout_us)
            {
                Ok(k) => got += k,
                Err(e) if e.code == ErrorCode::Overflow => {
                    // Dropped samples: end the block here so timestamps stay honest.
                    self.overflows += 1;
                    if got > 0 {
                        break;
                    }
                }
                Err(e) if e.code == ErrorCode::Timeout && got > 0 => break,
                Err(e) => return Err(dev_err(e)),
            }
        }
        buf.truncate(got);
        // Host-clock timestamp of the first sample (TODO(phase1): PPS/hardware time).
        let now_ns = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_nanos() as u64)
            .unwrap_or(0);
        let t0_ns = now_ns.saturating_sub(sample_offset_ns(got as u64, self.cfg.sample_rate));
        Ok(Some(IqBlock {
            center_hz: self.cfg.center_hz,
            sample_rate: self.cfg.sample_rate,
            t0_ns,
            samples: buf,
        }))
    }
}

impl Drop for SoapyRxSource {
    fn drop(&mut self) {
        let _ = self.stream.deactivate(None);
    }
}
