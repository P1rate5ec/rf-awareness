//! The common link table: one record type for every log format, and a sample-and-hold
//! resampling onto a fixed time grid.

use crate::Limits;
use rfn_types::{GeoPoint, GnssFix, LinkKind};
use std::fmt::Write as _;

/// Input log format.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LogFormat {
    /// PX4 ULog (`.ulg`).
    ULog,
    /// ArduPilot DataFlash binary log (`.bin`).
    DataFlash,
    /// MAVLink telemetry log (`.tlog`): 8-byte big-endian Unix µs + one MAVLink frame.
    Tlog,
    /// EdgeTX/OpenTX SD-card telemetry CSV (ExpressLRS/Crossfire sensors).
    EdgeTxCsv,
}

impl LogFormat {
    pub fn name(self) -> &'static str {
        match self {
            LogFormat::ULog => "PX4 ULog",
            LogFormat::DataFlash => "ArduPilot DataFlash",
            LogFormat::Tlog => "MAVLink tlog",
            LogFormat::EdgeTxCsv => "EdgeTX telemetry CSV",
        }
    }

    /// Parse a command-line name: `ulog`, `bin`/`dataflash`, `tlog`, `edgetx`/`csv`.
    pub fn from_name(s: &str) -> Option<Self> {
        match s.to_ascii_lowercase().as_str() {
            "ulog" | "ulg" | "px4" => Some(LogFormat::ULog),
            "bin" | "dataflash" | "ardupilot" => Some(LogFormat::DataFlash),
            "tlog" | "mavlink" => Some(LogFormat::Tlog),
            "edgetx" | "opentx" | "csv" | "elrs" => Some(LogFormat::EdgeTxCsv),
            _ => None,
        }
    }
}

/// One link sample. Every field is optional: logs report different subsets.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct LinkSample {
    /// Received signal strength, dBm.
    pub rssi_dbm: Option<f32>,
    /// RSSI as 0 to 100 % when the log has no dBm value (receiver-specific scale).
    pub rssi_pct: Option<f32>,
    /// Link quality, 0 to 100 % of expected packets received.
    pub lq_pct: Option<f32>,
    /// Signal-to-noise ratio, dB.
    pub snr_db: Option<f32>,
    /// Noise level, dBm.
    pub noise_dbm: Option<f32>,
    /// Packets expected and lost in the window since the previous sample.
    pub packets_expected: Option<u32>,
    pub packets_lost: Option<u32>,
    /// Receiver failsafe / signal lost flag.
    pub failsafe: Option<bool>,
}

impl LinkSample {
    /// Packet loss in the window, percent.
    pub fn loss_pct(&self) -> Option<f32> {
        match (self.packets_expected, self.packets_lost) {
            (Some(e), Some(l)) if e > 0 => Some(l.min(e) as f32 / e as f32 * 100.0),
            _ => None,
        }
    }

    /// True when no field is set.
    pub fn is_empty(&self) -> bool {
        *self == LinkSample::default()
    }

    /// Link quality as logged, else derived from the packet counters.
    pub fn lq_or_derived(&self) -> Option<f32> {
        self.lq_pct.or_else(|| self.loss_pct().map(|l| 100.0 - l))
    }

    fn fill_missing(&mut self, o: &LinkSample) {
        fill(&mut self.rssi_dbm, o.rssi_dbm);
        fill(&mut self.rssi_pct, o.rssi_pct);
        fill(&mut self.lq_pct, o.lq_pct);
        fill(&mut self.snr_db, o.snr_db);
        fill(&mut self.noise_dbm, o.noise_dbm);
        if self.packets_expected.is_none() && self.packets_lost.is_none() {
            self.packets_expected = o.packets_expected;
            self.packets_lost = o.packets_lost;
        }
        fill(&mut self.failsafe, o.failsafe);
    }
}

/// One GNSS receiver sample.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct GnssSample {
    pub fix: Option<GnssFix>,
    /// Satellites used (MAVLink `GPS_RAW_INT` only reports satellites *visible*).
    pub sats_used: Option<u8>,
    pub hdop: Option<f32>,
    /// Mean C/N0 of used satellites, dB-Hz.
    pub cn0_dbhz: Option<f32>,
    /// Receiver interference indicator 0..=255 (u-blox `jamInd` style).
    pub jamming_indicator: Option<u8>,
    /// MAVLink `GPS_JAMMING_STATE` / PX4 `jamming_state`: 0 unknown, 1 ok,
    /// 2 mitigated, 3 detected.
    pub jamming_state: Option<u8>,
    /// MAVLink `GPS_SPOOFING_STATE` / PX4 `spoofing_state`, same coding.
    pub spoofing_state: Option<u8>,
    /// Receiver noise indicator (u-blox `noisePerMS` style).
    pub noise_per_ms: Option<u16>,
    pub position: Option<GeoPoint>,
}

impl GnssSample {
    fn fill_missing(&mut self, o: &GnssSample) {
        fill(&mut self.fix, o.fix);
        fill(&mut self.sats_used, o.sats_used);
        fill(&mut self.hdop, o.hdop);
        fill(&mut self.cn0_dbhz, o.cn0_dbhz);
        fill(&mut self.jamming_indicator, o.jamming_indicator);
        fill(&mut self.jamming_state, o.jamming_state);
        fill(&mut self.spoofing_state, o.spoofing_state);
        fill(&mut self.noise_per_ms, o.noise_per_ms);
        if self.position.is_none() {
            self.position = o.position;
        }
    }
}

fn fill<T: Copy>(dst: &mut Option<T>, src: Option<T>) {
    if dst.is_none() {
        *dst = src;
    }
}

/// What a record holds.
#[derive(Clone, Debug, PartialEq)]
pub enum RecordData {
    Link { kind: LinkKind, sample: LinkSample },
    Gnss(GnssSample),
}

impl RecordData {
    fn channel(&self) -> Channel {
        match self {
            RecordData::Link { kind, .. } => Channel::Link(*kind),
            RecordData::Gnss(_) => Channel::Gnss,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Channel {
    Link(LinkKind),
    Gnss,
}

/// One timed record of the table.
#[derive(Clone, Debug, PartialEq)]
pub struct Record {
    /// Log time, µs: since boot for ULog and DataFlash, Unix time for tlog and CSV.
    /// [`LinkTable::utc_offset_us`] maps it to Unix time when known.
    pub t_us: u64,
    /// Log message the record came from, e.g. `input_rc` or `RADIO_STATUS`.
    pub source: &'static str,
    pub data: RecordData,
}

/// Everything read from one log.
#[derive(Clone, Debug, PartialEq)]
pub struct LinkTable {
    pub format: LogFormat,
    /// Records in time order. Partial messages (for example satellite C/N0, receiver
    /// jamming state or tlog sequence-number loss) are already merged into the main
    /// sample of their channel.
    pub records: Vec<Record>,
    /// Unix µs = `t_us + utc_offset_us`, when the log carries a clock (GPS time or
    /// Unix timestamps).
    pub utc_offset_us: Option<i64>,
    pub warnings: Vec<String>,
    /// Warnings dropped after `Limits::max_warnings`.
    pub warnings_dropped: usize,
    /// Parsing stopped early (corrupt data or a limit).
    pub truncated: bool,
    /// Bytes skipped while resynchronising on corrupt data.
    pub skipped_bytes: u64,
    /// Log messages decoded (all types, including ones not used).
    pub messages: u64,
    limits: Limits,
}

/// Collects records while a parser runs.
#[derive(Debug)]
pub struct TableBuilder {
    format: LogFormat,
    recs: Vec<(Record, bool)>,
    utc_offset_us: Option<i64>,
    warnings: Vec<String>,
    warnings_dropped: usize,
    truncated: bool,
    skipped_bytes: u64,
    messages: u64,
    limits: Limits,
}

/// Partial (aux) records older than this are not merged into a main sample.
const MAX_AUX_AGE_US: u64 = 2_000_000;

impl TableBuilder {
    pub fn new(format: LogFormat, limits: Limits) -> Self {
        Self {
            format,
            recs: Vec::new(),
            utc_offset_us: None,
            warnings: Vec::new(),
            warnings_dropped: 0,
            truncated: false,
            skipped_bytes: 0,
            messages: 0,
            limits,
        }
    }

    pub fn limits(&self) -> &Limits {
        &self.limits
    }

    /// Add a record. `aux` marks a partial sample that only completes the main samples
    /// of its channel (it becomes a main sample if the channel has none). Returns
    /// `false` once the record limit is reached; the parser should stop.
    pub fn push(&mut self, t_us: u64, source: &'static str, data: RecordData, aux: bool) -> bool {
        if self.recs.len() >= self.limits.max_records {
            if !self.truncated {
                self.truncated = true;
                self.warn(format!(
                    "record limit {} reached; rest of the log ignored",
                    self.limits.max_records
                ));
            }
            return false;
        }
        self.recs.push((Record { t_us, source, data }, aux));
        true
    }

    pub fn full(&self) -> bool {
        self.recs.len() >= self.limits.max_records
    }

    pub fn warn(&mut self, msg: impl Into<String>) {
        if self.warnings.len() < self.limits.max_warnings {
            self.warnings.push(msg.into());
        } else {
            self.warnings_dropped = self.warnings_dropped.saturating_add(1);
        }
    }

    /// Mark the parse as stopped early.
    pub fn truncate(&mut self, why: impl Into<String>) {
        self.truncated = true;
        self.warn(why);
    }

    pub fn skipped(&mut self, n: usize) {
        self.skipped_bytes = self.skipped_bytes.saturating_add(n as u64);
    }

    pub fn message(&mut self) {
        self.messages = self.messages.saturating_add(1);
    }

    /// Set the log-time to Unix-time offset; the first call wins.
    pub fn set_utc_offset(&mut self, unix_us: u64, log_us: u64) {
        if self.utc_offset_us.is_none() {
            let off = i128::from(unix_us) - i128::from(log_us);
            self.utc_offset_us = i64::try_from(off).ok();
        }
    }

    /// Sort, merge partial samples into main samples and return the table.
    pub fn finish(mut self) -> LinkTable {
        if self.skipped_bytes > 0 {
            let n = self.skipped_bytes;
            self.warn(format!("{n} bytes skipped as unreadable"));
        }
        let mut recs = std::mem::take(&mut self.recs);
        // At equal times partial samples go first so they complete the main sample.
        recs.sort_by_key(|(r, aux)| (r.t_us, !*aux));
        let mut with_main: Vec<Channel> = recs
            .iter()
            .filter(|(_, aux)| !aux)
            .map(|(r, _)| r.data.channel())
            .collect();
        with_main.sort();
        with_main.dedup();
        // Latest partial sample per channel and source.
        let mut carry: Vec<(Channel, &'static str, u64, RecordData)> = Vec::new();
        let mut out = Vec::with_capacity(recs.len());
        for (mut r, aux) in recs {
            let ch = r.data.channel();
            if aux && with_main.contains(&ch) {
                carry.retain(|(c, src, _, _)| !(*c == ch && *src == r.source));
                carry.push((ch, r.source, r.t_us, r.data));
                continue;
            }
            for (_, _, t, d) in carry.iter().filter(|(c, _, _, _)| *c == ch) {
                if r.t_us.saturating_sub(*t) > MAX_AUX_AGE_US {
                    continue;
                }
                match (&mut r.data, d) {
                    (RecordData::Link { sample, .. }, RecordData::Link { sample: o, .. }) => {
                        sample.fill_missing(o)
                    }
                    (RecordData::Gnss(g), RecordData::Gnss(o)) => g.fill_missing(o),
                    _ => {}
                }
            }
            out.push(r);
        }
        LinkTable {
            format: self.format,
            records: out,
            utc_offset_us: self.utc_offset_us,
            warnings: self.warnings,
            warnings_dropped: self.warnings_dropped,
            truncated: self.truncated,
            skipped_bytes: self.skipped_bytes,
            messages: self.messages,
            limits: self.limits,
        }
    }
}

/// One row of the resampled table: the latest sample of each channel no older than the
/// hold time.
#[derive(Clone, Debug, PartialEq)]
pub struct AlignedRow {
    pub t_us: u64,
    pub control: Option<LinkSample>,
    pub telemetry: Option<LinkSample>,
    pub video: Option<LinkSample>,
    pub gnss: Option<GnssSample>,
}

impl LinkTable {
    /// First and last record time.
    pub fn span_us(&self) -> Option<(u64, u64)> {
        Some((self.records.first()?.t_us, self.records.last()?.t_us))
    }

    /// Unix µs of a log time, when the log carries a clock.
    pub fn unix_us(&self, t_us: u64) -> Option<u64> {
        let v = i128::from(t_us) + i128::from(self.utc_offset_us?);
        u64::try_from(v).ok()
    }

    /// Number of records per channel: (control, telemetry, video, gnss).
    pub fn counts(&self) -> (usize, usize, usize, usize) {
        let mut c = (0, 0, 0, 0);
        for r in &self.records {
            match &r.data {
                RecordData::Link {
                    kind: LinkKind::Control,
                    ..
                } => c.0 += 1,
                RecordData::Link {
                    kind: LinkKind::Telemetry,
                    ..
                } => c.1 += 1,
                RecordData::Link {
                    kind: LinkKind::Video,
                    ..
                } => c.2 += 1,
                RecordData::Gnss(_) => c.3 += 1,
            }
        }
        c
    }

    /// Resample onto a grid of `step_us` from the first to the last record, holding each
    /// channel's latest sample for at most `hold_us`. The step is widened if the grid
    /// would exceed `Limits::max_aligned_rows`.
    pub fn aligned(&self, step_us: u64, hold_us: u64) -> Vec<AlignedRow> {
        let Some((t0, t1)) = self.span_us() else {
            return Vec::new();
        };
        let span = t1.saturating_sub(t0);
        let max_rows = self.limits.max_aligned_rows.max(1) as u64;
        let step = step_us.max(1).max(span / max_rows + 1);
        let mut rows = Vec::new();
        let mut last: [Option<(u64, &RecordData)>; 4] = [None; 4];
        let mut it = self.records.iter().peekable();
        let mut t = t0;
        loop {
            while let Some(r) = it.next_if(|r| r.t_us <= t) {
                let i = match &r.data {
                    RecordData::Link {
                        kind: LinkKind::Control,
                        ..
                    } => 0,
                    RecordData::Link {
                        kind: LinkKind::Telemetry,
                        ..
                    } => 1,
                    RecordData::Link {
                        kind: LinkKind::Video,
                        ..
                    } => 2,
                    RecordData::Gnss(_) => 3,
                };
                if let Some(slot) = last.get_mut(i) {
                    *slot = Some((r.t_us, &r.data));
                }
            }
            let fresh = |i: usize| {
                last.get(i)
                    .copied()
                    .flatten()
                    .filter(|(ts, _)| t.saturating_sub(*ts) <= hold_us)
                    .map(|(_, d)| d)
            };
            let link = |i: usize| match fresh(i) {
                Some(RecordData::Link { sample, .. }) => Some(sample.clone()),
                _ => None,
            };
            let gnss = match fresh(3) {
                Some(RecordData::Gnss(g)) => Some(g.clone()),
                _ => None,
            };
            rows.push(AlignedRow {
                t_us: t,
                control: link(0),
                telemetry: link(1),
                video: link(2),
                gnss,
            });
            if t >= t1 {
                break;
            }
            t = t.saturating_add(step).min(t1);
        }
        rows
    }
}

impl AlignedRow {
    /// Column names matching [`AlignedRow::csv_line`].
    pub fn csv_header() -> &'static str {
        "t_s,ctl_rssi_dbm,ctl_rssi_pct,ctl_lq_pct,ctl_snr_db,ctl_loss_pct,ctl_failsafe,\
tlm_rssi_dbm,tlm_lq_pct,tlm_snr_db,tlm_noise_dbm,tlm_loss_pct,\
gnss_fix,gnss_sats,gnss_hdop,gnss_cn0_dbhz,gnss_jam_ind,gnss_jam_state,gnss_spoof_state,gnss_noise_per_ms,lat,lon"
    }

    /// One CSV line; `t0_us` is subtracted from the time.
    pub fn csv_line(&self, t0_us: u64) -> String {
        fn o<T: std::fmt::Display>(s: &mut String, v: Option<T>) {
            s.push(',');
            if let Some(v) = v {
                let _ = write!(s, "{v}");
            }
        }
        let mut s = format!("{:.3}", self.t_us.saturating_sub(t0_us) as f64 / 1e6);
        let c = self.control.as_ref();
        o(&mut s, c.and_then(|c| c.rssi_dbm));
        o(&mut s, c.and_then(|c| c.rssi_pct));
        o(&mut s, c.and_then(|c| c.lq_or_derived()));
        o(&mut s, c.and_then(|c| c.snr_db));
        o(&mut s, c.and_then(|c| c.loss_pct()));
        o(&mut s, c.and_then(|c| c.failsafe).map(u8::from));
        let m = self.telemetry.as_ref();
        o(&mut s, m.and_then(|c| c.rssi_dbm));
        o(&mut s, m.and_then(|c| c.lq_or_derived()));
        o(&mut s, m.and_then(|c| c.snr_db));
        o(&mut s, m.and_then(|c| c.noise_dbm));
        o(&mut s, m.and_then(|c| c.loss_pct()));
        let g = self.gnss.as_ref();
        o(
            &mut s,
            g.and_then(|g| g.fix).map(|f| match f {
                GnssFix::None => "none",
                GnssFix::Fix2d => "2d",
                GnssFix::Fix3d => "3d",
            }),
        );
        o(&mut s, g.and_then(|g| g.sats_used));
        o(&mut s, g.and_then(|g| g.hdop));
        o(&mut s, g.and_then(|g| g.cn0_dbhz));
        o(&mut s, g.and_then(|g| g.jamming_indicator));
        o(&mut s, g.and_then(|g| g.jamming_state));
        o(&mut s, g.and_then(|g| g.spoofing_state));
        o(&mut s, g.and_then(|g| g.noise_per_ms));
        let p = g.and_then(|g| g.position.as_ref());
        o(&mut s, p.map(|p| f64::from(p.lat_e7) / 1e7));
        o(&mut s, p.map(|p| f64::from(p.lon_e7) / 1e7));
        s
    }
}
