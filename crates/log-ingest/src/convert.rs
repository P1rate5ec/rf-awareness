//! Conversion of the link table into the events `link-health` consumes
//! (`Event::LinkTelemetry`, `Event::GnssStatus`), and a helper that runs the engine.
//!
//! `LinkTelemetry` and `GnssStatus` have no "unknown" for some fields that logs often
//! lack. This module fills them as follows and counts every fill in [`ConvertStats`]:
//!
//! - no link quality and no packet counters: the sample is **skipped** (LQ carries half
//!   of the link score; inventing it would hide degradation);
//! - no RSSI in dBm: `fallback_rssi_dbm` (a constant, so it adds no trend);
//! - no SNR: `fallback_snr_db` (default 12 dB, the top of link-health's SNR ramp, so
//!   the SNR term is neutral rather than penalising);
//! - no GNSS fix field: the sample is skipped;
//! - no C/N0: `fallback_cn0_dbhz` (default 40 dB-Hz, neutral for the same reason);
//! - no HDOP: `fallback_hdop` (default 1.0); no jamming or noise indicator: 0, which
//!   link-health treats as "no indication".

use crate::table::{LinkTable, RecordData};
use link_health::{Config, Engine};
use rfn_types::{Band, Event, GeoPoint, GnssFix, GnssStatus, LinkKind, LinkTelemetry, NodeId};

/// How to label and complete the samples.
#[derive(Clone, Debug, PartialEq)]
pub struct ConvertOptions {
    /// Vehicle name (truncated to 20 bytes).
    pub vehicle: String,
    /// Band and centre frequency of each link; logs do not record them.
    pub control_band: Band,
    pub control_center_hz: u64,
    pub telemetry_band: Band,
    pub telemetry_center_hz: u64,
    pub video_band: Band,
    pub video_center_hz: u64,
    /// Overrides the table's own log-time to Unix-time offset.
    pub unix_offset_us: Option<i64>,
    pub fallback_rssi_dbm: i16,
    pub fallback_snr_db: f32,
    pub fallback_cn0_dbhz: f32,
    pub fallback_hdop: f32,
    /// GNSS positions older than this are not attached to link samples.
    pub max_position_age_us: u64,
}

impl Default for ConvertOptions {
    fn default() -> Self {
        Self {
            vehicle: "vehicle".into(),
            control_band: Band::Other,
            control_center_hz: 0,
            telemetry_band: Band::Other,
            telemetry_center_hz: 0,
            video_band: Band::Other,
            video_center_hz: 0,
            unix_offset_us: None,
            fallback_rssi_dbm: -60,
            fallback_snr_db: 12.0,
            fallback_cn0_dbhz: 40.0,
            fallback_hdop: 1.0,
            max_position_age_us: 5_000_000,
        }
    }
}

/// What the conversion did.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct ConvertStats {
    pub link_events: usize,
    pub gnss_events: usize,
    pub link_skipped_no_lq: usize,
    pub gnss_skipped_no_fix: usize,
    pub rssi_filled: usize,
    pub snr_filled: usize,
    pub cn0_filled: usize,
    pub hdop_filled: usize,
    /// Times are real Unix times (false: time since boot, starting at 1970).
    pub unix_time: bool,
}

fn vehicle_name(s: &str) -> heapless::String<20> {
    let mut out = heapless::String::new();
    for c in s.chars() {
        if out.push(c).is_err() {
            break;
        }
    }
    out
}

fn clamp_i16(v: f32) -> i16 {
    v.round().clamp(f32::from(i16::MIN), f32::from(i16::MAX)) as i16
}

/// Scale packet counters into `u16`, keeping their ratio.
fn packets(exp: Option<u32>, lost: Option<u32>) -> (u16, u16) {
    match (exp, lost) {
        (Some(e), Some(l)) if e > 0 => {
            let l = l.min(e);
            if e <= u32::from(u16::MAX) {
                (e as u16, l as u16)
            } else {
                let k = f64::from(u16::MAX) / f64::from(e);
                (u16::MAX, (f64::from(l) * k).round() as u16)
            }
        }
        _ => (0, 0),
    }
}

/// Convert the table into time-stamped events (Unix ns) in time order.
pub fn to_events(table: &LinkTable, opts: &ConvertOptions) -> (Vec<(u64, Event)>, ConvertStats) {
    let mut st = ConvertStats::default();
    let off = opts.unix_offset_us.or(table.utc_offset_us);
    st.unix_time = off.is_some();
    let off = i128::from(off.unwrap_or(0));
    let vehicle = vehicle_name(&opts.vehicle);
    let mut out = Vec::new();
    let mut last_pos: Option<(u64, GeoPoint)> = None;
    let mut last_t: [Option<u64>; 3] = [None; 3];
    for r in &table.records {
        let unix_us = (i128::from(r.t_us) + off).max(0);
        let t_ns = u64::try_from(unix_us.saturating_mul(1000)).unwrap_or(u64::MAX);
        match &r.data {
            RecordData::Gnss(g) => {
                if let Some(p) = &g.position {
                    last_pos = Some((r.t_us, *p));
                }
                let Some(fix) = g.fix else {
                    st.gnss_skipped_no_fix += 1;
                    continue;
                };
                let cn0 = g.cn0_dbhz.unwrap_or_else(|| {
                    st.cn0_filled += 1;
                    opts.fallback_cn0_dbhz
                });
                let hdop = g.hdop.unwrap_or_else(|| {
                    st.hdop_filled += 1;
                    opts.fallback_hdop
                });
                let ev = GnssStatus {
                    vehicle: vehicle.clone(),
                    fix,
                    sats_used: g.sats_used.unwrap_or(0),
                    hdop_x100: (hdop * 100.0).round().clamp(0.0, 65535.0) as u16,
                    cn0_cdbhz: (cn0 * 10.0).round().clamp(0.0, 65535.0) as u16,
                    noise_per_ms: g.noise_per_ms.unwrap_or(0),
                    jamming_indicator: g.jamming_indicator.unwrap_or(0),
                    position: g.position.filter(|_| fix != GnssFix::None),
                };
                st.gnss_events += 1;
                out.push((t_ns, Event::GnssStatus(ev)));
            }
            RecordData::Link { kind, sample } => {
                let Some(lq) = sample.lq_or_derived() else {
                    st.link_skipped_no_lq += 1;
                    continue;
                };
                let (band, center_hz, slot) = match kind {
                    LinkKind::Control => (opts.control_band, opts.control_center_hz, 0),
                    LinkKind::Telemetry => (opts.telemetry_band, opts.telemetry_center_hz, 1),
                    LinkKind::Video => (opts.video_band, opts.video_center_hz, 2),
                };
                let window_ms = last_t.get(slot).copied().flatten().map_or(0, |p| {
                    (r.t_us.saturating_sub(p) / 1000).min(u64::from(u32::MAX))
                }) as u32;
                if let Some(s) = last_t.get_mut(slot) {
                    *s = Some(r.t_us);
                }
                let rssi = sample.rssi_dbm.map(clamp_i16).unwrap_or_else(|| {
                    st.rssi_filled += 1;
                    opts.fallback_rssi_dbm
                });
                let snr = sample.snr_db.unwrap_or_else(|| {
                    st.snr_filled += 1;
                    opts.fallback_snr_db
                });
                let (exp, lost) = packets(sample.packets_expected, sample.packets_lost);
                let position = last_pos
                    .as_ref()
                    .filter(|(t, _)| r.t_us.saturating_sub(*t) <= opts.max_position_age_us)
                    .map(|(_, p)| *p);
                let ev = LinkTelemetry {
                    vehicle: vehicle.clone(),
                    link: *kind,
                    band,
                    center_hz,
                    rssi_dbm: rssi,
                    snr_cdb: clamp_i16(snr * 10.0),
                    lq_pct: lq.round().clamp(0.0, 100.0) as u8,
                    tx_power_dbm: 0,
                    window_ms,
                    packets_expected: exp,
                    packets_lost: lost,
                    failsafe: sample.failsafe.unwrap_or(false),
                    position,
                };
                st.link_events += 1;
                out.push((t_ns, Event::LinkTelemetry(ev)));
            }
        }
    }
    (out, st)
}

/// Feed the table through a fresh `link-health` engine (no sensor nodes: logs only).
pub fn run_link_health(
    table: &LinkTable,
    opts: &ConvertOptions,
    cfg: Config,
) -> (Engine, ConvertStats) {
    let (events, st) = to_events(table, opts);
    let mut engine = Engine::new(cfg, Vec::new());
    let node = NodeId([0; 16]);
    for (t, ev) in &events {
        engine.ingest(node, *t, ev);
    }
    (engine, st)
}
