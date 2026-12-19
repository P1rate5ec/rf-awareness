//! MAVLink telemetry log (`.tlog`) reader, as written by QGroundControl, Mission
//! Planner and MAVProxy: each record is a big-endian `u64` Unix time in µs followed by
//! one MAVLink v1 (`0xFE`) or v2 (`0xFD`) frame.
//!
//! Frames are checked against the MAVLink X.25 CRC with the message's `CRC_EXTRA` for
//! the messages decoded here; other message ids are accepted structurally when their
//! timestamp is plausible (they are only used for sequence-number loss). MAVLink 2
//! trailing-zero truncation is undone by zero-extending the payload. A byte that does
//! not start a valid record is skipped (counted as skipped).
//!
//! Decoded (field offsets from the MAVLink XML wire order, checked in the tests
//! against the `mavlink` crate):
//! - `RADIO_STATUS` (109, telemetry link, SiK units): worse of local and remote RSSI/SNR.
//! - Sequence numbers of the vehicle's own frames: lost/expected packets per second on
//!   the telemetry downlink, merged into the telemetry samples.
//! - `RC_CHANNELS` (65) / `RC_CHANNELS_RAW` (35) `rssi` (control link, 0 to 254 scale
//!   shown as percent; 255 = unknown).
//! - `GPS_RAW_INT` (24): fix, satellites **visible**, HDOP (`eph`), position.
//! - `GPS_STATUS` (25): mean `satellite_snr` of used satellites as C/N0.
//! - `GNSS_INTEGRITY` (441, development dialect): `jamming_state`, `spoofing_state`.

use crate::read::{i32_le, slice, u8_at, u16_le, u64_be};
use crate::table::{GnssSample, LinkSample, RecordData, TableBuilder};
use rfn_types::{GeoPoint, GnssFix, LinkKind};

const STX_V1: u8 = 0xFE;
const STX_V2: u8 = 0xFD;
/// Frames whose time jumps more than this from the previous accepted frame are only
/// accepted if their CRC can be checked.
const MAX_JUMP_US: u64 = 24 * 3600 * 1_000_000;
/// Window for sequence-number loss.
const LOSS_WINDOW_US: u64 = 1_000_000;
/// 2000-01-01 and 2100-01-01 in Unix µs: bounds of a plausible tlog timestamp.
const MIN_UNIX_US: u64 = 946_684_800_000_000;
const MAX_UNIX_US: u64 = 4_102_444_800_000_000;

pub const MSG_HEARTBEAT: u32 = 0;
pub const MSG_GPS_RAW_INT: u32 = 24;
pub const MSG_GPS_STATUS: u32 = 25;
pub const MSG_RC_CHANNELS_RAW: u32 = 35;
pub const MSG_RC_CHANNELS: u32 = 65;
pub const MSG_RADIO_STATUS: u32 = 109;
pub const MSG_GNSS_INTEGRITY: u32 = 441;

/// `CRC_EXTRA` of the messages decoded here (from the MAVLink XML; see tests).
pub fn crc_extra(msg_id: u32) -> Option<u8> {
    Some(match msg_id {
        MSG_HEARTBEAT => 50,
        MSG_GPS_RAW_INT => 24,
        MSG_GPS_STATUS => 23,
        MSG_RC_CHANNELS_RAW => 244,
        MSG_RC_CHANNELS => 118,
        MSG_RADIO_STATUS => 185,
        MSG_GNSS_INTEGRITY => 169,
        _ => return None,
    })
}

/// MAVLink X.25 (CRC-16/MCRF4XX) accumulate.
pub fn crc_accumulate(crc: u16, data: &[u8]) -> u16 {
    data.iter().fold(crc, |crc, &b| {
        let mut t = b ^ (crc & 0xFF) as u8;
        t ^= t << 4;
        let t = u16::from(t);
        (crc >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4)
    })
}

/// One decoded frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FrameHeader {
    pub sys: u8,
    pub comp: u8,
    pub seq: u8,
    pub msg_id: u32,
    /// Total frame length in bytes, including checksum and signature.
    pub frame_len: usize,
    /// Whether the CRC was checked (known message) and matched.
    pub crc_checked: bool,
}

/// Parse one MAVLink frame at the start of `b`. Returns the header and the payload
/// zero-extended to 255 bytes. `None` if the bytes are not a valid frame (bad start
/// byte, cut off, unknown incompatibility flag or CRC mismatch).
pub fn parse_frame(b: &[u8]) -> Option<(FrameHeader, [u8; 255])> {
    let stx = u8_at(b, 0)?;
    let len = usize::from(u8_at(b, 1)?);
    let (hdr_len, seq, sys, comp, msg_id, sig_len) = match stx {
        STX_V1 => (
            6usize,
            u8_at(b, 2)?,
            u8_at(b, 3)?,
            u8_at(b, 4)?,
            u32::from(u8_at(b, 5)?),
            0usize,
        ),
        STX_V2 => {
            let incompat = u8_at(b, 2)?;
            if incompat & !1 != 0 {
                return None;
            }
            let id = u32::from(u8_at(b, 7)?)
                | (u32::from(u8_at(b, 8)?) << 8)
                | (u32::from(u8_at(b, 9)?) << 16);
            (
                10usize,
                u8_at(b, 4)?,
                u8_at(b, 5)?,
                u8_at(b, 6)?,
                id,
                if incompat & 1 != 0 { 13 } else { 0 },
            )
        }
        _ => return None,
    };
    let body_end = hdr_len.checked_add(len)?;
    let frame_len = body_end.checked_add(2)?.checked_add(sig_len)?;
    if b.len() < frame_len {
        return None;
    }
    let payload = slice(b, hdr_len, len)?;
    let crc_rx = u16_le(b, body_end)?;
    let crc_checked = match crc_extra(msg_id) {
        Some(extra) => {
            let c = crc_accumulate(0xFFFF, slice(b, 1, body_end.checked_sub(1)?)?);
            let c = crc_accumulate(c, &[extra]);
            if c != crc_rx {
                return None;
            }
            true
        }
        None => false,
    };
    let mut p = [0u8; 255];
    if let Some(dst) = p.get_mut(..payload.len()) {
        dst.copy_from_slice(payload);
    }
    Some((
        FrameHeader {
            sys,
            comp,
            seq,
            msg_id,
            frame_len,
            crc_checked,
        },
        p,
    ))
}

/// True if `b` starts with a plausible tlog record.
pub fn looks_like_tlog(b: &[u8]) -> bool {
    let Some(t) = u64_be(b, 0) else { return false };
    (MIN_UNIX_US..MAX_UNIX_US).contains(&t) && b.get(8..).and_then(parse_frame).is_some()
}

struct Loss {
    vehicle_sys: Option<u8>,
    last_seq: Vec<(u8, u8)>,
    win_start: Option<u64>,
    expected: u32,
    lost: u32,
}

impl Loss {
    fn frame(&mut self, t: u64, h: &FrameHeader, out: &mut TableBuilder) {
        if Some(h.sys) != self.vehicle_sys {
            return;
        }
        let start = *self.win_start.get_or_insert(t);
        if t.saturating_sub(start) >= LOSS_WINDOW_US {
            self.flush(t, out);
            self.win_start = Some(t);
        }
        match self.last_seq.iter_mut().find(|(c, _)| *c == h.comp) {
            Some((_, last)) => {
                let d = h.seq.wrapping_sub(*last);
                if d != 0 {
                    self.expected = self.expected.saturating_add(u32::from(d));
                    self.lost = self.lost.saturating_add(u32::from(d - 1));
                    *last = h.seq;
                }
            }
            None => {
                if self.last_seq.len() < 256 {
                    self.last_seq.push((h.comp, h.seq));
                }
                self.expected = self.expected.saturating_add(1);
            }
        }
    }
    fn flush(&mut self, t: u64, out: &mut TableBuilder) {
        if self.expected > 0 {
            let s = LinkSample {
                packets_expected: Some(self.expected),
                packets_lost: Some(self.lost.min(self.expected)),
                ..LinkSample::default()
            };
            out.push(
                t,
                "mavlink sequence",
                RecordData::Link {
                    kind: LinkKind::Telemetry,
                    sample: s,
                },
                true,
            );
        }
        self.expected = 0;
        self.lost = 0;
    }
}

/// Parse a tlog into `out`. Never fails.
pub fn parse(b: &[u8], out: &mut TableBuilder) {
    let mut pos = 0usize;
    let mut last_t: Option<u64> = None;
    let mut skipped_run = 0usize;
    let mut loss = Loss {
        vehicle_sys: None,
        last_seq: Vec::new(),
        win_start: None,
        expected: 0,
        lost: 0,
    };
    while pos < b.len() {
        if out.full() {
            break;
        }
        let rec = u64_be(b, pos).and_then(|t| {
            let (h, p) = parse_frame(b.get(pos.checked_add(8)?..)?)?;
            let plausible = (MIN_UNIX_US..MAX_UNIX_US).contains(&t)
                && last_t.is_none_or(|l| t.abs_diff(l) <= MAX_JUMP_US);
            (h.crc_checked || plausible).then_some((t, h, p))
        });
        let Some((t, h, p)) = rec else {
            if b.len().saturating_sub(pos) < 8 + 8 {
                out.skipped(b.len().saturating_sub(pos));
                break;
            }
            pos = pos.saturating_add(1);
            skipped_run = skipped_run.saturating_add(1);
            continue;
        };
        if skipped_run > 0 {
            out.skipped(skipped_run);
            skipped_run = 0;
        }
        pos = pos.saturating_add(8).saturating_add(h.frame_len);
        out.message();
        if (MIN_UNIX_US..MAX_UNIX_US).contains(&t) {
            last_t = Some(t);
        }
        on_frame(t, &h, &p, &mut loss, out);
    }
    if skipped_run > 0 {
        out.skipped(skipped_run);
    }
    if let Some(t) = last_t {
        loss.flush(t, out);
    }
    out.set_utc_offset(0, 0);
}

fn on_frame(t: u64, h: &FrameHeader, p: &[u8; 255], loss: &mut Loss, out: &mut TableBuilder) {
    let u8f = |o: usize| u8_at(p, o).unwrap_or(0);
    let u16f = |o: usize| u16_le(p, o).unwrap_or(0);
    match h.msg_id {
        MSG_HEARTBEAT if h.crc_checked => {
            // type 6 = GCS; autopilot 8 = INVALID (not a flight controller).
            let mav_type = u8f(4);
            let autopilot = u8f(5);
            if loss.vehicle_sys.is_none() && mav_type != 6 && autopilot != 8 && h.sys != 255 {
                loss.vehicle_sys = Some(h.sys);
            }
        }
        MSG_RADIO_STATUS if h.crc_checked => {
            let v = |o: usize| Some(u8f(o)).filter(|&x| x != 255);
            let s = crate::ulog::sik_sample(v(4), v(5), v(7), v(8));
            if !s.is_empty() {
                out.push(
                    t,
                    "RADIO_STATUS",
                    RecordData::Link {
                        kind: LinkKind::Telemetry,
                        sample: s,
                    },
                    false,
                );
            }
        }
        MSG_RC_CHANNELS | MSG_RC_CHANNELS_RAW if h.crc_checked => {
            let off = if h.msg_id == MSG_RC_CHANNELS { 41 } else { 21 };
            let rssi = u8f(off);
            if rssi != 255 {
                let s = LinkSample {
                    rssi_pct: Some(f32::from(rssi) / 254.0 * 100.0),
                    ..LinkSample::default()
                };
                let src = if h.msg_id == MSG_RC_CHANNELS {
                    "RC_CHANNELS"
                } else {
                    "RC_CHANNELS_RAW"
                };
                out.push(
                    t,
                    src,
                    RecordData::Link {
                        kind: LinkKind::Control,
                        sample: s,
                    },
                    false,
                );
            }
        }
        MSG_GPS_RAW_INT if h.crc_checked => {
            let fix_type = u8f(28);
            let fix = match fix_type {
                0 | 1 => GnssFix::None,
                2 => GnssFix::Fix2d,
                _ => GnssFix::Fix3d,
            };
            let lat = i32_le(p, 8).unwrap_or(0);
            let lon = i32_le(p, 12).unwrap_or(0);
            let alt_mm = i32_le(p, 16).unwrap_or(0);
            let eph = u16f(20);
            let sats = u8f(29);
            let position = (fix != GnssFix::None
                && !(lat == 0 && lon == 0)
                && lat.unsigned_abs() <= 900_000_000
                && lon.unsigned_abs() <= 1_800_000_000)
                .then_some(GeoPoint {
                    lat_e7: lat,
                    lon_e7: lon,
                    alt_dm: Some(alt_mm / 100),
                });
            let g = GnssSample {
                fix: Some(fix),
                sats_used: (sats != 255).then_some(sats),
                hdop: (eph != u16::MAX).then(|| f32::from(eph) / 100.0),
                position,
                ..GnssSample::default()
            };
            out.push(t, "GPS_RAW_INT", RecordData::Gnss(g), false);
        }
        MSG_GPS_STATUS if h.crc_checked => {
            let n = usize::from(u8f(0)).min(20);
            let vals: Vec<f32> = (0..n)
                .filter(|&i| u8f(21 + i) != 0 && u8f(81 + i) > 0)
                .map(|i| f32::from(u8f(81 + i)))
                .collect();
            if !vals.is_empty() {
                let g = GnssSample {
                    cn0_dbhz: Some(vals.iter().sum::<f32>() / vals.len() as f32),
                    ..GnssSample::default()
                };
                out.push(t, "GPS_STATUS", RecordData::Gnss(g), true);
            }
        }
        MSG_GNSS_INTEGRITY if h.crc_checked && u8f(8) == 0 => {
            let g = GnssSample {
                jamming_state: Some(u8f(10)),
                spoofing_state: Some(u8f(11)),
                ..GnssSample::default()
            };
            out.push(t, "GNSS_INTEGRITY", RecordData::Gnss(g), true);
        }
        _ => {}
    }
    loss.frame(t, h, out);
}
