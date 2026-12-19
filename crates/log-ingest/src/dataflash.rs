//! ArduPilot DataFlash (`.bin`) reader.
//!
//! Every message is `0xA3 0x95 <type>` followed by a body whose layout was declared by
//! an earlier `FMT` message (type 128: `type u8, length u8, name char[4],
//! format char[16], columns char[64]`; `length` includes the 3-byte header). Format
//! characters follow ArduPilot `LogStructure.h`. Bytes that are not a known message
//! start are skipped one at a time until the next header (counted as skipped).
//!
//! Messages read:
//! - `RSSI` (control link): `RXRSSI` (0 to 1, receiver scale) and `RXLQ` (percent,
//!   newer firmware; for CRSF/ELRS receivers this is the link-statistics LQ).
//! - `RAD` (telemetry link, SiK radio): `RSSI`, `RemRSSI`, `Noise`, `RemNoise`.
//! - `GPS` (instance 0): `Status`, `NSats`, `HDop`, `Lat`, `Lng`, `Alt`, and
//!   `GWk`/`GMS` for the Unix-time offset.
//! - `UBX1` (instance 0, u-blox): `noisePerMS`, `jamInd`.

use crate::read::{
    cstr, f32_le, f64_le, gps_to_unix_us, i8_at, i16_le, i32_le, i64_le, in_range, slice, u8_at,
    u16_le, u32_le, u64_le,
};
use crate::table::{GnssSample, LinkSample, RecordData, TableBuilder};
use rfn_types::{GeoPoint, GnssFix, LinkKind};

pub const HEAD1: u8 = 0xA3;
pub const HEAD2: u8 = 0x95;
pub const FMT_TYPE: u8 = 0x80;
const FMT_LEN: usize = 89;

#[derive(Clone, Debug)]
struct Col {
    name: String,
    ch: u8,
    off: usize,
}

#[derive(Clone, Debug)]
struct Fmt {
    name: String,
    len: usize,
    cols: Vec<Col>,
}

impl Fmt {
    fn col(&self, name: &str) -> Option<&Col> {
        self.cols.iter().find(|c| c.name == name)
    }
    /// Value of a column with the format's scaling applied (`c C e E` are x100).
    /// `L` (lat/lng) is returned in degrees x 1e7.
    fn get(&self, body: &[u8], name: &str) -> Option<f64> {
        let c = self.col(name)?;
        let b = body;
        let o = c.off;
        Some(match c.ch {
            b'b' => f64::from(i8_at(b, o)?),
            b'B' | b'M' => f64::from(u8_at(b, o)?),
            b'h' => f64::from(i16_le(b, o)?),
            b'H' => f64::from(u16_le(b, o)?),
            b'i' | b'L' => f64::from(i32_le(b, o)?),
            b'I' => f64::from(u32_le(b, o)?),
            b'f' => f64::from(f32_le(b, o)?),
            b'd' => f64_le(b, o)?,
            b'c' => f64::from(i16_le(b, o)?) / 100.0,
            b'C' => f64::from(u16_le(b, o)?) / 100.0,
            b'e' => f64::from(i32_le(b, o)?) / 100.0,
            b'E' => f64::from(u32_le(b, o)?) / 100.0,
            b'q' => i64_le(b, o)? as f64,
            b'Q' => u64_le(b, o)? as f64,
            _ => return None,
        })
    }
    fn time_us(&self, body: &[u8]) -> Option<u64> {
        if let Some(c) = self.col("TimeUS") {
            return match c.ch {
                b'Q' => u64_le(body, c.off),
                b'I' => u32_le(body, c.off).map(u64::from),
                _ => None,
            };
        }
        let ms = self.get(body, "TimeMS")?;
        (ms >= 0.0).then(|| (ms as u64).saturating_mul(1000))
    }
}

fn char_size(c: u8) -> Option<usize> {
    Some(match c {
        b'b' | b'B' | b'M' => 1,
        b'h' | b'H' | b'c' | b'C' => 2,
        b'i' | b'I' | b'f' | b'e' | b'E' | b'L' | b'n' => 4,
        b'd' | b'q' | b'Q' => 8,
        b'N' => 16,
        b'Z' | b'a' => 64,
        _ => return None,
    })
}

/// Parse an FMT body (after the 3-byte header).
fn parse_fmt(body: &[u8]) -> Option<(u8, Fmt)> {
    let ty = u8_at(body, 0)?;
    let len = usize::from(u8_at(body, 1)?);
    let name = cstr(slice(body, 2, 4)?);
    let format = cstr(slice(body, 6, 16)?);
    let cols_text = cstr(slice(body, 22, 64)?);
    if len < 3 || name.is_empty() {
        return None;
    }
    let names: Vec<&str> = cols_text.split(',').collect();
    let mut cols = Vec::new();
    let mut off = 0usize;
    for (i, ch) in format.bytes().enumerate() {
        let sz = char_size(ch)?;
        cols.push(Col {
            name: names
                .get(i)
                .map_or_else(String::new, |s| s.trim().to_string()),
            ch,
            off,
        });
        off = off.checked_add(sz)?;
    }
    // A body longer than the declared length cannot be decoded consistently.
    if off.checked_add(3)? != len {
        return None;
    }
    Some((ty, Fmt { name, len, cols }))
}

/// Parse a DataFlash log into `out`. Never fails: corrupt data is skipped or ends the
/// parse with a warning.
pub fn parse(b: &[u8], out: &mut TableBuilder) {
    // Index by message type; 256 possible types.
    let mut fmts: Vec<Option<Fmt>> = vec![None; 256];
    let mut n_fmts = 0usize;
    let mut pos = 0usize;
    let mut skipped_run = 0usize;
    while pos < b.len() {
        if out.full() {
            break;
        }
        let (Some(h1), Some(h2), Some(ty)) = (
            u8_at(b, pos),
            u8_at(b, pos.saturating_add(1)),
            u8_at(b, pos.saturating_add(2)),
        ) else {
            out.skipped(b.len().saturating_sub(pos));
            break;
        };
        if h1 != HEAD1 || h2 != HEAD2 {
            pos = pos.saturating_add(1);
            skipped_run = skipped_run.saturating_add(1);
            continue;
        }
        let len = if ty == FMT_TYPE {
            FMT_LEN
        } else {
            match fmts.get(usize::from(ty)).and_then(|f| f.as_ref()) {
                Some(f) => f.len,
                None => {
                    // Unknown type: treat as noise and resynchronise.
                    pos = pos.saturating_add(1);
                    skipped_run = skipped_run.saturating_add(1);
                    continue;
                }
            }
        };
        let Some(body) = slice(b, pos.saturating_add(3), len.saturating_sub(3)) else {
            out.truncate("DataFlash: last message cut off at end of file");
            out.skipped(b.len().saturating_sub(pos));
            break;
        };
        if skipped_run > 0 {
            out.skipped(skipped_run);
            skipped_run = 0;
        }
        pos = pos.saturating_add(len);
        out.message();
        if ty == FMT_TYPE {
            match parse_fmt(body) {
                Some((t, f)) if t != FMT_TYPE => {
                    if n_fmts >= out.limits().max_formats {
                        continue;
                    }
                    if let Some(slot) = fmts.get_mut(usize::from(t)) {
                        if slot.is_none() {
                            n_fmts = n_fmts.saturating_add(1);
                        }
                        *slot = Some(f);
                    }
                }
                Some(_) => {}
                None => out.warn("DataFlash: unreadable FMT message ignored"),
            }
            continue;
        }
        if let Some(Some(f)) = fmts.get(usize::from(ty)) {
            on_msg(f, body, out);
        }
    }
    if skipped_run > 0 {
        out.skipped(skipped_run);
    }
}

fn instance0(f: &Fmt, body: &[u8]) -> bool {
    match f.get(body, "I").or_else(|| f.get(body, "Instance")) {
        Some(i) => i == 0.0,
        None => true,
    }
}

fn on_msg(f: &Fmt, body: &[u8], out: &mut TableBuilder) {
    let Some(t) = f.time_us(body) else { return };
    match f.name.as_str() {
        "RSSI" => {
            let s = LinkSample {
                rssi_pct: f
                    .get(body, "RXRSSI")
                    .and_then(|v| in_range(v, 0.0, 1.0))
                    .map(|v| (v * 100.0) as f32),
                lq_pct: f
                    .get(body, "RXLQ")
                    .and_then(|v| in_range(v, 0.0, 100.0))
                    .map(|v| v as f32),
                ..LinkSample::default()
            };
            if s.rssi_pct.is_some() || s.lq_pct.is_some() {
                out.push(
                    t,
                    "RSSI",
                    RecordData::Link {
                        kind: LinkKind::Control,
                        sample: s,
                    },
                    false,
                );
            }
        }
        "RAD" => {
            let u = |n: &str| {
                f.get(body, n)
                    .and_then(|v| in_range(v, 0.0, 254.0))
                    .map(|v| v as u8)
            };
            let s = crate::ulog::sik_sample(u("RSSI"), u("RemRSSI"), u("Noise"), u("RemNoise"));
            if s.is_empty() {
                return;
            }
            out.push(
                t,
                "RAD",
                RecordData::Link {
                    kind: LinkKind::Telemetry,
                    sample: s,
                },
                false,
            );
        }
        "GPS" if instance0(f, body) => {
            let status = f.get(body, "Status");
            let fix = status.map(|s| match s as i64 {
                i64::MIN..=1 => GnssFix::None,
                2 => GnssFix::Fix2d,
                _ => GnssFix::Fix3d,
            });
            let lat = f.get(body, "Lat").unwrap_or(0.0);
            let lon = f.get(body, "Lng").unwrap_or(0.0);
            let alt = f.get(body, "Alt");
            let position = (fix.is_some_and(|x| x != GnssFix::None)
                && lat.abs() <= 90e7
                && lon.abs() <= 180e7
                && !(lat == 0.0 && lon == 0.0))
                .then(|| GeoPoint {
                    lat_e7: lat as i32,
                    lon_e7: lon as i32,
                    alt_dm: alt
                        .and_then(|a| in_range(a, -1e5, 1e5))
                        .map(|a| (a * 10.0) as i32),
                });
            if fix == Some(GnssFix::Fix3d)
                && let (Some(wk), Some(ms)) = (f.get(body, "GWk"), f.get(body, "GMS"))
                && let Some(unix) = gps_to_unix_us(wk.max(0.0) as u32, ms.max(0.0) as u32)
            {
                out.set_utc_offset(unix, t);
            }
            let g = GnssSample {
                fix,
                sats_used: f
                    .get(body, "NSats")
                    .and_then(|v| in_range(v, 0.0, 255.0))
                    .map(|v| v as u8),
                hdop: f
                    .get(body, "HDop")
                    .and_then(|v| in_range(v, 0.0, 99.0))
                    .map(|v| v as f32),
                position,
                ..GnssSample::default()
            };
            out.push(t, "GPS", RecordData::Gnss(g), false);
        }
        "UBX1" if instance0(f, body) => {
            let g = GnssSample {
                noise_per_ms: f
                    .get(body, "noisePerMS")
                    .and_then(|v| in_range(v, 0.0, 65535.0))
                    .map(|v| v as u16),
                jamming_indicator: f
                    .get(body, "jamInd")
                    .and_then(|v| in_range(v, 0.0, 255.0))
                    .map(|v| v as u8),
                ..GnssSample::default()
            };
            out.push(t, "UBX1", RecordData::Gnss(g), true);
        }
        _ => {}
    }
}
