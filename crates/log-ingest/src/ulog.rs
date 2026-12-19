//! PX4 ULog reader (spec: docs.px4.io, "ULog File Format", version 1).
//!
//! Layout: a 16-byte header (7-byte magic, version, start timestamp), then messages of
//! `u16 msg_size, u8 msg_type, payload[msg_size]`. Formats (`F`) define topic layouts
//! as text (`name:type field;type field;...`, nested types and `type[n]` arrays
//! allowed); subscriptions (`A`) map a `msg_id` to a topic; data (`D`) carries
//! `u16 msg_id` and the topic bytes, which start with `uint64_t timestamp` (µs since
//! boot). Unknown message types are skipped by size, as the spec requires; bytes that
//! are not a valid message start make the reader search for the next sync (`S`) magic.
//!
//! Topics read (fields looked up by name, any numeric type, so older and newer PX4
//! releases both work):
//! - `input_rc` (control link): `rssi_dbm`, `link_quality`, `rssi` (percent),
//!   `rc_lost`/`rc_failsafe`, `rc_lost_frame_count`/`rc_total_frame_count` deltas.
//! - `radio_status` (telemetry link, SiK units): `rssi`, `remote_rssi`, `noise`,
//!   `remote_noise`.
//! - `sensor_gps` or `vehicle_gps_position` (instance 0): fix, satellites used, HDOP,
//!   position, `noise_per_ms`, `jamming_indicator`, `jamming_state`, `spoofing_state`,
//!   `time_utc_usec` (sets the Unix-time offset).
//! - `satellite_info`: mean `snr` of used satellites as C/N0.

use crate::IngestError;
use crate::read::{
    f32_le, f64_le, i8_at, i16_le, i32_le, i64_le, slice, u8_at, u16_le, u32_le, u64_le,
};
use crate::table::{GnssSample, LinkSample, RecordData, TableBuilder};
use rfn_types::{GeoPoint, GnssFix, LinkKind};
use std::collections::HashMap;

/// File magic: "ULog" then 0x01 0x12 0x35.
pub const MAGIC: [u8; 7] = [0x55, 0x4c, 0x6f, 0x67, 0x01, 0x12, 0x35];
/// Payload of a sync (`S`) message.
pub const SYNC_MAGIC: [u8; 8] = [0x2F, 0x73, 0x13, 0x20, 0x25, 0x0C, 0xBB, 0x12];
const HEADER_LEN: usize = 16;
/// Deepest nesting of format types followed.
const MAX_NESTING: usize = 8;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Prim {
    I8,
    U8,
    I16,
    U16,
    I32,
    U32,
    I64,
    U64,
    F32,
    F64,
    Bool,
    Char,
}

impl Prim {
    fn parse(s: &str) -> Option<Prim> {
        Some(match s {
            "int8_t" => Prim::I8,
            "uint8_t" => Prim::U8,
            "int16_t" => Prim::I16,
            "uint16_t" => Prim::U16,
            "int32_t" => Prim::I32,
            "uint32_t" => Prim::U32,
            "int64_t" => Prim::I64,
            "uint64_t" => Prim::U64,
            "float" => Prim::F32,
            "double" => Prim::F64,
            "bool" => Prim::Bool,
            "char" => Prim::Char,
            _ => return None,
        })
    }
    fn size(self) -> usize {
        match self {
            Prim::I8 | Prim::U8 | Prim::Bool | Prim::Char => 1,
            Prim::I16 | Prim::U16 => 2,
            Prim::I32 | Prim::U32 | Prim::F32 => 4,
            Prim::I64 | Prim::U64 | Prim::F64 => 8,
        }
    }
    fn read(self, b: &[u8], off: usize) -> Option<f64> {
        Some(match self {
            Prim::I8 => f64::from(i8_at(b, off)?),
            Prim::U8 | Prim::Char => f64::from(u8_at(b, off)?),
            Prim::Bool => f64::from(u8::from(u8_at(b, off)? != 0)),
            Prim::I16 => f64::from(i16_le(b, off)?),
            Prim::U16 => f64::from(u16_le(b, off)?),
            Prim::I32 => f64::from(i32_le(b, off)?),
            Prim::U32 => f64::from(u32_le(b, off)?),
            Prim::I64 => i64_le(b, off)? as f64,
            Prim::U64 => u64_le(b, off)? as f64,
            Prim::F32 => f64::from(f32_le(b, off)?),
            Prim::F64 => f64_le(b, off)?,
        })
    }
}

/// A field as written in a format definition.
#[derive(Clone, Debug)]
struct RawField {
    ty: String,
    count: usize,
    name: String,
}

/// A primitive field at a fixed offset in a topic (nested names joined with '.').
#[derive(Clone, Debug)]
struct Loc {
    name: String,
    prim: Prim,
    off: usize,
    count: usize,
}

#[derive(Clone, Debug, Default)]
struct Layout {
    fields: Vec<Loc>,
}

impl Layout {
    fn find(&self, name: &str) -> Option<&Loc> {
        self.fields.iter().find(|f| f.name == name)
    }
    /// First element of a named field.
    fn get(&self, b: &[u8], name: &str) -> Option<f64> {
        let f = self.find(name)?;
        f.prim.read(b, f.off)
    }
    fn get_u64(&self, b: &[u8], name: &str) -> Option<u64> {
        let f = self.find(name)?;
        match f.prim {
            Prim::U64 => u64_le(b, f.off),
            p => {
                let v = p.read(b, f.off)?;
                (v.is_finite() && v >= 0.0).then_some(v as u64)
            }
        }
    }
    /// Elements `0..count` of a named array field (missing tail elements are skipped).
    fn array(&self, b: &[u8], name: &str) -> Vec<f64> {
        let Some(f) = self.find(name) else {
            return Vec::new();
        };
        (0..f.count)
            .map_while(|i| {
                f.prim
                    .read(b, f.off.checked_add(i.checked_mul(f.prim.size())?)?)
            })
            .collect()
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Topic {
    InputRc,
    RadioStatus,
    Gps,
    SatelliteInfo,
}

impl Topic {
    fn from_name(s: &str) -> Option<Topic> {
        Some(match s {
            "input_rc" => Topic::InputRc,
            // PX4 before v1.9 logged SiK radio values in `telemetry_status`.
            "radio_status" | "telemetry_status" => Topic::RadioStatus,
            "sensor_gps" | "vehicle_gps_position" => Topic::Gps,
            "satellite_info" => Topic::SatelliteInfo,
            _ => return None,
        })
    }
}

struct Sub {
    topic: Topic,
    multi_id: u8,
    layout: Layout,
}

/// Per-topic state for deltas.
#[derive(Default)]
struct State {
    rc_frames: Option<(u16, u16)>,
    gps_topic: Option<&'static str>,
    legacy_telemetry: bool,
}

struct Parser<'o> {
    out: &'o mut TableBuilder,
    formats: HashMap<String, Vec<RawField>>,
    subs: HashMap<u16, Sub>,
    st: State,
}

/// Parse a ULog file into `out`. Errors only when the header is unusable.
pub fn parse(b: &[u8], out: &mut TableBuilder) -> Result<(), IngestError> {
    if !b.starts_with(&MAGIC) {
        return Err(IngestError::BadHeader {
            format: "ULog",
            reason: "magic bytes missing",
        });
    }
    if b.len() < HEADER_LEN {
        return Err(IngestError::BadHeader {
            format: "ULog",
            reason: "header truncated",
        });
    }
    let mut p = Parser {
        out,
        formats: HashMap::new(),
        subs: HashMap::new(),
        st: State::default(),
    };
    p.run(b)
}

impl Parser<'_> {
    fn run(&mut self, b: &[u8]) -> Result<(), IngestError> {
        let mut pos = HEADER_LEN;
        let mut first = true;
        // Offsets where appended data starts (flag DATA_APPENDED); a message that runs
        // across one was cut when the log stopped and is dropped.
        let mut boundaries: Vec<usize> = Vec::new();
        while pos < b.len() {
            if self.out.full() {
                break;
            }
            let next_bd = boundaries.iter().copied().find(|&o| o > pos);
            if let Some(bd) = next_bd
                && pos.saturating_add(3) > bd
            {
                self.out.skipped(bd.saturating_sub(pos));
                pos = bd;
                continue;
            }
            let (Some(size), Some(ty)) = (u16_le(b, pos), u8_at(b, pos.saturating_add(2))) else {
                self.out
                    .truncate("ULog: message header cut off at end of file");
                break;
            };
            let start = pos.saturating_add(3);
            let size = usize::from(size);
            if !is_known_type(ty) {
                // Not a message start: corrupt data. Resume after the next sync magic.
                match find(b, start, &SYNC_MAGIC) {
                    Some(k) => {
                        self.out.skipped(k.saturating_sub(pos));
                        pos = k.saturating_add(SYNC_MAGIC.len());
                        continue;
                    }
                    None => {
                        self.out.skipped(b.len().saturating_sub(pos));
                        self.out
                            .truncate("ULog: corrupt data with no later sync marker; rest ignored");
                        break;
                    }
                }
            }
            if let Some(bd) = next_bd
                && start.saturating_add(size) > bd
            {
                self.out
                    .warn("ULog: message cut at the start of appended data; dropped");
                self.out.skipped(bd.saturating_sub(pos));
                pos = bd;
                continue;
            }
            let Some(m) = slice(b, start, size) else {
                self.out
                    .truncate("ULog: last message cut off at end of file");
                break;
            };
            pos = start.saturating_add(size);
            self.out.message();
            if first && ty == b'B' {
                check_flags(m)?;
                boundaries = (0..3)
                    .filter_map(|i| u64_le(m, 16 + 8 * i))
                    .filter_map(|o| usize::try_from(o).ok())
                    .filter(|&o| o > pos && o <= b.len())
                    .collect();
                boundaries.sort_unstable();
            }
            first = false;
            match ty {
                b'F' => self.on_format(m),
                b'A' => self.on_add(m),
                b'R' => {
                    if let Some(id) = u16_le(m, 0) {
                        self.subs.remove(&id);
                    }
                }
                b'D' => self.on_data(m),
                b'O' => {
                    let ms = u16_le(m, 0).unwrap_or(0);
                    self.out.warn(format!("ULog: logger dropout of {ms} ms"));
                }
                _ => {}
            }
        }
        Ok(())
    }

    fn on_format(&mut self, m: &[u8]) {
        if self.formats.len() >= self.out.limits().max_formats {
            self.out
                .warn("ULog: format limit reached; further formats ignored");
            return;
        }
        let text = String::from_utf8_lossy(m);
        let Some((name, rest)) = text.split_once(':') else {
            self.out.warn("ULog: format without ':' ignored");
            return;
        };
        let mut fields = Vec::new();
        for f in rest.split(';') {
            let f = f.trim();
            if f.is_empty() {
                continue;
            }
            let Some((ty, fname)) = f.split_once(' ') else {
                self.out
                    .warn(format!("ULog: bad field '{f}' in format {name}"));
                return;
            };
            let (ty, count) = match ty.split_once('[') {
                Some((t, n)) => {
                    let Some(n) = n.strip_suffix(']').and_then(|n| n.parse::<usize>().ok()) else {
                        self.out.warn(format!("ULog: bad array in format {name}"));
                        return;
                    };
                    (t, n)
                }
                None => (ty, 1),
            };
            if fields.len() >= self.out.limits().max_fields_per_format {
                self.out
                    .warn(format!("ULog: format {name} has too many fields"));
                return;
            }
            fields.push(RawField {
                ty: ty.to_string(),
                count,
                name: fname.trim().to_string(),
            });
        }
        self.formats.insert(name.to_string(), fields);
    }

    fn on_add(&mut self, m: &[u8]) {
        let (Some(multi_id), Some(id)) = (u8_at(m, 0), u16_le(m, 1)) else {
            return;
        };
        let name = String::from_utf8_lossy(m.get(3..).unwrap_or_default()).into_owned();
        let Some(topic) = Topic::from_name(&name) else {
            return;
        };
        if topic == Topic::Gps {
            // Prefer `sensor_gps` (newer PX4) when a log has both topics.
            match self.st.gps_topic {
                None => {
                    self.st.gps_topic = Some(if name == "sensor_gps" {
                        "sensor_gps"
                    } else {
                        "vehicle_gps_position"
                    })
                }
                Some(t) if t != name => return,
                _ => {}
            }
        }
        let mut layout = Layout::default();
        let max = self.out.limits().max_fields_per_format;
        let mut budget = max.saturating_mul(4);
        if flatten(
            &self.formats,
            &name,
            "",
            0,
            0,
            &mut layout,
            max,
            &mut budget,
        )
        .is_none()
        {
            self.out
                .warn(format!("ULog: format of {name} unusable; topic ignored"));
            return;
        }
        if topic == Topic::RadioStatus && layout.find("rssi").is_none() {
            // Newer `telemetry_status` carries MAVLink counters, not radio values.
            return;
        }
        if name == "telemetry_status" {
            self.st.legacy_telemetry = true;
        }
        if layout.find("timestamp").is_none() {
            self.out
                .warn(format!("ULog: {name} has no timestamp; topic ignored"));
            return;
        }
        self.subs.insert(
            id,
            Sub {
                topic,
                multi_id,
                layout,
            },
        );
    }

    fn on_data(&mut self, m: &[u8]) {
        let Some(id) = u16_le(m, 0) else { return };
        let Some(sub) = self.subs.get(&id) else {
            return;
        };
        let d = m.get(2..).unwrap_or_default();
        let l = &sub.layout;
        let Some(t) = l.get_u64(d, "timestamp") else {
            return;
        };
        match sub.topic {
            Topic::InputRc if sub.multi_id == 0 => {
                let mut s = LinkSample {
                    rssi_dbm: l
                        .get(d, "rssi_dbm")
                        .and_then(|v| crate::read::in_range(v, -150.0, -1.0))
                        .map(|v| v as f32),
                    lq_pct: l
                        .get(d, "link_quality")
                        .and_then(|v| crate::read::in_range(v, 0.0, 100.0))
                        .map(|v| v as f32),
                    rssi_pct: l
                        .get(d, "rssi")
                        .and_then(|v| crate::read::in_range(v, 0.0, 100.0))
                        .map(|v| v as f32),
                    ..LinkSample::default()
                };
                let lost = l.get(d, "rc_lost").map(|v| v != 0.0);
                let fs = l.get(d, "rc_failsafe").map(|v| v != 0.0);
                s.failsafe = match (lost, fs) {
                    (None, None) => None,
                    (a, b) => Some(a.unwrap_or(false) || b.unwrap_or(false)),
                };
                let frames = l
                    .get(d, "rc_lost_frame_count")
                    .zip(l.get(d, "rc_total_frame_count"))
                    .map(|(a, b)| (a as u16, b as u16));
                if let (Some((lost1, tot1)), Some((lost0, tot0))) = (frames, self.st.rc_frames) {
                    let exp = tot1.wrapping_sub(tot0);
                    let lst = lost1.wrapping_sub(lost0);
                    // Counters reset or wrapped oddly: skip the window rather than guess.
                    if exp > 0 && exp < 0x8000 && lst <= exp {
                        s.packets_expected = Some(u32::from(exp));
                        s.packets_lost = Some(u32::from(lst));
                    }
                }
                if frames.is_some() {
                    self.st.rc_frames = frames;
                }
                self.out.push(
                    t,
                    "input_rc",
                    RecordData::Link {
                        kind: LinkKind::Control,
                        sample: s,
                    },
                    false,
                );
            }
            Topic::RadioStatus if sub.multi_id == 0 => {
                let u = |n: &str| {
                    l.get(d, n)
                        .and_then(|v| crate::read::in_range(v, 0.0, 254.0))
                        .map(|v| v as u8)
                };
                let s = sik_sample(u("rssi"), u("remote_rssi"), u("noise"), u("remote_noise"));
                if s.is_empty() {
                    return;
                }
                self.out.push(
                    t,
                    if self.st.legacy_telemetry {
                        "telemetry_status"
                    } else {
                        "radio_status"
                    },
                    RecordData::Link {
                        kind: LinkKind::Telemetry,
                        sample: s,
                    },
                    false,
                );
            }
            Topic::Gps if sub.multi_id == 0 => {
                let g = gps_sample(l, d);
                if let Some(utc) = l.get_u64(d, "time_utc_usec")
                    && utc > 1_000_000_000_000_000
                    && g.fix == Some(GnssFix::Fix3d)
                {
                    self.out.set_utc_offset(utc, t);
                }
                let src = self.st.gps_topic.unwrap_or("sensor_gps");
                self.out.push(t, src, RecordData::Gnss(g), false);
            }
            Topic::SatelliteInfo if sub.multi_id == 0 => {
                let used = l.array(d, "used");
                let snr = l.array(d, "snr");
                let n = l
                    .get(d, "count")
                    .map_or(snr.len(), |c| (c.max(0.0) as usize).min(snr.len()));
                let vals: Vec<f64> = snr
                    .iter()
                    .zip(used.iter().chain(std::iter::repeat(&1.0)))
                    .take(n)
                    .filter(|(s, u)| **u != 0.0 && **s > 0.0 && s.is_finite())
                    .map(|(s, _)| *s)
                    .collect();
                if !vals.is_empty() {
                    let mean = vals.iter().sum::<f64>() / vals.len() as f64;
                    let g = GnssSample {
                        cn0_dbhz: Some(mean as f32),
                        ..GnssSample::default()
                    };
                    self.out
                        .push(t, "satellite_info", RecordData::Gnss(g), true);
                }
            }
            _ => {}
        }
    }
}

fn gps_sample(l: &Layout, d: &[u8]) -> GnssSample {
    let fix = l.get(d, "fix_type").map(|f| match f as i64 {
        i64::MIN..=1 => GnssFix::None,
        2 => GnssFix::Fix2d,
        _ => GnssFix::Fix3d,
    });
    let (lat, lon) =
        if let (Some(a), Some(o)) = (l.get(d, "latitude_deg"), l.get(d, "longitude_deg")) {
            (a * 1e7, o * 1e7)
        } else {
            (
                l.get(d, "lat").unwrap_or(f64::NAN),
                l.get(d, "lon").unwrap_or(f64::NAN),
            )
        };
    let alt_m = l
        .get(d, "altitude_msl_m")
        .or_else(|| l.get(d, "alt").map(|mm| mm / 1000.0));
    let position = (fix.is_some_and(|f| f != GnssFix::None)
        && lat.abs() <= 90e7
        && lon.abs() <= 180e7
        && !(lat == 0.0 && lon == 0.0))
        .then(|| GeoPoint {
            lat_e7: lat as i32,
            lon_e7: lon as i32,
            alt_dm: alt_m
                .and_then(|a| crate::read::in_range(a, -1e5, 1e5))
                .map(|a| (a * 10.0) as i32),
        });
    GnssSample {
        fix,
        sats_used: l
            .get(d, "satellites_used")
            .and_then(|v| crate::read::in_range(v, 0.0, 255.0))
            .map(|v| v as u8),
        hdop: l
            .get(d, "hdop")
            .and_then(|v| crate::read::in_range(v, 0.0, 100.0))
            .map(|v| v as f32),
        cn0_dbhz: None,
        jamming_indicator: l
            .get(d, "jamming_indicator")
            .and_then(|v| crate::read::in_range(v, 0.0, 255.0))
            .map(|v| v as u8),
        jamming_state: l
            .get(d, "jamming_state")
            .and_then(|v| crate::read::in_range(v, 0.0, 255.0))
            .map(|v| v as u8),
        spoofing_state: l
            .get(d, "spoofing_state")
            .and_then(|v| crate::read::in_range(v, 0.0, 255.0))
            .map(|v| v as u8),
        noise_per_ms: l
            .get(d, "noise_per_ms")
            .and_then(|v| crate::read::in_range(v, 0.0, 65535.0))
            .map(|v| v as u16),
        position,
    }
}

/// A telemetry-link sample from SiK-style RADIO_STATUS values (local and remote end).
/// RSSI and SNR are those of the worse direction.
pub(crate) fn sik_sample(
    rssi: Option<u8>,
    rem_rssi: Option<u8>,
    noise: Option<u8>,
    rem_noise: Option<u8>,
) -> LinkSample {
    use crate::read::sik_to_dbm;
    // Both ends 0 (or absent): no radio reported, not a -127 dBm link.
    if rssi.unwrap_or(0) == 0 && rem_rssi.unwrap_or(0) == 0 {
        return LinkSample::default();
    }
    let snr =
        |r: Option<u8>, n: Option<u8>| r.zip(n).map(|(r, n)| (f32::from(r) - f32::from(n)) / 1.9);
    let local = (
        rssi.map(sik_to_dbm),
        snr(rssi, noise),
        noise.map(sik_to_dbm),
    );
    let remote = (
        rem_rssi.map(sik_to_dbm),
        snr(rem_rssi, rem_noise),
        rem_noise.map(sik_to_dbm),
    );
    let worse = match (local.1, remote.1) {
        (Some(a), Some(b)) if b < a => remote,
        (None, Some(_)) => remote,
        _ => {
            if local.0.is_none() {
                remote
            } else {
                local
            }
        }
    };
    LinkSample {
        rssi_dbm: worse.0,
        snr_db: worse.1,
        noise_dbm: worse.2,
        ..LinkSample::default()
    }
}

fn is_known_type(t: u8) -> bool {
    matches!(
        t,
        b'B' | b'F' | b'I' | b'M' | b'P' | b'Q' | b'A' | b'R' | b'D' | b'L' | b'C' | b'S' | b'O'
    )
}

/// Incompatible flags: only bit 0 of byte 0 (`DATA_APPENDED`) is understood; the spec
/// requires a reader to refuse a log with any other incompatible flag set.
fn check_flags(m: &[u8]) -> Result<(), IngestError> {
    let Some(incompat) = slice(m, 8, 8) else {
        return Ok(());
    };
    let unknown = incompat
        .iter()
        .enumerate()
        .any(|(i, &v)| if i == 0 { v & !1 != 0 } else { v != 0 });
    if unknown {
        return Err(IngestError::Unsupported(
            "ULog has incompatible flags this reader does not know",
        ));
    }
    Ok(())
}

fn find(hay: &[u8], from: usize, needle: &[u8]) -> Option<usize> {
    let h = hay.get(from..)?;
    h.windows(needle.len())
        .position(|w| w == needle)
        .map(|k| k.saturating_add(from))
}

/// Flatten format `name` into primitive fields at `base`. Returns the format's size.
#[allow(clippy::too_many_arguments)]
fn flatten(
    formats: &HashMap<String, Vec<RawField>>,
    name: &str,
    prefix: &str,
    base: usize,
    depth: usize,
    out: &mut Layout,
    max_fields: usize,
    budget: &mut usize,
) -> Option<usize> {
    if depth > MAX_NESTING {
        return None;
    }
    let fields = formats.get(name)?;
    let mut off = 0usize;
    for f in fields {
        // Bounds the work on formats that nest wide empty types.
        *budget = budget.checked_sub(1)?;
        // The topic payload is at most 65535 bytes; anything larger is corrupt.
        if off > usize::from(u16::MAX) {
            return None;
        }
        let at = base.checked_add(off)?;
        let fname = if prefix.is_empty() {
            f.name.clone()
        } else {
            format!("{prefix}.{}", f.name)
        };
        if let Some(p) = Prim::parse(&f.ty) {
            if out.fields.len() >= max_fields {
                return None;
            }
            out.fields.push(Loc {
                name: fname,
                prim: p,
                off: at,
                count: f.count,
            });
            off = off.checked_add(p.size().checked_mul(f.count)?)?;
        } else {
            // Nested type. Only the first element of an array is flattened (named
            // `field.sub`), the rest is skipped by size.
            let start = out.fields.len();
            let sz = flatten(
                formats,
                &f.ty,
                &fname,
                at,
                depth.checked_add(1)?,
                out,
                max_fields,
                budget,
            )?;
            if f.count == 0 {
                out.fields.truncate(start);
            }
            off = off.checked_add(sz.checked_mul(f.count)?)?;
        }
    }
    Some(off)
}
