//! EdgeTX/OpenTX SD-card telemetry log (CSV) reader, the usual place ExpressLRS and
//! Crossfire link statistics are logged.
//!
//! The first line names the columns: `Date,Time,` then one column per telemetry sensor
//! as `NAME(unit)`. The CRSF link-statistics sensors are `1RSS`/`2RSS` (uplink RSSI per
//! antenna, dBm), `RQly` (uplink LQ %), `RSNR` (uplink SNR dB), `ANT` (active antenna),
//! `TRSS`, `TQly`, `TSNR` (downlink). `Sats` and `GPS` (`"lat lon"` in degrees) are
//! read when present. Times are the radio's clock, which is often local time rather
//! than UTC.
//!
//! Lines longer than 8 KiB or with an unreadable time are skipped.

use crate::table::{GnssSample, LinkSample, RecordData, TableBuilder};
use rfn_types::{GeoPoint, LinkKind};

const MAX_LINE: usize = 8192;
const MAX_COLUMNS: usize = 512;

/// Days since 1970-01-01 of a proleptic Gregorian date (H. Hinnant's algorithm).
fn days_from_civil(y: i64, m: i64, d: i64) -> i64 {
    let y = if m <= 2 { y - 1 } else { y };
    let era = y.div_euclid(400);
    let yoe = y - era * 400;
    let mp = (m + 9) % 12;
    let doy = (153 * mp + 2) / 5 + d - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    era * 146_097 + doe - 719_468
}

/// Unix µs of `YYYY-MM-DD` and `HH:MM:SS(.fff)`.
pub(crate) fn parse_datetime(date: &str, time: &str) -> Option<u64> {
    let mut d = date.trim().splitn(3, '-').map(|s| s.parse::<i64>().ok());
    let (y, mo, da) = (d.next()??, d.next()??, d.next()??);
    if !(1970..=2200).contains(&y) || !(1..=12).contains(&mo) || !(1..=31).contains(&da) {
        return None;
    }
    let mut t = time.trim().splitn(3, ':');
    let h = t.next()?.parse::<i64>().ok()?;
    let mi = t.next()?.parse::<i64>().ok()?;
    let s = t.next()?.parse::<f64>().ok()?;
    if !(0..24).contains(&h) || !(0..60).contains(&mi) || !(0.0..61.0).contains(&s) {
        return None;
    }
    let days = days_from_civil(y, mo, da);
    let secs = days.checked_mul(86_400)?.checked_add(h * 3600 + mi * 60)?;
    let us = u64::try_from(secs).ok()?.checked_mul(1_000_000)?;
    us.checked_add((s * 1e6).round() as u64)
}

/// Parse an EdgeTX CSV into `out`. Never fails.
pub fn parse(b: &[u8], out: &mut TableBuilder) {
    let b = b.strip_prefix(b"\xEF\xBB\xBF").unwrap_or(b);
    let mut lines = b.split(|&c| c == b'\n');
    let Some(head) = lines.next() else { return };
    let head = String::from_utf8_lossy(head);
    let cols: Vec<String> = head
        .trim_end_matches('\r')
        .split(',')
        .take(MAX_COLUMNS)
        .map(|c| c.split('(').next().unwrap_or("").trim().to_string())
        .collect();
    let idx = |n: &str| cols.iter().position(|c| c == n);
    let (Some(i_date), Some(i_time)) = (idx("Date"), idx("Time")) else {
        out.truncate("EdgeTX CSV: no Date/Time columns");
        return;
    };
    let i = |n: &str| idx(n);
    let (rss1, rss2, rqly, rsnr, ant) = (i("1RSS"), i("2RSS"), i("RQly"), i("RSNR"), i("ANT"));
    let (trss, tqly, tsnr) = (i("TRSS"), i("TQly"), i("TSNR"));
    let (sats, gps) = (i("Sats"), i("GPS"));
    let mut bad = 0usize;
    for line in lines {
        if out.full() {
            break;
        }
        if line.len() > MAX_LINE {
            out.skipped(line.len());
            bad = bad.saturating_add(1);
            continue;
        }
        let line = String::from_utf8_lossy(line);
        let line = line.trim_end_matches('\r');
        if line.is_empty() {
            continue;
        }
        let f: Vec<&str> = line.split(',').take(MAX_COLUMNS).collect();
        let get = |i: Option<usize>| i.and_then(|i| f.get(i)).map(|s| s.trim());
        let num = |i: Option<usize>| {
            get(i)
                .and_then(|s| s.parse::<f32>().ok())
                .filter(|v| v.is_finite())
        };
        let (Some(date), Some(time)) = (f.get(i_date), f.get(i_time)) else {
            bad = bad.saturating_add(1);
            continue;
        };
        let Some(t) = parse_datetime(date, time) else {
            bad = bad.saturating_add(1);
            continue;
        };
        out.message();
        // Uplink (control) RSSI: active antenna if known, else the stronger one.
        let r1 = num(rss1).filter(|v| *v < 0.0 && *v > -150.0);
        let r2 = num(rss2).filter(|v| *v < 0.0 && *v > -150.0);
        let rssi = match num(ant) {
            Some(a) if a == 1.0 && r2.is_some() => r2,
            Some(a) if a == 0.0 && r1.is_some() => r1,
            _ => match (r1, r2) {
                (Some(a), Some(b)) => Some(a.max(b)),
                (a, b) => a.or(b),
            },
        };
        let ctl = LinkSample {
            rssi_dbm: rssi,
            lq_pct: num(rqly).filter(|v| (0.0..=100.0).contains(v)),
            snr_db: num(rsnr).filter(|v| (-128.0..=127.0).contains(v)),
            ..LinkSample::default()
        };
        if ctl.rssi_dbm.is_some() || ctl.lq_pct.is_some() {
            out.push(
                t,
                "EdgeTX 1RSS/RQly/RSNR",
                RecordData::Link {
                    kind: LinkKind::Control,
                    sample: ctl,
                },
                false,
            );
        }
        let tlm = LinkSample {
            rssi_dbm: num(trss).filter(|v| *v < 0.0 && *v > -150.0),
            lq_pct: num(tqly).filter(|v| (0.0..=100.0).contains(v)),
            snr_db: num(tsnr).filter(|v| (-128.0..=127.0).contains(v)),
            ..LinkSample::default()
        };
        if tlm.rssi_dbm.is_some() || tlm.lq_pct.is_some() {
            out.push(
                t,
                "EdgeTX TRSS/TQly/TSNR",
                RecordData::Link {
                    kind: LinkKind::Telemetry,
                    sample: tlm,
                },
                false,
            );
        }
        let n_sats = num(sats).filter(|v| (0.0..=255.0).contains(v));
        let pos = get(gps).and_then(|s| {
            let mut it = s.split_whitespace().map(|x| x.parse::<f64>().ok());
            let (la, lo) = (it.next()??, it.next()??);
            (la.abs() <= 90.0 && lo.abs() <= 180.0 && !(la == 0.0 && lo == 0.0)).then_some(
                GeoPoint {
                    lat_e7: (la * 1e7) as i32,
                    lon_e7: (lo * 1e7) as i32,
                    alt_dm: None,
                },
            )
        });
        if n_sats.is_some() || pos.is_some() {
            let g = GnssSample {
                sats_used: n_sats.map(|v| v as u8),
                position: pos,
                ..GnssSample::default()
            };
            out.push(t, "EdgeTX Sats/GPS", RecordData::Gnss(g), true);
        }
    }
    if bad > 0 {
        out.warn(format!("EdgeTX CSV: {bad} unreadable lines skipped"));
    }
    out.warn("EdgeTX CSV: times are the radio clock, often local time, not UTC");
    out.set_utc_offset(0, 0);
}
