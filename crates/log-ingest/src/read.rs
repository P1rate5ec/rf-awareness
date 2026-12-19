//! Bounds-checked little/big-endian readers. Every function returns `None` instead of
//! reading past the end of the slice.

pub(crate) fn bytes<const N: usize>(b: &[u8], off: usize) -> Option<[u8; N]> {
    let end = off.checked_add(N)?;
    b.get(off..end)?.try_into().ok()
}

pub(crate) fn u8_at(b: &[u8], off: usize) -> Option<u8> {
    b.get(off).copied()
}
pub(crate) fn i8_at(b: &[u8], off: usize) -> Option<i8> {
    b.get(off).map(|&v| v as i8)
}
pub(crate) fn u16_le(b: &[u8], off: usize) -> Option<u16> {
    bytes(b, off).map(u16::from_le_bytes)
}
pub(crate) fn i16_le(b: &[u8], off: usize) -> Option<i16> {
    bytes(b, off).map(i16::from_le_bytes)
}
pub(crate) fn u32_le(b: &[u8], off: usize) -> Option<u32> {
    bytes(b, off).map(u32::from_le_bytes)
}
pub(crate) fn i32_le(b: &[u8], off: usize) -> Option<i32> {
    bytes(b, off).map(i32::from_le_bytes)
}
pub(crate) fn u64_le(b: &[u8], off: usize) -> Option<u64> {
    bytes(b, off).map(u64::from_le_bytes)
}
pub(crate) fn i64_le(b: &[u8], off: usize) -> Option<i64> {
    bytes(b, off).map(i64::from_le_bytes)
}
pub(crate) fn f32_le(b: &[u8], off: usize) -> Option<f32> {
    bytes(b, off).map(f32::from_le_bytes)
}
pub(crate) fn f64_le(b: &[u8], off: usize) -> Option<f64> {
    bytes(b, off).map(f64::from_le_bytes)
}
pub(crate) fn u64_be(b: &[u8], off: usize) -> Option<u64> {
    bytes(b, off).map(u64::from_be_bytes)
}

/// Sub-slice `off..off+len`, or `None` if it does not fit.
pub(crate) fn slice(b: &[u8], off: usize, len: usize) -> Option<&[u8]> {
    b.get(off..off.checked_add(len)?)
}

/// ASCII text up to the first NUL, lossy for anything else.
pub(crate) fn cstr(b: &[u8]) -> String {
    let end = b.iter().position(|&c| c == 0).unwrap_or(b.len());
    String::from_utf8_lossy(b.get(..end).unwrap_or_default()).into_owned()
}

/// Finite value in `[lo, hi]`, else `None`.
pub(crate) fn in_range(v: f64, lo: f64, hi: f64) -> Option<f64> {
    (v.is_finite() && v >= lo && v <= hi).then_some(v)
}

/// Unix microseconds of a GPS week and time of week (ms). GPS time is ahead of UTC by
/// the leap seconds since 1980; 18 s since 2017-01-01 (no change announced since).
pub(crate) fn gps_to_unix_us(week: u32, tow_ms: u32) -> Option<u64> {
    const GPS_EPOCH_UNIX_S: u64 = 315_964_800;
    const LEAP_S: u64 = 18;
    if week == 0 || tow_ms >= 604_800_000 {
        return None;
    }
    let s = GPS_EPOCH_UNIX_S
        .checked_add(u64::from(week).checked_mul(604_800)?)?
        .checked_sub(LEAP_S)?;
    s.checked_mul(1_000_000)?
        .checked_add(u64::from(tow_ms).checked_mul(1000)?)
}

/// SiK-radio RSSI/noise units to dBm (ArduPilot and SiK documentation:
/// `dBm = value / 1.9 - 127`).
pub(crate) fn sik_to_dbm(v: u8) -> f32 {
    f32::from(v) / 1.9 - 127.0
}
