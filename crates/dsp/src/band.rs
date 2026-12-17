//! Mapping from absolute frequency to the wire-schema [`Band`].

use rfn_types::Band;

/// Band edges in Hz used by [`band_of`]. Inclusive lower edge, exclusive upper edge.
pub const BAND_EDGES: [(Band, f64, f64); 4] = [
    (Band::Ism900, 902.0e6, 928.0e6),
    (Band::GnssL1, 1_559.0e6, 1_610.0e6),
    (Band::Ism2400, 2_400.0e6, 2_483.5e6),
    (Band::Ism5800, 5_725.0e6, 5_875.0e6),
];

/// Returns the band an absolute frequency (Hz) falls into, or [`Band::Other`].
pub fn band_of(hz: f64) -> Band {
    BAND_EDGES
        .iter()
        .find(|(_, lo, hi)| hz >= *lo && hz < *hi)
        .map(|(b, _, _)| *b)
        .unwrap_or(Band::Other)
}

/// Frequency range `(lo_hz, hi_hz)` of a band, `None` for [`Band::Other`].
pub fn band_range(band: Band) -> Option<(f64, f64)> {
    BAND_EDGES
        .iter()
        .find(|(b, _, _)| *b == band)
        .map(|(_, lo, hi)| (*lo, *hi))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bands() {
        assert_eq!(band_of(915e6), Band::Ism900);
        assert_eq!(band_of(1575.42e6), Band::GnssL1);
        assert_eq!(band_of(2437e6), Band::Ism2400);
        assert_eq!(band_of(5800e6), Band::Ism5800);
        assert_eq!(band_of(1090e6), Band::Other);
        assert_eq!(band_of(928e6), Band::Other);
        assert_eq!(band_range(Band::Ism900), Some((902e6, 928e6)));
        assert_eq!(band_range(Band::Other), None);
    }
}
