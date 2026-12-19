//! External radio noise at the receiver.
//!
//! - Man-made and galactic noise: ITU-R P.372 median noise figure
//!   `Fam = c - d log10(f / MHz)` with the Recommendation's constants.
//! - Atmospheric noise: **a rough approximation written for this crate.** P.372 gives
//!   atmospheric noise as world maps per season and four-hour block; they are not
//!   reproduced here.
//!
//! Noise figures are in dB above `k T0 b` (`T0` = 290 K) for a short lossless
//! vertical monopole, as in P.372. Noise power is `-174 + Fa + 10 log10(b)` dBm.

use serde::{Deserialize, Serialize};

/// Man-made noise environment (ITU-R P.372 categories).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Environment {
    /// City (business in older editions): c = 76.8, d = 27.7.
    City,
    /// Residential: c = 72.5, d = 27.7.
    Residential,
    /// Rural: c = 67.2, d = 27.7.
    Rural,
    /// Quiet rural: c = 53.6, d = 28.6.
    QuietRural,
}

impl Environment {
    /// The constants `(c, d)` of `Fam = c - d log10(f / MHz)` (ITU-R P.372, table of
    /// man-made noise constants; valid 0.3 to 250 MHz).
    #[must_use]
    pub fn constants(self) -> (f64, f64) {
        match self {
            Self::City => (76.8, 27.7),
            Self::Residential => (72.5, 27.7),
            Self::Rural => (67.2, 27.7),
            Self::QuietRural => (53.6, 28.6),
        }
    }
}

/// Median man-made noise figure, dB above `k T0 b`.
#[must_use]
pub fn man_made_fa_db(env: Environment, frequency_hz: f64) -> f64 {
    let (c, d) = env.constants();
    c - d * (frequency_hz / 1e6).log10()
}

/// Galactic noise figure, dB above `k T0 b`: `52.0 - 23.0 log10(f / MHz)` (ITU-R
/// P.372). It reaches the ground only above the local foF2; this crate adds it at all
/// frequencies, which slightly overstates noise below foF2 in quiet rural sites.
#[must_use]
pub fn galactic_fa_db(frequency_hz: f64) -> f64 {
    52.0 - 23.0 * (frequency_hz / 1e6).log10()
}

/// Approximate atmospheric (lightning) noise figure, dB above `k T0 b`.
///
/// **Approximation, not P.372.** The level at 1 MHz is
/// `55 + 30 cos^2(latitude) + 5 season - 20 day` dB, where `season` runs from +1 in
/// local midsummer to -1 in midwinter and `day` from 0 at night to 1 in full daylight
/// (a smooth step across a solar zenith angle of 90 degrees). The frequency
/// dependence is `-35 log10(f) - 0.02 f^2` with `f` in MHz. The constants were chosen
/// so the curve resembles the P.372 expected-value curves for mid-range 1 MHz levels
/// (about 33 dB at 10 MHz and near 0 dB at 30 MHz for a 70 dB night level). Expect
/// errors of 10 dB or more; storms, coasts and local time structure are not modelled.
#[must_use]
pub fn atmospheric_fa_db_approx(
    frequency_hz: f64,
    lat_deg: f64,
    declination_deg: f64,
    zenith_deg: f64,
) -> f64 {
    let f = frequency_hz / 1e6;
    let alat = lat_deg.abs().min(90.0);
    let season = declination_deg / 23.44 * lat_deg.signum() * (alat / 30.0).min(1.0);
    let day = 1.0 / (1.0 + ((zenith_deg - 90.0) / 6.0).exp());
    let at_1mhz = 55.0 + 30.0 * alat.to_radians().cos().powi(2) + 5.0 * season - 20.0 * day;
    at_1mhz - 35.0 * f.log10() - 0.02 * f * f
}

/// Power sum of noise figures given in dB.
#[must_use]
pub fn combine_fa_db(parts: &[f64]) -> f64 {
    let sum: f64 = parts.iter().map(|p| 10f64.powf(p / 10.0)).sum();
    10.0 * sum.max(1e-30).log10()
}

/// Noise power in a bandwidth, dBm: `-174 + Fa + 10 log10(b)`.
#[must_use]
pub fn noise_power_dbm(fa_db: f64, bandwidth_hz: f64) -> f64 {
    -174.0 + fa_db + 10.0 * bandwidth_hz.max(1e-9).log10()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// ITU-R P.372 man-made noise, Fam = c - d log10(f):
    /// residential at 10 MHz 72.5 - 27.7 = 44.8 dB; city at 3 MHz
    /// 76.8 - 27.7 * 0.4771 = 63.58 dB; rural at 10 MHz 39.5 dB; quiet rural at
    /// 10 MHz 25.0 dB; city at 30 MHz 35.88 dB; galactic at 20 MHz
    /// 52 - 23 * 1.30103 = 22.08 dB.
    #[test]
    fn p372_man_made_values() {
        assert!((man_made_fa_db(Environment::Residential, 10e6) - 44.8).abs() < 1e-9);
        assert!((man_made_fa_db(Environment::City, 3e6) - 63.58).abs() < 0.01);
        assert!((man_made_fa_db(Environment::Rural, 10e6) - 39.5).abs() < 1e-9);
        assert!((man_made_fa_db(Environment::QuietRural, 10e6) - 25.0).abs() < 1e-9);
        assert!((man_made_fa_db(Environment::City, 30e6) - 35.88).abs() < 0.01);
        assert!((galactic_fa_db(20e6) - 22.08).abs() < 0.01);
        // Category spacing: city is 4.3 dB above residential, 9.6 dB above rural.
        let f = 7e6;
        let city = man_made_fa_db(Environment::City, f);
        assert!((city - man_made_fa_db(Environment::Residential, f) - 4.3).abs() < 1e-9);
        assert!((city - man_made_fa_db(Environment::Rural, f) - 9.6).abs() < 1e-9);
    }

    /// Residential noise in 3 kHz at 10 MHz: -174 + 44.8 + 34.77 = -94.43 dBm.
    #[test]
    fn noise_power() {
        assert!((noise_power_dbm(44.8, 3000.0) + 94.43).abs() < 0.01);
        assert!((combine_fa_db(&[40.0, 40.0]) - 43.01).abs() < 0.01);
        assert!((combine_fa_db(&[40.0, 0.0]) - 40.0).abs() < 0.001);
    }

    #[test]
    fn atmospheric_shape() {
        // Night, latitude 45, equinox: 70 dB at 1 MHz, about 33 dB at 10 MHz.
        let n1 = atmospheric_fa_db_approx(1e6, 45.0, 0.0, 150.0);
        let n10 = atmospheric_fa_db_approx(10e6, 45.0, 0.0, 150.0);
        assert!((n1 - 69.98).abs() < 0.05, "{n1}");
        assert!((n10 - 33.0).abs() < 0.1, "{n10}");
        // Lower by day, higher in the tropics, higher in summer, falling with frequency.
        assert!(atmospheric_fa_db_approx(5e6, 45.0, 0.0, 30.0) < n1 - 20.0);
        assert!(
            atmospheric_fa_db_approx(5e6, 5.0, 0.0, 150.0)
                > atmospheric_fa_db_approx(5e6, 60.0, 0.0, 150.0)
        );
        assert!(
            atmospheric_fa_db_approx(5e6, 45.0, 23.0, 150.0)
                > atmospheric_fa_db_approx(5e6, 45.0, -23.0, 150.0)
        );
        assert!(atmospheric_fa_db_approx(28e6, 45.0, 0.0, 150.0) < 5.0);
    }
}
