//! Critical frequencies of the E and F2 layers.
//!
//! - `foE`: the ITU-R P.1239 section 4 formula (solar zenith angle, latitude and
//!   10.7 cm flux).
//! - `foF2`: **a coarse parametric approximation written for this crate**, not the
//!   CCIR/URSI coefficient maps that P.1239 and VOACAP use. Expect errors of 30 % or
//!   more against an ionosonde. Callers who have a measured foF2 should pass it in
//!   through [`IonoParams::fo_f2_override_hz`].

use crate::solar::{solar_zenith_deg, sun_position};
use serde::{Deserialize, Serialize};

/// Ionosphere and path settings.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct IonoParams {
    /// Twelve-month smoothed sunspot number R12 (0 at solar minimum, 100 to 150 at a
    /// typical maximum).
    pub r12: f64,
    /// Measured foF2 to use instead of the coarse model, Hz (for example from an
    /// ionosonde near the path midpoint). Applied at every control point.
    pub fo_f2_override_hz: Option<f64>,
    /// Measured foE to use instead of the P.1239 formula, Hz.
    pub fo_e_override_hz: Option<f64>,
    /// Virtual reflection height of the F2 layer, m (250 to 400 km is typical).
    pub f2_height_m: f64,
    /// Virtual reflection height of the E layer, m.
    pub e_height_m: f64,
    /// Lowest usable take-off angle, degrees.
    pub min_elevation_deg: f64,
    /// Extra factor on the secant law (the classical "k" correction, 1.0 to 1.2). The
    /// geometry here is already curved-Earth, so the default is 1.0.
    pub obliquity_correction: f64,
    /// Electron gyrofrequency used in the absorption formula, Hz.
    pub gyro_hz: f64,
    /// Night-time floor of the absorption index.
    pub night_absorption_floor: f64,
    /// Loss per ground reflection between hops, dB (about 2 over land, less over sea).
    pub ground_reflection_loss_db: f64,
}

impl Default for IonoParams {
    fn default() -> Self {
        Self {
            r12: 80.0,
            fo_f2_override_hz: None,
            fo_e_override_hz: None,
            f2_height_m: 300e3,
            e_height_m: 110e3,
            min_elevation_deg: 3.0,
            obliquity_correction: 1.0,
            gyro_hz: 1.3e6,
            night_absorption_floor: 0.1,
            ground_reflection_loss_db: 2.0,
        }
    }
}

/// 10.7 cm solar flux from the smoothed sunspot number (ITU-R P.1239 / P.371):
/// `F = 63.7 + 0.728 R12 + 0.00089 R12^2`.
#[must_use]
pub fn f107_from_r12(r12: f64) -> f64 {
    63.7 + 0.728 * r12 + 0.000_89 * r12 * r12
}

/// E-layer critical frequency by ITU-R P.1239 section 4, Hz.
///
/// `foE^4 = A B C D` with `A` the solar activity factor, `B` the seasonal factor, `C`
/// the main latitude factor and `D` the time-of-day factor, and a night-time minimum
/// `foE^4 >= 0.004 (1 + 0.021 F)^2`. One simplification: at night the Recommendation
/// takes the larger of two expressions for `D`, one of which needs the hours since
/// sunset; only the zenith-angle expression is used here.
#[must_use]
pub fn fo_e_hz(zenith_deg: f64, lat_deg: f64, declination_deg: f64, f107: f64) -> f64 {
    let phi = lat_deg.abs().min(90.0);
    let cos_phi = phi.to_radians().cos();
    let a = 1.0 + 0.0094 * (f107 - 66.0);
    let (m, x, y) = if phi < 32.0 {
        (-1.93 + 1.92 * cos_phi, 23.0, 116.0)
    } else {
        (0.11 - 0.49 * cos_phi, 92.0, 35.0)
    };
    let n = (lat_deg - declination_deg).abs().min(80.0);
    let b = n.to_radians().cos().powf(m);
    let c = x + y * cos_phi;
    let p = if phi <= 12.0 { 1.31 } else { 1.20 };
    let chi = zenith_deg.clamp(0.0, 180.0);
    let d = if chi <= 73.0 {
        chi.to_radians().cos().powf(p)
    } else if chi < 90.0 {
        let delta = 6.27e-13 * (chi - 50.0).powi(8);
        (chi - delta).to_radians().cos().powf(p)
    } else {
        0.072f64.powf(p) * (25.2 - 0.28 * chi).exp()
    };
    let floor = 0.004 * (1.0 + 0.021 * f107).powi(2);
    (a * b * c * d).max(floor).max(0.0).powf(0.25) * 1e6
}

/// E-layer critical frequency at a place and time, Hz.
#[must_use]
pub fn fo_e_at_hz(unix_s: f64, lat_deg: f64, lon_deg: f64, r12: f64) -> f64 {
    let sun = sun_position(unix_s);
    fo_e_hz(
        solar_zenith_deg(unix_s, lat_deg, lon_deg),
        lat_deg,
        sun.declination_deg,
        f107_from_r12(r12),
    )
}

/// Coarse foF2 model, Hz. **An approximation, not a climatological map.**
///
/// Shape, all in MHz:
/// - day level `(5.3 + 0.058 R12)` and night level `(2.8 + 0.022 R12)`;
/// - a smooth day/night blend driven by the solar zenith angle 1.5 hours earlier (the
///   F2 layer lags the Sun), `w = 1 / (1 + exp(-(cos(chi) + 0.05) / 0.12))`, and a mild
///   noon bulge `0.85 + 0.15 max(cos(chi), 0)`;
/// - latitude: a bump of 25 % near 15 degrees (equatorial anomaly, using geographic
///   latitude in place of magnetic) and a fall-off toward the poles;
/// - season: the winter anomaly by day (higher in winter, scaled with solar activity)
///   and higher summer nights, both fading out toward the equator.
///
/// The result is clamped to 1.5 to 16 MHz. Storms, the mid-latitude trough, auroral
/// effects, sporadic E, spread F and longitude differences are not modelled.
#[must_use]
pub fn fo_f2_coarse_hz(unix_s: f64, lat_deg: f64, lon_deg: f64, r12: f64) -> f64 {
    const LAG_S: f64 = 5400.0;
    let r = r12.clamp(0.0, 200.0);
    let cos_chi = solar_zenith_deg(unix_s - LAG_S, lat_deg, lon_deg)
        .to_radians()
        .cos();
    let w = 1.0 / (1.0 + (-(cos_chi + 0.05) / 0.12).exp());
    let bulge = 0.85 + 0.15 * cos_chi.max(0.0);
    let alat = lat_deg.abs().min(90.0);
    let lat_day =
        1.0 + 0.25 * (-((alat - 15.0) / 15.0).powi(2)).exp() - 0.35 * (alat / 90.0).powi(2);
    let lat_night = 1.0 - 0.3 * (alat / 90.0).powi(2);
    // +1 in local midsummer, -1 in local midwinter, fading out toward the equator.
    let season =
        sun_position(unix_s).declination_deg / 23.44 * lat_deg.signum() * (alat / 30.0).min(1.0);
    let season_day = 1.0 - 0.15 * season * (r / 100.0).min(1.5);
    let season_night = 1.0 + 0.25 * season;
    let day = (5.3 + 0.058 * r) * lat_day * season_day * bulge;
    let night = (2.8 + 0.022 * r) * lat_night * season_night;
    let f = night + (day - night).max(0.0) * w;
    f.clamp(1.5, 16.0) * 1e6
}

impl IonoParams {
    /// foF2 at a control point: the override when given, otherwise the coarse model.
    #[must_use]
    pub fn fo_f2_hz(&self, unix_s: f64, lat_deg: f64, lon_deg: f64) -> f64 {
        self.fo_f2_override_hz
            .unwrap_or_else(|| fo_f2_coarse_hz(unix_s, lat_deg, lon_deg, self.r12))
    }

    /// foE at a control point: the override when given, otherwise P.1239.
    #[must_use]
    pub fn fo_e_hz(&self, unix_s: f64, lat_deg: f64, lon_deg: f64) -> f64 {
        self.fo_e_override_hz
            .unwrap_or_else(|| fo_e_at_hz(unix_s, lat_deg, lon_deg, self.r12))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::solar::tests::{DEC_SOLSTICE_2024, EQUINOX_2024, JUNE_SOLSTICE_2024};

    #[test]
    fn flux_from_sunspot_number() {
        assert!((f107_from_r12(0.0) - 63.7).abs() < 1e-9);
        assert!((f107_from_r12(100.0) - 145.4).abs() < 1e-9);
    }

    /// P.1239 foE against the classical formula foE = 0.9 [(180 + 1.44 R) cos(chi)]^0.25
    /// MHz (Davies 1990, ch. 5; the older NBS/CCIR expression), an independent fit to
    /// the same ionosonde data. Agreement within 6 % for daytime zenith angles up to
    /// 70 degrees at low and middle latitudes.
    /// Hand value: R12 = 100, latitude 45, declination 0, chi = 45:
    /// A = 1.746, B = 0.7071^-0.2365 = 1.085, C = 116.75, D = 0.7071^1.2 = 0.660,
    /// foE = 145.9^0.25 = 3.475 MHz; the classical formula gives 3.50 MHz.
    #[test]
    fn fo_e_against_classical_formula() {
        let hand = fo_e_hz(45.0, 45.0, 0.0, f107_from_r12(100.0)) / 1e6;
        assert!((hand - 3.475).abs() < 0.01, "{hand}");
        for r12 in [10.0, 100.0, 150.0] {
            for lat in [0.0, 20.0, 45.0, 60.0] {
                for chi in [lat, 30.0f64.max(lat), 50.0f64.max(lat), 70.0] {
                    // Declination 0, so the zenith angle is at least the latitude.
                    let classic = 0.9 * ((180.0 + 1.44 * r12) * chi.to_radians().cos()).powf(0.25);
                    let got = fo_e_hz(chi, lat, 0.0, f107_from_r12(r12)) / 1e6;
                    assert!(
                        (got / classic - 1.0).abs() < 0.06,
                        "R {r12} lat {lat} chi {chi}: {got} vs {classic}"
                    );
                }
            }
        }
    }

    #[test]
    fn fo_e_is_continuous_and_small_at_night() {
        let f = f107_from_r12(100.0);
        for (lo, hi) in [(72.99, 73.01), (89.99, 90.01)] {
            let a = fo_e_hz(lo, 45.0, 0.0, f);
            let b = fo_e_hz(hi, 45.0, 0.0, f);
            assert!((a / b - 1.0).abs() < 0.01, "{a} {b}");
        }
        // Latitude break at 32 degrees.
        let a = fo_e_hz(40.0, 31.99, 0.0, f);
        let b = fo_e_hz(40.0, 32.01, 0.0, f);
        assert!((a / b - 1.0).abs() < 0.01);
        // Deep night: the floor, (0.004 (1 + 0.021 * 145.4)^2)^0.25 = 0.506 MHz.
        let night = fo_e_hz(150.0, 45.0, 0.0, f) / 1e6;
        assert!((night - 0.506).abs() < 0.005, "{night}");
    }

    /// The coarse foF2 model has the right first-order behaviour and plausible sizes:
    /// mid-latitude noon about 9 to 12 MHz at R12 = 100 and 4 to 6.5 MHz at R12 = 0,
    /// night about 3.5 to 6 MHz at R12 = 100 (compare any ionosonde monthly median,
    /// for example the ranges in Davies 1990, ch. 5).
    #[test]
    fn fo_f2_coarse_behaviour() {
        // Local noon and midnight at longitude 0, latitude 45, equinox.
        let noon = EQUINOX_2024 + 12.0 * 3600.0;
        let midnight = EQUINOX_2024 + 24.0 * 3600.0;
        let day_hi = fo_f2_coarse_hz(noon, 45.0, 0.0, 100.0) / 1e6;
        let day_lo = fo_f2_coarse_hz(noon, 45.0, 0.0, 0.0) / 1e6;
        let night_hi = fo_f2_coarse_hz(midnight, 45.0, 0.0, 100.0) / 1e6;
        assert!((9.0..=12.0).contains(&day_hi), "{day_hi}");
        assert!((4.0..=6.5).contains(&day_lo), "{day_lo}");
        assert!((3.5..=6.0).contains(&night_hi), "{night_hi}");
        assert!(day_hi > 1.5 * night_hi);
        // Low latitudes are higher than high latitudes by day.
        let low = fo_f2_coarse_hz(noon, 15.0, 0.0, 100.0);
        let high = fo_f2_coarse_hz(noon, 65.0, 0.0, 100.0);
        assert!(low > 1.2 * high);
        // Winter anomaly at solar maximum: mid-latitude noon foF2 is higher in
        // December than in June in the northern hemisphere.
        let dec = fo_f2_coarse_hz(DEC_SOLSTICE_2024 + 12.0 * 3600.0, 45.0, 0.0, 120.0);
        let jun = fo_f2_coarse_hz(JUNE_SOLSTICE_2024 + 12.0 * 3600.0, 45.0, 0.0, 120.0);
        assert!(dec > jun, "{dec} {jun}");
        // Continuous through the day: no step larger than 0.4 MHz in 10 minutes.
        let mut last = fo_f2_coarse_hz(EQUINOX_2024, 45.0, 0.0, 100.0);
        for i in 1..=144 {
            let f = fo_f2_coarse_hz(EQUINOX_2024 + 600.0 * f64::from(i), 45.0, 0.0, 100.0);
            assert!((f - last).abs() < 0.4e6);
            last = f;
        }
    }

    #[test]
    fn overrides_take_precedence() {
        let p = IonoParams {
            fo_f2_override_hz: Some(7.2e6),
            fo_e_override_hz: Some(2.5e6),
            ..IonoParams::default()
        };
        assert_eq!(p.fo_f2_hz(0.0, 10.0, 10.0), 7.2e6);
        assert_eq!(p.fo_e_hz(0.0, 10.0, 10.0), 2.5e6);
    }
}
