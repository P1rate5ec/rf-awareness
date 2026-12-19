//! Short-range ground wave over a flat, homogeneous Earth.
//!
//! Source: K. A. Norton, "The calculation of ground-wave field intensity over a
//! finitely conducting spherical Earth", Proc. IRE 29(12), 1941, in the
//! flat-Earth empirical form given by Terman ("Electronic and Radio Engineering",
//! 4th ed., section 22-2) and Jordan and Balmain ("Electromagnetic Waves and Radiating
//! Systems", ch. 16), for vertical polarisation with both antennas at the ground:
//!
//! `A = (2 + 0.3 p) / (2 + p + 0.6 p^2) - sqrt(p / 2) exp(-0.6 p) sin(b)`
//!
//! with `x = 18000 sigma / f_MHz`, `b = atan((eps_r + 1) / x)` and the numerical
//! distance `p = (pi d / (x lambda)) cos(b)`. The loss is the free-space loss plus
//! `-20 log10(A)`.
//!
//! Limits: flat Earth, so only up to about `80 / f_MHz^(1/3)` km (the usual limit
//! quoted with this formula; 47 km at 5 MHz, 26 km at 30 MHz). Beyond that the model
//! returns `None` rather than guess; ITU-R P.368 (GRWAVE) is the proper tool. No
//! terrain, no mixed land/sea paths, no antenna height gain, vertical polarisation
//! only. Not checked against GRWAVE output.

use crate::loss::free_space_loss_db;
use serde::{Deserialize, Serialize};

/// Electrical constants of the ground.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Ground {
    /// Conductivity, S/m.
    pub conductivity_s_m: f64,
    /// Relative permittivity.
    pub relative_permittivity: f64,
}

impl Ground {
    /// Sea water (ITU-R P.368 curve set: 5 S/m, 70).
    pub const SEA: Self = Self {
        conductivity_s_m: 5.0,
        relative_permittivity: 70.0,
    };
    /// Wet ground (ITU-R P.368: 1e-2 S/m, 30).
    pub const WET: Self = Self {
        conductivity_s_m: 1e-2,
        relative_permittivity: 30.0,
    };
    /// Average land (ITU-R P.368: 3e-3 S/m, 22).
    pub const LAND: Self = Self {
        conductivity_s_m: 3e-3,
        relative_permittivity: 22.0,
    };
    /// Dry ground (ITU-R P.368: 3e-4 S/m, 7).
    pub const DRY: Self = Self {
        conductivity_s_m: 3e-4,
        relative_permittivity: 7.0,
    };
}

/// Largest distance the flat-Earth form is used for, m: `80 / f_MHz^(1/3)` km.
#[must_use]
pub fn flat_earth_limit_m(frequency_hz: f64) -> f64 {
    80e3 / (frequency_hz / 1e6).cbrt()
}

/// Ground-wave attenuation factor `A` (1 near the antenna, falling with distance).
#[must_use]
pub fn attenuation_factor(frequency_hz: f64, distance_m: f64, ground: Ground) -> f64 {
    let f_mhz = frequency_hz / 1e6;
    let lambda = 299_792_458.0 / frequency_hz;
    let x = (18_000.0 * ground.conductivity_s_m / f_mhz).max(1e-12);
    let b = ((ground.relative_permittivity + 1.0) / x).atan();
    let p = std::f64::consts::PI * distance_m.max(0.0) / (x * lambda) * b.cos();
    let a =
        (2.0 + 0.3 * p) / (2.0 + p + 0.6 * p * p) - (p / 2.0).sqrt() * (-0.6 * p).exp() * b.sin();
    a.clamp(1e-6, 1.0)
}

/// Ground-wave basic transmission loss, dB, or `None` beyond the flat-Earth limit.
#[must_use]
pub fn ground_wave_loss_db(frequency_hz: f64, distance_m: f64, ground: Ground) -> Option<f64> {
    if distance_m > flat_earth_limit_m(frequency_hz) {
        return None;
    }
    let a = attenuation_factor(frequency_hz, distance_m, ground);
    Some(free_space_loss_db(frequency_hz, distance_m) - 20.0 * a.log10())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn validity_limit() {
        assert!((flat_earth_limit_m(5e6) / 1e3 - 46.8).abs() < 0.1);
        assert!(ground_wave_loss_db(5e6, 60e3, Ground::LAND).is_none());
        assert!(ground_wave_loss_db(5e6, 30e3, Ground::LAND).is_some());
    }

    /// Hand value: 5 MHz, average land (3e-3 S/m, 22), 20 km. x = 10.8,
    /// b = atan(23 / 10.8) = 64.85 deg, lambda = 59.96 m,
    /// p = pi * 20000 / (10.8 * 59.96) * 0.4250 = 41.2,
    /// A = (2 + 12.37) / (2 + 41.2 + 1020.4) = 0.01351, i.e. 37.4 dB below free space.
    #[test]
    fn hand_value_over_land() {
        let a = attenuation_factor(5e6, 20e3, Ground::LAND);
        assert!((a - 0.01351).abs() < 2e-4, "{a}");
        let loss = ground_wave_loss_db(5e6, 20e3, Ground::LAND).unwrap();
        let fs = free_space_loss_db(5e6, 20e3);
        assert!((loss - fs - 37.4).abs() < 0.2, "{}", loss - fs);
    }

    /// Sea water is nearly lossless at short range; poorer ground and higher
    /// frequency lose more; the factor falls with distance.
    #[test]
    fn orderings() {
        let sea = attenuation_factor(5e6, 30e3, Ground::SEA);
        assert!(sea > 0.9, "{sea}");
        let wet = attenuation_factor(5e6, 30e3, Ground::WET);
        let land = attenuation_factor(5e6, 30e3, Ground::LAND);
        let dry = attenuation_factor(5e6, 30e3, Ground::DRY);
        assert!(sea > wet && wet > land && land > dry);
        assert!(
            attenuation_factor(15e6, 20e3, Ground::LAND)
                < attenuation_factor(5e6, 20e3, Ground::LAND)
        );
        let mut last = 1.0;
        for km in 1..=45 {
            let a = attenuation_factor(5e6, f64::from(km) * 1e3, Ground::LAND);
            assert!(a <= last + 1e-12 && a > 0.0);
            last = a;
        }
        assert!((attenuation_factor(5e6, 0.0, Ground::LAND) - 1.0).abs() < 1e-12);
    }
}
