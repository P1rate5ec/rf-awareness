//! Earth curvature, line-of-sight clearance and Fresnel zones along a [`Profile`].
//!
//! Uses the standard effective-earth-radius model: atmospheric refraction is folded into a
//! larger earth of radius `k * R` (ITU-R P.453 / P.526), then rays are straight lines.

use crate::{Profile, geo::EARTH_RADIUS_M};

/// Median effective earth radius factor for a standard atmosphere.
pub const DEFAULT_K: f64 = 4.0 / 3.0;
/// Speed of light in vacuum, m/s.
pub const SPEED_OF_LIGHT_M_S: f64 = 299_792_458.0;

/// Effective earth radius `k * R`, metres.
pub fn effective_radius_m(k: f64) -> f64 {
    k * EARTH_RADIUS_M
}

/// Height of the earth bulge above the chord at a point `d1_m` from one end and `d2_m`
/// from the other: `d1 * d2 / (2 k R)`, metres.
pub fn earth_bulge_m(d1_m: f64, d2_m: f64, k: f64) -> f64 {
    d1_m * d2_m / (2.0 * effective_radius_m(k))
}

/// Distance to the smooth-earth radio horizon from an antenna `height_m` above the
/// surface: `sqrt(2 k R h)`, metres.
pub fn radio_horizon_m(height_m: f64, k: f64) -> f64 {
    (2.0 * effective_radius_m(k) * height_m.max(0.0)).sqrt()
}

/// Radius of the `n`-th Fresnel zone at a point `d1_m` and `d2_m` from the two ends:
/// `sqrt(n * lambda * d1 * d2 / (d1 + d2))`, metres. 0 at the end points.
pub fn fresnel_radius_m(n: u32, freq_hz: f64, d1_m: f64, d2_m: f64) -> f64 {
    let d = d1_m + d2_m;
    if d <= 0.0 || freq_hz <= 0.0 || d1_m <= 0.0 || d2_m <= 0.0 {
        return 0.0;
    }
    (f64::from(n) * SPEED_OF_LIGHT_M_S / freq_hz * d1_m * d2_m / d).sqrt()
}

/// Line-of-sight clearance summary for one path.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Clearance {
    /// True when the straight ray clears the terrain (plus earth bulge) at every interior
    /// sample.
    pub los: bool,
    /// Smallest ray-minus-terrain height over the interior samples, metres (negative when
    /// blocked).
    pub min_clearance_m: f64,
    /// Sample index of that smallest clearance.
    pub min_clearance_index: usize,
    /// Smallest ratio of clearance to first-Fresnel-zone radius over the interior
    /// samples. At or above 0.6 the path is conventionally treated as unobstructed.
    pub min_fresnel_ratio: f64,
    /// Sample index of that smallest ratio.
    pub min_fresnel_index: usize,
}

impl Clearance {
    /// True when at least 60 % of the first Fresnel zone is clear everywhere.
    pub fn fresnel_60_clear(&self) -> bool {
        self.min_fresnel_ratio >= 0.6
    }
}

/// Ray-minus-terrain clearance at every sample, metres. Antenna heights are above ground
/// at the first and last sample. Earth bulge for factor `k` is added to the terrain.
/// Returns an empty vector for a profile with fewer than 2 samples.
pub fn clearance_profile_m(profile: &Profile, tx_agl_m: f64, rx_agl_m: f64, k: f64) -> Vec<f64> {
    let n = profile.len();
    if n < 2 {
        return Vec::new();
    }
    let total = profile.total_distance_m();
    let h_tx = profile.elevation_m[0] + tx_agl_m;
    let h_rx = profile.elevation_m[n - 1] + rx_agl_m;
    (0..n)
        .map(|i| {
            let d1 = profile.distance_m[i];
            let d2 = total - d1;
            let t = if total > 0.0 { d1 / total } else { 0.0 };
            let ray = h_tx + (h_rx - h_tx) * t;
            ray - (profile.elevation_m[i] + earth_bulge_m(d1, d2, k))
        })
        .collect()
}

/// Line-of-sight and first-Fresnel-zone clearance along a profile.
///
/// Only interior samples are examined (the antennas themselves are not obstacles).
/// Returns `None` when the profile has fewer than 3 samples or zero length.
pub fn los_clearance(
    profile: &Profile,
    tx_agl_m: f64,
    rx_agl_m: f64,
    freq_hz: f64,
    k: f64,
) -> Option<Clearance> {
    let n = profile.len();
    let total = profile.total_distance_m();
    if n < 3 || total <= 0.0 {
        return None;
    }
    let clear = clearance_profile_m(profile, tx_agl_m, rx_agl_m, k);
    let mut out = Clearance {
        los: true,
        min_clearance_m: f64::MAX,
        min_clearance_index: 1,
        min_fresnel_ratio: f64::MAX,
        min_fresnel_index: 1,
    };
    for (i, &c) in clear.iter().enumerate().take(n - 1).skip(1) {
        let d1 = profile.distance_m[i];
        if c < out.min_clearance_m {
            out.min_clearance_m = c;
            out.min_clearance_index = i;
        }
        let f1 = fresnel_radius_m(1, freq_hz, d1, total - d1);
        if f1 > 0.0 {
            let ratio = c / f1;
            if ratio < out.min_fresnel_ratio {
                out.min_fresnel_ratio = ratio;
                out.min_fresnel_index = i;
            }
        }
    }
    out.los = out.min_clearance_m > 0.0;
    Some(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fresnel_radius_textbook_value() {
        // Common rule of thumb: r[m] = 8.657 * sqrt(D[km] / f[GHz]) at mid-path.
        // 10 km at 2.4 GHz -> 17.67 m.
        let r = fresnel_radius_m(1, 2.4e9, 5_000.0, 5_000.0);
        assert!((r - 17.67).abs() < 0.01, "r = {r}");
        assert!((fresnel_radius_m(2, 2.4e9, 5_000.0, 5_000.0) - r * 2f64.sqrt()).abs() < 1e-9);
        assert_eq!(fresnel_radius_m(1, 2.4e9, 0.0, 5_000.0), 0.0);
    }

    #[test]
    fn bulge_and_horizon_textbook_values() {
        // Textbook form h[m] = d1[km] * d2[km] / (12.74 k): 25 * 25 / (12.74 * 4/3) = 36.79 m.
        let b = earth_bulge_m(25_000.0, 25_000.0, DEFAULT_K);
        assert!((b - 36.79).abs() < 0.01, "b = {b}");
        // Radio horizon rule of thumb d[km] = 4.12 sqrt(h[m]): 100 m -> 41.2 km.
        let h = radio_horizon_m(100.0, DEFAULT_K);
        assert!((h / 1000.0 - 41.2).abs() < 0.05, "h = {h}");
    }

    #[test]
    fn smooth_earth_los_ends_at_the_horizon_sum() {
        // Two 30 m masts over sea: horizon sum = 2 * sqrt(2 k R * 30) = 45.15 km.
        let limit = 2.0 * radio_horizon_m(30.0, DEFAULT_K);
        for (d, want) in [(limit * 0.98, true), (limit * 1.02, false)] {
            let p = Profile::from_heights(d, &vec![0.0; 401]);
            let c = los_clearance(&p, 30.0, 30.0, 1e9, DEFAULT_K).unwrap();
            assert_eq!(c.los, want, "d = {d}");
        }
    }

    #[test]
    fn hill_blocks_and_fresnel_ratio_reported() {
        let mut h = vec![0.0; 101];
        h[50] = 40.0;
        let p = Profile::from_heights(10_000.0, &h);
        let c = los_clearance(&p, 30.0, 30.0, 2.4e9, DEFAULT_K).unwrap();
        assert!(!c.los);
        assert_eq!(c.min_clearance_index, 50);
        let bulge = earth_bulge_m(5_000.0, 5_000.0, DEFAULT_K);
        assert!((c.min_clearance_m - (30.0 - 40.0 - bulge)).abs() < 1e-9);
        h[50] = 20.0;
        let p = Profile::from_heights(10_000.0, &h);
        let c = los_clearance(&p, 30.0, 30.0, 2.4e9, DEFAULT_K).unwrap();
        assert!(c.los);
        // Clearance 10 m - bulge(0.74 m) over F1 = 17.67 m -> 0.524: LOS but not 60 % clear.
        assert!((c.min_fresnel_ratio - (10.0 - bulge) / 17.67).abs() < 1e-3);
        assert!(!c.fresnel_60_clear());
        assert!(
            los_clearance(
                &Profile::from_heights(10.0, &[0.0, 0.0]),
                1.0,
                1.0,
                1e9,
                DEFAULT_K
            )
            .is_none()
        );
    }
}
