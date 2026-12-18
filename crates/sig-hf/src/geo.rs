//! Great-circle and hop geometry on a spherical Earth with a mirror-like reflection at
//! a virtual height.
//!
//! Source: K. Davies, "Ionospheric Radio" (IEE, 1990), chapter 6 (oblique propagation,
//! secant law, curved-Earth geometry). The Earth is a sphere of radius 6371 km.

use serde::{Deserialize, Serialize};

/// Mean Earth radius, m.
pub const EARTH_RADIUS_M: f64 = 6_371_000.0;

/// A place on the Earth (WGS-84 latitude and longitude, degrees).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Site {
    /// Latitude, degrees north.
    pub lat_deg: f64,
    /// Longitude, degrees east.
    pub lon_deg: f64,
}

impl Site {
    /// New site.
    #[must_use]
    pub fn new(lat_deg: f64, lon_deg: f64) -> Self {
        Self { lat_deg, lon_deg }
    }
}

/// Great-circle distance by the haversine formula, m.
#[must_use]
pub fn great_circle_m(a: Site, b: Site) -> f64 {
    let (p1, p2) = (a.lat_deg.to_radians(), b.lat_deg.to_radians());
    let dp = p2 - p1;
    let dl = (b.lon_deg - a.lon_deg).to_radians();
    let h = (dp / 2.0).sin().powi(2) + p1.cos() * p2.cos() * (dl / 2.0).sin().powi(2);
    2.0 * EARTH_RADIUS_M * h.sqrt().clamp(0.0, 1.0).asin()
}

/// Point a fraction `f` (0 to 1) of the way from `a` to `b` along the great circle.
#[must_use]
pub fn intermediate_point(a: Site, b: Site, f: f64) -> Site {
    let delta = great_circle_m(a, b) / EARTH_RADIUS_M;
    if delta < 1e-9 || (std::f64::consts::PI - delta).abs() < 1e-9 {
        // Same point, or antipodal (no unique great circle): interpolate linearly.
        return Site::new(
            a.lat_deg + (b.lat_deg - a.lat_deg) * f,
            a.lon_deg + (b.lon_deg - a.lon_deg) * f,
        );
    }
    let (p1, l1) = (a.lat_deg.to_radians(), a.lon_deg.to_radians());
    let (p2, l2) = (b.lat_deg.to_radians(), b.lon_deg.to_radians());
    let s = delta.sin();
    let wa = ((1.0 - f) * delta).sin() / s;
    let wb = (f * delta).sin() / s;
    let x = wa * p1.cos() * l1.cos() + wb * p2.cos() * l2.cos();
    let y = wa * p1.cos() * l1.sin() + wb * p2.cos() * l2.sin();
    let z = wa * p1.sin() + wb * p2.sin();
    Site::new(z.atan2(x.hypot(y)).to_degrees(), y.atan2(x).to_degrees())
}

/// Geometry of one hop.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct HopGeometry {
    /// Ground distance covered by the hop, m.
    pub hop_distance_m: f64,
    /// Virtual reflection height, m.
    pub virtual_height_m: f64,
    /// Take-off (elevation) angle at the ground, degrees. Negative when the hop is
    /// longer than the geometric limit for this height.
    pub elevation_deg: f64,
    /// Angle of incidence at the reflection point, measured from the vertical, degrees.
    pub incidence_deg: f64,
    /// Length of the up and down ray together, m.
    pub slant_m: f64,
}

impl HopGeometry {
    /// The secant-law factor `sec(incidence)`: MUF over this hop divided by the
    /// vertical critical frequency.
    #[must_use]
    pub fn obliquity_factor(&self) -> f64 {
        1.0 / self.incidence_deg.to_radians().cos().max(1e-6)
    }
}

/// Geometry of a hop of ground length `hop_distance_m` reflected at `virtual_height_m`.
///
/// With `theta = d / (2 R)`: `tan(elevation) = (cos(theta) - R / (R + h)) / sin(theta)`
/// and `sin(incidence) = R cos(elevation) / (R + h)`.
#[must_use]
pub fn hop_geometry(hop_distance_m: f64, virtual_height_m: f64) -> HopGeometry {
    let r = EARTH_RADIUS_M;
    let rh = r + virtual_height_m;
    let theta = (hop_distance_m.max(0.0) / (2.0 * r)).min(std::f64::consts::FRAC_PI_2);
    let elevation = (theta.cos() - r / rh).atan2(theta.sin());
    let half_slant = (r * r + rh * rh - 2.0 * r * rh * theta.cos())
        .max(0.0)
        .sqrt();
    let sin_inc = (r * elevation.cos() / rh).clamp(-1.0, 1.0);
    HopGeometry {
        hop_distance_m,
        virtual_height_m,
        elevation_deg: elevation.to_degrees(),
        incidence_deg: sin_inc.asin().to_degrees(),
        slant_m: 2.0 * half_slant,
    }
}

/// `sec` of the incidence angle at height `height_m` for a ray leaving the ground at
/// `elevation_deg`.
#[must_use]
pub fn secant_at_height(elevation_deg: f64, height_m: f64) -> f64 {
    let s = EARTH_RADIUS_M * elevation_deg.to_radians().cos() / (EARTH_RADIUS_M + height_m);
    1.0 / (1.0 - s * s).max(1e-12).sqrt()
}

/// Longest single hop for a reflection height and a minimum take-off angle, m.
///
/// `d = 2 R (acos(R cos(e) / (R + h)) - e)`.
#[must_use]
pub fn max_hop_m(virtual_height_m: f64, min_elevation_deg: f64) -> f64 {
    let e = min_elevation_deg.to_radians();
    let c = (EARTH_RADIUS_M * e.cos() / (EARTH_RADIUS_M + virtual_height_m)).clamp(-1.0, 1.0);
    (2.0 * EARTH_RADIUS_M * (c.acos() - e)).max(0.0)
}

/// Number of equal hops needed to cover `distance_m` (at least 1).
#[must_use]
pub fn hop_count(distance_m: f64, virtual_height_m: f64, min_elevation_deg: f64) -> u32 {
    let max = max_hop_m(virtual_height_m, min_elevation_deg);
    if max <= 0.0 {
        return 1;
    }
    ((distance_m / max).ceil() as u32).max(1)
}

/// Skip distance for one hop: the shortest ground distance at which a frequency
/// `frequency_hz` above the vertical critical frequency `critical_hz` is returned by a
/// layer at `virtual_height_m`, m.
///
/// `Some(0.0)` when the frequency is at or below the critical frequency (no skip
/// zone). `None` when the frequency is above the layer's MUF even at grazing
/// incidence, so the layer returns nothing at any single-hop distance.
#[must_use]
pub fn skip_distance_m(frequency_hz: f64, critical_hz: f64, virtual_height_m: f64) -> Option<f64> {
    if critical_hz <= 0.0 {
        return None;
    }
    let need = frequency_hz / critical_hz;
    if need <= 1.0 {
        return Some(0.0);
    }
    let mut hi = max_hop_m(virtual_height_m, 0.0);
    if hop_geometry(hi, virtual_height_m).obliquity_factor() < need {
        return None;
    }
    let mut lo = 0.0;
    for _ in 0..60 {
        let mid = 0.5 * (lo + hi);
        if hop_geometry(mid, virtual_height_m).obliquity_factor() >= need {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    Some(hi)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn great_circle_known_distances() {
        // A quarter of the circumference: pi/2 * 6371 km = 10007.5 km.
        let d = great_circle_m(Site::new(0.0, 0.0), Site::new(0.0, 90.0));
        assert!((d - 10_007_543.0).abs() < 10.0);
        // London (51.5074, -0.1278) to New York (40.7128, -74.0060): 5570 km on the
        // 6371 km sphere (standard haversine example).
        let d = great_circle_m(Site::new(51.5074, -0.1278), Site::new(40.7128, -74.0060));
        assert!((d / 1e3 - 5570.0).abs() < 5.0, "{d}");
        let mid = intermediate_point(Site::new(0.0, 0.0), Site::new(0.0, 90.0), 0.5);
        assert!(mid.lat_deg.abs() < 1e-9 && (mid.lon_deg - 45.0).abs() < 1e-9);
        // Midpoint of a mid-latitude east-west path lies poleward of the end latitude.
        let mid = intermediate_point(Site::new(45.0, -60.0), Site::new(45.0, 60.0), 0.5);
        assert!(mid.lat_deg > 60.0 && mid.lon_deg.abs() < 1e-6);
    }

    /// Textbook single-hop limits (Davies 1990 ch. 6; ARRL Handbook propagation
    /// chapter): about 2000 to 2400 km for the E layer and about 4000 km for F2.
    /// Exact geometry at zero elevation: 2 R acos(R / (R + h)) = 2351 km for 110 km
    /// and 3836 km for 300 km, 4401 km for 400 km.
    #[test]
    fn max_single_hop() {
        assert!((max_hop_m(110e3, 0.0) / 1e3 - 2351.0).abs() < 3.0);
        assert!((max_hop_m(300e3, 0.0) / 1e3 - 3836.0).abs() < 3.0);
        assert!((max_hop_m(400e3, 0.0) / 1e3 - 4401.0).abs() < 4.0);
        // A 3 degree minimum take-off angle shortens the F2 hop to about 3200 km.
        let d3 = max_hop_m(300e3, 3.0);
        assert!(d3 < max_hop_m(300e3, 0.0));
        assert!((hop_geometry(d3, 300e3).elevation_deg - 3.0).abs() < 1e-6);
        assert_eq!(hop_count(1000e3, 300e3, 3.0), 1);
        assert_eq!(hop_count(d3 + 1.0, 300e3, 3.0), 2);
        assert_eq!(hop_count(9000e3, 300e3, 3.0), 3);
    }

    /// Over short distances the curved-Earth factor tends to the flat-Earth secant
    /// law `sec(phi) = sqrt(1 + (d / 2h)^2)` (Davies 1990 eq. for the plane case).
    #[test]
    fn flat_earth_limit() {
        for d_km in [50.0, 200.0, 400.0] {
            let flat = (1.0f64 + (d_km / 600.0f64).powi(2)).sqrt();
            let g = hop_geometry(d_km * 1e3, 300e3);
            assert!((g.obliquity_factor() / flat - 1.0).abs() < 0.02, "{d_km}");
        }
        let v = hop_geometry(0.0, 300e3);
        assert!((v.elevation_deg - 90.0).abs() < 1e-9);
        assert!((v.obliquity_factor() - 1.0).abs() < 1e-9);
        assert!((v.slant_m - 600e3).abs() < 1e-3);
    }

    /// The 3000 km obliquity factor against Shimazaki's published relation between
    /// the F2 peak height and the M(3000)F2 factor, hmF2 = 1490 / M - 176 km
    /// (Shimazaki 1955, used in ITU-R P.1239 and P.533), i.e. M = 1490 / (h + 176):
    /// 3.50, 3.13 and 2.59 for 250, 300 and 400 km. A mirror at the peak height is a
    /// little optimistic because the real virtual height exceeds the peak height; the
    /// agreement is within 8 %.
    #[test]
    fn m3000_against_shimazaki() {
        for h_km in [250.0, 300.0, 350.0, 400.0] {
            let m = 1490.0 / (h_km + 176.0);
            let got = hop_geometry(3000e3, h_km * 1e3).obliquity_factor();
            assert!((got / m - 1.0).abs() < 0.08, "h {h_km}: {got} vs {m}");
        }
        // Hand calculation for 300 km: theta = 0.23544 rad, elevation 4.26 deg,
        // sin(phi) = 0.95239, sec(phi) = 3.28.
        let g = hop_geometry(3000e3, 300e3);
        assert!((g.elevation_deg - 4.26).abs() < 0.03);
        assert!((g.obliquity_factor() - 3.28).abs() < 0.01);
    }

    /// Grazing-incidence limit of the secant factor, 1 / sqrt(1 - (R / (R + h))^2):
    /// 3.37 for 300 km and 5.45 for 110 km (the textbook "about 3.4 for F2, about 5
    /// for E" maximum MUF factors).
    #[test]
    fn grazing_limits() {
        let f = hop_geometry(max_hop_m(300e3, 0.0), 300e3).obliquity_factor();
        let e = hop_geometry(max_hop_m(110e3, 0.0), 110e3).obliquity_factor();
        assert!((f - 3.37).abs() < 0.01, "{f}");
        assert!((e - 5.45).abs() < 0.01, "{e}");
        assert!((secant_at_height(0.0, 300e3) - f).abs() < 1e-6);
        assert!((secant_at_height(90.0, 300e3) - 1.0).abs() < 1e-9);
    }

    /// Skip distance: none at or below the critical frequency; at twice the critical
    /// frequency the flat-Earth value is 2 h sqrt(3) = 1039 km for 300 km, and the
    /// curved-Earth value is somewhat more (the ray meets a curved layer less
    /// obliquely); above 3.37 times nothing returns.
    #[test]
    fn skip_distance() {
        assert_eq!(skip_distance_m(5e6, 7e6, 300e3), Some(0.0));
        let d = skip_distance_m(14e6, 7e6, 300e3).unwrap();
        assert!(d > 1040e3 && d < 1200e3, "{d}");
        assert!((hop_geometry(d, 300e3).obliquity_factor() - 2.0).abs() < 1e-6);
        assert_eq!(skip_distance_m(28e6, 7e6, 300e3), None);
        let d3 = skip_distance_m(21e6, 7e6, 300e3).unwrap();
        assert!(d3 > 2200e3 && d3 < 2500e3, "{d3}");
    }
}
