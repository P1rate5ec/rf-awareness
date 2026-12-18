//! WGS-84 conversions and local azimuth/elevation.

use serde::{Deserialize, Serialize};

/// WGS-84 semi-major axis, m.
pub const WGS84_A: f64 = 6_378_137.0;
/// WGS-84 flattening.
pub const WGS84_F: f64 = 1.0 / 298.257_223_563;
/// WGS-84 Earth rotation rate, rad/s.
pub const OMEGA_E: f64 = 7.292_115_146_7e-5;
/// WGS-84 gravitational parameter, m^3/s^2.
pub const MU: f64 = 3.986_005e14;

/// Geodetic position. Altitude is height above the WGS-84 ellipsoid here; the
/// difference from mean sea level (geoid, up to about 100 m) does not matter for
/// satellite geometry.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Geodetic {
    pub lat_deg: f64,
    pub lon_deg: f64,
    pub alt_m: f64,
}

/// Azimuth (clockwise from true north), elevation and range.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct AzElRange {
    pub az_deg: f64,
    pub el_deg: f64,
    pub range_m: f64,
}

/// Geodetic to Earth-centred Earth-fixed, metres.
#[must_use]
pub fn geodetic_to_ecef(g: Geodetic) -> [f64; 3] {
    let e2 = WGS84_F * (2.0 - WGS84_F);
    let (sl, cl) = g.lat_deg.to_radians().sin_cos();
    let (so, co) = g.lon_deg.to_radians().sin_cos();
    let n = WGS84_A / (1.0 - e2 * sl * sl).sqrt();
    [
        (n + g.alt_m) * cl * co,
        (n + g.alt_m) * cl * so,
        (n * (1.0 - e2) + g.alt_m) * sl,
    ]
}

/// ECEF to geodetic (fixed-point iteration, converges to under 1 mm in a few rounds
/// for points from the surface to GNSS altitude).
#[must_use]
pub fn ecef_to_geodetic(p: [f64; 3]) -> Geodetic {
    let e2 = WGS84_F * (2.0 - WGS84_F);
    let lon = p[1].atan2(p[0]);
    let rho = p[0].hypot(p[1]);
    if rho < 1e-6 {
        let b = WGS84_A * (1.0 - WGS84_F);
        return Geodetic {
            lat_deg: if p[2] >= 0.0 { 90.0 } else { -90.0 },
            lon_deg: 0.0,
            alt_m: p[2].abs() - b,
        };
    }
    let mut lat = p[2].atan2(rho * (1.0 - e2));
    let mut alt = 0.0;
    for _ in 0..8 {
        let sl = lat.sin();
        let n = WGS84_A / (1.0 - e2 * sl * sl).sqrt();
        alt = rho / lat.cos() - n;
        lat = p[2].atan2(rho * (1.0 - e2 * n / (n + alt)));
    }
    Geodetic {
        lat_deg: lat.to_degrees(),
        lon_deg: lon.to_degrees(),
        alt_m: alt,
    }
}

/// East, north, up components of the vector from `site` to the ECEF point `target`.
#[must_use]
pub fn enu(site: Geodetic, target: [f64; 3]) -> [f64; 3] {
    let s = geodetic_to_ecef(site);
    let d = [target[0] - s[0], target[1] - s[1], target[2] - s[2]];
    let (sl, cl) = site.lat_deg.to_radians().sin_cos();
    let (so, co) = site.lon_deg.to_radians().sin_cos();
    [
        -so * d[0] + co * d[1],
        -sl * co * d[0] - sl * so * d[1] + cl * d[2],
        cl * co * d[0] + cl * so * d[1] + sl * d[2],
    ]
}

/// Geometric azimuth, elevation and range from `site` to an ECEF point (no refraction).
#[must_use]
pub fn az_el_range(site: Geodetic, target: [f64; 3]) -> AzElRange {
    let [e, n, u] = enu(site, target);
    let range = (e * e + n * n + u * u).sqrt();
    let az = e.atan2(n).to_degrees().rem_euclid(360.0);
    let el = if range > 0.0 {
        (u / range).clamp(-1.0, 1.0).asin().to_degrees()
    } else {
        90.0
    };
    AzElRange {
        az_deg: az,
        el_deg: el,
        range_m: range,
    }
}
