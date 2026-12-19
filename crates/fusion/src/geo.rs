//! WGS-84 geodetic <-> local East-North-Up (ENU) conversion around a site origin.
//!
//! Exact ECEF-based transform (not a flat-earth approximation), so it stays accurate
//! for the whole site and beyond. Altitudes are WGS-84 ellipsoidal heights (HAE), as in
//! [`GeoPoint`].

use rfn_types::GeoPoint;
use serde::{Deserialize, Serialize};

const WGS84_A: f64 = 6_378_137.0;
const WGS84_F: f64 = 1.0 / 298.257_223_563;
const WGS84_E2: f64 = WGS84_F * (2.0 - WGS84_F);

/// Point in a local ENU frame, metres.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Enu {
    pub e: f64,
    pub n: f64,
    pub u: f64,
}

impl Enu {
    pub const fn new(e: f64, n: f64, u: f64) -> Self {
        Self { e, n, u }
    }
    /// Horizontal (east/north) distance to `other`, metres.
    pub fn horizontal_distance(&self, other: &Enu) -> f64 {
        (self.e - other.e).hypot(self.n - other.n)
    }
}

/// Latitude in degrees of a [`GeoPoint`].
pub fn lat_deg(p: &GeoPoint) -> f64 {
    f64::from(p.lat_e7) * 1e-7
}
/// Longitude in degrees of a [`GeoPoint`].
pub fn lon_deg(p: &GeoPoint) -> f64 {
    f64::from(p.lon_e7) * 1e-7
}
/// Altitude in metres (HAE) of a [`GeoPoint`], if present.
pub fn alt_m(p: &GeoPoint) -> Option<f64> {
    p.alt_dm.map(|d| f64::from(d) * 0.1)
}

/// Build a [`GeoPoint`] from degrees / metres (rounded to the wire resolution).
pub fn geo_point(lat_deg: f64, lon_deg: f64, alt_m: Option<f64>) -> GeoPoint {
    GeoPoint {
        lat_e7: (lat_deg * 1e7).round() as i32,
        lon_e7: (lon_deg * 1e7).round() as i32,
        alt_dm: alt_m.map(|a| (a * 10.0).round() as i32),
    }
}

fn geodetic_to_ecef(lat: f64, lon: f64, h: f64) -> [f64; 3] {
    let (sl, cl) = lat.to_radians().sin_cos();
    let (so, co) = lon.to_radians().sin_cos();
    let n = WGS84_A / (1.0 - WGS84_E2 * sl * sl).sqrt();
    [
        (n + h) * cl * co,
        (n + h) * cl * so,
        (n * (1.0 - WGS84_E2) + h) * sl,
    ]
}

fn ecef_to_geodetic(x: f64, y: f64, z: f64) -> (f64, f64, f64) {
    let lon = y.atan2(x);
    let p = x.hypot(y);
    // Iterative solution; converges to sub-millimetre in a few rounds near the surface.
    let mut lat = z.atan2(p * (1.0 - WGS84_E2));
    let mut h = 0.0;
    for _ in 0..6 {
        let sl = lat.sin();
        let n = WGS84_A / (1.0 - WGS84_E2 * sl * sl).sqrt();
        h = p / lat.cos() - n;
        lat = z.atan2(p * (1.0 - WGS84_E2 * n / (n + h)));
    }
    (lat.to_degrees(), lon.to_degrees(), h)
}

/// A local tangent-plane frame anchored at the site origin.
#[derive(Clone, Copy, Debug)]
pub struct LocalFrame {
    origin_h: f64,
    ecef0: [f64; 3],
    sin_lat: f64,
    cos_lat: f64,
    sin_lon: f64,
    cos_lon: f64,
}

impl LocalFrame {
    /// Frame around `origin`. A missing origin altitude is taken as 0 m HAE.
    pub fn new(origin: GeoPoint) -> Self {
        let lat = lat_deg(&origin);
        let lon = lon_deg(&origin);
        let h = alt_m(&origin).unwrap_or(0.0);
        let (sin_lat, cos_lat) = lat.to_radians().sin_cos();
        let (sin_lon, cos_lon) = lon.to_radians().sin_cos();
        Self {
            origin_h: h,
            ecef0: geodetic_to_ecef(lat, lon, h),
            sin_lat,
            cos_lat,
            sin_lon,
            cos_lon,
        }
    }

    /// Altitude of the origin, metres HAE.
    pub fn origin_alt_m(&self) -> f64 {
        self.origin_h
    }

    /// Convert to ENU. A point without altitude is placed at the origin's altitude.
    pub fn to_enu(&self, p: &GeoPoint) -> Enu {
        let h = alt_m(p).unwrap_or(self.origin_h);
        let x = geodetic_to_ecef(lat_deg(p), lon_deg(p), h);
        let d = [
            x[0] - self.ecef0[0],
            x[1] - self.ecef0[1],
            x[2] - self.ecef0[2],
        ];
        let e = -self.sin_lon * d[0] + self.cos_lon * d[1];
        let n = -self.sin_lat * self.cos_lon * d[0] - self.sin_lat * self.sin_lon * d[1]
            + self.cos_lat * d[2];
        let u = self.cos_lat * self.cos_lon * d[0]
            + self.cos_lat * self.sin_lon * d[1]
            + self.sin_lat * d[2];
        Enu { e, n, u }
    }

    /// Convert back to WGS-84. `with_alt = false` leaves `alt_dm` as `None`.
    pub fn to_geo(&self, p: Enu, with_alt: bool) -> GeoPoint {
        let dx = -self.sin_lon * p.e - self.sin_lat * self.cos_lon * p.n
            + self.cos_lat * self.cos_lon * p.u;
        let dy = self.cos_lon * p.e - self.sin_lat * self.sin_lon * p.n
            + self.cos_lat * self.sin_lon * p.u;
        let dz = self.cos_lat * p.n + self.sin_lat * p.u;
        let (lat, lon, h) =
            ecef_to_geodetic(self.ecef0[0] + dx, self.ecef0[1] + dy, self.ecef0[2] + dz);
        geo_point(lat, lon, with_alt.then_some(h))
    }
}

/// Horizontal great-circle-ish distance between two points, metres (via a local frame
/// at `a`; accurate for the distances a site cares about).
pub fn horizontal_distance_m(a: &GeoPoint, b: &GeoPoint) -> f64 {
    let f = LocalFrame::new(GeoPoint { alt_dm: None, ..*a });
    let pb = f.to_enu(&GeoPoint { alt_dm: None, ..*b });
    pb.e.hypot(pb.n)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ajax() -> GeoPoint {
        geo_point(43.8509, -79.0204, Some(100.0))
    }

    #[test]
    fn origin_maps_to_zero() {
        let f = LocalFrame::new(ajax());
        let p = f.to_enu(&ajax());
        assert!(p.e.abs() < 1e-6 && p.n.abs() < 1e-6 && p.u.abs() < 1e-6);
    }

    #[test]
    fn one_millidegree_north_is_about_111_m() {
        let f = LocalFrame::new(ajax());
        let p = f.to_enu(&geo_point(43.8519, -79.0204, Some(100.0)));
        assert!((p.n - 111.1).abs() < 0.5, "{p:?}");
        assert!(p.e.abs() < 0.01);
    }

    #[test]
    fn roundtrip() {
        let f = LocalFrame::new(ajax());
        let q = Enu::new(1234.5, -987.6, 55.0);
        let g = f.to_geo(q, true);
        let back = f.to_enu(&g);
        // Wire resolution is 1e-7 deg (~1 cm) and 1 dm.
        assert!(
            (back.e - q.e).abs() < 0.05
                && (back.n - q.n).abs() < 0.05
                && (back.u - q.u).abs() < 0.1
        );
    }
}
