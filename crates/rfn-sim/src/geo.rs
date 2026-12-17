//! Local tangent-plane (east/north) conversions around a site origin.
//!
//! Equirectangular approximation: accurate to well under a metre over the
//! <= 100 km site radius that scenarios allow.

/// Mean Earth radius (m).
pub const EARTH_RADIUS_M: f64 = 6_371_008.8;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LatLon {
    pub lat: f64,
    pub lon: f64,
}

/// (east, north) metres of `p` relative to `origin`.
pub fn to_enu(origin: LatLon, p: LatLon) -> (f64, f64) {
    let n = (p.lat - origin.lat).to_radians() * EARTH_RADIUS_M;
    let e = (p.lon - origin.lon).to_radians() * EARTH_RADIUS_M * origin.lat.to_radians().cos();
    (e, n)
}

/// Inverse of [`to_enu`].
pub fn from_enu(origin: LatLon, east: f64, north: f64) -> LatLon {
    let lat = origin.lat + (north / EARTH_RADIUS_M).to_degrees();
    let lon = origin.lon + (east / (EARTH_RADIUS_M * origin.lat.to_radians().cos())).to_degrees();
    LatLon { lat, lon }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrip() {
        let o = LatLon {
            lat: 43.85,
            lon: -79.03,
        };
        for &(e, n) in &[(0.0, 0.0), (1234.5, -987.6), (-50_000.0, 50_000.0)] {
            let p = from_enu(o, e, n);
            let (e2, n2) = to_enu(o, p);
            assert!((e - e2).abs() < 1e-6 && (n - n2).abs() < 1e-6);
        }
    }

    #[test]
    fn one_degree_north_is_about_111_km() {
        let o = LatLon {
            lat: 43.85,
            lon: -79.03,
        };
        let (_, n) = to_enu(
            o,
            LatLon {
                lat: 44.85,
                lon: -79.03,
            },
        );
        assert!((n - 111_195.0).abs() < 50.0);
    }
}
