//! Small geodesy helpers (spherical Earth; accurate to about 0.5 % at these ranges).

use rfn_types::GeoPoint;
use serde::{Deserialize, Serialize};

/// Mean Earth radius (m), IUGG.
pub const EARTH_RADIUS_M: f64 = 6_371_008.8;

/// WGS-84 latitude and longitude in degrees, optional altitude in metres.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct LatLon {
    pub lat_deg: f64,
    pub lon_deg: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub alt_m: Option<f64>,
}

impl LatLon {
    pub fn new(lat_deg: f64, lon_deg: f64) -> Self {
        Self {
            lat_deg,
            lon_deg,
            alt_m: None,
        }
    }
}

impl From<GeoPoint> for LatLon {
    fn from(p: GeoPoint) -> Self {
        Self {
            lat_deg: f64::from(p.lat_e7) * 1e-7,
            lon_deg: f64::from(p.lon_e7) * 1e-7,
            alt_m: p.alt_dm.map(|d| f64::from(d) * 0.1),
        }
    }
}

/// Great-circle ground distance in metres (haversine).
pub fn distance_m(a: LatLon, b: LatLon) -> f64 {
    let (la1, la2) = (a.lat_deg.to_radians(), b.lat_deg.to_radians());
    let dla = la2 - la1;
    let dlo = (b.lon_deg - a.lon_deg).to_radians();
    let h = (dla / 2.0).sin().powi(2) + la1.cos() * la2.cos() * (dlo / 2.0).sin().powi(2);
    2.0 * EARTH_RADIUS_M * h.sqrt().min(1.0).asin()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn one_degree_of_latitude() {
        // One degree of arc on the mean sphere: 2*pi*R/360 = 111 195 m.
        let d = distance_m(LatLon::new(43.0, -79.0), LatLon::new(44.0, -79.0));
        assert!((d - 111_195.0).abs() < 1.0, "{d}");
    }
}
