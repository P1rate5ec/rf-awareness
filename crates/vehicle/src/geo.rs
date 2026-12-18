//! Local east-north-up frame on the WGS-84 ellipsoid.

use crate::math::{DEG, cos, sin};
use serde::{Deserialize, Serialize};

const WGS84_A: f64 = 6_378_137.0;
const WGS84_F: f64 = 1.0 / 298.257_223_563;

/// A point on Earth.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct GeoPoint {
    /// WGS-84 latitude, degrees.
    pub lat_deg: f64,
    /// WGS-84 longitude, degrees.
    pub lon_deg: f64,
    /// Altitude above mean sea level, m.
    pub alt_msl_m: f64,
}

/// Local tangent frame at an origin: east, north, up in metres.
///
/// Uses the WGS-84 meridional and prime-vertical radii of curvature at the origin and
/// the cosine of the mid latitude. The conversion is exactly invertible. It is a local
/// approximation meant for tens of kilometres around the origin, not a geodesic solver.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct LocalFrame {
    origin: GeoPoint,
    m_per_rad_north: f64,
    m_per_rad_east_equiv: f64,
}

impl LocalFrame {
    /// Frame with its origin at `origin`.
    pub fn new(origin: GeoPoint) -> Self {
        let e2 = WGS84_F * (2.0 - WGS84_F);
        let s = sin(origin.lat_deg * DEG);
        let w2 = 1.0 - e2 * s * s;
        let w = w2.sqrt();
        let meridional = WGS84_A * (1.0 - e2) / (w2 * w);
        let prime_vertical = WGS84_A / w;
        Self {
            origin,
            m_per_rad_north: meridional + origin.alt_msl_m,
            m_per_rad_east_equiv: prime_vertical + origin.alt_msl_m,
        }
    }

    /// The origin.
    pub fn origin(&self) -> GeoPoint {
        self.origin
    }

    /// East-north-up offset in metres to a geographic point.
    pub fn to_geo(&self, enu: [f64; 3]) -> GeoPoint {
        let lat = self.origin.lat_deg + enu[1] / self.m_per_rad_north / DEG;
        let mid = 0.5 * (lat + self.origin.lat_deg) * DEG;
        let lon = self.origin.lon_deg + enu[0] / (self.m_per_rad_east_equiv * cos(mid)) / DEG;
        GeoPoint {
            lat_deg: lat,
            lon_deg: lon,
            alt_msl_m: self.origin.alt_msl_m + enu[2],
        }
    }

    /// Geographic point to east-north-up offset in metres.
    pub fn to_enu(&self, p: &GeoPoint) -> [f64; 3] {
        let mid = 0.5 * (p.lat_deg + self.origin.lat_deg) * DEG;
        let mut dlon = p.lon_deg - self.origin.lon_deg;
        if dlon > 180.0 {
            dlon -= 360.0;
        } else if dlon < -180.0 {
            dlon += 360.0;
        }
        [
            dlon * DEG * self.m_per_rad_east_equiv * cos(mid),
            (p.lat_deg - self.origin.lat_deg) * DEG * self.m_per_rad_north,
            p.alt_msl_m - self.origin.alt_msl_m,
        ]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn degree_lengths_match_published_wgs84_values() {
        // Published WGS-84 lengths of one degree (Wikipedia "Latitude", table "Length of
        // one degree of latitude"; same numbers follow from the NGA series
        // 111132.92 - 559.82 cos 2phi + 1.175 cos 4phi).
        // phi: (metres per degree of latitude, metres per degree of longitude)
        let table = [
            (0.0, 110_574.0, 111_320.0),
            (15.0, 110_649.0, 107_550.0),
            (30.0, 110_852.0, 96_486.0),
            (45.0, 111_132.0, 78_847.0),
            (60.0, 111_412.0, 55_800.0),
            (75.0, 111_618.0, 28_902.0),
        ];
        for (lat, per_lat, per_lon) in table {
            // Half a degree either side, to compare with the published arc lengths.
            let f = LocalFrame::new(GeoPoint {
                lat_deg: lat,
                lon_deg: 10.0,
                alt_msl_m: 0.0,
            });
            let n = f.to_enu(&GeoPoint {
                lat_deg: lat + 0.01,
                lon_deg: 10.0,
                alt_msl_m: 0.0,
            });
            let e = f.to_enu(&GeoPoint {
                lat_deg: lat,
                lon_deg: 10.01,
                alt_msl_m: 0.0,
            });
            assert!(
                (n[1] * 100.0 - per_lat).abs() < 2.0,
                "lat {lat}: {}",
                n[1] * 100.0
            );
            assert!(
                (e[0] * 100.0 - per_lon).abs() < 2.0,
                "lat {lat}: {}",
                e[0] * 100.0
            );
        }
    }

    #[test]
    fn round_trip_is_exact_to_rounding() {
        let f = LocalFrame::new(GeoPoint {
            lat_deg: 43.85,
            lon_deg: -79.03,
            alt_msl_m: 170.0,
        });
        for enu in [
            [0.0, 0.0, 0.0],
            [1500.0, -2300.0, 80.0],
            [-40_000.0, 25_000.0, -10.0],
        ] {
            let g = f.to_geo(enu);
            let back = f.to_enu(&g);
            for i in 0..3 {
                assert!((back[i] - enu[i]).abs() < 1e-6, "{enu:?} -> {back:?}");
            }
        }
    }
}
