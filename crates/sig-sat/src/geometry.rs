//! GEO look angles and LEO pass geometry.

use crate::{C_M_S, SatError};
use serde::{Deserialize, Serialize};

const WGS84_A: f64 = 6_378_137.0;
const WGS84_F: f64 = 1.0 / 298.257_223_563;
/// Geostationary orbit radius from the Earth's centre, m.
pub const GEO_RADIUS_M: f64 = 42_164_170.0;

/// A ground site.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Site {
    pub lat_deg: f64,
    pub lon_deg: f64,
    pub alt_m: f64,
}

/// Look geometry from a site to a satellite.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct GeoLook {
    /// Azimuth clockwise from true north, degrees.
    pub az_deg: f64,
    /// Geometric elevation (no refraction), degrees. Negative: below the horizon.
    pub el_deg: f64,
    pub slant_range_m: f64,
    /// One-way propagation delay, s.
    pub delay_s: f64,
}

fn site_ecef(s: Site) -> [f64; 3] {
    let e2 = WGS84_F * (2.0 - WGS84_F);
    let (sl, cl) = s.lat_deg.to_radians().sin_cos();
    let (so, co) = s.lon_deg.to_radians().sin_cos();
    let n = WGS84_A / (1.0 - e2 * sl * sl).sqrt();
    [
        (n + s.alt_m) * cl * co,
        (n + s.alt_m) * cl * so,
        (n * (1.0 - e2) + s.alt_m) * sl,
    ]
}

fn look(site: Site, target: [f64; 3]) -> GeoLook {
    let s = site_ecef(site);
    let d = [target[0] - s[0], target[1] - s[1], target[2] - s[2]];
    let (sl, cl) = site.lat_deg.to_radians().sin_cos();
    let (so, co) = site.lon_deg.to_radians().sin_cos();
    let e = -so * d[0] + co * d[1];
    let n = -sl * co * d[0] - sl * so * d[1] + cl * d[2];
    let u = cl * co * d[0] + cl * so * d[1] + sl * d[2];
    let range = (e * e + n * n + u * u).sqrt();
    GeoLook {
        az_deg: e.atan2(n).to_degrees().rem_euclid(360.0),
        el_deg: (u / range.max(1e-9)).clamp(-1.0, 1.0).asin().to_degrees(),
        slant_range_m: range,
        delay_s: range / C_M_S,
    }
}

/// Look angles, slant range and delay from `site` to a geostationary satellite at
/// longitude `sat_lon_deg` (east positive), on the WGS-84 ellipsoid.
#[must_use]
pub fn geo_look(site: Site, sat_lon_deg: f64) -> GeoLook {
    let (so, co) = sat_lon_deg.to_radians().sin_cos();
    look(site, [GEO_RADIUS_M * co, GEO_RADIUS_M * so, 0.0])
}

/// Textbook spherical-Earth formulas (Earth radius 6378.137 km, site at sea level), kept
/// as an independent cross-check of [`geo_look`]: with central angle `g`,
/// `cos g = cos(lat) cos(dlon)`, `d = sqrt(R^2 + r^2 - 2 R r cos g)`,
/// `el = atan((cos g - R/r) / sin g)`.
#[must_use]
pub fn geo_look_spherical(lat_deg: f64, lon_deg: f64, sat_lon_deg: f64) -> GeoLook {
    let lat = lat_deg.to_radians();
    let dl = (sat_lon_deg - lon_deg).to_radians();
    let cg = lat.cos() * dl.cos();
    let sg = (1.0 - cg * cg).max(0.0).sqrt();
    let range = (WGS84_A * WGS84_A + GEO_RADIUS_M * GEO_RADIUS_M
        - 2.0 * WGS84_A * GEO_RADIUS_M * cg)
        .sqrt();
    let el = if sg < 1e-12 {
        90.0
    } else {
        ((cg - WGS84_A / GEO_RADIUS_M) / sg).atan().to_degrees()
    };
    // Bearing to the sub-satellite point (latitude 0).
    let az = dl
        .sin()
        .atan2(-lat.sin() * dl.cos())
        .to_degrees()
        .rem_euclid(360.0);
    GeoLook {
        az_deg: az,
        el_deg: el,
        slant_range_m: range,
        delay_s: range / C_M_S,
    }
}

/// One pass of a low-orbit satellite over a site. Times are minutes after the TLE epoch.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct LeoPass {
    pub rise_min: f64,
    pub set_min: f64,
    pub max_el_min: f64,
    pub max_el_deg: f64,
    /// Slant range at maximum elevation, m.
    pub min_range_m: f64,
}

/// A satellite propagated from a two-line element set with SGP4 (`sgp4` crate).
pub struct LeoSat {
    constants: sgp4::Constants,
    /// TLE epoch, Julian years since J2000 (as the `sgp4` crate defines it).
    epoch_years: f64,
}

impl LeoSat {
    /// Parse a TLE (two lines, without the name line).
    pub fn from_tle(line1: &str, line2: &str) -> Result<Self, SatError> {
        let elements = sgp4::Elements::from_tle(None, line1.as_bytes(), line2.as_bytes())
            .map_err(|e| SatError::Tle(e.to_string()))?;
        let constants =
            sgp4::Constants::from_elements(&elements).map_err(|e| SatError::Tle(e.to_string()))?;
        Ok(Self {
            constants,
            epoch_years: elements.epoch(),
        })
    }

    /// Earth-fixed position (m) `minutes` after the TLE epoch. SGP4 gives TEME; it is
    /// rotated by Greenwich mean sidereal time only (polar motion and the TEME/true
    /// equinox difference are ignored: tens of metres, irrelevant for link geometry).
    pub fn ecef(&self, minutes: f64) -> Result<[f64; 3], SatError> {
        let p = self
            .constants
            .propagate(sgp4::MinutesSinceEpoch(minutes))
            .map_err(|e| SatError::Propagation(e.to_string()))?;
        let gmst = sgp4::iau_epoch_to_sidereal_time(self.epoch_years + minutes / 525_960.0);
        let (s, c) = gmst.sin_cos();
        let [x, y, z] = p.position;
        Ok([
            (c * x + s * y) * 1000.0,
            (-s * x + c * y) * 1000.0,
            z * 1000.0,
        ])
    }

    /// Look geometry from `site` at `minutes` after the TLE epoch.
    pub fn look(&self, site: Site, minutes: f64) -> Result<GeoLook, SatError> {
        Ok(look(site, self.ecef(minutes)?))
    }

    /// Passes above `mask_deg` between `start_min` and `end_min` (minutes after the TLE
    /// epoch), found by stepping every `step_s` seconds and bisecting the crossings.
    /// A pass already in progress at `start_min` starts there; one still in progress at
    /// `end_min` ends there. SGP4 accuracy degrades with TLE age (about 1 to 3 km per
    /// day), so use windows within a few days of the epoch.
    pub fn passes(
        &self,
        site: Site,
        start_min: f64,
        end_min: f64,
        mask_deg: f64,
        step_s: f64,
    ) -> Result<Vec<LeoPass>, SatError> {
        if !(step_s > 0.0 && end_min > start_min) {
            return Err(SatError::Invalid("need step_s > 0 and end_min > start_min"));
        }
        let step = step_s / 60.0;
        let el = |t: f64| self.look(site, t).map(|l| l.el_deg - mask_deg);
        let cross = |mut lo: f64, mut hi: f64, rising: bool| -> Result<f64, SatError> {
            for _ in 0..30 {
                let mid = 0.5 * (lo + hi);
                if (el(mid)? >= 0.0) == rising {
                    hi = mid;
                } else {
                    lo = mid;
                }
            }
            Ok(0.5 * (lo + hi))
        };
        let mut out = Vec::new();
        let mut t = start_min;
        let mut prev = el(t)?;
        let mut rise = (prev >= 0.0).then_some(t);
        let mut best = (t, prev);
        loop {
            let next_t = (t + step).min(end_min);
            let cur = el(next_t)?;
            if prev < 0.0 && cur >= 0.0 {
                rise = Some(cross(t, next_t, true)?);
                best = (next_t, cur);
            }
            if cur >= 0.0 && cur > best.1 {
                best = (next_t, cur);
            }
            let ending = prev >= 0.0 && cur < 0.0;
            if let Some(r) = rise.filter(|_| ending || (next_t >= end_min && cur >= 0.0)) {
                let set = if ending {
                    cross(t, next_t, false)?
                } else {
                    end_min
                };
                // Refine the maximum with a golden-section-free ternary search.
                let (mut lo, mut hi) = ((best.0 - step).max(r), (best.0 + step).min(set));
                for _ in 0..40 {
                    let (a, b) = (lo + (hi - lo) / 3.0, hi - (hi - lo) / 3.0);
                    if el(a)? < el(b)? {
                        lo = a;
                    } else {
                        hi = b;
                    }
                }
                let tm = 0.5 * (lo + hi);
                let l = self.look(site, tm)?;
                out.push(LeoPass {
                    rise_min: r,
                    set_min: set,
                    max_el_min: tm,
                    max_el_deg: l.el_deg,
                    min_range_m: l.slant_range_m,
                });
                rise = None;
                best = (next_t, f64::NEG_INFINITY);
            }
            if next_t >= end_min {
                break;
            }
            t = next_t;
            prev = cur;
        }
        Ok(out)
    }
}
