//! Visibility with an elevation mask and optional terrain masking.

use crate::constellation::Constellation;
use crate::geo::{Geodetic, az_el_range};
use serde::{Deserialize, Serialize};

/// Mean Earth radius used for terrain-horizon geometry, m.
const R_EARTH: f64 = 6_371_000.0;

/// How to sample terrain when computing the horizon.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct TerrainMask {
    /// Farthest terrain considered, m.
    pub max_distance_m: f64,
    /// Sample spacing, m.
    pub step_m: f64,
    /// Receiver antenna height above the local ground, m.
    pub antenna_agl_m: f64,
}

impl Default for TerrainMask {
    fn default() -> Self {
        Self {
            max_distance_m: 50_000.0,
            step_m: 250.0,
            antenna_agl_m: 2.0,
        }
    }
}

/// Elevation closure `(lat_deg, lon_deg) -> metres above mean sea level` (or `None`
/// where there is no data) together with the sampling settings.
pub type Terrain<'a> = (&'a dyn Fn(f64, f64) -> Option<f64>, TerrainMask);

/// A satellite above the mask.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct VisibleSat {
    pub id: String,
    pub az_deg: f64,
    pub el_deg: f64,
    pub range_m: f64,
}

/// Point reached from (`lat`, `lon`) going `dist_m` along `az_deg` on a sphere.
fn destination(lat_deg: f64, lon_deg: f64, az_deg: f64, dist_m: f64) -> (f64, f64) {
    let (lat, lon, az) = (
        lat_deg.to_radians(),
        lon_deg.to_radians(),
        az_deg.to_radians(),
    );
    let d = dist_m / R_EARTH;
    let lat2 = (lat.sin() * d.cos() + lat.cos() * d.sin() * az.cos())
        .clamp(-1.0, 1.0)
        .asin();
    let lon2 = lon + (az.sin() * d.sin() * lat.cos()).atan2(d.cos() - lat.sin() * lat2.sin());
    (
        lat2.to_degrees(),
        (lon2.to_degrees() + 540.0).rem_euclid(360.0) - 180.0,
    )
}

/// Terrain horizon elevation angle (degrees) seen from `site` along `az_deg`.
///
/// `elevation(lat, lon)` returns ground height in metres above mean sea level, or `None`
/// where there is no data (such samples are skipped). The receiver stands on the ground
/// at `site` (its `alt_m` is used only if the closure has no data there) plus
/// `antenna_agl_m`. Geometry: straight rays over a spherical Earth of radius 6371 km, no
/// refraction and no diffraction (a satellite below the terrain horizon is treated as
/// blocked, which is slightly pessimistic at L band).
#[must_use]
pub fn horizon_angle_deg(
    site: Geodetic,
    az_deg: f64,
    elevation: &dyn Fn(f64, f64) -> Option<f64>,
    cfg: TerrainMask,
) -> f64 {
    let ground = elevation(site.lat_deg, site.lon_deg).unwrap_or(site.alt_m);
    let h0 = ground + cfg.antenna_agl_m;
    let step = cfg.step_m.max(1.0);
    let mut best = f64::NEG_INFINITY;
    let mut d = step;
    while d <= cfg.max_distance_m {
        let (lat, lon) = destination(site.lat_deg, site.lon_deg, az_deg, d);
        if let Some(h) = elevation(lat, lon) {
            // Height of the sample relative to the receiver's local horizontal plane.
            let rel = h - h0 - d * d / (2.0 * R_EARTH);
            best = best.max(rel.atan2(d).to_degrees());
        }
        d += step;
    }
    if best.is_finite() { best } else { -90.0 }
}

/// Satellites of `constellation` visible from `site` at `t_s` (seconds after the
/// constellation epoch): elevation at or above `mask_deg` and, when a terrain closure is
/// given, above the terrain horizon along the satellite's azimuth. Sorted by slot order.
#[must_use]
pub fn visible_sats(
    constellation: &Constellation,
    site: Geodetic,
    t_s: f64,
    mask_deg: f64,
    terrain: Option<Terrain<'_>>,
) -> Vec<VisibleSat> {
    let mut out = Vec::new();
    for (id, p) in constellation.all_ecef(t_s) {
        let a = az_el_range(site, p);
        if a.el_deg < mask_deg {
            continue;
        }
        if let Some((f, cfg)) = terrain {
            if a.el_deg < horizon_angle_deg(site, a.az_deg, f, cfg) {
                continue;
            }
        }
        out.push(VisibleSat {
            id,
            az_deg: a.az_deg,
            el_deg: a.el_deg,
            range_m: a.range_m,
        });
    }
    out
}
