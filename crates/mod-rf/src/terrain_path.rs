//! Terrain-aware path loss for `rfn_sim::Simulator::set_path_model`.
//!
//! `loss = free space over the exact slant distance + terrain excess`, where the excess
//! is either the ITU-R P.526 Bullington diffraction loss over a terrain profile
//! (`propagation::TerrainDiffraction`) or, in ITM mode and inside ITM's validity
//! limits, the Longley-Rice attenuation relative to free space (`itm_ntia::p2p`).
//!
//! The excess is computed for endpoints snapped to a 10 m (horizontal) by 2 m
//! (vertical) lattice and cached under that key, so the answer is a pure function of
//! the inputs whatever the cache holds, and runs stay reproducible.
//!
//! Heights: the simulator's local "up" coordinate is taken as height above the local
//! ground (a drone at `alt_m = 60` flies 60 m above the terrain under it).

use std::collections::BTreeMap;
use std::sync::{Arc, Mutex};

use propagation::PathModel as _;
use rfn_sim::geo::{LatLon, from_enu};
use rfn_sim::propagation::{Enu, distance_m};
use terrain::Elevation;

/// Horizontal lattice of the cache key (m).
pub const QUANT_H_M: f64 = 10.0;
/// Vertical lattice of the cache key (m).
pub const QUANT_V_M: f64 = 2.0;
/// ITM is used from this ground distance (its documented lower limit).
pub const ITM_MIN_DISTANCE_M: f64 = 1_000.0;
/// ITM structural antenna height limits (m).
pub const ITM_HEIGHT_RANGE_M: (f64, f64) = (0.5, 3_000.0);
/// ITM frequency limits (Hz).
pub const ITM_FREQ_RANGE_HZ: (f64, f64) = (20.0e6, 20.0e9);
/// Paths shorter than this have no terrain between the ends worth a profile.
const MIN_PROFILE_DISTANCE_M: f64 = 20.0;
const MAX_CACHE_ENTRIES: usize = 400_000;

/// Which terrain model supplies the excess loss.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TerrainMode {
    /// P.526 Bullington diffraction for every path.
    Diffraction,
    /// ITM where it is valid, P.526 diffraction elsewhere.
    Itm,
}

type Cell = (i32, i32, i32);
type Key = (Cell, Cell, u32);

/// Adapter from local east/north/up metres to the terrain models.
pub struct TerrainPath {
    elev: Arc<dyn Elevation>,
    origin: LatLon,
    mode: TerrainMode,
    cache: Mutex<BTreeMap<Key, f64>>,
}

fn cell(p: Enu) -> Cell {
    (
        (p[0] / QUANT_H_M).round() as i32,
        (p[1] / QUANT_H_M).round() as i32,
        (p[2] / QUANT_V_M).round() as i32,
    )
}

impl TerrainPath {
    pub fn new(
        elev: Arc<dyn Elevation>,
        origin_lat: f64,
        origin_lon: f64,
        mode: TerrainMode,
    ) -> Self {
        Self {
            elev,
            origin: LatLon {
                lat: origin_lat,
                lon: origin_lon,
            },
            mode,
            cache: Mutex::new(BTreeMap::new()),
        }
    }

    /// Plain-language description for panels and reports.
    pub fn describe(mode: TerrainMode) -> &'static str {
        match mode {
            TerrainMode::Diffraction => {
                "free space + ITU-R P.526 Bullington diffraction over the terrain profile (no clutter, no reflections)"
            }
            TerrainMode::Itm => {
                "Longley-Rice ITM point-to-point from 1 km (median); free space + P.526 diffraction on shorter paths"
            }
        }
    }

    /// Terrain excess over free space for one lattice pair (dB, never negative).
    fn excess_db(&self, a: Cell, b: Cell, f_mhz: u32) -> f64 {
        let f_hz = f64::from(f_mhz) * 1e6;
        let pos = |c: Cell| {
            let ll = from_enu(
                self.origin,
                f64::from(c.0) * QUANT_H_M,
                f64::from(c.1) * QUANT_H_M,
            );
            ((ll.lat, ll.lon), (f64::from(c.2) * QUANT_V_M).max(0.0))
        };
        let ((pa, ha), (pb, hb)) = (pos(a), pos(b));
        let d2 = f64::from(a.0 - b.0).hypot(f64::from(a.1 - b.1)) * QUANT_H_M;
        if d2 < MIN_PROFILE_DISTANCE_M || f_hz.is_nan() || f_hz <= 0.0 {
            return 0.0;
        }
        let samples = ((d2 / 15.0).round() as usize).clamp(8, 96);
        let profile = terrain::profile(self.elev.as_ref(), pa, pb, samples);

        let in_range = |x: f64, r: (f64, f64)| x >= r.0 && x <= r.1;
        if self.mode == TerrainMode::Itm
            && d2 >= ITM_MIN_DISTANCE_M
            && in_range(ha, ITM_HEIGHT_RANGE_M)
            && in_range(hb, ITM_HEIGHT_RANGE_M)
            && in_range(f_hz, ITM_FREQ_RANGE_HZ)
        {
            let params = itm_ntia::CommonParams::new(ha, hb, f_hz);
            if let Ok(r) = itm_ntia::p2p(&profile.elevation_m, profile.step_m(), &params) {
                let excess = r.loss_db - r.free_space_loss_db;
                if excess.is_finite() {
                    return excess.max(0.0);
                }
            }
            // Outside ITM's limits after all: fall through to diffraction.
        }

        let input = propagation::PathInput::new(
            propagation::Endpoint::new(pa.0, pa.1, ha),
            propagation::Endpoint::new(pb.0, pb.1, hb),
            f_hz,
        )
        .with_profile(profile);
        propagation::TerrainDiffraction::bullington()
            .path_loss(&input)
            .ok()
            .and_then(|r| r.component("diffraction"))
            .filter(|x| x.is_finite())
            .map_or(0.0, |x| x.max(0.0))
    }
}

impl rfn_sim::PathModel for TerrainPath {
    fn name(&self) -> &str {
        match self.mode {
            TerrainMode::Diffraction => "terrain-p526",
            TerrainMode::Itm => "terrain-itm",
        }
    }

    fn path_loss_db(&self, f_hz: f64, tx: Enu, rx: Enu) -> f64 {
        let free = propagation::free_space_loss_db(distance_m(tx, rx).max(1.0), f_hz);
        let (mut a, mut b) = (cell(tx), cell(rx));
        if b < a {
            // One entry per unordered pair: the same excess in both directions.
            std::mem::swap(&mut a, &mut b);
        }
        let f_mhz = (f_hz / 1e6).round().clamp(1.0, 4.0e9) as u32;
        let key = (a, b, f_mhz);
        if let Ok(cache) = self.cache.lock()
            && let Some(x) = cache.get(&key)
        {
            return free + x;
        }
        let x = self.excess_db(a, b, f_mhz);
        if let Ok(mut cache) = self.cache.lock() {
            if cache.len() >= MAX_CACHE_ENTRIES {
                cache.clear();
            }
            cache.insert(key, x);
        }
        free + x
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rfn_sim::PathModel;

    /// A 60 m high north-south ridge 500 m east of the origin, 80 m wide at the base.
    struct Ridge;
    impl Elevation for Ridge {
        fn elevation_m(&self, _lat: f64, lon: f64) -> Option<f64> {
            let east_m = (lon - (-79.03)).to_radians() * 6_371_008.8 * 43.85f64.to_radians().cos();
            Some(100.0 + (60.0 - (east_m - 500.0).abs() * 1.5).max(0.0))
        }
    }

    fn model(elev: Arc<dyn Elevation>, mode: TerrainMode) -> TerrainPath {
        TerrainPath::new(elev, 43.85, -79.03, mode)
    }

    #[test]
    fn flat_ground_with_clear_line_of_sight_is_free_space() {
        // Friis at 2.4 GHz over 1 km is 100.05 dB (same reference as rfn-sim's test).
        let m = model(Arc::new(terrain::Flat::new(90.0)), TerrainMode::Diffraction);
        let pl = m.path_loss_db(2.4e9, [0.0, 0.0, 60.0], [1000.0, 0.0, 60.0]);
        assert!((pl - 100.05).abs() < 0.1, "{pl}");
    }

    #[test]
    fn a_ridge_between_the_ends_adds_diffraction_loss() {
        let flat = model(
            Arc::new(terrain::Flat::new(100.0)),
            TerrainMode::Diffraction,
        );
        let ridge = model(Arc::new(Ridge), TerrainMode::Diffraction);
        let (tx, rx) = ([0.0, 0.0, 4.0], [1000.0, 0.0, 4.0]);
        let (a, b) = (
            flat.path_loss_db(2.4e9, tx, rx),
            ridge.path_loss_db(2.4e9, tx, rx),
        );
        // 56 m above the direct ray half-way along 1 km at 2.4 GHz: v is about 10,
        // knife-edge loss about 33 dB (P.526 equation 31), plus the Bullington term.
        assert!(b - a > 25.0 && b - a < 60.0, "flat {a}, ridge {b}");
        // High above the ridge the path is clear again.
        let high = ridge.path_loss_db(2.4e9, [0.0, 0.0, 300.0], [1000.0, 0.0, 300.0]);
        assert!((high - a).abs() < 1.0, "{high} vs {a}");
    }

    #[test]
    fn pure_and_symmetric_whatever_the_cache_holds() {
        let m = model(Arc::new(Ridge), TerrainMode::Diffraction);
        let (tx, rx) = ([13.0, -7.0, 4.0], [803.0, 211.0, 61.0]);
        let first = m.path_loss_db(5.8e9, tx, rx);
        let again = m.path_loss_db(5.8e9, tx, rx);
        let back = m.path_loss_db(5.8e9, rx, tx);
        let fresh = model(Arc::new(Ridge), TerrainMode::Diffraction).path_loss_db(5.8e9, tx, rx);
        assert_eq!(first.to_bits(), again.to_bits());
        assert_eq!(first.to_bits(), back.to_bits());
        assert_eq!(first.to_bits(), fresh.to_bits());
    }

    #[test]
    fn itm_is_used_only_inside_its_limits() {
        let itm = model(Arc::new(terrain::Flat::new(100.0)), TerrainMode::Itm);
        let dif = model(
            Arc::new(terrain::Flat::new(100.0)),
            TerrainMode::Diffraction,
        );
        // 400 m: below ITM's 1 km limit, so both give the diffraction answer.
        let (tx, rx) = ([0.0, 0.0, 60.0], [400.0, 0.0, 4.0]);
        assert_eq!(
            itm.path_loss_db(2.4e9, tx, rx).to_bits(),
            dif.path_loss_db(2.4e9, tx, rx).to_bits()
        );
        // 5 km with low antennas over smooth ground: ITM adds loss over free space
        // (two-ray and smooth-earth diffraction region), the knife-edge model with no
        // obstacle much less.
        let (tx, rx) = ([0.0, 0.0, 2.0], [5000.0, 0.0, 2.0]);
        let (a, b) = (
            itm.path_loss_db(915e6, tx, rx),
            dif.path_loss_db(915e6, tx, rx),
        );
        let free = propagation::free_space_loss_db(5000.0, 915e6);
        assert!(a.is_finite() && b.is_finite());
        assert!(a > free + 10.0, "itm {a} vs free space {free}");
        assert!(a > b, "itm {a} vs diffraction {b}");
    }
}
