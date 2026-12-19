//! Route planner: Lazy Theta* over a local square grid, string pulling, then a
//! terrain-following altitude profile with look-ahead/look-behind clearance.
//!
//! Ported in part from the dronefare-nav `nav-planner` crate (same owner). What was kept:
//! the Lazy Theta* search with its averaged-rate shortcut estimate, the cost-aware
//! string pulling, the densify-then-clearance altitude assignment (a waypoint's altitude
//! covers the highest terrain on both adjacent segments) and the vertical legs at both
//! ends. What was left behind: H3 cells and altitude bands, vertical datums and geoid
//! grids, surface models and obstacle indexes, population cost, 4D intents, QGC export.
//! Here the grid is square cells in a local east-north-up frame and the no-fly zones run
//! from the surface to unlimited height, so the search is two-dimensional and the
//! altitude is assigned afterwards.

use std::cmp::Ordering;
use std::collections::BinaryHeap;

use serde::{Deserialize, Serialize};
use sim_services::Elevation;
use vehicle::{GeoPoint, LocalFrame, Mission, Waypoint};

/// Longest straight distance between origin and destination, m. The local frame is a
/// tangent-plane approximation meant for tens of kilometres.
pub const MAX_ROUTE_SPAN_M: f64 = 100_000.0;
/// Upper bound on `max_cells`, so a setting cannot ask for gigabytes.
pub const MAX_CELLS_LIMIT: usize = 4_000_000;
/// Most vertices accepted in one no-fly polygon.
pub const MAX_POLYGON_VERTICES: usize = 10_000;

const NONE: u32 = u32::MAX;

/// A WGS-84 position in degrees.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct LatLon {
    pub lat: f64,
    pub lon: f64,
}

impl LatLon {
    pub fn new(lat: f64, lon: f64) -> Self {
        Self { lat, lon }
    }

    fn is_valid(&self) -> bool {
        self.lat.is_finite()
            && self.lon.is_finite()
            && (-90.0..=90.0).contains(&self.lat)
            && (-180.0..=180.0).contains(&self.lon)
    }
}

/// A no-fly polygon, surface to unlimited height. Vertices in order; the ring closes
/// itself.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NoFlyZone {
    pub id: String,
    pub name: String,
    pub polygon: Vec<LatLon>,
}

/// Planner settings. Heights in metres; `*_agl_m` above the terrain, `*_msl_m` above
/// mean sea level.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct PlanConfig {
    /// Lowest height above the terrain anywhere along the airborne route.
    pub min_agl_m: f64,
    /// Preferred height above the terrain; raised where the terrain ahead needs more.
    pub cruise_agl_m: f64,
    /// Highest height above the terrain.
    pub max_agl_m: f64,
    /// Highest altitude above mean sea level. Terrain where `min_agl_m` would break it is
    /// flown around.
    pub max_alt_msl_m: Option<f64>,
    /// Horizontal distance kept from every no-fly polygon.
    pub buffer_m: f64,
    /// Search grid cell size.
    pub grid_m: f64,
    /// The search area is the box around origin and destination grown by this much.
    pub margin_m: f64,
    /// Largest search grid, cells.
    pub max_cells: usize,
    /// Node expansion budget of the search.
    pub max_expansions: usize,
    /// Cost of one metre of terrain-following altitude change, in metres of distance.
    pub altitude_weight: f64,
    /// Steepest climb, metres up per metre along.
    pub climb_gradient: f64,
    /// Steepest descent, metres down per metre along.
    pub descent_gradient: f64,
    /// Spacing of the profile points before the waypoints are thinned.
    pub waypoint_spacing_m: f64,
}

impl Default for PlanConfig {
    fn default() -> Self {
        Self {
            min_agl_m: 30.0,
            cruise_agl_m: 60.0,
            max_agl_m: 120.0,
            max_alt_msl_m: None,
            buffer_m: 20.0,
            grid_m: 20.0,
            margin_m: 1000.0,
            max_cells: 250_000,
            max_expansions: 500_000,
            altitude_weight: 1.0,
            climb_gradient: 0.25,
            descent_gradient: 0.2,
            waypoint_spacing_m: 25.0,
        }
    }
}

impl PlanConfig {
    /// Checks every setting; the message names the bad one.
    pub fn validate(&self) -> Result<(), PlanError> {
        let bad = |m: &str| Err(PlanError::Invalid(m.to_owned()));
        let finite = [
            self.min_agl_m,
            self.cruise_agl_m,
            self.max_agl_m,
            self.buffer_m,
            self.grid_m,
            self.margin_m,
            self.altitude_weight,
            self.climb_gradient,
            self.descent_gradient,
            self.waypoint_spacing_m,
        ];
        if !finite.iter().all(|v| v.is_finite()) {
            return bad("planner settings must be finite numbers");
        }
        if self.min_agl_m < 0.0 {
            return bad("min_agl_m must be at least 0");
        }
        if !(self.max_agl_m > 0.0 && self.max_agl_m <= 10_000.0) {
            return bad("max_agl_m must be above 0 and at most 10000");
        }
        if !(self.cruise_agl_m >= self.min_agl_m && self.cruise_agl_m <= self.max_agl_m) {
            return bad("cruise_agl_m must lie between min_agl_m and max_agl_m");
        }
        if let Some(m) = self.max_alt_msl_m
            && !(m.is_finite() && m.abs() <= 100_000.0)
        {
            return bad("max_alt_msl_m must be a finite altitude");
        }
        if !(0.0..=10_000.0).contains(&self.buffer_m) {
            return bad("buffer_m must be between 0 and 10000");
        }
        if !(2.0..=1000.0).contains(&self.grid_m) {
            return bad("grid_m must be between 2 and 1000");
        }
        if !(0.0..=MAX_ROUTE_SPAN_M).contains(&self.margin_m) {
            return bad("margin_m must be between 0 and 100000");
        }
        if !(4..=MAX_CELLS_LIMIT).contains(&self.max_cells) {
            return bad("max_cells must be between 4 and 4000000");
        }
        if self.max_expansions == 0 {
            return bad("max_expansions must be at least 1");
        }
        if !(0.0..=1000.0).contains(&self.altitude_weight) {
            return bad("altitude_weight must be between 0 and 1000");
        }
        if !(self.climb_gradient > 0.0 && self.descent_gradient > 0.0) {
            return bad("climb_gradient and descent_gradient must be above 0");
        }
        if !(1.0..=10_000.0).contains(&self.waypoint_spacing_m) {
            return bad("waypoint_spacing_m must be between 1 and 10000");
        }
        Ok(())
    }

    /// Terrain sampling step along lines and segments, m.
    fn sample_m(&self) -> f64 {
        (self.grid_m / 4.0).clamp(0.5, 5.0)
    }

    fn ceiling_at(&self, ground_m: f64) -> f64 {
        let agl = ground_m + self.max_agl_m;
        match self.max_alt_msl_m {
            Some(m) => agl.min(m),
            None => agl,
        }
    }
}

/// Why a route could not be planned. Every bad input ends here; nothing panics.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum PlanError {
    #[error("invalid input: {0}")]
    Invalid(String),
    #[error("{what} ({lat:.6}, {lon:.6}) has no terrain data")]
    NoTerrain { what: String, lat: f64, lon: f64 },
    #[error("{what} ({lat:.6}, {lon:.6}) is inside no-fly zone `{zone}`")]
    InsideNoFly {
        what: String,
        lat: f64,
        lon: f64,
        zone: String,
    },
    #[error(
        "{what} ({lat:.6}, {lon:.6}) is within the {buffer_m} m buffer of no-fly zone `{zone}`"
    )]
    NearNoFly {
        what: String,
        lat: f64,
        lon: f64,
        zone: String,
        buffer_m: f64,
    },
    #[error(
        "{what} ({lat:.6}, {lon:.6}): terrain {ground_m:.0} m plus min_agl_m is above max_alt_msl_m {max_alt_msl_m:.0} m"
    )]
    TooHigh {
        what: String,
        lat: f64,
        lon: f64,
        ground_m: f64,
        max_alt_msl_m: f64,
    },
    #[error(
        "search area needs {cells} cells, more than max_cells = {max_cells}; raise grid_m or max_cells, or lower margin_m"
    )]
    AreaTooLarge { cells: f64, max_cells: usize },
    #[error("no route: {0}")]
    NoRoute(String),
}

/// One point of a planned route.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct RouteWaypoint {
    pub lat: f64,
    pub lon: f64,
    /// Altitude above mean sea level, m.
    pub alt_msl_m: f64,
    /// Terrain height below the point, m above mean sea level.
    pub ground_m: f64,
    /// Height above the terrain, m.
    pub agl_m: f64,
    /// Horizontal distance from the origin along the route, m.
    pub along_m: f64,
}

/// A planned route: on the ground at the origin, a vertical climb, the airborne
/// waypoints, a vertical descent, on the ground at the destination.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Route {
    pub waypoints: Vec<RouteWaypoint>,
    /// Horizontal length, m.
    pub horizontal_m: f64,
    /// Length including the climbs and descents, m.
    pub length_3d_m: f64,
    /// Lowest height above the terrain on the airborne part, checked by sampling the
    /// straight legs between the waypoints, m.
    pub min_agl_m: f64,
    /// Highest height above the terrain at a waypoint, m.
    pub max_agl_m: f64,
    /// Highest altitude, m above mean sea level.
    pub max_alt_msl_m: f64,
    /// Plain-language notes a pilot should read.
    pub warnings: Vec<String>,
    /// Search effort.
    pub expansions: usize,
    pub grid_cells: usize,
}

impl Route {
    /// The airborne waypoints (without the two points on the ground).
    pub fn airborne(&self) -> &[RouteWaypoint] {
        let n = self.waypoints.len();
        if n >= 2 {
            &self.waypoints[1..n - 1]
        } else {
            &self.waypoints[..]
        }
    }

    /// Time to fly the route at `speed_mps`, with climbs and descents at the given
    /// rates, s.
    pub fn duration_s(&self, speed_mps: f64, climb_mps: f64, descent_mps: f64) -> f64 {
        let frame = self.frame();
        let mut t = 0.0;
        for w in self.waypoints.windows(2) {
            let a = frame.to_enu(&geo(&w[0]));
            let b = frame.to_enu(&geo(&w[1]));
            let dh = (b[0] - a[0]).hypot(b[1] - a[1]);
            let dz = b[2] - a[2];
            let vt = if dz >= 0.0 {
                dz / climb_mps
            } else {
                -dz / descent_mps
            };
            t += (dh / speed_mps).max(vt);
        }
        t
    }

    /// The route as a mission for the `vehicle` crate: origin on the ground at the start,
    /// airborne waypoints flown through, a stop above the destination and the landing.
    pub fn to_mission(&self) -> Mission {
        let origin = self.waypoints.first().map(geo).unwrap_or(GeoPoint {
            lat_deg: 0.0,
            lon_deg: 0.0,
            alt_msl_m: 0.0,
        });
        let n = self.waypoints.len();
        let waypoints = self
            .waypoints
            .iter()
            .enumerate()
            .skip(1)
            .map(|(i, w)| {
                let wp = Waypoint::geo(w.lat, w.lon, w.alt_msl_m);
                // Stop above the origin (end of climb), above the destination and on landing.
                if i == 1 || i + 2 >= n {
                    wp
                } else {
                    wp.fly_through()
                }
            })
            .collect();
        Mission { origin, waypoints }
    }

    fn frame(&self) -> LocalFrame {
        let o = self.waypoints.first().map(geo).unwrap_or(GeoPoint {
            lat_deg: 0.0,
            lon_deg: 0.0,
            alt_msl_m: 0.0,
        });
        LocalFrame::new(GeoPoint {
            alt_msl_m: 0.0,
            ..o
        })
    }

    /// Samples the straight airborne legs every `step_m` and returns the lowest height
    /// above the terrain found, with where it is. Positions without terrain data are an
    /// error.
    pub fn sampled_min_agl(
        &self,
        elevation: &dyn Elevation,
        step_m: f64,
    ) -> Result<(f64, LatLon), PlanError> {
        if !(step_m.is_finite() && step_m > 0.0) {
            return Err(PlanError::Invalid("step_m must be above 0".into()));
        }
        let frame = self.frame();
        let air = self.airborne();
        let mut best = (f64::INFINITY, LatLon::new(0.0, 0.0));
        let mut visit = |p: [f64; 3]| -> Result<(), PlanError> {
            let g = frame.to_geo(p);
            let ground = elevation.elevation_m(g.lat_deg, g.lon_deg).ok_or_else(|| {
                PlanError::NoTerrain {
                    what: "route point".into(),
                    lat: g.lat_deg,
                    lon: g.lon_deg,
                }
            })?;
            let agl = p[2] - ground;
            if agl < best.0 {
                best = (agl, LatLon::new(g.lat_deg, g.lon_deg));
            }
            Ok(())
        };
        if let Some(first) = air.first() {
            visit(frame.to_enu(&geo(first)))?;
        }
        for w in air.windows(2) {
            let a = frame.to_enu(&geo(&w[0]));
            let b = frame.to_enu(&geo(&w[1]));
            let l = (b[0] - a[0]).hypot(b[1] - a[1]);
            let n = ((l / step_m).ceil() as usize).clamp(1, 1_000_000);
            for k in 1..=n {
                let t = k as f64 / n as f64;
                visit([
                    a[0] + (b[0] - a[0]) * t,
                    a[1] + (b[1] - a[1]) * t,
                    a[2] + (b[2] - a[2]) * t,
                ])?;
            }
        }
        Ok(best)
    }
}

fn geo(w: &RouteWaypoint) -> GeoPoint {
    GeoPoint {
        lat_deg: w.lat,
        lon_deg: w.lon,
        alt_msl_m: w.alt_msl_m,
    }
}

type Xy = (f64, f64);

fn dist(a: Xy, b: Xy) -> f64 {
    (a.0 - b.0).hypot(a.1 - b.1)
}

/// A no-fly polygon in local metres.
struct ZoneXy {
    name: String,
    ring: Vec<Xy>,
    min: Xy,
    max: Xy,
}

impl ZoneXy {
    fn contains(&self, p: Xy) -> bool {
        if p.0 < self.min.0 || p.0 > self.max.0 || p.1 < self.min.1 || p.1 > self.max.1 {
            return false;
        }
        // Even-odd ray casting.
        let mut inside = false;
        let n = self.ring.len();
        let mut j = n - 1;
        for i in 0..n {
            let (a, b) = (self.ring[i], self.ring[j]);
            if (a.1 > p.1) != (b.1 > p.1) {
                let x = a.0 + (p.1 - a.1) / (b.1 - a.1) * (b.0 - a.0);
                if p.0 < x {
                    inside = !inside;
                }
            }
            j = i;
        }
        inside
    }

    /// Distance from `p` to the polygon (0 inside).
    fn distance(&self, p: Xy) -> f64 {
        if self.contains(p) {
            return 0.0;
        }
        let n = self.ring.len();
        let mut best = f64::INFINITY;
        let mut j = n - 1;
        for i in 0..n {
            best = best.min(seg_dist(p, self.ring[j], self.ring[i]));
            j = i;
        }
        best
    }

    /// True when `p` is within `d` of the polygon (cheap box test first).
    fn within(&self, p: Xy, d: f64) -> bool {
        if p.0 < self.min.0 - d
            || p.0 > self.max.0 + d
            || p.1 < self.min.1 - d
            || p.1 > self.max.1 + d
        {
            return false;
        }
        self.distance(p) <= d
    }
}

fn seg_dist(p: Xy, a: Xy, b: Xy) -> f64 {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let l2 = dx * dx + dy * dy;
    let t = if l2 > 0.0 {
        (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / l2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    dist(p, (a.0 + dx * t, a.1 + dy * t))
}

const UNKNOWN: u8 = 0;
const FREE: u8 = 1;
const BLOCKED: u8 = 2;

/// The search grid: square cells in a local frame, computed lazily.
struct Grid<'a> {
    elevation: &'a dyn Elevation,
    cfg: PlanConfig,
    frame: LocalFrame,
    zones: Vec<ZoneXy>,
    x0: f64,
    y0: f64,
    nx: usize,
    ny: usize,
    state: Vec<u8>,
    ground: Vec<f64>,
    /// Cells allowed even when inflated zone buffers cover them (the endpoints).
    allowed: [u32; 2],
    /// Zones that blocked at least one cell, for the error message.
    zone_hit: Vec<bool>,
    terrain_hit: bool,
    no_data_hit: bool,
}

impl<'a> Grid<'a> {
    fn xy(&self, c: u32) -> Xy {
        let c = c as usize;
        (
            self.x0 + (c % self.nx) as f64 * self.cfg.grid_m,
            self.y0 + (c / self.nx) as f64 * self.cfg.grid_m,
        )
    }

    fn cell_at(&self, p: Xy) -> u32 {
        let i = ((p.0 - self.x0) / self.cfg.grid_m).round();
        let j = ((p.1 - self.y0) / self.cfg.grid_m).round();
        if !(i >= 0.0 && j >= 0.0 && (i as usize) < self.nx && (j as usize) < self.ny) {
            return NONE;
        }
        (j as usize * self.nx + i as usize) as u32
    }

    fn ground_at(&self, p: Xy) -> Option<f64> {
        let g = self.frame.to_geo([p.0, p.1, 0.0]);
        self.elevation
            .elevation_m(g.lat_deg, g.lon_deg)
            .filter(|h| h.is_finite())
    }

    fn compute(&mut self, c: u32) {
        let ci = c as usize;
        let p = self.xy(c);
        let h = self.cfg.grid_m / 2.0;
        let mut blocked = false;
        let mut top = f64::NEG_INFINITY;
        let mut centre = None;
        for (k, q) in [
            p,
            (p.0 - h, p.1 - h),
            (p.0 + h, p.1 - h),
            (p.0 - h, p.1 + h),
            (p.0 + h, p.1 + h),
        ]
        .into_iter()
        .enumerate()
        {
            match self.ground_at(q) {
                Some(g) => {
                    top = top.max(g);
                    if k == 0 {
                        centre = Some(g);
                    }
                }
                None => {
                    blocked = true;
                    self.no_data_hit = true;
                    break;
                }
            }
        }
        if !blocked
            && let Some(m) = self.cfg.max_alt_msl_m
            && top + self.cfg.min_agl_m > m
        {
            blocked = true;
            self.terrain_hit = true;
        }
        if !blocked {
            // Inflate by a whole cell so every point of a line sampled at half-cell steps
            // through free cells stays outside the buffer.
            let reach = self.cfg.buffer_m + self.cfg.grid_m;
            for (zi, z) in self.zones.iter().enumerate() {
                if z.within(p, reach) {
                    blocked = true;
                    self.zone_hit[zi] = true;
                    break;
                }
            }
        }
        self.ground[ci] = centre.unwrap_or(0.0);
        self.state[ci] = if blocked { BLOCKED } else { FREE };
    }

    fn blocked(&mut self, c: u32) -> bool {
        if c == NONE {
            return true;
        }
        if self.state[c as usize] == UNKNOWN {
            self.compute(c);
        }
        if self.allowed.contains(&c) {
            return false;
        }
        self.state[c as usize] == BLOCKED
    }

    fn neighbors(&self, c: u32) -> [u32; 8] {
        let (i, j) = ((c as usize % self.nx) as i64, (c as usize / self.nx) as i64);
        let mut out = [NONE; 8];
        let mut k = 0;
        for dj in -1..=1i64 {
            for di in -1..=1i64 {
                if di == 0 && dj == 0 {
                    continue;
                }
                let (a, b) = (i + di, j + dj);
                if a >= 0 && b >= 0 && (a as usize) < self.nx && (b as usize) < self.ny {
                    out[k] = (b as usize * self.nx + a as usize) as u32;
                }
                k += 1;
            }
        }
        out
    }

    /// Cost of flying straight from `a` to `b`: distance plus weighted terrain-following
    /// altitude change. `None` when a cell on the way is blocked.
    fn line_cost(&mut self, a: Xy, b: Xy) -> Option<f64> {
        let l = dist(a, b);
        let step = self.cfg.grid_m / 2.0;
        let n = ((l / step).ceil() as usize).max(1);
        let c0 = self.cell_at(a);
        if self.blocked(c0) {
            return None;
        }
        let mut prev = c0;
        let mut prev_g = self.ground[c0 as usize];
        let mut climb = 0.0;
        for k in 1..=n {
            let t = k as f64 / n as f64;
            let c = self.cell_at((a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t));
            if c != prev {
                if self.blocked(c) {
                    return None;
                }
                let g = self.ground[c as usize];
                climb += (g - prev_g).abs();
                prev_g = g;
                prev = c;
            }
        }
        Some(l + self.cfg.altitude_weight * climb)
    }

    fn zone_names_hit(&self) -> String {
        let names: Vec<&str> = self
            .zones
            .iter()
            .zip(&self.zone_hit)
            .filter(|(_, h)| **h)
            .map(|(z, _)| z.name.as_str())
            .collect();
        let mut parts = Vec::new();
        if !names.is_empty() {
            parts.push(format!("no-fly zones {}", names.join(", ")));
        }
        if self.terrain_hit {
            parts.push("terrain above max_alt_msl_m".to_owned());
        }
        if self.no_data_hit {
            parts.push("missing terrain data".to_owned());
        }
        if parts.is_empty() {
            "the edge of the search area".to_owned()
        } else {
            parts.join(", ")
        }
    }
}

#[derive(PartialEq)]
struct Open(f64, u32, f64);
impl Eq for Open {}
impl PartialOrd for Open {
    fn partial_cmp(&self, o: &Self) -> Option<Ordering> {
        Some(self.cmp(o))
    }
}
impl Ord for Open {
    fn cmp(&self, o: &Self) -> Ordering {
        o.0.total_cmp(&self.0).then(o.1.cmp(&self.1))
    }
}

/// Plans a route from `from` to `to` over `elevation`, around `zones`.
pub fn plan_route(
    elevation: &dyn Elevation,
    cfg: &PlanConfig,
    from: LatLon,
    to: LatLon,
    zones: &[NoFlyZone],
) -> Result<Route, PlanError> {
    cfg.validate()?;
    if !from.is_valid() || !to.is_valid() {
        return Err(PlanError::Invalid(
            "origin and destination need finite lat in -90..=90 and lon in -180..=180".into(),
        ));
    }
    if from.lat.abs() > 85.0 || to.lat.abs() > 85.0 {
        return Err(PlanError::Invalid(
            "the planner does not work within 5 degrees of a pole".into(),
        ));
    }
    let frame = LocalFrame::new(GeoPoint {
        lat_deg: from.lat,
        lon_deg: from.lon,
        alt_msl_m: 0.0,
    });
    let enu = |ll: LatLon| {
        let p = frame.to_enu(&GeoPoint {
            lat_deg: ll.lat,
            lon_deg: ll.lon,
            alt_msl_m: 0.0,
        });
        (p[0], p[1])
    };
    let (a, b) = ((0.0, 0.0), enu(to));
    let span = dist(a, b);
    if span > MAX_ROUTE_SPAN_M {
        return Err(PlanError::Invalid(format!(
            "origin and destination are {:.0} km apart; at most {:.0} km",
            span / 1000.0,
            MAX_ROUTE_SPAN_M / 1000.0
        )));
    }
    if span < 1.0 {
        return Err(PlanError::Invalid(
            "origin and destination are the same point".into(),
        ));
    }

    let mut zxy = Vec::with_capacity(zones.len());
    for z in zones {
        if z.id.trim().is_empty() {
            return Err(PlanError::Invalid("a no-fly zone has an empty id".into()));
        }
        if z.polygon.len() < 3 || z.polygon.len() > MAX_POLYGON_VERTICES {
            return Err(PlanError::Invalid(format!(
                "no-fly zone `{}` needs 3 to {MAX_POLYGON_VERTICES} vertices",
                z.id
            )));
        }
        if !z.polygon.iter().all(LatLon::is_valid) {
            return Err(PlanError::Invalid(format!(
                "no-fly zone `{}` has a vertex outside lat -90..=90, lon -180..=180",
                z.id
            )));
        }
        let ring: Vec<Xy> = z.polygon.iter().map(|&p| enu(p)).collect();
        let far = ring.iter().any(|&p| dist(p, a) > 4.0 * MAX_ROUTE_SPAN_M);
        if far {
            // Too far away to matter, and the local frame is not valid there.
            continue;
        }
        let min = ring.iter().fold((f64::INFINITY, f64::INFINITY), |m, p| {
            (m.0.min(p.0), m.1.min(p.1))
        });
        let max = ring
            .iter()
            .fold((f64::NEG_INFINITY, f64::NEG_INFINITY), |m, p| {
                (m.0.max(p.0), m.1.max(p.1))
            });
        let name = if z.name.trim().is_empty() {
            z.id.clone()
        } else {
            z.name.clone()
        };
        zxy.push(ZoneXy {
            name,
            ring,
            min,
            max,
        });
    }

    // Endpoint checks, with their own messages.
    for (what, ll, p) in [("origin", from, a), ("destination", to, b)] {
        for z in &zxy {
            if z.contains(p) {
                return Err(PlanError::InsideNoFly {
                    what: what.into(),
                    lat: ll.lat,
                    lon: ll.lon,
                    zone: z.name.clone(),
                });
            }
            if z.within(p, cfg.buffer_m) {
                return Err(PlanError::NearNoFly {
                    what: what.into(),
                    lat: ll.lat,
                    lon: ll.lon,
                    zone: z.name.clone(),
                    buffer_m: cfg.buffer_m,
                });
            }
        }
        let ground = elevation
            .elevation_m(ll.lat, ll.lon)
            .filter(|h| h.is_finite())
            .ok_or_else(|| PlanError::NoTerrain {
                what: what.into(),
                lat: ll.lat,
                lon: ll.lon,
            })?;
        if let Some(m) = cfg.max_alt_msl_m
            && ground + cfg.min_agl_m > m
        {
            return Err(PlanError::TooHigh {
                what: what.into(),
                lat: ll.lat,
                lon: ll.lon,
                ground_m: ground,
                max_alt_msl_m: m,
            });
        }
    }

    // Search grid.
    let g = cfg.grid_m;
    let x0 = a.0.min(b.0) - cfg.margin_m;
    let y0 = a.1.min(b.1) - cfg.margin_m;
    let w = (a.0.max(b.0) + cfg.margin_m - x0) / g;
    let h = (a.1.max(b.1) + cfg.margin_m - y0) / g;
    let cells = (w.floor() + 2.0) * (h.floor() + 2.0);
    if !(cells.is_finite() && cells <= cfg.max_cells as f64) {
        return Err(PlanError::AreaTooLarge {
            cells,
            max_cells: cfg.max_cells,
        });
    }
    let (nx, ny) = (w.floor() as usize + 2, h.floor() as usize + 2);
    let n = nx * ny;
    let mut grid = Grid {
        elevation,
        cfg: *cfg,
        frame,
        zones: zxy,
        x0,
        y0,
        nx,
        ny,
        state: vec![UNKNOWN; n],
        ground: vec![0.0; n],
        allowed: [NONE; 2],
        zone_hit: vec![false; zones.len()],
        terrain_hit: false,
        no_data_hit: false,
    };
    let sc = grid.cell_at(a);
    let gc = grid.cell_at(b);
    if sc == NONE || gc == NONE {
        return Err(PlanError::NoRoute(
            "an endpoint fell outside the search grid".into(),
        ));
    }
    grid.allowed = [sc, gc];
    // Make sure the endpoint cells have their ground computed.
    grid.blocked(sc);
    grid.blocked(gc);

    let (path, expansions) = find_path(&mut grid, sc, gc, a, b)?;
    let path = string_pull(&mut grid, path);
    let mut route = build_profile(&mut grid, &path, from, to)?;
    route.expansions = expansions;
    route.grid_cells = n;
    Ok(route)
}

/// Lazy Theta* from cell `sc` to cell `gc`. Returns the path from `a` to `b` through
/// cell centres.
fn find_path(
    g: &mut Grid<'_>,
    sc: u32,
    gc: u32,
    a: Xy,
    b: Xy,
) -> Result<(Vec<Xy>, usize), PlanError> {
    let n = g.state.len();
    let mut cost = vec![f64::INFINITY; n];
    let mut parent = vec![NONE; n];
    let mut closed = vec![false; n];
    let mut lazy = vec![false; n];
    let mut open = BinaryHeap::new();
    let goal = g.xy(gc);
    let h = |g: &Grid<'_>, c: u32| dist(g.xy(c), goal);

    cost[sc as usize] = 0.0;
    parent[sc as usize] = sc;
    open.push(Open(h(g, sc), sc, 0.0));
    let mut expansions = 0usize;
    let mut found = false;
    while let Some(Open(_, c, pushed)) = open.pop() {
        let ci = c as usize;
        if closed[ci] || pushed != cost[ci] {
            continue;
        }
        expansions += 1;
        if expansions > g.cfg.max_expansions {
            return Err(PlanError::NoRoute(format!(
                "search budget of {} expansions used up; raise max_expansions or grid_m",
                g.cfg.max_expansions
            )));
        }
        if lazy[ci] {
            // Verify the shortcut from the parent; otherwise take the best closed neighbour.
            let p = parent[ci];
            let mut best = match g.line_cost(g.xy(p), g.xy(c)) {
                Some(lc) => (cost[p as usize] + lc, p),
                None => (f64::INFINITY, NONE),
            };
            for m in g.neighbors(c) {
                if m != NONE && closed[m as usize] {
                    if let Some(e) = g.line_cost(g.xy(m), g.xy(c)) {
                        let cand = cost[m as usize] + e;
                        if cand < best.0 {
                            best = (cand, m);
                        }
                    }
                }
            }
            if best.1 == NONE {
                continue;
            }
            cost[ci] = best.0;
            parent[ci] = best.1;
            lazy[ci] = false;
        }
        closed[ci] = true;
        if c == gc {
            found = true;
            break;
        }
        let p = parent[ci];
        let shortcut = p != c;
        let pxy = g.xy(p);
        let avg = if shortcut {
            let d = dist(pxy, g.xy(c));
            if d > 0.0 {
                ((cost[ci] - cost[p as usize]) / d).max(1.0)
            } else {
                1.0
            }
        } else {
            1.0
        };
        for m in g.neighbors(c) {
            if g.blocked(m) || closed[m as usize] {
                continue;
            }
            let (est, par, lz) = if shortcut {
                (cost[p as usize] + dist(pxy, g.xy(m)) * avg, p, true)
            } else {
                match g.line_cost(g.xy(c), g.xy(m)) {
                    Some(e) => (cost[ci] + e, c, false),
                    None => continue,
                }
            };
            let mi = m as usize;
            if est < cost[mi] - 1e-9 {
                cost[mi] = est;
                parent[mi] = par;
                lazy[mi] = lz;
                open.push(Open(est + h(g, m), m, est));
            }
        }
    }
    if !found {
        return Err(PlanError::NoRoute(format!(
            "the destination is cut off by {}",
            g.zone_names_hit()
        )));
    }
    let mut cells = Vec::new();
    let mut c = gc;
    loop {
        cells.push(g.xy(c));
        let p = parent[c as usize];
        if p == c || cells.len() > n {
            break;
        }
        c = p;
    }
    cells.reverse();
    let mut path = Vec::with_capacity(cells.len() + 2);
    path.push(a);
    path.extend(cells);
    path.push(b);
    Ok((path, expansions))
}

/// Cost-aware greedy string pulling.
fn string_pull(g: &mut Grid<'_>, pts: Vec<Xy>) -> Vec<Xy> {
    let mut p: Vec<Xy> = Vec::with_capacity(pts.len());
    for q in pts {
        if p.last().is_some_and(|l| dist(*l, q) < 0.01) {
            continue;
        }
        p.push(q);
    }
    if p.len() <= 2 {
        return p;
    }
    let seg: Vec<f64> = p
        .windows(2)
        .map(|w| {
            g.line_cost(w[0], w[1])
                .unwrap_or_else(|| dist(w[0], w[1]) * 1e3)
        })
        .collect();
    let mut out = vec![p[0]];
    let mut i = 0;
    let last = p.len() - 1;
    while i < last {
        let mut j = i + 1;
        let mut along = seg[i];
        let mut k = j + 1;
        while k <= last {
            along += seg[k - 1];
            match g.line_cost(p[i], p[k]) {
                Some(c) if c <= along * 1.0001 + 1e-6 => {
                    j = k;
                    k += 1;
                }
                _ => break,
            }
        }
        out.push(p[j]);
        i = j;
    }
    out
}

/// One densified profile point.
struct DPt {
    xy: Xy,
    along: f64,
    /// End of a straight leg of the path (a turn point); never thinned away.
    corner: bool,
}

/// Path → altitude profile → thinned waypoints.
fn build_profile(
    g: &mut Grid<'_>,
    path: &[Xy],
    from: LatLon,
    to: LatLon,
) -> Result<Route, PlanError> {
    let cfg = g.cfg;
    let mut warnings = Vec::new();
    // 1. Densify.
    let mut pts = vec![DPt {
        xy: path[0],
        along: 0.0,
        corner: true,
    }];
    let mut along = 0.0;
    for w in path.windows(2) {
        let (a, b) = (w[0], w[1]);
        let l = dist(a, b);
        let n = ((l / cfg.waypoint_spacing_m).ceil() as usize).max(1);
        for k in 1..=n {
            let t = k as f64 / n as f64;
            pts.push(DPt {
                xy: (a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t),
                along: along + l * t,
                corner: k == n,
            });
        }
        along += l;
    }

    // 2. Ground, highest terrain on each segment, and the zone check at fine spacing.
    let step = cfg.sample_m();
    let ground_at = |g: &Grid<'_>, p: Xy| -> Result<f64, PlanError> {
        g.ground_at(p).ok_or_else(|| {
            let ll = g.frame.to_geo([p.0, p.1, 0.0]);
            PlanError::NoTerrain {
                what: "route point".into(),
                lat: ll.lat_deg,
                lon: ll.lon_deg,
            }
        })
    };
    let ground: Vec<f64> = pts
        .iter()
        .map(|d| ground_at(g, d.xy))
        .collect::<Result<_, _>>()?;
    let mut near_buffer = 0usize;
    let mut seg_top = Vec::with_capacity(pts.len());
    for i in 0..pts.len() {
        let a = pts[i].xy;
        let b = if i + 1 < pts.len() { pts[i + 1].xy } else { a };
        let l = dist(a, b);
        let n = ((l / step).ceil() as usize).max(1);
        let mut top = ground[i];
        for k in 0..=n {
            let t = k as f64 / n as f64;
            let q = (a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t);
            top = top.max(ground_at(g, q)?);
            for z in &g.zones {
                if z.contains(q) {
                    let ll = g.frame.to_geo([q.0, q.1, 0.0]);
                    return Err(PlanError::NoRoute(format!(
                        "the path would cross no-fly zone `{}` near ({:.6}, {:.6})",
                        z.name, ll.lat_deg, ll.lon_deg
                    )));
                }
                if z.within(q, cfg.buffer_m) {
                    near_buffer += 1;
                }
            }
        }
        seg_top.push(top);
    }
    if near_buffer > 0 {
        warnings.push(format!(
            "the route passes inside the {} m buffer of a no-fly zone near an endpoint",
            cfg.buffer_m
        ));
    }

    // 3. Altitudes: clearance over both adjacent segments, cruise height, ceiling.
    let m = pts.len();
    let mut req = vec![0.0; m];
    let mut alt = vec![0.0; m];
    for i in 0..m {
        let mut top = seg_top[i];
        if i > 0 {
            top = top.max(seg_top[i - 1]);
        }
        req[i] = top + cfg.min_agl_m;
        let target = ground[i] + cfg.cruise_agl_m;
        alt[i] = target
            .max(req[i])
            .min(cfg.ceiling_at(ground[i]).max(req[i]));
    }
    // Gradient limits: climb early enough, descend no faster than allowed. Both passes
    // only raise altitudes, so the clearance holds.
    for i in (0..m.saturating_sub(1)).rev() {
        let d = pts[i + 1].along - pts[i].along;
        alt[i] = alt[i].max(alt[i + 1] - cfg.climb_gradient * d);
    }
    for i in 1..m {
        let d = pts[i].along - pts[i - 1].along;
        alt[i] = alt[i].max(alt[i - 1] - cfg.descent_gradient * d);
    }
    let mut over_agl = 0usize;
    let mut over_msl = 0usize;
    for i in 0..m {
        if alt[i] > ground[i] + cfg.max_agl_m + 1e-6 {
            over_agl += 1;
        }
        if cfg.max_alt_msl_m.is_some_and(|c| alt[i] > c + 1e-6) {
            over_msl += 1;
        }
    }
    if over_msl > 0 {
        return Err(PlanError::NoRoute(format!(
            "no altitude keeps min_agl_m and stays under max_alt_msl_m at {over_msl} point(s) along the path"
        )));
    }
    if over_agl > 0 {
        warnings.push(format!(
            "{over_agl} point(s) above max_agl_m {:.0} m: steep terrain needs the extra height for min_agl_m or the climb gradient",
            cfg.max_agl_m
        ));
    }

    // 4. Thin the waypoints: keep corners; drop a point when the straight line between
    // its neighbours keeps every dropped point between its required and allowed height.
    let upper: Vec<f64> = (0..m)
        .map(|i| cfg.ceiling_at(ground[i]).max(alt[i]))
        .collect();
    let mut keep = vec![0usize];
    let mut i = 0;
    while i + 1 < m {
        let mut j = i + 1;
        let mut k = j + 1;
        while k < m && !pts[k - 1].corner {
            let span = pts[k].along - pts[i].along;
            let ok = span > 0.0
                && (i + 1..k).all(|q| {
                    let t = (pts[q].along - pts[i].along) / span;
                    let z = alt[i] + (alt[k] - alt[i]) * t;
                    z >= req[q] - 1e-6 && z <= upper[q] + 1e-6
                });
            if !ok {
                break;
            }
            j = k;
            k += 1;
        }
        keep.push(j);
        i = j;
    }

    // 5. Waypoints: ground at the origin, the airborne points, ground at the destination.
    let to_ll = |p: Xy| {
        let g = g.frame.to_geo([p.0, p.1, 0.0]);
        (g.lat_deg, g.lon_deg)
    };
    let mut wps = Vec::with_capacity(keep.len() + 2);
    wps.push(RouteWaypoint {
        lat: from.lat,
        lon: from.lon,
        alt_msl_m: ground[0],
        ground_m: ground[0],
        agl_m: 0.0,
        along_m: 0.0,
    });
    for (n, &k) in keep.iter().enumerate() {
        let (lat, lon) = if n == 0 {
            (from.lat, from.lon)
        } else if k == m - 1 {
            (to.lat, to.lon)
        } else {
            to_ll(pts[k].xy)
        };
        wps.push(RouteWaypoint {
            lat,
            lon,
            alt_msl_m: alt[k],
            ground_m: ground[k],
            agl_m: alt[k] - ground[k],
            along_m: pts[k].along,
        });
    }
    let last = m - 1;
    wps.push(RouteWaypoint {
        lat: to.lat,
        lon: to.lon,
        alt_msl_m: ground[last],
        ground_m: ground[last],
        agl_m: 0.0,
        along_m: pts[last].along,
    });

    let mut length_3d = 0.0;
    for w in wps.windows(2) {
        length_3d += (w[1].along_m - w[0].along_m).hypot(w[1].alt_msl_m - w[0].alt_msl_m);
    }
    let air = &wps[1..wps.len() - 1];
    let max_agl = air.iter().map(|w| w.agl_m).fold(0.0, f64::max);
    let max_alt = air
        .iter()
        .map(|w| w.alt_msl_m)
        .fold(f64::NEG_INFINITY, f64::max);
    let mut route = Route {
        waypoints: wps,
        horizontal_m: pts[last].along,
        length_3d_m: length_3d,
        min_agl_m: 0.0,
        max_agl_m: max_agl,
        max_alt_msl_m: max_alt,
        warnings,
        expansions: 0,
        grid_cells: 0,
    };
    // 6. Self-check at fine spacing.
    let (min_agl, at) = route.sampled_min_agl(g.elevation, step)?;
    route.min_agl_m = min_agl;
    if min_agl < cfg.min_agl_m - 1.0 {
        route.warnings.push(format!(
            "lowest sampled height above terrain is {min_agl:.1} m near ({:.6}, {:.6}), below min_agl_m",
            at.lat, at.lon
        ));
    }
    Ok(route)
}
