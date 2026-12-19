//! Kind `route-planner`: plans routes at build time, flies each with a built-in
//! kinematic vehicle and draws routes and no-fly zones on the map.

use std::sync::Arc;

use serde::Deserialize;
use sim_services::{Elevation, TerrainService, VehicleStates};
use simkit::{
    BuildCtx, Entity, LinkView, LogEvent, Module, Panel, Severity, SimError, Status, StepCtx,
};
use vehicle::{Kinematic, KinematicConfig, VehicleBackend, VehicleState};

use crate::planner::{LatLon, NoFlyZone, PlanConfig, PlanError, Route, plan_route};
use crate::{PlannedRoute, PlannedRoutes};

/// Most routes in one module.
const MAX_ROUTES: usize = 64;
/// Most no-fly zones in one module.
const MAX_ZONES: usize = 256;

/// Settings of the module itself; every other key is a [`PlanConfig`] field.
const OWN_KEYS: [&str; 7] = [
    "route",
    "no_fly",
    "fly",
    "cruise_speed_mps",
    "max_climb_mps",
    "max_descent_mps",
    "flat_ground_m",
];

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct Settings {
    #[serde(default, rename = "route")]
    routes: Vec<RouteCfg>,
    #[serde(default, rename = "no_fly")]
    zones: Vec<ZoneCfg>,
    /// Fly every planned route with a built-in kinematic vehicle.
    #[serde(default = "d_true")]
    fly: bool,
    #[serde(default = "d_speed")]
    cruise_speed_mps: f64,
    #[serde(default = "d_climb")]
    max_climb_mps: f64,
    #[serde(default = "d_descent")]
    max_descent_mps: f64,
    /// Ground height when no terrain module runs before this one, m above sea level.
    #[serde(default)]
    flat_ground_m: f64,
    /// Filled from the remaining keys by [`parse`].
    #[serde(skip)]
    plan: PlanConfig,
}

fn d_true() -> bool {
    true
}
fn d_speed() -> f64 {
    10.0
}
fn d_climb() -> f64 {
    3.0
}
fn d_descent() -> f64 {
    2.0
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct PointCfg {
    lat: f64,
    lon: f64,
    #[serde(default)]
    label: Option<String>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct RouteCfg {
    id: String,
    #[serde(default)]
    label: Option<String>,
    from: PointCfg,
    to: PointCfg,
    /// Vehicle id; default the route id.
    #[serde(default)]
    vehicle: Option<String>,
    /// Overrides the module's `fly`.
    #[serde(default)]
    fly: Option<bool>,
    /// Takeoff time, s after scenario start.
    #[serde(default)]
    start_s: f64,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct ZoneCfg {
    id: String,
    #[serde(default)]
    name: Option<String>,
    /// Vertices as `[lat, lon]` pairs.
    points: Vec<[f64; 2]>,
}

struct FlatGround(f64);

impl Elevation for FlatGround {
    fn elevation_m(&self, _lat: f64, _lon: f64) -> Option<f64> {
        Some(self.0)
    }
}

struct Flight {
    id: String,
    backend: Kinematic,
    state: VehicleState,
    start_s: f64,
    /// Mission waypoints (the route without its first ground point).
    mission_len: usize,
    agl_m: Option<f64>,
    min_cruise_agl_m: Option<f64>,
    landed_reported: bool,
}

struct RouteRun {
    id: String,
    label: String,
    from: LatLon,
    to: LatLon,
    from_label: String,
    to_label: String,
    result: Result<Route, String>,
    flight: Option<Flight>,
}

pub(crate) struct NavModule {
    name: String,
    cfg: PlanConfig,
    terrain: Arc<dyn Elevation>,
    terrain_source: String,
    zones: Vec<NoFlyZone>,
    routes: Vec<RouteRun>,
    pending: Vec<LogEvent>,
    cruise_speed_mps: f64,
}

fn parse(name: &str, settings: &toml::Table) -> Result<Settings, SimError> {
    let bad = |e: toml::de::Error| SimError::module(name, format!("bad settings: {e}"));
    let (own, rest): (toml::Table, toml::Table) = settings
        .clone()
        .into_iter()
        .partition(|(k, _)| OWN_KEYS.contains(&k.as_str()));
    let mut s: Settings = toml::Value::Table(own).try_into().map_err(bad)?;
    s.plan = toml::Value::Table(rest).try_into().map_err(bad)?;
    Ok(s)
}

fn round_to(v: f64, decimals: i32) -> f64 {
    if !v.is_finite() {
        return 0.0;
    }
    let k = 10f64.powi(decimals);
    let r = (v * k).round() / k;
    if r == 0.0 { 0.0 } else { r }
}

pub(crate) fn build(
    name: &str,
    settings: &toml::Table,
    ctx: &mut BuildCtx<'_>,
) -> Result<Box<dyn Module>, SimError> {
    let s = parse(name, settings)?;
    let err = |m: String| SimError::module(name, m);
    if s.routes.is_empty() {
        return Err(err("needs at least one [[module.route]]".into()));
    }
    if s.routes.len() > MAX_ROUTES || s.zones.len() > MAX_ZONES {
        return Err(err(format!(
            "at most {MAX_ROUTES} routes and {MAX_ZONES} no-fly zones"
        )));
    }
    for (k, v) in [
        ("cruise_speed_mps", s.cruise_speed_mps),
        ("max_climb_mps", s.max_climb_mps),
        ("max_descent_mps", s.max_descent_mps),
    ] {
        if !(v.is_finite() && v > 0.0 && v <= 200.0) {
            return Err(err(format!("{k} must be above 0 and at most 200")));
        }
    }
    if !(s.flat_ground_m.is_finite() && s.flat_ground_m.abs() <= 10_000.0) {
        return Err(err("flat_ground_m must be a finite height".into()));
    }
    let mut cfg = s.plan;
    if s.fly {
        // Keep the profile within what the vehicle can climb and descend at cruise speed,
        // with a 20 % reserve.
        cfg.climb_gradient = cfg
            .climb_gradient
            .min(0.8 * s.max_climb_mps / s.cruise_speed_mps);
        cfg.descent_gradient = cfg
            .descent_gradient
            .min(0.8 * s.max_descent_mps / s.cruise_speed_mps);
    }
    cfg.validate().map_err(|e| err(e.to_string()))?;

    let (terrain, terrain_source): (Arc<dyn Elevation>, String) =
        match ctx.shared.get::<TerrainService>() {
            Some(t) => (t.elevation.clone(), t.source.clone()),
            None => (
                Arc::new(FlatGround(s.flat_ground_m)),
                format!(
                    "flat ground at {} m (no terrain module listed before this one)",
                    s.flat_ground_m
                ),
            ),
        };

    let mut zones = Vec::with_capacity(s.zones.len());
    for z in &s.zones {
        if zones.iter().any(|o: &NoFlyZone| o.id == z.id) {
            return Err(err(format!("duplicate no-fly zone id `{}`", z.id)));
        }
        zones.push(NoFlyZone {
            id: z.id.clone(),
            name: z.name.clone().unwrap_or_else(|| z.id.clone()),
            polygon: z.points.iter().map(|p| LatLon::new(p[0], p[1])).collect(),
        });
    }

    let mut states = ctx
        .shared
        .get::<VehicleStates>()
        .cloned()
        .unwrap_or_default();
    let mut planned = ctx
        .shared
        .get::<PlannedRoutes>()
        .cloned()
        .unwrap_or_default();
    let mut pending = Vec::new();
    let mut routes: Vec<RouteRun> = Vec::with_capacity(s.routes.len());
    for r in &s.routes {
        if r.id.trim().is_empty() {
            return Err(err("a route has an empty id".into()));
        }
        if routes.iter().any(|o| o.id == r.id) || planned.by_id.contains_key(&r.id) {
            return Err(err(format!("duplicate route id `{}`", r.id)));
        }
        if !(r.start_s.is_finite() && (0.0..=simkit::MAX_DURATION_S).contains(&r.start_s)) {
            return Err(err(format!(
                "route `{}`: start_s must be at least 0 and finite",
                r.id
            )));
        }
        let from = LatLon::new(r.from.lat, r.from.lon);
        let to = LatLon::new(r.to.lat, r.to.lon);
        let result = match plan_route(terrain.as_ref(), &cfg, from, to, &zones) {
            Ok(route) => Ok(route),
            // Settings that can never work stop the scenario from loading.
            Err(PlanError::Invalid(m)) => {
                return Err(err(format!("route `{}`: {m}", r.id)));
            }
            Err(e) => Err(e.to_string()),
        };
        let label = r.label.clone().unwrap_or_else(|| r.id.clone());
        let mut flight = None;
        match &result {
            Ok(route) => {
                pending.push(LogEvent {
                    t_ms: 0,
                    module: name.to_owned(),
                    severity: if route.warnings.is_empty() {
                        Severity::Info
                    } else {
                        Severity::Warn
                    },
                    kind: "route-planned".to_owned(),
                    text: format!(
                        "Route {label}: {:.0} m, {} waypoints, lowest {:.0} m above terrain{}",
                        route.horizontal_m,
                        route.airborne().len(),
                        route.min_agl_m,
                        if route.warnings.is_empty() {
                            String::new()
                        } else {
                            format!(" ({})", route.warnings.join("; "))
                        }
                    ),
                    lat: Some(from.lat),
                    lon: Some(from.lon),
                    entity: None,
                });
                let mission = route.to_mission();
                planned.by_id.insert(
                    r.id.clone(),
                    PlannedRoute {
                        module: name.to_owned(),
                        route: route.clone(),
                        mission: mission.clone(),
                    },
                );
                if r.fly.unwrap_or(s.fly) {
                    let vid = r.vehicle.clone().unwrap_or_else(|| r.id.clone());
                    if states.by_id.contains_key(&vid) {
                        return Err(err(format!(
                            "vehicle id `{vid}` is already used by another module"
                        )));
                    }
                    let mission_len = mission.waypoints.len();
                    let mut kc = KinematicConfig::new(vid.clone(), mission);
                    kc.cruise_speed_mps = s.cruise_speed_mps;
                    kc.max_airspeed_mps = (s.cruise_speed_mps * 1.5).max(15.0);
                    kc.max_climb_mps = s.max_climb_mps;
                    kc.max_descent_mps = s.max_descent_mps;
                    kc.accept_radius_m = 2.0;
                    kc.dt_s = 0.05;
                    let backend =
                        Kinematic::new(kc).map_err(|e| err(format!("vehicle `{vid}`: {e}")))?;
                    let state = backend.state();
                    states.by_id.insert(vid.clone(), state.clone());
                    flight = Some(Flight {
                        id: vid,
                        backend,
                        state,
                        start_s: r.start_s,
                        mission_len,
                        agl_m: None,
                        min_cruise_agl_m: None,
                        landed_reported: false,
                    });
                }
            }
            Err(e) => pending.push(LogEvent {
                t_ms: 0,
                module: name.to_owned(),
                severity: Severity::Alert,
                kind: "route-failed".to_owned(),
                text: format!("Route {label}: {e}"),
                lat: Some(from.lat),
                lon: Some(from.lon),
                entity: None,
            }),
        }
        routes.push(RouteRun {
            id: r.id.clone(),
            label,
            from,
            to,
            from_label: r.from.label.clone().unwrap_or_else(|| "origin".into()),
            to_label: r.to.label.clone().unwrap_or_else(|| "destination".into()),
            result,
            flight,
        });
    }
    ctx.shared.insert(states);
    ctx.shared.insert(planned);

    Ok(Box::new(NavModule {
        name: name.to_owned(),
        cfg,
        terrain,
        terrain_source,
        zones,
        routes,
        pending,
        cruise_speed_mps: s.cruise_speed_mps,
    }))
}

impl NavModule {
    fn advance(&mut self, t_ms: u64, t_s: f64) -> Result<(), SimError> {
        for r in &mut self.routes {
            let Some(f) = r.flight.as_mut() else {
                continue;
            };
            if t_s < f.start_s {
                continue;
            }
            f.backend
                .advance(t_s - f.start_s)
                .map_err(|e| SimError::module(&self.name, format!("vehicle `{}`: {e}", f.id)))?;
            let mut st = f.backend.state();
            st.t_s = t_s;
            f.agl_m = self
                .terrain
                .elevation_m(st.lat_deg, st.lon_deg)
                .map(|g| st.alt_msl_m - g);
            // Cruise: after the climb waypoint, before the last airborne one is reached.
            let idx = f.backend.waypoint_index();
            if idx >= 1
                && idx + 1 < f.mission_len
                && let Some(a) = f.agl_m
            {
                f.min_cruise_agl_m = Some(f.min_cruise_agl_m.map_or(a, |m: f64| m.min(a)));
            }
            if f.backend.mission_complete() && !f.landed_reported {
                f.landed_reported = true;
                self.pending.push(LogEvent {
                    t_ms,
                    module: self.name.clone(),
                    severity: Severity::Info,
                    kind: "route-complete".to_owned(),
                    text: format!("{} landed at {} after route {}", f.id, r.to_label, r.label),
                    lat: Some(st.lat_deg),
                    lon: Some(st.lon_deg),
                    entity: Some(f.id.clone()),
                });
            }
            f.state = st;
        }
        Ok(())
    }
}

impl Module for NavModule {
    fn name(&self) -> &str {
        &self.name
    }

    fn kind(&self) -> &str {
        "route-planner"
    }

    fn title(&self) -> String {
        format!("Route planner ({})", self.routes.len())
    }

    fn step(&mut self, ctx: &mut StepCtx<'_>) -> Result<(), SimError> {
        self.advance(ctx.time.t_ms, ctx.time.t_s())?;
        let flying: Vec<(String, VehicleState)> = self
            .routes
            .iter()
            .filter_map(|r| r.flight.as_ref())
            .map(|f| (f.id.clone(), f.state.clone()))
            .collect();
        if !flying.is_empty() {
            match ctx.shared.get_mut::<VehicleStates>() {
                Some(states) => states.by_id.extend(flying),
                None => ctx.shared.insert(VehicleStates {
                    by_id: flying.into_iter().collect(),
                }),
            }
        }

        let Some(f) = ctx.frame.as_deref_mut() else {
            return Ok(());
        };
        let m = self.name.as_str();
        for e in self.pending.drain(..) {
            f.event(e);
        }
        f.set_counter(
            "routes_planned",
            self.routes.iter().filter(|r| r.result.is_ok()).count() as f64,
        );

        // No-fly zones: a ring of vertices joined by links.
        for z in &self.zones {
            let n = z.polygon.len();
            for (k, p) in z.polygon.iter().enumerate() {
                let mut e = Entity::earth(
                    m,
                    "no-fly",
                    format!("{m}/zone/{}/v{k}", z.id),
                    if k == 0 {
                        z.name.clone()
                    } else {
                        String::new()
                    },
                    p.lat,
                    p.lon,
                    0.0,
                )
                .status(Status::Bad)
                .prop("zone", z.id.clone());
                if k == 0 {
                    e = e
                        .prop("buffer_m", self.cfg.buffer_m)
                        .prop("polygon", polygon_json(&z.polygon));
                }
                f.entity(e);
                f.link(
                    LinkView::new(
                        m,
                        "no-fly",
                        format!("{m}/zone/{}/e{k}", z.id),
                        format!("{m}/zone/{}/v{k}", z.id),
                        format!("{m}/zone/{}/v{}", z.id, (k + 1) % n),
                        "",
                    )
                    .status(Status::Bad),
                );
            }
        }

        for r in &self.routes {
            let mut panel = Panel::new(m, format!("Route {}", r.label));
            match &r.result {
                Err(e) => {
                    panel = panel.row("Plan", e.clone(), "", Status::Bad);
                    for (what, p, label) in
                        [("from", r.from, &r.from_label), ("to", r.to, &r.to_label)]
                    {
                        f.entity(
                            Entity::earth(
                                m,
                                "waypoint",
                                format!("{m}/{}/{what}", r.id),
                                format!("{} {label}", r.id),
                                p.lat,
                                p.lon,
                                0.0,
                            )
                            .status(Status::Bad)
                            .prop("route", r.id.clone()),
                        );
                    }
                }
                Ok(route) => {
                    let status = if route.warnings.is_empty() {
                        Status::Good
                    } else {
                        Status::Warn
                    };
                    let air = route.airborne();
                    let last = air.len().saturating_sub(1);
                    for (k, w) in air.iter().enumerate() {
                        let label = if k == 0 {
                            format!("{} {}", r.id, r.from_label)
                        } else if k == last {
                            format!("{} {}", r.id, r.to_label)
                        } else {
                            String::new()
                        };
                        let mut e = Entity::earth(
                            m,
                            "waypoint",
                            format!("{m}/{}/wp{k}", r.id),
                            label,
                            w.lat,
                            w.lon,
                            round_to(w.alt_msl_m, 1),
                        )
                        .status(status)
                        .prop("route", r.id.clone())
                        .prop("index", k as u64)
                        .prop("height_above_ground_m", round_to(w.agl_m, 1))
                        .prop("along_m", round_to(w.along_m, 0));
                        if k == 0 {
                            e = e.prop("geometry", line_json(route));
                        }
                        f.entity(e);
                        if k < last {
                            f.link(
                                LinkView::new(
                                    m,
                                    "route",
                                    format!("{m}/{}/leg{k}", r.id),
                                    format!("{m}/{}/wp{k}", r.id),
                                    format!("{m}/{}/wp{}", r.id, k + 1),
                                    if k == 0 {
                                        r.label.clone()
                                    } else {
                                        String::new()
                                    },
                                )
                                .status(status)
                                .prop("route", r.id.clone()),
                            );
                        }
                    }
                    let dur = route.duration_s(self.cruise_speed_mps, 3.0, 2.0);
                    panel = panel
                        .row("Plan", "planned", "", status)
                        .row(
                            "Length",
                            round_to(route.horizontal_m, 0),
                            "m",
                            Status::Unknown,
                        )
                        .row("Waypoints", air.len() as u64, "", Status::Unknown)
                        .row(
                            "Lowest above terrain",
                            round_to(route.min_agl_m, 1),
                            "m",
                            if route.min_agl_m >= self.cfg.min_agl_m - 1.0 {
                                Status::Good
                            } else {
                                Status::Bad
                            },
                        )
                        .row(
                            "Highest above terrain",
                            round_to(route.max_agl_m, 1),
                            "m",
                            Status::Unknown,
                        )
                        .row(
                            "Highest altitude",
                            round_to(route.max_alt_msl_m, 1),
                            "m",
                            Status::Unknown,
                        )
                        .row(
                            "Estimated flight time",
                            round_to(dur, 0),
                            "s",
                            Status::Unknown,
                        );
                    for w in &route.warnings {
                        panel = panel.row("Warning", w.clone(), "", Status::Warn);
                    }
                }
            }
            panel = panel.row("Terrain", self.terrain_source.clone(), "", Status::Unknown);

            if let Some(fl) = &r.flight {
                let st = &fl.state;
                let done = fl.backend.mission_complete();
                let waiting = ctx.time.t_s() < fl.start_s;
                let low = fl
                    .min_cruise_agl_m
                    .is_some_and(|a| a < self.cfg.min_agl_m - 1.0);
                let mode = if waiting {
                    "waiting"
                } else if done {
                    "landed"
                } else {
                    "en route"
                };
                let mut e = Entity::earth(
                    m,
                    "drone",
                    fl.id.clone(),
                    format!("{} ({})", fl.id, r.label),
                    st.lat_deg,
                    st.lon_deg,
                    round_to(st.alt_msl_m, 2),
                )
                .status(if done || waiting {
                    Status::Off
                } else if low {
                    Status::Warn
                } else {
                    Status::Good
                })
                .prop("route", r.id.clone())
                .prop("mode", mode)
                .prop("speed_mps", round_to(st.ground_speed_mps(), 2))
                .prop("climb_mps", round_to(st.climb_rate_mps(), 2))
                .prop("waypoint", fl.backend.waypoint_index() as u64);
                if let Some(a) = st.attitude {
                    e = e.heading(round_to(a.yaw_deg, 1));
                }
                if let Some(a) = fl.agl_m {
                    e = e.prop("height_above_ground_m", round_to(a, 1));
                    f.series(format!("{m}/{}/agl_m", fl.id), round_to(a, 2));
                }
                f.entity(e);
                panel = panel.row("Vehicle", format!("{} {mode}", fl.id), "", Status::Unknown);
                if let Some(a) = fl.min_cruise_agl_m {
                    panel = panel.row(
                        "Lowest flown above terrain",
                        round_to(a, 1),
                        "m",
                        if low { Status::Warn } else { Status::Good },
                    );
                }
            }
            f.panel(panel);
        }
        Ok(())
    }
}

fn polygon_json(p: &[LatLon]) -> serde_json::Value {
    let mut ring: Vec<serde_json::Value> = p
        .iter()
        .map(|q| serde_json::json!([q.lon, q.lat]))
        .collect();
    if let Some(first) = ring.first().cloned() {
        ring.push(first);
    }
    serde_json::json!({ "type": "Polygon", "coordinates": [ring] })
}

fn line_json(route: &Route) -> serde_json::Value {
    let coords: Vec<serde_json::Value> = route
        .waypoints
        .iter()
        .map(|w| serde_json::json!([w.lon, w.lat, round_to(w.alt_msl_m, 1)]))
        .collect();
    serde_json::json!({ "type": "LineString", "coordinates": coords })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unknown_setting_is_an_error() {
        let t: toml::Table = toml::from_str(
            "min_agl_m = 30\nbogus = 1\n[[route]]\nid='r'\nfrom={lat=1.0,lon=1.0}\nto={lat=1.01,lon=1.0}\n",
        )
        .unwrap();
        assert!(parse("nav", &t).is_err());
        let ok: toml::Table = toml::from_str(
            "min_agl_m = 30\nmax_alt_msl_m = 500\n[[route]]\nid='r'\nfrom={lat=1.0,lon=1.0}\nto={lat=1.01,lon=1.0}\n",
        )
        .unwrap();
        let s = parse("nav", &ok).unwrap();
        assert_eq!(s.plan.max_alt_msl_m, Some(500.0));
        assert_eq!(s.plan.min_agl_m, 30.0);
    }
}
