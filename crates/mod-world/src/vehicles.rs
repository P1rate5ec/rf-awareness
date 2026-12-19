//! Kind `vehicles`: moves vehicles with the `vehicle` crate and publishes their states.

use serde::Deserialize;
use sim_services::{TerrainService, VehicleStates};
use simkit::{BuildCtx, Entity, LogEvent, Module, Panel, Severity, SimError, Status, StepCtx};
use vehicle::{
    BatteryConfig, Fidelity, GeoPoint, Kinematic, KinematicConfig, LocalFrame, Mission, PointMass,
    PointMassConfig, Position, PowerModel, Propulsion, SimplePower, VehicleBackend, VehicleError,
    VehicleState, Waypoint, WindConfig,
};

use crate::{builtin_catalog, load_build, parse_settings, round_to};

/// Spacing of the samples used to check a planned leg against terrain, m.
const LEG_CHECK_STEP_M: f64 = 25.0;
/// Most terrain samples taken along one mission leg (about 2500 km at 25 m).
const MAX_LEG_CHECK_STEPS: f64 = 100_000.0;
/// Largest local waypoint offset from the vehicle origin, m.
const MAX_LOCAL_OFFSET_M: f64 = 1_000_000.0;
/// More than this far below the terrain surface counts as "below terrain", m. Leaves
/// room for interpolation differences when a vehicle sits on the ground.
const BELOW_TERRAIN_TOLERANCE_M: f64 = 1.0;
/// Upper bound on waypoints after a looped mission is unrolled.
const MAX_UNROLLED_WAYPOINTS: usize = 20_000;

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct Settings {
    #[serde(default, rename = "vehicle")]
    vehicles: Vec<VehicleCfg>,
    /// Warn when a vehicle is less than this far above the terrain, m.
    #[serde(default = "d_clearance")]
    clearance_warn_m: f64,
    /// Clearance warnings are not raised this close (horizontally) to the home point,
    /// where the vehicle takes off and lands, m.
    #[serde(default = "d_takeoff_radius")]
    takeoff_radius_m: f64,
    /// Battery levels that raise an event when crossed, percent.
    #[serde(default = "d_low_battery")]
    low_battery_pct: Vec<f64>,
    /// At this battery level a built-in vehicle stops its mission and descends where
    /// it is. 0 turns the forced landing off.
    #[serde(default = "d_land_at")]
    land_at_pct: f64,
}

fn d_clearance() -> f64 {
    20.0
}
fn d_takeoff_radius() -> f64 {
    40.0
}
fn d_low_battery() -> Vec<f64> {
    vec![30.0, 15.0]
}
fn d_land_at() -> f64 {
    5.0
}
fn d_backend() -> String {
    "kinematic".to_owned()
}
fn d_hundred() -> f64 {
    100.0
}
fn d_one_u8() -> u8 {
    1
}
fn d_tau() -> f64 {
    3.0
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct OriginCfg {
    lat: f64,
    lon: f64,
    /// Altitude above mean sea level, m. Left out: terrain height there when a
    /// terrain module runs before this one, otherwise 0.
    #[serde(default)]
    alt_m: Option<f64>,
}

#[derive(Debug, Clone, Default, Deserialize)]
#[serde(deny_unknown_fields)]
struct WaypointCfg {
    #[serde(default)]
    east_m: Option<f64>,
    #[serde(default)]
    north_m: Option<f64>,
    #[serde(default)]
    up_m: Option<f64>,
    #[serde(default)]
    lat: Option<f64>,
    #[serde(default)]
    lon: Option<f64>,
    #[serde(default)]
    alt_m: Option<f64>,
    #[serde(default)]
    speed_mps: Option<f64>,
    #[serde(default)]
    hold_s: f64,
    #[serde(default)]
    fly_through: bool,
}

#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
struct WindCfg {
    #[serde(default)]
    east_mps: f64,
    #[serde(default)]
    north_mps: f64,
    #[serde(default)]
    turbulence_sigma_mps: f64,
    #[serde(default = "d_tau")]
    turbulence_tau_s: f64,
}

impl Default for WindCfg {
    fn default() -> Self {
        Self {
            east_mps: 0.0,
            north_mps: 0.0,
            turbulence_sigma_mps: 0.0,
            turbulence_tau_s: d_tau(),
        }
    }
}

#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
struct BatteryCfg {
    capacity_wh: f64,
    voltage_full_v: f64,
    voltage_empty_v: f64,
}

#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
struct PowerCfg {
    hover_w: f64,
    #[serde(default)]
    drag_w_per_mps3: f64,
    #[serde(default)]
    climb_w_per_mps: f64,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct VehicleCfg {
    id: String,
    #[serde(default)]
    label: Option<String>,
    #[serde(default = "d_backend")]
    backend: String,
    origin: OriginCfg,
    #[serde(default)]
    waypoints: Vec<WaypointCfg>,
    #[serde(default, rename = "loop")]
    repeat: bool,
    #[serde(default)]
    cruise_speed_mps: Option<f64>,
    #[serde(default)]
    max_speed_mps: Option<f64>,
    #[serde(default)]
    max_climb_mps: Option<f64>,
    #[serde(default)]
    max_descent_mps: Option<f64>,
    #[serde(default)]
    max_accel_mps2: Option<f64>,
    #[serde(default)]
    max_turn_rate_dps: Option<f64>,
    #[serde(default)]
    accept_radius_m: Option<f64>,
    #[serde(default)]
    wind: WindCfg,
    // Drone build and the conditions it is evaluated under.
    #[serde(default)]
    build: Option<String>,
    #[serde(default)]
    temperature_c: Option<f64>,
    #[serde(default)]
    battery_temperature_c: Option<f64>,
    #[serde(default)]
    payload_g: f64,
    #[serde(default = "d_hundred")]
    initial_battery_pct: f64,
    // Hand-entered energy model (kinematic backend, when there is no build).
    #[serde(default)]
    battery: Option<BatteryCfg>,
    #[serde(default)]
    power: Option<PowerCfg>,
    // Hand-entered airframe (point-mass backend, when there is no build).
    #[serde(default)]
    mass_kg: Option<f64>,
    #[serde(default)]
    max_thrust_n: Option<f64>,
    #[serde(default)]
    drag_area_m2: Option<f64>,
    // MAVLink backend.
    #[cfg_attr(not(feature = "mavlink"), allow(dead_code))]
    #[serde(default)]
    mavlink_bind: Option<String>,
    #[cfg_attr(not(feature = "mavlink"), allow(dead_code))]
    #[serde(default = "d_one_u8")]
    mavlink_system_id: u8,
    #[cfg_attr(not(feature = "mavlink"), allow(dead_code))]
    #[serde(default)]
    mavlink_stale_after_s: Option<f64>,
}

/// Battery power as a function of flight condition, cloneable so a forced landing can
/// carry it over to the descent.
#[derive(Debug, Clone)]
enum PowerSpec {
    Simple(SimplePower),
    /// Power-versus-airspeed points from a drone build, plus power per m/s of climb.
    Curve {
        points: Vec<(f64, f64)>,
        climb_w_per_mps: f64,
    },
}

impl PowerModel for PowerSpec {
    fn power_w(&self, airspeed_mps: f64, climb_rate_mps: f64) -> f64 {
        match self {
            PowerSpec::Simple(p) => p.power_w(airspeed_mps, climb_rate_mps),
            PowerSpec::Curve {
                points,
                climb_w_per_mps,
            } => interp(points, airspeed_mps) + climb_w_per_mps * climb_rate_mps.max(0.0),
        }
    }
}

/// Linear interpolation in a table sorted by x, held constant outside it.
fn interp(points: &[(f64, f64)], x: f64) -> f64 {
    let (Some(first), Some(last)) = (points.first(), points.last()) else {
        return 0.0;
    };
    if !x.is_finite() || x <= first.0 {
        return first.1;
    }
    if x >= last.0 {
        return last.1;
    }
    for w in points.windows(2) {
        let (a, b) = (w[0], w[1]);
        if x <= b.0 {
            let span = b.0 - a.0;
            let t = if span > 0.0 { (x - a.0) / span } else { 0.0 };
            return a.1 + (b.1 - a.1) * t;
        }
    }
    last.1
}

enum Backend {
    Kinematic(Box<Kinematic>),
    PointMass(Box<PointMass>),
    #[cfg(feature = "mavlink")]
    Mavlink(Box<vehicle::MavlinkBackend>),
}

impl Backend {
    fn as_dyn(&mut self) -> &mut dyn VehicleBackend {
        match self {
            Backend::Kinematic(k) => k.as_mut(),
            Backend::PointMass(p) => p.as_mut(),
            #[cfg(feature = "mavlink")]
            Backend::Mavlink(m) => m.as_mut(),
        }
    }

    fn state(&self) -> VehicleState {
        match self {
            Backend::Kinematic(k) => k.state(),
            Backend::PointMass(p) => p.state(),
            #[cfg(feature = "mavlink")]
            Backend::Mavlink(m) => m.state(),
        }
    }

    fn fidelity(&self) -> Fidelity {
        match self {
            Backend::Kinematic(k) => k.capabilities().fidelity,
            Backend::PointMass(p) => p.capabilities().fidelity,
            #[cfg(feature = "mavlink")]
            Backend::Mavlink(m) => m.capabilities().fidelity,
        }
    }

    /// `(waypoint index, mission complete)` for the built-in backends.
    fn progress(&self) -> Option<(usize, bool)> {
        match self {
            Backend::Kinematic(k) => Some((k.waypoint_index(), k.mission_complete())),
            Backend::PointMass(p) => Some((p.waypoint_index(), p.mission_complete())),
            #[cfg(feature = "mavlink")]
            Backend::Mavlink(_) => None,
        }
    }

    fn backend_name(&self) -> &'static str {
        match self {
            Backend::Kinematic(_) => "kinematic",
            Backend::PointMass(_) => "point-mass",
            #[cfg(feature = "mavlink")]
            Backend::Mavlink(_) => "mavlink",
        }
    }
}

fn fidelity_label(f: Fidelity) -> &'static str {
    match f {
        Fidelity::Kinematic => "kinematic path follower (speed and turn limits, no forces)",
        Fidelity::PointMass => "point mass (thrust, drag, gravity; not 6-DOF)",
        Fidelity::ExternalAutopilot => "external autopilot over MAVLink (not reproducible)",
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Landing {
    No,
    Descending,
    Landed,
}

struct Vehicle {
    id: String,
    label: String,
    backend: Backend,
    /// Simulated time at which the current backend's own clock started, s.
    t0_s: f64,
    home: GeoPoint,
    home_frame: LocalFrame,
    /// Waypoints in one lap (the mission as written).
    lap_len: usize,
    laps: usize,
    power: Option<PowerSpec>,
    capacity_wh: Option<f64>,
    voltage_v: (f64, f64),
    wind: WindCfg,
    build_note: Option<String>,
    planned_clearance_m: Option<f64>,
    max_speed_mps: f64,
    // Running state.
    state: VehicleState,
    last_wp_index: usize,
    complete_reported: bool,
    thresholds_fired: Vec<bool>,
    clearance_level: u8,
    distance_m: f64,
    last_enu: Option<[f64; 3]>,
    landing: Landing,
    empty_reported: bool,
    stale: bool,
    agl_m: Option<f64>,
}

impl Vehicle {
    fn battery_pct(&self) -> Option<f64> {
        self.state.battery.and_then(|b| b.remaining_pct)
    }

    fn power_w(&self) -> Option<f64> {
        let b = self.state.battery?;
        Some(b.voltage_v? * b.current_a?).filter(|p| p.is_finite())
    }

    fn time_remaining_s(&self) -> Option<f64> {
        let wh = self.capacity_wh? * self.battery_pct()? / 100.0;
        let p = self.power_w()?;
        (p > 1.0).then(|| wh / p * 3600.0)
    }

    fn mode(&self) -> String {
        match self.landing {
            Landing::Descending => "LAND (battery)".to_owned(),
            Landing::Landed => "LANDED (battery)".to_owned(),
            Landing::No => self
                .state
                .flight_mode
                .clone()
                .unwrap_or_else(|| "UNKNOWN".to_owned()),
        }
    }
}

struct VehiclesModule {
    name: String,
    settings: Settings,
    terrain: Option<TerrainService>,
    vehicles: Vec<Vehicle>,
    pending: Vec<LogEvent>,
}

fn verr(name: &str, id: &str, e: impl std::fmt::Display) -> SimError {
    SimError::module(name, format!("vehicle `{id}`: {e}"))
}

fn positive(name: &str, id: &str, what: &str, v: Option<f64>) -> Result<(), SimError> {
    match v {
        Some(x) if !(x.is_finite() && x > 0.0) => {
            Err(verr(name, id, format!("{what} must be greater than 0")))
        }
        _ => Ok(()),
    }
}

fn waypoint(name: &str, id: &str, i: usize, w: &WaypointCfg) -> Result<Waypoint, SimError> {
    let local = (w.east_m, w.north_m, w.up_m);
    let geo = (w.lat, w.lon, w.alt_m);
    let mut wp = match (local, geo) {
        ((Some(e), Some(n), Some(u)), (None, None, None)) => {
            if ![e, n, u]
                .iter()
                .all(|v| v.is_finite() && v.abs() <= MAX_LOCAL_OFFSET_M)
            {
                return Err(verr(
                    name,
                    id,
                    format!(
                        "waypoint {}: east_m, north_m and up_m must be finite and within {MAX_LOCAL_OFFSET_M} m of the origin",
                        i + 1
                    ),
                ));
            }
            Waypoint::local(e, n, u)
        }
        ((None, None, None), (Some(lat), Some(lon), Some(alt))) => {
            if !(lat.abs() <= 90.0 && lon.abs() <= 180.0 && alt.is_finite()) {
                return Err(verr(
                    name,
                    id,
                    format!(
                        "waypoint {}: lat/lon out of range or alt_m not finite",
                        i + 1
                    ),
                ));
            }
            Waypoint::geo(lat, lon, alt)
        }
        _ => {
            return Err(verr(
                name,
                id,
                format!(
                    "waypoint {}: give either east_m, north_m and up_m (metres from the origin) or lat, lon and alt_m (above sea level)",
                    i + 1
                ),
            ));
        }
    };
    wp.speed_mps = w.speed_mps;
    wp.hold_s = w.hold_s;
    wp.fly_through = w.fly_through;
    Ok(wp)
}

fn waypoint_enu(frame: &LocalFrame, w: &Waypoint) -> [f64; 3] {
    match w.position {
        Position::Local {
            east_m,
            north_m,
            up_m,
        } => [east_m, north_m, up_m],
        Position::Geo {
            lat_deg,
            lon_deg,
            alt_msl_m,
        } => frame.to_enu(&GeoPoint {
            lat_deg,
            lon_deg,
            alt_msl_m,
        }),
    }
}

fn dist3(a: [f64; 3], b: [f64; 3]) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}

/// Lowest planned height above terrain over the mission legs, outside the take-off
/// zone: `(clearance m, leg number from 1, lat, lon)`.
fn check_mission(
    terrain: &TerrainService,
    frame: &LocalFrame,
    points: &[[f64; 3]],
    takeoff_radius_m: f64,
) -> Option<(f64, usize, f64, f64)> {
    let mut worst: Option<(f64, usize, f64, f64)> = None;
    for (leg, w) in points.windows(2).enumerate() {
        let (a, b) = (w[0], w[1]);
        let steps = (dist3(a, b) / LEG_CHECK_STEP_M)
            .ceil()
            .clamp(1.0, MAX_LEG_CHECK_STEPS) as usize;
        for i in 0..=steps {
            let t = i as f64 / steps as f64;
            let p = [
                a[0] + (b[0] - a[0]) * t,
                a[1] + (b[1] - a[1]) * t,
                a[2] + (b[2] - a[2]) * t,
            ];
            if (p[0] * p[0] + p[1] * p[1]).sqrt() < takeoff_radius_m {
                continue;
            }
            let g = frame.to_geo(p);
            let Some(ground) = terrain.elevation.elevation_m(g.lat_deg, g.lon_deg) else {
                continue;
            };
            let clearance = g.alt_msl_m - ground;
            if clearance.is_finite() && worst.is_none_or(|w| clearance < w.0) {
                worst = Some((clearance, leg + 1, g.lat_deg, g.lon_deg));
            }
        }
    }
    worst
}

#[cfg(not(feature = "mavlink"))]
fn mavlink_backend(name: &str, v: &VehicleCfg) -> Result<Backend, SimError> {
    Err(verr(
        name,
        &v.id,
        "backend \"mavlink\" was asked for, but this program was built without MAVLink support. \
         Rebuild with the cargo feature `mavlink` of the mod-world crate, for example \
         `cargo run -p sim --features mod-world/mavlink -- ...`, or use backend \"kinematic\" or \"point-mass\"",
    ))
}

#[cfg(feature = "mavlink")]
fn mavlink_backend(name: &str, v: &VehicleCfg) -> Result<Backend, SimError> {
    let addr = v
        .mavlink_bind
        .as_deref()
        .unwrap_or(vehicle::DEFAULT_GCS_BIND);
    let mut b = vehicle::MavlinkBackend::bind(v.id.clone(), addr, v.mavlink_system_id)
        .map_err(|e| verr(name, &v.id, format!("MAVLink listener on {addr}: {e}")))?;
    if let Some(s) = v.mavlink_stale_after_s {
        b = b.with_stale_after(s);
    }
    Ok(Backend::Mavlink(Box::new(b)))
}

pub(crate) fn build(
    name: &str,
    settings: &toml::Table,
    ctx: &mut BuildCtx<'_>,
) -> Result<Box<dyn Module>, SimError> {
    let mut s: Settings = parse_settings(name, settings)?;
    if s.vehicles.is_empty() {
        return Err(SimError::module(
            name,
            "no vehicles: add at least one [[module.vehicle]] table",
        ));
    }
    let limits_ok = s.clearance_warn_m.is_finite()
        && s.takeoff_radius_m.is_finite()
        && s.takeoff_radius_m >= 0.0
        && (0.0..100.0).contains(&s.land_at_pct)
        && s.low_battery_pct.iter().all(|p| (0.0..=100.0).contains(p));
    if !limits_ok {
        return Err(SimError::module(
            name,
            "clearance_warn_m and takeoff_radius_m must be finite, land_at_pct 0 to below 100, low_battery_pct values 0 to 100",
        ));
    }
    s.low_battery_pct.sort_by(|a, b| b.total_cmp(a));
    let terrain = ctx.shared.get::<TerrainService>().cloned();
    let mut pending = Vec::new();
    let mut vehicles: Vec<Vehicle> = Vec::new();
    let mut catalog = None;

    for v in &s.vehicles {
        let id = v.id.as_str();
        if id.is_empty() || vehicles.iter().any(|o| o.id == id) {
            return Err(SimError::module(
                name,
                format!("vehicle id `{id}` is empty or used twice"),
            ));
        }
        if !(v.origin.lat.is_finite()
            && v.origin.lon.is_finite()
            && v.origin.lat.abs() <= 89.0
            && v.origin.lon.abs() <= 180.0)
        {
            return Err(verr(
                name,
                id,
                "origin: lat must be within -89..89, lon within -180..180",
            ));
        }
        for (what, val) in [
            ("cruise_speed_mps", v.cruise_speed_mps),
            ("max_speed_mps", v.max_speed_mps),
            ("max_climb_mps", v.max_climb_mps),
            ("max_descent_mps", v.max_descent_mps),
            ("max_accel_mps2", v.max_accel_mps2),
            ("max_turn_rate_dps", v.max_turn_rate_dps),
            ("accept_radius_m", v.accept_radius_m),
            ("mass_kg", v.mass_kg),
            ("max_thrust_n", v.max_thrust_n),
        ] {
            positive(name, id, what, val)?;
        }
        if !(v.payload_g.is_finite() && v.payload_g >= 0.0)
            || !(0.0..=100.0).contains(&v.initial_battery_pct)
        {
            return Err(verr(
                name,
                id,
                "payload_g must be >= 0 and initial_battery_pct 0 to 100",
            ));
        }
        let origin_alt = match v.origin.alt_m {
            Some(a) if a.is_finite() => a,
            Some(_) => return Err(verr(name, id, "origin.alt_m must be finite")),
            None => terrain
                .as_ref()
                .and_then(|t| t.elevation.elevation_m(v.origin.lat, v.origin.lon))
                .filter(|h| h.is_finite())
                .unwrap_or(0.0),
        };
        let home = GeoPoint {
            lat_deg: v.origin.lat,
            lon_deg: v.origin.lon,
            alt_msl_m: origin_alt,
        };
        let home_frame = LocalFrame::new(home);
        let label = v.label.clone().unwrap_or_else(|| v.id.clone());

        // Mission: the lap as written, then unrolled when it loops.
        let lap: Vec<Waypoint> = v
            .waypoints
            .iter()
            .enumerate()
            .map(|(i, w)| waypoint(name, id, i, w))
            .collect::<Result<_, _>>()?;
        let lap_enu: Vec<[f64; 3]> = lap.iter().map(|w| waypoint_enu(&home_frame, w)).collect();
        let cruise = v.cruise_speed_mps.unwrap_or(8.0);
        let mut laps = 1usize;
        if v.repeat && !lap.is_empty() {
            let mut lap_m = 0.0;
            for w in lap_enu.windows(2) {
                lap_m += dist3(w[0], w[1]);
            }
            if let (Some(first), Some(last)) = (lap_enu.first(), lap_enu.last()) {
                lap_m += dist3(*last, *first);
            }
            let fastest = v.max_speed_mps.unwrap_or(cruise).max(cruise);
            let lap_s = (lap_m / fastest + lap.iter().map(|w| w.hold_s).sum::<f64>()).max(1.0);
            let wanted = (ctx.sim.duration_s / lap_s).ceil() as usize + 1;
            laps = wanted.clamp(1, (MAX_UNROLLED_WAYPOINTS / lap.len()).max(1));
        }
        let mut waypoints = Vec::with_capacity(lap.len() * laps);
        for _ in 0..laps {
            waypoints.extend(lap.iter().copied());
        }
        let mission = Mission {
            origin: home,
            waypoints,
        };

        // Check the plan against terrain before anything flies.
        let mut planned_clearance_m = None;
        if let Some(t) = &terrain {
            let mut pts = vec![[0.0; 3]];
            pts.extend(lap_enu.iter().copied());
            if v.repeat {
                if let Some(first) = lap_enu.first() {
                    pts.push(*first);
                }
            }
            if let Some((clear, leg, lat, lon)) =
                check_mission(t, &home_frame, &pts, s.takeoff_radius_m)
            {
                planned_clearance_m = Some(clear);
                if clear < s.clearance_warn_m {
                    let below = clear < 0.0;
                    pending.push(LogEvent {
                        t_ms: 0,
                        module: name.to_owned(),
                        severity: if below {
                            Severity::Alert
                        } else {
                            Severity::Warn
                        },
                        kind: "terrain-clearance".to_owned(),
                        text: if below {
                            format!(
                                "{label}: planned mission goes {:.0} m BELOW the terrain on leg {leg} (terrain following is not modelled; raise the waypoints)",
                                -clear
                            )
                        } else {
                            format!(
                                "{label}: planned mission passes only {:.0} m above the terrain on leg {leg} (limit {:.0} m)",
                                clear, s.clearance_warn_m
                            )
                        },
                        lat: Some(lat),
                        lon: Some(lon),
                        entity: Some(v.id.clone()),
                    });
                }
            }
        }

        let wind = WindConfig {
            east_mps: v.wind.east_mps,
            north_mps: v.wind.north_mps,
            turbulence_sigma_mps: v.wind.turbulence_sigma_mps,
            turbulence_tau_s: v.wind.turbulence_tau_s,
            seed: ctx.seed_for(&format!("{name}/{id}")),
        };
        let wind_speed = (v.wind.east_mps.powi(2) + v.wind.north_mps.powi(2)).sqrt();

        // Optional drone build: mass, thrust, drag, power curve and usable energy.
        let mut build_note = None;
        let mut built = None;
        if let Some(spec) = &v.build {
            let mut selection = load_build(name, spec, ctx)?;
            selection.extra_mass_g += v.payload_g;
            if catalog.is_none() {
                catalog = Some(builtin_catalog(name)?);
            }
            let Some(cat) = catalog.as_ref() else {
                return Err(verr(name, id, "drone parts catalogue is not available"));
            };
            let temperature_c = v.temperature_c.unwrap_or(15.0);
            let conditions = drone_build::Conditions {
                altitude_m: origin_alt.max(0.0),
                temperature_c,
                battery_temperature_c: v.battery_temperature_c,
                wind_mps: wind_speed,
                ..drone_build::Conditions::default()
            };
            let report = drone_build::evaluate(&selection, cat, &conditions);
            let problems: Vec<&drone_build::Issue> = report
                .issues
                .iter()
                .filter(|i| i.severity != drone_build::Severity::Info)
                .collect();
            let (Some(def), Some(perf)) = (report.vehicle.clone(), report.performance.clone())
            else {
                let why: Vec<String> = problems.iter().map(|i| i.message.clone()).collect();
                return Err(verr(
                    name,
                    id,
                    format!("drone build cannot fly: {}", why.join("; ")),
                ));
            };
            for i in &problems {
                pending.push(LogEvent {
                    t_ms: 0,
                    module: name.to_owned(),
                    severity: Severity::Warn,
                    kind: "build".to_owned(),
                    text: format!("{label}: build check ({}): {}", i.code, i.message),
                    entity: Some(v.id.clone()),
                    ..LogEvent::default()
                });
            }
            build_note = Some(format!(
                "{} at {:.0} C: {:.0} Wh usable of {:.0} Wh nominal, hover {:.0} W, about {:.1} min hover (cold derating is an approximation)",
                if report.name.is_empty() {
                    spec.as_str()
                } else {
                    report.name.as_str()
                },
                temperature_c,
                def.battery_energy_wh,
                def.battery_nominal_energy_wh,
                def.hover_power_w,
                perf.hover_endurance_s.expected / 60.0
            ));
            built = Some((def, perf));
        } else if v.temperature_c.is_some()
            || v.battery_temperature_c.is_some()
            || v.payload_g > 0.0
        {
            return Err(verr(
                name,
                id,
                "temperature_c, battery_temperature_c and payload_g only apply with a drone build (set build = \"reference\" or a build file)",
            ));
        }

        let mut power: Option<PowerSpec> = None;
        let mut capacity_wh = None;
        let mut voltage_v = (0.0, 0.0);
        let mut max_speed_mps = 0.0;
        let backend = match v.backend.as_str() {
            "kinematic" => {
                let mut cfg = KinematicConfig::new(v.id.clone(), mission);
                if let Some((def, _)) = &built {
                    if def.max_speed_mps.is_finite() && def.max_speed_mps > 0.0 {
                        cfg.max_airspeed_mps = def.max_speed_mps;
                    }
                }
                if let Some(x) = v.max_speed_mps {
                    cfg.max_airspeed_mps = x;
                }
                cfg.cruise_speed_mps = cruise.min(cfg.max_airspeed_mps);
                if let Some(x) = v.max_climb_mps {
                    cfg.max_climb_mps = x;
                }
                if let Some(x) = v.max_descent_mps {
                    cfg.max_descent_mps = x;
                }
                if let Some(x) = v.max_accel_mps2 {
                    cfg.max_accel_mps2 = x;
                }
                if let Some(x) = v.max_turn_rate_dps {
                    cfg.max_turn_rate_dps = x;
                }
                if let Some(x) = v.accept_radius_m {
                    cfg.accept_radius_m = x;
                }
                cfg.wind = wind;
                max_speed_mps = cfg.max_airspeed_mps;
                let mut k = Kinematic::new(cfg).map_err(|e| verr(name, id, e))?;
                let energy = if let Some((def, perf)) = &built {
                    // Climb power: weight times climb rate through the drive train. A
                    // simplification; the build's curve itself is for level flight.
                    let eff = perf.drive_efficiency.clamp(0.2, 1.0);
                    Some((
                        BatteryConfig {
                            capacity_wh: def.battery_energy_wh,
                            voltage_full_v: def.battery_nominal_voltage_v,
                            voltage_empty_v: def.battery_nominal_voltage_v,
                            initial_remaining_pct: v.initial_battery_pct,
                            temperature_c: v.battery_temperature_c.or(v.temperature_c),
                        },
                        PowerSpec::Curve {
                            points: def
                                .power_curve
                                .iter()
                                .map(|p| (p.speed_mps, p.power_w))
                                .collect(),
                            climb_w_per_mps: def.mass_kg * vehicle::STANDARD_GRAVITY / eff,
                        },
                    ))
                } else {
                    match (v.battery, v.power) {
                        (Some(b), Some(p)) => Some((
                            BatteryConfig {
                                capacity_wh: b.capacity_wh,
                                voltage_full_v: b.voltage_full_v,
                                voltage_empty_v: b.voltage_empty_v,
                                initial_remaining_pct: v.initial_battery_pct,
                                temperature_c: None,
                            },
                            PowerSpec::Simple(SimplePower {
                                hover_w: p.hover_w,
                                drag_w_per_mps3: p.drag_w_per_mps3,
                                climb_w_per_mps: p.climb_w_per_mps,
                            }),
                        )),
                        (None, None) => None,
                        _ => {
                            return Err(verr(
                                name,
                                id,
                                "battery and power must be given together (or use a drone build)",
                            ));
                        }
                    }
                };
                if let Some((battery, spec)) = energy {
                    capacity_wh = Some(battery.capacity_wh);
                    voltage_v = (battery.voltage_full_v, battery.voltage_empty_v);
                    k = k
                        .with_energy(battery, spec.clone())
                        .map_err(|e| verr(name, id, e))?;
                    power = Some(spec);
                }
                Backend::Kinematic(Box::new(k))
            }
            "point-mass" => {
                if v.battery.is_some() || v.power.is_some() {
                    return Err(verr(
                        name,
                        id,
                        "the point-mass backend takes its battery and power from a drone build (set build), not from battery/power tables",
                    ));
                }
                let mut cfg = PointMassConfig::new(v.id.clone(), mission);
                if let Some((def, perf)) = &built {
                    cfg.mass_kg = def.mass_kg;
                    cfg.max_thrust_n = def.max_thrust_n;
                    cfg.drag_area_m2 = def.drag_area_m2;
                    cfg.air_density_kgm3 = perf.air_density_kg_m3;
                    let weight_n = def.mass_kg * cfg.gravity_mps2;
                    let disk_area_m2 = weight_n / perf.disk_loading_n_m2;
                    let ideal_w = vehicle::momentum_hover_power_w(
                        weight_n,
                        cfg.air_density_kgm3,
                        disk_area_m2,
                    );
                    let rotor_w = def.hover_power_w - perf.avionics_power_w;
                    if disk_area_m2.is_finite() && disk_area_m2 > 0.0 && rotor_w > 0.0 {
                        // Efficiency chosen so that hover draws the build's hover power.
                        cfg.propulsion = Some(Propulsion {
                            disk_area_m2,
                            efficiency: (ideal_w / rotor_w).clamp(0.05, 1.0),
                            avionics_w: perf.avionics_power_w.max(0.0),
                        });
                        let battery = BatteryConfig {
                            capacity_wh: def.battery_energy_wh,
                            voltage_full_v: def.battery_nominal_voltage_v,
                            voltage_empty_v: def.battery_nominal_voltage_v,
                            initial_remaining_pct: v.initial_battery_pct,
                            temperature_c: v.battery_temperature_c.or(v.temperature_c),
                        };
                        capacity_wh = Some(battery.capacity_wh);
                        voltage_v = (battery.voltage_full_v, battery.voltage_empty_v);
                        cfg.battery = Some(battery);
                        power = Some(PowerSpec::Curve {
                            points: def
                                .power_curve
                                .iter()
                                .map(|p| (p.speed_mps, p.power_w))
                                .collect(),
                            climb_w_per_mps: def.mass_kg * vehicle::STANDARD_GRAVITY
                                / perf.drive_efficiency.clamp(0.2, 1.0),
                        });
                    }
                    if def.max_speed_mps.is_finite() && def.max_speed_mps > 0.0 {
                        cfg.max_speed_mps = cfg.max_speed_mps.min(def.max_speed_mps);
                    }
                }
                if let Some(x) = v.mass_kg {
                    // Keep the default 2:1 thrust-to-weight unless thrust is given too.
                    cfg.max_thrust_n *= x / cfg.mass_kg;
                    cfg.mass_kg = x;
                }
                if let Some(x) = v.max_thrust_n {
                    cfg.max_thrust_n = x;
                }
                if let Some(x) = v.drag_area_m2 {
                    if !(x.is_finite() && x >= 0.0) {
                        return Err(verr(name, id, "drag_area_m2 must be >= 0"));
                    }
                    cfg.drag_area_m2 = x;
                }
                if let Some(x) = v.max_speed_mps.or(v.cruise_speed_mps) {
                    cfg.max_speed_mps = x;
                }
                if let Some(x) = v.max_climb_mps {
                    cfg.max_climb_mps = x;
                }
                if let Some(x) = v.max_descent_mps {
                    cfg.max_descent_mps = x;
                }
                if let Some(x) = v.accept_radius_m {
                    cfg.accept_radius_m = x;
                }
                cfg.wind = wind;
                max_speed_mps = cfg.max_speed_mps;
                Backend::PointMass(Box::new(
                    PointMass::new(cfg).map_err(|e| verr(name, id, e))?,
                ))
            }
            "mavlink" => mavlink_backend(name, v)?,
            other => {
                return Err(verr(
                    name,
                    id,
                    format!(
                        "unknown backend \"{other}\" (use \"kinematic\", \"point-mass\" or \"mavlink\")"
                    ),
                ));
            }
        };

        let state = backend.state();
        vehicles.push(Vehicle {
            id: v.id.clone(),
            label,
            backend,
            t0_s: 0.0,
            home,
            home_frame,
            lap_len: lap.len(),
            laps,
            power,
            capacity_wh,
            voltage_v,
            wind: v.wind,
            build_note,
            planned_clearance_m,
            max_speed_mps,
            state,
            last_wp_index: 0,
            complete_reported: false,
            thresholds_fired: vec![false; s.low_battery_pct.len()],
            clearance_level: 0,
            distance_m: 0.0,
            last_enu: None,
            landing: Landing::No,
            empty_reported: false,
            stale: false,
            agl_m: None,
        });
    }

    // Publish the starting states so modules built after this one can see the ids.
    let mut states = ctx
        .shared
        .get::<VehicleStates>()
        .cloned()
        .unwrap_or_default();
    for v in &vehicles {
        if states.by_id.contains_key(&v.id) {
            return Err(SimError::module(
                name,
                format!(
                    "vehicle id `{}` is already used by another vehicles module",
                    v.id
                ),
            ));
        }
        states.by_id.insert(v.id.clone(), v.state.clone());
    }
    ctx.shared.insert(states);

    Ok(Box::new(VehiclesModule {
        name: name.to_owned(),
        settings: s,
        terrain,
        vehicles,
        pending,
    }))
}

impl VehiclesModule {
    fn event(&mut self, t_ms: u64, i: usize, severity: Severity, kind: &str, text: String) {
        let v = &self.vehicles[i];
        let (lat, lon) = if v.state.position_valid {
            (Some(v.state.lat_deg), Some(v.state.lon_deg))
        } else {
            (None, None)
        };
        self.pending.push(LogEvent {
            t_ms,
            module: self.name.clone(),
            severity,
            kind: kind.to_owned(),
            text: format!("{}: {text}", v.label),
            lat,
            lon,
            entity: Some(v.id.clone()),
        });
    }

    fn ground_m(&self, lat: f64, lon: f64) -> Option<f64> {
        self.terrain
            .as_ref()
            .and_then(|t| t.elevation.elevation_m(lat, lon))
            .filter(|h| h.is_finite())
    }

    /// Replaces the backend with a straight kinematic descent to the ground below.
    fn start_landing(&mut self, i: usize, t_s: f64) -> Result<(), SimError> {
        let (lat, lon, alt) = {
            let s = &self.vehicles[i].state;
            (s.lat_deg, s.lon_deg, s.alt_msl_m)
        };
        let ground = self
            .ground_m(lat, lon)
            .unwrap_or(self.vehicles[i].home.alt_msl_m);
        let v = &mut self.vehicles[i];
        let mut cfg = KinematicConfig::new(
            v.id.clone(),
            Mission {
                origin: GeoPoint {
                    lat_deg: lat,
                    lon_deg: lon,
                    alt_msl_m: ground,
                },
                waypoints: vec![Waypoint::local(0.0, 0.0, 0.0)],
            },
        );
        cfg.start = Some(Position::Local {
            east_m: 0.0,
            north_m: 0.0,
            up_m: alt - ground,
        });
        cfg.accept_radius_m = 0.2;
        let mut k = Kinematic::new(cfg).map_err(|e| verr(&self.name, &v.id, e))?;
        if let (Some(spec), Some(capacity_wh), Some(pct)) =
            (v.power.clone(), v.capacity_wh, v.battery_pct())
        {
            k = k
                .with_energy(
                    BatteryConfig {
                        capacity_wh,
                        voltage_full_v: v.voltage_v.0,
                        voltage_empty_v: v.voltage_v.1,
                        initial_remaining_pct: pct.clamp(0.0, 100.0),
                        temperature_c: v.state.battery.and_then(|b| b.temperature_c),
                    },
                    spec,
                )
                .map_err(|e| verr(&self.name, &v.id, e))?;
        }
        v.backend = Backend::Kinematic(Box::new(k));
        v.t0_s = t_s;
        v.landing = Landing::Descending;
        Ok(())
    }

    fn advance(&mut self, i: usize, t_s: f64, t_ms: u64) -> Result<(), SimError> {
        if self.vehicles[i].landing == Landing::Landed {
            self.vehicles[i].state.t_s = t_s;
            return Ok(());
        }
        // 1. Move.
        let result = {
            let v = &mut self.vehicles[i];
            let local_t = (t_s - v.t0_s).max(0.0);
            v.backend.as_dyn().advance(local_t)
        };
        match result {
            Ok(()) => {
                if self.vehicles[i].stale {
                    self.vehicles[i].stale = false;
                    self.event(
                        t_ms,
                        i,
                        Severity::Info,
                        "vehicle",
                        "MAVLink telemetry is back".to_owned(),
                    );
                }
            }
            Err(VehicleError::Stale { age_s, .. }) => {
                if !self.vehicles[i].stale {
                    self.vehicles[i].stale = true;
                    self.event(
                        t_ms,
                        i,
                        Severity::Warn,
                        "vehicle",
                        format!(
                            "no MAVLink telemetry for {age_s:.0} s; showing the last known state"
                        ),
                    );
                }
            }
            Err(e) => return Err(verr(&self.name, &self.vehicles[i].id, e)),
        }
        {
            let v = &mut self.vehicles[i];
            let mut st = v.backend.state();
            st.t_s += v.t0_s;
            if !st.is_finite() {
                return Err(verr(
                    &self.name,
                    &v.id,
                    "the vehicle model produced a non-finite state",
                ));
            }
            st.height_above_home_m = st.alt_msl_m - v.home.alt_msl_m;
            if st.position_valid {
                let enu = v.home_frame.to_enu(&GeoPoint {
                    lat_deg: st.lat_deg,
                    lon_deg: st.lon_deg,
                    alt_msl_m: st.alt_msl_m,
                });
                if let Some(last) = v.last_enu {
                    let d = dist3(last, enu);
                    if d.is_finite() {
                        v.distance_m += d;
                    }
                }
                v.last_enu = Some(enu);
            }
            v.state = st;
        }

        // 2. Mission progress.
        let progress = self.vehicles[i].backend.progress();
        match (self.vehicles[i].landing, progress) {
            (Landing::No, Some((index, complete))) => {
                let (last, lap_len, laps) = {
                    let v = &self.vehicles[i];
                    (v.last_wp_index, v.lap_len, v.laps)
                };
                for reached in last..index {
                    let (Some(lap), Some(wp)) =
                        (reached.checked_div(lap_len), reached.checked_rem(lap_len))
                    else {
                        break;
                    };
                    let (lap, wp) = (lap + 1, wp + 1);
                    let text = if laps > 1 {
                        format!("reached waypoint {wp} of {lap_len} (lap {lap})")
                    } else {
                        format!("reached waypoint {wp} of {lap_len}")
                    };
                    self.event(t_ms, i, Severity::Info, "waypoint", text);
                }
                self.vehicles[i].last_wp_index = index;
                if complete && lap_len > 0 && !self.vehicles[i].complete_reported {
                    self.vehicles[i].complete_reported = true;
                    self.event(
                        t_ms,
                        i,
                        Severity::Info,
                        "mission",
                        "mission complete; holding at the last waypoint".to_owned(),
                    );
                }
            }
            (Landing::Descending, Some((_, true))) => {
                self.vehicles[i].landing = Landing::Landed;
                let pct = self.vehicles[i].battery_pct().unwrap_or(0.0);
                self.vehicles[i].state.vel_ned_mps = [0.0; 3];
                if let Some(b) = self.vehicles[i].state.battery.as_mut() {
                    // Motors off on the ground.
                    b.current_a = Some(0.0);
                }
                self.event(
                    t_ms,
                    i,
                    Severity::Warn,
                    "battery",
                    format!("on the ground after a battery landing, {pct:.0} % left"),
                );
            }
            _ => {}
        }

        // 3. Battery.
        if let Some(pct) = self.vehicles[i].battery_pct() {
            for k in 0..self.settings.low_battery_pct.len() {
                let limit = self.settings.low_battery_pct[k];
                if pct <= limit && !self.vehicles[i].thresholds_fired[k] {
                    self.vehicles[i].thresholds_fired[k] = true;
                    let left = self.vehicles[i]
                        .time_remaining_s()
                        .map(|s| format!(", about {:.1} min left at this power", s / 60.0))
                        .unwrap_or_default();
                    self.event(
                        t_ms,
                        i,
                        Severity::Warn,
                        "battery",
                        format!("battery at {limit:.0} %{left}"),
                    );
                }
            }
            let builtin = self.vehicles[i].backend.progress().is_some();
            if builtin
                && self.vehicles[i].landing == Landing::No
                && self.settings.land_at_pct > 0.0
                && pct <= self.settings.land_at_pct
            {
                self.start_landing(i, t_s)?;
                self.event(
                    t_ms,
                    i,
                    Severity::Alert,
                    "battery",
                    format!(
                        "battery at {pct:.0} %: mission stopped, descending where it is (simplified straight descent)"
                    ),
                );
            }
            if pct <= 0.0 && !self.vehicles[i].empty_reported {
                self.vehicles[i].empty_reported = true;
                if self.vehicles[i].landing != Landing::Landed {
                    self.event(
                        t_ms,
                        i,
                        Severity::Alert,
                        "battery",
                        "battery empty while still in the air; a real vehicle would have fallen (the model keeps moving it)".to_owned(),
                    );
                }
            }
        }

        // 4. Height above terrain.
        let (lat, lon, alt, valid) = {
            let s = &self.vehicles[i].state;
            (s.lat_deg, s.lon_deg, s.alt_msl_m, s.position_valid)
        };
        let agl = if valid {
            self.ground_m(lat, lon).map(|g| alt - g)
        } else {
            None
        };
        self.vehicles[i].agl_m = agl;
        if let Some(agl) = agl {
            let (away, landing) = {
                let v = &self.vehicles[i];
                let away = v.last_enu.is_some_and(|e| {
                    (e[0] * e[0] + e[1] * e[1]).sqrt() >= self.settings.takeoff_radius_m
                });
                (away, v.landing != Landing::No)
            };
            let level = if agl < -BELOW_TERRAIN_TOLERANCE_M {
                2
            } else if agl < self.settings.clearance_warn_m && away && !landing {
                1
            } else {
                0
            };
            let before = self.vehicles[i].clearance_level;
            if level > before {
                let (severity, text) = if level == 2 {
                    (
                        Severity::Alert,
                        format!(
                            "{:.0} m BELOW the terrain surface (the vehicle models have no ground collision away from home)",
                            -agl
                        ),
                    )
                } else {
                    (
                        Severity::Warn,
                        format!(
                            "only {agl:.0} m above the terrain (limit {:.0} m)",
                            self.settings.clearance_warn_m
                        ),
                    )
                };
                self.event(t_ms, i, severity, "terrain-clearance", text);
            }
            self.vehicles[i].clearance_level = level;
        }
        Ok(())
    }
}

impl Module for VehiclesModule {
    fn name(&self) -> &str {
        &self.name
    }

    fn kind(&self) -> &str {
        "vehicles"
    }

    fn title(&self) -> String {
        format!("Vehicles ({})", self.vehicles.len())
    }

    fn step(&mut self, ctx: &mut StepCtx<'_>) -> Result<(), SimError> {
        let (t_s, t_ms) = (ctx.time.t_s(), ctx.time.t_ms);
        for i in 0..self.vehicles.len() {
            self.advance(i, t_s, t_ms)?;
        }
        match ctx.shared.get_mut::<VehicleStates>() {
            Some(states) => {
                for v in &self.vehicles {
                    states.by_id.insert(v.id.clone(), v.state.clone());
                }
            }
            None => {
                let mut states = VehicleStates::default();
                for v in &self.vehicles {
                    states.by_id.insert(v.id.clone(), v.state.clone());
                }
                ctx.shared.insert(states);
            }
        }

        let Some(f) = ctx.frame.as_deref_mut() else {
            return Ok(());
        };
        for e in self.pending.drain(..) {
            f.event(e);
        }
        f.count("vehicles", self.vehicles.len() as f64);
        let first_limit = self.settings.low_battery_pct.first().copied();
        for v in &self.vehicles {
            let st = &v.state;
            let pct = v.battery_pct();
            let battery_status = match pct {
                Some(p) if p <= 0.0 => Status::Bad,
                Some(p) if first_limit.is_some_and(|l| p <= l) => Status::Warn,
                Some(_) => Status::Good,
                None => Status::Unknown,
            };
            let clearance_status = match (v.agl_m, v.clearance_level) {
                (None, _) => Status::Unknown,
                (_, 2) => Status::Bad,
                (_, 1) => Status::Warn,
                _ => Status::Good,
            };
            let status = if v.landing == Landing::Landed {
                Status::Off
            } else if clearance_status == Status::Bad || battery_status == Status::Bad {
                Status::Bad
            } else if clearance_status == Status::Warn
                || battery_status == Status::Warn
                || v.landing == Landing::Descending
                || v.stale
            {
                Status::Warn
            } else {
                Status::Good
            };
            let fidelity = fidelity_label(v.backend.fidelity());
            let backend_name = v.backend.backend_name();
            let mode = v.mode();
            let speed = st.ground_speed_mps();
            let climb = st.climb_rate_mps();
            let time_left = v.time_remaining_s();
            let power = v.power_w();

            if st.position_valid {
                let mut e = Entity::earth(
                    &self.name,
                    "drone",
                    v.id.clone(),
                    v.label.clone(),
                    st.lat_deg,
                    st.lon_deg,
                    round_to(st.alt_msl_m, 2),
                )
                .status(status)
                .prop("speed_mps", round_to(speed, 2))
                .prop("climb_mps", round_to(climb, 2))
                .prop("height_above_home_m", round_to(st.height_above_home_m, 1))
                .prop("mode", mode.clone())
                .prop("backend", backend_name)
                .prop("fidelity", fidelity);
                if v.max_speed_mps > 0.0 {
                    e = e.prop("speed_limit_mps", round_to(v.max_speed_mps, 2));
                }
                if let Some(a) = st.attitude {
                    e = e.heading(round_to(a.yaw_deg, 1));
                }
                if let Some(a) = v.agl_m {
                    e = e.prop("height_above_ground_m", round_to(a, 1));
                }
                if let Some(p) = pct {
                    e = e.prop("battery_pct", round_to(p, 1));
                }
                if let Some(s) = time_left {
                    e = e.prop("time_remaining_s", round_to(s, 0));
                }
                f.entity(e);
            }

            let mut panel = Panel::new(&self.name, format!("Vehicle {}", v.label))
                .row(
                    "Mode",
                    mode,
                    "",
                    if v.landing == Landing::No && !v.stale {
                        Status::Good
                    } else {
                        Status::Warn
                    },
                )
                .row("Motion model", fidelity, "", Status::Unknown);
            if v.stale {
                panel = panel.row(
                    "Telemetry",
                    "stale: showing the last known state",
                    "",
                    Status::Warn,
                );
            }
            match pct {
                Some(p) => {
                    panel = panel.row("Battery", round_to(p, 1), "%", battery_status);
                    if let Some(s) = time_left {
                        panel = panel.row(
                            "Time remaining at this power",
                            round_to(s / 60.0, 1),
                            "min",
                            battery_status,
                        );
                    }
                    if let Some(p) = power {
                        panel = panel.row("Power draw", round_to(p, 0), "W", Status::Unknown);
                    }
                }
                None => {
                    panel = panel.row("Battery", "not modelled", "", Status::Unknown);
                }
            }
            panel = panel
                .row("Speed", round_to(speed, 1), "m/s", Status::Unknown)
                .row("Climb", round_to(climb, 1), "m/s", Status::Unknown);
            panel = match v.agl_m {
                Some(a) => panel.row("Height above ground", round_to(a, 1), "m", clearance_status),
                None => panel.row(
                    "Height above home (no terrain data)",
                    round_to(st.height_above_home_m, 1),
                    "m",
                    Status::Unknown,
                ),
            };
            panel = panel
                .row(
                    "Altitude",
                    round_to(st.alt_msl_m, 1),
                    "m above sea level",
                    Status::Unknown,
                )
                .row(
                    "Distance flown",
                    round_to(v.distance_m / 1000.0, 2),
                    "km",
                    Status::Unknown,
                );
            let wind_speed = (v.wind.east_mps.powi(2) + v.wind.north_mps.powi(2)).sqrt();
            let wind_text = if wind_speed < 0.05 && v.wind.turbulence_sigma_mps <= 0.0 {
                "calm".to_owned()
            } else {
                let from = (-v.wind.east_mps)
                    .atan2(-v.wind.north_mps)
                    .to_degrees()
                    .rem_euclid(360.0);
                format!(
                    "{:.1} m/s from {:03.0} deg, gusts sigma {:.1} m/s",
                    wind_speed, from, v.wind.turbulence_sigma_mps
                )
            };
            panel = panel.row("Wind", wind_text, "", Status::Unknown);
            if let Some(c) = v.planned_clearance_m {
                panel = panel.row(
                    "Planned lowest height above terrain",
                    round_to(c, 0),
                    "m",
                    if c < 0.0 {
                        Status::Bad
                    } else if c < self.settings.clearance_warn_m {
                        Status::Warn
                    } else {
                        Status::Good
                    },
                );
            }
            if let Some(b) = &v.build_note {
                panel = panel.row("Build", b.clone(), "", Status::Unknown);
            }
            f.panel(panel);

            if let Some(p) = pct {
                f.series(format!("{}/battery_pct", v.id), round_to(p, 2));
            }
            if st.position_valid {
                match v.agl_m {
                    Some(a) => f.series(format!("{}/height_above_ground_m", v.id), round_to(a, 2)),
                    None => f.series(
                        format!("{}/height_above_home_m", v.id),
                        round_to(st.height_above_home_m, 2),
                    ),
                }
                f.series(format!("{}/speed_mps", v.id), round_to(speed, 3));
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn interp_holds_ends_and_interpolates() {
        let pts = [(0.0, 400.0), (10.0, 300.0), (20.0, 500.0)];
        assert_eq!(interp(&pts, -1.0), 400.0);
        assert_eq!(interp(&pts, 5.0), 350.0);
        assert_eq!(interp(&pts, 15.0), 400.0);
        assert_eq!(interp(&pts, 99.0), 500.0);
        assert_eq!(interp(&[], 3.0), 0.0);
        assert_eq!(interp(&pts, f64::NAN), 400.0);
    }
}
