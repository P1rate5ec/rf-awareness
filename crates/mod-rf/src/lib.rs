//! Module kind `rf-awareness`: the RF awareness product running end to end inside the
//! simulation platform (docs/sim-platform.md).
//!
//! Per step:
//!
//! 1. [`rfn_sim::Simulator`] produces the events a node fleet and a ground control
//!    station would publish (Remote ID observations, RF detections, floor rises,
//!    health, own-link telemetry, GNSS status).
//! 2. Every event is sealed in a signed envelope with the publishing node's key and
//!    verified on the "server" side ([`bus`]). The bus is in-process and deterministic.
//! 3. Verified events feed `fusion` (tracks), `alerts` (rules) and `link-health`
//!    (scores, episodes, likely cause).
//! 4. The link-health report (`report`) and the evaluation of the likely cause against
//!    the simulator's truth are available as artifacts at any time.
//!
//! Simulated only: nothing is radiated, interference sources are numbers in a model
//! (R4, R11). Operator ID and operator position (personal information, R5) never reach
//! a frame, an artifact or a log line: tracks are shown without them.

pub mod bus;
pub mod terrain_path;

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use alerts::{Alert, AlertConfig, AlertEngine, AlertKind, Condition, RuleConfig};
use fusion::{
    Associator, Change, Fusion, FusionConfig, Lifecycle, NodeRegistry, Role, Track, TrackKind,
    TrackUpdate, VerifiedEvent, redact_for_role,
};
use link_health::{Evaluation, TruthPoint, band_label, cause_label, subject_label};
use rfn_sim::scenario::resolve_position;
use rfn_sim::{BandName, EventSink, GridSpec, Simulator, VecSink};
use rfn_types::{
    Band, EmitterClass, Event, GeoPoint, GnssFix, HealthSubject, LinkCause, LinkHealth, LinkKind,
    LinkState, NodeId, TimeQuality, Timestamp,
};
use serde::Deserialize;
use serde_json::json;
use sim_services::{TerrainService, VehicleStates};
use simkit::{
    Artifact, BuildCtx, Entity, FieldGrid, FieldRef, FrameBuilder, LatLon, LinkView, LogEvent,
    Module, Panel, Registry, Severity, SimError, Status, StepCtx,
};
use terrain::Elevation;

use bus::{Bus, Delivery, Reject};
use terrain_path::{TerrainMode, TerrainPath};

/// The registered kind name.
pub const KIND: &str = "rf-awareness";

/// Registers every module kind of this crate.
pub fn register(reg: &mut Registry) {
    reg.register(
        KIND,
        "RF awareness pipeline: simulated drones, receive-only nodes and software-only interference through signed envelopes, fusion, alerts and link health",
        build,
    );
}

// ------------------------------------------------------------------ settings

/// Which path-loss model the simulator uses.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum PropagationSetting {
    /// rfn-sim's own site model (log-distance with the site exponent).
    #[default]
    LogDistance,
    /// Free space plus P.526 diffraction over the terrain profile.
    Terrain,
    /// Longley-Rice ITM where valid, P.526 diffraction elsewhere.
    Itm,
}

/// Which epoch event timestamps use.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum ClockSetting {
    /// The platform's `sim.start_utc` (report times match the dashboard clock).
    #[default]
    Platform,
    /// The rfn-sim scenario's own `start_unix_s` (byte-identical event stream to the
    /// `rfn-sim` command-line tool).
    Scenario,
}

/// Settings of one `rf-awareness` module instance. See the crate README.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Settings {
    /// rfn-sim scenario file, relative to the platform scenario file.
    pub scenario: String,
    #[serde(default)]
    pub propagation: PropagationSetting,
    #[serde(default)]
    pub clock: ClockSetting,
    /// Seal and verify one event in N; the rest are delivered unsigned and counted
    /// separately. 1 signs every event. For unoptimised builds, where Ed25519 is slow.
    #[serde(default = "d_one")]
    pub sign_every: u64,
    /// Corrupt one envelope in N after signing (0 = off).
    #[serde(default)]
    pub tamper_every: u64,
    /// Deliver one envelope in N twice (0 = off).
    #[serde(default)]
    pub replay_every: u64,
    /// Alert rules file (TOML, `alerts::AlertConfig`); the built-in rule set when absent.
    #[serde(default)]
    pub alerts: Option<String>,
    /// Half side of the square zone of the built-in `drone_in_zone` rule (0 = no zone).
    #[serde(default = "d_zone")]
    pub zone_half_size_m: f64,
    /// Overrides of `link_health::Config` (every field optional).
    #[serde(default)]
    pub link_health: Option<link_health::Config>,
    /// Rows and columns of the heatmap grids.
    #[serde(default = "d_cells")]
    pub field_cells: usize,
    /// Margin around the site for the heatmap grids (m).
    #[serde(default = "d_margin")]
    pub field_margin_m: f64,
    /// Minimum simulated time between heatmap recomputations (s).
    #[serde(default = "d_period")]
    pub field_period_s: f64,
    /// Publish the detection-coverage field.
    #[serde(default = "d_true")]
    pub coverage: bool,
    /// Keep every event and offer `events.jsonl` (personal information removed).
    #[serde(default)]
    pub events_artifact: bool,
    /// RF drones that take their position from a vehicle of the `vehicles` module:
    /// rfn-sim drone id -> vehicle id. Such a drone ignores its own waypoints.
    #[serde(default)]
    pub follow_vehicle: BTreeMap<String, String>,
}

fn d_one() -> u64 {
    1
}
fn d_zone() -> f64 {
    400.0
}
fn d_cells() -> usize {
    60
}
fn d_margin() -> f64 {
    300.0
}
fn d_period() -> f64 {
    5.0
}
fn d_true() -> bool {
    true
}

// ------------------------------------------------------------------ small helpers

/// Snake-case name of a cause class, as used in link props.
pub fn cause_key(c: LinkCause) -> &'static str {
    match c {
        LinkCause::None => "none",
        LinkCause::Unknown => "unknown",
        LinkCause::RangeOrAntenna => "range_or_antenna",
        LinkCause::CoChannelTraffic => "co_channel_traffic",
        LinkCause::WidebandNoise => "wideband_noise",
        LinkCause::NarrowbandInterferer => "narrowband_interferer",
        LinkCause::SweptInterferer => "swept_interferer",
        LinkCause::PulsedInterferer => "pulsed_interferer",
        LinkCause::GnssDegradation => "gnss_degradation",
    }
}

fn state_key(s: LinkState) -> &'static str {
    match s {
        LinkState::Good => "good",
        LinkState::Degraded => "degraded",
        LinkState::Critical => "critical",
        LinkState::Lost => "lost",
    }
}

fn state_status(s: LinkState) -> Status {
    match s {
        LinkState::Good => Status::Good,
        LinkState::Degraded => Status::Warn,
        LinkState::Critical | LinkState::Lost => Status::Bad,
    }
}

fn state_severity(s: LinkState) -> Severity {
    match s {
        LinkState::Good => Severity::Info,
        LinkState::Degraded => Severity::Warn,
        LinkState::Critical | LinkState::Lost => Severity::Alert,
    }
}

fn kind_key(k: LinkKind) -> &'static str {
    match k {
        LinkKind::Control => "control",
        LinkKind::Telemetry => "telemetry",
        LinkKind::Video => "video",
    }
}

fn band_key(b: BandName) -> &'static str {
    match b {
        BandName::Ism900 => "ism900",
        BandName::Ism2400 => "ism2400",
        BandName::Ism5800 => "ism5800",
        BandName::GnssL1 => "gnss_l1",
        BandName::Uhf => "uhf",
    }
}

fn band_name_label(b: BandName) -> &'static str {
    match b {
        BandName::Uhf => "UHF",
        other => band_label(other.to_wire()),
    }
}

fn class_label(c: EmitterClass) -> &'static str {
    match c {
        EmitterClass::Unknown => "unknown emitter",
        EmitterClass::DroneControl => "drone control link",
        EmitterClass::DroneVideo => "drone video link",
        EmitterClass::Wifi => "Wi-Fi",
        EmitterClass::Bluetooth => "Bluetooth",
        EmitterClass::PttRadio => "PTT radio",
        EmitterClass::JammerLike => "interference-like emitter",
        EmitterClass::Noise => "broadband noise",
    }
}

fn class_key(c: EmitterClass) -> &'static str {
    match c {
        EmitterClass::Unknown => "unknown",
        EmitterClass::DroneControl => "drone_control",
        EmitterClass::DroneVideo => "drone_video",
        EmitterClass::Wifi => "wifi",
        EmitterClass::Bluetooth => "bluetooth",
        EmitterClass::PttRadio => "ptt_radio",
        EmitterClass::JammerLike => "jammer_like",
        EmitterClass::Noise => "noise",
    }
}

fn interferer_kind_key(k: rfn_sim::InterfererKind) -> String {
    serde_json::to_value(k)
        .ok()
        .and_then(|v| v.as_str().map(str::to_owned))
        .unwrap_or_else(|| "interferer".to_owned())
}

/// Rounds to one decimal for display; non-finite values become 0.
fn r1(x: f64) -> f64 {
    if x.is_finite() {
        (x * 10.0).round() / 10.0
    } else {
        0.0
    }
}

fn r2(x: f64) -> f64 {
    if x.is_finite() {
        (x * 100.0).round() / 100.0
    } else {
        0.0
    }
}

fn lat_of(p: &GeoPoint) -> f64 {
    f64::from(p.lat_e7) * 1e-7
}

fn lon_of(p: &GeoPoint) -> f64 {
    f64::from(p.lon_e7) * 1e-7
}

fn cause_phrase(cause: LinkCause, confidence: f64) -> String {
    match cause {
        LinkCause::None | LinkCause::Unknown => "likely cause not determined yet".to_owned(),
        c => format!(
            "likely cause: {} (confidence {:.2})",
            cause_label(c),
            confidence
        ),
    }
}

// ------------------------------------------------------------------ state

struct NodeView {
    id: NodeId,
    label: String,
    enu: [f64; 3],
    lat: f64,
    lon: f64,
    bands: Vec<&'static str>,
    remote_id: bool,
    last_health_ms: Option<u64>,
    uptime_s: u32,
    events: u64,
    rejected: u64,
}

struct GcsView {
    id: String,
    enu: [f64; 3],
    lat: f64,
    lon: f64,
}

struct DroneMeta {
    id: String,
    friendly: bool,
    /// Last display-tick position (east, north, t_ms), for speed and heading.
    prev: Option<(f64, f64, u64)>,
}

#[derive(Clone, Copy)]
struct LinkSample {
    rssi_dbm: f64,
    snr_db: f64,
    lq_pct: f64,
    failsafe: bool,
}

#[derive(Clone, Copy)]
struct GnssView {
    cn0_dbhz: f64,
    sats_used: u8,
    fix: GnssFix,
    hdop: f64,
    jamming_indicator: u8,
}

type SubjectKey = (String, HealthSubject);

struct FieldState {
    grid: FieldGrid,
    updated_t_ms: u64,
}

/// One running `rf-awareness` module.
pub struct RfAwareness {
    name: String,
    title: String,
    scenario_name: String,
    sim: Simulator,
    start_ns: u64,
    origin: rfn_sim::scenario::Origin,
    elev: Option<Arc<dyn Elevation>>,
    health_interval_ms: u64,

    nodes: Vec<NodeView>,
    node_index: BTreeMap<NodeId, usize>,
    gcs: Vec<GcsView>,
    drones: Vec<DroneMeta>,
    fleet_uas_ids: BTreeSet<String>,

    sink: VecSink,
    bus: Bus,
    fusion: Fusion,
    alerts: AlertEngine,
    lh: link_health::Engine,

    next_tick_ms: u64,
    events_in: u64,
    alerts_total: u64,
    alerts_own_fleet: u64,
    last_alert: Option<String>,
    link_last: BTreeMap<(String, LinkKind), LinkSample>,
    gnss_last: BTreeMap<String, GnssView>,
    lh_state: BTreeMap<SubjectKey, LinkState>,
    live_cause: BTreeMap<SubjectKey, (LinkCause, u64)>,
    in_episode: BTreeMap<SubjectKey, bool>,
    announced: BTreeSet<(String, HealthSubject, u64)>,
    truth: Vec<TruthPoint>,
    truth_last: BTreeMap<SubjectKey, LinkCause>,
    confirmed_tracks: BTreeSet<u64>,
    noncoop_tracks: BTreeSet<u64>,
    floor_seen: BTreeMap<(NodeId, &'static str), u64>,
    det_seen: BTreeMap<(&'static str, &'static str), u64>,
    reject_pending: u64,
    reject_reason: Reject,
    reject_node: Option<NodeId>,
    reject_event_ms: Option<u64>,
    pending: Vec<LogEvent>,
    stored: Option<Vec<rfn_sim::SimEvent>>,

    eval: Option<(u64, Evaluation)>,
    grid: GridSpec,
    field_period_ms: u64,
    field_checked_ms: Option<u64>,
    /// Active sources per field id at the last recomputation.
    field_signature: BTreeMap<String, String>,
    fields: BTreeMap<String, FieldState>,
    coverage: Option<FieldGrid>,

    propagation_label: String,
    terrain_label: String,
    fault_label: Option<String>,
    /// (rfn-sim drone id, vehicle id) pairs from `follow_vehicle`.
    follow: Vec<(String, String)>,
}

fn build(
    name: &str,
    settings: &toml::Table,
    ctx: &mut BuildCtx<'_>,
) -> Result<Box<dyn Module>, SimError> {
    Ok(Box::new(RfAwareness::new(name, settings, ctx)?))
}

fn default_alert_rules(origin: (f64, f64), zone_half_size_m: f64) -> AlertConfig {
    use alerts::Severity as S;
    let rule = |id: &str, severity: S, cooldown_s: u64, condition: Condition| RuleConfig {
        id: id.to_owned(),
        severity,
        cooldown_s,
        sinks: vec!["log".to_owned()],
        respect_quiet_hours: true,
        condition,
    };
    let mut rules = vec![
        rule(
            "drone-without-remote-id",
            S::High,
            120,
            Condition::DroneWithoutRemoteId {
                bands: Vec::new(),
                min_duration_s: 5.0,
            },
        ),
        rule(
            "floor-rise",
            S::Medium,
            60,
            Condition::FloorRise {
                bands: vec![Band::Ism900, Band::Ism2400, Band::Ism5800],
                min_delta_db: 6.0,
                min_duration_ms: 2000,
            },
        ),
        rule(
            "gnss-floor-rise",
            S::High,
            60,
            Condition::FloorRise {
                bands: vec![Band::GnssL1],
                min_delta_db: 6.0,
                min_duration_ms: 2000,
            },
        ),
        rule(
            "node-offline",
            S::Medium,
            300,
            Condition::NodeOffline { timeout_s: 120.0 },
        ),
    ];
    if zone_half_size_m > 0.0 {
        let o = rfn_sim::geo::LatLon {
            lat: origin.0,
            lon: origin.1,
        };
        let h = zone_half_size_m;
        let polygon = [(-h, -h), (h, -h), (h, h), (-h, h)]
            .iter()
            .map(|(e, n)| {
                let p = rfn_sim::geo::from_enu(o, *e, *n);
                [p.lat, p.lon]
            })
            .collect();
        rules.push(rule(
            "site-zone",
            S::High,
            120,
            Condition::DroneInZone {
                zone: "demo site".to_owned(),
                polygon,
                include_rf_emitters: false,
            },
        ));
    }
    AlertConfig {
        quiet_hours: None,
        rules,
    }
}

impl RfAwareness {
    /// Builds the module from its settings table.
    pub fn new(
        name: &str,
        settings: &toml::Table,
        ctx: &mut BuildCtx<'_>,
    ) -> Result<Self, SimError> {
        let bad = |m: String| SimError::module(name, m);
        let s: Settings = toml::Value::Table(settings.clone())
            .try_into()
            .map_err(|e| bad(format!("settings: {e}")))?;
        if !(4..=200).contains(&s.field_cells) {
            return Err(bad("field_cells must be between 4 and 200".to_owned()));
        }
        for (key, v) in [
            ("field_margin_m", s.field_margin_m),
            ("field_period_s", s.field_period_s),
            ("zone_half_size_m", s.zone_half_size_m),
        ] {
            if !(v.is_finite() && v >= 0.0) {
                return Err(bad(format!("{key} must be zero or positive")));
            }
        }

        let path = ctx.resolve(&s.scenario);
        let mut sc = rfn_sim::Scenario::load(&path)
            .map_err(|e| bad(format!("scenario {}: {e}", path.display())))?;
        if s.clock == ClockSetting::Platform {
            sc.scenario.start_unix_s = u64::try_from(ctx.start_unix_s).unwrap_or(0);
        }
        let mut sim =
            Simulator::new(&sc).map_err(|e| bad(format!("scenario {}: {e}", path.display())))?;
        let origin = sim.origin();
        let start_ns = sc.scenario.start_unix_s.saturating_mul(1_000_000_000);
        let seed = ctx.seed_for(name);

        // Terrain and propagation.
        let service = ctx.shared.get::<TerrainService>().cloned();
        let terrain_label = match &service {
            Some(t) => t.source.clone(),
            None => format!("none (flat site at {:.0} m)", origin.alt_m),
        };
        let elev = service.as_ref().map(|t| Arc::clone(&t.elevation));
        let propagation_label = match s.propagation {
            PropagationSetting::LogDistance => format!(
                "log-distance, exponent {} (rfn-sim site model; terrain not used)",
                sc.site.propagation.exponent
            ),
            PropagationSetting::Terrain | PropagationSetting::Itm => {
                let mode = if s.propagation == PropagationSetting::Itm {
                    TerrainMode::Itm
                } else {
                    TerrainMode::Diffraction
                };
                let source: Arc<dyn Elevation> = match &elev {
                    Some(e) => Arc::clone(e),
                    None => Arc::new(terrain::Flat::new(origin.alt_m)),
                };
                sim.set_path_model(Box::new(TerrainPath::new(
                    source, origin.lat, origin.lon, mode,
                )));
                if elev.is_some() {
                    TerrainPath::describe(mode).to_owned()
                } else {
                    format!(
                        "{}; no terrain module in this run, so the ground is flat",
                        TerrainPath::describe(mode)
                    )
                }
            }
        };

        // Site layout.
        let o = rfn_sim::geo::LatLon {
            lat: origin.lat,
            lon: origin.lon,
        };
        let place = |p: &rfn_sim::scenario::Position| -> Result<([f64; 3], f64, f64), SimError> {
            let (e, n, u) = resolve_position(origin, p).map_err(&bad)?;
            let ll = rfn_sim::geo::from_enu(o, e, n);
            Ok(([e, n, u], ll.lat, ll.lon))
        };
        let node_ids = sim.node_ids();
        let mut nodes = Vec::new();
        let mut node_index = BTreeMap::new();
        for (i, (cfg, id)) in sc.nodes.iter().zip(&node_ids).enumerate() {
            let (enu, lat, lon) = place(&cfg.position)?;
            let hex = id.to_string();
            let label = cfg
                .name
                .clone()
                .unwrap_or_else(|| format!("node-{}", &hex[hex.len().saturating_sub(4)..]));
            let mut bands = cfg.sensors.sdr_bands.clone();
            bands.sort();
            bands.dedup();
            node_index.insert(*id, i);
            nodes.push(NodeView {
                id: *id,
                label,
                enu,
                lat,
                lon,
                bands: bands.iter().map(|b| band_key(*b)).collect(),
                remote_id: cfg.sensors.remote_id,
                last_health_ms: None,
                uptime_s: 0,
                events: 0,
                rejected: 0,
            });
        }
        let mut gcs = Vec::new();
        for g in &sc.gcs {
            let (enu, lat, lon) = place(&g.position)?;
            gcs.push(GcsView {
                id: g.id.clone(),
                enu,
                lat,
                lon,
            });
        }
        let mut follow_pts: Vec<(String, f64, f64)> = Vec::new();
        let drones: Vec<DroneMeta> = sc
            .drones
            .iter()
            .map(|d| DroneMeta {
                id: d.id.clone(),
                friendly: d.friendly,
                prev: None,
            })
            .collect();
        let mut follow = Vec::new();
        if !s.follow_vehicle.is_empty() {
            let states = ctx.shared.get::<VehicleStates>().ok_or_else(|| {
                bad("follow_vehicle needs a `vehicles` module listed before this one".to_owned())
            })?;
            for (drone, vehicle) in &s.follow_vehicle {
                if !sc.drones.iter().any(|d| &d.id == drone) {
                    return Err(bad(format!(
                        "follow_vehicle: no drone `{drone}` in scenario {}",
                        path.display()
                    )));
                }
                if !states.by_id.contains_key(vehicle) {
                    let known: Vec<&str> = states.by_id.keys().map(String::as_str).collect();
                    return Err(bad(format!(
                        "follow_vehicle: no vehicle `{vehicle}` (known: {})",
                        known.join(", ")
                    )));
                }
                follow.push((drone.clone(), vehicle.clone()));
            }
            apply_follow(&mut sim, &follow, states);
            for (drone, vehicle) in &follow {
                if let Some(v) = states.by_id.get(vehicle).filter(|v| v.position_valid) {
                    let (e, n) = rfn_sim::geo::to_enu(
                        rfn_sim::geo::LatLon {
                            lat: origin.lat,
                            lon: origin.lon,
                        },
                        rfn_sim::geo::LatLon {
                            lat: v.lat_deg,
                            lon: v.lon_deg,
                        },
                    );
                    follow_pts.push((drone.clone(), e, n));
                }
            }
        }
        let fleet_uas_ids = sc
            .drones
            .iter()
            .filter(|d| d.friendly)
            .map(|d| d.uas_id.clone())
            .collect();

        // Grid over everything that has a position.
        let mut pts: Vec<(f64, f64)> = nodes.iter().map(|n| (n.enu[0], n.enu[1])).collect();
        pts.extend(gcs.iter().map(|g| (g.enu[0], g.enu[1])));
        pts.extend(follow_pts.iter().map(|(_, e, n)| (*e, *n)));
        for d in &sc.drones {
            if follow.iter().any(|(id, _)| id == &d.id) {
                continue; // its own waypoints are not flown
            }
            for w in &d.waypoints {
                let (enu, _, _) = place(&w.position())?;
                pts.push((enu[0], enu[1]));
            }
        }
        for i in sim.interferer_truth() {
            pts.push((i.east_m, i.north_m));
        }
        if pts.is_empty() {
            pts.push((0.0, 0.0));
        }
        let fold = |f: fn(f64, f64) -> f64, init: f64, pick: fn(&(f64, f64)) -> f64| {
            pts.iter().map(pick).fold(init, f)
        };
        let margin = s.field_margin_m.max(50.0);
        let grid = GridSpec {
            east_min_m: fold(f64::min, f64::INFINITY, |p| p.0) - margin,
            east_max_m: fold(f64::max, f64::NEG_INFINITY, |p| p.0) + margin,
            north_min_m: fold(f64::min, f64::INFINITY, |p| p.1) - margin,
            north_max_m: fold(f64::max, f64::NEG_INFINITY, |p| p.1) + margin,
            rows: s.field_cells,
            cols: s.field_cells,
            alt_m: 60.0,
        };

        // The pipeline.
        let mut bus_nodes = node_ids.clone();
        bus_nodes.extend(sim.gcs_node_ids());
        let bus = Bus::sampled(
            seed,
            &bus_nodes,
            s.sign_every,
            s.tamper_every,
            s.replay_every,
        );

        let mut registry = NodeRegistry::new();
        for n in &nodes {
            registry.insert(
                n.id,
                fusion::NodeInfo {
                    name: n.label.clone(),
                    position: fusion::geo::geo_point(n.lat, n.lon, Some(origin.alt_m + n.enu[2])),
                },
            );
        }
        let fusion = Fusion::new(
            FusionConfig::new(fusion::geo::geo_point(
                origin.lat,
                origin.lon,
                Some(origin.alt_m),
            )),
            registry,
        );

        let alert_cfg = match &s.alerts {
            Some(file) => {
                let p = ctx.resolve(file);
                let text = std::fs::read_to_string(&p)
                    .map_err(|e| bad(format!("alerts file {}: {e}", p.display())))?;
                AlertConfig::from_toml(&text)
                    .map_err(|e| bad(format!("alerts file {}: {e}", p.display())))?
            }
            None => {
                let cfg = default_alert_rules((origin.lat, origin.lon), s.zone_half_size_m);
                cfg.validate()
                    .map_err(|e| bad(format!("built-in alert rules: {e}")))?;
                cfg
            }
        };
        let mut alerts = AlertEngine::new(alert_cfg);
        let t0 = Timestamp {
            unix_ns: start_ns,
            quality: TimeQuality::Ntp,
        };
        for n in &nodes {
            alerts.watch_node(n.id, n.label.clone(), t0);
        }

        let mut lh_cfg = s.link_health.clone().unwrap_or_default();
        if lh_cfg.ground_station.is_none() {
            lh_cfg.ground_station = gcs.first().map(|g| link_health::LatLon::new(g.lat, g.lon));
        }
        let lh_nodes = sc
            .nodes
            .iter()
            .zip(&nodes)
            .map(|(cfg, n)| link_health::NodeInfo {
                id: n.id,
                position: link_health::LatLon::new(n.lat, n.lon),
                bands: cfg.sensors.sdr_bands.iter().map(|b| b.to_wire()).collect(),
            })
            .collect();
        let lh = link_health::Engine::new(lh_cfg, lh_nodes);

        let fault_label = match (s.tamper_every, s.replay_every) {
            (0, 0) => None,
            (t, 0) => Some(format!("1 envelope in {t} corrupted after signing")),
            (0, r) => Some(format!("1 envelope in {r} delivered twice")),
            (t, r) => Some(format!(
                "1 envelope in {t} corrupted after signing, 1 in {r} delivered twice"
            )),
        };

        let mut me = Self {
            name: name.to_owned(),
            title: format!("RF awareness: {}", sc.scenario.name),
            scenario_name: sc.scenario.name.clone(),
            sim,
            start_ns,
            origin,
            elev,
            health_interval_ms: (sc.scenario.health_interval_s * 1000.0).round().max(1.0) as u64,
            nodes,
            node_index,
            gcs,
            drones,
            fleet_uas_ids,
            sink: VecSink::default(),
            bus,
            fusion,
            alerts,
            lh,
            next_tick_ms: 1000,
            events_in: 0,
            alerts_total: 0,
            alerts_own_fleet: 0,
            last_alert: None,
            link_last: BTreeMap::new(),
            gnss_last: BTreeMap::new(),
            lh_state: BTreeMap::new(),
            live_cause: BTreeMap::new(),
            in_episode: BTreeMap::new(),
            announced: BTreeSet::new(),
            truth: Vec::new(),
            truth_last: BTreeMap::new(),
            confirmed_tracks: BTreeSet::new(),
            noncoop_tracks: BTreeSet::new(),
            floor_seen: BTreeMap::new(),
            det_seen: BTreeMap::new(),
            reject_pending: 0,
            reject_reason: Reject::Signature,
            reject_node: None,
            reject_event_ms: None,
            pending: Vec::new(),
            stored: s.events_artifact.then(Vec::new),
            eval: None,
            grid,
            field_period_ms: (s.field_period_s * 1000.0).round() as u64,
            field_checked_ms: None,
            field_signature: BTreeMap::new(),
            fields: BTreeMap::new(),
            coverage: None,
            propagation_label,
            terrain_label,
            fault_label,
            follow,
        };
        me.collect_truth(0);
        if s.coverage && !me.nodes.is_empty() {
            me.coverage = Some(me.coverage_grid());
        }
        Ok(me)
    }

    // -------------------------------------------------------------- naming

    fn eid(&self, local: &str) -> String {
        format!("{}/{}", self.name, local)
    }

    fn node_label(&self, id: &NodeId) -> String {
        self.node_index
            .get(id)
            .and_then(|i| self.nodes.get(*i))
            .map_or_else(|| "ground station".to_owned(), |n| n.label.clone())
    }

    fn subject_text(vehicle: &str, subject: HealthSubject, band: Band) -> String {
        match subject {
            HealthSubject::Gnss => format!("{vehicle} GNSS reception"),
            s => format!("{vehicle} {} ({})", subject_label(s), band_label(band)),
        }
    }

    /// Terrain height above mean sea level under a point (the site altitude when the
    /// run has no terrain module).
    fn ground_m(&self, lat: f64, lon: f64) -> f64 {
        self.elev
            .as_ref()
            .and_then(|e| e.elevation_m(lat, lon))
            .filter(|h| h.is_finite())
            .unwrap_or(self.origin.alt_m)
    }

    fn log(&mut self, t_ms: u64, severity: Severity, kind: &str, text: String) -> &mut LogEvent {
        self.pending.push(LogEvent {
            t_ms,
            module: self.name.clone(),
            severity,
            kind: kind.to_owned(),
            text,
            lat: None,
            lon: None,
            entity: None,
        });
        let i = self.pending.len() - 1;
        &mut self.pending[i]
    }

    // -------------------------------------------------------------- pipeline

    fn describe_track(&self, t: &Track) -> String {
        match &t.kind {
            TrackKind::RemoteId { uas_id, .. } => {
                let own = if self.fleet_uas_ids.contains(uas_id) {
                    " (own fleet)"
                } else {
                    ""
                };
                format!("Remote ID drone {uas_id}{own}")
            }
            TrackKind::RfEmitter {
                band,
                class,
                hopping,
            } => format!(
                "{} {}{}",
                band_label(*band),
                class_label(*class),
                if *hopping { ", hopping" } else { "" }
            ),
        }
    }

    fn track_nodes(&self, t: &Track) -> Vec<String> {
        t.sources.iter().map(|s| self.node_label(&s.node)).collect()
    }

    fn on_track_update(&mut self, u: &TrackUpdate, now_ms: u64) {
        for a in self.alerts.on_track_update(u) {
            self.on_alert(a, now_ms);
        }
        let t = &u.track;
        let id = t.id.0;
        let entity = self.eid(&format!("trk-{id}"));
        let pos = t.position.map(|p| (lat_of(&p), lon_of(&p)));
        if matches!(u.change, Change::Dropped) || t.lifecycle == Lifecycle::Dropped {
            if self.confirmed_tracks.remove(&id) {
                let text = format!("Track {id} dropped: {}", self.describe_track(t));
                self.log(now_ms, Severity::Info, "track", text).entity = Some(entity);
            }
            self.noncoop_tracks.remove(&id);
            return;
        }
        if t.lifecycle == Lifecycle::Confirmed && self.confirmed_tracks.insert(id) {
            let text = format!(
                "New track {id}: {}, seen by {}",
                self.describe_track(t),
                self.track_nodes(t).join(", ")
            );
            let e = self.log(now_ms, Severity::Info, "track", text);
            e.entity = Some(entity.clone());
            if let Some((lat, lon)) = pos {
                (e.lat, e.lon) = (Some(lat), Some(lon));
            }
        }
        if t.is_non_cooperative() && self.noncoop_tracks.insert(id) {
            let text = format!(
                "Possible drone without Remote ID: {} detected by {} (track {id}, coarse position)",
                self.describe_track(t),
                self.track_nodes(t).join(", ")
            );
            let e = self.log(now_ms, Severity::Warn, "detection", text);
            e.entity = Some(entity);
            if let Some((lat, lon)) = pos {
                (e.lat, e.lon) = (Some(lat), Some(lon));
            }
        } else if !t.is_non_cooperative() {
            self.noncoop_tracks.remove(&id);
        }
    }

    fn on_alert(&mut self, a: Alert, now_ms: u64) {
        // The operator's own fleet inside its own site is not an intrusion.
        if a.kind == AlertKind::DroneInZone
            && let Some(TrackKind::RemoteId { uas_id, .. }) = a
                .track_id
                .and_then(|id| self.fusion.track(id))
                .map(|t| &t.kind)
            && self.fleet_uas_ids.contains(uas_id)
        {
            self.alerts_own_fleet += 1;
            return;
        }
        self.alerts_total += 1;
        self.last_alert = Some(a.title.clone());
        let severity = match a.severity {
            alerts::Severity::High | alerts::Severity::Critical => Severity::Alert,
            alerts::Severity::Medium => Severity::Warn,
            alerts::Severity::Info | alerts::Severity::Low => Severity::Info,
        };
        let entity = a.track_id.map(|t| self.eid(&format!("trk-{}", t.0))).or(a
            .node
            .and_then(|n| self.node_index.get(&n))
            .and_then(|i| self.nodes.get(*i))
            .map(|n| self.eid(&format!("node-{}", n.label))));
        // `a.location` is the drone or emitter position, never the operator's (R5), and
        // `a.text` never holds personal information.
        let pos = a.location.map(|p| (lat_of(&p), lon_of(&p)));
        let text = format!("[{}] {}", a.severity.label(), a.text);
        let e = self.log(now_ms, severity, "alert", text);
        e.entity = entity;
        if let Some((lat, lon)) = pos {
            (e.lat, e.lon) = (Some(lat), Some(lon));
        }
    }

    fn on_health(&mut self, h: &LinkHealth, now_ms: u64) {
        let key: SubjectKey = (h.vehicle.as_str().to_owned(), h.subject);
        let what = Self::subject_text(&key.0, h.subject, h.band);
        let confidence = f64::from(h.confidence_milli) / 1000.0;
        let prev = self.lh_state.insert(key.clone(), h.state);
        let entity = Some(match h.subject {
            HealthSubject::Link(k) => self.eid(&format!("{}/{}", key.0, kind_key(k))),
            HealthSubject::Gnss => self.eid(&format!("{}/gnss", key.0)),
        });
        let known = !matches!(h.cause, LinkCause::None | LinkCause::Unknown);
        let mut said_cause = false;
        match (prev, h.state) {
            (Some(p), s) if p == s => {}
            (None, LinkState::Good) => {}
            (None | Some(LinkState::Good), s) => {
                let text = format!(
                    "{what}: degradation episode started, now {} (score {}); {}",
                    state_key(s),
                    h.score,
                    cause_phrase(h.cause, confidence)
                );
                self.log(now_ms, state_severity(s), "episode", text).entity = entity.clone();
                said_cause = true;
            }
            (Some(_), LinkState::Good) => {
                let text = format!("{what}: back to good (score {})", h.score);
                self.log(now_ms, Severity::Info, "link_state", text).entity = entity.clone();
            }
            (Some(p), s) => {
                let text = format!(
                    "{what}: {} -> {} (score {}); {}",
                    state_key(p),
                    state_key(s),
                    h.score,
                    cause_phrase(h.cause, confidence)
                );
                self.log(now_ms, state_severity(s), "link_state", text)
                    .entity = entity.clone();
                said_cause = true;
            }
        }
        if h.state == LinkState::Good {
            self.live_cause.remove(&key);
        } else if known {
            let last = self.live_cause.get(&key).copied();
            let changed = last.is_none_or(|(c, _)| c != h.cause);
            let quiet = last.is_none_or(|(_, t)| now_ms.saturating_sub(t) >= 10_000);
            if said_cause {
                self.live_cause.insert(key, (h.cause, now_ms));
            } else if changed && quiet {
                self.live_cause.insert(key, (h.cause, now_ms));
                let text = format!("{what}: {}", cause_phrase(h.cause, confidence));
                self.log(now_ms, Severity::Info, "cause", text).entity = entity;
            }
        }
    }

    fn on_verified(&mut self, v: &VerifiedEvent, now_ms: u64) {
        if let Some(i) = self.node_index.get(&v.node).copied() {
            self.nodes[i].events += 1;
        }
        match &v.event {
            Event::Health(h) => {
                if let Some(i) = self.node_index.get(&v.node).copied() {
                    self.nodes[i].last_health_ms = Some(now_ms);
                    self.nodes[i].uptime_s = h.uptime_s;
                }
            }
            Event::FloorRise(fr) => {
                let band = band_label(fr.band);
                let last = self.floor_seen.insert((v.node, band), now_ms);
                if last.is_none_or(|t| now_ms.saturating_sub(t) > 12_000) {
                    let rise =
                        f64::from(i32::from(fr.current_cdb) - i32::from(fr.baseline_cdb)) / 10.0;
                    let node = self.node_label(&v.node);
                    let text = format!(
                        "Noise floor up {rise:.1} dB in {band} at node {node} (possible interference)"
                    );
                    let entity = self.eid(&format!("node-{node}"));
                    self.log(now_ms, Severity::Warn, "floor_rise", text).entity = Some(entity);
                }
            }
            Event::RfDetection(d)
                if matches!(d.class, EmitterClass::JammerLike | EmitterClass::Noise) =>
            {
                let key = (band_label(d.band), class_key(d.class));
                let last = self.det_seen.insert(key, now_ms);
                if last.is_none_or(|t| now_ms.saturating_sub(t) > 10_000) {
                    let node = self.node_label(&v.node);
                    let text = format!(
                        "RF detection: {} in {}, {:.1} MHz wide near {:.0} MHz, first reported by node {node}",
                        class_label(d.class),
                        band_label(d.band),
                        f64::from(d.bandwidth_hz) / 1e6,
                        d.center_hz as f64 / 1e6
                    );
                    let entity = self.eid(&format!("node-{node}"));
                    self.log(now_ms, Severity::Warn, "detection", text).entity = Some(entity);
                }
            }
            Event::LinkTelemetry(t) => {
                self.link_last.insert(
                    (t.vehicle.as_str().to_owned(), t.link),
                    LinkSample {
                        rssi_dbm: f64::from(t.rssi_dbm),
                        snr_db: f64::from(t.snr_cdb) / 10.0,
                        lq_pct: f64::from(t.lq_pct),
                        failsafe: t.failsafe,
                    },
                );
            }
            Event::GnssStatus(g) => {
                self.gnss_last.insert(
                    g.vehicle.as_str().to_owned(),
                    GnssView {
                        cn0_dbhz: f64::from(g.cn0_cdbhz) / 10.0,
                        sats_used: g.sats_used,
                        fix: g.fix,
                        hdop: f64::from(g.hdop_x100) / 100.0,
                        jamming_indicator: g.jamming_indicator,
                    },
                );
            }
            _ => {}
        }
        for u in self.fusion.ingest(v) {
            self.on_track_update(&u, now_ms);
        }
        for a in self.alerts.on_event(v) {
            self.on_alert(a, now_ms);
        }
        for h in self.lh.ingest(v.node, v.ts.unix_ns, &v.event) {
            self.on_health(&h, now_ms);
        }
    }

    /// Moves what the simulator emitted through the bus and into the pipeline.
    fn drain(&mut self, now_ms: u64) {
        let batch = std::mem::take(&mut self.sink.events);
        let mut out = Vec::new();
        for e in batch {
            self.events_in += 1;
            out.clear();
            self.bus.publish(e.node, e.ts, &e.event, &mut out);
            for d in &out {
                match d {
                    Delivery::Verified(v) => self.on_verified(v, now_ms),
                    Delivery::Rejected { node, reason } => {
                        self.reject_pending += 1;
                        self.reject_reason = *reason;
                        self.reject_node = Some(*node);
                        if let Some(i) = self.node_index.get(node).copied() {
                            self.nodes[i].rejected += 1;
                        }
                    }
                }
            }
            if let Some(stored) = &mut self.stored {
                stored.push(rfn_sim::SimEvent {
                    node: e.node,
                    ts: e.ts,
                    event: rfn_sim::redact_personal(e.event),
                });
            }
        }
        // At most one rejection line per 10 s of simulated time.
        if self.reject_pending > 0
            && self
                .reject_event_ms
                .is_none_or(|t| now_ms.saturating_sub(t) >= 10_000)
        {
            let from = self.reject_node.map_or_else(String::new, |n| {
                format!(", latest from {}", self.node_label(&n))
            });
            let text = format!(
                "{} envelope(s) rejected by the verifier ({}{from}); their events were dropped",
                self.reject_pending,
                self.reject_reason.label()
            );
            self.log(now_ms, Severity::Warn, "envelope", text);
            self.reject_pending = 0;
            self.reject_event_ms = Some(now_ms);
        }
    }

    fn collect_truth(&mut self, now_ms: u64) {
        let t_unix_ns = self.start_ns + now_ms * 1_000_000;
        let mut points: Vec<(SubjectKey, LinkCause)> = self
            .sim
            .link_truth()
            .into_iter()
            .map(|l| ((l.vehicle, HealthSubject::Link(l.kind)), l.cause))
            .collect();
        points.extend(
            self.sim
                .gnss_truth()
                .into_iter()
                .map(|g| ((g.vehicle, HealthSubject::Gnss), g.cause)),
        );
        for (key, cause) in points {
            if self.truth_last.get(&key) != Some(&cause) {
                self.truth.push(TruthPoint {
                    t_unix_ns,
                    vehicle: key.0.clone(),
                    subject: key.1,
                    cause,
                });
                self.truth_last.insert(key, cause);
            }
        }
    }

    /// Once per simulated second: time-based rules, staleness, truth, episode ends.
    fn second_tick(&mut self, now_ms: u64) {
        let now = Timestamp {
            unix_ns: self.start_ns + now_ms * 1_000_000,
            quality: TimeQuality::Ntp,
        };
        for u in self.fusion.tick(now) {
            self.on_track_update(&u, now_ms);
        }
        for a in self.alerts.tick(now) {
            self.on_alert(a, now_ms);
        }
        for h in self.lh.tick(now.unix_ns) {
            self.on_health(&h, now_ms);
        }
        self.collect_truth(now_ms);

        let mut ended = false;
        for s in self.lh.snapshot() {
            let was = self
                .in_episode
                .insert((s.vehicle, s.subject), s.in_episode)
                .unwrap_or(false);
            ended |= was && !s.in_episode;
        }
        if ended {
            for e in self.lh.episodes() {
                if e.open
                    || !self
                        .announced
                        .insert((e.vehicle.clone(), e.subject, e.start_unix_ns))
                {
                    continue;
                }
                let what = Self::subject_text(&e.vehicle, e.subject, e.band);
                let text = format!(
                    "{what}: episode ended after {:.0} s, worst state {}, lowest score {:.0}; {}",
                    e.duration_s(),
                    state_key(e.worst_state),
                    e.min_score,
                    cause_phrase(e.likely_cause, e.confidence)
                );
                let entity = match e.subject {
                    HealthSubject::Link(k) => self.eid(&format!("{}/{}", e.vehicle, kind_key(k))),
                    HealthSubject::Gnss => self.eid(&format!("{}/gnss", e.vehicle)),
                };
                self.log(now_ms, Severity::Info, "episode", text).entity = Some(entity);
            }
        }
    }

    // -------------------------------------------------------------- fields

    fn to_field(&self, id: String, title: String, g: rfn_sim::InterferenceGrid) -> FieldGrid {
        let data = || g.values.iter().copied().filter(|v| *v > g.nodata + 1.0);
        let (min, max) = data().fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), v| {
            (lo.min(v), hi.max(v))
        });
        // With no active source every cell is `nodata`; keep a fixed display range.
        let (min, max) = if min.is_finite() && max.is_finite() {
            (min, max)
        } else {
            (-120.0, -40.0)
        };
        FieldGrid {
            id,
            unit: "dBm".to_owned(),
            title,
            sw: LatLon {
                lat: g.sw.0,
                lon: g.sw.1,
            },
            ne: LatLon {
                lat: g.ne.0,
                lon: g.ne.1,
            },
            rows: g.rows,
            cols: g.cols,
            min,
            max,
            values: g.values,
            nodata: g.nodata,
        }
    }

    /// Recomputes a band's interference grid when its set of active sources changed,
    /// checked at most once per `field_period_s`.
    fn refresh_fields(&mut self, t_ms: u64) {
        if self
            .field_checked_ms
            .is_some_and(|t| t_ms.saturating_sub(t) < self.field_period_ms)
        {
            return;
        }
        let truth = self.sim.interferer_truth();
        self.field_checked_ms = Some(t_ms);
        let bands: BTreeSet<BandName> = truth.iter().map(|i| i.band).collect();
        for band in bands {
            let id = self.eid(&format!("interference/{}", band_key(band)));
            let signature: String = truth
                .iter()
                .filter(|i| i.band == band && i.active)
                .map(|i| format!("{};", i.id))
                .collect();
            if self.field_signature.get(&id) == Some(&signature) {
                continue;
            }
            self.field_signature.insert(id.clone(), signature);
            let title = format!(
                "Interference power, {} (software-only model, 60 m above ground)",
                band_name_label(band)
            );
            let grid = self.to_field(
                id.clone(),
                title,
                self.sim.interference_grid(band, &self.grid),
            );
            self.fields.insert(
                id,
                FieldState {
                    grid,
                    updated_t_ms: t_ms,
                },
            );
        }
    }

    /// Predicted received power at the best-placed node from a reference emitter
    /// (20 dBm EIRP at 2.44 GHz, 60 m above ground) in each cell. Median path loss
    /// only: no shadowing, 0 dBi node antenna.
    fn coverage_grid(&self) -> FieldGrid {
        const REF_EIRP_DBM: f64 = 20.0;
        const REF_FREQ_HZ: f64 = 2.44e9;
        let g = &self.grid;
        let (de, dn) = (
            (g.east_max_m - g.east_min_m) / g.cols as f64,
            (g.north_max_m - g.north_min_m) / g.rows as f64,
        );
        let model = self.sim.path_model();
        let mut values = Vec::with_capacity(g.rows * g.cols);
        let (mut min, mut max) = (f64::INFINITY, f64::NEG_INFINITY);
        for r in 0..g.rows {
            for c in 0..g.cols {
                let p = [
                    g.east_min_m + (c as f64 + 0.5) * de,
                    g.north_min_m + (r as f64 + 0.5) * dn,
                    g.alt_m,
                ];
                let best = self
                    .nodes
                    .iter()
                    .map(|n| REF_EIRP_DBM - model.path_loss_db(REF_FREQ_HZ, p, n.enu))
                    .filter(|v| v.is_finite())
                    .fold(f64::NEG_INFINITY, f64::max);
                let v = if best.is_finite() { best } else { -200.0 };
                if best.is_finite() {
                    min = min.min(v);
                    max = max.max(v);
                }
                values.push(v);
            }
        }
        if !(min.is_finite() && max.is_finite()) {
            (min, max) = (-120.0, -40.0);
        }
        let o = rfn_sim::geo::LatLon {
            lat: self.origin.lat,
            lon: self.origin.lon,
        };
        let sw = rfn_sim::geo::from_enu(o, g.east_min_m, g.north_min_m);
        let ne = rfn_sim::geo::from_enu(o, g.east_max_m, g.north_max_m);
        FieldGrid {
            id: self.eid("coverage"),
            unit: "dBm".to_owned(),
            title: "Detection coverage: predicted power at the best node from a 20 dBm, 2.44 GHz emitter at 60 m above ground (median path loss, no shadowing)".to_owned(),
            sw: LatLon {
                lat: sw.lat,
                lon: sw.lon,
            },
            ne: LatLon {
                lat: ne.lat,
                lon: ne.lon,
            },
            rows: g.rows,
            cols: g.cols,
            min,
            max,
            values,
            nodata: -200.0,
        }
    }

    // -------------------------------------------------------------- frame

    fn describe(&mut self, f: &mut FrameBuilder, t_ms: u64) {
        let name = self.name.clone();
        let sim_ms = self.sim.now_ms();
        let snapshot: BTreeMap<SubjectKey, link_health::LinkSnapshot> = self
            .lh
            .snapshot()
            .into_iter()
            .map(|s| ((s.vehicle.clone(), s.subject), s))
            .collect();
        let link_truth = self.sim.link_truth();
        let gnss_truth = self.sim.gnss_truth();

        // Sensor nodes.
        for n in &self.nodes {
            let status = match n.last_health_ms {
                None => Status::Unknown,
                Some(t) if sim_ms.saturating_sub(t) <= self.health_interval_ms * 5 / 2 => {
                    Status::Good
                }
                Some(_) => Status::Bad,
            };
            let mut e = Entity::earth(
                &name,
                "node",
                self.eid(&format!("node-{}", n.label)),
                format!("{} (sensor node, receive-only)", n.label),
                n.lat,
                n.lon,
                self.ground_m(n.lat, n.lon) + n.enu[2],
            )
            .status(status)
            .prop("bands", json!(n.bands))
            .prop("remote_id_receiver", n.remote_id)
            .prop("receive_only", true)
            .prop("events", n.events)
            .prop("envelopes_rejected", n.rejected)
            .prop("height_agl_m", r1(n.enu[2]));
            if let Some(t) = n.last_health_ms {
                e = e
                    .prop(
                        "last_health_age_s",
                        r1(sim_ms.saturating_sub(t) as f64 / 1000.0),
                    )
                    .prop("uptime_s", n.uptime_s);
            }
            f.entity(e);
        }

        // Ground control stations.
        for g in &self.gcs {
            f.entity(
                Entity::earth(
                    &name,
                    "gcs",
                    self.eid(&g.id),
                    format!("{} (ground control station)", g.id),
                    g.lat,
                    g.lon,
                    self.ground_m(g.lat, g.lon) + g.enu[2],
                )
                .status(Status::Good)
                .prop("height_agl_m", r1(g.enu[2])),
            );
        }

        // Drones: simulation truth.
        let o = rfn_sim::geo::LatLon {
            lat: self.origin.lat,
            lon: self.origin.lon,
        };
        let truth = self.sim.drone_truth();
        for (i, d) in truth.iter().enumerate() {
            let (lat, lon) = (lat_of(&d.position), lon_of(&d.position));
            let up = d
                .position
                .alt_dm
                .map_or(0.0, |a| f64::from(a) / 10.0 - self.origin.alt_m);
            let (east, north) = rfn_sim::geo::to_enu(o, rfn_sim::geo::LatLon { lat, lon });
            let friendly = self.drones.get(i).is_some_and(|m| m.friendly);
            let worst = snapshot
                .iter()
                .filter(|((v, _), _)| *v == d.id)
                .map(|(_, s)| s.state)
                .max();
            let status = match (d.airborne, friendly, worst) {
                (false, _, _) => Status::Off,
                (true, true, Some(s)) => state_status(s),
                _ => Status::Unknown,
            };
            let label = format!(
                "{} ({}, simulation truth)",
                d.id,
                if friendly { "friendly" } else { "unknown" }
            );
            let followed = self.follow.iter().find(|(id, _)| id == &d.id);
            // Scripted drones fly their height above the ground below them; a followed
            // vehicle has a true altitude above sea level.
            let alt_m = match followed {
                Some(_) => self.origin.alt_m + up,
                None => self.ground_m(lat, lon) + up,
            };
            let mut e = Entity::earth(&name, "drone", self.eid(&d.id), label, lat, lon, alt_m)
                .status(status)
                .prop("truth", true)
                .prop("friendly", friendly)
                .prop("remote_id", d.remote_id)
                .prop("airborne", d.airborne)
                .prop("height_agl_m", r1(up));
            if let Some((_, v)) = followed {
                e = e.prop("follows_vehicle", v.clone());
            }
            if d.remote_id {
                // The UAS ID is a public broadcast; operator fields are never shown (R5).
                e = e.prop("uas_id", d.uas_id.clone());
            }
            if let Some(m) = self.drones.get_mut(i) {
                if let Some((pe, pn, pt)) = m.prev
                    && t_ms > pt
                {
                    let dt = (t_ms - pt) as f64 / 1000.0;
                    let (ve, vn) = ((east - pe) / dt, (north - pn) / dt);
                    let speed = ve.hypot(vn);
                    e = e.prop("speed_mps", r1(speed));
                    if speed > 0.2 {
                        let heading = ve.atan2(vn).to_degrees().rem_euclid(360.0);
                        e = e.heading(r1(heading)).prop("heading_deg", r1(heading));
                    }
                }
                m.prev = Some((east, north, t_ms));
            }
            if friendly {
                let key = (d.id.clone(), HealthSubject::Gnss);
                if let Some(s) = snapshot.get(&key) {
                    e = e
                        .prop("gnss_state", state_key(s.state))
                        .prop("gnss_score", r1(s.score))
                        .prop("gnss_cause", cause_key(s.cause))
                        .prop("gnss_confidence", r2(s.confidence));
                }
                if let Some(g) = self.gnss_last.get(&d.id) {
                    e = e
                        .prop("gnss_cn0_dbhz", r1(g.cn0_dbhz))
                        .prop("gnss_sats_used", g.sats_used)
                        .prop("gnss_fix", format!("{:?}", g.fix))
                        .prop("gnss_hdop", r2(g.hdop));
                }
            }
            f.entity(e);
        }

        // Fused tracks, as a viewer may see them: no operator information (R5).
        let tracks = self.fusion.tracks();
        let mut live = 0u64;
        let mut non_coop = 0u64;
        for t in &tracks {
            if t.lifecycle == Lifecycle::Dropped {
                continue;
            }
            live += 1;
            let view = redact_for_role(t, Role::Viewer).value;
            let tr = &view.track;
            let nc = tr.is_non_cooperative();
            non_coop += u64::from(nc);
            let Some(p) = tr.position else {
                continue;
            };
            let (lat, lon) = (lat_of(&p), lon_of(&p));
            let up = p
                .alt_dm
                .map_or(0.0, |a| (f64::from(a) / 10.0 - self.origin.alt_m).max(0.0));
            let status = match (nc, tr.lifecycle) {
                (true, _) => Status::Bad,
                (_, Lifecycle::Confirmed) => Status::Good,
                (_, Lifecycle::Coasting) => Status::Warn,
                _ => Status::Unknown,
            };
            let lifecycle = match tr.lifecycle {
                Lifecycle::Tentative => "tentative",
                Lifecycle::Confirmed => "confirmed",
                Lifecycle::Coasting => "coasting",
                Lifecycle::Dropped => "dropped",
            };
            let mut e = Entity::earth(
                &name,
                "track",
                self.eid(&format!("trk-{}", tr.id.0)),
                format!("Track {}: {}", tr.id.0, self.describe_track(tr)),
                lat,
                lon,
                self.ground_m(lat, lon) + up,
            )
            .status(status)
            .prop("lifecycle", lifecycle)
            .prop("non_cooperative", nc)
            .prop("nodes", json!(self.track_nodes(tr)))
            .prop("observations", tr.observations)
            .prop("confidence", r2(f64::from(tr.confidence)))
            .prop("fused", true);
            if let Some(u) = tr.uncertainty_m {
                e = e.prop("uncertainty_m", r1(u));
            }
            match &tr.kind {
                TrackKind::RemoteId { uas_id, .. } => {
                    e = e
                        .prop("track_kind", "remote_id")
                        .prop("uas_id", uas_id.clone())
                        .prop("own_fleet", self.fleet_uas_ids.contains(uas_id));
                    if let Some(kf) = &tr.kf {
                        let speed = kf.vel.e.hypot(kf.vel.n);
                        e = e.prop("speed_mps", r1(speed));
                        if speed > 0.2 {
                            e = e.heading(r1(kf
                                .vel
                                .e
                                .atan2(kf.vel.n)
                                .to_degrees()
                                .rem_euclid(360.0)));
                        }
                    }
                    if view.operator.is_some() {
                        e = e.prop("operator_info", "withheld (viewer role)");
                    }
                }
                TrackKind::RfEmitter {
                    band,
                    class,
                    hopping,
                } => {
                    e = e
                        .prop("track_kind", "rf_emitter")
                        .prop("band", band_label(*band))
                        .prop("class", class_key(*class))
                        .prop("hopping", *hopping)
                        .prop(
                            "position_note",
                            "coarse: weighted centroid of detecting nodes",
                        )
                        .prop("remote_id_match", tr.rid_match.is_some());
                }
            }
            f.entity(e);
        }

        // Interference sources: numbers in a model, nothing is radiated.
        let interferers = self.sim.interferer_truth();
        for i in &interferers {
            f.entity(
                Entity::earth(
                    &name,
                    "interferer",
                    self.eid(&format!("src-{}", i.id)),
                    format!("{} (interference source, software-only model)", i.id),
                    i.lat,
                    i.lon,
                    self.ground_m(i.lat, i.lon) + i.alt_m,
                )
                .status(if i.active { Status::Bad } else { Status::Off })
                .prop("kind", interferer_kind_key(i.kind))
                .prop("band", band_name_label(i.band))
                .prop("active", i.active)
                .prop("eirp_dbm", r1(i.eirp_dbm))
                .prop("center_mhz", r1(i.center_hz / 1e6))
                .prop("truth", true)
                .prop(
                    "model",
                    "software-only: a number in the model, nothing is radiated",
                ),
            );
        }

        // Friendly links.
        for l in &link_truth {
            let key = (l.vehicle.clone(), HealthSubject::Link(l.kind));
            let id = self.eid(&format!("{}/{}", l.vehicle, kind_key(l.kind)));
            let snap = snapshot.get(&key);
            let mut v = LinkView::new(
                &name,
                kind_key(l.kind),
                id.clone(),
                self.eid(&l.gcs),
                self.eid(&l.vehicle),
                format!("{} {}, {}", l.vehicle, kind_key(l.kind), band_label(l.band)),
            )
            .status(snap.map_or(Status::Unknown, |s| state_status(s.state)))
            .metric("distance_m", r1(l.distance_m))
            .prop("truth_cause", cause_key(l.cause))
            .prop("band", band_label(l.band));
            if let Some(src) = &l.dominant_source {
                v = v.prop("truth_source", src.clone());
            }
            if let Some(m) = self.link_last.get(&(l.vehicle.clone(), l.kind)) {
                v = v
                    .metric("rssi_dbm", m.rssi_dbm)
                    .metric("snr_db", m.snr_db)
                    .metric("lq_pct", m.lq_pct)
                    .prop("failsafe", m.failsafe);
                f.series(format!("{id}/snr_db"), m.snr_db);
                f.series(format!("{id}/lq_pct"), m.lq_pct);
            }
            if let Some(s) = snap {
                v = v
                    .metric("score", r1(s.score))
                    .prop("state", state_key(s.state))
                    .prop("cause", cause_key(s.cause))
                    .prop("confidence", r2(s.confidence))
                    .prop("in_episode", s.in_episode);
                f.series(format!("{id}/score"), r1(s.score));
            }
            f.link(v);
        }

        // GNSS reception per friendly vehicle, as a pseudo-link on the vehicle itself.
        for g in &gnss_truth {
            let key = (g.vehicle.clone(), HealthSubject::Gnss);
            let id = self.eid(&format!("{}/gnss", g.vehicle));
            let vehicle = self.eid(&g.vehicle);
            let snap = snapshot.get(&key);
            let mut v = LinkView::new(
                &name,
                "gnss",
                id.clone(),
                vehicle.clone(),
                vehicle,
                format!("{} GNSS reception (L1)", g.vehicle),
            )
            .status(snap.map_or(Status::Unknown, |s| state_status(s.state)))
            .prop("truth_cause", cause_key(g.cause));
            if let Some(m) = self.gnss_last.get(&g.vehicle) {
                v = v
                    .metric("cn0_dbhz", r1(m.cn0_dbhz))
                    .metric("sats_used", f64::from(m.sats_used))
                    .metric("hdop", r2(m.hdop))
                    .metric("jamming_indicator", f64::from(m.jamming_indicator))
                    .prop("fix", format!("{:?}", m.fix));
                f.series(format!("{id}/cn0_dbhz"), r1(m.cn0_dbhz));
            }
            if let Some(s) = snap {
                v = v
                    .metric("score", r1(s.score))
                    .prop("state", state_key(s.state))
                    .prop("cause", cause_key(s.cause))
                    .prop("confidence", r2(s.confidence))
                    .prop("in_episode", s.in_episode);
                f.series(format!("{id}/score"), r1(s.score));
            }
            f.link(v);
        }

        f.series(format!("{name}/tracks"), live as f64);
        f.series(format!("{name}/alerts"), self.alerts_total as f64);

        // Panels.
        let rejected = self.bus.rejected();
        let active = interferers.iter().filter(|i| i.active).count();
        let mut p = Panel::new(&name, "RF awareness pipeline")
            .row(
                "Events from simulated nodes",
                self.events_in,
                "",
                Status::Unknown,
            )
            .row("Envelopes verified", self.bus.verified, "", Status::Good)
            .row(
                "Envelopes rejected",
                rejected,
                "",
                if rejected > 0 {
                    Status::Warn
                } else {
                    Status::Good
                },
            )
            .row("Tracks (live)", live, "", Status::Unknown)
            .row(
                "Possible drones without Remote ID",
                non_coop,
                "",
                if non_coop > 0 {
                    Status::Warn
                } else {
                    Status::Good
                },
            )
            .row("Alerts raised", self.alerts_total, "", Status::Unknown);
        if let Some(a) = &self.last_alert {
            p = p.row("Latest alert", a.clone(), "", Status::Warn);
        }
        if self.alerts_own_fleet > 0 {
            p = p.row(
                "Zone alerts not raised (own fleet)",
                self.alerts_own_fleet,
                "",
                Status::Unknown,
            );
        }
        p = p
            .row(
                "Interference sources active",
                format!("{active} of {} (software-only model)", interferers.len()),
                "",
                if active > 0 {
                    Status::Warn
                } else {
                    Status::Good
                },
            )
            .row(
                "Propagation model",
                self.propagation_label.clone(),
                "",
                Status::Unknown,
            )
            .row("Terrain", self.terrain_label.clone(), "", Status::Unknown)
            .row(
                "Bus",
                "in-process, deterministic; Ed25519 envelopes (real system: Zenoh)",
                "",
                Status::Unknown,
            );
        if !self.follow.is_empty() {
            let pairs: Vec<String> = self
                .follow
                .iter()
                .map(|(d, v)| format!("{d} follows vehicle {v}"))
                .collect();
            p = p.row("Drone motion", pairs.join("; "), "", Status::Unknown);
        }
        if self.bus.unsigned > 0 {
            p = p.row(
                "Events delivered unsigned (sign_every sampling)",
                self.bus.unsigned,
                "",
                Status::Warn,
            );
        }
        if let Some(fault) = &self.fault_label {
            p = p.row(
                "Fault injection (demonstration)",
                fault.clone(),
                "",
                Status::Warn,
            );
        }
        if self.sim.is_finished() && t_ms > sim_ms {
            p = p.row(
                "Scenario",
                format!("ended at {:.0} s; state held", sim_ms as f64 / 1000.0),
                "",
                Status::Unknown,
            );
        }
        p = p.row(
            "Notice",
            "simulation only: nothing is radiated",
            "",
            Status::Unknown,
        );
        f.panel(p);

        let mut p = Panel::new(&name, "Link health (likely cause, never certain)");
        for ((vehicle, subject), s) in &snapshot {
            let label = Self::subject_text(vehicle, *subject, s.band);
            let value = if s.state == LinkState::Good {
                format!("good, score {:.0}", s.score)
            } else {
                format!(
                    "{}, score {:.0}; {}",
                    state_key(s.state),
                    s.score,
                    cause_phrase(s.cause, s.confidence)
                )
            };
            p = p.row(&label, value, "", state_status(s.state));
        }
        if snapshot.is_empty() {
            p = p.row("Friendly links", "no telemetry yet", "", Status::Unknown);
        }
        f.panel(p);

        // Evaluation so far, refreshed every 5 s of simulated time.
        if self.eval.as_ref().is_none_or(|(t, _)| {
            sim_ms.saturating_sub(*t) >= 5_000 || self.sim.is_finished() && *t < sim_ms
        }) {
            self.eval = Some((sim_ms, self.lh.evaluate(&self.truth)));
        }
        let mut p = Panel::new(&name, "Likely cause against simulation truth");
        if let Some((_, e)) = &self.eval {
            if e.evaluated_s > 0.0 {
                p = p
                    .row(
                        "Accuracy, time-weighted",
                        r1(e.accuracy * 100.0),
                        "%",
                        Status::Unknown,
                    )
                    .row(
                        "Accuracy while truly degraded",
                        e.accuracy_when_degraded
                            .map_or_else(|| json!("no degradation yet"), |a| json!(r1(a * 100.0))),
                        if e.accuracy_when_degraded.is_some() {
                            "%"
                        } else {
                            ""
                        },
                        Status::Unknown,
                    )
                    .row(
                        "Time evaluated (all links)",
                        r1(e.evaluated_s),
                        "s",
                        Status::Unknown,
                    );
            } else {
                p = p.row(
                    "Accuracy, time-weighted",
                    "not enough data yet",
                    "",
                    Status::Unknown,
                );
            }
        }
        p = p.row(
            "Truth",
            "the simulator's own model labels, not a claim about real radios",
            "",
            Status::Unknown,
        );
        f.panel(p);

        // Fields.
        self.refresh_fields(t_ms);
        for (id, fs) in &self.fields {
            f.field(FieldRef {
                id: id.clone(),
                module: name.clone(),
                title: fs.grid.title.clone(),
                unit: fs.grid.unit.clone(),
                updated_t_ms: fs.updated_t_ms,
            });
        }
        if let Some(c) = &self.coverage {
            f.field(FieldRef {
                id: c.id.clone(),
                module: name.clone(),
                title: c.title.clone(),
                unit: c.unit.clone(),
                updated_t_ms: 0,
            });
        }

        for e in self.pending.drain(..) {
            f.event(e);
        }

        f.count("events_in", self.events_in as f64);
        f.count("envelopes_verified", self.bus.verified as f64);
        f.count("envelopes_rejected", rejected as f64);
        if self.bus.unsigned > 0 {
            f.count("envelopes_unsigned", self.bus.unsigned as f64);
        }
        f.count("tracks", live as f64);
        f.count("alerts", self.alerts_total as f64);
    }

    // -------------------------------------------------------------- report

    fn report_input(&self) -> report::ReportInput {
        let vehicles: Vec<String> = self
            .drones
            .iter()
            .filter(|d| d.friendly)
            .map(|d| d.id.clone())
            .collect();
        let meta = report::RunMeta {
            title: format!("Link-health report: {}", self.scenario_name),
            operator: "Simulation platform (synthetic run)".to_owned(),
            vehicles,
            scenario: self.scenario_name.clone(),
            start_unix_ns: self.start_ns,
            end_unix_ns: self.start_ns + self.sim.now_ms() * 1_000_000,
            data_sources: vec![
                "simulated own-link telemetry and GNSS status of the friendly vehicles (rfn-sim)"
                    .to_owned(),
                format!(
                    "{} simulated receive-only sensor nodes",
                    self.nodes.len()
                ),
                format!("propagation: {}", self.propagation_label),
            ],
            synthetic: true,
            notes: Some(
                "Simulation only: nothing was radiated and interference sources are numbers in a model. \
                 The evaluation compares each likely cause with the simulator's own truth labels."
                    .to_owned(),
            ),
        };
        let mut input = report::ReportInput::from_engine(meta, &self.lh);
        for (m, n) in input.map_points.iter_mut().zip(&self.nodes) {
            m.label = format!("Node {}", n.label);
        }
        input.evaluation = Some(self.lh.evaluate(&self.truth));
        input
    }
}

/// Sink adapter so the simulator can write into the module's buffer.
/// Hand each followed vehicle's latest state to the simulator. A vehicle without a
/// valid position (or disarmed) is treated as not airborne: its drone is silent.
fn apply_follow(sim: &mut Simulator, follow: &[(String, String)], states: &VehicleStates) {
    for (drone, vehicle) in follow {
        let Some(v) = states.by_id.get(vehicle) else {
            continue;
        };
        let airborne = v.position_valid && v.armed != Some(false);
        let st = if v.position_valid {
            rfn_sim::ExternalDroneState {
                t_s: v.t_s,
                lat: v.lat_deg,
                lon: v.lon_deg,
                alt_msl_m: v.alt_msl_m,
                // North-east-down to east-north-up.
                vel_enu_mps: [v.vel_ned_mps[1], v.vel_ned_mps[0], -v.vel_ned_mps[2]],
                airborne,
            }
        } else {
            let o = sim.origin();
            rfn_sim::ExternalDroneState {
                t_s: v.t_s,
                lat: o.lat,
                lon: o.lon,
                alt_msl_m: o.alt_m,
                vel_enu_mps: [0.0; 3],
                airborne: false,
            }
        };
        sim.set_drone_state(drone, st);
    }
}

struct Collect<'a>(&'a mut VecSink);

impl EventSink for Collect<'_> {
    fn emit(&mut self, node: NodeId, ts: Timestamp, ev: Event) {
        self.0.emit(node, ts, ev);
    }
}

impl Module for RfAwareness {
    fn name(&self) -> &str {
        &self.name
    }

    fn kind(&self) -> &str {
        KIND
    }

    fn title(&self) -> String {
        self.title.clone()
    }

    fn step(&mut self, ctx: &mut StepCtx<'_>) -> Result<(), SimError> {
        let target = ctx.time.t_ms;
        if !self.follow.is_empty()
            && let Some(states) = ctx.shared.get::<VehicleStates>()
        {
            apply_follow(&mut self.sim, &self.follow, states);
        }
        while !self.sim.is_finished() {
            let next = (self.sim.now_ms() + self.sim.dt_ms()).min(self.sim.duration_ms());
            if next > target {
                break;
            }
            self.sim.step(&mut Collect(&mut self.sink));
            let now = self.sim.now_ms();
            self.drain(now);
            if now >= self.next_tick_ms {
                self.second_tick(now);
                self.next_tick_ms = (now / 1000 + 1) * 1000;
            }
        }
        if let Some(f) = ctx.frame.as_deref_mut() {
            self.describe(f, target);
        }
        Ok(())
    }

    fn field(&self, id: &str) -> Option<FieldGrid> {
        if let Some(fs) = self.fields.get(id) {
            return Some(fs.grid.clone());
        }
        self.coverage.as_ref().filter(|c| c.id == id).cloned()
    }

    fn artifacts(&self) -> Vec<Artifact> {
        let input = self.report_input();
        let mut out = vec![Artifact {
            name: "report.html".to_owned(),
            content_type: "text/html; charset=utf-8".to_owned(),
            bytes: report::render_html(&input).into_bytes(),
        }];
        if let Ok(json) = report::render_json(&input) {
            out.push(Artifact {
                name: "report.json".to_owned(),
                content_type: "application/json".to_owned(),
                bytes: json.into_bytes(),
            });
        }
        let evaluation = json!({
            "schema": "rfn-link-health-evaluation/v1",
            "scenario": self.scenario_name,
            "synthetic": true,
            "note": "Likely cause against the simulator's own truth labels, weighted by time. confusion_s[truth][predicted] is in seconds, in the order of `classes`.",
            "propagation": self.propagation_label,
            "evaluation": input.evaluation,
            "truth_points": self.truth.len(),
        });
        if let Ok(text) = serde_json::to_string_pretty(&evaluation) {
            out.push(Artifact {
                name: "evaluation.json".to_owned(),
                content_type: "application/json".to_owned(),
                bytes: text.into_bytes(),
            });
        }
        if let Some(stored) = &self.stored {
            // Personal information was removed when the events were stored.
            let mut sink = rfn_sim::JsonlSink::new(Vec::new());
            for e in stored {
                sink.emit(e.node, e.ts, e.event.clone());
            }
            if let Ok(bytes) = sink.finish() {
                out.push(Artifact {
                    name: "events.jsonl".to_owned(),
                    content_type: "application/x-ndjson".to_owned(),
                    bytes,
                });
            }
        }
        out
    }
}
