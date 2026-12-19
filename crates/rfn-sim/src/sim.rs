//! Deterministic fixed-step simulator.
//!
//! Time advances in fixed `dt_ms` steps of integer milliseconds. Every random draw
//! comes from one seeded [`Rng`] consumed in a fixed order, so the same scenario and
//! seed always yield the same event stream (on the same platform; transcendental
//! float functions may differ in the last bit across libm implementations).

use std::collections::BTreeMap;

use heapless::String as HString;
use rfn_types::{
    ChannelStats, Detection, EmitterClass, Event, FloorRise, GeoPoint, Health, NodeId,
    PersonalInfo, RidObs, RidTransport, TimeQuality, Timestamp, UasIdType,
};

use crate::geo::{self, LatLon};
use crate::gnss::GnssReceiverModel;
use crate::link::{GnssTruth, InterfererTruth, LinkTruth, LinkWorld, NodeView, Src};
use crate::propagation::{LogDistance, PathModel};
use crate::radio::{self, SDR_SNR_50_DB};
use crate::rng::Rng;
use crate::scenario::{
    BandName, ClockCfg, ClockQuality, DroneCfg, Origin, Propagation, RidTransportCfg, Scenario,
    ScenarioError, UasIdTypeCfg, parse_node_id, resolve_position,
};
use crate::sink::EventSink;

/// Firmware version string reported in simulated `Health` events.
pub const SIM_FW_VERSION: &str = "rfn-sim/0.1.0";
/// Latency from interference onset to the first `FloorRise` report.
pub const FLOOR_RISE_LATENCY_MS: u64 = 2_000;
/// Period of repeated `FloorRise` reports while the rise persists.
pub const FLOOR_RISE_REPORT_MS: u64 = 5_000;
/// Smallest rise (dB) the noise-floor tracker reports.
pub const FLOOR_RISE_MIN_DB: f64 = 6.0;
/// Reference bandwidth for floor-rise baselines.
pub const FLOOR_REF_BW_HZ: f64 = 1.0e6;
/// 2.4 GHz channels the ESP32 counts on (its hop schedule).
pub const COUNTED_CHANNELS: [u8; 3] = [1, 6, 11];
/// Reported RSSI when nothing was heard on a channel.
pub const EMPTY_CHANNEL_RSSI_DBM: i8 = -100;
/// 1-sigma GNSS position noise in Remote ID position reports (m).
pub const RID_GNSS_SIGMA_M: f64 = 1.5;
/// Remote ID broadcast period jitter (+/- ms).
pub const RID_JITTER_MS: f64 = 20.0;

type Vec3 = [f64; 3];

fn dist(a: Vec3, b: Vec3) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum LinkKey {
    Rid(usize),
    Control(usize),
    Video(usize),
    WifiAp(usize),
    Ptt(usize),
}

/// Radio channel state: RNG plus per-link time-correlated shadowing.
struct Channel {
    rng: Rng,
    prop: Propagation,
    model: Box<dyn PathModel>,
    shadow: BTreeMap<(usize, LinkKey), (f64, f64)>,
}

impl Channel {
    /// AR(1) log-normal shadowing (dB) for link (node, key) at time `t_s`.
    fn shadowing(&mut self, node: usize, key: LinkKey, t_s: f64) -> f64 {
        let sigma = self.prop.shadowing_sigma_db;
        let n = self.rng.normal();
        let v = match self.shadow.get(&(node, key)) {
            None => sigma * n,
            Some(&(prev, last_t)) => {
                let a = (-(t_s - last_t).max(0.0) / self.prop.shadowing_tau_s).exp();
                a * prev + (1.0 - a * a).sqrt() * sigma * n
            }
        };
        self.shadow.insert((node, key), (v, t_s));
        v
    }

    /// Received power (dBm).
    #[allow(clippy::too_many_arguments)]
    fn rx_dbm(
        &mut self,
        node: usize,
        node_pos: Vec3,
        key: LinkKey,
        tx_pos: Vec3,
        f_hz: f64,
        eirp_dbm: f64,
        t_s: f64,
    ) -> f64 {
        let pl = self.model.path_loss_db(f_hz, tx_pos, node_pos);
        eirp_dbm - pl - self.shadowing(node, key, t_s)
    }
}

struct NodeState {
    id: NodeId,
    pos: Vec3,
    remote_id: bool,
    bands: Vec<BandName>,
    rid_sens_dbm: f64,
    nf_db: f64,
    clock: ClockCfg,
    boot_offset_s: u32,
}

impl NodeState {
    fn sees(&self, b: BandName) -> bool {
        self.bands.contains(&b)
    }
}

#[derive(Clone, Copy, Debug)]
struct Leg {
    from: Vec3,
    to: Vec3,
    t0: f64,
    dur: f64,
}

/// Piecewise-linear flight path.
#[derive(Clone, Debug)]
struct FlightPath {
    legs: Vec<Leg>,
    hover: Vec3,
    total_s: f64,
    looped: bool,
}

impl FlightPath {
    fn new(points: &[(Vec3, Option<f64>)], looped: bool) -> Self {
        let mut legs = Vec::new();
        let mut t = 0.0;
        let mut add = |from: Vec3, to: Vec3, speed: f64, legs: &mut Vec<Leg>| {
            let dur = dist(from, to) / speed;
            if dur > 0.0 {
                legs.push(Leg {
                    from,
                    to,
                    t0: t,
                    dur,
                });
                t += dur;
            }
        };
        for w in points.windows(2) {
            add(w[0].0, w[1].0, w[1].1.unwrap_or(1.0), &mut legs);
        }
        if looped && points.len() >= 2 {
            add(
                points[points.len() - 1].0,
                points[0].0,
                points[0].1.unwrap_or(1.0),
                &mut legs,
            );
        }
        let hover = points.last().map(|p| p.0).unwrap_or([0.0; 3]);
        Self {
            total_s: t,
            hover,
            looped: looped && !legs.is_empty(),
            legs,
        }
    }

    /// (position, velocity) at `t` seconds after take-off.
    fn state(&self, t: f64) -> (Vec3, Vec3) {
        if self.legs.is_empty() {
            return (self.hover, [0.0; 3]);
        }
        let t = if self.looped {
            t.rem_euclid(self.total_s)
        } else {
            t
        };
        if t >= self.total_s {
            return (self.hover, [0.0; 3]);
        }
        let i = self
            .legs
            .partition_point(|l| l.t0 + l.dur <= t)
            .min(self.legs.len() - 1);
        let l = self.legs[i];
        let f = ((t - l.t0) / l.dur).clamp(0.0, 1.0);
        let mut p = [0.0; 3];
        let mut v = [0.0; 3];
        for k in 0..3 {
            p[k] = l.from[k] + (l.to[k] - l.from[k]) * f;
            v[k] = (l.to[k] - l.from[k]) / l.dur;
        }
        (p, v)
    }
}

/// A drone position supplied from outside the scenario (for example by the simulation
/// platform's `vehicles` module), in local metres. Held until replaced or cleared.
#[derive(Clone, Copy, Debug, PartialEq)]
struct External {
    t_s: f64,
    pos: Vec3,
    vel: Vec3,
    airborne: bool,
}

/// Longest time a supplied drone state is extrapolated along its velocity (s).
pub const EXTERNAL_EXTRAPOLATE_MAX_S: f64 = 1.0;

/// State of one drone supplied from outside the scenario, see
/// [`Simulator::set_drone_state`]. Positions are WGS-84, altitude above mean sea level.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ExternalDroneState {
    /// Simulation time of this state, seconds since t = 0.
    pub t_s: f64,
    pub lat: f64,
    pub lon: f64,
    pub alt_msl_m: f64,
    /// Velocity east, north, up (m/s).
    pub vel_enu_mps: [f64; 3],
    /// Whether the drone is powered and emitting. `false` silences it, like before
    /// its `start_s`.
    pub airborne: bool,
}

struct DroneState {
    cfg: DroneCfg,
    path: FlightPath,
    external: Option<External>,
    uas_id: HString<20>,
    operator_id: Option<HString<20>>,
    operator_pos: Option<GeoPoint>,
    next_rid_ms: u64,
    rid_period_ms: f64,
}

impl DroneState {
    fn airborne(&self, t_s: f64) -> bool {
        if let Some(x) = &self.external {
            return x.airborne;
        }
        let since = t_s - self.cfg.start_s;
        since >= 0.0
            && !(self.cfg.power_off_at_end && !self.path.looped && since > self.path.total_s)
    }
    fn state(&self, t_s: f64) -> (Vec3, Vec3) {
        if let Some(x) = &self.external {
            let dt = (t_s - x.t_s).clamp(-EXTERNAL_EXTRAPOLATE_MAX_S, EXTERNAL_EXTRAPOLATE_MAX_S);
            let p = [
                x.pos[0] + x.vel[0] * dt,
                x.pos[1] + x.vel[1] * dt,
                x.pos[2] + x.vel[2] * dt,
            ];
            return (p, x.vel);
        }
        self.path.state((t_s - self.cfg.start_s).max(0.0))
    }
}

struct ApState {
    pos: Vec3,
    channel: u8,
    eirp_dbm: f64,
    beacon_rate_hz: f64,
    data_rate_hz: f64,
}

struct PttState {
    pos: Vec3,
    freq_hz: f64,
    bw_hz: f64,
    eirp_dbm: f64,
    windows: Vec<(f64, f64)>,
}

struct IntfState {
    band: BandName,
    start_ms: u64,
    end_ms: u64,
    delta_db: f64,
    /// Affected node indices.
    nodes: Vec<usize>,
    next_report_ms: u64,
}

/// Ground truth for one drone at the current simulation time.
#[derive(Clone, Debug, PartialEq)]
pub struct DroneTruth {
    pub id: String,
    pub uas_id: String,
    pub remote_id: bool,
    pub airborne: bool,
    pub position: GeoPoint,
}

/// The scenario simulator.
pub struct Simulator {
    origin: Origin,
    ch: Channel,
    dt_ms: u64,
    end_ms: u64,
    now_ms: u64,
    start_unix_ns: u64,
    nodes: Vec<NodeState>,
    drones: Vec<DroneState>,
    aps: Vec<ApState>,
    ptts: Vec<PttState>,
    intf: Vec<IntfState>,
    health_ms: u64,
    chstats_ms: u64,
    rf_ms: u64,
    next_health_ms: u64,
    next_chstats_ms: u64,
    next_rf_ms: u64,
    pending: Vec<(u64, Src, Event)>,
    /// Friendly links, GNSS status and positioned interference sources (plan 14).
    ext: LinkWorld,
}

/// Rectangle and resolution for [`Simulator::interference_grid`], in local metres.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct GridSpec {
    pub east_min_m: f64,
    pub east_max_m: f64,
    pub north_min_m: f64,
    pub north_max_m: f64,
    pub rows: usize,
    pub cols: usize,
    /// Height above the site origin's ground at which the grid is evaluated.
    pub alt_m: f64,
}

/// Interference power over a grid, laid out as the dashboard field API expects.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct InterferenceGrid {
    pub band: BandName,
    pub t_ms: u64,
    pub unit: String,
    /// South-west and north-east corners as (lat, lon) degrees.
    pub sw: (f64, f64),
    pub ne: (f64, f64),
    pub rows: usize,
    pub cols: usize,
    pub min: f64,
    pub max: f64,
    /// Row-major, south to north, west to east; dBm at cell centres.
    pub values: Vec<f64>,
    /// Value that means "no interference power".
    pub nodata: f64,
}

fn s_to_ms(s: f64) -> u64 {
    (s * 1000.0).round().max(0.0) as u64
}

fn hstr<const N: usize>(s: &str) -> HString<N> {
    // Validation guarantees <= N ASCII bytes; truncate defensively anyway.
    let mut out = HString::new();
    for c in s.chars() {
        if out.push(c).is_err() {
            break;
        }
    }
    out
}

fn clamp_i16(x: f64) -> i16 {
    x.round().clamp(i16::MIN as f64, i16::MAX as f64) as i16
}

fn clamp_i8(x: f64) -> i8 {
    x.round().clamp(i8::MIN as f64, i8::MAX as f64) as i8
}

impl Simulator {
    /// Validate the scenario and build a simulator positioned at t = 0.
    pub fn new(sc: &Scenario) -> Result<Self, ScenarioError> {
        sc.validate()?;
        let origin = sc.site.origin;
        let pos = |p: &crate::scenario::Position| -> Vec3 {
            let (e, n, u) = resolve_position(origin, p).expect("validated position");
            [e, n, u]
        };
        let mut rng = Rng::new(sc.scenario.seed);

        let nodes: Vec<NodeState> = sc
            .nodes
            .iter()
            .map(|n| {
                let mut clock = n.clock.clone();
                clock.jumps.sort_by(|a, b| a.at_s.total_cmp(&b.at_s));
                let mut bands = n.sensors.sdr_bands.clone();
                bands.sort();
                bands.dedup();
                NodeState {
                    id: parse_node_id(&n.id).expect("validated node id"),
                    pos: pos(&n.position),
                    remote_id: n.sensors.remote_id,
                    bands,
                    rid_sens_dbm: n.sensors.rid_sensitivity_dbm,
                    nf_db: n.sensors.sdr_noise_figure_db,
                    clock,
                    boot_offset_s: (rng.uniform() * 3600.0) as u32,
                }
            })
            .collect();

        let drones = sc
            .drones
            .iter()
            .map(|d| {
                let pts: Vec<(Vec3, Option<f64>)> = d
                    .waypoints
                    .iter()
                    .map(|w| (pos(&w.position()), w.speed_mps))
                    .collect();
                let rid_period_ms = 1000.0 / d.rid.rate_hz;
                let operator_pos = d.operator_position.as_ref().map(|p| {
                    let v = pos(p);
                    self_geopoint(origin, v)
                });
                DroneState {
                    path: FlightPath::new(&pts, d.loop_path),
                    external: None,
                    uas_id: hstr(&d.uas_id),
                    operator_id: d.operator_id.as_deref().map(hstr),
                    operator_pos,
                    next_rid_ms: s_to_ms(d.start_s) + (rng.uniform() * rid_period_ms) as u64,
                    rid_period_ms,
                    cfg: d.clone(),
                }
            })
            .collect();

        let aps = sc
            .wifi_aps
            .iter()
            .map(|a| ApState {
                pos: pos(&a.position),
                channel: a.channel,
                eirp_dbm: a.eirp_dbm,
                beacon_rate_hz: a.beacon_rate_hz,
                data_rate_hz: a.data_frames_per_s,
            })
            .collect();
        let ptts = sc
            .ptt_radios
            .iter()
            .map(|r| PttState {
                pos: pos(&r.position),
                freq_hz: r.freq_hz,
                bw_hz: r.bandwidth_hz,
                eirp_dbm: r.eirp_dbm,
                windows: r.active.iter().map(|w| (w.start_s, w.end_s)).collect(),
            })
            .collect();
        let intf = sc
            .interference
            .iter()
            .map(|e| {
                let listed: Option<Vec<NodeId>> = e.nodes.as_ref().map(|ns| {
                    ns.iter()
                        .map(|s| parse_node_id(s).expect("validated"))
                        .collect()
                });
                let affected = nodes
                    .iter()
                    .enumerate()
                    .filter(|(_, n)| listed.as_ref().is_none_or(|l| l.contains(&n.id)))
                    .map(|(i, _)| i)
                    .collect();
                let start_ms = s_to_ms(e.start_s);
                IntfState {
                    band: e.band,
                    start_ms,
                    end_ms: start_ms + s_to_ms(e.duration_s),
                    delta_db: e.delta_db,
                    nodes: affected,
                    next_report_ms: start_ms + FLOOR_RISE_LATENCY_MS,
                }
            })
            .collect();

        let views = nodes
            .iter()
            .map(|n| NodeView {
                pos: n.pos,
                bands: n.bands.clone(),
                nf_db: n.nf_db,
            })
            .collect();
        let ext = LinkWorld::new(sc, views);

        let m = &sc.scenario;
        let (health_ms, chstats_ms, rf_ms) = (
            s_to_ms(m.health_interval_s),
            s_to_ms(m.channel_stats_interval_s),
            s_to_ms(m.rf_report_interval_s),
        );
        Ok(Self {
            origin,
            ch: Channel {
                rng,
                prop: sc.site.propagation,
                model: Box::new(LogDistance {
                    exponent: sc.site.propagation.exponent,
                }),
                shadow: BTreeMap::new(),
            },
            dt_ms: m.dt_ms as u64,
            end_ms: s_to_ms(m.duration_s),
            now_ms: 0,
            start_unix_ns: m.start_unix_s.saturating_mul(1_000_000_000),
            nodes,
            drones,
            aps,
            ptts,
            intf,
            health_ms,
            chstats_ms,
            rf_ms,
            next_health_ms: 0,
            next_chstats_ms: chstats_ms,
            next_rf_ms: rf_ms,
            pending: Vec::new(),
            ext,
        })
    }

    /// Site origin (WGS-84), the reference of all local east/north/up positions.
    pub fn origin(&self) -> Origin {
        self.origin
    }

    /// The path-loss model in use.
    pub fn path_model(&self) -> &dyn PathModel {
        self.ch.model.as_ref()
    }

    /// Replace the path-loss model (default: the site's log-distance model). It is
    /// used for every link: sensor nodes, friendly links and interference sources.
    /// Call before the first step to keep a run reproducible.
    pub fn set_path_model(&mut self, model: Box<dyn PathModel>) {
        self.ch.model = model;
    }

    /// Replace the GNSS receiver model of friendly vehicle `vehicle` (a drone id).
    /// Returns `false` if there is no such friendly vehicle.
    pub fn set_gnss_model(&mut self, vehicle: &str, model: Box<dyn GnssReceiverModel>) -> bool {
        self.ext.set_gnss_model(vehicle, model)
    }

    /// Drone ids in scenario order.
    pub fn drone_ids(&self) -> Vec<String> {
        self.drones.iter().map(|d| d.cfg.id.clone()).collect()
    }

    /// Drive drone `drone_id` from outside the scenario: from now on its position,
    /// velocity and power state come from `s` (extrapolated along the velocity for at
    /// most [`EXTERNAL_EXTRAPOLATE_MAX_S`] around `s.t_s`) instead of its waypoints.
    /// Call again every step with the new state. Everything that uses the drone's
    /// position (Remote ID, RF detections, friendly links, GNSS, truth) follows.
    /// Returns `false` if there is no such drone or a value is not finite.
    pub fn set_drone_state(&mut self, drone_id: &str, s: ExternalDroneState) -> bool {
        let finite = [s.t_s, s.lat, s.lon, s.alt_msl_m]
            .iter()
            .chain(s.vel_enu_mps.iter())
            .all(|v| v.is_finite());
        if !finite {
            return false;
        }
        let origin = self.origin;
        let Some(d) = self.drones.iter_mut().find(|d| d.cfg.id == drone_id) else {
            return false;
        };
        let (e, n) = geo::to_enu(
            LatLon {
                lat: origin.lat,
                lon: origin.lon,
            },
            LatLon {
                lat: s.lat,
                lon: s.lon,
            },
        );
        d.external = Some(External {
            t_s: s.t_s,
            pos: [e, n, s.alt_msl_m - origin.alt_m],
            vel: s.vel_enu_mps,
            airborne: s.airborne,
        });
        true
    }

    /// Return drone `drone_id` to its scenario waypoints. Returns `false` if there is
    /// no such drone.
    pub fn clear_drone_state(&mut self, drone_id: &str) -> bool {
        match self.drones.iter_mut().find(|d| d.cfg.id == drone_id) {
            Some(d) => {
                d.external = None;
                true
            }
            None => false,
        }
    }

    /// Node ids under which ground control stations publish, in scenario order.
    pub fn gcs_node_ids(&self) -> Vec<NodeId> {
        self.ext.gcs_nodes()
    }

    /// Ground truth of every friendly link at the current simulation time: true
    /// dominant cause, SINR components and per-source shares.
    pub fn link_truth(&self) -> Vec<LinkTruth> {
        let t = self.now_ms as f64 / 1000.0;
        let drones = &self.drones;
        self.ext.link_truth(
            &|di, t| (drones[di].state(t).0, drones[di].airborne(t)),
            t,
            self.ch.model.as_ref(),
        )
    }

    /// Ground truth of every friendly vehicle's GNSS reception at the current time.
    pub fn gnss_truth(&self) -> Vec<GnssTruth> {
        let t = self.now_ms as f64 / 1000.0;
        let drones = &self.drones;
        self.ext.gnss_truth(
            &|di, t| (drones[di].state(t).0, drones[di].airborne(t)),
            t,
            self.ch.model.as_ref(),
        )
    }

    /// Every `[[interferer]]` with its position and whether it is active now.
    pub fn interferer_truth(&self) -> Vec<InterfererTruth> {
        self.ext.interferer_truth(self.now_ms as f64 / 1000.0)
    }

    /// Total time-averaged interference power (dBm, into a 0 dBi antenna) inside
    /// `band` at a local position, from all `[[interferer]]` sources active now.
    /// Returns [`crate::link::NO_INTERFERENCE_DBM`] when there is none.
    pub fn interference_dbm_at(
        &self,
        band: BandName,
        east_m: f64,
        north_m: f64,
        alt_m: f64,
    ) -> f64 {
        self.ext.interference_dbm_at(
            band,
            [east_m, north_m, alt_m],
            self.now_ms as f64 / 1000.0,
            self.ch.model.as_ref(),
        )
    }

    /// Fill a grid with [`Self::interference_dbm_at`] values (for a heatmap layer).
    pub fn interference_grid(&self, band: BandName, g: &GridSpec) -> InterferenceGrid {
        let (rows, cols) = (g.rows.max(1), g.cols.max(1));
        let (de, dn) = (
            (g.east_max_m - g.east_min_m) / cols as f64,
            (g.north_max_m - g.north_min_m) / rows as f64,
        );
        let mut values = Vec::with_capacity(rows * cols);
        let (mut min, mut max) = (f64::INFINITY, f64::NEG_INFINITY);
        for r in 0..rows {
            for c in 0..cols {
                let v = self.interference_dbm_at(
                    band,
                    g.east_min_m + (c as f64 + 0.5) * de,
                    g.north_min_m + (r as f64 + 0.5) * dn,
                    g.alt_m,
                );
                min = min.min(v);
                max = max.max(v);
                values.push(v);
            }
        }
        let o = LatLon {
            lat: self.origin.lat,
            lon: self.origin.lon,
        };
        let sw = geo::from_enu(o, g.east_min_m, g.north_min_m);
        let ne = geo::from_enu(o, g.east_max_m, g.north_max_m);
        InterferenceGrid {
            band,
            t_ms: self.now_ms,
            unit: "dBm".into(),
            sw: (sw.lat, sw.lon),
            ne: (ne.lat, ne.lon),
            rows,
            cols,
            min,
            max,
            values,
            nodata: crate::link::NO_INTERFERENCE_DBM,
        }
    }

    /// Current simulation time (ms since t = 0).
    pub fn now_ms(&self) -> u64 {
        self.now_ms
    }
    /// Fixed step (ms).
    pub fn dt_ms(&self) -> u64 {
        self.dt_ms
    }
    /// Scenario duration (ms).
    pub fn duration_ms(&self) -> u64 {
        self.end_ms
    }
    pub fn is_finished(&self) -> bool {
        self.now_ms >= self.end_ms
    }
    /// Node ids in scenario order.
    pub fn node_ids(&self) -> Vec<NodeId> {
        self.nodes.iter().map(|n| n.id).collect()
    }

    /// Ground-truth drone positions at the current simulation time.
    pub fn drone_truth(&self) -> Vec<DroneTruth> {
        let t = self.now_ms as f64 / 1000.0;
        self.drones
            .iter()
            .map(|d| DroneTruth {
                id: d.cfg.id.clone(),
                uas_id: d.cfg.uas_id.clone(),
                remote_id: d.cfg.remote_id,
                airborne: d.airborne(t),
                position: self_geopoint(self.origin, d.state(t).0),
            })
            .collect()
    }

    /// Advance one step, emitting events whose time falls in `[now, now + dt)`.
    /// Returns `false` (and emits nothing) once the scenario has ended.
    pub fn step<S: EventSink + ?Sized>(&mut self, sink: &mut S) -> bool {
        if self.is_finished() {
            return false;
        }
        let t0 = self.now_ms;
        let t1 = (t0 + self.dt_ms).min(self.end_ms);

        self.rid_broadcasts(t1);
        while self.next_rf_ms < t1 {
            let t = self.next_rf_ms;
            self.rf_reports(t);
            self.next_rf_ms += self.rf_ms;
        }
        while self.next_chstats_ms < t1 {
            let t = self.next_chstats_ms;
            self.channel_stats(t);
            self.next_chstats_ms += self.chstats_ms;
        }
        self.floor_rises(t1);
        while self.next_health_ms < t1 {
            let t = self.next_health_ms;
            self.health(t);
            self.next_health_ms += self.health_ms;
        }

        {
            let drones = &self.drones;
            self.ext.step(
                t0,
                t1,
                &|di, t| (drones[di].state(t).0, drones[di].airborne(t)),
                self.ch.model.as_ref(),
                &mut self.pending,
            );
        }

        let mut batch = std::mem::take(&mut self.pending);
        batch.sort_by_key(|(t, _, _)| *t); // stable: ties keep generation order
        for (t, src, ev) in batch {
            match src {
                Src::Node(node) => {
                    let ts = self.timestamp(node, t);
                    sink.emit(self.nodes[node].id, ts, ev);
                }
                // A ground control station reports on true simulation time.
                Src::Gcs(g) => {
                    let ts = Timestamp {
                        unix_ns: self
                            .start_unix_ns
                            .saturating_add(t.saturating_mul(1_000_000)),
                        quality: TimeQuality::Ntp,
                    };
                    sink.emit(self.ext.gcs_node(g), ts, ev);
                }
            }
        }
        self.now_ms = t1;
        true
    }

    /// Run to the end of the scenario (fast-forward).
    pub fn run<S: EventSink + ?Sized>(&mut self, sink: &mut S) {
        while self.step(sink) {}
    }

    /// Node-local timestamp for true simulation time `t_ms`, with injected clock errors.
    fn timestamp(&self, node: usize, t_ms: u64) -> Timestamp {
        let c = &self.nodes[node].clock;
        let true_ns = t_ms as i128 * 1_000_000;
        let drift_ns = (true_ns as f64 * c.drift_ppm * 1e-6).round() as i128;
        let offset_ns = (c.offset_ms * 1e6).round() as i128;
        let jumps_ns: i128 = c
            .jumps
            .iter()
            .filter(|j| s_to_ms(j.at_s) <= t_ms)
            .map(|j| (j.step_ms * 1e6).round() as i128)
            .sum();
        let ns = self.start_unix_ns as i128 + true_ns + drift_ns + offset_ns + jumps_ns;
        Timestamp {
            unix_ns: ns.clamp(0, u64::MAX as i128) as u64,
            quality: match c.quality {
                ClockQuality::Pps => TimeQuality::Pps,
                ClockQuality::Ntp => TimeQuality::Ntp,
                ClockQuality::Free => TimeQuality::Free,
            },
        }
    }

    fn rid_broadcasts(&mut self, t1: u64) {
        for di in 0..self.drones.len() {
            if !self.drones[di].cfg.remote_id {
                continue;
            }
            while self.drones[di].next_rid_ms < t1 {
                let t_ms = self.drones[di].next_rid_ms;
                let t = t_ms as f64 / 1000.0;
                if self.drones[di].airborne(t) {
                    self.rid_broadcast(di, t_ms);
                }
                let jitter = self.ch.rng.range(-RID_JITTER_MS, RID_JITTER_MS);
                let d = &mut self.drones[di];
                d.next_rid_ms = t_ms + (d.rid_period_ms + jitter).max(1.0).round() as u64;
            }
        }
    }

    fn rid_broadcast(&mut self, di: usize, t_ms: u64) {
        let t = t_ms as f64 / 1000.0;
        let (p, v) = self.drones[di].state(t);
        // One GNSS fix per broadcast, shared by every receiver.
        let reported = [
            p[0] + self.ch.rng.normal() * RID_GNSS_SIGMA_M,
            p[1] + self.ch.rng.normal() * RID_GNSS_SIGMA_M,
            p[2],
        ];
        let d = &self.drones[di];
        let (transport, f_hz, default_eirp, coding_gain) = match d.cfg.rid.transport {
            RidTransportCfg::BleLegacy => (RidTransport::BleLegacy, 2.44e9, 8.0, 0.0),
            RidTransportCfg::BleLongRange => (RidTransport::BleLongRange, 2.44e9, 8.0, 8.0),
            RidTransportCfg::WifiBeacon => (RidTransport::WifiBeacon, 2.437e9, 18.0, 0.0),
            RidTransportCfg::WifiNan => (RidTransport::WifiNan, 2.437e9, 18.0, 0.0),
        };
        let eirp = d.cfg.rid.eirp_dbm.unwrap_or(default_eirp);
        let hspeed = (v[0] * v[0] + v[1] * v[1]).sqrt();
        let track = if hspeed > 0.05 {
            v[0].atan2(v[1]).to_degrees().rem_euclid(360.0)
        } else {
            0.0
        };
        let obs_template = RidObs {
            transport,
            rssi_dbm: 0,
            channel: 0,
            uas_id_type: match d.cfg.uas_id_type {
                UasIdTypeCfg::SerialNumber => UasIdType::SerialNumber,
                UasIdTypeCfg::CaaRegistration => UasIdType::CaaRegistration,
                UasIdTypeCfg::UtmAssigned => UasIdType::UtmAssigned,
                UasIdTypeCfg::SpecificSession => UasIdType::SpecificSession,
            },
            uas_id: d.uas_id.clone(),
            ua_position: Some(self_geopoint(self.origin, reported)),
            speed_cms: Some((hspeed * 100.0).round().clamp(0.0, u16::MAX as f64) as u16),
            track_cdeg: Some(((track * 100.0).round() as u16) % 36_000),
            vertical_speed_cms: Some(clamp_i16(v[2] * 100.0)),
            operator_id: d.operator_id.clone().map(PersonalInfo::new),
            operator_position: d.operator_pos.map(PersonalInfo::new),
        };
        for ni in 0..self.nodes.len() {
            let n = &self.nodes[ni];
            if !n.remote_id {
                continue;
            }
            let (npos, sens) = (n.pos, n.rid_sens_dbm);
            let rx = self.ch.rx_dbm(ni, npos, LinkKey::Rid(di), p, f_hz, eirp, t);
            let pd = radio::detection_probability(rx + coding_gain - sens);
            if self.ch.rng.chance(pd) {
                let channel = match transport {
                    RidTransport::BleLegacy | RidTransport::BleLongRange => {
                        37 + (self.ch.rng.next_u64() % 3) as u8
                    }
                    RidTransport::WifiBeacon | RidTransport::WifiNan => 6,
                };
                let mut obs = obs_template.clone();
                obs.rssi_dbm = clamp_i8(rx);
                obs.channel = channel;
                self.pending
                    .push((t_ms, Src::Node(ni), Event::RidObservation(obs)));
            }
        }
    }

    /// Combined interference rise (dB) on `band` at node `ni`, time `t_ms`.
    fn floor_rise_db(&self, ni: usize, band: BandName, t_ms: u64) -> f64 {
        let lin: f64 = self
            .intf
            .iter()
            .filter(|e| {
                e.band == band && (e.start_ms..e.end_ms).contains(&t_ms) && e.nodes.contains(&ni)
            })
            .map(|e| 10f64.powf(e.delta_db / 10.0) - 1.0)
            .sum();
        10.0 * (1.0 + lin).log10()
    }

    #[allow(clippy::too_many_arguments)]
    fn sdr_detect(
        &mut self,
        t_ms: u64,
        key: LinkKey,
        band: BandName,
        tx: Vec3,
        f_hz: f64,
        bw_hz: f64,
        eirp: f64,
        shape: DetShape,
    ) {
        let t = t_ms as f64 / 1000.0;
        for ni in 0..self.nodes.len() {
            if !self.nodes[ni].sees(band) {
                continue;
            }
            let (npos, nf) = (self.nodes[ni].pos, self.nodes[ni].nf_db);
            let mut noise = radio::noise_floor_dbm(bw_hz, nf) + self.floor_rise_db(ni, band, t_ms);
            // Positioned interference sources raise the floor by their in-channel power.
            let extra_mw =
                self.ext
                    .node_interference_mw(ni, band, f_hz, bw_hz, t, self.ch.model.as_ref());
            if extra_mw > 0.0 {
                noise = 10.0 * (10f64.powf(noise / 10.0) + extra_mw).log10();
            }
            let rx = self.ch.rx_dbm(ni, npos, key, tx, f_hz, eirp, t);
            let snr = rx - noise;
            if !self
                .ch
                .rng
                .chance(radio::detection_probability(snr - SDR_SNR_50_DB))
            {
                continue;
            }
            // Stand-in for the classifier: confidence grows with SNR.
            let conf = (0.5 + (snr - SDR_SNR_50_DB) / 40.0).clamp(0.5, 0.95);
            let det = Detection {
                band: band.to_wire(),
                center_hz: f_hz.round() as u64,
                bandwidth_hz: bw_hz.round() as u32,
                power_cdb: clamp_i16(rx * 10.0),
                snr_cdb: clamp_i16(snr * 10.0),
                duration_us: shape.duration_us,
                burst_rate_x100: shape.burst_rate_x100,
                hopping: shape.hopping,
                class: shape.class,
                confidence_milli: (conf * 1000.0).round() as u16,
            };
            self.pending
                .push((t_ms, Src::Node(ni), Event::RfDetection(det)));
        }
    }

    fn rf_reports(&mut self, t_ms: u64) {
        let t = t_ms as f64 / 1000.0;
        let window_us = (self.rf_ms * 1000).min(u32::MAX as u64) as u32;
        for di in 0..self.drones.len() {
            let d = &self.drones[di];
            if !d.airborne(t) {
                continue;
            }
            let (p, _) = d.state(t);
            let (ctl, vid) = (d.cfg.rf.control, d.cfg.rf.video);
            if let Some(c) = ctl {
                // TODO(phase1): model the controller uplink at the operator position as a
                // separate emitter; today the drone's telemetry downlink stands for the link.
                let shape = if c.hopping {
                    DetShape {
                        duration_us: (c.dwell_ms * 1000.0).round() as u32,
                        burst_rate_x100: (c.hop_rate_hz * 100.0).round().clamp(0.0, u16::MAX as f64)
                            as u16,
                        hopping: true,
                        class: EmitterClass::DroneControl,
                    }
                } else {
                    DetShape {
                        duration_us: window_us,
                        burst_rate_x100: 100,
                        hopping: false,
                        class: EmitterClass::DroneControl,
                    }
                };
                let f = c.center_hz.unwrap_or(c.band.center_hz());
                self.sdr_detect(
                    t_ms,
                    LinkKey::Control(di),
                    c.band,
                    p,
                    f,
                    c.bandwidth_hz,
                    c.eirp_dbm,
                    shape,
                );
            }
            if let Some(v) = vid {
                let shape = DetShape {
                    duration_us: window_us,
                    burst_rate_x100: 100,
                    hopping: false,
                    class: EmitterClass::DroneVideo,
                };
                let f = v.center_hz.unwrap_or(v.band.center_hz());
                self.sdr_detect(
                    t_ms,
                    LinkKey::Video(di),
                    v.band,
                    p,
                    f,
                    v.bandwidth_hz,
                    v.eirp_dbm,
                    shape,
                );
            }
        }
        // PTT activity: metadata only (presence, frequency, power). Never demodulated (R1/R6).
        for pi in 0..self.ptts.len() {
            let r = &self.ptts[pi];
            if !r.windows.iter().any(|&(a, b)| t >= a && t < b) {
                continue;
            }
            let (pos, f, bw, eirp) = (r.pos, r.freq_hz, r.bw_hz, r.eirp_dbm);
            let shape = DetShape {
                duration_us: window_us,
                burst_rate_x100: 100,
                hopping: false,
                class: EmitterClass::PttRadio,
            };
            self.sdr_detect(
                t_ms,
                LinkKey::Ptt(pi),
                BandName::Uhf,
                pos,
                f,
                bw,
                eirp,
                shape,
            );
        }
        // TODO(phase0 wk5): SDR detections of background Wi-Fi in ism2400 (class Wifi).
    }

    fn channel_stats(&mut self, t_ms: u64) {
        let t = t_ms as f64 / 1000.0;
        let w_s = self.chstats_ms as f64 / 1000.0;
        for ni in 0..self.nodes.len() {
            if !self.nodes[ni].remote_id {
                continue;
            }
            let (npos, sens) = (self.nodes[ni].pos, self.nodes[ni].rid_sens_dbm);
            for ch in COUNTED_CHANNELS {
                let f = 2.412e9 + 5e6 * (ch as f64 - 1.0);
                let (mut frames, mut mgmt, mut rssi_sum, mut rssi_max) =
                    (0u32, 0u32, 0.0f64, f64::NEG_INFINITY);
                for ai in 0..self.aps.len() {
                    let ap = &self.aps[ai];
                    if ap.channel != ch {
                        continue;
                    }
                    let (pos, eirp, br, dr) =
                        (ap.pos, ap.eirp_dbm, ap.beacon_rate_hz, ap.data_rate_hz);
                    let rx = self
                        .ch
                        .rx_dbm(ni, npos, LinkKey::WifiAp(ai), pos, f, eirp, t);
                    let pd = radio::detection_probability(rx - sens);
                    let beacons = self.poisson_like(br * w_s * pd);
                    let data = self.poisson_like(dr * w_s * pd);
                    if beacons + data > 0 {
                        rssi_sum += rx * (beacons + data) as f64;
                        rssi_max = rssi_max.max(rx + self.ch.rng.normal().abs() * 2.0);
                    }
                    frames += beacons + data;
                    mgmt += beacons;
                }
                // TODO(phase0 wk3): Wi-Fi Remote ID beacons also count as mgmt frames on ch 6.
                let (mean, max) = if frames > 0 {
                    (clamp_i8(rssi_sum / frames as f64), clamp_i8(rssi_max))
                } else {
                    (EMPTY_CHANNEL_RSSI_DBM, EMPTY_CHANNEL_RSSI_DBM)
                };
                let ev = ChannelStats {
                    channel: ch,
                    window_ms: self.chstats_ms as u32,
                    frames,
                    mgmt_frames: mgmt,
                    mean_rssi_dbm: mean,
                    max_rssi_dbm: max,
                };
                self.pending
                    .push((t_ms, Src::Node(ni), Event::ChannelStats(ev)));
            }
        }
    }

    /// Normal approximation to a Poisson count with the given mean.
    fn poisson_like(&mut self, mean: f64) -> u32 {
        if mean <= 0.0 {
            return 0;
        }
        (mean + mean.sqrt() * self.ch.rng.normal()).round().max(0.0) as u32
    }

    fn floor_rises(&mut self, t1: u64) {
        for ii in 0..self.intf.len() {
            if self.intf[ii].delta_db < FLOOR_RISE_MIN_DB {
                continue;
            }
            while self.intf[ii].next_report_ms < t1.min(self.intf[ii].end_ms) {
                let e = &self.intf[ii];
                let t_ms = e.next_report_ms;
                let (band, start, affected) = (e.band, e.start_ms, e.nodes.clone());
                for ni in affected {
                    if !self.nodes[ni].sees(band) {
                        continue;
                    }
                    let baseline = radio::noise_floor_dbm(FLOOR_REF_BW_HZ, self.nodes[ni].nf_db);
                    let rise = self.floor_rise_db(ni, band, t_ms) + self.ch.rng.normal() * 0.3;
                    let ev = FloorRise {
                        band: band.to_wire(),
                        baseline_cdb: clamp_i16(baseline * 10.0),
                        current_cdb: clamp_i16((baseline + rise) * 10.0),
                        duration_ms: (t_ms - start).min(u32::MAX as u64) as u32,
                    };
                    self.pending
                        .push((t_ms, Src::Node(ni), Event::FloorRise(ev)));
                }
                self.intf[ii].next_report_ms += FLOOR_RISE_REPORT_MS;
            }
        }
    }

    fn health(&mut self, t_ms: u64) {
        let t = t_ms as f64 / 1000.0;
        for ni in 0..self.nodes.len() {
            let n = &self.nodes[ni];
            let (boot, rid) = (n.boot_offset_s, n.remote_id);
            let temp = 3500.0 + 300.0 * (t / 600.0).sin() + 50.0 * self.ch.rng.normal();
            let heap = if rid {
                Some(180_000 - (self.ch.rng.uniform() * 4096.0) as u32)
            } else {
                None
            };
            let ev = Health {
                uptime_s: boot.saturating_add((t_ms / 1000) as u32),
                temp_cdeg: Some(clamp_i16(temp)),
                free_heap: heap,
                dropped_events: 0,
                fw_version: hstr(SIM_FW_VERSION),
            };
            self.pending.push((t_ms, Src::Node(ni), Event::Health(ev)));
        }
    }
}

#[derive(Clone, Copy)]
struct DetShape {
    duration_us: u32,
    burst_rate_x100: u16,
    hopping: bool,
    class: EmitterClass,
}

/// Local (east, north, up) to wire `GeoPoint` (HAE = origin ground + up).
pub(crate) fn self_geopoint(origin: Origin, p: Vec3) -> GeoPoint {
    let ll = geo::from_enu(
        LatLon {
            lat: origin.lat,
            lon: origin.lon,
        },
        p[0],
        p[1],
    );
    GeoPoint {
        lat_e7: (ll.lat * 1e7).round() as i32,
        lon_e7: (ll.lon * 1e7).round() as i32,
        alt_dm: Some(((origin.alt_m + p[2]) * 10.0).round() as i32),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn flight_path_linear_and_hover() {
        let p = FlightPath::new(
            &[([0.0, 0.0, 10.0], None), ([100.0, 0.0, 10.0], Some(10.0))],
            false,
        );
        assert_eq!(p.total_s, 10.0);
        let (pos, vel) = p.state(5.0);
        assert!((pos[0] - 50.0).abs() < 1e-9 && (vel[0] - 10.0).abs() < 1e-9);
        let (pos, vel) = p.state(100.0);
        assert_eq!(pos, [100.0, 0.0, 10.0]);
        assert_eq!(vel, [0.0; 3]);
    }

    #[test]
    fn flight_path_loops() {
        let p = FlightPath::new(
            &[
                ([0.0, 0.0, 0.0], Some(10.0)),
                ([100.0, 0.0, 0.0], Some(10.0)),
            ],
            true,
        );
        assert_eq!(p.total_s, 20.0);
        let (pos, vel) = p.state(25.0); // 5 s into the second lap
        assert!((pos[0] - 50.0).abs() < 1e-9 && vel[0] > 0.0);
        let (pos, vel) = p.state(15.0); // on the closing leg
        assert!((pos[0] - 50.0).abs() < 1e-9 && vel[0] < 0.0);
    }

    #[test]
    fn path_stays_in_bounding_box() {
        let pts = [
            ([0.0, 0.0, 30.0], Some(5.0)),
            ([300.0, 50.0, 60.0], Some(7.0)),
            ([-100.0, 200.0, 40.0], Some(12.0)),
        ];
        let p = FlightPath::new(&pts, true);
        for i in 0..2000 {
            let (pos, _) = p.state(i as f64 * 0.37);
            assert!((-100.0..=300.0).contains(&pos[0]));
            assert!((0.0..=200.0).contains(&pos[1]));
            assert!((30.0..=60.0).contains(&pos[2]));
        }
    }
}
