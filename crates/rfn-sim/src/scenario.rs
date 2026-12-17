//! Scenario file format (TOML) and validation.
//!
//! A scenario describes a site, a fleet of sensor nodes, drones with flight paths and
//! RF emitter profiles, background emitters, and interference events. See
//! `scenarios/*.toml` in the repo root for annotated examples.
//!
//! Positions can be given either as WGS-84 `lat`/`lon` or as local `east_m`/`north_m`
//! offsets from the site origin; `alt_m` is height above the site origin's ground.

use std::collections::BTreeSet;
use std::fmt;
use std::path::Path;

use serde::Deserialize;

use crate::geo::{self, LatLon};

/// Default scenario epoch: 2027-01-01T00:00:00Z. Fixed so runs are reproducible.
pub const DEFAULT_START_UNIX_S: u64 = 1_798_761_600;

/// Top-level scenario.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Scenario {
    pub scenario: ScenarioMeta,
    pub site: Site,
    #[serde(default, rename = "node")]
    pub nodes: Vec<NodeCfg>,
    #[serde(default, rename = "drone")]
    pub drones: Vec<DroneCfg>,
    #[serde(default, rename = "wifi_ap")]
    pub wifi_aps: Vec<WifiApCfg>,
    #[serde(default, rename = "ptt_radio")]
    pub ptt_radios: Vec<PttRadioCfg>,
    #[serde(default, rename = "interference")]
    pub interference: Vec<InterferenceCfg>,
}

/// `[scenario]`: run parameters.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ScenarioMeta {
    pub name: String,
    pub duration_s: f64,
    pub seed: u64,
    /// Fixed simulation step in milliseconds.
    #[serde(default = "d_dt_ms")]
    pub dt_ms: u32,
    /// Wall-clock epoch of simulation time zero (Unix seconds).
    #[serde(default = "d_start")]
    pub start_unix_s: u64,
    /// Node health report period.
    #[serde(default = "d_health")]
    pub health_interval_s: f64,
    /// ESP32 2.4 GHz channel counter window.
    #[serde(default = "d_chstats")]
    pub channel_stats_interval_s: f64,
    /// SDR detection report period per emitter.
    #[serde(default = "d_rf_report")]
    pub rf_report_interval_s: f64,
}

/// `[site]`.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Site {
    pub name: String,
    pub origin: Origin,
    #[serde(default)]
    pub propagation: Propagation,
}

/// Site origin (WGS-84). `alt_m` is ground height above the ellipsoid.
#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Origin {
    pub lat: f64,
    pub lon: f64,
    #[serde(default)]
    pub alt_m: f64,
}

/// Log-distance path loss with log-normal shadowing.
#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Propagation {
    /// Path-loss exponent n (2 = free space, 2.5-3.5 suburban/urban).
    #[serde(default = "d_exponent")]
    pub exponent: f64,
    /// Shadowing standard deviation (dB).
    #[serde(default = "d_shadow_sigma")]
    pub shadowing_sigma_db: f64,
    /// Shadowing time correlation (AR(1) time constant, s).
    #[serde(default = "d_shadow_tau")]
    pub shadowing_tau_s: f64,
}

impl Default for Propagation {
    fn default() -> Self {
        Self {
            exponent: d_exponent(),
            shadowing_sigma_db: d_shadow_sigma(),
            shadowing_tau_s: d_shadow_tau(),
        }
    }
}

/// A position: either `lat`+`lon` or `east_m`+`north_m`, plus `alt_m`.
#[derive(Clone, Copy, Debug, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Position {
    pub lat: Option<f64>,
    pub lon: Option<f64>,
    pub east_m: Option<f64>,
    pub north_m: Option<f64>,
    #[serde(default)]
    pub alt_m: f64,
}

/// Sensor bands a node's SDR can observe.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum BandName {
    /// 902-928 MHz ISM (drone control links).
    Ism900,
    /// 2400-2483.5 MHz ISM.
    Ism2400,
    /// 5725-5850 MHz ISM (drone video).
    Ism5800,
    /// GNSS L1 (1575.42 MHz) noise floor.
    GnssL1,
    /// UHF land-mobile (PTT activity metadata only; never demodulated, R1/R6).
    Uhf,
}

impl BandName {
    /// (low, high) edges in Hz.
    pub fn edges_hz(self) -> (f64, f64) {
        match self {
            BandName::Ism900 => (902e6, 928e6),
            BandName::Ism2400 => (2400e6, 2483.5e6),
            BandName::Ism5800 => (5725e6, 5850e6),
            BandName::GnssL1 => (1574.397e6, 1576.443e6),
            BandName::Uhf => (406e6, 512e6),
        }
    }
    pub fn center_hz(self) -> f64 {
        let (lo, hi) = self.edges_hz();
        (lo + hi) / 2.0
    }
    pub fn to_wire(self) -> rfn_types::Band {
        match self {
            BandName::Ism900 => rfn_types::Band::Ism900,
            BandName::Ism2400 => rfn_types::Band::Ism2400,
            BandName::Ism5800 => rfn_types::Band::Ism5800,
            BandName::GnssL1 => rfn_types::Band::GnssL1,
            BandName::Uhf => rfn_types::Band::Other,
        }
    }
}

/// Clock quality as configured.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ClockQuality {
    Pps,
    #[default]
    Ntp,
    Free,
}

/// `[[node]]`: a simulated sensor node.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct NodeCfg {
    /// 16-byte node id as 32 hex characters.
    pub id: String,
    #[serde(default)]
    pub name: Option<String>,
    pub position: Position,
    #[serde(default)]
    pub sensors: Sensors,
    #[serde(default)]
    pub clock: ClockCfg,
}

/// Which sensors a node has.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Sensors {
    /// ESP32 Remote ID receiver (BLE + Wi-Fi) and 2.4 GHz channel counters.
    #[serde(default)]
    pub remote_id: bool,
    /// SDR bands observed by this node's hub.
    #[serde(default)]
    pub sdr_bands: Vec<BandName>,
    /// Remote ID receiver sensitivity (dBm) at 50% decode probability.
    #[serde(default = "d_rid_sens")]
    pub rid_sensitivity_dbm: f64,
    /// SDR noise figure (dB).
    #[serde(default = "d_nf")]
    pub sdr_noise_figure_db: f64,
}

impl Default for Sensors {
    fn default() -> Self {
        Self {
            remote_id: false,
            sdr_bands: Vec::new(),
            rid_sensitivity_dbm: d_rid_sens(),
            sdr_noise_figure_db: d_nf(),
        }
    }
}

/// Injected clock imperfections for a node.
#[derive(Clone, Debug, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ClockCfg {
    #[serde(default)]
    pub quality: ClockQuality,
    /// Constant offset (ms) added to every timestamp.
    #[serde(default)]
    pub offset_ms: f64,
    /// Frequency error in parts per million.
    #[serde(default)]
    pub drift_ppm: f64,
    /// Step changes of the clock at given simulation times.
    #[serde(default)]
    pub jumps: Vec<ClockJump>,
}

#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ClockJump {
    pub at_s: f64,
    pub step_ms: f64,
}

/// Remote ID transport, as configured.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RidTransportCfg {
    #[default]
    BleLegacy,
    BleLongRange,
    WifiBeacon,
    WifiNan,
}

/// UAS ID type, as configured.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum UasIdTypeCfg {
    #[default]
    SerialNumber,
    CaaRegistration,
    UtmAssigned,
    SpecificSession,
}

/// Remote ID broadcast parameters.
#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RidCfg {
    #[serde(default)]
    pub transport: RidTransportCfg,
    /// Observation rate (message packs per second).
    #[serde(default = "d_rid_rate")]
    pub rate_hz: f64,
    /// EIRP (dBm). Defaults per transport when omitted.
    #[serde(default)]
    pub eirp_dbm: Option<f64>,
}

impl Default for RidCfg {
    fn default() -> Self {
        Self {
            transport: RidTransportCfg::default(),
            rate_hz: d_rid_rate(),
            eirp_dbm: None,
        }
    }
}

/// A waypoint. The drone flies to it at `speed_mps`.
#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Waypoint {
    pub lat: Option<f64>,
    pub lon: Option<f64>,
    pub east_m: Option<f64>,
    pub north_m: Option<f64>,
    #[serde(default)]
    pub alt_m: f64,
    /// Speed used to reach this waypoint from the previous one (ignored on the first).
    pub speed_mps: Option<f64>,
}

impl Waypoint {
    pub fn position(&self) -> Position {
        Position {
            lat: self.lat,
            lon: self.lon,
            east_m: self.east_m,
            north_m: self.north_m,
            alt_m: self.alt_m,
        }
    }
}

/// Control link (controller <-> drone).
#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ControlLinkCfg {
    pub band: BandName,
    #[serde(default = "d_true")]
    pub hopping: bool,
    /// Per-hop (or channel) bandwidth.
    #[serde(default = "d_ctl_bw")]
    pub bandwidth_hz: f64,
    #[serde(default = "d_hop_rate")]
    pub hop_rate_hz: f64,
    #[serde(default = "d_dwell")]
    pub dwell_ms: f64,
    #[serde(default)]
    pub center_hz: Option<f64>,
    #[serde(default = "d_ctl_eirp")]
    pub eirp_dbm: f64,
}

/// Video downlink.
#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct VideoLinkCfg {
    pub band: BandName,
    #[serde(default = "d_vid_bw")]
    pub bandwidth_hz: f64,
    #[serde(default)]
    pub center_hz: Option<f64>,
    #[serde(default = "d_vid_eirp")]
    pub eirp_dbm: f64,
}

/// RF emitter profile of a drone.
#[derive(Clone, Copy, Debug, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RfProfile {
    pub control: Option<ControlLinkCfg>,
    pub video: Option<VideoLinkCfg>,
}

/// `[[drone]]`.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DroneCfg {
    pub id: String,
    /// UAS ID as broadcast (serial number or session id), <= 20 ASCII characters.
    pub uas_id: String,
    #[serde(default)]
    pub uas_id_type: UasIdTypeCfg,
    /// Whether the drone broadcasts Remote ID.
    pub remote_id: bool,
    #[serde(default)]
    pub rid: RidCfg,
    /// Operator ID (personal information, R5). <= 20 ASCII characters.
    #[serde(default)]
    pub operator_id: Option<String>,
    /// Operator / controller position (personal information, R5).
    #[serde(default)]
    pub operator_position: Option<Position>,
    /// Take-off time; no emissions before.
    #[serde(default)]
    pub start_s: f64,
    /// Fly the waypoint list in a loop.
    #[serde(default)]
    pub loop_path: bool,
    /// Power off (stop all emissions) after the last waypoint instead of hovering there.
    #[serde(default)]
    pub power_off_at_end: bool,
    pub waypoints: Vec<Waypoint>,
    #[serde(default)]
    pub rf: RfProfile,
}

/// `[[wifi_ap]]`: background Wi-Fi access point (counters only, R1).
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WifiApCfg {
    pub id: String,
    pub position: Position,
    pub channel: u8,
    #[serde(default = "d_ap_eirp")]
    pub eirp_dbm: f64,
    #[serde(default = "d_beacon_rate")]
    pub beacon_rate_hz: f64,
    #[serde(default = "d_data_rate")]
    pub data_frames_per_s: f64,
}

/// `[[ptt_radio]]`: land-mobile radio activity (metadata only; R1/R6).
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PttRadioCfg {
    pub id: String,
    pub position: Position,
    #[serde(default = "d_ptt_freq")]
    pub freq_hz: f64,
    #[serde(default = "d_ptt_bw")]
    pub bandwidth_hz: f64,
    #[serde(default = "d_ptt_eirp")]
    pub eirp_dbm: f64,
    #[serde(default)]
    pub active: Vec<Window>,
}

#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Window {
    pub start_s: f64,
    pub end_s: f64,
}

/// `[[interference]]`: noise-floor rise in a band.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct InterferenceCfg {
    pub band: BandName,
    pub start_s: f64,
    pub duration_s: f64,
    pub delta_db: f64,
    /// Affected node ids; all nodes observing the band when omitted.
    #[serde(default)]
    pub nodes: Option<Vec<String>>,
}

fn d_dt_ms() -> u32 {
    100
}
fn d_start() -> u64 {
    DEFAULT_START_UNIX_S
}
fn d_health() -> f64 {
    30.0
}
fn d_chstats() -> f64 {
    10.0
}
fn d_rf_report() -> f64 {
    1.0
}
fn d_exponent() -> f64 {
    2.4
}
fn d_shadow_sigma() -> f64 {
    4.0
}
fn d_shadow_tau() -> f64 {
    10.0
}
fn d_rid_sens() -> f64 {
    -95.0
}
fn d_nf() -> f64 {
    6.0
}
fn d_rid_rate() -> f64 {
    1.0
}
fn d_true() -> bool {
    true
}
fn d_ctl_bw() -> f64 {
    1.0e6
}
fn d_hop_rate() -> f64 {
    100.0
}
fn d_dwell() -> f64 {
    1.4
}
fn d_ctl_eirp() -> f64 {
    20.0
}
fn d_vid_bw() -> f64 {
    10.0e6
}
fn d_vid_eirp() -> f64 {
    25.0
}
fn d_ap_eirp() -> f64 {
    20.0
}
fn d_beacon_rate() -> f64 {
    9.77
}
fn d_data_rate() -> f64 {
    20.0
}
fn d_ptt_freq() -> f64 {
    450.0e6
}
fn d_ptt_bw() -> f64 {
    12.5e3
}
fn d_ptt_eirp() -> f64 {
    37.0
}

/// One validation problem, with a path into the scenario (e.g. `drone[1].waypoints[0]`).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Issue {
    pub path: String,
    pub message: String,
}

impl fmt::Display for Issue {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}: {}", self.path, self.message)
    }
}

/// Errors from loading or validating a scenario.
#[derive(Debug, thiserror::Error)]
pub enum ScenarioError {
    #[error("cannot read {path}: {source}")]
    Io {
        path: String,
        source: std::io::Error,
    },
    #[error("TOML parse error: {0}")]
    Parse(String),
    #[error("scenario is invalid ({} problem(s)):\n{}", .0.len(), list(.0))]
    Invalid(Vec<Issue>),
}

fn list(issues: &[Issue]) -> String {
    issues
        .iter()
        .map(|i| format!("  - {i}"))
        .collect::<Vec<_>>()
        .join("\n")
}

/// Max distance of anything from the site origin; catches swapped lat/lon and typos.
pub const MAX_SITE_RADIUS_M: f64 = 100_000.0;

impl Scenario {
    /// Parse and validate a scenario from TOML text.
    pub fn from_toml_str(s: &str) -> Result<Self, ScenarioError> {
        let sc: Scenario = toml::from_str(s).map_err(|e| ScenarioError::Parse(e.to_string()))?;
        sc.validate()?;
        Ok(sc)
    }

    /// Load, parse and validate a scenario file.
    pub fn load(path: impl AsRef<Path>) -> Result<Self, ScenarioError> {
        let p = path.as_ref();
        let text = std::fs::read_to_string(p).map_err(|source| ScenarioError::Io {
            path: p.display().to_string(),
            source,
        })?;
        Self::from_toml_str(&text)
    }

    /// Non-fatal observations (e.g. an interference band that no node observes).
    pub fn warnings(&self) -> Vec<Issue> {
        let mut w = Vec::new();
        for (i, ev) in self.interference.iter().enumerate() {
            let sensed = self
                .nodes
                .iter()
                .any(|n| n.sensors.sdr_bands.contains(&ev.band));
            if !sensed {
                w.push(issue(
                    format!("interference[{i}]"),
                    format!(
                        "no node observes band {:?}; it will produce no events",
                        ev.band
                    ),
                ));
            }
        }
        for (i, d) in self.drones.iter().enumerate() {
            if !d.remote_id && d.rf.control.is_none() && d.rf.video.is_none() {
                w.push(issue(
                    format!("drone[{i}] ({})", d.id),
                    "no Remote ID and no RF profile: the drone is invisible".into(),
                ));
            }
        }
        if !self.nodes.iter().any(|n| n.sensors.remote_id)
            && self.drones.iter().any(|d| d.remote_id)
        {
            w.push(issue(
                "node".into(),
                "no node has a Remote ID receiver (sensors.remote_id = true)".into(),
            ));
        }
        w
    }

    /// Check semantic constraints. Returns all problems found, not just the first.
    pub fn validate(&self) -> Result<(), ScenarioError> {
        let mut v = Vec::new();
        let m = &self.scenario;
        if m.name.trim().is_empty() {
            v.push(issue("scenario.name".into(), "must not be empty".into()));
        }
        if !(m.duration_s.is_finite() && m.duration_s > 0.0) {
            v.push(issue(
                "scenario.duration_s".into(),
                format!("must be > 0 (got {})", m.duration_s),
            ));
        }
        if m.dt_ms == 0 || m.dt_ms > 1000 {
            v.push(issue(
                "scenario.dt_ms".into(),
                format!("must be in 1..=1000 (got {})", m.dt_ms),
            ));
        }
        for (name, val) in [
            ("health_interval_s", m.health_interval_s),
            ("channel_stats_interval_s", m.channel_stats_interval_s),
            ("rf_report_interval_s", m.rf_report_interval_s),
        ] {
            if !(val.is_finite() && val >= 0.1) {
                v.push(issue(
                    format!("scenario.{name}"),
                    format!("must be >= 0.1 s (got {val})"),
                ));
            }
        }
        let o = self.site.origin;
        if !(-90.0..=90.0).contains(&o.lat) || !(-180.0..=180.0).contains(&o.lon) {
            v.push(issue(
                "site.origin".into(),
                format!(
                    "lat must be in [-90, 90] and lon in [-180, 180] (got {}, {})",
                    o.lat, o.lon
                ),
            ));
        }
        let p = self.site.propagation;
        if !(1.5..=6.0).contains(&p.exponent) {
            v.push(issue(
                "site.propagation.exponent".into(),
                format!("must be in [1.5, 6] (got {})", p.exponent),
            ));
        }
        if !(0.0..=20.0).contains(&p.shadowing_sigma_db) {
            v.push(issue(
                "site.propagation.shadowing_sigma_db".into(),
                format!("must be in [0, 20] (got {})", p.shadowing_sigma_db),
            ));
        }
        if !positive(p.shadowing_tau_s) {
            v.push(issue(
                "site.propagation.shadowing_tau_s".into(),
                "must be > 0".into(),
            ));
        }

        if self.nodes.is_empty() {
            v.push(issue(
                "node".into(),
                "at least one [[node]] is required".into(),
            ));
        }
        let mut node_ids = BTreeSet::new();
        for (i, n) in self.nodes.iter().enumerate() {
            let path = format!("node[{i}]");
            match parse_node_id(&n.id) {
                Ok(id) => {
                    if !node_ids.insert(id) {
                        v.push(issue(
                            format!("{path}.id"),
                            format!("duplicate node id {}", n.id),
                        ));
                    }
                }
                Err(e) => v.push(issue(format!("{path}.id"), e)),
            }
            self.check_position(&format!("{path}.position"), &n.position, &mut v);
            if !n.sensors.remote_id && n.sensors.sdr_bands.is_empty() {
                v.push(issue(
                    format!("{path}.sensors"),
                    "node has no sensors: set remote_id = true and/or sdr_bands".into(),
                ));
            }
            let c = &n.clock;
            if !c.drift_ppm.is_finite() || c.drift_ppm.abs() > 1000.0 {
                v.push(issue(
                    format!("{path}.clock.drift_ppm"),
                    format!("must be within +/-1000 ppm (got {})", c.drift_ppm),
                ));
            }
            for (j, jmp) in c.jumps.iter().enumerate() {
                if !non_negative(jmp.at_s) {
                    v.push(issue(
                        format!("{path}.clock.jumps[{j}].at_s"),
                        "must be >= 0".into(),
                    ));
                }
            }
        }

        let mut drone_ids = BTreeSet::new();
        for (i, d) in self.drones.iter().enumerate() {
            let path = format!("drone[{i}]");
            if d.id.is_empty() || !drone_ids.insert(d.id.clone()) {
                v.push(issue(
                    format!("{path}.id"),
                    format!("must be non-empty and unique (got {:?})", d.id),
                ));
            }
            check_ascii20(&format!("{path}.uas_id"), &d.uas_id, &mut v);
            if d.uas_id.is_empty() {
                v.push(issue(format!("{path}.uas_id"), "must not be empty".into()));
            }
            if let Some(op) = &d.operator_id {
                check_ascii20(&format!("{path}.operator_id"), op, &mut v);
            }
            if let Some(op) = &d.operator_position {
                self.check_position(&format!("{path}.operator_position"), op, &mut v);
            }
            if d.remote_id && !(d.rid.rate_hz > 0.0 && d.rid.rate_hz <= 10.0) {
                v.push(issue(
                    format!("{path}.rid.rate_hz"),
                    format!("must be in (0, 10] (got {})", d.rid.rate_hz),
                ));
            }
            if !non_negative(d.start_s) {
                v.push(issue(format!("{path}.start_s"), "must be >= 0".into()));
            }
            if d.waypoints.is_empty() {
                v.push(issue(
                    format!("{path}.waypoints"),
                    "at least one waypoint is required".into(),
                ));
            }
            for (j, w) in d.waypoints.iter().enumerate() {
                let wp = format!("{path}.waypoints[{j}]");
                self.check_position(&wp, &w.position(), &mut v);
                match w.speed_mps {
                    Some(s) if !(s > 0.0 && s <= 100.0) => v.push(issue(
                        format!("{wp}.speed_mps"),
                        format!("must be in (0, 100] m/s (got {s})"),
                    )),
                    None if j > 0 => v.push(issue(
                        format!("{wp}.speed_mps"),
                        "required on every waypoint after the first".into(),
                    )),
                    _ => {}
                }
            }
            if d.loop_path && d.waypoints.len() >= 2 && d.waypoints[0].speed_mps.is_none() {
                v.push(issue(
                    format!("{path}.waypoints[0].speed_mps"),
                    "required when loop_path = true (speed for the closing leg)".into(),
                ));
            }
            if let Some(c) = &d.rf.control {
                check_rf(
                    &format!("{path}.rf.control"),
                    c.band,
                    c.bandwidth_hz,
                    c.center_hz,
                    &mut v,
                );
                if c.hopping && !(c.hop_rate_hz > 0.0 && c.dwell_ms > 0.0) {
                    v.push(issue(
                        format!("{path}.rf.control"),
                        "hop_rate_hz and dwell_ms must be > 0".into(),
                    ));
                }
                if c.hop_rate_hz > 655.0 {
                    v.push(issue(
                        format!("{path}.rf.control.hop_rate_hz"),
                        format!(
                            "must be <= 655 hops/s (wire field burst_rate_x100 is u16), got {}",
                            c.hop_rate_hz
                        ),
                    ));
                }
            }
            if let Some(vl) = &d.rf.video {
                check_rf(
                    &format!("{path}.rf.video"),
                    vl.band,
                    vl.bandwidth_hz,
                    vl.center_hz,
                    &mut v,
                );
            }
        }

        for (i, ap) in self.wifi_aps.iter().enumerate() {
            let path = format!("wifi_ap[{i}]");
            self.check_position(&format!("{path}.position"), &ap.position, &mut v);
            if !(1..=13).contains(&ap.channel) {
                v.push(issue(
                    format!("{path}.channel"),
                    format!("must be a 2.4 GHz channel 1..=13 (got {})", ap.channel),
                ));
            }
            if ap.beacon_rate_hz < 0.0 || ap.data_frames_per_s < 0.0 {
                v.push(issue(path, "frame rates must be >= 0".into()));
            }
        }
        for (i, r) in self.ptt_radios.iter().enumerate() {
            let path = format!("ptt_radio[{i}]");
            self.check_position(&format!("{path}.position"), &r.position, &mut v);
            let (lo, hi) = BandName::Uhf.edges_hz();
            if !(lo..=hi).contains(&r.freq_hz) {
                v.push(issue(
                    format!("{path}.freq_hz"),
                    format!(
                        "must be within the UHF band {lo}..{hi} Hz (got {})",
                        r.freq_hz
                    ),
                ));
            }
            for (j, w) in r.active.iter().enumerate() {
                if !(w.start_s >= 0.0 && w.end_s > w.start_s) {
                    v.push(issue(
                        format!("{path}.active[{j}]"),
                        format!("need 0 <= start_s < end_s (got {}..{})", w.start_s, w.end_s),
                    ));
                }
            }
        }
        for (i, ev) in self.interference.iter().enumerate() {
            let path = format!("interference[{i}]");
            if !(ev.start_s >= 0.0 && ev.duration_s > 0.0) {
                v.push(issue(
                    path.clone(),
                    "need start_s >= 0 and duration_s > 0".into(),
                ));
            }
            if !(ev.delta_db > 0.0 && ev.delta_db <= 80.0) {
                v.push(issue(
                    format!("{path}.delta_db"),
                    format!("must be in (0, 80] dB (got {})", ev.delta_db),
                ));
            }
            if let Some(ns) = &ev.nodes {
                for n in ns {
                    let known = parse_node_id(n)
                        .map(|id| node_ids.contains(&id))
                        .unwrap_or(false);
                    if !known {
                        v.push(issue(
                            format!("{path}.nodes"),
                            format!("unknown node id {n:?}"),
                        ));
                    }
                }
            }
        }

        if v.is_empty() {
            Ok(())
        } else {
            Err(ScenarioError::Invalid(v))
        }
    }

    fn check_position(&self, path: &str, p: &Position, v: &mut Vec<Issue>) {
        match resolve_position(self.site.origin, p) {
            Ok((e, n, _)) => {
                let d = (e * e + n * n).sqrt();
                if d > MAX_SITE_RADIUS_M {
                    v.push(issue(
                        path.into(),
                        format!("is {:.0} km from the site origin (limit {:.0} km); swapped lat/lon or a typo?", d / 1000.0, MAX_SITE_RADIUS_M / 1000.0),
                    ));
                }
            }
            Err(e) => v.push(issue(path.into(), e)),
        }
        if !(-100.0..=10_000.0).contains(&p.alt_m) {
            v.push(issue(
                format!("{path}.alt_m"),
                format!("must be in [-100, 10000] m (got {})", p.alt_m),
            ));
        }
    }
}

/// Convert a configured position to local (east, north, up) metres.
pub fn resolve_position(origin: Origin, p: &Position) -> Result<(f64, f64, f64), String> {
    match (p.lat, p.lon, p.east_m, p.north_m) {
        (Some(lat), Some(lon), None, None) => {
            if !(-90.0..=90.0).contains(&lat) || !(-180.0..=180.0).contains(&lon) {
                return Err(format!(
                    "lat must be in [-90, 90] and lon in [-180, 180] (got {lat}, {lon})"
                ));
            }
            let (e, n) = geo::to_enu(
                LatLon {
                    lat: origin.lat,
                    lon: origin.lon,
                },
                LatLon { lat, lon },
            );
            Ok((e, n, p.alt_m))
        }
        (None, None, Some(e), Some(n)) => Ok((e, n, p.alt_m)),
        (None, None, None, None) => {
            Err("missing coordinates: give lat + lon, or east_m + north_m".into())
        }
        _ => Err("give exactly one of (lat + lon) or (east_m + north_m), not a mix".into()),
    }
}

/// Parse a 32-hex-character node id.
pub fn parse_node_id(s: &str) -> Result<rfn_types::NodeId, String> {
    let s = s.trim();
    if s.len() != 32 {
        return Err(format!(
            "node id must be 32 hex characters (16 bytes), got {} characters: {s:?}",
            s.len()
        ));
    }
    let mut out = [0u8; 16];
    for (i, b) in out.iter_mut().enumerate() {
        *b = u8::from_str_radix(&s[2 * i..2 * i + 2], 16)
            .map_err(|_| format!("node id is not valid hex: {s:?}"))?;
    }
    Ok(rfn_types::NodeId(out))
}

fn check_ascii20(path: &str, s: &str, v: &mut Vec<Issue>) {
    if !s.is_ascii() || s.len() > 20 {
        v.push(issue(
            path.into(),
            format!(
                "must be at most 20 ASCII characters (ASTM F3411), got {:?} ({} bytes)",
                s,
                s.len()
            ),
        ));
    }
}

fn check_rf(path: &str, band: BandName, bw: f64, center: Option<f64>, v: &mut Vec<Issue>) {
    if band == BandName::Uhf {
        v.push(issue(
            format!("{path}.band"),
            "uhf is reserved for PTT radio metadata; use ism900, ism2400 or ism5800".into(),
        ));
    }
    if !(1e3..=100e6).contains(&bw) {
        v.push(issue(
            format!("{path}.bandwidth_hz"),
            format!("must be in [1 kHz, 100 MHz] (got {bw})"),
        ));
    }
    if let Some(c) = center {
        let (lo, hi) = band.edges_hz();
        if !(lo..=hi).contains(&c) {
            v.push(issue(
                format!("{path}.center_hz"),
                format!("{c} Hz is outside band {band:?} ({lo}..{hi} Hz)"),
            ));
        }
    }
}

/// `x > 0`, false for NaN.
fn positive(x: f64) -> bool {
    x > 0.0
}

/// `x >= 0`, false for NaN.
fn non_negative(x: f64) -> bool {
    x >= 0.0
}

fn issue(path: String, message: String) -> Issue {
    Issue { path, message }
}
