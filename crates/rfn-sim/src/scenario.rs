//! Scenario file format (TOML) and validation.
//!
//! A scenario describes a site, a fleet of sensor nodes, drones with flight paths and
//! RF emitter profiles, background emitters, and interference events. For link
//! health it can also hold positioned interference sources (`[[interferer]]`),
//! ground control stations (`[[gcs]]`) and friendly drones with own links
//! (`friendly = true`, `[[drone.link]]`, `antenna_fault`). See
//! `scenarios/*.toml` in the repo root for annotated examples.
//!
//! Positions can be given either as WGS-84 `lat`/`lon` or as local `east_m`/`north_m`
//! offsets from the site origin; `alt_m` is height above the site origin's ground.

use std::collections::BTreeSet;
use std::fmt;
use std::path::Path;

use serde::{Deserialize, Serialize};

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
    /// Positioned interference sources (numeric model only, R11).
    #[serde(default, rename = "interferer")]
    pub interferers: Vec<InterfererCfg>,
    /// Ground control stations of friendly vehicles.
    #[serde(default, rename = "gcs")]
    pub gcs: Vec<GcsCfg>,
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
    /// Reporting window of friendly-vehicle `LinkTelemetry`.
    #[serde(default = "d_link_report")]
    pub link_report_interval_s: f64,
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
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Deserialize, Serialize)]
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
    /// One of the operator's own vehicles: its own-link telemetry and GNSS status
    /// are published by its ground control station (plan 14).
    #[serde(default)]
    pub friendly: bool,
    /// `id` of the `[[gcs]]` this vehicle talks to. Required when `friendly`.
    #[serde(default)]
    pub gcs: Option<String>,
    /// Own radio links of a friendly vehicle (`[[drone.link]]`).
    #[serde(default, rename = "link")]
    pub links: Vec<OwnLinkCfg>,
    /// Windows in which an antenna or feed-line fault subtracts dB from own links.
    #[serde(default)]
    pub antenna_fault: Vec<AntennaFaultCfg>,
    /// Own GNSS receiver parameters (friendly vehicles only).
    #[serde(default)]
    pub gnss: GnssRxCfg,
}

/// Kind of a positioned interference source.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum InterfererKind {
    /// Flat noise over `bandwidth_hz`, always on while active.
    WidebandNoise,
    /// A narrow carrier or narrow modulated signal of `bandwidth_hz`.
    Narrowband,
    /// A narrow signal sweeping `sweep_start_hz..sweep_end_hz` (sawtooth).
    Swept,
    /// Noise over `bandwidth_hz`, on for `pulse_width_ms` every `pulse_period_ms`.
    Pulsed,
    /// Wi-Fi-like traffic occupying its channel for a share `occupancy` of the time.
    CoChannelWifi,
}

/// `[[interferer]]`: a positioned interference source. A numeric model only:
/// nothing is transmitted and no waveform is generated (R4, R11).
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct InterfererCfg {
    pub id: String,
    pub position: Position,
    pub band: BandName,
    pub kind: InterfererKind,
    /// Mean radiated power while on (dBm EIRP).
    pub eirp_dbm: f64,
    /// Occupied bandwidth; for `swept`, the instantaneous bandwidth.
    pub bandwidth_hz: f64,
    /// Centre frequency (band centre when omitted). Not used by `swept`.
    #[serde(default)]
    pub center_hz: Option<f64>,
    /// Active windows; active for the whole run when empty.
    #[serde(default)]
    pub active: Vec<Window>,
    #[serde(default)]
    pub sweep_start_hz: Option<f64>,
    #[serde(default)]
    pub sweep_end_hz: Option<f64>,
    #[serde(default)]
    pub sweep_rate_hz_per_s: Option<f64>,
    #[serde(default)]
    pub pulse_period_ms: Option<f64>,
    /// Give either `pulse_width_ms` or `duty_cycle` for `pulsed`.
    #[serde(default)]
    pub pulse_width_ms: Option<f64>,
    #[serde(default)]
    pub duty_cycle: Option<f64>,
    /// Channel occupancy 0..=1 for `co_channel_wifi` (default 0.5).
    #[serde(default)]
    pub occupancy: Option<f64>,
}

/// `[[gcs]]`: ground control station of friendly vehicles.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GcsCfg {
    pub id: String,
    pub position: Position,
    /// 32-hex node id under which the vehicle telemetry is published.
    pub node_id: String,
}

/// Own-link kind, as configured.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum LinkKindCfg {
    Control,
    Telemetry,
    Video,
}

impl LinkKindCfg {
    pub fn to_wire(self) -> rfn_types::LinkKind {
        match self {
            LinkKindCfg::Control => rfn_types::LinkKind::Control,
            LinkKindCfg::Telemetry => rfn_types::LinkKind::Telemetry,
            LinkKindCfg::Video => rfn_types::LinkKind::Video,
        }
    }
    /// True when the reported direction is received at the vehicle (control uplink);
    /// telemetry and video are reported as received at the GCS.
    pub fn received_at_vehicle(self) -> bool {
        self == LinkKindCfg::Control
    }
}

/// `[[drone.link]]`: one own radio link of a friendly vehicle.
#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct OwnLinkCfg {
    pub kind: LinkKindCfg,
    pub band: BandName,
    /// Channel centre, or centre of the hop set (band centre when omitted).
    #[serde(default)]
    pub center_hz: Option<f64>,
    /// Receiver channel bandwidth (per hop channel when hopping).
    pub bandwidth_hz: f64,
    #[serde(default)]
    pub hopping: bool,
    /// Width of the hop set around `center_hz` (whole band when omitted).
    #[serde(default)]
    pub hop_span_hz: Option<f64>,
    #[serde(default = "d_link_tx")]
    pub vehicle_tx_dbm: f64,
    #[serde(default = "d_link_tx")]
    pub gcs_tx_dbm: f64,
    #[serde(default = "d_veh_gain")]
    pub vehicle_antenna_gain_db: f64,
    #[serde(default = "d_gcs_gain")]
    pub gcs_antenna_gain_db: f64,
    #[serde(default = "d_pkt_rate")]
    pub packet_rate_hz: f64,
    /// Airtime of one packet (half the packet interval when omitted).
    #[serde(default)]
    pub packet_airtime_ms: Option<f64>,
    /// SINR at which 90% of packets succeed.
    #[serde(default = "d_req_snr")]
    pub required_snr_db: f64,
    #[serde(default = "d_nf")]
    pub noise_figure_db: f64,
    /// Consecutive lost windows after which `failsafe` is reported.
    #[serde(default = "d_failsafe")]
    pub failsafe_windows: u32,
}

/// An antenna or feed-line fault: subtracts `loss_db` from own links in a window.
#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AntennaFaultCfg {
    pub start_s: f64,
    pub end_s: f64,
    pub loss_db: f64,
    /// Affected link kind; all own links when omitted.
    #[serde(default)]
    pub link: Option<LinkKindCfg>,
}

/// Own GNSS receiver of a friendly vehicle.
#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GnssRxCfg {
    /// Satellites used with no interference. Drawn from 10..=14 when omitted.
    #[serde(default)]
    pub sats: Option<u8>,
    /// Mean C/N0 with no interference (dB-Hz).
    #[serde(default = "d_cn0")]
    pub cn0_dbhz: f64,
}

impl Default for GnssRxCfg {
    fn default() -> Self {
        Self {
            sats: None,
            cn0_dbhz: d_cn0(),
        }
    }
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
fn d_link_report() -> f64 {
    1.0
}
fn d_link_tx() -> f64 {
    20.0
}
fn d_veh_gain() -> f64 {
    2.0
}
fn d_gcs_gain() -> f64 {
    5.0
}
fn d_pkt_rate() -> f64 {
    50.0
}
fn d_req_snr() -> f64 {
    5.0
}
fn d_failsafe() -> u32 {
    3
}
fn d_cn0() -> f64 {
    45.0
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
        for (i, x) in self.interferers.iter().enumerate() {
            let sensed = self
                .nodes
                .iter()
                .any(|n| n.sensors.sdr_bands.contains(&x.band));
            let own = self.drones.iter().any(|d| {
                d.friendly
                    && (x.band == BandName::GnssL1 || d.links.iter().any(|l| l.band == x.band))
            });
            if !sensed && !own {
                w.push(issue(
                    format!("interferer[{i}] ({})", x.id),
                    format!(
                        "no node observes band {:?} and no friendly link uses it; it has no effect",
                        x.band
                    ),
                ));
            }
        }
        for (i, d) in self.drones.iter().enumerate() {
            if d.friendly && d.links.is_empty() {
                w.push(issue(
                    format!("drone[{i}] ({})", d.id),
                    "friendly drone without [[drone.link]]: only GNSS status is published".into(),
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
            ("link_report_interval_s", m.link_report_interval_s),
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

        self.validate_link_health(&node_ids, &mut v);

        if v.is_empty() {
            Ok(())
        } else {
            Err(ScenarioError::Invalid(v))
        }
    }

    /// Checks for `[[interferer]]`, `[[gcs]]` and friendly-vehicle fields.
    fn validate_link_health(&self, node_ids: &BTreeSet<rfn_types::NodeId>, v: &mut Vec<Issue>) {
        let mut ids = BTreeSet::new();
        for (i, x) in self.interferers.iter().enumerate() {
            let path = format!("interferer[{i}]");
            if x.id.is_empty() || !ids.insert(x.id.clone()) {
                v.push(issue(
                    format!("{path}.id"),
                    format!("must be non-empty and unique (got {:?})", x.id),
                ));
            }
            self.check_position(&format!("{path}.position"), &x.position, v);
            if x.band == BandName::Uhf {
                v.push(issue(
                    format!("{path}.band"),
                    "uhf is reserved for PTT radio metadata; use ism900, ism2400, ism5800 or gnss_l1"
                        .into(),
                ));
            }
            if !(x.eirp_dbm.is_finite() && (-60.0..=60.0).contains(&x.eirp_dbm)) {
                v.push(issue(
                    format!("{path}.eirp_dbm"),
                    format!("must be in [-60, 60] dBm (got {})", x.eirp_dbm),
                ));
            }
            if !(1.0..=200e6).contains(&x.bandwidth_hz) {
                v.push(issue(
                    format!("{path}.bandwidth_hz"),
                    format!("must be in [1 Hz, 200 MHz] (got {})", x.bandwidth_hz),
                ));
            }
            let (lo, hi) = x.band.edges_hz();
            if let Some(c) = x.center_hz
                && !(lo..=hi).contains(&c)
            {
                v.push(issue(
                    format!("{path}.center_hz"),
                    format!("{c} Hz is outside band {:?} ({lo}..{hi} Hz)", x.band),
                ));
            }
            for (j, w) in x.active.iter().enumerate() {
                if !(w.start_s >= 0.0 && w.end_s > w.start_s) {
                    v.push(issue(
                        format!("{path}.active[{j}]"),
                        format!("need 0 <= start_s < end_s (got {}..{})", w.start_s, w.end_s),
                    ));
                }
            }
            let kind = x.kind;
            let mut only = |field: &str, present: bool, kinds: &[InterfererKind]| {
                if present && !kinds.contains(&kind) {
                    v.push(issue(
                        format!("{path}.{field}"),
                        format!("does not apply to kind {kind:?}; remove it"),
                    ));
                }
            };
            only(
                "sweep_start_hz",
                x.sweep_start_hz.is_some(),
                &[InterfererKind::Swept],
            );
            only(
                "sweep_end_hz",
                x.sweep_end_hz.is_some(),
                &[InterfererKind::Swept],
            );
            only(
                "sweep_rate_hz_per_s",
                x.sweep_rate_hz_per_s.is_some(),
                &[InterfererKind::Swept],
            );
            only(
                "pulse_period_ms",
                x.pulse_period_ms.is_some(),
                &[InterfererKind::Pulsed],
            );
            only(
                "pulse_width_ms",
                x.pulse_width_ms.is_some(),
                &[InterfererKind::Pulsed],
            );
            only(
                "duty_cycle",
                x.duty_cycle.is_some(),
                &[InterfererKind::Pulsed],
            );
            only(
                "occupancy",
                x.occupancy.is_some(),
                &[InterfererKind::CoChannelWifi],
            );
            only(
                "center_hz",
                x.center_hz.is_some(),
                &[
                    InterfererKind::WidebandNoise,
                    InterfererKind::Narrowband,
                    InterfererKind::Pulsed,
                    InterfererKind::CoChannelWifi,
                ],
            );
            match x.kind {
                InterfererKind::Swept => {
                    match (x.sweep_start_hz, x.sweep_end_hz, x.sweep_rate_hz_per_s) {
                        (Some(a), Some(b), Some(r)) => {
                            if !(a >= lo && b <= hi && b > a) {
                                v.push(issue(
                                    path.clone(),
                                    format!(
                                        "need {lo} <= sweep_start_hz < sweep_end_hz <= {hi} for band {:?} (got {a}..{b})",
                                        x.band
                                    ),
                                ));
                            }
                            if !(r > 0.0 && r.is_finite()) {
                                v.push(issue(
                                    format!("{path}.sweep_rate_hz_per_s"),
                                    format!("must be > 0 (got {r})"),
                                ));
                            }
                        }
                        _ => v.push(issue(
                            path.clone(),
                            "kind swept needs sweep_start_hz, sweep_end_hz and sweep_rate_hz_per_s"
                                .into(),
                        )),
                    }
                }
                InterfererKind::Pulsed => match x.pulse_period_ms {
                    Some(p) if p > 0.0 && p.is_finite() => match (x.pulse_width_ms, x.duty_cycle) {
                        (Some(w), None) if w > 0.0 && w <= p => {}
                        (None, Some(d)) if d > 0.0 && d <= 1.0 => {}
                        (Some(_), Some(_)) => v.push(issue(
                            path.clone(),
                            "give pulse_width_ms or duty_cycle, not both".into(),
                        )),
                        (None, None) => v.push(issue(
                            path.clone(),
                            "kind pulsed needs pulse_width_ms or duty_cycle".into(),
                        )),
                        _ => v.push(issue(
                            path.clone(),
                            "need 0 < pulse_width_ms <= pulse_period_ms, or 0 < duty_cycle <= 1"
                                .into(),
                        )),
                    },
                    _ => v.push(issue(
                        format!("{path}.pulse_period_ms"),
                        "kind pulsed needs pulse_period_ms > 0".into(),
                    )),
                },
                InterfererKind::CoChannelWifi => {
                    if let Some(o) = x.occupancy
                        && !(o > 0.0 && o <= 1.0)
                    {
                        v.push(issue(
                            format!("{path}.occupancy"),
                            format!("must be in (0, 1] (got {o})"),
                        ));
                    }
                }
                InterfererKind::WidebandNoise | InterfererKind::Narrowband => {}
            }
        }

        let mut gcs_ids = BTreeSet::new();
        let mut gcs_nodes = BTreeSet::new();
        for (i, g) in self.gcs.iter().enumerate() {
            let path = format!("gcs[{i}]");
            if g.id.is_empty() || !gcs_ids.insert(g.id.clone()) {
                v.push(issue(
                    format!("{path}.id"),
                    format!("must be non-empty and unique (got {:?})", g.id),
                ));
            }
            self.check_position(&format!("{path}.position"), &g.position, v);
            match parse_node_id(&g.node_id) {
                Ok(id) => {
                    if node_ids.contains(&id) || !gcs_nodes.insert(id) {
                        v.push(issue(
                            format!("{path}.node_id"),
                            format!(
                                "node id {} is already used by a [[node]] or another [[gcs]]",
                                g.node_id
                            ),
                        ));
                    }
                }
                Err(e) => v.push(issue(format!("{path}.node_id"), e)),
            }
        }

        for (i, d) in self.drones.iter().enumerate() {
            let path = format!("drone[{i}]");
            if !d.friendly {
                if d.gcs.is_some() || !d.links.is_empty() || !d.antenna_fault.is_empty() {
                    v.push(issue(
                        path,
                        "gcs, link and antenna_fault need friendly = true".into(),
                    ));
                }
                continue;
            }
            check_ascii20(&format!("{path}.id"), &d.id, v);
            match &d.gcs {
                Some(g) if gcs_ids.contains(g) => {}
                Some(g) => v.push(issue(
                    format!("{path}.gcs"),
                    format!("unknown [[gcs]] id {g:?}"),
                )),
                None => v.push(issue(
                    format!("{path}.gcs"),
                    "a friendly drone needs gcs = \"<id of a [[gcs]]>\"".into(),
                )),
            }
            if let Some(n) = d.gnss.sats
                && !(4..=32).contains(&n)
            {
                v.push(issue(
                    format!("{path}.gnss.sats"),
                    format!("must be in 4..=32 (got {n})"),
                ));
            }
            if !(30.0..=55.0).contains(&d.gnss.cn0_dbhz) {
                v.push(issue(
                    format!("{path}.gnss.cn0_dbhz"),
                    format!("must be in [30, 55] dB-Hz (got {})", d.gnss.cn0_dbhz),
                ));
            }
            let mut kinds = BTreeSet::new();
            for (j, l) in d.links.iter().enumerate() {
                let lp = format!("{path}.link[{j}]");
                if !kinds.insert(l.kind) {
                    v.push(issue(
                        format!("{lp}.kind"),
                        format!("duplicate link kind {:?} on this drone", l.kind),
                    ));
                }
                check_rf(&lp, l.band, l.bandwidth_hz, l.center_hz, v);
                if l.band == BandName::GnssL1 {
                    v.push(issue(
                        format!("{lp}.band"),
                        "gnss_l1 is not a link band; use ism900, ism2400 or ism5800".into(),
                    ));
                }
                let (lo, hi) = l.band.edges_hz();
                match l.hop_span_hz {
                    Some(_) if !l.hopping => v.push(issue(
                        format!("{lp}.hop_span_hz"),
                        "needs hopping = true".into(),
                    )),
                    Some(s) if !(s >= l.bandwidth_hz && s <= hi - lo) => v.push(issue(
                        format!("{lp}.hop_span_hz"),
                        format!(
                            "must be between bandwidth_hz and the band width {} Hz (got {s})",
                            hi - lo
                        ),
                    )),
                    _ => {}
                }
                for (name, p) in [
                    ("vehicle_tx_dbm", l.vehicle_tx_dbm),
                    ("gcs_tx_dbm", l.gcs_tx_dbm),
                ] {
                    if !(-20.0..=40.0).contains(&p) {
                        v.push(issue(
                            format!("{lp}.{name}"),
                            format!("must be in [-20, 40] dBm (got {p})"),
                        ));
                    }
                }
                for (name, g) in [
                    ("vehicle_antenna_gain_db", l.vehicle_antenna_gain_db),
                    ("gcs_antenna_gain_db", l.gcs_antenna_gain_db),
                ] {
                    if !(-20.0..=40.0).contains(&g) {
                        v.push(issue(
                            format!("{lp}.{name}"),
                            format!("must be in [-20, 40] dB (got {g})"),
                        ));
                    }
                }
                if !(l.packet_rate_hz >= 1.0 && l.packet_rate_hz <= 10_000.0) {
                    v.push(issue(
                        format!("{lp}.packet_rate_hz"),
                        format!("must be in [1, 10000] (got {})", l.packet_rate_hz),
                    ));
                } else if let Some(a) = l.packet_airtime_ms
                    && !(a > 0.0 && a <= 1000.0 / l.packet_rate_hz)
                {
                    v.push(issue(
                        format!("{lp}.packet_airtime_ms"),
                        format!(
                            "must be > 0 and at most the packet interval {} ms (got {a})",
                            1000.0 / l.packet_rate_hz
                        ),
                    ));
                }
                if !(-30.0..=40.0).contains(&l.required_snr_db) {
                    v.push(issue(
                        format!("{lp}.required_snr_db"),
                        format!("must be in [-30, 40] dB (got {})", l.required_snr_db),
                    ));
                }
                if !(0.0..=20.0).contains(&l.noise_figure_db) {
                    v.push(issue(
                        format!("{lp}.noise_figure_db"),
                        format!("must be in [0, 20] dB (got {})", l.noise_figure_db),
                    ));
                }
                if l.failsafe_windows == 0 {
                    v.push(issue(
                        format!("{lp}.failsafe_windows"),
                        "must be >= 1".into(),
                    ));
                }
            }
            for (j, f) in d.antenna_fault.iter().enumerate() {
                let fp = format!("{path}.antenna_fault[{j}]");
                if !(f.start_s >= 0.0 && f.end_s > f.start_s) {
                    v.push(issue(
                        fp.clone(),
                        format!("need 0 <= start_s < end_s (got {}..{})", f.start_s, f.end_s),
                    ));
                }
                if !(f.loss_db > 0.0 && f.loss_db <= 80.0) {
                    v.push(issue(
                        format!("{fp}.loss_db"),
                        format!("must be in (0, 80] dB (got {})", f.loss_db),
                    ));
                }
                if let Some(k) = f.link
                    && !d.links.iter().any(|l| l.kind == k)
                {
                    v.push(issue(
                        format!("{fp}.link"),
                        format!("this drone has no {k:?} link"),
                    ));
                }
            }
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
