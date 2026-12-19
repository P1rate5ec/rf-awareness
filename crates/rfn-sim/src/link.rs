//! Friendly-vehicle own links, GNSS status and positioned interference sources:
//! the part of the simulator that feeds the link-health function (plan 14).
//!
//! Everything here is a numeric receiver-side model (R4, R11). It uses its own
//! seeded random stream, so adding it changed nothing in the event stream of
//! scenarios that have no `[[interferer]]`, `[[gcs]]` or friendly drone.

use heapless::String as HString;
use rfn_types::{
    Detection, EmitterClass, Event, FloorRise, GnssFix, GnssStatus, LinkCause, LinkTelemetry,
    NodeId,
};
use serde::{Deserialize, Serialize};

use crate::gnss::{GnssInput, GnssReceiverModel, GnssSample, SimpleGnssReceiver};
use crate::interferer::{Emitter, TimeShape, Victim, hit};
use crate::propagation::{Enu, PathModel, distance_m};
use crate::radio::{self, SDR_SNR_50_DB};
use crate::rng::Rng;
use crate::scenario::{
    BandName, InterfererKind, LinkKindCfg, Origin, OwnLinkCfg, Scenario, parse_node_id,
    resolve_position,
};
use crate::sim::{
    FLOOR_REF_BW_HZ, FLOOR_RISE_LATENCY_MS, FLOOR_RISE_MIN_DB, FLOOR_RISE_REPORT_MS,
    RID_GNSS_SIGMA_M, self_geopoint,
};

/// Value returned for "no interference power at all" (dBm). Finite so it can go
/// into JSON and grids.
pub const NO_INTERFERENCE_DBM: f64 = -200.0;
/// Width (dB) of the logistic packet-success curve.
pub const PSR_SLOPE_DB: f64 = 1.0;
/// A reporting window counts as lost when `lq_pct` is at or below this.
pub const LOST_WINDOW_LQ_PCT: u8 = 10;
/// Expected packet loss below which a link has no cause to attribute.
pub const TRUTH_MIN_LOSS: f64 = 0.02;
/// C/N0 loss (dB) from which GNSS reception counts as degraded in the ground truth.
pub const GNSS_TRUTH_MIN_DB: f64 = 3.0;
/// GNSS status report period (ms).
pub const GNSS_REPORT_MS: u64 = 1_000;
/// Assumed airtime of one background Wi-Fi beacon / data frame (s).
pub const AP_BEACON_AIRTIME_S: f64 = 1.0e-3;
pub const AP_DATA_AIRTIME_S: f64 = 1.5e-3;
/// Random stream separation from the detection-side generator.
const STREAM_SALT: u64 = 0x4C49_4E4B_4845_414C;

fn mw(dbm: f64) -> f64 {
    10f64.powf(dbm / 10.0)
}
fn dbm(mw: f64) -> f64 {
    if mw > 0.0 {
        (10.0 * mw.log10()).max(NO_INTERFERENCE_DBM)
    } else {
        NO_INTERFERENCE_DBM
    }
}

/// Packet success probability at `sinr_db` for a link that needs `required_snr_db`.
///
/// Logistic waterfall: 90% at the required SNR, 50% about 2.2 dB below it, 99%
/// about 2.4 dB above it. A stand-in for a coded modem, not a specific one.
pub fn packet_success(sinr_db: f64, required_snr_db: f64) -> f64 {
    let x = (sinr_db - required_snr_db) / PSR_SLOPE_DB + 9f64.ln();
    1.0 / (1.0 + (-x).exp())
}

/// One interference source as seen by one friendly link (ground truth).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SourceShare {
    pub id: String,
    pub kind: InterfererKind,
    /// A background emitter (Wi-Fi access point) rather than an `[[interferer]]`.
    pub background: bool,
    /// Share of packets (or subcarriers) the source reaches, 0..=1.
    pub hit_share: f64,
    /// In-channel power when it does (dBm).
    pub in_band_dbm: f64,
    /// Packet success that would be regained with this source removed.
    pub loss_share: f64,
}

/// Ground truth for one friendly link at the current simulation time.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LinkTruth {
    pub vehicle: String,
    pub gcs: String,
    pub kind: rfn_types::LinkKind,
    pub band: rfn_types::Band,
    pub center_hz: f64,
    pub airborne: bool,
    pub distance_m: f64,
    /// Uplink signal power received at the vehicle (dBm).
    pub signal_vehicle_dbm: f64,
    /// Downlink signal power received at the GCS (dBm).
    pub signal_gcs_dbm: f64,
    /// Signal power at the reported end (vehicle for control, GCS otherwise).
    pub signal_dbm: f64,
    /// Thermal noise in the receiver channel (dBm).
    pub noise_dbm: f64,
    /// Time-averaged in-channel interference at the reported end (dBm);
    /// [`NO_INTERFERENCE_DBM`] when there is none.
    pub interference_dbm: f64,
    pub snr_db: f64,
    pub sinr_db: f64,
    /// Antenna fault loss in effect (dB).
    pub antenna_fault_db: f64,
    /// Shadowing in effect (dB, positive = extra loss).
    pub shadowing_db: f64,
    pub packet_success: f64,
    pub packet_success_no_interference: f64,
    /// True dominant cause of the current degradation (`None` when healthy).
    pub cause: LinkCause,
    /// Id of the dominant interference source, when the cause is one.
    pub dominant_source: Option<String>,
    pub failsafe: bool,
    pub sources: Vec<SourceShare>,
}

/// Ground truth for one friendly vehicle's GNSS reception.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct GnssTruth {
    pub vehicle: String,
    pub airborne: bool,
    /// Time-averaged L1 in-band interference at the vehicle (dBm).
    pub interference_dbm: f64,
    pub nominal_cn0_dbhz: f64,
    /// C/N0 loss of a satellite at the nominal mean (dB).
    pub degradation_db: f64,
    /// `GnssDegradation` when the loss is at least [`GNSS_TRUTH_MIN_DB`], else `None`.
    pub cause: LinkCause,
    pub dominant_source: Option<String>,
    /// Last reported status, if any yet.
    pub last: Option<GnssSample>,
}

/// Ground truth for one `[[interferer]]`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct InterfererTruth {
    pub id: String,
    pub kind: InterfererKind,
    pub band: BandName,
    pub lat: f64,
    pub lon: f64,
    pub east_m: f64,
    pub north_m: f64,
    pub alt_m: f64,
    pub eirp_dbm: f64,
    pub center_hz: f64,
    pub active: bool,
}

/// Where an event comes from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Src {
    Node(usize),
    Gcs(usize),
}

pub(crate) struct NodeView {
    pub pos: Enu,
    pub bands: Vec<BandName>,
    pub nf_db: f64,
}

struct GcsState {
    id: String,
    node: NodeId,
    pos: Enu,
}

struct OwnLink {
    drone: usize,
    gcs: usize,
    vehicle: String,
    cfg: OwnLinkCfg,
    center_hz: f64,
    victim: Victim,
    faults: Vec<(f64, f64, f64)>,
    shadow_db: f64,
    shadow_t: Option<f64>,
    lost_run: u32,
    failsafe: bool,
}

struct GnssRx {
    drone: usize,
    gcs: usize,
    vehicle: String,
    model: Box<dyn GnssReceiverModel>,
    last: Option<GnssSample>,
}

struct FloorTracker {
    node: usize,
    band: BandName,
    onset_ms: Option<u64>,
    next_report_ms: u64,
}

/// Drone position and airborne state at a time, supplied by the simulator.
pub(crate) type DroneAt<'a> = &'a dyn Fn(usize, f64) -> (Enu, bool);

pub(crate) struct LinkWorld {
    rng: Rng,
    origin: Origin,
    shadow_sigma_db: f64,
    shadow_tau_s: f64,
    emitters: Vec<Emitter>,
    gcs: Vec<GcsState>,
    links: Vec<OwnLink>,
    gnss: Vec<GnssRx>,
    nodes: Vec<NodeView>,
    trackers: Vec<FloorTracker>,
    link_ms: u64,
    next_link_ms: u64,
    next_gnss_ms: u64,
    rf_ms: u64,
    next_rf_ms: u64,
}

fn hstr20(s: &str) -> HString<20> {
    let mut out = HString::new();
    for c in s.chars() {
        if out.push(c).is_err() {
            break;
        }
    }
    out
}

fn s_to_ms(s: f64) -> u64 {
    (s * 1000.0).round().max(0.0) as u64
}

impl LinkWorld {
    /// Build from a validated scenario.
    pub(crate) fn new(sc: &Scenario, nodes: Vec<NodeView>) -> Self {
        let origin = sc.site.origin;
        let pos = |p: &crate::scenario::Position| -> Enu {
            let (e, n, u) = resolve_position(origin, p).unwrap_or((0.0, 0.0, 0.0));
            [e, n, u]
        };
        let mut rng = Rng::new(sc.scenario.seed ^ STREAM_SALT);

        let mut emitters: Vec<Emitter> = sc
            .interferers
            .iter()
            .map(|x| {
                let c = x.center_hz.unwrap_or(x.band.center_hz());
                let (lo, hi, time) = match x.kind {
                    InterfererKind::Swept => (
                        x.sweep_start_hz.unwrap_or(c),
                        x.sweep_end_hz.unwrap_or(c),
                        TimeShape::Swept {
                            rate_hz_per_s: x.sweep_rate_hz_per_s.unwrap_or(1.0),
                        },
                    ),
                    InterfererKind::Pulsed => {
                        let period_s = x.pulse_period_ms.unwrap_or(1.0) / 1000.0;
                        let width_s = match (x.pulse_width_ms, x.duty_cycle) {
                            (Some(w), _) => w / 1000.0,
                            (None, Some(d)) => d * period_s,
                            (None, None) => period_s,
                        };
                        (
                            c - x.bandwidth_hz / 2.0,
                            c + x.bandwidth_hz / 2.0,
                            TimeShape::Pulsed { period_s, width_s },
                        )
                    }
                    InterfererKind::CoChannelWifi => (
                        c - x.bandwidth_hz / 2.0,
                        c + x.bandwidth_hz / 2.0,
                        TimeShape::Occupancy(x.occupancy.unwrap_or(0.5)),
                    ),
                    InterfererKind::WidebandNoise | InterfererKind::Narrowband => (
                        c - x.bandwidth_hz / 2.0,
                        c + x.bandwidth_hz / 2.0,
                        TimeShape::Continuous,
                    ),
                };
                Emitter {
                    id: x.id.clone(),
                    kind: x.kind,
                    band: x.band,
                    pos: pos(&x.position),
                    eirp_dbm: x.eirp_dbm,
                    lo_hz: lo,
                    hi_hz: hi,
                    inst_bw_hz: x.bandwidth_hz,
                    windows: x.active.iter().map(|w| (w.start_s, w.end_s)).collect(),
                    time,
                    background: false,
                }
            })
            .collect();
        // Background Wi-Fi access points act on friendly links as co-channel traffic.
        for ap in &sc.wifi_aps {
            let c = 2.412e9 + 5e6 * (ap.channel as f64 - 1.0);
            let occ = (ap.beacon_rate_hz * AP_BEACON_AIRTIME_S
                + ap.data_frames_per_s * AP_DATA_AIRTIME_S)
                .clamp(0.0, 0.95);
            emitters.push(Emitter {
                id: ap.id.clone(),
                kind: InterfererKind::CoChannelWifi,
                band: BandName::Ism2400,
                pos: pos(&ap.position),
                eirp_dbm: ap.eirp_dbm,
                lo_hz: c - 10e6,
                hi_hz: c + 10e6,
                inst_bw_hz: 20e6,
                windows: Vec::new(),
                time: TimeShape::Occupancy(occ),
                background: true,
            });
        }

        let gcs: Vec<GcsState> = sc
            .gcs
            .iter()
            .map(|g| GcsState {
                id: g.id.clone(),
                node: parse_node_id(&g.node_id).unwrap_or(NodeId([0; 16])),
                pos: pos(&g.position),
            })
            .collect();

        let (mut links, mut gnss) = (Vec::new(), Vec::new());
        for (di, d) in sc.drones.iter().enumerate() {
            if !d.friendly {
                continue;
            }
            let Some(gi) = d
                .gcs
                .as_ref()
                .and_then(|id| gcs.iter().position(|g| &g.id == id))
            else {
                continue;
            };
            let sats = d.gnss.sats.unwrap_or(10 + (rng.next_u64() % 5) as u8);
            gnss.push(GnssRx {
                drone: di,
                gcs: gi,
                vehicle: d.id.clone(),
                model: Box::new(SimpleGnssReceiver::new(sats, d.gnss.cn0_dbhz)),
                last: None,
            });
            for l in &d.links {
                let (blo, bhi) = l.band.edges_hz();
                let center = l.center_hz.unwrap_or(l.band.center_hz());
                let (lo, hi) = if l.hopping {
                    match l.hop_span_hz {
                        Some(s) => ((center - s / 2.0).max(blo), (center + s / 2.0).min(bhi)),
                        None => (blo, bhi),
                    }
                } else {
                    (center - l.bandwidth_hz / 2.0, center + l.bandwidth_hz / 2.0)
                };
                let airtime_s = l
                    .packet_airtime_ms
                    .map_or(0.5 / l.packet_rate_hz, |a| a / 1000.0);
                links.push(OwnLink {
                    drone: di,
                    gcs: gi,
                    vehicle: d.id.clone(),
                    cfg: *l,
                    center_hz: center,
                    victim: Victim {
                        lo_hz: lo,
                        hi_hz: hi,
                        bw_hz: l.bandwidth_hz,
                        hopping: l.hopping,
                        airtime_s,
                    },
                    faults: d
                        .antenna_fault
                        .iter()
                        .filter(|f| f.link.is_none_or(|k| k == l.kind))
                        .map(|f| (f.start_s, f.end_s, f.loss_db))
                        .collect(),
                    shadow_db: 0.0,
                    shadow_t: None,
                    lost_run: 0,
                    failsafe: false,
                });
            }
        }

        let mut trackers = Vec::new();
        for (ni, n) in nodes.iter().enumerate() {
            for &band in &n.bands {
                if emitters.iter().any(|e| !e.background && e.band == band) {
                    trackers.push(FloorTracker {
                        node: ni,
                        band,
                        onset_ms: None,
                        next_report_ms: 0,
                    });
                }
            }
        }

        let link_ms = s_to_ms(sc.scenario.link_report_interval_s).max(1);
        let rf_ms = s_to_ms(sc.scenario.rf_report_interval_s).max(1);
        Self {
            rng,
            origin,
            shadow_sigma_db: sc.site.propagation.shadowing_sigma_db,
            shadow_tau_s: sc.site.propagation.shadowing_tau_s,
            emitters,
            gcs,
            links,
            gnss,
            nodes,
            trackers,
            link_ms,
            next_link_ms: link_ms,
            next_gnss_ms: GNSS_REPORT_MS,
            rf_ms,
            next_rf_ms: rf_ms,
        }
    }

    pub(crate) fn gcs_node(&self, gi: usize) -> NodeId {
        self.gcs[gi].node
    }

    pub(crate) fn gcs_nodes(&self) -> Vec<NodeId> {
        self.gcs.iter().map(|g| g.node).collect()
    }

    pub(crate) fn set_gnss_model(&mut self, vehicle: &str, m: Box<dyn GnssReceiverModel>) -> bool {
        match self.gnss.iter_mut().find(|g| g.vehicle == vehicle) {
            Some(g) => {
                g.model = m;
                true
            }
            None => false,
        }
    }

    /// Total power (mW) received from emitter `e` at `p` through a 0 dBi antenna.
    fn rx_mw(e: &Emitter, p: Enu, model: &dyn PathModel) -> f64 {
        mw(e.eirp_dbm - model.path_loss_db(e.center_hz(), e.pos, p))
    }

    /// Time-averaged interference power (mW) inside `[lo, hi]` Hz at `p` from the
    /// active `[[interferer]]` sources of `band`. Returns the strongest source too.
    fn band_interference_mw(
        &self,
        band: BandName,
        lo: f64,
        hi: f64,
        p: Enu,
        t_s: f64,
        model: &dyn PathModel,
    ) -> (f64, f64, Option<&Emitter>) {
        let (mut sum, mut qsum, mut best, mut best_mw) = (0.0, 0.0, None, 0.0);
        for e in &self.emitters {
            if e.background || e.band != band || !e.active(t_s) {
                continue;
            }
            let x = Self::rx_mw(e, p, model) * e.band_fraction(lo, hi);
            sum += x;
            qsum += x * e.gnss_q();
            if x > best_mw {
                best_mw = x;
                best = Some(e);
            }
        }
        let q = if sum > 0.0 { qsum / sum } else { 2.0 };
        (sum, q, best)
    }

    pub(crate) fn interference_dbm_at(
        &self,
        band: BandName,
        p: Enu,
        t_s: f64,
        model: &dyn PathModel,
    ) -> f64 {
        let (lo, hi) = band.edges_hz();
        dbm(self.band_interference_mw(band, lo, hi, p, t_s, model).0)
    }

    pub(crate) fn interferer_truth(&self, t_s: f64) -> Vec<InterfererTruth> {
        self.emitters
            .iter()
            .filter(|e| !e.background)
            .map(|e| {
                let gp = self_geopoint(self.origin, e.pos);
                InterfererTruth {
                    id: e.id.clone(),
                    kind: e.kind,
                    band: e.band,
                    lat: gp.lat_e7 as f64 / 1e7,
                    lon: gp.lon_e7 as f64 / 1e7,
                    east_m: e.pos[0],
                    north_m: e.pos[1],
                    alt_m: e.pos[2],
                    eirp_dbm: e.eirp_dbm,
                    center_hz: e.center_at(t_s),
                    active: e.active(t_s),
                }
            })
            .collect()
    }

    /// Packet success with thermal noise `n_mw` and sources `(hit share, in-channel mW)`.
    /// Sources that reach every packet add to the floor; the others each remove the
    /// share of packets they reach and spoil (independent sources).
    fn psr_mix(s_mw: f64, n_mw: f64, req: f64, srcs: &[(f64, f64)], skip: Option<usize>) -> f64 {
        let used = |i: usize| Some(i) != skip;
        let floor: f64 = n_mw
            + srcs
                .iter()
                .enumerate()
                .filter(|(i, s)| used(*i) && s.0 >= 0.999)
                .map(|(_, s)| s.1)
                .sum::<f64>();
        let base = packet_success(10.0 * (s_mw / floor).log10(), req);
        let mut psr = base;
        if base > 1e-12 {
            for (i, &(h, p)) in srcs.iter().enumerate() {
                if !used(i) || h >= 0.999 || h <= 0.0 {
                    continue;
                }
                let when_hit = packet_success(10.0 * (s_mw / (floor + p)).log10(), req);
                psr *= 1.0 - h * (1.0 - (when_hit / base).min(1.0));
            }
        }
        psr
    }

    /// Deterministic state of link `li` at `t_s` (no random draws).
    fn evaluate(&self, li: usize, at: DroneAt<'_>, t_s: f64, model: &dyn PathModel) -> LinkTruth {
        let l = &self.links[li];
        let g = &self.gcs[l.gcs];
        let c = &l.cfg;
        let (vpos, airborne) = at(l.drone, t_s);
        let fault: f64 = l
            .faults
            .iter()
            .filter(|f| t_s >= f.0 && t_s < f.1)
            .map(|f| f.2)
            .sum();
        let path = model.path_loss_db(l.center_hz, g.pos, vpos) + l.shadow_db + fault;
        let gains = c.vehicle_antenna_gain_db + c.gcs_antenna_gain_db;
        let s_vehicle = c.gcs_tx_dbm + gains - path;
        let s_gcs = c.vehicle_tx_dbm + gains - path;
        let at_vehicle = c.kind.received_at_vehicle();
        let (s_dbm, rx_pos, rx_gain) = if at_vehicle {
            (s_vehicle, vpos, c.vehicle_antenna_gain_db)
        } else {
            (s_gcs, g.pos, c.gcs_antenna_gain_db)
        };
        let noise_dbm = radio::noise_floor_dbm(c.bandwidth_hz, c.noise_figure_db);
        let (s_mw, n_mw) = (mw(s_dbm), mw(noise_dbm));

        let mut idx = Vec::new();
        let mut srcs = Vec::new();
        for (ei, e) in self.emitters.iter().enumerate() {
            if e.band != c.band || !e.active(t_s) {
                continue;
            }
            let h = hit(e, &l.victim);
            if h.share <= 0.0 {
                continue;
            }
            let p = Self::rx_mw(e, rx_pos, model) * mw(rx_gain) * h.power_frac;
            idx.push(ei);
            srcs.push((h.share, p));
        }
        let req = c.required_snr_db;
        let psr = Self::psr_mix(s_mw, n_mw, req, &srcs, None);
        let psr_clean = packet_success(s_dbm - noise_dbm, req);
        let avg_i: f64 = srcs.iter().map(|s| s.0 * s.1).sum();
        let sources: Vec<SourceShare> = srcs
            .iter()
            .enumerate()
            .map(|(k, &(h, p))| {
                let e = &self.emitters[idx[k]];
                SourceShare {
                    id: e.id.clone(),
                    kind: e.kind,
                    background: e.background,
                    hit_share: h,
                    in_band_dbm: dbm(p),
                    loss_share: (Self::psr_mix(s_mw, n_mw, req, &srcs, Some(k)) - psr).max(0.0),
                }
            })
            .collect();

        let loss = 1.0 - psr;
        let loss_range = 1.0 - psr_clean;
        let top = sources
            .iter()
            .max_by(|a, b| a.loss_share.total_cmp(&b.loss_share));
        let (cause, dominant_source) = if !airborne || loss < TRUTH_MIN_LOSS {
            (LinkCause::None, None)
        } else {
            match top {
                Some(s) if s.loss_share > loss_range => (
                    match s.kind {
                        InterfererKind::WidebandNoise => LinkCause::WidebandNoise,
                        InterfererKind::Narrowband => LinkCause::NarrowbandInterferer,
                        InterfererKind::Swept => LinkCause::SweptInterferer,
                        InterfererKind::Pulsed => LinkCause::PulsedInterferer,
                        InterfererKind::CoChannelWifi => LinkCause::CoChannelTraffic,
                    },
                    Some(s.id.clone()),
                ),
                _ => (LinkCause::RangeOrAntenna, None),
            }
        };
        LinkTruth {
            vehicle: l.vehicle.clone(),
            gcs: g.id.clone(),
            kind: c.kind.to_wire(),
            band: c.band.to_wire(),
            center_hz: l.center_hz,
            airborne,
            distance_m: distance_m(g.pos, vpos),
            signal_vehicle_dbm: s_vehicle,
            signal_gcs_dbm: s_gcs,
            signal_dbm: s_dbm,
            noise_dbm,
            interference_dbm: dbm(avg_i),
            snr_db: s_dbm - noise_dbm,
            sinr_db: 10.0 * (s_mw / (n_mw + avg_i)).log10(),
            antenna_fault_db: fault,
            shadowing_db: l.shadow_db,
            packet_success: psr,
            packet_success_no_interference: psr_clean,
            cause,
            dominant_source,
            failsafe: l.failsafe,
            sources,
        }
    }

    pub(crate) fn link_truth(
        &self,
        at: DroneAt<'_>,
        t_s: f64,
        model: &dyn PathModel,
    ) -> Vec<LinkTruth> {
        (0..self.links.len())
            .map(|li| self.evaluate(li, at, t_s, model))
            .collect()
    }

    fn gnss_input(&self, vpos: Enu, t_s: f64, model: &dyn PathModel) -> (GnssInput, Option<&str>) {
        let (lo, hi) = BandName::GnssL1.edges_hz();
        let (j, q, best) = self.band_interference_mw(BandName::GnssL1, lo, hi, vpos, t_s, model);
        (
            GnssInput {
                t_s,
                interference_dbm: (j > 0.0).then(|| dbm(j)),
                q,
            },
            best.map(|e| e.id.as_str()),
        )
    }

    pub(crate) fn gnss_truth(
        &self,
        at: DroneAt<'_>,
        t_s: f64,
        model: &dyn PathModel,
    ) -> Vec<GnssTruth> {
        self.gnss
            .iter()
            .map(|g| {
                let (vpos, airborne) = at(g.drone, t_s);
                let (input, best) = self.gnss_input(vpos, t_s, model);
                let nominal = g.last.map_or(45.0, |s| s.nominal_cn0_dbhz);
                let degradation_db = input.interference_dbm.map_or(0.0, |j| {
                    nominal
                        - crate::gnss::effective_cn0_dbhz(
                            nominal,
                            j - crate::gnss::L1_CA_RX_DBM,
                            input.q,
                            crate::gnss::CA_CHIP_RATE_HZ,
                        )
                });
                let degraded = airborne && degradation_db >= GNSS_TRUTH_MIN_DB;
                GnssTruth {
                    vehicle: g.vehicle.clone(),
                    airborne,
                    interference_dbm: input.interference_dbm.unwrap_or(NO_INTERFERENCE_DBM),
                    nominal_cn0_dbhz: nominal,
                    degradation_db,
                    cause: if degraded {
                        LinkCause::GnssDegradation
                    } else {
                        LinkCause::None
                    },
                    dominant_source: if degraded {
                        best.map(str::to_owned)
                    } else {
                        None
                    },
                    last: g.last,
                }
            })
            .collect()
    }

    /// Extra noise (mW) in `[f - bw/2, f + bw/2]` at node `ni` from active sources.
    pub(crate) fn node_interference_mw(
        &self,
        ni: usize,
        band: BandName,
        f_hz: f64,
        bw_hz: f64,
        t_s: f64,
        model: &dyn PathModel,
    ) -> f64 {
        if self.emitters.iter().all(|e| e.background) {
            return 0.0;
        }
        let p = self.nodes[ni].pos;
        self.band_interference_mw(band, f_hz - bw_hz / 2.0, f_hz + bw_hz / 2.0, p, t_s, model)
            .0
    }

    /// Emit everything due in `[t0, t1)`.
    pub(crate) fn step(
        &mut self,
        t0: u64,
        t1: u64,
        at: DroneAt<'_>,
        model: &dyn PathModel,
        out: &mut Vec<(u64, Src, Event)>,
    ) {
        self.floor_rises(t0, model, out);
        while self.next_rf_ms < t1 {
            let t = self.next_rf_ms;
            self.source_detections(t, model, out);
            self.next_rf_ms += self.rf_ms;
        }
        while self.next_gnss_ms < t1 {
            let t = self.next_gnss_ms;
            self.gnss_reports(t, at, model, out);
            self.next_gnss_ms += GNSS_REPORT_MS;
        }
        while self.next_link_ms < t1 {
            let t = self.next_link_ms;
            self.link_reports(t, at, model, out);
            self.next_link_ms += self.link_ms;
        }
    }

    /// Band noise-floor rise seen by sensor nodes, from received interference power.
    fn floor_rises(&mut self, t_ms: u64, model: &dyn PathModel, out: &mut Vec<(u64, Src, Event)>) {
        let t_s = t_ms as f64 / 1000.0;
        for ti in 0..self.trackers.len() {
            let (ni, band) = (self.trackers[ti].node, self.trackers[ti].band);
            let (lo, hi) = band.edges_hz();
            let nf = self.nodes[ni].nf_db;
            let i_mw = self
                .band_interference_mw(band, lo, hi, self.nodes[ni].pos, t_s, model)
                .0;
            let rise = 10.0 * (1.0 + i_mw / mw(radio::noise_floor_dbm(hi - lo, nf))).log10();
            let tr = &mut self.trackers[ti];
            if rise < FLOOR_RISE_MIN_DB {
                tr.onset_ms = None;
                continue;
            }
            let onset = match tr.onset_ms {
                Some(o) => o,
                None => {
                    tr.onset_ms = Some(t_ms);
                    tr.next_report_ms = t_ms + FLOOR_RISE_LATENCY_MS;
                    t_ms
                }
            };
            if t_ms < tr.next_report_ms {
                continue;
            }
            tr.next_report_ms += FLOOR_RISE_REPORT_MS;
            let baseline = radio::noise_floor_dbm(FLOOR_REF_BW_HZ, nf);
            let current = baseline + rise + self.rng.normal() * 0.3;
            let ev = FloorRise {
                band: band.to_wire(),
                baseline_cdb: clamp_i16(baseline * 10.0),
                current_cdb: clamp_i16(current * 10.0),
                duration_ms: (t_ms - onset).min(u32::MAX as u64) as u32,
            };
            out.push((t_ms, Src::Node(ni), Event::FloorRise(ev)));
        }
    }

    /// Feature-level detections of active sources by nodes that observe their band.
    fn source_detections(
        &mut self,
        t_ms: u64,
        model: &dyn PathModel,
        out: &mut Vec<(u64, Src, Event)>,
    ) {
        let t_s = t_ms as f64 / 1000.0;
        let window_us = (self.rf_ms * 1000).min(u32::MAX as u64) as u32;
        for ei in 0..self.emitters.len() {
            let e = &self.emitters[ei];
            if e.background || !e.active(t_s) {
                continue;
            }
            let (class, duration_us, burst_rate_x100) = match (e.kind, e.time) {
                (InterfererKind::WidebandNoise, _) => (EmitterClass::Noise, window_us, 100.0),
                (InterfererKind::CoChannelWifi, _) => (EmitterClass::Wifi, window_us, 100.0),
                (_, TimeShape::Pulsed { period_s, width_s }) => (
                    EmitterClass::JammerLike,
                    (width_s * 1e6).round().min(u32::MAX as f64) as u32,
                    100.0 / period_s,
                ),
                (_, TimeShape::Swept { rate_hz_per_s }) => (
                    EmitterClass::JammerLike,
                    window_us,
                    100.0 * rate_hz_per_s / (e.hi_hz - e.lo_hz).max(1.0),
                ),
                _ => (EmitterClass::JammerLike, window_us, 100.0),
            };
            let (band, bw, f, eirp, pos, fc) = (
                e.band,
                e.inst_bw_hz,
                e.center_at(t_s),
                e.eirp_dbm,
                e.pos,
                e.center_hz(),
            );
            for ni in 0..self.nodes.len() {
                if !self.nodes[ni].bands.contains(&band) {
                    continue;
                }
                let n = &self.nodes[ni];
                let rx = eirp - model.path_loss_db(fc, pos, n.pos) + self.rng.normal();
                let snr = rx - radio::noise_floor_dbm(bw, n.nf_db);
                if !self
                    .rng
                    .chance(radio::detection_probability(snr - SDR_SNR_50_DB))
                {
                    continue;
                }
                let conf = (0.5 + (snr - SDR_SNR_50_DB) / 40.0).clamp(0.5, 0.95);
                let det = Detection {
                    band: band.to_wire(),
                    center_hz: f.round() as u64,
                    bandwidth_hz: bw.round().min(u32::MAX as f64) as u32,
                    power_cdb: clamp_i16(rx * 10.0),
                    snr_cdb: clamp_i16(snr * 10.0),
                    duration_us,
                    burst_rate_x100: burst_rate_x100.round().clamp(0.0, u16::MAX as f64) as u16,
                    hopping: false,
                    class,
                    confidence_milli: (conf * 1000.0).round() as u16,
                };
                out.push((t_ms, Src::Node(ni), Event::RfDetection(det)));
            }
        }
    }

    fn reported_position(&mut self, vpos: Enu) -> rfn_types::GeoPoint {
        let p = [
            vpos[0] + self.rng.normal() * RID_GNSS_SIGMA_M,
            vpos[1] + self.rng.normal() * RID_GNSS_SIGMA_M,
            vpos[2],
        ];
        self_geopoint(self.origin, p)
    }

    fn gnss_reports(
        &mut self,
        t_ms: u64,
        at: DroneAt<'_>,
        model: &dyn PathModel,
        out: &mut Vec<(u64, Src, Event)>,
    ) {
        let t_s = t_ms as f64 / 1000.0;
        for gi in 0..self.gnss.len() {
            let (vpos, airborne) = at(self.gnss[gi].drone, t_s);
            if !airborne {
                continue;
            }
            let input = self.gnss_input(vpos, t_s, model).0;
            let s = self.gnss[gi].model.sample(&input, &mut self.rng);
            let pos = self.reported_position(vpos);
            let g = &mut self.gnss[gi];
            g.last = Some(s);
            let ev = GnssStatus {
                vehicle: hstr20(&g.vehicle),
                fix: s.fix,
                sats_used: s.sats_used,
                hdop_x100: (s.hdop * 100.0).round().clamp(0.0, 9999.0) as u16,
                cn0_cdbhz: (s.cn0_dbhz * 10.0).round().clamp(0.0, u16::MAX as f64) as u16,
                noise_per_ms: s.noise_per_ms,
                jamming_indicator: s.jamming_indicator,
                position: (s.fix != GnssFix::None).then_some(pos),
            };
            out.push((t_ms, Src::Gcs(g.gcs), Event::GnssStatus(ev)));
        }
    }

    fn link_reports(
        &mut self,
        t_ms: u64,
        at: DroneAt<'_>,
        model: &dyn PathModel,
        out: &mut Vec<(u64, Src, Event)>,
    ) {
        let t_s = t_ms as f64 / 1000.0;
        for li in 0..self.links.len() {
            let (vpos, airborne) = at(self.links[li].drone, t_s);
            if !airborne {
                continue;
            }
            // AR(1) log-normal shadowing, reciprocal (same on both directions).
            let n = self.rng.normal();
            let (sigma, tau) = (self.shadow_sigma_db, self.shadow_tau_s);
            let l = &mut self.links[li];
            l.shadow_db = match l.shadow_t {
                None => sigma * n,
                Some(last) => {
                    let a = (-(t_s - last).max(0.0) / tau).exp();
                    a * l.shadow_db + (1.0 - a * a).sqrt() * sigma * n
                }
            };
            l.shadow_t = Some(t_s);

            let tr = self.evaluate(li, at, t_s, model);
            let c = self.links[li].cfg;
            let expected = (c.packet_rate_hz * self.link_ms as f64 / 1000.0)
                .round()
                .clamp(1.0, u16::MAX as f64) as u16;
            let p_loss = (1.0 - tr.packet_success).clamp(0.0, 1.0);
            let lost = if expected <= 500 {
                (0..expected).filter(|_| self.rng.chance(p_loss)).count() as u16
            } else {
                let m = expected as f64 * p_loss;
                let sd = (m * (1.0 - p_loss)).sqrt();
                (m + sd * self.rng.normal())
                    .round()
                    .clamp(0.0, expected as f64) as u16
            };
            let lq = (100.0 * (expected - lost) as f64 / expected as f64).round() as u8;
            let total_mw = mw(tr.signal_dbm) + mw(tr.noise_dbm) + mw(tr.interference_dbm);
            let rssi = 10.0 * total_mw.log10() + self.rng.normal();
            let snr = tr.sinr_db + self.rng.normal() * 0.5;
            let gnss_ok = self
                .gnss
                .iter()
                .find(|g| g.drone == self.links[li].drone)
                .and_then(|g| g.last)
                .is_none_or(|s| s.fix != GnssFix::None);
            let pos = self.reported_position(vpos);
            let l = &mut self.links[li];
            if lq <= LOST_WINDOW_LQ_PCT {
                l.lost_run = l.lost_run.saturating_add(1);
            } else {
                l.lost_run = 0;
            }
            l.failsafe = l.lost_run >= c.failsafe_windows;
            let ev = LinkTelemetry {
                vehicle: hstr20(&l.vehicle),
                link: c.kind.to_wire(),
                band: c.band.to_wire(),
                center_hz: l.center_hz.round() as u64,
                rssi_dbm: clamp_i16(rssi),
                snr_cdb: clamp_i16(snr * 10.0),
                lq_pct: lq,
                tx_power_dbm: if c.kind == LinkKindCfg::Control {
                    c.gcs_tx_dbm
                } else {
                    c.vehicle_tx_dbm
                }
                .round()
                .clamp(i8::MIN as f64, i8::MAX as f64) as i8,
                window_ms: self.link_ms.min(u32::MAX as u64) as u32,
                packets_expected: expected,
                packets_lost: lost,
                failsafe: l.failsafe,
                position: gnss_ok.then_some(pos),
            };
            out.push((t_ms, Src::Gcs(l.gcs), Event::LinkTelemetry(ev)));
        }
    }
}

fn clamp_i16(x: f64) -> i16 {
    x.round().clamp(i16::MIN as f64, i16::MAX as f64) as i16
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn packet_success_curve_points() {
        assert!((packet_success(5.0, 5.0) - 0.9).abs() < 1e-12);
        assert!((packet_success(5.0 - 9f64.ln(), 5.0) - 0.5).abs() < 1e-12);
        assert!(packet_success(8.0, 5.0) > 0.99);
        assert!(packet_success(-5.0, 5.0) < 0.001);
        let mut last = 0.0;
        for i in -40..60 {
            let p = packet_success(i as f64 * 0.5, 5.0);
            assert!(p >= last && (0.0..=1.0).contains(&p));
            last = p;
        }
    }

    #[test]
    fn mixture_rules() {
        let (s, n) = (mw(-80.0), mw(-100.0));
        let clean = LinkWorld::psr_mix(s, n, 5.0, &[], None);
        assert!(clean > 0.999);
        // An always-on source equal to the signal: SINR about 0 dB, nearly all lost.
        let floor = LinkWorld::psr_mix(s, n, 5.0, &[(1.0, mw(-80.0))], None);
        assert!(floor < 0.07, "{floor}");
        // The same source reaching 30% of packets costs about 30% of them.
        let part = LinkWorld::psr_mix(s, n, 5.0, &[(0.3, mw(-80.0))], None);
        assert!((part - (clean * (1.0 - 0.3 * (1.0 - floor / clean)))).abs() < 1e-12);
        assert!((part - 0.72).abs() < 0.02, "{part}");
        // A weak source (20 dB under the signal) costs nothing measurable.
        let weak = LinkWorld::psr_mix(s, n, 5.0, &[(0.3, mw(-101.0))], None);
        assert!(clean - weak < 0.001);
        // Leaving a source out restores the clean value.
        let skipped = LinkWorld::psr_mix(s, n, 5.0, &[(0.3, mw(-80.0))], Some(0));
        assert_eq!(skipped, clean);
    }
}
