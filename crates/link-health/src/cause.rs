//! Likely-cause attribution: an explainable evidence scorer.
//!
//! Each rule that fires adds a weight to one or more cause classes and records a line
//! of evidence in plain words. Class scores go through a softmax (with a fixed score
//! for "not determined") and the best class is reported with a confidence that is
//! capped below 1.0 (R14). The rules and weights are listed in `MODELS.md`.

use crate::config::Config;
use crate::context::{ContextStore, CtxEvent, CtxKind, wifi_channel_center_hz};
use crate::engine::{NodeInfo, TimelinePoint};
use crate::geo::{LatLon, distance_m};
use crate::{band_label, cause_label};
use rfn_types::{Band, EmitterClass, HealthSubject, LinkCause, LinkState, NodeId};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// One line of evidence.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Evidence {
    /// Class this evidence speaks about.
    pub cause: LinkCause,
    /// Evidence score added to that class (negative: speaks against it).
    pub weight: f64,
    /// Plain-language statement with the numbers behind it.
    pub text: String,
}

/// Evidence score and softmax probability of one class.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ClassScore {
    pub cause: LinkCause,
    pub score: f64,
    pub probability: f64,
}

/// Result of attributing one episode.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Attribution {
    /// Likely cause (`Unknown` when the evidence is weak).
    pub cause: LinkCause,
    /// Confidence in `cause`, 0 to `max_confidence` (never 1.0).
    pub confidence: f64,
    /// Next most likely named class and its probability.
    pub runner_up: Option<(LinkCause, f64)>,
    /// All candidate classes with their scores, best first.
    pub scores: Vec<ClassScore>,
    pub evidence: Vec<Evidence>,
    /// Whether sensor-node observations were available for this episode.
    pub node_data_used: bool,
}

/// Everything the scorer looks at.
pub struct AttrInput<'a> {
    pub cfg: &'a Config,
    pub subject: HealthSubject,
    pub band: Band,
    pub center_hz: u64,
    /// Whole timeline of the subject.
    pub points: &'a [TimelinePoint],
    /// Episode range in `points`, inclusive.
    pub start_idx: usize,
    pub end_idx: usize,
    pub ctx: &'a ContextStore,
    pub nodes: &'a [NodeInfo],
}

const LINK_CLASSES: [LinkCause; 6] = [
    LinkCause::RangeOrAntenna,
    LinkCause::CoChannelTraffic,
    LinkCause::WidebandNoise,
    LinkCause::NarrowbandInterferer,
    LinkCause::SweptInterferer,
    LinkCause::PulsedInterferer,
];
const GNSS_CLASSES: [LinkCause; 1] = [LinkCause::GnssDegradation];

struct Board {
    classes: &'static [LinkCause],
    scores: Vec<f64>,
    evidence: Vec<Evidence>,
}

impl Board {
    fn new(classes: &'static [LinkCause]) -> Self {
        Self {
            classes,
            scores: vec![0.0; classes.len()],
            evidence: Vec::new(),
        }
    }
    /// Add weight to a class without a new evidence line.
    fn bump(&mut self, cause: LinkCause, weight: f64) {
        if let Some(i) = self.classes.iter().position(|c| *c == cause) {
            self.scores[i] += weight;
        }
    }
    /// Add weight and record the evidence line.
    fn add(&mut self, cause: LinkCause, weight: f64, text: String) {
        self.bump(cause, weight);
        self.evidence.push(Evidence {
            cause,
            weight,
            text,
        });
    }
    fn note(&mut self, text: String) {
        self.evidence.push(Evidence {
            cause: LinkCause::Unknown,
            weight: 0.0,
            text,
        });
    }
}

// ---- small statistics helpers -------------------------------------------------------

fn sorted(v: &[f64]) -> Vec<f64> {
    let mut s: Vec<f64> = v.iter().copied().filter(|x| x.is_finite()).collect();
    s.sort_by(f64::total_cmp);
    s
}

/// Linear-interpolated percentile, `q` in 0..=1. `None` for an empty slice.
pub(crate) fn percentile(v: &[f64], q: f64) -> Option<f64> {
    let s = sorted(v);
    let n = s.len();
    if n == 0 {
        return None;
    }
    let pos = q.clamp(0.0, 1.0) * (n - 1) as f64;
    let lo = pos.floor() as usize;
    let hi = pos.ceil() as usize;
    let (a, b) = (*s.get(lo)?, *s.get(hi)?);
    Some(a + (b - a) * (pos - lo as f64))
}

pub(crate) fn median(v: &[f64]) -> Option<f64> {
    percentile(v, 0.5)
}

pub(crate) fn mean(v: &[f64]) -> Option<f64> {
    if v.is_empty() {
        None
    } else {
        Some(v.iter().sum::<f64>() / v.len() as f64)
    }
}

fn std_dev(v: &[f64]) -> Option<f64> {
    let m = mean(v)?;
    Some((v.iter().map(|x| (x - m).powi(2)).sum::<f64>() / v.len() as f64).sqrt())
}

/// Coefficient of variation (std / mean); `None` when undefined.
fn cv(v: &[f64]) -> Option<f64> {
    let m = mean(v)?;
    if m.abs() < 1e-12 {
        return None;
    }
    Some(std_dev(v)? / m.abs())
}

fn secs(ns: u64) -> f64 {
    ns as f64 / 1e9
}

/// Implied noise-plus-interference level (dBm) from RSSI and SNR, treating RSSI as the
/// total in-channel power: `N = RSSI - 10 log10(1 + 10^(SNR/10))`.
pub fn implied_noise_dbm(rssi_dbm: f64, snr_db: f64) -> f64 {
    rssi_dbm - 10.0 * (1.0 + 10f64.powf(snr_db / 10.0)).log10()
}

// ---- context analysis ---------------------------------------------------------------

/// What nodes near the vehicle saw in one band during the episode.
#[derive(Debug, Default)]
struct BandContext {
    /// Nodes that observe this band and are near the vehicle.
    covering_nodes: usize,
    /// Sustained floor rise: (reports, nodes, mean rise dB).
    floor_sustained: Option<(usize, usize, f64)>,
    /// On/off floor rise: (reports, median gap s, gaps regular).
    floor_bursty: Option<(usize, f64, bool)>,
    /// Persistent narrow detection: (count, centre Hz, bandwidth Hz, span s).
    narrow: Option<(usize, f64, f64, f64)>,
    /// Centre frequency moving steadily: (count, span Hz).
    swept: Option<(usize, f64)>,
    /// Detections that report bursts: (count, bursts per second, duty).
    pulsed: Option<(usize, f64, f64)>,
    /// Wide stationary noise-like detections: (count, bandwidth Hz).
    wide: Option<(usize, f64)>,
    /// Wi-Fi-class detections in the band.
    wifi_detections: usize,
    /// Wi-Fi-class detections overlapping the link's frequency: (count during the
    /// episode, per second during, per second before the episode when known).
    wifi_overlap: Option<(usize, f64, Option<f64>)>,
    /// Busiest overlapping Wi-Fi channel: (channel, frames/s in episode, frames/s before).
    wifi: Option<(u8, f64, Option<f64>)>,
}

impl BandContext {
    fn any_interference(&self, busy_fps: f64) -> bool {
        self.floor_sustained.is_some()
            || self.floor_bursty.is_some()
            || self.narrow.is_some()
            || self.swept.is_some()
            || self.pulsed.is_some()
            || self.wide.is_some()
            || self.wifi.is_some_and(|w| w.1 >= busy_fps)
            || self.wifi_overlap.is_some_and(|w| w.0 >= 3)
    }
}

fn node_near(nodes: &[NodeInfo], id: NodeId, pos: Option<LatLon>, radius_m: f64) -> bool {
    match (nodes.iter().find(|n| n.id == id), pos) {
        (Some(n), Some(p)) => distance_m(n.position, p) <= radius_m,
        // Unknown node position or unknown vehicle position: do not discard the data.
        _ => true,
    }
}

struct DetObs {
    t: f64,
    center_hz: f64,
    bw_hz: f64,
    duration_s: f64,
    burst_rate_hz: f64,
    class: EmitterClass,
}

impl DetObs {
    /// The detector reports on/off bursts (rate >= 0.1/s, on <= 70 % of the time):
    /// not a stationary emitter.
    fn bursting(&self) -> bool {
        self.burst_rate_hz >= 0.1 && self.burst_rate_hz * self.duration_s <= 0.7
    }
}

#[allow(clippy::too_many_lines)]
fn band_context(
    inp: &AttrInput<'_>,
    band: Band,
    pos: Option<LatLon>,
    hopping: bool,
) -> BandContext {
    let a = &inp.cfg.attribution;
    let t0 = inp.points.get(inp.start_idx).map_or(0, |p| p.t_unix_ns);
    let t1 = inp.points.get(inp.end_idx).map_or(t0, |p| p.t_unix_ns);
    let pad = (a.context_pad_s.max(0.0) * 1e9) as u64;
    let ep_len = (secs(t1) - secs(t0)).max(1.0);
    let near = |id: NodeId| node_near(inp.nodes, id, pos, a.node_radius_m);

    let mut out = BandContext {
        covering_nodes: inp
            .nodes
            .iter()
            .filter(|n| n.bands.contains(&band) && near(n.id))
            .count(),
        ..BandContext::default()
    };

    let window: Vec<&CtxEvent> = inp
        .ctx
        .range(t0.saturating_sub(pad), t1.saturating_add(pad))
        .iter()
        .filter(|e| near(e.node))
        .collect();

    // A Wi-Fi detection overlaps the link when the link's centre lies inside the
    // detected span; for a hopping link (or an unknown centre) any one in the band does.
    let link_hz = inp.center_hz as f64;
    let wifi_overlaps = |c: f64, bw: f64| -> bool {
        hopping || inp.center_hz == 0 || (c - link_hz).abs() <= bw / 2.0
    };
    let mut wifi_overlap_n = 0usize;

    // Floor rises, per node.
    let mut floors: BTreeMap<NodeId, Vec<(f64, f64, f64)>> = BTreeMap::new();
    let mut dets: BTreeMap<NodeId, Vec<DetObs>> = BTreeMap::new();
    for e in &window {
        match &e.kind {
            CtxKind::Floor {
                band: b,
                rise_db,
                duration_s,
            } if *b == band => {
                floors
                    .entry(e.node)
                    .or_default()
                    .push((secs(e.t_ns), *rise_db, *duration_s))
            }
            CtxKind::Det {
                band: b,
                center_hz,
                bw_hz,
                duration_s,
                burst_rate_hz,
                hopping: det_hopping,
                class,
            } if *b == band => {
                if *class == EmitterClass::Wifi {
                    out.wifi_detections += 1;
                    if wifi_overlaps(*center_hz, *bw_hz) {
                        wifi_overlap_n += 1;
                    }
                } else if !*det_hopping
                    && !matches!(
                        class,
                        EmitterClass::DroneControl
                            | EmitterClass::DroneVideo
                            | EmitterClass::Bluetooth
                    )
                {
                    dets.entry(e.node).or_default().push(DetObs {
                        t: secs(e.t_ns),
                        center_hz: *center_hz,
                        bw_hz: *bw_hz,
                        duration_s: *duration_s,
                        burst_rate_hz: *burst_rate_hz,
                        class: *class,
                    });
                }
            }
            _ => {}
        }
    }

    if wifi_overlap_n > 0 {
        let during_s = (secs(t1.saturating_add(pad)) - secs(t0.saturating_sub(pad))).max(1.0);
        let pre0 = t0.saturating_sub(((a.pre_window_s.max(0.0) * 3.0) * 1e9) as u64);
        let pre1 = t0.saturating_sub((a.pre_guard_s.max(0.0) * 1e9) as u64);
        let before = (pre1 > pre0).then(|| {
            let n = inp
                .ctx
                .range(pre0, pre1)
                .iter()
                .filter(|e| e.t_ns < pre1 && near(e.node))
                .filter(|e| {
                    matches!(&e.kind, CtxKind::Det { band: b, class: EmitterClass::Wifi, center_hz, bw_hz, .. }
                        if *b == band && wifi_overlaps(*center_hz, *bw_hz))
                })
                .count();
            n as f64 / (secs(pre1) - secs(pre0)).max(1.0)
        });
        out.wifi_overlap = Some((wifi_overlap_n, wifi_overlap_n as f64 / during_s, before));
    }

    let mut sustained_reports = 0usize;
    let mut sustained_nodes = 0usize;
    let mut sustained_rise = 0.0;
    for f in floors.values() {
        let n = f.len();
        let gaps: Vec<f64> = f.windows(2).map(|w| w[1].0 - w[0].0).collect();
        let restarts = f
            .windows(2)
            .filter(|w| w[1].2 < 0.7 * (w[1].0 - w[0].0))
            .count();
        let bursty = n >= 4 && restarts as f64 >= 0.7 * (n - 1) as f64;
        if bursty {
            let gap = median(&gaps).unwrap_or(0.0);
            let regular = cv(&gaps).is_some_and(|c| c <= 0.35);
            if out.floor_bursty.as_ref().is_none_or(|b| n > b.0) {
                out.floor_bursty = Some((n, gap, regular));
            }
        } else {
            sustained_reports += n;
            sustained_nodes += 1;
            sustained_rise += f.iter().map(|x| x.1).sum::<f64>();
        }
    }
    if sustained_reports > 0 {
        out.floor_sustained = Some((
            sustained_reports,
            sustained_nodes,
            sustained_rise / sustained_reports as f64,
        ));
    }

    // Detections, per node; keep the strongest pattern over nodes.
    for d in dets.values() {
        let n = d.len();
        let centers: Vec<f64> = d.iter().map(|x| x.center_hz).collect();
        let bws: Vec<f64> = d.iter().map(|x| x.bw_hz).collect();
        let bw = median(&bws).unwrap_or(0.0);
        let c_med = median(&centers).unwrap_or(0.0);
        let span_hz = centers.iter().copied().fold(f64::MIN, f64::max)
            - centers.iter().copied().fold(f64::MAX, f64::min);

        // Swept: consecutive steps mostly keep their direction and the centre covers a
        // span much wider than the signal itself.
        let diffs: Vec<f64> = centers.windows(2).map(|w| w[1] - w[0]).collect();
        let same = diffs
            .windows(2)
            .filter(|w| w[0] != 0.0 && w[0].signum() == w[1].signum())
            .count();
        let is_swept = n >= 5
            && diffs.len() >= 2
            && same as f64 >= 0.7 * (diffs.len() - 1) as f64
            && span_hz >= (4.0 * bw).max(2.0e6);
        if is_swept && out.swept.as_ref().is_none_or(|s| n > s.0) {
            out.swept = Some((n, span_hz));
        }

        // Pulsed: the detector itself reports a burst rate with a duty cycle below 0.7.
        let rates: Vec<f64> = d.iter().map(|x| x.burst_rate_hz).collect();
        let durs: Vec<f64> = d.iter().map(|x| x.duration_s).collect();
        let rate = median(&rates).unwrap_or(0.0);
        let duty = rate * median(&durs).unwrap_or(0.0);
        if n >= 2 && rate >= 0.1 && duty <= 0.7 && out.pulsed.as_ref().is_none_or(|p| n > p.0) {
            out.pulsed = Some((n, rate, duty));
        }

        if !is_swept {
            let dev: Vec<f64> = centers.iter().map(|c| (c - c_med).abs()).collect();
            let mad = median(&dev).unwrap_or(0.0);
            let first = d.first().map_or(0.0, |x| x.t);
            let last = d.last().map_or(0.0, |x| x.t + x.duration_s);
            let span_s = last - first;
            if bw <= a.narrow_bw_hz {
                if n >= 3
                    && mad <= bw.max(2.0e5)
                    && span_s >= 0.5 * ep_len
                    && out.narrow.as_ref().is_none_or(|x| n > x.0)
                {
                    out.narrow = Some((n, c_med, bw, span_s));
                }
            } else if n >= 2
                && d.iter()
                    .filter(|x| {
                        matches!(x.class, EmitterClass::Noise | EmitterClass::JammerLike)
                            && !x.bursting()
                    })
                    .count()
                    * 2
                    >= n
                && out.wide.as_ref().is_none_or(|x| n > x.0)
            {
                out.wide = Some((n, bw));
            }
        }
    }

    // Wi-Fi channel occupancy (2.4 GHz only).
    if band == Band::Ism2400 {
        let overlaps = |ch: u8| -> bool {
            if hopping || inp.center_hz == 0 {
                return true;
            }
            wifi_channel_center_hz(ch).is_some_and(|c| (c - inp.center_hz as f64).abs() <= 15.0e6)
        };
        let mut during: BTreeMap<u8, Vec<f64>> = BTreeMap::new();
        let mut before: BTreeMap<u8, Vec<f64>> = BTreeMap::new();
        for e in &window {
            if let CtxKind::Chan { channel, fps } = &e.kind {
                if overlaps(*channel) && e.t_ns >= t0 && e.t_ns <= t1 {
                    during.entry(*channel).or_default().push(*fps);
                }
            }
        }
        let pre0 = t0.saturating_sub(((a.pre_window_s.max(0.0) * 3.0) * 1e9) as u64);
        let pre1 = t0.saturating_sub((a.pre_guard_s.max(0.0) * 1e9) as u64);
        if pre1 > pre0 {
            for e in inp.ctx.range(pre0, pre1) {
                if let CtxKind::Chan { channel, fps } = &e.kind {
                    if overlaps(*channel) && near(e.node) && e.t_ns < pre1 {
                        before.entry(*channel).or_default().push(*fps);
                    }
                }
            }
        }
        for (ch, v) in &during {
            let m = mean(v).unwrap_or(0.0);
            if out.wifi.as_ref().is_none_or(|w| m > w.1) {
                out.wifi = Some((*ch, m, before.get(ch).and_then(|b| mean(b))));
            }
        }
    }
    out
}

fn mean_position(points: &[TimelinePoint]) -> Option<LatLon> {
    let ps: Vec<LatLon> = points.iter().filter_map(|p| p.position).collect();
    if ps.is_empty() {
        return None;
    }
    let n = ps.len() as f64;
    Some(LatLon {
        lat_deg: ps.iter().map(|p| p.lat_deg).sum::<f64>() / n,
        lon_deg: ps.iter().map(|p| p.lon_deg).sum::<f64>() / n,
        alt_m: None,
    })
}

/// Mean position of the points in an index range (inclusive).
pub fn episode_mean_position(points: &[TimelinePoint], s: usize, e: usize) -> Option<LatLon> {
    mean_position(points.get(s..=e).unwrap_or(&[]))
}

// ---- the scorer -----------------------------------------------------------------------

/// Attribute a likely cause to the episode described by `inp`.
pub fn attribute(inp: &AttrInput<'_>) -> Attribution {
    let ep = inp.points.get(inp.start_idx..=inp.end_idx).unwrap_or(&[]);
    let pos = mean_position(ep);
    let (mut board, node_data_used) = match inp.subject {
        HealthSubject::Link(kind) => {
            let hopping = inp.cfg.attribution.hopping_links.contains(&kind);
            let bc = band_context(inp, inp.band, pos, hopping);
            let used = bc.covering_nodes > 0 && !inp.ctx.is_empty();
            let mut b = Board::new(&LINK_CLASSES);
            link_rules(inp, ep, &bc, used, hopping, &mut b);
            (b, used)
        }
        HealthSubject::Gnss => {
            let bc = band_context(inp, Band::GnssL1, pos, false);
            let used = bc.covering_nodes > 0 && !inp.ctx.is_empty();
            let mut b = Board::new(&GNSS_CLASSES);
            gnss_rules(inp, ep, &bc, used, &mut b);
            (b, used)
        }
    };
    if !node_data_used {
        board.note(
            "No sensor-node observations for this band near the vehicle: the cause rests on \
             the vehicle's own log only, so confidence is capped lower."
                .to_string(),
        );
    }
    finish(inp.cfg, board, node_data_used)
}

fn finish(cfg: &Config, board: Board, node_data_used: bool) -> Attribution {
    let a = &cfg.attribution;
    let t = if a.temperature > 0.0 {
        a.temperature
    } else {
        1.0
    };
    let mut all: Vec<(LinkCause, f64)> = board
        .classes
        .iter()
        .copied()
        .zip(board.scores.iter().copied())
        .collect();
    all.push((LinkCause::Unknown, a.unknown_score));
    let mx = all.iter().map(|x| x.1).fold(f64::MIN, f64::max);
    let exps: Vec<f64> = all.iter().map(|x| ((x.1 - mx) / t).exp()).collect();
    let z: f64 = exps.iter().sum();
    let mut scores: Vec<ClassScore> = all
        .iter()
        .zip(&exps)
        .map(|((c, s), e)| ClassScore {
            cause: *c,
            score: *s,
            probability: e / z,
        })
        .collect();
    // Best first; stable, so ties keep the fixed class order.
    scores.sort_by(|x, y| y.probability.total_cmp(&x.probability));

    let cap = if node_data_used {
        a.max_confidence
    } else {
        a.max_confidence.min(a.max_confidence_logs_only)
    }
    .clamp(0.0, 0.999);
    let named: Vec<&ClassScore> = scores
        .iter()
        .filter(|s| s.cause != LinkCause::Unknown)
        .collect();
    let p_unknown = scores
        .iter()
        .find(|s| s.cause == LinkCause::Unknown)
        .map_or(0.0, |s| s.probability);
    let best = named.first().copied();
    let (cause, confidence, runner_up) = match best {
        Some(b) if b.probability >= a.min_confidence && b.probability >= p_unknown => (
            b.cause,
            b.probability.min(cap),
            named.get(1).map(|r| (r.cause, r.probability)),
        ),
        _ => (
            LinkCause::Unknown,
            p_unknown.min(cap),
            best.map(|b| (b.cause, b.probability)),
        ),
    };
    Attribution {
        cause,
        confidence,
        runner_up,
        scores,
        evidence: board.evidence,
        node_data_used,
    }
}

struct LinkFeat {
    rssi: f64,
    snr: f64,
    nf: f64,
    lq: f64,
    dist: Option<f64>,
}

fn link_feat(points: &[&TimelinePoint]) -> Option<LinkFeat> {
    let rssi: Vec<f64> = points.iter().filter_map(|p| p.rssi_dbm).collect();
    let snr: Vec<f64> = points.iter().filter_map(|p| p.snr_db).collect();
    let nf: Vec<f64> = points
        .iter()
        .filter_map(|p| Some(implied_noise_dbm(p.rssi_dbm?, p.snr_db?)))
        .collect();
    let lq: Vec<f64> = points.iter().filter_map(|p| p.lq_pct).collect();
    let dist: Vec<f64> = points.iter().filter_map(|p| p.distance_m).collect();
    Some(LinkFeat {
        rssi: median(&rssi)?,
        snr: median(&snr)?,
        nf: median(&nf)?,
        lq: mean(&lq)?,
        dist: median(&dist),
    })
}

#[allow(clippy::too_many_lines)]
fn link_rules(
    inp: &AttrInput<'_>,
    ep: &[TimelinePoint],
    bc: &BandContext,
    node_data_used: bool,
    hopping: bool,
    b: &mut Board,
) {
    use LinkCause as C;
    let a = &inp.cfg.attribution;
    let band = band_label(inp.band);
    let Some(first) = ep.first() else {
        return;
    };
    let t0 = secs(first.t_unix_ns);

    // The vehicle's own log.
    let mut bad: Vec<&TimelinePoint> = ep
        .iter()
        .filter(|p| p.state != LinkState::Good && p.rssi_dbm.is_some())
        .collect();
    if bad.is_empty() {
        bad = ep.iter().filter(|p| p.rssi_dbm.is_some()).collect();
    }
    let before = inp.points.get(..inp.start_idx).unwrap_or(&[]);
    let hist: Vec<&TimelinePoint> = before
        .iter()
        .filter(|p| {
            let t = secs(p.t_unix_ns);
            p.rssi_dbm.is_some() && t >= t0 - a.reference_window_s && t <= t0 - a.pre_guard_s
        })
        .collect();
    let pre: Vec<&TimelinePoint> = hist
        .iter()
        .copied()
        .filter(|p| secs(p.t_unix_ns) >= t0 - a.pre_window_s)
        .collect();
    let stale = ep.iter().filter(|p| p.rssi_dbm.is_none()).count();
    if stale > 0 {
        b.note(format!(
            "Telemetry stopped arriving during the episode ({stale} gap marker(s)); the link \
             is scored as lost while it is silent."
        ));
    }

    let feat = link_feat(&bad);
    let hist_nf: Vec<f64> = hist
        .iter()
        .filter_map(|p| Some(implied_noise_dbm(p.rssi_dbm?, p.snr_db?)))
        .collect();
    let hist_rssi: Vec<f64> = hist.iter().filter_map(|p| p.rssi_dbm).collect();
    let hist_dist: Vec<f64> = hist.iter().filter_map(|p| p.distance_m).collect();
    let nf_ref = percentile(&hist_nf, 0.10);
    let rssi_ref = percentile(&hist_rssi, 0.90);
    let dist_ref = percentile(&hist_dist, 0.25);
    let pre_feat = link_feat(&pre);

    let mut noise_rise: Option<f64> = None;
    if let Some(f) = &feat {
        if let (Some(nf_ref), Some(rssi_ref)) = (nf_ref, rssi_ref) {
            let rise = f.nf - nf_ref;
            let drop = rssi_ref - f.rssi;
            noise_rise = Some(rise);
            if rise >= a.noise_rise_db {
                let k = (rise / (2.0 * a.noise_rise_db.max(0.1))).clamp(0.0, 1.5);
                let d_rssi = pre_feat.as_ref().map_or(-drop, |p| f.rssi - p.rssi);
                b.add(
                    C::WidebandNoise,
                    1.5 * k,
                    format!(
                        "Implied noise level (RSSI and SNR combined) rose {rise:.0} dB above \
                         the flight's quiet level while RSSI changed by {d_rssi:+.0} dB: more \
                         noise or interference in the channel, not a weaker signal."
                    ),
                );
                for c in [
                    C::CoChannelTraffic,
                    C::NarrowbandInterferer,
                    C::SweptInterferer,
                    C::PulsedInterferer,
                ] {
                    b.bump(c, 0.3 * k);
                }
                b.bump(C::RangeOrAntenna, -1.5);
            } else if rise < 2.0 && f.snr < inp.cfg.link.snr_full_db {
                b.add(
                    C::RangeOrAntenna,
                    2.0,
                    format!(
                        "SNR fell to {:.0} dB while the implied noise level stayed within \
                         {:.0} dB of the flight's quiet level: the signal got weaker, the \
                         noise did not rise.",
                        f.snr,
                        rise.abs().max(1.0)
                    ),
                );
            }
            // A weaker signal only explains the episode when SNR is low and the noise
            // did not rise.
            let weak_signal = f.snr < inp.cfg.link.snr_full_db && rise < a.noise_rise_db;
            if weak_signal && drop >= 6.0 {
                b.add(
                    C::RangeOrAntenna,
                    (drop / 10.0).min(1.5),
                    format!(
                        "RSSI was {drop:.0} dB below the strongest level seen earlier in the \
                         flight ({:.0} dBm against {rssi_ref:.0} dBm).",
                        f.rssi
                    ),
                );
            }
            if let (true, Some(d), Some(dr)) = (weak_signal, f.dist, dist_ref) {
                let ratio = d / dr.max(10.0);
                if ratio >= 1.3 {
                    let expect = 20.0 * ratio.log10();
                    let fits = (expect - drop).abs() <= 8.0;
                    b.add(
                        C::RangeOrAntenna,
                        if fits { 1.5 } else { 1.0 },
                        format!(
                            "Vehicle was about {d:.0} m from the ground station, {ratio:.1} \
                             times further than earlier in the flight{}.",
                            if fits {
                                format!(
                                    "; free-space loss for that change is {expect:.0} dB, close \
                                     to the RSSI drop"
                                )
                            } else {
                                String::new()
                            }
                        ),
                    );
                }
            }
        } else {
            b.note(
                "No healthy period before this episode to compare against, so signal and \
                 noise changes could not be separated."
                    .to_string(),
            );
        }

        // Partial LQ loss at steady SNR on a hopping link.
        if let Some(p) = &pre_feat {
            let lq_drop = p.lq - f.lq;
            let snr_drop = p.snr - f.snr;
            let quiet = noise_rise.is_none_or(|r| r < a.noise_rise_db);
            if hopping && (35.0..=93.0).contains(&f.lq) && lq_drop >= 5.0 && snr_drop < 3.0 && quiet
            {
                b.add(
                    C::NarrowbandInterferer,
                    2.5,
                    format!(
                        "Link quality fell to {:.0} % while SNR held within {:.0} dB on a \
                         frequency-hopping link: a share of the hop channels is being hit, \
                         the rest are clean.",
                        f.lq,
                        snr_drop.abs().max(1.0)
                    ),
                );
                b.bump(C::PulsedInterferer, 1.0);
            }
        }

        // Regular LQ dips visible at the telemetry rate.
        let lq: Vec<(f64, f64)> = ep
            .iter()
            .filter_map(|p| Some((secs(p.t_unix_ns), p.lq_pct?)))
            .collect();
        let vals: Vec<f64> = lq.iter().map(|x| x.1).collect();
        if let (Some(m), Some(sd)) = (mean(&vals), std_dev(&vals)) {
            let downs: Vec<f64> = lq
                .windows(2)
                .filter(|w| w[0].1 >= m && w[1].1 < m)
                .map(|w| w[1].0)
                .collect();
            let gaps: Vec<f64> = downs.windows(2).map(|w| w[1] - w[0]).collect();
            if sd >= 10.0 && gaps.len() >= 3 && cv(&gaps).is_some_and(|c| c <= 0.3) {
                b.add(
                    C::PulsedInterferer,
                    1.5,
                    format!(
                        "Link quality dips repeat about every {:.1} s.",
                        median(&gaps).unwrap_or(0.0)
                    ),
                );
            }
        }
    } else {
        b.note("No signal measurements inside the episode.".to_string());
    }

    // What the nodes near the vehicle saw.
    if let Some((n, nodes, rise)) = bc.floor_sustained {
        let text = format!(
            "{n} noise-floor rise report(s) from {nodes} sensor node(s) near the vehicle \
             in the {band} band, mean rise {rise:.0} dB, sustained."
        );
        match bc.pulsed {
            // A floor-rise detector averages over its time constant, so a source that
            // switches on and off faster than that also reads as a sustained rise. With
            // a bursting emitter detected in the same band the rise does not tell the
            // two apart: it is shared between them.
            Some((_, rate, _)) => {
                b.add(
                    C::WidebandNoise,
                    1.25,
                    format!(
                        "{text} A bursting emitter ({rate:.1} bursts per second) was also \
                         detected; a rise like this fits either, so it counts half for each."
                    ),
                );
                b.bump(C::PulsedInterferer, 1.25);
            }
            None => b.add(C::WidebandNoise, 2.5, text),
        }
    }
    if let Some((n, gap, regular)) = bc.floor_bursty {
        b.add(
            C::PulsedInterferer,
            3.5,
            format!(
                "The noise floor in the {band} band switched on and off {n} times near the \
                 vehicle{}.",
                if regular {
                    format!(", about every {gap:.1} s")
                } else {
                    ", at irregular intervals".to_string()
                }
            ),
        );
    }
    if let Some((n, rate, duty)) = bc.pulsed {
        b.add(
            C::PulsedInterferer,
            3.5,
            format!(
                "{n} detection(s) of a bursting emitter in the {band} band: about {rate:.1} \
                 bursts per second, on for {:.0} % of the time.",
                duty * 100.0
            ),
        );
    }
    if let Some((n, span)) = bc.swept {
        b.add(
            C::SweptInterferer,
            3.5,
            format!(
                "{n} detections whose centre frequency moved steadily across {:.0} MHz of \
                 the {band} band.",
                span / 1e6
            ),
        );
    }
    if let Some((n, centre, bw, span_s)) = bc.narrow {
        b.add(
            C::NarrowbandInterferer,
            3.0,
            format!(
                "A narrow detection (about {:.0} kHz wide) stayed at {:.1} MHz for {span_s:.0} s \
                 ({n} reports).",
                bw / 1e3,
                centre / 1e6
            ),
        );
    }
    if let Some((n, bw)) = bc.wide {
        b.add(
            C::WidebandNoise,
            1.0,
            format!(
                "{n} noise-like detection(s) about {:.0} MHz wide in the {band} band.",
                bw / 1e6
            ),
        );
    }
    if let Some((ch, fps, pre_fps)) = bc.wifi {
        if fps >= a.wifi_busy_fps {
            match pre_fps {
                Some(p) if fps < 1.5 * p => b.add(
                    C::CoChannelTraffic,
                    1.0,
                    format!(
                        "Wi-Fi channel {ch} carried about {fps:.0} frames per second, but it \
                         was as busy ({p:.0}) before the episode while the link was healthy."
                    ),
                ),
                _ => b.add(
                    C::CoChannelTraffic,
                    3.0,
                    format!(
                        "Wi-Fi channel {ch}, overlapping the link, carried about {fps:.0} \
                         frames per second during the episode{}.",
                        pre_fps.map_or(String::new(), |p| format!(" ({p:.0} before it)"))
                    ),
                ),
            }
        }
    }
    match bc.wifi_overlap {
        Some((n, rate, before)) if n >= 3 => match before {
            Some(p) if rate < 1.5 * p => b.add(
                C::CoChannelTraffic,
                1.0,
                format!(
                    "{n} Wi-Fi-class detection(s) overlapping the link's frequency during the \
                     episode, but about as many ({:.1} against {rate:.1} per second) before it \
                     while the link was healthy.",
                    p
                ),
            ),
            _ => b.add(
                C::CoChannelTraffic,
                3.0,
                format!(
                    "{n} Wi-Fi-class detection(s) overlapping the link's frequency in the {band} \
                     band during the episode ({rate:.1} per second{}).",
                    before.map_or(String::new(), |p| format!(", {p:.1} per second before it"))
                ),
            ),
        },
        _ => {}
    }
    if bc.wifi_detections >= 3 && bc.wifi_overlap.is_none_or(|w| w.0 < 3) {
        b.add(
            C::CoChannelTraffic,
            0.5,
            format!(
                "{} Wi-Fi-class detections in the {band} band near the vehicle.",
                bc.wifi_detections
            ),
        );
    }
    if node_data_used && !bc.any_interference(a.wifi_busy_fps) {
        b.add(
            C::RangeOrAntenna,
            1.0,
            format!(
                "{} sensor node(s) observing the {band} band near the vehicle reported no \
                 floor rise, no interferer detection and no heavy or overlapping Wi-Fi \
                 traffic.",
                bc.covering_nodes
            ),
        );
    }
}

fn gnss_rules(
    inp: &AttrInput<'_>,
    ep: &[TimelinePoint],
    bc: &BandContext,
    node_data_used: bool,
    b: &mut Board,
) {
    use LinkCause as C;
    let a = &inp.cfg.attribution;
    let Some(first) = ep.first() else {
        return;
    };
    let t0 = secs(first.t_unix_ns);
    let bad: Vec<&TimelinePoint> = {
        let v: Vec<&TimelinePoint> = ep.iter().filter(|p| p.state != LinkState::Good).collect();
        if v.is_empty() { ep.iter().collect() } else { v }
    };
    let pre: Vec<&TimelinePoint> = inp
        .points
        .get(..inp.start_idx)
        .unwrap_or(&[])
        .iter()
        .filter(|p| {
            let t = secs(p.t_unix_ns);
            t >= t0 - a.pre_window_s && t <= t0 - a.pre_guard_s
        })
        .collect();
    let med = |pts: &[&TimelinePoint], f: &dyn Fn(&TimelinePoint) -> Option<f64>| {
        median(&pts.iter().filter_map(|p| f(p)).collect::<Vec<f64>>())
    };
    let jam = |p: &TimelinePoint| p.jamming_indicator.map(f64::from);
    let noise = |p: &TimelinePoint| p.noise_per_ms.map(f64::from);
    let cn0 = |p: &TimelinePoint| p.cn0_dbhz;
    let sats = |p: &TimelinePoint| p.sats_used.map(f64::from);

    let mut indicated = false;
    if let Some(j) = med(&bad, &jam) {
        let jp = med(&pre, &jam);
        if j >= 2.0 * inp.cfg.gnss.jam_ok || jp.is_some_and(|p| j - p >= 40.0) {
            indicated = true;
            b.add(
                C::GnssDegradation,
                2.0,
                format!(
                    "The receiver's interference indicator read {j:.0} of 255{}.",
                    jp.map_or(String::new(), |p| format!(" ({p:.0} before the episode)"))
                ),
            );
        }
    }
    if let (Some(n), Some(np)) = (med(&bad, &noise), med(&pre, &noise)) {
        if np > 0.0 && n >= 1.2 * np {
            indicated = true;
            b.add(
                C::GnssDegradation,
                1.0,
                format!(
                    "The receiver's noise indicator rose {:.0} % over its level before the \
                     episode.",
                    (n / np - 1.0) * 100.0
                ),
            );
        }
    }
    if let (Some(c), Some(cp)) = (med(&bad, &cn0), med(&pre, &cn0)) {
        if cp - c >= 4.0 {
            b.add(
                C::GnssDegradation,
                0.8,
                format!(
                    "Mean C/N0 of the satellites in use fell {:.0} dB, to {c:.0} dB-Hz.",
                    cp - c
                ),
            );
        }
    }
    if let Some((n, nodes, rise)) = bc.floor_sustained {
        indicated = true;
        b.add(
            C::GnssDegradation,
            2.5,
            format!(
                "{n} noise-floor rise report(s) in the GNSS L1 band from {nodes} sensor \
                 node(s) near the vehicle, mean rise {rise:.0} dB."
            ),
        );
    }
    if let Some((n, _, _)) = bc.floor_bursty {
        indicated = true;
        b.add(
            C::GnssDegradation,
            2.5,
            format!("The noise floor in the GNSS L1 band switched on and off {n} times."),
        );
    }
    let det_count = bc.narrow.map_or(0, |x| x.0)
        + bc.swept.map_or(0, |x| x.0)
        + bc.wide.map_or(0, |x| x.0)
        + bc.pulsed.map_or(0, |x| x.0);
    if det_count > 0 {
        indicated = true;
        b.add(
            C::GnssDegradation,
            1.5,
            format!("{det_count} detection(s) of an emitter inside the GNSS L1 band."),
        );
    }
    if !indicated {
        let s = med(&bad, &sats);
        b.note(format!(
            "Reception got worse{} without the receiver's noise or interference indicators \
             moving{}: this fits sky obstruction, antenna shadowing or poor satellite \
             geometry, which this report does not classify.",
            s.map_or(String::new(), |s| format!(" ({s:.0} satellites in use)")),
            if node_data_used {
                " and without a floor rise at the sensor nodes"
            } else {
                ""
            }
        ));
    }
}

/// One-line plain-language statement of an attribution (R14 wording).
pub fn describe(a: &Attribution) -> String {
    match a.cause {
        LinkCause::None => "healthy".to_string(),
        LinkCause::Unknown => "likely cause not determined".to_string(),
        c => format!(
            "likely cause {}, confidence {:.2}",
            cause_label(c),
            a.confidence
        ),
    }
}
