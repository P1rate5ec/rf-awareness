//! The streaming engine: scores, states, episodes and live likely-cause output.

use crate::cause::{AttrInput, Attribution, Evidence, attribute, episode_mean_position};
use crate::config::Config;
use crate::context::ContextStore;
use crate::eval::{Evaluation, PredictedPoint, TruthPoint, evaluate};
use crate::geo::{LatLon, distance_m};
use crate::score::{GnssInputs, gnss_raw_score, link_raw_score, next_state, smooth};
use rfn_types::{
    Band, Event, GeoPoint, GnssFix, GnssStatus, HealthSubject, LinkCause, LinkHealth, LinkState,
    LinkTelemetry, NodeId,
};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// A receive-only sensor node: where it is and which bands it observes.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct NodeInfo {
    pub id: NodeId,
    pub position: LatLon,
    pub bands: Vec<Band>,
}

/// One point of a subject's timeline: the score and the inputs behind it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TimelinePoint {
    pub t_unix_ns: u64,
    /// Smoothed score, 0 to 100.
    pub score: f64,
    /// Score of this sample alone, before smoothing.
    pub raw_score: f64,
    pub state: LinkState,
    /// Live likely cause at this time (`None` while healthy).
    pub cause: LinkCause,
    pub confidence: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rssi_dbm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub snr_db: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lq_pct: Option<f64>,
    /// Packet loss in the sample window, percent.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub loss_pct: Option<f64>,
    #[serde(default)]
    pub failsafe: bool,
    /// Ground distance from the ground station (or the first logged position), m.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub distance_m: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fix: Option<GnssFix>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sats_used: Option<u8>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cn0_dbhz: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub hdop: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub jamming_indicator: Option<u8>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub noise_per_ms: Option<u16>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub position: Option<LatLon>,
}

/// A degradation episode: a stretch of time outside the Good state.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Episode {
    /// 1-based, in start-time order within one call to [`Engine::episodes`].
    pub id: u32,
    pub vehicle: String,
    pub subject: HealthSubject,
    pub band: Band,
    pub start_unix_ns: u64,
    /// Time of the last sample outside Good.
    pub end_unix_ns: u64,
    /// True while the subject has not yet recovered.
    pub open: bool,
    pub min_score: f64,
    pub worst_state: LinkState,
    /// Likely cause (R14: never certain).
    pub likely_cause: LinkCause,
    /// Confidence in the likely cause, always below 1.0.
    pub confidence: f64,
    /// Next most likely class and its probability.
    pub runner_up: Option<(LinkCause, f64)>,
    /// Evidence in plain words.
    pub evidence: Vec<Evidence>,
    /// Whether sensor-node observations were available.
    pub node_data_used: bool,
    pub mean_position: Option<LatLon>,
}

impl Episode {
    pub fn duration_s(&self) -> f64 {
        self.end_unix_ns.saturating_sub(self.start_unix_ns) as f64 / 1e9
    }
}

/// Current state of one subject.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LinkSnapshot {
    pub vehicle: String,
    pub subject: HealthSubject,
    pub band: Band,
    pub score: f64,
    pub state: LinkState,
    pub cause: LinkCause,
    pub confidence: f64,
    pub in_episode: bool,
    pub last_update_unix_ns: u64,
    pub position: Option<LatLon>,
}

struct Open {
    start_idx: usize,
    last_bad_idx: usize,
    last_attr_ns: u64,
    attr: Option<Attribution>,
}

struct Subject {
    vehicle: heapless::String<20>,
    band: Band,
    center_hz: u64,
    ema: Option<f64>,
    state: LinkState,
    last_ns: u64,
    stale: bool,
    noise_min: Option<f64>,
    last_pos: Option<GeoPoint>,
    timeline: Vec<TimelinePoint>,
    open: Option<Open>,
}

type Key = (String, HealthSubject);

/// Streaming link-health engine. Deterministic: the same inputs in the same order give
/// the same outputs.
pub struct Engine {
    cfg: Config,
    nodes: Vec<NodeInfo>,
    ctx: ContextStore,
    subjects: BTreeMap<Key, Subject>,
    origins: BTreeMap<String, LatLon>,
    closed: Vec<Episode>,
}

fn secs_between(a_ns: u64, b_ns: u64) -> f64 {
    b_ns.saturating_sub(a_ns) as f64 / 1e9
}

fn blank_point(t_unix_ns: u64) -> TimelinePoint {
    TimelinePoint {
        t_unix_ns,
        score: 0.0,
        raw_score: 0.0,
        state: LinkState::Lost,
        cause: LinkCause::None,
        confidence: 0.0,
        rssi_dbm: None,
        snr_db: None,
        lq_pct: None,
        loss_pct: None,
        failsafe: false,
        distance_m: None,
        fix: None,
        sats_used: None,
        cn0_dbhz: None,
        hdop: None,
        jamming_indicator: None,
        noise_per_ms: None,
        position: None,
    }
}

impl Engine {
    pub fn new(cfg: Config, nodes: Vec<NodeInfo>) -> Self {
        Self {
            cfg,
            nodes,
            ctx: ContextStore::default(),
            subjects: BTreeMap::new(),
            origins: BTreeMap::new(),
            closed: Vec::new(),
        }
    }

    pub fn config(&self) -> &Config {
        &self.cfg
    }

    pub fn nodes(&self) -> &[NodeInfo] {
        &self.nodes
    }

    /// Feed one event. `node` is the node that observed or relayed it. Vehicle
    /// telemetry returns the subject's updated health; spectrum context returns nothing
    /// (it is used when episodes are attributed). Vehicle samples older than the
    /// subject's latest sample are ignored.
    pub fn ingest(&mut self, node: NodeId, t_unix_ns: u64, ev: &Event) -> Vec<LinkHealth> {
        match ev {
            Event::LinkTelemetry(lt) => self.on_link(t_unix_ns, lt).into_iter().collect(),
            Event::GnssStatus(g) => self.on_gnss(t_unix_ns, g).into_iter().collect(),
            Event::FloorRise(_) | Event::RfDetection(_) | Event::ChannelStats(_) => {
                self.ctx.push(node, t_unix_ns, ev);
                Vec::new()
            }
            _ => Vec::new(),
        }
    }

    fn distance(&mut self, vehicle: &str, pos: Option<GeoPoint>) -> (Option<LatLon>, Option<f64>) {
        let Some(p) = pos.map(LatLon::from) else {
            return (None, None);
        };
        let origin = match self.cfg.ground_station {
            Some(g) => g,
            None => *self.origins.entry(vehicle.to_string()).or_insert(p),
        };
        (Some(p), Some(distance_m(origin, p)))
    }

    fn on_link(&mut self, t: u64, lt: &LinkTelemetry) -> Option<LinkHealth> {
        let (position, dist) = self.distance(lt.vehicle.as_str(), lt.position);
        let key = (
            lt.vehicle.as_str().to_string(),
            HealthSubject::Link(lt.link),
        );
        let s = self.subjects.entry(key).or_insert_with(|| Subject {
            vehicle: lt.vehicle.clone(),
            band: lt.band,
            center_hz: lt.center_hz,
            ema: None,
            state: LinkState::Good,
            last_ns: t,
            stale: false,
            noise_min: None,
            last_pos: None,
            timeline: Vec::new(),
            open: None,
        });
        if t < s.last_ns {
            return None;
        }
        s.band = lt.band;
        s.center_hz = lt.center_hz;
        let snr_db = f64::from(lt.snr_cdb) / 10.0;
        let delivery = (lt.packets_expected > 0).then(|| {
            1.0 - f64::from(lt.packets_lost.min(lt.packets_expected))
                / f64::from(lt.packets_expected)
        });
        let raw = link_raw_score(
            &self.cfg.link,
            f64::from(lt.lq_pct.min(100)),
            snr_db,
            delivery,
            lt.failsafe,
        );
        let mut p = blank_point(t);
        p.raw_score = raw;
        p.rssi_dbm = Some(f64::from(lt.rssi_dbm));
        p.snr_db = Some(snr_db);
        p.lq_pct = Some(f64::from(lt.lq_pct.min(100)));
        p.loss_pct = delivery.map(|d| (1.0 - d) * 100.0);
        p.failsafe = lt.failsafe;
        p.distance_m = dist;
        p.position = position;
        s.last_pos = lt.position.or(s.last_pos);
        Some(advance(
            &self.cfg,
            &self.nodes,
            &self.ctx,
            &mut self.closed,
            s,
            HealthSubject::Link(lt.link),
            p,
            lt.failsafe,
        ))
    }

    fn on_gnss(&mut self, t: u64, g: &GnssStatus) -> Option<LinkHealth> {
        let (position, dist) = self.distance(g.vehicle.as_str(), g.position);
        let key = (g.vehicle.as_str().to_string(), HealthSubject::Gnss);
        let s = self.subjects.entry(key).or_insert_with(|| Subject {
            vehicle: g.vehicle.clone(),
            band: Band::GnssL1,
            center_hz: 1_575_420_000,
            ema: None,
            state: LinkState::Good,
            last_ns: t,
            stale: false,
            noise_min: None,
            last_pos: None,
            timeline: Vec::new(),
            open: None,
        });
        if t < s.last_ns {
            return None;
        }
        let noise = f64::from(g.noise_per_ms);
        if noise > 0.0 {
            s.noise_min = Some(s.noise_min.map_or(noise, |m| m.min(noise)));
        }
        let noise_ratio = match s.noise_min {
            Some(m) if m > 0.0 && noise > 0.0 => noise / m,
            _ => 1.0,
        };
        let x = GnssInputs {
            fix: g.fix,
            sats_used: f64::from(g.sats_used),
            hdop: f64::from(g.hdop_x100) / 100.0,
            cn0_dbhz: f64::from(g.cn0_cdbhz) / 10.0,
            jamming_indicator: f64::from(g.jamming_indicator),
            noise_ratio,
        };
        let mut p = blank_point(t);
        p.raw_score = gnss_raw_score(&self.cfg.gnss, &x);
        p.fix = Some(g.fix);
        p.sats_used = Some(g.sats_used);
        p.cn0_dbhz = Some(x.cn0_dbhz);
        p.hdop = Some(x.hdop);
        p.jamming_indicator = Some(g.jamming_indicator);
        p.noise_per_ms = Some(g.noise_per_ms);
        p.distance_m = dist;
        p.position = position;
        s.last_pos = g.position.or(s.last_pos);
        Some(advance(
            &self.cfg,
            &self.nodes,
            &self.ctx,
            &mut self.closed,
            s,
            HealthSubject::Gnss,
            p,
            false,
        ))
    }

    /// Advance time without a sample: marks subjects with no data for
    /// `stale_timeout_s` as Lost and closes episodes that have recovered. Returns the
    /// health of subjects whose state changed. Call it from a live clock; when replaying
    /// a log, do not call it past the end of the log.
    pub fn tick(&mut self, t_unix_ns: u64) -> Vec<LinkHealth> {
        let mut out = Vec::new();
        let stale_after = self.cfg.episode.stale_timeout_s;
        for ((_, subject), s) in &mut self.subjects {
            if t_unix_ns <= s.last_ns {
                continue;
            }
            if !s.stale && secs_between(s.last_ns, t_unix_ns) > stale_after {
                s.stale = true;
                s.ema = Some(0.0);
                let p = blank_point(t_unix_ns);
                out.push(advance_with(
                    &self.cfg,
                    &self.nodes,
                    &self.ctx,
                    &mut self.closed,
                    s,
                    *subject,
                    p,
                    LinkState::Lost,
                ));
            } else if s.state == LinkState::Good {
                maybe_close(
                    &self.cfg,
                    &self.nodes,
                    &self.ctx,
                    &mut self.closed,
                    s,
                    *subject,
                    t_unix_ns,
                );
            }
        }
        out
    }

    /// Current state of every subject, ordered by vehicle then subject.
    pub fn snapshot(&self) -> Vec<LinkSnapshot> {
        self.subjects
            .iter()
            .map(|((vehicle, subject), s)| {
                let last = s.timeline.last();
                LinkSnapshot {
                    vehicle: vehicle.clone(),
                    subject: *subject,
                    band: s.band,
                    score: s.ema.unwrap_or(0.0),
                    state: s.state,
                    cause: last.map_or(LinkCause::None, |p| p.cause),
                    confidence: last.map_or(0.0, |p| p.confidence),
                    in_episode: s.open.is_some(),
                    last_update_unix_ns: s.last_ns,
                    position: s.last_pos.map(LatLon::from),
                }
            })
            .collect()
    }

    /// All degradation episodes so far, closed and still open, in start-time order.
    /// Open episodes are attributed on what has been seen so far.
    pub fn episodes(&self) -> Vec<Episode> {
        let mut out = self.closed.clone();
        for ((_, subject), s) in &self.subjects {
            if let Some(o) = &s.open {
                if let Some(e) = build_episode(
                    &self.cfg,
                    &self.nodes,
                    &self.ctx,
                    s,
                    *subject,
                    o.start_idx,
                    o.last_bad_idx,
                    true,
                ) {
                    out.push(e);
                }
            }
        }
        out.sort_by(|a, b| {
            (a.start_unix_ns, &a.vehicle, a.subject).cmp(&(b.start_unix_ns, &b.vehicle, b.subject))
        });
        for (i, e) in out.iter_mut().enumerate() {
            e.id = i as u32 + 1;
        }
        out
    }

    /// Score and inputs over time for one subject (empty when unknown).
    pub fn timeline(&self, vehicle: &str, subject: HealthSubject) -> &[TimelinePoint] {
        self.subjects
            .get(&(vehicle.to_string(), subject))
            .map_or(&[], |s| s.timeline.as_slice())
    }

    /// Every subject seen so far: (vehicle, subject, band).
    pub fn subjects(&self) -> Vec<(String, HealthSubject, Band)> {
        self.subjects
            .iter()
            .map(|((v, s), x)| (v.clone(), *s, x.band))
            .collect()
    }

    /// The engine's verdict over time, for evaluation: the final likely cause of the
    /// covering episode, or `None` outside episodes.
    pub fn predicted(&self) -> Vec<PredictedPoint> {
        let eps = self.episodes();
        let mut out = Vec::new();
        for ((vehicle, subject), s) in &self.subjects {
            for p in &s.timeline {
                let cause = eps
                    .iter()
                    .find(|e| {
                        e.vehicle == *vehicle
                            && e.subject == *subject
                            && e.start_unix_ns <= p.t_unix_ns
                            && p.t_unix_ns <= e.end_unix_ns
                    })
                    .map_or(LinkCause::None, |e| e.likely_cause);
                out.push(PredictedPoint {
                    t_unix_ns: p.t_unix_ns,
                    vehicle: vehicle.clone(),
                    subject: *subject,
                    cause,
                });
            }
        }
        out
    }

    /// Evaluate the engine's verdicts against a truth timeline.
    pub fn evaluate(&self, truth: &[TruthPoint]) -> Evaluation {
        evaluate(truth, &self.predicted(), self.cfg.episode.stale_timeout_s)
    }
}

#[allow(clippy::too_many_arguments)]
fn advance(
    cfg: &Config,
    nodes: &[NodeInfo],
    ctx: &ContextStore,
    closed: &mut Vec<Episode>,
    s: &mut Subject,
    subject: HealthSubject,
    p: TimelinePoint,
    forced_lost: bool,
) -> LinkHealth {
    let dt = secs_between(s.last_ns, p.t_unix_ns);
    let score = smooth(s.ema, p.raw_score, dt, cfg.episode.smoothing_tau_s);
    s.ema = Some(score);
    s.stale = false;
    let state = next_state(&cfg.episode, s.state, score, forced_lost);
    advance_with(cfg, nodes, ctx, closed, s, subject, p, state)
}

#[allow(clippy::too_many_arguments)]
fn advance_with(
    cfg: &Config,
    nodes: &[NodeInfo],
    ctx: &ContextStore,
    closed: &mut Vec<Episode>,
    s: &mut Subject,
    subject: HealthSubject,
    mut p: TimelinePoint,
    state: LinkState,
) -> LinkHealth {
    let t = p.t_unix_ns;
    s.state = state;
    s.last_ns = t;
    p.score = s.ema.unwrap_or(0.0);
    p.state = state;
    s.timeline.push(p);
    let idx = s.timeline.len() - 1;

    let (mut cause, mut confidence) = (LinkCause::None, 0.0);
    if state == LinkState::Good {
        maybe_close(cfg, nodes, ctx, closed, s, subject, t);
    } else {
        let start_idx = match &mut s.open {
            Some(o) => {
                o.last_bad_idx = idx;
                o.start_idx
            }
            None => {
                s.open = Some(Open {
                    start_idx: idx,
                    last_bad_idx: idx,
                    last_attr_ns: t,
                    attr: None,
                });
                idx
            }
        };
        let due = s.open.as_ref().is_some_and(|o| {
            o.attr.is_none() || secs_between(o.last_attr_ns, t) >= cfg.attribution.live_period_s
        });
        if due {
            let attr = attribute(&AttrInput {
                cfg,
                subject,
                band: s.band,
                center_hz: s.center_hz,
                points: &s.timeline,
                start_idx,
                end_idx: idx,
                ctx,
                nodes,
            });
            if let Some(o) = &mut s.open {
                o.attr = Some(attr);
                o.last_attr_ns = t;
            }
        }
        if let Some(a) = s.open.as_ref().and_then(|o| o.attr.as_ref()) {
            cause = a.cause;
            confidence = a.confidence;
        }
    }
    if let Some(last) = s.timeline.last_mut() {
        last.cause = cause;
        last.confidence = confidence;
    }
    LinkHealth {
        vehicle: s.vehicle.clone(),
        subject,
        band: s.band,
        score: s.ema.unwrap_or(0.0).round().clamp(0.0, 100.0) as u8,
        state,
        cause,
        confidence_milli: (confidence * 1000.0).round().clamp(0.0, 999.0) as u16,
        position: s.last_pos,
    }
}

/// Close the open episode once the subject has been Good for `merge_gap_s`.
fn maybe_close(
    cfg: &Config,
    nodes: &[NodeInfo],
    ctx: &ContextStore,
    closed: &mut Vec<Episode>,
    s: &mut Subject,
    subject: HealthSubject,
    now_ns: u64,
) {
    let Some(o) = &s.open else {
        return;
    };
    let last_bad_ns = s
        .timeline
        .get(o.last_bad_idx)
        .map_or(now_ns, |p| p.t_unix_ns);
    if secs_between(last_bad_ns, now_ns) < cfg.episode.merge_gap_s {
        return;
    }
    let (a, b) = (o.start_idx, o.last_bad_idx);
    s.open = None;
    if let Some(e) = build_episode(cfg, nodes, ctx, s, subject, a, b, false) {
        closed.push(e);
    }
}

#[allow(clippy::too_many_arguments)]
fn build_episode(
    cfg: &Config,
    nodes: &[NodeInfo],
    ctx: &ContextStore,
    s: &Subject,
    subject: HealthSubject,
    start_idx: usize,
    end_idx: usize,
    open: bool,
) -> Option<Episode> {
    let pts = s.timeline.get(start_idx..=end_idx)?;
    let (first, last) = (pts.first()?, pts.last()?);
    if secs_between(first.t_unix_ns, last.t_unix_ns) < cfg.episode.min_episode_s {
        return None;
    }
    let attr = attribute(&AttrInput {
        cfg,
        subject,
        band: s.band,
        center_hz: s.center_hz,
        points: &s.timeline,
        start_idx,
        end_idx,
        ctx,
        nodes,
    });
    Some(Episode {
        id: 0,
        vehicle: s.vehicle.as_str().to_string(),
        subject,
        band: s.band,
        start_unix_ns: first.t_unix_ns,
        end_unix_ns: last.t_unix_ns,
        open,
        min_score: pts.iter().map(|p| p.score).fold(100.0, f64::min),
        worst_state: pts.iter().map(|p| p.state).max().unwrap_or(LinkState::Good),
        likely_cause: attr.cause,
        confidence: attr.confidence,
        runner_up: attr.runner_up,
        evidence: attr.evidence,
        node_data_used: attr.node_data_used,
        mean_position: episode_mean_position(&s.timeline, start_idx, end_idx),
    })
}
