//! Rule evaluation, cooldown/dedup and quiet hours.

use crate::config::{AlertConfig, Condition, RuleConfig, Severity};
use crate::geofence::Polygon;
use crate::{Alert, AlertKind};
use fusion::{Lifecycle, OperatorInfo, Track, TrackKind, TrackUpdate, VerifiedEvent};
use rfn_types::{Band, EmitterClass, Event, FloorRise, NodeId, Timestamp};
use std::collections::{HashMap, HashSet};

const NS: u64 = 1_000_000_000;

/// Human label for a band, for alert text.
pub fn band_label(b: Band) -> &'static str {
    match b {
        Band::Ism900 => "900 MHz",
        Band::Ism2400 => "2.4 GHz",
        Band::Ism5800 => "5.8 GHz",
        Band::GnssL1 => "GNSS L1",
        Band::Other => "other-band",
    }
}

fn class_label(c: EmitterClass) -> &'static str {
    match c {
        EmitterClass::DroneControl => "drone control link",
        EmitterClass::DroneVideo => "drone video link",
        EmitterClass::Wifi => "Wi-Fi",
        EmitterClass::Bluetooth => "Bluetooth",
        EmitterClass::PttRadio => "PTT radio",
        EmitterClass::JammerLike => "wideband interference",
        EmitterClass::Noise => "noise",
        EmitterClass::Unknown => "unknown emitter",
    }
}

struct Candidate {
    kind: AlertKind,
    subject: String,
    title: String,
    text: String,
}

/// The rule engine. Feed it track updates, verified events and periodic ticks.
pub struct AlertEngine {
    cfg: AlertConfig,
    zones: Vec<Option<Polygon>>,
    last_fired: HashMap<(usize, String), u64>,
    node_names: HashMap<NodeId, String>,
    last_health: HashMap<NodeId, u64>,
    offline: HashSet<NodeId>,
    next_id: u64,
    suppressed_quiet: u64,
    suppressed_cooldown: u64,
}

impl AlertEngine {
    /// Build from a validated config (see [`AlertConfig::from_toml`]).
    pub fn new(cfg: AlertConfig) -> Self {
        let zones = cfg
            .rules
            .iter()
            .map(|r| match &r.condition {
                Condition::DroneInZone { polygon, .. } => Polygon::new(polygon),
                _ => None,
            })
            .collect();
        Self {
            cfg,
            zones,
            last_fired: HashMap::new(),
            node_names: HashMap::new(),
            last_health: HashMap::new(),
            offline: HashSet::new(),
            next_id: 1,
            suppressed_quiet: 0,
            suppressed_cooldown: 0,
        }
    }

    pub fn config(&self) -> &AlertConfig {
        &self.cfg
    }

    /// Register a node for offline monitoring (its clock starts at `now`) and its name.
    pub fn watch_node(&mut self, node: NodeId, name: impl Into<String>, now: Timestamp) {
        self.node_names.insert(node, name.into());
        self.last_health.entry(node).or_insert(now.unix_ns);
    }

    /// Set a node's display name (used in alert text) without monitoring it.
    pub fn name_node(&mut self, node: NodeId, name: impl Into<String>) {
        self.node_names.insert(node, name.into());
    }

    /// Take display names from a fusion node registry.
    pub fn name_nodes(&mut self, reg: &fusion::NodeRegistry) {
        for (id, info) in reg.iter() {
            self.node_names.insert(*id, info.name.clone());
        }
    }

    /// (suppressed by quiet hours, suppressed by cooldown) counters.
    pub fn suppressed(&self) -> (u64, u64) {
        (self.suppressed_quiet, self.suppressed_cooldown)
    }

    fn node_name(&self, n: &NodeId) -> String {
        self.node_names
            .get(n)
            .cloned()
            .unwrap_or_else(|| n.to_string())
    }

    /// Evaluate track-based rules (`drone_without_remote_id`, `drone_in_zone`).
    pub fn on_track_update(&mut self, u: &TrackUpdate) -> Vec<Alert> {
        let t = &u.track;
        if t.lifecycle == Lifecycle::Dropped {
            return Vec::new();
        }
        let mut out = Vec::new();
        for idx in 0..self.cfg.rules.len() {
            let cand = match &self.cfg.rules[idx].condition {
                Condition::DroneWithoutRemoteId {
                    bands,
                    min_duration_s,
                } => self.eval_nc(t, bands, *min_duration_s),
                Condition::DroneInZone {
                    zone,
                    include_rf_emitters,
                    ..
                } => self.eval_zone(idx, t, zone, *include_rf_emitters),
                _ => None,
            };
            if let Some(c) = cand {
                let op = matches!(t.kind, TrackKind::RemoteId { .. })
                    .then(|| t.operator.clone())
                    .flatten();
                self.fire(idx, t.last_seen, c, Some(t), None, op, &mut out);
            }
        }
        out
    }

    fn eval_nc(&self, t: &Track, bands: &[Band], min_duration_s: f64) -> Option<Candidate> {
        let TrackKind::RfEmitter { band, class, .. } = t.kind else {
            return None;
        };
        if !t.is_non_cooperative()
            || t.duration_s() < min_duration_s
            || !(bands.is_empty() || bands.contains(&band))
        {
            return None;
        }
        let names: Vec<String> = t.sources.iter().map(|s| self.node_name(&s.node)).collect();
        Some(Candidate {
            kind: AlertKind::DroneWithoutRemoteId,
            subject: format!("track:{}", t.id.0),
            title: "Drone without Remote ID (possible)".into(),
            text: format!(
                "Possible drone without Remote ID: {} {} seen by {} node(s) ({}) for {:.0} s. See dashboard.",
                band_label(band),
                class_label(class),
                names.len(),
                names.join(", "),
                t.duration_s()
            ),
        })
    }

    fn eval_zone(&self, idx: usize, t: &Track, zone: &str, include_rf: bool) -> Option<Candidate> {
        let poly = self.zones[idx].as_ref()?;
        let what = match &t.kind {
            TrackKind::RemoteId { uas_id, .. } => format!("Remote ID drone {uas_id}"),
            TrackKind::RfEmitter { band, class, .. } if include_rf => {
                format!(
                    "{} {} (coarse location)",
                    band_label(*band),
                    class_label(*class)
                )
            }
            TrackKind::RfEmitter { .. } => return None,
        };
        let pos = t.position?;
        // A single (possibly corrupt) message is not enough: wait for a confirmed track.
        if t.lifecycle == Lifecycle::Tentative || !poly.contains(&pos) {
            return None;
        }
        Some(Candidate {
            kind: AlertKind::DroneInZone,
            subject: format!("track:{}", t.id.0),
            title: format!("Drone in zone: {zone}"),
            text: format!("{what} inside zone {zone}. See dashboard."),
        })
    }

    /// Evaluate event-based rules (`floor_rise`) and record node health.
    pub fn on_event(&mut self, ev: &VerifiedEvent) -> Vec<Alert> {
        let mut out = Vec::new();
        match &ev.event {
            Event::Health(_) => {
                self.last_health.insert(ev.node, ev.ts.unix_ns);
                self.offline.remove(&ev.node);
            }
            Event::FloorRise(fr) => {
                for idx in 0..self.cfg.rules.len() {
                    if let Condition::FloorRise {
                        bands,
                        min_delta_db,
                        min_duration_ms,
                    } = &self.cfg.rules[idx].condition
                        && let Some(c) =
                            self.eval_floor(ev.node, fr, bands, *min_delta_db, *min_duration_ms)
                    {
                        self.fire(idx, ev.ts, c, None, Some(ev.node), None, &mut out);
                    }
                }
            }
            _ => {}
        }
        out
    }

    fn eval_floor(
        &self,
        node: NodeId,
        fr: &FloorRise,
        bands: &[Band],
        min_db: f64,
        min_ms: u32,
    ) -> Option<Candidate> {
        let delta = f64::from(i32::from(fr.current_cdb) - i32::from(fr.baseline_cdb)) / 10.0;
        if delta < min_db
            || fr.duration_ms < min_ms
            || !(bands.is_empty() || bands.contains(&fr.band))
        {
            return None;
        }
        let name = self.node_name(&node);
        Some(Candidate {
            kind: AlertKind::FloorRise,
            subject: format!("node:{node}:{:?}", fr.band),
            title: format!("Possible {} interference", band_label(fr.band)),
            text: format!(
                "Possible {} interference: noise floor up {delta:.1} dB for {:.0} s at node {name}. See dashboard.",
                band_label(fr.band),
                f64::from(fr.duration_ms) / 1000.0
            ),
        })
    }

    /// Evaluate time-based rules (`node_offline`). Call periodically (e.g. every second).
    pub fn tick(&mut self, now: Timestamp) -> Vec<Alert> {
        let mut out = Vec::new();
        for idx in 0..self.cfg.rules.len() {
            let Condition::NodeOffline { timeout_s } = self.cfg.rules[idx].condition else {
                continue;
            };
            let timeout_ns = (timeout_s * 1e9) as u64;
            let mut late: Vec<(NodeId, u64)> = self
                .last_health
                .iter()
                .filter(|(n, last)| {
                    now.unix_ns.saturating_sub(**last) > timeout_ns && !self.offline.contains(n)
                })
                .map(|(n, l)| (*n, *l))
                .collect();
            late.sort();
            for (node, last) in late {
                let name = self.node_name(&node);
                let c = Candidate {
                    kind: AlertKind::NodeOffline,
                    subject: format!("node:{node}"),
                    title: format!("Node offline: {name}"),
                    text: format!(
                        "Node {name} has sent no health report for {:.0} s. Coverage may be reduced.",
                        now.unix_ns.saturating_sub(last) as f64 / 1e9
                    ),
                };
                if self.fire(idx, now, c, None, Some(node), None, &mut out) {
                    // One alert per outage; cleared by the next Health event.
                    self.offline.insert(node);
                }
            }
        }
        out
    }

    /// Apply quiet hours and cooldown; push the alert. Returns whether it fired.
    #[allow(clippy::too_many_arguments)]
    fn fire(
        &mut self,
        idx: usize,
        ts: Timestamp,
        c: Candidate,
        track: Option<&Track>,
        node: Option<NodeId>,
        operator: Option<OperatorInfo>,
        out: &mut Vec<Alert>,
    ) -> bool {
        let rule: &RuleConfig = &self.cfg.rules[idx];
        if rule.respect_quiet_hours
            && let Some(q) = &self.cfg.quiet_hours
            && rule.severity < q.min_severity
            && q.contains(ts.unix_ns)
        {
            self.suppressed_quiet += 1;
            tracing::debug!(rule = %rule.id, "alert suppressed by quiet hours");
            return false;
        }
        let key = (idx, c.subject.clone());
        if let Some(last) = self.last_fired.get(&key)
            && ts.unix_ns.saturating_sub(*last) < rule.cooldown_s.saturating_mul(NS)
        {
            self.suppressed_cooldown += 1;
            return false;
        }
        self.last_fired.insert(key, ts.unix_ns);
        let id = self.next_id;
        self.next_id += 1;
        out.push(Alert {
            id,
            rule_id: rule.id.clone(),
            kind: c.kind,
            severity: rule.severity,
            ts,
            subject: c.subject,
            title: c.title,
            text: c.text,
            sinks: rule.sinks.clone(),
            track_id: track.map(|t| t.id),
            node,
            location: track.and_then(|t| t.position),
            location_uncertainty_m: track.and_then(|t| t.uncertainty_m),
            operator,
        });
        true
    }
}

impl Severity {
    /// Upper-case label for alert text, e.g. "HIGH".
    pub fn label(self) -> &'static str {
        match self {
            Severity::Info => "INFO",
            Severity::Low => "LOW",
            Severity::Medium => "MEDIUM",
            Severity::High => "HIGH",
            Severity::Critical => "CRITICAL",
        }
    }
}
