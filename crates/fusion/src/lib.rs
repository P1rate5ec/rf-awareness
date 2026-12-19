//! Track association for the RF awareness fusion server (plan section 4.5).
//!
//! Pure logic, no I/O and no database: the server feeds verified events in and gets
//! [`TrackUpdate`]s out.
//!
//! - **Remote ID tracks** are keyed by UAS ID and smoothed with a constant-velocity
//!   Kalman filter in a local ENU frame around the site origin ([`kalman`], [`geo`]).
//! - **RF emitter tracks** group RF detections across nodes by (band, class, hopping)
//!   within a time window; location is a coarse RSSI-weighted centroid of the detecting
//!   nodes plus an uncertainty radius. Each emitter is checked against active RID tracks;
//!   a drone-like emitter with no RID match is a "non-cooperative drone, possible"
//!   ([`Track::is_non_cooperative`]).
//! - **Lifecycle**: tentative -> confirmed -> coasting -> dropped, timeouts in
//!   [`LifecycleConfig`].
//! - **Privacy (R5)**: operator ID / location stay in [`PersonalInfo`]; [`Track`]
//!   serialises without them. Use [`redact_for_role`] for any outward view.
//!
//! Every track lists its contributing nodes ([`Track::sources`]) and human-readable
//! reasons for each association decision ([`Track::reasons`]).

pub mod geo;
pub mod kalman;
pub mod redact;

use std::collections::{BTreeMap, HashMap};

pub use geo::{Enu, LocalFrame};
pub use kalman::{CvKalman, KalmanConfig, KfState};
pub use redact::{
    LocationPrecision, OperatorView, Redacted, RedactedTrack, Role, redact_for_role,
    redact_operator, round_to_grid,
};
use rfn_types::{
    Band, Detection, EmitterClass, Event, GeoPoint, NodeId, PersonalInfo, RidObs, Timestamp,
    UasIdType,
};
use serde::{Deserialize, Serialize};

const NS_PER_S: f64 = 1e9;
/// Most reasons kept per track (oldest are dropped first).
pub const MAX_REASONS: usize = 16;

/// An event whose envelope signature and policy checks already passed.
#[derive(Clone, Debug, PartialEq)]
pub struct VerifiedEvent {
    pub node: NodeId,
    pub ts: Timestamp,
    pub event: Event,
}

/// Plan interface: ingest events, advance time.
pub trait Associator {
    fn ingest(&mut self, ev: &VerifiedEvent) -> Vec<TrackUpdate>;
    fn tick(&mut self, now: Timestamp) -> Vec<TrackUpdate>;
}

/// Known sensor node.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct NodeInfo {
    pub name: String,
    pub position: GeoPoint,
}

/// Node positions, needed to locate RF-only emitters.
#[derive(Clone, Debug, Default)]
pub struct NodeRegistry {
    nodes: HashMap<NodeId, NodeInfo>,
}

impl NodeRegistry {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn insert(&mut self, id: NodeId, info: NodeInfo) {
        self.nodes.insert(id, info);
    }
    pub fn get(&self, id: &NodeId) -> Option<&NodeInfo> {
        self.nodes.get(id)
    }
    pub fn iter(&self) -> impl Iterator<Item = (&NodeId, &NodeInfo)> {
        self.nodes.iter()
    }
    pub fn len(&self) -> usize {
        self.nodes.len()
    }
    pub fn is_empty(&self) -> bool {
        self.nodes.is_empty()
    }
}

/// Track lifecycle timeouts.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct LifecycleConfig {
    /// Observations needed to go tentative -> confirmed.
    pub confirm_hits: u32,
    /// A tentative track with no new observation for this long is dropped.
    pub tentative_timeout_s: f64,
    /// A confirmed track with no observation for this long starts coasting.
    pub coast_after_s: f64,
    /// A track with no observation for this long is dropped.
    pub drop_after_s: f64,
}

/// Fusion configuration.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct FusionConfig {
    /// Site origin for the ENU frame.
    pub origin: GeoPoint,
    pub kalman: KalmanConfig,
    pub rid_lifecycle: LifecycleConfig,
    pub emitter_lifecycle: LifecycleConfig,
    /// Detections of the same (band, class, hopping) within this window join one emitter.
    pub emitter_window_s: f64,
    /// Only these classes form emitter tracks.
    pub emitter_classes: Vec<EmitterClass>,
    /// A RID track correlates with an emitter if their last activity is within this window.
    pub rid_correlation_window_s: f64,
    /// Assumed detection range of a single node (uncertainty radius with one node), m.
    pub single_node_radius_m: f64,
    /// Extra margin on the multi-node uncertainty radius, m.
    pub multi_node_margin_m: f64,
}

impl FusionConfig {
    /// Defaults for a site centred on `origin`.
    pub fn new(origin: GeoPoint) -> Self {
        Self {
            origin,
            kalman: KalmanConfig::default(),
            rid_lifecycle: LifecycleConfig {
                confirm_hits: 3,
                tentative_timeout_s: 5.0,
                coast_after_s: 5.0,
                drop_after_s: 30.0,
            },
            emitter_lifecycle: LifecycleConfig {
                confirm_hits: 3,
                tentative_timeout_s: 10.0,
                coast_after_s: 10.0,
                drop_after_s: 60.0,
            },
            emitter_window_s: 10.0,
            emitter_classes: vec![EmitterClass::DroneControl, EmitterClass::DroneVideo],
            rid_correlation_window_s: 10.0,
            single_node_radius_m: 1500.0,
            multi_node_margin_m: 300.0,
        }
    }
}

/// Track identifier, unique within one [`Fusion`] instance.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub struct TrackId(pub u64);

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Lifecycle {
    Tentative,
    Confirmed,
    Coasting,
    Dropped,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum TrackKind {
    /// Cooperative drone broadcasting Remote ID.
    RemoteId {
        uas_id: String,
        uas_id_type: UasIdType,
    },
    /// RF-only emitter (no identity), grouped by band/class/hopping.
    RfEmitter {
        band: Band,
        class: EmitterClass,
        hopping: bool,
    },
}

/// One contributing node.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct SourceRef {
    pub node: NodeId,
    pub first_seen: Timestamp,
    pub last_seen: Timestamp,
    pub count: u32,
    /// Last received power, 0.1 dB units (RID: RSSI dBm x10; RF: detection power).
    pub last_power_cdb: i16,
}

/// Strength of an RF emitter <-> RID track association.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum MatchStrength {
    /// Time overlap and, if a node position is known, within one node's range. Weak.
    Possible,
    /// Two or more nodes and the RID position lies inside the emitter's uncertainty circle.
    Probable,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
pub struct RidMatch {
    pub track: TrackId,
    pub strength: MatchStrength,
}

/// Operator information from Remote ID. Personal information (R5): never serialised
/// with the track; resolve it with [`redact_for_role`].
#[derive(Clone, Debug, Default, PartialEq)]
pub struct OperatorInfo {
    pub operator_id: Option<PersonalInfo<heapless::String<20>>>,
    pub position: Option<PersonalInfo<GeoPoint>>,
}

/// A fused track. Serialises **without** operator information.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Track {
    pub id: TrackId,
    pub kind: TrackKind,
    pub lifecycle: Lifecycle,
    /// Contributing nodes.
    pub sources: Vec<SourceRef>,
    /// Kalman state (RID tracks only).
    pub kf: Option<KfState>,
    /// Best position estimate (RID: filtered; RF: node centroid).
    pub position: Option<GeoPoint>,
    /// 1-sigma (RID) or bounding (RF) horizontal uncertainty, metres.
    pub uncertainty_m: Option<f64>,
    pub confidence: f32,
    pub first_seen: Timestamp,
    pub last_seen: Timestamp,
    /// Observations (RID messages or RF detections) folded into this track.
    pub observations: u32,
    /// RF emitters only: the matched RID track, if any.
    pub rid_match: Option<RidMatch>,
    /// Why associations were made (newest last, capped at [`MAX_REASONS`]).
    pub reasons: Vec<String>,
    #[serde(skip)]
    pub operator: Option<OperatorInfo>,
}

impl Track {
    /// Contributing node ids.
    pub fn node_ids(&self) -> Vec<NodeId> {
        self.sources.iter().map(|s| s.node).collect()
    }

    /// Drone-like RF emitter, confirmed, with no matching Remote ID track:
    /// "non-cooperative drone, possible" (the key alert).
    pub fn is_non_cooperative(&self) -> bool {
        matches!(
            self.kind,
            TrackKind::RfEmitter {
                class: EmitterClass::DroneControl | EmitterClass::DroneVideo,
                ..
            }
        ) && self.lifecycle == Lifecycle::Confirmed
            && self.rid_match.is_none()
    }

    /// Duration between first and last observation, seconds.
    pub fn duration_s(&self) -> f64 {
        self.last_seen
            .unix_ns
            .saturating_sub(self.first_seen.unix_ns) as f64
            / NS_PER_S
    }

    fn reason(&mut self, r: String) {
        if self.reasons.len() >= MAX_REASONS {
            self.reasons.remove(0);
        }
        self.reasons.push(r);
    }

    fn touch_source(&mut self, node: NodeId, ts: Timestamp, power_cdb: i16) -> bool {
        if let Some(s) = self.sources.iter_mut().find(|s| s.node == node) {
            s.count += 1;
            if ts.unix_ns >= s.last_seen.unix_ns {
                s.last_seen = ts;
                s.last_power_cdb = power_cdb;
            }
            false
        } else {
            self.sources.push(SourceRef {
                node,
                first_seen: ts,
                last_seen: ts,
                count: 1,
                last_power_cdb: power_cdb,
            });
            true
        }
    }
}

/// What changed in a [`TrackUpdate`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
#[serde(tag = "change", rename_all = "snake_case")]
pub enum Change {
    Created,
    Updated,
    Lifecycle { from: Lifecycle, to: Lifecycle },
    RidMatch { matched: bool },
    Dropped,
}

/// A track snapshot after a change. Serialises without personal information.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct TrackUpdate {
    pub change: Change,
    pub track: Track,
}

struct RidState {
    track: Track,
    kf: Option<CvKalman>,
    kf_ns: u64,
}

struct EmitterState {
    track: Track,
    conf_sum: f64,
    rid_checked: bool,
    /// RID track this emitter was last matched to (keeps a friendly link's claim across
    /// short gaps).
    last_rid: Option<TrackId>,
}

/// The fusion engine. Implements [`Associator`].
pub struct Fusion {
    cfg: FusionConfig,
    frame: LocalFrame,
    registry: NodeRegistry,
    next_id: u64,
    rid: BTreeMap<String, RidState>,
    emitters: BTreeMap<TrackId, EmitterState>,
}

fn secs(a: &Timestamp, b: &Timestamp) -> f64 {
    (a.unix_ns as f64 - b.unix_ns as f64) / NS_PER_S
}

fn node_label(reg: &NodeRegistry, n: &NodeId) -> String {
    reg.get(n).map_or_else(|| n.to_string(), |i| i.name.clone())
}

impl Fusion {
    pub fn new(cfg: FusionConfig, registry: NodeRegistry) -> Self {
        Self {
            frame: LocalFrame::new(cfg.origin),
            cfg,
            registry,
            next_id: 1,
            rid: BTreeMap::new(),
            emitters: BTreeMap::new(),
        }
    }

    pub fn config(&self) -> &FusionConfig {
        &self.cfg
    }
    pub fn frame(&self) -> &LocalFrame {
        &self.frame
    }
    pub fn registry(&self) -> &NodeRegistry {
        &self.registry
    }
    /// Add or move a node at runtime.
    pub fn upsert_node(&mut self, id: NodeId, info: NodeInfo) {
        self.registry.insert(id, info);
    }

    /// All live (not dropped) tracks.
    pub fn tracks(&self) -> Vec<Track> {
        self.rid
            .values()
            .map(|s| s.track.clone())
            .chain(self.emitters.values().map(|s| s.track.clone()))
            .collect()
    }

    pub fn track(&self, id: TrackId) -> Option<&Track> {
        self.rid
            .values()
            .map(|s| &s.track)
            .chain(self.emitters.values().map(|s| &s.track))
            .find(|t| t.id == id)
    }

    fn alloc_id(&mut self) -> TrackId {
        let id = TrackId(self.next_id);
        self.next_id += 1;
        id
    }

    fn new_track(&mut self, kind: TrackKind, ts: Timestamp) -> Track {
        Track {
            id: self.alloc_id(),
            kind,
            lifecycle: Lifecycle::Tentative,
            sources: Vec::new(),
            kf: None,
            position: None,
            uncertainty_m: None,
            confidence: 0.3,
            first_seen: ts,
            last_seen: ts,
            observations: 0,
            rid_match: None,
            reasons: Vec::new(),
            operator: None,
        }
    }

    fn ingest_rid(
        &mut self,
        node: NodeId,
        ts: Timestamp,
        obs: &RidObs,
        out: &mut Vec<TrackUpdate>,
    ) {
        let key = obs.uas_id.as_str().to_owned();
        if key.is_empty() {
            // TODO(phase1): associate ID-less RID messages (Location-only packs) by MAC/session.
            return;
        }
        let created = !self.rid.contains_key(&key);
        if created {
            let mut t = self.new_track(
                TrackKind::RemoteId {
                    uas_id: key.clone(),
                    uas_id_type: obs.uas_id_type,
                },
                ts,
            );
            t.reason(format!("RID track keyed by UAS ID ({:?})", obs.uas_id_type));
            self.rid.insert(
                key.clone(),
                RidState {
                    track: t,
                    kf: None,
                    kf_ns: ts.unix_ns,
                },
            );
        }
        let label = node_label(&self.registry, &node);
        let cfg = self.cfg.clone();
        let frame = self.frame;
        let st = self.rid.get_mut(&key).expect("inserted above");
        let t = &mut st.track;
        if t.touch_source(node, ts, i16::from(obs.rssi_dbm) * 10) && !created {
            t.reason(format!(
                "also received by node {label} via {:?}",
                obs.transport
            ));
        } else if created {
            t.reason(format!(
                "first received by node {label} via {:?}",
                obs.transport
            ));
        }
        t.observations += 1;
        if ts.unix_ns > t.last_seen.unix_ns {
            t.last_seen = ts;
        }

        // Kalman update (stale/out-of-order messages are counted but not filtered).
        if let Some(p) = obs.ua_position {
            let has_alt = p.alt_dm.is_some();
            let z = frame.to_enu(&p);
            match st.kf.as_mut() {
                None => {
                    st.kf = Some(CvKalman::new(cfg.kalman, z, has_alt));
                    st.kf_ns = ts.unix_ns;
                }
                Some(kf) if ts.unix_ns >= st.kf_ns => {
                    kf.predict((ts.unix_ns - st.kf_ns) as f64 / NS_PER_S);
                    kf.update_position(z, has_alt);
                    st.kf_ns = ts.unix_ns;
                }
                Some(_) => {}
            }
        }
        if let (Some(kf), Some(speed), Some(trk)) = (st.kf.as_mut(), obs.speed_cms, obs.track_cdeg)
            && st.kf_ns == ts.unix_ns
        {
            let v = f64::from(speed) / 100.0;
            let dir = (f64::from(trk) / 100.0).to_radians();
            kf.update_velocity_en(v * dir.sin(), v * dir.cos());
            if let Some(vu) = obs.vertical_speed_cms {
                kf.update_velocity_u(f64::from(vu) / 100.0);
            }
        }
        if let Some(kf) = &st.kf {
            let s = kf.state();
            st.track.kf = Some(s);
            st.track.position = Some(frame.to_geo(s.pos, s.vertical_observed));
            st.track.uncertainty_m = Some(s.pos_std_m);
        }

        // Operator info: keep the latest broadcast values, still wrapped (R5).
        if obs.operator_id.is_some() || obs.operator_position.is_some() {
            let op = st.track.operator.get_or_insert_with(OperatorInfo::default);
            if let Some(id) = &obs.operator_id {
                op.operator_id = Some(id.clone());
            }
            if let Some(p) = obs.operator_position {
                op.position = Some(p);
            }
        }

        let t = &mut st.track;
        let mut change = if created {
            Change::Created
        } else {
            Change::Updated
        };
        let from = t.lifecycle;
        match t.lifecycle {
            Lifecycle::Tentative if t.observations >= cfg.rid_lifecycle.confirm_hits => {
                t.lifecycle = Lifecycle::Confirmed
            }
            Lifecycle::Coasting => t.lifecycle = Lifecycle::Confirmed,
            _ => {}
        }
        if from != t.lifecycle && !created {
            change = Change::Lifecycle {
                from,
                to: t.lifecycle,
            };
        }
        t.confidence = match t.lifecycle {
            Lifecycle::Tentative => 0.4,
            Lifecycle::Confirmed => 0.9,
            Lifecycle::Coasting => 0.6,
            Lifecycle::Dropped => 0.0,
        };
        out.push(TrackUpdate {
            change,
            track: t.clone(),
        });
    }

    fn ingest_detection(
        &mut self,
        node: NodeId,
        ts: Timestamp,
        d: &Detection,
        out: &mut Vec<TrackUpdate>,
    ) {
        if !self.cfg.emitter_classes.contains(&d.class) {
            return;
        }
        let window = self.cfg.emitter_window_s;
        let label = node_label(&self.registry, &node);
        // Phase 0: at most one live emitter per (band, class, hopping); join the most recent.
        // TODO(phase1): split by hop-pattern signature and centre frequency to separate
        // two simultaneous drones on the same band.
        let existing = self
            .emitters
            .values()
            .filter(|e| {
                matches!(e.track.kind, TrackKind::RfEmitter { band, class, hopping }
                    if band == d.band && class == d.class && hopping == d.hopping)
                    && e.track.lifecycle != Lifecycle::Dropped
                    && secs(&ts, &e.track.last_seen).abs() <= window
            })
            .max_by_key(|e| e.track.last_seen.unix_ns)
            .map(|e| e.track.id);

        let (id, created) = match existing {
            Some(id) => (id, false),
            None => {
                let mut t = self.new_track(
                    TrackKind::RfEmitter {
                        band: d.band,
                        class: d.class,
                        hopping: d.hopping,
                    },
                    ts,
                );
                t.reason(format!(
                    "new RF emitter: {:?}/{:?}{} first detected by node {label}",
                    d.band,
                    d.class,
                    if d.hopping { " (hopping)" } else { "" }
                ));
                let id = t.id;
                self.emitters.insert(
                    id,
                    EmitterState {
                        track: t,
                        conf_sum: 0.0,
                        rid_checked: false,
                        last_rid: None,
                    },
                );
                (id, true)
            }
        };
        let lc = self.cfg.emitter_lifecycle;
        let st = self.emitters.get_mut(&id).expect("present");
        let t = &mut st.track;
        if t.touch_source(node, ts, d.power_cdb) && !created {
            t.reason(format!(
                "node {label} joined: same band/class/hopping within {window:.0} s window"
            ));
        }
        t.observations += 1;
        if ts.unix_ns > t.last_seen.unix_ns {
            t.last_seen = ts;
        }
        st.conf_sum += f64::from(d.confidence_milli.min(1000)) / 1000.0;
        let from = t.lifecycle;
        match t.lifecycle {
            Lifecycle::Tentative if t.observations >= lc.confirm_hits => {
                t.lifecycle = Lifecycle::Confirmed
            }
            Lifecycle::Coasting => t.lifecycle = Lifecycle::Confirmed,
            _ => {}
        }
        self.locate_emitter(id);
        let st = self.emitters.get_mut(&id).expect("present");
        let t = &mut st.track;
        let nodes = t.sources.len() as f64;
        let cls = st.conf_sum / f64::from(t.observations.max(1));
        t.confidence = (cls * (0.5 + 0.25 * nodes).min(1.0)) as f32;
        let change = if created {
            Change::Created
        } else if from != t.lifecycle {
            Change::Lifecycle {
                from,
                to: t.lifecycle,
            }
        } else {
            Change::Updated
        };
        out.push(TrackUpdate {
            change,
            track: t.clone(),
        });
    }

    /// Coarse location: RSSI-weighted centroid of nodes heard within the window.
    fn locate_emitter(&mut self, id: TrackId) {
        let window = self.cfg.emitter_window_s;
        let Some(st) = self.emitters.get_mut(&id) else {
            return;
        };
        let t = &mut st.track;
        let recent: Vec<(Enu, f64)> = t
            .sources
            .iter()
            .filter(|s| secs(&t.last_seen, &s.last_seen) <= window)
            .filter_map(|s| {
                let p = self.registry.get(&s.node)?.position;
                Some((
                    self.frame.to_enu(&GeoPoint { alt_dm: None, ..p }),
                    f64::from(s.last_power_cdb) / 10.0,
                ))
            })
            .collect();
        if recent.is_empty() {
            t.position = None;
            t.uncertainty_m = None;
            return;
        }
        // Linear-power weights relative to the strongest node (avoids underflow).
        let max_db = recent.iter().map(|r| r.1).fold(f64::NEG_INFINITY, f64::max);
        let (mut se, mut sn, mut sw) = (0.0, 0.0, 0.0);
        for (p, db) in &recent {
            let w = 10f64.powf((db - max_db) / 10.0);
            se += w * p.e;
            sn += w * p.n;
            sw += w;
        }
        let c = Enu::new(se / sw, sn / sw, 0.0);
        let radius = if recent.len() == 1 {
            self.cfg.single_node_radius_m
        } else {
            recent
                .iter()
                .map(|(p, _)| p.horizontal_distance(&c))
                .fold(0.0, f64::max)
                + self.cfg.multi_node_margin_m
        };
        t.position = Some(self.frame.to_geo(c, false));
        t.uncertainty_m = Some(radius);
    }

    /// Re-evaluate every emitter's RID match; emits an update when it changes.
    ///
    /// Assignment is one-to-one per link class: a RID track explains at most one
    /// `DroneControl` and one `DroneVideo` emitter. Without that, a second, unknown drone
    /// on another band near a friendly RID drone was "explained" by the friendly track and
    /// never flagged as non-cooperative. Ties are broken in favour of the emitter that
    /// already holds (or last held) the match, so a friendly link does not lose its RID
    /// track to a newcomer; then confirmed before tentative, probable before possible,
    /// and the nearest centroid.
    fn correlate(&mut self, out: &mut Vec<TrackUpdate>) {
        struct Cand {
            emitter: TrackId,
            class: EmitterClass,
            m: RidMatch,
            why: String,
            key: (u8, u8, u8, u8, u64, u64),
        }
        let rids: Vec<(TrackId, Timestamp, Option<GeoPoint>, String)> = self
            .rid
            .values()
            .filter(|s| s.track.lifecycle != Lifecycle::Dropped)
            .map(|s| {
                let name = match &s.track.kind {
                    TrackKind::RemoteId { uas_id, .. } => uas_id.clone(),
                    TrackKind::RfEmitter { .. } => String::new(),
                };
                (s.track.id, s.track.last_seen, s.track.position, name)
            })
            .collect();
        let window = self.cfg.rid_correlation_window_s;
        let em_window = self.cfg.emitter_window_s;
        let mut cands: Vec<Cand> = Vec::new();
        for st in self.emitters.values() {
            let t = &st.track;
            let TrackKind::RfEmitter { class, .. } = t.kind else {
                continue;
            };
            let live_nodes = t
                .sources
                .iter()
                .filter(|s| secs(&t.last_seen, &s.last_seen) <= em_window)
                .count();
            for (rid_id, rid_seen, rid_pos, name) in &rids {
                if secs(&t.last_seen, rid_seen).abs() > window {
                    continue;
                }
                let (strength, dist, why) = match (rid_pos, t.position, t.uncertainty_m) {
                    (Some(rp), Some(ep), Some(radius)) => {
                        let dist = geo::horizontal_distance_m(rp, &ep);
                        if dist > radius {
                            continue;
                        }
                        if live_nodes >= 2 {
                            (
                                MatchStrength::Probable,
                                Some(dist),
                                format!(
                                    "RID {name} matched (probable): active within {window:.0} s, {dist:.0} m from \
                                     emitter centroid, inside {radius:.0} m radius, {live_nodes} nodes"
                                ),
                            )
                        } else {
                            (
                                MatchStrength::Possible,
                                Some(dist),
                                format!(
                                    "RID {name} matched (possible): active within {window:.0} s, within single-node \
                                     range ({dist:.0} m <= {radius:.0} m); single-node association is weak"
                                ),
                            )
                        }
                    }
                    _ => (
                        MatchStrength::Possible,
                        None,
                        format!(
                            "RID {name} matched (possible): active within {window:.0} s; location not checked \
                             (unknown node position or no RID position)"
                        ),
                    ),
                };
                let holds = t.rid_match.is_some_and(|m| m.track == *rid_id);
                let held = st.last_rid == Some(*rid_id);
                cands.push(Cand {
                    emitter: t.id,
                    class,
                    m: RidMatch {
                        track: *rid_id,
                        strength,
                    },
                    why,
                    key: (
                        u8::from(!holds),
                        u8::from(!held),
                        u8::from(t.lifecycle == Lifecycle::Tentative),
                        u8::from(strength != MatchStrength::Probable),
                        // Whole metres are enough to rank; unknown distance sorts last.
                        dist.map_or(u64::MAX, |d| d.max(0.0) as u64),
                        t.first_seen.unix_ns,
                    ),
                });
            }
        }
        cands.sort_by_key(|c| (c.key, c.emitter, c.m.track));
        let mut taken: Vec<(TrackId, EmitterClass, TrackId)> = Vec::new();
        let mut assigned: BTreeMap<TrackId, (RidMatch, String)> = BTreeMap::new();
        let mut blocked: BTreeMap<TrackId, String> = BTreeMap::new();
        for c in cands {
            if assigned.contains_key(&c.emitter) {
                continue;
            }
            if let Some((_, _, other)) = taken
                .iter()
                .find(|(r, cl, _)| *r == c.m.track && *cl == c.class)
            {
                blocked.entry(c.emitter).or_insert_with(|| {
                    let name = rids
                        .iter()
                        .find(|r| r.0 == c.m.track)
                        .map_or("", |r| r.3.as_str());
                    format!(
                        "RID {name} is near, but its {:?} link is already explained by emitter {}; \
                         a second {:?} emitter is a separate source",
                        c.class, other.0, c.class
                    )
                });
                continue;
            }
            taken.push((c.m.track, c.class, c.emitter));
            assigned.insert(c.emitter, (c.m, c.why));
        }
        for st in self.emitters.values_mut() {
            let t = &mut st.track;
            let best = assigned.remove(&t.id);
            let new = best.as_ref().map(|b| b.0);
            let no_rid = |t: &Track| {
                blocked.get(&t.id).cloned().unwrap_or_else(|| {
                    format!("no active RID track within {window:.0} s and range: no Remote ID")
                })
            };
            if let Some(m) = new {
                st.last_rid = Some(m.track);
            }
            if new != t.rid_match {
                t.rid_match = new;
                match best {
                    Some((_, why)) => t.reason(why),
                    None => {
                        let r = no_rid(t);
                        t.reason(r)
                    }
                }
                out.push(TrackUpdate {
                    change: Change::RidMatch {
                        matched: new.is_some(),
                    },
                    track: t.clone(),
                });
            } else if !st.rid_checked && new.is_none() {
                let r = no_rid(t);
                t.reason(r);
            }
            st.rid_checked = true;
        }
    }

    fn age_tracks(&mut self, now: Timestamp, out: &mut Vec<TrackUpdate>) {
        fn age(t: &mut Track, now: &Timestamp, lc: &LifecycleConfig) -> Option<Change> {
            let idle = secs(now, &t.last_seen);
            let from = t.lifecycle;
            let to = match from {
                Lifecycle::Tentative if idle > lc.tentative_timeout_s => Lifecycle::Dropped,
                Lifecycle::Confirmed if idle > lc.drop_after_s => Lifecycle::Dropped,
                Lifecycle::Confirmed if idle > lc.coast_after_s => Lifecycle::Coasting,
                Lifecycle::Coasting if idle > lc.drop_after_s => Lifecycle::Dropped,
                _ => from,
            };
            if to == from {
                return None;
            }
            t.lifecycle = to;
            t.reason(format!(
                "{from:?} -> {to:?} after {idle:.1} s without observations"
            ));
            match to {
                Lifecycle::Dropped => {
                    t.confidence = 0.0;
                    Some(Change::Dropped)
                }
                Lifecycle::Coasting => {
                    t.confidence *= 0.66;
                    Some(Change::Lifecycle { from, to })
                }
                _ => Some(Change::Lifecycle { from, to }),
            }
        }
        let rl = self.cfg.rid_lifecycle;
        let el = self.cfg.emitter_lifecycle;
        for st in self.rid.values_mut() {
            if let Some(c) = age(&mut st.track, &now, &rl) {
                out.push(TrackUpdate {
                    change: c,
                    track: st.track.clone(),
                });
            }
        }
        for st in self.emitters.values_mut() {
            if let Some(c) = age(&mut st.track, &now, &el) {
                out.push(TrackUpdate {
                    change: c,
                    track: st.track.clone(),
                });
            }
        }
        self.rid
            .retain(|_, s| s.track.lifecycle != Lifecycle::Dropped);
        self.emitters
            .retain(|_, s| s.track.lifecycle != Lifecycle::Dropped);
    }
}

impl Associator for Fusion {
    fn ingest(&mut self, ev: &VerifiedEvent) -> Vec<TrackUpdate> {
        let mut out = Vec::new();
        match &ev.event {
            Event::RidObservation(obs) => self.ingest_rid(ev.node, ev.ts, obs, &mut out),
            Event::RfDetection(d) => self.ingest_detection(ev.node, ev.ts, d, &mut out),
            // Floor rise, channel stats and health go straight to the alert engine;
            // own-link telemetry and link-health scores belong to the link-health function.
            Event::ChannelStats(_)
            | Event::FloorRise(_)
            | Event::Health(_)
            | Event::LinkTelemetry(_)
            | Event::GnssStatus(_)
            | Event::LinkHealth(_) => return out,
        }
        self.correlate(&mut out);
        out
    }

    fn tick(&mut self, now: Timestamp) -> Vec<TrackUpdate> {
        let mut out = Vec::new();
        self.age_tracks(now, &mut out);
        self.correlate(&mut out);
        out
    }
}
