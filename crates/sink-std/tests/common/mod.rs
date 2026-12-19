//! Shared by the scenario test and the `scenario_cot` example: run a shipped
//! `rfn-sim` scenario through `fusion` and `link-health` and collect their outputs.
#![allow(dead_code)]

use std::collections::HashMap;
use std::path::PathBuf;

use fusion::geo::geo_point;
use fusion::{
    Associator, Change, Enu, Fusion, FusionConfig, LocalFrame, NodeInfo, NodeRegistry, TrackId,
    TrackUpdate, VerifiedEvent,
};
use link_health::{Engine, Episode, LatLon};
use rfn_sim::scenario::resolve_position;
use rfn_sim::{Scenario, Simulator, VecSink, parse_node_id};
use rfn_types::{LinkHealth, LinkState, Timestamp};

pub fn scenario_path(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../scenarios")
        .join(name)
}

pub struct Run {
    pub scenario: Scenario,
    pub events: VecSink,
    pub frame: LocalFrame,
    pub origin: rfn_types::GeoPoint,
}

pub fn simulate(name: &str) -> Run {
    let scenario = Scenario::load(scenario_path(name)).expect("scenario loads");
    let mut sim = Simulator::new(&scenario).expect("simulator builds");
    let mut events = VecSink::default();
    sim.run(&mut events);
    let o = scenario.site.origin;
    let origin = geo_point(o.lat, o.lon, Some(o.alt_m));
    Run {
        scenario,
        events,
        frame: LocalFrame::new(origin),
        origin,
    }
}

fn node_positions(
    run: &Run,
) -> Vec<(
    rfn_types::NodeId,
    String,
    rfn_types::GeoPoint,
    Vec<rfn_types::Band>,
)> {
    run.scenario
        .nodes
        .iter()
        .map(|n| {
            let id = parse_node_id(&n.id).unwrap();
            let (e, nn, u) = resolve_position(run.scenario.site.origin, &n.position).unwrap();
            let pos = run.frame.to_geo(Enu::new(e, nn, u), true);
            let bands = n.sensors.sdr_bands.iter().map(|b| b.to_wire()).collect();
            (
                id,
                n.name.clone().unwrap_or_else(|| n.id.clone()),
                pos,
                bands,
            )
        })
        .collect()
}

/// Fusion track updates, thinned to at most one per track per `period_s` (lifecycle,
/// RID-match and drop changes always kept), as a TAK feed would be.
pub fn fused_updates(run: &Run, period_s: f64) -> Vec<TrackUpdate> {
    let mut reg = NodeRegistry::new();
    for (id, name, position, _) in node_positions(run) {
        reg.insert(id, NodeInfo { name, position });
    }
    let mut f = Fusion::new(FusionConfig::new(run.origin), reg);
    let period_ns = (period_s * 1e9) as u64;
    let mut last: HashMap<TrackId, u64> = HashMap::new();
    let mut out = Vec::new();
    let mut keep = |u: TrackUpdate, out: &mut Vec<TrackUpdate>| {
        let t = u.track.last_seen.unix_ns;
        let forced = !matches!(u.change, Change::Updated);
        let due = last
            .get(&u.track.id)
            .is_none_or(|&p| t.saturating_sub(p) >= period_ns);
        if forced || due {
            last.insert(u.track.id, t);
            out.push(u);
        }
    };
    let mut next_tick: Option<u64> = None;
    for e in &run.events.events {
        let t = e.ts.unix_ns;
        let nt = *next_tick.get_or_insert(t + 1_000_000_000);
        if t >= nt {
            for u in f.tick(Timestamp {
                unix_ns: nt,
                quality: e.ts.quality,
            }) {
                keep(u, &mut out);
            }
            next_tick = Some(nt + 1_000_000_000);
        }
        let v = VerifiedEvent {
            node: e.node,
            ts: e.ts,
            event: e.event.clone(),
        };
        for u in f.ingest(&v) {
            keep(u, &mut out);
        }
    }
    out
}

/// Link-health changes: every state change per subject, plus the episodes.
pub fn link_health(run: &Run) -> (Vec<(LinkHealth, u64)>, Vec<Episode>) {
    let nodes = node_positions(run)
        .into_iter()
        .map(|(id, _, p, bands)| link_health::NodeInfo {
            id,
            position: LatLon::new(fusion::geo::lat_deg(&p), fusion::geo::lon_deg(&p)),
            bands,
        })
        .collect();
    let mut eng = Engine::new(link_health::Config::default(), nodes);
    let mut last: HashMap<(String, rfn_types::HealthSubject), LinkState> = HashMap::new();
    let mut out = Vec::new();
    for e in &run.events.events {
        for h in eng.ingest(e.node, e.ts.unix_ns, &e.event) {
            let k = (h.vehicle.as_str().to_owned(), h.subject);
            if last.get(&k) != Some(&h.state) {
                last.insert(k, h.state);
                out.push((h, e.ts.unix_ns));
            }
        }
    }
    (out, eng.episodes())
}

pub const T0: u64 = 1_800_000_000_000_000_000;

pub fn ts(s: f64) -> Timestamp {
    Timestamp {
        unix_ns: T0 + (s * 1e9) as u64,
        quality: rfn_types::TimeQuality::Ntp,
    }
}

/// A confirmed Remote ID track at the Ajax demo site with a filter state.
pub fn rid_track(uas_id: &str) -> fusion::Track {
    let origin = geo_point(43.85, -79.03, Some(90.0));
    let frame = LocalFrame::new(origin);
    fusion::Track {
        id: TrackId(7),
        kind: fusion::TrackKind::RemoteId {
            uas_id: uas_id.to_owned(),
            uas_id_type: rfn_types::UasIdType::SerialNumber,
        },
        lifecycle: fusion::Lifecycle::Confirmed,
        sources: vec![fusion::SourceRef {
            node: rfn_types::NodeId([1; 16]),
            first_seen: ts(0.0),
            last_seen: ts(10.0),
            count: 10,
            last_power_cdb: -700,
        }],
        kf: Some(fusion::KfState {
            pos: Enu::new(100.0, 200.0, 60.0),
            vel: Enu::new(3.0, 4.0, 0.0),
            pos_std_m: 4.0,
            vertical_observed: true,
        }),
        position: Some(frame.to_geo(Enu::new(100.0, 200.0, 60.0), true)),
        uncertainty_m: Some(4.0),
        confidence: 0.9,
        first_seen: ts(0.0),
        last_seen: ts(10.0),
        observations: 10,
        rid_match: None,
        reasons: vec!["RID track keyed by UAS ID".into()],
        operator: None,
    }
}

/// A confirmed, unmatched 900 MHz drone-control emitter (non-cooperative, possible).
pub fn rf_track() -> fusion::Track {
    let mut t = rid_track("x");
    t.id = TrackId(9);
    t.kind = fusion::TrackKind::RfEmitter {
        band: rfn_types::Band::Ism900,
        class: rfn_types::EmitterClass::DroneControl,
        hopping: true,
    };
    t.kf = None;
    t.uncertainty_m = Some(250.0);
    t
}
