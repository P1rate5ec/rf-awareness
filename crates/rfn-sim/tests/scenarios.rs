//! Integration tests: shipped scenarios, determinism, Remote ID / RF behaviour,
//! clock injection, validation messages and JSON-lines output.

use std::path::PathBuf;

use rfn_sim::{
    JsonlSink, Scenario, ScenarioError, SimEvent, Simulator, VecSink, parse_node_id, read_jsonl,
};
use rfn_types::{Band, EmitterClass, Event, NodeId};

fn scenarios_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../scenarios")
}

fn run_file(name: &str) -> VecSink {
    let sc = Scenario::load(scenarios_dir().join(name)).expect("scenario loads");
    run(&sc)
}

fn run(sc: &Scenario) -> VecSink {
    let mut sim = Simulator::new(sc).expect("simulator builds");
    let mut sink = VecSink::default();
    sim.run(&mut sink);
    assert!(sim.is_finished());
    sink
}

fn node(hex: &str) -> NodeId {
    parse_node_id(hex).unwrap()
}

fn rid_count(events: &[SimEvent], n: NodeId) -> usize {
    events
        .iter()
        .filter(|e| e.node == n && matches!(e.event, Event::RidObservation(_)))
        .count()
}

fn is_drone_event(ev: &Event) -> bool {
    match ev {
        Event::RidObservation(_) => true,
        Event::RfDetection(d) => matches!(
            d.class,
            EmitterClass::DroneControl | EmitterClass::DroneVideo
        ),
        _ => false,
    }
}

const N1: &str = "00000000000000000000000000000001";
const N2: &str = "00000000000000000000000000000002";

/// A hovering RID drone, one node 100 m away and one 30 km away.
fn rid_scenario() -> Scenario {
    Scenario::from_toml_str(
        r#"
[scenario]
name = "rid-range"
duration_s = 120
seed = 3

[site]
name = "t"
origin = { lat = 43.85, lon = -79.03 }

[[node]]
id = "00000000000000000000000000000001"
position = { east_m = 100, north_m = 0, alt_m = 2 }
sensors = { remote_id = true }

[[node]]
id = "00000000000000000000000000000002"
position = { east_m = 30000, north_m = 0, alt_m = 2 }
sensors = { remote_id = true, sdr_bands = ["ism900"] }

[[drone]]
id = "d1"
uas_id = "TEST-0001"
remote_id = true
operator_id = "OP-SECRET-1"
operator_position = { east_m = -10, north_m = -10 }
waypoints = [{ east_m = 0, north_m = 0, alt_m = 50 }]
"#,
    )
    .unwrap()
}

#[test]
fn shipped_scenarios_validate() {
    let mut n = 0;
    for entry in std::fs::read_dir(scenarios_dir()).unwrap() {
        let p = entry.unwrap().path();
        if p.extension().is_some_and(|e| e == "toml") {
            Scenario::load(&p).unwrap_or_else(|e| panic!("{}: {e}", p.display()));
            n += 1;
        }
    }
    assert!(n >= 3, "expected the three shipped scenarios, found {n}");
}

#[test]
fn same_seed_same_stream_hash() {
    let a = run_file("two-drones.toml");
    let b = run_file("two-drones.toml");
    assert!(!a.events.is_empty());
    assert_eq!(a.events, b.events);
    assert_eq!(a.stream_hash(), b.stream_hash());

    let mut sc = Scenario::load(scenarios_dir().join("two-drones.toml")).unwrap();
    sc.scenario.seed += 1;
    assert_ne!(
        run(&sc).stream_hash(),
        a.stream_hash(),
        "a different seed must change the stream"
    );
}

#[test]
fn determinism_holds_across_seeds_and_step_boundaries() {
    // Stepping manually must give the same stream as run(), for several seeds.
    for seed in [0, 1, 99, u64::MAX] {
        let mut sc = rid_scenario();
        sc.scenario.seed = seed;
        let full = run(&sc);
        let mut sim = Simulator::new(&sc).unwrap();
        let mut stepped = VecSink::default();
        let mut steps = 0;
        while sim.step(&mut stepped) {
            steps += 1;
        }
        assert_eq!(steps, 1200);
        assert_eq!(full.stream_hash(), stepped.stream_hash(), "seed {seed}");
    }
}

#[test]
fn rid_drone_about_1hz_in_range_and_none_out_of_range() {
    let sink = run(&rid_scenario());
    let near = rid_count(&sink.events, node(N1));
    let far = rid_count(&sink.events, node(N2));
    // 120 s at 1 Hz with +/-20 ms jitter; 100 m link has a large margin.
    assert!(
        (110..=125).contains(&near),
        "near node got {near} observations"
    );
    assert_eq!(far, 0, "node 30 km away must hear nothing");

    // Observations carry the UAS ID and wrap operator fields as PersonalInfo (R5).
    let obs = sink
        .events
        .iter()
        .find_map(|e| match &e.event {
            Event::RidObservation(o) => Some(o.clone()),
            _ => None,
        })
        .unwrap();
    assert_eq!(obs.uas_id.as_str(), "TEST-0001");
    let op = obs.operator_id.as_ref().expect("operator id present");
    assert_eq!(op.expose().as_str(), "OP-SECRET-1");
    assert!(
        !format!("{obs:?}").contains("OP-SECRET"),
        "Debug must not reveal operator id"
    );
    assert!(obs.operator_position.is_some());
    let pos = obs.ua_position.unwrap();
    assert!(
        (pos.lat_e7 - 438_500_000).abs() < 1_000,
        "lat {}",
        pos.lat_e7
    );
    assert_eq!(pos.alt_dm, Some(500));

    // Inter-arrival times at the near node are ~1 s.
    let ts: Vec<u64> = sink
        .events
        .iter()
        .filter(|e| e.node == node(N1) && matches!(e.event, Event::RidObservation(_)))
        .map(|e| e.ts.unix_ns)
        .collect();
    let median = {
        let mut d: Vec<u64> = ts.windows(2).map(|w| w[1] - w[0]).collect();
        d.sort();
        d[d.len() / 2]
    };
    assert!(
        (950_000_000..=1_050_000_000).contains(&median),
        "median gap {median} ns"
    );
}

#[test]
fn non_rid_drone_gives_rf_detections_only() {
    let sc = Scenario::from_toml_str(
        r#"
[scenario]
name = "rf-only"
duration_s = 60
seed = 5

[site]
name = "t"
origin = { lat = 43.85, lon = -79.03 }

[[node]]
id = "00000000000000000000000000000001"
position = { east_m = 200, north_m = 0 }
sensors = { remote_id = true, sdr_bands = ["ism900", "ism5800"] }

[[drone]]
id = "d2"
uas_id = "NO-RID"
remote_id = false
rf = { control = { band = "ism900", hop_rate_hz = 50, dwell_ms = 10 }, video = { band = "ism5800", bandwidth_hz = 20e6 } }
waypoints = [{ east_m = 0, north_m = 0, alt_m = 80 }, { east_m = 0, north_m = 300, alt_m = 80, speed_mps = 10 }]
"#,
    )
    .unwrap();
    let sink = run(&sc);
    let rid = sink
        .events
        .iter()
        .filter(|e| matches!(e.event, Event::RidObservation(_)))
        .count();
    assert_eq!(rid, 0);
    let ctl: Vec<_> = sink
        .events
        .iter()
        .filter_map(|e| match &e.event {
            Event::RfDetection(d) if d.class == EmitterClass::DroneControl => Some(d.clone()),
            _ => None,
        })
        .collect();
    assert!(
        ctl.len() >= 50,
        "expected ~60 control detections, got {}",
        ctl.len()
    );
    assert!(ctl.iter().all(|d| d.band == Band::Ism900
        && d.hopping
        && (902_000_000..=928_000_000).contains(&d.center_hz)));
    assert!(
        sink.events.iter().any(
            |e| matches!(&e.event, Event::RfDetection(d) if d.class == EmitterClass::DroneVideo)
        )
    );
}

#[test]
fn two_drones_scenario_shape() {
    let sink = run_file("two-drones.toml");
    // RID drone heard by all three nodes; non-RID drone visible on 900 MHz at all three.
    for n in [
        "a1000000000000000000000000000001",
        "a1000000000000000000000000000002",
        "a1000000000000000000000000000003",
    ] {
        let id = node(n);
        assert!(rid_count(&sink.events, id) > 100, "node {n}");
        assert!(sink.events.iter().any(|e| e.node == id
            && matches!(&e.event, Event::RfDetection(d) if d.band == Band::Ism900 && d.class == EmitterClass::DroneControl)));
    }
    // Every RID observation is from d1; nothing claims the non-RID drone's id.
    assert!(sink.events.iter().all(|e| match &e.event {
        Event::RidObservation(o) => o.uas_id.as_str() == "SIMRID0000000000001",
        _ => true,
    }));
}

#[test]
fn quiet_scenario_has_no_drone_events() {
    let sink = run_file("quiet-background.toml");
    assert!(sink.events.iter().all(|e| !is_drone_event(&e.event)));
    let health = sink
        .events
        .iter()
        .filter(|e| matches!(e.event, Event::Health(_)))
        .count();
    assert_eq!(health, 3 * 10, "3 nodes x (300 s / 30 s)");
    assert!(
        sink.events
            .iter()
            .any(|e| matches!(&e.event, Event::ChannelStats(c) if c.channel == 6 && c.frames > 0))
    );
    // PTT activity metadata appears only inside its windows (40-55 s, 180-190 s): 25 reports.
    let ptt = sink
        .events
        .iter()
        .filter(|e| matches!(&e.event, Event::RfDetection(d) if d.class == EmitterClass::PttRadio))
        .count();
    assert!((20..=25).contains(&ptt), "ptt reports {ptt}");
    assert!(
        sink.events
            .iter()
            .all(|e| !matches!(e.event, Event::FloorRise(_)))
    );
}

#[test]
fn gnss_floor_rise_only_during_window_and_above_threshold() {
    let sink = run_file("gnss-interference.toml");
    let start = rfn_sim::scenario::DEFAULT_START_UNIX_S * 1_000_000_000;
    let rises: Vec<_> = sink
        .events
        .iter()
        .filter_map(|e| match &e.event {
            Event::FloorRise(f) => Some((e.node, e.ts.unix_ns - start, f.clone())),
            _ => None,
        })
        .collect();
    // Two L1 nodes; reports at 122, 127, ..., 177 s => 12 each.
    assert_eq!(rises.len(), 24);
    for (n, t, f) in &rises {
        assert_ne!(
            *n,
            node("a1000000000000000000000000000003"),
            "node 3 has no L1 SDR"
        );
        assert_eq!(f.band, Band::GnssL1);
        assert!((122_000_000_000..180_000_000_000).contains(t), "t = {t}");
        let rise_db = (f.current_cdb - f.baseline_cdb) as f64 / 10.0;
        assert!((13.5..=16.5).contains(&rise_db), "rise {rise_db}");
    }
    // The 3 dB event at 220 s never fires.
    assert!(rises.iter().all(|(_, t, _)| *t < 200_000_000_000));
}

#[test]
fn clock_drift_and_jump_are_injected() {
    let sc = Scenario::from_toml_str(
        r#"
[scenario]
name = "clock"
duration_s = 1000
seed = 1
health_interval_s = 100

[site]
name = "t"
origin = { lat = 43.85, lon = -79.03 }

[[node]]
id = "00000000000000000000000000000001"
position = { east_m = 0, north_m = 0 }
sensors = { remote_id = true }
clock = { quality = "free", offset_ms = 5, drift_ppm = 100, jumps = [{ at_s = 500, step_ms = -2000 }] }
"#,
    )
    .unwrap();
    let sink = run(&sc);
    let start = sc.scenario.start_unix_s as i128 * 1_000_000_000;
    let offsets: Vec<(i128, i128)> = sink
        .events
        .iter()
        .filter(|e| matches!(e.event, Event::Health(_)))
        .enumerate()
        .map(|(i, e)| {
            let true_ns = i as i128 * 100_000_000_000;
            (true_ns, e.ts.unix_ns as i128 - start - true_ns)
        })
        .collect();
    assert_eq!(offsets.len(), 10);
    for (true_ns, err) in offsets {
        let expect = 5_000_000
            + true_ns / 10_000
            + if true_ns >= 500_000_000_000 {
                -2_000_000_000
            } else {
                0
            };
        assert_eq!(err, expect, "at t = {true_ns} ns");
    }
    assert!(
        sink.events
            .iter()
            .all(|e| e.ts.quality == rfn_types::TimeQuality::Free)
    );
}

fn invalid_messages(toml: &str) -> Vec<String> {
    match Scenario::from_toml_str(toml) {
        Err(ScenarioError::Invalid(issues)) => issues.iter().map(|i| i.to_string()).collect(),
        Err(e) => vec![e.to_string()],
        Ok(_) => panic!("scenario unexpectedly valid"),
    }
}

#[test]
fn validation_reports_every_problem_with_a_path() {
    let msgs = invalid_messages(
        r#"
[scenario]
name = "bad"
duration_s = 0
seed = 1

[site]
name = "t"
origin = { lat = 43.85, lon = -79.03 }

[[node]]
id = "xyz"
position = { east_m = 0, north_m = 0 }
sensors = { remote_id = true }

[[node]]
id = "00000000000000000000000000000002"
position = { lat = -79.03, lon = 43.85 }
sensors = { remote_id = true }

[[node]]
id = "00000000000000000000000000000002"
position = { lat = 43.85, east_m = 5 }

[[drone]]
id = "d1"
uas_id = "THIS-UAS-ID-IS-FAR-TOO-LONG"
remote_id = true
waypoints = [{ east_m = 0, north_m = 0 }, { east_m = 10, north_m = 0, speed_mps = 0 }, { east_m = 20, north_m = 0 }]
"#,
    );
    let all = msgs.join("\n");
    for needle in [
        "scenario.duration_s: must be > 0",
        "node[0].id: node id must be 32 hex characters",
        "node[1].position: is ",
        "swapped lat/lon",
        "node[2].id: duplicate node id",
        "node[2].position: give exactly one of",
        "node[2].sensors: node has no sensors",
        "drone[0].uas_id: must be at most 20 ASCII characters",
        "drone[0].waypoints[1].speed_mps: must be in (0, 100]",
        "drone[0].waypoints[2].speed_mps: required on every waypoint after the first",
    ] {
        assert!(all.contains(needle), "missing {needle:?} in:\n{all}");
    }
}

#[test]
fn parse_errors_name_the_field_and_line() {
    // Unknown field (typo) is rejected with the field name and location.
    let msgs = invalid_messages(
        r#"
[scenario]
name = "typo"
duration_s = 10
seed = 1
sead = 2

[site]
name = "t"
origin = { lat = 43.85, lon = -79.03 }
"#,
    );
    let m = msgs.join("\n");
    assert!(
        m.contains("TOML parse error") && m.contains("sead") && m.contains("line 6"),
        "{m}"
    );

    // Unknown band lists the valid choices.
    let msgs = invalid_messages(
        r#"
[scenario]
name = "band"
duration_s = 10
seed = 1

[site]
name = "t"
origin = { lat = 43.85, lon = -79.03 }

[[node]]
id = "00000000000000000000000000000001"
position = { east_m = 0, north_m = 0 }
sensors = { sdr_bands = ["ism433"] }
"#,
    );
    let m = msgs.join("\n");
    assert!(
        m.contains("ism433") && m.contains("ism900") && m.contains("gnss_l1"),
        "{m}"
    );
}

#[test]
fn jsonl_redacts_personal_info_by_default_and_round_trips() {
    let sink = run(&rid_scenario());

    let mut redacted = JsonlSink::new(Vec::new());
    let mut full = JsonlSink::new(Vec::new()).include_personal_info(true);
    for e in &sink.events {
        rfn_sim::EventSink::emit(&mut redacted, e.node, e.ts, e.event.clone());
        rfn_sim::EventSink::emit(&mut full, e.node, e.ts, e.event.clone());
    }
    let redacted = redacted.finish().unwrap();
    let full = full.finish().unwrap();
    let r = String::from_utf8(redacted.clone()).unwrap();
    assert!(
        !r.contains("OP-SECRET"),
        "operator id leaked into default JSONL"
    );
    assert!(
        String::from_utf8(full.clone())
            .unwrap()
            .contains("OP-SECRET")
    );

    // Full output reads back to exactly the same events.
    let back = read_jsonl(full.as_slice()).unwrap();
    assert_eq!(back, sink.events);
    // Redacted output reads back with operator fields removed and everything else equal.
    let back = read_jsonl(redacted.as_slice()).unwrap();
    assert_eq!(back.len(), sink.events.len());
    let expected: Vec<SimEvent> = sink
        .events
        .iter()
        .map(|e| SimEvent {
            node: e.node,
            ts: e.ts,
            event: rfn_sim::redact_personal(e.event.clone()),
        })
        .collect();
    assert_eq!(back, expected);
}

#[test]
fn events_fit_the_wire_payload_limit() {
    // Every event must postcard-encode within MAX_PAYLOAD so the integrator can envelope it.
    let sink = run_file("two-drones.toml");
    let mut buf = [0u8; rfn_types::MAX_PAYLOAD];
    for e in &sink.events {
        postcard::to_slice(&e.event, &mut buf).expect("event fits MAX_PAYLOAD");
    }
}
