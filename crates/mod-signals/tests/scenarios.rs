//! The three scenario files: each runs to the end, keeps the frame contract, shows what
//! it promises, and gives byte-identical JSON lines on a second run.
//!
//! The files name the `terrain` kind of another crate. These tests register a stand-in
//! with synthetic hills under that name (see `common`), so the numbers asserted here
//! are ranges that hold for any terrain.

mod common;

use common::{Run, check_field, check_frames, run_file};

fn kinds_of(run: &Run) -> Vec<String> {
    run.engine.modules().into_iter().map(|m| m.kind).collect()
}

fn earth_checks(run: &Run) {
    let last = run.frames.last().unwrap();
    // Point-to-point: Ajax waterfront to Greenwood is 12.5 km.
    let d = run.metric("uhf/link", "distance_km")[0].1;
    assert!((d - 12.5).abs() < 0.2, "distance {d} km");
    let loss = run.metric("uhf/link", "path_loss_db")[0].1;
    // Never less than free space at 450 MHz over 12.5 km (107.5 dB).
    assert!(loss > 107.0 && loss < 200.0, "path loss {loss} dB");
    assert!(
        run.last_row(
            "Link Ajax waterfront to Greenwood",
            "Line of sight (k = 4/3)"
        )
        .is_some()
    );
    check_field(&run.field("uhf/coverage").unwrap());
    // LoRa: 24 devices and a gateway, traffic delivered.
    assert_eq!(
        last.entities.iter().filter(|e| e.kind == "node").count(),
        24
    );
    let ratio = *run.series("lora/delivery_ratio").last().unwrap();
    assert!(ratio > 0.3 && ratio <= 1.0, "LoRa delivery ratio {ratio}");
    check_field(&run.field("lora/best_sf").unwrap());
    // HF: 24 model hours, so the MUF swings between night and day.
    let muf = run.series("hf/muf_mhz");
    let (lo, hi) = muf
        .iter()
        .fold((f64::MAX, f64::MIN), |a, v| (a.0.min(*v), a.1.max(*v)));
    assert!(hi > 1.4 * lo, "MUF {lo} to {hi} MHz");
    assert_eq!(
        run.last_row("HF Toronto to Vancouver", "Model time (UTC)")
            .as_deref(),
        Some("2027-03-21T04:00:00Z")
    );
    assert_eq!(
        run.last_row("HF Toronto to Vancouver", "Model").as_deref(),
        Some("simplified HF model, not VOACAP")
    );
    check_field(&run.field("hf/snr").unwrap());
    // GNSS: tracking falls in the interference periods (90 to 150 s) and recovers.
    let tracked = run.series("gnss/ajax-receiver/tracked");
    assert!(tracked[60] >= 6.0);
    assert!(
        tracked[105] < tracked[60],
        "moderate period: {} of {}",
        tracked[105],
        tracked[60]
    );
    assert_eq!(tracked[135], 0.0, "strong period");
    assert_eq!(tracked[170], tracked[60]);
    assert_eq!(run.events("gnss_fix_lost").len(), 1);
    assert_eq!(run.events("gnss_fix_regained").len(), 1);
    assert_eq!(
        last.entities
            .iter()
            .filter(|e| e.kind == "satellite" && e.module == "gnss")
            .count(),
        24
    );
}

fn space_checks(run: &Run, mars_outage: bool) {
    let last = run.frames.last().unwrap();
    // Satellite broadcast: clear, 12 mm/h from 60 s, 60 mm/h from 100 s, clear from 150 s.
    let margin = run.series("blocksat/downlink/margin_db");
    assert!(margin[30] > 3.0, "clear-sky margin {} dB", margin[30]);
    assert!(
        margin[80] < margin[30] - 2.0,
        "light rain {} dB",
        margin[80]
    );
    assert!(margin[120] < 0.0, "heavy rain {} dB", margin[120]);
    assert_eq!(margin[200], margin[30]);
    assert_eq!(run.events("satcom_down").len(), 1);
    assert!(
        run.last_row("Blockstream Satellite at Ajax", "Assumed, not published")
            .is_some()
    );
    // Mars: light time inside the possible range, planets in the solar frame.
    let lt = run.series("deep/earth-mars/light_time_min");
    assert!(
        lt.iter().all(|l| (3.0..=23.0).contains(l)),
        "light time {} min",
        lt[0]
    );
    assert!(
        last.entities
            .iter()
            .any(|e| e.id == "deep/mars" && e.frame == "solar")
    );
    assert!(last.entities.iter().filter(|e| e.kind == "planet").count() >= 4);
    assert!(
        run.last_row("Deep space: Mars to Earth", "Model date (UTC)")
            .is_some_and(|d| d.starts_with("2027-03-30T04:00"))
    );
    // TCP against bundles over 240 s of one-way delay.
    let tcp = run.series("mars-net/tcp/bytes_delivered");
    let bundle = run.series("mars-net/bundle/bytes_delivered");
    let t_bundles = bundle
        .iter()
        .position(|b| *b >= 100_000.0)
        .expect("bundles delivered");
    // Frame i is model minute i + 1.
    assert_eq!(t_bundles, if mars_outage { 24 } else { 4 });
    assert_eq!(
        tcp[t_bundles], 0.0,
        "TCP has delivered nothing when the bundles are in"
    );
    match tcp.iter().position(|b| *b >= 100_000.0) {
        Some(i) => assert!(i > 4 * t_bundles, "TCP done at minute {i}"),
        None => assert!(*tcp.last().unwrap() < 100_000.0),
    }
    assert!(*run.series("mars-net/tcp/syn_sent").last().unwrap() >= 10.0);
    assert!(
        last.links
            .iter()
            .any(|l| l.id == "mars-net/tcp" && l.to == "deep/mars")
    );
    assert!(
        last.links
            .iter()
            .any(|l| l.id == "mars-net/bundle" && l.kind == "bundle")
    );
    // TCP over the GEO hop simply works.
    assert!(
        run.last_row("TCP over geo", "State")
            .unwrap()
            .starts_with("complete after")
    );
}

fn deterministic(file: &str, first: &Run) {
    let second = run_file(file);
    assert_eq!(first.jsonl.len(), second.jsonl.len());
    assert!(first.jsonl == second.jsonl, "{file}: two runs differ");
}

#[test]
fn signals_earth_runs() {
    let run = run_file("signals-earth.toml");
    assert_eq!(run.frames.len(), 240);
    assert_eq!(
        kinds_of(&run)[1..],
        ["p2p-link", "lora-network", "hf-link", "gnss"]
    );
    check_frames(&run);
    earth_checks(&run);
    deterministic("signals-earth.toml", &run);
}

#[test]
fn signals_space_runs() {
    let run = run_file("signals-space.toml");
    assert_eq!(run.frames.len(), 240);
    assert_eq!(
        kinds_of(&run),
        ["satcom", "deep-space", "net-transfer", "net-transfer"]
    );
    check_frames(&run);
    space_checks(&run, false);
    deterministic("signals-space.toml", &run);
}

#[test]
fn signals_all_runs() {
    let run = run_file("signals-all.toml");
    assert_eq!(run.frames.len(), 240);
    assert_eq!(kinds_of(&run).len(), 9);
    check_frames(&run);
    earth_checks(&run);
    space_checks(&run, true);
    // Store and forward: the bundles wait at the sender until the contact opens.
    assert_eq!(
        run.series("mars-net/bundle/stored_bytes/sender")[10],
        100_000.0
    );
    deterministic("signals-all.toml", &run);
}
