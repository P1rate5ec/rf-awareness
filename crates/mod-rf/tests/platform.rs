//! Whole-scenario tests through `simkit::Engine`, without the `sim` binary.
//!
//! Ed25519 is slow in unoptimised builds (about 7 ms per sign-and-verify), so the
//! whole-scenario tests set `sign_every = 50` in memory on top of the shipped scenario
//! files; `tamper_and_replay_faults_are_rejected` signs every event.

use std::collections::BTreeSet;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use serde_json::Value;
use simkit::{BuildCtx, Engine, Frame, Module, Registry, Scenario, SimError, Status, StepCtx};

fn root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn platform_dir() -> PathBuf {
    root().join("scenarios/platform")
}

fn registry() -> Registry {
    let mut reg = Registry::new();
    mod_rf::register(&mut reg);
    reg
}

fn load(file: &str) -> Scenario {
    let mut sc = Scenario::load(&platform_dir().join(file)).expect("scenario loads");
    set(&mut sc, "sign_every", 50);
    sc
}

fn set(sc: &mut Scenario, key: &str, value: i64) {
    let m = sc
        .modules
        .iter_mut()
        .find(|m| m.kind == mod_rf::KIND)
        .expect("rf-awareness module");
    m.settings
        .insert(key.to_owned(), toml::Value::Integer(value));
}

struct Run {
    frames: Vec<Frame>,
    lines: String,
    engine: Engine,
}

fn run(sc: &Scenario, reg: &Registry) -> Run {
    let mut engine = Engine::new(sc, reg, None).expect("engine builds");
    let mut frames = Vec::new();
    let mut lines = String::new();
    while let Some(f) = engine.next_frame().expect("step") {
        lines.push_str(&serde_json::to_string(&f).expect("frame serialises"));
        lines.push('\n');
        frames.push(f);
    }
    Run {
        frames,
        lines,
        engine,
    }
}

/// Every number in every frame is finite, and every announced field can be fetched.
fn assert_finite(r: &Run) {
    for f in &r.frames {
        for e in &f.entities {
            for v in [e.lat, e.lon, e.alt_m, e.heading_deg].into_iter().flatten() {
                assert!(v.is_finite(), "entity {} at {} ms", e.id, f.t_ms);
            }
        }
        for l in &f.links {
            assert!(l.metrics.values().all(|v| v.is_finite()), "link {}", l.id);
        }
        assert!(f.series.iter().all(|s| s.value.is_finite()));
        assert!(f.counters.values().all(|v| v.is_finite()));
    }
    // serde_json writes a non-finite f64 as null: there must be none anywhere.
    assert!(
        !r.lines.contains("null"),
        "a non-finite number or null reached a frame"
    );
    let last = r.frames.last().expect("frames");
    for fr in &last.fields {
        let g = r.engine.field(&fr.id).expect("announced field is served");
        assert_eq!(g.values.len(), g.rows * g.cols, "{}", fr.id);
        assert!(g.values.iter().all(|v| v.is_finite()), "{}", fr.id);
        assert!(g.min.is_finite() && g.max.is_finite() && g.min <= g.max);
        assert!(g.sw.lat < g.ne.lat && g.sw.lon < g.ne.lon);
    }
}

/// R5: operator ID and operator position never appear.
fn assert_no_personal_info(text: &str) {
    assert!(!text.contains("CAN-OP-SIM"), "operator ID leaked");
    assert!(!text.contains("operator_id"), "operator ID field present");
    assert!(
        !text.contains("operator_position"),
        "operator position field present"
    );
}

fn panel_value(f: &Frame, title_part: &str, label_part: &str) -> Option<Value> {
    f.panels
        .iter()
        .filter(|p| p.title.contains(title_part))
        .flat_map(|p| &p.rows)
        .find(|r| r.label.contains(label_part))
        .map(|r| r.value.clone())
}

fn evaluation(r: &Run) -> Value {
    let a = r
        .engine
        .artifacts()
        .into_iter()
        .find(|a| a.name == "evaluation.json")
        .expect("evaluation.json");
    serde_json::from_slice::<Value>(&a.bytes).expect("valid JSON")["evaluation"].clone()
}

fn class_index(e: &Value, class: &str) -> usize {
    e["classes"]
        .as_array()
        .expect("classes")
        .iter()
        .position(|c| c == class)
        .expect("class listed")
}

fn recall(e: &Value, class: &str) -> f64 {
    e["per_class"][class_index(e, class)]["recall"]
        .as_f64()
        .unwrap_or(f64::NAN)
}

fn print_confusion(name: &str, e: &Value) {
    let classes: Vec<&str> = e["classes"]
        .as_array()
        .expect("classes")
        .iter()
        .filter_map(Value::as_str)
        .collect();
    println!(
        "{name}: time-weighted accuracy {:.3}, while truly degraded {:.3}, {} s evaluated",
        e["accuracy"].as_f64().unwrap_or(f64::NAN),
        e["accuracy_when_degraded"].as_f64().unwrap_or(f64::NAN),
        e["evaluated_s"]
    );
    println!("confusion, seconds (rows: truth, columns: likely cause): {classes:?}");
    for (i, row) in e["confusion_s"]
        .as_array()
        .expect("matrix")
        .iter()
        .enumerate()
    {
        println!("  {:<22} {}", classes[i], row);
    }
}

#[test]
fn link_health_demo_runs_end_to_end() {
    let sc = load("rf-awareness.toml");
    let r = run(&sc, &registry());
    assert_eq!(r.frames.len(), 900);
    assert_eq!(r.frames.last().unwrap().state, "finished");
    assert_finite(&r);
    assert_no_personal_info(&r.lines);

    // Entities: four nodes, one ground station, three drones (truth), six sources.
    let last = r.frames.last().unwrap();
    let count = |f: &Frame, kind: &str| f.entities.iter().filter(|e| e.kind == kind).count();
    assert_eq!(count(last, "node"), 4);
    assert_eq!(count(last, "gcs"), 1);
    assert_eq!(count(last, "drone"), 3);
    assert_eq!(count(last, "interferer"), 6);
    assert!(
        last.entities
            .iter()
            .filter(|e| e.kind == "node")
            .all(|e| e.status == Status::Good)
    );
    for d in last.entities.iter().filter(|e| e.kind == "drone") {
        assert_eq!(d.props["truth"], true);
        assert!(d.props.contains_key("friendly") && d.props.contains_key("remote_id"));
    }
    let f1 = last.entities.iter().find(|e| e.id == "rf/f1").unwrap();
    assert!(f1.props.contains_key("speed_mps") && f1.heading_deg.is_some());
    assert!(f1.props.contains_key("gnss_cn0_dbhz") && f1.props.contains_key("gnss_state"));
    // Entity ids are unique in every frame.
    for f in &r.frames {
        let ids: BTreeSet<&str> = f.entities.iter().map(|e| e.id.as_str()).collect();
        assert_eq!(
            ids.len(),
            f.entities.len(),
            "duplicate entity id at {} ms",
            f.t_ms
        );
    }
    // Sources are off outside their window and marked as a software-only model.
    let at = |t_s: u64| &r.frames[t_s as usize - 1];
    let src = |f: &Frame, id: &str| f.entities.iter().find(|e| e.id == id).unwrap().clone();
    assert_eq!(src(at(30), "rf/src-wideband-2g4").status, Status::Off);
    assert_eq!(src(at(200), "rf/src-wideband-2g4").status, Status::Bad);
    assert!(
        src(at(200), "rf/src-wideband-2g4").props["model"]
            .as_str()
            .unwrap()
            .contains("software-only")
    );

    // Fused tracks: both friendly Remote ID drones, and the unknown drone as an
    // RF-only track flagged non-cooperative while it crosses the site.
    // (Known limit of `fusion`, see the README: while friendly Remote ID drones fly
    // inside the same node coverage, the unknown emitter is weakly matched to one of
    // them, so the "without Remote ID" flag comes late. The test pins only that the
    // flag and its alert are raised for the 900 MHz emitter during the crossing.)
    let tracks = |f: &Frame| -> Vec<simkit::Entity> {
        f.entities
            .iter()
            .filter(|e| e.kind == "track")
            .cloned()
            .collect()
    };
    let rid: Vec<_> = tracks(at(100))
        .into_iter()
        .filter(|t| t.props["track_kind"] == "remote_id")
        .collect();
    assert_eq!(rid.len(), 2);
    assert!(rid.iter().all(|t| t.props["own_fleet"] == true
        && t.props["lifecycle"] == "confirmed"
        && !t.props["nodes"].as_array().unwrap().is_empty()
        && t.props["operator_info"] == "withheld (viewer role)"));
    // The unknown drone has no Remote ID: it exists only as an RF-only 900 MHz track.
    let rf900: Vec<_> = tracks(at(400))
        .into_iter()
        .filter(|t| t.props["track_kind"] == "rf_emitter" && t.props["band"] == "900 MHz")
        .collect();
    assert_eq!(rf900.len(), 1, "the unknown 900 MHz drone");
    assert_eq!(rf900[0].props["lifecycle"], "confirmed");
    assert!(!rf900[0].props.contains_key("uas_id"));
    assert!(
        rf900[0].props["position_note"]
            .as_str()
            .unwrap()
            .contains("coarse")
    );

    // Links: control and video per friendly vehicle, plus GNSS pseudo-links.
    let ids: Vec<&str> = last.links.iter().map(|l| l.id.as_str()).collect();
    for id in [
        "rf/f1/control",
        "rf/f1/video",
        "rf/f2/control",
        "rf/f2/video",
        "rf/f1/gnss",
        "rf/f2/gnss",
    ] {
        assert!(ids.contains(&id), "{id} missing from {ids:?}");
    }
    let link = |f: &Frame, id: &str| f.links.iter().find(|l| l.id == id).unwrap().clone();
    let l = link(last, "rf/f1/control");
    assert_eq!(
        (l.from.as_str(), l.to.as_str(), l.kind.as_str()),
        ("rf/gcs1", "rf/f1", "control")
    );
    for m in ["rssi_dbm", "snr_db", "lq_pct", "score"] {
        assert!(l.metrics.contains_key(m), "{m}");
    }
    for p in ["state", "cause", "confidence", "truth_cause"] {
        assert!(l.props.contains_key(p), "{p}");
    }
    // 195 s: wideband noise on 2.4 GHz. Truth and likely cause agree, link is not good.
    let l = link(at(195), "rf/f2/control");
    assert_eq!(l.props["truth_cause"], "wideband_noise");
    assert_eq!(l.props["cause"], "wideband_noise");
    assert_ne!(l.status, Status::Good);
    assert!(l.props["confidence"].as_f64().unwrap() < 1.0);
    // 700 s: GNSS interference period.
    let g = link(at(700), "rf/f1/gnss");
    assert_eq!(g.props["cause"], "gnss_degradation");
    assert_eq!(g.props["truth_cause"], "gnss_degradation");
    // 820 s: antenna fault on f1, no interference source.
    let l = link(at(830), "rf/f1/video");
    assert_eq!(l.props["truth_cause"], "range_or_antenna");
    assert_eq!(l.props["cause"], "range_or_antenna");

    // Series, panels, fields, counters.
    let keys: BTreeSet<&str> = last.series.iter().map(|s| s.key.as_str()).collect();
    for k in [
        "rf/f1/control/score",
        "rf/f1/control/snr_db",
        "rf/f1/control/lq_pct",
        "rf/f2/gnss/score",
        "rf/f2/gnss/cn0_dbhz",
        "rf/tracks",
        "rf/alerts",
    ] {
        assert!(keys.contains(k), "{k}");
    }
    assert_eq!(last.panels.len(), 3);
    let model = panel_value(last, "pipeline", "Propagation model").unwrap();
    assert!(
        model.as_str().unwrap().starts_with("log-distance"),
        "{model}"
    );
    assert!(panel_value(last, "Link health", "f1 control link").is_some());
    assert!(panel_value(last, "simulation truth", "Accuracy, time-weighted").is_some());
    let fields: Vec<&str> = last.fields.iter().map(|f| f.id.as_str()).collect();
    for id in [
        "rf/interference/ism2400",
        "rf/interference/ism5800",
        "rf/interference/gnss_l1",
        "rf/coverage",
    ] {
        assert!(fields.contains(&id), "{id} missing from {fields:?}");
    }
    assert_eq!(r.engine.field("rf/coverage").unwrap().rows, 60);
    // Heatmaps are recomputed when the active sources change, not every tick.
    let stamps: BTreeSet<u64> = r
        .frames
        .iter()
        .flat_map(|f| &f.fields)
        .filter(|f| f.id == "rf/interference/ism2400")
        .map(|f| f.updated_t_ms)
        .collect();
    assert!((4..=8).contains(&stamps.len()), "{stamps:?}");
    let c = &last.counters;
    assert_eq!(
        c["events_in"], 19_599.0,
        "rfn-sim's event count for this scenario"
    );
    assert_eq!(c["envelopes_rejected"], 0.0);
    assert_eq!(
        c["envelopes_verified"] + c["envelopes_unsigned"],
        c["events_in"]
    );
    assert!(c["tracks"] >= 2.0 && c["alerts"] >= 5.0);

    // Events: every kind shows up, and the log stays readable.
    let events: Vec<_> = r.frames.iter().flat_map(|f| &f.events).collect();
    let kinds: BTreeSet<&str> = events.iter().map(|e| e.kind.as_str()).collect();
    for k in [
        "track",
        "detection",
        "floor_rise",
        "alert",
        "episode",
        "link_state",
    ] {
        assert!(kinds.contains(k), "{k} missing from {kinds:?}");
    }
    assert!(events.len() < 250, "{} events in 15 minutes", events.len());
    assert!(events.iter().any(|e| e.kind == "detection"
        && e.text.contains("without Remote ID")
        && e.text.contains("900 MHz")
        && (250_000..540_000).contains(&e.t_ms)));
    assert!(events.iter().any(|e| e.kind == "alert"
        && e.text.contains("without Remote ID")
        && e.text.contains("900 MHz")));
    assert!(events.iter().any(|e| {
        e.kind == "episode"
            && e.text.contains("episode ended")
            && e.text
                .contains("likely cause: GNSS interference (confidence 0.9")
    }));

    // Artifacts.
    let arts = r.engine.artifacts();
    let names: Vec<&str> = arts.iter().map(|a| a.name.as_str()).collect();
    assert_eq!(names, ["report.html", "report.json", "evaluation.json"]);
    let text = |n: &str| {
        String::from_utf8(arts.iter().find(|a| a.name == n).unwrap().bytes.clone()).unwrap()
    };
    for n in &names {
        assert_no_personal_info(&text(n).replace("\"operator\":", ""));
        assert!(!text(n).contains("CAN-OP-SIM"));
    }
    let report: Value = serde_json::from_str(&text("report.json")).unwrap();
    assert_eq!(report["schema"], "rfn-link-health-report/v1");
    assert_eq!(report["meta"]["synthetic"], true);
    let episodes = report["episodes"].as_array().unwrap();
    assert!(episodes.len() >= 10, "{} episodes", episodes.len());
    let causes: BTreeSet<&str> = episodes
        .iter()
        .filter_map(|e| e["likely_cause"].as_str())
        .collect();
    for c in ["WidebandNoise", "GnssDegradation", "RangeOrAntenna"] {
        assert!(causes.contains(c), "{c} missing from {causes:?}");
    }
    assert!(
        episodes
            .iter()
            .all(|e| e["confidence"].as_f64().unwrap() < 1.0)
    );
    assert!(report["evaluation"]["accuracy"].is_number());
    let html = text("report.html");
    for s in [
        "likely",
        "wideband noise",
        "GNSS interference",
        "range or antenna",
    ] {
        assert!(html.contains(s), "report.html lacks `{s}`");
    }
    assert!(!html.contains("<script"));

    // Likely cause against the simulator's truth. Measured on this scenario with the
    // default `link_health::Config` (rules of 2026-12-19): 0.953 over all time and 0.667
    // over time that is truly degraded (was 0.929 / 0.449 before that change). The
    // floors sit a few points under the measured values so that a real regression fails
    // while rounding-level changes do not. These rules were tuned after looking at this
    // demo, so the numbers are not an independent test (crates/link-health/MODELS.md).
    // The second number is still honest about the misses: the 3 MHz narrowband source is
    // called wideband and the swept source narrowband (see the matrix printed below).
    let e = evaluation(&r);
    print_confusion("link-health demo", &e);
    let (acc, deg) = (
        e["accuracy"].as_f64().unwrap(),
        e["accuracy_when_degraded"].as_f64().unwrap(),
    );
    assert!(acc >= 0.93, "time-weighted accuracy {acc}");
    assert!(deg >= 0.60, "accuracy while degraded {deg}");
    assert!(e["evaluated_s"].as_f64().unwrap() > 5000.0);
    // The classes the scorer separates well on this scenario.
    for (class, floor) in [
        ("WidebandNoise", 0.85),
        ("GnssDegradation", 0.95),
        ("RangeOrAntenna", 0.95),
        ("None", 0.97),
    ] {
        assert!(
            recall(&e, class) >= floor,
            "{class} recall {}",
            recall(&e, class)
        );
    }
}

#[test]
fn two_runs_are_byte_identical() {
    let sc = load("rf-awareness.toml");
    let reg = registry();
    let (a, b) = (run(&sc, &reg), run(&sc, &reg));
    assert!(a.lines == b.lines, "frames differ between two runs");
    let (aa, ba) = (a.engine.artifacts(), b.engine.artifacts());
    assert_eq!(aa.len(), ba.len());
    for (x, y) in aa.iter().zip(&ba) {
        assert!(x.name == y.name && x.bytes == y.bytes, "{} differs", x.name);
    }
    let (fa, fb) = (
        a.engine.field("rf/interference/ism2400").unwrap(),
        b.engine.field("rf/interference/ism2400").unwrap(),
    );
    assert_eq!(fa, fb);
}

#[test]
fn range_only_control_case() {
    let sc = load("rf-range-only.toml");
    let r = run(&sc, &registry());
    assert_eq!(r.frames.len(), 600);
    assert_finite(&r);
    assert_no_personal_info(&r.lines);
    let last = r.frames.last().unwrap();
    assert!(last.entities.iter().all(|e| e.kind != "interferer"));
    assert!(last.fields.iter().all(|f| !f.id.contains("interference")));
    assert_eq!(last.links.len(), 6);

    let e = evaluation(&r);
    print_confusion("range-only control case", &e);
    // No interference source exists, so truth is only "none" or "range or antenna".
    let (none, range) = (class_index(&e, "None"), class_index(&e, "RangeOrAntenna"));
    for (i, row) in e["confusion_s"].as_array().unwrap().iter().enumerate() {
        let total: f64 = row
            .as_array()
            .unwrap()
            .iter()
            .filter_map(Value::as_f64)
            .sum();
        assert!(
            i == none || i == range || total == 0.0,
            "truth row {i} has {total} s"
        );
    }
    let report = r
        .engine
        .artifacts()
        .into_iter()
        .find(|a| a.name == "report.json")
        .unwrap();
    let report: Value = serde_json::from_slice(&report.bytes).unwrap();
    let episodes = report["episodes"].as_array().unwrap();
    assert!(!episodes.is_empty());
    // Measured: every episode is attributed to range or antenna.
    for ep in episodes {
        assert_eq!(ep["likely_cause"], "RangeOrAntenna", "episode {}", ep["id"]);
    }
    assert!(e["accuracy"].as_f64().unwrap() >= 0.90);
    assert!(e["accuracy_when_degraded"].as_f64().unwrap() >= 0.85);
}

#[test]
fn tamper_and_replay_faults_are_rejected() {
    let mut sc = load("rf-awareness.toml");
    sc.sim.duration_s = 30.0;
    set(&mut sc, "sign_every", 1);
    set(&mut sc, "tamper_every", 25);
    set(&mut sc, "replay_every", 40);
    let r = run(&sc, &registry());
    assert_finite(&r);
    let last = r.frames.last().unwrap();
    let c = &last.counters;
    let events_in = c["events_in"];
    assert!(events_in > 400.0, "{events_in}");
    // One in 25 fails the signature check; one in 40 arrives twice and the copy fails
    // the replay window (or the signature check again, when it was also corrupted).
    let tampered = (events_in / 25.0).floor();
    let replayed = (events_in / 40.0).floor();
    assert_eq!(c["envelopes_verified"], events_in - tampered);
    assert_eq!(c["envelopes_rejected"], tampered + replayed);
    assert!(!c.contains_key("envelopes_unsigned"));
    let events: Vec<_> = r.frames.iter().flat_map(|f| &f.events).collect();
    let rejections: Vec<_> = events.iter().filter(|e| e.kind == "envelope").collect();
    assert!(!rejections.is_empty());
    assert!(rejections.len() <= 3, "at most one line per 10 s");
    assert!(rejections[0].text.contains("rejected by the verifier"));
    let fault = panel_value(last, "pipeline", "Fault injection").unwrap();
    assert!(fault.as_str().unwrap().contains("1 envelope in 25"));
    let node_rejects: u64 = last
        .entities
        .iter()
        .filter(|e| e.kind == "node")
        .filter_map(|e| e.props["envelopes_rejected"].as_u64())
        .sum();
    assert!(node_rejects > 0);

    // The default is off: nothing is rejected.
    let mut clean = load("rf-awareness.toml");
    clean.sim.duration_s = 10.0;
    set(&mut clean, "sign_every", 1);
    let r = run(&clean, &registry());
    let c = &r.frames.last().unwrap().counters;
    assert_eq!(c["envelopes_rejected"], 0.0);
    assert_eq!(c["envelopes_verified"], c["events_in"]);
}

// ---- terrain-aware propagation, with a test-only terrain provider -------------------

struct TerrainProvider(String);

impl Module for TerrainProvider {
    fn name(&self) -> &str {
        &self.0
    }
    fn kind(&self) -> &str {
        "test-terrain"
    }
    fn step(&mut self, _ctx: &mut StepCtx<'_>) -> Result<(), SimError> {
        Ok(())
    }
}

fn make_terrain(
    name: &str,
    _settings: &toml::Table,
    ctx: &mut BuildCtx<'_>,
) -> Result<Box<dyn Module>, SimError> {
    // Hills of +/-40 m with 600 m features, so the 700 m wide demo site has relief.
    let hills = terrain::Synthetic {
        seed: 7,
        base_m: 120.0,
        amplitude_m: 40.0,
        wavelength_m: 600.0,
        octaves: 3,
    };
    ctx.shared.insert(sim_services::TerrainService {
        elevation: Arc::new(hills),
        source: "synthetic test hills".to_owned(),
    });
    Ok(Box::new(TerrainProvider(name.to_owned())))
}

fn terrain_scenario(rfn: &str, propagation: &str, duration_s: u32, with_terrain: bool) -> Scenario {
    let provider = if with_terrain {
        "[[module]]\nkind = \"test-terrain\"\n"
    } else {
        ""
    };
    let text = format!(
        r#"
[sim]
id = "t"
title = "terrain test"
duration_s = {duration_s}
dt_ms = 500
frame_ms = 1000
seed = 5

{provider}
[[module]]
kind = "rf-awareness"
name = "rf"
scenario = "../{rfn}"
propagation = "{propagation}"
sign_every = 50
field_cells = 24
"#
    );
    Scenario::from_toml_str(&text, &platform_dir()).expect("scenario parses")
}

#[test]
fn terrain_and_itm_propagation_use_the_terrain_service() {
    let mut reg = registry();
    reg.register("test-terrain", "test terrain provider", make_terrain);

    let r = run(
        &terrain_scenario("link-health-demo.toml", "terrain", 240, true),
        &reg,
    );
    assert_finite(&r);
    let last = r.frames.last().unwrap();
    let model = panel_value(last, "pipeline", "Propagation model").unwrap();
    assert!(model.as_str().unwrap().contains("P.526"), "{model}");
    assert_eq!(
        panel_value(last, "pipeline", "Terrain").unwrap(),
        "synthetic test hills"
    );
    // Entities sit on the terrain: node altitudes differ from the flat site's 94 m.
    let alts: BTreeSet<i64> = last
        .entities
        .iter()
        .filter(|e| e.kind == "node")
        .map(|e| e.alt_m.unwrap().round() as i64)
        .collect();
    assert!(
        alts.len() > 1 && alts.iter().all(|a| (80..=170).contains(a)),
        "{alts:?}"
    );
    // The pipeline still works on this model.
    assert!(last.links.iter().any(|l| l.metrics.contains_key("snr_db")));
    assert!(last.entities.iter().any(|e| e.kind == "track"));
    let cov = r.engine.field("rf/coverage").unwrap();
    assert!(cov.max > cov.min && cov.max < 0.0);
    // Same run twice: the cached terrain model does not disturb reproducibility.
    let again = run(
        &terrain_scenario("link-health-demo.toml", "terrain", 240, true),
        &reg,
    );
    assert!(r.lines == again.lines);

    // ITM on the 3 km out-and-back flight (ITM applies from 1 km).
    let r = run(
        &terrain_scenario("link-range-only.toml", "itm", 200, true),
        &reg,
    );
    assert_finite(&r);
    let model = panel_value(r.frames.last().unwrap(), "pipeline", "Propagation model").unwrap();
    assert!(model.as_str().unwrap().contains("Longley-Rice"), "{model}");

    // Without a terrain module the terrain models fall back to flat ground and say so.
    let r = run(
        &terrain_scenario("link-health-demo.toml", "terrain", 5, false),
        &registry(),
    );
    let last = r.frames.last().unwrap();
    let model = panel_value(last, "pipeline", "Propagation model").unwrap();
    assert!(
        model.as_str().unwrap().contains("ground is flat"),
        "{model}"
    );
    assert!(
        panel_value(last, "pipeline", "Terrain")
            .unwrap()
            .as_str()
            .unwrap()
            .starts_with("none")
    );
}

#[test]
fn bad_settings_give_clear_errors() {
    let reg = registry();
    let build = |body: &str| {
        let text = format!(
            "[sim]\nid = \"t\"\ntitle = \"t\"\nduration_s = 5\n\n[[module]]\nkind = \"rf-awareness\"\nname = \"rf\"\n{body}\n"
        );
        let sc = Scenario::from_toml_str(&text, &platform_dir()).expect("scenario parses");
        match Engine::new(&sc, &reg, None) {
            Ok(_) => String::new(),
            Err(e) => e.to_string(),
        }
    };
    let e = build("scenario = \"../link-health-demo.toml\"\nno_such_setting = 1");
    assert!(
        e.contains("module `rf`") && e.contains("no_such_setting"),
        "{e}"
    );
    let e = build("propagation = \"terrain\"");
    assert!(e.contains("scenario"), "{e}");
    let e = build("scenario = \"../does-not-exist.toml\"");
    assert!(e.contains("does-not-exist.toml"), "{e}");
    let e = build("scenario = \"../link-health-demo.toml\"\npropagation = \"magic\"");
    assert!(e.contains("magic") || e.contains("propagation"), "{e}");
    let e = build("scenario = \"../link-health-demo.toml\"\nfield_cells = 2");
    assert!(e.contains("field_cells"), "{e}");
    assert_eq!(build("scenario = \"../link-health-demo.toml\""), "");
}

#[test]
fn events_artifact_is_optional_and_redacted() {
    let mut sc = load("rf-awareness.toml");
    sc.sim.duration_s = 20.0;
    let m = &mut sc.modules[0];
    m.settings
        .insert("events_artifact".to_owned(), toml::Value::Boolean(true));
    let r = run(&sc, &registry());
    let arts = r.engine.artifacts();
    let ev = arts
        .iter()
        .find(|a| a.name == "events.jsonl")
        .expect("events.jsonl");
    let text = String::from_utf8(ev.bytes.clone()).unwrap();
    let n = r.frames.last().unwrap().counters["events_in"] as usize;
    assert_eq!(text.lines().count(), n);
    assert!(text.contains("RidObservation") && text.contains("LinkTelemetry"));
    assert!(!text.contains("CAN-OP-SIM"), "operator ID leaked");
    // Operator fields are present only as nulls.
    for line in text.lines().filter(|l| l.contains("RidObservation")) {
        let v: Value = serde_json::from_str(line).unwrap();
        let obs = &v["event"]["RidObservation"];
        assert!(obs["operator_id"].is_null() && obs["operator_position"].is_null());
    }
}

/// The shipped scenario exactly as written (every event signed and verified). Slow in
/// an unoptimised build, so run it with
/// `cargo test -p mod-rf --release -- --ignored --nocapture`.
#[test]
#[ignore = "about 2.5 minutes unoptimised; run with --release"]
fn shipped_demo_with_every_event_signed() {
    let sc = Scenario::load(&platform_dir().join("rf-awareness.toml")).expect("scenario loads");
    let full = run(&sc, &registry());
    let c = &full.frames.last().unwrap().counters;
    assert_eq!(c["envelopes_verified"], c["events_in"]);
    assert_eq!(c["envelopes_rejected"], 0.0);
    assert!(!c.contains_key("envelopes_unsigned"));
    // Sampling the signatures changes nothing downstream: same evaluation.
    let sampled = run(&load("rf-awareness.toml"), &registry());
    assert_eq!(evaluation(&full), evaluation(&sampled));
    print_confusion("link-health demo, every event signed", &evaluation(&full));
}
