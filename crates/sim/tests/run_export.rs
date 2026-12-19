//! `sim run` determinism and the single-file export.

mod common;

use std::path::Path;

use serde_json::Value;
use sim::export::{ExportOptions, export_html};
use sim::runner::{RunOptions, expected_frames, run_to_dir};
use sim::web::WebAssets;
use simkit::Scenario;

fn builtin_file() -> std::path::PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenarios/platform/clock-demo.toml")
}

#[test]
fn builtin_scenario_matches_the_file() {
    let from_file = Scenario::load(&builtin_file()).unwrap();
    let built_in = sim::scenarios::builtin().unwrap();
    assert_eq!(from_file.sim.id, "clock-demo");
    assert_eq!(built_in.sim.id, "clock-demo");
    assert!(sim::registry().get("clock-demo").is_some());
}

#[test]
fn run_is_deterministic_and_complete() {
    let sc = Scenario::load(&builtin_file()).unwrap();
    let reg = sim::registry();
    let dir = tempfile::tempdir().unwrap();
    let (a, b) = (dir.path().join("a"), dir.path().join("b"));
    let opts = RunOptions {
        until_s: None,
        field_every_s: Some(60.0),
    };
    let ra = run_to_dir(&sc, &reg, None, opts, &a).unwrap();
    run_to_dir(&sc, &reg, None, opts, &b).unwrap();

    let fa = std::fs::read(a.join("frames.jsonl")).unwrap();
    let fb = std::fs::read(b.join("frames.jsonl")).unwrap();
    assert!(fa == fb, "two runs must give identical frames.jsonl");

    let text = String::from_utf8(fa).unwrap();
    let lines: Vec<Value> = text
        .lines()
        .map(|l| serde_json::from_str(l).unwrap())
        .collect();
    assert_eq!(lines[0]["type"], "meta");
    assert_eq!(
        lines[0]["notice"],
        "Simulation only. Nothing is transmitted."
    );
    assert_eq!(lines.len() as u64, 1 + expected_frames(&sc, None));
    assert_eq!(ra.summary.frames, expected_frames(&sc, None));
    let last = lines.last().unwrap();
    assert_eq!(last["state"], "finished");
    assert_eq!(last["t_ms"], 240_000);
    // What the demo promises: entities, links, a panel, series, a field, events.
    let f = &lines[1];
    assert_eq!(f["entities"].as_array().unwrap().len(), 4);
    assert_eq!(f["links"].as_array().unwrap().len(), 4);
    assert_eq!(f["panels"][0]["title"], "Clock demo");
    assert!(f["series"].as_array().unwrap().len() >= 2);
    assert_eq!(f["fields"][0]["id"], "clock/distance");
    assert_eq!(f["events"][0]["kind"], "start");
    // Entities move.
    assert_ne!(
        lines[1]["entities"][1]["lat"],
        lines[2]["entities"][1]["lat"]
    );
    assert!(!text.contains("NaN") && !text.contains("null"));

    let meta: Value = serde_json::from_slice(&std::fs::read(a.join("meta.json")).unwrap()).unwrap();
    assert_eq!(meta["scenario"], "clock-demo");
    let summary: Value =
        serde_json::from_slice(&std::fs::read(a.join("summary.json")).unwrap()).unwrap();
    assert_eq!(summary["frames"], 480);
    assert_eq!(summary["events_by_kind"]["start"], 1);
    assert!(summary["events_by_kind"]["lap"].as_u64().unwrap() >= 3);
    assert!(summary["final_counters"]["laps"].as_f64().unwrap() >= 3.0);
    assert!(summary["wall_ms"].is_u64());

    // The field at the end of the run, and the snapshots taken on the way.
    let grid: Value =
        serde_json::from_slice(&std::fs::read(a.join("fields/clock_distance.json")).unwrap())
            .unwrap();
    assert_eq!(grid["id"], "clock/distance");
    assert!(a.join("fields/clock_distance.t60000.json").is_file());
    assert!(a.join("fields/clock_distance.t180000.json").is_file());
}

#[test]
fn run_until_stops_early_and_writes_artifacts() {
    let dir = tempfile::tempdir().unwrap();
    let mut text = common::scenario_toml("with-report", 60);
    text.push_str("\n[[module]]\nkind = \"test-reporter\"\n");
    let sc = Scenario::from_toml_str(&text, dir.path()).unwrap();
    let out = dir.path().join("out");
    let opts = RunOptions {
        until_s: Some(10.0),
        field_every_s: None,
    };
    let r = run_to_dir(&sc, &common::registry(), None, opts, &out).unwrap();
    assert_eq!(r.summary.frames, 20);
    assert!(!r.summary.finished);
    assert_eq!(r.summary.simulated_ms, 10_000);
    assert!(
        std::fs::read_to_string(out.join("report.html"))
            .unwrap()
            .contains("Test report")
    );
    assert!(out.join("report.json").is_file());
}

/// Every http(s) URL in `text`.
fn urls(text: &str) -> Vec<String> {
    let mut out = Vec::new();
    let mut rest = text;
    while let Some(i) = rest.find("http") {
        let tail = &rest[i..];
        if tail.starts_with("http://") || tail.starts_with("https://") {
            let end = tail
                .find(|c: char| {
                    c.is_whitespace() || matches!(c, '"' | '\'' | '<' | '>' | '\\' | ')' | '`')
                })
                .unwrap_or(tail.len());
            out.push(tail[..end].to_owned());
        }
        rest = &rest[i + 4..];
    }
    out
}

#[test]
fn export_is_self_contained() {
    let dir = tempfile::tempdir().unwrap();
    let mut text = common::scenario_toml("export-me", 60);
    text.push_str("\n[[module]]\nkind = \"test-reporter\"\n");
    let sc = Scenario::from_toml_str(&text, dir.path()).unwrap();
    let opts = ExportOptions {
        run: RunOptions {
            until_s: None,
            field_every_s: Some(20.0),
        },
        max_frames: 40,
    };
    let (html, rep) =
        export_html(&sc, &common::registry(), None, &WebAssets::Embedded, opts).unwrap();
    assert_eq!(rep.frames_run, 120);
    assert_eq!(rep.keep_every, 3);
    assert_eq!(rep.frames_kept, 40);
    assert!(rep.has_report);
    assert_eq!(rep.bytes as usize, html.len());

    // The asset block is replaced by exactly two inline scripts; nothing is loaded by URL.
    assert!(!html.contains("SIM:ASSETS"));
    assert_eq!(html.matches("<script").count(), 2);
    assert_eq!(html.matches("</script>").count(), 2);
    assert!(!html.contains("<script src") && !html.contains("<link rel=\"stylesheet\""));
    let (head, rest) = html.split_once("<script>window.__SIM_EMBED__ = ").unwrap();
    let (embed_json, tail) = rest.split_once(";</script>\n<script>").unwrap();
    let (_boot, body) = tail.split_once("</script>").unwrap();
    for part in [head, body] {
        for attr in [
            " src=",
            " href=\"http",
            " href=\"/",
            " href=\"vendor",
            " href=\"styles",
        ] {
            assert!(
                !part.contains(attr),
                "markup must not reference a file: {attr}"
            );
        }
        assert!(urls(part).is_empty(), "{:?}", urls(part));
    }

    let embed: Value = serde_json::from_str(embed_json).unwrap();
    assert_eq!(embed["meta"]["scenario"], "export-me");
    assert_eq!(
        embed["meta"]["notice"],
        "Simulation only. Nothing is transmitted."
    );
    assert!(embed["meta"].get("scenarios").is_none());
    let frames = embed["frames"].as_array().unwrap();
    assert_eq!(frames.len(), 40);
    assert_eq!(frames[0]["t_ms"], 1500);
    assert_eq!(frames[39]["t_ms"], 60_000);
    // Events of dropped frames are carried to the next kept frame: none is lost.
    let events: usize = frames
        .iter()
        .map(|f| f["events"].as_array().unwrap().len())
        .sum();
    assert_eq!(events as u64, rep.summary.events_total);
    assert_eq!(frames[0]["events"][0]["kind"], "start");
    assert_eq!(frames[0]["events"][0]["t_ms"], 100);
    // Several snapshots of the field, each with its time.
    let snaps = embed["fields"]["clock/distance"].as_array().unwrap();
    assert!(snaps.len() >= 3);
    assert!(
        snaps
            .iter()
            .all(|g| g["updated_t_ms"].is_u64() && g["values"].is_array())
    );
    assert!(
        embed["report_html"]
            .as_str()
            .unwrap()
            .contains("Test report")
    );

    let files = embed["files"].as_object().unwrap();
    for needed in [
        "js/main.js",
        "js/sources.js",
        "mock.js",
        "styles.css",
        "vendor/maplibre-gl.css",
        "vendor/maplibre-gl.mjs",
        "vendor/maplibre-gl-worker.mjs",
        "vendor/ne_110m_land.geojson",
    ] {
        assert!(
            files[needed].as_str().is_some_and(|s| !s.is_empty()),
            "{needed}"
        );
    }
    // Every relative import of our own modules is embedded too.
    for (path, src) in files.iter().filter(|(p, _)| p.ends_with(".js")) {
        for spec in src.as_str().unwrap().split("from '").skip(1) {
            let spec = spec.split('\'').next().unwrap();
            if let Some(name) = spec.strip_prefix("./") {
                let base = path.rsplit_once('/').map_or("", |(d, _)| d);
                let full = if base.is_empty() {
                    name.to_owned()
                } else {
                    format!("{base}/{name}")
                };
                assert!(files.contains_key(&full), "{path} imports {spec}");
            }
        }
    }
    // Outside references in our own files: only the two optional tile hosts and the
    // attribution links that go with them.
    let allowed = [
        "https://tile.openstreetmap.org/",
        "https://s3.amazonaws.com/elevation-tiles-prod/",
        "https://www.openstreetmap.org/copyright",
        "https://registry.opendata.aws/terrain-tiles/",
        "http://www.w3.org/",
    ];
    for (path, src) in files.iter().filter(|(p, _)| !p.starts_with("vendor/")) {
        for u in urls(src.as_str().unwrap()) {
            assert!(
                allowed.iter().any(|a| u.starts_with(a)),
                "{path} references {u}"
            );
        }
    }
}

#[test]
fn export_keeps_every_frame_when_asked() {
    let dir = tempfile::tempdir().unwrap();
    let sc = Scenario::from_toml_str(&common::scenario_toml("all", 10), dir.path()).unwrap();
    let opts = ExportOptions {
        run: RunOptions::default(),
        max_frames: 0,
    };
    let (html, rep) = export_html(&sc, &sim::registry(), None, &WebAssets::Embedded, opts).unwrap();
    assert_eq!(
        (rep.frames_run, rep.frames_kept, rep.keep_every),
        (20, 20, 1)
    );
    assert!(!rep.has_report);
    assert!(!html.contains("\"report_html\":"));
}

/// Every scenario file shipped in scenarios/platform builds with this binary's
/// registry, runs, and gives the same frames twice.
#[cfg(feature = "all-modules")]
#[test]
fn every_shipped_scenario_runs_deterministically() {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenarios/platform");
    let (entries, problems) = sim::scenarios::list(Some(&dir), None);
    assert!(
        problems.is_empty(),
        "unreadable scenario files: {:?}",
        problems
            .iter()
            .map(|p| (&p.path, &p.message))
            .collect::<Vec<_>>()
    );
    assert!(entries.iter().any(|e| e.id == "clock-demo"));
    let reg = sim::registry();
    let opts = RunOptions {
        until_s: Some(8.0),
        field_every_s: None,
    };
    for e in &entries {
        let sc = sim::scenarios::load(e).unwrap();
        let once = || {
            let mut lines = Vec::new();
            let r = sim::runner::run(&sc, &reg, None, opts, |item| {
                if let sim::runner::RunItem::Frame(f) = item {
                    lines.push(serde_json::to_string(f)?);
                }
                Ok(())
            })
            .unwrap_or_else(|err| panic!("{}: {err:#}", e.id));
            (lines, r.summary.frames)
        };
        let (a, n) = once();
        let (b, _) = once();
        assert!(n > 0 && a.len() as u64 == n, "{}: no frames", e.id);
        assert!(a == b, "{}: two runs differ", e.id);
        assert!(
            a.iter()
                .all(|l| l.starts_with(r#"{"type":"frame","t_ms":"#)),
            "{}",
            e.id
        );
    }
}
