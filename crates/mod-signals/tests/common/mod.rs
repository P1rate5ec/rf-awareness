//! Shared helpers for the integration tests.
#![allow(dead_code)]

use std::path::{Path, PathBuf};
use std::sync::Arc;

use simkit::{BuildCtx, Engine, FieldGrid, Frame, Module, Registry, Scenario, SimError, StepCtx};

/// A stand-in terrain provider for tests: seeded synthetic hills.
struct TestTerrain {
    name: String,
}

impl Module for TestTerrain {
    fn name(&self) -> &str {
        &self.name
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
    settings: &toml::Table,
    ctx: &mut BuildCtx<'_>,
) -> Result<Box<dyn Module>, SimError> {
    let amplitude = settings
        .get("amplitude_m")
        .and_then(toml::Value::as_float)
        .unwrap_or(150.0);
    let mut hills = terrain::Synthetic::new(11);
    hills.amplitude_m = amplitude;
    hills.wavelength_m = 8000.0;
    ctx.shared.insert(sim_services::TerrainService {
        elevation: Arc::new(hills),
        source: "synthetic test hills".to_owned(),
    });
    Ok(Box::new(TestTerrain {
        name: name.to_owned(),
    }))
}

pub fn registry() -> Registry {
    let mut reg = Registry::new();
    mod_signals::register(&mut reg);
    // `terrain` stands in for the real provider kind of another crate, which this crate
    // must not depend on: the scenario files name it, the tests get synthetic hills.
    reg.register("terrain", "synthetic terrain for tests", make_terrain);
    reg
}

pub fn scenario_path(file: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../scenarios/platform")
        .join(file)
}

/// A finished run: every frame, its JSON lines, and the engine for field lookups.
pub struct Run {
    pub frames: Vec<Frame>,
    pub jsonl: String,
    pub engine: Engine,
}

impl Run {
    pub fn field(&self, id: &str) -> Option<FieldGrid> {
        self.engine.field(id)
    }

    /// Series values by key, in frame order.
    pub fn series(&self, key: &str) -> Vec<f64> {
        self.frames
            .iter()
            .filter_map(|f| f.series.iter().find(|s| s.key == key).map(|s| s.value))
            .collect()
    }

    /// `(t_ms, value)` of a link metric in every frame that has it.
    pub fn metric(&self, link: &str, metric: &str) -> Vec<(u64, f64)> {
        self.frames
            .iter()
            .filter_map(|f| {
                f.links
                    .iter()
                    .find(|l| l.id == link)
                    .and_then(|l| l.metrics.get(metric))
                    .map(|v| (f.t_ms, *v))
            })
            .collect()
    }

    /// Text of a panel row in the last frame.
    pub fn last_row(&self, panel_title: &str, label: &str) -> Option<String> {
        self.frames.last().and_then(|f| {
            f.panels
                .iter()
                .find(|p| p.title == panel_title)
                .and_then(|p| p.rows.iter().find(|r| r.label == label))
                .map(|r| match &r.value {
                    serde_json::Value::String(s) => s.clone(),
                    other => other.to_string(),
                })
        })
    }

    pub fn events(&self, kind: &str) -> Vec<&simkit::LogEvent> {
        self.frames
            .iter()
            .flat_map(|f| f.events.iter())
            .filter(|e| e.kind == kind)
            .collect()
    }
}

pub fn run_scenario(sc: &Scenario) -> Run {
    let reg = registry();
    let mut engine = Engine::new(sc, &reg, None).expect("engine builds");
    let mut frames = Vec::new();
    let mut jsonl = String::new();
    while let Some(f) = engine.next_frame().expect("step succeeds") {
        jsonl.push_str(&serde_json::to_string(&f).expect("frame serialises"));
        jsonl.push('\n');
        frames.push(f);
    }
    assert!(!frames.is_empty(), "the run produced no frames");
    assert_eq!(frames.last().map(|f| f.state.as_str()), Some("finished"));
    Run {
        frames,
        jsonl,
        engine,
    }
}

pub fn run_str(toml_text: &str) -> Run {
    let sc = Scenario::from_toml_str(toml_text, Path::new(".")).expect("scenario parses");
    run_scenario(&sc)
}

pub fn run_file(file: &str) -> Run {
    let sc = Scenario::load(&scenario_path(file)).expect("scenario file loads");
    run_scenario(&sc)
}

/// Asserts the frame contract: finite numbers everywhere, unique entity ids, links
/// between entities that exist, panel rows with text.
pub fn check_frames(run: &Run) {
    // serde_json writes NaN and infinity as null, and no optional field is written
    // when empty, so a null anywhere means a non-finite number reached a frame.
    assert!(
        !run.jsonl.contains("null"),
        "a frame holds a non-finite number"
    );
    for f in &run.frames {
        let mut ids: Vec<&str> = f.entities.iter().map(|e| e.id.as_str()).collect();
        let n = ids.len();
        ids.sort_unstable();
        ids.dedup();
        assert_eq!(ids.len(), n, "duplicate entity id at t = {} ms", f.t_ms);
        for e in &f.entities {
            match e.frame.as_str() {
                "earth" => {
                    let (lat, lon) = (e.lat.expect("lat"), e.lon.expect("lon"));
                    assert!((-90.0..=90.0).contains(&lat), "{} lat {lat}", e.id);
                    assert!((-360.0..=360.0).contains(&lon), "{} lon {lon}", e.id);
                    assert!(e.alt_m.expect("alt").is_finite());
                }
                "solar" => assert!(e.pos_au.expect("pos").iter().all(|v| v.is_finite())),
                other => panic!("unknown frame `{other}`"),
            }
        }
        for l in &f.links {
            assert!(
                ids.binary_search(&l.from.as_str()).is_ok(),
                "link {} from {}",
                l.id,
                l.from
            );
            assert!(
                ids.binary_search(&l.to.as_str()).is_ok(),
                "link {} to {}",
                l.id,
                l.to
            );
            assert!(l.metrics.values().all(|v| v.is_finite()));
        }
        for p in &f.panels {
            assert!(!p.rows.is_empty(), "panel `{}` is empty", p.title);
            for r in &p.rows {
                assert!(!r.label.is_empty());
            }
        }
        for s in &f.series {
            assert!(s.value.is_finite(), "series {}", s.key);
        }
        for fr in &f.fields {
            let g = run.engine.field(&fr.id);
            assert!(g.is_some(), "field {} is announced but not served", fr.id);
        }
    }
}

pub fn check_field(g: &FieldGrid) {
    assert_eq!(g.values.len(), g.rows * g.cols);
    assert!(g.values.iter().all(|v| v.is_finite()));
    assert!(g.min.is_finite() && g.max.is_finite() && g.min <= g.max);
    assert!(g.ne.lat > g.sw.lat && g.ne.lon > g.sw.lon);
    assert!(serde_json::to_string(g).is_ok_and(|s| !s.contains("null")));
}

/// Wraps module tables in a minimal scenario.
pub fn scenario(duration_s: u64, dt_ms: u64, frame_ms: u64, modules: &str) -> String {
    format!(
        "[sim]\nid = \"t\"\ntitle = \"Test\"\nduration_s = {duration_s}\ndt_ms = {dt_ms}\nframe_ms = {frame_ms}\nseed = 3\nstart_utc = \"2027-03-20T04:00:00Z\"\n\n{modules}"
    )
}
