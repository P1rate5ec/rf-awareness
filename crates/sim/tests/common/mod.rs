//! Shared test fixtures.
#![allow(dead_code)]

use std::path::{Path, PathBuf};

use sim::server::AppState;
use sim::simloop::{SimConfig, SimHandle};
use sim::web::WebAssets;
use simkit::{Artifact, BuildCtx, Module, Registry, Scenario, SimError, StepCtx};

/// A short clock-demo scenario with the given id.
pub fn scenario_toml(id: &str, duration_s: u32) -> String {
    format!(
        r#"
[sim]
id = "{id}"
title = "Test {id}"
description = "Test scenario"
duration_s = {duration_s}
dt_ms = 100
frame_ms = 500
seed = 3
speed = 2.0
origin = {{ lat = 43.85, lon = -79.03, zoom = 13.0 }}

[[module]]
kind = "clock-demo"
name = "clock"
period_s = 20.0
field_every_s = 2.0
"#
    )
}

/// Writes scenarios `one` and `two` into `dir` and returns the path of `one`.
pub fn write_scenarios(dir: &Path) -> PathBuf {
    let one = dir.join("one.toml");
    std::fs::write(&one, scenario_toml("one", 120)).unwrap();
    std::fs::write(dir.join("two.toml"), scenario_toml("two", 60)).unwrap();
    std::fs::write(dir.join("broken.toml"), "this is not a scenario").unwrap();
    one
}

struct Reporter;

impl Module for Reporter {
    fn name(&self) -> &str {
        "reporter"
    }
    fn kind(&self) -> &str {
        "test-reporter"
    }
    fn step(&mut self, _ctx: &mut StepCtx<'_>) -> Result<(), SimError> {
        Ok(())
    }
    fn artifacts(&self) -> Vec<Artifact> {
        vec![
            Artifact {
                name: "report.html".to_owned(),
                content_type: "text/html".to_owned(),
                bytes: b"<!doctype html><title>Test report</title><p>ok</p>".to_vec(),
            },
            Artifact {
                name: "report.json".to_owned(),
                content_type: "application/json".to_owned(),
                bytes: br#"{"ok":true}"#.to_vec(),
            },
        ]
    }
}

fn make_reporter(
    _name: &str,
    _settings: &toml::Table,
    _ctx: &mut BuildCtx<'_>,
) -> Result<Box<dyn Module>, SimError> {
    Ok(Box::new(Reporter))
}

/// The real registry plus a test kind that provides a report.
pub fn registry() -> Registry {
    let mut reg = sim::registry();
    reg.register("test-reporter", "test: provides a report", make_reporter);
    reg
}

/// A running simulation over a temporary scenarios directory.
pub fn start(dir: &Path, with_report: bool) -> AppState {
    let one = write_scenarios(dir);
    let mut text = std::fs::read_to_string(&one).unwrap();
    if with_report {
        text.push_str("\n[[module]]\nkind = \"test-reporter\"\n");
    }
    let scenario = Scenario::from_toml_str(&text, dir).unwrap();
    let config = SimConfig {
        scenarios_dir: Some(dir.to_path_buf()),
        scenario_file: None,
        cache_dir: None,
    };
    AppState {
        sim: SimHandle::start(scenario, registry(), config).unwrap(),
        web: WebAssets::Embedded,
        local_only: true,
    }
}
