//! `sim`: runs simulation-platform scenarios, serves the dashboard and its API, and
//! exports single-file replays (docs/sim-platform.md).
//!
//! Simulation only. Nothing here transmits anything.

pub mod build_api;
pub mod clock_demo;
pub mod export;
pub mod runner;
pub mod scenarios;
pub mod server;
pub mod simloop;
pub mod web;

use serde::Serialize;
use simkit::{Engine, ModuleInfo, Origin, Registry};

use crate::scenarios::ScenarioEntry;

/// Shown by the dashboard on every page.
pub const NOTICE: &str = "Simulation only. Nothing is transmitted.";

/// Every module kind linked into this build.
pub fn registry() -> Registry {
    let mut reg = Registry::new();
    clock_demo::register(&mut reg);
    #[cfg(feature = "all-modules")]
    {
        mod_rf::register(&mut reg);
        mod_signals::register(&mut reg);
        mod_world::register(&mut reg);
        mod_nav::register(&mut reg);
    }
    reg
}

/// The `meta` object: answer of `GET /api/sim/meta`, first WebSocket message and first
/// line of `frames.jsonl`.
#[derive(Clone, Debug, Serialize)]
pub struct Meta {
    /// Always `"meta"`.
    #[serde(rename = "type")]
    pub kind: &'static str,
    pub scenario: String,
    pub title: String,
    pub description: String,
    pub duration_ms: u64,
    pub frame_ms: u64,
    pub start_utc: String,
    pub origin: Origin,
    /// Playback speed the scenario asks for (simulated seconds per real second).
    pub speed: f64,
    pub modules: Vec<ModuleInfo>,
    pub scenarios: Vec<ScenarioEntry>,
    pub notice: &'static str,
}

impl Meta {
    /// Meta for a built engine. `scenarios` is what `load` may be asked for.
    pub fn of(engine: &Engine, scenarios: Vec<ScenarioEntry>) -> Self {
        let sim = &engine.scenario().sim;
        Self {
            kind: "meta",
            scenario: sim.id.clone(),
            title: sim.title.clone(),
            description: sim.description.clone(),
            duration_ms: engine.duration_ms(),
            frame_ms: sim.frame_ms,
            start_utc: sim.start_utc.clone(),
            origin: sim.origin,
            speed: sim.speed,
            modules: engine.modules(),
            scenarios,
            notice: NOTICE,
        }
    }
}
