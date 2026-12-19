//! Finding scenario files.

use std::path::{Path, PathBuf};

use serde::Serialize;
use simkit::{Scenario, SimError};

/// The built-in demo scenario, compiled in so `sim serve` works with no files at all.
pub const CLOCK_DEMO_TOML: &str = include_str!("../../../scenarios/platform/clock-demo.toml");

/// Default scenarios directory, relative to where `sim` is started.
pub const DEFAULT_DIR: &str = "scenarios/platform";

/// One scenario that can be loaded.
#[derive(Clone, Debug, Serialize)]
pub struct ScenarioEntry {
    pub id: String,
    pub title: String,
    /// File it came from; `None` for the built-in demo.
    #[serde(skip)]
    pub path: Option<PathBuf>,
}

/// A scenario file that could not be read.
#[derive(Clone, Debug)]
pub struct Problem {
    pub path: PathBuf,
    pub message: String,
}

/// The built-in `clock-demo` scenario.
pub fn builtin() -> Result<Scenario, SimError> {
    Scenario::from_toml_str(CLOCK_DEMO_TOML, Path::new("."))
}

/// Loads the scenario an entry points at.
pub fn load(entry: &ScenarioEntry) -> Result<Scenario, SimError> {
    match &entry.path {
        Some(p) => Scenario::load(p),
        None => builtin(),
    }
}

/// Every `*.toml` scenario in `dir` (sorted by file name), then `extra` when given, then
/// the built-in demo. The first entry with an id wins. Files that do not parse are
/// returned as problems and left out.
pub fn list(dir: Option<&Path>, extra: Option<&Path>) -> (Vec<ScenarioEntry>, Vec<Problem>) {
    let mut files: Vec<PathBuf> = Vec::new();
    if let Some(dir) = dir
        && let Ok(rd) = std::fs::read_dir(dir)
    {
        files = rd
            .filter_map(Result::ok)
            .map(|e| e.path())
            .filter(|p| p.extension().is_some_and(|x| x == "toml") && p.is_file())
            .collect();
        files.sort();
    }
    if let Some(x) = extra {
        files.push(x.to_path_buf());
    }
    let mut entries: Vec<ScenarioEntry> = Vec::new();
    let mut problems = Vec::new();
    for path in files {
        match Scenario::load(&path) {
            Ok(sc) => {
                if !entries.iter().any(|e| e.id == sc.sim.id) {
                    entries.push(ScenarioEntry {
                        id: sc.sim.id,
                        title: sc.sim.title,
                        path: Some(path),
                    });
                }
            }
            Err(e) => problems.push(Problem {
                path,
                message: e.to_string(),
            }),
        }
    }
    if let Ok(sc) = builtin()
        && !entries.iter().any(|e| e.id == sc.sim.id)
    {
        entries.push(ScenarioEntry {
            id: sc.sim.id,
            title: sc.sim.title,
            path: None,
        });
    }
    (entries, problems)
}
