//! `simkit`: the core of the simulation platform (docs/sim-platform.md).
//!
//! A [`Scenario`] file lists modules. A [`Registry`] maps each module `kind` to a
//! factory. The [`Engine`] steps every module on a fixed simulated clock and collects
//! one [`Frame`] per display tick. Nothing here knows about radio, drones or networks:
//! those arrive as modules.
//!
//! Deterministic by construction: the engine has no wall clock and no threads; modules
//! get their seed from [`BuildCtx::seed_for`].

pub mod frame;
pub mod time;

use std::any::{Any, TypeId};
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};

pub use frame::{
    Entity, FieldGrid, FieldRef, Frame, FrameBuilder, LatLon, LinkView, LogEvent, Panel, PanelRow,
    SeriesPoint, Severity, Status,
};

/// Errors from the platform core and from modules.
#[derive(Debug, thiserror::Error)]
pub enum SimError {
    #[error("scenario file {path}: {message}")]
    Scenario { path: String, message: String },
    #[error("unknown module kind `{0}`")]
    UnknownKind(String),
    #[error("module `{module}`: {message}")]
    Module { module: String, message: String },
    #[error("duplicate module name `{0}`")]
    DuplicateName(String),
}

impl SimError {
    /// Shorthand for a module error.
    pub fn module(module: &str, message: impl std::fmt::Display) -> Self {
        SimError::Module {
            module: module.to_owned(),
            message: message.to_string(),
        }
    }
}

/// `[sim]` table of a scenario file.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SimCfg {
    /// Short id, e.g. `link-health`.
    pub id: String,
    pub title: String,
    #[serde(default)]
    pub description: String,
    pub duration_s: f64,
    /// Simulation step.
    #[serde(default = "d_dt_ms")]
    pub dt_ms: u64,
    /// Display tick: one frame every `frame_ms` of simulated time.
    #[serde(default = "d_frame_ms")]
    pub frame_ms: u64,
    #[serde(default = "d_seed")]
    pub seed: u64,
    /// Simulated start time, RFC 3339 UTC, e.g. `2027-01-15T14:00:00Z`.
    #[serde(default = "d_start")]
    pub start_utc: String,
    /// Where the map opens.
    #[serde(default)]
    pub origin: Origin,
    /// Default playback speed (simulated seconds per real second).
    #[serde(default = "d_speed")]
    pub speed: f64,
}

fn d_dt_ms() -> u64 {
    100
}
fn d_frame_ms() -> u64 {
    1000
}
fn d_seed() -> u64 {
    1
}
fn d_start() -> String {
    "2027-01-15T14:00:00Z".to_owned()
}
fn d_speed() -> f64 {
    10.0
}

/// Map view the dashboard opens with.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Origin {
    pub lat: f64,
    pub lon: f64,
    #[serde(default = "d_zoom")]
    pub zoom: f64,
}

fn d_zoom() -> f64 {
    13.0
}

impl Default for Origin {
    fn default() -> Self {
        // Ajax, Ontario demo site.
        Self {
            lat: 43.85,
            lon: -79.03,
            zoom: d_zoom(),
        }
    }
}

/// One `[[module]]` table: `kind`, optional `name` and `enabled`, and the module's own
/// settings (everything else in the table).
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ModuleCfg {
    pub kind: String,
    #[serde(default)]
    pub name: Option<String>,
    #[serde(default = "d_true")]
    pub enabled: bool,
    #[serde(flatten)]
    pub settings: toml::Table,
}

fn d_true() -> bool {
    true
}

/// Longest scenario the engine accepts: ten years of simulated time. Keeps every
/// millisecond count far from `u64` and `i64` overflow.
pub const MAX_DURATION_S: f64 = 10.0 * 365.0 * 86_400.0;

/// A platform scenario: the clock and the list of modules to run, in order.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Scenario {
    pub sim: SimCfg,
    #[serde(default, rename = "module")]
    pub modules: Vec<ModuleCfg>,
    /// Directory of the scenario file; relative paths in module settings resolve here.
    #[serde(skip)]
    pub dir: PathBuf,
}

impl Scenario {
    pub fn from_toml_str(s: &str, dir: &Path) -> Result<Self, SimError> {
        let mut sc: Scenario = toml::from_str(s).map_err(|e| SimError::Scenario {
            path: dir.display().to_string(),
            message: e.to_string(),
        })?;
        sc.dir = dir.to_path_buf();
        sc.validate()?;
        Ok(sc)
    }

    pub fn load(path: &Path) -> Result<Self, SimError> {
        let text = std::fs::read_to_string(path).map_err(|e| SimError::Scenario {
            path: path.display().to_string(),
            message: e.to_string(),
        })?;
        let dir = path.parent().unwrap_or_else(|| Path::new("."));
        Self::from_toml_str(&text, dir).map_err(|e| match e {
            SimError::Scenario { message, .. } => SimError::Scenario {
                path: path.display().to_string(),
                message,
            },
            other => other,
        })
    }

    fn validate(&self) -> Result<(), SimError> {
        let bad = |message: &str| SimError::Scenario {
            path: self.dir.display().to_string(),
            message: message.to_owned(),
        };
        if !(self.sim.duration_s.is_finite() && self.sim.duration_s > 0.0) {
            return Err(bad("sim.duration_s must be positive"));
        }
        if self.sim.duration_s > MAX_DURATION_S {
            return Err(bad(
                "sim.duration_s must be at most ten years (315360000 s)",
            ));
        }
        if self.sim.dt_ms == 0 || self.sim.frame_ms == 0 {
            return Err(bad("sim.dt_ms and sim.frame_ms must be at least 1"));
        }
        if self.sim.frame_ms > MAX_DURATION_S as u64 * 1000 {
            return Err(bad("sim.frame_ms must be at most the longest duration"));
        }
        if !(self.sim.speed.is_finite() && self.sim.speed > 0.0) {
            return Err(bad("sim.speed must be a number above zero"));
        }
        let o = &self.sim.origin;
        if !(o.lat.is_finite() && (-90.0..=90.0).contains(&o.lat))
            || !(o.lon.is_finite() && (-180.0..=180.0).contains(&o.lon))
            || !(o.zoom.is_finite() && (0.0..=24.0).contains(&o.zoom))
        {
            return Err(bad(
                "sim.origin needs lat in -90..=90, lon in -180..=180 and zoom in 0..=24",
            ));
        }
        if self.sim.frame_ms % self.sim.dt_ms != 0 {
            return Err(bad("sim.frame_ms must be a multiple of sim.dt_ms"));
        }
        time::parse_rfc3339_utc(&self.sim.start_utc)
            .ok_or_else(|| bad("sim.start_utc must look like 2027-01-15T14:00:00Z"))?;
        Ok(())
    }

    pub fn duration_ms(&self) -> u64 {
        (self.sim.duration_s * 1000.0).round() as u64
    }
}

/// State shared between modules: one value per Rust type.
///
/// A module that provides a service (terrain, a path-loss model, vehicle positions)
/// inserts a value; later modules read it. Modules run in scenario order, so a reader
/// must be listed after its provider.
#[derive(Default)]
pub struct Shared {
    map: BTreeMap<TypeId, Box<dyn Any + Send>>,
}

impl Shared {
    pub fn insert<T: Any + Send>(&mut self, value: T) {
        self.map.insert(TypeId::of::<T>(), Box::new(value));
    }

    pub fn get<T: Any + Send>(&self) -> Option<&T> {
        self.map
            .get(&TypeId::of::<T>())
            .and_then(|b| b.downcast_ref::<T>())
    }

    pub fn get_mut<T: Any + Send>(&mut self) -> Option<&mut T> {
        self.map
            .get_mut(&TypeId::of::<T>())
            .and_then(|b| b.downcast_mut::<T>())
    }
}

/// Simulated time handed to a module each step.
#[derive(Clone, Copy, Debug)]
pub struct SimTime {
    /// Milliseconds since scenario start, at the END of this step.
    pub t_ms: u64,
    pub dt_ms: u64,
    /// Unix seconds of scenario start.
    pub start_unix_s: i64,
}

impl SimTime {
    pub fn t_s(&self) -> f64 {
        self.t_ms as f64 / 1000.0
    }

    pub fn dt_s(&self) -> f64 {
        self.dt_ms as f64 / 1000.0
    }

    /// Current simulated time as Unix seconds.
    pub fn unix_s(&self) -> f64 {
        self.start_unix_s as f64 + self.t_s()
    }
}

/// What a module gets on every step.
pub struct StepCtx<'a> {
    pub time: SimTime,
    /// `Some` on display ticks: add entities, links, panels, series and events here.
    /// `None` on steps between display ticks.
    pub frame: Option<&'a mut FrameBuilder>,
    pub shared: &'a mut Shared,
}

/// What a module factory gets.
pub struct BuildCtx<'a> {
    pub sim: &'a SimCfg,
    pub start_unix_s: i64,
    /// Directory of the scenario file.
    pub scenario_dir: &'a Path,
    /// Directory for downloaded data (terrain tiles and the like), if configured.
    /// Modules read from it and never fetch during a run.
    pub cache_dir: Option<&'a Path>,
    pub shared: &'a mut Shared,
}

impl BuildCtx<'_> {
    /// A seed for one module, derived from the scenario seed and the module name, so
    /// adding a module does not change the random streams of the others.
    pub fn seed_for(&self, module_name: &str) -> u64 {
        let mut h: u64 = 0xcbf2_9ce4_8422_2325 ^ self.sim.seed;
        for b in module_name.bytes() {
            h ^= u64::from(b);
            h = h.wrapping_mul(0x0000_0100_0000_01b3);
        }
        // SplitMix64 finaliser.
        h = (h ^ (h >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        h = (h ^ (h >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        h ^ (h >> 31)
    }

    /// Resolves a path from module settings relative to the scenario file.
    pub fn resolve(&self, p: &str) -> PathBuf {
        let p = Path::new(p);
        if p.is_absolute() {
            p.to_path_buf()
        } else {
            self.scenario_dir.join(p)
        }
    }
}

/// A file a module produces at the end of a run (a report, a table).
#[derive(Clone, Debug)]
pub struct Artifact {
    /// File name, e.g. `report.html`.
    pub name: String,
    pub content_type: String,
    pub bytes: Vec<u8>,
}

/// A pluggable part of the simulation.
pub trait Module: Send {
    /// Instance name, unique in the run.
    fn name(&self) -> &str;
    /// The registered kind this instance was built from.
    fn kind(&self) -> &str;
    /// Human title for the dashboard's layer list.
    fn title(&self) -> String {
        self.name().to_owned()
    }
    /// Advance to `ctx.time.t_ms`. On display ticks also describe the current state
    /// in `ctx.frame`.
    fn step(&mut self, ctx: &mut StepCtx<'_>) -> Result<(), SimError>;
    /// A grid field announced through `FrameBuilder::field`, computed on request for
    /// the module's current state.
    fn field(&self, _id: &str) -> Option<FieldGrid> {
        None
    }
    /// Files describing the run so far. Called at the end of a run and when the
    /// dashboard asks for a report; must not change simulation state.
    fn artifacts(&self) -> Vec<Artifact> {
        Vec::new()
    }
}

/// Builds a module from its settings table.
pub type Factory = fn(
    name: &str,
    settings: &toml::Table,
    ctx: &mut BuildCtx<'_>,
) -> Result<Box<dyn Module>, SimError>;

/// One registered module kind.
#[derive(Clone)]
pub struct KindInfo {
    pub kind: &'static str,
    pub summary: &'static str,
    pub factory: Factory,
}

/// Module kinds known to this build.
#[derive(Default, Clone)]
pub struct Registry {
    kinds: BTreeMap<&'static str, KindInfo>,
}

impl Registry {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn register(&mut self, kind: &'static str, summary: &'static str, factory: Factory) {
        self.kinds.insert(
            kind,
            KindInfo {
                kind,
                summary,
                factory,
            },
        );
    }

    pub fn kinds(&self) -> impl Iterator<Item = &KindInfo> {
        self.kinds.values()
    }

    pub fn get(&self, kind: &str) -> Option<&KindInfo> {
        self.kinds.get(kind)
    }
}

/// Name, kind and title of a running module, for `meta`.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ModuleInfo {
    pub name: String,
    pub kind: String,
    pub title: String,
}

/// Runs a scenario: owns the clock and the modules.
pub struct Engine {
    scenario: Scenario,
    modules: Vec<Box<dyn Module>>,
    shared: Shared,
    start_unix_s: i64,
    t_ms: u64,
    duration_ms: u64,
}

impl Engine {
    /// Builds every enabled module of the scenario, in order.
    pub fn new(
        scenario: &Scenario,
        registry: &Registry,
        cache_dir: Option<&Path>,
    ) -> Result<Self, SimError> {
        let start_unix_s = time::parse_rfc3339_utc(&scenario.sim.start_utc).unwrap_or(0);
        let mut shared = Shared::default();
        let mut modules: Vec<Box<dyn Module>> = Vec::new();
        let mut names: Vec<String> = Vec::new();
        for m in scenario.modules.iter().filter(|m| m.enabled) {
            let info = registry
                .get(&m.kind)
                .ok_or_else(|| SimError::UnknownKind(m.kind.clone()))?;
            let name = m.name.clone().unwrap_or_else(|| m.kind.clone());
            if names.contains(&name) {
                return Err(SimError::DuplicateName(name));
            }
            let mut ctx = BuildCtx {
                sim: &scenario.sim,
                start_unix_s,
                scenario_dir: &scenario.dir,
                cache_dir,
                shared: &mut shared,
            };
            modules.push((info.factory)(&name, &m.settings, &mut ctx)?);
            names.push(name);
        }
        Ok(Self {
            scenario: scenario.clone(),
            modules,
            shared,
            start_unix_s,
            t_ms: 0,
            duration_ms: scenario.duration_ms(),
        })
    }

    pub fn scenario(&self) -> &Scenario {
        &self.scenario
    }

    pub fn t_ms(&self) -> u64 {
        self.t_ms
    }

    pub fn duration_ms(&self) -> u64 {
        self.duration_ms
    }

    pub fn is_finished(&self) -> bool {
        self.t_ms >= self.duration_ms
    }

    pub fn modules(&self) -> Vec<ModuleInfo> {
        self.modules
            .iter()
            .map(|m| ModuleInfo {
                name: m.name().to_owned(),
                kind: m.kind().to_owned(),
                title: m.title(),
            })
            .collect()
    }

    /// Advances one simulation step. Returns a frame on display ticks.
    pub fn step(&mut self) -> Result<Option<Frame>, SimError> {
        if self.is_finished() {
            return Ok(None);
        }
        let sim = &self.scenario.sim;
        self.t_ms = self.t_ms.saturating_add(sim.dt_ms);
        let time = SimTime {
            t_ms: self.t_ms,
            dt_ms: sim.dt_ms,
            start_unix_s: self.start_unix_s,
        };
        let display = self.t_ms % sim.frame_ms == 0 || self.t_ms >= self.duration_ms;
        let mut builder = display.then(|| {
            FrameBuilder::new(
                self.t_ms,
                time::format_rfc3339_utc(self.start_unix_s + (self.t_ms / 1000) as i64),
            )
        });
        for m in &mut self.modules {
            let mut ctx = StepCtx {
                time,
                frame: builder.as_mut(),
                shared: &mut self.shared,
            };
            m.step(&mut ctx)?;
        }
        Ok(builder.map(|b| {
            let mut f = b.finish();
            if self.t_ms >= self.duration_ms {
                f.state = "finished".to_owned();
            }
            f
        }))
    }

    /// Advances until the next frame (or the end).
    pub fn next_frame(&mut self) -> Result<Option<Frame>, SimError> {
        while !self.is_finished() {
            if let Some(f) = self.step()? {
                return Ok(Some(f));
            }
        }
        Ok(None)
    }

    /// The named field from whichever module provides it.
    pub fn field(&self, id: &str) -> Option<FieldGrid> {
        self.modules.iter().find_map(|m| m.field(id))
    }

    /// Artifacts from every module, in module order.
    pub fn artifacts(&self) -> Vec<Artifact> {
        self.modules.iter().flat_map(|m| m.artifacts()).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Counter {
        name: String,
        n: u64,
    }

    impl Module for Counter {
        fn name(&self) -> &str {
            &self.name
        }
        fn kind(&self) -> &str {
            "counter"
        }
        fn step(&mut self, ctx: &mut StepCtx<'_>) -> Result<(), SimError> {
            self.n += 1;
            if let Some(f) = ctx.frame.as_deref_mut() {
                f.series(format!("{}/n", self.name), self.n as f64);
                f.entity(Entity::earth("counter", "station", "s", "S", 1.0, 2.0, 3.0));
            }
            Ok(())
        }
    }

    fn make(
        name: &str,
        _s: &toml::Table,
        _c: &mut BuildCtx<'_>,
    ) -> Result<Box<dyn Module>, SimError> {
        Ok(Box::new(Counter {
            name: name.to_owned(),
            n: 0,
        }))
    }

    const SC: &str = r#"
[sim]
id = "t"
title = "Test"
duration_s = 3
dt_ms = 100
frame_ms = 1000

[[module]]
kind = "counter"
name = "a"
extra = 5
"#;

    #[test]
    fn runs_and_frames() {
        let sc = Scenario::from_toml_str(SC, Path::new(".")).unwrap();
        assert_eq!(sc.modules[0].settings["extra"].as_integer(), Some(5));
        let mut reg = Registry::new();
        reg.register("counter", "counts", make);
        let mut eng = Engine::new(&sc, &reg, None).unwrap();
        let mut frames = Vec::new();
        while let Some(f) = eng.next_frame().unwrap() {
            frames.push(f);
        }
        assert_eq!(frames.len(), 3);
        assert_eq!(frames[0].t_ms, 1000);
        assert_eq!(frames[0].utc, "2027-01-15T14:00:01Z");
        assert_eq!(frames[2].state, "finished");
        assert_eq!(frames[2].series[0].value, 30.0);
        let json = serde_json::to_string(&frames[0]).unwrap();
        assert!(json.starts_with(r#"{"type":"frame","t_ms":1000"#));
    }

    #[test]
    fn unknown_kind_and_bad_clock() {
        let sc = Scenario::from_toml_str(SC, Path::new(".")).unwrap();
        assert!(matches!(
            Engine::new(&sc, &Registry::new(), None),
            Err(SimError::UnknownKind(_))
        ));
        let bad = SC.replace("frame_ms = 1000", "frame_ms = 250");
        assert!(Scenario::from_toml_str(&bad, Path::new(".")).is_err());
    }

    #[test]
    fn rejects_out_of_range_clock_and_origin() {
        for (from, to) in [
            ("duration_s = 3", "duration_s = 1e300"),
            ("duration_s = 3", "duration_s = nan"),
            ("duration_s = 3", "duration_s = -1"),
            ("dt_ms = 100", "dt_ms = 0"),
            ("frame_ms = 1000", "frame_ms = 9223372036854775807"),
            ("duration_s = 3", "duration_s = 3\nspeed = 0"),
            ("duration_s = 3", "duration_s = 3\nspeed = nan"),
            (
                "duration_s = 3",
                "duration_s = 3\norigin = { lat = 91.0, lon = 0.0 }",
            ),
            (
                "duration_s = 3",
                "duration_s = 3\norigin = { lat = 0.0, lon = inf }",
            ),
            (
                "duration_s = 3",
                "duration_s = 3\norigin = { lat = 0.0, lon = 0.0, zoom = nan }",
            ),
            (
                "duration_s = 3",
                "duration_s = 3\nstart_utc = \"2027-01-15 14:00:00\"",
            ),
        ] {
            let bad = SC.replace(from, to);
            assert!(
                Scenario::from_toml_str(&bad, Path::new(".")).is_err(),
                "accepted {to}"
            );
        }
        // The longest allowed duration still parses, and its millisecond count fits.
        let ok = SC.replace("duration_s = 3", "duration_s = 315360000");
        let sc = Scenario::from_toml_str(&ok, Path::new(".")).unwrap();
        assert_eq!(sc.duration_ms(), 315_360_000_000);
    }

    #[test]
    fn seeds_differ_per_module() {
        let sc = Scenario::from_toml_str(SC, Path::new(".")).unwrap();
        let mut shared = Shared::default();
        let ctx = BuildCtx {
            sim: &sc.sim,
            start_unix_s: 0,
            scenario_dir: Path::new("."),
            cache_dir: None,
            shared: &mut shared,
        };
        assert_ne!(ctx.seed_for("a"), ctx.seed_for("b"));
        assert_eq!(ctx.seed_for("a"), ctx.seed_for("a"));
    }
}
