//! Runs a scenario as fast as possible (`sim run`, `sim export`).

use std::collections::{BTreeMap, BTreeSet};
use std::io::Write;
use std::path::Path;
use std::time::Instant;

use anyhow::Context;
use serde::Serialize;
use simkit::{Artifact, Engine, FieldGrid, Frame, Registry, Scenario};

use crate::Meta;

/// How far to run and what to capture.
#[derive(Clone, Copy, Debug, Default)]
pub struct RunOptions {
    /// Stop at this simulated time instead of the scenario's end.
    pub until_s: Option<f64>,
    /// Also capture every announced field every this many simulated seconds.
    pub field_every_s: Option<f64>,
}

/// One captured grid of a field.
#[derive(Clone, Debug)]
pub struct FieldSnapshot {
    /// The field's `updated_t_ms` when it was captured.
    pub updated_t_ms: u64,
    /// Simulated time of the capture.
    pub captured_t_ms: u64,
    pub grid: FieldGrid,
}

/// Numbers describing a finished run (`summary.json`).
#[derive(Clone, Debug, Serialize)]
pub struct Summary {
    pub scenario: String,
    pub frames: u64,
    pub simulated_ms: u64,
    pub finished: bool,
    /// Real time the run took. The only value here that differs between runs.
    pub wall_ms: u64,
    /// Events per `kind`, each distinct event counted once.
    pub events_by_kind: BTreeMap<String, u64>,
    pub events_total: u64,
    /// Counters of the last frame.
    pub final_counters: BTreeMap<String, f64>,
    pub fields: Vec<String>,
    pub artifacts: Vec<String>,
}

/// Everything a run leaves behind besides its frames.
pub struct RunResult {
    pub meta: Meta,
    pub summary: Summary,
    /// Field id to its snapshots in time order; the last one is the state at the end.
    pub fields: BTreeMap<String, Vec<FieldSnapshot>>,
    pub artifacts: Vec<Artifact>,
}

/// What a run hands to its sink: the meta object once, then every frame in order.
pub enum RunItem<'a> {
    Meta(&'a Meta),
    Frame(&'a Frame),
}

/// Number of frames a run to `until_s` (or the end) produces.
pub fn expected_frames(scenario: &Scenario, until_s: Option<f64>) -> u64 {
    let end = end_ms(scenario, until_s);
    let f = scenario.sim.frame_ms.max(1);
    // One frame per display tick, plus the closing frame when the end is between ticks.
    end / f + u64::from(end % f != 0 && end >= scenario.duration_ms())
}

fn end_ms(scenario: &Scenario, until_s: Option<f64>) -> u64 {
    let dur = scenario.duration_ms();
    match until_s {
        Some(u) if u.is_finite() && u > 0.0 => ((u * 1000.0).round() as u64).min(dur),
        _ => dur,
    }
}

/// Builds the engine and steps it to the end, handing every frame to `sink`.
pub fn run(
    scenario: &Scenario,
    registry: &Registry,
    cache_dir: Option<&Path>,
    opts: RunOptions,
    mut sink: impl FnMut(RunItem<'_>) -> anyhow::Result<()>,
) -> anyhow::Result<RunResult> {
    // Wall time is measured for the summary only; it never reaches a frame.
    let started = Instant::now();
    let mut engine = Engine::new(scenario, registry, cache_dir)?;
    let meta = Meta::of(&engine, Vec::new());
    sink(RunItem::Meta(&meta))?;
    let end = end_ms(scenario, opts.until_s);
    let every_ms = opts
        .field_every_s
        .filter(|s| s.is_finite() && *s > 0.0)
        .map(|s| ((s * 1000.0).round() as u64).max(1));
    let mut next_capture = every_ms;

    let mut frames = 0u64;
    let mut seen_events: BTreeSet<(u64, String, String, String, String)> = BTreeSet::new();
    let mut events_by_kind: BTreeMap<String, u64> = BTreeMap::new();
    let mut final_counters = BTreeMap::new();
    // Field id to the `updated_t_ms` last announced for it.
    let mut announced: BTreeMap<String, u64> = BTreeMap::new();
    let mut fields: BTreeMap<String, Vec<FieldSnapshot>> = BTreeMap::new();

    while engine.t_ms() < end {
        let Some(frame) = engine.next_frame()? else {
            break;
        };
        if frame.t_ms > end {
            break;
        }
        frames += 1;
        for ev in &frame.events {
            let key = (
                ev.t_ms,
                ev.module.clone(),
                ev.kind.clone(),
                ev.entity.clone().unwrap_or_default(),
                ev.text.clone(),
            );
            if seen_events.insert(key) {
                *events_by_kind.entry(ev.kind.clone()).or_insert(0) += 1;
            }
        }
        for f in &frame.fields {
            announced.insert(f.id.clone(), f.updated_t_ms);
        }
        if let (Some(every), Some(due)) = (every_ms, next_capture)
            && frame.t_ms >= due
        {
            capture(&engine, &announced, &mut fields, frame.t_ms);
            next_capture = Some(due + every * ((frame.t_ms - due) / every + 1));
        }
        final_counters.clone_from(&frame.counters);
        sink(RunItem::Frame(&frame))?;
    }
    capture(&engine, &announced, &mut fields, engine.t_ms());
    let artifacts = engine.artifacts();
    let summary = Summary {
        scenario: scenario.sim.id.clone(),
        frames,
        simulated_ms: engine.t_ms(),
        finished: engine.is_finished(),
        wall_ms: started.elapsed().as_millis() as u64,
        events_total: events_by_kind.values().sum(),
        events_by_kind,
        final_counters,
        fields: fields.keys().cloned().collect(),
        artifacts: artifacts.iter().map(|a| a.name.clone()).collect(),
    };
    Ok(RunResult {
        meta,
        summary,
        fields,
        artifacts,
    })
}

/// Captures every announced field whose grid changed since its last snapshot.
fn capture(
    engine: &Engine,
    announced: &BTreeMap<String, u64>,
    fields: &mut BTreeMap<String, Vec<FieldSnapshot>>,
    t_ms: u64,
) {
    for (id, updated) in announced {
        let snaps = fields.entry(id.clone()).or_default();
        if snaps.last().is_some_and(|s| s.updated_t_ms == *updated) {
            continue;
        }
        if let Some(grid) = engine.field(id) {
            snaps.push(FieldSnapshot {
                updated_t_ms: *updated,
                captured_t_ms: t_ms,
                grid,
            });
        }
    }
    fields.retain(|_, v| !v.is_empty());
}

/// A field id as a file name: `/` and anything unusual become `_`.
pub fn safe_name(id: &str) -> String {
    let s: String = id
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || matches!(c, '-' | '_' | '.') {
                c
            } else {
                '_'
            }
        })
        .collect();
    let s = s.trim_matches('.').to_owned();
    if s.is_empty() { "_".to_owned() } else { s }
}

/// `sim run`: writes `frames.jsonl`, `meta.json`, `fields/`, artifacts and
/// `summary.json` into `out`.
pub fn run_to_dir(
    scenario: &Scenario,
    registry: &Registry,
    cache_dir: Option<&Path>,
    opts: RunOptions,
    out: &Path,
) -> anyhow::Result<RunResult> {
    std::fs::create_dir_all(out).with_context(|| format!("creating {}", out.display()))?;
    let frames_path = out.join("frames.jsonl");
    let mut w = std::io::BufWriter::new(
        std::fs::File::create(&frames_path)
            .with_context(|| format!("creating {}", frames_path.display()))?,
    );
    // First line the meta object, then one frame per line.
    let result = run(scenario, registry, cache_dir, opts, |item| {
        match item {
            RunItem::Meta(m) => serde_json::to_writer(&mut w, m)?,
            RunItem::Frame(f) => serde_json::to_writer(&mut w, f)?,
        }
        w.write_all(b"\n")?;
        Ok(())
    })?;
    w.flush()?;
    drop(w);

    write_json(&out.join("meta.json"), &result.meta)?;
    if !result.fields.is_empty() {
        let dir = out.join("fields");
        std::fs::create_dir_all(&dir)?;
        for (id, snaps) in &result.fields {
            let name = safe_name(id);
            let n = snaps.len();
            for (i, s) in snaps.iter().enumerate() {
                // The last snapshot is the state at the end of the run.
                let file = if i + 1 == n {
                    format!("{name}.json")
                } else {
                    format!("{name}.t{}.json", s.captured_t_ms)
                };
                write_json(&dir.join(file), &s.grid)?;
            }
        }
    }
    for a in &result.artifacts {
        let name = safe_name(&a.name);
        std::fs::write(out.join(&name), &a.bytes).with_context(|| format!("writing {name}"))?;
    }
    write_json(&out.join("summary.json"), &result.summary)?;
    Ok(result)
}

fn write_json(path: &Path, value: &impl Serialize) -> anyhow::Result<()> {
    let mut text = serde_json::to_string_pretty(value)?;
    text.push('\n');
    std::fs::write(path, text).with_context(|| format!("writing {}", path.display()))
}
