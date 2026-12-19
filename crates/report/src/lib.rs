//! Link-health report.
//!
//! Input: a [`ReportInput`] (run metadata, per-link timelines, episodes with evidence,
//! optional evaluation against truth, optional map points). Output:
//!
//! 1. `report.json`: [`Report`], schema id [`SCHEMA`], documented in `MODELS.md`.
//! 2. `report.html`: one self-contained file with inline CSS and inline SVG charts
//!    drawn here. No JavaScript, no external assets; prints to PDF from any browser.
//!
//! Wording follows rules R9 and R14: a cause is always "likely", with a confidence
//! below 1. All text placed in the HTML is escaped.

mod html;
pub mod sample;
mod svg;
pub mod text;

use link_health::{Engine, Episode, Evaluation, LatLon, TimelinePoint};
use rfn_types::{Band, HealthSubject, LinkCause};
use serde::{Deserialize, Serialize};
use std::path::Path;

pub use html::render_html;

/// Schema identifier written into `report.json`. Any breaking change bumps the suffix.
pub const SCHEMA: &str = "rfn-link-health-report/v1";

#[derive(Debug, thiserror::Error)]
pub enum ReportError {
    #[error("report I/O: {0}")]
    Io(#[from] std::io::Error),
    #[error("report JSON: {0}")]
    Json(#[from] serde_json::Error),
    #[error("unsupported report schema `{0}`")]
    Schema(String),
}

/// Run metadata shown at the top of the report.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct RunMeta {
    pub title: String,
    /// Operator or customer name.
    pub operator: String,
    pub vehicles: Vec<String>,
    /// Scenario or flight name.
    pub scenario: String,
    pub start_unix_ns: u64,
    pub end_unix_ns: u64,
    /// Data sources used, in plain words ("PX4 ULog", "2 sensor nodes", ...).
    pub data_sources: Vec<String>,
    /// True when the inputs came from a simulation rather than a real flight.
    pub synthetic: bool,
    #[serde(default)]
    pub notes: Option<String>,
}

/// Timeline of one vehicle link or of GNSS reception.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LinkTimeline {
    pub vehicle: String,
    pub subject: HealthSubject,
    pub band: Band,
    /// Optional display name ("ExpressLRS 2.4 GHz control").
    #[serde(default)]
    pub label: Option<String>,
    pub points: Vec<TimelinePoint>,
}

/// What a map point marks.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum MapPointKind {
    Node,
    GroundStation,
    Other,
}

/// A labelled point for the site sketch.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MapPoint {
    pub label: String,
    pub kind: MapPointKind,
    pub position: LatLon,
}

/// Score thresholds used for the states, drawn on the charts.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct ScoreThresholds {
    pub degraded_below: f64,
    pub critical_below: f64,
    pub lost_below: f64,
}

impl Default for ScoreThresholds {
    fn default() -> Self {
        let e = link_health::EpisodeConfig::default();
        Self {
            degraded_below: e.degraded_below,
            critical_below: e.critical_below,
            lost_below: e.lost_below,
        }
    }
}

/// Everything the report is built from.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct ReportInput {
    pub meta: RunMeta,
    pub links: Vec<LinkTimeline>,
    pub episodes: Vec<Episode>,
    #[serde(default)]
    pub evaluation: Option<Evaluation>,
    #[serde(default)]
    pub map_points: Vec<MapPoint>,
    #[serde(default)]
    pub thresholds: ScoreThresholds,
}

impl ReportInput {
    /// Collect timelines and episodes from an engine. Sensor nodes become map points
    /// labelled "Node 1", "Node 2", ... in the engine's order.
    pub fn from_engine(meta: RunMeta, engine: &Engine) -> Self {
        let links = engine
            .subjects()
            .into_iter()
            .map(|(vehicle, subject, band)| LinkTimeline {
                points: engine.timeline(&vehicle, subject).to_vec(),
                vehicle,
                subject,
                band,
                label: None,
            })
            .collect();
        let mut map_points: Vec<MapPoint> = engine
            .nodes()
            .iter()
            .enumerate()
            .map(|(i, n)| MapPoint {
                label: format!("Node {}", i + 1),
                kind: MapPointKind::Node,
                position: n.position,
            })
            .collect();
        if let Some(g) = engine.config().ground_station {
            map_points.push(MapPoint {
                label: "Ground station".to_string(),
                kind: MapPointKind::GroundStation,
                position: g,
            });
        }
        Self {
            meta,
            links,
            episodes: engine.episodes(),
            evaluation: None,
            map_points,
            thresholds: ScoreThresholds {
                degraded_below: engine.config().episode.degraded_below,
                critical_below: engine.config().episode.critical_below,
                lost_below: engine.config().episode.lost_below,
            },
        }
    }
}

/// The longest episode, restated for the summary.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LongestEpisode {
    pub id: u32,
    pub vehicle: String,
    pub subject: HealthSubject,
    pub band: Band,
    pub duration_s: f64,
    pub likely_cause: LinkCause,
    pub confidence: f64,
}

/// Episode count and time for one likely cause.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CauseCount {
    pub likely_cause: LinkCause,
    pub episodes: u32,
    pub total_s: f64,
}

/// Plain-language summary and the numbers behind it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Summary {
    /// One or two sentences for the top of the report.
    pub headline: String,
    pub episode_count: u32,
    /// Sum of episode durations, s (episodes on different links may overlap in time).
    pub degraded_s: f64,
    pub longest: Option<LongestEpisode>,
    /// In the fixed class order of `link_health::ALL_CAUSES`; classes with no episode
    /// are left out.
    pub by_cause: Vec<CauseCount>,
}

/// The document written to `report.json`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Report {
    /// Always [`SCHEMA`].
    pub schema: String,
    pub summary: Summary,
    #[serde(flatten)]
    pub input: ReportInput,
}

/// Build the summary of a report input.
pub fn summarize(input: &ReportInput) -> Summary {
    let eps = &input.episodes;
    // Longest first; ties keep the earliest.
    let longest = eps
        .iter()
        .fold(None::<&Episode>, |best, e| match best {
            Some(b) if b.duration_s() >= e.duration_s() => Some(b),
            _ => Some(e),
        })
        .map(|e| LongestEpisode {
            id: e.id,
            vehicle: e.vehicle.clone(),
            subject: e.subject,
            band: e.band,
            duration_s: e.duration_s(),
            likely_cause: e.likely_cause,
            confidence: e.confidence,
        });
    let by_cause: Vec<CauseCount> = link_health::ALL_CAUSES
        .iter()
        .filter_map(|c| {
            let v: Vec<&Episode> = eps.iter().filter(|e| e.likely_cause == *c).collect();
            (!v.is_empty()).then(|| CauseCount {
                likely_cause: *c,
                episodes: v.len() as u32,
                total_s: v.iter().map(|e| e.duration_s()).sum(),
            })
        })
        .collect();
    let headline = match &longest {
        None => "No degradation episodes were found: every scored link and GNSS reception \
                 stayed in the Good state for the whole time span."
            .to_string(),
        Some(l) => {
            let n = eps.len();
            let what = text::subject_phrase(l.subject, l.band);
            let many_vehicles = input.meta.vehicles.len() > 1;
            let whose = if many_vehicles {
                format!(" of {}", l.vehicle)
            } else {
                String::new()
            };
            let lead = if n == 1 {
                format!(
                    "1 degradation episode: {} on the {what}{whose}",
                    text::duration(l.duration_s)
                )
            } else {
                format!(
                    "{n} degradation episodes; the longest was {} on the {what}{whose}",
                    text::duration(l.duration_s)
                )
            };
            format!(
                "{lead}, {}.",
                text::cause_phrase(l.likely_cause, l.confidence)
            )
        }
    };
    Summary {
        headline,
        episode_count: eps.len() as u32,
        degraded_s: eps.iter().map(Episode::duration_s).sum(),
        longest,
        by_cause,
    }
}

/// Build the JSON document.
pub fn build_report(input: &ReportInput) -> Report {
    Report {
        schema: SCHEMA.to_string(),
        summary: summarize(input),
        input: input.clone(),
    }
}

/// `report.json` as pretty-printed text.
pub fn render_json(input: &ReportInput) -> Result<String, ReportError> {
    Ok(serde_json::to_string_pretty(&build_report(input))?)
}

/// Parse a `report.json`, checking the schema id.
pub fn parse_json(s: &str) -> Result<Report, ReportError> {
    let r: Report = serde_json::from_str(s)?;
    if r.schema != SCHEMA {
        return Err(ReportError::Schema(r.schema));
    }
    Ok(r)
}

/// Write `report.html` and `report.json` into `dir` (created if missing).
pub fn write_report(input: &ReportInput, dir: &Path) -> Result<(), ReportError> {
    std::fs::create_dir_all(dir)?;
    std::fs::write(dir.join("report.html"), render_html(input))?;
    std::fs::write(dir.join("report.json"), render_json(input)?)?;
    Ok(())
}
