//! The frame contract (docs/sim-platform.md): what the dashboard consumes.
//!
//! Maps are `BTreeMap` so the JSON is deterministic.

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};
use serde_json::Value;

/// Display status shared by entities, links and panel rows.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Status {
    Good,
    Warn,
    Bad,
    #[default]
    Unknown,
    Off,
}

/// Severity of a log event.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Severity {
    #[default]
    Info,
    Warn,
    Alert,
}

/// Something with a position: a drone, node, station, satellite, planet.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Entity {
    pub id: String,
    pub module: String,
    pub kind: String,
    pub label: String,
    /// `"earth"` or `"solar"`.
    pub frame: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub lat: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub lon: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub alt_m: Option<f64>,
    /// Heliocentric ecliptic J2000 position in AU, when `frame` is `"solar"`.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub pos_au: Option<[f64; 3]>,
    pub status: Status,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub heading_deg: Option<f64>,
    #[serde(skip_serializing_if = "BTreeMap::is_empty", default)]
    pub props: BTreeMap<String, Value>,
}

impl Entity {
    /// An entity on Earth.
    pub fn earth(
        module: &str,
        kind: &str,
        id: impl Into<String>,
        label: impl Into<String>,
        lat: f64,
        lon: f64,
        alt_m: f64,
    ) -> Self {
        Self {
            id: id.into(),
            module: module.to_owned(),
            kind: kind.to_owned(),
            label: label.into(),
            frame: "earth".to_owned(),
            lat: Some(lat),
            lon: Some(lon),
            alt_m: Some(alt_m),
            ..Self::default()
        }
    }

    /// An entity in the solar system (heliocentric ecliptic, AU).
    pub fn solar(
        module: &str,
        kind: &str,
        id: impl Into<String>,
        label: impl Into<String>,
        pos_au: [f64; 3],
    ) -> Self {
        Self {
            id: id.into(),
            module: module.to_owned(),
            kind: kind.to_owned(),
            label: label.into(),
            frame: "solar".to_owned(),
            pos_au: Some(pos_au),
            ..Self::default()
        }
    }

    pub fn status(mut self, s: Status) -> Self {
        self.status = s;
        self
    }

    pub fn heading(mut self, deg: f64) -> Self {
        self.heading_deg = Some(deg);
        self
    }

    pub fn prop(mut self, key: &str, v: impl Into<Value>) -> Self {
        self.props.insert(key.to_owned(), v.into());
        self
    }
}

/// A link between two entities with its metrics.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct LinkView {
    pub id: String,
    pub module: String,
    pub kind: String,
    pub from: String,
    pub to: String,
    pub status: Status,
    pub label: String,
    #[serde(skip_serializing_if = "BTreeMap::is_empty", default)]
    pub metrics: BTreeMap<String, f64>,
    #[serde(skip_serializing_if = "BTreeMap::is_empty", default)]
    pub props: BTreeMap<String, Value>,
}

impl LinkView {
    pub fn new(
        module: &str,
        kind: &str,
        id: impl Into<String>,
        from: impl Into<String>,
        to: impl Into<String>,
        label: impl Into<String>,
    ) -> Self {
        Self {
            id: id.into(),
            module: module.to_owned(),
            kind: kind.to_owned(),
            from: from.into(),
            to: to.into(),
            label: label.into(),
            ..Self::default()
        }
    }

    pub fn status(mut self, s: Status) -> Self {
        self.status = s;
        self
    }

    /// Adds a metric. Non-finite values are dropped (JSON cannot carry them).
    pub fn metric(mut self, key: &str, v: f64) -> Self {
        if v.is_finite() {
            self.metrics.insert(key.to_owned(), v);
        }
        self
    }

    pub fn prop(mut self, key: &str, v: impl Into<Value>) -> Self {
        self.props.insert(key.to_owned(), v.into());
        self
    }
}

/// One row of a panel. `value` is a number or a string.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PanelRow {
    pub label: String,
    pub value: Value,
    pub unit: String,
    pub status: Status,
}

/// A card of labelled values owned by one module.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Panel {
    pub module: String,
    pub title: String,
    pub rows: Vec<PanelRow>,
}

impl Panel {
    pub fn new(module: &str, title: impl Into<String>) -> Self {
        Self {
            module: module.to_owned(),
            title: title.into(),
            rows: Vec::new(),
        }
    }

    pub fn row(mut self, label: &str, value: impl Into<Value>, unit: &str, status: Status) -> Self {
        self.rows.push(PanelRow {
            label: label.to_owned(),
            value: value.into(),
            unit: unit.to_owned(),
            status,
        });
        self
    }
}

/// One sample of a named time series; the dashboard keeps the history.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SeriesPoint {
    pub key: String,
    pub value: f64,
}

/// Announces a grid field (heatmap) that can be fetched by id.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct FieldRef {
    pub id: String,
    pub module: String,
    pub title: String,
    pub unit: String,
    pub updated_t_ms: u64,
}

/// A log event.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct LogEvent {
    pub t_ms: u64,
    pub module: String,
    pub severity: Severity,
    pub kind: String,
    pub text: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub lat: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub lon: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub entity: Option<String>,
}

/// Latitude and longitude in degrees.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct LatLon {
    pub lat: f64,
    pub lon: f64,
}

/// A grid of values over a latitude/longitude box, row-major, south to north.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct FieldGrid {
    pub id: String,
    pub unit: String,
    pub title: String,
    pub sw: LatLon,
    pub ne: LatLon,
    pub rows: usize,
    pub cols: usize,
    pub min: f64,
    pub max: f64,
    /// `rows * cols` values; cells without data hold `nodata`.
    pub values: Vec<f64>,
    pub nodata: f64,
}

/// One display tick of the whole simulation.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Frame {
    /// Always `"frame"`.
    #[serde(rename = "type")]
    pub kind: String,
    pub t_ms: u64,
    pub utc: String,
    /// `running`, `paused` or `finished`. Set by the runner.
    pub state: String,
    pub speed: f64,
    pub entities: Vec<Entity>,
    pub links: Vec<LinkView>,
    pub panels: Vec<Panel>,
    pub series: Vec<SeriesPoint>,
    pub fields: Vec<FieldRef>,
    pub events: Vec<LogEvent>,
    pub counters: BTreeMap<String, f64>,
}

/// Collects what modules want shown in the current frame.
#[derive(Debug, Default)]
pub struct FrameBuilder {
    frame: Frame,
}

impl FrameBuilder {
    pub fn new(t_ms: u64, utc: String) -> Self {
        Self {
            frame: Frame {
                kind: "frame".to_owned(),
                t_ms,
                utc,
                state: "running".to_owned(),
                speed: 1.0,
                ..Frame::default()
            },
        }
    }

    pub fn entity(&mut self, e: Entity) {
        self.frame.entities.push(e);
    }

    pub fn link(&mut self, l: LinkView) {
        self.frame.links.push(l);
    }

    pub fn panel(&mut self, p: Panel) {
        self.frame.panels.push(p);
    }

    /// Adds a series sample. Non-finite values are dropped.
    pub fn series(&mut self, key: impl Into<String>, value: f64) {
        if value.is_finite() {
            self.frame.series.push(SeriesPoint {
                key: key.into(),
                value,
            });
        }
    }

    pub fn field(&mut self, f: FieldRef) {
        self.frame.fields.push(f);
    }

    pub fn event(&mut self, e: LogEvent) {
        self.frame.events.push(e);
    }

    /// Adds to a named counter.
    pub fn count(&mut self, key: &str, add: f64) {
        *self.frame.counters.entry(key.to_owned()).or_insert(0.0) += add;
    }

    /// Sets a named counter.
    pub fn set_counter(&mut self, key: &str, value: f64) {
        self.frame.counters.insert(key.to_owned(), value);
    }

    pub fn t_ms(&self) -> u64 {
        self.frame.t_ms
    }

    pub fn finish(self) -> Frame {
        self.frame
    }
}
