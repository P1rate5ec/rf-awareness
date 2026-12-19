//! Kind `build-check`: a drone build evaluated while one condition sweeps.

use std::collections::BTreeSet;

use drone_build::{BuildReport, BuildSelection, Catalog, Conditions, evaluate};
use serde::Deserialize;
use simkit::{BuildCtx, LogEvent, Module, Panel, Severity, SimError, Status, StepCtx};

use crate::{builtin_catalog, load_build, parse_settings, round_to};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
enum Axis {
    #[serde(rename = "temperature_c")]
    TemperatureC,
    #[serde(rename = "wind_mps")]
    WindMps,
    #[serde(rename = "payload_g")]
    PayloadG,
}

impl Axis {
    fn key(self) -> &'static str {
        match self {
            Axis::TemperatureC => "temperature_c",
            Axis::WindMps => "wind_mps",
            Axis::PayloadG => "payload_g",
        }
    }

    fn label(self) -> &'static str {
        match self {
            Axis::TemperatureC => "Outside temperature",
            Axis::WindMps => "Wind",
            Axis::PayloadG => "Extra payload",
        }
    }

    fn unit(self) -> &'static str {
        match self {
            Axis::TemperatureC => "C",
            Axis::WindMps => "m/s",
            Axis::PayloadG => "g",
        }
    }
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct Settings {
    #[serde(default = "d_build")]
    build: String,
    #[serde(default = "d_axis")]
    axis: Axis,
    /// Value of the swept condition at the start of the run.
    #[serde(default = "d_from")]
    from: f64,
    /// Value at the end of the run.
    #[serde(default = "d_to")]
    to: f64,
    /// Rows of the fixed table in the panel (0 for none).
    #[serde(default = "d_table")]
    table_points: usize,
    // Conditions that are not swept.
    #[serde(default = "d_temp")]
    temperature_c: f64,
    #[serde(default)]
    battery_temperature_c: Option<f64>,
    #[serde(default)]
    wind_mps: f64,
    #[serde(default)]
    payload_g: f64,
    #[serde(default)]
    altitude_m: f64,
}

fn d_build() -> String {
    "reference".to_owned()
}
fn d_axis() -> Axis {
    Axis::TemperatureC
}
fn d_from() -> f64 {
    20.0
}
fn d_to() -> f64 {
    -30.0
}
fn d_table() -> usize {
    6
}
fn d_temp() -> f64 {
    15.0
}

struct BuildCheck {
    name: String,
    settings: Settings,
    selection: BuildSelection,
    catalog: Catalog,
    duration_ms: u64,
    /// `(value, text)` rows computed once.
    table: Vec<(f64, String, Status)>,
    seen_issues: BTreeSet<String>,
}

fn band_text(report: &BuildReport) -> (String, Status) {
    match &report.performance {
        Some(p) => {
            let b = p.hover_endurance_s;
            (
                format!(
                    "{:.1} (range {:.1} to {:.1})",
                    b.expected / 60.0,
                    b.low / 60.0,
                    b.high / 60.0
                ),
                if report.valid {
                    Status::Good
                } else {
                    Status::Bad
                },
            )
        }
        None => ("cannot fly".to_owned(), Status::Bad),
    }
}

impl BuildCheck {
    fn report_at(&self, value: f64) -> BuildReport {
        let s = &self.settings;
        let mut selection = self.selection.clone();
        let mut conditions = Conditions {
            altitude_m: s.altitude_m,
            temperature_c: s.temperature_c,
            battery_temperature_c: s.battery_temperature_c,
            wind_mps: s.wind_mps,
            ..Conditions::default()
        };
        let mut payload_g = s.payload_g;
        match s.axis {
            Axis::TemperatureC => conditions.temperature_c = value,
            Axis::WindMps => conditions.wind_mps = value.max(0.0),
            Axis::PayloadG => payload_g = value.max(0.0),
        }
        selection.extra_mass_g += payload_g;
        evaluate(&selection, &self.catalog, &conditions)
    }

    fn value_at(&self, t_ms: u64) -> f64 {
        let s = &self.settings;
        let t = if self.duration_ms == 0 {
            1.0
        } else {
            (t_ms as f64 / self.duration_ms as f64).clamp(0.0, 1.0)
        };
        s.from + (s.to - s.from) * t
    }
}

pub(crate) fn build(
    name: &str,
    settings: &toml::Table,
    ctx: &mut BuildCtx<'_>,
) -> Result<Box<dyn Module>, SimError> {
    let s: Settings = parse_settings(name, settings)?;
    let finite = [
        s.from,
        s.to,
        s.temperature_c,
        s.wind_mps,
        s.payload_g,
        s.altitude_m,
        s.battery_temperature_c.unwrap_or(0.0),
    ]
    .iter()
    .all(|v| v.is_finite());
    if !finite || s.wind_mps < 0.0 || s.payload_g < 0.0 || s.table_points > 24 {
        return Err(SimError::module(
            name,
            "settings must be finite, wind_mps and payload_g >= 0, table_points at most 24",
        ));
    }
    if s.axis != Axis::TemperatureC && (s.from < 0.0 || s.to < 0.0) {
        return Err(SimError::module(
            name,
            "from and to must be >= 0 for the wind_mps and payload_g axes",
        ));
    }
    let selection = load_build(name, &s.build, ctx)?;
    let catalog = builtin_catalog(name)?;
    let mut m = BuildCheck {
        name: name.to_owned(),
        duration_ms: (ctx.sim.duration_s * 1000.0).round() as u64,
        settings: s,
        selection,
        catalog,
        table: Vec::new(),
        seen_issues: BTreeSet::new(),
    };
    let n = m.settings.table_points;
    for i in 0..n {
        let t = if n > 1 {
            i as f64 / (n - 1) as f64
        } else {
            0.0
        };
        let value = m.settings.from + (m.settings.to - m.settings.from) * t;
        let (text, status) = band_text(&m.report_at(value));
        m.table.push((value, text, status));
    }
    Ok(Box::new(m))
}

impl Module for BuildCheck {
    fn name(&self) -> &str {
        &self.name
    }

    fn kind(&self) -> &str {
        "build-check"
    }

    fn title(&self) -> String {
        format!("Build check: {}", self.settings.axis.label().to_lowercase())
    }

    fn step(&mut self, ctx: &mut StepCtx<'_>) -> Result<(), SimError> {
        let Some(f) = ctx.frame.as_deref_mut() else {
            return Ok(());
        };
        let axis = self.settings.axis;
        let value = self.value_at(ctx.time.t_ms);
        let report = self.report_at(value);
        let build_name = if report.name.is_empty() {
            self.settings.build.clone()
        } else {
            report.name.clone()
        };

        let mut panel = Panel::new(&self.name, format!("Build check: {build_name}")).row(
            &format!(
                "{} now (sweeps {} to {})",
                axis.label(),
                self.settings.from,
                self.settings.to
            ),
            round_to(value, 1),
            axis.unit(),
            Status::Unknown,
        );
        let key = |metric: &str| format!("{}/{metric}", self.name);
        f.series(key(axis.key()), round_to(value, 2));

        match (&report.performance, &report.mass) {
            (Some(p), mass) => {
                let b = p.hover_endurance_s;
                let ok = if report.valid {
                    Status::Good
                } else {
                    Status::Bad
                };
                panel = panel
                    .row(
                        "Hover endurance, expected",
                        round_to(b.expected / 60.0, 1),
                        "min",
                        ok,
                    )
                    .row(
                        "Hover endurance, low",
                        round_to(b.low / 60.0, 1),
                        "min",
                        Status::Unknown,
                    )
                    .row(
                        "Hover endurance, high",
                        round_to(b.high / 60.0, 1),
                        "min",
                        Status::Unknown,
                    )
                    .row(
                        "Thrust-to-weight",
                        round_to(p.thrust_to_weight, 2),
                        "",
                        if p.thrust_to_weight >= p.target_thrust_to_weight {
                            Status::Good
                        } else if p.thrust_to_weight >= 1.5 {
                            Status::Warn
                        } else {
                            Status::Bad
                        },
                    )
                    .row(
                        "Hover power",
                        round_to(p.hover_power_w, 0),
                        "W",
                        Status::Unknown,
                    )
                    .row(
                        "Usable battery energy",
                        format!(
                            "{:.0} of {:.0}",
                            p.battery.usable_energy_wh.expected, p.battery.nominal_energy_wh
                        ),
                        "Wh",
                        Status::Unknown,
                    )
                    .row(
                        "Range in still air, expected",
                        round_to(p.range_still_air_m.expected / 1000.0, 1),
                        "km",
                        Status::Unknown,
                    );
                if let Some(m) = mass {
                    panel = panel.row(
                        "All-up mass",
                        round_to(m.all_up_mass_g / 1000.0, 2),
                        "kg",
                        Status::Unknown,
                    );
                }
                f.series(
                    key("endurance_expected_min"),
                    round_to(b.expected / 60.0, 3),
                );
                f.series(key("endurance_low_min"), round_to(b.low / 60.0, 3));
                f.series(key("endurance_high_min"), round_to(b.high / 60.0, 3));
                f.series(key("thrust_to_weight"), round_to(p.thrust_to_weight, 3));
                f.series(key("hover_power_w"), round_to(p.hover_power_w, 1));
            }
            (None, _) => {
                panel = panel.row(
                    "Result",
                    "this build cannot fly under these conditions",
                    "",
                    Status::Bad,
                );
            }
        }

        let mut now = BTreeSet::new();
        let mut warnings = 0usize;
        for issue in &report.issues {
            let (status, severity) = match issue.severity {
                drone_build::Severity::Error => (Status::Bad, Severity::Alert),
                drone_build::Severity::Warning => (Status::Warn, Severity::Warn),
                drone_build::Severity::Info => continue,
            };
            warnings += 1;
            panel = panel.row(
                &format!("Warning: {}", issue.code),
                issue.message.clone(),
                "",
                status,
            );
            now.insert(issue.code.clone());
            if !self.seen_issues.contains(&issue.code) {
                f.event(LogEvent {
                    t_ms: ctx.time.t_ms,
                    module: self.name.clone(),
                    severity,
                    kind: "build".to_owned(),
                    text: format!(
                        "{build_name} at {} {:.1} {}: {}",
                        axis.label().to_lowercase(),
                        value,
                        axis.unit(),
                        issue.message
                    ),
                    ..LogEvent::default()
                });
            }
        }
        self.seen_issues = now;
        if warnings == 0 {
            panel = panel.row("Warnings", "none", "", Status::Good);
        }

        for (v, text, status) in &self.table {
            panel = panel.row(
                &format!("Hover endurance at {} {}", round_to(*v, 1), axis.unit()),
                text.clone(),
                "min",
                *status,
            );
        }
        panel = panel.row(
            "Cold-weather curve",
            "an approximation, not fitted to measured pack data (drone-build MODELS.md); the band is low / expected / high",
            "",
            Status::Unknown,
        );
        f.panel(panel);
        Ok(())
    }
}
