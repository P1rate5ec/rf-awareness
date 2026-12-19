//! Build tab: `GET /api/build/catalog` and `POST /api/build/evaluate`, backed by the
//! `drone-build` crate.
//!
//! The dashboard draws the answer by shape (web/README.md, "Build tab"), so this file
//! turns `drone_build::BuildReport` into a flat `metrics` map with unit suffixes, a
//! `warnings` list, a mass breakdown, a power curve and the raw report.

use std::collections::BTreeMap;

use drone_build::{BuildReport, BuildSelection, Catalog, Conditions, Severity, evaluate};
use serde::Deserialize;
use serde_json::{Map, Value, json};

/// Body of `POST /api/build/evaluate`.
#[derive(Debug, Deserialize)]
pub struct EvaluateRequest {
    /// A `drone_build::BuildSelection`.
    pub selection: Value,
    /// `drone_build::Conditions` fields, plus `payload_g` (extra mass carried, grams).
    #[serde(default)]
    pub conditions: Value,
}

/// The parts catalogue as JSON, with `default_selection` set to the reference build.
pub fn catalog_json() -> Result<Value, String> {
    let catalog = Catalog::builtin().map_err(|e| e.to_string())?;
    let mut v = serde_json::to_value(&catalog).map_err(|e| e.to_string())?;
    if let (Value::Object(m), Ok(reference)) = (&mut v, drone_build::reference_build()) {
        m.insert(
            "default_selection".to_owned(),
            serde_json::to_value(&reference).map_err(|e| e.to_string())?,
        );
    }
    Ok(v)
}

/// Evaluates a build. `Err` is a message for a 400 answer.
pub fn evaluate_json(req: EvaluateRequest) -> Result<Value, String> {
    let catalog = Catalog::builtin().map_err(|e| e.to_string())?;
    let mut selection: BuildSelection = serde_json::from_value(req.selection)
        .map_err(|e| format!("selection is not a valid build: {e}"))?;
    let mut cond_map = match req.conditions {
        Value::Object(m) => m,
        Value::Null => Map::new(),
        _ => return Err("conditions must be an object".to_owned()),
    };
    // The dashboard's "extra payload" is mass on top of the selected parts.
    let payload_g = match cond_map.remove("payload_g") {
        None | Some(Value::Null) => 0.0,
        Some(v) => v
            .as_f64()
            .filter(|g| g.is_finite() && *g >= 0.0)
            .ok_or("conditions.payload_g must be a number of grams, zero or more")?,
    };
    selection.extra_mass_g += payload_g;
    let conditions: Conditions = serde_json::from_value(Value::Object(cond_map))
        .map_err(|e| format!("conditions are not valid: {e}"))?;
    let report = evaluate(&selection, &catalog, &conditions);
    Ok(shape(&report))
}

fn shape(r: &BuildReport) -> Value {
    let warnings: Vec<Value> = r
        .issues
        .iter()
        .map(|i| {
            json!({
                "severity": match i.severity {
                    Severity::Error => "error",
                    Severity::Warning => "warn",
                    Severity::Info => "info",
                },
                "code": i.code,
                "text": match &i.source {
                    Some(src) if !src.is_empty() => format!("{} (source: {src})", i.message),
                    _ => i.message.clone(),
                },
            })
        })
        .collect();

    let mut metrics = Map::new();
    // JSON maps are sorted by key here, so the reading order travels separately.
    let mut order: Vec<String> = Vec::new();
    let mut put = |key: &str, v: f64, decimals: i32| {
        if v.is_finite() {
            let k = 10f64.powi(decimals);
            metrics.insert(key.to_owned(), json!((v * k).round() / k));
            order.push(key.to_owned());
        }
    };
    if let Some(m) = &r.mass {
        put("all_up_mass_g", m.all_up_mass_g, 0);
    }
    if let Some(p) = &r.performance {
        put("thrust_to_weight", p.thrust_to_weight, 2);
        put(
            "payload_capacity_remaining_g",
            p.payload_capacity_remaining_g,
            0,
        );
        put("hover_power_w", p.hover_power_w, 0);
        put("hover_current_a", p.hover_current_a, 1);
        put("hover_throttle_pct", p.hover_throttle * 100.0, 1);
        put(
            "hover_endurance_expected_min",
            p.hover_endurance_s.expected / 60.0,
            1,
        );
        put(
            "hover_endurance_pessimistic_min",
            p.hover_endurance_s.low / 60.0,
            1,
        );
        put(
            "hover_endurance_optimistic_min",
            p.hover_endurance_s.high / 60.0,
            1,
        );
        put("cruise_speed_mps", p.cruise_speed_mps, 1);
        put(
            "cruise_endurance_expected_min",
            p.cruise_endurance_s.expected / 60.0,
            1,
        );
        put(
            "range_still_air_expected_km",
            p.range_still_air_m.expected / 1000.0,
            1,
        );
        if p.wind_mps > 0.0 {
            put(
                "range_into_wind_expected_km",
                p.range_headwind_m.expected / 1000.0,
                1,
            );
        }
        put(
            "radius_out_and_back_expected_km",
            p.radius_out_and_back_m.expected / 1000.0,
            1,
        );
        put("max_speed_mps", p.max_speed_mps, 1);
        put(
            "battery_usable_energy_expected_wh",
            p.battery.usable_energy_wh.expected,
            0,
        );
        put(
            "battery_cell_temperature_c",
            p.battery.cell_temperature_c,
            0,
        );
        put("max_pack_current_a", p.max_pack_current_a, 0);
    }
    put("parts_cost_estimate_cad", r.cost.total_cad_est, 0);

    let mut out = Map::new();
    out.insert("valid".to_owned(), json!(r.valid));
    out.insert("warnings".to_owned(), Value::Array(warnings));
    out.insert("metrics".to_owned(), Value::Object(metrics));
    out.insert("metric_order".to_owned(), json!(order));
    if !r.radios.is_empty() {
        let rows: Vec<Value> = r
            .radios
            .iter()
            .map(|x| {
                json!({
                    "label": format!("Radio range, {} ({})", x.name, x.mode),
                    "value": (x.range_limited_m / 100.0).round() / 10.0,
                    "unit": "km",
                })
            })
            .collect();
        out.insert("radio_ranges".to_owned(), Value::Array(rows));
    }
    if let Some(m) = &r.mass {
        // Grams per part class, for the bar chart.
        let mut by_class: BTreeMap<String, f64> = BTreeMap::new();
        for it in &m.items {
            *by_class.entry(it.class.clone()).or_insert(0.0) += it.mass_g_total;
        }
        if by_class.len() >= 3 {
            out.insert("mass_breakdown_g".to_owned(), json!(by_class));
        }
    }
    if let Some(v) = &r.vehicle {
        if v.power_curve.len() >= 3 {
            out.insert("power_curve".to_owned(), json!(v.power_curve));
        }
        out.insert("vehicle".to_owned(), json!(v));
    }
    // Everything the calculator returned, unshaped.
    out.insert("full_report".to_owned(), json!(r));
    Value::Object(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reference_build_evaluates_with_real_numbers() {
        let cat = catalog_json().unwrap();
        let sel = cat["default_selection"].clone();
        assert!(cat["frames"].as_array().is_some_and(|a| !a.is_empty()));
        let out = evaluate_json(EvaluateRequest {
            selection: sel.clone(),
            conditions: json!({"temperature_c": 20, "payload_g": 0, "wind_mps": 0}),
        })
        .unwrap();
        assert_eq!(out["valid"], json!(true));
        let hover = out["metrics"]["hover_power_w"].as_f64().unwrap();
        let mass = out["metrics"]["all_up_mass_g"].as_f64().unwrap();
        assert!(hover > 50.0 && hover < 5000.0, "hover power {hover}");
        // A heavier build hovers on more power.
        let heavy = evaluate_json(EvaluateRequest {
            selection: sel,
            conditions: json!({"payload_g": 500}),
        })
        .unwrap();
        assert_eq!(
            heavy["metrics"]["all_up_mass_g"].as_f64().unwrap(),
            mass + 500.0
        );
        assert!(heavy["metrics"]["hover_power_w"].as_f64().unwrap() > hover);
    }

    #[test]
    fn bad_requests_are_explained() {
        let e = evaluate_json(EvaluateRequest {
            selection: json!({"frame": "x"}),
            conditions: Value::Null,
        })
        .unwrap_err();
        assert!(e.contains("selection"), "{e}");
        let cat = catalog_json().unwrap();
        let e = evaluate_json(EvaluateRequest {
            selection: cat["default_selection"].clone(),
            conditions: json!({"payload_g": "heavy"}),
        })
        .unwrap_err();
        assert!(e.contains("payload_g"), "{e}");
    }
}
