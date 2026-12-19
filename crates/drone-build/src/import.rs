//! Importer for a user's own measured static propeller data.
//!
//! The crate ships no third-party propeller tables (UIUC and APC files carry no explicit
//! reuse grant). Users who have their own thrust-stand data, or who have downloaded data
//! they are entitled to use, convert it to this small CSV form and fit coefficients:
//!
//! ```text
//! # comment lines start with '#'
//! rpm,thrust_n,power_w
//! 3000,6.1,48
//! 4000,10.9,113
//! ```
//!
//! `power_w` is mechanical shaft power. Rows are static (zero airspeed) points.

use crate::physics::{figure_of_merit, prop_power_w, prop_thrust_n};
use serde::{Deserialize, Serialize};

/// Result of fitting static coefficients to measured points.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PropFit {
    pub ct_static: f64,
    pub cp_static: f64,
    pub figure_of_merit: f64,
    pub points: usize,
    /// Largest relative thrust error of the fit over the points.
    pub max_thrust_error: f64,
    /// Largest relative power error of the fit over the points.
    pub max_power_error: f64,
}

/// Errors from the measured-data importer.
#[derive(Debug, thiserror::Error, PartialEq)]
pub enum ImportError {
    #[error("line {line}: expected `rpm,thrust_n,power_w`, got `{text}`")]
    BadRow { line: usize, text: String },
    #[error("need at least one data row with positive rpm, thrust and power")]
    NoData,
    #[error("diameter and air density must be positive")]
    BadInput,
}

/// Least-squares fit (through the origin) of CT and CP to static points.
///
/// `air_density` is the density during the measurement, kg/m^3.
pub fn fit_static_coefficients(
    csv: &str,
    diameter_m: f64,
    air_density: f64,
) -> Result<PropFit, ImportError> {
    if !(diameter_m > 0.0 && air_density > 0.0) {
        return Err(ImportError::BadInput);
    }
    let mut rows: Vec<(f64, f64, f64)> = Vec::new();
    for (i, raw) in csv.lines().enumerate() {
        let line = raw.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let cells: Vec<&str> = line.split(',').map(str::trim).collect();
        let parsed: Vec<f64> = cells.iter().filter_map(|c| c.parse().ok()).collect();
        if cells.len() != 3 || parsed.len() != 3 {
            if rows.is_empty() && parsed.is_empty() && cells.len() == 3 {
                continue; // header row
            }
            return Err(ImportError::BadRow {
                line: i + 1,
                text: line.to_string(),
            });
        }
        if parsed.iter().all(|x| x.is_finite() && *x > 0.0) {
            rows.push((parsed[0] / 60.0, parsed[1], parsed[2]));
        }
    }
    if rows.is_empty() {
        return Err(ImportError::NoData);
    }
    let (mut st, mut sxx, mut sp, mut syy) = (0.0, 0.0, 0.0, 0.0);
    for &(n, t, p) in &rows {
        let x = prop_thrust_n(1.0, air_density, n, diameter_m);
        let y = prop_power_w(1.0, air_density, n, diameter_m);
        st += t * x;
        sxx += x * x;
        sp += p * y;
        syy += y * y;
    }
    let (ct, cp) = (st / sxx, sp / syy);
    let (mut et, mut ep) = (0.0_f64, 0.0_f64);
    for &(n, t, p) in &rows {
        et = et.max((prop_thrust_n(ct, air_density, n, diameter_m) - t).abs() / t);
        ep = ep.max((prop_power_w(cp, air_density, n, diameter_m) - p).abs() / p);
    }
    Ok(PropFit {
        ct_static: ct,
        cp_static: cp,
        figure_of_merit: figure_of_merit(ct, cp),
        points: rows.len(),
        max_thrust_error: et,
        max_power_error: ep,
    })
}
