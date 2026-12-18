//! Radio link budgets inverted for range, and informational Canadian regulatory notes.
//! Receiver-side arithmetic only; nothing is transmitted. See `MODELS.md`.

use crate::catalog::{Antenna, Radio, RadioBand, RadioMode, RadioRole, RadioScheme};
use crate::evaluate::{Issue, Severity};
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

/// Speed of light, m/s.
pub const C: f64 = 299_792_458.0;

/// Free-space path loss, dB (loss positive).
pub fn fspl_db(distance_m: f64, freq_hz: f64) -> f64 {
    20.0 * (4.0 * PI * distance_m * freq_hz / C).log10()
}

/// Distance at which free-space loss equals `max_path_loss_db`, m.
pub fn free_space_range_m(max_path_loss_db: f64, freq_hz: f64) -> f64 {
    C / (4.0 * PI * freq_hz) * 10f64.powf(max_path_loss_db / 20.0)
}

/// Distance at which a log-distance model reaches `max_path_loss_db`, m. The model is
/// free space up to the 1 m reference distance and `10 n log10(d)` beyond it.
pub fn log_distance_range_m(max_path_loss_db: f64, freq_hz: f64, exponent: f64) -> f64 {
    let n = exponent.max(1.0);
    10f64.powf((max_path_loss_db - fspl_db(1.0, freq_hz)) / (10.0 * n))
}

/// Radio horizon over smooth earth with 4/3 effective earth radius, m.
pub fn radio_horizon_m(height_a_m: f64, height_b_m: f64) -> f64 {
    4_120.0 * (height_a_m.max(0.0).sqrt() + height_b_m.max(0.0).sqrt())
}

/// Radius of the first Fresnel zone at mid-path, m.
pub fn fresnel_radius_mid_m(distance_m: f64, freq_hz: f64) -> f64 {
    0.5 * (C / freq_hz * distance_m.max(0.0)).sqrt()
}

/// One direction of a link.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LinkBudget {
    pub tx_power_dbm: f64,
    pub tx_antenna_gain_dbi: f64,
    pub rx_antenna_gain_dbi: f64,
    pub eirp_dbm: f64,
    pub rx_sensitivity_dbm: f64,
    pub fade_margin_db: f64,
    /// Largest path loss that still leaves the fade margin, dB.
    pub max_path_loss_db: f64,
    pub range_free_space_m: f64,
    pub range_log_distance_m: f64,
}

/// Link report for one radio of the build.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RadioReport {
    pub radio_id: String,
    pub name: String,
    pub role: RadioRole,
    pub mode: String,
    pub freq_hz: f64,
    /// Ground transmits, vehicle receives. `None` for a one-way downlink (video).
    pub uplink: Option<LinkBudget>,
    /// Vehicle transmits, ground receives.
    pub downlink: LinkBudget,
    /// `"uplink"` or `"downlink"`: the direction with the shorter range.
    pub limiting_direction: String,
    /// Range of the limiting direction in free space, m.
    pub range_free_space_m: f64,
    /// Range of the limiting direction with the caller's path-loss exponent, m.
    pub range_log_distance_m: f64,
    pub path_loss_exponent: f64,
    /// Smooth-earth radio horizon for the given antenna heights, m.
    pub radio_horizon_m: f64,
    /// Smaller of the log-distance range and the radio horizon, m.
    pub range_limited_m: f64,
    /// First Fresnel zone radius at mid-path for `range_limited_m`, m. Keep at least
    /// 60 % of it clear of terrain and obstacles.
    pub fresnel_radius_m: f64,
    pub note: String,
}

fn budget(
    tx_power_dbm: f64,
    tx_gain: f64,
    rx_gain: f64,
    sensitivity: f64,
    fade: f64,
    freq_hz: f64,
    exponent: f64,
) -> LinkBudget {
    let max_pl = tx_power_dbm + tx_gain + rx_gain - sensitivity - fade;
    LinkBudget {
        tx_power_dbm,
        tx_antenna_gain_dbi: tx_gain,
        rx_antenna_gain_dbi: rx_gain,
        eirp_dbm: tx_power_dbm + tx_gain,
        rx_sensitivity_dbm: sensitivity,
        fade_margin_db: fade,
        max_path_loss_db: max_pl,
        range_free_space_m: free_space_range_m(max_pl, freq_hz),
        range_log_distance_m: log_distance_range_m(max_pl, freq_hz, exponent),
    }
}

/// Inputs shared by all radios of one evaluation.
#[derive(Debug, Clone, Copy)]
pub struct LinkEnvironment {
    pub fade_margin_db: f64,
    pub path_loss_exponent: f64,
    pub vehicle_height_agl_m: f64,
    pub ground_antenna_height_m: f64,
}

/// Link budget for one radio in both directions.
pub fn radio_report(
    radio: &Radio,
    mode: &RadioMode,
    vehicle_antenna: &Antenna,
    ground_antenna: &Antenna,
    env: &LinkEnvironment,
) -> RadioReport {
    let (gv, gg) = (vehicle_antenna.gain_dbi, ground_antenna.gain_dbi);
    let ground_sens = mode.ground_sensitivity_dbm.unwrap_or(mode.sensitivity_dbm);
    let up = radio.ground_tx_power_dbm.map(|p| {
        budget(
            p,
            gg,
            gv,
            mode.sensitivity_dbm,
            env.fade_margin_db,
            radio.freq_hz,
            env.path_loss_exponent,
        )
    });
    let down = budget(
        radio.tx_power_dbm,
        gv,
        gg,
        ground_sens,
        env.fade_margin_db,
        radio.freq_hz,
        env.path_loss_exponent,
    );
    let (up_limits, lim) = match &up {
        Some(u) if u.max_path_loss_db <= down.max_path_loss_db => (true, u.clone()),
        _ => (false, down.clone()),
    };
    let horizon = radio_horizon_m(env.vehicle_height_agl_m, env.ground_antenna_height_m);
    let limited = lim.range_log_distance_m.min(horizon);
    let note = if radio.role == RadioRole::Cellular {
        "Cellular range is set by the network (cell spacing, antenna down-tilt, load), not by this budget. Treat the figure as an upper bound for one cell.".to_string()
    } else if lim.range_log_distance_m > horizon {
        "Limited by the radio horizon over smooth earth for the given heights, before terrain."
            .to_string()
    } else {
        "Limited by the link budget. Terrain, buildings and interference are not included."
            .to_string()
    };
    RadioReport {
        radio_id: radio.info.id.clone(),
        name: radio.info.name.clone(),
        role: radio.role,
        mode: mode.name.clone(),
        freq_hz: radio.freq_hz,
        limiting_direction: if up_limits { "uplink" } else { "downlink" }.to_string(),
        range_free_space_m: lim.range_free_space_m,
        range_log_distance_m: lim.range_log_distance_m,
        path_loss_exponent: env.path_loss_exponent,
        radio_horizon_m: horizon,
        range_limited_m: limited,
        fresnel_radius_m: fresnel_radius_mid_m(limited, radio.freq_hz),
        note,
        uplink: up,
        downlink: down,
    }
}

/// Label attached to every regulatory note.
pub const REG_LABEL: &str = "Informational only: check before relying on this.";

/// Conducted power limit (dBm) and e.i.r.p. limit (dBm) used for the informational
/// licence-exempt band check, with the text of the source and whether we checked it.
fn ism_limit(band: RadioBand, scheme: RadioScheme) -> Option<(f64, f64, &'static str)> {
    match (band, scheme) {
        (RadioBand::Ism2400, RadioScheme::Fhss) => Some((
            30.0,
            36.0,
            "ISED RSS-247 Issue 4 (2025-07-24), frequency hopping in 2400-2483.5 MHz with 75 or more channels: 1 W conducted, 4 W e.i.r.p. (0.125 W conducted with 15 to 74 channels). Checked 2026-12-18 against a secondary summary, not the standard's own text.",
        )),
        (RadioBand::Ism900, _) | (RadioBand::Ism2400, _) | (RadioBand::Ism5800, _) => Some((
            30.0,
            36.0,
            "ISED RSS-247: 1 W conducted and 4 W e.i.r.p. is the usual ceiling for hopping and digital transmission systems in 902-928, 2400-2483.5 and 5725-5850 MHz. Entered from memory, NOT checked against the standard; lower limits apply with few hopping channels.",
        )),
        _ => None,
    }
}

/// Informational Canadian regulatory notes for one radio. Never errors.
pub fn regulatory_notes(radio: &Radio, report: &RadioReport) -> Vec<Issue> {
    let mut out = Vec::new();
    let id = &radio.info.id;
    if let Some((p_lim, eirp_lim, src)) = ism_limit(radio.band, radio.scheme) {
        for (dir, b) in [
            ("ground", report.uplink.as_ref()),
            ("vehicle", Some(&report.downlink)),
        ] {
            let Some(b) = b else { continue };
            if b.tx_power_dbm > p_lim + 1e-9 || b.eirp_dbm > eirp_lim + 1e-9 {
                out.push(Issue {
                    severity: Severity::Warning,
                    code: "reg_ism_power".to_string(),
                    message: format!(
                        "{id}: {dir} transmitter at {:.1} dBm conducted, {:.1} dBm e.i.r.p. is above the licence-exempt ceiling assumed here ({p_lim:.0} dBm conducted, {eirp_lim:.0} dBm e.i.r.p.). {REG_LABEL}",
                        b.tx_power_dbm, b.eirp_dbm
                    ),
                    source: Some(src.to_string()),
                });
            }
        }
        out.push(Issue {
            severity: Severity::Info,
            code: "reg_ism_note".to_string(),
            message: format!(
                "{id}: licence-exempt band; the equipment itself must be ISED certified. {REG_LABEL}"
            ),
            source: Some(src.to_string()),
        });
    }
    if radio.scheme == RadioScheme::Analog && radio.band == RadioBand::Ism5800 {
        out.push(Issue {
            severity: Severity::Info,
            code: "reg_analog_video".to_string(),
            message: format!(
                "{id}: many analog 5.8 GHz video transmitters are not certified for licence-exempt use in Canada and are operated under an amateur radio certificate, which does not allow commercial use. {REG_LABEL}"
            ),
            source: Some("General practice, entered from memory; not checked against an ISED document.".to_string()),
        });
    }
    if radio.band == RadioBand::Cellular {
        out.push(Issue {
            severity: Severity::Info,
            code: "reg_cellular_airborne".to_string(),
            message: format!(
                "{id}: airborne use of cellular spectrum is allowed only in the bands and under the conditions set by ISED (the project brief names SMSE-016-26). This tool does not encode that band list: its text was not available when this was written, so confirm the modem's bands against it. {REG_LABEL}"
            ),
            source: Some("ISED SMSE-016-26 (named in the project brief; not read, not verified).".to_string()),
        });
    }
    out
}
