//! Deep-space downlink budget in the style of the DSN Telecommunications Link Design
//! Handbook (810-005): transmit power, antenna gains, space loss, system noise
//! temperature, then the data rate that meets a required Eb/N0.

use crate::DeepSpaceError;
use crate::ephem::C_M_S;
use serde::{Deserialize, Serialize};

/// Boltzmann constant, dBm/K/Hz.
const BOLTZMANN_DBM_K_HZ: f64 = -198.599;

/// A channel code and the Eb/N0 it needs.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct Code {
    pub name: &'static str,
    /// Required Eb/N0 (information bit), dB, ideal receiver.
    pub required_ebn0_db: f64,
    /// Error-rate criterion of the threshold.
    pub criterion: &'static str,
}

/// Codes used on deep-space links, with approximate thresholds (within about 0.2 dB).
/// Sources: CCSDS 130.1-G-3, "TM Synchronization and Channel Coding: Summary of Concept
/// and Rationale" (performance curves, sections 4 to 7); DSN 810-005 module 208,
/// "Telemetry Data Decoding"; uncoded BPSK from `BER = Q(sqrt(2 Eb/N0))`.
pub const CODES: [Code; 6] = [
    Code {
        name: "uncoded",
        required_ebn0_db: 9.6,
        criterion: "BER 1e-5",
    },
    Code {
        name: "conv-7-1/2",
        required_ebn0_db: 4.5,
        criterion: "BER 1e-5, Viterbi soft decision",
    },
    Code {
        name: "rs-conv",
        required_ebn0_db: 2.5,
        criterion: "BER 1e-6, RS(255,223) + conv (7,1/2), interleave 5",
    },
    Code {
        name: "turbo-1/2",
        required_ebn0_db: 1.0,
        criterion: "FER 1e-4, k = 8920",
    },
    Code {
        name: "turbo-1/3",
        required_ebn0_db: 0.4,
        criterion: "FER 1e-4, k = 8920",
    },
    Code {
        name: "turbo-1/6",
        required_ebn0_db: -0.1,
        criterion: "FER 1e-4, k = 8920",
    },
];

/// Find a code by name.
#[must_use]
pub fn find_code(name: &str) -> Option<Code> {
    CODES
        .iter()
        .copied()
        .find(|c| c.name.eq_ignore_ascii_case(name))
}

/// Inputs of a one-way deep-space link.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct DeepSpaceLink {
    /// Transmitter RF output power, W.
    pub tx_power_w: f64,
    pub tx_dish_diameter_m: f64,
    pub tx_dish_efficiency: f64,
    pub rx_dish_diameter_m: f64,
    pub rx_dish_efficiency: f64,
    /// Carrier frequency, Hz (S band about 2.3 GHz, X band 8.4 GHz, Ka band 32 GHz).
    pub freq_hz: f64,
    pub range_m: f64,
    /// Receive system noise temperature (antenna, atmosphere, LNA), K.
    pub system_noise_temp_k: f64,
    /// Sum of circuit, pointing, polarisation and atmospheric losses, dB.
    pub losses_db: f64,
    /// Share of total power not available to data (residual carrier, ranging), dB.
    pub modulation_loss_db: f64,
    /// Design margin held back, dB.
    pub margin_db: f64,
}

/// Outputs of the budget.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct LinkResult {
    pub tx_gain_dbi: f64,
    pub rx_gain_dbi: f64,
    pub eirp_dbm: f64,
    pub space_loss_db: f64,
    /// Total received power, dBm.
    pub rx_power_dbm: f64,
    /// Total power to noise density, dB-Hz.
    pub pt_n0_dbhz: f64,
    /// Highest data rate meeting the code's Eb/N0 with the margin, bit/s.
    pub max_data_rate_bps: f64,
}

fn dish_gain_dbi(d: f64, eff: f64, f: f64) -> f64 {
    let x = core::f64::consts::PI * d * f / C_M_S;
    10.0 * (eff * x * x).log10()
}

/// Compute the budget for `code`:
/// `Pt/N0 = EIRP - space loss - losses + Gr - k - 10 log T`,
/// `rate = Pt/N0 - modulation loss - Eb/N0 required - margin` (in dB-Hz).
pub fn deep_space_link(l: &DeepSpaceLink, code: Code) -> Result<LinkResult, DeepSpaceError> {
    let positive = [
        l.tx_power_w,
        l.tx_dish_diameter_m,
        l.rx_dish_diameter_m,
        l.freq_hz,
        l.range_m,
        l.system_noise_temp_k,
    ];
    if positive.iter().any(|v| v.is_nan() || *v <= 0.0) {
        return Err(DeepSpaceError::Invalid(
            "powers, sizes, frequency, range and temperature must be positive",
        ));
    }
    for e in [l.tx_dish_efficiency, l.rx_dish_efficiency] {
        if e.is_nan() || e <= 0.0 || e > 1.0 {
            return Err(DeepSpaceError::Invalid("dish efficiency must be in (0, 1]"));
        }
    }
    let gt = dish_gain_dbi(l.tx_dish_diameter_m, l.tx_dish_efficiency, l.freq_hz);
    let gr = dish_gain_dbi(l.rx_dish_diameter_m, l.rx_dish_efficiency, l.freq_hz);
    let eirp = 10.0 * (l.tx_power_w * 1000.0).log10() + gt;
    let space = 20.0 * (4.0 * core::f64::consts::PI * l.range_m * l.freq_hz / C_M_S).log10();
    let pr = eirp - space - l.losses_db + gr;
    let pt_n0 = pr - BOLTZMANN_DBM_K_HZ - 10.0 * l.system_noise_temp_k.log10();
    let rate_db = pt_n0 - l.modulation_loss_db - code.required_ebn0_db - l.margin_db;
    Ok(LinkResult {
        tx_gain_dbi: gt,
        rx_gain_dbi: gr,
        eirp_dbm: eirp,
        space_loss_db: space,
        rx_power_dbm: pr,
        pt_n0_dbhz: pt_n0,
        max_data_rate_bps: 10f64.powf(rate_db / 10.0),
    })
}

/// Eb/N0 (dB) achieved at a chosen data rate, before margin.
#[must_use]
pub fn ebn0_at_rate_db(result: &LinkResult, link: &DeepSpaceLink, data_rate_bps: f64) -> f64 {
    result.pt_n0_dbhz - link.modulation_loss_db - 10.0 * data_rate_bps.log10()
}
