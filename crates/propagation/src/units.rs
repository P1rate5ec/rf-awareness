//! dB arithmetic, thermal noise and link budgets.

use serde::{Deserialize, Serialize};

/// Boltzmann constant, J/K (exact, SI 2019).
pub const BOLTZMANN_J_K: f64 = 1.380_649e-23;
/// Reference noise temperature, kelvin.
pub const T0_K: f64 = 290.0;

/// Power ratio to decibels.
pub fn lin_to_db(ratio: f64) -> f64 {
    10.0 * ratio.log10()
}

/// Decibels to power ratio.
pub fn db_to_lin(db: f64) -> f64 {
    10f64.powf(db / 10.0)
}

/// Milliwatts to dBm.
pub fn mw_to_dbm(mw: f64) -> f64 {
    10.0 * mw.log10()
}

/// dBm to milliwatts.
pub fn dbm_to_mw(dbm: f64) -> f64 {
    10f64.powf(dbm / 10.0)
}

/// Watts to dBm.
pub fn watts_to_dbm(w: f64) -> f64 {
    10.0 * w.log10() + 30.0
}

/// dBm to watts.
pub fn dbm_to_watts(dbm: f64) -> f64 {
    10f64.powf((dbm - 30.0) / 10.0)
}

/// Sum of powers given in dB units (dBm in, dBm out). Terms of `-inf` or NaN are
/// skipped; an empty sum is `-inf`.
pub fn power_sum_db(levels_db: &[f64]) -> f64 {
    let total: f64 = levels_db
        .iter()
        .filter(|l| l.is_finite())
        .map(|&l| db_to_lin(l))
        .sum();
    if total > 0.0 {
        lin_to_db(total)
    } else {
        f64::NEG_INFINITY
    }
}

/// Thermal noise power `k T B` in dBm for a noise temperature in kelvin.
pub fn thermal_noise_dbm(bandwidth_hz: f64, temperature_k: f64) -> f64 {
    watts_to_dbm(BOLTZMANN_J_K * temperature_k * bandwidth_hz)
}

/// Receiver noise floor in dBm: `k T0 B` at 290 K plus the noise figure.
pub fn noise_floor_dbm(bandwidth_hz: f64, noise_figure_db: f64) -> f64 {
    thermal_noise_dbm(bandwidth_hz, T0_K) + noise_figure_db
}

/// Inputs of a link budget.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct LinkBudgetInput {
    /// Transmitter output power, dBm.
    pub tx_power_dbm: f64,
    /// Transmit antenna gain, dBi.
    pub tx_gain_dbi: f64,
    /// Transmit-side losses (feeder, connectors), dB, positive.
    pub tx_loss_db: f64,
    /// Path loss between isotropic antennas, dB, positive (`PathResult::loss_db`).
    pub path_loss_db: f64,
    /// Receive antenna gain, dBi.
    pub rx_gain_dbi: f64,
    /// Receive-side losses (feeder, polarisation, implementation), dB, positive.
    pub rx_loss_db: f64,
    /// Receiver noise bandwidth, Hz.
    pub bandwidth_hz: f64,
    /// Receiver noise figure, dB.
    pub noise_figure_db: f64,
    /// SNR the waveform needs, dB.
    pub required_snr_db: f64,
}

impl LinkBudgetInput {
    /// Fills the antenna gains and path loss from a model result; feeder losses are 0.
    pub fn for_path(
        input: &crate::PathInput,
        result: &crate::PathResult,
        tx_power_dbm: f64,
        bandwidth_hz: f64,
        noise_figure_db: f64,
        required_snr_db: f64,
    ) -> Self {
        Self {
            tx_power_dbm,
            tx_gain_dbi: input.tx.antenna_gain_dbi,
            tx_loss_db: 0.0,
            path_loss_db: result.loss_db,
            rx_gain_dbi: input.rx.antenna_gain_dbi,
            rx_loss_db: 0.0,
            bandwidth_hz,
            noise_figure_db,
            required_snr_db,
        }
    }

    /// Evaluates the budget.
    pub fn evaluate(&self) -> LinkBudget {
        let eirp_dbm = self.tx_power_dbm + self.tx_gain_dbi - self.tx_loss_db;
        let total_loss_db = self.tx_loss_db + self.path_loss_db + self.rx_loss_db;
        let rx_power_dbm = eirp_dbm - self.path_loss_db + self.rx_gain_dbi - self.rx_loss_db;
        let noise_floor_dbm = noise_floor_dbm(self.bandwidth_hz, self.noise_figure_db);
        let snr_db = rx_power_dbm - noise_floor_dbm;
        LinkBudget {
            eirp_dbm,
            total_loss_db,
            rx_gain_dbi: self.rx_gain_dbi,
            rx_power_dbm,
            noise_floor_dbm,
            snr_db,
            required_snr_db: self.required_snr_db,
            margin_db: snr_db - self.required_snr_db,
        }
    }
}

/// Result of a link budget.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct LinkBudget {
    /// Effective isotropic radiated power, dBm.
    pub eirp_dbm: f64,
    /// Transmit-side, path and receive-side losses together, dB.
    pub total_loss_db: f64,
    /// Receive antenna gain, dBi.
    pub rx_gain_dbi: f64,
    /// Power at the receiver input, dBm.
    pub rx_power_dbm: f64,
    /// Noise floor in the receiver bandwidth, dBm.
    pub noise_floor_dbm: f64,
    /// Signal-to-noise ratio, dB.
    pub snr_db: f64,
    /// SNR the waveform needs, dB.
    pub required_snr_db: f64,
    /// `snr_db - required_snr_db`; the link closes when this is at least 0.
    pub margin_db: f64,
}

impl LinkBudget {
    /// True when the margin is not negative.
    pub fn closes(&self) -> bool {
        self.margin_db >= 0.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn conversions() {
        assert!((lin_to_db(2.0) - 3.0103).abs() < 1e-4);
        assert!((db_to_lin(30.0) - 1000.0).abs() < 1e-9);
        assert!((watts_to_dbm(1.0) - 30.0).abs() < 1e-12);
        assert!((dbm_to_watts(30.0) - 1.0).abs() < 1e-12);
        assert!((dbm_to_mw(mw_to_dbm(0.25)) - 0.25).abs() < 1e-12);
    }

    #[test]
    fn power_sum() {
        assert!((power_sum_db(&[-90.0, -90.0]) + 86.9897).abs() < 1e-4);
        assert!((power_sum_db(&[-60.0, -100.0]) + 59.99957).abs() < 1e-4);
        assert_eq!(power_sum_db(&[]), f64::NEG_INFINITY);
        assert!((power_sum_db(&[f64::NEG_INFINITY, -70.0]) + 70.0).abs() < 1e-12);
    }

    /// kT0 = -173.98 dBm/Hz (the standard "-174 dBm/Hz" figure); 1 MHz -> -113.98 dBm.
    #[test]
    fn thermal_noise_reference() {
        assert!((thermal_noise_dbm(1.0, 290.0) + 173.975).abs() < 1e-3);
        assert!((noise_floor_dbm(1e6, 0.0) + 113.975).abs() < 1e-3);
        // LoRa receiver rule: -174 + 10 log10(125 kHz) + NF 6 = -117.0 dBm.
        assert!((noise_floor_dbm(125e3, 6.0) + 117.006).abs() < 1e-2);
    }

    #[test]
    fn link_budget_arithmetic() {
        let b = LinkBudgetInput {
            tx_power_dbm: 20.0,
            tx_gain_dbi: 2.0,
            tx_loss_db: 1.0,
            path_loss_db: 100.0,
            rx_gain_dbi: 5.0,
            rx_loss_db: 0.5,
            bandwidth_hz: 1e6,
            noise_figure_db: 6.0,
            required_snr_db: 10.0,
        }
        .evaluate();
        assert!((b.eirp_dbm - 21.0).abs() < 1e-12);
        assert!((b.rx_power_dbm + 74.5).abs() < 1e-12);
        assert!((b.total_loss_db - 101.5).abs() < 1e-12);
        assert!((b.noise_floor_dbm + 107.975).abs() < 1e-3);
        assert!((b.snr_db - 33.475).abs() < 1e-3);
        assert!((b.margin_db - 23.475).abs() < 1e-3);
        assert!(b.closes());
    }
}
