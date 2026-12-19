//! Carrier-to-noise-density ratio (C/N0) link budget for GPS L1 C/A.

use serde::{Deserialize, Serialize};

/// IS-GPS-200 minimum received L1 C/A power: -158.5 dBW = -128.5 dBm, defined at the
/// output of a 3 dBi linearly polarised antenna (equivalent to a 0 dBic right-hand
/// circular antenna) for a satellite above 5 degrees elevation (IS-GPS-200, 3.3.1.6).
pub const L1_CA_MIN_POWER_DBM: f64 = -128.5;
/// Boltzmann constant in dBm/K/Hz.
pub const BOLTZMANN_DBM_K_HZ: f64 = -198.599;

/// Receiver front-end description for the C/N0 budget.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Cn0Config {
    /// Received power from an isotropic right-hand circular (0 dBic) antenna at the
    /// specification minimum, dBm.
    pub min_received_power_dbm: f64,
    /// Add the typical excess of real satellites over the specification minimum
    /// ([`sv_power_excess_db`]).
    pub apply_sv_excess: bool,
    /// Antenna gain at zenith, dBic.
    pub antenna_zenith_gain_dbic: f64,
    /// Antenna gain at the horizon (0 degrees), dBic.
    pub antenna_horizon_gain_dbic: f64,
    /// Antenna noise temperature (sky plus ground spill-over), K.
    pub antenna_noise_temp_k: f64,
    /// Receiver noise figure including cable loss ahead of the LNA, dB.
    pub noise_figure_db: f64,
    /// Implementation loss (filtering, quantisation, correlation), dB.
    pub implementation_loss_db: f64,
}

impl Default for Cn0Config {
    /// A typical small patch antenna and consumer receiver.
    fn default() -> Self {
        Self {
            min_received_power_dbm: L1_CA_MIN_POWER_DBM,
            apply_sv_excess: true,
            antenna_zenith_gain_dbic: 4.0,
            antenna_horizon_gain_dbic: -4.0,
            antenna_noise_temp_k: 100.0,
            noise_figure_db: 2.0,
            implementation_loss_db: 2.0,
        }
    }
}

/// Simple patch-antenna pattern: gain falls from the zenith value to the horizon value
/// in proportion to `1 - sin(elevation)`. This is a documented simplification (real
/// patches depend on ground plane and azimuth); below the horizon the horizon gain minus
/// 10 dB is returned.
#[must_use]
pub fn patch_gain_dbic(el_deg: f64, zenith_dbic: f64, horizon_dbic: f64) -> f64 {
    if el_deg < 0.0 {
        return horizon_dbic - 10.0;
    }
    let s = el_deg.min(90.0).to_radians().sin();
    horizon_dbic + (zenith_dbic - horizon_dbic) * s
}

/// Typical excess of received power over the IS-GPS-200 minimum versus elevation: the
/// shaped satellite antenna beam gives the minimum near 5 and 90 degrees and about 2 dB
/// more near 40 degrees (shape of IS-GPS-200 Figure 6-1). Modelled as a half sine,
/// 0 dB at 5 and 90 degrees, peak 2 dB at 47.5 degrees. Simplified; real satellites
/// also transmit 1 to 3 dB above specification, which is not added here.
#[must_use]
pub fn sv_power_excess_db(el_deg: f64) -> f64 {
    if !(5.0..=90.0).contains(&el_deg) {
        return 0.0;
    }
    2.0 * (core::f64::consts::PI * (el_deg - 5.0) / 85.0).sin()
}

/// Thermal noise density `N0 = k (T_ant + 290 (F - 1))`, dBm/Hz.
#[must_use]
pub fn noise_density_dbm_hz(cfg: &Cn0Config) -> f64 {
    let t_rx = 290.0 * (10f64.powf(cfg.noise_figure_db / 10.0) - 1.0);
    BOLTZMANN_DBM_K_HZ + 10.0 * (cfg.antenna_noise_temp_k + t_rx).max(1.0).log10()
}

/// Received carrier power at the antenna output for a satellite at `el_deg`, dBm.
#[must_use]
pub fn carrier_power_dbm(el_deg: f64, cfg: &Cn0Config) -> f64 {
    let excess = if cfg.apply_sv_excess {
        sv_power_excess_db(el_deg)
    } else {
        0.0
    };
    cfg.min_received_power_dbm
        + excess
        + patch_gain_dbic(
            el_deg,
            cfg.antenna_zenith_gain_dbic,
            cfg.antenna_horizon_gain_dbic,
        )
}

/// Interference-free C/N0 in dB-Hz for a satellite at `el_deg`.
#[must_use]
pub fn cn0_dbhz(el_deg: f64, cfg: &Cn0Config) -> f64 {
    carrier_power_dbm(el_deg, cfg) - cfg.implementation_loss_db - noise_density_dbm_hz(cfg)
}
