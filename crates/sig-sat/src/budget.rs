//! Downlink budget: EIRP to C/N0, C/N and Es/N0 at a receive dish.

use crate::{BOLTZMANN_DBM_K_HZ, C_M_S, SatError};
use serde::{Deserialize, Serialize};

/// Free-space path loss, dB: `20 log10(4 pi d f / c)`.
#[must_use]
pub fn fspl_db(range_m: f64, freq_hz: f64) -> f64 {
    20.0 * (4.0 * core::f64::consts::PI * range_m * freq_hz / C_M_S).log10()
}

/// Gain of a circular aperture, dBi: `10 log10(eff (pi D / lambda)^2)`.
#[must_use]
pub fn dish_gain_dbi(diameter_m: f64, efficiency: f64, freq_hz: f64) -> f64 {
    let x = core::f64::consts::PI * diameter_m * freq_hz / C_M_S;
    10.0 * (efficiency * x * x).log10()
}

/// Extra antenna noise temperature caused by rain of attenuation `rain_db`:
/// `T_m (1 - 10^(-A/10))` with medium temperature `T_m` = 275 K (ITU-R P.618 section 3).
#[must_use]
pub fn rain_noise_temp_k(rain_db: f64) -> f64 {
    275.0 * (1.0 - 10f64.powf(-rain_db.max(0.0) / 10.0))
}

/// Inputs of a downlink budget.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct LinkInput {
    /// Carrier EIRP towards the site, dBm (dBW + 30).
    pub eirp_dbm: f64,
    pub freq_hz: f64,
    pub slant_range_m: f64,
    /// Antenna mispointing loss, dB.
    pub pointing_loss_db: f64,
    /// Gaseous (clear-air) attenuation along the path, dB.
    pub gas_loss_db: f64,
    /// Rain attenuation along the path, dB (0 for clear sky).
    pub rain_loss_db: f64,
    /// Any other loss (polarisation mismatch, radome, feed), dB.
    pub other_loss_db: f64,
    pub dish_diameter_m: f64,
    /// Aperture efficiency, 0 to 1 (0.55 to 0.70 is typical for small offset dishes).
    pub dish_efficiency: f64,
    /// LNB noise temperature, K (`290 (10^(NF/10) - 1)`).
    pub lnb_noise_temp_k: f64,
    /// Clear-sky antenna noise temperature (sky plus ground spill-over), K.
    pub antenna_noise_temp_k: f64,
    /// Symbol rate, baud. The noise bandwidth for C/N is taken as the symbol rate.
    pub symbol_rate_baud: f64,
}

/// Result of a downlink budget.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct LinkBudget {
    pub fspl_db: f64,
    pub rx_gain_dbi: f64,
    /// System noise temperature including the rain contribution, K.
    pub system_noise_temp_k: f64,
    /// Receive figure of merit, dB/K.
    pub g_over_t_db_k: f64,
    /// Received carrier power at the LNB input, dBm.
    pub rx_power_dbm: f64,
    pub cn0_dbhz: f64,
    /// C/N in a noise bandwidth equal to the symbol rate, dB.
    pub cn_db: f64,
    /// Es/N0, dB (equal to `cn_db` with the bandwidth convention above).
    pub esn0_db: f64,
}

/// LNB noise temperature from a noise figure in dB.
#[must_use]
pub fn noise_temp_from_nf_k(nf_db: f64) -> f64 {
    290.0 * (10f64.powf(nf_db / 10.0) - 1.0)
}

/// Compute the budget: `C/N0 = EIRP - FSPL - losses + G/T - k`.
pub fn link_budget(i: &LinkInput) -> Result<LinkBudget, SatError> {
    if !(i.freq_hz > 0.0 && i.slant_range_m > 0.0 && i.dish_diameter_m > 0.0) {
        return Err(SatError::Invalid(
            "frequency, range and dish diameter must be positive",
        ));
    }
    if !(i.dish_efficiency > 0.0 && i.dish_efficiency <= 1.0) {
        return Err(SatError::Invalid("dish efficiency must be in (0, 1]"));
    }
    if i.symbol_rate_baud.is_nan() || i.symbol_rate_baud <= 0.0 {
        return Err(SatError::Invalid("symbol rate must be positive"));
    }
    let fspl = fspl_db(i.slant_range_m, i.freq_hz);
    let gain = dish_gain_dbi(i.dish_diameter_m, i.dish_efficiency, i.freq_hz);
    let tsys =
        (i.antenna_noise_temp_k + i.lnb_noise_temp_k + rain_noise_temp_k(i.rain_loss_db)).max(1.0);
    let g_t = gain - 10.0 * tsys.log10();
    let losses = fspl + i.pointing_loss_db + i.gas_loss_db + i.rain_loss_db + i.other_loss_db;
    let cn0 = i.eirp_dbm - losses + g_t - BOLTZMANN_DBM_K_HZ;
    let cn = cn0 - 10.0 * i.symbol_rate_baud.log10();
    Ok(LinkBudget {
        fspl_db: fspl,
        rx_gain_dbi: gain,
        system_noise_temp_k: tsys,
        g_over_t_db_k: g_t,
        rx_power_dbm: i.eirp_dbm - losses + gain,
        cn0_dbhz: cn0,
        cn_db: cn,
        esn0_db: cn,
    })
}

/// Simple clear-air gaseous loss: a zenith value scaled by the cosecant of elevation
/// (flat-atmosphere approximation, valid above about 5 degrees). Zenith values for a
/// temperate sea-level site (order of magnitude from ITU-R P.676 figures): 0.04 dB at
/// 4 GHz, 0.07 dB at 12 GHz, 0.5 dB at 22 GHz (water line), 0.25 dB at 30 GHz; linear
/// interpolation between them. Not valid near 60 GHz.
#[must_use]
pub fn gas_loss_simple_db(freq_hz: f64, el_deg: f64) -> f64 {
    const T: [(f64, f64); 6] = [
        (1.0, 0.035),
        (4.0, 0.04),
        (12.0, 0.07),
        (22.2, 0.5),
        (30.0, 0.25),
        (40.0, 0.4),
    ];
    let f = (freq_hz / 1e9).clamp(T[0].0, T[5].0);
    let mut z = T[5].1;
    for w in T.windows(2) {
        if f <= w[1].0 {
            z = w[0].1 + (w[1].1 - w[0].1) * (f - w[0].0) / (w[1].0 - w[0].0);
            break;
        }
    }
    z / el_deg.clamp(5.0, 90.0).to_radians().sin()
}
