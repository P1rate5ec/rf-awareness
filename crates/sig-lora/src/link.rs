//! Receiver sensitivity, noise floor, link budget and maximum range.
//!
//! Sources: AN1200.22 "LoRa Modulation Basics" section 4.3 (sensitivity formula);
//! SX1276/77/78/79 datasheet Table 13 (demodulator SNR per spreading factor) and the
//! electrical specification table (sensitivities); SX1261/2 datasheet for SF5 and SF6.

use crate::LoraError;
use serde::{Deserialize, Serialize};

/// Thermal noise density at 290 K, dBm/Hz.
pub const THERMAL_NOISE_DBM_HZ: f64 = -174.0;

/// Noise figure the SX1276 datasheet sensitivities correspond to, dB (AN1200.22 uses 6).
pub const DEFAULT_NOISE_FIGURE_DB: f64 = 6.0;

/// Demodulator SNR limit for a spreading factor, dB.
///
/// SF7 to SF12 from the SX1276 datasheet (Table 13): -7.5, -10, -12.5, -15, -17.5,
/// -20 dB. SF6 is -5 dB in the same table. SF5 is -2.5 dB by the same 2.5 dB step
/// (SX1261/2 datasheet, Table 6-1).
///
/// # Errors
/// When the spreading factor is outside 5 to 12.
pub fn demod_snr_limit_db(sf: u8) -> Result<f64, LoraError> {
    if !(5..=12).contains(&sf) {
        return Err(LoraError::SpreadingFactor(sf));
    }
    Ok(10.0 - 2.5 * f64::from(sf))
}

/// Receiver noise floor `-174 + 10 log10(BW) + NF`, dBm.
#[must_use]
pub fn noise_floor_dbm(bandwidth_hz: f64, noise_figure_db: f64) -> f64 {
    THERMAL_NOISE_DBM_HZ + 10.0 * bandwidth_hz.log10() + noise_figure_db
}

/// Sensitivity by the AN1200.22 formula `-174 + 10 log10(BW) + NF + SNR_limit`, dBm.
///
/// # Errors
/// When the spreading factor is outside 5 to 12 or the bandwidth is not positive.
pub fn sensitivity_dbm(sf: u8, bandwidth_hz: f64, noise_figure_db: f64) -> Result<f64, LoraError> {
    if !(bandwidth_hz.is_finite() && bandwidth_hz > 0.0) {
        return Err(LoraError::Bandwidth(bandwidth_hz));
    }
    Ok(noise_floor_dbm(bandwidth_hz, noise_figure_db) + demod_snr_limit_db(sf)?)
}

/// Typical sensitivity from the SX1276/77/78/79 datasheet electrical specification
/// (band 1, 868/915 MHz, LNA boost on), dBm. Rows are 125, 250 and 500 kHz; columns
/// are SF6 to SF12. `None` for other settings.
///
/// The values were entered from the datasheet (revision 7) and should be re-checked
/// against the PDF before they are used for a certification-grade budget; see
/// `MODELS.md`.
#[must_use]
pub fn sx1276_datasheet_sensitivity_dbm(sf: u8, bandwidth_hz: f64) -> Option<f64> {
    const T125: [f64; 7] = [-118.0, -123.0, -126.0, -129.0, -132.0, -133.0, -136.0];
    const T250: [f64; 7] = [-115.0, -120.0, -123.0, -125.0, -128.0, -130.0, -133.0];
    const T500: [f64; 7] = [-111.0, -116.0, -119.0, -122.0, -125.0, -128.0, -130.0];
    if !(6..=12).contains(&sf) {
        return None;
    }
    let row = if (bandwidth_hz - 125e3).abs() < 1.0 {
        &T125
    } else if (bandwidth_hz - 250e3).abs() < 1.0 {
        &T250
    } else if (bandwidth_hz - 500e3).abs() < 1.0 {
        &T500
    } else {
        return None;
    };
    row.get(usize::from(sf - 6)).copied()
}

/// A LoRa link budget. Path loss is supplied by the caller.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct LinkBudget {
    /// Sender output power at the antenna port, dBm.
    pub tx_power_dbm: f64,
    /// Sender antenna gain, dBi.
    pub tx_antenna_gain_dbi: f64,
    /// Receiver antenna gain, dBi.
    pub rx_antenna_gain_dbi: f64,
    /// Cable, connector and other fixed losses at both ends, dB.
    pub fixed_losses_db: f64,
    /// Fade margin to hold back, dB.
    pub fade_margin_db: f64,
    /// Receiver noise figure, dB.
    pub noise_figure_db: f64,
    /// Spreading factor, 5 to 12.
    pub sf: u8,
    /// Bandwidth, Hz.
    pub bandwidth_hz: f64,
}

impl LinkBudget {
    /// Received power for a path loss, dBm.
    #[must_use]
    pub fn rx_power_dbm(&self, path_loss_db: f64) -> f64 {
        self.tx_power_dbm + self.tx_antenna_gain_dbi + self.rx_antenna_gain_dbi
            - self.fixed_losses_db
            - path_loss_db
    }

    /// SNR in the LoRa bandwidth for a path loss, dB (thermal noise only).
    #[must_use]
    pub fn snr_db(&self, path_loss_db: f64) -> f64 {
        self.rx_power_dbm(path_loss_db) - noise_floor_dbm(self.bandwidth_hz, self.noise_figure_db)
    }

    /// Receiver sensitivity by the formula, dBm.
    ///
    /// # Errors
    /// When the spreading factor or bandwidth is not valid.
    pub fn sensitivity_dbm(&self) -> Result<f64, LoraError> {
        sensitivity_dbm(self.sf, self.bandwidth_hz, self.noise_figure_db)
    }

    /// Margin above sensitivity after the fade margin, dB. Positive means the link
    /// closes.
    ///
    /// # Errors
    /// When the spreading factor or bandwidth is not valid.
    pub fn margin_db(&self, path_loss_db: f64) -> Result<f64, LoraError> {
        Ok(self.rx_power_dbm(path_loss_db) - self.sensitivity_dbm()? - self.fade_margin_db)
    }

    /// Largest path loss the link tolerates, dB.
    ///
    /// # Errors
    /// When the spreading factor or bandwidth is not valid.
    pub fn max_path_loss_db(&self) -> Result<f64, LoraError> {
        self.margin_db(0.0)
    }

    /// Largest distance at which the link still closes, m, for a path-loss function
    /// `distance_m -> loss_db`.
    ///
    /// The range `min_m..=max_m` is scanned in 400 logarithmic steps for the first
    /// distance where the margin goes negative, then that step is bisected. This finds
    /// the first outage, which is the right answer for a loss that grows with distance
    /// and a cautious one when terrain makes the loss non-monotonic. Returns
    /// `Ok(None)` when the link does not close even at `min_m`, and `Ok(Some(max_m))`
    /// when it closes over the whole range.
    ///
    /// # Errors
    /// When the budget is not valid or the range is not `0 < min_m < max_m`.
    pub fn max_range_m(
        &self,
        path_loss: &dyn Fn(f64) -> f64,
        min_m: f64,
        max_m: f64,
    ) -> Result<Option<f64>, LoraError> {
        if !(min_m.is_finite() && max_m.is_finite() && min_m > 0.0 && max_m > min_m) {
            return Err(LoraError::Parameter("range must satisfy 0 < min_m < max_m"));
        }
        let max_loss = self.max_path_loss_db()?;
        let closes = |d: f64| path_loss(d) <= max_loss;
        if !closes(min_m) {
            return Ok(None);
        }
        const STEPS: u32 = 400;
        let ratio = (max_m / min_m).powf(1.0 / f64::from(STEPS));
        let mut lo = min_m;
        for i in 1..=STEPS {
            let d = if i == STEPS {
                max_m
            } else {
                min_m * ratio.powf(f64::from(i))
            };
            if !closes(d) {
                let mut hi = d;
                for _ in 0..60 {
                    let mid = 0.5 * (lo + hi);
                    if closes(mid) {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                return Ok(Some(lo));
            }
            lo = d;
        }
        Ok(Some(max_m))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn snr_limits_match_datasheet() {
        let want = [
            (5, -2.5),
            (6, -5.0),
            (7, -7.5),
            (8, -10.0),
            (9, -12.5),
            (10, -15.0),
            (11, -17.5),
            (12, -20.0),
        ];
        for (sf, snr) in want {
            assert_eq!(demod_snr_limit_db(sf).unwrap(), snr);
        }
        assert!(demod_snr_limit_db(13).is_err());
    }

    /// AN1200.22 worked form: -174 + 10 log10(125e3) + 6 - 20 = -137.0 dBm for SF12.
    #[test]
    fn formula_values() {
        assert!((sensitivity_dbm(12, 125e3, 6.0).unwrap() + 137.03).abs() < 0.01);
        assert!((sensitivity_dbm(7, 125e3, 6.0).unwrap() + 124.53).abs() < 0.01);
        assert!((noise_floor_dbm(125e3, 6.0) + 117.03).abs() < 0.01);
    }

    /// The formula with NF = 6 dB reproduces the SX1276 datasheet table within 3 dB
    /// for every SF7 to SF12 and bandwidth entry (the datasheet numbers are measured,
    /// typical values, so exact agreement is not expected).
    #[test]
    fn formula_tracks_datasheet_table() {
        for bw in [125e3, 250e3, 500e3] {
            for sf in 7..=12u8 {
                let table = sx1276_datasheet_sensitivity_dbm(sf, bw).unwrap();
                let formula = sensitivity_dbm(sf, bw, DEFAULT_NOISE_FIGURE_DB).unwrap();
                assert!(
                    (table - formula).abs() <= 3.0,
                    "SF{sf} {bw}: table {table}, formula {formula}"
                );
            }
        }
        assert_eq!(sx1276_datasheet_sensitivity_dbm(7, 125e3), Some(-123.0));
        assert_eq!(sx1276_datasheet_sensitivity_dbm(12, 125e3), Some(-136.0));
        assert_eq!(sx1276_datasheet_sensitivity_dbm(12, 500e3), Some(-130.0));
        assert_eq!(sx1276_datasheet_sensitivity_dbm(7, 62.5e3), None);
    }

    fn fspl(f_hz: f64) -> impl Fn(f64) -> f64 {
        move |d_m: f64| 20.0 * (4.0 * std::f64::consts::PI * d_m * f_hz / 299_792_458.0).log10()
    }

    #[test]
    fn max_range_in_free_space() {
        let lb = LinkBudget {
            tx_power_dbm: 14.0,
            tx_antenna_gain_dbi: 2.0,
            rx_antenna_gain_dbi: 2.0,
            fixed_losses_db: 0.0,
            fade_margin_db: 10.0,
            noise_figure_db: 6.0,
            sf: 9,
            bandwidth_hz: 125e3,
        };
        // Max loss = 14 + 4 + 129.53 - 10 = 137.53 dB. Free space at 868 MHz:
        // d = c / (4 pi f) * 10^(L / 20) = 0.027484 m * 7.525e6 = 206.8 km.
        let max_loss = lb.max_path_loss_db().unwrap();
        assert!((max_loss - 137.53).abs() < 0.01);
        let want =
            299_792_458.0 / (4.0 * std::f64::consts::PI * 868e6) * 10f64.powf(max_loss / 20.0);
        let got = lb.max_range_m(&fspl(868e6), 1.0, 1e7).unwrap().unwrap();
        assert!((got - want).abs() / want < 1e-6, "{got} vs {want}");
        // Whole range closes, and no range at all.
        assert_eq!(
            lb.max_range_m(&fspl(868e6), 1.0, 1000.0).unwrap(),
            Some(1000.0)
        );
        assert_eq!(lb.max_range_m(&|_| 200.0, 1.0, 1000.0).unwrap(), None);
        assert!(lb.max_range_m(&|_| 0.0, 10.0, 1.0).is_err());
        assert!((lb.snr_db(137.53) - (-12.5 + 10.0)).abs() < 0.01);
    }
}
