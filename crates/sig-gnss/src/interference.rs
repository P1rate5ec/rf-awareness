//! Effect of received interference on a GPS L1 C/A receiver: a *measurement model*.
//!
//! Input is a received interference power (a number). Output is the effective C/N0 the
//! receiver would report. Nothing is generated: no samples, no spectra to transmit.
//!
//! Model: Betz's spectral separation coefficient (SSC). With received signal power `C`,
//! thermal noise density `N0` and received interference power `J`,
//!
//! `(C/N0)_eff = C / (N0 + J * kappa)`
//!
//! where `kappa` (1/Hz) is the SSC between the interference spectrum and the C/A code
//! spectrum `G_s(f) = Tc sinc^2(pi f Tc)`. Kaplan & Hegarty ("Understanding GPS", 2nd
//! ed., section 6.2.2) write the same thing as
//! `(C/N0)_eff = 1 / (1/(C/N0) + (J/S)/(Q Rc))` with `Q = 1/(kappa Rc)`: Q = 1 for
//! narrowband at band centre, 1.5 for matched spectrum, 2 (approximately) for wideband
//! noise over the null-to-null bandwidth.

use crate::GnssError;
use serde::{Deserialize, Serialize};

/// GPS C/A chipping rate, chips/s.
pub const CA_CHIP_RATE_HZ: f64 = 1.023e6;

/// Spectral class of the received interference.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum InterferenceKind {
    /// Band-limited flat noise of the given two-sided bandwidth centred on L1.
    WidebandNoise { bandwidth_hz: f64 },
    /// Narrowband or continuous-wave tone, offset from the L1 carrier by `offset_hz`.
    Narrowband { offset_hz: f64 },
    /// Same spectrum as the C/A signal itself (BPSK-R(1)).
    MatchedSpectrum,
}

/// Received interference at the receiver's antenna output.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Interference {
    /// Received in-band interference power, dBm.
    pub received_power_dbm: f64,
    #[serde(flatten)]
    pub kind: InterferenceKind,
}

/// Receiver tracking limits.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct TrackingConfig {
    /// A satellite is dropped when its effective C/N0 falls below this, dB-Hz.
    /// 28 dB-Hz is a common figure for an unaided code/carrier loop (Kaplan & Hegarty
    /// use 28 dB-Hz in their J/S examples); high-sensitivity receivers hold lower.
    pub tracking_threshold_dbhz: f64,
}

impl Default for TrackingConfig {
    fn default() -> Self {
        Self {
            tracking_threshold_dbhz: 28.0,
        }
    }
}

fn sinc2(x: f64) -> f64 {
    if x.abs() < 1e-9 {
        1.0
    } else {
        let px = core::f64::consts::PI * x;
        (px.sin() / px).powi(2)
    }
}

/// Spectral separation coefficient (1/Hz) between the interference and the C/A code
/// (infinite receiver bandwidth, smooth `sinc^2` code spectrum).
///
/// - Narrowband at offset `df`: `Tc sinc^2(df Tc)`.
/// - Matched spectrum: `integral of G_s^2 = 2/(3 Rc)`.
/// - Flat noise of bandwidth `B`: `(1/B) * integral over +-B/2 of G_s(f) df`
///   (numerical, Simpson's rule).
pub fn ssc_per_hz(kind: InterferenceKind) -> Result<f64, GnssError> {
    let tc = 1.0 / CA_CHIP_RATE_HZ;
    match kind {
        InterferenceKind::Narrowband { offset_hz } => {
            if !offset_hz.is_finite() {
                return Err(GnssError::Invalid("offset_hz must be finite"));
            }
            Ok(tc * sinc2(offset_hz * tc))
        }
        InterferenceKind::MatchedSpectrum => Ok(2.0 * tc / 3.0),
        InterferenceKind::WidebandNoise { bandwidth_hz } => {
            if !(bandwidth_hz.is_finite() && bandwidth_hz > 0.0) {
                return Err(GnssError::Invalid("bandwidth_hz must be positive"));
            }
            let n = 2000usize; // even
            let h = bandwidth_hz / n as f64;
            let mut sum = 0.0;
            for k in 0..=n {
                let f = -bandwidth_hz / 2.0 + h * k as f64;
                let w = if k == 0 || k == n {
                    1.0
                } else if k % 2 == 1 {
                    4.0
                } else {
                    2.0
                };
                sum += w * tc * sinc2(f * tc);
            }
            Ok(sum * h / 3.0 / bandwidth_hz)
        }
    }
}

/// Effective C/N0 (dB-Hz) of one satellite under interference.
///
/// `cn0_dbhz`: interference-free C/N0. `carrier_power_dbm`: that satellite's received
/// power (same reference point as the interference power).
pub fn effective_cn0_dbhz(
    cn0_dbhz: f64,
    carrier_power_dbm: f64,
    interference: &Interference,
) -> Result<f64, GnssError> {
    let kappa = ssc_per_hz(interference.kind)?;
    let js = 10f64.powf((interference.received_power_dbm - carrier_power_dbm) / 10.0);
    let inv = 10f64.powf(-cn0_dbhz / 10.0) + js * kappa;
    Ok(-10.0 * inv.log10())
}

/// Kaplan & Hegarty form: `(C/N0)_eff = 1/(1/(C/N0) + (J/S)/(Q Rc))`, everything in dB
/// except the dimensionless `q`.
#[must_use]
pub fn effective_cn0_q_dbhz(cn0_dbhz: f64, js_db: f64, q: f64, chip_rate_hz: f64) -> f64 {
    let inv = 10f64.powf(-cn0_dbhz / 10.0) + 10f64.powf(js_db / 10.0) / (q * chip_rate_hz);
    -10.0 * inv.log10()
}

/// Largest J/S (dB) that keeps the effective C/N0 at `threshold_dbhz`:
/// `J/S = 10 log10[ Q Rc (10^(-thr/10) - 10^(-cn0/10)) ]`. `None` when the
/// interference-free C/N0 is already at or below the threshold.
#[must_use]
pub fn tolerable_js_db(
    cn0_dbhz: f64,
    threshold_dbhz: f64,
    q: f64,
    chip_rate_hz: f64,
) -> Option<f64> {
    let d = 10f64.powf(-threshold_dbhz / 10.0) - 10f64.powf(-cn0_dbhz / 10.0);
    (d > 0.0).then(|| 10.0 * (q * chip_rate_hz * d).log10())
}

/// Indicator shaped like PX4 `SensorGps.jamming_indicator` (0 to 255; u-blox `jamInd`).
///
/// Our mapping, not u-blox's undocumented algorithm: `10 * degradation_db`, clamped to
/// 0..=255, where `degradation_db` is the mean drop of C/N0 across visible satellites
/// (so 0 = no interference, about 40 = 4 dB, 255 = 25.5 dB or more). PX4 treats the
/// value as relative ("monitor for changes"), which this mapping supports.
#[must_use]
pub fn jamming_indicator(degradation_db: f64) -> u8 {
    (10.0 * degradation_db.max(0.0)).round().clamp(0.0, 255.0) as u8
}

/// Indicator shaped like PX4 `SensorGps.noise_per_ms` (u-blox `noisePerMS`).
///
/// Our mapping: an amplitude-like figure, nominal 100 with no interference, scaling
/// with the square root of the noise-floor rise: `100 * 10^(degradation_db / 20)`,
/// clamped to the `u16` range.
#[must_use]
pub fn noise_per_ms(degradation_db: f64) -> u16 {
    (100.0 * 10f64.powf(degradation_db.max(0.0) / 20.0))
        .round()
        .clamp(0.0, f64::from(u16::MAX)) as u16
}
