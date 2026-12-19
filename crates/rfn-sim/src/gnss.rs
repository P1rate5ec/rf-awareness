//! Simple GNSS receiver status model for friendly vehicles (see `MODELS.md`).
//!
//! Self-contained and deliberately small. It sits behind [`GnssReceiverModel`] so the
//! detailed `sig-gnss` crate can replace it later with
//! [`crate::Simulator::set_gnss_model`]. Receiver-side quantities only.

use rfn_types::GnssFix;
use serde::{Deserialize, Serialize};

use crate::rng::Rng;

/// GPS L1 C/A chipping rate (chips/s).
pub const CA_CHIP_RATE_HZ: f64 = 1.023e6;
/// Received L1 C/A signal power assumed per satellite (dBm): the IS-GPS-200
/// minimum of -158.5 dBW.
pub const L1_CA_RX_DBM: f64 = -128.5;
/// Lowest C/N0 (dB-Hz) at which a satellite is still tracked and used.
pub const TRACK_THRESHOLD_DBHZ: f64 = 25.0;
/// Baseline of the `noise_per_ms` indicator with no interference.
pub const NOISE_PER_MS_BASELINE: f64 = 90.0;
/// Baseline of the `jamming_indicator` with no interference.
pub const JAM_IND_BASELINE: f64 = 10.0;
/// C/N0 loss (dB) at which the `jamming_indicator` saturates at 255.
pub const JAM_IND_FULL_SCALE_DB: f64 = 30.0;

/// Effective C/N0 (dB-Hz) under interference:
/// `1 / (1/(C/N0) + (J/S) / (Q Rc))`, all ratios linear.
///
/// `js_db` is the interference-to-signal power ratio at the antenna, `q` the
/// spectral quality factor (1 narrowband at band centre, 2 wideband noise for a
/// BPSK code) and `chip_rate_hz` the code chipping rate.
pub fn effective_cn0_dbhz(cn0_dbhz: f64, js_db: f64, q: f64, chip_rate_hz: f64) -> f64 {
    let inv = 10f64.powf(-cn0_dbhz / 10.0)
        + 10f64.powf(js_db / 10.0) / (q.max(1e-9) * chip_rate_hz.max(1.0));
    -10.0 * inv.log10()
}

/// What the receiver sees in one reporting interval.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct GnssInput {
    /// Simulation time (s).
    pub t_s: f64,
    /// Time-averaged L1 in-band interference power at the antenna (dBm), or `None`.
    pub interference_dbm: Option<f64>,
    /// Power-weighted spectral quality factor Q of that interference (1..=2).
    pub q: f64,
}

/// One receiver status sample (before conversion to the wire type).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct GnssSample {
    pub fix: GnssFix,
    pub sats_used: u8,
    pub hdop: f64,
    /// Mean C/N0 of the satellites used (dB-Hz); 0 when none is used.
    pub cn0_dbhz: f64,
    pub noise_per_ms: u16,
    pub jamming_indicator: u8,
    /// Mean C/N0 with no interference (dB-Hz), for ground truth.
    pub nominal_cn0_dbhz: f64,
    /// Mean C/N0 loss caused by interference (dB), for ground truth.
    pub degradation_db: f64,
}

/// A GNSS receiver status model. One instance per vehicle.
pub trait GnssReceiverModel: Send {
    /// Status for one interval. `rng` supplies measurement noise only; a model must
    /// draw the same number of values on every call to keep runs reproducible.
    fn sample(&mut self, input: &GnssInput, rng: &mut Rng) -> GnssSample;
}

/// The built-in model: a fixed set of satellites with a spread of C/N0 values,
/// degraded together by the effective-C/N0 relation.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SimpleGnssReceiver {
    /// Satellites used with no interference (10..=14 in shipped scenarios).
    pub nominal_sats: u8,
    /// Mean C/N0 with no interference (dB-Hz).
    pub nominal_cn0_dbhz: f64,
    /// HDOP with all satellites used.
    pub nominal_hdop: f64,
}

impl SimpleGnssReceiver {
    pub fn new(nominal_sats: u8, nominal_cn0_dbhz: f64) -> Self {
        Self {
            nominal_sats,
            nominal_cn0_dbhz,
            nominal_hdop: 0.8,
        }
    }

    /// Nominal C/N0 of satellite `i`: an even spread of +/-5 dB around the mean,
    /// standing in for the range of elevations.
    fn sat_cn0(&self, i: u8) -> f64 {
        let n = self.nominal_sats.max(1) as f64;
        let frac = if n > 1.0 { i as f64 / (n - 1.0) } else { 0.5 };
        self.nominal_cn0_dbhz + 5.0 - 10.0 * frac
    }
}

impl GnssReceiverModel for SimpleGnssReceiver {
    fn sample(&mut self, input: &GnssInput, rng: &mut Rng) -> GnssSample {
        let noise = rng.normal() * 0.3;
        let js_db = input.interference_dbm.map(|j| j - L1_CA_RX_DBM);
        let (mut used, mut sum) = (0u8, 0.0);
        for i in 0..self.nominal_sats {
            let nominal = self.sat_cn0(i);
            // A stronger satellite has a proportionally lower J/S, so the spread stays.
            let eff = match js_db {
                Some(js) => effective_cn0_dbhz(
                    nominal,
                    js - (nominal - self.nominal_cn0_dbhz),
                    input.q,
                    CA_CHIP_RATE_HZ,
                ),
                None => nominal,
            };
            if eff >= TRACK_THRESHOLD_DBHZ {
                used += 1;
                sum += eff;
            }
        }
        // Degradation of a satellite at the nominal mean: defined even when none is used.
        let degradation_db = match js_db {
            Some(js) => {
                self.nominal_cn0_dbhz
                    - effective_cn0_dbhz(self.nominal_cn0_dbhz, js, input.q, CA_CHIP_RATE_HZ)
            }
            None => 0.0,
        };
        let cn0 = if used > 0 {
            (sum / used as f64 + noise).max(0.0)
        } else {
            0.0
        };
        let fix = match used {
            0..=2 => GnssFix::None,
            3 => GnssFix::Fix2d,
            _ => GnssFix::Fix3d,
        };
        let hdop = if used >= 3 {
            (self.nominal_hdop * (self.nominal_sats as f64 / used as f64).powf(1.5)).min(99.99)
        } else {
            99.99
        };
        // The receiver noise estimate scales with total noise amplitude.
        let noise_per_ms = (NOISE_PER_MS_BASELINE * 10f64.powf(degradation_db / 20.0) + noise * 3.0)
            .round()
            .clamp(0.0, u16::MAX as f64) as u16;
        let jam = (JAM_IND_BASELINE
            + (255.0 - JAM_IND_BASELINE) * (degradation_db / JAM_IND_FULL_SCALE_DB).clamp(0.0, 1.0)
            + noise * 3.0)
            .round()
            .clamp(0.0, 255.0) as u8;
        GnssSample {
            fix,
            sats_used: used,
            hdop,
            cn0_dbhz: cn0,
            noise_per_ms,
            jamming_indicator: jam,
            nominal_cn0_dbhz: self.nominal_cn0_dbhz,
            degradation_db,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn effective_cn0_reference_values() {
        // Hand-computed from the relation with Q = 2, Rc = 1.023 Mchip/s:
        // C/N0 45 dB-Hz, J/S 30 dB -> 1/(3.1623e-5 + 1000/2.046e6) = 1921.6 = 32.84 dB-Hz.
        let e = effective_cn0_dbhz(45.0, 30.0, 2.0, CA_CHIP_RATE_HZ);
        assert!((e - 32.84).abs() < 0.01, "{e}");
        // Strong interference limit: (C/N0)eff -> Q Rc / (J/S) = 63.11 dB-Hz - J/S.
        let e = effective_cn0_dbhz(45.0, 60.0, 2.0, CA_CHIP_RATE_HZ);
        assert!((e - 3.11).abs() < 0.01, "{e}");
        // No interference to speak of: unchanged.
        let e = effective_cn0_dbhz(45.0, -40.0, 2.0, CA_CHIP_RATE_HZ);
        assert!((e - 45.0).abs() < 0.001);
        // Narrowband (Q = 1) is 3 dB worse than wideband (Q = 2) in the strong limit.
        let d = effective_cn0_dbhz(45.0, 50.0, 2.0, CA_CHIP_RATE_HZ)
            - effective_cn0_dbhz(45.0, 50.0, 1.0, CA_CHIP_RATE_HZ);
        assert!((d - 3.0).abs() < 0.1, "{d}");
    }

    #[test]
    fn interference_drops_cn0_then_satellites_then_fix() {
        let mut rx = SimpleGnssReceiver::new(12, 45.0);
        let mut rng = Rng::new(1);
        let mut at = |j: Option<f64>| {
            rx.sample(
                &GnssInput {
                    t_s: 0.0,
                    interference_dbm: j,
                    q: 2.0,
                },
                &mut rng,
            )
        };
        let clean = at(None);
        assert_eq!((clean.fix, clean.sats_used), (GnssFix::Fix3d, 12));
        assert!((clean.cn0_dbhz - 45.0).abs() < 1.5);
        assert!(clean.jamming_indicator < 25 && clean.noise_per_ms < 110);

        let mut last = clean;
        let mut lost = false;
        for j in (-120..=-60).step_by(5) {
            let s = at(Some(j as f64));
            assert!(s.sats_used <= last.sats_used);
            assert!(s.degradation_db >= last.degradation_db);
            assert!(s.jamming_indicator as i32 >= last.jamming_indicator as i32 - 4);
            lost |= s.fix == GnssFix::None;
            last = s;
        }
        assert!(lost, "strong interference must end in loss of fix");
        assert_eq!(last.sats_used, 0);
        assert_eq!(last.jamming_indicator, 255);
    }
}
