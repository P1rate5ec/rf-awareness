//! Rule-based baseline classifier.
//!
//! A transparent placeholder until the ONNX model (plan 4.3) exists, and a sanity
//! baseline to compare it against. Rules, evaluated in order:
//!
//! 1. **DroneVideo-like**: occupied bandwidth 8..=25 MHz and duration >= 5 ms
//!    (continuous emissions arrive as long segments). Digital drone video downlinks
//!    are wideband OFDM transmitted (near) continuously. Confidence 600, +150 when the
//!    spectrum is flat (flatness >= 0.6, OFDM-like), +100 at SNR >= 10 dB.
//! 2. **Wifi-like**: bandwidth 15..=25 MHz and duration < 5 ms (short wideband
//!    packets). Confidence 400.
//! 3. **DroneControl-like**: hopping, bandwidth <= 2 MHz (narrowband FHSS control
//!    links). Confidence 500 + 50 per distinct channel beyond 3 (max 850).
//! 4. Otherwise **Unknown**, confidence 0.
//!
//! These labels are a coarse emitter *type* from spectrum shape and timing. They
//! never identify a device or decode anything (R1). Thresholds are first guesses
//! [estimate] to be tuned on synthetic and recorded data.

use rfn_types::EmitterClass;

use crate::{FeatureVec, idx};

/// Thresholds of the baseline rules.
#[derive(Clone, Debug, PartialEq)]
pub struct RuleConfig {
    pub video_min_bw_hz: f32,
    pub video_max_bw_hz: f32,
    pub video_min_duration_s: f32,
    pub wifi_min_bw_hz: f32,
    pub wifi_max_bw_hz: f32,
    pub control_max_bw_hz: f32,
    pub flat_spectrum: f32,
}

impl Default for RuleConfig {
    fn default() -> Self {
        Self {
            video_min_bw_hz: 8e6,
            video_max_bw_hz: 25e6,
            video_min_duration_s: 5e-3,
            wifi_min_bw_hz: 15e6,
            wifi_max_bw_hz: 25e6,
            control_max_bw_hz: 2e6,
            flat_spectrum: 0.6,
        }
    }
}

/// Classifier output.
#[derive(Clone, Debug, PartialEq)]
pub struct Classification {
    pub class: EmitterClass,
    /// 0..=1000.
    pub confidence_milli: u16,
    /// Which rule fired (for audit/debug).
    pub rule: &'static str,
}

/// The rule-based baseline classifier.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct BaselineClassifier {
    pub rules: RuleConfig,
}

impl BaselineClassifier {
    pub fn new(rules: RuleConfig) -> Self {
        Self { rules }
    }

    /// Classifies one feature vector. Continuous emissions arrive as segments of up to
    /// `BurstConfig::max_duration_ns` and are judged by that segment duration.
    pub fn classify(&self, f: &FeatureVec) -> Classification {
        let r = &self.rules;
        let bw = f.bandwidth_hz();
        let dur = f.duration_s();
        let snr = f.get(idx::SNR_DB);
        if bw >= r.video_min_bw_hz && bw <= r.video_max_bw_hz && dur >= r.video_min_duration_s {
            let mut c = 600u16;
            if f.get(idx::SPECTRAL_FLATNESS) >= r.flat_spectrum {
                c += 150;
            }
            if snr >= 10.0 {
                c += 100;
            }
            return Classification {
                class: EmitterClass::DroneVideo,
                confidence_milli: c,
                rule: "wideband_long",
            };
        }
        if bw >= r.wifi_min_bw_hz && bw <= r.wifi_max_bw_hz && dur < r.video_min_duration_s {
            return Classification {
                class: EmitterClass::Wifi,
                confidence_milli: 400,
                rule: "wideband_short",
            };
        }
        if f.hopping() && bw <= r.control_max_bw_hz {
            let extra = (f.get(idx::HOP_DISTINCT_CHANNELS) - 3.0).max(0.0) as u16 * 50;
            return Classification {
                class: EmitterClass::DroneControl,
                confidence_milli: (500 + extra).min(850),
                rule: "narrow_hopping",
            };
        }
        Classification {
            class: EmitterClass::Unknown,
            confidence_milli: 0,
            rule: "none",
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::N_FEATURES;

    fn fv(bw: f32, dur: f32, hopping: bool, chans: f32, flat: f32) -> FeatureVec {
        let mut f = [0.0; N_FEATURES];
        f[idx::LOG10_BANDWIDTH_HZ] = bw.log10();
        f[idx::LOG10_DURATION_S] = dur.log10();
        f[idx::SNR_DB] = 12.0;
        f[idx::HOPPING] = hopping as u8 as f32;
        f[idx::HOP_DISTINCT_CHANNELS] = chans;
        f[idx::SPECTRAL_FLATNESS] = flat;
        FeatureVec(f)
    }

    #[test]
    fn rules() {
        let c = BaselineClassifier::default();
        let v = c.classify(&fv(15e6, 0.02, false, 1.0, 0.9));
        assert_eq!(
            (v.class, v.confidence_milli),
            (EmitterClass::DroneVideo, 850)
        );
        assert_eq!(
            c.classify(&fv(10e6, 0.02, false, 1.0, 0.1))
                .confidence_milli,
            700
        );
        assert_eq!(
            c.classify(&fv(18e6, 0.001, false, 1.0, 0.9)).class,
            EmitterClass::Wifi
        );
        let d = c.classify(&fv(150e3, 0.003, true, 8.0, 0.5));
        assert_eq!(
            (d.class, d.confidence_milli),
            (EmitterClass::DroneControl, 750)
        );
        assert_eq!(
            c.classify(&fv(150e3, 0.003, false, 1.0, 0.5)).class,
            EmitterClass::Unknown
        );
        assert_eq!(
            c.classify(&fv(5e6, 0.003, true, 8.0, 0.5)).class,
            EmitterClass::Unknown
        );
        assert_eq!(
            c.classify(&fv(40e6, 0.1, false, 1.0, 0.9)).class,
            EmitterClass::Unknown
        );
    }
}
