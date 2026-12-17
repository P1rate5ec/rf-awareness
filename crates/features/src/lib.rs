//! Per-burst features for the emitter classifier (plan sections 4.2 / 4.3).
//!
//! - [`FeatureVec`]: fixed-length `f32` vector with a documented, versioned order
//!   ([`FEATURE_NAMES`], [`idx`]). Metadata only: no IQ, no content (R1/R7).
//! - [`Tile`]: normalised 64 x 64 log-power spectrogram tile (time x frequency) for a
//!   future ONNX classifier.
//! - [`BaselineClassifier`]: simple documented rules, a placeholder until the ONNX
//!   model exists.
//! - [`to_detection`] / [`describe`]: build the wire-schema [`rfn_types::Detection`].

pub mod classify;
pub mod tile;

use dsp::{Burst, HopStats};

pub use classify::{BaselineClassifier, Classification, RuleConfig};
pub use tile::{TILE, TILE_DYNAMIC_RANGE_DB, Tile, tile_from_spectrogram};

use dsp::{DetectedBurst, band_of, db_to_cdb, db_to_lin};
use rfn_types::Detection;

/// Version of the feature layout. Bump on any change to order, units or meaning.
pub const FEATURE_VERSION: u16 = 1;
/// Number of features.
pub const N_FEATURES: usize = 17;

/// Feature indices. Units are part of the contract.
pub mod idx {
    /// log10 of occupied (99 % power) bandwidth in Hz.
    pub const LOG10_BANDWIDTH_HZ: usize = 0;
    /// log10 of burst duration in seconds.
    pub const LOG10_DURATION_S: usize = 1;
    /// In-band SNR, dB.
    pub const SNR_DB: usize = 2;
    /// Peak in-band power, dBFS (dBm once calibrated).
    pub const PEAK_DBFS: usize = 3;
    /// Centre frequency, GHz.
    pub const CENTER_GHZ: usize = 4;
    /// Bursts per second in the burst's family (same bandwidth/duration) over the hop
    /// window.
    pub const BURST_RATE_HZ: usize = 5;
    /// Family duty cycle (0..1).
    pub const DUTY_CYCLE: usize = 6;
    /// Mean start-to-start interval, ms.
    pub const IBI_MEAN_MS: usize = 7;
    /// Coefficient of variation of start-to-start intervals.
    pub const IBI_CV: usize = 8;
    /// Distinct centre frequencies in the family.
    pub const HOP_DISTINCT_CHANNELS: usize = 9;
    /// Channel changes per second.
    pub const HOP_RATE_HZ: usize = 10;
    /// Spread of centre frequencies, MHz.
    pub const HOP_SPAN_MHZ: usize = 11;
    /// 1.0 if the hop estimator says hopping, else 0.0.
    pub const HOPPING: usize = 12;
    /// Median family burst duration, ms.
    pub const DWELL_MS: usize = 13;
    /// Spectral flatness (geometric / arithmetic mean) of the burst's excess power
    /// across its bins, 0..1 (1 = flat, e.g. OFDM; near 0 = tone).
    pub const SPECTRAL_FLATNESS: usize = 14;
    /// Excess kurtosis of the burst's power-weighted frequency distribution
    /// (-1.2 = flat-topped, larger = peaky).
    pub const SPECTRAL_KURTOSIS: usize = 15;
    /// Excess kurtosis of the burst's per-frame in-band power (envelope variability).
    pub const TEMPORAL_KURTOSIS: usize = 16;
}

/// Feature names in index order (for model cards and dataset headers).
pub const FEATURE_NAMES: [&str; N_FEATURES] = [
    "log10_bandwidth_hz",
    "log10_duration_s",
    "snr_db",
    "peak_dbfs",
    "center_ghz",
    "burst_rate_hz",
    "duty_cycle",
    "ibi_mean_ms",
    "ibi_cv",
    "hop_distinct_channels",
    "hop_rate_hz",
    "hop_span_mhz",
    "hopping",
    "dwell_ms",
    "spectral_flatness",
    "spectral_kurtosis",
    "temporal_kurtosis",
];

/// Fixed-length feature vector; see [`idx`] for the layout. All values are finite.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FeatureVec(pub [f32; N_FEATURES]);

impl FeatureVec {
    pub fn get(&self, i: usize) -> f32 {
        self.0[i]
    }
    pub fn as_slice(&self) -> &[f32] {
        &self.0
    }
    /// Occupied bandwidth in Hz (inverse of the log feature).
    pub fn bandwidth_hz(&self) -> f32 {
        10f32.powf(self.0[idx::LOG10_BANDWIDTH_HZ])
    }
    /// Duration in seconds.
    pub fn duration_s(&self) -> f32 {
        10f32.powf(self.0[idx::LOG10_DURATION_S])
    }
    pub fn hopping(&self) -> bool {
        self.0[idx::HOPPING] > 0.5
    }
}

fn finite(v: f64) -> f32 {
    let v = v as f32;
    if v.is_finite() { v } else { 0.0 }
}

/// Excess power per bin (linear) of a burst's profile over its floor.
fn excess(b: &Burst) -> Vec<f64> {
    b.profile_db
        .iter()
        .zip(&b.floor_db)
        .map(|(&p, &f)| {
            let f = if f.is_finite() {
                db_to_lin(f) as f64
            } else {
                0.0
            };
            (db_to_lin(p) as f64 - f).max(0.0)
        })
        .collect()
}

/// Spectral flatness (Wiener entropy) of non-negative values, 0..1. Values are floored
/// at 1e-6 of the maximum so empty bins pull it down without making it 0.
pub fn spectral_flatness(x: &[f64]) -> f32 {
    let max = x.iter().cloned().fold(0.0, f64::max);
    if x.is_empty() || max <= 0.0 {
        return 0.0;
    }
    let eps = max * 1e-6;
    let n = x.len() as f64;
    let am = x.iter().map(|&v| v.max(eps)).sum::<f64>() / n;
    let gm = (x.iter().map(|&v| v.max(eps).ln()).sum::<f64>() / n).exp();
    finite((gm / am).clamp(0.0, 1.0))
}

/// Excess kurtosis of the distribution over bin index weighted by `w`.
pub fn spectral_kurtosis(w: &[f64]) -> f32 {
    let total: f64 = w.iter().sum();
    if w.len() < 2 || total <= 0.0 {
        return 0.0;
    }
    let mean = w
        .iter()
        .enumerate()
        .map(|(i, &v)| i as f64 * v)
        .sum::<f64>()
        / total;
    let (mut m2, mut m4) = (0.0, 0.0);
    for (i, &v) in w.iter().enumerate() {
        let d = i as f64 - mean;
        m2 += v * d * d;
        m4 += v * d * d * d * d;
    }
    m2 /= total;
    m4 /= total;
    if m2 <= 1e-12 {
        return 0.0;
    }
    finite(m4 / (m2 * m2) - 3.0)
}

/// Builds the feature vector of a burst given its hop-family statistics.
pub fn extract(b: &Burst, hop: &HopStats) -> FeatureVec {
    let mut f = [0.0f32; N_FEATURES];
    let ex = excess(b);
    f[idx::LOG10_BANDWIDTH_HZ] = finite(b.bandwidth_hz.max(1.0).log10());
    f[idx::LOG10_DURATION_S] = finite(b.duration_s().max(1e-7).log10());
    f[idx::SNR_DB] = finite(b.snr_db as f64);
    f[idx::PEAK_DBFS] = finite(b.peak_dbfs as f64);
    f[idx::CENTER_GHZ] = finite(b.center_hz * 1e-9);
    f[idx::BURST_RATE_HZ] = finite(hop.burst_rate_hz);
    f[idx::DUTY_CYCLE] = finite(hop.duty_cycle);
    f[idx::IBI_MEAN_MS] = finite(hop.ibi_mean_s * 1e3);
    f[idx::IBI_CV] = finite(hop.ibi_cv);
    f[idx::HOP_DISTINCT_CHANNELS] = hop.distinct_channels as f32;
    f[idx::HOP_RATE_HZ] = finite(hop.hop_rate_hz);
    f[idx::HOP_SPAN_MHZ] = finite(hop.freq_span_hz * 1e-6);
    f[idx::HOPPING] = if hop.hopping { 1.0 } else { 0.0 };
    f[idx::DWELL_MS] = finite(hop.dwell_s * 1e3);
    f[idx::SPECTRAL_FLATNESS] = spectral_flatness(&ex);
    f[idx::SPECTRAL_KURTOSIS] = spectral_kurtosis(&ex);
    f[idx::TEMPORAL_KURTOSIS] = finite(b.temporal_kurtosis as f64);
    FeatureVec(f)
}

/// Builds the wire-schema detection (all conversions saturate).
pub fn to_detection(b: &Burst, hop: &HopStats, cls: &Classification) -> Detection {
    let sat_u32 = |v: f64| {
        if v.is_finite() {
            v.round().clamp(0.0, u32::MAX as f64) as u32
        } else {
            0
        }
    };
    Detection {
        band: band_of(b.center_hz),
        center_hz: if b.center_hz.is_finite() {
            b.center_hz.round().max(0.0) as u64
        } else {
            0
        },
        bandwidth_hz: sat_u32(b.bandwidth_hz),
        power_cdb: db_to_cdb(b.peak_dbfs),
        snr_cdb: db_to_cdb(b.snr_db),
        duration_us: sat_u32(b.duration_ns() as f64 / 1e3),
        burst_rate_x100: {
            let v = hop.burst_rate_hz * 100.0;
            if v.is_finite() {
                v.round().clamp(0.0, u16::MAX as f64) as u16
            } else {
                0
            }
        },
        hopping: hop.hopping,
        class: cls.class,
        confidence_milli: cls.confidence_milli.min(1000),
    }
}

/// Everything derived from one detected burst.
#[derive(Clone, Debug, PartialEq)]
pub struct Described {
    pub features: FeatureVec,
    pub tile: Tile,
    pub classification: Classification,
    pub detection: Detection,
}

/// Features, tile, baseline classification and wire detection for a pipeline burst.
pub fn describe(d: &DetectedBurst, classifier: &BaselineClassifier) -> Described {
    let features = extract(&d.burst, &d.hop);
    let tile = tile_from_spectrogram(&d.patch);
    let classification = classifier.classify(&features);
    let detection = to_detection(&d.burst, &d.hop, &classification);
    Described {
        features,
        tile,
        classification,
        detection,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rfn_types::{Band, EmitterClass};

    fn burst(bw: f64, dur_ns: u64, profile: Vec<f32>) -> Burst {
        let n = profile.len();
        Burst {
            start_ns: 1_000,
            end_ns: 1_000 + dur_ns,
            center_hz: 915.2e6,
            lo_hz: 915.2e6 - bw / 2.0,
            hi_hz: 915.2e6 + bw / 2.0,
            bandwidth_hz: bw,
            peak_dbfs: -55.0,
            snr_db: 12.0,
            frames: 10,
            lo_bin: 10,
            hi_bin: 10 + n - 1,
            bin_hz: bw / n as f64,
            profile_db: profile,
            floor_db: vec![-90.0; n],
            temporal_kurtosis: -1.0,
            truncated: false,
            continued: false,
        }
    }

    #[test]
    fn names_match_indices() {
        assert_eq!(FEATURE_NAMES[idx::SPECTRAL_FLATNESS], "spectral_flatness");
        assert_eq!(FEATURE_NAMES[idx::TEMPORAL_KURTOSIS], "temporal_kurtosis");
        assert_eq!(FEATURE_NAMES.len(), N_FEATURES);
        assert_eq!(idx::TEMPORAL_KURTOSIS, N_FEATURES - 1);
    }

    #[test]
    fn flatness_and_kurtosis_separate_flat_from_peaky() {
        let flat = vec![1.0; 32];
        let mut peaky = vec![0.001; 32];
        peaky[16] = 1.0;
        assert!(spectral_flatness(&flat) > 0.99);
        assert!(spectral_flatness(&peaky) < 0.1);
        assert!((spectral_kurtosis(&flat) + 1.2).abs() < 0.05);
        assert!(spectral_kurtosis(&peaky) > 5.0);
        assert_eq!(spectral_flatness(&[]), 0.0);
        assert_eq!(spectral_kurtosis(&[0.0, 0.0]), 0.0);
    }

    #[test]
    fn extract_layout_and_detection() {
        let b = burst(200e3, 3_000_000, vec![-70.0; 16]);
        let hop = HopStats {
            burst_rate_hz: 250.0,
            hopping: true,
            distinct_channels: 6,
            dwell_s: 0.003,
            ..Default::default()
        };
        let f = extract(&b, &hop);
        assert!((f.bandwidth_hz() - 200e3).abs() < 1.0);
        assert!((f.duration_s() - 0.003).abs() < 1e-6);
        assert_eq!(f.get(idx::HOP_DISTINCT_CHANNELS), 6.0);
        assert!(f.hopping());
        assert!(f.get(idx::SPECTRAL_FLATNESS) > 0.99);
        assert!(f.as_slice().iter().all(|v| v.is_finite()));
        let cls = BaselineClassifier::default().classify(&f);
        assert_eq!(cls.class, EmitterClass::DroneControl);
        let d = to_detection(&b, &hop, &cls);
        assert_eq!(d.band, Band::Ism900);
        assert_eq!(d.center_hz, 915_200_000);
        assert_eq!(d.bandwidth_hz, 200_000);
        assert_eq!(
            (d.power_cdb, d.snr_cdb, d.duration_us, d.burst_rate_x100),
            (-550, 120, 3_000, 25_000)
        );
        assert!(d.hopping);
        // The detection fits the wire schema.
        let ev = rfn_types::Event::RfDetection(d.clone());
        let mut buf = [0u8; 128];
        let bytes = postcard::to_slice(&ev, &mut buf).unwrap();
        let back: rfn_types::Event = postcard::from_bytes(bytes).unwrap();
        assert_eq!(back, ev);
    }

    #[test]
    fn detection_saturates() {
        let mut b = burst(1e12, u64::MAX / 2, vec![-70.0; 4]);
        b.snr_db = f32::NAN;
        b.peak_dbfs = 1e6;
        let hop = HopStats {
            burst_rate_hz: 1e9,
            ..Default::default()
        };
        let d = to_detection(
            &b,
            &hop,
            &Classification {
                class: EmitterClass::Unknown,
                confidence_milli: 5000,
                rule: "x",
            },
        );
        assert_eq!(d.bandwidth_hz, u32::MAX);
        assert_eq!(d.duration_us, u32::MAX);
        assert_eq!(d.burst_rate_x100, u16::MAX);
        assert_eq!(d.power_cdb, i16::MAX);
        assert_eq!(d.snr_cdb, 0);
        assert_eq!(d.confidence_milli, 1000);
    }
}
