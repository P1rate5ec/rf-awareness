//! Property tests for spectrum helpers and the hop estimator.

use dsp::hop::{BurstSummary, HopConfig, estimate};
use dsp::spectrum::{FreqAxis, fftshift, ifftshift};
use dsp::synth::tone;
use dsp::{SpectrumAnalyzer, WindowKind, lin_to_db};
use proptest::prelude::*;

proptest! {
    #![proptest_config(ProptestConfig::with_cases(64))]

    /// A tone anywhere in the span peaks within one bin of its frequency, and its peak
    /// reads its power within Hann's scalloping loss (1.42 dB).
    #[test]
    fn tone_peak_bin_and_level(f_frac in -0.49f64..0.49, p_db in -80.0f32..0.0) {
        let n = 256;
        let fs = 1.0e6;
        let f = f_frac * fs;
        let amp = 10f32.powf(p_db / 20.0);
        let x = tone(n, fs, f, amp, 0.0);
        let mut an = SpectrumAnalyzer::new(n, WindowKind::Hann);
        let db = an.spectrum_db(&x);
        let (k, v) = db.iter().cloned().enumerate().max_by(|a, b| a.1.total_cmp(&b.1)).unwrap();
        let ax = FreqAxis::new(0, fs, n);
        prop_assert!((ax.offset_hz(k as f64) - f).abs() <= ax.bin_hz() * 0.5 + 1e-6);
        prop_assert!(v <= p_db + 0.05 && v >= p_db - 1.45, "peak {v} vs {p_db}");
    }

    #[test]
    fn axis_roundtrip(center in 1_000_000u64..6_000_000_000, n in 8usize..4096, fs in 1.0e5f64..5.0e7) {
        let ax = FreqAxis::new(center, fs, n);
        for k in [0, n / 3, n / 2, n - 1] {
            prop_assert_eq!(ax.bin_of(ax.freq_hz(k as f64)), Some(k));
        }
    }

    #[test]
    fn shift_roundtrip(v in proptest::collection::vec(any::<i32>(), 0..64)) {
        let mut w = v.clone();
        fftshift(&mut w);
        ifftshift(&mut w);
        prop_assert_eq!(w, v);
    }

    /// Any sequence over >= 3 well-separated channels that never repeats a channel is
    /// hopping; the result does not depend on input order; one channel never is.
    #[test]
    fn hop_decision(seq in proptest::collection::vec(0usize..6, 6..40), shuffle_seed in any::<u64>()) {
        let mut chans: Vec<usize> = Vec::new();
        for c in seq {
            if chans.last() != Some(&c) { chans.push(c); }
        }
        let distinct = { let mut d = chans.clone(); d.sort(); d.dedup(); d.len() };
        let bursts: Vec<BurstSummary> = chans.iter().enumerate().map(|(i, &c)| BurstSummary {
            start_ns: i as u64 * 5_000_000, end_ns: i as u64 * 5_000_000 + 3_000_000,
            center_hz: 915e6 + c as f64 * 500e3, bandwidth_hz: 100e3,
        }).collect();
        let cfg = HopConfig::default();
        let s = estimate(&bursts, &cfg);
        prop_assert_eq!(s.distinct_channels, distinct);
        prop_assert_eq!(s.hopping, distinct >= 3 && bursts.len() >= 4);
        let mut rev = bursts.clone();
        let len = rev.len().max(1);
        rev.rotate_left((shuffle_seed as usize) % len);
        prop_assert_eq!(estimate(&rev, &cfg), s);
        let fixed: Vec<_> = bursts.iter().map(|b| BurstSummary { center_hz: 915e6, ..*b }).collect();
        prop_assert!(!estimate(&fixed, &cfg).hopping);
    }
}

#[test]
fn lin_db_monotonic() {
    let mut prev = f32::MIN;
    for i in 1..1000 {
        let d = lin_to_db(i as f32 * 1e-6);
        assert!(d > prev);
        prev = d;
    }
}
