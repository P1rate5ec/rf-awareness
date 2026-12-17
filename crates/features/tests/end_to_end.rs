//! Pipeline -> features -> baseline classifier -> wire Detection on synthetic scenes.

use dsp::synth::Scene;
use dsp::{
    Burst, HopStats, IqBlock, PipelineConfig, PipelineOutput, Spectrogram, SpectrumPipeline,
};
use features::{
    BaselineClassifier, Described, TILE, describe, extract, tile_from_spectrogram, to_detection,
};
use proptest::prelude::*;
use rfn_types::{Band, EmitterClass};

fn run(center: u64, fs: f64, samples: &[dsp::Complex32]) -> Vec<Described> {
    let mut p = SpectrumPipeline::new(PipelineConfig::default());
    let mut out = PipelineOutput::default();
    for b in IqBlock::chunked(center, fs, 0, samples, 65_536) {
        out.extend(p.process(&b));
    }
    out.extend(p.flush());
    let c = BaselineClassifier::default();
    out.bursts.iter().map(|d| describe(d, &c)).collect()
}

#[test]
fn wideband_long_bursts_are_video_like() {
    let fs = 25e6;
    let mut scene = Scene::new(fs, (0.3 * fs) as usize, -60.0, 1);
    for i in 0..5 {
        let (s, l) = (scene.at(0.03 + i as f64 * 0.05), scene.at(0.02));
        scene.add_ofdm(s, l, 0.5e6, 15e6, 12.0);
    }
    let d = run(5_800_000_000, fs, scene.samples());
    assert_eq!(d.len(), 5);
    for x in &d {
        assert_eq!(
            x.detection.class,
            EmitterClass::DroneVideo,
            "{:?}",
            x.classification
        );
        assert_eq!(x.detection.band, Band::Ism5800);
        assert!(x.detection.confidence_milli >= 750);
        assert!(x.features.get(features::idx::SPECTRAL_FLATNESS) > 0.6);
        assert!(x.features.as_slice().iter().all(|v| v.is_finite()));
        // The tile shows the burst in its middle and quiet margins.
        assert!(x.tile.get(TILE / 2, TILE / 2) > 0.1);
        assert!(x.tile.as_slice().iter().all(|v| (0.0..=1.0).contains(v)));
    }
}

#[test]
fn short_wideband_bursts_are_wifi_like() {
    let fs = 25e6;
    let mut scene = Scene::new(fs, (0.2 * fs) as usize, -60.0, 2);
    for i in 0..10 {
        let (s, l) = (scene.at(0.02 + i as f64 * 0.015), scene.at(0.0015));
        scene.add_ofdm(s, l, 0.0, 18e6, 15.0);
    }
    let d = run(2_437_000_000, fs, scene.samples());
    assert_eq!(d.len(), 10);
    assert!(
        d.iter()
            .all(|x| x.detection.class == EmitterClass::Wifi && x.detection.band == Band::Ism2400)
    );
}

#[test]
fn narrow_hopping_is_control_like_and_fixed_is_unknown() {
    let fs = 2.4e6;
    let chans: Vec<f64> = (0..8).map(|i| -875e3 + i as f64 * 250e3).collect();
    let mut scene = Scene::new(fs, (0.8 * fs) as usize, -60.0, 3);
    scene.add_fhss(0.05, 140, 0.003, 0.002, &chans, 50e3, 12.5e3, 12.0);
    let d = run(915_000_000, fs, scene.samples());
    assert!(d.len() > 100);
    let late = &d[20..];
    let ctl = late
        .iter()
        .filter(|x| x.detection.class == EmitterClass::DroneControl)
        .count();
    assert!(
        ctl as f64 >= 0.9 * late.len() as f64,
        "{ctl}/{}",
        late.len()
    );
    let last = &late.last().unwrap().detection;
    assert!(last.hopping && last.band == Band::Ism900);
    assert!(
        last.burst_rate_x100 > 15_000 && last.burst_rate_x100 < 25_000,
        "{last:?}"
    );

    let mut scene = Scene::new(fs, (0.8 * fs) as usize, -60.0, 4);
    scene.add_fhss(0.05, 140, 0.003, 0.002, &[250e3], 50e3, 12.5e3, 12.0);
    let d = run(915_000_000, fs, scene.samples());
    assert!(d.len() > 100);
    assert!(
        d.iter()
            .all(|x| x.detection.class == EmitterClass::Unknown && !x.detection.hopping)
    );
}

fn arb_burst() -> impl Strategy<Value = (Burst, HopStats)> {
    (
        (
            0u64..1u64 << 40,
            0u64..10_000_000_000,
            1.0e6f64..6.0e9,
            0.0f64..5.0e7,
        ),
        (
            -200.0f32..50.0,
            -50.0f32..80.0,
            proptest::collection::vec(-150.0f32..0.0, 1..64),
            -10.0f32..100.0,
        ),
        (0.0f64..1e5, 0usize..100, any::<bool>(), 0.0f64..10.0),
    )
        .prop_map(
            |((start, dur, f, bw), (pk, snr, profile, tk), (rate, ch, hop, dwell))| {
                let n = profile.len();
                let b = Burst {
                    start_ns: start,
                    end_ns: start + dur,
                    center_hz: f,
                    lo_hz: f - bw / 2.0,
                    hi_hz: f + bw / 2.0,
                    bandwidth_hz: bw,
                    peak_dbfs: pk,
                    snr_db: snr,
                    frames: 3,
                    lo_bin: 0,
                    hi_bin: n - 1,
                    bin_hz: 1.0,
                    floor_db: vec![-100.0; n],
                    profile_db: profile,
                    temporal_kurtosis: tk,
                    truncated: false,
                    continued: false,
                };
                let h = HopStats {
                    burst_rate_hz: rate,
                    distinct_channels: ch,
                    hopping: hop,
                    dwell_s: dwell,
                    ..Default::default()
                };
                (b, h)
            },
        )
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(128))]

    #[test]
    fn features_always_finite((b, h) in arb_burst()) {
        let f = extract(&b, &h);
        prop_assert!(f.as_slice().iter().all(|v| v.is_finite()));
        let c = BaselineClassifier::default().classify(&f);
        let d = to_detection(&b, &h, &c);
        prop_assert!(d.confidence_milli <= 1000);
        prop_assert_eq!(d.hopping, h.hopping);
    }

    #[test]
    fn tiles_are_normalised(rows in 1usize..150, cols in 1usize..150, seed in any::<u64>()) {
        let mut rng = dsp::synth::Rng::new(seed);
        let s = Spectrogram {
            t0_ns: 0, dt_ns: 1, f0_hz: 0.0, df_hz: 1.0, rows, cols,
            db: (0..rows * cols).map(|_| -120.0 + 100.0 * rng.uniform() as f32).collect(),
            floor_db: (0..cols).map(|c| if c % 7 == 0 { f32::NAN } else { -100.0 }).collect(),
        };
        let t = tile_from_spectrogram(&s);
        prop_assert!(t.as_slice().iter().all(|v| (0.0..=1.0).contains(v)));
    }
}
