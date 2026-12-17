//! End-to-end tests of the spectrum pipeline on synthetic IQ with known truth.

use dsp::synth::Scene;
use dsp::{
    DetectedBurst, FloorRiseConfig, FloorRiseEdge, IqBlock, PipelineConfig, PipelineOutput,
    SpectrumPipeline,
};
use rfn_types::Band;

const CENTER: u64 = 915_000_000;
const T0: u64 = 1_700_000_000_000_000_000;

fn run(cfg: PipelineConfig, fs: f64, samples: &[dsp::Complex32]) -> PipelineOutput {
    let mut p = SpectrumPipeline::new(cfg);
    let mut out = PipelineOutput::default();
    for b in IqBlock::chunked(CENTER, fs, T0, samples, 65_536) {
        out.extend(p.process(&b));
    }
    out.extend(p.flush());
    out
}

struct Truth {
    start_ns: u64,
    end_ns: u64,
    center_hz: f64,
    bw_hz: f64,
}

fn truth(fs: f64, start: usize, len: usize, offset_hz: f64, bw_hz: f64) -> Truth {
    Truth {
        start_ns: T0 + (start as f64 * 1e9 / fs) as u64,
        end_ns: T0 + ((start + len) as f64 * 1e9 / fs) as u64,
        center_hz: CENTER as f64 + offset_hz,
        bw_hz,
    }
}

fn matches(d: &DetectedBurst, t: &Truth, bin_hz: f64) -> bool {
    let b = &d.burst;
    b.start_ns < t.end_ns
        && b.end_ns > t.start_ns
        && (b.center_hz - t.center_hz).abs() <= (t.bw_hz / 2.0).max(2.0 * bin_hz)
}

/// Returns (detected truths, false bursts).
fn score(out: &PipelineOutput, truths: &[Truth], bin_hz: f64) -> (usize, usize) {
    let hit = truths
        .iter()
        .filter(|t| out.bursts.iter().any(|d| matches(d, t, bin_hz)))
        .count();
    let fa = out
        .bursts
        .iter()
        .filter(|d| !truths.iter().any(|t| matches(d, t, bin_hz)))
        .count();
    (hit, fa)
}

#[test]
fn noise_only_has_no_false_alarms() {
    let fs = 2.4e6;
    let scene = Scene::new(fs, (2.0 * fs) as usize, -60.0, 11);
    let out = run(PipelineConfig::default(), fs, scene.samples());
    assert!(out.bursts.is_empty(), "false bursts: {}", out.bursts.len());
    let peaks: usize = out.psd.iter().map(|f| f.peaks.len()).sum();
    assert_eq!(peaks, 0, "CFAR false peaks over {} PSDs", out.psd.len());
    assert!(out.floor_rises.is_empty());
    assert!(!out.waterfall.is_empty());
}

#[test]
fn tone_frequency_within_one_bin() {
    let fs = 2.4e6;
    let n = (1.0 * fs) as usize;
    let mut scene = Scene::new(fs, n, -60.0, 5);
    let off = 312_345.6;
    // Starts after the floor has been learned (a carrier present from power-on becomes
    // part of the per-bin floor and is then only reported by CFAR, not as a burst).
    let s0 = scene.at(0.2);
    scene.add_tone(s0, n - s0, off, -60.0); // 0 dB total-power SNR, high per-bin SNR
    let out = run(PipelineConfig::default(), fs, scene.samples());
    let bin_hz = fs / 512.0;
    let last = out.psd.last().unwrap();
    assert_eq!(last.peaks.len(), 1, "{:?}", last.peaks);
    let p = &last.peaks[0];
    assert!(
        (p.center_hz - (CENTER as f64 + off)).abs() < bin_hz,
        "CFAR err {} Hz",
        p.center_hz - CENTER as f64 - off
    );
    assert!(p.snr_db > 20.0);
    // The continuous tone is also reported as (max-duration) burst segments.
    assert!(!out.bursts.is_empty());
    for d in &out.bursts {
        assert!((d.burst.center_hz - (CENTER as f64 + off)).abs() < bin_hz);
        assert!(
            d.burst.bandwidth_hz <= 5.0 * bin_hz,
            "tone bw {}",
            d.burst.bandwidth_hz
        );
    }
}

#[test]
fn fsk_bursts_detected_at_10db_snr() {
    let fs = 2.4e6;
    let mut scene = Scene::new(fs, (2.2 * fs) as usize, -60.0, 21);
    // MSK-like (modulation index 0.5): single spectral lobe. SNR is set over Carson's
    // 125 kHz; the 99 % occupied bandwidth of MSK is ~1.2 x bit rate = 60 kHz.
    let bw = 1.2 * 50e3;
    let mut truths = Vec::new();
    for i in 0..40 {
        let start = scene.at(0.2 + i as f64 * 0.05);
        let len = scene.at(0.003);
        let off = -900e3 + scene.rng().uniform() * 1.8e6;
        scene.add_fsk(start, len, off, 50e3, 12.5e3, 10.0);
        truths.push(truth(fs, start, len, off, bw));
    }
    let out = run(PipelineConfig::default(), fs, scene.samples());
    let bin_hz = fs / 512.0;
    let (hit, fa) = score(&out, &truths, bin_hz);
    let pd = hit as f64 / truths.len() as f64;
    assert!(pd >= 0.95, "Pd {pd}");
    assert!(fa <= 1, "false bursts {fa}");
    for d in &out.bursts {
        let t = truths.iter().find(|t| matches(d, t, bin_hz)).unwrap();
        // Centre within the signal's own spread, duration within ~2 frames.
        assert!(
            (d.burst.center_hz - t.center_hz).abs() < 20e3,
            "centre err {}",
            d.burst.center_hz - t.center_hz
        );
        let dur_err = d.burst.duration_ns() as f64 - (t.end_ns - t.start_ns) as f64;
        assert!(dur_err.abs() < 1.0e6, "duration err {dur_err} ns");
        assert!(
            d.burst.snr_db > 5.0 && d.burst.snr_db < 15.0,
            "snr {}",
            d.burst.snr_db
        );
        assert!(
            d.burst.bandwidth_hz > 0.5 * bw && d.burst.bandwidth_hz < 2.0 * bw,
            "bw {}",
            d.burst.bandwidth_hz
        );
    }
}

#[test]
fn wideband_ofdm_bursts() {
    let fs = 25e6;
    let mut scene = Scene::new(fs, (0.4 * fs) as usize, -60.0, 31);
    let bw = 15e6;
    let mut truths = Vec::new();
    for i in 0..8 {
        let start = scene.at(0.05 + i as f64 * 0.04);
        let len = scene.at(0.01);
        let off = if i % 2 == 0 { 1.0e6 } else { -1.5e6 };
        scene.add_ofdm(start, len, off, bw, 10.0);
        truths.push(truth(fs, start, len, off, bw));
    }
    let cfg = PipelineConfig {
        fft_len: 512,
        hop: 256,
        ..Default::default()
    };
    let out = run(cfg, fs, scene.samples());
    let bin_hz = fs / 512.0;
    let (hit, fa) = score(&out, &truths, bin_hz);
    assert_eq!(hit, truths.len());
    assert_eq!(fa, 0);
    for d in &out.bursts {
        let t = truths.iter().find(|t| matches(d, t, bin_hz)).unwrap();
        assert!(
            (d.burst.center_hz - t.center_hz).abs() < 2.0 * bin_hz,
            "centre err {}",
            d.burst.center_hz - t.center_hz
        );
        assert!(
            (d.burst.bandwidth_hz / bw - 1.0).abs() < 0.15,
            "bw {}",
            d.burst.bandwidth_hz
        );
        assert!(
            (d.burst.snr_db - 10.0).abs() < 2.0,
            "snr {}",
            d.burst.snr_db
        );
        assert!(!d.patch.is_empty());
    }
}

#[test]
fn hopping_true_for_fhss_false_for_fixed() {
    let fs = 2.4e6;
    let chans: Vec<f64> = (0..8).map(|i| -875e3 + i as f64 * 250e3).collect();
    let mut scene = Scene::new(fs, (1.0 * fs) as usize, -60.0, 41);
    let hops = scene.add_fhss(0.1, 150, 0.003, 0.002, &chans, 50e3, 12.5e3, 12.0);
    assert!(hops.len() > 100);
    let out = run(PipelineConfig::default(), fs, scene.samples());
    assert!(
        out.bursts.len() >= hops.len() * 9 / 10,
        "{} of {}",
        out.bursts.len(),
        hops.len()
    );
    let late: Vec<_> = out.bursts.iter().skip(20).collect();
    let hopping = late.iter().filter(|d| d.hop.hopping).count();
    assert!(
        hopping as f64 >= 0.9 * late.len() as f64,
        "{hopping}/{}",
        late.len()
    );
    let h = &late.last().unwrap().hop;
    assert!(
        h.distinct_channels >= 6 && h.distinct_channels <= 8,
        "{h:?}"
    );
    assert!((h.burst_rate_hz - 200.0).abs() < 30.0, "{h:?}");
    assert!((h.dwell_s - 0.003).abs() < 0.001, "{h:?}");

    // Same bursts, one fixed channel: never hopping.
    let mut scene = Scene::new(fs, (1.0 * fs) as usize, -60.0, 42);
    scene.add_fhss(0.1, 150, 0.003, 0.002, &[300e3], 50e3, 12.5e3, 12.0);
    let out = run(PipelineConfig::default(), fs, scene.samples());
    assert!(out.bursts.len() > 100);
    assert!(out.bursts.iter().all(|d| !d.hop.hopping));
    assert_eq!(out.bursts.last().unwrap().hop.distinct_channels, 1);
}

fn rise_cfg() -> PipelineConfig {
    let mut rise = FloorRiseConfig::new(Band::Ism900, 902e6, 928e6);
    rise.threshold_db = 6.0;
    rise.min_duration_ms = 1_000;
    PipelineConfig {
        fft_len: 256,
        hop: 128,
        psd_avg: 32,
        floor_rise: vec![rise],
        ..Default::default()
    }
}

#[test]
fn floor_rise_triggers_on_real_rise_only() {
    let fs = 250e3;
    // 3 s quiet, then +10 dB wideband noise for 2 s, then quiet.
    let mut scene = Scene::new(fs, (6.0 * fs) as usize, -70.0, 51);
    let (a, l) = (scene.at(3.0), scene.at(2.0));
    scene.add_noise(a, l, -60.0);
    let out = run(rise_cfg(), fs, scene.samples());
    let onsets: Vec<_> = out
        .floor_rises
        .iter()
        .filter(|e| matches!(e, FloorRiseEdge::Onset(_)))
        .collect();
    assert_eq!(onsets.len(), 1, "{:?}", out.floor_rises);
    let f = onsets[0].floor_rise();
    assert_eq!(f.band, Band::Ism900);
    assert!((f.current_cdb - f.baseline_cdb) > 60, "{f:?}");
    assert!(
        out.floor_rises
            .iter()
            .any(|e| matches!(e, FloorRiseEdge::Ended(r) if r.duration_ms > 1_500))
    );

    // Strong narrowband carrier plus a short (300 ms) wideband rise: no floor rise.
    let mut scene = Scene::new(fs, (6.0 * fs) as usize, -70.0, 52);
    let n = scene.len();
    scene.add_tone(scene.at(2.5), n - scene.at(2.5), 40e3, -30.0);
    let (a, l) = (scene.at(4.0), scene.at(0.3));
    scene.add_noise(a, l, -55.0);
    scene.add_ofdm(scene.at(3.0), scene.at(2.5), -50e3, 40e3, 20.0);
    let out = run(rise_cfg(), fs, scene.samples());
    assert!(out.floor_rises.is_empty(), "{:?}", out.floor_rises);
}

#[test]
fn retune_flushes_and_resets() {
    let fs = 2.4e6;
    let mut scene = Scene::new(fs, (0.3 * fs) as usize, -60.0, 61);
    let n = scene.len();
    scene.add_tone(scene.at(0.1), n - scene.at(0.1), 100e3, -50.0);
    let mut p = SpectrumPipeline::new(PipelineConfig::default());
    let mut out = PipelineOutput::default();
    for b in IqBlock::chunked(CENTER, fs, T0, scene.samples(), 65_536) {
        out.extend(p.process(&b));
    }
    assert!(out.bursts.is_empty(), "tone still open");
    let other = IqBlock {
        center_hz: CENTER + 5_000_000,
        sample_rate: fs,
        t0_ns: T0 + 1_000_000_000,
        samples: scene.samples()[..4096].to_vec(),
    };
    let o2 = p.process(&other);
    assert_eq!(o2.bursts.len(), 1, "open tone closed on retune");
    assert_eq!(p.axis().unwrap().center_hz, CENTER + 5_000_000);
    assert!(p.floor_db().is_none(), "floor reset on retune");
}
