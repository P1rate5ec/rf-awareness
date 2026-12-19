//! Synthetic scenarios: determinism, measured SNR within 1 dB of requested,
//! spectral placement, ground truth, and writing labelled SigMF.

use num_complex::Complex;
use rustfft::FftPlanner;
use sdr_source::synthetic::{FloorRise, TruthEvent};
use sdr_source::{
    CapturePolicy, Complex32, Component, DataType, IqSource, SigmfReader, SyntheticConfig,
    SyntheticSource,
};

fn collect(src: &mut SyntheticSource, n: usize, block: usize) -> Vec<Complex32> {
    let mut out = Vec::with_capacity(n);
    while out.len() < n {
        let b = src.next_block(block.min(n - out.len())).unwrap().unwrap();
        out.extend(b.samples);
    }
    out
}

fn power(x: &[Complex32]) -> f64 {
    x.iter().map(|c| f64::from(c.norm_sqr())).sum::<f64>() / x.len() as f64
}

fn db(x: f64) -> f64 {
    10.0 * x.log10()
}

/// Mean power over samples inside (`inside == true`) or outside the events.
fn split_power(x: &[Complex32], ev: &[TruthEvent], guard: u64) -> (f64, f64) {
    let mut on = vec![false; x.len()];
    let mut near = vec![false; x.len()];
    for e in ev {
        let a = e.sample_start as usize;
        let b = ((e.sample_start + e.sample_count) as usize).min(x.len());
        on[a..b].iter_mut().for_each(|v| *v = true);
        let a = a.saturating_sub(guard as usize);
        let b = (b + guard as usize).min(x.len());
        near[a..b].iter_mut().for_each(|v| *v = true);
    }
    let (mut pon, mut non, mut poff, mut noff) = (0.0, 0, 0.0, 0);
    for i in 0..x.len() {
        let p = f64::from(x[i].norm_sqr());
        if on[i] {
            pon += p;
            non += 1;
        } else if !near[i] {
            poff += p;
            noff += 1;
        }
    }
    (pon / non as f64, poff / noff as f64)
}

/// Averaged periodogram (unnormalised), bins in FFT order.
fn psd(x: &[Complex32], n: usize) -> Vec<f64> {
    let fft = FftPlanner::<f64>::new().plan_fft_forward(n);
    let mut acc = vec![0.0; n];
    let mut buf = vec![Complex::new(0.0, 0.0); n];
    let mut count = 0;
    for chunk in x.chunks_exact(n) {
        for (b, c) in buf.iter_mut().zip(chunk) {
            *b = Complex::new(f64::from(c.re), f64::from(c.im));
        }
        fft.process(&mut buf);
        for (a, b) in acc.iter_mut().zip(&buf) {
            *a += b.norm_sqr();
        }
        count += 1;
    }
    acc.iter().map(|a| a / count as f64).collect()
}

fn bin_freq(k: usize, n: usize, fs: f64) -> f64 {
    let k = if k >= n / 2 {
        k as f64 - n as f64
    } else {
        k as f64
    };
    k * fs / n as f64
}

#[test]
fn deterministic_and_block_size_independent() {
    let cfg = SyntheticConfig::new(1234, 915_000_000, 2_400_000.0)
        .with(Component::Cw {
            offset_hz: 100_000.0,
            snr_db: 3.0,
        })
        .with(Component::ofdm(0.0, 1_000_000.0, 0.0, 2e-3, 0.25))
        .with(Component::fhss_uniform(8, 200_000.0, 1e-3, 100_000.0, 5.0))
        .with(Component::FloorRise(FloorRise {
            start_s: 0.01,
            duration_s: 0.005,
            rise_db: 6.0,
        }));
    let n = 50_000;
    let a = collect(&mut SyntheticSource::new(cfg.clone()).unwrap(), n, 4096);
    let b = collect(&mut SyntheticSource::new(cfg.clone()).unwrap(), n, 777);
    let c = collect(&mut SyntheticSource::new(cfg.clone()).unwrap(), n, 1);
    assert_eq!(a, b);
    assert_eq!(a, c);
    let mut other = cfg;
    other.seed = 1235;
    let d = collect(&mut SyntheticSource::new(other).unwrap(), n, 4096);
    assert_ne!(a, d);
}

#[test]
fn golden_first_samples() {
    // Guards the "never changes between versions" promise for seeded scenarios.
    let mut s = SyntheticSource::new(SyntheticConfig::new(42, 0, 1e6)).unwrap();
    let b = s.next_block(2).unwrap().unwrap();
    // Tolerance covers libm last-ulp differences between platforms.
    for (c, g) in b.samples.iter().zip(GOLDEN) {
        assert!(
            (c.re - g.0).abs() < 1e-6 && (c.im - g.1).abs() < 1e-6,
            "{c} vs {g:?}"
        );
    }
}
const GOLDEN: [(f32, f32); 2] = [
    (-0.006_006_243, 0.013_013_268),
    (-0.001_217_811_1, -0.003_841_077_4),
];

#[test]
fn awgn_floor_power() {
    let mut cfg = SyntheticConfig::new(9, 0, 1e6);
    cfg.noise_floor_dbfs = -27.0;
    let x = collect(&mut SyntheticSource::new(cfg).unwrap(), 1 << 17, 8192);
    assert!((db(power(&x)) - (-27.0)).abs() < 0.1);
}

#[test]
fn cw_measured_snr_within_1db() {
    let fs = 1_000_000.0;
    let f = 123_456.7;
    for snr in [-10.0, 0.0, 10.0, 20.0] {
        let cfg = SyntheticConfig::new(5, 915_000_000, fs).with(Component::Cw {
            offset_hz: f,
            snr_db: snr,
        });
        let x = collect(&mut SyntheticSource::new(cfg).unwrap(), 1 << 17, 10_000);
        let w = -std::f64::consts::TAU * f / fs;
        let mut acc = Complex::new(0.0, 0.0);
        for (i, s) in x.iter().enumerate() {
            acc += Complex::new(f64::from(s.re), f64::from(s.im))
                * Complex::from_polar(1.0, w * i as f64);
        }
        let a2 = (acc / x.len() as f64).norm_sqr();
        let noise = power(&x) - a2;
        let measured = db(a2 / noise);
        assert!(
            (measured - snr).abs() < 1.0,
            "CW snr {snr}: measured {measured}"
        );
    }
}

#[test]
fn ofdm_bursts_snr_duty_and_occupancy() {
    for (fs, bw, offset) in [(25e6, 20e6, 0.0), (20e6, 10e6, 4e6)] {
        for snr in [0.0, 10.0] {
            let cfg = SyntheticConfig::new(77, 2_440_000_000, fs)
                .with(Component::ofdm(offset, bw, snr, 1e-3, 0.3))
                .with_length(250_000);
            let mut src = SyntheticSource::new(cfg.clone()).unwrap();
            let x = collect(&mut src, 250_000, 65_536);
            let ev = src.ground_truth(x.len() as u64);
            // Duty: 0.3 ms on per 1 ms period.
            assert!(ev.iter().all(|e| e.kind == "ofdm"));
            assert_eq!(ev[0].sample_count, (0.3e-3 * fs).round() as u64);
            let (pon, poff) = split_power(&x, &ev, 0);
            let measured = db((pon - poff) / poff);
            assert!(
                (measured - snr).abs() < 1.0,
                "OFDM bw {bw} snr {snr}: measured {measured}"
            );

            // Spectral occupancy during bursts: in-band PSD over the noise PSD
            // matches the in-band SNR (within 1 dB).
            let mut on = Vec::new();
            for e in &ev {
                on.extend_from_slice(
                    &x[e.sample_start as usize..(e.sample_start + e.sample_count) as usize],
                );
            }
            let n = 1024;
            let p = psd(&on, n);
            let (mut pin, mut nin, mut pout, mut nout) = (0.0, 0, 0.0, 0);
            for (k, v) in p.iter().enumerate() {
                let f = bin_freq(k, n, fs) - offset;
                if f.abs() < 0.45 * bw {
                    pin += v;
                    nin += 1;
                } else if f.abs() > 0.55 * bw && (bin_freq(k, n, fs)).abs() < 0.48 * fs {
                    pout += v;
                    nout += 1;
                }
            }
            let in_band = db((pin / nin as f64 - pout / nout as f64) / (pout / nout as f64));
            let want = cfg.in_band_snr_db(0).unwrap();
            assert!(
                (in_band - want).abs() < 1.0,
                "in-band {in_band} want {want}"
            );
        }
    }
}

#[test]
fn fhss_bursts_snr_and_hop_placement() {
    let fs = 2_400_000.0;
    let snr = 5.0;
    let cfg = SyntheticConfig::new(3, 915_000_000, fs)
        .with(Component::fhss_uniform(8, 250_000.0, 2e-3, 100_000.0, snr))
        .with_length(240_000);
    let mut src = SyntheticSource::new(cfg).unwrap();
    let x = collect(&mut src, 240_000, 10_000);
    let ev = src.ground_truth(x.len() as u64);
    assert_eq!(ev.len(), 50); // 100 ms / 2 ms dwell
    let distinct: std::collections::BTreeSet<i64> = ev.iter().map(|e| e.f_lo_hz as i64).collect();
    assert!(distinct.len() >= 6, "hops should cover most of the hop set");
    let (pon, poff) = split_power(&x, &ev, 0);
    let measured = db((pon - poff) / poff);
    assert!((measured - snr).abs() < 1.0, "FHSS measured {measured}");
    // Each burst's spectral peak lies within its hop channel.
    let n = 1024;
    for e in &ev {
        let seg = &x[e.sample_start as usize..(e.sample_start + e.sample_count) as usize];
        let p = psd(seg, n);
        let k = (0..n).max_by(|&a, &b| p[a].total_cmp(&p[b])).unwrap();
        let f = 915_000_000.0 + bin_freq(k, n, fs);
        assert!(
            f >= e.f_lo_hz - 10_000.0 && f <= e.f_hi_hz + 10_000.0,
            "peak {f} not in {e:?}"
        );
    }
}

#[test]
fn gnss_floor_rise_measured() {
    let fs = 2_048_000.0;
    let cfg = SyntheticConfig::new(11, 1_575_420_000, fs)
        .with(Component::FloorRise(FloorRise {
            start_s: 0.05,
            duration_s: 0.05,
            rise_db: 6.0,
        }))
        .with_length(204_800);
    let mut src = SyntheticSource::new(cfg).unwrap();
    let x = collect(&mut src, 204_800, 16_384);
    let ev = src.ground_truth(x.len() as u64);
    assert_eq!(ev.len(), 1);
    let (pin, pout) = split_power(&x, &ev, 0);
    let rise = db(pin / pout);
    assert!((rise - 6.0).abs() < 0.5, "rise {rise}");
}

#[test]
fn synthetic_scenario_to_labelled_sigmf() {
    let dir = tempfile::tempdir().unwrap();
    let base = dir.path().join("scenario");
    let cfg = SyntheticConfig::new(8, 915_000_000, 2_400_000.0)
        .with(Component::fhss_uniform(4, 400_000.0, 5e-3, 100_000.0, 10.0))
        .with_length(48_000);
    let mut src = SyntheticSource::new(cfg.clone()).unwrap();
    let truth = src.ground_truth(48_000);
    // record() writes synthetic sources without the R7 band check.
    let meta = sdr_source::sigmf::record(
        &mut src,
        &base,
        DataType::Cf32Le,
        48_000,
        &CapturePolicy::r7(),
    )
    .unwrap();
    assert_eq!(meta.global.rfn_synthetic, Some(true));
    // Re-read equals regenerated samples.
    let mut r = SigmfReader::open(&base).unwrap();
    let mut y = Vec::new();
    while let Some(b) = r.next_block(10_000).unwrap() {
        y.extend(b.samples);
    }
    let x = collect(&mut SyntheticSource::new(cfg).unwrap(), 48_000, 48_000);
    assert_eq!(x, y);
    // Annotations from ground truth.
    let mut w = sdr_source::SigmfWriter::create_synthetic(
        dir.path().join("labelled"),
        sdr_source::sigmf::WriterConfig::new(DataType::Ci16Le, 2_400_000.0),
        915_000_000,
        0,
    )
    .unwrap();
    w.write(&x).unwrap();
    for e in &truth {
        w.annotate(e.to_annotation());
    }
    let m = w.finish().unwrap();
    assert_eq!(m.annotations.len(), truth.len());
    assert_eq!(m.annotations[0].label.as_deref(), Some("fhss"));
}
