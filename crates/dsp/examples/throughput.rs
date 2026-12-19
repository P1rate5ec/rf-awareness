//! Throughput of the full pipeline on a synthetic 2.4 MS/s stream (RTL-SDR rate).
//!
//! Run with: `cargo run -p dsp --release --example throughput [seconds] [rate_sps]`
//! Real time on one core means the "x real time" figure is > 1.

use std::time::Instant;

use dsp::synth::Scene;
use dsp::{IqBlock, PipelineConfig, PipelineOutput, SpectrumPipeline};

fn main() {
    let mut args = std::env::args().skip(1);
    let seconds: f64 = args.next().and_then(|a| a.parse().ok()).unwrap_or(10.0);
    let fs: f64 = args.next().and_then(|a| a.parse().ok()).unwrap_or(2.4e6);

    // One second of noise + FHSS-like bursts + a wideband burst, replayed `seconds`
    // times with advancing timestamps (synthesis is not part of the timing).
    let mut scene = Scene::new(fs, fs as usize, -60.0, 1);
    let chans: Vec<f64> = (0..8).map(|i| (i as f64 - 3.5) * fs / 10.0).collect();
    scene.add_fhss(0.05, 150, 0.003, 0.003, &chans, 50e3, 12.5e3, 12.0);
    let (a, l) = (scene.at(0.5), scene.at(0.02));
    scene.add_ofdm(a, l, 0.0, fs * 0.6, 10.0);
    let samples = scene.into_samples();
    let block_len = 65_536;
    let blocks = IqBlock::chunked(915_000_000, fs, 0, &samples, block_len);

    let mut p = SpectrumPipeline::new(PipelineConfig::default());
    let mut totals = PipelineOutput::default();
    let reps = seconds.ceil() as u64;
    let start = Instant::now();
    let mut processed = 0usize;
    for r in 0..reps {
        for b in &blocks {
            let mut b = b.clone();
            b.t0_ns += r * 1_000_000_000;
            processed += b.samples.len();
            let o = p.process(&b);
            totals.bursts.extend(o.bursts);
            totals.floor_rises.extend(o.floor_rises);
            totals.waterfall.extend(o.waterfall);
        }
    }
    let el = start.elapsed().as_secs_f64();
    let signal_s = processed as f64 / fs;
    println!("rate            : {:.2} MS/s", fs / 1e6);
    println!("processed       : {processed} samples ({signal_s:.1} s of signal) in {el:.3} s");
    println!(
        "throughput      : {:.2} MS/s  ({:.1}x real time on one core)",
        processed as f64 / el / 1e6,
        signal_s / el
    );
    println!(
        "bursts          : {} (hopping: {})",
        totals.bursts.len(),
        totals.bursts.iter().filter(|d| d.hop.hopping).count()
    );
    println!("waterfall rows  : {}", totals.waterfall.len());
    println!("floor-rise edges: {}", totals.floor_rises.len());
}
