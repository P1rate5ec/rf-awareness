# dsp

Receive-only SDR spectrum pipeline for the hub (plan section 4.2). IQ blocks in,
metadata out: PSDs, waterfall rows, spectral peaks, bursts, hop statistics and
noise-floor-rise edges. No demodulation (R1), no transmit path (R4); `synth` builds test
IQ in memory only.

## API

| Item | What it does |
|---|---|
| `IqBlock { center_hz, sample_rate, t0_ns, samples }` | Input block (same shape as `sdr-source`'s; to be unified). |
| `WindowKind` | Hann, Blackman-Harris, Rect. |
| `SpectrumAnalyzer` | Windowed FFT (rustfft) -> fft-shifted power in dBFS (tone of amplitude 1 = 0 dBFS). |
| `Stft`, `Welch`, `welch_psd_db`, `Psd` | Streaming STFT across blocks, Welch PSD averaging. |
| `spectrum::{fftshift, ifftshift}`, `FreqAxis` | Shift helpers, bin <-> Hz, band bin ranges. |
| `WaterfallDecimator`, `WaterfallRow::to_u8` | Time/frequency decimated rows for the `psd` stream. |
| `NoiseFloorTracker` | Per-bin floor: percentile over a 30 s snapshot history + slow EMA baseline. |
| `FloorRiseDetector` | Per-band floor rise > X dB for > T ms -> `FloorRiseEdge::{Onset, Ended}(rfn_types::FloorRise)`. |
| `CaCfar` | CA-CFAR over bins (guard/train cells, `min(local, floor)` reference) -> `SpectralPeak`s. |
| `BurstSegmenter` | Time segmentation of channel energy with on/off hysteresis, min frames, min SNR -> `Burst` (start/end, centre, 99 % bandwidth, peak dBFS, SNR, profile). |
| `HopEstimator`, `hop::estimate` | Family (similar bw/duration) stats over a window: distinct channels, dwell, hop rate, burst rate, duty, IBI, hopping yes/no. |
| `SpectrogramHistory`, `Spectrogram` | Recent short frames and per-burst patches (power only). |
| `SpectrumPipeline` / `PipelineConfig` | Wires it all: `process(&IqBlock) -> PipelineOutput { psd, waterfall, bursts: Vec<DetectedBurst>, floor_rises }`, `flush()`. |
| `band_of(hz)` | Absolute frequency -> `rfn_types::Band`. |
| `synth` | Deterministic test signals: noise, tones, OFDM-like, CP-FSK, FHSS, noise rise. |

Floor estimation in the pipeline: each 250 ms the 10th percentile of the short frames
per bin (bias-corrected to mean noise by a one-off calibration on synthetic noise) is
pushed into the tracker, whose floor is the running median over 30 s. Bins inside open
bursts are masked so long signals do not become floor. Retune resets everything; a
timestamp gap closes open bursts and keeps the floor.

## Measured (synthetic, this machine, release)

- Throughput: ~57 MS/s on one core with default config (~24x real time at 2.4 MS/s);
  ~68 MS/s (3.4x real time) at 20 MS/s.
- MSK bursts (2 ms) at 4/6/8/10/12 dB SNR (over Carson bw): Pd 0.985/1/1/1/1, 0 false
  bursts; 120 s of noise at 2.4 MS/s and 20 s at 25 MS/s: 0 false bursts, 0 CFAR peaks.

## Test

```
cargo test -p dsp
cargo clippy -p dsp --all-targets -- -D warnings
cargo run -p dsp --release --example throughput [seconds] [rate_sps]
```

Unit tests per module; `tests/pipeline.rs` (end-to-end on synthetic scenes: false
alarms, tone accuracy within a bin, Pd >= 0.95 at 10 dB, wideband OFDM, hopping vs
fixed, floor rise only on a real rise, retune); `tests/props.rs` (proptest).

## TODO

- TODO(phase1): per-tuning floor/baseline state for a sweep scheduler; RTL DC-spike
  handling defaults; dBm calibration.
- TODO(phase1): hop estimator sequence-regularity check (several fixed emitters with
  similar bursts can look like one hopper).
- TODO(phase2): multi-core split / decimation for > 20 MS/s; benchmark on Pi 5.
