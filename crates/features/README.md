# features

Turns `dsp` bursts into classifier inputs and wire detections (plan 4.2 / 4.3).
Metadata only (R1/R7): no IQ, no content.

## API

- `extract(&Burst, &HopStats) -> FeatureVec` — 17 `f32`s, layout version
  `FEATURE_VERSION = 1`, order in `idx` / `FEATURE_NAMES`:
  `log10_bandwidth_hz, log10_duration_s, snr_db, peak_dbfs, center_ghz, burst_rate_hz,
  duty_cycle, ibi_mean_ms, ibi_cv, hop_distinct_channels, hop_rate_hz, hop_span_mhz,
  hopping, dwell_ms, spectral_flatness, spectral_kurtosis, temporal_kurtosis`.
  Always finite.
- `tile_from_spectrogram(&Spectrogram) -> Tile` — 64 x 64 row-major (time x freq),
  `(dB - floor) / 40 dB` clamped to 0..1, box-averaged / nearest-stretched.
- `BaselineClassifier::classify(&FeatureVec) -> Classification` — documented rules:
  8-25 MHz and >= 5 ms -> `DroneVideo`; 15-25 MHz and < 5 ms -> `Wifi`; hopping and
  <= 2 MHz -> `DroneControl`; else `Unknown`. Placeholder for the ONNX model.
- `to_detection(&Burst, &HopStats, &Classification) -> rfn_types::Detection` —
  saturating conversions (0.1 dB units for power/SNR).
- `describe(&DetectedBurst, &BaselineClassifier) -> Described` — all of the above.

## Test

```
cargo test -p features
cargo clippy -p features --all-targets -- -D warnings
```

`tests/end_to_end.rs` runs the dsp pipeline on synthetic wideband-long (video-like),
wideband-short (Wi-Fi-like), narrow FHSS and fixed-channel scenes and checks classes,
bands and hop flags; proptests check features are finite and tiles normalised.

## TODO

- TODO(phase0/C2): `EmitterClassifier` trait + ONNX (ort) model using `Tile` + `FeatureVec`.
- TODO(phase1): feature normalisation statistics stored with the model card.
