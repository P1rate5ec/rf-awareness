# rfn-sim

Scenario simulator and zero-hardware harness (plan section 4.6). It replaces the
ESP32 nodes and the SDR hub with simulated nodes that emit the same
`rfn_types::Event`s a real fleet would. Use it for demos, CI regression and for
driving fusion, alerts and the dashboard before any hardware exists.

Receive-only and metadata-only by construction: nothing here touches an SDR or a
radio (R4), RF emitters show up only as feature-level `Detection`s (R1), PTT radios
are activity windows only (R1/R6), and operator ID and operator position are always
wrapped in `PersonalInfo` (R5).

## CLI

```sh
cargo run -p rfn-sim -- validate scenarios/two-drones.toml
cargo run -p rfn-sim -- run scenarios/two-drones.toml --fast --out events.jsonl
cargo run -p rfn-sim -- run scenarios/two-drones.toml --speed 4      # real time x4, JSON lines on stdout
```

`run` options: `--fast` (fast-forward; otherwise one step per tokio interval tick of
`dt / speed`), `--out FILE` (default stdout), `--seed N`, `--duration-s S`,
`--include-personal-info` (keep operator fields in the output; synthetic data only).
A summary (event counts per kind and the SHA-256 of the event stream) goes to stderr.

Output is JSON lines, one event per line:
`{"node":"<32 hex>","ts":{"unix_ns":..,"quality":"Pps"},"event":{"RidObservation":{..}}}`.
Operator fields are written as `null` unless `--include-personal-info` is given.

## Scenario format

TOML; see the annotated files in `scenarios/`. Sections:

| Section | Contents |
|---|---|
| `[scenario]` | `name`, `duration_s`, `seed`; optional `dt_ms` (100), `start_unix_s` (2027-01-01), `health_interval_s` (30), `channel_stats_interval_s` (10), `rf_report_interval_s` (1) |
| `[site]` | `name`, `origin = { lat, lon, alt_m }`, optional `propagation = { exponent, shadowing_sigma_db, shadowing_tau_s }` |
| `[[node]]` | `id` (32 hex), `position`, `sensors = { remote_id, sdr_bands = ["ism900","ism2400","ism5800","gnss_l1","uhf"], rid_sensitivity_dbm, sdr_noise_figure_db }`, `clock = { quality, offset_ms, drift_ppm, jumps = [{ at_s, step_ms }] }` |
| `[[drone]]` | `id`, `uas_id`, `remote_id`, `rid = { transport, rate_hz, eirp_dbm }`, `operator_id`, `operator_position`, `start_s`, `loop_path`, `power_off_at_end`, `waypoints = [{ position.., alt_m, speed_mps }]`, `rf = { control = { band, hopping, bandwidth_hz, hop_rate_hz, dwell_ms, center_hz, eirp_dbm }, video = { band, bandwidth_hz, center_hz, eirp_dbm } }` |
| `[[wifi_ap]]` | `id`, `position`, `channel`, `eirp_dbm`, `beacon_rate_hz`, `data_frames_per_s` (counters only) |
| `[[ptt_radio]]` | `id`, `position`, `freq_hz`, `bandwidth_hz`, `eirp_dbm`, `active = [{ start_s, end_s }]` (metadata only) |
| `[[interference]]` | `band`, `start_s`, `duration_s`, `delta_db`, optional `nodes` |

A position is `{ lat, lon, alt_m }` or `{ east_m, north_m, alt_m }` relative to the
site origin. Unknown fields are rejected; validation reports every problem with a
path such as `drone[0].waypoints[2].speed_mps`.

## Model

- Fixed integer-millisecond steps; one seeded xoshiro256** RNG consumed in a fixed
  order, so the same scenario and seed give a byte-identical stream.
- Drones fly piecewise-linear paths (optional loop, take-off time, power-off at end).
- Link budget: `EIRP - (FSPL(1 m) + 10 n log10 d) - shadowing`, with AR(1)
  time-correlated log-normal shadowing per (node, emitter) link. Noise floor
  `-174 + 10 log10 B + NF + interference rise`.
- Detection probability: logistic in link margin (50% at 0 dB, ~98% at +6 dB,
  zero below -8 dB so out-of-range nodes stay silent).
- Remote ID: one broadcast per `1/rate_hz` (+/-20 ms jitter) with 1.5 m GNSS noise,
  received independently per node -> `RidObservation`.
- SDR: one `Detection` per emitter per node per `rf_report_interval_s`
  (control link, video link, PTT activity).
- ESP32 counters: `ChannelStats` for channels 1/6/11 from background APs.
- `FloorRise` 2 s after an interference onset of >= 6 dB, then every 5 s while it lasts.
- `Health` every 30 s per node, from t = 0.
- Per-node timestamps include configured offset, drift (ppm) and clock steps.

## Library API

```rust
let sc = rfn_sim::Scenario::load("scenarios/two-drones.toml")?;   // parse + validate
let mut sim = rfn_sim::Simulator::new(&sc)?;
let mut sink = rfn_sim::VecSink::default();                       // or JsonlSink, StatsSink, your own
while sim.step(&mut sink) {}                                      // or sim.run(&mut sink)
let hash = sink.stream_hash();
```

`trait EventSink { fn emit(&mut self, node: NodeId, ts: Timestamp, ev: Event); }`.
Provided sinks: `VecSink`, `JsonlSink<W>` (redacts personal info by default),
`StatsSink<S>` (counts + hash, forwards), `StreamHasher`. `read_jsonl` reads a file
back. `Simulator::drone_truth()` gives ground-truth drone positions for regression tests.

## Tests

```sh
cargo test -p rfn-sim
cargo clippy -p rfn-sim --all-targets -- -D warnings
```

Covers determinism (same seed -> same SHA-256, manual stepping == `run`), ~1 Hz
Remote ID in range and none at 30 km, RF-only drone, the quiet baseline, GNSS floor
rise timing and threshold, clock drift/jumps, validation messages, JSONL redaction
and round trip, payload size under `MAX_PAYLOAD`, and the CLI.

## TODO

- TODO(phase0 wk3): encode observations through `rid-codec` into BLE / Wi-Fi frames;
  bus sink that signs envelopes per node and publishes over Zenoh (integrator).
- TODO(phase0 wk3): Wi-Fi Remote ID beacons counted in `ChannelStats`.
- TODO(phase0 wk4): synthetic IQ per node per band; SigMF replay.
- TODO(phase0 wk5): SDR detections of background Wi-Fi (class `Wifi`).
- TODO(phase0 wk12): `demo` subcommand.
- TODO(phase1): controller uplink as a separate emitter at the operator position;
  terrain / building attenuation; node outages and dropped events.
