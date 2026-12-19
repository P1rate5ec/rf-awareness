# rfn-sim

Scenario simulator and zero-hardware harness (plan section 4.6). It replaces the
ESP32 nodes and the SDR hub with simulated nodes that emit the same
`rfn_types::Event`s a real fleet would. Use it for demos, CI regression and for
driving fusion, alerts and the dashboard before any hardware exists.

Receive-only and metadata-only by construction: nothing here touches an SDR or a
radio (R4), RF emitters show up only as feature-level `Detection`s (R1), PTT radios
are activity windows only (R1/R6), and operator ID and operator position are always
wrapped in `PersonalInfo` (R5).

The same run also produces what the link-health function needs (plan 14): own-link
telemetry and GNSS status of friendly vehicles, the effect of positioned
interference sources, and ground truth to score a "likely cause" against. This is
a numeric model only: interference sources are numbers, nothing is transmitted and
no waveform is generated (R4, R11). Every model is described in [`MODELS.md`](MODELS.md).

## CLI

```sh
cargo run -p rfn-sim -- validate scenarios/two-drones.toml
cargo run -p rfn-sim -- run scenarios/two-drones.toml --fast --out events.jsonl
cargo run -p rfn-sim -- run scenarios/two-drones.toml --speed 4      # real time x4, JSON lines on stdout
cargo run -p rfn-sim -- run scenarios/link-health-demo.toml --fast --out events.jsonl --truth truth.jsonl
```

`run` options: `--fast` (fast-forward; otherwise one step per tokio interval tick of
`dt / speed`), `--out FILE` (default stdout), `--seed N`, `--duration-s S`,
`--include-personal-info` (keep operator fields in the output; synthetic data only),
`--truth FILE` (ground truth as JSON lines, one per simulated second:
`{"t_ms", "links": [LinkTruth], "gnss": [GnssTruth], "interferers": [InterfererTruth]}`).
A summary (event counts per kind and the SHA-256 of the event stream) goes to stderr.

Output is JSON lines, one event per line:
`{"node":"<32 hex>","ts":{"unix_ns":..,"quality":"Pps"},"event":{"RidObservation":{..}}}`.
Operator fields are written as `null` unless `--include-personal-info` is given.

## Scenario format

TOML; see the annotated files in `scenarios/`. Sections:

| Section | Contents |
|---|---|
| `[scenario]` | `name`, `duration_s`, `seed`; optional `dt_ms` (100), `start_unix_s` (2027-01-01), `health_interval_s` (30), `channel_stats_interval_s` (10), `rf_report_interval_s` (1), `link_report_interval_s` (1) |
| `[site]` | `name`, `origin = { lat, lon, alt_m }`, optional `propagation = { exponent, shadowing_sigma_db, shadowing_tau_s }` |
| `[[node]]` | `id` (32 hex), `position`, `sensors = { remote_id, sdr_bands = ["ism900","ism2400","ism5800","gnss_l1","uhf"], rid_sensitivity_dbm, sdr_noise_figure_db }`, `clock = { quality, offset_ms, drift_ppm, jumps = [{ at_s, step_ms }] }` |
| `[[drone]]` | `id`, `uas_id`, `remote_id`, `rid = { transport, rate_hz, eirp_dbm }`, `operator_id`, `operator_position`, `start_s`, `loop_path`, `power_off_at_end`, `waypoints = [{ position.., alt_m, speed_mps }]`, `rf = { control = { band, hopping, bandwidth_hz, hop_rate_hz, dwell_ms, center_hz, eirp_dbm }, video = { band, bandwidth_hz, center_hz, eirp_dbm } }` |
| `[[wifi_ap]]` | `id`, `position`, `channel`, `eirp_dbm`, `beacon_rate_hz`, `data_frames_per_s` (counters only) |
| `[[ptt_radio]]` | `id`, `position`, `freq_hz`, `bandwidth_hz`, `eirp_dbm`, `active = [{ start_s, end_s }]` (metadata only) |
| `[[interference]]` | `band`, `start_s`, `duration_s`, `delta_db`, optional `nodes` (fixed per-node floor rise; no position) |
| `[[interferer]]` | positioned interference source: `id`, `position`, `band`, `kind` (`wideband_noise`, `narrowband`, `swept`, `pulsed`, `co_channel_wifi`), `eirp_dbm`, `bandwidth_hz`, `center_hz` (band centre), `active = [{ start_s, end_s }]` (whole run when omitted); `swept`: `sweep_start_hz`, `sweep_end_hz`, `sweep_rate_hz_per_s`; `pulsed`: `pulse_period_ms` and `pulse_width_ms` or `duty_cycle`; `co_channel_wifi`: `occupancy` (0.5) |
| `[[gcs]]` | ground control station: `id`, `position`, `node_id` (32 hex; publisher of the vehicle's `LinkTelemetry` and `GnssStatus`) |
| `[[drone]]` friendly fields | `friendly = true`, `gcs = "<gcs id>"`, `gnss = { sats, cn0_dbhz }`, `antenna_fault = [{ start_s, end_s, loss_db, link }]` |
| `[[drone.link]]` | own link of a friendly drone: `kind` (`control`, `telemetry`, `video`), `band`, `bandwidth_hz`, `center_hz`, `hopping`, `hop_span_hz`, `vehicle_tx_dbm` (20), `gcs_tx_dbm` (20), `vehicle_antenna_gain_db` (2), `gcs_antenna_gain_db` (5), `packet_rate_hz` (50), `packet_airtime_ms`, `required_snr_db` (5; SNR for 90% packet success), `noise_figure_db` (6), `failsafe_windows` (3) |

A position is `{ lat, lon, alt_m }` or `{ east_m, north_m, alt_m }` relative to the
site origin. Unknown fields are rejected; validation reports every problem with a
path such as `drone[0].waypoints[2].speed_mps` or `interferer[1].pulse_period_ms`.

A friendly drone's `[[drone.link]]` describes the link as the vehicle's own radio
logs it; its `rf` profile (if any) is what sensor nodes detect. Set both when the
nodes should also see the friendly drone's emissions.

Shipped link-health scenarios: `link-health-demo.toml` (two friendly drones, one
unknown drone, four nodes, and a 15-minute timeline with one problem at a time:
co-channel Wi-Fi-like traffic, wideband noise, narrowband, swept, pulsed, GNSS L1,
antenna fault) and `link-range-only.toml` (control case: range and antenna effects
only, no interference source).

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
- Positioned interference sources: received power from geometry and the path
  model. Nodes that observe the band report `FloorRise` from the received band
  power and an `RfDetection` (`Noise`, `Wifi` or `JammerLike`) per source.
- Friendly links: per reporting window, signal at vehicle and GCS, thermal noise,
  in-channel interference per source and kind, SINR, packet success from a logistic
  curve, seeded packet loss -> `LinkTelemetry` from the GCS node id; `failsafe`
  after a run of lost windows. Range and `antenna_fault` degrade the same link
  without any interference term, so the cause classes can be told apart.
- GNSS: `GnssStatus` each second per friendly vehicle from a small receiver model
  (effective C/N0 under L1 interference, satellites dropping, loss of fix).
- The link-health side draws from its own seeded generator, so scenarios without
  the new tables give the same stream as before.
- Details, simplifications and checks: [`MODELS.md`](MODELS.md).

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

Link-health ground truth and seams (all for the current simulation time):

| Call | Returns |
|---|---|
| `sim.link_truth() -> Vec<LinkTruth>` | per friendly link: true dominant `rfn_types::LinkCause`, `dominant_source`, signal at both ends, noise, in-channel interference, SNR, SINR, antenna fault, shadowing, packet success with and without interference, per-source `SourceShare`s |
| `sim.gnss_truth() -> Vec<GnssTruth>` | per friendly vehicle: L1 interference power, C/N0 loss, cause (`GnssDegradation` or `None`), last status |
| `sim.interferer_truth() -> Vec<InterfererTruth>` | every `[[interferer]]`: kind, band, position (lat/lon and local metres), EIRP, current centre frequency, `active` |
| `sim.interference_dbm_at(band, east_m, north_m, alt_m) -> f64` | time-averaged in-band power from all active sources at a point (0 dBi); `NO_INTERFERENCE_DBM` (-200) when none |
| `sim.interference_grid(band, &GridSpec) -> InterferenceGrid` | the same over a grid, row-major south to north, with corners in lat/lon (matches the dashboard field API) |
| `sim.set_path_model(Box<dyn PathModel>)`, `sim.path_model()` | swap the propagation model (default `LogDistance`); used for every path |
| `sim.set_gnss_model(vehicle, Box<dyn GnssReceiverModel>)` | swap the GNSS receiver model of one friendly vehicle |
| `sim.gcs_node_ids()`, `sim.origin()` | GCS publisher ids; site origin |

## Tests

```sh
cargo test -p rfn-sim
cargo clippy -p rfn-sim --all-targets -- -D warnings
```

Covers determinism (same seed -> same SHA-256, manual stepping == `run`), ~1 Hz
Remote ID in range and none at 30 km, RF-only drone, the quiet baseline, GNSS floor
rise timing and threshold, clock drift/jumps, validation messages, JSONL redaction
and round trip, payload size under `MAX_PAYLOAD`, and the CLI.
`tests/link_health.rs` covers the link-health side: determinism of the new
scenarios, unchanged stream hashes of the earlier scenarios, each interference
kind degrading only links in its band, hit shares, truth labels against the demo
timeline, field ranges of `LinkTelemetry` and `GnssStatus`, node reports inside
the timeline windows only, the range-only control case, failsafe, the
interference map, both model seams, and validation messages.

## TODO

- TODO(phase0 wk3): encode observations through `rid-codec` into BLE / Wi-Fi frames;
  bus sink that signs envelopes per node and publishes over Zenoh (integrator).
- TODO(phase0 wk3): Wi-Fi Remote ID beacons counted in `ChannelStats`.
- TODO(phase0 wk4): synthetic IQ per node per band; SigMF replay.
- TODO(phase0 wk5): SDR detections of background Wi-Fi (class `Wifi`).
- TODO(phase0 wk12): `demo` subcommand.
- TODO(phase1): controller uplink as a separate emitter at the operator position;
  terrain / building attenuation; node outages and dropped events.
- Link health: fading inside a reporting window, antenna patterns, adaptive
  hopping and retransmission, other drones' links as co-channel sources, and a
  position for the fixed `[[interference]]` delta are not modelled (see `MODELS.md`).
