# mod-rf

Simulation platform module kind **`rf-awareness`**: the RF awareness product running
end to end inside the simulation platform (docs/sim-platform.md), with simulated
friendly and unknown drones, simulated receive-only sensor nodes, software-only
interference, detection, alerts and link-health scoring.

Simulation only. Nothing is radiated: interference sources are numbers in a model
(R4, R11), and only receiver-side quantities are computed. Operator ID and operator
position (personal information, R5) never appear in a frame, an artifact or a log
line.

```rust
let mut reg = simkit::Registry::new();
mod_rf::register(&mut reg);            // registers the kind "rf-awareness"
```

## Pipeline (per step)

1. `rfn_sim::Simulator`, built from an rfn-sim scenario file, emits the events a node
   fleet and a ground control station would publish.
2. Each event is sealed in a signed envelope (`rfn-envelope`, Ed25519) with the
   publishing node's key, encoded, decoded and verified on the "server" side, then
   checked against the per-node replay window. Keys are derived from the module seed
   and the node id. **The bus is in-process and deterministic: no Zenoh, no network,
   no threads.** The real system uses `crates/bus`.
3. Verified events feed `fusion` (tracks), `alerts` (rules) and `link-health` (scores,
   episodes, likely cause with a confidence below 1).
4. `report` renders the link-health report; the likely cause is evaluated against the
   simulator's own truth, collected once per simulated second.

## Settings

| Setting | Default | Meaning |
|---|---|---|
| `scenario` | required | rfn-sim scenario file, relative to the platform scenario file. |
| `propagation` | `"log-distance"` | `"log-distance"`: rfn-sim's own site model. `"terrain"`: free space plus ITU-R P.526 Bullington diffraction over the terrain profile. `"itm"`: Longley-Rice ITM point-to-point where it is valid (path of 1 km or more, antenna heights 0.5 m to 3000 m, 20 MHz to 20 GHz), P.526 diffraction elsewhere. The terrain models read `sim_services::TerrainService` (list a terrain module before this one); without it they run over flat ground and the panel says so. |
| `clock` | `"platform"` | `"platform"`: event timestamps start at the platform's `sim.start_utc`. `"scenario"`: at the rfn-sim scenario's own `start_unix_s`, which gives the same event stream, byte for byte, as the `rfn-sim` command-line tool. |
| `sign_every` | `1` | Seal and verify one event in N. The others are delivered unsigned and counted as `envelopes_unsigned`, with a warning row in the panel. For unoptimised builds only: Ed25519 takes about 7 ms per event there (see "Speed"). |
| `tamper_every` | `0` (off) | Demonstration fault: flip one bit in one envelope in N after signing. The verifier rejects it and its event is dropped. |
| `replay_every` | `0` (off) | Demonstration fault: deliver one envelope in N twice. The replay window rejects the copy. |
| `alerts` | built-in rules | Path to an `alerts::AlertConfig` TOML file, relative to the platform scenario file. |
| `zone_half_size_m` | `400` | Half side of the square zone around the site origin used by the built-in `drone_in_zone` rule. `0` removes the rule. |
| `link_health` | defaults | Table deserialised into `link_health::Config` (every field optional), for example `link_health = { attribution = { narrow_bw_hz = 4e6 } }`. `ground_station` defaults to the first `[[gcs]]`. |
| `field_cells` | `60` | Rows and columns of the heatmap grids (4 to 200). |
| `field_margin_m` | `300` | Margin of the grids around everything that has a position (at least 50 m). |
| `field_period_s` | `5` | Minimum simulated time between checks whether a heatmap must be recomputed. |
| `coverage` | `true` | Publish the detection-coverage field. |
| `events_artifact` | `false` | Keep every event and offer `events.jsonl` (operator fields written as `null`). |
| `follow_vehicle` | none | Table rfn-sim drone id -> vehicle id of a `vehicles` module (`crates/mod-world`) listed before this one, e.g. `follow_vehicle = { f1 = "survey" }`. That drone then takes position, velocity and power state from the vehicle every step instead of flying its own waypoints, so the vehicle, the RF drone, its Remote ID, its links and its fused track share one trajectory. A vehicle without a valid position (or disarmed) makes its drone silent. Unknown drone or vehicle ids, or no vehicles module, stop the build with an error. The drone entity gets `follows_vehicle` and the pipeline panel a "Drone motion" row. Without this setting nothing changes. Example: `scenarios/platform/rf-vehicles.toml`. |

Unknown settings are rejected with the module name and the offending key.

Full example:

```toml
[sim]
id = "rf-awareness"
title = "RF awareness: link-health demo (Ajax)"
duration_s = 900
dt_ms = 100
frame_ms = 1000
seed = 2027
start_utc = "2027-01-15T14:00:00Z"
origin = { lat = 43.85, lon = -79.03, zoom = 15.0 }

[[module]]
kind = "rf-awareness"
name = "rf"
scenario = "../link-health-demo.toml"
propagation = "log-distance"      # or "terrain" / "itm" after a terrain module
clock = "platform"
sign_every = 1
tamper_every = 0
replay_every = 0
# alerts = "alert-rules.toml"
zone_half_size_m = 400
link_health = { episode = { smoothing_tau_s = 3.0 } }
field_cells = 60
field_margin_m = 300
field_period_s = 5
coverage = true
events_artifact = false
```

The module steps rfn-sim at the rfn-sim scenario's own `dt_ms`, up to the platform
time. When the rfn-sim scenario is shorter than the platform run, the last state is
held and the panel says so.

Built-in alert rules: `drone-without-remote-id` (high), `floor-rise` on 900 MHz,
2.4 GHz and 5.8 GHz from 6 dB (medium), `gnss-floor-rise` on L1 from 6 dB (high),
`node-offline` after 120 s (medium), and `site-zone` (`drone_in_zone`, Remote ID
tracks only). A zone alert for a drone of the operator's own fleet (a friendly
vehicle's UAS ID) is not raised; the panel counts these.

## What it puts in the frame

Ids are prefixed with the module instance name (`rf` below).

- **Entities.** `node` (`rf/node-<name>`, status from health reports), `gcs`
  (`rf/<gcs id>`), `drone` (`rf/<drone id>`: the **true** position from the simulator,
  props `truth: true`, `friendly`, `remote_id`, `speed_mps`, `heading_deg`, and GNSS
  health for friendly vehicles), `track` (`rf/trk-<n>`: fused tracks as a viewer may
  see them, props `track_kind`, `lifecycle`, `non_cooperative`, `nodes`, `uas_id` when
  broadcast; operator information is withheld), `interferer` (`rf/src-<id>`, status
  `off` when inactive, props `kind`, `band`, marked as a software-only model).
- **Links.** One per friendly vehicle link from its ground station
  (`rf/<vehicle>/<control|video|telemetry>`) with metrics `rssi_dbm`, `snr_db`,
  `lq_pct`, `score`, `distance_m` and props `state`, `cause` (snake case),
  `confidence`, `truth_cause`. One `gnss` pseudo-link per friendly vehicle
  (`rf/<vehicle>/gnss`, from and to the vehicle) with `cn0_dbhz`, `sats_used`, `hdop`,
  `score`.
- **Series.** `<link id>/score`, `/snr_db`, `/lq_pct`; `rf/<vehicle>/gnss/score`,
  `/cn0_dbhz`; `rf/tracks`, `rf/alerts`.
- **Events** (only when something changes): `track` (confirmed, dropped), `detection`
  (possible drone without Remote ID; first report of an interference-like or
  noise-like emitter per band), `floor_rise` (onset per node and band), `alert`,
  `episode` (start and end, with the likely cause and confidence), `link_state`,
  `cause` (the live likely cause changed), `envelope` (rejections, at most one line
  per 10 s).
- **Panels.** Pipeline (events, envelopes, tracks, alerts, propagation model, terrain
  source, bus), link health per subject, and likely cause against simulation truth.
- **Fields.** `rf/interference/<band>` in dBm at 60 m above ground for every band that
  has a source, recomputed when that band's set of active sources changes; and
  `rf/coverage`: predicted power at the best-placed node from a 20 dBm, 2.44 GHz
  emitter at 60 m above ground (median path loss, no shadowing, 0 dBi).
- **Counters.** `events_in`, `envelopes_verified`, `envelopes_rejected`, `tracks`,
  `alerts` (and `envelopes_unsigned` when `sign_every` is above 1).

**Artifacts:** `report.html`, `report.json` (`rfn-link-health-report/v1`),
`evaluation.json` (confusion matrix in seconds and accuracy of the likely cause against
truth), and `events.jsonl` when `events_artifact = true`.

## Scenario files

- `scenarios/platform/rf-awareness.toml`: the 15-minute Ajax link-health demo.
- `scenarios/platform/rf-range-only.toml`: the control case with no interference
  source.

## Measured results (default `link_health::Config`, seed as shipped)

Link-health demo, 5388 s of link time evaluated: time-weighted accuracy **0.929**;
over time that is truly degraded **0.449**. Confusion in seconds (rows: truth,
columns: likely cause):

| truth \ likely | none | not determined | range/antenna | wideband | narrowband | GNSS |
|---|---|---|---|---|---|---|
| none | 4734 | 2 | 17 | 25 | 2 | 4 |
| range or antenna | 1 | 0 | 101 | 0 | 0 | 0 |
| co-channel traffic | 1 | 59 | 0 | 0 | 0 | 0 |
| wideband noise | 5 | 0 | 0 | 52 | 0 | 0 |
| narrowband | 2 | 0 | 0 | 58 | 0 | 0 |
| swept | 70 | 0 | 0 | 0 | 49 | 0 |
| pulsed | 13 | 0 | 0 | 73 | 0 | 0 |
| GNSS interference | 2 | 0 | 0 | 0 | 0 | 118 |

What this says: range or antenna, wideband noise and GNSS interference are found
(recall 0.99, 0.91, 0.98). Co-channel traffic at 5.8 GHz is reported as "not
determined". The 3 MHz narrowband source is called wideband noise (the default
"narrow" limit is 2 MHz). The swept source is called narrowband or missed. The pulsed
source is called wideband noise, with pulsed as the runner-up. `link-health` was not
changed to fit the simulator. One exposed setting moves one class:
`link_health = { attribution = { narrow_bw_hz = 4e6 } }` gives 0.940 and 0.545 (the
narrowband source is then named correctly); the shipped scenario keeps the defaults.

Control case: 0.979 and 0.972; every episode is attributed to range or antenna.

## Known limits

- **Unknown drone flagged late.** `fusion` matches an RF-only emitter to any Remote ID
  track that is active at the same time inside the same node coverage, whatever the
  band. In the demo the unknown 900 MHz drone is therefore weakly matched to a friendly
  drone while it crosses the site and is flagged "possible drone without Remote ID"
  only at 489 s, when its detections stop. For the same reason the friendly 2.4 GHz
  control emitter is flagged once at 596 s, when the pulsed source hides it from the
  nodes. Both come from `fusion::Fusion::correlate`; this crate does not change them.
- The terrain models take the simulator's "up" coordinate as height above local
  ground. `"terrain"` and `"itm"` are free-space based, so they give less loss than the
  demo site's log-distance exponent of 2.6: fewer degradations than with the default
  model, and the stream differs from rfn-sim's pinned hashes.
- ITM and P.526 meet at 1 km without blending, so the loss can step there.
- The GNSS pseudo-link has the same entity at both ends.
- Track altitude on the map uses the terrain under the track plus the broadcast height
  above the site origin.

## Speed

Ed25519 dominates: the demo has 19 599 events. In a release build the whole
15-minute scenario with every event signed runs in a few seconds. In an unoptimised
build signing and verifying takes about 7 ms per event (about 145 s for the demo), which
is slower than a 10x playback. Either build `sim` in release, or add
`[profile.dev.package.curve25519-dalek] opt-level = 3` (and the same for
`ed25519-dalek` and `sha2`) to the workspace manifest, or set `sign_every`. The tests
set `sign_every = 50` in memory on the shipped scenario files and sign every event in
the fault-injection test; `shipped_demo_with_every_event_signed` (ignored by default)
runs the file as shipped.

## Tests

```sh
cargo test -p mod-rf
cargo test -p mod-rf --release -- --ignored --nocapture   # every event signed
cargo clippy -p mod-rf --all-targets -- -D warnings
```

Whole-scenario tests build a `simkit::Engine` from the scenario files: no error, no
non-finite number, expected entities, links, panels, series, fields, counters and
events, two runs byte-identical (frames, artifacts, fields), the evaluation floors
with the confusion matrix printed, fault injection, terrain and ITM propagation with a
test-only terrain provider, clear errors for bad settings, and no operator
information anywhere. Models: [`MODELS.md`](MODELS.md).
