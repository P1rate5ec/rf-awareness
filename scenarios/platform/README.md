# Platform scenarios

Scenario files for the simulation platform (`docs/sim-platform.md`). Each file picks the
modules that run and gives them their settings. The `sim` binary (`crates/sim`) runs
them, serves the dashboard and exports replays.

Simulation only. Nothing is transmitted. An "interference source" is a number in a model.

## Run, serve, export

Build once in release mode. The debug build works, but heavy scenarios step many times
slower in it, and seeking in the dashboard waits for those steps.

```sh
cargo build --release -p sim          # the binary is target/release/sim

sim list                              # module kinds in this build, scenarios in this directory
sim validate scenarios/platform/clock-demo.toml

# Run as fast as possible and write the results.
sim run scenarios/platform/clock-demo.toml --out out/clock [--until 60] [--field-every 30]

# Serve the dashboard at http://127.0.0.1:8787/
sim serve [--scenario scenarios/platform/rf-awareness.toml]

# One HTML file that replays the run from disk, with no server and no network.
sim export scenarios/platform/clock-demo.toml --html clock.html [--until 60] [--max-frames 600]
```

Options shared by the commands:

| Option | Meaning |
|---|---|
| `--scenarios DIR` | Directory with scenario files (`list`, `serve`). Default `scenarios/platform`, relative to where `sim` is started. |
| `--cache DIR` | Directory with downloaded data such as terrain tiles. Default: `$SIM_CACHE`, else `~/.cache/dronefare-sim` when it exists, else none. Modules read from it and never download. |
| `--web DIR` | Take the dashboard from a directory instead of the copy compiled into the binary (`serve`, `export`). For work on `web/`. |
| `--bind ADDR` | Where `serve` listens. Default `127.0.0.1:8787`. There is no login, so keep it on localhost unless you mean to share it. When bound to localhost, requests addressed to any other host name are refused. |

### What `sim run` writes

| File | Content |
|---|---|
| `frames.jsonl` | First line the `meta` object, then one frame per line (the frame contract). Two runs of one scenario give the same bytes. |
| `meta.json` | The `meta` object. |
| `fields/<id>.json` | Every field a module announced, as it was at the end of the run. `/` in the id becomes `_`. With `--field-every N`, earlier snapshots are written as `<id>.t<ms>.json`. |
| module artifacts | For example `report.html` and `report.json` from the link-health report. |
| `summary.json` | Frame count, simulated time, wall time, events per kind, counters of the last frame. Wall time is the only value that differs between runs. |

`frames.jsonl` can be opened in the dashboard with "Open replay…".

### What `sim serve` does

It implements the API table in `docs/sim-platform.md`. Details worth knowing:

- **Pacing.** A frame is sent every `frame_ms / speed` real milliseconds. If a scenario
  steps slower than that, it runs behind real time. It does not catch up in a burst.
- **Seek** (`{"action": "seek", "value": <simulated ms>}`). The engine cannot run
  backwards. Seeking back rebuilds the engine from the same scenario and steps to the
  target without pacing. The run is deterministic, so this gives the same frames again.
  Seeking forward steps on from the current time. The dashboard then gets the last 600
  frames up to the target, so charts and trails are rebuilt. The time lands on the last
  frame at or before the target.
- **Recording.** The last 20,000 frames (at most 256 MiB of JSON) are kept for
  `GET /api/sim/frames`, for clients that connect late and for seeking.
- **A client that connects late** gets `meta`, then up to 600 recorded frames ending
  with the current one, then live frames.
- **Load** (`{"action": "load", "value": "<scenario id>"}`) takes an id from
  `meta.scenarios`, never a path. The list is read from the scenarios directory each
  time, so a new file appears without a restart. `clock-demo` is always listed: it is
  compiled into the binary.
- **Restart** starts the current scenario again. **Play** on a finished run does the same.
- **Report.** `GET /api/sim/report` and `/api/sim/report.json` return the first module
  artifact named `report.html` or `report.json`, for the run so far. With no such
  module the answer is 404 with `{"error": "..."}`.
- **Build tab.** `GET /api/build/catalog` is the `drone-build` catalogue plus
  `default_selection` (the reference build). `POST /api/build/evaluate` takes
  `{selection, conditions}`: `selection` is a `drone_build::BuildSelection`, `conditions`
  holds `drone_build::Conditions` fields plus `payload_g` (extra mass in grams). The
  answer has `valid`, `warnings`, `metrics` (flat, with unit suffixes), `metric_order`,
  `radio_ranges`, `mass_breakdown_g`, `power_curve`, `vehicle` and `full_report`.

### What `sim export` writes

One HTML file: the dashboard, MapLibre, the land outline, the frames, the fields and the
report (when a module wrote one), following the recipe in `web/README.md`. To keep it
small:

- `--max-frames N` (default 2000, `0` for all) keeps every k-th frame and always the
  last one. Events of dropped frames move to the next kept frame, so the event log is
  complete.
- Numbers in frames are cut to 9 significant digits and in fields to 6. A latitude keeps
  about a centimetre. Use `sim run` when you need the exact values.

The dashboard itself is about 1.9 MB of the file; the rest is frames. The file asks for
nothing when it opens, except one probe of the optional OpenStreetMap tile server (add
`?offline` to the address to skip it).

## Scenario file format

TOML. One `[sim]` table and one `[[module]]` table per module, in the order they run.
A module that uses a service (terrain, vehicle positions) must come after the module
that provides it.

```toml
[sim]
id = "clock-demo"                    # short id, unique in the directory; used by `load`
title = "Clock demo"
description = "Shown under the title in the dashboard."
duration_s = 240                     # simulated seconds
dt_ms = 100                          # simulation step (default 100)
frame_ms = 500                       # one frame per this much simulated time; a multiple of dt_ms (default 1000)
seed = 7                             # every random stream derives from this (default 1)
start_utc = "2027-01-15T14:00:00Z"   # simulated start time (this is the default)
origin = { lat = 43.85, lon = -79.03, zoom = 13.5 }   # where the map opens
speed = 4.0                          # simulated seconds per real second when served (default 10)

[[module]]
kind = "clock-demo"                  # a kind from `sim list`
name = "clock"                       # instance name, unique in the file (default: the kind)
enabled = true                       # false skips the module (default true)
# Every other key is a setting of that kind. Unknown keys are an error.
radius_m = 600.0
```

Unknown keys in `[sim]` are refused. Relative paths in module settings are resolved
from the directory of the scenario file. `sim validate FILE` loads the file, builds
every module and reports the first problem.

Settings of each kind are documented with full examples in the crate that provides it:

| Kinds | Documented in |
|---|---|
| `clock-demo` | this file, below |
| `rf-awareness` | `crates/mod-rf/README.md` |
| `hf-link`, `lora-network`, `gnss`, `satcom`, `deep-space`, `net-transfer`, `p2p-link` | `crates/mod-signals/README.md` |
| `terrain`, `vehicles`, `build-check` | `crates/mod-world/README.md` |

### `clock-demo` settings

A hub and a few points that circle it. Geometry only: ranges, bearings and the light
travel time over a range. There is no radio model in it.

| Setting | Default | Meaning |
|---|---|---|
| `center` | `sim.origin` | `{ lat, lon }` of the hub. |
| `count` | `3` | Number of moving points, 1 to 12. |
| `radius_m` | `600.0` | Radius of the first circle. Each further point is 35 % farther out. |
| `period_s` | `90.0` | Lap time of the first point. Each further point is 30 % slower. |
| `ground_alt_m` | `90.0` | Hub altitude above mean sea level. |
| `height_agl_m` | `60.0` | Height of the points above the hub. |
| `warn_range_m` | `1200.0` | The link between points 1 and 2 turns "warn" beyond this range. |
| `field_every_s` | `5.0` | How often the distance field is recomputed, in simulated seconds. |

The scenario seed only chooses where on its circle each point starts.

## How to add a module kind

`crates/sim/src/clock_demo.rs` is the template: about 400 lines that use every part of
the frame (entities, links, a panel, series, a field, events, counters).

1. **Choose a home and a kind name.** A kind goes into the module crate it belongs to
   (`crates/mod-rf`, `crates/mod-signals`, `crates/mod-world`) or into a new crate with
   a `pub fn register(reg: &mut simkit::Registry)`. The kind name is kebab-case. The
   models themselves live in a library crate that does not depend on `simkit`.
2. **Write the settings.** A serde struct with `#[serde(deny_unknown_fields, default)]`.
   In the factory `fn(name, settings: &toml::Table, ctx: &mut BuildCtx) -> Result<Box<dyn Module>, SimError>`,
   deserialise the table, check ranges, and return `SimError::module(name, ...)` with a
   clear message when something is wrong. Take the seed from `ctx.seed_for(name)`.
3. **Implement `simkit::Module`.** `step` is called every `dt_ms`. Time comes from
   `ctx.time` only. `ctx.frame` is `Some` on display ticks: add entities, links, panels,
   series, events and counters there, and announce fields. Events that happen between
   display ticks are held until the next one. Entity and link ids start with the module
   name. No NaN or infinity in a frame. Return grids from `field(id)` and files such as
   `report.html` from `artifacts()`. Say in a panel or event text when a model is
   simplified.
4. **Register it.** Call `reg.register("my-kind", "one-line summary", build)` in the
   crate's `register`. For a new crate, also add it to `crates/sim/Cargo.toml` and call
   its `register` in `sim::registry()` (`crates/sim/src/lib.rs`). `sim list` then shows it.
5. **Add a scenario and a test.** Put a scenario file in this directory and document
   every setting in the crate's README. Test without the binary: build a
   `simkit::Engine` from the file, run it to the end, and assert that the frames have
   what you expect, serialise to JSON and are identical between two runs. Then
   `sim validate`, `sim run`, and look at it with `sim serve`.

The dashboard needs no change for a new kind: it draws whatever the frames contain.

## Where terrain data comes from

The `terrain` kind (`crates/mod-world`) builds the elevation used by the other modules.
It tries these sources in order and says in its panel which one answered:

1. A local GeoTIFF named in the scenario.
2. Cached terrarium tiles under `<cache dir>/terrarium/{zoom}/{x}/{y}.png`, where the
   cache directory is the one given to `sim` with `--cache` (or `$SIM_CACHE`, or
   `~/.cache/dronefare-sim`).
3. Two fixture tiles around Ajax, Ontario, compiled into the binary, so the demo
   scenarios work with no cache and no network.
4. A synthetic or flat surface, labelled as not real.

The simulator never downloads. Tiles are fetched beforehand, by a person, with the
`terrain-fetch` tool of the `terrain` crate, from the AWS Terrain Tiles open data set
(<https://registry.opendata.aws/terrain-tiles/>):

```sh
cargo run -p terrain --features fetch --bin terrain-fetch -- \
  --center 43.85,-79.03 --radius-km 10 --zoom 11 --out ~/.cache/dronefare-sim/terrarium
```

Settings, the exact source order and the limits of the data (bare earth, no buildings
or trees) are in `crates/mod-world/README.md` and `crates/terrain/MODELS.md`.

The map background in the dashboard is separate from this: it is a built-in land
outline, plus OpenStreetMap and AWS terrain tiles when the browser can reach them
(`web/README.md`).
