# Simulation platform: architecture and contracts

Status: design, 2026-12-18. Owner: the founder. This page is the contract that every
crate of the simulation platform builds against.

## Goal

One general, zero-hardware simulation platform in Rust. Modules plug in; a scenario file
picks which modules run. It covers the RF awareness system (drones, receive-only nodes,
detection, link health) and a general signal layer (HF, LoRa, GNSS, drone links,
terrestrial point-to-point, satellite broadcast, deep space, and network protocols over
those links), on a real whole-Earth map with real terrain elevation.

## Hard rules

- **Simulated only.** Nothing is ever transmitted. No code path writes samples to a
  radio (R4). Interference exists only as numbers in the model (R11).
- **Receiver-side models only.** We model what a receiver measures (power, SNR, C/N0,
  packet loss, delay). We do not generate transmit-ready waveforms.
- **Metadata only** (R1) and **honest claims** (R9, R14): outputs say "likely cause" with
  a confidence, and every model states its standard, validity range and how it was checked.
- **Licences.** The project itself is AGPL-3.0-only (since 2026-12-18). Link only permissive crates (MIT, Apache-2.0, BSD, 0BSD, ISC, Zlib,
  Unicode). MPL-2.0 needs the founder's sign-off, so avoid it unless there is no
  alternative and say so. Never link GPL, LGPL or AGPL code. GPL tools may be used only
  as separate processes or to check our numbers.
- **Deterministic.** Same scenario and seed give the same output, byte for byte. No wall
  clock, no thread timing, no `HashMap` iteration order in outputs. Random numbers come
  from a seeded generator passed in by the caller.
- **Offline by default.** Tests and the default demo need no network. Data that must be
  downloaded (terrain tiles, almanacs) is fetched by an explicit command into a cache
  directory and is never fetched during a run. Small fixture data is committed.
- **Laptop-sized.** 4 cores, no GPU.

## Conventions

- Units: SI, `f64`. Frequency in Hz, distance in m, time in s, power in dBm, gains and
  losses in dB (loss positive). Angles in degrees at API boundaries.
- Positions: WGS-84 latitude and longitude in degrees, altitude in metres above mean sea
  level unless a name says `agl`. Solar-system positions: heliocentric ecliptic J2000, m.
- Errors: `thiserror` enums in libraries. No `unwrap`/`expect`/`panic!` outside tests.
- Every model crate has a `MODELS.md`: for each model the source standard or paper,
  validity range, what was simplified, and the reference its numbers were checked
  against, with the tolerance reached.
- Each library exposes plain Rust functions and structs with `serde` derives. Libraries
  do not depend on `simkit`; the integration layer wraps them as modules.

## Crates

| Crate | Role |
|---|---|
| `terrain` | Elevation sources (synthetic, local GeoTIFF, cached terrarium tiles), profiles between two points, explicit fetch command. |
| `propagation` | `PathModel` trait and models: free space, log-distance, two-ray, P.526 diffraction over a terrain profile, 3GPP TR 38.901 and TR 36.777. |
| `itm` | Rust port of the NTIA Longley-Rice ITM reference code, checked against its test vectors. |
| `sig-hf` | HF skywave and ground wave: MUF, skip zone, absorption, noise. |
| `sig-lora` | LoRa airtime, sensitivity, link budget, collisions and capture. |
| `sig-gnss` | Constellation geometry, visibility with terrain masking, DOP, C/N0, effect of interference on C/N0. |
| `sig-sat` | GEO and LEO link budgets, rain fade, DVB-S2 thresholds, dated system parameter files. |
| `sig-deepspace` | Planet positions, light time, deep-space link budget, contact windows. |
| `netsim` | Real TCP (`smoltcp`) and a Bundle Protocol store-and-forward model over simulated links on simulated time. |
| `rfn-sim` | (exists) Drones, nodes, emitters. Extended with friendly-vehicle links, GNSS status and positioned interference sources. |
| `link-health` | Scores links and GNSS over time, finds degradation events, attributes a likely cause. |
| `report` | Link-health report as HTML and JSON. |
| `vehicle` | `VehicleBackend` trait: built-in kinematic mover and a MAVLink adapter for PX4 SIH / ArduPilot SITL. |
| `drone-build` | Parts catalogue and build calculator: weight, thrust, hover power, endurance, cold derating, radio range. |
| `simkit` | Core: clock, `Module` trait, registry, scenario file, frames, recorder. |
| `sim` | Binary: runs scenarios, serves the dashboard, wires every crate in as a module. |
| `web/` | Dashboard: globe map with terrain, panels, charts. No build step. |

## Frame contract (what the dashboard consumes)

The `sim` binary produces one JSON `Frame` per display tick. The same objects are sent
over WebSocket and written to `frames.jsonl` for replay. The schema is generic so that a
new module shows up on the map and in the panels without dashboard changes.

```jsonc
{
  "type": "frame",
  "t_ms": 123400,                 // simulated time since scenario start
  "utc": "2027-01-15T14:02:03Z",  // simulated UTC
  "state": "running",             // running | paused | finished
  "speed": 4.0,
  "entities": [{
    "id": "d1",                   // unique in the run
    "module": "rf-world",
    "kind": "drone",              // drone | node | interferer | track | station | satellite | planet | gateway | ...
    "label": "d1 (friendly)",
    "frame": "earth",             // earth | solar
    "lat": 43.851, "lon": -79.031, "alt_m": 170.0,   // when frame = earth
    "pos_au": [1.2, -0.3, 0.0],   // when frame = solar (heliocentric ecliptic, AU)
    "status": "good",             // good | warn | bad | unknown | off
    "heading_deg": 45.0,          // optional
    "props": { "friendly": true, "speed_mps": 8.0 }   // free-form, shown in the inspector
  }],
  "links": [{
    "id": "d1/control",
    "module": "link-health",
    "kind": "control",            // control | video | telemetry | lora | hf | gnss | satcom | deepspace | tcp | bundle | ...
    "from": "gcs1", "to": "d1",   // entity ids; drawn as a line (earth) or listed (solar)
    "status": "warn",
    "label": "2.4 GHz control",
    "metrics": { "rssi_dbm": -88.0, "snr_db": 6.5, "lq_pct": 71, "score": 54, "delay_s": 0.004 },
    "props": { "cause": "wideband_noise", "confidence": 0.81, "truth_cause": "wideband_noise" }
  }],
  "panels": [{
    "module": "netsim", "title": "TCP over Mars link",
    "rows": [{ "label": "Handshake", "value": "timed out", "unit": "", "status": "bad" },
             { "label": "One-way light time", "value": 252.3, "unit": "s", "status": "unknown" }]
  }],
  "series": [{ "key": "d1/control/snr_db", "value": 6.5 }],   // dashboard keeps history and charts it
  "fields": [{ "id": "interference/ism2400", "module": "rf-world", "title": "Interference, 2.4 GHz", "unit": "dBm", "updated_t_ms": 123000 }],
  "events": [{ "t_ms": 123400, "module": "fusion", "severity": "warn",   // info | warn | alert
               "kind": "detection", "text": "Unknown emitter, 900 MHz hopping", "lat": 43.85, "lon": -79.03, "entity": "trk-7" }],
  "counters": { "events_in": 1200, "envelopes_verified": 1200, "tracks": 2, "alerts": 1 }
}
```

HTTP API served by `sim serve`:

| Route | Answer |
|---|---|
| `GET /api/sim/meta` | `{ scenario, title, description, duration_ms, frame_ms, start_utc, origin: {lat, lon, zoom}, modules: [{name, kind, title}], scenarios: [{id, title}], notice }` |
| `GET /ws/sim` | WebSocket, one `Frame` per message |
| `POST /api/sim/control` | body `{ "action": "play" \| "pause" \| "restart" \| "speed" \| "seek" \| "load", "value": ... }` |
| `GET /api/sim/field/{id}` | `{ id, unit, title, sw: {lat, lon}, ne: {lat, lon}, rows, cols, min, max, values: [row-major, south to north], nodata }` |
| `GET /api/sim/frames` | The recorded run so far as JSON lines |
| `GET /api/sim/report` | Link-health report (HTML); `GET /api/sim/report.json` for the data |
| `GET /api/build/catalog` | Drone parts catalogue |
| `POST /api/build/evaluate` | body: a build selection; answer: metrics, warnings and a vehicle definition |

A static export (`sim export --html out.html`) embeds the dashboard and a recorded
`frames.jsonl` in one file that replays without a server.

## Pre-built tools: what we adopt

Summary of the survey in the project's `research/sim/` files 51 and 52.

- **Adopted as crates:** `smoltcp` (real TCP), `sgp4` (satellite positions), `mavlink`
  (vehicle state from PX4/ArduPilot), `tiff` (GeoTIFF terrain), `vsop87` (planet
  positions), `itu-rs` (rain and gas attenuation) behind our own trait.
- **Optional external adapters:** PX4 SITL with its built-in SIH physics (no Gazebo
  needed) and ArduPilot SITL, read over MAVLink. Gazebo only when camera or collision
  simulation is needed.
- **Ported:** NTIA's public-domain Longley-Rice ITM C++ reference, to Rust.
- **Used only to check our numbers:** SPLAT!, VOACAP, ns-3, GMAT, ION.
- **Not used:** Renode (no ESP32-S3 system model), Isaac Sim (needs a GPU), `nyx-space`
  and `gnss-rtk` (AGPL), game "build simulator" repositories (idea only: parts catalogue
  with live metrics).
- **Nothing covers the whole breadth**, so the platform core and the coupling between
  vehicles, RF and networks are ours.
