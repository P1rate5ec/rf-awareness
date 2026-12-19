# Simulation platform: what works, what is real, what is simplified

Status on 2026-12-19. Everything here is simulated. Nothing transmits and no waveforms
are generated. Each crate's `MODELS.md` has the sources and the numbers behind this page.

## Run it

```sh
cargo run --release -p sim -- list
cargo run --release -p sim -- serve --scenario scenarios/platform/everything.toml
# then open http://127.0.0.1:8787
cargo run --release -p sim -- run scenarios/platform/rf-awareness.toml --out out/
cargo run --release -p sim -- export scenarios/platform/signals-space.toml --html replay.html
```

Use the release build. Scenario format and how to add a module:
[scenarios/platform/README.md](../scenarios/platform/README.md).

## Scenarios

| File | Shows |
|---|---|
| `everything.toml` | All module families in one run over Ajax |
| `rf-awareness.toml` | Our system end to end: drones, receive-only nodes, signed events, fusion, alerts, link health, report |
| `rf-range-only.toml` | Control case with no interference |
| `rf-vehicles.toml` | An RF drone that flies the `vehicles` module's trajectory (`follow_vehicle`) |
| `route-plan.toml` | Route planner module: two routes over Ajax terrain around an example no-fly zone |
| `world-terrain.toml` | Real terrain and line-of-sight planning around Ajax |
| `vehicles-demo.toml` | Vehicles flown from a drone build, with a cold battery |
| `signals-earth.toml` | Point-to-point over terrain, LoRa network, HF, GNSS |
| `signals-space.toml` | Blockstream Satellite, Earth to Mars, TCP against bundles |
| `signals-all.toml` | Every signal module |

## How far to trust each model

| Area | Basis | Checked against | Trust |
|---|---|---|---|
| Longley-Rice ITM (terrain path loss) | Line-by-line port of NTIA's reference code | All 80 NTIA reference values, worst error 0.05 dB | High |
| Free space, knife-edge diffraction | Friis, ITU-R P.526 | Published values, Rappaport worked example | High |
| TCP behaviour | The real `smoltcp` stack on simulated time | LAN rate, Mathis formula trend | High for this stack. It has no SACK and a 60 s retransmit cap |
| LoRa airtime and collisions | Semtech formulas, Goursaud capture matrix | Exact airtime values, ALOHA theory | High for airtime. Sensitivity table was entered from memory |
| Planet positions and light time | VSOP87 | NASA Earth to Mars close-approach distance, within 1 km | High |
| Satellite link budget, rain fade | ITU-R P.838 and P.618 style, DVB-S2 thresholds | P.838 tables, textbook look angles | Medium. Blockstream carrier power is an assumption |
| GNSS geometry, C/N0, interference effect | IS-GPS-200 levels, Betz effective C/N0 | Hand calculations | Medium. Nominal 24-slot constellation, not a live almanac |
| Terrain | AWS Terrain Tiles for Ajax, GeoTIFF reader | Real tile heights (lake about 74.5 m) | Real data, about 30 m detail. No buildings or trees |
| 3GPP urban and drone path loss | TR 38.901, TR 36.777 | Hand-worked values | Medium. Constants were not re-read from the standards |
| Vehicle motion | Kinematic and point-mass models | Closed-form physics checks | Medium. Not a full flight model. PX4 adapter is untested against a real autopilot |
| Drone build calculator | Momentum theory, motor and battery models | T-Motor bench table, Holybro hover time | Medium. One catalogue part is verified, the rest are estimates |
| Cold-weather battery derating | Our own curve | Nothing | Low. Shown with a wide low to high band |
| HF skywave | Secant-law MUF, simple ionosphere | Textbook relations | Low to medium. Not VOACAP. Expect 30% error in critical frequency |
| Bundle (delay-tolerant) routing | Contact-plan routing after CCSDS 734.3 | Hand calculation | Medium. Not cross-checked against NASA ION |

## Link health: honest score

On the 15-minute demo (`rf-awareness.toml`, seed 2027, default settings) the likely
cause matched the truth 95% of the time overall (0.953) and 67% of the time while a link
was actually degraded (0.667, up from 0.449 before the rule changes of 2026-12-19). Those
rules were tuned after looking at this demo, so these numbers are **not an independent
test**; see [crates/link-health/MODELS.md](../crates/link-health/MODELS.md). It finds
range or antenna faults, wideband noise, GNSS degradation, co-channel traffic and the
pulsed source. It still calls the 3 MHz narrowband source wideband and the swept source
narrowband. The rules have never seen a real log.

## Safety limits on `sim serve` and scenarios

- `sim serve` refuses requests whose `Origin` header names another site (HTTP 403), so
  a page on another website cannot open the `/ws/sim` WebSocket or post to the API.
- A scenario's `duration_s` is capped at ten years (315 360 000 s); longer runs are
  refused when the scenario is loaded.

## Fixed since the last status

- `cargo clippy -p dsp --all-targets -- -D warnings` is clean again.
- Fusion no longer matches the unknown 900 MHz drone to a friendly Remote ID track:
  Remote ID to emitter matching is now one-to-one per link class.

## Known problems

- Fusion: a second drone's video emitter can still be matched to a nearby friendly
  drone that has no video emitter of its own (see
  [crates/fusion/README.md](../crates/fusion/README.md)).
- The online map layers (OpenStreetMap, hillshade, 3D terrain) could not be tested in
  the build environment because tile servers were blocked there.
- The platform's in-simulation bus is still in-process. Zenoh is exercised by `rfn-sim demo`
  driving the real server (`crates/server/tests/zenoh_sim.rs`), not by `sim serve`.
- ESP32 node firmware does not run in the simulation. No open emulator supports it.
- ADR 0003 adds the first R4 allow-list entry and needs the founder's review.
- RF drones follow their own waypoints unless the scenario sets `follow_vehicle`
  (see `rf-vehicles.toml`). The route planner (`mod-nav`) flies its own drone; the
  `vehicles` module cannot yet take a planned route at runtime.
