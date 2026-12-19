# RF awareness

A **receive-only** RF sensing system for drone awareness, written in Rust. ESP32 nodes
hear Remote ID broadcasts; a hub runs an SDR spectrum pipeline and a small emitter
classifier; signed events travel over Zenoh with mutual TLS to a fusion server that
shows tracks on a map and sends alerts to phones and the customer's own PTT system.

## Legal lines (read first)

These are design rules enforced in code and CI, not just policy. Details and the check
behind each one: [docs/design-rules.md](docs/design-rules.md).

- **Receive only. Never transmit to disrupt.** No jamming, spoofing, takeover or any
  mitigation feature; no code path sends IQ to an SDR (R4).
- **Metadata only.** Never decode, store or share the content of anyone's
  communications: no voice or data demodulators, no Wi-Fi payload decryption (R1).
  Remote ID is public broadcast and is decoded (R2).
- **DJI DroneID is off by default** and not compiled into release builds until counsel
  signs off (R3).
- **Personal information** (operator ID, controller location) lives in
  `PersonalInfo<T>`, is never logged, is kept 7 days by default and every read is
  audited (R5, [privacy defaults](docs/privacy-defaults.md)).
- **Raw IQ is lab-only research data**, limited to drone ISM bands, deleted after 72 h (R7).
- **mcudeck is never a dependency** (R8).
- **Honest claims**: "detection" and "jam-resilient" (R9).

This is not legal advice; the rules are conservative defaults to be confirmed by
Canadian counsel before any customer pilot.

## Workspace map

```
Cargo.toml            host workspace (members = crates/*)
crates/
  Wire format and node side
  rfn-types/          no_std wire schema (postcard): Envelope, Event, NodeId, PersonalInfo<T>
  rfn-envelope/       Ed25519 seal/verify, per-node replay window (no_std)
  rid-codec/          ASTM F3411 / Open Drone ID codec, R1 Wi-Fi frame filter (no_std)
  node-core/          no_std node logic: channel hopping, queues, COBS+CRC framing
  sdr-source/         IQ sources (SigMF, raw, synthetic; SoapySDR rx behind a feature),
                      R7 capture policy and raw-IQ retention
  dsp/ features/      spectrum pipeline (FFT, PSD, CFAR, bursts, hops); burst features
                      and the rule-based baseline classifier
  Server side
  bus/                Zenoh transport: keys, mTLS/ACL config, publisher + offline queue
  fusion/             track association, Remote ID correlation, role-based redaction
  store/              SQLite persistence, retention (R5), hash-chained audit log
  alerts/             TOML alert rules and sinks (log, webhook/PTT gateway; text only)
  server/             bin rfn-server: REST + WebSocket API, audited personal-info access
  link-health/        own-link and GNSS health scoring, episodes, likely cause
  report/             link-health report: self-contained HTML + JSON
  Simulation (zero hardware)
  rfn-sim/            bin: scenario runner for simulated nodes (JSON lines out)
  simkit/ sim/        simulation platform core, and bin `sim` (run, serve dashboard, export)
  sim-services/       types shared between simulation modules
  mod-rf/ mod-world/ mod-signals/   platform modules: RF awareness pipeline, terrain and
                      vehicles, signal layer (links, LoRa, HF, GNSS, satellite, deep space)
  propagation/ itm/ terrain/        path-loss models, Longley-Rice ITM port, elevation data
  sig-gnss/ sig-lora/ sig-hf/ sig-sat/ sig-deepspace/   receiver-side link models
  netsim/             deterministic network simulator (smoltcp TCP, bundle protocol)
  vehicle/ drone-build/             vehicle motion; multirotor build calculator
  In progress (being added now; may not build yet)
  log-ingest/         reads a vehicle's own flight logs (ULog, DataFlash, tlog, ELRS CSV)
  sink-std/           standards sinks: Cursor on Target (TAK), SAPIENT
  mod-nav/            platform module: 3D route planning around no-fly areas
  Tooling
  xtask/              `cargo xtask compliance` (R1, R3, R4, R8, R9)
firmware/             separate workspace, ESP32-S3 node (Embassy)
web/                  simulation dashboard (plain JS + vendored MapLibre, no build step)
scenarios/            simulator scenario files (platform scenarios in scenarios/platform/)
compliance/           configuration for the compliance checks
docs/                 design rules, threat model, privacy, simulation status, ADRs
```

Not built yet (planned): a hub daemon binary, an embedded Zenoh router in the server,
and the ML training / ONNX export pipeline. The server's Zenoh ingest is in progress.

## Quickstart (Phase 0, zero hardware)

Requirements: Rust stable (see `rust-toolchain.toml`). Everything runs on a laptop with
simulated nodes; no radio hardware is needed.

```sh
# Build, lint and test everything
cargo build --workspace
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace

# Design-rule checks (also run in CI)
cargo xtask compliance
```

Simulator and server:

```sh
# Simulation platform with the dashboard (see docs/sim-status.md)
cargo run --release -p sim -- serve --scenario scenarios/platform/everything.toml
# Fusion server (plain HTTP on 127.0.0.1; see crates/server/README.md). Zenoh ingest
# from the simulated fleet (`[bus]` config section) is being added now.
cargo run -p server --bin rfn-server -- --config rfn-server.toml
# Simulated node fleet, events as JSON lines
cargo run -p rfn-sim -- run scenarios/two-drones.toml --fast
```

## Documentation

- [Design rules R1-R10](docs/design-rules.md) and how each is checked
- [Threat model (STRIDE)](docs/threat-model.md)
- [Privacy defaults](docs/privacy-defaults.md) and [PIA draft](docs/pia-draft.md)
- [Simulation platform](docs/sim-platform.md) and [what works today](docs/sim-status.md)
- ADRs: [0001 Zenoh messaging](docs/adr/0001-zenoh-messaging.md),
  [0002 dashboard](docs/adr/0002-dashboard.md),
  [0003 netsim smoltcp device](docs/adr/0003-netsim-smoltcp-device.md)

## Licence

GNU Affero General Public License, version 3 (AGPL-3.0-only). See [LICENSE](LICENSE).
Anyone who distributes this software, or runs a modified version as a network service,
must offer their source under the same licence. The Longley-Rice port in `crates/itm` is
derived from NTIA's public-domain reference code; see its `NOTICE`. The vendored map
library in `web/vendor` is BSD-3-Clause. Third-party dependencies are limited to
permissive licences (checked by `cargo deny`, see [deny.toml](deny.toml)).