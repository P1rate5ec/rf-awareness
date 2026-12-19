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
  rfn-types/          no_std wire schema (postcard): Envelope, Event, NodeId, PersonalInfo<T>
  rfn-envelope/       Ed25519 sign/verify, replay window                     (Phase 0)
  rid-codec/          ASTM F3411 / Open Drone ID parse + encode              (Phase 0)
  sdr-source/         IqSource trait: SoapySDR rx only, SigMF, synthetic     (Phase 0)
  dsp/ features/ classifier/                                                 (Phase 0)
  bus/                Zenoh session, key expressions, ack, offline queue     (Phase 0)
  policy/ fusion/ store/ alerts/                                             (Phase 0)
  hub/                bin: hub-daemon                                        (Phase 0)
  rfn-server/         bin: fusion server, embedded Zenoh router, API         (in progress)
  rfn-sim/            bin + lib: scenario runner, simulated fleet            (in progress)
  xtask/              `cargo xtask compliance` (R1, R3, R4, R8, R9)
firmware/             separate workspace, ESP32-S3 (Embassy)                 (Phase 0 wk 11)
web/                  TypeScript + MapLibre dashboard                        (Phase 0 wk 9)
ml/                   dataset manifests, training, ONNX export               (Phase 0 wk 6)
scenarios/            simulator scenario files
compliance/           configuration for the compliance checks
docs/                 design rules, threat model, privacy, ADRs
```

Crates marked as later phases may not exist yet in your checkout.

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

Simulator and server (being built in parallel; commands may change until they land):

```sh
cargo run -p rfn-server                 # fusion server with embedded Zenoh router
cargo run -p rfn-sim -- demo            # simulated node fleet driving the server
```

## Documentation

- [Design rules R1-R10](docs/design-rules.md) and how each is checked
- [Threat model (STRIDE)](docs/threat-model.md)
- [Privacy defaults](docs/privacy-defaults.md) and [PIA draft](docs/pia-draft.md)
- ADRs: [0001 Zenoh messaging](docs/adr/0001-zenoh-messaging.md),
  [0002 dashboard](docs/adr/0002-dashboard.md)

## Licence

GNU Affero General Public License, version 3 (AGPL-3.0-only). See [LICENSE](LICENSE).
Anyone who distributes this software, or runs a modified version as a network service,
must offer their source under the same licence. The Longley-Rice port in `crates/itm` is
derived from NTIA's public-domain reference code; see its `NOTICE`. The vendored map
library in `web/vendor` is BSD-3-Clause. Third-party dependencies are limited to
permissive licences (checked by `cargo deny`, see [deny.toml](deny.toml)).