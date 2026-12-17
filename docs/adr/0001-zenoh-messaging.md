# ADR 0001: Zenoh for node, hub and server messaging

- Status: **Accepted**
- Date: 2026-12-17
- Decided by: the founder
- Context source: plan section 4.4 (messaging and security), section 9 open question 1

## Context

Nodes and hubs publish signed events (Remote ID observations, RF detections, channel
statistics, noise-floor rises, health) to a fusion server, and the server sends
configuration and delivery acks back. Requirements: works across a flaky site network,
mutual TLS and per-node access control, an offline buffer with no data loss, Rust on
hub, server and simulator, and a path to microcontroller nodes later. Customers may
already run MQTT tooling.

Options considered: **MQTT** (broker such as Mosquitto or EMQX, `rumqttc` client) and
**Zenoh** (Eclipse, Rust-native; 1.10 released 2026-08).

## Decision

Use **Zenoh** (`zenoh` crate 1.x, minor version pinned) in the hub, the server and
`rfn-sim`.

- The server opens its Zenoh session in **router mode** (one process for small sites).
  Standalone `zenohd` is the tested alternative for multi-site deployments.
- Hubs run in **client mode**; peer mode between hubs at one site is a Phase 2 option.
- Key expressions: `rfn/v1/{site}/{node}/{stream}` with stream in `rid`, `det`, `psd`
  (decimated, at most 1 Hz), `health`, `cfg` (server to node, signed), `ack` (server to
  hub). Events are reliable with congestion control `Block`, priority `DataHigh`; PSD is
  best effort with `Drop`, priority `Data`; alerts use `InteractiveHigh`.
- Security: mutual TLS on every link, Zenoh ACL with `default_permission: deny` and
  subjects matched by certificate common name (= NodeId), and Ed25519-signed envelopes
  from `rfn-envelope`. See [threat-model.md](../threat-model.md).

### Why Zenoh over MQTT

1. Nodes and hubs at one site can talk peer-to-peer if the server link drops.
2. The company's own drones and ground stations can later join the same data bus
   (ROS 2 `rmw_zenoh`; PX4 integration status [unverified]).
3. One Rust crate covers hub, server and simulator; queries and storage come with it.

## Consequences

### Application-level ack instead of PUBACK

Zenoh has no PUBACK-style per-message acknowledgement. The server publishes each node's
highest verified `seq` on `rfn/v1/{site}/{node}/ack` about once a second; the hub's
SQLite offline queue deletes envelopes up to that number. This ack key is independent of
the transport, so it also survives any future transport change. Acceptance test
(Phase 0 week 3): kill the network mid-scenario, reconnect, zero events lost.

### MQTT bridge for customers

Fewer customer IT teams know Zenoh. The official `zenoh-plugin-mqtt` bridge exposes
chosen, non-personal key expressions as MQTT topics, read-only, so existing MQTT tools
can subscribe. The plugin version must match the router version [verify at setup].

### Open: FIPS and Zenoh's rustls crypto provider

Zenoh's TLS is built on rustls. Which crypto provider it pins, and whether it can run on
`aws-lc-rs` in FIPS mode, is **[unverified]**. Defence pilots may need FIPS 140-3. The
server's own HTTPS API uses rustls with `aws-lc-rs` from day one. If Zenoh cannot use a
FIPS provider, options are a Zenoh issue/PR, a patched build, or terminating Zenoh links
inside a FIPS-validated tunnel. Action: check early in Phase 0 (`bus` crate owner) and
record the answer here.

### Microcontroller path

Phase 1 nodes talk to the hub over USB-CDC serial (COBS + CRC) and the hub adds mTLS, so
no TLS is needed on the MCU yet. Phase 2 direct node uplink (plan F4): first choice
**zenoh-nostd** (no_std Rust Zenoh; maturity [unverified], evaluate in Phase 1);
fallback **zenoh-pico** (C, supports ESP32 and Zephyr) through FFI on an esp-idf build
(TLS client-certificate support on ESP32 [unverified]); second fallback keep every node
wired to a hub in the same box, which is the default field design anyway.

### Other costs

- Smaller talent pool and fewer ops runbooks than MQTT.
- ACL changes need a router restart, so key revocation also happens at the envelope
  layer (instant).
- `zenoh` and `zenoh-nostd` are dependencies to vet and pin (plan risk 8).

## Revisit if

- Zenoh cannot meet the FIPS requirement for a funded defence customer.
- A pilot customer mandates MQTT end to end and the bridge is not enough.
- zenoh-nostd and zenoh-pico both fail on the ESP32 in Phase 2.
