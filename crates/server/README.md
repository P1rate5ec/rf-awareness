# server (`rfn-server`)

Fusion server API for the RF awareness system (plan 4.5): axum REST + WebSocket over the
`store` crate, static-token roles, audited personal-info access, retention job.

## Integration seam

```rust
server::ingest(&state, node: NodeId, seq: u64, ts: Timestamp, ev: rfn_types::Event)
    -> Result<IngestOutcome /* Stored(StoredEvent) | Duplicate */, StoreError>
server::publish_alert(&state, &store::NewAlert) -> Result<AlertRecord, StoreError>
```

`ingest` expects an event that has **already been verified** (envelope signature, replay window,
node ACL). It stores it (personal info split out, R5), refuses revoked nodes, ignores repeated
`(node, seq)`, and pushes it to WebSocket clients. With a `[bus]` section the server also runs
the Zenoh ingest below. The alert engine is still wired in by the integrator (see
`TODO(integration)` in `main.rs`).

Build blocks: `server::build_state(&Config)`, `server::router(state, Some(static_dir))`,
`server::retention_loop(store, policy, interval, raw_iq_dir)`, `server::purge_raw_iq(dir, now_ns)`.

## Zenoh ingest (`[bus]` section, `src/bus_link.rs`)

```toml
[bus]
listen = "tcp/127.0.0.1:7447"     # Zenoh router endpoint (default)
site = "demo"                     # rfn/v1/{site}/{node}/{stream} (default "demo")
origin = { lat = 43.85, lon = -79.03, alt_m = 90 }   # fusion origin; default: mean node position
# Mutual TLS (all three, endpoint tls/...): certificates from bus::pki.
# tls_ca = "ca.pem"
# tls_cert = "server.pem"
# tls_key = "server.key"
```

`server::bus_link::start(state, &section, &cfg.nodes)` opens a Zenoh session in router mode,
subscribes to `rfn/v1/{site}/**` (`bus::EnvelopeSubscriber`), checks each envelope with
`bus::Ingest` (Ed25519 signature against the `[[nodes]]` public key, stream, replay window),
acknowledges it (`bus::Acker`), stores it with `ingest` and feeds it to `fusion`. Plain `tcp/`
is refused unless the address is loopback; anything else needs the three TLS settings. No
Zenoh ACL is generated here (every envelope is still signature-checked).
`main.rs` adds the track board to the router as an `axum::Extension`.

Try it with the simulated fleet (commands in `crates/rfn-sim/README.md`, "Demo"):
`cargo run -p rfn-sim -- demo --write-server-config rfn-demo.toml`, then
`cargo run -p server --bin rfn-server -- --config rfn-demo.toml`, then `cargo run -p rfn-sim -- demo`.

## Roles and routes

| Route | Access |
|---|---|
| `GET /api/health` | public |
| `GET /api/nodes` | any role |
| `GET /api/events?since=<ns>&limit=` | any role; viewer gets redacted RID (UAS ID hidden, position rounded to 0.01°) |
| `GET /api/detections?since=&limit=` | any role |
| `GET /api/alerts?since=&limit=` | any role; viewer loses `track_ref` |
| `GET /api/tracks` | any role; live fused tracks from the Zenoh ingest and its counters (`{"enabled": false}` without `[bus]`). No operator ID ever; viewers get no operator block, other roles a ~100 m operator position |
| `GET /api/personal/{id}` + header `x-rfn-reason: <why>` | **investigator only**; audit row written before the read; `Cache-Control: no-store` |
| `GET /api/audit/verify` | **admin only**; returns `ChainReport` |
| `GET /ws` | any role; see below |

Roles: `viewer`, `operator`, `investigator`, `admin`. Admin deliberately cannot read personal info.
Auth: `Authorization: Bearer <token>`; tokens come from the config file and are kept only as
SHA-256 digests in memory, compared in constant time.

**WebSocket `/ws`:** authenticate with the `Authorization` header, or (browsers) send
`{"token":"..."}` as the first message within 5 s. Tokens are never accepted in the URL.
Server sends `{"type":"hello",...}`, then `{"type":"event","event":{...}}` /
`{"type":"alert","alert":{...}}`; `{"type":"lagged","missed":n}` if a client falls behind.
Viewers get the redacted rendering. No message ever contains personal info.

**UI:** if `static_dir` (default `web/dist`) contains `index.html` it is served (SPA fallback);
otherwise the built-in placeholder (`static/index.html` + `static/app.js`, no build step) is
served. All responses carry a strict CSP (no inline scripts), `nosniff`, `no-referrer`.

## Config

See `rfn-server.example.toml`: `bind`, `db_path`, `static_dir`, `retention_interval_s`,
`raw_iq_dir`, `[retention]` days, `[[tokens]]` (name, token >= 16 chars, role), `[[nodes]]`. The
server refuses to start with the example tokens and warns if the file is readable by group/others.

**Plain HTTP only (no TLS yet).** Bearer tokens and data are unencrypted on the wire, so the
server refuses to start when `bind` is not a loopback address (`127.0.0.0/8`, `::1`) unless
`--allow-public-http` or `RFN_ALLOW_PUBLIC_HTTP=1` is given; with the opt-in it logs a loud
warning. Put a TLS-terminating reverse proxy in front for anything beyond the host.

**Retention:** each run (every `retention_interval_s`) deletes database rows by their row time,
min(node timestamp, server receive time), so a node clock running ahead cannot keep data
longer. If `raw_iq_dir` is set (default: none), the same run also deletes expired raw IQ
captures there (R7, `sdr_source::retention::purge_expired`: unlabelled SigMF captures past
`rfn:expires`; `own-drone` / `public-dataset` labels are kept).

```
cargo run -p server --bin rfn-server -- --config rfn-server.toml
```

## Test

```
cargo test -p server     # unit (config, bind check) + tests/api.rs (roles, audit, retention, tamper,
                         # WebSocket, static) + tests/raw_iq_retention.rs (R7 purge scheduling)
                         # + tests/zenoh_sim.rs (rfn-sim fleet -> Zenoh on localhost -> verify,
                         # store, fusion, /api/tracks)
cargo clippy -p server --all-targets -- -D warnings
```

TODO(phase1): local accounts (argon2) + session cookies, OIDC later; `/api/v1` prefix, `/tracks`,
`/rules`, `/export`, OpenAPI (utoipa); operator-role view of controller location rounded to
~100 m (audited); per-node ingest rate limits; nightly audit-head export.
