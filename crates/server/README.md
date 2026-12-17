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
`(node, seq)`, and pushes it to WebSocket clients. Zenoh, envelope verification, fusion and the
alert engine are wired in by the integrator (see `TODO(integration)` in `main.rs`).

Build blocks: `server::build_state(&Config)`, `server::router(state, Some(static_dir))`,
`server::retention_loop(store, policy, interval)`.

## Roles and routes

| Route | Access |
|---|---|
| `GET /api/health` | public |
| `GET /api/nodes` | any role |
| `GET /api/events?since=<ns>&limit=` | any role; viewer gets redacted RID (UAS ID hidden, position rounded to 0.01°) |
| `GET /api/detections?since=&limit=` | any role |
| `GET /api/alerts?since=&limit=` | any role; viewer loses `track_ref` |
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
`[retention]` days, `[[tokens]]` (name, token >= 16 chars, role), `[[nodes]]`. The server refuses
to start with the example tokens and warns if the file is readable by group/others.

```
cargo run -p server --bin rfn-server -- --config rfn-server.toml
```

## Test

```
cargo test -p server     # unit + tests/api.rs (roles, audit, retention, tamper, WebSocket, static)
cargo clippy -p server --all-targets -- -D warnings
```

TODO(phase1): local accounts (argon2) + session cookies, OIDC later; `/api/v1` prefix, `/tracks`,
`/rules`, `/export`, OpenAPI (utoipa); operator-role view of controller location rounded to
~100 m (audited); per-node ingest rate limits; nightly audit-head export.
