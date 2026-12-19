# bus

Zenoh transport for the RF awareness system (plan section 4.4). `zenoh` is pinned to
`~1.10.2` with only the `transport_tcp` and `transport_tls` features.

## Modules

- `keys`: `key(site, node, Stream)` -> `rfn/v1/{site}/{node}/{stream}`, node as 32 lowercase hex
  chars (the same string as the node certificate CN); `site_all`, `node_all`, `site_stream`,
  `parse_key`. `Stream::for_event` maps `RidObservation -> rid`, `RfDetection`/`FloorRise -> det`,
  `ChannelStats -> psd`, `Health -> health`.
- `config`: `BusConfig::{hub, server, peer}` -> `to_json()` (serde_json value) / `to_zenoh()`.
  `TlsConfig::mtls(ca).with_connect(cert, key).with_listen(cert, key)` maps to
  `transport.link.tls` (`root_ca_certificate`, `enable_mtls`, `connect_*`, `listen_*`,
  `verify_name_on_connect`, `close_link_on_expiration`). `AclConfig` generates
  `access_control` with `default_permission: "deny"`, subjects by `cert_common_names`:
  - hub: `put` (ingress) only on `rfn/v1/{site}/{its nodes}/{rid,det,psd,health}`;
    `declare_subscriber` (ingress) and `put` (egress) only on its nodes' `ack` and `cfg` keys;
  - readers (dashboard, MQTT bridge): subscribe-only on `det`, `psd`, `health` of every node
    (`rid` carries `PersonalInfo`, so it is excluded);
  - servers: everything under `rfn/v1/{site}/**`.
  Validation refuses an ACL without mTLS (CN subjects would never match), TLS with `tcp/`
  endpoints, and certs without keys.
- `pki`: `Ca::generate`, `Ca::from_pem`, `ca.issue_node(&NodeId, LEAF_VALIDITY)`,
  `ca.issue_server(&NodeId, &["host", "10.0.0.1"], LEAF_VALIDITY)`; `CertKey::write(dir, stem)`
  writes `{stem}.pem` and `{stem}.key` (0600). ECDSA P-256, CN = NodeId hex, 90 days.
- `queue`: `OfflineQueue` (rusqlite, bundled SQLite, WAL, `synchronous=NORMAL`). `push`,
  `ack(node, seq)` (deletes `seq <= acked`), `fetch_after(rowid, n)`. Caps: entries, bytes,
  age; over the cap the oldest PSD rows go first, then the oldest events.
- `publisher`: `Publisher::new(session, cfg)` or `Publisher::connect(bus_cfg, cfg)` (opens the
  session in the background with backoff: zenoh client mode cannot open while the router is
  down). `publish(&Envelope)` writes to SQLite first, then a single drain task publishes in
  queue order. Events: `CongestionControl::Block` + `Priority::DataHigh`; PSD: `Drop` +
  `Priority::Data`. Unacked rows are re-sent in order when the set of connected
  routers/peers changes, or after `ack_timeout` without ack progress.
- `subscriber`: `EnvelopeSubscriber::declare(&session, site, cap)` -> `mpsc::Receiver<Received>`
  (decoded envelopes, key node == envelope node checked, no drops: bounded FIFO with
  backpressure). `Ingest` (register/revoke keys, `process` = verify + replay window).
  `Acker::start(session, site, 1s)`, `record(node, seq)`, `flush()`: publishes the highest
  verified seq per node on `.../ack` every interval. Ack payload: postcard `u64`.

## Tests

```
cargo test -p bus          # 15 unit + 5 end-to-end, ~2 s
cargo clippy -p bus --all-targets -- -D warnings
```

End-to-end (`tests/e2e.rs`, in-process sessions on random localhost ports):
- peer mode over TCP: 60 envelopes received and acked, queue empties; receiver stopped,
  60 more queued; receiver restarted; all re-sent, no loss.
- offline queue survives a publisher restart (same SQLite file).
- hub client starts while the router is down, buffers, delivers when the router appears.
- router + client over mTLS with a generated CA and the generated ACL: own-node and
  attached-node keys pass and are acked; a put on a foreign node key is denied.
- a client certificate from another CA cannot connect.

## Crypto provider (FIPS path)

Zenoh 1.10.2 TLS is rustls 0.23 with the **`ring`** provider compiled in unconditionally:
`zenoh-link-tls` depends on `rustls` with `default-features = false, features = ["ring"]`
(no feature to choose `aws-lc-rs`), and before building each TLS config it calls
`rustls::crypto::ring::default_provider().install_default().ok()`. `aws-lc-rs` is not in the
dependency tree (`cargo tree -p bus` shows only `ring v0.17`).

What that means for FIPS:
- `install_default` is ignored if the process already installed a provider, and zenoh builds
  its configs with `ClientConfig::builder*()` / `ServerConfig::builder*()` (process default).
  So an application that installs the aws-lc-rs FIPS provider first would, in principle, run
  the handshake on aws-lc-rs while `verify_name_on_connect = true` (our default). Not tested.
- With `verify_name_on_connect = false`, zenoh's custom `WebPkiVerifierAnyServerName`
  (`zenoh-link-commons/src/tls.rs`) hard-codes ring for certificate signature checks.
- ring stays linked either way, and rustls' `fips()` status is never asserted by zenoh.
So a clean FIPS story needs a zenoh patch or upstream feature (provider selection). `rcgen`
here also uses `ring` (issuance only; switch to its `fips` feature together with the transport).

## Known limits / TODO

- Ack = highest verified seq (as the plan specifies). If a link dies after some puts were
  lost but before the session notices, and a later put lands on the new link before the
  rewind, the server would see a gap re-sent below a higher seq; anything more than 63 below
  is `TooOld` in the replay window. `IngestError::Replay(TooOld)` is therefore not proof of a
  duplicate: the store should dedupe on `(node, seq)` before discarding.
  TODO(phase1): contiguous acks, or zenoh-ext AdvancedPublisher/Subscriber with miss detection.
- A server restart loses the replay window, so re-sent rows are accepted again (duplicates);
  the store must be idempotent on `(node, seq)`.
- Per-message best-effort reliability needs zenoh's `unstable` API; not used (TCP/TLS links
  are reliable anyway).
- The SQLite connection sits behind a `std::sync::Mutex` and is used from async code; fine at
  Phase 0 rates. TODO(phase1): move to a dedicated blocking thread if rates grow.
- TODO(phase1): certificate revocation (CRL or re-issue); today revoke via `Ingest::revoke`.
- TODO(phase2): QUIC links, hub-to-hub peer mode, MQTT bridge reader ACL tested end-to-end.
