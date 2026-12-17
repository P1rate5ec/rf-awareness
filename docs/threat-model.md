# Threat model (STRIDE)

Status: Phase 0 draft, 2026-12-17. Owner: founder. Review: before the first customer
pilot, and whenever a trust boundary changes. Builds on plan sections 4.4 and 4.8.

## Scope and assets

The system is receive-only (R4). It reports what it hears; it never transmits RF except
through certified uplink modules (R10) and the customer's own PTT gateway, which the
customer operates.

| Asset | Why it matters |
|---|---|
| Detections and tracks | Integrity: false or missing alerts at a protected site |
| Controller/operator location, operator ID (`PersonalInfo`) | Personal information under PIPEDA (R5) |
| Node and hub signing keys (Ed25519), TLS keys | Whoever holds them can inject data as that node |
| Private CA key | Issues node, hub and server certificates |
| Zenoh ACL configuration | Decides who may publish and subscribe on which keys |
| Audit log (hash-chained) | Evidence of who read personal data and when |
| Site layout (node positions, geofences, map tiles requested) | Reveals what the customer protects |
| User accounts and sessions on the dashboard | Admin rights over rules, retention, exports |
| Firmware images and release binaries | Supply-chain target |

## Components and trust boundaries

```
 [ESP32 node] --USB/UART (Phase 1) or Zenoh/TLS (Phase 2)--> [Hub (Pi 5 / laptop)]
                                                                  |
                                   Zenoh over mTLS (TLS 1.3 or QUIC), signed envelopes
                                                                  v
 [Zenoh router (embedded in server, or zenohd)] --> [Fusion server: ingest, store, alerts, API]
        |                                                   |                 |
  MQTT bridge (read-only)                        HTTPS + WebSocket       PTT webhook / gateway
        v                                                   v                 v
 [Customer MQTT tools]                              [Dashboard (browser)]  [Customer PTT system]
```

Boundaries: (B1) RF air interface into nodes and the SDR; (B2) node to hub link;
(B3) hub to router over the network; (B4) router to server process (same host when
embedded); (B5) server to browsers; (B6) server to the customer's PTT gateway and
other alert sinks; (B7) router to the MQTT bridge; (B8) build and release pipeline.

## Baseline controls

These apply across the tables below.

1. **Zenoh mutual TLS.** Every link to the router uses TLS (or QUIC) with
   `enable_mtls: true`, a private CA root and a per-hub certificate and key. The
   certificate common name is the NodeId. Leaf certificates are short-lived (90 days),
   issued with `rcgen`.
2. **Deny-by-default ACL.** Zenoh access control with `default_permission: deny`,
   subjects matched by `cert_common_names`. A hub may `put` only on
   `rfn/v1/{site}/{its node ids}/**` and subscribe only to its own `ack` and `cfg`
   keys. Dashboards and the MQTT bridge get subscribe-only on non-personal streams.
   ACL changes need a router restart, so revocation is also done at the envelope layer.
3. **Ed25519 signed envelopes.** Each node and hub signs every envelope
   (`rfn-envelope`): version, NodeId, monotonic `seq`, timestamp with quality, schema,
   payload. The server verifies on ingest; unknown or revoked keys go to a quarantine
   table and raise an alert. A replay window rejects old or repeated `seq` values.
   Data stays attributable after passing through a router or an offline buffer.
   Revoking a key in the server's key table is immediate.
4. **Offline queue.** Hubs write every outgoing envelope to a SQLite WAL queue before
   publishing, and delete only up to the `seq` the server reports on
   `rfn/v1/{site}/{node}/ack`. Caps on age and size drop PSD before detections. A
   network outage delays data; it does not lose it.
5. **Metadata only and personal-data handling** (R1, R5): wire types cannot carry
   third-party payloads; `PersonalInfo<T>` is redacted in logs and read only through
   an audited path; short default retention ([privacy-defaults.md](privacy-defaults.md)).
6. **Supply chain**: `cargo deny` (licences, bans, sources), `xtask compliance`,
   pinned lockfiles, `cargo vet` for new dependencies (Phase 1), R8.

## STRIDE by component

### ESP32 node

| Threat | Example | Mitigation | Phase |
|---|---|---|---|
| Spoofing | Fake node injects detections; spoofed Remote ID broadcasts over the air | Per-node Ed25519 key generated on device; RID plausibility checks in fusion (speed, jumps, RSSI vs claimed distance, DRIP auth if present); flag "unverified RID" | 0 (sim), 1 |
| Tampering | Modified firmware; key extracted from flash | Secure boot v2 + flash encryption (eFuse, test on sacrificial boards); signed OTA | 2 |
| Repudiation | Node data disputed after the fact | Envelopes stored as received, with signature | 0 |
| Information disclosure | Node leaks raw frames | Filter reduces non-RID frames to counters (R1); no raw frame type on the wire | 0-1 |
| Denial of service | RF interference on 2.4 GHz uplink; USB unplugged | Wired to hub in the same box (default design); RAM ring of ~200 envelopes; FloorRise detection on our own band | 1 |
| Elevation of privilege | Node publishes on another node's keys | Phase 1: no network access (serial to hub). Phase 2: ACL per NodeId | 1-2 |
| Physical | Stolen node | Keys in encrypted flash; revoke node key/cert at the server | 2 |

### Hub (Raspberry Pi 5 or laptop)

| Threat | Example | Mitigation | Phase |
|---|---|---|---|
| Spoofing | Rogue hub connects to the router | mTLS client certificate from the private CA; CN = NodeId | 0 |
| Tampering | Altered queue or binaries on the SD card | Envelopes signed before they are queued (tampering breaks the signature); read-only root FS option; release binaries checked for transmit symbols (R4) | 0-2 |
| Repudiation | Hub claims it never sent data | Hub-signed envelopes, server ack log | 0 |
| Information disclosure | SD card removed, queue read | Queue holds signed metadata only; personal fields wrapped; disk encryption with key from TPM HAT or server-provided passphrase | 2 |
| Denial of service | Network outage; disk full | Offline queue with ack-based deletion; size/age caps, PSD dropped first | 0 |
| Elevation of privilege | Compromised hub publishes as other nodes | ACL limits puts to its own node ids; server checks envelope key matches NodeId | 0 |
| Physical | Hub stolen | Revoke hub certificate and keys; short cert lifetime | 1 |

### Zenoh router (embedded in the server, or `zenohd`)

| Threat | Example | Mitigation | Phase |
|---|---|---|---|
| Spoofing | Client without a valid certificate | mTLS required on every listener; no plain TCP listener in production configs | 0 |
| Tampering | Router config edited to open the ACL | Config file owned by the service user, read-only; config hash logged at start | 1 |
| Repudiation | Unclear who subscribed to what | Router logs connections by certificate CN | 1 |
| Information disclosure | Subscriber reads personal streams | ACL: subscribe-only roles get non-personal keys only; `PersonalInfo` fields redacted in bridge output | 0 |
| Denial of service | Flood of puts from one client | ACL limits keys; per-node ingest rate limits at the server; congestion control `Drop` for PSD | 0-1 |
| Elevation of privilege | ACL gap lets a hub write `cfg` keys | `default_permission: deny`; integration test: a hub that puts on another node's key is refused | 0 |

Open question: which rustls crypto provider Zenoh's TLS uses and whether it can run on
`aws-lc-rs` in FIPS mode (needed for defence pilots). See
[ADR 0001](adr/0001-zenoh-messaging.md).

### Fusion server (ingest, store, alerts, API)

| Threat | Example | Mitigation | Phase |
|---|---|---|---|
| Spoofing | Envelope signed by an unknown or revoked key | Verify every envelope; quarantine table + alert | 0 |
| Tampering | Altered stored events or audit rows | Envelopes stored as received; audit log hash chain, nightly chain head written to a separate file | 0 |
| Repudiation | Operator denies an export or a lookup | Audit log: user, time, query, for every `PersonalInfo` read and export | 0 |
| Information disclosure | Leak of controller locations | `PersonalInfo` + RBAC; ~100 m rounding for non-investigators; short retention; exports redacted by role | 0 |
| Denial of service | Replay storm; database growth | Replay window; rate limits; partitions dropped by retention job | 0 |
| Elevation of privilege | Ingest process writes users table | Separate DB roles for ingest, API and retention | 1 |

### Dashboard (TypeScript + MapLibre in the browser)

| Threat | Example | Mitigation | Phase |
|---|---|---|---|
| Spoofing | Stolen session cookie | Short-lived, `HttpOnly`, `Secure`, `SameSite=Strict` cookies; argon2 password hashes; OIDC later | 0-1 |
| Tampering | CSRF changes alert rules | SameSite cookies + CSRF token on state-changing requests | 0 |
| Repudiation | Rule change without trace | Rule changes in the audit log | 0 |
| Information disclosure | Map tile requests reveal the site to a tile provider | Self-hosted PMTiles; TLS everywhere | 0 |
| Denial of service | WebSocket fan-out exhausted | Per-site broadcast channel with bounded buffers; connection limits | 1 |
| Elevation of privilege | XSS to admin | CSP headers, no inline scripts, output encoding, least-privilege roles | 0 |

### PTT webhook / alert sinks

| Threat | Example | Mitigation | Phase |
|---|---|---|---|
| Spoofing | Fake alerts injected into the customer's gateway | Our requests carry an HMAC signature or mTLS client cert agreed with the customer; gateway allow-lists our address | 1-2 |
| Tampering | Alert text altered in transit | TLS to the gateway; signed payload | 1 |
| Repudiation | Dispute over whether an alert was sent | `DeliveryReceipt` stored per send | 0 |
| Information disclosure | Controller location read out over a radio channel | Alert text never contains `PersonalInfo` (test); "drone detected, north gate, see dashboard" | 0 |
| Denial of service | Alert storm floods a dispatch channel | Rule cooldowns; per-sink rate limits | 0 |
| Elevation of privilege | Webhook credentials reused for other API calls | Per-sink scoped credentials stored server-side only | 1 |
| Legal | Reading customer audio without consent | No audio path; `ConsentRecord` required (R6) | 0 |

### MQTT bridge (customer integration)

Read-only, subscribe-only ACL on chosen non-personal key expressions; runs as its own
Zenoh subject. Customers who need personal fields get them through the audited API, not
the bridge.

### Build and release pipeline

| Threat | Example | Mitigation |
|---|---|---|
| Malicious crate or tool (mcudeck, `remoteid`) | Dependency adds a transmit path or exfiltration | `cargo deny` bans + sources, `xtask` banned crates and transmit-symbol check, pinned `Cargo.lock`, `cargo vet` (Phase 1), R8 |
| Compromised CI | Release built from altered source | Protected main branch; tagged releases; signed release artifacts (Phase 2) |

## Residual risks and open items

- RF interference against the uplink cannot be prevented by a receive-only product; we
  detect it (FloorRise) and buffer (offline queue), and recommend wired Ethernet/PoE.
- Spoofed Remote ID is flagged, not proven false, unless DRIP authentication is present.
- ESP32 secure boot and flash encryption tooling in Rust is [unverified]; Phase 2.
- FIPS crypto provider for Zenoh TLS is an open question (ADR 0001).
- Pi 5 has no built-in TPM; hub key protection depends on a HAT or a server-supplied
  passphrase.
