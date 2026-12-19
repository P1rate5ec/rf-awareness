# Design rules (legal lines as enforced constraints)

Status: Phase 0, 2026-12-19. Source: plan section 2 (13-rf-implementation-plan.md).
This is not legal advice. These rules are conservative engineering constraints to be
confirmed by Canadian counsel before any customer pilot.

A rule without a test is a wish. Every rule below names the code that enforces it and
the check that proves it. All automated checks run in CI on every push and pull request
(`.github/workflows/ci.yml`); a failing check blocks the merge.

Run the checks locally:

```sh
cargo xtask compliance                    # R1, R3, R4, R8, R9 on the whole tree
cargo xtask compliance --only r4 --binary target/release/rfn-server   # R4 symbols
cargo deny check licenses bans sources    # licences + banned crates (R8)
cargo clippy --workspace --all-targets -- -D warnings                 # R4 disallowed methods
```

## Summary

| ID | Rule | Enforced by | Check | Status |
|---|---|---|---|---|
| R1 | Metadata only | wire types, banned crates, firmware filter | `xtask` R1 + banned crates | automated (filter property test: firmware, week 11) |
| R2 | Remote ID decoded (public broadcast) | only `rid-codec` parses RID payloads | `rid-codec` reference-vector tests, fuzzing | owned by `rid-codec` |
| R3 | DJI DroneID off by default | `proprietary-droneid` cargo feature | `xtask` R3 + release build in CI | automated |
| R4 | Never transmit | `sdr-source` rx only; clippy `disallowed-methods` | `xtask` R4 source + binary symbols | automated |
| R5 | Privacy (PIPEDA) | `PersonalInfo<T>`, retention jobs, RBAC, audit | `store`/`server` integration tests | type in `rfn-types`; tests week 8 |
| R6 | Customer radios only with consent | `ConsentRecord`; PTT adapter refuses without one | `alerts` unit test `Err(NoConsent)` | Phase 0 week 10 |
| R7 | Raw IQ is research data | `sdr-source` capture policy, band allow-list, 72 h auto-delete (`sdr-source/src/retention.rs`, run by `server`'s retention loop) | `crates/sdr-source/tests/policy.rs` (450 MHz refused, expired captures purged); `crates/server/tests/raw_iq_retention.rs` (purge scheduled) | automated |
| R8 | mcudeck is a dev tool only | never in a manifest | `xtask` banned crates + `cargo deny` | automated |
| R9 | Honest claims | word list | `xtask` R9 | automated |
| R10 | Transmitting parts are certified modules | BOM rule | BOM review checklist (below) | manual, per hardware revision |

## R1 Metadata only

Never decode, store or share the content of other people's communications. Allowed:
presence, frequency, bandwidth, power, timing, duty cycle, modulation class, hop
pattern, and MAC-layer addresses only where needed for counting, then hashed.
Why: Radiocommunication Act s.9(2); Criminal Code s.184.

Enforced by:

- **Wire types** (`crates/rfn-types`): no field can carry a payload from a third-party
  frame. [`r1_fields.rs`](../crates/xtask/src/r1_fields.rs) parses every file in
  `crates/rfn-types/src/` with `syn` and fails on any struct or enum-variant field whose
  type is or contains a byte buffer (`Vec<u8>`, `&[u8]`, `heapless::Vec<u8, N>`,
  `[u8; N]`, `Bytes`, `Option<...>` of these, `i8` element types, or a local type alias
  of one or of the element type, e.g. `type Octet = u8`) unless it is
  listed in [`compliance/allowlist.toml`](../compliance/allowlist.toml) with a reason.
  Allowed today: `Envelope.payload` (our own postcard-encoded `Event`), `Envelope.sig`,
  `NodeId.0`, `SignedPart.payload` (borrowed view of `Envelope.payload` for signing).
- **Banned crates**: [`banned_crates.rs`](../crates/xtask/src/banned_crates.rs) reads
  `Cargo.lock`, `crates/**/Cargo.lock`, `firmware/**/Cargo.lock` and every manifest's
  dependency tables (including `package = "..."` renames and git URLs) against
  [`compliance/banned-crates.toml`](../compliance/banned-crates.toml): voice vocoders
  (Codec2, P25 IMBE/AMBE+2, M17), FM/AM audio demodulators, Wi-Fi handshake capture,
  FPV video payload parsers. `[patch.*]` and `[replace]` sections are checked too, so a
  banned crate cannot hide behind an innocent name as a source override. The same list
  is in [`deny.toml`](../deny.toml) for `cargo deny`; a unit test keeps the two in sync.
- **Firmware filter** (`firmware/node-esp32`, Phase 0 week 11): the Wi-Fi sniffer
  callback returns a parsed Remote ID message or `None`; other frames become
  (channel, RSSI, frame-type counters). Acceptance test: 100k random 802.11 frames,
  nothing but counters leaves the filter.

Only modules marked exactly `#[cfg(test)]` are skipped; `cfg(not(test))`,
`cfg(any(test, ...))` and features whose name contains "test" are checked.

Known limits: `String`/`heapless::String` fields are not treated as byte buffers, and
type aliases from other crates are not resolved. Code review covers those.

## R2 Remote ID is decoded

ASTM F3411 / Open Drone ID messages are public broadcast, designed to be received by
anyone. Only `rid-codec` parses payload bytes. Operator ID and controller location are
wrapped in `PersonalInfo` (R5). Check: reference vectors from opendroneid-core-c, a
differential test against the `remoteid` crate, and fuzzing (owned by `rid-codec`).

## R3 DJI DroneID off by default

DJI's proprietary DroneID broadcast is not standards-based Remote ID and carries pilot
location; reading it is a grey area under s.9(2). Any decoder lives behind the cargo
feature `proprietary-droneid`, not compiled into release builds until counsel signs off.

Check: [`r3_features.rs`](../crates/xtask/src/r3_features.rs) reads every
`Cargo.toml` and fails if the feature is reachable from `default` (directly, through
other features, or as `dep/proprietary-droneid` / `dep?/proprietary-droneid`), or if a
non-optional dependency is declared with `features = ["proprietary-droneid"]`. An
optional dependency declared with the feature is allowed only while `default` does not
switch that dependency on (`dep:x`, the implicit feature `x`, or `x/f`; `x?/f` does not
enable it). The list
of off-by-default features is [`compliance/features.toml`](../compliance/features.toml).
CI also builds every binary in release profile with default features.

## R4 Never transmit to disrupt

No jamming, spoofing, takeover or any mitigation feature. No code path can send IQ to
an SDR. Jammers are illegal for private parties to make, sell, possess or use in Canada.

Enforced by:

- `sdr-source` wraps receive streams only; the SoapySDR transmit API is not re-exported.
- [`clippy.toml`](../clippy.toml) `disallowed-methods` bans `soapysdr::Device::tx_stream*`;
  the workspace lint `disallowed_methods = "deny"` makes it an error.
- [`r4_tx.rs`](../crates/xtask/src/r4_tx.rs), source: every `.rs` file under `crates/`
  and `firmware/` is tokenised; identifiers `tx_stream`, `TxStream`, `activate_tx`,
  `write_stream`, `transmit`, `start_tx`, `tx_streamer` (exactly, or followed by `_`)
  fail outside the allow-list in [`compliance/tx-apis.toml`](../compliance/tx-apis.toml).
  The allow-list has one entry: `crates/netsim/src/phy.rs`, where smoltcp's
  `phy::Device` trait requires a method with a listed name; it only appends packets to
  the network simulator's in-memory queue
  ([ADR 0003](adr/0003-netsim-smoltcp-device.md), awaiting the founder's review). Files
  compiled in through `#[path = "..."]` or `include!("...")` are scanned too, wherever
  they live, and what an allow-listed file pulls in is still checked. Comments and
  strings do not count; `retransmit` and `transmitter` do not match.
- [`r4_tx.rs`](../crates/xtask/src/r4_tx.rs), binaries: `--binary PATH` reads symbol,
  dynamic-symbol and import tables (ELF, Mach-O, PE), demangles Rust names, and fails on
  `tx_stream`, `SoapySDRDevice_writeStream`, `hackrf_start_tx` and similar. CI runs it on
  every release binary.
- Banned crates (R4 entries): general SDR stacks with transmit paths that would bypass
  `sdr-source` (`seify`, `futuresdr`, `rustradio`, `sdr-net`).
- Hardware: the field SDR (HackRF Pro) has a hardware transmit-disable option; set it.
  Synthetic IQ is written to files only, never to a device.

Phase 0 week 1 acceptance: a branch that adds a `tx_stream` call and a branch that adds
an mcudeck dependency both fail CI. The `r4-fail` and `banned-fail` fixtures under
`crates/xtask/fixtures/` reproduce those branches in the test suite.

## R5 Privacy (PIPEDA)

Controller/operator location and operator ID are personal information. `PersonalInfo<T>`
(`rfn-types`) has no `Debug`/`Display` that reveals the value; reading it is an explicit
`expose()` that server code routes through the audited path, which writes an audit-log
row. Never log these values. Default retention and access: see
[privacy-defaults.md](privacy-defaults.md). Checks (owned by `store`/`server`, week 8):
retention test deletes 8-day-old controller locations and keeps 8-day-old detections;
every `PersonalInfo` read writes an audit row; alert text contains no `PersonalInfo`, and
no alert sink (webhook included, whatever its role) is ever sent operator data
(`alerts` tests). Retention ages every stored row by min(node timestamp, server receive
time), so a node clock running ahead cannot extend it (`store` tests).

## R6 Customer radios only with written consent

Reading the content of a customer's PTT traffic (if ever) needs a `ConsentRecord` per
channel; the default is activity metadata only. The PTT adapter refuses to start for a
channel without one. Check: adapter start without consent returns `Err(NoConsent)`.

## R7 Raw IQ is research data, not product data

Raw IQ can contain other people's communications even if never demodulated. Field builds
store features and power spectra only. Raw IQ capture is a lab-mode command, limited to
drone ISM bands (902-928 MHz, 2400-2483.5 MHz, 5725-5850 MHz) and GNSS L1 noise,
auto-deleted after 72 h unless labelled own-drone or public-dataset.

Enforced by `sdr-source`: `CapturePolicy::r7()` refuses captures outside those bands
before anything is written, and every real capture is stamped with `rfn:expires`
(created + 72 h). [`retention.rs`](../crates/sdr-source/src/retention.rs)
`purge_expired(dir, now_ns)` deletes expired, unlabelled captures; `rfn-server` runs it
on each retention run when `raw_iq_dir` is set in its config (default: unset, so no
directory is purged until one is configured).

Checks: [`crates/sdr-source/tests/policy.rs`](../crates/sdr-source/tests/policy.rs) (a
450 MHz PTT-band capture is refused and writes nothing; captures are purged at the
deadline, labelled ones kept) and
[`crates/server/tests/raw_iq_retention.rs`](../crates/server/tests/raw_iq_retention.rs)
(the server's retention loop deletes an expired capture and keeps a fresh one).

## R8 mcudeck is a dev tool only

github.com/AryaKhaslana/mcudeck is new and unvetted. Never in a product `Cargo.toml`;
build it from source at a pinned commit after reading the code; no install scripts.
Check: `cargo deny` bans the name ([`deny.toml`](../deny.toml)); `xtask` fails if it
appears in any lockfile or manifest under the root, `crates/` or `firmware/`, including
as a git dependency under another name.

## R9 Honest claims

Say "detection" and "jam-resilient". Never claim immunity to jamming, and never describe
the product as a mitigation or counter-drone effector. The banned words are listed in
[`compliance/banned-words.toml`](../compliance/banned-words.toml) (not repeated here,
because this file is scanned).

Check: [`r9_words.rs`](../crates/xtask/src/r9_words.rs) scans `README.md`, `docs/`,
`web/`, crate and firmware READMEs, scenario files, and the string literals and doc
comments of every Rust file. Matching is case-insensitive and by substring, so
inflections count; a hyphen in a listed word also matches a space, `_` or nothing.

## How the checks walk the tree

All `xtask` checks share one directory walker
([`walk.rs`](../crates/xtask/src/walk.rs)). It skips `.git` and `.venv` by name, but
`target` only when it is a Cargo build directory (holds `CACHEDIR.TAG`) and `dist` /
`node_modules` only next to a `package.json`, so a source module called `src/dist/` or
`src/target/` is still scanned. Each hardening above has a fixture or unit test in
`crates/xtask`.

## R10 Transmitting parts are certified modules

Uplinks (Wi-Fi, Ethernet, LTE) use pre-certified modules with an ISED certification
number; no custom RF transmitter. BOM review checklist, per hardware revision:

- [ ] Every part that emits RF is a module with an ISED (IC) number, recorded in the BOM
      with a link to its REL database entry.
- [ ] No SDR in the BOM is wired or configured to transmit; HackRF Pro transmit-disable
      is set.
- [ ] Antennas are ones the module was certified with, or the change is assessed.
- [ ] Receiver and digital parts: ICES-003 / RSS-Gen applicability noted (test lab or
      consultant before sale; R&D/demonstration exemption for pilots).
- [ ] Reviewer name and date recorded in the hardware revision notes.

## Changing a rule or an allow-list

Allow-list entries (`compliance/*.toml`) need a reason a reviewer can check. Removing a
check, banning less, or adding to the R4 allow-list needs an ADR in `docs/adr/` and,
where the rule cites the law, counsel's sign-off.
