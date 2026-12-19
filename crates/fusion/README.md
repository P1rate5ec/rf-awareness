# fusion

Track association for the RF awareness fusion server (plan section 4.5). Pure logic: no I/O,
no database. The server feeds in verified events and gets `TrackUpdate`s back.

## What it does

- **Remote ID tracks**, keyed by UAS ID. Positions are smoothed with a constant-velocity Kalman
  filter (`kalman::CvKalman`, three independent `[pos, vel]` axes) in a local ENU frame around
  the site origin (`geo::LocalFrame`, exact WGS-84 <-> ECEF <-> ENU).
- **RF-only emitter tracks**: detections whose class is in `FusionConfig::emitter_classes`
  (by default drone control/video) join one emitter per (band, class, hopping) within
  `emitter_window_s`. Location is a coarse, RSSI-weighted centroid of the detecting nodes, with an
  uncertainty radius (single node: `single_node_radius_m`; several: furthest node + margin).
- **RID correlation**: an emitter matches a RID track active within `rid_correlation_window_s`
  whose position lies inside the emitter's uncertainty circle. With 2+ nodes the match is
  `Probable`; with one node it is `Possible` (weak, labelled as such). Assignment is one-to-one
  per link class: a RID track explains at most one `DroneControl` and one `DroneVideo` emitter,
  and the emitter that already holds (or last held) the match keeps it. A second drone-like
  emitter of the same class near a RID drone is therefore a separate, non-cooperative source.
  `Track::is_non_cooperative()` = confirmed drone-like emitter with no match: the
  "drone without Remote ID" condition.
- **Lifecycle**: `Tentative -> Confirmed -> Coasting -> Dropped`, timeouts in `LifecycleConfig`
  (separately for RID and emitter tracks). `tick(now)` ages tracks.
- **Explainability**: `Track::sources` lists contributing nodes; `Track::reasons` holds
  human-readable reasons for each association decision (capped at 16).

## Privacy (R5)

Operator ID and operator location stay in `PersonalInfo` inside `Track::operator`, which is
`#[serde(skip)]`: serialising a `Track` or `TrackUpdate` never leaks them. The only way out is
`redact_for_role(track, role)` / `redact_operator(op, role)` in `src/redact.rs`, **the only
place in the crate that calls `PersonalInfo::expose()`**:

- `Role::Investigator`: exact operator ID and location; `personal_info_exposed = true`, and the
  caller must write an audit-log row (fusion has no DB).
- any other role: operator ID withheld; location snapped to a ~100 m grid (cell centre, max error
  ~71 m), altitude dropped.

## API

```rust
let mut f = Fusion::new(FusionConfig::new(site_origin), registry);
let updates = f.ingest(&VerifiedEvent { node, ts, event });   // Associator trait
let updates = f.tick(now);
let view = redact_for_role(&update.track, Role::Operator).value; // serialisable
```

## Limits / TODO

- TODO(phase1): separate two simultaneous emitters on the same band/class (hop signature,
  centre frequency). A second drone's *video* emitter can still be matched to a nearby RID
  drone that has no video emitter of its own (single-node, `Possible`).
- TODO(phase1): RID messages without a UAS ID are ignored.
- RSSI centroid is coarse by design; multi-node geolocation (TDOA) is Phase 3.

## Test

```
cargo test -p fusion
cargo clippy -p fusion --all-targets -- -D warnings
```
Tests: straight-line flight tracked within 3 m, lifecycle timing, RF-only emitter located and
flagged, RID match/unmatch, redaction, plus property tests (ENU round trip, grid rounding bound).
