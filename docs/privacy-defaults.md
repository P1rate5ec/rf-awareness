# Privacy defaults

Status: **proposed defaults, pending founder confirmation** (2026-12-17). Every value
below is a configurable default, not a hard-coded constant. Changing a default for a
deployment is a customer setting recorded in the audit log; changing the product
default needs an update to this page and to the [PIA draft](pia-draft.md).
Source: plan sections 2 (R3, R5, R7) and 4.8. Not legal advice.

## Retention

| Data | Default retention | Mechanism | Rule |
|---|---|---|---|
| Detections, tracks, Remote ID observations (non-personal fields) | **30 days** | Daily Postgres partitions; nightly retention job drops whole partitions | R5 |
| Controller / operator location (`PersonalInfo`) | **7 days** | Stored separately from the track so it can expire first; same nightly job | R5 |
| Operator ID (`PersonalInfo`) | **7 days** (same as controller location) [proposed] | As above | R5 |
| Raw IQ captures | **72 hours**, **lab mode only**, drone ISM bands and GNSS L1 only | Auto-delete unless labelled own-drone or public-dataset; field builds cannot capture | R7 |
| Power spectra (PSD) on the hub | Until acked by the server, then dropped; server keeps decimated PSD with detections | Offline queue caps | R1/R7 |
| Audit log | Longer than the data it describes [proposed: 2 years]; never contains the personal values themselves | Append-only, hash-chained | R5 |
| Wi-Fi/BLE MAC addresses (counting only) | Not stored: hashed with a daily-rotating salt, salt discarded at rotation | In the hub/node before anything is written | R1 |

Integration test (week 8): data with old timestamps is inserted, retention runs,
8-day-old controller locations are gone and 8-day-old detections remain.

## Access

| Who | Sees | Default |
|---|---|---|
| Operator (default role) | Tracks, alerts, node health; controller/operator location **rounded to ~100 m**; operator ID hidden | on |
| Investigator role | Exact controller/operator location and operator ID; every read writes an audit row | granted per user by an admin |
| Admin | Users, roles, rules, retention settings; personal values only with the investigator role too | on |
| MQTT bridge / external subscribers | Non-personal streams only | on |
| Alert sinks (push, SMS, email, PTT) | Never any `PersonalInfo`; "drone detected, north gate, see dashboard" | fixed |

Rounding: ~100 m means coordinates snapped to a grid of about 0.001 degrees of latitude
(about 111 m) and the matching longitude step at the site's latitude [proposed method].

## Features off by default

| Feature | Default | Why |
|---|---|---|
| DJI DroneID decoding (`proprietary-droneid` cargo feature) | **off**, not compiled into release builds | Proprietary broadcast carrying pilot location; grey area under s.9(2); counsel sign-off needed (R3) |
| Raw IQ capture | **off** in field builds | R7 |
| ADS-B context layer | **off** | Pending counsel review (plan section 9, question 6) |
| PTT channel activity metadata | **off** per channel until a `ConsentRecord` exists | R6 |

## To confirm (founder)

- [ ] 30 d / 7 d / 72 h defaults.
- [ ] Operator ID follows the 7-day controller-location retention.
- [ ] ~100 m rounding granularity and method.
- [ ] Audit-log retention period.
- [ ] Which settings customers may lengthen, and the maximum.
