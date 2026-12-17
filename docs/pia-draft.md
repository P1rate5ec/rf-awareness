# Privacy impact assessment (draft skeleton)

Status: **skeleton**, Phase 0, 2026-12-17. To be completed in Phase 0 week 11 and
reviewed by counsel before any customer pilot. Framework: PIPEDA and its fair
information principles; the RCMP's PIA treatment of drone ID and controller location as
personal information is the reference point (plan section 4.8). Doubles as sales
material once reviewed.

## 1. Overview

- System: receive-only RF awareness (Remote ID receivers, SDR spectrum sensing, fusion
  server, dashboard, alerts).
- Purpose: detect drones near a customer's site and alert the customer's staff.
- Roles: the customer is usually the controller of the data; we act as a service
  provider. The contract template states this. TODO: confirm per deployment model
  (self-hosted vs hosted).

## 2. Personal information collected

| Element | Source | Personal? | Notes |
|---|---|---|---|
| Operator / controller location | Remote ID broadcast (ASTM F3411) | Yes | `PersonalInfo<T>` in code |
| Operator ID | Remote ID broadcast | Yes | `PersonalInfo<T>` |
| UAS serial / session ID, UA position | Remote ID broadcast | Possibly (linkable to owner) | TODO: assess |
| Wi-Fi/BLE MAC addresses | Frame headers, counting only | Yes until hashed | Hashed with daily-rotating salt, salt discarded; not stored raw |
| RF detections (band, power, timing, class) | SDR features | No (metadata only, R1) | No content of any communication |
| Dashboard user accounts, audit log | Customer staff | Yes (employees) | |
| DJI DroneID | Off by default (R3) | Yes | Not collected unless enabled after counsel review |

## 3. Purpose and necessity

TODO: purpose statement per segment (critical site, event, corrections); why each
element is necessary; why less intrusive alternatives are insufficient.

## 4. Collection limits

- Metadata only (R1): no voice, data or video content; no Wi-Fi payload decryption.
- Raw IQ only in lab mode, drone ISM bands and GNSS L1, 72 h (R7).
- Customer radio content only with a consent record (R6).
TODO: describe the firmware filter and its property test as evidence.

## 5. Use, retention and disposal

See [privacy-defaults.md](privacy-defaults.md): 30 d detections, 7 d controller
location, 72 h raw IQ (lab only), daily partition drops. TODO: disposal of backups.

## 6. Access and safeguards

- Role-based access, ~100 m rounding for non-investigators, audited reads.
- Transport: mTLS everywhere; signed envelopes; see [threat-model.md](threat-model.md).
- Storage: TODO (disk encryption, backup encryption, hosting region).

## 7. Disclosure

To police only via the customer under a lawful request. TODO: request handling
procedure, logging of disclosures, export redaction by role.

## 8. Accuracy

Remote ID can be spoofed; RF classification is probabilistic. Detections carry
confidence and "unverified RID" flags. TODO: correction process.

## 9. Individual access and challenge

TODO: how a drone operator can request access to records about them (through the
customer as controller).

## 10. Breach process

TODO: detection (audit-log chain checks, alerts), containment (key and certificate
revocation), assessment of real risk of significant harm, notification to the OPC and
affected individuals, record keeping.

## 11. Risks and mitigations

| Risk | Likelihood | Impact | Mitigation | Residual |
|---|---|---|---|---|
| Leak of controller locations | TODO | High | PersonalInfo + RBAC + short retention | TODO |
| Function creep (surveillance of people, not drones) | TODO | High | Metadata-only design; contract limits | TODO |
| Over-retention by customer configuration | TODO | Medium | Maximum limits in settings; audit | TODO |

## 12. Sign-off

| Role | Name | Date |
|---|---|---|
| Founder | | |
| Counsel | | |
| Customer privacy officer (per pilot) | | |
