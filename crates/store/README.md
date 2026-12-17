# store

Persistence for the RF awareness server and hub (plan 4.5 "Storage", "Audit log"; R5, R6).

- **Backend:** SQLite via `sqlx` 0.9 (Phase 0 and hub). Schema: `migrations/sqlite/0001_init.sql`,
  applied automatically by `Store::open_sqlite`. A Postgres schema with **daily partitions**
  (`rfn_ensure_partitions`, `rfn_drop_partitions_before`) is in `migrations/postgres/0001_init.sql`;
  it is not exercised by tests yet (TODO(phase1): Postgres backend + CI job).
- **Tables:** `nodes`, `events`, `rid_observations`, `personal_info`, `detections`, `alerts`,
  `audit_log`, `consent_records`.
- **R5 personal info:** operator ID and operator/controller location are written only to
  `personal_info`. Event bodies and RID rows carry `has_operator_info` and an opaque
  `personal_info_id` instead. The only read path is `PersonalInfoReader::read(actor, reason, id)`,
  which appends an audit row *before* reading (misses are audited too; no reason, no read).
- **Retention:** `run_retention(&RetentionPolicy, now_ns)` deletes rows older than the policy
  (defaults: events/detections/RID 30 days, personal info 7 days, alerts 90 days) and writes a
  `retention.run` audit row with counts. The audit log itself is never deleted.
- **Audit log:** append-only (SQL triggers refuse UPDATE/DELETE), hash-chained:
  `hash = sha256(prev_hash || canonical(row))`, genesis `prev_hash` = 32 zero bytes.
  `verify_chain()` reports the first broken row (`"hash"` = edited, `"prev_hash"` = deleted/
  inserted/reordered). Truncating the tail needs the externally stored head: TODO(phase1).
- **R6 consent:** `add_consent`, `revoke_consent`, `active_consent(channel, scope, now)` (audited).

## API (main items)

```rust
Store::open_sqlite(path) -> Result<Store>            // ":memory:" for a throwaway DB
store.upsert_node(&NewNode) / list_nodes() / get_node(&id) / revoke_node(&id, actor, reason, now)
store.insert_event(node, seq, ts, &Event, received_ns) -> InsertOutcome { Inserted(StoredEvent) | Duplicate }
store.events_since / detections_since / rid_observations_since / alerts_since(since_ns, limit)
store.insert_alert(&NewAlert)
store.personal_info_reader().read(actor, reason, id) -> Option<PersonalRecord>   // audited
store.append_audit(ts, actor, action, target, reason) / audit_entries(after, limit) / verify_chain()
store.run_retention(&RetentionPolicy, now_ns) -> RetentionReport
```

Times are UTC Unix nanoseconds as `i64`. Events from revoked nodes are refused.

## Test

```
cargo test -p store      # unit + integration (tests/store.rs) + proptest (operator fields never leak)
cargo clippy -p store --all-targets -- -D warnings
```
