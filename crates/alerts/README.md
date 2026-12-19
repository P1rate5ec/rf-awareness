# alerts

Alert rule engine and alert sinks (plan sections 4.5 "Alert rules" and 4.7). Library only; the
server wires it to fusion output and its configuration.

## Rules (TOML)

See the doc comment in `src/config.rs` for a full example. Rule kinds:

| kind | fires when | dedup subject |
|---|---|---|
| `drone_without_remote_id` | `Track::is_non_cooperative()` for >= `min_duration_s`, optional `bands` filter | track |
| `drone_in_zone` | non-tentative RID track position inside `polygon` (`[lat, lon]` list; edges/vertices count as inside); `include_rf_emitters` to also test coarse RF centroids | track |
| `floor_rise` | `FloorRise` event with delta >= `min_delta_db` and duration >= `min_duration_ms`, optional `bands` | node + band |
| `node_offline` | no `Health` event for `timeout_s` from a watched node (one alert per outage) | node |

Common fields: `id`, `severity` (info/low/medium/high/critical), `cooldown_s` (default 120: same
rule + subject fires at most once per cooldown), `sinks`, `respect_quiet_hours` (default true).
`[quiet_hours]` (`start`, `end` "HH:MM" local, `utc_offset_minutes`, `min_severity`) suppresses
alerts below `min_severity` during the window.

## Engine

```rust
let mut eng = AlertEngine::new(AlertConfig::from_toml(text)?);
eng.name_nodes(fusion.registry());
eng.watch_node(node_id, "n1", now);            // for node_offline
let a = eng.on_track_update(&track_update);    // drone_without_remote_id, drone_in_zone
let a = eng.on_event(&verified_event);         // floor_rise; Health resets offline clocks
let a = eng.tick(now);                         // node_offline
```

## Sinks

`AlertSink` (async): `LogSink` (tracing), `WebhookSink` (JSON POST via reqwest: the generic
route to a customer's PTT gateway or bridge; text only, it never keys a radio), and
`SmsSink<G: SmsGateway>` / `EmailSink<T: EmailTransport>` over stub traits (the `Unconfigured`
stub returns `NotImplemented`; TODO(phase1): Twilio-style SMS, SMTP via lettre, Zello channel
API, web push). `SinkRouter` delivers to the sinks named in `Alert::sinks`.

**Privacy (R5):** alert `title`/`text` never contain operator ID or location, and `Alert`
serialises without them. No sink ever sends personal information, whatever role it is
configured with (`docs/privacy-defaults.md`): the webhook body has no `operator` object, and a
`WebhookConfig` with `include_personal_info = true` is refused by `WebhookSink::new`
(`SinkError::Config`). Exact operator data is only available through the audited investigator
API. `LogSink` never logs personal information.

## Test

```
cargo test -p alerts
cargo clippy -p alerts --all-targets -- -D warnings
```
Tests cover config validation, once-per-cooldown firing for an RF-only emitter (end to end through
`fusion`), RID-matched emitters not firing, geofence edge cases (edges, vertices, concave,
degenerate) plus a property test, floor rise thresholds, node offline, quiet hours, and the
webhook sink against a local HTTP server (default no personal info, investigator opt-in, HTTP
and transport errors).
