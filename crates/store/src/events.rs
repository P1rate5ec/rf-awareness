//! Events, Remote ID observations, detections and alerts.

use rfn_types::{Event, NodeId, Timestamp};
use serde::Serialize;
use sqlx::Row;

use crate::{Result, Store, StoreError, node_hex, to_i64};

/// Result of [`Store::insert_event`].
#[derive(Clone, Debug, PartialEq)]
pub enum InsertOutcome {
    Inserted(StoredEvent),
    /// `(node, seq)` already stored: a replay or a retransmission. Nothing written.
    Duplicate,
}

/// An event as stored and served. `body` never contains personal info (R5):
/// for Remote ID observations the operator fields are removed and replaced by
/// `has_operator_info` and `personal_info_id`.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct StoredEvent {
    pub id: i64,
    pub node_id: String,
    pub seq: i64,
    /// Node timestamp, clamped to `received_ns` (the retention clock).
    pub ts_ns: i64,
    pub time_quality: String,
    pub kind: String,
    pub body: serde_json::Value,
    pub received_ns: i64,
}

/// A stored RF detection.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, sqlx::FromRow)]
pub struct DetectionRecord {
    pub id: i64,
    pub event_id: i64,
    pub node_id: String,
    pub ts_ns: i64,
    pub band: String,
    pub center_hz: i64,
    pub bandwidth_hz: i64,
    pub power_cdb: i64,
    pub snr_cdb: i64,
    pub duration_us: i64,
    pub burst_rate_x100: i64,
    pub hopping: bool,
    pub class: String,
    pub confidence_milli: i64,
}

/// A stored Remote ID observation, without personal info. `personal_info_id` is an
/// opaque reference usable with [`crate::PersonalInfoReader`].
#[derive(Clone, Debug, PartialEq, Eq, Serialize, sqlx::FromRow)]
pub struct RidRecord {
    pub id: i64,
    pub event_id: i64,
    pub node_id: String,
    pub ts_ns: i64,
    pub transport: String,
    pub rssi_dbm: i64,
    pub channel: i64,
    pub uas_id_type: String,
    pub uas_id: String,
    pub lat_e7: Option<i64>,
    pub lon_e7: Option<i64>,
    pub alt_dm: Option<i64>,
    pub speed_cms: Option<i64>,
    pub track_cdeg: Option<i64>,
    pub vertical_speed_cms: Option<i64>,
    pub personal_info_id: Option<i64>,
}

/// An alert to store (produced by the alerts engine, wired in by the integrator).
#[derive(Clone, Debug, PartialEq, Eq, serde::Deserialize, Serialize)]
pub struct NewAlert {
    pub ts_ns: i64,
    pub rule_id: String,
    pub severity: String,
    pub message: String,
    pub track_ref: Option<String>,
}

/// A stored alert.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, sqlx::FromRow)]
pub struct AlertRecord {
    pub id: i64,
    pub ts_ns: i64,
    pub rule_id: String,
    pub severity: String,
    pub message: String,
    pub track_ref: Option<String>,
    pub acked: bool,
}

/// Short kind name of an event, as stored in `events.kind`.
pub fn event_kind(ev: &Event) -> &'static str {
    match ev {
        Event::RidObservation(_) => "rid",
        Event::RfDetection(_) => "detection",
        Event::ChannelStats(_) => "channel_stats",
        Event::FloorRise(_) => "floor_rise",
        Event::Health(_) => "health",
        Event::LinkTelemetry(_) => "link_telemetry",
        Event::GnssStatus(_) => "gnss_status",
        Event::LinkHealth(_) => "link_health",
    }
}

/// JSON body of an event with all personal info removed (R5).
pub fn redacted_body(ev: &Event, personal_info_id: Option<i64>) -> Result<serde_json::Value> {
    Ok(match ev {
        Event::RidObservation(r) => {
            let has = r.operator_id.is_some() || r.operator_position.is_some();
            let mut clean = r.clone();
            clean.operator_id = None;
            clean.operator_position = None;
            let mut v = serde_json::to_value(&clean)?;
            if let Some(o) = v.as_object_mut() {
                o.remove("operator_id");
                o.remove("operator_position");
                o.insert("has_operator_info".into(), has.into());
                o.insert("personal_info_id".into(), personal_info_id.into());
            }
            v
        }
        Event::RfDetection(d) => serde_json::to_value(d)?,
        Event::ChannelStats(c) => serde_json::to_value(c)?,
        Event::FloorRise(f) => serde_json::to_value(f)?,
        Event::Health(h) => serde_json::to_value(h)?,
        // Own-fleet data (plan 14, R13): vehicle names and positions come from the
        // operator's own logs and carry no third-party personal information.
        Event::LinkTelemetry(l) => serde_json::to_value(l)?,
        Event::GnssStatus(g) => serde_json::to_value(g)?,
        Event::LinkHealth(l) => serde_json::to_value(l)?,
    })
}

fn row_to_event(r: sqlx::sqlite::SqliteRow) -> Result<StoredEvent> {
    let body: String = r.try_get("body_json")?;
    Ok(StoredEvent {
        id: r.try_get("id")?,
        node_id: r.try_get("node_id")?,
        seq: r.try_get("seq")?,
        ts_ns: r.try_get("ts_ns")?,
        time_quality: r.try_get("time_quality")?,
        kind: r.try_get("kind")?,
        body: serde_json::from_str(&body)?,
        received_ns: r.try_get("received_ns")?,
    })
}

impl Store {
    /// Store one already-verified event. Refuses events from revoked nodes; a repeated
    /// `(node, seq)` is reported as [`InsertOutcome::Duplicate`] and not stored again.
    ///
    /// Remote ID operator fields go to `personal_info` only; nothing else keeps them.
    pub async fn insert_event(
        &self,
        node: NodeId,
        seq: u64,
        ts: Timestamp,
        ev: &Event,
        received_ns: i64,
    ) -> Result<InsertOutcome> {
        let node_id = node_hex(&node);
        let seq = to_i64(seq, "seq")?;
        // Retention clock (R5): every stored row's `ts_ns` is the node timestamp, but never
        // later than the server's receive time, so a node clock that runs ahead
        // (free-running, spoofed GNSS, bad NTP) cannot keep any row past its retention
        // limit. Retention deletes by `ts_ns` (and Postgres partitions by it).
        let ts_ns = to_i64(ts.unix_ns, "timestamp")?.min(received_ns);
        let mut tx = self.pool.begin().await?;

        let revoked: Option<i64> = sqlx::query_scalar("SELECT revoked FROM nodes WHERE id = ?")
            .bind(&node_id)
            .fetch_optional(&mut *tx)
            .await?;
        if revoked.unwrap_or(0) != 0 {
            return Err(StoreError::NodeRevoked(node_id));
        }
        let dup: Option<i64> =
            sqlx::query_scalar("SELECT id FROM events WHERE node_id = ? AND seq = ?")
                .bind(&node_id)
                .bind(seq)
                .fetch_optional(&mut *tx)
                .await?;
        if dup.is_some() {
            return Ok(InsertOutcome::Duplicate);
        }

        // Personal info first, so the redacted body can carry its opaque id.
        let mut personal_id = None;
        if let Event::RidObservation(r) = ev
            && (r.operator_id.is_some() || r.operator_position.is_some())
        {
            // Writing is not a read: R5 audits reads. Values are never logged.
            let op_id = r
                .operator_id
                .as_ref()
                .map(|p| p.expose().as_str().to_owned());
            let op_pos = r.operator_position.as_ref().map(|p| *p.expose());
            let id: i64 = sqlx::query_scalar(
                "INSERT INTO personal_info (ts_ns, operator_id, op_lat_e7, op_lon_e7, op_alt_dm) \
                 VALUES (?, ?, ?, ?, ?) RETURNING id",
            )
            // Already clamped to the receive time (retention clock, see above).
            .bind(ts_ns)
            .bind(op_id)
            .bind(op_pos.map(|p| p.lat_e7))
            .bind(op_pos.map(|p| p.lon_e7))
            .bind(op_pos.and_then(|p| p.alt_dm))
            .fetch_one(&mut *tx)
            .await?;
            personal_id = Some(id);
        }

        let kind = event_kind(ev);
        let body = redacted_body(ev, personal_id)?;
        let tq = format!("{:?}", ts.quality);
        let event_id: i64 = sqlx::query_scalar(
            "INSERT INTO events (node_id, seq, ts_ns, time_quality, kind, body_json, received_ns) \
             VALUES (?, ?, ?, ?, ?, ?, ?) RETURNING id",
        )
        .bind(&node_id)
        .bind(seq)
        .bind(ts_ns)
        .bind(&tq)
        .bind(kind)
        .bind(body.to_string())
        .bind(received_ns)
        .fetch_one(&mut *tx)
        .await?;

        match ev {
            Event::RidObservation(r) => {
                sqlx::query(
                    "INSERT INTO rid_observations (event_id, node_id, ts_ns, transport, rssi_dbm, channel, \
                     uas_id_type, uas_id, lat_e7, lon_e7, alt_dm, speed_cms, track_cdeg, vertical_speed_cms, \
                     personal_info_id) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)",
                )
                .bind(event_id)
                .bind(&node_id)
                .bind(ts_ns)
                .bind(format!("{:?}", r.transport))
                .bind(i64::from(r.rssi_dbm))
                .bind(i64::from(r.channel))
                .bind(format!("{:?}", r.uas_id_type))
                .bind(r.uas_id.as_str())
                .bind(r.ua_position.map(|p| p.lat_e7))
                .bind(r.ua_position.map(|p| p.lon_e7))
                .bind(r.ua_position.and_then(|p| p.alt_dm))
                .bind(r.speed_cms.map(i64::from))
                .bind(r.track_cdeg.map(i64::from))
                .bind(r.vertical_speed_cms.map(i64::from))
                .bind(personal_id)
                .execute(&mut *tx)
                .await?;
            }
            Event::RfDetection(d) => {
                sqlx::query(
                    "INSERT INTO detections (event_id, node_id, ts_ns, band, center_hz, bandwidth_hz, power_cdb, \
                     snr_cdb, duration_us, burst_rate_x100, hopping, class, confidence_milli) \
                     VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)",
                )
                .bind(event_id)
                .bind(&node_id)
                .bind(ts_ns)
                .bind(format!("{:?}", d.band))
                .bind(to_i64(d.center_hz, "center_hz")?)
                .bind(i64::from(d.bandwidth_hz))
                .bind(i64::from(d.power_cdb))
                .bind(i64::from(d.snr_cdb))
                .bind(i64::from(d.duration_us))
                .bind(i64::from(d.burst_rate_x100))
                .bind(d.hopping)
                .bind(format!("{:?}", d.class))
                .bind(i64::from(d.confidence_milli))
                .execute(&mut *tx)
                .await?;
            }
            Event::ChannelStats(_)
            | Event::FloorRise(_)
            | Event::Health(_)
            | Event::LinkTelemetry(_)
            | Event::GnssStatus(_)
            | Event::LinkHealth(_) => {}
        }

        sqlx::query(
            "UPDATE nodes SET last_seen_ns = MAX(COALESCE(last_seen_ns, 0), ?) WHERE id = ?",
        )
        .bind(received_ns)
        .bind(&node_id)
        .execute(&mut *tx)
        .await?;
        tx.commit().await?;

        Ok(InsertOutcome::Inserted(StoredEvent {
            id: event_id,
            node_id,
            seq,
            ts_ns,
            time_quality: tq,
            kind: kind.to_owned(),
            body,
            received_ns,
        }))
    }

    /// Events with `ts_ns >= since_ns`, oldest first.
    pub async fn events_since(&self, since_ns: i64, limit: i64) -> Result<Vec<StoredEvent>> {
        let rows = sqlx::query("SELECT * FROM events WHERE ts_ns >= ? ORDER BY ts_ns, id LIMIT ?")
            .bind(since_ns)
            .bind(limit)
            .fetch_all(&self.pool)
            .await?;
        rows.into_iter().map(row_to_event).collect()
    }

    pub async fn detections_since(
        &self,
        since_ns: i64,
        limit: i64,
    ) -> Result<Vec<DetectionRecord>> {
        Ok(
            sqlx::query_as("SELECT * FROM detections WHERE ts_ns >= ? ORDER BY ts_ns, id LIMIT ?")
                .bind(since_ns)
                .bind(limit)
                .fetch_all(&self.pool)
                .await?,
        )
    }

    pub async fn rid_observations_since(
        &self,
        since_ns: i64,
        limit: i64,
    ) -> Result<Vec<RidRecord>> {
        Ok(sqlx::query_as(
            "SELECT * FROM rid_observations WHERE ts_ns >= ? ORDER BY ts_ns, id LIMIT ?",
        )
        .bind(since_ns)
        .bind(limit)
        .fetch_all(&self.pool)
        .await?)
    }

    pub async fn insert_alert(&self, a: &NewAlert) -> Result<AlertRecord> {
        let id: i64 = sqlx::query_scalar(
            "INSERT INTO alerts (ts_ns, rule_id, severity, message, track_ref) VALUES (?, ?, ?, ?, ?) RETURNING id",
        )
        .bind(a.ts_ns)
        .bind(&a.rule_id)
        .bind(&a.severity)
        .bind(&a.message)
        .bind(&a.track_ref)
        .fetch_one(&self.pool)
        .await?;
        Ok(AlertRecord {
            id,
            ts_ns: a.ts_ns,
            rule_id: a.rule_id.clone(),
            severity: a.severity.clone(),
            message: a.message.clone(),
            track_ref: a.track_ref.clone(),
            acked: false,
        })
    }

    pub async fn alerts_since(&self, since_ns: i64, limit: i64) -> Result<Vec<AlertRecord>> {
        Ok(
            sqlx::query_as("SELECT * FROM alerts WHERE ts_ns >= ? ORDER BY ts_ns, id LIMIT ?")
                .bind(since_ns)
                .bind(limit)
                .fetch_all(&self.pool)
                .await?,
        )
    }
}
