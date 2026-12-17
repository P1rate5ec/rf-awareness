-- RF awareness store, SQLite schema (Phase 0 and hub).
-- All times are UTC nanoseconds since the Unix epoch (INTEGER, i64).
-- R5: operator ID and operator/controller location live ONLY in `personal_info`,
-- which has its own (shorter) retention and is read only via the audited
-- PersonalInfoReader.

CREATE TABLE nodes (
    id           TEXT PRIMARY KEY,          -- NodeId, 32 lowercase hex chars
    name         TEXT NOT NULL,
    lat_e7       INTEGER,
    lon_e7       INTEGER,
    alt_dm       INTEGER,
    public_key   BLOB NOT NULL,             -- Ed25519 public key, 32 bytes
    revoked      INTEGER NOT NULL DEFAULT 0,
    last_seen_ns INTEGER
);

-- Every verified envelope, with a body that never contains personal info.
CREATE TABLE events (
    id           INTEGER PRIMARY KEY AUTOINCREMENT,
    node_id      TEXT NOT NULL,
    seq          INTEGER NOT NULL,
    ts_ns        INTEGER NOT NULL,
    time_quality TEXT NOT NULL,
    kind         TEXT NOT NULL,
    body_json    TEXT NOT NULL,
    received_ns  INTEGER NOT NULL,
    UNIQUE (node_id, seq)
);
CREATE INDEX events_ts ON events (ts_ns);

-- Operator fields from Remote ID (R5). Retention default 7 days.
CREATE TABLE personal_info (
    id              INTEGER PRIMARY KEY AUTOINCREMENT,
    ts_ns           INTEGER NOT NULL,
    operator_id     TEXT,
    op_lat_e7       INTEGER,
    op_lon_e7       INTEGER,
    op_alt_dm       INTEGER
);
CREATE INDEX personal_info_ts ON personal_info (ts_ns);

CREATE TABLE rid_observations (
    id                 INTEGER PRIMARY KEY AUTOINCREMENT,
    event_id           INTEGER NOT NULL,  -- events.id (no FK: tables have independent retention)
    node_id            TEXT NOT NULL,
    ts_ns              INTEGER NOT NULL,
    transport          TEXT NOT NULL,
    rssi_dbm           INTEGER NOT NULL,
    channel            INTEGER NOT NULL,
    uas_id_type        TEXT NOT NULL,
    uas_id             TEXT NOT NULL,
    lat_e7             INTEGER,
    lon_e7             INTEGER,
    alt_dm             INTEGER,
    speed_cms          INTEGER,
    track_cdeg         INTEGER,
    vertical_speed_cms INTEGER,
    personal_info_id   INTEGER REFERENCES personal_info (id) ON DELETE SET NULL
);
CREATE INDEX rid_observations_ts ON rid_observations (ts_ns);

CREATE TABLE detections (
    id               INTEGER PRIMARY KEY AUTOINCREMENT,
    event_id         INTEGER NOT NULL,  -- events.id (no FK: tables have independent retention)
    node_id          TEXT NOT NULL,
    ts_ns            INTEGER NOT NULL,
    band             TEXT NOT NULL,
    center_hz        INTEGER NOT NULL,
    bandwidth_hz     INTEGER NOT NULL,
    power_cdb        INTEGER NOT NULL,
    snr_cdb          INTEGER NOT NULL,
    duration_us      INTEGER NOT NULL,
    burst_rate_x100  INTEGER NOT NULL,
    hopping          INTEGER NOT NULL,
    class            TEXT NOT NULL,
    confidence_milli INTEGER NOT NULL
);
CREATE INDEX detections_ts ON detections (ts_ns);

CREATE TABLE alerts (
    id        INTEGER PRIMARY KEY AUTOINCREMENT,
    ts_ns     INTEGER NOT NULL,
    rule_id   TEXT NOT NULL,
    severity  TEXT NOT NULL,
    message   TEXT NOT NULL,
    track_ref TEXT,
    acked     INTEGER NOT NULL DEFAULT 0
);
CREATE INDEX alerts_ts ON alerts (ts_ns);

-- Append-only, hash-chained: hash = sha256(prev_hash || canonical(row)).
CREATE TABLE audit_log (
    id        INTEGER PRIMARY KEY AUTOINCREMENT,
    ts_ns     INTEGER NOT NULL,
    actor     TEXT NOT NULL,
    action    TEXT NOT NULL,
    target    TEXT NOT NULL,
    reason    TEXT NOT NULL,
    prev_hash BLOB NOT NULL,
    hash      BLOB NOT NULL
);
CREATE TRIGGER audit_log_no_update BEFORE UPDATE ON audit_log
BEGIN SELECT RAISE(ABORT, 'audit_log is append-only'); END;
CREATE TRIGGER audit_log_no_delete BEFORE DELETE ON audit_log
BEGIN SELECT RAISE(ABORT, 'audit_log is append-only'); END;

-- R6: written consent per customer PTT channel.
CREATE TABLE consent_records (
    id           INTEGER PRIMARY KEY AUTOINCREMENT,
    channel      TEXT NOT NULL,
    customer     TEXT NOT NULL,
    granted_by   TEXT NOT NULL,
    document_ref TEXT NOT NULL,
    scope        TEXT NOT NULL,        -- 'metadata' | 'content'
    granted_ns   INTEGER NOT NULL,
    revoked_ns   INTEGER
);
CREATE INDEX consent_records_channel ON consent_records (channel);
