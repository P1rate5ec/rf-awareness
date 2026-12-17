-- RF awareness store, Postgres schema (server, Phase 1+). NOT exercised by tests yet:
-- Phase 0 tests run on SQLite only. TODO(phase1): Postgres backend in `store` + CI job.
--
-- Same logical schema as migrations/sqlite/0001_init.sql. High-volume tables are
-- declaratively partitioned by day on ts_ns (UTC ns since epoch), so retention drops
-- whole partitions (plan 4.5, R5). The partition key must be part of every unique key.

CREATE TABLE nodes (
    id           TEXT PRIMARY KEY,
    name         TEXT NOT NULL,
    lat_e7       INTEGER,
    lon_e7       INTEGER,
    alt_dm       INTEGER,
    public_key   BYTEA NOT NULL,
    revoked      BOOLEAN NOT NULL DEFAULT FALSE,
    last_seen_ns BIGINT
);

CREATE TABLE events (
    id           BIGINT GENERATED ALWAYS AS IDENTITY,
    node_id      TEXT NOT NULL,
    seq          BIGINT NOT NULL,
    ts_ns        BIGINT NOT NULL,
    time_quality TEXT NOT NULL,
    kind         TEXT NOT NULL,
    body_json    JSONB NOT NULL,          -- never contains personal info (R5)
    received_ns  BIGINT NOT NULL,
    PRIMARY KEY (id, ts_ns),
    UNIQUE (node_id, seq, ts_ns)          -- replay dedup also checked in code across partitions
) PARTITION BY RANGE (ts_ns);

CREATE TABLE personal_info (
    id          BIGINT GENERATED ALWAYS AS IDENTITY,
    ts_ns       BIGINT NOT NULL,
    operator_id TEXT,
    op_lat_e7   INTEGER,
    op_lon_e7   INTEGER,
    op_alt_dm   INTEGER,
    PRIMARY KEY (id, ts_ns)
) PARTITION BY RANGE (ts_ns);

-- No FK to personal_info: partitions are dropped independently (7 days vs 30 days);
-- a dangling personal_info_id simply reads as "not found" (and is still audited).
CREATE TABLE rid_observations (
    id                 BIGINT GENERATED ALWAYS AS IDENTITY,
    event_id           BIGINT NOT NULL,
    node_id            TEXT NOT NULL,
    ts_ns              BIGINT NOT NULL,
    transport          TEXT NOT NULL,
    rssi_dbm           SMALLINT NOT NULL,
    channel            SMALLINT NOT NULL,
    uas_id_type        TEXT NOT NULL,
    uas_id             TEXT NOT NULL,
    lat_e7             INTEGER,
    lon_e7             INTEGER,
    alt_dm             INTEGER,
    speed_cms          INTEGER,
    track_cdeg         INTEGER,
    vertical_speed_cms INTEGER,
    personal_info_id   BIGINT,
    PRIMARY KEY (id, ts_ns)
) PARTITION BY RANGE (ts_ns);
CREATE INDEX ON rid_observations (uas_id, ts_ns);

CREATE TABLE detections (
    id               BIGINT GENERATED ALWAYS AS IDENTITY,
    event_id         BIGINT NOT NULL,
    node_id          TEXT NOT NULL,
    ts_ns            BIGINT NOT NULL,
    band             TEXT NOT NULL,
    center_hz        BIGINT NOT NULL,
    bandwidth_hz     BIGINT NOT NULL,
    power_cdb        INTEGER NOT NULL,
    snr_cdb          INTEGER NOT NULL,
    duration_us      BIGINT NOT NULL,
    burst_rate_x100  INTEGER NOT NULL,
    hopping          BOOLEAN NOT NULL,
    class            TEXT NOT NULL,
    confidence_milli INTEGER NOT NULL,
    PRIMARY KEY (id, ts_ns)
) PARTITION BY RANGE (ts_ns);

CREATE TABLE alerts (
    id        BIGINT GENERATED ALWAYS AS IDENTITY PRIMARY KEY,
    ts_ns     BIGINT NOT NULL,
    rule_id   TEXT NOT NULL,
    severity  TEXT NOT NULL,
    message   TEXT NOT NULL,
    track_ref TEXT,
    acked     BOOLEAN NOT NULL DEFAULT FALSE
);
CREATE INDEX ON alerts (ts_ns);

CREATE TABLE audit_log (
    id        BIGINT PRIMARY KEY,          -- assigned by the writer (chain position)
    ts_ns     BIGINT NOT NULL,
    actor     TEXT NOT NULL,
    action    TEXT NOT NULL,
    target    TEXT NOT NULL,
    reason    TEXT NOT NULL,
    prev_hash BYTEA NOT NULL,
    hash      BYTEA NOT NULL
);

CREATE FUNCTION rfn_audit_append_only() RETURNS trigger LANGUAGE plpgsql AS $$
BEGIN
    RAISE EXCEPTION 'audit_log is append-only';
END $$;
CREATE TRIGGER audit_log_append_only BEFORE UPDATE OR DELETE ON audit_log
    FOR EACH ROW EXECUTE FUNCTION rfn_audit_append_only();
-- Also: REVOKE UPDATE, DELETE, TRUNCATE ON audit_log FROM <app role>; (deployment step)

CREATE TABLE consent_records (
    id           BIGINT GENERATED ALWAYS AS IDENTITY PRIMARY KEY,
    channel      TEXT NOT NULL,
    customer     TEXT NOT NULL,
    granted_by   TEXT NOT NULL,
    document_ref TEXT NOT NULL,
    scope        TEXT NOT NULL CHECK (scope IN ('metadata', 'content')),
    granted_ns   BIGINT NOT NULL,
    revoked_ns   BIGINT
);
CREATE INDEX ON consent_records (channel);

-- Daily partitions. Partition names: <table>_pYYYYMMDD (UTC day).
CREATE FUNCTION rfn_ensure_partitions(days_back INTEGER, days_ahead INTEGER)
RETURNS void LANGUAGE plpgsql AS $$
DECLARE
    t   TEXT;
    d   DATE;
    lo  BIGINT;
    hi  BIGINT;
BEGIN
    FOREACH t IN ARRAY ARRAY['events', 'personal_info', 'rid_observations', 'detections'] LOOP
        FOR d IN SELECT generate_series(current_date - days_back, current_date + days_ahead, interval '1 day')::date LOOP
            lo := (extract(epoch FROM d::timestamp AT TIME ZONE 'UTC')::BIGINT) * 1000000000;
            hi := lo + 86400::BIGINT * 1000000000;
            EXECUTE format(
                'CREATE TABLE IF NOT EXISTS %I PARTITION OF %I FOR VALUES FROM (%s) TO (%s)',
                t || '_p' || to_char(d, 'YYYYMMDD'), t, lo, hi);
        END LOOP;
    END LOOP;
END $$;

-- Drop every daily partition of `tbl` that ends at or before `cutoff_ns`.
-- Returns the number of partitions dropped. The caller writes the audit row.
CREATE FUNCTION rfn_drop_partitions_before(tbl TEXT, cutoff_ns BIGINT)
RETURNS INTEGER LANGUAGE plpgsql AS $$
DECLARE
    p       RECORD;
    dropped INTEGER := 0;
    day_end BIGINT;
BEGIN
    FOR p IN
        SELECT c.relname
        FROM pg_inherits i
        JOIN pg_class c ON c.oid = i.inhrelid
        JOIN pg_class parent ON parent.oid = i.inhparent
        WHERE parent.relname = tbl AND c.relname ~ ('^' || tbl || '_p[0-9]{8}$')
    LOOP
        day_end := (extract(epoch FROM (to_date(right(p.relname, 8), 'YYYYMMDD') + 1)::timestamp
                    AT TIME ZONE 'UTC')::BIGINT) * 1000000000;
        IF day_end <= cutoff_ns THEN
            EXECUTE format('DROP TABLE %I', p.relname);
            dropped := dropped + 1;
        END IF;
    END LOOP;
    RETURN dropped;
END $$;

SELECT rfn_ensure_partitions(31, 7);
