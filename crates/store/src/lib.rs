//! Persistence for the RF awareness system (plan section 4.5 "Storage" and "Audit log").
//!
//! - SQLite via `sqlx` for Phase 0 and the hub ([`Store`]). A Postgres schema with daily
//!   partitions lives in `migrations/postgres/` for the server (TODO(phase1): Postgres backend).
//! - R5: operator ID and operator/controller location are stored only in the
//!   `personal_info` table. The only code that reads that table is
//!   [`PersonalInfoReader::read`], which appends an audit row *before* reading.
//! - Retention ([`Store::run_retention`]) deletes rows older than the configured policy
//!   (detections 30 days, personal info 7 days by default) and audits the run.
//! - The audit log is append-only (SQL triggers) and hash-chained
//!   (`hash = sha256(prev_hash || canonical(row))`); [`Store::verify_chain`] detects
//!   edited, deleted or reordered rows.
//!
//! Nothing in this crate logs personal info: [`rfn_types::PersonalInfo`] redacts `Debug`.

mod audit;
mod consent;
mod events;
mod nodes;
mod personal;
mod retention;

use std::str::FromStr;
use std::sync::Arc;
use std::time::{SystemTime, UNIX_EPOCH};

use sqlx::sqlite::{SqliteConnectOptions, SqliteJournalMode, SqlitePool, SqlitePoolOptions};

pub use audit::{AuditEntry, BrokenLink, ChainReport, GENESIS_HASH};
pub use consent::{ConsentRecord, ConsentScope, NewConsent};
pub use events::{
    AlertRecord, DetectionRecord, InsertOutcome, NewAlert, RidRecord, StoredEvent, event_kind,
    redacted_body,
};
pub use nodes::{NewNode, NodeRecord};
pub use personal::{PersonalInfoReader, PersonalRecord};
pub use retention::{RetentionPolicy, RetentionReport};

/// Errors from the store.
#[derive(Debug, thiserror::Error)]
pub enum StoreError {
    #[error("database error: {0}")]
    Db(#[from] sqlx::Error),
    #[error("migration error: {0}")]
    Migrate(#[from] sqlx::migrate::MigrateError),
    #[error("json error: {0}")]
    Json(#[from] serde_json::Error),
    #[error("value out of range for storage: {0}")]
    OutOfRange(&'static str),
    #[error("node {0} is revoked")]
    NodeRevoked(String),
    #[error("invalid argument: {0}")]
    Invalid(&'static str),
}

pub type Result<T, E = StoreError> = std::result::Result<T, E>;

/// Handle to the database. Cheap to clone.
#[derive(Clone)]
pub struct Store {
    pool: SqlitePool,
    /// Serialises audit appends so that two writers never chain onto the same head.
    /// TODO(phase1): with several server processes on Postgres, use an advisory lock.
    audit_lock: Arc<tokio::sync::Mutex<()>>,
}

impl Store {
    /// Open (creating if missing) a SQLite database file and run migrations.
    /// `":memory:"` opens a private in-memory database (single connection).
    pub async fn open_sqlite(path: &str) -> Result<Self> {
        let (opts, max_conns) = if path == ":memory:" {
            (SqliteConnectOptions::from_str("sqlite::memory:")?, 1)
        } else {
            (
                SqliteConnectOptions::new()
                    .filename(path)
                    .create_if_missing(true)
                    .journal_mode(SqliteJournalMode::Wal),
                4,
            )
        };
        let opts = opts.foreign_keys(true);
        let pool = SqlitePoolOptions::new()
            .max_connections(max_conns)
            .connect_with(opts)
            .await?;
        sqlx::migrate!("./migrations/sqlite").run(&pool).await?;
        Ok(Self {
            pool,
            audit_lock: Arc::new(tokio::sync::Mutex::new(())),
        })
    }

    /// The underlying pool (tests and admin tooling only).
    pub fn pool(&self) -> &SqlitePool {
        &self.pool
    }

    /// The only way to read personal information. Every read is audited first.
    pub fn personal_info_reader(&self) -> PersonalInfoReader<'_> {
        PersonalInfoReader::new(self)
    }
}

/// Current UTC time in Unix nanoseconds as stored (i64).
pub fn now_ns() -> i64 {
    let d = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default();
    i64::try_from(d.as_nanos()).unwrap_or(i64::MAX)
}

/// Nanoseconds per day.
pub const DAY_NS: i64 = 86_400 * 1_000_000_000;

pub(crate) fn to_i64(v: u64, what: &'static str) -> Result<i64> {
    i64::try_from(v).map_err(|_| StoreError::OutOfRange(what))
}

/// Lowercase hex of a node id (the form used in the database and the API).
pub fn node_hex(id: &rfn_types::NodeId) -> String {
    hex::encode(id.0)
}
