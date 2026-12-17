//! SQLite offline queue (WAL). Every outgoing envelope is written here before it is
//! published; rows are deleted when the server's `ack` reports `seq >= row.seq` for that
//! node. Rows are re-sent in insertion order (`rowid`), which is per-node `seq` order.
//!
//! Caps: max rows, max payload bytes and max age. Over the cap, the oldest best-effort
//! (PSD) rows are dropped first, then the oldest event rows.

use crate::BusError;
use crate::keys::Stream;
use rfn_types::NodeId;
use rusqlite::{Connection, OptionalExtension, params};
use std::path::Path;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

/// Queue limits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QueueLimits {
    pub max_entries: u64,
    pub max_bytes: u64,
    /// Rows older than this are dropped on the next push (None = keep).
    pub max_age: Option<Duration>,
}

impl Default for QueueLimits {
    fn default() -> Self {
        // ~1 envelope/s/stream for a few nodes over several days; 256 MiB.
        Self {
            max_entries: 1_000_000,
            max_bytes: 256 * 1024 * 1024,
            max_age: Some(Duration::from_secs(7 * 86_400)),
        }
    }
}

/// One queued envelope.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Entry {
    pub id: i64,
    pub node: NodeId,
    pub seq: u64,
    pub stream: Stream,
    /// postcard-encoded `Envelope`.
    pub bytes: Vec<u8>,
}

/// What a push had to drop to stay within limits.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Dropped {
    pub best_effort: u64,
    pub events: u64,
    pub expired: u64,
}

/// The offline queue. Not `Sync`; wrap in a mutex to share.
pub struct OfflineQueue {
    conn: Connection,
    limits: QueueLimits,
}

impl std::fmt::Debug for OfflineQueue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("OfflineQueue")
            .field("limits", &self.limits)
            .finish_non_exhaustive()
    }
}

fn now_ns() -> i64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_nanos() as i64)
}

// SQLite integers are i64; store seq as its bit pattern so u64::MAX round-trips, and compare
// through an order-preserving mapping (flip the sign bit).
fn seq_to_sql(seq: u64) -> i64 {
    (seq ^ (1 << 63)) as i64
}
fn seq_from_sql(v: i64) -> u64 {
    (v as u64) ^ (1 << 63)
}

impl OfflineQueue {
    /// Open (or create) the queue file.
    pub fn open(path: &Path, limits: QueueLimits) -> Result<Self, BusError> {
        Self::init(Connection::open(path)?, limits)
    }

    /// In-memory queue (tests).
    pub fn in_memory(limits: QueueLimits) -> Result<Self, BusError> {
        Self::init(Connection::open_in_memory()?, limits)
    }

    fn init(conn: Connection, limits: QueueLimits) -> Result<Self, BusError> {
        conn.pragma_update(None, "journal_mode", "WAL")?;
        // NORMAL in WAL mode survives process crashes; a power cut can lose the last commits.
        conn.pragma_update(None, "synchronous", "NORMAL")?;
        conn.execute_batch(
            "CREATE TABLE IF NOT EXISTS outbox (
                id      INTEGER PRIMARY KEY AUTOINCREMENT,
                node    BLOB    NOT NULL,
                seq     INTEGER NOT NULL,
                stream  TEXT    NOT NULL,
                best_effort INTEGER NOT NULL,
                bytes   BLOB    NOT NULL,
                created_ns INTEGER NOT NULL,
                UNIQUE(node, seq)
            );
            CREATE INDEX IF NOT EXISTS outbox_be ON outbox(best_effort, id);
            CREATE INDEX IF NOT EXISTS outbox_created ON outbox(created_ns);",
        )?;
        Ok(Self { conn, limits })
    }

    /// Append an envelope. A duplicate `(node, seq)` is ignored (idempotent re-queue).
    pub fn push(
        &mut self,
        node: &NodeId,
        seq: u64,
        stream: Stream,
        bytes: &[u8],
    ) -> Result<Dropped, BusError> {
        let tx = self.conn.transaction()?;
        tx.execute(
            "INSERT OR IGNORE INTO outbox (node, seq, stream, best_effort, bytes, created_ns) VALUES (?1, ?2, ?3, ?4, ?5, ?6)",
            params![&node.0[..], seq_to_sql(seq), stream.as_str(), stream.is_best_effort(), bytes, now_ns()],
        )?;
        let mut dropped = Dropped::default();
        if let Some(age) = self.limits.max_age {
            let cutoff = now_ns().saturating_sub(age.as_nanos() as i64);
            // Never expire the row just written.
            dropped.expired = tx.execute(
                "DELETE FROM outbox WHERE created_ns < ?1 AND id != last_insert_rowid()",
                [cutoff],
            )? as u64;
        }
        for best_effort in [true, false] {
            loop {
                let (n, b): (i64, i64) = tx.query_row(
                    "SELECT COUNT(*), COALESCE(SUM(LENGTH(bytes)), 0) FROM outbox",
                    [],
                    |r| Ok((r.get(0)?, r.get(1)?)),
                )?;
                let (n, b) = (n as u64, b as u64);
                if n <= self.limits.max_entries && b <= self.limits.max_bytes {
                    break;
                }
                // Drop in batches of 1/16 of the overflow (at least one row) to keep this cheap.
                let over = n.saturating_sub(self.limits.max_entries).max(1);
                let batch = (over / 16).max(1).min(over) as i64;
                let removed = tx.execute(
                    "DELETE FROM outbox WHERE id IN (SELECT id FROM outbox WHERE best_effort = ?1 ORDER BY id LIMIT ?2)",
                    params![best_effort, batch],
                )? as u64;
                if removed == 0 {
                    break;
                }
                if best_effort {
                    dropped.best_effort += removed;
                } else {
                    dropped.events += removed;
                }
            }
        }
        tx.commit()?;
        if dropped != Dropped::default() {
            tracing::warn!(?dropped, "offline queue over limit, dropped entries");
        }
        Ok(dropped)
    }

    /// Delete every row of `node` with `seq <= acked`. Returns the number removed.
    pub fn ack(&mut self, node: &NodeId, acked: u64) -> Result<usize, BusError> {
        Ok(self.conn.execute(
            "DELETE FROM outbox WHERE node = ?1 AND seq <= ?2",
            params![&node.0[..], seq_to_sql(acked)],
        )?)
    }

    /// Up to `limit` rows with `id > after`, in insertion order.
    pub fn fetch_after(&self, after: i64, limit: usize) -> Result<Vec<Entry>, BusError> {
        let mut st = self.conn.prepare_cached(
            "SELECT id, node, seq, stream, bytes FROM outbox WHERE id > ?1 ORDER BY id LIMIT ?2",
        )?;
        let rows = st.query_map(params![after, limit as i64], |r| {
            let node: Vec<u8> = r.get(1)?;
            let stream: String = r.get(3)?;
            Ok((
                r.get::<_, i64>(0)?,
                node,
                r.get::<_, i64>(2)?,
                stream,
                r.get::<_, Vec<u8>>(4)?,
            ))
        })?;
        let mut out = Vec::new();
        for row in rows {
            let (id, node, seq, stream, bytes) = row?;
            let node: [u8; 16] = node
                .try_into()
                .map_err(|_| BusError::Corrupt("node id length"))?;
            let stream = Stream::parse(&stream).ok_or(BusError::Corrupt("stream name"))?;
            out.push(Entry {
                id,
                node: NodeId(node),
                seq: seq_from_sql(seq),
                stream,
                bytes,
            });
        }
        Ok(out)
    }

    /// Number of queued rows.
    pub fn len(&self) -> Result<u64, BusError> {
        Ok(self
            .conn
            .query_row("SELECT COUNT(*) FROM outbox", [], |r| r.get::<_, i64>(0))?
            as u64)
    }

    pub fn is_empty(&self) -> Result<bool, BusError> {
        Ok(self.len()? == 0)
    }

    /// Largest row id currently queued.
    pub fn max_id(&self) -> Result<Option<i64>, BusError> {
        Ok(self
            .conn
            .query_row("SELECT MAX(id) FROM outbox", [], |r| r.get(0))
            .optional()?
            .flatten())
    }

    /// Distinct nodes with queued rows (to re-subscribe to their acks after a restart).
    pub fn nodes(&self) -> Result<Vec<NodeId>, BusError> {
        let mut st = self.conn.prepare("SELECT DISTINCT node FROM outbox")?;
        let rows = st.query_map([], |r| r.get::<_, Vec<u8>>(0))?;
        rows.map(|r| {
            let v = r?;
            Ok(NodeId(
                v.try_into()
                    .map_err(|_| BusError::Corrupt("node id length"))?,
            ))
        })
        .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const A: NodeId = NodeId([1; 16]);
    const B: NodeId = NodeId([2; 16]);

    fn q(max_entries: u64) -> OfflineQueue {
        OfflineQueue::in_memory(QueueLimits {
            max_entries,
            max_bytes: u64::MAX,
            max_age: None,
        })
        .unwrap()
    }

    #[test]
    fn push_fetch_ack_order() {
        let mut q = q(100);
        for s in 1..=5 {
            q.push(&A, s, Stream::Det, &[s as u8]).unwrap();
            q.push(&B, s, Stream::Rid, &[0x10 + s as u8]).unwrap();
        }
        q.push(&A, 3, Stream::Det, &[99]).unwrap(); // duplicate ignored
        assert_eq!(q.len().unwrap(), 10);
        let all = q.fetch_after(0, 100).unwrap();
        assert_eq!(all.len(), 10);
        assert!(all.windows(2).all(|w| w[0].id < w[1].id));
        assert_eq!(
            all[0],
            Entry {
                id: all[0].id,
                node: A,
                seq: 1,
                stream: Stream::Det,
                bytes: vec![1]
            }
        );
        assert_eq!(q.ack(&A, 3).unwrap(), 3);
        assert_eq!(q.len().unwrap(), 7);
        let rest = q.fetch_after(0, 100).unwrap();
        assert!(rest.iter().all(|e| e.node == B || e.seq > 3));
        assert_eq!(q.fetch_after(all[5].id, 2).unwrap().len(), 2);
        let mut nodes = q.nodes().unwrap();
        nodes.sort();
        assert_eq!(nodes, vec![A, B]);
        q.ack(&A, u64::MAX).unwrap();
        q.ack(&B, 5).unwrap();
        assert!(q.is_empty().unwrap());
    }

    #[test]
    fn seq_ordering_full_range() {
        let mut q = q(100);
        for s in [
            0u64,
            1,
            i64::MAX as u64,
            i64::MAX as u64 + 1,
            u64::MAX - 1,
            u64::MAX,
        ] {
            q.push(&A, s, Stream::Det, &[]).unwrap();
        }
        assert_eq!(q.ack(&A, i64::MAX as u64).unwrap(), 3);
        let left: Vec<u64> = q
            .fetch_after(0, 10)
            .unwrap()
            .iter()
            .map(|e| e.seq)
            .collect();
        assert_eq!(left, vec![i64::MAX as u64 + 1, u64::MAX - 1, u64::MAX]);
    }

    #[test]
    fn cap_drops_psd_first() {
        let mut q = q(4);
        q.push(&A, 1, Stream::Det, &[1]).unwrap();
        q.push(&A, 2, Stream::Psd, &[2]).unwrap();
        q.push(&A, 3, Stream::Det, &[3]).unwrap();
        q.push(&A, 4, Stream::Psd, &[4]).unwrap();
        let d = q.push(&A, 5, Stream::Det, &[5]).unwrap();
        assert_eq!(
            d,
            Dropped {
                best_effort: 1,
                events: 0,
                expired: 0
            }
        );
        let d = q.push(&A, 6, Stream::Det, &[6]).unwrap();
        assert_eq!(d.best_effort, 1);
        // No PSD left: the oldest event goes.
        let d = q.push(&A, 7, Stream::Det, &[7]).unwrap();
        assert_eq!(
            d,
            Dropped {
                best_effort: 0,
                events: 1,
                expired: 0
            }
        );
        let seqs: Vec<u64> = q
            .fetch_after(0, 10)
            .unwrap()
            .iter()
            .map(|e| e.seq)
            .collect();
        assert_eq!(seqs, vec![3, 5, 6, 7]);
    }

    #[test]
    fn byte_cap_and_age() {
        let mut q = OfflineQueue::in_memory(QueueLimits {
            max_entries: 100,
            max_bytes: 10,
            max_age: None,
        })
        .unwrap();
        q.push(&A, 1, Stream::Det, &[0; 6]).unwrap();
        let d = q.push(&A, 2, Stream::Det, &[0; 6]).unwrap();
        assert_eq!(d.events, 1);
        assert_eq!(q.len().unwrap(), 1);

        let mut q = OfflineQueue::in_memory(QueueLimits {
            max_entries: 100,
            max_bytes: 1000,
            max_age: Some(Duration::ZERO),
        })
        .unwrap();
        q.push(&A, 1, Stream::Det, &[1]).unwrap();
        std::thread::sleep(Duration::from_millis(2));
        let d = q.push(&A, 2, Stream::Det, &[2]).unwrap();
        assert_eq!(d.expired, 1);
    }

    #[test]
    fn persists_across_reopen() {
        let dir = tempfile::tempdir().unwrap();
        let p = dir.path().join("q.sqlite");
        {
            let mut q = OfflineQueue::open(&p, QueueLimits::default()).unwrap();
            q.push(&A, 7, Stream::Health, b"x").unwrap();
        }
        let q = OfflineQueue::open(&p, QueueLimits::default()).unwrap();
        let e = q.fetch_after(0, 10).unwrap();
        assert_eq!(
            (e[0].seq, e[0].stream, e[0].bytes.as_slice()),
            (7, Stream::Health, &b"x"[..])
        );
        let mode: String = q
            .conn
            .query_row("PRAGMA journal_mode", [], |r| r.get(0))
            .unwrap();
        assert_eq!(mode, "wal");
    }
}
