//! Append-only, hash-chained audit log (plan 4.5 "Audit log", R5).

use serde::Serialize;
use sha2::{Digest, Sha256};
use sqlx::Row;

use crate::{Result, Store, StoreError};

/// `prev_hash` of the first row.
pub const GENESIS_HASH: [u8; 32] = [0u8; 32];

/// One audit row.
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub struct AuditEntry {
    pub id: i64,
    pub ts_ns: i64,
    pub actor: String,
    pub action: String,
    pub target: String,
    pub reason: String,
    #[serde(serialize_with = "ser_hex")]
    pub prev_hash: [u8; 32],
    #[serde(serialize_with = "ser_hex")]
    pub hash: [u8; 32],
}

fn ser_hex<S: serde::Serializer>(v: &[u8; 32], s: S) -> std::result::Result<S::Ok, S::Error> {
    s.serialize_str(&hex::encode(v))
}

/// Result of [`Store::verify_chain`].
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub struct ChainReport {
    /// Rows checked (up to and excluding the first broken one).
    pub rows: u64,
    /// Hash of the last good row (hex); `GENESIS_HASH` when empty.
    pub head: String,
    /// First broken link, if any.
    pub broken: Option<BrokenLink>,
}

impl ChainReport {
    pub fn is_valid(&self) -> bool {
        self.broken.is_none()
    }
}

/// Where and why the chain is broken.
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub struct BrokenLink {
    pub row_id: i64,
    /// `"prev_hash"`: the row does not chain onto the row before it (a row was
    /// deleted, inserted or reordered). `"hash"`: the row's content was altered.
    pub kind: &'static str,
}

/// Canonical byte encoding of a row's content (everything except the hashes).
/// Length-prefixed, so field boundaries cannot be shifted.
fn canonical(
    id: i64,
    ts_ns: i64,
    actor: &str,
    action: &str,
    target: &str,
    reason: &str,
) -> Vec<u8> {
    let mut out = Vec::with_capacity(64 + actor.len() + action.len() + target.len() + reason.len());
    out.extend_from_slice(&id.to_be_bytes());
    out.extend_from_slice(&ts_ns.to_be_bytes());
    for s in [actor, action, target, reason] {
        // Field lengths are bounded by SQLite's max string length (< 2^31).
        out.extend_from_slice(&(s.len() as u64).to_be_bytes());
        out.extend_from_slice(s.as_bytes());
    }
    out
}

/// `sha256(prev_hash || canonical(row))`.
pub(crate) fn chain_hash(
    prev: &[u8; 32],
    id: i64,
    ts_ns: i64,
    actor: &str,
    action: &str,
    target: &str,
    reason: &str,
) -> [u8; 32] {
    let mut h = Sha256::new();
    h.update(prev);
    h.update(canonical(id, ts_ns, actor, action, target, reason));
    h.finalize().into()
}

fn blob32(v: Vec<u8>) -> [u8; 32] {
    let mut out = [0u8; 32];
    if v.len() == 32 {
        out.copy_from_slice(&v);
    }
    // A wrong-length blob yields all zeros, which can never verify: the chain check reports it.
    out
}

impl Store {
    /// Append a row to the audit log. Never pass personal info in any field (R5):
    /// refer to it by id (e.g. `target = "personal_info:42"`).
    pub async fn append_audit(
        &self,
        ts_ns: i64,
        actor: &str,
        action: &str,
        target: &str,
        reason: &str,
    ) -> Result<AuditEntry> {
        if actor.is_empty() || action.is_empty() {
            return Err(StoreError::Invalid(
                "audit actor and action must be non-empty",
            ));
        }
        let _g = self.audit_lock.lock().await;
        let mut tx = self.pool.begin().await?;
        let last = sqlx::query("SELECT id, hash FROM audit_log ORDER BY id DESC LIMIT 1")
            .fetch_optional(&mut *tx)
            .await?;
        let (prev_id, prev_hash) = match last {
            Some(r) => (r.try_get::<i64, _>("id")?, blob32(r.try_get("hash")?)),
            None => (0, GENESIS_HASH),
        };
        let id = prev_id + 1;
        let hash = chain_hash(&prev_hash, id, ts_ns, actor, action, target, reason);
        sqlx::query(
            "INSERT INTO audit_log (id, ts_ns, actor, action, target, reason, prev_hash, hash) \
             VALUES (?, ?, ?, ?, ?, ?, ?, ?)",
        )
        .bind(id)
        .bind(ts_ns)
        .bind(actor)
        .bind(action)
        .bind(target)
        .bind(reason)
        .bind(prev_hash.as_slice())
        .bind(hash.as_slice())
        .execute(&mut *tx)
        .await?;
        tx.commit().await?;
        Ok(AuditEntry {
            id,
            ts_ns,
            actor: actor.to_owned(),
            action: action.to_owned(),
            target: target.to_owned(),
            reason: reason.to_owned(),
            prev_hash,
            hash,
        })
    }

    /// Audit rows with `id > after_id`, oldest first.
    pub async fn audit_entries(&self, after_id: i64, limit: i64) -> Result<Vec<AuditEntry>> {
        let rows = sqlx::query(
            "SELECT id, ts_ns, actor, action, target, reason, prev_hash, hash FROM audit_log \
             WHERE id > ? ORDER BY id LIMIT ?",
        )
        .bind(after_id)
        .bind(limit)
        .fetch_all(&self.pool)
        .await?;
        rows.into_iter()
            .map(|r| {
                Ok(AuditEntry {
                    id: r.try_get("id")?,
                    ts_ns: r.try_get("ts_ns")?,
                    actor: r.try_get("actor")?,
                    action: r.try_get("action")?,
                    target: r.try_get("target")?,
                    reason: r.try_get("reason")?,
                    prev_hash: blob32(r.try_get("prev_hash")?),
                    hash: blob32(r.try_get("hash")?),
                })
            })
            .collect()
    }

    /// Walk the whole audit log and check every link.
    ///
    /// Detects altered rows, deleted rows (except deleting a suffix, which needs the
    /// externally stored head: TODO(phase1) nightly job writes the head to a separate
    /// file and this compares against it), inserted and reordered rows.
    pub async fn verify_chain(&self) -> Result<ChainReport> {
        let mut prev = GENESIS_HASH;
        let mut rows = 0u64;
        let mut after = 0i64;
        loop {
            let page = self.audit_entries(after, 1000).await?;
            if page.is_empty() {
                break;
            }
            for e in &page {
                if e.prev_hash != prev {
                    return Ok(ChainReport {
                        rows,
                        head: hex::encode(prev),
                        broken: Some(BrokenLink {
                            row_id: e.id,
                            kind: "prev_hash",
                        }),
                    });
                }
                let h = chain_hash(
                    &e.prev_hash,
                    e.id,
                    e.ts_ns,
                    &e.actor,
                    &e.action,
                    &e.target,
                    &e.reason,
                );
                if h != e.hash {
                    return Ok(ChainReport {
                        rows,
                        head: hex::encode(prev),
                        broken: Some(BrokenLink {
                            row_id: e.id,
                            kind: "hash",
                        }),
                    });
                }
                prev = e.hash;
                rows += 1;
                after = e.id;
            }
        }
        Ok(ChainReport {
            rows,
            head: hex::encode(prev),
            broken: None,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn canonical_is_unambiguous() {
        // Moving a character between adjacent fields must change the hash.
        let a = chain_hash(&GENESIS_HASH, 1, 5, "ab", "c", "t", "r");
        let b = chain_hash(&GENESIS_HASH, 1, 5, "a", "bc", "t", "r");
        assert_ne!(a, b);
    }

    #[test]
    fn hash_depends_on_prev() {
        let a = chain_hash(&GENESIS_HASH, 1, 5, "a", "b", "t", "r");
        let b = chain_hash(&[1u8; 32], 1, 5, "a", "b", "t", "r");
        assert_ne!(a, b);
    }
}
