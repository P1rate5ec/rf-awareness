//! The audited read path for personal information (R5).
//!
//! This module holds the only query that selects from `personal_info`. Keep it that way:
//! any new read path must go through [`PersonalInfoReader::read`].

use rfn_types::{GeoPoint, PersonalInfo};
use serde::Serialize;
use sqlx::Row;

use crate::{Result, Store, StoreError, now_ns};

/// Operator fields of one Remote ID observation. Values stay wrapped in
/// [`PersonalInfo`], so `Debug` output is redacted; serialising it (for the
/// investigator API) exposes the values, which is why only the audited reader returns it.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct PersonalRecord {
    pub id: i64,
    /// Observation time, clamped to the server receive time (the retention clock).
    pub ts_ns: i64,
    pub operator_id: Option<PersonalInfo<String>>,
    pub operator_position: Option<PersonalInfo<GeoPoint>>,
}

/// Audited reader for the `personal_info` table. Get one with [`Store::personal_info_reader`].
pub struct PersonalInfoReader<'a> {
    store: &'a Store,
}

impl<'a> PersonalInfoReader<'a> {
    pub(crate) fn new(store: &'a Store) -> Self {
        Self { store }
    }

    /// Read one personal-info record. An audit row (`action = "personal_info.read"`,
    /// `target = "personal_info:<id>"`) is appended **before** the read; if the audit
    /// write fails, nothing is read. Reads of ids that do not exist (or were deleted by
    /// retention) are audited too and return `Ok(None)`.
    pub async fn read(&self, actor: &str, reason: &str, id: i64) -> Result<Option<PersonalRecord>> {
        if actor.trim().is_empty() {
            return Err(StoreError::Invalid("actor is required"));
        }
        if reason.trim().is_empty() {
            return Err(StoreError::Invalid(
                "a reason is required to read personal info",
            ));
        }
        self.store
            .append_audit(
                now_ns(),
                actor,
                "personal_info.read",
                &format!("personal_info:{id}"),
                reason,
            )
            .await?;
        let row = sqlx::query(
            "SELECT id, ts_ns, operator_id, op_lat_e7, op_lon_e7, op_alt_dm FROM personal_info WHERE id = ?",
        )
        .bind(id)
        .fetch_optional(&self.store.pool)
        .await?;
        let Some(r) = row else { return Ok(None) };
        let op_id: Option<String> = r.try_get("operator_id")?;
        let lat: Option<i32> = r.try_get("op_lat_e7")?;
        let lon: Option<i32> = r.try_get("op_lon_e7")?;
        let alt: Option<i32> = r.try_get("op_alt_dm")?;
        let pos = match (lat, lon) {
            (Some(lat_e7), Some(lon_e7)) => Some(PersonalInfo::new(GeoPoint {
                lat_e7,
                lon_e7,
                alt_dm: alt,
            })),
            _ => None,
        };
        Ok(Some(PersonalRecord {
            id: r.try_get("id")?,
            ts_ns: r.try_get("ts_ns")?,
            operator_id: op_id.map(PersonalInfo::new),
            operator_position: pos,
        }))
    }
}
