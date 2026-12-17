//! R6 consent records: written consent per customer PTT channel.
//!
//! The PTT adapter (alerts crate, written elsewhere) must call
//! [`Store::active_consent`] and refuse to start a channel without one.

use serde::{Deserialize, Serialize};

use crate::{Result, Store, StoreError};

/// What the consent covers. Default product behaviour is activity metadata only.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ConsentScope {
    /// Activity metadata (keying, timing) on the customer's own channel.
    Metadata,
    /// Content of the customer's own traffic. Requires counsel sign-off (R6).
    Content,
}

impl ConsentScope {
    fn as_str(self) -> &'static str {
        match self {
            Self::Metadata => "metadata",
            Self::Content => "content",
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq, Deserialize, Serialize)]
pub struct NewConsent {
    pub channel: String,
    pub customer: String,
    pub granted_by: String,
    /// Reference to the signed consent document (not the document itself).
    pub document_ref: String,
    pub scope: ConsentScope,
    pub granted_ns: i64,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, sqlx::FromRow)]
pub struct ConsentRecord {
    pub id: i64,
    pub channel: String,
    pub customer: String,
    pub granted_by: String,
    pub document_ref: String,
    pub scope: String,
    pub granted_ns: i64,
    pub revoked_ns: Option<i64>,
}

impl Store {
    /// Record consent for a channel. Audited (actor = `granted_by`).
    pub async fn add_consent(&self, c: &NewConsent) -> Result<i64> {
        if c.channel.is_empty() || c.document_ref.is_empty() {
            return Err(StoreError::Invalid(
                "consent needs a channel and a document reference",
            ));
        }
        let id: i64 = sqlx::query_scalar(
            "INSERT INTO consent_records (channel, customer, granted_by, document_ref, scope, granted_ns) \
             VALUES (?, ?, ?, ?, ?, ?) RETURNING id",
        )
        .bind(&c.channel)
        .bind(&c.customer)
        .bind(&c.granted_by)
        .bind(&c.document_ref)
        .bind(c.scope.as_str())
        .bind(c.granted_ns)
        .fetch_one(&self.pool)
        .await?;
        self.append_audit(
            c.granted_ns,
            &c.granted_by,
            "consent.grant",
            &format!("consent:{id}"),
            &c.document_ref,
        )
        .await?;
        Ok(id)
    }

    /// Revoke a consent record. Audited.
    pub async fn revoke_consent(
        &self,
        id: i64,
        actor: &str,
        reason: &str,
        now_ns: i64,
    ) -> Result<bool> {
        self.append_audit(
            now_ns,
            actor,
            "consent.revoke",
            &format!("consent:{id}"),
            reason,
        )
        .await?;
        let r = sqlx::query(
            "UPDATE consent_records SET revoked_ns = ? WHERE id = ? AND revoked_ns IS NULL",
        )
        .bind(now_ns)
        .bind(id)
        .execute(&self.pool)
        .await?;
        Ok(r.rows_affected() > 0)
    }

    /// The consent in force for `channel` and `scope` at `now_ns`, if any.
    /// `Content` consent also covers `Metadata`.
    pub async fn active_consent(
        &self,
        channel: &str,
        scope: ConsentScope,
        now_ns: i64,
    ) -> Result<Option<ConsentRecord>> {
        let q = match scope {
            ConsentScope::Metadata => {
                "SELECT * FROM consent_records WHERE channel = ? AND granted_ns <= ? \
                 AND (revoked_ns IS NULL OR revoked_ns > ?) ORDER BY granted_ns DESC LIMIT 1"
            }
            ConsentScope::Content => {
                "SELECT * FROM consent_records WHERE channel = ? AND scope = 'content' AND granted_ns <= ? \
                 AND (revoked_ns IS NULL OR revoked_ns > ?) ORDER BY granted_ns DESC LIMIT 1"
            }
        };
        Ok(sqlx::query_as(q)
            .bind(channel)
            .bind(now_ns)
            .bind(now_ns)
            .fetch_optional(&self.pool)
            .await?)
    }
}
