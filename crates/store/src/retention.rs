//! Retention (R5): delete rows older than the policy. Every run is audited.
//!
//! On Postgres (TODO(phase1)) the same policy drops whole daily partitions instead,
//! see `migrations/postgres/0001_init.sql` (`rfn_drop_partitions_before`).

use serde::{Deserialize, Serialize};

use crate::{DAY_NS, Result, Store};

/// Retention periods in days. Defaults follow plan R5.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct RetentionPolicy {
    /// Raw event rows (redacted bodies).
    pub events_days: u32,
    /// RF detections. R5 default 30.
    pub detections_days: u32,
    /// Remote ID observations (public broadcast part).
    pub rid_observations_days: u32,
    /// Operator ID and operator/controller location. R5 default 7.
    pub personal_info_days: u32,
    pub alerts_days: u32,
}

impl Default for RetentionPolicy {
    fn default() -> Self {
        Self {
            events_days: 30,
            detections_days: 30,
            rid_observations_days: 30,
            personal_info_days: 7,
            alerts_days: 90,
        }
    }
}

/// Rows deleted per table by one run.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize)]
pub struct RetentionReport {
    pub events: u64,
    pub detections: u64,
    pub rid_observations: u64,
    pub personal_info: u64,
    pub alerts: u64,
}

fn cutoff(now_ns: i64, days: u32) -> i64 {
    now_ns.saturating_sub(i64::from(days).saturating_mul(DAY_NS))
}

impl Store {
    /// Delete everything older than the policy relative to `now_ns` (row time = `ts_ns`,
    /// which for node data is min(event timestamp, server receive time), see
    /// [`Store::insert_event`]). Personal info is also unlinked from RID observations.
    /// Appends an audit row `retention.run` with the deleted counts (no row content).
    pub async fn run_retention(
        &self,
        policy: &RetentionPolicy,
        now_ns: i64,
    ) -> Result<RetentionReport> {
        let mut tx = self.pool.begin().await?;
        let pi_cut = cutoff(now_ns, policy.personal_info_days);
        sqlx::query(
            "UPDATE rid_observations SET personal_info_id = NULL WHERE personal_info_id IN \
             (SELECT id FROM personal_info WHERE ts_ns < ?)",
        )
        .bind(pi_cut)
        .execute(&mut *tx)
        .await?;
        let personal_info = sqlx::query("DELETE FROM personal_info WHERE ts_ns < ?")
            .bind(pi_cut)
            .execute(&mut *tx)
            .await?
            .rows_affected();
        let rid_observations = sqlx::query("DELETE FROM rid_observations WHERE ts_ns < ?")
            .bind(cutoff(now_ns, policy.rid_observations_days))
            .execute(&mut *tx)
            .await?
            .rows_affected();
        let detections = sqlx::query("DELETE FROM detections WHERE ts_ns < ?")
            .bind(cutoff(now_ns, policy.detections_days))
            .execute(&mut *tx)
            .await?
            .rows_affected();
        let events = sqlx::query("DELETE FROM events WHERE ts_ns < ?")
            .bind(cutoff(now_ns, policy.events_days))
            .execute(&mut *tx)
            .await?
            .rows_affected();
        let alerts = sqlx::query("DELETE FROM alerts WHERE ts_ns < ?")
            .bind(cutoff(now_ns, policy.alerts_days))
            .execute(&mut *tx)
            .await?
            .rows_affected();
        tx.commit().await?;
        let report = RetentionReport {
            events,
            detections,
            rid_observations,
            personal_info,
            alerts,
        };
        let target = serde_json::to_string(&report)?;
        let reason = serde_json::to_string(policy)?;
        self.append_audit(now_ns, "system", "retention.run", &target, &reason)
            .await?;
        tracing::info!(?report, "retention run");
        Ok(report)
    }
}
