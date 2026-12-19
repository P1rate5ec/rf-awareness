//! RF awareness fusion server (plan 4.5): REST + WebSocket API over the `store` crate.
//!
//! Integration seam: [`ingest`] takes an event that has **already been verified**
//! (Ed25519 envelope signature, replay window, node ACL) and stores + pushes it.
//! The Zenoh subscriber, envelope verification and fusion are wired in by the
//! integrator (TODO(integration)); alerts from the alert engine enter via
//! [`publish_alert`].

pub mod api;
pub mod auth;
pub mod bus_link;
pub mod config;
pub mod error;
pub mod redact;
pub mod ws;

use std::path::PathBuf;
use std::sync::Arc;
use std::time::Duration;

use axum::Router;
use axum::http::{HeaderName, HeaderValue, header};
use rfn_types::{Event, NodeId, Timestamp};
use serde::Serialize;
use store::{AlertRecord, InsertOutcome, NewAlert, NewNode, RetentionPolicy, Store, StoredEvent};
use tokio::sync::broadcast;
use tower_http::set_header::SetResponseHeaderLayer;

use crate::auth::Auth;
use crate::config::Config;

/// Capacity of the live-push channel. Slow WebSocket clients that fall behind by more
/// than this many messages are told how many they missed.
pub const PUSH_CAPACITY: usize = 1024;

/// One live message, pre-rendered for both views.
#[derive(Debug)]
pub struct Push {
    /// JSON for operator, investigator and admin.
    pub full: String,
    /// JSON for the viewer role (redacted).
    pub viewer: String,
}

/// WebSocket message body.
#[derive(Serialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum WsMessage<'a> {
    Event { event: &'a StoredEvent },
    Alert { alert: &'a AlertRecord },
}

/// Shared server state.
#[derive(Clone)]
pub struct AppState {
    pub store: Store,
    pub auth: Arc<Auth>,
    pub push: broadcast::Sender<Arc<Push>>,
}

impl AppState {
    pub fn new(store: Store, auth: Auth) -> Self {
        let (push, _) = broadcast::channel(PUSH_CAPACITY);
        Self {
            store,
            auth: Arc::new(auth),
            push,
        }
    }

    fn broadcast(&self, full: &WsMessage<'_>, viewer: &WsMessage<'_>) {
        let (Ok(full), Ok(viewer)) = (serde_json::to_string(full), serde_json::to_string(viewer))
        else {
            tracing::error!("failed to render push message");
            return;
        };
        // No receivers is fine.
        let _ = self.push.send(Arc::new(Push { full, viewer }));
    }
}

/// Result of [`ingest`].
#[derive(Clone, Debug, PartialEq)]
pub enum IngestOutcome {
    /// Stored and pushed to WebSocket clients.
    Stored(StoredEvent),
    /// `(node, seq)` seen before; ignored.
    Duplicate,
}

/// Ingest one **already-verified** event: store it (personal info split out, R5) and
/// push it to WebSocket clients (redacted for viewers). Events from revoked nodes are
/// refused with [`store::StoreError::NodeRevoked`].
pub async fn ingest(
    state: &AppState,
    node: NodeId,
    seq: u64,
    ts: Timestamp,
    ev: Event,
) -> Result<IngestOutcome, store::StoreError> {
    match state
        .store
        .insert_event(node, seq, ts, &ev, store::now_ns())
        .await?
    {
        InsertOutcome::Duplicate => Ok(IngestOutcome::Duplicate),
        InsertOutcome::Inserted(stored) => {
            let v = redact::event_for_viewer(&stored);
            state.broadcast(
                &WsMessage::Event { event: &stored },
                &WsMessage::Event { event: &v },
            );
            Ok(IngestOutcome::Stored(stored))
        }
    }
}

/// Store an alert from the alert engine and push it. The alert text must not contain
/// personal info (R5); the alert engine owns that guarantee.
pub async fn publish_alert(
    state: &AppState,
    alert: &NewAlert,
) -> Result<AlertRecord, store::StoreError> {
    let rec = state.store.insert_alert(alert).await?;
    let v = redact::alert_for_viewer(&rec);
    state.broadcast(
        &WsMessage::Alert { alert: &rec },
        &WsMessage::Alert { alert: &v },
    );
    Ok(rec)
}

/// Content-Security-Policy for everything served: no inline scripts (threat model, XSS).
pub const CSP: &str = "default-src 'self'; script-src 'self'; style-src 'self'; connect-src 'self'; img-src 'self' data:; frame-ancestors 'none'; base-uri 'none'";

/// Build the full router: `/api/*`, `/ws`, and the static UI.
pub fn router(state: AppState, static_dir: Option<PathBuf>) -> Router {
    Router::new()
        .merge(api::routes())
        .merge(bus_link::routes())
        .route("/ws", axum::routing::get(ws::handler))
        .merge(api::static_routes(static_dir))
        .layer(SetResponseHeaderLayer::if_not_present(
            header::CONTENT_SECURITY_POLICY,
            HeaderValue::from_static(CSP),
        ))
        .layer(SetResponseHeaderLayer::overriding(
            header::X_CONTENT_TYPE_OPTIONS,
            HeaderValue::from_static("nosniff"),
        ))
        .layer(SetResponseHeaderLayer::overriding(
            HeaderName::from_static("referrer-policy"),
            HeaderValue::from_static("no-referrer"),
        ))
        .layer(tower_http::trace::TraceLayer::new_for_http())
        .with_state(state)
}

/// Open the store, register configured nodes and build the state.
pub async fn build_state(cfg: &Config) -> anyhow::Result<AppState> {
    let store = Store::open_sqlite(&cfg.db_path).await?;
    for n in &cfg.nodes {
        let position = match (n.lat_e7, n.lon_e7) {
            (Some(lat_e7), Some(lon_e7)) => Some(rfn_types::GeoPoint {
                lat_e7,
                lon_e7,
                alt_dm: n.alt_dm,
            }),
            _ => None,
        };
        store
            .upsert_node(&NewNode {
                id: n.node_id()?,
                name: n.name.clone(),
                position,
                public_key: n.public_key()?,
            })
            .await?;
    }
    Ok(AppState::new(store, Auth::new(&cfg.tokens)))
}

/// Run retention now and then every `interval`, forever. If `raw_iq_dir` is set, each
/// run also deletes expired raw IQ captures there (R7, [`purge_raw_iq`]).
pub async fn retention_loop(
    store: Store,
    policy: RetentionPolicy,
    interval: Duration,
    raw_iq_dir: Option<PathBuf>,
) {
    let mut t = tokio::time::interval(interval);
    loop {
        t.tick().await;
        let now = store::now_ns();
        if let Err(e) = store.run_retention(&policy, now).await {
            tracing::error!(error = %e, "retention run failed");
        }
        if let Some(dir) = raw_iq_dir.clone() {
            // `now_ns` is never negative in practice; a pre-1970 clock purges nothing.
            let now = u64::try_from(now).unwrap_or(0);
            // Blocking file I/O: keep it off the async worker threads.
            match tokio::task::spawn_blocking(move || purge_raw_iq(&dir, now)).await {
                Ok(Ok(_)) => {}
                Ok(Err(e)) => tracing::error!(error = %e, "raw IQ purge failed"),
                Err(e) => tracing::error!(error = %e, "raw IQ purge task panicked"),
            }
        }
    }
}

/// R7: delete expired, unlabelled raw IQ captures in `dir`
/// ([`sdr_source::retention::purge_expired`]) and log what happened.
pub fn purge_raw_iq(
    dir: &std::path::Path,
    now_ns: u64,
) -> std::io::Result<sdr_source::retention::PurgeReport> {
    let report = sdr_source::retention::purge_expired(dir, now_ns)?;
    if !report.deleted.is_empty() || !report.kept_labelled.is_empty() {
        tracing::info!(
            dir = %dir.display(),
            deleted = report.deleted.len(),
            kept_labelled = report.kept_labelled.len(),
            "raw IQ retention (R7)"
        );
    }
    for (path, err) in &report.errors {
        tracing::warn!(path = %path.display(), error = %err, "raw IQ capture not purged; check it by hand");
    }
    Ok(report)
}
