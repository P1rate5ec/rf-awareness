//! REST handlers.
//!
//! | Route | Roles |
//! |---|---|
//! | `GET /api/health` | public |
//! | `GET /api/nodes`, `/api/events?since=&limit=`, `/api/detections?since=&limit=`, `/api/alerts?since=&limit=` | any role (viewer gets redacted events/alerts) |
//! | `GET /api/personal/{id}` + header `x-rfn-reason` | investigator only; audited before the read |
//! | `GET /api/audit/verify` | admin only |
//!
//! TODO(phase1): `/api/v1/` prefix, `/tracks`, `/rules`, `/export`, utoipa OpenAPI.

use std::path::PathBuf;

use axum::extract::{Path, Query, State};
use axum::http::{HeaderMap, HeaderValue, StatusCode, header};
use axum::response::{IntoResponse, Response};
use axum::routing::get;
use axum::{Json, Router};
use serde::Deserialize;
use store::{AlertRecord, ChainReport, DetectionRecord, NodeRecord, StoredEvent};
use tower_http::services::{ServeDir, ServeFile};

use crate::auth::{Principal, Role};
use crate::error::ApiError;
use crate::{AppState, redact};

/// Header carrying the reason for a personal-info read (stored in the audit log).
pub const REASON_HEADER: &str = "x-rfn-reason";
pub const DEFAULT_LIMIT: i64 = 500;
pub const MAX_LIMIT: i64 = 5000;

pub fn routes() -> Router<AppState> {
    Router::new()
        .route("/api/health", get(health))
        .route("/api/nodes", get(nodes))
        .route("/api/events", get(events))
        .route("/api/detections", get(detections))
        .route("/api/alerts", get(alerts))
        .route("/api/personal/{id}", get(personal))
        .route("/api/audit/verify", get(audit_verify))
}

/// `/` serves `static_dir` when it holds an `index.html`, else the built-in placeholder.
pub fn static_routes(static_dir: Option<PathBuf>) -> Router<AppState> {
    match static_dir {
        Some(dir) if dir.join("index.html").is_file() => {
            let index = dir.join("index.html");
            Router::new().fallback_service(ServeDir::new(dir).fallback(ServeFile::new(index)))
        }
        _ => Router::new()
            .route("/", get(placeholder_index))
            .route("/app.js", get(placeholder_js)),
    }
}

async fn placeholder_index() -> Response {
    (
        [(header::CONTENT_TYPE, "text/html; charset=utf-8")],
        include_str!("../static/index.html"),
    )
        .into_response()
}

async fn placeholder_js() -> Response {
    (
        [(header::CONTENT_TYPE, "text/javascript; charset=utf-8")],
        include_str!("../static/app.js"),
    )
        .into_response()
}

#[derive(Debug, Deserialize)]
pub struct SinceQuery {
    /// Lower bound on event time, Unix ns. Default 0.
    pub since: Option<i64>,
    pub limit: Option<i64>,
}

impl SinceQuery {
    fn bounds(&self) -> (i64, i64) {
        (
            self.since.unwrap_or(0),
            self.limit.unwrap_or(DEFAULT_LIMIT).clamp(1, MAX_LIMIT),
        )
    }
}

async fn health() -> Json<serde_json::Value> {
    Json(serde_json::json!({ "status": "ok", "version": env!("CARGO_PKG_VERSION") }))
}

async fn nodes(
    _p: Principal,
    State(s): State<AppState>,
) -> Result<Json<Vec<NodeRecord>>, ApiError> {
    Ok(Json(s.store.list_nodes().await?))
}

async fn events(
    p: Principal,
    State(s): State<AppState>,
    Query(q): Query<SinceQuery>,
) -> Result<Json<Vec<StoredEvent>>, ApiError> {
    let (since, limit) = q.bounds();
    let mut evs = s.store.events_since(since, limit).await?;
    if p.is_redacted() {
        evs = evs.iter().map(redact::event_for_viewer).collect();
    }
    Ok(Json(evs))
}

async fn detections(
    _p: Principal,
    State(s): State<AppState>,
    Query(q): Query<SinceQuery>,
) -> Result<Json<Vec<DetectionRecord>>, ApiError> {
    let (since, limit) = q.bounds();
    Ok(Json(s.store.detections_since(since, limit).await?))
}

async fn alerts(
    p: Principal,
    State(s): State<AppState>,
    Query(q): Query<SinceQuery>,
) -> Result<Json<Vec<AlertRecord>>, ApiError> {
    let (since, limit) = q.bounds();
    let mut a = s.store.alerts_since(since, limit).await?;
    if p.is_redacted() {
        a = a.iter().map(redact::alert_for_viewer).collect();
    }
    Ok(Json(a))
}

/// Investigator-only, audited read of one personal-info record (R5).
async fn personal(
    p: Principal,
    State(s): State<AppState>,
    Path(id): Path<i64>,
    headers: HeaderMap,
) -> Result<Response, ApiError> {
    p.require_exact(Role::Investigator)?;
    let reason = headers
        .get(REASON_HEADER)
        .and_then(|v| v.to_str().ok())
        .map(str::trim)
        .filter(|r| !r.is_empty())
        .ok_or_else(|| {
            ApiError::new(
                StatusCode::BAD_REQUEST,
                format!("header {REASON_HEADER} is required"),
            )
        })?;
    // The audit row is written inside read(), before the data is fetched.
    let rec = s
        .store
        .personal_info_reader()
        .read(&p.name, reason, id)
        .await?;
    let Some(rec) = rec else {
        return Err(ApiError::new(
            StatusCode::NOT_FOUND,
            "no such record (expired or never existed)",
        ));
    };
    let mut resp = Json(rec).into_response();
    resp.headers_mut()
        .insert(header::CACHE_CONTROL, HeaderValue::from_static("no-store"));
    Ok(resp)
}

async fn audit_verify(
    p: Principal,
    State(s): State<AppState>,
) -> Result<Json<ChainReport>, ApiError> {
    p.require_exact(Role::Admin)?;
    Ok(Json(s.store.verify_chain().await?))
}
