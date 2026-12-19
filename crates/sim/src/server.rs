//! `sim serve`: the HTTP API of docs/sim-platform.md, the WebSocket and the dashboard.

use std::net::SocketAddr;

use axum::Router;
use axum::body::Body;
use axum::extract::ws::{Message, WebSocket, WebSocketUpgrade};
use axum::extract::{Path, Request, State};
use axum::http::{HeaderName, HeaderValue, StatusCode, Uri, header};
use axum::middleware::{self, Next};
use axum::response::{IntoResponse, Response};
use axum::routing::{get, post};
use futures_util::{SinkExt, StreamExt};
use serde::Deserialize;
use serde_json::{Value, json};
use tokio::sync::broadcast::error::RecvError;
use tower_http::set_header::SetResponseHeaderLayer;

use crate::build_api::{self, EvaluateRequest};
use crate::simloop::{Control, SimHandle};
use crate::web::{WebAssets, content_type};

/// Content-Security-Policy for the dashboard (web/README.md): no inline scripts or
/// styles; the only outside hosts are the two optional map tile servers.
pub const CSP: &str = "default-src 'self'; script-src 'self'; style-src 'self'; \
img-src 'self' data: blob: https://tile.openstreetmap.org https://s3.amazonaws.com; \
connect-src 'self' ws: wss: https://tile.openstreetmap.org https://s3.amazonaws.com; \
worker-src 'self' blob:; frame-src 'self'; object-src 'none'; base-uri 'none'; \
frame-ancestors 'self'";

/// Policy for a module's report page, which is shown in a sandboxed frame: it may style
/// itself and embed images as data, and nothing else.
pub const REPORT_CSP: &str = "default-src 'none'; style-src 'unsafe-inline'; img-src data:; \
base-uri 'none'; form-action 'none'; frame-ancestors 'self'; sandbox";

/// State shared by the handlers.
#[derive(Clone)]
pub struct AppState {
    pub sim: SimHandle,
    pub web: WebAssets,
    /// When true (bound to a loopback address), requests whose `Host` is not a
    /// loopback name are refused, so another site cannot reach the API by DNS rebinding.
    pub local_only: bool,
}

/// Builds the router: `/api/sim/*`, `/api/build/*`, `/ws/sim` and the static dashboard.
pub fn router(state: AppState) -> Router {
    Router::new()
        .route("/api/sim/meta", get(meta))
        .route("/api/sim/control", post(control))
        .route("/api/sim/field/{*id}", get(field))
        .route("/api/sim/frames", get(frames))
        .route("/api/sim/report", get(report_html))
        .route("/api/sim/report.json", get(report_json))
        .route("/api/build/catalog", get(build_catalog))
        .route("/api/build/evaluate", post(build_evaluate))
        .route("/ws/sim", get(ws))
        .fallback(static_file)
        .layer(middleware::from_fn_with_state(state.clone(), host_guard))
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
        .layer(SetResponseHeaderLayer::if_not_present(
            header::CACHE_CONTROL,
            HeaderValue::from_static("no-store"),
        ))
        .with_state(state)
}

/// Serves until the process is stopped.
pub async fn serve(state: AppState, listener: tokio::net::TcpListener) -> std::io::Result<()> {
    axum::serve(
        listener,
        router(state).into_make_service_with_connect_info::<SocketAddr>(),
    )
    .await
}

fn json_error(status: StatusCode, message: impl Into<String>) -> Response {
    (status, axum::Json(json!({ "error": message.into() }))).into_response()
}

fn is_loopback_host(host: &str) -> bool {
    // Strip the port; IPv6 literals are bracketed.
    let name = if let Some(rest) = host.strip_prefix('[') {
        rest.split(']').next().unwrap_or("")
    } else {
        host.rsplit_once(':').map_or(host, |(h, _)| h)
    };
    name.eq_ignore_ascii_case("localhost")
        || name
            .parse::<std::net::IpAddr>()
            .is_ok_and(|ip| ip.is_loopback())
}

/// `scheme://authority` of an `Origin` header, reduced to the authority, so it can be
/// compared with `Host`. `None` for `null` and anything that is not http(s).
fn origin_authority(origin: &str) -> Option<&str> {
    let rest = origin
        .strip_prefix("http://")
        .or_else(|| origin.strip_prefix("https://"))?;
    Some(rest.trim_end_matches('/'))
}

/// True when the request carries an `Origin` header that names another site than the
/// one it is addressed to. Browsers send `Origin` on every WebSocket handshake and on
/// cross-origin requests, so this stops a page on another site from opening `/ws/sim`
/// (WebSockets are not covered by the same-origin policy) or posting to the API.
fn is_cross_origin(req: &Request) -> bool {
    let Some(origin) = req.headers().get(header::ORIGIN) else {
        return false;
    };
    let host = req
        .headers()
        .get(header::HOST)
        .and_then(|h| h.to_str().ok());
    match (origin.to_str().ok().and_then(origin_authority), host) {
        (Some(o), Some(h)) => !o.eq_ignore_ascii_case(h),
        _ => true,
    }
}

async fn host_guard(State(st): State<AppState>, req: Request, next: Next) -> Response {
    if is_cross_origin(&req) {
        return json_error(
            StatusCode::FORBIDDEN,
            "requests from pages on another site are refused",
        );
    }
    if st.local_only
        && let Some(host) = req.headers().get(header::HOST)
        && !host.to_str().is_ok_and(is_loopback_host)
    {
        return json_error(
            StatusCode::FORBIDDEN,
            "this server is bound to localhost and answers only requests addressed to it",
        );
    }
    next.run(req).await
}

async fn meta(State(st): State<AppState>) -> Response {
    match st.sim.meta() {
        Some(m) => axum::Json(m).into_response(),
        None => json_error(StatusCode::SERVICE_UNAVAILABLE, "no scenario is loaded"),
    }
}

#[derive(Deserialize)]
struct ControlBody {
    action: String,
    #[serde(default)]
    value: Value,
}

/// A number given as a JSON number or as numeric text.
fn number(v: &Value) -> Option<f64> {
    match v {
        Value::Number(n) => n.as_f64(),
        Value::String(s) => s.trim().parse().ok(),
        _ => None,
    }
    .filter(|x| x.is_finite())
}

fn parse_control(body: &ControlBody) -> Result<Control, String> {
    match body.action.as_str() {
        "play" => Ok(Control::Play),
        "pause" => Ok(Control::Pause),
        "restart" => Ok(Control::Restart),
        "speed" => number(&body.value)
            .filter(|s| *s > 0.0)
            .map(Control::Speed)
            .ok_or_else(|| "speed needs `value`: a number above zero".to_owned()),
        "seek" => number(&body.value)
            .filter(|t| *t >= 0.0)
            .map(|t| Control::Seek(t.round() as u64))
            .ok_or_else(|| "seek needs `value`: simulated milliseconds, zero or more".to_owned()),
        "load" => body
            .value
            .as_str()
            .map(|s| Control::Load(s.to_owned()))
            .ok_or_else(|| "load needs `value`: a scenario id from meta.scenarios".to_owned()),
        other => Err(format!(
            "unknown action `{other}`; use play, pause, restart, speed, seek or load"
        )),
    }
}

async fn control(
    State(st): State<AppState>,
    axum::Json(body): axum::Json<ControlBody>,
) -> Response {
    let c = match parse_control(&body) {
        Ok(c) => c,
        Err(e) => return json_error(StatusCode::BAD_REQUEST, e),
    };
    match st.sim.control(c).await {
        Ok(status) => axum::Json(status).into_response(),
        Err(e) => json_error(StatusCode::BAD_REQUEST, e),
    }
}

async fn field(State(st): State<AppState>, Path(id): Path<String>) -> Response {
    match st.sim.field(id.clone()).await {
        Some(grid) => axum::Json(grid).into_response(),
        None => json_error(
            StatusCode::NOT_FOUND,
            format!("no module provides a field with id `{id}` right now"),
        ),
    }
}

async fn frames(State(st): State<AppState>) -> Response {
    (
        [(header::CONTENT_TYPE, "application/x-ndjson")],
        st.sim.frames_jsonl(),
    )
        .into_response()
}

/// The first module artifact with this file name.
async fn artifact(st: &AppState, name: &str) -> Option<Vec<u8>> {
    st.sim
        .artifacts()
        .await
        .into_iter()
        .find(|a| a.name == name)
        .map(|a| a.bytes)
}

const NO_REPORT: &str = "No module in this scenario provides a report.";

async fn report_html(State(st): State<AppState>) -> Response {
    match artifact(&st, "report.html").await {
        Some(bytes) => (
            [
                (header::CONTENT_TYPE, "text/html; charset=utf-8"),
                (header::CONTENT_SECURITY_POLICY, REPORT_CSP),
            ],
            bytes,
        )
            .into_response(),
        None => json_error(StatusCode::NOT_FOUND, NO_REPORT),
    }
}

async fn report_json(State(st): State<AppState>) -> Response {
    match artifact(&st, "report.json").await {
        Some(bytes) => ([(header::CONTENT_TYPE, "application/json")], bytes).into_response(),
        None => json_error(StatusCode::NOT_FOUND, NO_REPORT),
    }
}

async fn build_catalog() -> Response {
    match build_api::catalog_json() {
        Ok(v) => axum::Json(v).into_response(),
        Err(e) => json_error(StatusCode::INTERNAL_SERVER_ERROR, e),
    }
}

async fn build_evaluate(axum::Json(req): axum::Json<EvaluateRequest>) -> Response {
    match build_api::evaluate_json(req) {
        Ok(v) => axum::Json(v).into_response(),
        Err(e) => json_error(StatusCode::BAD_REQUEST, e),
    }
}

async fn static_file(State(st): State<AppState>, uri: Uri) -> Response {
    let path = uri.path();
    if path.starts_with("/api/") || path.starts_with("/ws/") {
        return json_error(StatusCode::NOT_FOUND, format!("no such route: {path}"));
    }
    let rel = path.trim_start_matches('/');
    let rel = if rel.is_empty() { "index.html" } else { rel };
    // Paths arrive percent-encoded; dashboard file names need no decoding.
    match st.web.get(rel) {
        Some(bytes) => Response::builder()
            .header(header::CONTENT_TYPE, content_type(rel))
            .body(Body::from(bytes.into_owned()))
            .unwrap_or_else(|_| StatusCode::INTERNAL_SERVER_ERROR.into_response()),
        None => (StatusCode::NOT_FOUND, "not found").into_response(),
    }
}

async fn ws(State(st): State<AppState>, upgrade: WebSocketUpgrade) -> Response {
    upgrade.on_upgrade(move |socket| ws_session(st, socket))
}

async fn ws_session(st: AppState, socket: WebSocket) {
    let (mut tx, mut rx) = socket.split();
    let (mut live, snap) = st.sim.subscribe();
    let mut last_seq = snap.last_seq;
    if let Some(text) = snap.meta.and_then(|m| serde_json::to_string(&m).ok())
        && tx.send(Message::Text(text.into())).await.is_err()
    {
        return;
    }
    for f in snap.frames {
        if tx.send(Message::Text(f.as_ref().into())).await.is_err() {
            return;
        }
    }
    loop {
        tokio::select! {
            msg = live.recv() => match msg {
                Ok(out) => {
                    if out.seq <= last_seq {
                        continue;
                    }
                    last_seq = out.seq;
                    if tx.send(Message::Text(out.text.as_ref().into())).await.is_err() {
                        return;
                    }
                }
                Err(RecvError::Lagged(_)) => {
                    // Too slow for the stream: skip ahead to the current frame.
                    let snap = st.sim.snapshot();
                    last_seq = snap.last_seq;
                    if let Some(f) = snap.frames.last()
                        && tx.send(Message::Text(f.as_ref().into())).await.is_err()
                    {
                        return;
                    }
                }
                Err(RecvError::Closed) => return,
            },
            incoming = rx.next() => match incoming {
                // Clients have nothing to say; a close or an error ends the session.
                Some(Ok(Message::Close(_))) | Some(Err(_)) | None => return,
                Some(Ok(_)) => {}
            },
        }
    }
}
