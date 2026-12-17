//! `/ws`: live push of new events and alerts as JSON.
//!
//! Auth: either an `Authorization: Bearer` header on the upgrade request (non-browser
//! clients), or, because browsers cannot set that header, a first text message
//! `{"token": "..."}` within [`AUTH_TIMEOUT`]. Tokens are never taken from the URL.
//! After auth the server sends `{"type":"hello","role":...}` and then one message per
//! new event/alert; viewers get the redacted rendering.

use std::time::Duration;

use axum::extract::State;
use axum::extract::ws::{Message, WebSocket, WebSocketUpgrade};
use axum::http::HeaderMap;
use axum::http::header::AUTHORIZATION;
use axum::response::Response;
use futures_util::{SinkExt, StreamExt};
use serde::Deserialize;
use tokio::sync::broadcast::error::RecvError;

use crate::AppState;
use crate::auth::Principal;

pub const AUTH_TIMEOUT: Duration = Duration::from_secs(5);

#[derive(Deserialize)]
struct AuthMsg {
    token: String,
}

pub async fn handler(
    ws: WebSocketUpgrade,
    State(state): State<AppState>,
    headers: HeaderMap,
) -> Response {
    let header_principal = state
        .auth
        .from_header(headers.get(AUTHORIZATION).and_then(|v| v.to_str().ok()));
    ws.on_upgrade(move |socket| run(socket, state, header_principal))
}

async fn first_message_auth(socket: &mut WebSocket, state: &AppState) -> Option<Principal> {
    let msg = tokio::time::timeout(AUTH_TIMEOUT, socket.recv())
        .await
        .ok()??
        .ok()?;
    let Message::Text(t) = msg else { return None };
    let a: AuthMsg = serde_json::from_str(t.as_str()).ok()?;
    state.auth.authenticate(&a.token)
}

async fn run(mut socket: WebSocket, state: AppState, header_principal: Option<Principal>) {
    let principal = match header_principal {
        Some(p) => Some(p),
        None => first_message_auth(&mut socket, &state).await,
    };
    let Some(principal) = principal else {
        let _ = socket
            .send(Message::Text(
                r#"{"type":"error","error":"unauthorized"}"#.into(),
            ))
            .await;
        let _ = socket.close().await;
        return;
    };
    let mut rx = state.push.subscribe();
    let (mut tx, mut inbound) = socket.split();
    let hello =
        serde_json::json!({ "type": "hello", "role": principal.role, "name": principal.name })
            .to_string();
    if tx.send(Message::Text(hello.into())).await.is_err() {
        return;
    }
    let redacted = principal.is_redacted();
    loop {
        tokio::select! {
            m = rx.recv() => match m {
                Ok(push) => {
                    let body = if redacted { &push.viewer } else { &push.full };
                    if tx.send(Message::Text(body.as_str().into())).await.is_err() {
                        break;
                    }
                }
                Err(RecvError::Lagged(n)) => {
                    let notice = serde_json::json!({ "type": "lagged", "missed": n }).to_string();
                    if tx.send(Message::Text(notice.into())).await.is_err() {
                        break;
                    }
                }
                Err(RecvError::Closed) => break,
            },
            m = inbound.next() => match m {
                // Pings are answered by axum; other client messages are ignored.
                Some(Ok(Message::Close(_))) | None | Some(Err(_)) => break,
                Some(Ok(_)) => {}
            },
        }
    }
}
