//! Server integration tests: role checks, audited personal-info reads, retention,
//! audit-chain tamper detection over the API, WebSocket push.

use std::time::Duration;

use axum::Router;
use axum::body::Body;
use axum::http::{Request, StatusCode};
use futures_util::{SinkExt, StreamExt};
use heapless::String as HString;
use http_body_util::BodyExt;
use rfn_types::{
    Band, Detection, EmitterClass, Event, GeoPoint, NodeId, PersonalInfo, RidObs, RidTransport,
    TimeQuality, Timestamp, UasIdType,
};
use server::auth::{Auth, Role};
use server::config::TokenConfig;
use server::{AppState, IngestOutcome, ingest, publish_alert, router};
use store::{DAY_NS, NewAlert, NewNode, RetentionPolicy, Store};
use tokio_tungstenite::tungstenite::{self, client::IntoClientRequest};
use tower::ServiceExt;

const VIEWER: &str = "viewer-token-0123456789";
const OPERATOR: &str = "operator-token-0123456789";
const INVESTIGATOR: &str = "investigator-token-0123456789";
const ADMIN: &str = "admin-token-0123456789";
const NODE: NodeId = NodeId([3u8; 16]);
const OP_ID: &str = "CAN-OP-SECRET1";
const UAS: &str = "1581F5FKD229400T0001";

struct Env {
    state: AppState,
    app: Router,
    _dir: tempfile::TempDir,
}

async fn env() -> Env {
    let dir = tempfile::tempdir().unwrap();
    let store = Store::open_sqlite(dir.path().join("s.sqlite").to_str().unwrap())
        .await
        .unwrap();
    store
        .upsert_node(&NewNode {
            id: NODE,
            name: "n".into(),
            position: None,
            public_key: [9u8; 32],
        })
        .await
        .unwrap();
    let tok = |name: &str, token: &str, role| TokenConfig {
        name: name.into(),
        token: token.into(),
        role,
    };
    let auth = Auth::new(&[
        tok("wall", VIEWER, Role::Viewer),
        tok("op", OPERATOR, Role::Operator),
        tok("inv", INVESTIGATOR, Role::Investigator),
        tok("adm", ADMIN, Role::Admin),
    ]);
    let state = AppState::new(store, auth);
    let app = router(state.clone(), None);
    Env {
        state,
        app,
        _dir: dir,
    }
}

fn now() -> u64 {
    u64::try_from(store::now_ns()).unwrap()
}

fn ts(ns: u64) -> Timestamp {
    Timestamp {
        unix_ns: ns,
        quality: TimeQuality::Pps,
    }
}

fn rid_event() -> Event {
    Event::RidObservation(RidObs {
        transport: RidTransport::WifiBeacon,
        rssi_dbm: -60,
        channel: 6,
        uas_id_type: UasIdType::SerialNumber,
        uas_id: HString::try_from(UAS).unwrap(),
        ua_position: Some(GeoPoint {
            lat_e7: 438_512_345,
            lon_e7: -790_212_345,
            alt_dm: Some(900),
        }),
        speed_cms: Some(300),
        track_cdeg: None,
        vertical_speed_cms: None,
        operator_id: Some(PersonalInfo::new(HString::try_from(OP_ID).unwrap())),
        operator_position: Some(PersonalInfo::new(GeoPoint {
            lat_e7: 438_400_001,
            lon_e7: -790_100_001,
            alt_dm: None,
        })),
    })
}

fn det_event() -> Event {
    Event::RfDetection(Detection {
        band: Band::Ism2400,
        center_hz: 2_440_000_000,
        bandwidth_hz: 1_000_000,
        power_cdb: -500,
        snr_cdb: 120,
        duration_us: 1_500,
        burst_rate_x100: 20_000,
        hopping: true,
        class: EmitterClass::DroneControl,
        confidence_milli: 700,
    })
}

async fn get(
    app: &Router,
    uri: &str,
    token: Option<&str>,
    reason: Option<&str>,
) -> (StatusCode, serde_json::Value) {
    let mut b = Request::get(uri);
    if let Some(t) = token {
        b = b.header("authorization", format!("Bearer {t}"));
    }
    if let Some(r) = reason {
        b = b.header("x-rfn-reason", r);
    }
    let resp = app
        .clone()
        .oneshot(b.body(Body::empty()).unwrap())
        .await
        .unwrap();
    let status = resp.status();
    let bytes = resp.into_body().collect().await.unwrap().to_bytes();
    (
        status,
        serde_json::from_slice(&bytes).unwrap_or(serde_json::Value::Null),
    )
}

async fn personal_reads(s: &AppState) -> usize {
    s.store
        .audit_entries(0, 10_000)
        .await
        .unwrap()
        .iter()
        .filter(|e| e.action == "personal_info.read")
        .count()
}

async fn ingest_rid(e: &Env, seq: u64) -> i64 {
    let IngestOutcome::Stored(ev) = ingest(&e.state, NODE, seq, ts(now()), rid_event())
        .await
        .unwrap()
    else {
        panic!()
    };
    ev.body["personal_info_id"].as_i64().unwrap()
}

#[tokio::test]
async fn health_is_public_everything_else_needs_a_token() {
    let e = env().await;
    assert_eq!(
        get(&e.app, "/api/health", None, None).await.0,
        StatusCode::OK
    );
    for uri in [
        "/api/nodes",
        "/api/events",
        "/api/detections",
        "/api/alerts",
        "/api/personal/1",
        "/api/audit/verify",
    ] {
        assert_eq!(
            get(&e.app, uri, None, None).await.0,
            StatusCode::UNAUTHORIZED,
            "{uri}"
        );
        assert_eq!(
            get(&e.app, uri, Some("wrong-token-0123456789"), None)
                .await
                .0,
            StatusCode::UNAUTHORIZED,
            "{uri}"
        );
    }
    for t in [VIEWER, OPERATOR, INVESTIGATOR, ADMIN] {
        for uri in [
            "/api/nodes",
            "/api/events?since=0",
            "/api/detections",
            "/api/alerts?since=0&limit=10",
        ] {
            assert_eq!(
                get(&e.app, uri, Some(t), None).await.0,
                StatusCode::OK,
                "{uri}"
            );
        }
    }
    let (_, nodes) = get(&e.app, "/api/nodes", Some(VIEWER), None).await;
    assert_eq!(nodes[0]["id"], hex_node());
}

fn hex_node() -> String {
    "03".repeat(16)
}

#[tokio::test]
async fn personal_info_is_investigator_only_and_every_read_is_audited() {
    let e = env().await;
    let pid = ingest_rid(&e, 1).await;
    let uri = format!("/api/personal/{pid}");

    for t in [VIEWER, OPERATOR, ADMIN] {
        assert_eq!(
            get(&e.app, &uri, Some(t), Some("curious")).await.0,
            StatusCode::FORBIDDEN
        );
    }
    assert_eq!(
        personal_reads(&e.state).await,
        0,
        "refused requests read nothing"
    );
    assert_eq!(
        get(&e.app, &uri, Some(INVESTIGATOR), None).await.0,
        StatusCode::BAD_REQUEST,
        "reason required"
    );
    assert_eq!(personal_reads(&e.state).await, 0);

    let (st, body) = get(&e.app, &uri, Some(INVESTIGATOR), Some("case 2026-0042")).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(body["operator_id"], OP_ID);
    assert_eq!(body["operator_position"]["lat_e7"], 438_400_001);
    assert_eq!(personal_reads(&e.state).await, 1);
    get(&e.app, &uri, Some(INVESTIGATOR), Some("case 2026-0042")).await;
    assert_eq!(personal_reads(&e.state).await, 2);
    let (st, _) = get(
        &e.app,
        "/api/personal/987654",
        Some(INVESTIGATOR),
        Some("case 2026-0042"),
    )
    .await;
    assert_eq!(st, StatusCode::NOT_FOUND);
    assert_eq!(personal_reads(&e.state).await, 3, "misses are audited too");
    let last = e
        .state
        .store
        .audit_entries(0, 100)
        .await
        .unwrap()
        .pop()
        .unwrap();
    assert_eq!(
        (last.actor.as_str(), last.reason.as_str()),
        ("inv", "case 2026-0042")
    );

    // No other endpoint leaks the operator fields, for any role.
    for t in [VIEWER, OPERATOR, INVESTIGATOR, ADMIN] {
        let (_, evs) = get(&e.app, "/api/events", Some(t), None).await;
        let s = evs.to_string();
        assert!(!s.contains(OP_ID) && !s.contains("438400001"), "{s}");
    }
}

#[tokio::test]
async fn viewer_gets_redacted_events_operator_does_not() {
    let e = env().await;
    ingest_rid(&e, 1).await;
    let (_, v) = get(&e.app, "/api/events", Some(VIEWER), None).await;
    assert_eq!(v[0]["body"]["uas_id"], "redacted");
    assert_eq!(v[0]["body"]["ua_position"]["lat_e7"], 438_500_000);
    assert!(v[0]["body"].get("personal_info_id").is_none());
    let (_, o) = get(&e.app, "/api/events", Some(OPERATOR), None).await;
    assert_eq!(o[0]["body"]["uas_id"], UAS);
    assert_eq!(o[0]["body"]["ua_position"]["lat_e7"], 438_512_345);
    assert_eq!(o[0]["body"]["has_operator_info"], true);
}

#[tokio::test]
async fn audit_verify_is_admin_only_and_detects_tampering() {
    let e = env().await;
    let pid = ingest_rid(&e, 1).await;
    for _ in 0..3 {
        get(
            &e.app,
            &format!("/api/personal/{pid}"),
            Some(INVESTIGATOR),
            Some("case 7"),
        )
        .await;
    }
    for t in [VIEWER, OPERATOR, INVESTIGATOR] {
        assert_eq!(
            get(&e.app, "/api/audit/verify", Some(t), None).await.0,
            StatusCode::FORBIDDEN
        );
    }
    let (st, r) = get(&e.app, "/api/audit/verify", Some(ADMIN), None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(r["rows"], 3);
    assert!(r["broken"].is_null());

    // Someone with DB access hides who read the record.
    sqlx_exec(&e.state, "DROP TRIGGER audit_log_no_update").await;
    sqlx_exec(
        &e.state,
        "UPDATE audit_log SET actor = 'nobody' WHERE id = 2",
    )
    .await;
    let (_, r) = get(&e.app, "/api/audit/verify", Some(ADMIN), None).await;
    assert_eq!(r["broken"]["row_id"], 2);
    assert_eq!(r["broken"]["kind"], "hash");
    assert_eq!(r["rows"], 1);
}

async fn sqlx_exec(s: &AppState, q: &'static str) {
    sqlx::query(q).execute(s.store.pool()).await.unwrap();
}

#[tokio::test]
async fn retention_removes_old_rows_seen_through_the_api() {
    let e = env().await;
    let n = now();
    let day = u64::try_from(DAY_NS).unwrap();
    ingest(&e.state, NODE, 1, ts(n - 31 * day), det_event())
        .await
        .unwrap();
    ingest(&e.state, NODE, 2, ts(n - day), det_event())
        .await
        .unwrap();
    let pid_old = {
        let IngestOutcome::Stored(ev) = ingest(&e.state, NODE, 3, ts(n - 8 * day), rid_event())
            .await
            .unwrap()
        else {
            panic!()
        };
        ev.body["personal_info_id"].as_i64().unwrap()
    };
    let (_, d) = get(&e.app, "/api/detections", Some(OPERATOR), None).await;
    assert_eq!(d.as_array().unwrap().len(), 2);

    let rep = e
        .state
        .store
        .run_retention(&RetentionPolicy::default(), store::now_ns())
        .await
        .unwrap();
    assert_eq!((rep.detections, rep.personal_info), (1, 1));
    let (_, d) = get(&e.app, "/api/detections", Some(OPERATOR), None).await;
    assert_eq!(d.as_array().unwrap().len(), 1);
    let (st, _) = get(
        &e.app,
        &format!("/api/personal/{pid_old}"),
        Some(INVESTIGATOR),
        Some("late"),
    )
    .await;
    assert_eq!(st, StatusCode::NOT_FOUND);
}

#[tokio::test]
async fn duplicate_seq_is_not_pushed_twice() {
    let e = env().await;
    let mut rx = e.state.push.subscribe();
    assert!(matches!(
        ingest(&e.state, NODE, 5, ts(now()), det_event())
            .await
            .unwrap(),
        IngestOutcome::Stored(_)
    ));
    assert_eq!(
        ingest(&e.state, NODE, 5, ts(now()), det_event())
            .await
            .unwrap(),
        IngestOutcome::Duplicate
    );
    rx.recv().await.unwrap();
    assert!(rx.try_recv().is_err());
}

// ---------- WebSocket ----------

async fn serve(e: &Env) -> std::net::SocketAddr {
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let app = e.app.clone();
    tokio::spawn(async move { axum::serve(listener, app).await.unwrap() });
    addr
}

type Ws =
    tokio_tungstenite::WebSocketStream<tokio_tungstenite::MaybeTlsStream<tokio::net::TcpStream>>;

async fn next_json(ws: &mut Ws) -> serde_json::Value {
    loop {
        let m = tokio::time::timeout(Duration::from_secs(5), ws.next())
            .await
            .expect("ws timeout")
            .unwrap()
            .unwrap();
        if let tungstenite::Message::Text(t) = m {
            return serde_json::from_str(t.as_str()).unwrap();
        }
    }
}

#[tokio::test]
async fn websocket_receives_ingested_events_and_alerts() {
    let e = env().await;
    let addr = serve(&e).await;

    // Operator authenticates with a header.
    let mut req = format!("ws://{addr}/ws").into_client_request().unwrap();
    req.headers_mut().insert(
        "authorization",
        format!("Bearer {OPERATOR}").parse().unwrap(),
    );
    let (mut op, _) = tokio_tungstenite::connect_async(req).await.unwrap();
    assert_eq!(next_json(&mut op).await["type"], "hello");

    // Viewer authenticates with the first message, as the browser page does.
    let (mut viewer, _) = tokio_tungstenite::connect_async(format!("ws://{addr}/ws"))
        .await
        .unwrap();
    viewer
        .send(tungstenite::Message::Text(
            format!(r#"{{"token":"{VIEWER}"}}"#).into(),
        ))
        .await
        .unwrap();
    let hello = next_json(&mut viewer).await;
    assert_eq!(
        (hello["type"].as_str(), hello["role"].as_str()),
        (Some("hello"), Some("viewer"))
    );

    ingest_rid(&e, 1).await;
    let m = next_json(&mut op).await;
    assert_eq!(m["type"], "event");
    assert_eq!(m["event"]["kind"], "rid");
    assert_eq!(m["event"]["body"]["uas_id"], UAS);
    assert!(!m.to_string().contains(OP_ID));
    let v = next_json(&mut viewer).await;
    assert_eq!(v["event"]["body"]["uas_id"], "redacted");
    assert!(!v.to_string().contains(OP_ID));

    let alert = NewAlert {
        ts_ns: store::now_ns(),
        rule_id: "nc-drone-2g4".into(),
        severity: "high".into(),
        message: "possible non-cooperative drone".into(),
        track_ref: Some("trk-1".into()),
    };
    publish_alert(&e.state, &alert).await.unwrap();
    let a = next_json(&mut op).await;
    assert_eq!(
        (a["type"].as_str(), a["alert"]["track_ref"].as_str()),
        (Some("alert"), Some("trk-1"))
    );
    let a = next_json(&mut viewer).await;
    assert_eq!(a["type"], "alert");
    assert!(a["alert"]["track_ref"].is_null());
}

#[tokio::test]
async fn websocket_rejects_bad_token() {
    let e = env().await;
    let addr = serve(&e).await;
    let (mut ws, _) = tokio_tungstenite::connect_async(format!("ws://{addr}/ws"))
        .await
        .unwrap();
    ws.send(tungstenite::Message::Text(
        r#"{"token":"not-a-real-token-123"}"#.into(),
    ))
    .await
    .unwrap();
    let m = next_json(&mut ws).await;
    assert_eq!(m["type"], "error");
    ingest(&e.state, NODE, 1, ts(now()), det_event())
        .await
        .unwrap();
    // The socket is closed; no event arrives.
    let rest = tokio::time::timeout(Duration::from_secs(2), ws.next())
        .await
        .unwrap();
    assert!(matches!(
        rest,
        None | Some(Ok(tungstenite::Message::Close(_))) | Some(Err(_))
    ));
}

#[tokio::test]
async fn placeholder_ui_is_served_with_csp() {
    let e = env().await;
    let resp = e
        .app
        .clone()
        .oneshot(Request::get("/").body(Body::empty()).unwrap())
        .await
        .unwrap();
    assert_eq!(resp.status(), StatusCode::OK);
    assert!(
        resp.headers()["content-security-policy"]
            .to_str()
            .unwrap()
            .contains("script-src 'self'")
    );
    let body = resp.into_body().collect().await.unwrap().to_bytes();
    assert!(std::str::from_utf8(&body).unwrap().contains("/app.js"));
    let js = e
        .app
        .clone()
        .oneshot(Request::get("/app.js").body(Body::empty()).unwrap())
        .await
        .unwrap();
    assert_eq!(js.status(), StatusCode::OK);
}

#[tokio::test]
async fn serves_static_dir_when_present() {
    let dir = tempfile::tempdir().unwrap();
    std::fs::write(
        dir.path().join("index.html"),
        "<!DOCTYPE html><title>dist</title>",
    )
    .unwrap();
    let e = env().await;
    let app = router(e.state.clone(), Some(dir.path().to_path_buf()));
    let resp = app
        .clone()
        .oneshot(Request::get("/").body(Body::empty()).unwrap())
        .await
        .unwrap();
    let body = resp.into_body().collect().await.unwrap().to_bytes();
    assert!(std::str::from_utf8(&body).unwrap().contains("dist"));
    // SPA fallback.
    let resp = app
        .oneshot(Request::get("/map/view").body(Body::empty()).unwrap())
        .await
        .unwrap();
    assert_eq!(resp.status(), StatusCode::OK);
}
