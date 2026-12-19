//! End to end with Zenoh in the loop: the simulated fleet (`rfn-sim`) seals every event
//! in a signed envelope and publishes it with `bus::Publisher` (client mode) to this
//! server's Zenoh router on a random localhost port; the server verifies, stores and
//! fuses it, and `GET /api/tracks` shows the tracks. Plain TCP on 127.0.0.1 only.

use std::time::Duration;

use axum::body::Body;
use axum::http::{Request, StatusCode};
use http_body_util::BodyExt;
use rfn_sim::bus_link::{self, DemoOptions, LinkError, ServerConfigOptions};
use rfn_sim::{Scenario, Simulator};
use serde_json::Value;
use server::config::Config;
use tower::ServiceExt;

const SITE: &str = "e2e";
const KEY_SEED: u64 = 42;
const OPERATOR: &str = "e2e-operator-token-0123456789";
const VIEWER: &str = "e2e-viewer-token-0123456789";

fn free_port() -> u16 {
    std::net::TcpListener::bind("127.0.0.1:0")
        .unwrap()
        .local_addr()
        .unwrap()
        .port()
}

fn scenario(duration_s: f64) -> Scenario {
    let p =
        std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenarios/two-drones.toml");
    let mut sc = Scenario::load(p).expect("scenario loads");
    sc.scenario.duration_s = duration_s;
    sc
}

fn config(sc: &Scenario, listen: &str) -> Config {
    let text = bus_link::server_config_toml(
        sc,
        &ServerConfigOptions {
            key_seed: KEY_SEED,
            listen: listen.to_owned(),
            site: SITE.to_owned(),
            http_bind: "127.0.0.1:0".to_owned(),
            db_path: ":memory:".to_owned(),
            tokens: vec![
                ("op".into(), OPERATOR.into(), "operator".into()),
                ("wall".into(), VIEWER.into(), "viewer".into()),
            ],
        },
    )
    .expect("config text");
    Config::from_toml_str(&text).expect("server accepts the written config")
}

fn opts(listen: &str, key_seed: u64, seq_base: u64, ack_wait: Duration) -> DemoOptions {
    DemoOptions {
        connect: listen.to_owned(),
        site: SITE.to_owned(),
        key_seed,
        speed: None,
        tls: None,
        queue_path: None,
        seq_base,
        ack_wait,
    }
}

async fn get(app: &axum::Router, uri: &str, token: Option<&str>) -> (StatusCode, Value) {
    let mut req = Request::get(uri);
    if let Some(t) = token {
        req = req.header("authorization", format!("Bearer {t}"));
    }
    let res = app
        .clone()
        .oneshot(req.body(Body::empty()).unwrap())
        .await
        .unwrap();
    let status = res.status();
    let bytes = res.into_body().collect().await.unwrap().to_bytes();
    (
        status,
        serde_json::from_slice(&bytes).unwrap_or(Value::Null),
    )
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn simulated_fleet_reaches_fusion_over_zenoh() {
    let listen = format!("tcp/127.0.0.1:{}", free_port());
    // 90 s: d1 broadcasts Remote ID from the start, the RF-only drone d2 appears at 60 s.
    let sc = scenario(90.0);
    let cfg = config(&sc, &listen);
    let state = server::build_state(&cfg).await.expect("state");
    let link = server::bus_link::start(state.clone(), cfg.bus.as_ref().unwrap(), &cfg.nodes)
        .await
        .expect("Zenoh router starts");
    let app = server::router(state, None).layer(axum::Extension(link.board.clone()));

    let mut sim = Simulator::new(&sc).unwrap();
    let summary = bus_link::run_demo(
        &mut sim,
        &opts(&listen, KEY_SEED, 1_000, Duration::from_secs(30)),
        |_| {},
    )
    .await
    .expect("every envelope published and acknowledged");
    assert!(summary.published > 300, "{summary:?}");
    assert_eq!(summary.simulated_ms, 90_000);

    // Acks follow verification; storing and fusion follow right after.
    let deadline = tokio::time::Instant::now() + Duration::from_secs(15);
    while link.board.stats().stored < summary.published {
        assert!(
            tokio::time::Instant::now() < deadline,
            "stored {:?} of {}",
            link.board.stats(),
            summary.published
        );
        tokio::time::sleep(Duration::from_millis(50)).await;
    }
    let stats = link.board.stats();
    assert_eq!(stats.verified, summary.published, "{stats:?}");
    assert_eq!(stats.rejected, 0, "{stats:?}");

    // Tracks at the server: d1's Remote ID track and an RF emitter track.
    let (status, body) = get(&app, "/api/tracks", Some(OPERATOR)).await;
    assert_eq!(status, StatusCode::OK);
    assert_eq!(body["enabled"], true);
    let tracks = body["tracks"].as_array().expect("tracks");
    let text = body.to_string();
    assert!(tracks.len() >= 2, "{text}");
    assert!(
        text.contains("SIMRID0000000000001"),
        "Remote ID track: {text}"
    );
    assert!(
        text.contains("rf_emitter") || text.contains("RfEmitter"),
        "{text}"
    );
    // R5: the operator ID never appears, only that one was withheld.
    assert!(!text.contains("CAN-OP-SIM"), "{text}");
    assert_eq!(body["bus"]["stored"].as_u64(), Some(summary.published));

    // Viewer: no operator block; no token: refused.
    let (status, body) = get(&app, "/api/tracks", Some(VIEWER)).await;
    assert_eq!(status, StatusCode::OK);
    assert!(
        body["tracks"]
            .as_array()
            .unwrap()
            .iter()
            .all(|t| t["operator"].is_null())
    );
    assert_eq!(
        get(&app, "/api/tracks", None).await.0,
        StatusCode::UNAUTHORIZED
    );

    // The stored events are served by the existing API too.
    let (status, body) = get(&app, "/api/events?limit=5000", Some(OPERATOR)).await;
    assert_eq!(status, StatusCode::OK);
    assert!(body.as_array().is_some_and(|a| !a.is_empty()), "{body}");

    // A fleet signing with keys the server does not know is never acknowledged (the
    // ack is the highest verified sequence number, so start above the first run's).
    let mut sim = Simulator::new(&scenario(3.0)).unwrap();
    let wrong = opts(&listen, KEY_SEED + 1, 1_000_000, Duration::from_secs(3));
    let r = bus_link::run_demo(&mut sim, &wrong, |_| {}).await;
    assert!(matches!(r, Err(LinkError::NotAcked(..))), "{r:?}");
    assert!(link.board.stats().rejected > 0);
    assert_eq!(link.board.stats().stored, summary.published);

    link.close().await;
}
