//! API contract tests against the router, in process (docs/sim-platform.md and
//! web/README.md).

mod common;

use std::time::Duration;

use axum::body::Body;
use axum::http::{Request, StatusCode, header};
use futures_util::StreamExt;
use http_body_util::BodyExt;
use serde_json::{Value, json};
use sim::server::{AppState, router, serve};
use tower::ServiceExt;

async fn send(
    state: &AppState,
    req: Request<Body>,
) -> (StatusCode, axum::http::HeaderMap, Vec<u8>) {
    let res = router(state.clone()).oneshot(req).await.unwrap();
    let (parts, body) = res.into_parts();
    let bytes = body.collect().await.unwrap().to_bytes().to_vec();
    (parts.status, parts.headers, bytes)
}

async fn get(state: &AppState, path: &str) -> (StatusCode, axum::http::HeaderMap, Vec<u8>) {
    send(state, Request::get(path).body(Body::empty()).unwrap()).await
}

async fn get_json(state: &AppState, path: &str) -> (StatusCode, Value) {
    let (s, _, b) = get(state, path).await;
    (s, serde_json::from_slice(&b).unwrap())
}

async fn post_json(state: &AppState, path: &str, body: Value) -> (StatusCode, Value) {
    let req = Request::post(path)
        .header(header::CONTENT_TYPE, "application/json")
        .body(Body::from(body.to_string()))
        .unwrap();
    let (s, _, b) = send(state, req).await;
    (s, serde_json::from_slice(&b).unwrap())
}

async fn control(state: &AppState, body: Value) -> Value {
    let (s, v) = post_json(state, "/api/sim/control", body).await;
    assert_eq!(s, StatusCode::OK, "{v}");
    v
}

fn frames_of(jsonl: &[u8]) -> Vec<Value> {
    std::str::from_utf8(jsonl)
        .unwrap()
        .lines()
        .map(|l| serde_json::from_str(l).unwrap())
        .collect()
}

#[tokio::test]
async fn meta_has_the_contract_shape() {
    let dir = tempfile::tempdir().unwrap();
    let st = common::start(dir.path(), false);
    let (s, m) = get_json(&st, "/api/sim/meta").await;
    assert_eq!(s, StatusCode::OK);
    assert_eq!(m["type"], "meta");
    assert_eq!(m["scenario"], "one");
    assert_eq!(m["title"], "Test one");
    assert_eq!(m["description"], "Test scenario");
    assert_eq!(m["duration_ms"], 120_000);
    assert_eq!(m["frame_ms"], 500);
    assert_eq!(m["start_utc"], "2027-01-15T14:00:00Z");
    assert_eq!(
        m["origin"],
        json!({"lat": 43.85, "lon": -79.03, "zoom": 13.0})
    );
    assert_eq!(
        m["modules"],
        json!([{"name": "clock", "kind": "clock-demo", "title": "Clock demo (geometry only)"}])
    );
    assert_eq!(m["notice"], "Simulation only. Nothing is transmitted.");
    // The two readable files and the built-in demo; the broken file is left out.
    let ids: Vec<&str> = m["scenarios"]
        .as_array()
        .unwrap()
        .iter()
        .map(|s| s["id"].as_str().unwrap())
        .collect();
    assert_eq!(ids, ["one", "two", "clock-demo"]);
    assert_eq!(m["scenarios"][1]["title"], "Test two");
}

#[tokio::test]
async fn control_actions_change_state() {
    let dir = tempfile::tempdir().unwrap();
    let st = common::start(dir.path(), false);

    let v = control(&st, json!({"action": "pause"})).await;
    assert_eq!(v["state"], "paused");
    let t0 = v["t_ms"].as_u64().unwrap();
    tokio::time::sleep(Duration::from_millis(400)).await;
    let v = control(&st, json!({"action": "speed", "value": 8})).await;
    assert_eq!(v["speed"], 8.0);
    assert_eq!(v["t_ms"].as_u64().unwrap(), t0, "paused time must not move");

    // Seek forward (milliseconds), then back: time lands on the frame at the target.
    let v = control(&st, json!({"action": "seek", "value": 30_000})).await;
    assert_eq!(v["t_ms"], 30_000);
    assert_eq!(v["state"], "paused");
    let (_, _, body) = get(&st, "/api/sim/frames").await;
    let lines = frames_of(&body);
    assert_eq!(lines[0]["type"], "meta");
    assert_eq!(lines.len(), 1 + 60);
    assert_eq!(lines[1]["t_ms"], 500);
    assert_eq!(lines[60]["t_ms"], 30_000);
    let at_30s = lines[60]["entities"].clone();

    let v = control(&st, json!({"action": "seek", "value": 10_250})).await;
    assert_eq!(v["t_ms"], 10_000);
    let (_, _, body) = get(&st, "/api/sim/frames").await;
    assert_eq!(frames_of(&body).len(), 1 + 20);

    // Deterministic: seeking back and forth reproduces the same frame.
    control(&st, json!({"action": "seek", "value": 30_000})).await;
    let (_, _, body) = get(&st, "/api/sim/frames").await;
    assert_eq!(frames_of(&body)[60]["entities"], at_30s);

    let v = control(&st, json!({"action": "play"})).await;
    assert_eq!(v["state"], "running");
    tokio::time::sleep(Duration::from_millis(500)).await;
    let v = control(&st, json!({"action": "pause"})).await;
    assert!(v["t_ms"].as_u64().unwrap() > 30_000, "{v}");

    let v = control(&st, json!({"action": "restart"})).await;
    assert_eq!(v["state"], "running");
    assert!(v["t_ms"].as_u64().unwrap() < 5_000);

    // Seeking to the end finishes the run; play then starts it again.
    let v = control(&st, json!({"action": "seek", "value": 999_999_999u64})).await;
    assert_eq!(v["state"], "finished");
    assert_eq!(v["t_ms"], 120_000);
    let v = control(&st, json!({"action": "play"})).await;
    assert_eq!(v["state"], "running");

    let v = control(&st, json!({"action": "load", "value": "two"})).await;
    assert_eq!(v["scenario"], "two");
    assert_eq!(v["speed"], 2.0);
    let (_, m) = get_json(&st, "/api/sim/meta").await;
    assert_eq!(m["scenario"], "two");
    assert_eq!(m["duration_ms"], 60_000);
    let v = control(&st, json!({"action": "load", "value": "clock-demo"})).await;
    assert_eq!(v["scenario"], "clock-demo");
}

#[tokio::test]
async fn bad_control_requests_are_refused_with_a_message() {
    let dir = tempfile::tempdir().unwrap();
    let st = common::start(dir.path(), false);
    for body in [
        json!({"action": "fly"}),
        json!({"action": "speed", "value": 0}),
        json!({"action": "speed"}),
        json!({"action": "seek", "value": -5}),
        json!({"action": "load", "value": "no-such-scenario"}),
        json!({"action": "load", "value": "../one"}),
    ] {
        let (s, v) = post_json(&st, "/api/sim/control", body.clone()).await;
        assert_eq!(s, StatusCode::BAD_REQUEST, "{body}");
        assert!(v["error"].as_str().is_some_and(|e| !e.is_empty()), "{body}");
    }
    // Still running the first scenario.
    let (_, m) = get_json(&st, "/api/sim/meta").await;
    assert_eq!(m["scenario"], "one");
}

#[tokio::test]
async fn field_route_takes_ids_with_slashes() {
    let dir = tempfile::tempdir().unwrap();
    let st = common::start(dir.path(), false);
    let (s, g) = get_json(&st, "/api/sim/field/clock/distance").await;
    assert_eq!(s, StatusCode::OK);
    assert_eq!(g["id"], "clock/distance");
    assert_eq!(g["unit"], "m");
    let (rows, cols) = (g["rows"].as_u64().unwrap(), g["cols"].as_u64().unwrap());
    let values = g["values"].as_array().unwrap();
    assert_eq!(values.len() as u64, rows * cols);
    assert!(g["sw"]["lat"].as_f64().unwrap() < g["ne"]["lat"].as_f64().unwrap());
    assert!(g["sw"]["lon"].as_f64().unwrap() < g["ne"]["lon"].as_f64().unwrap());
    let (min, max) = (g["min"].as_f64().unwrap(), g["max"].as_f64().unwrap());
    assert!(values.iter().all(|v| {
        let x = v.as_f64().unwrap();
        x >= min && x <= max
    }));
    assert!(g["nodata"].is_number() && g["title"].is_string());
    // The id announced in the frame is the id the route answers.
    let (_, _, body) = get(&st, "/api/sim/frames").await;
    assert_eq!(frames_of(&body)[1]["fields"][0]["id"], "clock/distance");

    let (s, v) = get_json(&st, "/api/sim/field/nobody/has/this").await;
    assert_eq!(s, StatusCode::NOT_FOUND);
    assert!(v["error"].as_str().unwrap().contains("nobody/has/this"));
}

#[tokio::test]
async fn report_is_404_with_a_message_when_no_module_provides_one() {
    let dir = tempfile::tempdir().unwrap();
    let st = common::start(dir.path(), false);
    for path in ["/api/sim/report", "/api/sim/report.json"] {
        let (s, h, b) = get(&st, path).await;
        assert_eq!(s, StatusCode::NOT_FOUND);
        assert!(h[header::CONTENT_TYPE].to_str().unwrap().contains("json"));
        let v: Value = serde_json::from_slice(&b).unwrap();
        assert_eq!(v["error"], "No module in this scenario provides a report.");
    }
}

#[tokio::test]
async fn report_is_served_when_a_module_provides_one() {
    let dir = tempfile::tempdir().unwrap();
    let st = common::start(dir.path(), true);
    let (s, h, b) = get(&st, "/api/sim/report").await;
    assert_eq!(s, StatusCode::OK);
    assert!(
        h[header::CONTENT_TYPE]
            .to_str()
            .unwrap()
            .starts_with("text/html")
    );
    assert!(
        h[header::CONTENT_SECURITY_POLICY]
            .to_str()
            .unwrap()
            .contains("sandbox")
    );
    assert!(String::from_utf8(b).unwrap().contains("Test report"));
    let (s, v) = get_json(&st, "/api/sim/report.json").await;
    assert_eq!(s, StatusCode::OK);
    assert_eq!(v, json!({"ok": true}));
}

#[tokio::test]
async fn build_catalog_and_evaluate() {
    let dir = tempfile::tempdir().unwrap();
    let st = common::start(dir.path(), false);
    let (s, cat) = get_json(&st, "/api/build/catalog").await;
    assert_eq!(s, StatusCode::OK);
    for class in [
        "frames",
        "motors",
        "propellers",
        "escs",
        "batteries",
        "flight_controllers",
        "radios",
        "antennas",
    ] {
        let parts = cat[class].as_array().unwrap();
        assert!(!parts.is_empty(), "{class}");
        assert!(
            parts
                .iter()
                .all(|p| p["id"].is_string() && p["name"].is_string()),
            "{class}"
        );
    }
    let selection = cat["default_selection"].clone();
    assert!(selection["frame"].is_string());

    let (s, out) = post_json(
        &st,
        "/api/build/evaluate",
        json!({"selection": selection, "conditions": {"temperature_c": -20, "payload_g": 200, "wind_mps": 5}}),
    )
    .await;
    assert_eq!(s, StatusCode::OK, "{out}");
    let m = &out["metrics"];
    for key in [
        "all_up_mass_g",
        "thrust_to_weight",
        "hover_power_w",
        "hover_endurance_expected_min",
        "range_into_wind_expected_km",
    ] {
        assert!(m[key].as_f64().is_some_and(|x| x > 0.0), "{key}: {m}");
    }
    assert!(out["warnings"].is_array());
    assert!(
        out["mass_breakdown_g"]
            .as_object()
            .is_some_and(|o| o.len() >= 3)
    );
    assert!(out["power_curve"].as_array().is_some_and(|a| a.len() >= 3));
    assert!(out["vehicle"]["mass_kg"].as_f64().is_some_and(|x| x > 0.0));
    assert_eq!(out["full_report"]["conditions"]["temperature_c"], -20.0);

    // A selection naming a part that does not exist is answered, not refused: the
    // problem is in `warnings`.
    let mut bad = cat["default_selection"].clone();
    bad["motor"] = json!("no_such_motor");
    let (s, out) = post_json(&st, "/api/build/evaluate", json!({"selection": bad})).await;
    assert_eq!(s, StatusCode::OK);
    assert_eq!(out["valid"], false);
    assert!(
        out["warnings"]
            .as_array()
            .unwrap()
            .iter()
            .any(|w| w["severity"] == "error")
    );

    let (s, out) = post_json(
        &st,
        "/api/build/evaluate",
        json!({"selection": {"frame": 1}}),
    )
    .await;
    assert_eq!(s, StatusCode::BAD_REQUEST);
    assert!(out["error"].is_string());
}

#[tokio::test]
async fn static_files_and_security_headers() {
    let dir = tempfile::tempdir().unwrap();
    let st = common::start(dir.path(), false);
    let (s, h, b) = get(&st, "/").await;
    assert_eq!(s, StatusCode::OK);
    assert!(
        h[header::CONTENT_TYPE]
            .to_str()
            .unwrap()
            .starts_with("text/html")
    );
    assert!(String::from_utf8(b).unwrap().contains("<!--SIM:ASSETS-->"));
    let csp = h[header::CONTENT_SECURITY_POLICY].to_str().unwrap();
    assert!(csp.contains("script-src 'self'") && !csp.contains("unsafe"));
    assert!(
        csp.contains("https://tile.openstreetmap.org") && csp.contains("https://s3.amazonaws.com")
    );
    assert_eq!(h[header::X_CONTENT_TYPE_OPTIONS], "nosniff");
    assert_eq!(h["referrer-policy"], "no-referrer");

    let (s, h, _) = get(&st, "/js/main.js").await;
    assert_eq!(s, StatusCode::OK);
    assert!(
        h[header::CONTENT_TYPE]
            .to_str()
            .unwrap()
            .starts_with("text/javascript")
    );
    let (s, h, _) = get(&st, "/vendor/maplibre-gl.css").await;
    assert_eq!(s, StatusCode::OK);
    assert!(
        h[header::CONTENT_TYPE]
            .to_str()
            .unwrap()
            .starts_with("text/css")
    );

    for path in [
        "/nope.js",
        "/../Cargo.toml",
        "/js/../../Cargo.toml",
        "/%2e%2e/Cargo.toml",
        "/api/nope",
    ] {
        let (s, _, _) = get(&st, path).await;
        assert_eq!(s, StatusCode::NOT_FOUND, "{path}");
    }

    // Bound to localhost: a request addressed to another name is refused.
    let req = Request::get("/api/sim/meta")
        .header(header::HOST, "evil.example:8787")
        .body(Body::empty())
        .unwrap();
    assert_eq!(send(&st, req).await.0, StatusCode::FORBIDDEN);
    for host in ["localhost:8787", "127.0.0.1:8787", "[::1]:8787"] {
        let req = Request::get("/api/sim/meta")
            .header(header::HOST, host)
            .body(Body::empty())
            .unwrap();
        assert_eq!(send(&st, req).await.0, StatusCode::OK, "{host}");
    }
}

#[tokio::test]
async fn requests_from_another_site_are_refused() {
    let dir = tempfile::tempdir().unwrap();
    let st = common::start(dir.path(), false);
    let with = |origin: &str| {
        Request::get("/api/sim/meta")
            .header(header::HOST, "127.0.0.1:8787")
            .header(header::ORIGIN, origin)
            .body(Body::empty())
            .unwrap()
    };
    for origin in [
        "https://evil.example",
        "http://127.0.0.1:9999",
        "http://localhost:8787",
        "null",
        "file://",
    ] {
        assert_eq!(
            send(&st, with(origin)).await.0,
            StatusCode::FORBIDDEN,
            "{origin}"
        );
    }
    assert_eq!(
        send(&st, with("http://127.0.0.1:8787")).await.0,
        StatusCode::OK
    );

    // A cross-site page cannot open the WebSocket either (it is not covered by the
    // same-origin policy, so the server has to check).
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    tokio::spawn(async move { serve(st, listener).await });
    use tokio_tungstenite::tungstenite::client::IntoClientRequest;
    let mut req = format!("ws://{addr}/ws/sim").into_client_request().unwrap();
    req.headers_mut()
        .insert("origin", "https://evil.example".parse().unwrap());
    assert!(tokio_tungstenite::connect_async(req).await.is_err());
    let mut req = format!("ws://{addr}/ws/sim").into_client_request().unwrap();
    req.headers_mut()
        .insert("origin", format!("http://{addr}").parse().unwrap());
    assert!(tokio_tungstenite::connect_async(req).await.is_ok());
}

#[tokio::test]
async fn disk_assets_do_not_escape_their_directory() {
    let dir = tempfile::tempdir().unwrap();
    let web = dir.path().join("web");
    std::fs::create_dir(&web).unwrap();
    std::fs::write(web.join("index.html"), "<p>disk</p>").unwrap();
    std::fs::write(dir.path().join("secret.txt"), "secret").unwrap();
    let scen = dir.path().join("scen");
    std::fs::create_dir(&scen).unwrap();
    let mut st = common::start(&scen, false);
    st.web = sim::web::WebAssets::Disk(web);
    let (s, _, b) = get(&st, "/").await;
    assert_eq!(
        (s, b.as_slice()),
        (StatusCode::OK, b"<p>disk</p>".as_slice())
    );
    for path in [
        "/../secret.txt",
        "/..%2fsecret.txt",
        "//secret.txt",
        "/%2e%2e/secret.txt",
    ] {
        let (s, _, b) = get(&st, path).await;
        assert_eq!(s, StatusCode::NOT_FOUND, "{path}");
        assert!(!b.windows(6).any(|w| w == b"secret"));
    }
}

#[tokio::test]
async fn websocket_sends_meta_then_frames_in_order() {
    let dir = tempfile::tempdir().unwrap();
    let st = common::start(dir.path(), false);
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let server_state = st.clone();
    tokio::spawn(async move { serve(server_state, listener).await });

    // Let a little history build up, so the late subscriber gets it replayed.
    control(&st, json!({"action": "speed", "value": 50})).await;
    tokio::time::sleep(Duration::from_millis(300)).await;

    let (mut ws, _) = tokio_tungstenite::connect_async(format!("ws://{addr}/ws/sim"))
        .await
        .unwrap();
    let mut msgs: Vec<Value> = Vec::new();
    while msgs.len() < 25 {
        let m = tokio::time::timeout(Duration::from_secs(10), ws.next())
            .await
            .expect("a message within 10 s")
            .unwrap()
            .unwrap();
        if let tokio_tungstenite::tungstenite::Message::Text(t) = m {
            msgs.push(serde_json::from_str(t.as_str()).unwrap());
        }
    }
    assert_eq!(msgs[0]["type"], "meta");
    assert_eq!(msgs[0]["scenario"], "one");
    assert_eq!(
        msgs[0]["notice"],
        "Simulation only. Nothing is transmitted."
    );
    let times: Vec<u64> = msgs[1..]
        .iter()
        .map(|f| {
            assert_eq!(f["type"], "frame");
            f["t_ms"].as_u64().unwrap()
        })
        .collect();
    assert_eq!(times[0], 500, "history starts at the first frame");
    assert_eq!(msgs[24]["speed"], 50.0);
    assert_eq!(msgs[24]["state"], "running");
    assert!(times.windows(2).all(|w| w[1] == w[0] + 500), "{times:?}");

    // A scenario switch arrives as a meta message, then frames of the new run.
    control(&st, json!({"action": "load", "value": "two"})).await;
    let mut saw_meta = false;
    loop {
        let m = tokio::time::timeout(Duration::from_secs(10), ws.next())
            .await
            .expect("a message within 10 s")
            .unwrap()
            .unwrap();
        let tokio_tungstenite::tungstenite::Message::Text(t) = m else {
            continue;
        };
        let v: Value = serde_json::from_str(t.as_str()).unwrap();
        if v["type"] == "meta" {
            assert_eq!(v["scenario"], "two");
            saw_meta = true;
        } else if saw_meta {
            assert_eq!(v["t_ms"], 500);
            break;
        }
    }
}
