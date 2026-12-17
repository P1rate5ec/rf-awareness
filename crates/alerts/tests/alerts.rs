use alerts::{
    AlertConfig, AlertEngine, AlertKind, AlertSink, Condition, LogSink, Polygon, Severity,
    SinkError, SinkRouter, SmsGateway, SmsSink, WebhookConfig, WebhookSink,
};
use async_trait::async_trait;
use fusion::geo::geo_point;
use fusion::{
    Associator, Enu, Fusion, FusionConfig, LocalFrame, NodeInfo, NodeRegistry, Role, VerifiedEvent,
};
use proptest::prelude::*;
use rfn_types::{
    Band, Detection, EmitterClass, Event, FloorRise, GeoPoint, Health, NodeId, PersonalInfo,
    RidObs, RidTransport, TimeQuality, Timestamp, UasIdType,
};
use std::sync::{Arc, Mutex};
use tokio::io::{AsyncReadExt, AsyncWriteExt};

const LAT0: f64 = 43.8509;
const LON0: f64 = -79.0204;
/// 2027-01-15 12:00:00 UTC.
const T0_NS: u64 = 1_800_014_400_000_000_000;

fn ts(s: f64) -> Timestamp {
    Timestamp {
        unix_ns: T0_NS + (s * 1e9) as u64,
        quality: TimeQuality::Ntp,
    }
}
fn nid(b: u8) -> NodeId {
    NodeId([b; 16])
}
fn origin() -> GeoPoint {
    geo_point(LAT0, LON0, Some(100.0))
}
fn fusion_engine() -> Fusion {
    let frame = LocalFrame::new(origin());
    let mut r = NodeRegistry::new();
    for (i, (e, n)) in [(0.0, 0.0), (1000.0, 0.0), (500.0, 900.0)]
        .iter()
        .enumerate()
    {
        r.insert(
            nid(i as u8 + 1),
            NodeInfo {
                name: format!("n{}", i + 1),
                position: frame.to_geo(Enu::new(*e, *n, 0.0), false),
            },
        );
    }
    Fusion::new(FusionConfig::new(origin()), r)
}
fn ev(node: u8, t: f64, event: Event) -> VerifiedEvent {
    VerifiedEvent {
        node: nid(node),
        ts: ts(t),
        event,
    }
}
fn det() -> Event {
    Event::RfDetection(Detection {
        band: Band::Ism2400,
        center_hz: 2_440_000_000,
        bandwidth_hz: 1_000_000,
        power_cdb: -350,
        snr_cdb: 150,
        duration_us: 1400,
        burst_rate_x100: 50000,
        hopping: true,
        class: EmitterClass::DroneControl,
        confidence_milli: 900,
    })
}
const OP_ID: &str = "CAN-OP-777";
fn rid(id: &str, pos: GeoPoint) -> Event {
    Event::RidObservation(RidObs {
        transport: RidTransport::WifiBeacon,
        rssi_dbm: -60,
        channel: 6,
        uas_id_type: UasIdType::SerialNumber,
        uas_id: id.try_into().unwrap(),
        ua_position: Some(pos),
        speed_cms: None,
        track_cdeg: None,
        vertical_speed_cms: None,
        operator_id: Some(PersonalInfo::new(OP_ID.try_into().unwrap())),
        operator_position: Some(PersonalInfo::new(geo_point(43.86012, -79.03456, None))),
    })
}

const RULES: &str = r#"
[quiet_hours]
start = "22:00"
end = "06:00"
utc_offset_minutes = -300
min_severity = "high"

[[rule]]
id = "nc-drone"
kind = "drone_without_remote_id"
severity = "high"
cooldown_s = 120
sinks = ["log", "ptt"]
min_duration_s = 5
bands = ["Ism2400", "Ism900"]

[[rule]]
id = "north-gate"
kind = "drone_in_zone"
severity = "medium"
zone = "north gate"
sinks = ["ptt"]
polygon = [[43.8500, -79.0220], [43.8530, -79.0220], [43.8530, -79.0180], [43.8500, -79.0180], [43.8500, -79.0220]]

[[rule]]
id = "gnss"
kind = "floor_rise"
severity = "high"
bands = ["GnssL1"]
min_delta_db = 10
min_duration_ms = 5000

[[rule]]
id = "offline"
kind = "node_offline"
severity = "low"
timeout_s = 120
respect_quiet_hours = false
"#;

fn engine() -> AlertEngine {
    AlertEngine::new(AlertConfig::from_toml(RULES).unwrap())
}

#[test]
fn config_parses_and_validates() {
    let c = AlertConfig::from_toml(RULES).unwrap();
    assert_eq!(c.rules.len(), 4);
    assert!(
        matches!(c.rules[0].condition, Condition::DroneWithoutRemoteId { ref bands, min_duration_s } if bands.len() == 2 && min_duration_s == 5.0)
    );
    assert_eq!(c.rules[1].cooldown_s, 120, "default cooldown");
    assert!(!c.rules[3].respect_quiet_hours);

    let bad_poly =
        "[[rule]]\nid='z'\nkind='drone_in_zone'\nzone='z'\npolygon=[[43.0,-79.0],[43.1,-79.0]]";
    assert!(AlertConfig::from_toml(bad_poly).is_err());
    let collinear = "[[rule]]\nid='z'\nkind='drone_in_zone'\nzone='z'\npolygon=[[43.0,-79.0],[43.1,-79.0],[43.2,-79.0]]";
    assert!(AlertConfig::from_toml(collinear).is_err());
    let dup = "[[rule]]\nid='a'\nkind='node_offline'\ntimeout_s=5\n[[rule]]\nid='a'\nkind='node_offline'\ntimeout_s=5";
    assert!(AlertConfig::from_toml(dup).is_err());
    let unknown = "[[rule]]\nid='a'\nkind='self_destruct'";
    assert!(AlertConfig::from_toml(unknown).is_err());
    let bad_qh = "[quiet_hours]\nstart='25:00'\nend='06:00'\nmin_severity='high'";
    assert!(AlertConfig::from_toml(bad_qh).is_err());
}

/// Run an RF-only drone (no Remote ID) for `secs` seconds through fusion + alerts.
fn run_rf_only(secs: u32, with_rid: bool) -> Vec<alerts::Alert> {
    let mut f = fusion_engine();
    let mut a = engine();
    a.name_nodes(f.registry());
    let frame = *f.frame();
    let drone = frame.to_geo(Enu::new(500.0, 300.0, 60.0), true);
    let mut out = Vec::new();
    for k in 0..secs {
        let t = f64::from(k);
        let mut ups = Vec::new();
        if with_rid {
            ups.extend(f.ingest(&ev(3, t, rid("RID-OK", drone))));
        }
        ups.extend(f.ingest(&ev(1, t, det())));
        ups.extend(f.ingest(&ev(2, t + 0.2, det())));
        ups.extend(f.tick(ts(t + 0.5)));
        for u in &ups {
            out.extend(
                a.on_track_update(u)
                    .into_iter()
                    .filter(|x| x.kind == AlertKind::DroneWithoutRemoteId),
            );
        }
    }
    out
}

#[test]
fn rf_only_emitter_fires_once_per_cooldown() {
    // 300 s of activity, cooldown 120 s, min duration 5 s -> fires at ~5 s, ~125 s, ~245 s.
    let alerts = run_rf_only(300, false);
    assert_eq!(
        alerts.len(),
        3,
        "{:#?}",
        alerts.iter().map(|a| a.ts.unix_ns).collect::<Vec<_>>()
    );
    let t: Vec<f64> = alerts
        .iter()
        .map(|a| (a.ts.unix_ns - T0_NS) as f64 / 1e9)
        .collect();
    assert!((5.0..7.0).contains(&t[0]), "{t:?}");
    for w in t.windows(2) {
        assert!(w[1] - w[0] >= 120.0 && w[1] - w[0] < 122.0, "{t:?}");
    }
    let a = &alerts[0];
    assert_eq!(a.severity, Severity::High);
    assert_eq!(a.sinks, vec!["log", "ptt"]);
    assert!(a.text.starts_with("Possible drone without Remote ID: 2.4 GHz drone control link seen by 2 node(s) (n1, n2)"), "{}", a.text);
    assert!(a.location.is_some() && a.track_id.is_some());

    // Within a single cooldown window: exactly one.
    assert_eq!(run_rf_only(60, false).len(), 1);
}

#[test]
fn rf_emitter_with_matching_rid_does_not_fire() {
    assert!(run_rf_only(60, true).is_empty());
}

#[test]
fn drone_in_zone_never_puts_operator_in_text() {
    let mut f = fusion_engine();
    let mut a = engine();
    let inside = geo_point(43.8515, -79.0200, Some(150.0));
    let mut alerts = Vec::new();
    for k in 0..5 {
        for u in f.ingest(&ev(1, f64::from(k), rid("SN-42", inside))) {
            alerts.extend(a.on_track_update(&u));
        }
    }
    assert_eq!(alerts.len(), 1);
    let al = &alerts[0];
    assert_eq!(al.kind, AlertKind::DroneInZone);
    assert_eq!(
        al.text,
        "Remote ID drone SN-42 inside zone north gate. See dashboard."
    );
    assert!(al.operator.is_some(), "kept wrapped for opt-in sinks");
    let json = serde_json::to_string(al).unwrap();
    assert!(
        !json.contains(OP_ID) && !json.contains("43.86012") && !json.contains("438601"),
        "{json}"
    );
    assert!(!format!("{al:?}").contains(OP_ID));

    // Outside the zone: nothing.
    let mut f = fusion_engine();
    let mut a = engine();
    let outside = geo_point(43.8600, -79.0200, Some(150.0));
    for k in 0..5 {
        for u in f.ingest(&ev(1, f64::from(k), rid("SN-43", outside))) {
            assert!(a.on_track_update(&u).is_empty());
        }
    }
}

#[test]
fn floor_rise_thresholds() {
    let mut a = engine();
    let fr = |band, delta_cdb: i16, ms| {
        Event::FloorRise(FloorRise {
            band,
            baseline_cdb: -900,
            current_cdb: -900 + delta_cdb,
            duration_ms: ms,
        })
    };
    assert!(
        a.on_event(&ev(1, 0.0, fr(Band::GnssL1, 90, 6000)))
            .is_empty(),
        "9 dB < 10 dB"
    );
    assert!(
        a.on_event(&ev(1, 0.0, fr(Band::GnssL1, 150, 4000)))
            .is_empty(),
        "too short"
    );
    assert!(
        a.on_event(&ev(1, 0.0, fr(Band::Ism2400, 150, 6000)))
            .is_empty(),
        "band filtered"
    );
    let al = a.on_event(&ev(1, 1.0, fr(Band::GnssL1, 150, 6000)));
    assert_eq!(al.len(), 1);
    assert_eq!(al[0].title, "Possible GNSS L1 interference");
    assert!(al[0].text.contains("noise floor up 15.0 dB for 6 s"));
    // Cooldown per node+band; another node fires independently.
    assert!(
        a.on_event(&ev(1, 30.0, fr(Band::GnssL1, 150, 6000)))
            .is_empty()
    );
    assert_eq!(
        a.on_event(&ev(2, 30.0, fr(Band::GnssL1, 150, 6000))).len(),
        1
    );
    assert_eq!(a.suppressed().1, 1);
}

#[test]
fn node_offline_once_per_outage() {
    let mut a = engine();
    a.watch_node(nid(1), "n1", ts(0.0));
    a.watch_node(nid(2), "n2", ts(0.0));
    let health = || {
        Event::Health(Health {
            uptime_s: 1,
            temp_cdeg: None,
            free_heap: None,
            dropped_events: 0,
            fw_version: "0.1".try_into().unwrap(),
        })
    };
    for k in 0..200 {
        a.on_event(&ev(2, f64::from(k), health()));
    }
    assert!(a.tick(ts(119.0)).is_empty());
    let al = a.tick(ts(121.0));
    assert_eq!(al.len(), 1);
    assert_eq!(al[0].node, Some(nid(1)));
    assert_eq!(al[0].title, "Node offline: n1");
    assert!(
        a.tick(ts(500.0)).iter().all(|x| x.node != Some(nid(1))),
        "one alert per outage"
    );
    // Back online, then silent again -> new outage alert.
    a.on_event(&ev(1, 600.0, health()));
    assert!(a.tick(ts(700.0)).iter().all(|x| x.node != Some(nid(1))));
    assert!(a.tick(ts(721.0)).iter().any(|x| x.node == Some(nid(1))));
}

#[test]
fn quiet_hours_suppress_low_severity_only() {
    // Site offset -05:00. 03:30 UTC = 22:30 local (quiet); 12:00 UTC = 07:00 local (not quiet).
    let toml = r#"
[quiet_hours]
start = "22:00"
end = "06:00"
utc_offset_minutes = -300
min_severity = "high"
[[rule]]
id = "low"
kind = "floor_rise"
severity = "medium"
cooldown_s = 0
[[rule]]
id = "hi"
kind = "floor_rise"
severity = "high"
cooldown_s = 0
"#;
    let mut a = AlertEngine::new(AlertConfig::from_toml(toml).unwrap());
    let day_ns = 86_400_000_000_000u64;
    let midnight = (T0_NS / day_ns) * day_ns;
    let at = |h: f64| VerifiedEvent {
        node: nid(1),
        ts: Timestamp {
            unix_ns: midnight + (h * 3.6e12) as u64,
            quality: TimeQuality::Ntp,
        },
        event: Event::FloorRise(FloorRise {
            band: Band::GnssL1,
            baseline_cdb: -900,
            current_cdb: -700,
            duration_ms: 9000,
        }),
    };
    let quiet = a.on_event(&at(3.5));
    assert_eq!(
        quiet.iter().map(|x| x.rule_id.as_str()).collect::<Vec<_>>(),
        vec!["hi"]
    );
    let day = a.on_event(&at(12.0));
    assert_eq!(day.len(), 2);
    // 10:59 UTC = 05:59 local (quiet), 11:00 UTC = 06:00 local (end is exclusive).
    assert_eq!(a.on_event(&at(10.0 + 59.0 / 60.0)).len(), 1);
    assert_eq!(a.on_event(&at(11.0)).len(), 2);
    assert_eq!(a.suppressed().0, 2);
}

#[test]
fn geofence_edge_cases() {
    // ~300 m x ~320 m rectangle.
    let sq = Polygon::new(&[
        [43.85, -79.02],
        [43.85, -79.016],
        [43.853, -79.016],
        [43.853, -79.02],
    ])
    .unwrap();
    assert!(sq.contains(&geo_point(43.8515, -79.018, None)));
    assert!(!sq.contains(&geo_point(43.8535, -79.018, None)));
    assert!(
        sq.contains(&geo_point(43.85, -79.018, None)),
        "on south edge"
    );
    assert!(
        sq.contains(&geo_point(43.853, -79.016, None)),
        "on a vertex"
    );
    assert!(
        sq.contains(&geo_point(43.8515, -79.02, None)),
        "on west edge"
    );
    assert!(
        !sq.contains(&geo_point(43.8515, -79.0201, None)),
        "8 m outside west edge"
    );
    // Ray through a vertex must not double count.
    assert!(!sq.contains(&geo_point(43.853, -79.03, None)));
    assert!(!sq.contains(&geo_point(43.853, -79.01, None)));
    // Altitude ignored.
    assert!(sq.contains(&geo_point(43.8515, -79.018, Some(5000.0))));

    // Concave U shape: notch from the north between lon -79.019 and -79.017, down to lat 43.851.
    let u = Polygon::new(&[
        [43.85, -79.02],
        [43.85, -79.016],
        [43.853, -79.016],
        [43.853, -79.017],
        [43.851, -79.017],
        [43.851, -79.019],
        [43.853, -79.019],
        [43.853, -79.02],
    ])
    .unwrap();
    assert!(
        !u.contains(&geo_point(43.852, -79.018, None)),
        "inside the notch = outside"
    );
    assert!(
        u.contains(&geo_point(43.8505, -79.018, None)),
        "base of the U"
    );
    assert!(u.contains(&geo_point(43.852, -79.0195, None)), "left arm");
    assert!(u.contains(&geo_point(43.852, -79.0165, None)), "right arm");

    // Closing vertex duplicated: same result; degenerate polygons rejected.
    let closed = Polygon::new(&[
        [43.85, -79.02],
        [43.85, -79.016],
        [43.853, -79.016],
        [43.85, -79.02],
    ])
    .unwrap();
    assert!(closed.contains(&geo_point(43.8505, -79.0165, None)));
    assert!(Polygon::new(&[[43.85, -79.02], [43.85, -79.02], [43.85, -79.016]]).is_none());
    assert!(Polygon::new(&[[91.0, 0.0], [0.0, 1.0], [1.0, 1.0]]).is_none());
}

proptest! {
    #[test]
    fn geofence_matches_box(lat in 43.849f64..43.854, lon in -79.021f64..-79.015) {
        let sq = Polygon::new(&[[43.85, -79.02], [43.85, -79.016], [43.853, -79.016], [43.853, -79.02]]).unwrap();
        // Stay clear of the 0.5 m edge tolerance (~5e-6 deg).
        let margin = 1e-5;
        let clearly_in = lat > 43.85 + margin && lat < 43.853 - margin && lon > -79.02 + margin && lon < -79.016 - margin;
        let clearly_out = lat < 43.85 - margin || lat > 43.853 + margin || lon < -79.02 - margin || lon > -79.016 + margin;
        let c = sq.contains(&geo_point(lat, lon, None));
        if clearly_in { prop_assert!(c); }
        if clearly_out { prop_assert!(!c); }
    }
}

// ---------------------------------------------------------------- sinks

fn sample_alert() -> alerts::Alert {
    let mut f = fusion_engine();
    let mut a = engine();
    let inside = geo_point(43.8515, -79.0200, Some(150.0));
    let mut out = Vec::new();
    for k in 0..3 {
        for u in f.ingest(&ev(1, f64::from(k), rid("SN-42", inside))) {
            out.extend(a.on_track_update(&u));
        }
    }
    out.remove(0)
}

/// Minimal one-shot HTTP/1.1 server: captures one request body, replies with `status`.
async fn one_shot_server(status: u16) -> (String, tokio::task::JoinHandle<(String, String)>) {
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let url = format!("http://{}/hook", listener.local_addr().unwrap());
    let h = tokio::spawn(async move {
        let (mut sock, _) = listener.accept().await.unwrap();
        let mut buf = Vec::new();
        let mut chunk = [0u8; 4096];
        let (head, body_start) = loop {
            let n = sock.read(&mut chunk).await.unwrap();
            buf.extend_from_slice(&chunk[..n]);
            if let Some(p) = buf.windows(4).position(|w| w == b"\r\n\r\n") {
                break (String::from_utf8_lossy(&buf[..p]).to_string(), p + 4);
            }
        };
        let len: usize = head
            .lines()
            .find_map(|l| {
                l.to_ascii_lowercase()
                    .strip_prefix("content-length:")
                    .map(|v| v.trim().parse().unwrap())
            })
            .unwrap();
        while buf.len() < body_start + len {
            let n = sock.read(&mut chunk).await.unwrap();
            buf.extend_from_slice(&chunk[..n]);
        }
        let body = String::from_utf8(buf[body_start..body_start + len].to_vec()).unwrap();
        let resp = format!("HTTP/1.1 {status} X\r\ncontent-length: 0\r\nconnection: close\r\n\r\n");
        sock.write_all(resp.as_bytes()).await.unwrap();
        (head, body)
    });
    (url, h)
}

fn hook(url: String, include: bool, role: Role) -> WebhookSink {
    WebhookSink::new(WebhookConfig {
        id: "ptt".into(),
        url,
        include_personal_info: include,
        role,
        timeout_ms: 5000,
        bearer_token: Some("test-token".into()),
    })
    .unwrap()
}

#[tokio::test]
async fn webhook_posts_json_without_personal_info_by_default() {
    let al = sample_alert();
    let (url, srv) = one_shot_server(200).await;
    let r = hook(url, false, Role::Investigator)
        .send(&al)
        .await
        .unwrap();
    assert_eq!(r.status, Some(200));
    assert!(!r.personal_info_exposed);
    let (head, body) = srv.await.unwrap();
    assert!(head.starts_with("POST /hook HTTP/1.1"));
    assert!(
        head.to_ascii_lowercase()
            .contains("content-type: application/json")
    );
    assert!(
        head.to_ascii_lowercase()
            .contains("authorization: bearer test-token")
    );
    let v: serde_json::Value = serde_json::from_str(&body).unwrap();
    assert_eq!(v["schema"], "rfn.alert.v1");
    assert_eq!(v["rule_id"], "north-gate");
    assert_eq!(v["severity"], "medium");
    assert_eq!(
        v["text"],
        "Remote ID drone SN-42 inside zone north gate. See dashboard."
    );
    assert!(v.get("operator").is_none());
    assert!(!body.contains(OP_ID));
}

#[tokio::test]
async fn webhook_personal_info_needs_flag_and_investigator() {
    let al = sample_alert();
    // Flag set but non-investigator role: still nothing.
    let (url, srv) = one_shot_server(200).await;
    let r = hook(url, true, Role::Operator).send(&al).await.unwrap();
    assert!(!r.personal_info_exposed);
    let (_, body) = srv.await.unwrap();
    assert!(!body.contains(OP_ID) && !body.contains("operator"));

    // Flag + investigator: exact operator info in a separate object, never in text.
    let (url, srv) = one_shot_server(202).await;
    let r = hook(url, true, Role::Investigator).send(&al).await.unwrap();
    assert!(r.personal_info_exposed);
    assert_eq!(r.status, Some(202));
    let (_, body) = srv.await.unwrap();
    let v: serde_json::Value = serde_json::from_str(&body).unwrap();
    assert_eq!(v["operator"]["operator_id"], OP_ID);
    assert_eq!(v["operator"]["position"]["lat_e7"], 438_601_200);
    assert_eq!(v["operator"]["position_precision"], "exact");
    assert!(!v["text"].as_str().unwrap().contains(OP_ID));
}

#[tokio::test]
async fn webhook_reports_http_errors() {
    let al = sample_alert();
    let (url, srv) = one_shot_server(500).await;
    let e = hook(url, false, Role::Operator)
        .send(&al)
        .await
        .unwrap_err();
    assert!(matches!(e, SinkError::Status(500)));
    srv.await.unwrap();
    // Nothing listening.
    let l = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
    let dead = format!("http://{}/", l.local_addr().unwrap());
    drop(l);
    assert!(matches!(
        hook(dead, false, Role::Operator).send(&al).await,
        Err(SinkError::Transport(_))
    ));
}

#[derive(Clone, Default)]
struct MockSms(Arc<Mutex<Vec<(String, String)>>>);
#[async_trait]
impl SmsGateway for MockSms {
    async fn send_sms(&self, to: &str, body: &str) -> Result<(), SinkError> {
        self.0.lock().unwrap().push((to.into(), body.into()));
        Ok(())
    }
}

#[tokio::test]
async fn router_dispatches_to_named_sinks() {
    let mut al = sample_alert();
    al.sinks = vec!["log".into(), "sms".into(), "missing".into()];
    let sms = MockSms::default();
    let mut router = SinkRouter::new();
    router.add(Arc::new(LogSink::new("log")));
    router.add(Arc::new(SmsSink::new(
        "sms",
        vec!["+15555550100".into()],
        sms.clone(),
    )));
    let res = router.dispatch(&al).await;
    assert_eq!(res.len(), 3);
    assert!(res[0].1.is_ok() && res[1].1.is_ok());
    assert!(matches!(res[2].1, Err(SinkError::UnknownSink(_))));
    let sent = sms.0.lock().unwrap().clone();
    assert_eq!(sent.len(), 1);
    assert_eq!(
        sent[0].1,
        "[MEDIUM] Remote ID drone SN-42 inside zone north gate. See dashboard."
    );
    assert!(!sent[0].1.contains(OP_ID));
    // Stub gateways say so instead of pretending.
    let stub = SmsSink::new("s2", vec!["x".into()], alerts::Unconfigured);
    assert!(matches!(
        stub.send(&al).await,
        Err(SinkError::NotImplemented(_))
    ));
}
