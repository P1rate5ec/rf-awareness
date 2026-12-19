//! R5: operator ID and operator/controller location never leave through this sink,
//! not exact and not rounded.

mod common;

use common::{rf_track, rid_track, ts};
use fusion::OperatorInfo;
use fusion::geo::{geo_point, horizontal_distance_m, lat_deg, lon_deg};
use rfn_types::{GeoPoint, PersonalInfo};
use sapient_rs::bsi_flex_335_v2_0::sapient_message::Content;
use sapient_rs::bsi_flex_335_v2_0::{Location, SapientMessage};
use sink_std::cot::{self, CotConfig};
use sink_std::sapient::{self, SapientConfig, SapientEncoder};

const OP_ID: &str = "OP-SECRET-7731";

/// Operator ~1.2 km from the drone, so any point near it would be operator data.
fn operator_pos() -> GeoPoint {
    geo_point(43.8612345, -79.0412345, Some(91.5))
}

fn operator() -> OperatorInfo {
    OperatorInfo {
        operator_id: Some(PersonalInfo::new(OP_ID.try_into().unwrap())),
        position: Some(PersonalInfo::new(operator_pos())),
    }
}

fn assert_no_operator_text(s: &str) {
    for needle in [
        OP_ID,
        "OP-SECRET",
        "43.86123",
        "-79.04123",
        "43.8612",
        "-79.0412",
    ] {
        assert!(!s.contains(needle), "found {needle:?} in output:\n{s}");
    }
}

fn assert_far_from_operator(lat: f64, lon: f64) {
    let d = horizontal_distance_m(&geo_point(lat, lon, None), &operator_pos());
    assert!(
        d > 500.0,
        "output point {lat},{lon} is {d:.0} m from the operator"
    );
}

fn sapient_locations(m: &SapientMessage) -> Vec<Location> {
    use sapient_rs::bsi_flex_335_v2_0::alert::LocationOneof as A;
    use sapient_rs::bsi_flex_335_v2_0::detection_report::LocationOneof as D;
    match &m.content {
        Some(Content::DetectionReport(r)) => match &r.location_oneof {
            Some(D::Location(l)) => vec![l.clone()],
            _ => vec![],
        },
        Some(Content::Alert(a)) => match &a.location_oneof {
            Some(A::Location(l)) => vec![l.clone()],
            _ => vec![],
        },
        _ => vec![],
    }
}

fn check_sapient(m: &SapientMessage) {
    let bytes = sapient::encode(m);
    assert!(
        !bytes.windows(OP_ID.len()).any(|w| w == OP_ID.as_bytes()),
        "operator ID in SAPIENT bytes"
    );
    let back = sapient::decode(&bytes).unwrap();
    assert_no_operator_text(&format!("{back:?}"));
    for l in sapient_locations(&back) {
        assert_far_from_operator(l.y.unwrap(), l.x.unwrap());
    }
}

#[test]
fn tracks_with_operator_info_never_emit_it() {
    let cfg = CotConfig::default();
    let mut enc =
        SapientEncoder::new(SapientConfig::new("550e8400-e29b-41d4-a716-446655440000").unwrap());
    for mut t in [rid_track("SIMRID0001"), rf_track()] {
        t.operator = Some(operator());
        let ev = cot::track_event(&t, &cfg).unwrap().unwrap();
        let doc = cot::to_document(&ev).unwrap();
        assert_no_operator_text(&doc);
        assert_far_from_operator(ev.point.lat, ev.point.lon);
        // Also nothing near the ~100 m rounded operator location.
        let rounded = fusion::redact::round_to_grid(&operator_pos());
        assert!(!doc.contains(&format!("{:.4}", lat_deg(&rounded))));
        assert!(!doc.contains(&format!("{:.4}", lon_deg(&rounded))));

        check_sapient(&enc.track_report(&t).unwrap());
    }
}

#[test]
fn alerts_with_operator_info_never_emit_it() {
    let a = alerts::Alert {
        id: 1,
        rule_id: "no-rid".into(),
        kind: alerts::AlertKind::DroneInZone,
        severity: alerts::Severity::Critical,
        ts: ts(3.0),
        subject: "track:7".into(),
        title: "Drone in zone".into(),
        text: "Drone detected, north gate, see dashboard".into(),
        sinks: vec![],
        track_id: Some(fusion::TrackId(7)),
        node: None,
        location: rid_track("x").position,
        location_uncertainty_m: Some(5.0),
        operator: Some(operator()),
    };
    let ev = cot::alert_event(&a, &CotConfig::default())
        .unwrap()
        .unwrap();
    assert_no_operator_text(&cot::to_document(&ev).unwrap());
    assert_far_from_operator(ev.point.lat, ev.point.lon);
    let mut enc =
        SapientEncoder::new(SapientConfig::new("550e8400-e29b-41d4-a716-446655440000").unwrap());
    check_sapient(&enc.alert(&a));
}

/// Belt and braces: this crate's source never unwraps `PersonalInfo` and never reads
/// the `operator` fields of tracks or alerts.
#[test]
fn source_never_touches_personal_info() {
    let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src");
    let mut n = 0;
    for entry in std::fs::read_dir(dir).unwrap() {
        let p = entry.unwrap().path();
        if p.extension().is_some_and(|e| e == "rs") {
            let src = std::fs::read_to_string(&p).unwrap();
            for bad in [
                ".expose(",
                "expose()",
                ".into_inner(",
                ".operator",
                "redact_",
            ] {
                assert!(!src.contains(bad), "{} contains {bad:?}", p.display());
            }
            n += 1;
        }
    }
    assert!(n >= 4);
}
