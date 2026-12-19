use fusion::geo::{geo_point, horizontal_distance_m};
use fusion::{
    Associator, Change, Enu, Fusion, FusionConfig, Lifecycle, LocationPrecision, MatchStrength,
    NodeInfo, NodeRegistry, Role, TrackKind, VerifiedEvent, redact_for_role,
};
use proptest::prelude::*;
use rfn_types::{
    Band, Detection, EmitterClass, Event, GeoPoint, NodeId, PersonalInfo, RidObs, RidTransport,
    TimeQuality, Timestamp, UasIdType,
};

const LAT0: f64 = 43.8509;
const LON0: f64 = -79.0204;

fn origin() -> GeoPoint {
    geo_point(LAT0, LON0, Some(100.0))
}
fn ts(s: f64) -> Timestamp {
    Timestamp {
        unix_ns: 1_800_000_000_000_000_000 + (s * 1e9) as u64,
        quality: TimeQuality::Ntp,
    }
}
fn nid(b: u8) -> NodeId {
    NodeId([b; 16])
}

/// Three nodes in a triangle ~1 km apart.
fn registry(frame: &fusion::LocalFrame) -> NodeRegistry {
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
    r
}

fn engine() -> Fusion {
    let cfg = FusionConfig::new(origin());
    let frame = fusion::LocalFrame::new(origin());
    Fusion::new(cfg, registry(&frame))
}

fn rid(id: &str, pos: Option<GeoPoint>, speed_cms: Option<u16>, track_cdeg: Option<u16>) -> Event {
    Event::RidObservation(RidObs {
        transport: RidTransport::BleLegacy,
        rssi_dbm: -70,
        channel: 37,
        uas_id_type: UasIdType::SerialNumber,
        uas_id: id.try_into().unwrap(),
        ua_position: pos,
        speed_cms,
        track_cdeg,
        vertical_speed_cms: Some(0),
        operator_id: Some(PersonalInfo::new("CAN-OP-12345".try_into().unwrap())),
        operator_position: Some(PersonalInfo::new(geo_point(43.85432, -79.01987, None))),
    })
}

fn det(power_cdb: i16) -> Event {
    Event::RfDetection(Detection {
        band: Band::Ism2400,
        center_hz: 2_440_000_000,
        bandwidth_hz: 1_000_000,
        power_cdb,
        snr_cdb: 150,
        duration_us: 1400,
        burst_rate_x100: 50000,
        hopping: true,
        class: EmitterClass::DroneControl,
        confidence_milli: 900,
    })
}

fn ev(node: u8, t: f64, event: Event) -> VerifiedEvent {
    VerifiedEvent {
        node: nid(node),
        ts: ts(t),
        event,
    }
}

#[test]
fn kalman_follows_straight_line_flight() {
    let mut f = engine();
    let frame = *f.frame();
    // 10 m/s heading east-north-east (60 deg true), 120 m AGL, noisy RID positions.
    let speed = 10.0;
    let hdg = 60f64.to_radians();
    let (ve, vn) = (speed * hdg.sin(), speed * hdg.cos());
    // Deterministic pseudo-noise, +-4 m.
    let noise = |k: u32, s: u32| (((k * 7919 + s * 104_729) % 1000) as f64 / 1000.0 - 0.5) * 8.0;
    let mut last = None;
    for k in 0..60u32 {
        let t = f64::from(k);
        let truth = Enu::new(-300.0 + ve * t, -200.0 + vn * t, 120.0);
        let meas = Enu::new(
            truth.e + noise(k, 1),
            truth.n + noise(k, 2),
            truth.u + noise(k, 3),
        );
        let p = frame.to_geo(meas, true);
        let ups = f.ingest(&ev(1, t, rid("TEST-0001", Some(p), Some(1000), Some(6000))));
        last = Some((truth, ups));
    }
    let (truth, ups) = last.unwrap();
    let tr = &ups[0].track;
    let kf = tr.kf.unwrap();
    let err = kf.pos.horizontal_distance(&truth);
    assert!(err < 3.0, "position error {err} m");
    assert!(
        (kf.vel.e - ve).abs() < 0.5 && (kf.vel.n - vn).abs() < 0.5,
        "{kf:?}"
    );
    assert!((kf.pos.u - 120.0).abs() < 5.0);
    let geo_err = horizontal_distance_m(&tr.position.unwrap(), &frame.to_geo(truth, false));
    assert!(geo_err < 3.0, "geo error {geo_err}");
    assert_eq!(tr.lifecycle, Lifecycle::Confirmed);
    assert_eq!(tr.node_ids(), vec![nid(1)]);
}

#[test]
fn rid_lifecycle_timing() {
    let mut f = engine();
    let p = geo_point(LAT0, LON0, None);
    let u = f.ingest(&ev(1, 0.0, rid("A", Some(p), None, None)));
    assert_eq!(u[0].change, Change::Created);
    assert_eq!(u[0].track.lifecycle, Lifecycle::Tentative);
    f.ingest(&ev(1, 1.0, rid("A", Some(p), None, None)));
    let u = f.ingest(&ev(2, 2.0, rid("A", Some(p), None, None)));
    assert_eq!(
        u[0].change,
        Change::Lifecycle {
            from: Lifecycle::Tentative,
            to: Lifecycle::Confirmed
        }
    );
    assert_eq!(u[0].track.sources.len(), 2);
    assert!(
        u[0].track
            .reasons
            .iter()
            .any(|r| r.contains("also received by node n2"))
    );

    // coast_after 5 s, drop_after 30 s.
    assert!(f.tick(ts(6.9)).is_empty());
    let u = f.tick(ts(7.1));
    assert_eq!(u.len(), 1);
    assert_eq!(
        u[0].change,
        Change::Lifecycle {
            from: Lifecycle::Confirmed,
            to: Lifecycle::Coasting
        }
    );
    // Re-acquire from coasting.
    let u = f.ingest(&ev(1, 8.0, rid("A", Some(p), None, None)));
    assert_eq!(
        u[0].change,
        Change::Lifecycle {
            from: Lifecycle::Coasting,
            to: Lifecycle::Confirmed
        }
    );
    assert!(f.tick(ts(37.9)).iter().all(|u| u.change != Change::Dropped));
    let u = f.tick(ts(38.1));
    assert_eq!(u[0].change, Change::Dropped);
    assert!(f.tracks().is_empty());

    // A tentative track that never confirms is dropped after tentative_timeout (5 s).
    f.ingest(&ev(1, 100.0, rid("B", Some(p), None, None)));
    assert!(f.tick(ts(104.9)).is_empty());
    let u = f.tick(ts(105.1));
    assert_eq!(u[0].change, Change::Dropped);
    assert_eq!(
        u[0].track.reasons.last().unwrap(),
        "Tentative -> Dropped after 5.1 s without observations"
    );
}

#[test]
fn rf_only_emitter_is_non_cooperative_and_located() {
    let mut f = engine();
    let frame = *f.frame();
    let mut last = None;
    for k in 0..5 {
        let t = f64::from(k);
        // Strongest at n1, weaker at n2; n3 hears it too.
        f.ingest(&ev(1, t, det(-300)));
        f.ingest(&ev(2, t + 0.1, det(-400)));
        last = Some(f.ingest(&ev(3, t + 0.2, det(-450))));
    }
    let ups = last.unwrap();
    let tr = &ups[0].track;
    assert!(matches!(
        tr.kind,
        TrackKind::RfEmitter {
            band: Band::Ism2400,
            ..
        }
    ));
    assert_eq!(f.tracks().len(), 1, "all detections join one emitter");
    assert_eq!(tr.sources.len(), 3);
    assert_eq!(tr.lifecycle, Lifecycle::Confirmed);
    assert!(tr.is_non_cooperative());
    assert!(tr.reasons.iter().any(|r| r.contains("no Remote ID")));
    assert!(tr.reasons.iter().any(|r| r.contains("node n2 joined")));
    // Centroid pulled towards n1 (strongest) and inside the triangle.
    let c = frame.to_enu(&tr.position.unwrap());
    assert!(
        c.e < 500.0 && c.n < 450.0 && c.e > 0.0 && c.n > 0.0,
        "{c:?}"
    );
    assert!(tr.uncertainty_m.unwrap() > 300.0);
}

#[test]
fn emitter_matches_rid_track_and_unmatches_when_rid_drops() {
    let mut f = engine();
    let frame = *f.frame();
    let drone = frame.to_geo(Enu::new(400.0, 300.0, 50.0), true);
    for k in 0..4 {
        let t = f64::from(k);
        f.ingest(&ev(1, t, rid("RID-1", Some(drone), None, None)));
        f.ingest(&ev(1, t, det(-350)));
        f.ingest(&ev(2, t, det(-350)));
    }
    let em = f
        .tracks()
        .into_iter()
        .find(|t| matches!(t.kind, TrackKind::RfEmitter { .. }))
        .unwrap();
    let m = em.rid_match.expect("matched");
    assert_eq!(m.strength, MatchStrength::Probable);
    assert!(!em.is_non_cooperative());
    assert!(
        em.reasons
            .iter()
            .any(|r| r.contains("RID RID-1 matched (probable)"))
    );

    // RID goes quiet; emitter keeps going. After RID drops (30 s) the emitter is unmatched.
    let mut changed = false;
    for k in 4..40 {
        let t = f64::from(k);
        let mut ups = f.ingest(&ev(1, t, det(-350)));
        ups.extend(f.ingest(&ev(2, t, det(-350))));
        ups.extend(f.tick(ts(t + 0.5)));
        for u in ups {
            if u.change == (Change::RidMatch { matched: false }) {
                changed = true;
                assert!(u.track.is_non_cooperative());
            }
        }
    }
    assert!(changed);
}

#[test]
fn rid_far_from_emitter_does_not_match() {
    let mut f = engine();
    let frame = *f.frame();
    let far = frame.to_geo(Enu::new(8000.0, 8000.0, 50.0), true);
    for k in 0..4 {
        let t = f64::from(k);
        f.ingest(&ev(1, t, rid("FAR", Some(far), None, None)));
        f.ingest(&ev(1, t, det(-350)));
        f.ingest(&ev(2, t, det(-350)));
    }
    let em = f
        .tracks()
        .into_iter()
        .find(|t| matches!(t.kind, TrackKind::RfEmitter { .. }))
        .unwrap();
    assert!(em.rid_match.is_none());
    assert!(em.is_non_cooperative());
}

fn det_on(band: Band, power_cdb: i16) -> Event {
    let mut d = det(power_cdb);
    if let Event::RfDetection(x) = &mut d {
        x.band = band;
        x.center_hz = 915_000_000;
    }
    d
}

/// Known issue from the two-drones scenario: an unknown 900 MHz drone near a friendly
/// Remote ID drone was "explained" by the friendly RID track and never flagged.
#[test]
fn second_drone_near_friendly_rid_drone_is_flagged() {
    let mut f = engine();
    let frame = *f.frame();
    let friendly = frame.to_geo(Enu::new(400.0, 300.0, 50.0), true);
    // Friendly drone: Remote ID plus its 2.4 GHz control link, heard by n1 only.
    for k in 0..10 {
        let t = f64::from(k);
        f.ingest(&ev(1, t, rid("FRIENDLY-1", Some(friendly), None, None)));
        f.ingest(&ev(1, t + 0.1, det(-350)));
    }
    // Unknown drone appears: 900 MHz control heard by all three nodes, close by.
    let mut ups = Vec::new();
    for k in 10..20 {
        let t = f64::from(k);
        ups.extend(f.ingest(&ev(1, t, rid("FRIENDLY-1", Some(friendly), None, None))));
        ups.extend(f.ingest(&ev(1, t + 0.1, det(-350))));
        for n in 1..=3 {
            ups.extend(f.ingest(&ev(n, t + 0.2, det_on(Band::Ism900, -400))));
        }
        ups.extend(f.tick(ts(t + 0.5)));
    }
    let tracks = f.tracks();
    let emitter = |band: Band| {
        tracks
            .iter()
            .find(|t| matches!(t.kind, TrackKind::RfEmitter { band: b, .. } if b == band))
            .unwrap()
    };
    let ctl24 = emitter(Band::Ism2400);
    let ctl900 = emitter(Band::Ism900);
    assert!(
        ctl24.rid_match.is_some(),
        "friendly link keeps its RID track"
    );
    assert!(
        !ctl24.is_non_cooperative(),
        "friendly link is never flagged"
    );
    assert!(ctl900.rid_match.is_none());
    assert!(ctl900.is_non_cooperative(), "unknown drone is flagged");
    assert!(
        ctl900
            .reasons
            .iter()
            .any(|r| r.contains("already explained by emitter")),
        "{:#?}",
        ctl900.reasons
    );
    // The friendly link was never reported as non-cooperative along the way.
    assert!(
        ups.iter()
            .filter(|u| u.track.id == ctl24.id)
            .all(|u| !u.track.is_non_cooperative())
    );
}

#[test]
fn non_drone_classes_do_not_form_tracks() {
    let mut f = engine();
    let mut d = det(-300);
    if let Event::RfDetection(x) = &mut d {
        x.class = EmitterClass::Wifi;
    }
    assert!(f.ingest(&ev(1, 0.0, d)).is_empty());
    assert!(f.tracks().is_empty());
}

#[test]
fn redaction_rounds_operator_location_for_non_investigators() {
    let mut f = engine();
    let p = geo_point(LAT0, LON0, None);
    let u = f.ingest(&ev(1, 0.0, rid("A", Some(p), None, None)));
    let tr = &u[0].track;

    // Serialising a track never leaks personal information.
    let dbg = format!("{tr:?}");
    assert!(!dbg.contains("CAN-OP") && !dbg.contains("438543"));

    let exact = geo_point(43.85432, -79.01987, None);
    for role in [Role::Viewer, Role::Operator, Role::Admin] {
        let r = redact_for_role(tr, role);
        assert!(!r.personal_info_exposed);
        let op = r.value.operator.as_ref().unwrap();
        assert_eq!(op.operator_id, None);
        assert!(op.operator_id_withheld);
        assert_eq!(op.position_precision, LocationPrecision::Rounded100m);
        let rp = op.position.unwrap();
        assert_ne!(rp, exact);
        let err = horizontal_distance_m(&rp, &exact);
        assert!(err <= 72.0, "rounding error {err}");
    }
    let r = redact_for_role(tr, Role::Investigator);
    assert!(r.personal_info_exposed);
    let op = r.value.operator.as_ref().unwrap();
    assert_eq!(op.operator_id.as_deref(), Some("CAN-OP-12345"));
    assert_eq!(op.position, Some(exact));
    assert_eq!(op.position_precision, LocationPrecision::Exact);
}

proptest! {
    #[test]
    fn rounding_stays_within_a_cell(lat in -60.0f64..60.0, lon in -179.9f64..179.9) {
        let p = geo_point(lat, lon, Some(12.0));
        let r = fusion::round_to_grid(&p);
        let err = horizontal_distance_m(&p, &r);
        prop_assert!(err <= 72.0, "err {}", err);
        prop_assert!(r.alt_dm.is_none());
        // Idempotent: a cell centre maps to itself.
        prop_assert_eq!(fusion::round_to_grid(&r), r);
    }

    #[test]
    fn enu_roundtrip(e in -20_000.0f64..20_000.0, n in -20_000.0f64..20_000.0, u in -100.0f64..2000.0) {
        let frame = fusion::LocalFrame::new(origin());
        let g = frame.to_geo(Enu::new(e, n, u), true);
        let b = frame.to_enu(&g);
        prop_assert!((b.e - e).abs() < 0.05 && (b.n - n).abs() < 0.05 && (b.u - u).abs() < 0.1);
    }
}
