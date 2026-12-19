//! CoT and SAPIENT output: structure, types, times, and escaping of hostile text.

mod common;

use common::{T0, rf_track, rid_track, ts};
use cottak::core::Event;
use cottak::core::detail::{Contact, Remarks, Track as CotTrack};
use fusion::{Change, Lifecycle, MatchStrength, RidMatch, TrackId, TrackUpdate};
use sapient_rs::bsi_flex_335_v2_0::detection_report::LocationOneof;
use sapient_rs::bsi_flex_335_v2_0::sapient_message::Content;
use sink_std::cot::{self, CotConfig};
use sink_std::sapient::{self, SapientConfig, SapientEncoder};
use sink_std::text::clean;

const NODE_UUID: &str = "550e8400-e29b-41d4-a716-446655440000";

fn reparse(ev: &Event) -> (String, Event) {
    let doc = cot::to_document(ev).unwrap();
    assert!(doc.starts_with(cot::XML_DECLARATION));
    let xml = &doc[cot::XML_DECLARATION.len()..];
    (
        doc.clone(),
        Event::from_xml_str(xml).expect("output parses"),
    )
}

/// Element names in a document, using quick-xml directly (independent of cottak).
fn element_names(doc: &str) -> Vec<String> {
    use quick_xml::events::Event as X;
    let mut r = quick_xml::Reader::from_str(doc);
    let mut names = Vec::new();
    loop {
        match r.read_event().expect("well-formed XML") {
            X::Start(e) | X::Empty(e) => names.push(e.name().0.to_owned()),
            X::DocType(_) => panic!("DOCTYPE in output"),
            X::CData(_) => panic!("CDATA in output"),
            X::Eof => break,
            _ => {}
        }
    }
    names
}

#[test]
fn rid_track_is_unknown_air_with_point_times_and_detail() {
    let cfg = CotConfig::default();
    let ev = cot::track_event(&rid_track("SIMRID0001"), &cfg)
        .unwrap()
        .unwrap();
    let (doc, back) = reparse(&ev);
    assert_eq!(back.cot_type.as_str(), "a-u-A");
    assert_eq!(back.uid, "rfn.track.7");
    assert_eq!(back.how, "m-g");
    assert_eq!(back.time, cot::to_datetime(T0 + 10_000_000_000).unwrap());
    assert_eq!(back.start, back.time);
    assert_eq!(back.stale - back.start, time::Duration::seconds(30));
    assert!(
        (back.point.lat - 43.8518).abs() < 0.001,
        "{}",
        back.point.lat
    );
    assert!(
        (back.point.lon + 79.0288).abs() < 0.001,
        "{}",
        back.point.lon
    );
    let hae = back.point.hae.unwrap();
    assert!((hae - 150.0).abs() < 1.0, "hae {hae}");
    assert_eq!(back.point.ce, Some(4.0));
    assert_eq!(back.point.le, None);
    assert_eq!(
        back.detail.get::<Contact>().unwrap().callsign.as_deref(),
        Some("RID SIMRID0001")
    );
    let tr = back.detail.get::<CotTrack>().unwrap();
    assert!(
        (tr.course.unwrap() - 36.9).abs() < 0.05,
        "course {:?}",
        tr.course
    );
    assert!((tr.speed.unwrap() - 5.0).abs() < 1e-9);
    let rem = back.detail.get::<Remarks>().unwrap().text;
    assert!(rem.contains("Remote ID drone SIMRID0001"), "{rem}");
    for n in element_names(&doc) {
        assert!(
            ["event", "point", "detail", "contact", "track", "remarks"].contains(&n.as_str()),
            "{n}"
        );
    }
}

#[test]
fn friendly_list_dropped_tracks_and_matched_emitters() {
    let cfg = CotConfig {
        friendly_uas_ids: vec!["OURS-1".into()],
        air_type_suffix: "-M-F-Q".into(),
        ..CotConfig::default()
    };
    let ev = cot::track_event(&rid_track("OURS-1"), &cfg)
        .unwrap()
        .unwrap();
    assert_eq!(ev.cot_type.as_str(), "a-f-A-M-F-Q");

    // Non-cooperative RF emitter: unknown air, fused position, says "possible".
    let rf = rf_track();
    let ev = cot::track_event(&rf, &CotConfig::default())
        .unwrap()
        .unwrap();
    assert_eq!(ev.cot_type.as_str(), "a-u-A");
    assert_eq!(ev.how, "m-f");
    assert_eq!(ev.point.ce, Some(250.0));
    let rem = ev.detail.get::<Remarks>().unwrap().text;
    assert!(rem.contains("non-cooperative drone, possible"), "{rem}");

    // Matched emitter is skipped by default, shown when asked.
    let mut matched = rf_track();
    matched.rid_match = Some(RidMatch {
        track: TrackId(7),
        strength: MatchStrength::Probable,
    });
    assert!(
        cot::track_event(&matched, &CotConfig::default())
            .unwrap()
            .is_none()
    );
    let show = CotConfig {
        skip_rid_matched_emitters: false,
        ..CotConfig::default()
    };
    assert!(cot::track_event(&matched, &show).unwrap().is_some());

    // No position: nothing to plot.
    let mut nopos = rid_track("A");
    nopos.position = None;
    assert!(cot::track_event(&nopos, &cfg).unwrap().is_none());

    // Dropped: sent already stale.
    let mut t = rid_track("A");
    t.lifecycle = Lifecycle::Dropped;
    let u = TrackUpdate {
        change: Change::Dropped,
        track: t,
    };
    let ev = cot::track_update_event(&u, &cfg).unwrap().unwrap();
    assert_eq!(ev.stale, ev.start);
}

/// Strings an attacker could broadcast as a Remote ID UAS ID or put in a name.
fn hostile() -> Vec<String> {
    vec![
        r#""/><detail><evil x="1"/></detail><x a=""#.into(),
        "</remarks><evil/><remarks>".into(),
        "<![CDATA[ ]]> &amp; &lt; &#x0; &e;".into(),
        r#"<!DOCTYPE x [<!ENTITY e SYSTEM "file:///etc/passwd">]>&e;"#.into(),
        "nul\u{0}bell\u{7}esc\u{1b}[31m del\u{7f} nonchar\u{FFFE}".into(),
        "line\nbreak\r\ttab ' \" > <".into(),
        "<?xml version=\"1.0\"?><event/>".into(),
        "e\u{301}\u{202E}rtl 漢字 🛸".into(),
    ]
}

#[test]
fn hostile_text_is_escaped_everywhere() {
    for h in hostile() {
        let cfg = CotConfig {
            uid_prefix: h.clone(),
            ..CotConfig::default()
        };
        // Track: UAS ID ends up in the callsign and remarks.
        let ev = cot::track_event(&rid_track(&h), &cfg).unwrap().unwrap();
        let (doc, back) = reparse(&ev);
        let names = element_names(&doc);
        assert!(!names.iter().any(|n| n == "evil"), "{doc}");
        assert_eq!(names.iter().filter(|n| *n == "event").count(), 1, "{doc}");
        assert!(
            !doc.contains("<!DOCTYPE") && !doc.contains("<![CDATA["),
            "{doc}"
        );
        assert!(!doc.contains('\u{0}') && !doc.contains('\u{FFFE}'));
        let want = clean(&format!("RID {h}"), sink_std::text::MAX_SHORT);
        assert_eq!(
            back.detail.get::<Contact>().unwrap().callsign.as_deref(),
            Some(want.as_str()),
            "callsign round-trips after cleaning"
        );
        let rem = back.detail.get::<Remarks>().unwrap().text;
        assert!(rem.contains(&clean(&h, 64)), "{rem:?}");
        assert!(
            back.uid
                .chars()
                .all(|c| c.is_ascii_alphanumeric() || ".-_:".contains(c)),
            "{}",
            back.uid
        );

        // Alert: title and text.
        let mut a = sample_alert();
        a.title = h.clone();
        a.text = h.clone();
        let ev = cot::alert_event(&a, &cfg).unwrap().unwrap();
        let (doc, back) = reparse(&ev);
        assert!(!element_names(&doc).iter().any(|n| n == "evil"), "{doc}");
        assert!(
            back.detail
                .get::<Remarks>()
                .unwrap()
                .text
                .contains(&clean(&h, 1024))
        );

        // Link health: vehicle name.
        let mut lh = sample_link_health();
        lh.vehicle = heapless::String::try_from(&h.chars().take(20).collect::<String>()[..])
            .unwrap_or_default();
        let ev = cot::link_health_event(&lh, T0, &cfg).unwrap().unwrap();
        let (doc, _) = reparse(&ev);
        assert!(!element_names(&doc).iter().any(|n| n == "evil"), "{doc}");

        // SAPIENT strings are protobuf, not XML, but are cleaned of controls too.
        let mut enc = SapientEncoder::new(SapientConfig::new(NODE_UUID).unwrap());
        let m = enc.track_report(&rid_track(&h)).unwrap();
        let back = sapient::decode(&sapient::encode(&m)).unwrap();
        let Some(Content::DetectionReport(r)) = back.content else {
            panic!()
        };
        assert!(!r.id.unwrap().chars().any(|c| c.is_control()));
    }
}

#[test]
fn bad_air_type_suffix_is_an_error_not_bad_xml() {
    let cfg = CotConfig {
        air_type_suffix: "\"><evil/>".into(),
        ..CotConfig::default()
    };
    assert!(cot::track_event(&rid_track("A"), &cfg).is_err());
}

fn sample_alert() -> alerts::Alert {
    alerts::Alert {
        id: 3,
        rule_id: "no-rid".into(),
        kind: alerts::AlertKind::DroneWithoutRemoteId,
        severity: alerts::Severity::High,
        ts: ts(12.0),
        subject: "track:9".into(),
        title: "Drone without Remote ID".into(),
        text: "Drone detected, north gate, see dashboard".into(),
        sinks: vec![],
        track_id: Some(TrackId(9)),
        node: None,
        location: rf_track().position,
        location_uncertainty_m: Some(250.0),
        operator: None,
    }
}

fn sample_link_health() -> rfn_types::LinkHealth {
    rfn_types::LinkHealth {
        vehicle: "f1".try_into().unwrap(),
        subject: rfn_types::HealthSubject::Link(rfn_types::LinkKind::Control),
        band: rfn_types::Band::Ism2400,
        score: 38,
        state: rfn_types::LinkState::Critical,
        cause: rfn_types::LinkCause::WidebandNoise,
        confidence_milli: 810,
        position: rid_track("x").position,
    }
}

#[test]
fn alert_and_link_health_markers() {
    let cfg = CotConfig::default();
    let ev = cot::alert_event(&sample_alert(), &cfg).unwrap().unwrap();
    let (_, back) = reparse(&ev);
    assert_eq!(back.cot_type.as_str(), "b-m-p-s-m");
    assert_eq!(back.uid, "rfn.alert.3");
    assert_eq!(back.stale - back.start, time::Duration::seconds(300));
    let link = back.detail.get::<cottak::core::detail::Link>().unwrap();
    assert_eq!(link.uid.as_deref(), Some("rfn.track.9"));
    assert!(
        back.detail
            .get::<Remarks>()
            .unwrap()
            .text
            .starts_with("[high] ")
    );

    let mut no_loc = sample_alert();
    no_loc.location = None;
    assert!(cot::alert_event(&no_loc, &cfg).unwrap().is_none());

    let ev = cot::link_health_event(&sample_link_health(), T0, &cfg)
        .unwrap()
        .unwrap();
    let (_, back) = reparse(&ev);
    assert_eq!(back.uid, "rfn.link.f1.control");
    let rem = back.detail.get::<Remarks>().unwrap().text;
    assert_eq!(
        rem,
        "f1 control link (2.4 GHz): score 38, critical. Likely cause: wideband noise (confidence 0.81)."
    );
}

#[test]
fn sapient_detection_report_fields_and_framing() {
    let mut enc = SapientEncoder::new(SapientConfig::new(NODE_UUID).unwrap());
    let t = rid_track("SIMRID0001");
    let m1 = enc.track_report(&t).unwrap();
    let m2 = enc.track_report(&t).unwrap();
    let framed = sapient::encode_framed(&m1);
    let len = u32::from_le_bytes(framed[..4].try_into().unwrap()) as usize;
    assert_eq!(len, framed.len() - 4);
    let back = sapient::decode(&framed[4..]).unwrap();
    assert_eq!(back, m1);
    assert_eq!(back.node_id.as_deref(), Some(NODE_UUID));
    assert_eq!(back.timestamp.unwrap().seconds, 1_800_000_010);

    let (Some(Content::DetectionReport(r1)), Some(Content::DetectionReport(r2))) =
        (m1.content, m2.content)
    else {
        panic!("not a detection report")
    };
    assert_eq!(r1.object_id, r2.object_id, "stable object id per track");
    assert_ne!(r1.report_id, r2.report_id, "new report id per message");
    for id in [&r1.object_id, &r1.report_id] {
        let s = id.as_deref().unwrap();
        assert_eq!(s.len(), 26);
        ulid::Ulid::from_string(s).unwrap();
    }
    assert_eq!(r1.id.as_deref(), Some("SIMRID0001"));
    assert_eq!(r1.detection_confidence, Some(0.9));
    assert_eq!(r1.classification[0].r#type.as_deref(), Some("Air Vehicle"));
    let Some(LocationOneof::Location(loc)) = r1.location_oneof else {
        panic!()
    };
    assert!((loc.y.unwrap() - 43.8518).abs() < 0.001);
    assert!((loc.x.unwrap() + 79.0288).abs() < 0.001);
    assert!((loc.z.unwrap() - 150.0).abs() < 1.0);
    assert!(r1.velocity_oneof.is_some());

    // RF-only: signal band and non-cooperative flag; dropped tracks are "lost".
    let mut rf = rf_track();
    rf.lifecycle = Lifecycle::Dropped;
    let m = enc.track_report(&rf).unwrap();
    let Some(Content::DetectionReport(r)) = m.content else {
        panic!()
    };
    assert_eq!(r.state.as_deref(), Some("lost"));
    assert_eq!(r.signal[0].centre_frequency, Some(915e6));
    assert!(r.id.is_none());

    // Alerts and link health become SAPIENT Alerts.
    let a = enc.alert(&sample_alert());
    assert!(matches!(a.content, Some(Content::Alert(_))));
    let l = enc.link_health_alert(&sample_link_health(), T0);
    let Some(Content::Alert(al)) = l.content else {
        panic!()
    };
    assert_eq!(al.confidence, Some(0.81));
    assert!(SapientConfig::new("not-a-uuid").is_err());
}
