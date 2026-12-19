//! End to end on shipped simulated scenarios: `two-drones` through `fusion` into a CoT
//! file and SAPIENT reports; `link-health-demo` through `link-health` into CoT markers
//! and SAPIENT alerts. Files are written under Cargo's test temp directory.

mod common;

use cottak::core::Event;
use sapient_rs::bsi_flex_335_v2_0::sapient_message::Content;
use sink_std::cot::{self, CotConfig};
use sink_std::sapient::{self, SapientConfig, SapientEncoder};

const NODE_UUID: &str = "0193a6d2-7c4e-7a10-9b6f-3f2c1d0e5a77";

#[test]
fn two_drones_scenario_to_cot_file_and_sapient() {
    let run = common::simulate("two-drones.toml");
    let updates = common::fused_updates(&run, 1.0);
    assert!(!updates.is_empty());

    let cfg = CotConfig {
        uid_prefix: "rfn.ajax-demo".into(),
        ..CotConfig::default()
    };
    let events: Vec<Event> = updates
        .iter()
        .filter_map(|u| cot::track_update_event(u, &cfg).unwrap())
        .collect();
    let file = cot::to_lines(&events).unwrap();
    let path = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join("two-drones.cot.xml");
    std::fs::write(&path, &file).unwrap();

    // Every line is a standalone, parseable CoT document.
    let mut rid = 0;
    let mut non_coop = 0;
    for line in file.lines() {
        let ev = Event::from_xml_str(&line[cot::XML_DECLARATION.len()..]).unwrap();
        assert!(ev.uid.starts_with("rfn.ajax-demo.track."));
        assert!(ev.stale >= ev.start);
        // The demo site is near 43.85, -79.03.
        assert!((ev.point.lat - 43.85).abs() < 0.05 && (ev.point.lon + 79.03).abs() < 0.05);
        let rem = ev
            .detail
            .get::<cottak::core::detail::Remarks>()
            .unwrap()
            .text;
        if rem.contains("Remote ID drone SIMRID0000000000001") {
            rid += 1;
            assert_eq!(ev.cot_type.as_str(), "a-u-A");
        }
        if rem.contains("non-cooperative drone, possible") {
            non_coop += 1;
        }
    }
    assert!(rid > 100, "Remote ID drone plotted ({rid} events)");
    assert!(non_coop > 10, "RF-only drone plotted ({non_coop} events)");

    // R5: the scenario's operator ID never appears.
    assert!(!file.contains("CAN-OP-SIM-0001"));

    let mut enc = SapientEncoder::new(SapientConfig::new(NODE_UUID).unwrap());
    let mut reports = 0;
    for u in &updates {
        if let Some(m) = enc.track_update_report(u) {
            let bytes = sapient::encode_framed(&m);
            assert!(
                !bytes
                    .windows(b"CAN-OP-SIM-0001".len())
                    .any(|w| w == b"CAN-OP-SIM-0001")
            );
            let back = sapient::decode(&bytes[4..]).unwrap();
            assert!(matches!(back.content, Some(Content::DetectionReport(_))));
            reports += 1;
        }
    }
    assert_eq!(reports, events.len(), "same tracks in both outputs");
}

#[test]
fn link_health_demo_to_cot_and_sapient_alerts() {
    let run = common::simulate("link-health-demo.toml");
    let (changes, episodes) = common::link_health(&run);
    assert!(!changes.is_empty() && !episodes.is_empty());
    let cfg = CotConfig::default();
    let mut enc = SapientEncoder::new(SapientConfig::new(NODE_UUID).unwrap());
    let mut events = Vec::new();
    for (h, t) in &changes {
        if let Some(ev) = cot::link_health_event(h, *t, &cfg).unwrap() {
            events.push(ev);
        }
        let m = enc.link_health_alert(h, *t);
        assert!(sapient::decode(&sapient::encode(&m)).is_ok());
    }
    for e in &episodes {
        if let Some(ev) = cot::episode_event(e, &cfg).unwrap() {
            events.push(ev);
        }
        assert!(matches!(
            enc.episode_alert(e).content,
            Some(Content::Alert(_))
        ));
    }
    assert!(!events.is_empty());
    let file = cot::to_lines(&events).unwrap();
    std::fs::write(
        std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join("link-health-demo.cot.xml"),
        &file,
    )
    .unwrap();
    assert!(file.contains("Likely cause:"), "R14 wording");
    for line in file.lines() {
        Event::from_xml_str(&line[cot::XML_DECLARATION.len()..]).unwrap();
    }
}
