//! Logs through link-health: a synthetic PX4 flight with a control-link fade and a
//! GNSS interference stretch must produce one episode for each, at the right times.

mod common;

use common::*;
use link_health::Config;
use log_ingest::{ConvertOptions, Limits, ingest_bytes, run_link_health, to_events};
use rfn_types::{Band, Event, HealthSubject, LinkCause, LinkKind};

/// 120 s of PX4 data. Control link fades from 50 s to 75 s; GNSS sees interference
/// from 85 s to 105 s.
fn flight_ulog() -> Vec<u8> {
    let mut w = ULogW::new(0);
    w.format(FMT_INPUT_RC);
    w.format(FMT_SENSOR_GPS);
    w.format(FMT_SATELLITE_INFO);
    w.add(0, 0, "input_rc");
    w.add(0, 1, "sensor_gps");
    w.add(0, 2, "satellite_info");
    let (mut total, mut lost) = (0u16, 0u16);
    for i in 0..1200u64 {
        let t = 1_000_000 + i * 100_000;
        let s = i as f64 / 10.0;
        let fade = (50.0..75.0).contains(&s);
        let jam = (85.0..105.0).contains(&s);
        total = total.wrapping_add(15);
        if fade {
            lost = lost.wrapping_add(9);
        }
        w.data(
            0,
            "input_rc",
            &[
                ("timestamp", V::N(t as f64)),
                ("rssi_dbm", V::N(if fade { -104.0 } else { -62.0 })),
                ("link_quality", V::N(if fade { 35.0 } else { 100.0 })),
                ("rc_lost_frame_count", V::N(f64::from(lost))),
                ("rc_total_frame_count", V::N(f64::from(total))),
            ],
        );
        if i % 2 == 0 {
            // Flying out to the east and back.
            let lon = -75.7 + 0.002 * (s / 60.0 * std::f64::consts::PI).sin();
            w.data(
                1,
                "sensor_gps",
                &[
                    ("timestamp", V::N(t as f64)),
                    ("latitude_deg", V::N(45.1)),
                    ("longitude_deg", V::N(lon)),
                    ("altitude_msl_m", V::N(120.0)),
                    ("time_utc_usec", V::N((T0_UNIX_US + t) as f64)),
                    ("hdop", V::N(if jam { 3.5 } else { 0.7 })),
                    ("noise_per_ms", V::N(if jam { 190.0 } else { 85.0 })),
                    ("jamming_indicator", V::N(if jam { 230.0 } else { 20.0 })),
                    ("fix_type", V::N(3.0)),
                    ("jamming_state", V::N(if jam { 3.0 } else { 1.0 })),
                    ("satellites_used", V::N(if jam { 6.0 } else { 15.0 })),
                ],
            );
        }
        if i % 10 == 0 {
            let snr = if jam { 27.0 } else { 42.0 };
            w.data(
                2,
                "satellite_info",
                &[
                    ("timestamp", V::N(t as f64)),
                    ("count", V::N(6.0)),
                    ("used", V::Arr(vec![1.0; 6])),
                    ("snr", V::Arr(vec![snr; 6])),
                ],
            );
        }
    }
    w.b
}

#[test]
fn px4_flight_through_link_health() {
    let table = ingest_bytes(&flight_ulog(), None, &Limits::default()).unwrap();
    let opts = ConvertOptions {
        vehicle: "test-quad".into(),
        control_band: Band::Ism2400,
        control_center_hz: 2_440_000_000,
        ..ConvertOptions::default()
    };
    let (events, st) = to_events(&table, &opts);
    assert!(st.unix_time);
    assert_eq!(st.link_events, 1200);
    assert_eq!(st.gnss_events, 600);
    assert_eq!(st.snr_filled, 1200, "input_rc has no SNR");
    assert_eq!(st.rssi_filled, 0);
    assert!(st.cn0_filled <= 5, "{}", st.cn0_filled);
    // Times are Unix ns from the GPS clock.
    assert_eq!(events[0].0, (T0_UNIX_US + 1_000_000) * 1000);
    let Event::LinkTelemetry(lt) = &events[0].1 else {
        panic!("first event should be the control link")
    };
    assert_eq!(lt.link, LinkKind::Control);
    assert_eq!(lt.lq_pct, 100);
    assert_eq!(lt.rssi_dbm, -62);
    // Later link samples carry the latest GNSS position.
    let positioned = events
        .iter()
        .filter(|(_, e)| matches!(e, Event::LinkTelemetry(l) if l.position.is_some()))
        .count();
    assert_eq!(positioned, 1199);

    let (engine, _) = run_link_health(&table, &opts, Config::default());
    let eps = engine.episodes();
    let ctl: Vec<_> = eps
        .iter()
        .filter(|e| e.subject == HealthSubject::Link(LinkKind::Control))
        .collect();
    let gnss: Vec<_> = eps
        .iter()
        .filter(|e| e.subject == HealthSubject::Gnss)
        .collect();
    assert_eq!(ctl.len(), 1, "{eps:#?}");
    assert_eq!(gnss.len(), 1, "{eps:#?}");
    let rel = |ns: u64| (ns / 1000 - T0_UNIX_US) as f64 / 1e6 - 1.0;
    let c = ctl[0];
    assert!(
        (49.0..54.0).contains(&rel(c.start_unix_ns)),
        "{}",
        rel(c.start_unix_ns)
    );
    assert!(
        (74.0..80.0).contains(&rel(c.end_unix_ns)),
        "{}",
        rel(c.end_unix_ns)
    );
    assert_ne!(c.likely_cause, LinkCause::GnssDegradation);
    let g = gnss[0];
    assert!(
        (84.0..90.0).contains(&rel(g.start_unix_ns)),
        "{}",
        rel(g.start_unix_ns)
    );
    assert_eq!(g.likely_cause, LinkCause::GnssDegradation, "{g:#?}");
    assert!(g.confidence < 1.0);
}

#[test]
fn every_sample_log_runs_through_link_health() {
    for b in [
        sample_ulog(),
        sample_dataflash(),
        sample_tlog(),
        sample_edgetx(),
    ] {
        let table = ingest_bytes(&b, None, &Limits::default()).unwrap();
        let (engine, st) = run_link_health(&table, &ConvertOptions::default(), Config::default());
        assert!(st.link_events + st.gnss_events > 0, "{:?}", table.format);
        assert!(!engine.subjects().is_empty());
    }
}
