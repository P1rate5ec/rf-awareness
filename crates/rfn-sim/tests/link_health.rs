//! Integration tests for the link-health side of the simulator: positioned
//! interference sources, friendly-vehicle links, GNSS status and ground truth.

use std::collections::BTreeSet;
use std::path::PathBuf;

use rfn_sim::sim::GridSpec;
use rfn_sim::sink::hex;
use rfn_sim::{
    BandName, LinkTruth, NO_INTERFERENCE_DBM, PathModel, Scenario, ScenarioError, Simulator,
    VecSink, parse_node_id,
};
use rfn_types::{Band, EmitterClass, Event, GnssFix, LinkCause, LinkKind};

const START_NS: u64 = 1_798_761_600 * 1_000_000_000;
const GCS_NODE: &str = "c1000000000000000000000000000001";

fn load(name: &str) -> Scenario {
    let p = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../scenarios")
        .join(name);
    Scenario::load(p).expect("scenario loads")
}

fn run(sc: &Scenario) -> VecSink {
    let mut sim = Simulator::new(sc).expect("simulator builds");
    let mut sink = VecSink::default();
    sim.run(&mut sink);
    sink
}

/// Ground truth at one simulated second: (second, links, gnss causes).
type TruthRow = (u64, Vec<LinkTruth>, Vec<LinkCause>);
/// A timeline window: (start s, end s, cause, links that must show it).
type Window = (u64, u64, LinkCause, &'static [(&'static str, LinkKind)]);

/// Ground truth sampled once per simulated second.
fn truth_per_second(sc: &Scenario) -> (Vec<TruthRow>, VecSink) {
    let mut sim = Simulator::new(sc).unwrap();
    let mut sink = VecSink::default();
    let mut out = Vec::new();
    let mut next = 1000;
    while sim.step(&mut sink) {
        if sim.now_ms() >= next {
            let g = sim.gnss_truth().iter().map(|g| g.cause).collect();
            out.push((sim.now_ms() / 1000, sim.link_truth(), g));
            next += 1000;
        }
    }
    (out, sink)
}

fn t_s(e: &rfn_sim::SimEvent) -> f64 {
    (e.ts.unix_ns as f64 - START_NS as f64) / 1e9
}

/// One hovering friendly drone with a link in each band, plus `extra` TOML.
fn bench(extra: &str) -> Scenario {
    let base = r#"
[scenario]
name = "bench"
duration_s = 40
seed = 5

[site]
name = "bench"
origin = { lat = 43.85, lon = -79.03, alt_m = 90 }
propagation = { exponent = 2.2, shadowing_sigma_db = 0.0 }

[[node]]
id = "a1000000000000000000000000000001"
position = { east_m = 0, north_m = 150, alt_m = 4 }
sensors = { sdr_bands = ["ism900", "ism2400", "ism5800", "gnss_l1"] }

[[gcs]]
id = "g"
position = { east_m = 0, north_m = 0, alt_m = 2 }
node_id = "c1000000000000000000000000000001"

[[drone]]
id = "v1"
uas_id = "SIMBENCH0001"
remote_id = false
friendly = true
gcs = "g"
gnss = { sats = 12 }
waypoints = [{ east_m = 300, north_m = 0, alt_m = 50 }]

[[drone.link]]
kind = "control"
band = "ism2400"
hopping = true
bandwidth_hz = 1e6
vehicle_tx_dbm = 10
gcs_tx_dbm = 10
packet_rate_hz = 100
packet_airtime_ms = 4
required_snr_db = 0
failsafe_windows = 3

[[drone.link]]
kind = "video"
band = "ism5800"
center_hz = 5800e6
bandwidth_hz = 10e6
packet_rate_hz = 200
packet_airtime_ms = 1
required_snr_db = 8

[[drone.link]]
kind = "telemetry"
band = "ism900"
center_hz = 915e6
bandwidth_hz = 500e3
packet_rate_hz = 20
required_snr_db = 3
"#;
    Scenario::from_toml_str(&format!("{base}\n{extra}")).expect("bench scenario valid")
}

fn link(truth: &[LinkTruth], k: LinkKind) -> &LinkTruth {
    truth.iter().find(|l| l.kind == k).expect("link present")
}

fn truth_at(sc: &Scenario, t_ms: u64) -> Vec<LinkTruth> {
    let mut sim = Simulator::new(sc).unwrap();
    let mut sink = VecSink::default();
    while sim.now_ms() < t_ms && sim.step(&mut sink) {}
    sim.link_truth()
}

#[test]
fn same_seed_same_stream_hash_for_link_health_scenarios() {
    for name in ["link-health-demo.toml", "link-range-only.toml"] {
        let mut sc = load(name);
        sc.scenario.duration_s = 300.0;
        let a = run(&sc);
        assert_eq!(a.stream_hash(), run(&sc).stream_hash(), "{name}");
        // Stepping by hand, with truth queries in between, gives the same stream.
        let (_, stepped) = truth_per_second(&sc);
        assert_eq!(a.stream_hash(), stepped.stream_hash(), "{name}");
        sc.scenario.seed += 1;
        assert_ne!(a.stream_hash(), run(&sc).stream_hash(), "{name}");
    }
}

/// The event streams of the scenarios that existed before the link-health work must
/// not change. Hashes recorded from the build before the change. Pinned to one
/// platform because libm results can differ in the last bit elsewhere.
#[cfg(all(target_os = "linux", target_arch = "x86_64"))]
#[test]
fn earlier_scenarios_keep_their_stream_hash() {
    for (name, want) in [
        (
            "two-drones.toml",
            "9eb28d3fa9f854e5bc67fd512e6f7ae944aa3e3805dc7d4f8cefa24107cf7506",
        ),
        (
            "quiet-background.toml",
            "4e35022d878eaaebadb86376614a323ff08f70361bf983a02b6993e6689ab54a",
        ),
        (
            "gnss-interference.toml",
            "e62352582308908beb7067cf59adb686b86ff55b4bac3bbb95cac7f02a35472c",
        ),
    ] {
        assert_eq!(hex(&run(&load(name)).stream_hash()), want, "{name}");
    }
}

#[test]
fn each_interferer_kind_degrades_only_links_in_its_band() {
    let clean = truth_at(&bench(""), 10_000);
    for l in &clean {
        assert!(l.packet_success > 0.999, "{:?} clean", l.kind);
        assert_eq!(l.cause, LinkCause::None);
        assert!(l.sources.is_empty());
        assert_eq!(l.interference_dbm, NO_INTERFERENCE_DBM);
    }

    // (kind-specific TOML, band, affected link, expected cause, where the source sits)
    let near_vehicle = "position = { east_m = 280, north_m = 20, alt_m = 2 }";
    let near_gcs = "position = { east_m = 20, north_m = 10, alt_m = 2 }";
    let cases: [(&str, &str, LinkKind, LinkCause, &str); 7] = [
        (
            "kind = \"wideband_noise\"\nbandwidth_hz = 80e6\neirp_dbm = 30",
            "ism2400",
            LinkKind::Control,
            LinkCause::WidebandNoise,
            near_vehicle,
        ),
        (
            "kind = \"pulsed\"\nbandwidth_hz = 80e6\neirp_dbm = 30\npulse_period_ms = 20\nduty_cycle = 0.25",
            "ism2400",
            LinkKind::Control,
            LinkCause::PulsedInterferer,
            near_vehicle,
        ),
        (
            "kind = \"narrowband\"\nbandwidth_hz = 2e6\ncenter_hz = 5801e6\neirp_dbm = 10",
            "ism5800",
            LinkKind::Video,
            LinkCause::NarrowbandInterferer,
            near_gcs,
        ),
        (
            "kind = \"swept\"\nbandwidth_hz = 1e6\nsweep_start_hz = 5780e6\nsweep_end_hz = 5820e6\nsweep_rate_hz_per_s = 400e6\neirp_dbm = 10",
            "ism5800",
            LinkKind::Video,
            LinkCause::SweptInterferer,
            near_gcs,
        ),
        (
            "kind = \"co_channel_wifi\"\nbandwidth_hz = 20e6\ncenter_hz = 5805e6\noccupancy = 0.4\neirp_dbm = 20",
            "ism5800",
            LinkKind::Video,
            LinkCause::CoChannelTraffic,
            near_gcs,
        ),
        (
            "kind = \"narrowband\"\nbandwidth_hz = 25e3\ncenter_hz = 915.1e6\neirp_dbm = 0",
            "ism900",
            LinkKind::Telemetry,
            LinkCause::NarrowbandInterferer,
            near_gcs,
        ),
        (
            "kind = \"wideband_noise\"\nbandwidth_hz = 20e6\ncenter_hz = 915e6\neirp_dbm = 10",
            "ism900",
            LinkKind::Telemetry,
            LinkCause::WidebandNoise,
            near_gcs,
        ),
    ];
    for (spec, band, affected, cause, place) in cases {
        let extra = format!(
            "[[interferer]]\nid = \"x\"\n{place}\nband = \"{band}\"\n{spec}\nactive = [{{ start_s = 5, end_s = 30 }}]\n"
        );
        let sc = bench(&extra);
        let during = truth_at(&sc, 10_000);
        for l in &during {
            let before = link(&clean, l.kind);
            if l.kind == affected {
                assert!(
                    l.packet_success < before.packet_success - 0.05,
                    "{cause:?}: {:?} should degrade, psr {}",
                    l.kind,
                    l.packet_success
                );
                assert_eq!(l.cause, cause, "{:?}", l.kind);
                assert_eq!(l.dominant_source.as_deref(), Some("x"));
                assert!(l.sinr_db < l.snr_db - 1.0);
                // Signal and noise are untouched: only the interference term moved.
                assert_eq!(l.signal_dbm, before.signal_dbm);
                assert_eq!(l.noise_dbm, before.noise_dbm);
            } else {
                assert_eq!(l.packet_success, before.packet_success, "{:?}", l.kind);
                assert_eq!(l.cause, LinkCause::None);
                assert!(l.sources.is_empty(), "{cause:?} leaked into {:?}", l.kind);
            }
        }
        // After the window everything is back to the clean state.
        for l in &truth_at(&sc, 35_000) {
            assert_eq!(l.cause, LinkCause::None);
            assert!(l.packet_success > 0.999);
        }
        // The reported telemetry follows: lower mean link quality on the affected link only.
        let sink = run(&sc);
        let mean_lq = |k: LinkKind, lo: f64, hi: f64| {
            let v: Vec<f64> = sink
                .events
                .iter()
                .filter(|e| (lo..hi).contains(&t_s(e)))
                .filter_map(|e| match &e.event {
                    Event::LinkTelemetry(t) if t.link == k => Some(t.lq_pct as f64),
                    _ => None,
                })
                .collect();
            assert!(!v.is_empty());
            v.iter().sum::<f64>() / v.len() as f64
        };
        for k in [LinkKind::Control, LinkKind::Video, LinkKind::Telemetry] {
            let (quiet, hit) = (mean_lq(k, 31.0, 40.0), mean_lq(k, 6.0, 30.0));
            if k == affected {
                assert!(hit < quiet - 4.0, "{cause:?} {k:?}: {hit} vs {quiet}");
            } else {
                assert!(hit > 99.0, "{cause:?} {k:?}: {hit}");
            }
        }
    }
}

#[test]
fn hit_shares_follow_the_documented_rules() {
    let extra = r#"
[[interferer]]
id = "nb"
position = { east_m = 20, north_m = 10, alt_m = 2 }
band = "ism5800"
kind = "narrowband"
eirp_dbm = 10
bandwidth_hz = 2e6
center_hz = 5801e6

[[interferer]]
id = "pulse"
position = { east_m = 280, north_m = 20, alt_m = 2 }
band = "ism2400"
kind = "pulsed"
eirp_dbm = 30
bandwidth_hz = 40e6
center_hz = 2440e6
pulse_period_ms = 20
pulse_width_ms = 6
"#;
    let tr = truth_at(&bench(extra), 5_000);
    // 2 MHz inside a 10 MHz multi-carrier channel: 20% of subcarriers, at most 20% loss.
    let v = link(&tr, LinkKind::Video);
    assert!((v.sources[0].hit_share - 0.2).abs() < 1e-9);
    assert!(
        (v.packet_success - 0.8).abs() < 0.01,
        "{}",
        v.packet_success
    );
    // Pulsed, 40 MHz of an 83.5 MHz hop set: (6 + 4) / 20 in time, (40 + 1) / 83.5 in frequency.
    let c = link(&tr, LinkKind::Control);
    assert!((c.sources[0].hit_share - 0.5 * 41.0 / 83.5).abs() < 1e-9);
    assert!(1.0 - c.packet_success <= c.sources[0].hit_share + 1e-9);
}

#[test]
fn demo_truth_labels_match_the_timeline() {
    let sc = load("link-health-demo.toml");
    let (truth, _) = truth_per_second(&sc);
    use LinkCause::*;
    use LinkKind::*;
    let windows: [Window; 6] = [
        (60, 120, CoChannelTraffic, &[("f1", Video)]),
        (180, 240, WidebandNoise, &[("f1", Control), ("f2", Control)]),
        (300, 360, NarrowbandInterferer, &[("f2", Video)]),
        (420, 480, SweptInterferer, &[("f1", Video), ("f2", Video)]),
        (
            540,
            600,
            PulsedInterferer,
            &[("f1", Control), ("f2", Control)],
        ),
        (780, 850, RangeOrAntenna, &[("f1", Control), ("f1", Video)]),
    ];
    let mut seen = BTreeSet::new();
    for (t, links, gnss) in &truth {
        let w = windows.iter().find(|w| (w.0..=w.1).contains(t));
        for l in links {
            if l.cause == None {
                continue;
            }
            let w = w.unwrap_or_else(|| {
                panic!(
                    "t={t}: {} {:?} has cause {:?} in a quiet period",
                    l.vehicle, l.kind, l.cause
                )
            });
            assert_eq!(l.cause, w.2, "t={t} {} {:?}", l.vehicle, l.kind);
            assert!(
                w.3.contains(&(l.vehicle.as_str(), l.kind)),
                "t={t}: {:?} on unexpected link {} {:?}",
                l.cause,
                l.vehicle,
                l.kind
            );
            seen.insert((w.0, l.vehicle.clone(), format!("{:?}", l.kind)));
        }
        let gnss_window = (660..=720).contains(t);
        for g in gnss {
            assert!(
                *g == None || (gnss_window && *g == GnssDegradation),
                "t={t}: gnss cause {g:?}"
            );
        }
        if (662..718).contains(t) {
            assert!(gnss.iter().all(|g| *g == GnssDegradation), "t={t}");
        }
    }
    for w in &windows {
        for (v, k) in w.3 {
            assert!(
                seen.contains(&(w.0, v.to_string(), format!("{k:?}"))),
                "{:?} never showed on {v} {k:?} in {}..{} s",
                w.2,
                w.0,
                w.1
            );
        }
    }
}

#[test]
fn demo_events_follow_the_timeline_and_stay_in_range() {
    let sc = load("link-health-demo.toml");
    let sink = run(&sc);
    let gcs = parse_node_id(GCS_NODE).unwrap();
    let (mut links, mut gnss, mut no_fix, mut failsafes) = (0, 0, 0, 0);
    let mut buf = [0u8; rfn_types::MAX_PAYLOAD];
    for e in &sink.events {
        let t = t_s(e);
        postcard::to_slice(&e.event, &mut buf).expect("event fits MAX_PAYLOAD");
        match &e.event {
            Event::LinkTelemetry(l) => {
                links += 1;
                assert_eq!(e.node, gcs, "link telemetry is published by the GCS node");
                assert!(l.lq_pct <= 100);
                assert!(l.packets_lost <= l.packets_expected);
                assert_eq!(l.window_ms, 1000);
                let want = match l.link {
                    LinkKind::Control => (100, Band::Ism2400, 10),
                    _ => (200, Band::Ism5800, 25),
                };
                assert_eq!((l.packets_expected, l.band, l.tx_power_dbm), want);
                let lq = 100.0 * (l.packets_expected - l.packets_lost) as f64
                    / l.packets_expected as f64;
                assert!((lq - l.lq_pct as f64).abs() <= 0.5);
                assert!((-130..=-10).contains(&l.rssi_dbm), "rssi {}", l.rssi_dbm);
                assert!((-400..=600).contains(&l.snr_cdb), "snr {}", l.snr_cdb);
                assert!(l.vehicle == "f1" || l.vehicle == "f2");
                if l.failsafe {
                    failsafes += 1;
                    assert!(
                        (180.0..245.0).contains(&t) || (780.0..855.0).contains(&t),
                        "failsafe at {t}"
                    );
                }
            }
            Event::GnssStatus(g) => {
                gnss += 1;
                assert_eq!(e.node, gcs);
                assert!(g.sats_used <= 12);
                assert!(g.cn0_cdbhz <= 480, "cn0 {}", g.cn0_cdbhz);
                let quiet = !(660.0..721.0).contains(&t);
                if quiet {
                    assert_eq!(g.fix, GnssFix::Fix3d);
                    assert!((11..=12).contains(&g.sats_used));
                    assert!((430..=470).contains(&g.cn0_cdbhz), "cn0 {}", g.cn0_cdbhz);
                    assert!(g.jamming_indicator < 25 && g.noise_per_ms < 110);
                    assert!(g.position.is_some());
                } else if (662.0..718.0).contains(&t) {
                    assert!(g.jamming_indicator > 100, "t={t} {}", g.jamming_indicator);
                    assert!(g.noise_per_ms > 300);
                    assert!(g.cn0_cdbhz < 350);
                }
                if g.fix == GnssFix::None {
                    no_fix += 1;
                    assert!(g.position.is_none());
                }
            }
            Event::FloorRise(f) => {
                let ok = match f.band {
                    Band::Ism2400 => (180.0..241.0).contains(&t) || (540.0..601.0).contains(&t),
                    Band::GnssL1 => (660.0..721.0).contains(&t),
                    _ => false,
                };
                assert!(ok, "floor rise on {:?} at {t}", f.band);
                assert!(f.current_cdb - f.baseline_cdb >= 50);
            }
            Event::RfDetection(d) => {
                let windows: &[(f64, f64)] = match (d.class, d.band) {
                    (EmitterClass::Wifi, Band::Ism5800) => &[(60.0, 121.0)],
                    (EmitterClass::Noise, Band::Ism2400) => &[(180.0, 241.0)],
                    (EmitterClass::Noise, Band::GnssL1) => &[(660.0, 721.0)],
                    (EmitterClass::JammerLike, Band::Ism5800) => &[(300.0, 361.0), (420.0, 481.0)],
                    (EmitterClass::JammerLike, Band::Ism2400) => &[(540.0, 601.0)],
                    (EmitterClass::DroneControl | EmitterClass::DroneVideo, _) => continue,
                    other => panic!("unexpected detection {other:?} at {t}"),
                };
                assert!(
                    windows.iter().any(|w| (w.0..w.1).contains(&t)),
                    "{:?} detection at {t}",
                    d.class
                );
            }
            _ => {}
        }
    }
    // Two drones, two links, one report a second for 900 s (the last window ends at 900).
    assert_eq!(links, 4 * 899);
    assert_eq!(gnss, 2 * 899);
    assert!(no_fix > 5, "the L1 period must cost a fix at some point");
    assert!(failsafes > 5);
    for (class, band) in [
        (EmitterClass::Wifi, Band::Ism5800),
        (EmitterClass::Noise, Band::Ism2400),
        (EmitterClass::Noise, Band::GnssL1),
        (EmitterClass::JammerLike, Band::Ism5800),
        (EmitterClass::JammerLike, Band::Ism2400),
    ] {
        assert!(
            sink.events.iter().any(
                |e| matches!(&e.event, Event::RfDetection(d) if d.class == class && d.band == band)
            ),
            "no {class:?} detection on {band:?}"
        );
    }
    // The unknown drone is still seen by its 900 MHz control emissions.
    assert!(sink.events.iter().any(|e| matches!(&e.event,
        Event::RfDetection(d) if d.class == EmitterClass::DroneControl && d.band == Band::Ism900)));
}

#[test]
fn control_scenario_has_range_effects_only() {
    let sc = load("link-range-only.toml");
    assert!(sc.interferers.is_empty() && sc.interference.is_empty());
    let (truth, sink) = truth_per_second(&sc);
    let mut degraded = BTreeSet::new();
    for (t, links, gnss) in &truth {
        for l in links {
            assert!(
                matches!(l.cause, LinkCause::None | LinkCause::RangeOrAntenna),
                "t={t}: {:?}",
                l.cause
            );
            assert!(l.sources.is_empty());
            assert_eq!(l.interference_dbm, NO_INTERFERENCE_DBM);
            assert!((l.sinr_db - l.snr_db).abs() < 1e-9);
            assert!((l.packet_success - l.packet_success_no_interference).abs() < 1e-12);
            if l.cause == LinkCause::RangeOrAntenna {
                degraded.insert(l.vehicle.clone());
                // r2 is close in: it only degrades inside its antenna fault window.
                if l.vehicle == "r2" {
                    assert!((200..=260).contains(t), "t={t}");
                    assert_eq!(l.antenna_fault_db, 30.0);
                } else {
                    assert!(l.distance_m > 500.0, "t={t} d={}", l.distance_m);
                }
            }
        }
        assert!(gnss.iter().all(|g| *g == LinkCause::None));
    }
    assert_eq!(
        degraded.len(),
        2,
        "both the range fade and the antenna fault show"
    );
    let mut r2_failsafe = false;
    for e in &sink.events {
        match &e.event {
            Event::FloorRise(_) => panic!("floor rise without any interference"),
            Event::RfDetection(d) => assert!(
                !matches!(d.class, EmitterClass::JammerLike | EmitterClass::Noise),
                "{:?}",
                d.class
            ),
            Event::GnssStatus(g) => {
                assert_eq!(g.fix, GnssFix::Fix3d);
                assert!(g.jamming_indicator < 25);
            }
            Event::LinkTelemetry(l) if l.vehicle == "r2" && l.failsafe => {
                assert!((200.0..265.0).contains(&t_s(e)));
                r2_failsafe = true;
            }
            _ => {}
        }
    }
    assert!(r2_failsafe);
}

#[test]
fn failsafe_needs_a_run_of_lost_windows_and_clears() {
    let extra = r#"
[[interferer]]
id = "x"
position = { east_m = 300, north_m = 5, alt_m = 45 }
band = "ism2400"
kind = "wideband_noise"
eirp_dbm = 30
bandwidth_hz = 80e6
active = [{ start_s = 10, end_s = 20 }]
"#;
    let sink = run(&bench(extra));
    let ctl: Vec<(f64, u8, bool)> = sink
        .events
        .iter()
        .filter_map(|e| match &e.event {
            Event::LinkTelemetry(l) if l.link == LinkKind::Control => {
                Some((t_s(e), l.lq_pct, l.failsafe))
            }
            _ => None,
        })
        .collect();
    for &(t, lq, fs) in &ctl {
        // Windows at 10, 11 (lost) do not trip it; the third lost window at 12 does.
        let want = (12.0..20.0).contains(&t);
        assert_eq!(fs, want, "t={t} lq={lq}");
        if (10.0..20.0).contains(&t) {
            assert!(lq <= 10, "t={t} lq={lq}");
        } else {
            assert_eq!(lq, 100, "t={t}");
        }
    }
}

struct ExtraLoss(f64);
impl PathModel for ExtraLoss {
    fn name(&self) -> &str {
        "test"
    }
    fn path_loss_db(&self, f_hz: f64, tx: [f64; 3], rx: [f64; 3]) -> f64 {
        rfn_sim::LogDistance { exponent: 2.2 }.path_loss_db(f_hz, tx, rx) + self.0
    }
}

#[test]
fn interference_map_truth_and_path_model_seam() {
    let extra = r#"
[[interferer]]
id = "x"
position = { east_m = 100, north_m = 100, alt_m = 2 }
band = "ism2400"
kind = "pulsed"
eirp_dbm = 20
bandwidth_hz = 40e6
center_hz = 2440e6
pulse_period_ms = 10
duty_cycle = 0.5
active = [{ start_s = 5, end_s = 30 }]
"#;
    let sc = bench(extra);
    let mut sim = Simulator::new(&sc).unwrap();
    let mut sink = VecSink::default();
    assert_eq!(sim.path_model().name(), "log-distance");
    let tr = sim.interferer_truth();
    assert_eq!(tr.len(), 1);
    assert!(!tr[0].active && tr[0].id == "x");
    assert!((tr[0].lat - 43.8509).abs() < 1e-4 && (tr[0].east_m - 100.0).abs() < 1e-9);
    assert_eq!(
        sim.interference_dbm_at(BandName::Ism2400, 100.0, 110.0, 2.0),
        NO_INTERFERENCE_DBM
    );
    while sim.now_ms() < 10_000 {
        sim.step(&mut sink);
    }
    assert!(sim.interferer_truth()[0].active);
    // 20 dBm EIRP, half the time, 10 m away at 2.44 GHz with n = 2.2:
    // 20 - 3.01 - (40.20 + 22) = -45.21 dBm.
    let p10 = sim.interference_dbm_at(BandName::Ism2400, 100.0, 110.0, 2.0);
    assert!((p10 - (-45.21)).abs() < 0.02, "{p10}");
    let p100 = sim.interference_dbm_at(BandName::Ism2400, 100.0, 200.0, 2.0);
    assert!((p10 - p100 - 22.0).abs() < 1e-6);
    // Other bands see nothing from it.
    assert_eq!(
        sim.interference_dbm_at(BandName::Ism5800, 100.0, 110.0, 2.0),
        NO_INTERFERENCE_DBM
    );

    let spec = GridSpec {
        east_min_m: -100.0,
        east_max_m: 300.0,
        north_min_m: -100.0,
        north_max_m: 300.0,
        rows: 8,
        cols: 10,
        alt_m: 2.0,
    };
    let g = sim.interference_grid(BandName::Ism2400, &spec);
    assert_eq!((g.rows, g.cols, g.values.len()), (8, 10, 80));
    assert!(g.sw.0 < g.ne.0 && g.sw.1 < g.ne.1);
    // The strongest cell is the one that contains the source (row 4, column 5 are the
    // cells just north-east of (100, 100); the source sits on their shared corner).
    let (imax, vmax) = g
        .values
        .iter()
        .enumerate()
        .max_by(|a, b| a.1.total_cmp(b.1))
        .unwrap();
    assert_eq!(*vmax, g.max);
    assert!(
        [3, 4].contains(&(imax / 10)) && [4, 5].contains(&(imax % 10)),
        "{imax}"
    );
    assert!(g.min < g.max - 10.0 && g.min > NO_INTERFERENCE_DBM);
    serde_json::to_string(&g).unwrap();
    serde_json::to_string(&sim.link_truth()).unwrap();
    serde_json::to_string(&sim.gnss_truth()).unwrap();

    // Swapping the path model changes every budget by the same 20 dB.
    let before = sim.link_truth();
    sim.set_path_model(Box::new(ExtraLoss(20.0)));
    let q10 = sim.interference_dbm_at(BandName::Ism2400, 100.0, 110.0, 2.0);
    assert!((p10 - q10 - 20.0).abs() < 1e-9);
    let after = sim.link_truth();
    assert!((before[0].signal_dbm - after[0].signal_dbm - 20.0).abs() < 1e-9);
}

#[test]
fn gnss_model_can_be_replaced() {
    struct Fixed;
    impl rfn_sim::GnssReceiverModel for Fixed {
        fn sample(
            &mut self,
            _: &rfn_sim::GnssInput,
            _: &mut rfn_sim::rng::Rng,
        ) -> rfn_sim::GnssSample {
            rfn_sim::GnssSample {
                fix: GnssFix::Fix2d,
                sats_used: 3,
                hdop: 4.0,
                cn0_dbhz: 30.0,
                noise_per_ms: 7,
                jamming_indicator: 9,
                nominal_cn0_dbhz: 45.0,
                degradation_db: 0.0,
            }
        }
    }
    let mut sim = Simulator::new(&bench("")).unwrap();
    assert!(!sim.set_gnss_model("nobody", Box::new(Fixed)));
    assert!(sim.set_gnss_model("v1", Box::new(Fixed)));
    let mut sink = VecSink::default();
    sim.run(&mut sink);
    let all: Vec<_> = sink
        .events
        .iter()
        .filter_map(|e| match &e.event {
            Event::GnssStatus(g) => Some(g),
            _ => None,
        })
        .collect();
    assert_eq!(all.len(), 39);
    assert!(
        all.iter()
            .all(|g| g.sats_used == 3 && g.noise_per_ms == 7 && g.hdop_x100 == 400)
    );
}

fn invalid(extra: &str) -> Vec<String> {
    let base = r#"
[scenario]
name = "bad"
duration_s = 10
seed = 1
[site]
name = "s"
origin = { lat = 43.85, lon = -79.03 }
[[node]]
id = "a1000000000000000000000000000001"
position = { east_m = 0, north_m = 0 }
sensors = { sdr_bands = ["ism2400"] }
"#;
    match Scenario::from_toml_str(&format!("{base}\n{extra}")) {
        Err(ScenarioError::Invalid(issues)) => issues.iter().map(|i| i.to_string()).collect(),
        Err(e) => vec![e.to_string()],
        Ok(_) => panic!("scenario unexpectedly valid"),
    }
}

#[test]
fn validation_messages_for_the_new_tables() {
    let msgs = invalid(
        r#"
[[interferer]]
id = "a"
position = { east_m = 0, north_m = 0 }
band = "ism2400"
kind = "swept"
eirp_dbm = 99
bandwidth_hz = 1e6
center_hz = 2440e6

[[interferer]]
id = "a"
position = { east_m = 0, north_m = 0 }
band = "ism2400"
kind = "pulsed"
eirp_dbm = 10
bandwidth_hz = 1e6
occupancy = 0.5

[[interferer]]
id = "c"
position = { east_m = 0, north_m = 0 }
band = "ism5800"
kind = "narrowband"
eirp_dbm = 10
bandwidth_hz = 1e6
center_hz = 2440e6
active = [{ start_s = 5, end_s = 2 }]

[[gcs]]
id = "g"
position = { east_m = 0, north_m = 0 }
node_id = "a1000000000000000000000000000001"

[[drone]]
id = "d"
uas_id = "X"
remote_id = false
friendly = true
gcs = "nope"
waypoints = [{ east_m = 0, north_m = 0, alt_m = 10 }]
antenna_fault = [{ start_s = 1, end_s = 2, loss_db = 10, link = "video" }]

[[drone.link]]
kind = "control"
band = "ism2400"
bandwidth_hz = 1e6
hop_span_hz = 10e6
packet_rate_hz = 0
failsafe_windows = 0

[[drone.link]]
kind = "control"
band = "gnss_l1"
bandwidth_hz = 1e6

[[drone]]
id = "e"
uas_id = "Y"
remote_id = false
gcs = "g"
waypoints = [{ east_m = 0, north_m = 0, alt_m = 10 }]
"#,
    );
    let text = msgs.join("\n");
    for want in [
        "interferer[0].eirp_dbm: must be in [-60, 60] dBm (got 99)",
        "interferer[0].center_hz: does not apply to kind Swept; remove it",
        "interferer[0]: kind swept needs sweep_start_hz, sweep_end_hz and sweep_rate_hz_per_s",
        "interferer[1].id: must be non-empty and unique (got \"a\")",
        "interferer[1].occupancy: does not apply to kind Pulsed; remove it",
        "interferer[1].pulse_period_ms: kind pulsed needs pulse_period_ms > 0",
        "interferer[2].center_hz: 2440000000 Hz is outside band Ism5800",
        "interferer[2].active[0]: need 0 <= start_s < end_s (got 5..2)",
        "gcs[0].node_id: node id a1000000000000000000000000000001 is already used",
        "drone[0].gcs: unknown [[gcs]] id \"nope\"",
        "drone[0].link[0].hop_span_hz: needs hopping = true",
        "drone[0].link[0].packet_rate_hz: must be in [1, 10000] (got 0)",
        "drone[0].link[0].failsafe_windows: must be >= 1",
        "drone[0].link[1].kind: duplicate link kind Control on this drone",
        "drone[0].link[1].band: gnss_l1 is not a link band",
        "drone[0].antenna_fault[0].link: this drone has no Video link",
        "drone[1]: gcs, link and antenna_fault need friendly = true",
    ] {
        assert!(text.contains(want), "missing {want:?} in:\n{text}");
    }

    // Unknown fields and unknown kinds are parse errors that name the problem.
    let msgs = invalid(
        "[[interferer]]\nid = \"a\"\nposition = { east_m = 0, north_m = 0 }\nband = \"ism2400\"\nkind = \"loud\"\neirp_dbm = 1\nbandwidth_hz = 1e6\n",
    );
    assert!(msgs[0].contains("unknown variant `loud`"), "{msgs:?}");
    assert!(msgs[0].contains("wideband_noise"), "{msgs:?}");
}

#[test]
fn friendly_drone_without_links_still_reports_gnss() {
    let sc = Scenario::from_toml_str(
        r#"
[scenario]
name = "gnss-only"
duration_s = 5
seed = 1
[site]
name = "s"
origin = { lat = 43.85, lon = -79.03 }
[[node]]
id = "a1000000000000000000000000000001"
position = { east_m = 0, north_m = 0 }
sensors = { sdr_bands = ["gnss_l1"] }
[[gcs]]
id = "g"
position = { east_m = 0, north_m = 0 }
node_id = "c1000000000000000000000000000001"
[[drone]]
id = "v"
uas_id = "X"
remote_id = false
friendly = true
gcs = "g"
start_s = 2
waypoints = [{ east_m = 10, north_m = 0, alt_m = 10 }]
"#,
    )
    .unwrap();
    assert!(
        sc.warnings()
            .iter()
            .any(|w| w.to_string().contains("only GNSS status"))
    );
    let sink = run(&sc);
    let times: Vec<f64> = sink
        .events
        .iter()
        .filter(|e| matches!(e.event, Event::GnssStatus(_)))
        .map(t_s)
        .collect();
    // Nothing before take-off at 2 s.
    assert_eq!(times, vec![2.0, 3.0, 4.0]);
    for e in &sink.events {
        if let Event::GnssStatus(g) = &e.event {
            assert!(
                (10..=14).contains(&g.sats_used),
                "nominal satellites 10 to 14"
            );
        }
    }
}
