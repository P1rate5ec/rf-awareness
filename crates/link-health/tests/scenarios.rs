//! Synthetic input streams, generated here, for every cause class, a healthy flight, a
//! logs-only case and engine properties.
//!
//! The generator is a small receiver-side model (numbers only): signal power falls as
//! 20 log10(distance), interference adds to the noise, RSSI is the total in-channel
//! power, SNR is signal over noise plus interference, and link quality is a logistic
//! function of SNR.

use link_health::{Config, Engine, Episode, LatLon, NodeInfo, TruthPoint};
use rfn_types::{
    Band, ChannelStats, Detection, EmitterClass, Event, FloorRise, GeoPoint, GnssFix, GnssStatus,
    HealthSubject, LinkCause, LinkHealth, LinkKind, LinkState, LinkTelemetry, NodeId,
};

const NS: u64 = 1_000_000_000;
const T0: u64 = 1_800_000_000 * NS;
const NODE: NodeId = NodeId([7; 16]);
const CONTROL: HealthSubject = HealthSubject::Link(LinkKind::Control);
const ORIGIN: (f64, f64) = (43.85, -79.03);
const NOISE_DBM: f64 = -100.0;

/// SplitMix64 (Steele, Lea, Flood 2014): tiny seeded generator for test noise.
struct Rng(u64);
impl Rng {
    fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    /// Uniform in -1..1.
    fn sym(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64 * 2.0 - 1.0
    }
}

fn db_sum(a: f64, b: f64) -> f64 {
    10.0 * (10f64.powf(a / 10.0) + 10f64.powf(b / 10.0)).log10()
}

fn vehicle() -> heapless::String<20> {
    let mut s = heapless::String::new();
    s.push_str("v1").unwrap();
    s
}

fn pos_at(dist_m: f64) -> GeoPoint {
    GeoPoint {
        lat_e7: ((ORIGIN.0 + dist_m / 111_195.0) * 1e7).round() as i32,
        lon_e7: (ORIGIN.1 * 1e7).round() as i32,
        alt_dm: Some(1500),
    }
}

/// What the synthetic world does to the control link at time `t` (s).
#[derive(Clone, Copy)]
struct World {
    dist_m: f64,
    /// Interference power in the channel, dBm (None: no interference).
    interference_dbm: Option<f64>,
    /// Share of packets lost with the SNR of received packets unchanged.
    blanking: f64,
    /// Extra loss on the wanted signal, dB.
    extra_loss_db: f64,
}

fn link_sample(w: &World, rng: &mut Rng) -> LinkTelemetry {
    let s = -40.0 - 20.0 * (w.dist_m / 10.0).log10() - w.extra_loss_db + rng.sym() * 0.8;
    let n = w
        .interference_dbm
        .map_or(NOISE_DBM, |i| db_sum(NOISE_DBM, i));
    let snr = s - n + rng.sym() * 0.5;
    let rssi = db_sum(s, n);
    let lq = 100.0 / (1.0 + (-(snr - 2.0) / 1.2).exp()) * (1.0 - w.blanking);
    let lq = (lq + rng.sym() * 2.0).clamp(0.0, 100.0);
    let expected = 125u16;
    LinkTelemetry {
        vehicle: vehicle(),
        link: LinkKind::Control,
        band: Band::Ism2400,
        center_hz: 2_440_000_000,
        rssi_dbm: rssi.round() as i16,
        snr_cdb: (snr * 10.0).round() as i16,
        lq_pct: lq.round() as u8,
        tx_power_dbm: 20,
        window_ms: 500,
        packets_expected: expected,
        packets_lost: (f64::from(expected) * (1.0 - lq / 100.0)).round() as u16,
        failsafe: false,
        position: Some(pos_at(w.dist_m)),
    }
}

fn node() -> Vec<NodeInfo> {
    vec![NodeInfo {
        id: NODE,
        position: LatLon::new(ORIGIN.0 + 0.004, ORIGIN.1),
        bands: vec![Band::Ism2400, Band::GnssL1],
    }]
}

fn chan(channel: u8, fps: u32) -> Event {
    Event::ChannelStats(ChannelStats {
        channel,
        window_ms: 1000,
        frames: fps,
        mgmt_frames: fps / 10,
        mean_rssi_dbm: -70,
        max_rssi_dbm: -60,
    })
}

fn det(center_hz: u64, bw_hz: u32, class: EmitterClass) -> Event {
    det_timed(center_hz, bw_hz, class, 1_000_000, 0)
}

/// A detection with the detector's burst duration and burst rate (x100).
fn det_timed(
    center_hz: u64,
    bw_hz: u32,
    class: EmitterClass,
    duration_us: u32,
    burst_rate_x100: u16,
) -> Event {
    Event::RfDetection(Detection {
        band: Band::Ism2400,
        center_hz,
        bandwidth_hz: bw_hz,
        power_cdb: -600,
        snr_cdb: 200,
        duration_us,
        burst_rate_x100,
        hopping: false,
        class,
        confidence_milli: 800,
    })
}

fn floor(band: Band, rise_db: i16, duration_ms: u32) -> Event {
    Event::FloorRise(FloorRise {
        band,
        baseline_cdb: -1000,
        current_cdb: -1000 + rise_db * 10,
        duration_ms,
    })
}

#[derive(Clone, Copy, PartialEq, Debug)]
enum Case {
    Healthy,
    Range,
    Wideband,
    Narrowband,
    Swept,
    Pulsed,
    CoChannel,
    /// Extra 22 dB of path loss (antenna shadowed) with no interference.
    Shadow,
    /// Wi-Fi-class detections on 2440 MHz (20 MHz wide) during the interference only;
    /// no Wi-Fi channel counters.
    WifiDetections,
    /// The same detections, but on 2412 MHz, which does not overlap the link.
    WifiDetectionsElsewhere,
    /// Wi-Fi-class detections on 2440 MHz for the whole flight, interference only
    /// from 60 to 120 s.
    WifiDetectionsAlways,
    /// 6 ms bursts 50 times a second over 40 MHz: faster than the telemetry and the
    /// floor-rise detector, so the floor rise reads as sustained.
    PulsedFast,
    /// Continuous noise with wide noise-like detections and a sustained floor rise.
    WidebandWithDetections,
}

struct Run {
    engine: Engine,
    out: Vec<(u64, LinkHealth)>,
    truth: Vec<TruthPoint>,
}

/// 180 s flight at 2 Hz. Interference cases are active from 60 s to 120 s.
fn run_case(case: Case, with_nodes: bool, seed: u64) -> Run {
    run_case_cfg(case, with_nodes, seed, Config::default())
}

fn run_case_cfg(case: Case, with_nodes: bool, seed: u64, cfg: Config) -> Run {
    let mut rng = Rng(seed);
    let mut engine = Engine::new(cfg, if with_nodes { node() } else { vec![] });
    let mut out = Vec::new();
    let true_cause = match case {
        Case::Healthy => LinkCause::None,
        Case::Range | Case::Shadow => LinkCause::RangeOrAntenna,
        Case::Wideband => LinkCause::WidebandNoise,
        Case::Narrowband => LinkCause::NarrowbandInterferer,
        Case::Swept => LinkCause::SweptInterferer,
        Case::Pulsed => LinkCause::PulsedInterferer,
        Case::CoChannel
        | Case::WifiDetections
        | Case::WifiDetectionsElsewhere
        | Case::WifiDetectionsAlways => LinkCause::CoChannelTraffic,
        Case::PulsedFast => LinkCause::PulsedInterferer,
        Case::WidebandWithDetections => LinkCause::WidebandNoise,
    };
    let tp = |t_s: u64, cause| TruthPoint {
        t_unix_ns: T0 + t_s * NS,
        vehicle: "v1".into(),
        subject: CONTROL,
        cause,
    };
    let truth = match case {
        Case::Healthy => vec![tp(0, LinkCause::None)],
        // Range: the generator's SNR passes 4 dB (score below 70) near 6.3 km, t = 104 s.
        Case::Range => vec![tp(0, LinkCause::None), tp(104, true_cause)],
        _ => vec![
            tp(0, LinkCause::None),
            tp(60, true_cause),
            tp(120, LinkCause::None),
        ],
    };
    for step in 0..360u64 {
        let t_s = step as f64 * 0.5;
        let t = T0 + step * NS / 2;
        let active = (60.0..120.0).contains(&t_s) && case != Case::Healthy && case != Case::Range;
        let whole_second = step % 2 == 0;
        if with_nodes {
            if whole_second {
                for ch in [1u8, 6, 11] {
                    let busy = active && case == Case::CoChannel && ch == 6;
                    let fps = if busy { 600 } else { 30 } + (rng.sym() * 5.0) as i32;
                    engine.ingest(NODE, t, &chan(ch, fps.max(0) as u32));
                }
            }
            if whole_second && case == Case::WifiDetectionsAlways {
                engine.ingest(NODE, t, &det(2_440_000_000, 20_000_000, EmitterClass::Wifi));
            }
            if active {
                let since = t_s - 60.0;
                match case {
                    Case::WifiDetections if whole_second => {
                        engine.ingest(NODE, t, &det(2_440_000_000, 20_000_000, EmitterClass::Wifi));
                    }
                    Case::WifiDetectionsElsewhere if whole_second => {
                        engine.ingest(NODE, t, &det(2_412_000_000, 20_000_000, EmitterClass::Wifi));
                    }
                    Case::PulsedFast | Case::WidebandWithDetections if whole_second => {
                        if step % 10 == 0 {
                            engine.ingest(NODE, t, &floor(Band::Ism2400, 20, (since * 1e3) as u32));
                        }
                        let d = if case == Case::PulsedFast {
                            det_timed(
                                2_440_000_000,
                                40_000_000,
                                EmitterClass::JammerLike,
                                6_000,
                                5_000,
                            )
                        } else {
                            det_timed(
                                2_441_000_000,
                                80_000_000,
                                EmitterClass::Noise,
                                1_000_000,
                                100,
                            )
                        };
                        engine.ingest(NODE, t, &d);
                    }
                    Case::Wideband if step % 10 == 0 => {
                        engine.ingest(NODE, t, &floor(Band::Ism2400, 20, (since * 1e3) as u32));
                    }
                    Case::Narrowband if whole_second => {
                        engine.ingest(NODE, t, &det(2_440_500_000, 200_000, EmitterClass::Unknown));
                    }
                    Case::Swept if whole_second => {
                        // Sawtooth: 8 MHz per second across 2.400 to 2.480 GHz.
                        let f = 2_400_000_000 + ((since as u64 * 8_000_000) % 80_000_000);
                        engine.ingest(NODE, t, &det(f, 1_000_000, EmitterClass::JammerLike));
                    }
                    Case::Pulsed if step % 4 == 0 => {
                        engine.ingest(NODE, t, &floor(Band::Ism2400, 18, 400));
                    }
                    _ => {}
                }
            }
        }
        let w = World {
            dist_m: if case == Case::Range {
                100.0 + 60.0 * t_s
            } else {
                1000.0
            },
            interference_dbm: match case {
                Case::Wideband if active => Some(-80.0),
                Case::Swept if active => Some(-82.0),
                Case::CoChannel
                | Case::WifiDetections
                | Case::WifiDetectionsElsewhere
                | Case::WifiDetectionsAlways
                    if active =>
                {
                    Some(-81.0)
                }
                Case::PulsedFast | Case::WidebandWithDetections if active => Some(-80.0),
                _ => None,
            },
            blanking: match case {
                Case::Narrowband if active => 0.55,
                Case::Pulsed if active => 0.5,
                _ => 0.0,
            },
            extra_loss_db: if case == Case::Shadow && active {
                22.0
            } else {
                0.0
            },
        };
        let ev = Event::LinkTelemetry(link_sample(&w, &mut rng));
        for h in engine.ingest(NODE, t, &ev) {
            out.push((t, h));
        }
    }
    Run { engine, out, truth }
}

fn single_episode(r: &Run) -> Episode {
    let eps = r.engine.episodes();
    assert_eq!(eps.len(), 1, "episodes: {eps:#?}");
    eps[0].clone()
}

fn check_interference_window(e: &Episode) {
    let start = (e.start_unix_ns - T0) as f64 / 1e9;
    let end = (e.end_unix_ns - T0) as f64 / 1e9;
    assert!((60.0..=66.0).contains(&start), "start {start}");
    assert!((119.0..=127.0).contains(&end), "end {end}");
    assert!(!e.open);
    assert!(e.mean_position.is_some());
    assert!(!e.evidence.is_empty());
}

#[test]
fn healthy_flight_has_no_episodes() {
    let r = run_case(Case::Healthy, true, 1);
    assert!(r.engine.episodes().is_empty());
    assert_eq!(r.out.len(), 360);
    for (_, h) in &r.out {
        assert_eq!(h.state, LinkState::Good);
        assert_eq!(h.cause, LinkCause::None);
        assert!(h.score >= 90, "score {}", h.score);
    }
    let ev = r.engine.evaluate(&r.truth);
    assert!((ev.accuracy - 1.0).abs() < 1e-9);
}

#[test]
fn range_is_attributed_to_range_or_antenna() {
    let r = run_case(Case::Range, true, 2);
    let e = single_episode(&r);
    assert_eq!(e.likely_cause, LinkCause::RangeOrAntenna, "{e:#?}");
    assert!(e.confidence > 0.6 && e.confidence <= 0.95);
    assert!(
        e.open,
        "the vehicle never came back, so the episode is still open"
    );
    assert!(
        e.evidence
            .iter()
            .any(|x| x.text.contains("further than earlier"))
    );
    // By the time the link degrades the vehicle is more than 5 km from the only node,
    // so that node does not count as "near" and the verdict rests on the log alone.
    assert!(!e.node_data_used);
    assert!(e.confidence <= 0.75);
}

#[test]
fn antenna_shadowing_near_a_quiet_node_is_range_or_antenna() {
    let r = run_case(Case::Shadow, true, 12);
    let e = single_episode(&r);
    check_interference_window(&e);
    assert_eq!(e.likely_cause, LinkCause::RangeOrAntenna, "{e:#?}");
    assert!(e.node_data_used);
    assert!(e.confidence > 0.75, "{}", e.confidence);
    assert!(e.evidence.iter().any(|x| x.text.contains("reported no")));
}

#[test]
fn wideband_noise_with_nodes() {
    let r = run_case(Case::Wideband, true, 3);
    let e = single_episode(&r);
    check_interference_window(&e);
    assert_eq!(e.likely_cause, LinkCause::WidebandNoise, "{e:#?}");
    assert!(
        e.confidence > 0.7 && e.confidence <= 0.95,
        "{}",
        e.confidence
    );
    assert!(e.runner_up.is_some());
    assert!(
        e.evidence
            .iter()
            .any(|x| x.text.contains("noise-floor rise"))
    );
    // Live output during the episode names the same likely cause, never with certainty.
    let live = r
        .out
        .iter()
        .filter(|(_, h)| h.cause == LinkCause::WidebandNoise)
        .count();
    assert!(live > 80, "live verdicts: {live}");
    assert!(r.out.iter().all(|(_, h)| h.confidence_milli < 1000));
    let ev = r.engine.evaluate(&r.truth);
    assert!(ev.accuracy > 0.9, "accuracy {}", ev.accuracy);
    let wb = ev
        .per_class
        .iter()
        .find(|c| c.cause == LinkCause::WidebandNoise)
        .unwrap();
    assert!(wb.recall.unwrap() > 0.9 && wb.precision.unwrap() > 0.9);
}

#[test]
fn narrowband_interferer_with_nodes() {
    let r = run_case(Case::Narrowband, true, 4);
    let e = single_episode(&r);
    check_interference_window(&e);
    assert_eq!(e.likely_cause, LinkCause::NarrowbandInterferer, "{e:#?}");
    assert!(e.confidence > 0.6);
    assert!(e.evidence.iter().any(|x| x.text.contains("2440.5 MHz")));
    assert!(e.evidence.iter().any(|x| x.text.contains("hop channels")));
}

#[test]
fn swept_interferer_with_nodes() {
    let r = run_case(Case::Swept, true, 5);
    let e = single_episode(&r);
    check_interference_window(&e);
    assert_eq!(e.likely_cause, LinkCause::SweptInterferer, "{e:#?}");
    assert!(e.confidence > 0.5);
    assert_eq!(e.runner_up.map(|x| x.0), Some(LinkCause::WidebandNoise));
}

#[test]
fn pulsed_interferer_with_nodes() {
    let r = run_case(Case::Pulsed, true, 6);
    let e = single_episode(&r);
    check_interference_window(&e);
    assert_eq!(e.likely_cause, LinkCause::PulsedInterferer, "{e:#?}");
    assert!(e.confidence > 0.6);
    assert!(
        e.evidence
            .iter()
            .any(|x| x.text.contains("about every 2.0 s"))
    );
}

#[test]
fn co_channel_traffic_with_nodes() {
    let r = run_case(Case::CoChannel, true, 7);
    let e = single_episode(&r);
    check_interference_window(&e);
    assert_eq!(e.likely_cause, LinkCause::CoChannelTraffic, "{e:#?}");
    assert!(e.confidence > 0.45);
    assert!(
        e.evidence
            .iter()
            .any(|x| x.text.contains("Wi-Fi channel 6"))
    );
}

#[test]
fn logs_only_still_works_with_lower_confidence() {
    let with = single_episode(&run_case(Case::Wideband, true, 3));
    let r = run_case(Case::Wideband, false, 3);
    let e = single_episode(&r);
    check_interference_window(&e);
    assert!(!e.node_data_used);
    assert_eq!(e.likely_cause, LinkCause::WidebandNoise, "{e:#?}");
    assert!(e.confidence <= 0.75);
    assert!(e.confidence < with.confidence);
    assert!(e.evidence.iter().any(|x| x.text.contains("own log only")));

    let range = single_episode(&run_case(Case::Range, false, 2));
    assert_eq!(range.likely_cause, LinkCause::RangeOrAntenna);
    assert!(range.confidence <= 0.75);

    // Logs alone cannot tell a swept interferer from wideband noise: the honest answer
    // is an interference class or "not determined", never range.
    let swept = single_episode(&run_case(Case::Swept, false, 5));
    assert_ne!(swept.likely_cause, LinkCause::RangeOrAntenna);
    assert_ne!(swept.likely_cause, LinkCause::SweptInterferer);
}

fn gnss(t_s: f64, degraded: bool, interference: bool, rng: &mut Rng) -> GnssStatus {
    let _ = t_s;
    let j = rng.sym();
    let (sats, hdop, cn0, noise, jam) = match (degraded, interference) {
        (false, _) => (14, 80, 420, 90, 20),
        (true, true) => (7, 250, 300, 160, 180),
        (true, false) => (4, 450, 390, 91, 21),
    };
    GnssStatus {
        vehicle: vehicle(),
        fix: GnssFix::Fix3d,
        sats_used: sats,
        hdop_x100: (f64::from(hdop) + j * 5.0) as u16,
        cn0_cdbhz: (f64::from(cn0) + j * 5.0) as u16,
        noise_per_ms: (f64::from(noise) + j * 2.0) as u16,
        jamming_indicator: (f64::from(jam) + j * 3.0) as u8,
        position: Some(pos_at(500.0)),
    }
}

fn run_gnss(interference: bool, with_nodes: bool) -> Engine {
    let mut rng = Rng(11);
    let mut engine = Engine::new(Config::default(), if with_nodes { node() } else { vec![] });
    for step in 0..180u64 {
        let t = T0 + step * NS;
        let bad = (60..120).contains(&step);
        if with_nodes && bad && interference && step % 5 == 0 {
            engine.ingest(
                NODE,
                t,
                &floor(Band::GnssL1, 15, ((step - 60) * 1000) as u32),
            );
        }
        let ev = Event::GnssStatus(gnss(step as f64, bad, interference, &mut rng));
        engine.ingest(NODE, t, &ev);
    }
    engine
}

#[test]
fn gnss_interference_is_attributed() {
    let eps = run_gnss(true, true).episodes();
    assert_eq!(eps.len(), 1, "{eps:#?}");
    let e = &eps[0];
    assert_eq!(e.subject, HealthSubject::Gnss);
    assert_eq!(e.band, Band::GnssL1);
    assert_eq!(e.likely_cause, LinkCause::GnssDegradation, "{e:#?}");
    assert!(e.confidence > 0.8 && e.confidence <= 0.95);
    assert!(e.evidence.iter().any(|x| x.text.contains("GNSS L1 band")));

    let logs = run_gnss(true, false).episodes();
    assert_eq!(logs[0].likely_cause, LinkCause::GnssDegradation);
    assert!(logs[0].confidence <= 0.75);
}

#[test]
fn gnss_loss_without_indicators_is_not_determined() {
    let eps = run_gnss(false, true).episodes();
    assert_eq!(eps.len(), 1, "{eps:#?}");
    assert_eq!(eps[0].likely_cause, LinkCause::Unknown, "{:#?}", eps[0]);
    assert!(
        eps[0]
            .evidence
            .iter()
            .any(|x| x.text.contains("sky obstruction"))
    );
}

#[test]
fn scores_stay_in_range_on_arbitrary_input() {
    let mut rng = Rng(99);
    let mut engine = Engine::new(Config::default(), node());
    let mut t = T0;
    for _ in 0..5000 {
        t += rng.next_u64() % (3 * NS);
        let r = rng.next_u64();
        let ev = match r % 5 {
            0 | 1 => Event::LinkTelemetry(LinkTelemetry {
                vehicle: vehicle(),
                link: [LinkKind::Control, LinkKind::Video][(r >> 8) as usize % 2],
                band: Band::Ism5800,
                center_hz: r >> 20,
                rssi_dbm: (r >> 3) as i16,
                snr_cdb: (r >> 19) as i16,
                lq_pct: (r >> 35) as u8,
                tx_power_dbm: 20,
                window_ms: (r >> 40) as u32 % 2000,
                packets_expected: (r >> 43) as u16,
                packets_lost: (r >> 27) as u16,
                failsafe: r % 97 == 0,
                position: (r % 3 == 0).then(|| pos_at((r % 9000) as f64)),
            }),
            2 => Event::GnssStatus(GnssStatus {
                vehicle: vehicle(),
                fix: [GnssFix::None, GnssFix::Fix2d, GnssFix::Fix3d][(r >> 8) as usize % 3],
                sats_used: (r >> 10) as u8,
                hdop_x100: (r >> 18) as u16,
                cn0_cdbhz: (r >> 34) as u16 % 600,
                noise_per_ms: (r >> 44) as u16,
                jamming_indicator: (r >> 50) as u8,
                position: None,
            }),
            3 => floor(Band::Ism5800, (r >> 9) as i16 % 40, (r >> 20) as u32),
            _ => Event::RfDetection(Detection {
                band: Band::Ism5800,
                center_hz: r >> 16,
                bandwidth_hz: (r >> 8) as u32,
                power_cdb: (r >> 4) as i16,
                snr_cdb: (r >> 12) as i16,
                duration_us: (r >> 30) as u32,
                burst_rate_x100: (r >> 6) as u16,
                hopping: r % 2 == 0,
                class: EmitterClass::Unknown,
                confidence_milli: 500,
            }),
        };
        for h in engine.ingest(NODE, t, &ev) {
            assert!(h.score <= 100);
            assert!(h.confidence_milli < 1000);
        }
        if r % 50 == 0 {
            engine.tick(t + NS);
        }
    }
    for (v, s, _) in engine.subjects() {
        for p in engine.timeline(&v, s) {
            assert!((0.0..=100.0).contains(&p.score) && (0.0..=100.0).contains(&p.raw_score));
            assert!((0.0..1.0).contains(&p.confidence));
        }
    }
    for e in engine.episodes() {
        assert!((0.0..1.0).contains(&e.confidence));
        assert!((0.0..=100.0).contains(&e.min_score));
        assert!(e.end_unix_ns >= e.start_unix_ns);
    }
}

#[test]
fn hysteresis_prevents_flapping() {
    // Raw score alternates between 66 and 74 around the Degraded threshold (70).
    let mut engine = Engine::new(Config::default(), vec![]);
    let sample = |lq: u8| {
        Event::LinkTelemetry(LinkTelemetry {
            vehicle: vehicle(),
            link: LinkKind::Control,
            band: Band::Ism2400,
            center_hz: 2_440_000_000,
            rssi_dbm: -70,
            snr_cdb: 200,
            lq_pct: lq,
            tx_power_dbm: 20,
            window_ms: 500,
            packets_expected: 0,
            packets_lost: 0,
            failsafe: false,
            position: None,
        })
    };
    // With SNR at full margin and no packet counters: raw = 100*(0.7*lq/100 + 0.3).
    // lq 51 -> 65.7, lq 63 -> 74.1.
    let mut states = Vec::new();
    for step in 0..400u64 {
        let lq = if (step / 3) % 2 == 0 { 51 } else { 63 };
        let h = engine.ingest(NODE, T0 + step * NS / 2, &sample(lq));
        states.push(h[0].state);
    }
    let changes = states.windows(2).filter(|w| w[0] != w[1]).count();
    let tl = engine.timeline("v1", CONTROL);
    let naive = tl
        .windows(2)
        .filter(|w| (w[0].score < 70.0) != (w[1].score < 70.0))
        .count();
    assert!(
        naive >= 20,
        "the smoothed score must cross 70 often: {naive}"
    );
    assert!(changes <= 1, "state changed {changes} times");
    assert_eq!(engine.episodes().len(), 1);
}

#[test]
fn deterministic() {
    let dump = |r: &Run| {
        serde_json::to_string(&(
            r.engine.episodes(),
            r.engine.timeline("v1", CONTROL),
            r.engine.snapshot(),
            r.engine.evaluate(&r.truth),
        ))
        .unwrap()
    };
    for case in [Case::Wideband, Case::Pulsed, Case::Range] {
        let (a, b) = (run_case(case, true, 42), run_case(case, true, 42));
        assert_eq!(dump(&a), dump(&b));
        assert_eq!(a.out, b.out);
    }
}

#[test]
fn stale_data_becomes_lost_and_recovers() {
    let mut rng = Rng(5);
    let mut engine = Engine::new(Config::default(), vec![]);
    let w = World {
        dist_m: 500.0,
        interference_dbm: None,
        blanking: 0.0,
        extra_loss_db: 0.0,
    };
    for step in 0..20u64 {
        engine.ingest(
            NODE,
            T0 + step * NS / 2,
            &Event::LinkTelemetry(link_sample(&w, &mut rng)),
        );
    }
    assert!(
        engine.tick(T0 + 12 * NS).is_empty(),
        "2.5 s of silence is not stale"
    );
    let out = engine.tick(T0 + 16 * NS);
    assert_eq!(out.len(), 1);
    assert_eq!(out[0].state, LinkState::Lost);
    assert_eq!(out[0].score, 0);
    assert!(engine.tick(T0 + 17 * NS).is_empty(), "reported once");
    assert_eq!(engine.snapshot()[0].state, LinkState::Lost);
    for step in 40..80u64 {
        engine.ingest(
            NODE,
            T0 + step * NS / 2,
            &Event::LinkTelemetry(link_sample(&w, &mut rng)),
        );
    }
    let snap = engine.snapshot();
    assert_eq!(snap[0].state, LinkState::Good);
    assert!(!snap[0].in_episode);
    let eps = engine.episodes();
    assert_eq!(eps.len(), 1);
    assert_eq!(eps[0].worst_state, LinkState::Lost);
}

#[test]
fn failsafe_forces_lost() {
    let mut rng = Rng(8);
    let mut engine = Engine::new(Config::default(), vec![]);
    let w = World {
        dist_m: 500.0,
        interference_dbm: None,
        blanking: 0.0,
        extra_loss_db: 0.0,
    };
    let mut s = link_sample(&w, &mut rng);
    engine.ingest(NODE, T0, &Event::LinkTelemetry(s.clone()));
    s.failsafe = true;
    let h = engine.ingest(NODE, T0 + NS / 2, &Event::LinkTelemetry(s));
    assert_eq!(h[0].state, LinkState::Lost);
}

/// Co-channel traffic seen only as Wi-Fi-class detections (no channel counters, as in
/// the 5.8 GHz band). Overlapping detections that start with the episode point to
/// co-channel traffic; the same detections elsewhere in the band, or ones that were
/// there all along, do not. Uses a fixed-frequency link so the overlap test matters.
#[test]
fn co_channel_from_wifi_detections() {
    let fixed = || {
        let mut c = Config::default();
        c.attribution.hopping_links.clear();
        c
    };
    let e = single_episode(&run_case_cfg(Case::WifiDetections, true, 7, fixed()));
    check_interference_window(&e);
    assert_eq!(e.likely_cause, LinkCause::CoChannelTraffic, "{e:#?}");
    assert!(
        e.evidence
            .iter()
            .any(|x| x.cause == LinkCause::CoChannelTraffic && x.weight == 3.0)
    );
    // Interference evidence present, so no "nothing seen" vote for range.
    assert!(
        !e.evidence
            .iter()
            .any(|x| x.cause == LinkCause::RangeOrAntenna && x.weight > 0.0)
    );

    let e = single_episode(&run_case_cfg(
        Case::WifiDetectionsElsewhere,
        true,
        7,
        fixed(),
    ));
    assert_ne!(e.likely_cause, LinkCause::CoChannelTraffic, "{e:#?}");
    assert!(
        !e.evidence
            .iter()
            .any(|x| x.cause == LinkCause::CoChannelTraffic && x.weight > 0.5)
    );

    let e = single_episode(&run_case_cfg(Case::WifiDetectionsAlways, true, 7, fixed()));
    assert_ne!(e.likely_cause, LinkCause::CoChannelTraffic, "{e:#?}");
    assert!(e.evidence.iter().any(|x| x.text.contains("about as many")));
}

/// A pulsed source faster than the floor-rise detector makes a sustained floor rise;
/// with bursting detections in the band that rise no longer decides for wideband noise.
/// Continuous wide detections with the same floor rise still give wideband noise.
#[test]
fn fast_pulsed_source_is_not_called_wideband() {
    let e = single_episode(&run_case(Case::PulsedFast, true, 6));
    check_interference_window(&e);
    assert_eq!(e.likely_cause, LinkCause::PulsedInterferer, "{e:#?}");
    assert!(
        !e.evidence
            .iter()
            .any(|x| x.text.contains("noise-like detection"))
    );

    let e = single_episode(&run_case(Case::WidebandWithDetections, true, 6));
    check_interference_window(&e);
    assert_eq!(e.likely_cause, LinkCause::WidebandNoise, "{e:#?}");
    assert!(
        e.evidence
            .iter()
            .any(|x| x.text.contains("noise-like detection"))
    );
}
