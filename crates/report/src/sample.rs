//! A synthetic sample run for demos and tests: one vehicle, a 2.4 GHz control link,
//! GNSS, two sensor nodes, and three degradations with known truth. Receiver-side
//! numbers only, from a seeded generator; nothing here touches a radio.

use crate::{ReportInput, RunMeta};
use link_health::{Config, Engine, LatLon, NodeInfo, TruthPoint};
use rfn_types::{
    Band, ChannelStats, Detection, EmitterClass, Event, FloorRise, GeoPoint, GnssFix, GnssStatus,
    HealthSubject, LinkCause, LinkKind, LinkTelemetry, NodeId,
};

const NS: u64 = 1_000_000_000;
/// 2027-01-15 14:00:00 UTC.
pub const SAMPLE_START_UNIX_NS: u64 = 1_800_021_600 * NS;
const ORIGIN: (f64, f64) = (43.851, -79.031);
const NOISE_DBM: f64 = -100.0;

/// SplitMix64 (Steele, Lea, Flood 2014).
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

fn pos(north_m: f64, east_m: f64) -> GeoPoint {
    let lat = ORIGIN.0 + north_m / 111_195.0;
    let lon = ORIGIN.1 + east_m / (111_195.0 * ORIGIN.0.to_radians().cos());
    GeoPoint {
        lat_e7: (lat * 1e7).round() as i32,
        lon_e7: (lon * 1e7).round() as i32,
        alt_dm: Some(1700),
    }
}

fn latlon(north_m: f64, east_m: f64) -> LatLon {
    LatLon::from(pos(north_m, east_m))
}

/// Build the sample run and return the engine and the truth timeline.
pub fn sample_engine(seed: u64) -> (Engine, Vec<TruthPoint>) {
    let vehicle: heapless::String<20> = "survey-1".try_into().unwrap_or_default();
    let nodes = vec![
        NodeInfo {
            id: NodeId([1; 16]),
            position: latlon(600.0, 250.0),
            bands: vec![Band::Ism2400, Band::GnssL1],
        },
        NodeInfo {
            id: NodeId([2; 16]),
            position: latlon(150.0, -400.0),
            bands: vec![Band::Ism2400, Band::GnssL1],
        },
    ];
    let cfg = Config {
        ground_station: Some(latlon(0.0, 0.0)),
        ..Config::default()
    };
    let mut engine = Engine::new(cfg, nodes.clone());
    let mut rng = Rng(seed);
    let truth_at = |t_s: u64, subject, cause| TruthPoint {
        t_unix_ns: SAMPLE_START_UNIX_NS + t_s * NS,
        vehicle: "survey-1".to_string(),
        subject,
        cause,
    };
    let control = HealthSubject::Link(LinkKind::Control);
    let truth = vec![
        truth_at(0, control, LinkCause::None),
        truth_at(60, control, LinkCause::WidebandNoise),
        truth_at(108, control, LinkCause::None),
        truth_at(150, control, LinkCause::NarrowbandInterferer),
        truth_at(178, control, LinkCause::None),
        truth_at(0, HealthSubject::Gnss, LinkCause::None),
        truth_at(215, HealthSubject::Gnss, LinkCause::GnssDegradation),
        truth_at(250, HealthSubject::Gnss, LinkCause::None),
    ];

    for step in 0..600u64 {
        let t_s = step as f64 * 0.5;
        let t = SAMPLE_START_UNIX_NS + step * NS / 2;
        let whole = step % 2 == 0;
        // Fly out for 50 s, then circle 1.1 km north of the ground station.
        let (north, east) = if t_s < 50.0 {
            (22.0 * t_s, 0.0)
        } else {
            let a = (t_s - 50.0) * 0.035;
            (1100.0 + 250.0 * a.sin(), 250.0 - 250.0 * a.cos())
        };
        let dist = (north * north + east * east).sqrt().max(5.0);
        let wide = (60.0..108.0).contains(&t_s);
        let narrow = (150.0..178.0).contains(&t_s);
        let gnss_bad = (215.0..250.0).contains(&t_s);

        for n in &nodes {
            if whole {
                for ch in [1u8, 6, 11] {
                    let fps = (35.0 + rng.sym() * 8.0).max(0.0) as u32;
                    let ev = Event::ChannelStats(ChannelStats {
                        channel: ch,
                        window_ms: 1000,
                        frames: fps,
                        mgmt_frames: fps / 8,
                        mean_rssi_dbm: -78,
                        max_rssi_dbm: -66,
                    });
                    engine.ingest(n.id, t, &ev);
                }
            }
            if wide && step % 10 == 0 {
                let ev = Event::FloorRise(FloorRise {
                    band: Band::Ism2400,
                    baseline_cdb: -1000,
                    current_cdb: (-810.0 + rng.sym() * 8.0) as i16,
                    duration_ms: ((t_s - 60.0) * 1e3) as u32,
                });
                engine.ingest(n.id, t, &ev);
            }
            if narrow && whole {
                let ev = Event::RfDetection(Detection {
                    band: Band::Ism2400,
                    center_hz: 2_452_300_000,
                    bandwidth_hz: 150_000,
                    power_cdb: -620,
                    snr_cdb: 240,
                    duration_us: 1_000_000,
                    burst_rate_x100: 0,
                    hopping: false,
                    class: EmitterClass::Unknown,
                    confidence_milli: 780,
                });
                engine.ingest(n.id, t, &ev);
            }
            if gnss_bad && step % 10 == 0 {
                let ev = Event::FloorRise(FloorRise {
                    band: Band::GnssL1,
                    baseline_cdb: -1100,
                    current_cdb: -960,
                    duration_ms: ((t_s - 215.0) * 1e3) as u32,
                });
                engine.ingest(n.id, t, &ev);
            }
        }

        // Control link sample.
        let s = -40.0 - 20.0 * (dist / 10.0).log10() + rng.sym() * 0.8;
        let n = if wide {
            db_sum(NOISE_DBM, -81.0)
        } else {
            NOISE_DBM
        };
        let snr = s - n + rng.sym() * 0.5;
        let blank = if narrow { 0.55 } else { 0.0 };
        let lq = (100.0 / (1.0 + (-(snr - 2.0) / 1.2).exp()) * (1.0 - blank) + rng.sym() * 2.0)
            .clamp(0.0, 100.0);
        let ev = Event::LinkTelemetry(LinkTelemetry {
            vehicle: vehicle.clone(),
            link: LinkKind::Control,
            band: Band::Ism2400,
            center_hz: 2_440_000_000,
            rssi_dbm: db_sum(s, n).round() as i16,
            snr_cdb: (snr * 10.0).round() as i16,
            lq_pct: lq.round() as u8,
            tx_power_dbm: 20,
            window_ms: 500,
            packets_expected: 125,
            packets_lost: (125.0 * (1.0 - lq / 100.0)).round() as u16,
            failsafe: false,
            position: Some(pos(north, east)),
        });
        engine.ingest(nodes[0].id, t, &ev);

        // GNSS sample, once a second.
        if whole {
            let j = rng.sym();
            let (sats, hdop, cn0, noise, jam) = if gnss_bad {
                (7.0, 240.0, 305.0, 158.0, 175.0)
            } else {
                (15.0, 75.0, 425.0, 92.0, 18.0)
            };
            let ev = Event::GnssStatus(GnssStatus {
                vehicle: vehicle.clone(),
                fix: GnssFix::Fix3d,
                sats_used: sats as u8,
                hdop_x100: (hdop + j * 6.0) as u16,
                cn0_cdbhz: (cn0 + j * 6.0) as u16,
                noise_per_ms: (noise + j * 3.0) as u16,
                jamming_indicator: (jam + j * 4.0) as u8,
                position: Some(pos(north, east)),
            });
            engine.ingest(nodes[0].id, t, &ev);
        }
    }
    (engine, truth)
}

/// The sample report input: timelines, episodes, evaluation against truth, map points.
pub fn sample_input(seed: u64) -> ReportInput {
    let (engine, truth) = sample_engine(seed);
    let meta = RunMeta {
        title: "Link-health report (sample)".to_string(),
        operator: "Sample Operator Ltd.".to_string(),
        vehicles: vec!["survey-1".to_string()],
        scenario: "Synthetic test flight with three known degradations".to_string(),
        start_unix_ns: SAMPLE_START_UNIX_NS,
        end_unix_ns: SAMPLE_START_UNIX_NS + 300 * NS,
        data_sources: vec![
            "Simulated vehicle radio and GNSS telemetry".to_string(),
            "2 simulated receive-only sensor nodes (2.4 GHz and GNSS L1)".to_string(),
        ],
        synthetic: true,
        notes: Some(format!("Generator seed {seed}.")),
    };
    let mut input = ReportInput::from_engine(meta, &engine);
    input.evaluation = Some(engine.evaluate(&truth));
    input
}
