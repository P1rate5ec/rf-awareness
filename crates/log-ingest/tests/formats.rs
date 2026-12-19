//! Per-format tests on synthetic logs built from the format specifications.

mod common;

use common::*;
use log_ingest::table::{LinkSample, RecordData};
use log_ingest::{IngestError, Limits, LinkTable, LogFormat, detect, ingest_bytes};
use rfn_types::{GnssFix, LinkKind};

fn links(t: &LinkTable, kind: LinkKind) -> Vec<(u64, &LinkSample)> {
    t.records
        .iter()
        .filter_map(|r| match &r.data {
            RecordData::Link { kind: k, sample } if *k == kind => Some((r.t_us, sample)),
            _ => None,
        })
        .collect()
}

fn gnss(t: &LinkTable) -> Vec<(u64, &log_ingest::GnssSample)> {
    t.records
        .iter()
        .filter_map(|r| match &r.data {
            RecordData::Gnss(g) => Some((r.t_us, g)),
            _ => None,
        })
        .collect()
}

fn close(a: f32, b: f32, tol: f32) -> bool {
    (a - b).abs() <= tol
}

// ------------------------------------------------------------------ ULog

#[test]
fn ulog_reads_px4_topics() {
    let b = sample_ulog();
    assert_eq!(detect(&b), Some(LogFormat::ULog));
    let t = ingest_bytes(&b, None, &Limits::default()).unwrap();
    assert!(!t.truncated, "{:?}", t.warnings);
    assert_eq!(t.skipped_bytes, 0);
    let (c, m, v, g) = t.counts();
    assert_eq!((c, m, v, g), (100, 10, 0, 50));
    assert_eq!(t.utc_offset_us, Some(T0_UNIX_US as i64));
    assert_eq!(t.unix_us(1_000_000), Some(T0_UNIX_US + 1_000_000));

    let rc = links(&t, LinkKind::Control);
    let (t0, s0) = rc[0];
    assert_eq!(t0, 1_000_000);
    assert_eq!(s0.rssi_dbm, Some(-70.0));
    assert_eq!(s0.rssi_pct, Some(80.0));
    assert_eq!(s0.lq_pct, Some(100.0));
    assert_eq!(s0.failsafe, Some(false));
    // First sample has no previous counters.
    assert_eq!(s0.packets_expected, None);
    assert_eq!(rc[1].1.packets_expected, Some(50));
    assert_eq!(rc[1].1.packets_lost, Some(0));
    assert_eq!(rc[55].1.packets_lost, Some(10));
    assert_eq!(rc[55].1.loss_pct(), Some(20.0));
    assert_eq!(rc[55].1.rssi_dbm, Some(-95.0));
    assert_eq!(rc[99].1.failsafe, Some(true));

    let tl = links(&t, LinkKind::Telemetry);
    // Remote side is worse: SNR (180-70)/1.9, RSSI 180/1.9-127.
    assert!(close(tl[0].1.snr_db.unwrap(), 110.0 / 1.9, 1e-3));
    assert!(close(tl[0].1.rssi_dbm.unwrap(), 180.0 / 1.9 - 127.0, 1e-3));

    let gs = gnss(&t);
    let g = gs[0].1;
    assert_eq!(g.fix, Some(GnssFix::Fix3d));
    assert_eq!(g.sats_used, Some(12));
    assert!(close(g.hdop.unwrap(), 0.8, 1e-6));
    assert_eq!(g.jamming_indicator, Some(30));
    assert_eq!(g.jamming_state, Some(1));
    assert_eq!(g.noise_per_ms, Some(90));
    let p = g.position.unwrap();
    assert_eq!(
        (p.lat_e7, p.lon_e7, p.alt_dm),
        (451_000_000, -757_000_000, Some(1000))
    );
    // C/N0 is merged from satellite_info (mean of the three used satellites).
    assert_eq!(g.cn0_dbhz, None, "no satellite_info before the first fix");
    let later = gs.iter().find(|(t, _)| *t > 1_600_000).unwrap().1;
    assert_eq!(later.cn0_dbhz, Some(42.0));
}

#[test]
fn ulog_old_gps_topic_with_integer_position() {
    let mut w = ULogW::new(0);
    w.format(FMT_VEHICLE_GPS_OLD);
    w.add(0, 7, "vehicle_gps_position");
    for i in 0..5u64 {
        w.data(
            7,
            "vehicle_gps_position",
            &[
                ("timestamp", V::N((i * 200_000) as f64)),
                ("lat", V::N(451_234_567.0)),
                ("lon", V::N(-757_654_321.0)),
                ("alt", V::N(98_500.0)),
                ("hdop", V::N(1.5)),
                ("jamming_indicator", V::N(120.0)),
                ("fix_type", V::N(2.0)),
                ("satellites_used", V::N(7.0)),
            ],
        );
    }
    let t = ingest_bytes(&w.b, None, &Limits::default()).unwrap();
    let gs = gnss(&t);
    assert_eq!(gs.len(), 5);
    let g = gs[4].1;
    assert_eq!(g.fix, Some(GnssFix::Fix2d));
    assert_eq!(g.jamming_indicator, Some(120));
    let p = g.position.unwrap();
    assert_eq!(
        (p.lat_e7, p.lon_e7, p.alt_dm),
        (451_234_567, -757_654_321, Some(985))
    );
    assert_eq!(t.utc_offset_us, None);
}

#[test]
fn ulog_unknown_incompat_flag_is_refused_but_appended_data_is_allowed() {
    let mut b = ULOG_MAGIC.to_vec();
    b.push(1);
    b.extend_from_slice(&0u64.to_le_bytes());
    let mut flags = [0u8; 40];
    flags[8] = 0b10; // unknown incompatible bit
    b.extend_from_slice(&(40u16).to_le_bytes());
    b.push(b'B');
    b.extend_from_slice(&flags);
    assert!(matches!(
        ingest_bytes(&b, None, &Limits::default()),
        Err(IngestError::Unsupported(_))
    ));
    let i = b.len() - 40 + 8;
    b[i] = 0b01; // DATA_APPENDED only
    assert!(ingest_bytes(&b, None, &Limits::default()).is_ok());
}

#[test]
fn ulog_resyncs_after_corrupt_bytes() {
    let mut w = ULogW::new(0);
    w.format(FMT_INPUT_RC);
    w.add(0, 0, "input_rc");
    let rc = |w: &mut ULogW, t: u64| {
        w.data(
            0,
            "input_rc",
            &[("timestamp", V::N(t as f64)), ("link_quality", V::N(90.0))],
        )
    };
    rc(&mut w, 1);
    // Garbage that is not a message start, then a sync message, then more data.
    w.b.extend_from_slice(&[0xFF, 0xFF, 0x00, 0x13, 0x37, 0x00, 0x01]);
    w.sync();
    rc(&mut w, 2);
    rc(&mut w, 3);
    let t = ingest_bytes(&w.b, None, &Limits::default()).unwrap();
    assert_eq!(links(&t, LinkKind::Control).len(), 3);
    assert!(t.skipped_bytes > 0);
}

#[test]
fn ulog_rejects_cyclic_and_oversized_formats() {
    let mut w = ULogW::new(0);
    w.format("loop_t:uint64_t timestamp;loop_t inner;");
    w.format("input_rc:uint64_t timestamp;loop_t x;int8_t link_quality;");
    w.add(0, 0, "input_rc");
    w.format("radio_status:uint64_t timestamp;uint8_t[4000000000] rssi;");
    w.add(0, 1, "radio_status");
    w.msg(b'D', &[0, 0, 1, 2, 3]);
    w.msg(b'D', &[1, 0, 1, 2, 3]);
    let t = ingest_bytes(&w.b, None, &Limits::default()).unwrap();
    assert!(t.records.is_empty());
    assert!(t.warnings.iter().any(|w| w.contains("unusable")));
}

// ------------------------------------------------------------------ DataFlash

#[test]
fn dataflash_reads_ardupilot_messages() {
    let b = sample_dataflash();
    assert_eq!(detect(&b), Some(LogFormat::DataFlash));
    let t = ingest_bytes(&b, None, &Limits::default()).unwrap();
    assert!(!t.truncated, "{:?}", t.warnings);
    assert_eq!(t.skipped_bytes, 0);
    assert_eq!(t.counts(), (50, 10, 0, 50));
    // GPS week/time-of-week give the Unix offset to the millisecond.
    assert_eq!(t.utc_offset_us, Some(T0_UNIX_US as i64));

    let rc = links(&t, LinkKind::Control);
    assert!(close(rc[0].1.rssi_pct.unwrap(), 75.0, 1e-4));
    assert_eq!(rc[0].1.lq_pct, Some(99.0));
    assert_eq!(rc[30].1.lq_pct, Some(60.0));

    let tl = links(&t, LinkKind::Telemetry);
    // Local SNR (150-40)/1.9 = 57.9, remote (160-30)/1.9 = 68.4: local is worse.
    assert!(close(tl[0].1.snr_db.unwrap(), 110.0 / 1.9, 1e-3));
    assert!(close(tl[0].1.noise_dbm.unwrap(), 40.0 / 1.9 - 127.0, 1e-3));

    let gs = gnss(&t);
    let g = gs[0].1;
    assert_eq!(g.fix, Some(GnssFix::Fix3d));
    assert_eq!(g.sats_used, Some(11));
    assert!(close(g.hdop.unwrap(), 0.95, 1e-6));
    assert_eq!(g.jamming_indicator, Some(25), "UBX1 merged into GPS");
    assert_eq!(g.noise_per_ms, Some(80));
    let p = g.position.unwrap();
    assert_eq!(
        (p.lat_e7, p.lon_e7, p.alt_dm),
        (451_000_000, -757_000_000, Some(1234))
    );
}

#[test]
fn dataflash_skips_noise_between_messages() {
    let mut b = sample_dataflash();
    let mid = b.len() / 2;
    b.splice(mid..mid, [0x00, 0xA3, 0x11, 0xA3, 0x95, 0x07, 0x42]);
    let t = ingest_bytes(&b, None, &Limits::default()).unwrap();
    assert!(t.skipped_bytes > 0);
    // At most the one message hit by the splice is lost.
    assert!(t.records.len() >= 109, "{}", t.records.len());
}

// ------------------------------------------------------------------ tlog

#[test]
fn tlog_reads_mavlink_frames_encoded_by_the_mavlink_crate() {
    let b = sample_tlog();
    assert_eq!(detect(&b), Some(LogFormat::Tlog));
    let t = ingest_bytes(&b, None, &Limits::default()).unwrap();
    assert_eq!(t.skipped_bytes, 0, "{:?}", t.warnings);
    assert_eq!(t.messages, 520);
    assert_eq!(t.utc_offset_us, Some(0));

    let rc = links(&t, LinkKind::Control);
    assert_eq!(rc.len(), 100);
    assert!(close(
        rc[0].1.rssi_pct.unwrap(),
        200.0 / 254.0 * 100.0,
        1e-3
    ));

    let tl = links(&t, LinkKind::Telemetry);
    assert_eq!(tl.len(), 20);
    // Remote side: SNR (170 - 0)/1.9; local (200-50)/1.9. Local is worse.
    assert!(close(tl[0].1.snr_db.unwrap(), 150.0 / 1.9, 1e-3));
    assert!(close(tl[0].1.rssi_dbm.unwrap(), 200.0 / 1.9 - 127.0, 1e-3));
    // Sequence loss merged in: none early, 2 of 10 (20 frames per second, 4 lost... )
    // later.
    let early = tl
        .iter()
        .find(|(ts, _)| *ts > T0_UNIX_US + 2_000_000)
        .unwrap()
        .1;
    assert_eq!(early.loss_pct(), Some(0.0));
    let late = tl
        .iter()
        .find(|(ts, _)| *ts > T0_UNIX_US + 15_000_000)
        .unwrap()
        .1;
    let loss = late.loss_pct().unwrap();
    // One skip of 2 per second against ~27 frames: about 7 %.
    assert!(loss > 4.0 && loss < 12.0, "{loss}");
    assert!(late.lq_or_derived().unwrap() < 96.0);

    let gs = gnss(&t);
    assert_eq!(gs.len(), 100);
    let g0 = gs[0].1;
    assert_eq!(g0.fix, Some(GnssFix::Fix3d));
    assert_eq!(g0.sats_used, Some(14));
    assert!(close(g0.hdop.unwrap(), 0.85, 1e-6));
    assert_eq!(g0.position.unwrap().lat_e7, 451_000_000);
    let g1 = gs[1].1;
    assert_eq!(g1.cn0_dbhz, Some(40.0), "mean of 30, 40, 50");
    assert_eq!(g1.jamming_state, Some(1));
    assert_eq!(gs[60].1.jamming_state, Some(3));
}

#[test]
fn tlog_rejects_bad_crc_and_recovers_after_garbage() {
    let mut w = TlogW::new();
    w.put(T0_UNIX_US, 51, 68, &radio_status(100, 100, 20, 20), true, 0);
    let good_len = w.b.len();
    w.put(
        T0_UNIX_US + 1,
        51,
        68,
        &radio_status(100, 100, 20, 20),
        true,
        0,
    );
    // Corrupt one payload byte of the second record.
    let i = good_len + 8 + 10 + 4;
    w.b[i] ^= 0x55;
    w.b.extend_from_slice(&[0xFD, 0x09, 0x00, 0xFE, 0x01]);
    w.put(
        T0_UNIX_US + 2,
        51,
        68,
        &radio_status(100, 100, 20, 20),
        false,
        0,
    );
    let t = ingest_bytes(&w.b, None, &Limits::default()).unwrap();
    assert_eq!(links(&t, LinkKind::Telemetry).len(), 2);
    assert!(t.skipped_bytes > 0);
}

#[test]
fn crc_extra_table_matches_the_mavlink_definition() {
    use log_ingest::tlog::{crc_accumulate, crc_extra};
    // CRC_EXTRA = X.25 over "NAME " then "type name " (+ array length) for every base
    // field in wire order, folded to one byte. Field lists from common.xml /
    // development.xml.
    fn extra(name: &str, fields: &[(&str, &str, u8)]) -> u8 {
        let mut c = crc_accumulate(0xFFFF, format!("{name} ").as_bytes());
        for (ty, n, arr) in fields {
            c = crc_accumulate(c, format!("{ty} ").as_bytes());
            c = crc_accumulate(c, format!("{n} ").as_bytes());
            if *arr > 0 {
                c = crc_accumulate(c, &[*arr]);
            }
        }
        ((c & 0xFF) ^ (c >> 8)) as u8
    }
    let radio = [
        ("uint16_t", "rxerrors", 0),
        ("uint16_t", "fixed", 0),
        ("uint8_t", "rssi", 0),
        ("uint8_t", "remrssi", 0),
        ("uint8_t", "txbuf", 0),
        ("uint8_t", "noise", 0),
        ("uint8_t", "remnoise", 0),
    ];
    assert_eq!(Some(extra("RADIO_STATUS", &radio)), crc_extra(109));
    let integ = [
        ("uint32_t", "system_errors", 0),
        ("uint16_t", "raim_hfom", 0),
        ("uint16_t", "raim_vfom", 0),
        ("uint8_t", "id", 0),
        ("uint8_t", "authentication_state", 0),
        ("uint8_t", "jamming_state", 0),
        ("uint8_t", "spoofing_state", 0),
        ("uint8_t", "raim_state", 0),
        ("uint8_t", "corrections_quality", 0),
        ("uint8_t", "system_status_summary", 0),
        ("uint8_t", "gnss_signal_quality", 0),
        ("uint8_t", "post_processing_quality", 0),
    ];
    assert_eq!(Some(extra("GNSS_INTEGRITY", &integ)), crc_extra(441));
    let status = [
        ("uint8_t", "satellites_visible", 0),
        ("uint8_t", "satellite_prn", 20),
        ("uint8_t", "satellite_used", 20),
        ("uint8_t", "satellite_elevation", 20),
        ("uint8_t", "satellite_azimuth", 20),
        ("uint8_t", "satellite_snr", 20),
    ];
    assert_eq!(Some(extra("GPS_STATUS", &status)), crc_extra(25));
}

// ------------------------------------------------------------------ EdgeTX / CRSF

#[test]
fn edgetx_csv_reads_elrs_link_statistics() {
    let b = sample_edgetx();
    assert_eq!(detect(&b), Some(LogFormat::EdgeTxCsv));
    let t = ingest_bytes(&b, None, &Limits::default()).unwrap();
    assert_eq!(t.counts(), (40, 40, 0, 40));
    let rc = links(&t, LinkKind::Control);
    assert_eq!(rc[0].0, T0_UNIX_US);
    assert_eq!(rc[1].0, T0_UNIX_US + 250_000);
    assert_eq!(rc[0].1.rssi_dbm, Some(-62.0));
    assert_eq!(rc[0].1.lq_pct, Some(100.0));
    assert_eq!(rc[25].1.lq_pct, Some(55.0));
    assert_eq!(rc[25].1.snr_db, Some(-2.0));
    let tl = links(&t, LinkKind::Telemetry);
    assert_eq!(tl[0].1.rssi_dbm, Some(-70.0));
    let gs = gnss(&t);
    assert_eq!(gs[0].1.sats_used, Some(12));
    assert_eq!(gs[0].1.position.unwrap().lat_e7, 451_000_000);
}

#[test]
fn crsf_link_statistics_frames_are_decoded() {
    use log_ingest::crsf::{crc8_dvb_s2, scan};
    // CRC-8/DVB-S2 check value from the CRC catalogue.
    assert_eq!(crc8_dvb_s2(b"123456789"), 0xBC);
    let mut b = vec![0x00, 0xC8, 0x40, 0x11];
    b.extend(crsf_link_stats_frame([
        64, 70, 98, 7, 1, 4, 3, 72, 100, 0xF6,
    ]));
    // A RC-channels frame (type 0x16) in between must be skipped by length.
    let mut rc = vec![0xC8, 24, 0x16];
    rc.extend_from_slice(&[0u8; 22]);
    let crc = crc8_dvb_s2(&rc[2..]);
    rc.push(crc);
    b.extend(rc);
    let mut bad = crsf_link_stats_frame([1; 10]);
    *bad.last_mut().unwrap() ^= 1;
    b.extend(bad);
    let (stats, skipped) = scan(&b, 100);
    assert_eq!(stats.len(), 1);
    assert!(skipped > 0);
    let s = stats[0];
    assert_eq!(s.uplink_rssi_ant1_dbm, -64);
    assert_eq!(s.uplink_rssi_ant2_dbm, -70);
    assert_eq!(s.uplink_lq, 98);
    assert_eq!(s.uplink_snr_db, 7);
    assert_eq!(s.uplink_power_mw, Some(100));
    assert_eq!(s.downlink_snr_db, -10);
    let (ctl, tlm) = s.samples();
    assert_eq!(ctl.rssi_dbm, Some(-70.0), "antenna 2 active");
    assert_eq!(tlm.lq_pct, Some(100.0));
}

// ------------------------------------------------------------------ table

#[test]
fn aligned_table_holds_latest_values() {
    let t = ingest_bytes(&sample_ulog(), None, &Limits::default()).unwrap();
    let rows = t.aligned(1_000_000, 2_000_000);
    // 1.0 s to 10.9 s: ten whole steps and the last record time.
    assert_eq!(rows.len(), 11);
    assert_eq!(rows[0].t_us, 1_000_000);
    assert!(rows.iter().all(|r| r.control.is_some() && r.gnss.is_some()));
    assert!(
        rows[0].telemetry.is_none(),
        "first radio_status is at 1.5 s"
    );
    assert!(rows[1].telemetry.is_some());
    let line = rows[5].csv_line(1_000_000);
    assert_eq!(
        line.split(',').count(),
        log_ingest::AlignedRow::csv_header().split(',').count()
    );
    assert!(line.starts_with("5.000,-95,80,80,"), "{line}");
    // Row limit widens the step instead of allocating without bound.
    let lim = Limits {
        max_aligned_rows: 4,
        ..Limits::default()
    };
    let t = ingest_bytes(&sample_ulog(), None, &lim).unwrap();
    assert!(t.aligned(1, 0).len() <= 6);
}

#[test]
fn ulog_appended_data_after_a_cut_message() {
    // Main log ends in the middle of a message; appended data starts at the offset
    // given in the flag-bits message (spec: DATA_APPENDED).
    let mut w = ULogW::new(0);
    let flags_at = 16 + 3; // payload of the flag-bits message written by new()
    w.format(FMT_INPUT_RC);
    w.add(0, 0, "input_rc");
    let rc = |w: &mut ULogW, t: u64| {
        w.data(
            0,
            "input_rc",
            &[("timestamp", V::N(t as f64)), ("link_quality", V::N(77.0))],
        )
    };
    rc(&mut w, 10);
    let before = w.b.len();
    rc(&mut w, 20);
    w.b.truncate(before + 9); // cut message
    let appended = w.b.len() as u64;
    rc(&mut w, 30);
    rc(&mut w, 40);
    w.b[flags_at + 8] = 1; // incompat: DATA_APPENDED
    w.b[flags_at + 16..flags_at + 24].copy_from_slice(&appended.to_le_bytes());
    let t = ingest_bytes(&w.b, None, &Limits::default()).unwrap();
    let ts: Vec<u64> = links(&t, LinkKind::Control)
        .iter()
        .map(|(t, _)| *t)
        .collect();
    assert_eq!(ts, vec![10, 30, 40]);
}
