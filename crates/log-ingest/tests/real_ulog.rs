//! A real PX4 log (pyulog test data, BSD 3-Clause; see `tests/fixtures/README.md`).
//! Expected values were decoded independently from the log's own format definitions.

use log_ingest::table::RecordData;
use log_ingest::{Limits, LogFormat, ingest_bytes};
use rfn_types::{GnssFix, LinkKind};

const LOG: &[u8] = include_bytes!("fixtures/px4_sample_log_small.ulg");

#[test]
fn pyulog_sample_log_small() {
    let t = ingest_bytes(LOG, None, &Limits::default()).unwrap();
    assert_eq!(t.format, LogFormat::ULog);
    assert!(!t.truncated, "{:?}", t.warnings);
    assert_eq!(t.skipped_bytes, 0);
    assert_eq!(t.counts(), (13, 0, 0, 32));
    // time_utc_usec - timestamp of the first 3D fix.
    assert_eq!(t.utc_offset_us, Some(1_618_986_658_600_345 - 20_471_648));

    let gnss: Vec<_> = t
        .records
        .iter()
        .filter_map(|r| match &r.data {
            RecordData::Gnss(g) => Some((r.t_us, g)),
            _ => None,
        })
        .collect();
    let (t0, g0) = gnss[0];
    assert_eq!(t0, 20_471_648);
    assert_eq!(g0.fix, Some(GnssFix::Fix3d));
    assert_eq!(g0.sats_used, Some(15));
    assert!((g0.hdop.unwrap() - 0.7).abs() < 1e-6);
    assert_eq!(g0.noise_per_ms, Some(98));
    assert_eq!(g0.jamming_indicator, Some(54));
    let p = g0.position.unwrap();
    assert_eq!((p.lat_e7, p.lon_e7), (634_170_622, 104_082_151));
    let (tl, gl) = gnss[31];
    assert_eq!(tl, 26_658_637);
    assert_eq!(gl.sats_used, Some(14));
    assert_eq!(gl.jamming_indicator, Some(57));
    assert_eq!(gl.position.unwrap().lat_e7, 634_170_457);

    let rc: Vec<_> = t
        .records
        .iter()
        .filter_map(|r| match &r.data {
            RecordData::Link {
                kind: LinkKind::Control,
                sample,
            } => Some((r.t_us, sample)),
            _ => None,
        })
        .collect();
    assert_eq!(rc[0].0, 20_328_750);
    assert_eq!(rc[0].1.rssi_pct, Some(43.0));
    assert_eq!(rc[0].1.failsafe, Some(false));
    // This receiver reports no link quality and no frame counters.
    assert!(rc.iter().all(|(_, s)| s.lq_or_derived().is_none()));
}
