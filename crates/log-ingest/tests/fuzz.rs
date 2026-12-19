//! Fuzz-style robustness tests: truncated, mutated and random input must never panic
//! (tests run in debug, so integer overflow would panic too), and every limit must
//! hold. Deterministic seeds so failures reproduce.

mod common;

use common::*;
use log_ingest::{IngestError, Limits, LogFormat, ingest_bytes};

const FORMATS: [LogFormat; 4] = [
    LogFormat::ULog,
    LogFormat::DataFlash,
    LogFormat::Tlog,
    LogFormat::EdgeTxCsv,
];

fn samples() -> Vec<(LogFormat, Vec<u8>)> {
    vec![
        (LogFormat::ULog, sample_ulog()),
        (LogFormat::DataFlash, sample_dataflash()),
        (LogFormat::Tlog, sample_tlog()),
        (LogFormat::EdgeTxCsv, sample_edgetx()),
    ]
}

/// Parse with detection and with every forced format; check basic invariants.
fn check(b: &[u8], lim: &Limits) {
    let mut all = vec![None];
    all.extend(FORMATS.iter().copied().map(Some));
    for f in all {
        if let Ok(t) = ingest_bytes(b, f, lim) {
            assert!(t.records.len() <= lim.max_records);
            assert!(t.warnings.len() <= lim.max_warnings);
            assert!(t.records.windows(2).all(|w| w[0].t_us <= w[1].t_us));
            assert!(t.skipped_bytes <= b.len() as u64);
            let rows = t.aligned(100_000, 1_000_000);
            assert!(rows.len() <= lim.max_aligned_rows + 2);
            let _ = log_ingest::to_events(&t, &log_ingest::ConvertOptions::default());
        }
    }
}

#[test]
fn every_truncation_of_every_sample_is_safe() {
    let lim = Limits::default();
    for (fmt, b) in samples() {
        // Every prefix for the first and last 600 bytes, a stride in between.
        let n = b.len();
        let mut cuts: Vec<usize> = (0..n.min(600)).collect();
        cuts.extend((600..n).step_by(37));
        cuts.extend(n.saturating_sub(600)..n);
        for cut in cuts {
            let t = ingest_bytes(&b[..cut], Some(fmt), &lim);
            if let Ok(t) = t {
                assert!(t.records.len() <= 400);
            }
        }
        // Truncated ULog keeps what came before the cut.
        if fmt == LogFormat::ULog {
            let t = ingest_bytes(&b[..n - 5], Some(fmt), &lim).unwrap();
            assert!(t.truncated);
            assert!(t.records.len() > 100);
        }
    }
}

#[test]
fn random_mutations_never_panic() {
    // A mutated timestamp can stretch the span to centuries; a small row cap keeps the
    // aligned table (which is checked against the cap) quick to build.
    let lim = Limits {
        max_aligned_rows: 5000,
        ..Limits::default()
    };
    let mut rng = Rng(0x9E37_79B9_7F4A_7C15);
    for (_, b) in samples() {
        for _ in 0..300 {
            let mut m = b.clone();
            match rng.below(4) {
                0 => {
                    for _ in 0..1 + rng.below(8) {
                        let i = rng.below(m.len());
                        m[i] = rng.next() as u8;
                    }
                }
                1 => {
                    let i = rng.below(m.len());
                    let n = rng.below(64);
                    let ins = rng.bytes(n);
                    m.splice(i..i, ins);
                }
                2 => {
                    let i = rng.below(m.len());
                    let j = (i + rng.below(200)).min(m.len());
                    m.drain(i..j);
                }
                _ => {
                    // Overwrite a 16-bit length-like field with an extreme value.
                    let i = rng.below(m.len().saturating_sub(2));
                    let v = [0xFFu8, 0xFF, 0x00, 0x7F][rng.below(4)];
                    m[i] = v;
                    m[i + 1] = v;
                }
            }
            check(&m, &lim);
        }
    }
}

#[test]
fn random_garbage_never_panics() {
    let lim = Limits::default();
    let mut rng = Rng(42);
    for len in [
        0usize, 1, 2, 3, 7, 8, 15, 16, 17, 64, 255, 256, 1000, 5000, 70_000,
    ] {
        for _ in 0..4 {
            let b = rng.bytes(len);
            check(&b, &lim);
        }
    }
    // Valid headers followed by garbage.
    for head in [
        ULOG_MAGIC.to_vec(),
        vec![0xA3, 0x95, 0x80],
        b"Date,Time,1RSS(dB),RQly(%)\n".to_vec(),
        {
            let mut v = T0_UNIX_US.to_be_bytes().to_vec();
            v.push(0xFD);
            v
        },
    ] {
        for len in [0usize, 1, 8, 9, 100, 3000] {
            let mut b = head.clone();
            b.extend(rng.bytes(len));
            check(&b, &lim);
        }
    }
    // Repetitive patterns that look like headers everywhere.
    for pat in [
        vec![0xA3u8, 0x95],
        vec![0xFD],
        vec![0xFE],
        vec![0xC8, 0x0C, 0x14],
        vec![0xFF, 0xFF, b'D'],
        vec![b','],
        vec![b'\n'],
    ] {
        let b: Vec<u8> = pat.iter().copied().cycle().take(20_000).collect();
        check(&b, &lim);
        let (s, _) = log_ingest::crsf::scan(&b, 1000);
        assert!(s.len() <= 1000);
    }
}

#[test]
fn crsf_scan_on_mutated_streams() {
    let mut rng = Rng(7);
    let mut b = Vec::new();
    for i in 0..50u8 {
        b.extend(crsf_link_stats_frame([i, i, 90, 5, 0, 2, 3, 80, 99, 4]));
    }
    let (ok, skipped) = log_ingest::crsf::scan(&b, 1000);
    assert_eq!((ok.len(), skipped), (50, 0));
    for _ in 0..500 {
        let mut m = b.clone();
        let i = rng.below(m.len());
        m[i] ^= 1 << rng.below(8);
        let cut = rng.below(m.len() + 1);
        let (s, _) = log_ingest::crsf::scan(&m[..cut], 1000);
        assert!(s.len() <= 50);
    }
    assert_eq!(log_ingest::crsf::scan(&b, 3).0.len(), 3);
}

#[test]
fn ulog_adversarial_definitions_are_bounded() {
    // Many formats past the limit, wide nesting of empty types, huge arrays.
    let mut w = ULogW::new(0);
    w.format("e:");
    let wide: String = (0..2000).map(|i| format!("e f{i};")).collect();
    w.format(&format!("w1:{wide}"));
    let wider: String = (0..2000).map(|i| format!("w1 g{i};")).collect();
    w.format(&format!("input_rc:uint64_t timestamp;{wider}"));
    w.add(0, 0, "input_rc");
    for i in 0..5000 {
        w.format(&format!("f{i}:uint64_t timestamp;"));
    }
    w.format("satellite_info:uint64_t timestamp;uint8_t[99999999999999999999] snr;");
    w.add(0, 1, "satellite_info");
    w.format("radio_status:uint64_t timestamp;uint8_t[65535] rssi;uint8_t[65535] noise;");
    w.add(0, 2, "radio_status");
    w.msg(b'D', &[2, 0, 1, 0, 0, 0, 0, 0, 0, 0]);
    let lim = Limits {
        max_formats: 100,
        ..Limits::default()
    };
    let t = ingest_bytes(&w.b, None, &lim).unwrap();
    assert!(t.records.is_empty());
    assert!(!t.warnings.is_empty());
}

#[test]
fn limits_are_enforced() {
    let b = sample_tlog();
    let lim = Limits {
        max_records: 25,
        max_warnings: 2,
        ..Limits::default()
    };
    let t = ingest_bytes(&b, None, &lim).unwrap();
    assert!(t.truncated);
    // Partial records count against the limit, then merge away.
    assert!(!t.records.is_empty() && t.records.len() <= 25);
    assert!(t.warnings.len() <= 2);

    let lim = Limits {
        max_input_bytes: 100,
        ..Limits::default()
    };
    assert!(matches!(
        ingest_bytes(&b, None, &lim),
        Err(IngestError::TooLarge { .. })
    ));
    assert!(matches!(
        ingest_bytes(b"hello", None, &Limits::default()),
        Err(IngestError::UnknownFormat)
    ));

    // A CSV line far past the line limit is skipped, not buffered.
    let mut csv = b"Date,Time,RQly(%)\n".to_vec();
    csv.extend(std::iter::repeat_n(b'9', 100_000));
    csv.extend(b"\n2024-06-01,12:00:00.000,99\n");
    let t = ingest_bytes(&csv, None, &Limits::default()).unwrap();
    assert_eq!(t.records.len(), 1);
}

#[test]
fn file_reader_caps_size() {
    let dir = std::env::temp_dir().join(format!("log-ingest-test-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let p = dir.join("x.ulg");
    std::fs::write(&p, sample_ulog()).unwrap();
    let t = log_ingest::ingest_file(&p, None, &Limits::default()).unwrap();
    assert_eq!(t.format, LogFormat::ULog);
    let lim = Limits {
        max_input_bytes: 10,
        ..Limits::default()
    };
    assert!(matches!(
        log_ingest::ingest_file(&p, None, &lim),
        Err(IngestError::TooLarge { .. })
    ));
    std::fs::remove_dir_all(&dir).unwrap();
}

#[test]
fn real_ulog_mutations_never_panic() {
    let b: &[u8] = include_bytes!("fixtures/px4_sample_log_small.ulg");
    let lim = Limits {
        max_aligned_rows: 5000,
        ..Limits::default()
    };
    let mut rng = Rng(0xDEAD_BEEF);
    for cut in (0..b.len()).step_by(9973) {
        let _ = ingest_bytes(&b[..cut], Some(LogFormat::ULog), &lim);
    }
    for _ in 0..40 {
        let mut m = b.to_vec();
        for _ in 0..1 + rng.below(32) {
            let i = rng.below(m.len());
            m[i] = rng.next() as u8;
        }
        if let Ok(t) = ingest_bytes(&m, None, &lim) {
            let _ = t.aligned(100_000, 1_000_000);
            let _ = log_ingest::to_events(&t, &log_ingest::ConvertOptions::default());
        }
    }
}
