//! SigMF write -> read round trips for every datatype, plus captures and
//! annotations.

use proptest::prelude::*;
use sdr_source::sigmf::{Annotation, WriterConfig, sigmf_paths};
use sdr_source::{
    CapturePolicy, Complex32, DataType, IqBlock, IqSource, SigmfMeta, SigmfReader, SigmfWriter,
};

const T0: u64 = 1_797_500_000_000_000_000; // 2026-12-16

fn ramp(n: usize) -> Vec<Complex32> {
    (0..n)
        .map(|i| {
            let x = i as f32 / n as f32;
            Complex32::new(x * 1.8 - 0.9, 0.9 - x * 1.7)
        })
        .collect()
}

fn read_all(r: &mut SigmfReader, block: usize) -> Vec<IqBlock> {
    let mut v = Vec::new();
    while let Some(b) = r.next_block(block).unwrap() {
        assert!(!b.samples.is_empty());
        v.push(b);
    }
    v
}

#[test]
fn round_trip_each_datatype() {
    let dir = tempfile::tempdir().unwrap();
    let x = ramp(10_000);
    for dt in DataType::ALL {
        let base = dir.path().join(dt.sigmf_name());
        let mut cfg = WriterConfig::new(dt, 2_400_000.0);
        cfg.description = Some("round trip".into());
        let mut w = SigmfWriter::create_synthetic(&base, cfg, 915_000_000, T0).unwrap();
        w.write(&x[..4000]).unwrap();
        w.write(&x[4000..]).unwrap();
        w.annotate(Annotation {
            sample_start: 100,
            sample_count: Some(50),
            label: Some("test".into()),
            ..Annotation::default()
        });
        let meta = w.finish().unwrap();
        assert_eq!(meta.global.rfn_synthetic, Some(true));
        assert!(meta.global.rfn_expires.is_none());

        let (mp, dp) = sigmf_paths(&base);
        assert_eq!(
            std::fs::metadata(&dp).unwrap().len(),
            (x.len() * dt.bytes_per_sample()) as u64
        );
        let meta2 = SigmfMeta::read(&mp).unwrap();
        assert_eq!(meta2, meta);
        assert_eq!(meta2.global.datatype, dt.sigmf_name());
        assert_eq!(meta2.annotations[0].label.as_deref(), Some("test"));

        let mut r = SigmfReader::open(&dp).unwrap();
        let info = r.info();
        assert_eq!(info.datatype, Some(dt));
        assert_eq!(info.total_samples, Some(x.len() as u64));
        assert_eq!(info.center_hz, 915_000_000);
        let blocks = read_all(&mut r, 3000);
        assert_eq!(blocks.len(), 4);
        assert_eq!(blocks[0].t0_ns, T0);
        assert_eq!(blocks[1].t0_ns, T0 + 1_250_000); // 3000 / 2.4 MS/s
        let y: Vec<Complex32> = blocks.into_iter().flat_map(|b| b.samples).collect();
        assert_eq!(y.len(), x.len());
        let tol = dt.quantisation_step() * 0.5 + 1e-7;
        for (a, b) in x.iter().zip(&y) {
            assert!(
                (a.re - b.re).abs() <= tol && (a.im - b.im).abs() <= tol,
                "{dt}: {a} vs {b}"
            );
        }
        if dt == DataType::Cf32Le {
            assert_eq!(x, y);
        }
    }
}

#[test]
fn capture_segments_change_center_and_time() {
    let dir = tempfile::tempdir().unwrap();
    let base = dir.path().join("segs");
    let fs = 1_000_000.0;
    let mut w = SigmfWriter::create_synthetic(
        &base,
        WriterConfig::new(DataType::Ci16Le, fs),
        915_000_000,
        T0,
    )
    .unwrap();
    let blk = |c, t, n| IqBlock {
        center_hz: c,
        sample_rate: fs,
        t0_ns: t,
        samples: ramp(n),
    };
    w.write_block(&blk(915_000_000, T0, 1000)).unwrap();
    w.write_block(&blk(915_000_000, T0 + 1_000_000, 500))
        .unwrap();
    w.write_block(&blk(920_000_000, T0 + 5_000_000_000, 700))
        .unwrap();
    let meta = w.finish().unwrap();
    assert_eq!(meta.captures.len(), 2);
    assert_eq!(meta.captures[1].sample_start, 1500);

    let mut r = SigmfReader::open(&base).unwrap();
    let blocks = read_all(&mut r, 1024);
    // Blocks never straddle a segment boundary.
    let shape: Vec<(u64, usize, u64)> = blocks
        .iter()
        .map(|b| (b.center_hz, b.samples.len(), b.t0_ns))
        .collect();
    assert_eq!(
        shape,
        vec![
            (915_000_000, 1024, T0),
            (915_000_000, 476, T0 + 1_024_000),
            (920_000_000, 700, T0 + 5_000_000_000),
        ]
    );
    // Seek back into the second segment.
    r.seek_sample(1600).unwrap();
    let b = r.next_block(10).unwrap().unwrap();
    assert_eq!((b.center_hz, b.t0_ns), (920_000_000, T0 + 5_000_100_000));
}

#[test]
fn reads_foreign_meta_without_captures_datetime() {
    let dir = tempfile::tempdir().unwrap();
    let base = dir.path().join("foreign");
    let (mp, dp) = sigmf_paths(&base);
    std::fs::write(
        &mp,
        r#"{"global":{"core:datatype":"cu8","core:sample_rate":2048000,"core:version":"1.0.0"},
            "captures":[{"core:sample_start":0,"core:frequency":1575420000}]}"#,
    )
    .unwrap();
    std::fs::write(&dp, [255u8, 0, 0, 255, 128, 127]).unwrap();
    let mut r = SigmfReader::open(&base).unwrap();
    let b = r.next_block(100).unwrap().unwrap();
    assert_eq!(b.center_hz, 1_575_420_000);
    assert_eq!(b.t0_ns, 0);
    assert_eq!(b.samples[0], Complex32::new(1.0, -1.0));
    assert_eq!(b.samples[1], Complex32::new(-1.0, 1.0));
    assert!(r.next_block(100).unwrap().is_none());
}

#[test]
fn rejects_unsupported_datatype() {
    let dir = tempfile::tempdir().unwrap();
    let base = dir.path().join("bad");
    let (mp, dp) = sigmf_paths(&base);
    std::fs::write(
        &mp,
        r#"{"global":{"core:datatype":"rf32_le","core:sample_rate":1}}"#,
    )
    .unwrap();
    std::fs::write(&dp, []).unwrap();
    assert!(SigmfReader::open(&base).is_err());
}

#[test]
fn live_capture_carries_72h_expiry() {
    let dir = tempfile::tempdir().unwrap();
    let permit = CapturePolicy::r7()
        .check(915_000_000, 2_400_000.0, T0)
        .unwrap();
    let w = SigmfWriter::create_capture(
        dir.path().join("cap"),
        WriterConfig::new(DataType::Cu8, 2_400_000.0),
        &permit,
        T0,
    )
    .unwrap();
    let meta = w.finish().unwrap();
    assert_eq!(
        meta.expires_ns().unwrap(),
        Some(T0 + 72 * 3_600_000_000_000)
    );
    assert!(meta.global.rfn_synthetic.is_none());
    assert!(!meta.is_expired(T0 + 71 * 3_600_000_000_000).unwrap());
    assert!(meta.is_expired(T0 + 72 * 3_600_000_000_000).unwrap());
    // On disk too.
    let on_disk = SigmfMeta::read(dir.path().join("cap.sigmf-meta")).unwrap();
    assert!(on_disk.global.rfn_expires.is_some());
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(32))]
    /// Any in-range samples survive a round trip within half a quantisation step.
    #[test]
    fn prop_round_trip(
        vals in proptest::collection::vec((-1.0f32..0.99, -1.0f32..0.99), 1..300),
        dt_i in 0usize..4,
        block in 1usize..64,
    ) {
        let dt = DataType::ALL[dt_i];
        let dir = tempfile::tempdir().unwrap();
        let base = dir.path().join("p");
        let x: Vec<Complex32> = vals.iter().map(|&(a, b)| Complex32::new(a, b)).collect();
        let mut w = SigmfWriter::create_synthetic(&base, WriterConfig::new(dt, 1e6), 1, 0).unwrap();
        w.write(&x).unwrap();
        w.finish().unwrap();
        let mut r = SigmfReader::open(&base).unwrap();
        let y: Vec<Complex32> = read_all(&mut r, block).into_iter().flat_map(|b| b.samples).collect();
        prop_assert_eq!(y.len(), x.len());
        let tol = dt.quantisation_step() * 0.5 + 1e-6;
        for (a, b) in x.iter().zip(&y) {
            prop_assert!((a.re - b.re).abs() <= tol && (a.im - b.im).abs() <= tol);
        }
    }
}

/// Hostile metadata: a tiny sample rate and a late datetime push sample times past the
/// end of u64. The reader must saturate, not panic or wrap.
#[test]
fn hostile_timing_metadata_does_not_panic() {
    let dir = tempfile::tempdir().unwrap();
    let base = dir.path().join("hostile");
    let (mp, dp) = sigmf_paths(&base);
    std::fs::write(
        &mp,
        r#"{"global": {"core:datatype": "cu8", "core:sample_rate": 1e-12, "core:version": "1.0.0"},
            "captures": [
              {"core:sample_start": 0, "core:frequency": 915e6, "core:datetime": "2500-01-01T00:00:00Z"},
              {"core:sample_start": 3, "core:frequency": 916e6}
            ]}"#,
    )
    .unwrap();
    std::fs::write(&dp, [128u8; 20]).unwrap();
    let mut r = SigmfReader::open(&base).unwrap();
    let blocks = read_all(&mut r, 4);
    assert_eq!(blocks.iter().map(|b| b.samples.len()).sum::<usize>(), 10);
    assert!(blocks.iter().skip(1).all(|b| b.t0_ns == u64::MAX));
}

#[test]
fn oversized_metadata_is_refused() {
    let dir = tempfile::tempdir().unwrap();
    let p = dir.path().join("big.sigmf-meta");
    let f = std::fs::File::create(&p).unwrap();
    f.set_len(sdr_source::sigmf::MAX_META_BYTES + 1).unwrap();
    assert!(SigmfMeta::read(&p).is_err());
}
