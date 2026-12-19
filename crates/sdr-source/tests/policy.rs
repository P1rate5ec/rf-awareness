//! R7 capture policy enforced end to end, and R4 receive-only source checks.

use std::io::Cursor;

use sdr_source::sigmf::{record, sigmf_paths};
use sdr_source::{
    CapturePolicy, DataType, PolicyError, RawFileSource, RawParams, SourceError, SyntheticConfig,
    SyntheticSource,
};

fn live_like(center_hz: u64, fs: f64) -> RawFileSource {
    // A raw (non-synthetic) source stands in for real receiver IQ.
    RawFileSource::from_reader(
        Cursor::new(vec![128u8; 20_000]),
        RawParams::rtl_cu8(center_hz, fs),
        "test receiver".into(),
    )
    .unwrap()
}

#[test]
fn capture_at_450_mhz_is_refused_and_nothing_written() {
    let dir = tempfile::tempdir().unwrap();
    let base = dir.path().join("ptt");
    let mut src = live_like(450_000_000, 2_400_000.0);
    let err = record(&mut src, &base, DataType::Cu8, 5_000, &CapturePolicy::r7()).unwrap_err();
    assert!(
        matches!(
            err,
            SourceError::Policy(PolicyError::OutsideAllowedBands { .. })
        ),
        "{err}"
    );
    let (m, d) = sigmf_paths(&base);
    assert!(
        !m.exists() && !d.exists(),
        "refused capture must not touch disk"
    );
}

#[test]
fn capture_at_915_mhz_is_allowed_with_expiry() {
    let dir = tempfile::tempdir().unwrap();
    let base = dir.path().join("ism");
    let mut src = live_like(915_000_000, 2_400_000.0);
    let meta = record(&mut src, &base, DataType::Cu8, 5_000, &CapturePolicy::r7()).unwrap();
    assert!(meta.global.rfn_expires.is_some());
    assert_eq!(
        meta.global.rfn_capture_band.as_deref(),
        Some("ISM 902-928 MHz")
    );
    assert_eq!(
        std::fs::metadata(sigmf_paths(&base).1).unwrap().len(),
        10_000
    );
}

#[test]
fn gnss_l1_capture_allowed_but_l2_refused() {
    let dir = tempfile::tempdir().unwrap();
    let p = CapturePolicy::r7();
    assert!(
        record(
            &mut live_like(1_575_420_000, 2_048_000.0),
            dir.path().join("l1"),
            DataType::Cu8,
            100,
            &p
        )
        .is_ok()
    );
    assert!(
        record(
            &mut live_like(1_227_600_000, 2_048_000.0),
            dir.path().join("l2"),
            DataType::Cu8,
            100,
            &p
        )
        .is_err()
    );
}

#[test]
fn synthetic_iq_is_not_band_limited() {
    // Synthetic files hold no third-party RF, so R7 does not restrict them.
    let dir = tempfile::tempdir().unwrap();
    let mut src =
        SyntheticSource::new(SyntheticConfig::new(1, 450_000_000, 1e6).with_length(1000)).unwrap();
    let meta = record(
        &mut src,
        dir.path().join("syn"),
        DataType::Ci8,
        1000,
        &CapturePolicy::r7(),
    )
    .unwrap();
    assert_eq!(meta.global.rfn_synthetic, Some(true));
    assert!(meta.global.rfn_expires.is_none());
}

/// R4: no source file calls or re-exports a transmit API.
#[test]
fn sources_are_receive_only() {
    let src_dir = concat!(env!("CARGO_MANIFEST_DIR"), "/src");
    let mut checked = 0;
    for entry in std::fs::read_dir(src_dir).unwrap() {
        let path = entry.unwrap().path();
        let text = std::fs::read_to_string(&path).unwrap();
        for banned in [
            ".tx_stream",
            "tx_stream(",
            "tx_stream_args(",
            "TxStream",
            "writeStream",
            "pub use soapysdr",
        ] {
            assert!(
                !text.contains(banned),
                "{} contains {banned:?}",
                path.display()
            );
        }
        checked += 1;
    }
    assert!(checked >= 7);
}

/// R7: a capture is deleted once its 72 h deadline has passed, unless it is labelled
/// own-drone or public-dataset; synthetic files and unreadable metadata are left alone.
#[test]
fn expired_captures_are_purged_after_72_hours() {
    use sdr_source::sigmf::{SigmfWriter, WriterConfig};
    use sdr_source::{SigmfMeta, purge_expired};

    let dir = tempfile::tempdir().unwrap();
    let policy = CapturePolicy::r7();
    let plain = dir.path().join("plain");
    let mut src = live_like(915_000_000, 2_400_000.0);
    let meta = record(&mut src, &plain, DataType::Cu8, 1_000, &policy).unwrap();
    let expires = meta.expires_ns().unwrap().unwrap();

    let own = dir.path().join("own");
    let permit = policy.check(915_000_000, 2_400_000.0, 0).unwrap();
    let mut cfg = WriterConfig::new(DataType::Cu8, 2_400_000.0);
    cfg.label = Some("own-drone".into());
    let mut w = SigmfWriter::create_capture(&own, cfg, &permit, 0).unwrap();
    w.write(&[sdr_source::Complex32::new(0.1, 0.1); 10])
        .unwrap();
    w.finish().unwrap();

    let synth = dir.path().join("synth");
    SigmfWriter::create_synthetic(&synth, WriterConfig::new(DataType::Cu8, 1e6), 1, 0)
        .unwrap()
        .finish()
        .unwrap();
    std::fs::write(dir.path().join("junk.sigmf-meta"), b"{ not json").unwrap();

    // Before the deadline nothing is deleted (the own-drone file, created at t = 0, is
    // already past its own deadline but is kept for its label).
    let r = purge_expired(dir.path(), expires - 1).unwrap();
    assert!(r.deleted.is_empty());
    assert_eq!(r.kept_labelled, vec![sigmf_paths(&own).0]);
    assert_eq!(r.errors.len(), 1);
    assert!(sigmf_paths(&plain).1.exists());

    // At the deadline the plain capture goes, the own-drone one (expired since t=72 h)
    // is kept, the synthetic file has no deadline.
    let r = purge_expired(dir.path(), expires).unwrap();
    assert_eq!(r.deleted, vec![sigmf_paths(&plain).0]);
    assert_eq!(r.kept_labelled, vec![sigmf_paths(&own).0]);
    let (pm, pd) = sigmf_paths(&plain);
    assert!(!pm.exists() && !pd.exists());
    assert!(sigmf_paths(&own).1.exists());
    assert!(sigmf_paths(&synth).1.exists());
    assert!(SigmfMeta::read(sigmf_paths(&synth).0).is_ok());
    assert!(dir.path().join("junk.sigmf-meta").exists());
}
