//! R7: the server's retention loop deletes expired raw IQ captures in `raw_iq_dir`.

use std::time::Duration;

use sdr_source::sigmf::{SigmfWriter, WriterConfig, sigmf_paths};
use sdr_source::{CapturePolicy, Complex32, DataType};

/// Write a real-receiver capture whose permit starts at `t0_ns` (expires t0 + 72 h).
fn capture(base: &std::path::Path, t0_ns: u64, label: Option<&str>) {
    let permit = CapturePolicy::r7()
        .check(915_000_000, 2_400_000.0, t0_ns)
        .unwrap();
    let mut cfg = WriterConfig::new(DataType::Cu8, 2_400_000.0);
    cfg.label = label.map(str::to_owned);
    let mut w = SigmfWriter::create_capture(base, cfg, &permit, t0_ns).unwrap();
    w.write(&[Complex32::new(0.1, 0.1); 10]).unwrap();
    w.finish().unwrap();
}

fn now_ns() -> u64 {
    u64::try_from(store::now_ns()).unwrap()
}

#[test]
fn purge_raw_iq_deletes_only_expired_unlabelled_captures() {
    let dir = tempfile::tempdir().unwrap();
    let old = dir.path().join("old");
    let fresh = dir.path().join("fresh");
    let own = dir.path().join("own");
    capture(&old, 0, None);
    capture(&fresh, now_ns(), None);
    capture(&own, 0, Some("own-drone"));

    let r = server::purge_raw_iq(dir.path(), now_ns()).unwrap();
    assert_eq!(r.deleted, vec![sigmf_paths(&old).0]);
    assert_eq!(r.kept_labelled, vec![sigmf_paths(&own).0]);
    let (om, od) = sigmf_paths(&old);
    assert!(!om.exists() && !od.exists());
    assert!(sigmf_paths(&fresh).1.exists());
    assert!(sigmf_paths(&own).1.exists());

    // A missing directory is an error, not a panic.
    assert!(server::purge_raw_iq(&dir.path().join("nope"), now_ns()).is_err());
}

#[tokio::test]
async fn retention_loop_schedules_raw_iq_purge() {
    let db = tempfile::tempdir().unwrap();
    let store = store::Store::open_sqlite(db.path().join("s.sqlite").to_str().unwrap())
        .await
        .unwrap();
    let iq = tempfile::tempdir().unwrap();
    let old = iq.path().join("old");
    let fresh = iq.path().join("fresh");
    capture(&old, 0, None);
    capture(&fresh, now_ns(), None);

    let task = tokio::spawn(server::retention_loop(
        store,
        store::RetentionPolicy::default(),
        Duration::from_secs(3600),
        Some(iq.path().to_path_buf()),
    ));
    // The first run happens immediately.
    let deadline = tokio::time::Instant::now() + Duration::from_secs(10);
    while sigmf_paths(&old).0.exists() {
        assert!(
            tokio::time::Instant::now() < deadline,
            "expired capture was not purged by the retention loop"
        );
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
    task.abort();
    assert!(!sigmf_paths(&old).1.exists());
    assert!(sigmf_paths(&fresh).0.exists() && sigmf_paths(&fresh).1.exists());
}
