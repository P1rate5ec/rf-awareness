//! Integration tests for the store: R5 retention and audited personal-info reads,
//! audit hash chain, R6 consent, replay handling.

use heapless::String as HString;
use proptest::prelude::*;
use rfn_types::{
    Band, Detection, EmitterClass, Event, GeoPoint, Health, NodeId, PersonalInfo, RidObs,
    RidTransport, TimeQuality, Timestamp, UasIdType,
};
use store::{
    ConsentScope, DAY_NS, InsertOutcome, NewAlert, NewConsent, NewNode, RetentionPolicy, Store,
    StoreError,
};

const NODE: NodeId = NodeId([7u8; 16]);
const NOW: i64 = 1_800_000_000 * 1_000_000_000;
const OP_ID: &str = "CAN-OP-9F3K2X";
const OP_LAT: i32 = 438_512_345;

async fn store() -> (Store, tempfile::TempDir) {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("t.sqlite");
    let s = Store::open_sqlite(path.to_str().unwrap()).await.unwrap();
    s.upsert_node(&NewNode {
        id: NODE,
        name: "n1".into(),
        position: None,
        public_key: [1u8; 32],
    })
    .await
    .unwrap();
    (s, dir)
}

fn ts(ns: i64) -> Timestamp {
    Timestamp {
        unix_ns: u64::try_from(ns).unwrap(),
        quality: TimeQuality::Ntp,
    }
}

fn rid(with_operator: bool) -> Event {
    let s = |v: &str| -> HString<20> { HString::try_from(v).unwrap() };
    Event::RidObservation(RidObs {
        transport: RidTransport::BleLegacy,
        rssi_dbm: -71,
        channel: 37,
        uas_id_type: UasIdType::SerialNumber,
        uas_id: s("1581F5FKD229400T0001"),
        ua_position: Some(GeoPoint {
            lat_e7: 438_500_000,
            lon_e7: -790_200_000,
            alt_dm: Some(1200),
        }),
        speed_cms: Some(500),
        track_cdeg: Some(9000),
        vertical_speed_cms: Some(0),
        operator_id: with_operator.then(|| PersonalInfo::new(s(OP_ID))),
        operator_position: with_operator.then(|| {
            PersonalInfo::new(GeoPoint {
                lat_e7: OP_LAT,
                lon_e7: -790_211_111,
                alt_dm: None,
            })
        }),
    })
}

fn det() -> Event {
    Event::RfDetection(Detection {
        band: Band::Ism900,
        center_hz: 915_000_000,
        bandwidth_hz: 500_000,
        power_cdb: -420,
        snr_cdb: 180,
        duration_us: 2_000,
        burst_rate_x100: 5_000,
        hopping: true,
        class: EmitterClass::DroneControl,
        confidence_milli: 800,
    })
}

async fn audit_count(s: &Store, action: &str) -> usize {
    s.audit_entries(0, 10_000)
        .await
        .unwrap()
        .iter()
        .filter(|e| e.action == action)
        .count()
}

#[tokio::test]
async fn personal_info_is_split_out_and_every_read_is_audited() {
    let (s, _d) = store().await;
    let InsertOutcome::Inserted(ev) = s
        .insert_event(NODE, 1, ts(NOW), &rid(true), NOW)
        .await
        .unwrap()
    else {
        panic!("expected insert")
    };
    // The event body and the RID row never carry the operator fields.
    let body = ev.body.to_string();
    assert!(
        !body.contains(OP_ID) && !body.contains(&OP_LAT.to_string()),
        "{body}"
    );
    assert_eq!(ev.body["has_operator_info"], true);
    let stored = s.events_since(0, 10).await.unwrap();
    assert!(!stored[0].body.to_string().contains(OP_ID));
    let rids = s.rid_observations_since(0, 10).await.unwrap();
    let pid = rids[0].personal_info_id.expect("linked personal info");
    assert!(!format!("{:?}", rids[0]).contains(OP_ID));

    let reader = s.personal_info_reader();
    for i in 1..=3 {
        let rec = reader
            .read("inv1", "case 2026-17", pid)
            .await
            .unwrap()
            .unwrap();
        assert_eq!(rec.operator_id.as_ref().unwrap().expose(), OP_ID);
        assert_eq!(rec.operator_position.unwrap().expose().lat_e7, OP_LAT);
        // Debug stays redacted.
        assert!(!format!("{rec:?}").contains(OP_ID));
        assert_eq!(audit_count(&s, "personal_info.read").await, i);
    }
    // Missing ids are audited too.
    assert!(
        reader
            .read("inv1", "case 2026-17", 999)
            .await
            .unwrap()
            .is_none()
    );
    assert_eq!(audit_count(&s, "personal_info.read").await, 4);
    let last = s.audit_entries(0, 100).await.unwrap().pop().unwrap();
    assert_eq!(
        (
            last.actor.as_str(),
            last.target.as_str(),
            last.reason.as_str()
        ),
        ("inv1", "personal_info:999", "case 2026-17")
    );
    // No reason, no read and no audit row.
    assert!(matches!(
        reader.read("inv1", " ", pid).await,
        Err(StoreError::Invalid(_))
    ));
    assert_eq!(audit_count(&s, "personal_info.read").await, 4);
    // The audit log never contains the personal values.
    let all = serde_json::to_string(&s.audit_entries(0, 100).await.unwrap()).unwrap();
    assert!(!all.contains(OP_ID));
    assert!(s.verify_chain().await.unwrap().is_valid());
}

#[tokio::test]
async fn retention_removes_old_rows_and_keeps_new_ones() {
    let (s, _d) = store().await;
    let old_pi = NOW - 8 * DAY_NS; // past 7-day personal-info limit, inside 30-day detection limit
    let ancient = NOW - 31 * DAY_NS;
    s.insert_event(NODE, 1, ts(old_pi), &rid(true), old_pi)
        .await
        .unwrap();
    s.insert_event(NODE, 2, ts(NOW - DAY_NS), &rid(true), NOW)
        .await
        .unwrap();
    s.insert_event(NODE, 3, ts(ancient), &det(), ancient)
        .await
        .unwrap();
    s.insert_event(NODE, 4, ts(NOW - 29 * DAY_NS), &det(), NOW)
        .await
        .unwrap();
    s.insert_alert(&NewAlert {
        ts_ns: ancient - 60 * DAY_NS,
        rule_id: "r".into(),
        severity: "high".into(),
        message: "m".into(),
        track_ref: None,
    })
    .await
    .unwrap();

    let rep = s
        .run_retention(&RetentionPolicy::default(), NOW)
        .await
        .unwrap();
    assert_eq!(rep.personal_info, 1);
    assert_eq!(rep.detections, 1);
    assert_eq!(rep.events, 1);
    assert_eq!(rep.rid_observations, 0);
    assert_eq!(rep.alerts, 1);

    let rids = s.rid_observations_since(0, 10).await.unwrap();
    assert_eq!(rids.len(), 2);
    let old = rids.iter().find(|r| r.ts_ns == old_pi).unwrap();
    assert_eq!(old.personal_info_id, None, "old personal info unlinked");
    let new = rids.iter().find(|r| r.ts_ns != old_pi).unwrap();
    let reader = s.personal_info_reader();
    assert!(
        reader
            .read("inv", "check", new.personal_info_id.unwrap())
            .await
            .unwrap()
            .is_some()
    );
    let dets = s.detections_since(0, 10).await.unwrap();
    assert_eq!(dets.len(), 1);
    assert_eq!(dets[0].ts_ns, NOW - 29 * DAY_NS);
    assert_eq!(audit_count(&s, "retention.run").await, 1);

    // Configurable: a 1-day personal-info policy removes the remaining one.
    let p = RetentionPolicy {
        personal_info_days: 0,
        ..RetentionPolicy::default()
    };
    assert_eq!(s.run_retention(&p, NOW).await.unwrap().personal_info, 1);
    assert!(
        s.rid_observations_since(0, 10)
            .await
            .unwrap()
            .iter()
            .all(|r| r.personal_info_id.is_none())
    );
}

#[tokio::test]
async fn personal_info_retention_ignores_future_node_clock() {
    // A node whose clock runs a year ahead must not keep personal info past 7 days.
    let (s, _d) = store().await;
    let received = NOW - 8 * DAY_NS;
    let future = NOW + 365 * DAY_NS;
    s.insert_event(NODE, 1, ts(future), &rid(true), received)
        .await
        .unwrap();
    let rep = s
        .run_retention(&RetentionPolicy::default(), NOW)
        .await
        .unwrap();
    assert_eq!(
        rep.personal_info, 1,
        "8-day-old personal info must be deleted"
    );
    assert!(
        s.rid_observations_since(0, 10)
            .await
            .unwrap()
            .iter()
            .all(|r| r.personal_info_id.is_none())
    );
}

#[tokio::test]
async fn all_tables_retention_ignores_future_node_clock() {
    // Events, detections and RID observations from a node whose clock runs a year ahead
    // expire by server receive time, not by the node's timestamp.
    let (s, _d) = store().await;
    let received = NOW - 31 * DAY_NS;
    let future = NOW + 365 * DAY_NS;
    s.insert_event(NODE, 1, ts(future), &rid(false), received)
        .await
        .unwrap();
    let stored = match s
        .insert_event(NODE, 2, ts(future), &det(), received)
        .await
        .unwrap()
    {
        InsertOutcome::Inserted(e) => e,
        InsertOutcome::Duplicate => panic!("not a duplicate"),
    };
    assert_eq!(stored.ts_ns, received, "row time clamped to receive time");
    // A node clock that runs behind keeps its own (earlier) time.
    s.insert_event(NODE, 3, ts(NOW - DAY_NS), &det(), NOW)
        .await
        .unwrap();
    let rep = s
        .run_retention(&RetentionPolicy::default(), NOW)
        .await
        .unwrap();
    assert_eq!(rep.events, 2);
    assert_eq!(rep.detections, 1);
    assert_eq!(rep.rid_observations, 1);
    assert!(s.rid_observations_since(0, 10).await.unwrap().is_empty());
    let dets = s.detections_since(0, 10).await.unwrap();
    assert_eq!(dets.len(), 1);
    assert_eq!(dets[0].ts_ns, NOW - DAY_NS);
}

#[tokio::test]
async fn audit_chain_detects_a_tampered_row() {
    let (s, _d) = store().await;
    for i in 0..5 {
        s.append_audit(NOW + i, "admin", "test.action", &format!("t{i}"), "r")
            .await
            .unwrap();
    }
    let ok = s.verify_chain().await.unwrap();
    assert!(ok.is_valid());
    assert_eq!(ok.rows, 5);

    // The table refuses updates and deletes.
    assert!(
        sqlx::query("UPDATE audit_log SET actor = 'x' WHERE id = 3")
            .execute(s.pool())
            .await
            .is_err()
    );
    assert!(
        sqlx::query("DELETE FROM audit_log WHERE id = 3")
            .execute(s.pool())
            .await
            .is_err()
    );

    // An attacker with raw DB access drops the guard and edits row 3.
    sqlx::query("DROP TRIGGER audit_log_no_update")
        .execute(s.pool())
        .await
        .unwrap();
    sqlx::query("UPDATE audit_log SET actor = 'someone-else' WHERE id = 3")
        .execute(s.pool())
        .await
        .unwrap();
    let bad = s.verify_chain().await.unwrap();
    assert!(!bad.is_valid());
    assert_eq!(bad.rows, 2);
    let b = bad.broken.unwrap();
    assert_eq!((b.row_id, b.kind), (3, "hash"));
}

#[tokio::test]
async fn audit_chain_detects_a_deleted_row() {
    let (s, _d) = store().await;
    for i in 0..4 {
        s.append_audit(NOW + i, "admin", "test.action", "t", "r")
            .await
            .unwrap();
    }
    sqlx::query("DROP TRIGGER audit_log_no_delete")
        .execute(s.pool())
        .await
        .unwrap();
    sqlx::query("DELETE FROM audit_log WHERE id = 2")
        .execute(s.pool())
        .await
        .unwrap();
    let b = s.verify_chain().await.unwrap().broken.unwrap();
    assert_eq!((b.row_id, b.kind), (3, "prev_hash"));
}

#[tokio::test]
async fn concurrent_audit_appends_keep_the_chain_valid() {
    let (s, _d) = store().await;
    let mut hs = Vec::new();
    for i in 0..20 {
        let s = s.clone();
        hs.push(tokio::spawn(async move {
            s.append_audit(NOW + i, "a", "x", "t", "r").await.unwrap()
        }));
    }
    for h in hs {
        h.await.unwrap();
    }
    let r = s.verify_chain().await.unwrap();
    assert!(r.is_valid());
    assert_eq!(r.rows, 20);
}

#[tokio::test]
async fn duplicates_and_revoked_nodes() {
    let (s, _d) = store().await;
    let h = Event::Health(Health {
        uptime_s: 1,
        temp_cdeg: None,
        free_heap: None,
        dropped_events: 0,
        fw_version: HString::try_from("0.1").unwrap(),
    });
    assert!(matches!(
        s.insert_event(NODE, 9, ts(NOW), &h, NOW).await.unwrap(),
        InsertOutcome::Inserted(_)
    ));
    assert_eq!(
        s.insert_event(NODE, 9, ts(NOW), &h, NOW).await.unwrap(),
        InsertOutcome::Duplicate
    );
    assert_eq!(
        s.get_node(&NODE).await.unwrap().unwrap().last_seen_ns,
        Some(NOW)
    );
    assert!(s.revoke_node(&NODE, "admin", "stolen", NOW).await.unwrap());
    assert!(matches!(
        s.insert_event(NODE, 10, ts(NOW), &h, NOW).await,
        Err(StoreError::NodeRevoked(_))
    ));
    assert!(s.list_nodes().await.unwrap()[0].revoked);
    assert_eq!(audit_count(&s, "node.revoke").await, 1);
}

#[tokio::test]
async fn consent_is_required_per_channel() {
    let (s, _d) = store().await;
    assert!(
        s.active_consent("gate-north", ConsentScope::Metadata, NOW)
            .await
            .unwrap()
            .is_none()
    );
    let id = s
        .add_consent(&NewConsent {
            channel: "gate-north".into(),
            customer: "acme".into(),
            granted_by: "admin".into(),
            document_ref: "DOC-1".into(),
            scope: ConsentScope::Metadata,
            granted_ns: NOW,
        })
        .await
        .unwrap();
    assert!(
        s.active_consent("gate-north", ConsentScope::Metadata, NOW)
            .await
            .unwrap()
            .is_some()
    );
    assert!(
        s.active_consent("gate-north", ConsentScope::Content, NOW)
            .await
            .unwrap()
            .is_none()
    );
    assert!(
        s.active_consent("gate-south", ConsentScope::Metadata, NOW)
            .await
            .unwrap()
            .is_none()
    );
    assert!(
        s.revoke_consent(id, "admin", "contract ended", NOW + 10)
            .await
            .unwrap()
    );
    assert!(
        s.active_consent("gate-north", ConsentScope::Metadata, NOW + 10)
            .await
            .unwrap()
            .is_none()
    );
    assert_eq!(
        audit_count(&s, "consent.grant").await + audit_count(&s, "consent.revoke").await,
        2
    );
}

#[tokio::test]
async fn in_memory_store_works() {
    let s = Store::open_sqlite(":memory:").await.unwrap();
    s.insert_event(NODE, 1, ts(NOW), &det(), NOW).await.unwrap();
    assert_eq!(s.detections_since(0, 10).await.unwrap().len(), 1);
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(24))]
    /// Property: whatever the operator fields hold, they never appear in the stored
    /// event body or the RID row.
    #[test]
    fn operator_fields_never_leak(op in "[A-Z0-9]{8,20}", lat in 100_000_000i32..400_000_000) {
        let rt = tokio::runtime::Builder::new_current_thread().enable_all().build().unwrap();
        rt.block_on(async {
            let s = Store::open_sqlite(":memory:").await.unwrap();
            let Event::RidObservation(mut r) = rid(false) else { unreachable!() };
            r.operator_id = Some(PersonalInfo::new(HString::try_from(op.as_str()).unwrap()));
            r.operator_position = Some(PersonalInfo::new(GeoPoint { lat_e7: lat, lon_e7: 1, alt_dm: None }));
            s.insert_event(NODE, 1, ts(NOW), &Event::RidObservation(r), NOW).await.unwrap();
            let ev = &s.events_since(0, 1).await.unwrap()[0];
            let txt = format!("{} {:?}", ev.body, s.rid_observations_since(0, 1).await.unwrap());
            prop_assert!(!txt.contains(&op));
            prop_assert!(!txt.contains(&lat.to_string()));
            Ok(())
        })?;
    }
}
