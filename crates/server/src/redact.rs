//! Viewer-role redaction of non-personal data.
//!
//! Personal info (R5) is never in events or alerts at all (the store strips it). The
//! viewer role (e.g. a wall display) additionally loses the UAS ID, exact drone
//! position and the personal-info reference.

use serde_json::Value;
use store::{AlertRecord, StoredEvent};

/// Rounding step for positions shown to viewers: 0.01 degree (~1.1 km latitude).
const VIEWER_POS_STEP_E7: i64 = 100_000;

fn round_e7(v: &mut Value) {
    if let Some(n) = v.as_i64() {
        let r = (n as f64 / VIEWER_POS_STEP_E7 as f64).round() as i64 * VIEWER_POS_STEP_E7;
        *v = Value::from(r);
    }
}

/// Redacted copy of an event for the viewer role.
pub fn event_for_viewer(ev: &StoredEvent) -> StoredEvent {
    let mut out = ev.clone();
    if out.kind == "rid"
        && let Some(o) = out.body.as_object_mut()
    {
        o.insert("uas_id".into(), Value::from("redacted"));
        o.remove("personal_info_id");
        o.remove("has_operator_info");
        if let Some(p) = o.get_mut("ua_position").and_then(Value::as_object_mut) {
            for k in ["lat_e7", "lon_e7"] {
                if let Some(v) = p.get_mut(k) {
                    round_e7(v);
                }
            }
        }
    }
    out
}

/// Redacted copy of an alert for the viewer role (drops the track reference).
pub fn alert_for_viewer(a: &AlertRecord) -> AlertRecord {
    AlertRecord {
        track_ref: None,
        ..a.clone()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rid_is_redacted_other_kinds_untouched() {
        let ev = StoredEvent {
            id: 1,
            node_id: "aa".into(),
            seq: 1,
            ts_ns: 0,
            time_quality: "Ntp".into(),
            kind: "rid".into(),
            body: serde_json::json!({"uas_id": "SER123", "ua_position": {"lat_e7": 438_512_345, "lon_e7": -790_249_999, "alt_dm": 5},
                                      "has_operator_info": true, "personal_info_id": 4}),
            received_ns: 0,
        };
        let r = event_for_viewer(&ev);
        assert_eq!(r.body["uas_id"], "redacted");
        assert_eq!(r.body["ua_position"]["lat_e7"], 438_500_000);
        assert_eq!(r.body["ua_position"]["lon_e7"], -790_200_000);
        assert!(r.body.get("personal_info_id").is_none());
        let det = StoredEvent {
            kind: "detection".into(),
            ..ev.clone()
        };
        assert_eq!(event_for_viewer(&det), det);
    }
}
