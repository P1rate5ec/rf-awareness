//! Evaluation against a truth timeline: confusion matrix, per-class precision and
//! recall, and time-weighted accuracy.

use crate::ALL_CAUSES;
use rfn_types::{HealthSubject, LinkCause};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// The true cause for one subject from `t_unix_ns` until that subject's next truth
/// point. Use `LinkCause::None` for "nothing is degrading this subject".
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TruthPoint {
    pub t_unix_ns: u64,
    pub vehicle: String,
    pub subject: HealthSubject,
    pub cause: LinkCause,
}

/// The engine's verdict for one subject from `t_unix_ns` until its next point.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PredictedPoint {
    pub t_unix_ns: u64,
    pub vehicle: String,
    pub subject: HealthSubject,
    pub cause: LinkCause,
}

/// Precision and recall of one class, weighted by time.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ClassMetrics {
    pub cause: LinkCause,
    /// Seconds of truth in this class.
    pub truth_s: f64,
    /// Seconds predicted as this class.
    pub predicted_s: f64,
    /// Share of predicted time that was right; `None` when never predicted.
    pub precision: Option<f64>,
    /// Share of true time that was found; `None` when the class never occurred.
    pub recall: Option<f64>,
}

/// Result of an evaluation.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Evaluation {
    /// Row and column order of `confusion_s`.
    pub classes: Vec<LinkCause>,
    /// `confusion_s[truth][predicted]` in seconds.
    pub confusion_s: Vec<Vec<f64>>,
    pub per_class: Vec<ClassMetrics>,
    /// Share of evaluated time where the predicted class equals the truth.
    pub accuracy: f64,
    /// The same, over time where the truth is a degradation (not `None`).
    pub accuracy_when_degraded: Option<f64>,
    /// Seconds evaluated (time with both a verdict and a truth label).
    pub evaluated_s: f64,
}

fn class_index(c: LinkCause) -> usize {
    ALL_CAUSES.iter().position(|x| *x == c).unwrap_or(1)
}

/// Compare verdicts with truth. Each predicted point holds until the same subject's
/// next predicted point, for at most `max_hold_s` (so data gaps are not counted). Time
/// before a subject's first truth point is not evaluated.
pub fn evaluate(truth: &[TruthPoint], predicted: &[PredictedPoint], max_hold_s: f64) -> Evaluation {
    type Key<'a> = (&'a str, HealthSubject);
    let mut tr: BTreeMap<Key<'_>, Vec<(u64, LinkCause)>> = BTreeMap::new();
    for t in truth {
        tr.entry((t.vehicle.as_str(), t.subject))
            .or_default()
            .push((t.t_unix_ns, t.cause));
    }
    for v in tr.values_mut() {
        v.sort_by_key(|x| x.0);
    }
    let mut pr: BTreeMap<Key<'_>, Vec<(u64, LinkCause)>> = BTreeMap::new();
    for p in predicted {
        pr.entry((p.vehicle.as_str(), p.subject))
            .or_default()
            .push((p.t_unix_ns, p.cause));
    }

    let n = ALL_CAUSES.len();
    let mut m = vec![vec![0.0f64; n]; n];
    for (key, pts) in &mut pr {
        pts.sort_by_key(|x| x.0);
        let Some(tv) = tr.get(key) else {
            continue;
        };
        // Truth changes split a predicted segment, so walk both in time order.
        for w in pts.windows(2) {
            let (a, cause) = w[0];
            let hold_ns = (max_hold_s.max(0.0) * 1e9) as u64;
            let b = w[1].0.min(a.saturating_add(hold_ns));
            let mut cur = a;
            while cur < b {
                let i = tv.partition_point(|x| x.0 <= cur);
                let next_change = tv.get(i).map_or(b, |x| x.0.min(b));
                if i > 0 {
                    if let Some((_, tc)) = tv.get(i - 1) {
                        m[class_index(*tc)][class_index(cause)] += (next_change - cur) as f64 / 1e9;
                    }
                }
                cur = next_change.max(cur + 1);
            }
        }
    }

    let total: f64 = m.iter().flatten().sum();
    let diag: f64 = (0..n).map(|i| m[i][i]).sum();
    let none = class_index(LinkCause::None);
    let deg_total: f64 = (0..n)
        .filter(|i| *i != none)
        .map(|i| m[i].iter().sum::<f64>())
        .sum();
    let deg_right: f64 = (0..n).filter(|i| *i != none).map(|i| m[i][i]).sum();
    let per_class = (0..n)
        .map(|i| {
            let truth_s: f64 = m[i].iter().sum();
            let predicted_s: f64 = (0..n).map(|r| m[r][i]).sum();
            ClassMetrics {
                cause: ALL_CAUSES[i],
                truth_s,
                predicted_s,
                precision: (predicted_s > 0.0).then(|| m[i][i] / predicted_s),
                recall: (truth_s > 0.0).then(|| m[i][i] / truth_s),
            }
        })
        .collect();
    Evaluation {
        classes: ALL_CAUSES.to_vec(),
        confusion_s: m,
        per_class,
        accuracy: if total > 0.0 { diag / total } else { 0.0 },
        accuracy_when_degraded: (deg_total > 0.0).then(|| deg_right / deg_total),
        evaluated_s: total,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rfn_types::LinkKind;

    fn tp(t_s: u64, cause: LinkCause) -> TruthPoint {
        TruthPoint {
            t_unix_ns: t_s * 1_000_000_000,
            vehicle: "v1".into(),
            subject: HealthSubject::Link(LinkKind::Control),
            cause,
        }
    }
    fn pp(t_s: u64, cause: LinkCause) -> PredictedPoint {
        PredictedPoint {
            t_unix_ns: t_s * 1_000_000_000,
            vehicle: "v1".into(),
            subject: HealthSubject::Link(LinkKind::Control),
            cause,
        }
    }

    #[test]
    fn hand_worked_confusion() {
        // Truth: healthy 0-10 s, wideband 10-30 s, healthy 30-40 s.
        // Verdict: healthy 0-12 s, wideband 12-25 s, narrowband 25-30 s, healthy 30-40 s.
        let truth = [
            tp(0, LinkCause::None),
            tp(10, LinkCause::WidebandNoise),
            tp(30, LinkCause::None),
        ];
        let mut pred = Vec::new();
        for t in 0..=40 {
            let c = match t {
                12..=24 => LinkCause::WidebandNoise,
                25..=29 => LinkCause::NarrowbandInterferer,
                _ => LinkCause::None,
            };
            pred.push(pp(t, c));
        }
        let e = evaluate(&truth, &pred, 5.0);
        assert!((e.evaluated_s - 40.0).abs() < 1e-9);
        // Right: 10 + 13 + 10 = 33 of 40 s.
        assert!((e.accuracy - 33.0 / 40.0).abs() < 1e-9);
        assert!((e.accuracy_when_degraded.unwrap() - 13.0 / 20.0).abs() < 1e-9);
        let wb = &e.per_class[class_index(LinkCause::WidebandNoise)];
        assert!((wb.recall.unwrap() - 13.0 / 20.0).abs() < 1e-9);
        assert!((wb.precision.unwrap() - 1.0).abs() < 1e-9);
        let none = &e.per_class[class_index(LinkCause::None)];
        assert!((none.precision.unwrap() - 20.0 / 22.0).abs() < 1e-9);
        let nb = &e.per_class[class_index(LinkCause::NarrowbandInterferer)];
        assert_eq!(nb.recall, None);
        assert!((nb.precision.unwrap() - 0.0).abs() < 1e-9);
        let (t, p) = (
            class_index(LinkCause::WidebandNoise),
            class_index(LinkCause::None),
        );
        assert!((e.confusion_s[t][p] - 2.0).abs() < 1e-9);
    }
}
