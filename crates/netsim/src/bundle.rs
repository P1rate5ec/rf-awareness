//! Delay-tolerant store-and-forward model in the style of Bundle Protocol version 7
//! (RFC 9171) over a contact plan, with earliest-arrival routing modelled on CCSDS
//! 734.3-B-1 Schedule-Aware Bundle Routing. See `MODELS.md` for the simplifications.

use std::cmp::Reverse;
use std::collections::{BTreeMap, BinaryHeap};

use serde::{Deserialize, Serialize};

use crate::link::{Micros, s_to_us, us_to_s};
use crate::output::{Event, EventLog, Sample, push_if_changed};
use crate::rng::SplitMix64;

/// Errors of the bundle model.
#[derive(Debug, thiserror::Error, PartialEq, Eq)]
pub enum BundleError {
    /// A contact or bundle names a node that is not in `nodes`.
    #[error("unknown node id `{0}`")]
    UnknownNode(String),
    /// Two nodes share an id.
    #[error("duplicate node id `{0}`")]
    DuplicateNode(String),
    /// A contact has a non-positive rate, a negative delay or ends before it starts.
    #[error("contact {0} is not valid (needs end > start, rate > 0, delay >= 0, loss in [0,1))")]
    BadContact(usize),
    /// A bundle has zero size or a non-positive lifetime.
    #[error("bundle `{0}` is not valid (needs size > 0 and lifetime > 0)")]
    BadBundle(String),
}

/// A node that stores and forwards bundles.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct BundleNode {
    /// Node id, unique in the scenario.
    pub id: String,
    /// Storage for bundles waiting to be sent, bytes.
    pub storage_bytes: u64,
}

/// One scheduled one-way transmission opportunity.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Contact {
    /// Sending node id.
    pub from: String,
    /// Receiving node id.
    pub to: String,
    /// Contact start at the sender, s.
    pub start_s: f64,
    /// Contact end at the sender, s. A bundle must finish transmission by then.
    pub end_s: f64,
    /// Transmit rate, bit/s.
    pub rate_bps: f64,
    /// One-way light time, s.
    pub owlt_s: f64,
    /// Probability that one convergence-layer segment is lost, 0 to below 1.
    #[serde(default)]
    pub segment_loss_prob: f64,
}

/// A bundle to send.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BundleSpec {
    /// Bundle id, for the result.
    pub id: String,
    /// Source node id.
    pub src: String,
    /// Destination node id.
    pub dst: String,
    /// Creation time, s.
    pub created_s: f64,
    /// Size on the wire, bytes.
    pub size_bytes: u64,
    /// Lifetime from creation, s. The bundle is deleted when it runs out.
    pub lifetime_s: f64,
}

/// Per-hop convergence layer.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ConvergenceLayer {
    /// LTP-like reliable hop: lost segments are sent again within the contact. Modelled
    /// as an efficiency factor: effective rate = `rate_bps * (1 - segment_loss_prob)`.
    /// The bundle always arrives if it fits in the contact.
    Reliable,
    /// Unreliable hop: a bundle of `n` segments arrives with probability
    /// `(1 - segment_loss_prob)^n` (seeded draw) and is otherwise lost for good.
    Unreliable,
}

/// Scenario for [`run_bundle_scenario`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BundleScenario {
    /// Label copied into the result.
    pub name: String,
    /// Seed for the loss draws of the unreliable convergence layer.
    pub seed: u64,
    /// Nodes.
    pub nodes: Vec<BundleNode>,
    /// Contact plan.
    pub contacts: Vec<Contact>,
    /// Bundles to send.
    pub bundles: Vec<BundleSpec>,
    /// Per-hop reliability model.
    pub convergence_layer: ConvergenceLayer,
    /// Convergence-layer segment size, bytes (LTP segment), used for the loss model.
    pub segment_bytes: u64,
}

/// What happened to a bundle.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum BundleOutcome {
    /// Reached its destination.
    Delivered,
    /// Lifetime ran out while stored at a node with no usable route.
    Expired,
    /// Refused because the receiving (or source) node's storage was full.
    DroppedStorageFull,
    /// Lost on an unreliable hop.
    LostOnLink,
}

/// Fate of one bundle.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BundleFate {
    /// Bundle id.
    pub id: String,
    /// Outcome.
    pub outcome: BundleOutcome,
    /// Time of delivery, expiry or drop, s.
    pub t_s: f64,
    /// Delivery time minus creation time, s (delivered bundles only).
    pub latency_s: Option<f64>,
    /// Nodes visited, source first.
    pub path: Vec<String>,
}

/// Storage occupancy of one node over time.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NodeStorage {
    /// Node id.
    pub node: String,
    /// Stored bytes after each change (unit: bytes).
    pub series: Vec<Sample>,
    /// Largest value in the series, bytes.
    pub peak_bytes: u64,
}

/// Result of [`run_bundle_scenario`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BundleResult {
    /// Scenario name.
    pub name: String,
    /// One entry per bundle, in scenario order.
    pub bundles: Vec<BundleFate>,
    /// Delivered bundles divided by all bundles (0 when there are none).
    pub delivery_ratio: f64,
    /// Cumulative payload bytes delivered to destinations (unit: bytes).
    pub delivered: Vec<Sample>,
    /// Storage occupancy per node, in scenario node order.
    pub storage: Vec<NodeStorage>,
    /// Event log in time order.
    pub events: Vec<Event>,
    /// Time of the last event, s.
    pub end_time_s: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum Ev {
    /// Bundle `b` appears at node `n` (created there or received).
    Arrive { b: usize, n: usize },
    /// Bundle `b` finished transmission from node `n`: storage is released.
    TxDone { b: usize, n: usize },
    /// Bundle `b` runs out of lifetime while stored at node `n`.
    Expire { b: usize, n: usize },
}

struct C {
    from: usize,
    to: usize,
    start: Micros,
    end: Micros,
    owlt: Micros,
    /// Rate after the convergence-layer efficiency factor, bit/s.
    eff_rate: f64,
    loss: f64,
    /// Time until which earlier bundles occupy this contact.
    busy_until: Micros,
}

/// Time to send `bytes` at `rate` bit/s, microseconds, rounded up.
fn tx_time(bytes: u64, rate: f64) -> Micros {
    ((bytes * 8) as f64 * 1e6 / rate).ceil() as Micros
}

/// Earliest-arrival route search (Dijkstra over contacts). Returns the first contact to
/// use and the projected arrival time at `dst`, or `None` when no chain of contacts
/// gets the bundle there by `deadline`.
fn route(
    contacts: &[C],
    n_nodes: usize,
    at: usize,
    now: Micros,
    dst: usize,
    size: u64,
    deadline: Micros,
) -> Option<(usize, Micros)> {
    let mut best: Vec<Option<Micros>> = vec![None; n_nodes];
    let mut first: Vec<Option<usize>> = vec![None; n_nodes];
    let mut done = vec![false; n_nodes];
    best[at] = Some(now);
    loop {
        // Unvisited node with the earliest arrival; lowest index wins ties.
        let mut cur: Option<(Micros, usize)> = None;
        for n in 0..n_nodes {
            if let (false, Some(t)) = (done[n], best[n])
                && cur.is_none_or(|(bt, _)| t < bt)
            {
                cur = Some((t, n));
            }
        }
        let (t, u) = cur?;
        if u == dst {
            return first[u].map(|c| (c, t));
        }
        done[u] = true;
        for (ci, c) in contacts.iter().enumerate() {
            if c.from != u || done[c.to] {
                continue;
            }
            let start = t.max(c.start).max(c.busy_until);
            let end = start + tx_time(size, c.eff_rate);
            if end > c.end {
                continue;
            }
            let arrive = end + c.owlt;
            if arrive > deadline {
                continue;
            }
            if best[c.to].is_none_or(|b| arrive < b) {
                best[c.to] = Some(arrive);
                first[c.to] = Some(if u == at { ci } else { first[u].unwrap_or(ci) });
            }
        }
    }
}

/// Run the store-and-forward simulation. Deterministic for a given scenario.
///
/// # Errors
/// [`BundleError`] when the scenario refers to unknown nodes or has invalid values.
#[allow(clippy::too_many_lines)]
pub fn run_bundle_scenario(scn: &BundleScenario) -> Result<BundleResult, BundleError> {
    let mut index: BTreeMap<&str, usize> = BTreeMap::new();
    for (i, n) in scn.nodes.iter().enumerate() {
        if index.insert(n.id.as_str(), i).is_some() {
            return Err(BundleError::DuplicateNode(n.id.clone()));
        }
    }
    let node = |id: &str| {
        index
            .get(id)
            .copied()
            .ok_or_else(|| BundleError::UnknownNode(id.to_owned()))
    };
    let reliable = scn.convergence_layer == ConvergenceLayer::Reliable;
    let mut contacts = Vec::with_capacity(scn.contacts.len());
    for (i, c) in scn.contacts.iter().enumerate() {
        let ok = c.end_s > c.start_s
            && c.start_s >= 0.0
            && c.rate_bps > 0.0
            && c.rate_bps.is_finite()
            && c.owlt_s >= 0.0
            && (0.0..1.0).contains(&c.segment_loss_prob);
        if !ok {
            return Err(BundleError::BadContact(i));
        }
        contacts.push(C {
            from: node(&c.from)?,
            to: node(&c.to)?,
            start: s_to_us(c.start_s),
            end: s_to_us(c.end_s),
            owlt: s_to_us(c.owlt_s),
            eff_rate: if reliable {
                c.rate_bps * (1.0 - c.segment_loss_prob)
            } else {
                c.rate_bps
            },
            loss: c.segment_loss_prob,
            busy_until: 0,
        });
    }
    let n_nodes = scn.nodes.len();
    let seg = scn.segment_bytes.max(1);
    let mut rng = SplitMix64::new(scn.seed);
    let mut log = EventLog::new(usize::MAX);
    let mut heap: BinaryHeap<Reverse<(Micros, u64, Ev)>> = BinaryHeap::new();
    let mut seq = 0u64;
    let mut push = |heap: &mut BinaryHeap<_>, t: Micros, ev: Ev| {
        seq += 1;
        heap.push(Reverse((t, seq, ev)));
    };

    struct B {
        dst: usize,
        created: Micros,
        expires: Micros,
        size: u64,
        fate: Option<(BundleOutcome, Micros)>,
        path: Vec<usize>,
    }
    let mut bundles = Vec::with_capacity(scn.bundles.len());
    for (i, b) in scn.bundles.iter().enumerate() {
        let ok = b.size_bytes > 0
            && b.lifetime_s > 0.0
            && b.lifetime_s.is_finite()
            && b.created_s >= 0.0
            && b.created_s.is_finite();
        if !ok {
            return Err(BundleError::BadBundle(b.id.clone()));
        }
        let src = node(&b.src)?;
        let created = s_to_us(b.created_s);
        bundles.push(B {
            dst: node(&b.dst)?,
            created,
            expires: created + s_to_us(b.lifetime_s),
            size: b.size_bytes,
            fate: None,
            path: Vec::new(),
        });
        push(&mut heap, created, Ev::Arrive { b: i, n: src });
    }

    let mut used = vec![0u64; n_nodes];
    let mut storage: Vec<Vec<Sample>> = vec![
        vec![Sample {
            t_s: 0.0,
            value: 0.0
        }];
        n_nodes
    ];
    let mut delivered_bytes = 0u64;
    let mut delivered = vec![Sample {
        t_s: 0.0,
        value: 0.0,
    }];
    let mut end_time: Micros = 0;
    let name = |n: usize| scn.nodes[n].id.as_str();

    while let Some(Reverse((t, _, ev))) = heap.pop() {
        end_time = end_time.max(t);
        match ev {
            Ev::TxDone { b, n } => {
                used[n] = used[n].saturating_sub(bundles[b].size);
                push_if_changed(&mut storage[n], t, used[n] as f64);
            }
            Ev::Expire { b, n } => {
                if bundles[b].fate.is_none() {
                    bundles[b].fate = Some((BundleOutcome::Expired, t));
                    used[n] = used[n].saturating_sub(bundles[b].size);
                    push_if_changed(&mut storage[n], t, used[n] as f64);
                    log.push(
                        t,
                        "expired",
                        format!("bundle {} expired at {}", scn.bundles[b].id, name(n)),
                    );
                }
            }
            Ev::Arrive { b, n } => {
                let id = scn.bundles[b].id.as_str();
                let (size, dst, expires) = (bundles[b].size, bundles[b].dst, bundles[b].expires);
                bundles[b].path.push(n);
                if n == dst {
                    bundles[b].fate = Some((BundleOutcome::Delivered, t));
                    delivered_bytes += size;
                    push_if_changed(&mut delivered, t, delivered_bytes as f64);
                    log.push(
                        t,
                        "delivered",
                        format!(
                            "bundle {id} delivered to {} after {:.3} s",
                            name(n),
                            us_to_s(t - bundles[b].created)
                        ),
                    );
                    continue;
                }
                if used[n] + size > scn.nodes[n].storage_bytes {
                    bundles[b].fate = Some((BundleOutcome::DroppedStorageFull, t));
                    log.push(
                        t,
                        "storage_full",
                        format!("bundle {id} dropped at {}: storage full", name(n)),
                    );
                    continue;
                }
                used[n] += size;
                push_if_changed(&mut storage[n], t, used[n] as f64);
                let Some((ci, eta)) = route(&contacts, n_nodes, n, t, dst, size, expires) else {
                    log.push(
                        t,
                        "no_route",
                        format!(
                            "bundle {id} stored at {}: no route arrives before it expires",
                            name(n)
                        ),
                    );
                    push(&mut heap, expires, Ev::Expire { b, n });
                    continue;
                };
                let c = &mut contacts[ci];
                let start = t.max(c.start).max(c.busy_until);
                let end = start + tx_time(size, c.eff_rate);
                c.busy_until = end;
                let (to, owlt, loss) = (c.to, c.owlt, c.loss);
                log.push(
                    t,
                    "queued",
                    format!(
                        "bundle {id} at {}: next hop {}, send {:.3} to {:.3} s, projected delivery {:.3} s",
                        name(n),
                        name(to),
                        us_to_s(start),
                        us_to_s(end),
                        us_to_s(eta)
                    ),
                );
                push(&mut heap, end, Ev::TxDone { b, n });
                // Always draw, so the stream does not depend on the layer in use.
                let u = rng.next_f64();
                let segments = size.div_ceil(seg);
                let lost = !reliable && u >= (1.0 - loss).powf(segments as f64);
                if lost {
                    bundles[b].fate = Some((BundleOutcome::LostOnLink, end));
                    log.push(
                        end,
                        "lost",
                        format!("bundle {id} lost between {} and {}", name(n), name(to)),
                    );
                } else {
                    push(&mut heap, end + owlt, Ev::Arrive { b, n: to });
                }
            }
        }
    }

    let fates: Vec<BundleFate> = bundles
        .iter()
        .zip(&scn.bundles)
        .map(|(b, spec)| {
            let (outcome, t) = b.fate.unwrap_or((BundleOutcome::Expired, b.expires));
            BundleFate {
                id: spec.id.clone(),
                outcome,
                t_s: us_to_s(t),
                latency_s: (outcome == BundleOutcome::Delivered).then(|| us_to_s(t - b.created)),
                path: b.path.iter().map(|&n| name(n).to_owned()).collect(),
            }
        })
        .collect();
    let n_delivered = fates
        .iter()
        .filter(|f| f.outcome == BundleOutcome::Delivered)
        .count();
    let delivery_ratio = if fates.is_empty() {
        0.0
    } else {
        n_delivered as f64 / fates.len() as f64
    };
    let (events, _) = log.finish();
    Ok(BundleResult {
        name: scn.name.clone(),
        bundles: fates,
        delivery_ratio,
        delivered,
        storage: storage
            .into_iter()
            .enumerate()
            .map(|(n, series)| NodeStorage {
                node: name(n).to_owned(),
                peak_bytes: series.iter().fold(0.0f64, |m, s| m.max(s.value)) as u64,
                series,
            })
            .collect(),
        events,
        end_time_s: us_to_s(end_time),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn node(id: &str, storage_bytes: u64) -> BundleNode {
        BundleNode {
            id: id.to_owned(),
            storage_bytes,
        }
    }

    fn contact(
        from: &str,
        to: &str,
        start_s: f64,
        end_s: f64,
        rate_bps: f64,
        owlt_s: f64,
    ) -> Contact {
        Contact {
            from: from.to_owned(),
            to: to.to_owned(),
            start_s,
            end_s,
            rate_bps,
            owlt_s,
            segment_loss_prob: 0.0,
        }
    }

    fn bundle(
        id: &str,
        src: &str,
        dst: &str,
        created_s: f64,
        size_bytes: u64,
        lifetime_s: f64,
    ) -> BundleSpec {
        BundleSpec {
            id: id.to_owned(),
            src: src.to_owned(),
            dst: dst.to_owned(),
            created_s,
            size_bytes,
            lifetime_s,
        }
    }

    fn scenario(
        nodes: Vec<BundleNode>,
        contacts: Vec<Contact>,
        bundles: Vec<BundleSpec>,
    ) -> BundleScenario {
        BundleScenario {
            name: "t".to_owned(),
            seed: 1,
            nodes,
            contacts,
            bundles,
            convergence_layer: ConvergenceLayer::Reliable,
            segment_bytes: 1000,
        }
    }

    #[test]
    fn picks_the_earliest_arrival_not_the_fewest_hops() {
        // Direct contact a->c opens at 1000 s. Relay a->b at 10 s, b->c at 100 s.
        // 1000 bytes at 8000 bit/s is exactly 1 s per hop.
        let scn = scenario(
            vec![node("a", 10_000), node("b", 10_000), node("c", 10_000)],
            vec![
                contact("a", "c", 1000.0, 2000.0, 8000.0, 5.0),
                contact("a", "b", 10.0, 20.0, 8000.0, 2.0),
                contact("b", "c", 100.0, 200.0, 8000.0, 3.0),
            ],
            vec![bundle("x", "a", "c", 0.0, 1000, 5000.0)],
        );
        let r = run_bundle_scenario(&scn).unwrap();
        let f = &r.bundles[0];
        assert_eq!(f.outcome, BundleOutcome::Delivered);
        assert_eq!(f.path, ["a", "b", "c"]);
        // a: send 10..11, arrive b 13; b: send 100..101, arrive c 104.
        assert!((f.t_s - 104.0).abs() < 1e-9, "{}", f.t_s);
        // If the relay's second hop is too late for the lifetime, nothing is delivered
        // by it; with a lifetime that only the relay meets, the direct contact is unused.
        let mut scn2 = scn.clone();
        scn2.contacts[2].start_s = 3000.0;
        scn2.contacts[2].end_s = 3100.0;
        let r = run_bundle_scenario(&scn2).unwrap();
        assert_eq!(r.bundles[0].path, ["a", "c"]);
        assert!((r.bundles[0].t_s - 1006.0).abs() < 1e-9);
    }

    #[test]
    fn contact_volume_spills_into_the_next_contact() {
        // Contact of 2.5 s at 8000 bit/s carries two 1000-byte bundles, not three.
        let scn = scenario(
            vec![node("a", 10_000), node("b", 10_000)],
            vec![
                contact("a", "b", 0.0, 2.5, 8000.0, 1.0),
                contact("a", "b", 50.0, 60.0, 8000.0, 1.0),
            ],
            (0..3)
                .map(|i| bundle(&format!("x{i}"), "a", "b", 0.0, 1000, 500.0))
                .collect(),
        );
        let r = run_bundle_scenario(&scn).unwrap();
        let t: Vec<f64> = r.bundles.iter().map(|b| b.t_s).collect();
        assert!(
            (t[0] - 2.0).abs() < 1e-9 && (t[1] - 3.0).abs() < 1e-9,
            "{t:?}"
        );
        assert!((t[2] - 52.0).abs() < 1e-9, "{t:?}");
        assert!((r.delivery_ratio - 1.0).abs() < 1e-12);
        // Source storage: 3000 at t=0, then released as each transmission ends.
        assert_eq!(r.storage[0].peak_bytes, 3000);
        assert!((r.storage[0].series.last().unwrap().value).abs() < 1e-9);
    }

    #[test]
    fn lifetime_expiry_and_storage_limit() {
        let scn = scenario(
            vec![node("a", 1500), node("b", 10_000)],
            vec![contact("a", "b", 100.0, 200.0, 8000.0, 1.0)],
            vec![
                // Expires at 50 s, before the contact opens.
                bundle("short", "a", "b", 0.0, 1000, 50.0),
                // Does not fit beside `short` in 1500 bytes of storage.
                bundle("nofit", "a", "b", 10.0, 1000, 500.0),
                // Created after `short` expired: fits and is delivered at 102 s.
                bundle("ok", "a", "b", 60.0, 1000, 500.0),
            ],
        );
        let r = run_bundle_scenario(&scn).unwrap();
        assert_eq!(r.bundles[0].outcome, BundleOutcome::Expired);
        assert!((r.bundles[0].t_s - 50.0).abs() < 1e-9);
        assert_eq!(r.bundles[1].outcome, BundleOutcome::DroppedStorageFull);
        assert_eq!(r.bundles[2].outcome, BundleOutcome::Delivered);
        assert!((r.bundles[2].t_s - 102.0).abs() < 1e-9);
        assert!((r.delivery_ratio - 1.0 / 3.0).abs() < 1e-12);
        assert!(r.events.iter().any(|e| e.kind == "no_route"));
        assert!(r.events.windows(2).all(|w| w[0].t_s <= w[1].t_s));
    }

    #[test]
    fn reliable_layer_trades_rate_for_delivery_unreliable_loses_bundles() {
        let mut c = contact("a", "b", 0.0, 1e6, 8000.0, 0.0);
        c.segment_loss_prob = 0.2;
        let mut scn = scenario(
            vec![node("a", 10_000_000), node("b", 0)],
            vec![c],
            (0..2000)
                .map(|i| bundle(&format!("x{i}"), "a", "b", 0.0, 2000, 1e6))
                .collect(),
        );
        // Reliable: all arrive; each 2000-byte bundle takes 2 s / (1 - 0.2) = 2.5 s.
        let r = run_bundle_scenario(&scn).unwrap();
        assert!((r.delivery_ratio - 1.0).abs() < 1e-12);
        assert!((r.bundles[0].t_s - 2.5).abs() < 1e-9);
        assert!((r.end_time_s - 5000.0).abs() < 1e-6);
        // Unreliable: two 1000-byte segments must both survive: 0.8^2 = 0.64.
        scn.convergence_layer = ConvergenceLayer::Unreliable;
        let r = run_bundle_scenario(&scn).unwrap();
        // Binomial standard deviation for n = 2000 is 0.0107; allow 4 sigma.
        assert!(
            (r.delivery_ratio - 0.64).abs() < 0.043,
            "{}",
            r.delivery_ratio
        );
        assert!(
            r.bundles
                .iter()
                .any(|b| b.outcome == BundleOutcome::LostOnLink)
        );
    }

    #[test]
    fn bad_input_is_an_error() {
        let ok = scenario(
            vec![node("a", 1), node("b", 1)],
            vec![contact("a", "b", 0.0, 1.0, 1.0, 0.0)],
            vec![bundle("x", "a", "b", 0.0, 1, 1.0)],
        );
        assert!(run_bundle_scenario(&ok).is_ok());
        let mut s = ok.clone();
        s.contacts[0].to = "zz".to_owned();
        assert!(matches!(run_bundle_scenario(&s), Err(BundleError::UnknownNode(n)) if n == "zz"));
        let mut s = ok.clone();
        s.contacts[0].end_s = 0.0;
        assert!(matches!(
            run_bundle_scenario(&s),
            Err(BundleError::BadContact(0))
        ));
        let mut s = ok.clone();
        s.bundles[0].size_bytes = 0;
        assert!(matches!(
            run_bundle_scenario(&s),
            Err(BundleError::BadBundle(_))
        ));
        let mut s = ok;
        s.nodes.push(node("a", 1));
        assert!(matches!(
            run_bundle_scenario(&s),
            Err(BundleError::DuplicateNode(_))
        ));
    }
}
