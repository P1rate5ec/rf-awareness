//! Ready-made scenarios and comparisons: LAN, loss sweep against the Mathis formula,
//! GEO hop, Earth-Mars link, and the same payload as bundles over a contact plan.

use serde::{Deserialize, Serialize};

use crate::bundle::{
    BundleError, BundleNode, BundleResult, BundleScenario, BundleSpec, Contact, ConvergenceLayer,
    run_bundle_scenario,
};
use crate::link::{LinkParams, LinkProfile};
use crate::tcp::{
    CongestionControl, IP_TCP_HEADER_BYTES, TcpResult, TcpScenario, TcpTunables, run_tcp_transfer,
};

/// Mathis et al. (1997) steady-state TCP throughput, bit/s:
/// `(MSS / RTT) * C / sqrt(p)` with `C = sqrt(3/2)` (Reno-style halving, periodic loss,
/// an ACK for every segment). Valid for small `p` where timeouts are rare.
#[must_use]
pub fn mathis_throughput_bps(mss_bytes: f64, rtt_s: f64, loss_prob: f64) -> f64 {
    if rtt_s <= 0.0 || loss_prob <= 0.0 {
        return f64::INFINITY;
    }
    mss_bytes * 8.0 / rtt_s * 1.5f64.sqrt() / loss_prob.sqrt()
}

/// (a) Clean LAN-like link: 100 Mbit/s, 0.5 ms each way, no loss, and a queue larger
/// than the sender's window so the queue never overflows. 10 MB payload.
#[must_use]
pub fn scenario_clean_lan(seed: u64) -> TcpScenario {
    TcpScenario {
        name: "TCP over a clean LAN link".to_owned(),
        seed,
        payload_bytes: 10_000_000,
        link: LinkProfile::Constant(LinkParams {
            delay_s: 0.0005,
            rate_bps: 100e6,
            queue_bytes: 1_000_000,
            ..LinkParams::default()
        }),
        max_sim_time_s: 60.0,
        sample_interval_s: 0.02,
        ..TcpScenario::default()
    }
}

/// (c) GEO satellite hop: 250 ms each way, 10 Mbit/s, no loss. 2 MB payload.
#[must_use]
pub fn scenario_geo_hop(seed: u64) -> TcpScenario {
    TcpScenario {
        name: "TCP over a GEO hop".to_owned(),
        seed,
        payload_bytes: 2_000_000,
        link: LinkProfile::Constant(LinkParams {
            delay_s: 0.25,
            rate_bps: 10e6,
            queue_bytes: 1_000_000,
            ..LinkParams::default()
        }),
        max_sim_time_s: 300.0,
        sample_interval_s: 0.05,
        ..TcpScenario::default()
    }
}

/// (d) Earth-Mars link: one-way light time `owlt_s` (182 s to 1342 s over a synodic
/// period), 1 Mbit/s, no loss. 100 kB payload, run for at most 4 hours of simulated
/// time. `timeout_s` is the TCP user timeout (`None` = retry for ever, the `smoltcp`
/// default).
#[must_use]
pub fn scenario_earth_mars(owlt_s: f64, timeout_s: Option<f64>, seed: u64) -> TcpScenario {
    TcpScenario {
        name: "TCP over an Earth-Mars link".to_owned(),
        seed,
        payload_bytes: 100_000,
        link: LinkProfile::Constant(LinkParams {
            delay_s: owlt_s,
            rate_bps: 1e6,
            ..LinkParams::default()
        }),
        tunables: TcpTunables {
            timeout_s,
            ..TcpTunables::default()
        },
        max_sim_time_s: 4.0 * 3600.0,
        sample_interval_s: 10.0,
        ..TcpScenario::default()
    }
}

/// One point of [`loss_sweep`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LossPoint {
    /// Frame loss probability on the data direction.
    pub loss_prob: f64,
    /// Measured goodput, bit/s.
    pub goodput_bps: f64,
    /// Mathis formula for the same MSS, RTT and loss, bit/s.
    pub mathis_bps: f64,
    /// `goodput_bps / mathis_bps`.
    pub ratio_to_mathis: f64,
    /// Retransmitted data segments.
    pub retransmitted_segments: u64,
    /// Transfer completed.
    pub completed: bool,
}

/// (b) Goodput against loss rate, with the Mathis formula beside it.
///
/// Link: 25 ms each way (RTT 50 ms), 100 Mbit/s so the rate is not the limit, loss on
/// the data direction only, lossless ACK path. Sender: Reno, no delayed ACK (the
/// assumptions of the Mathis model). The payload grows as loss falls so that each point
/// sees about 60 loss events.
#[must_use]
pub fn loss_sweep(loss_probs: &[f64], seed: u64) -> Vec<LossPoint> {
    let delay_s = 0.025;
    let mtu = 1500usize;
    let mss = (mtu - IP_TCP_HEADER_BYTES) as f64;
    loss_probs
        .iter()
        .map(|&p| {
            let base = LinkParams {
                delay_s,
                rate_bps: 100e6,
                queue_bytes: 2_000_000,
                mtu,
                ..LinkParams::default()
            };
            let packets = if p > 0.0 {
                (60.0 / p).clamp(500.0, 40_000.0)
            } else {
                5000.0
            };
            let scn = TcpScenario {
                name: format!("TCP at {:.2} % loss", p * 100.0),
                seed,
                payload_bytes: (packets * mss) as u64,
                link: LinkProfile::Constant(LinkParams {
                    loss_prob: p,
                    ..base
                }),
                reverse_link: Some(LinkProfile::Constant(base)),
                tunables: TcpTunables {
                    congestion: CongestionControl::Reno,
                    ack_delay_s: None,
                    ..TcpTunables::default()
                },
                max_sim_time_s: 24.0 * 3600.0,
                sample_interval_s: 1.0,
                max_events: 0,
            };
            let r = run_tcp_transfer(&scn);
            let mathis_bps = mathis_throughput_bps(mss, 2.0 * delay_s, p);
            LossPoint {
                loss_prob: p,
                goodput_bps: r.goodput_bps,
                mathis_bps,
                ratio_to_mathis: r.goodput_bps / mathis_bps,
                retransmitted_segments: r.retransmitted_segments,
                completed: r.completed,
            }
        })
        .collect()
}

/// (e) The payload as bundles from `earth` through a relay `orbiter` to `lander`, over
/// a contact plan with an outage on the long hop.
///
/// Contact plan (times in s): `earth -> orbiter` 0 to 600 and 4200 to 6000 at
/// `rate_bps`, light time `owlt_s` (the gap from 600 to 4200 is the outage);
/// `orbiter -> lander` passes 900 to 1500 and 5400 to 6000 at 2 Mbit/s, light time
/// 0.01 s. Half of the bundles are created at 0, half at 700 (inside the outage), each
/// `bundle_bytes` long with a lifetime of 6 hours. The long hop loses 5 % of its LTP
/// segments; the reliable convergence layer repairs that at the cost of rate.
#[must_use]
pub fn scenario_bundles_over_outage(
    payload_bytes: u64,
    bundle_bytes: u64,
    owlt_s: f64,
    rate_bps: f64,
    seed: u64,
) -> BundleScenario {
    let bundle_bytes = bundle_bytes.max(1);
    let n = payload_bytes.div_ceil(bundle_bytes);
    let node = |id: &str, storage_bytes: u64| BundleNode {
        id: id.to_owned(),
        storage_bytes,
    };
    let contact = |from: &str, to: &str, start_s, end_s, rate_bps, owlt_s, loss| Contact {
        from: from.to_owned(),
        to: to.to_owned(),
        start_s,
        end_s,
        rate_bps,
        owlt_s,
        segment_loss_prob: loss,
    };
    BundleScenario {
        name: "Bundles over an Earth-Mars contact plan with an outage".to_owned(),
        seed,
        nodes: vec![
            node("earth", payload_bytes.saturating_mul(2)),
            node("orbiter", payload_bytes.saturating_mul(2)),
            node("lander", payload_bytes.saturating_mul(2)),
        ],
        contacts: vec![
            contact("earth", "orbiter", 0.0, 600.0, rate_bps, owlt_s, 0.05),
            contact("earth", "orbiter", 4200.0, 6000.0, rate_bps, owlt_s, 0.05),
            contact("orbiter", "lander", 900.0, 1500.0, 2e6, 0.01, 0.0),
            contact("orbiter", "lander", 5400.0, 6000.0, 2e6, 0.01, 0.0),
        ],
        bundles: (0..n)
            .map(|i| BundleSpec {
                id: format!("b{i}"),
                src: "earth".to_owned(),
                dst: "lander".to_owned(),
                created_s: if i < n.div_ceil(2) { 0.0 } else { 700.0 },
                size_bytes: bundle_bytes.min(payload_bytes - i * bundle_bytes),
                lifetime_s: 6.0 * 3600.0,
            })
            .collect(),
        convergence_layer: ConvergenceLayer::Reliable,
        segment_bytes: 1400,
    }
}

/// TCP and bundles side by side on the same deep-space link.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DeepSpaceComparison {
    /// One-way light time used, s.
    pub owlt_s: f64,
    /// Real TCP, `smoltcp` defaults (no user timeout).
    pub tcp_default: TcpResult,
    /// Real TCP with a 60 s user timeout (a common application setting).
    pub tcp_timeout_60s: TcpResult,
    /// Same payload as bundles over the contact plan with an outage.
    pub bundles: BundleResult,
}

/// (d) and (e) together: 100 kB over a link with one-way light time `owlt_s`, as TCP
/// (with and without a user timeout) and as ten 10 kB bundles.
///
/// # Errors
/// [`BundleError`] cannot occur for the built-in plan unless `owlt_s` is negative.
pub fn compare_deep_space(owlt_s: f64, seed: u64) -> Result<DeepSpaceComparison, BundleError> {
    let tcp_default = run_tcp_transfer(&scenario_earth_mars(owlt_s, None, seed));
    let tcp_timeout_60s = run_tcp_transfer(&scenario_earth_mars(owlt_s, Some(60.0), seed));
    let bundles = run_bundle_scenario(&scenario_bundles_over_outage(
        100_000, 10_000, owlt_s, 1e6, seed,
    ))?;
    Ok(DeepSpaceComparison {
        owlt_s,
        tcp_default,
        tcp_timeout_60s,
        bundles,
    })
}
