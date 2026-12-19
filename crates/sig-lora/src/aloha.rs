//! A small pure-ALOHA LoRa network simulation at one gateway.
//!
//! Each node sends packets as a Poisson process, on a random channel, without
//! listening first and without acknowledgements or retries. The gateway is assumed to
//! have a demodulator for every packet (no demodulator-path limit) and to hear only
//! uplinks (no downlink blocking). Losses come from collisions (see
//! [`crate::collision`]) and, optionally, from thermal noise through the packet error
//! model. A regional duty-cycle limit is a parameter: after a packet of duration `T` a
//! node may not start another before `T / duty_cycle` has passed since that packet's
//! start (the usual LoRaWAN per-sub-band back-off); packets that fall in the back-off
//! are dropped and counted.
//!
//! The analytic reference is pure ALOHA with equal-length packets and no capture:
//! success probability `exp(-2 G)` with `G` the offered load in packet durations per
//! channel (Abramson 1970; Kleinrock, "Queueing Systems" vol. 2).

use crate::collision::{CollisionRule, Reception, survives};
use crate::link::noise_floor_dbm;
use crate::per::packet_error_rate;
use crate::{CodingRate, HeaderMode, LdroMode, LoraError, LoraParams, SplitMix64};
use serde::{Deserialize, Serialize};

/// One node of the network.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct AlohaNode {
    /// Spreading factor the node uses.
    pub sf: u8,
    /// Power of this node's packets at the gateway, dBm (from the caller's path model).
    pub rx_power_dbm: f64,
}

/// Simulation settings.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AlohaConfig {
    /// The nodes with their SF allocation and received power.
    pub nodes: Vec<AlohaNode>,
    /// Mean time between packet attempts of one node, s (Poisson traffic).
    pub mean_interval_s: f64,
    /// Payload length, bytes.
    pub payload_len: usize,
    /// Bandwidth, Hz.
    pub bandwidth_hz: f64,
    /// Coding rate.
    pub coding_rate: CodingRate,
    /// Preamble length, symbols.
    pub preamble_symbols: u16,
    /// Number of channels; each packet picks one uniformly at random.
    pub channels: u32,
    /// Regional duty-cycle limit as a fraction (0.01 for 1 %), or `None`.
    pub duty_cycle: Option<f64>,
    /// Simulated duration, s.
    pub duration_s: f64,
    /// Collision rule.
    pub rule: CollisionRule,
    /// Gateway noise figure, dB. `None` switches noise losses off.
    pub noise_figure_db: Option<f64>,
}

/// Per-node counters.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct NodeStats {
    /// Packets the node wanted to send.
    pub offered: u64,
    /// Packets put on air.
    pub sent: u64,
    /// Packets received by the gateway.
    pub delivered: u64,
    /// Total time on air, s.
    pub airtime_s: f64,
    /// Fraction of the run spent on air.
    pub duty_cycle_used: f64,
}

/// Result of a run.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AlohaResult {
    /// Packets the nodes wanted to send.
    pub offered: u64,
    /// Packets put on air.
    pub sent: u64,
    /// Packets received.
    pub delivered: u64,
    /// Packets lost to collisions.
    pub lost_collision: u64,
    /// Packets that survived collisions but were lost to noise.
    pub lost_noise: u64,
    /// Packets not sent because of the duty-cycle back-off.
    pub blocked_duty_cycle: u64,
    /// Packets not sent because the node was still sending the previous one.
    pub blocked_busy: u64,
    /// Delivered over sent.
    pub pdr: f64,
    /// Delivered over offered.
    pub delivery_of_offered: f64,
    /// Mean on-air load per channel in erlangs (sum of airtime / duration / channels).
    pub load_per_channel: f64,
    /// Counters per node, in the order of the configuration.
    pub per_node: Vec<NodeStats>,
}

/// Probability that a pure-ALOHA packet meets no other packet: `exp(-2 G)`.
#[must_use]
pub fn pure_aloha_success(load_g: f64) -> f64 {
    (-2.0 * load_g).exp()
}

/// Run the simulation. Same configuration and seed give the same result.
///
/// # Errors
/// When a parameter is out of range.
pub fn simulate_aloha(cfg: &AlohaConfig, rng: &mut SplitMix64) -> Result<AlohaResult, LoraError> {
    if !(cfg.mean_interval_s.is_finite() && cfg.mean_interval_s > 0.0) {
        return Err(LoraError::Parameter("mean_interval_s must be positive"));
    }
    if !(cfg.duration_s.is_finite() && cfg.duration_s > 0.0) {
        return Err(LoraError::Parameter("duration_s must be positive"));
    }
    if cfg.channels == 0 {
        return Err(LoraError::Parameter("channels must be at least 1"));
    }
    if let Some(dc) = cfg.duty_cycle
        && !(dc > 0.0 && dc <= 1.0)
    {
        return Err(LoraError::Parameter("duty_cycle must be in (0, 1]"));
    }

    struct Tx {
        node: usize,
        rx: Reception,
    }
    let mut per_node = Vec::with_capacity(cfg.nodes.len());
    let mut txs: Vec<Tx> = Vec::new();
    let mut blocked_duty_cycle = 0u64;
    let mut blocked_busy = 0u64;
    let mut max_airtime = 0.0f64;

    for (idx, node) in cfg.nodes.iter().enumerate() {
        let params = LoraParams {
            sf: node.sf,
            bandwidth_hz: cfg.bandwidth_hz,
            coding_rate: cfg.coding_rate,
            preamble_symbols: cfg.preamble_symbols,
            header: HeaderMode::Explicit,
            crc: true,
            ldro: LdroMode::Auto,
        };
        let air = params.airtime(cfg.payload_len)?;
        max_airtime = max_airtime.max(air.total_s);
        let mut stats = NodeStats {
            offered: 0,
            sent: 0,
            delivered: 0,
            airtime_s: 0.0,
            duty_cycle_used: 0.0,
        };
        let mut busy_until = f64::NEG_INFINITY;
        let mut allowed_from = f64::NEG_INFINITY;
        let mut t = rng.next_exp(cfg.mean_interval_s);
        while t < cfg.duration_s {
            stats.offered += 1;
            if t < busy_until {
                blocked_busy += 1;
            } else if t < allowed_from {
                blocked_duty_cycle += 1;
            } else {
                let channel = rng.next_below(cfg.channels);
                busy_until = t + air.total_s;
                if let Some(dc) = cfg.duty_cycle {
                    allowed_from = t + air.total_s / dc;
                }
                stats.sent += 1;
                stats.airtime_s += air.total_s;
                txs.push(Tx {
                    node: idx,
                    rx: Reception {
                        start_s: t,
                        airtime_s: air.total_s,
                        symbol_time_s: air.symbol_time_s,
                        preamble_symbols: cfg.preamble_symbols,
                        sf: node.sf,
                        rx_power_dbm: node.rx_power_dbm,
                        channel,
                    },
                });
            }
            t += rng.next_exp(cfg.mean_interval_s);
        }
        stats.duty_cycle_used = stats.airtime_s / cfg.duration_s;
        per_node.push(stats);
    }

    // Stable sort by start time, then node index, so the order is fully defined.
    txs.sort_by(|a, b| {
        a.rx.start_s
            .total_cmp(&b.rx.start_s)
            .then(a.node.cmp(&b.node))
    });

    let mut delivered = 0u64;
    let mut lost_collision = 0u64;
    let mut lost_noise = 0u64;
    let mut interferers: Vec<Reception> = Vec::new();
    for (i, tx) in txs.iter().enumerate() {
        interferers.clear();
        let earliest = tx.rx.start_s - max_airtime;
        for other in txs.iter().take(i).rev() {
            if other.rx.start_s < earliest {
                break;
            }
            interferers.push(other.rx);
        }
        let end = tx.rx.end_s();
        for other in txs.iter().skip(i + 1) {
            if other.rx.start_s >= end {
                break;
            }
            interferers.push(other.rx);
        }
        if !survives(&tx.rx, &interferers, cfg.rule)? {
            lost_collision += 1;
            continue;
        }
        if let Some(nf) = cfg.noise_figure_db {
            let snr = tx.rx.rx_power_dbm - noise_floor_dbm(cfg.bandwidth_hz, nf);
            let params = LoraParams {
                sf: tx.rx.sf,
                bandwidth_hz: cfg.bandwidth_hz,
                coding_rate: cfg.coding_rate,
                preamble_symbols: cfg.preamble_symbols,
                header: HeaderMode::Explicit,
                crc: true,
                ldro: LdroMode::Auto,
            };
            let per = packet_error_rate(&params, cfg.payload_len, snr)?;
            if rng.next_f64() < per {
                lost_noise += 1;
                continue;
            }
        }
        delivered += 1;
        if let Some(s) = per_node.get_mut(tx.node) {
            s.delivered += 1;
        }
    }

    let offered: u64 = per_node.iter().map(|s| s.offered).sum();
    let sent: u64 = per_node.iter().map(|s| s.sent).sum();
    let airtime: f64 = per_node.iter().map(|s| s.airtime_s).sum();
    let ratio = |a: u64, b: u64| if b == 0 { 0.0 } else { a as f64 / b as f64 };
    Ok(AlohaResult {
        offered,
        sent,
        delivered,
        lost_collision,
        lost_noise,
        blocked_duty_cycle,
        blocked_busy,
        pdr: ratio(delivered, sent),
        delivery_of_offered: ratio(delivered, offered),
        load_per_channel: airtime / cfg.duration_s / f64::from(cfg.channels),
        per_node,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::InterSfModel;

    fn base(n: usize, interval: f64) -> AlohaConfig {
        AlohaConfig {
            nodes: vec![
                AlohaNode {
                    sf: 7,
                    rx_power_dbm: -100.0
                };
                n
            ],
            mean_interval_s: interval,
            payload_len: 10,
            bandwidth_hz: 125e3,
            coding_rate: CodingRate::Cr4_5,
            preamble_symbols: 8,
            channels: 1,
            duty_cycle: None,
            duration_s: 20_000.0,
            rule: CollisionRule::Destructive,
            noise_figure_db: None,
        }
    }

    /// 100 nodes, SF7, 10 bytes (41.216 ms), one channel, one packet per node every
    /// 82.432 s on average: G = 100 * 0.041216 / 82.432 = 0.05, so exp(-2G) = 0.9048.
    /// Then G = 0.25 (0.6065). About 24 000 and 120 000 packets; tolerance 0.01.
    #[test]
    fn matches_pure_aloha_formula() {
        for (interval, g) in [(82.432, 0.05), (16.4864, 0.25)] {
            let cfg = base(100, interval);
            let r = simulate_aloha(&cfg, &mut SplitMix64::new(42)).unwrap();
            assert!(
                (r.load_per_channel - g).abs() < 0.01 * g + 0.002,
                "load {}",
                r.load_per_channel
            );
            let want = pure_aloha_success(r.load_per_channel);
            assert!(
                (r.pdr - want).abs() < 0.01,
                "G {g}: simulated {} analytic {want}",
                r.pdr
            );
            assert_eq!(r.sent, r.delivered + r.lost_collision + r.lost_noise);
            assert_eq!(r.offered, r.sent + r.blocked_busy + r.blocked_duty_cycle);
        }
    }

    #[test]
    fn deterministic_for_a_seed() {
        let cfg = base(50, 30.0);
        let a = simulate_aloha(&cfg, &mut SplitMix64::new(9)).unwrap();
        let b = simulate_aloha(&cfg, &mut SplitMix64::new(9)).unwrap();
        let c = simulate_aloha(&cfg, &mut SplitMix64::new(10)).unwrap();
        assert_eq!(
            serde_json::to_string(&a).unwrap(),
            serde_json::to_string(&b).unwrap()
        );
        assert_ne!(a, c);
    }

    /// Capture, the preamble rule, more channels and spreading the nodes over several
    /// SFs each improve on destructive single-channel ALOHA.
    #[test]
    fn capture_channels_and_sf_spread_help() {
        let mut cfg = base(100, 16.4864);
        // Unequal powers so that capture has something to work with.
        for (i, n) in cfg.nodes.iter_mut().enumerate() {
            n.rx_power_dbm = -90.0 - (i % 30) as f64;
        }
        let destructive = simulate_aloha(&cfg, &mut SplitMix64::new(1)).unwrap().pdr;
        cfg.rule = CollisionRule::realistic();
        let capture = simulate_aloha(&cfg, &mut SplitMix64::new(1)).unwrap().pdr;
        assert!(capture > destructive + 0.05, "{capture} vs {destructive}");
        cfg.channels = 8;
        let eight = simulate_aloha(&cfg, &mut SplitMix64::new(1)).unwrap().pdr;
        assert!(eight > capture);

        let mut flat = base(100, 16.4864);
        flat.rule = CollisionRule::Capture {
            inter_sf: InterSfModel::Orthogonal,
            lock_symbols: 0,
        };
        let one_sf = simulate_aloha(&flat, &mut SplitMix64::new(3)).unwrap().pdr;
        for (i, n) in flat.nodes.iter_mut().enumerate() {
            // Mostly SF7 with a few SF8: the same traffic over two orthogonal codes.
            n.sf = if i % 4 == 0 { 8 } else { 7 };
        }
        let two_sf = simulate_aloha(&flat, &mut SplitMix64::new(3)).unwrap();
        assert!(two_sf.pdr > one_sf, "{} vs {one_sf}", two_sf.pdr);
    }

    /// With a 1 % duty cycle no node exceeds 1 % airtime even when it wants to send
    /// far more, and blocked packets are counted.
    #[test]
    fn duty_cycle_limit_is_enforced() {
        let mut cfg = base(10, 1.0);
        cfg.duty_cycle = Some(0.01);
        cfg.duration_s = 5_000.0;
        let r = simulate_aloha(&cfg, &mut SplitMix64::new(5)).unwrap();
        assert!(r.blocked_duty_cycle > 0);
        for n in &r.per_node {
            assert!(n.duty_cycle_used <= 0.01 + 1e-4, "{}", n.duty_cycle_used);
            assert!(n.duty_cycle_used > 0.004);
            assert!((n.airtime_s - n.sent as f64 * 0.041_216).abs() < 1e-6);
        }
    }

    /// Noise: a node 5 dB under the SF7 sensitivity loses nearly everything; one 5 dB
    /// over loses nearly nothing.
    #[test]
    fn noise_losses() {
        let mut cfg = base(2, 50.0);
        cfg.noise_figure_db = Some(6.0);
        cfg.nodes[0].rx_power_dbm = -124.5 - 5.0;
        cfg.nodes[1].rx_power_dbm = -124.5 + 5.0;
        let r = simulate_aloha(&cfg, &mut SplitMix64::new(11)).unwrap();
        let weak = r.per_node[0];
        let strong = r.per_node[1];
        assert!((weak.delivered as f64) < 0.05 * weak.sent as f64);
        assert!((strong.delivered as f64) > 0.95 * strong.sent as f64);
        assert!(r.lost_noise > 0);
    }

    #[test]
    fn rejects_bad_parameters() {
        let mut cfg = base(1, 10.0);
        cfg.channels = 0;
        assert!(simulate_aloha(&cfg, &mut SplitMix64::new(1)).is_err());
        let mut cfg = base(1, 10.0);
        cfg.duty_cycle = Some(0.0);
        assert!(simulate_aloha(&cfg, &mut SplitMix64::new(1)).is_err());
        let mut cfg = base(1, 10.0);
        cfg.nodes[0].sf = 13;
        assert!(simulate_aloha(&cfg, &mut SplitMix64::new(1)).is_err());
    }
}
