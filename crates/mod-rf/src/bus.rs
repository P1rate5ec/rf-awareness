//! In-process, deterministic stand-in for the message bus.
//!
//! The real system publishes signed envelopes over `crates/bus` (Zenoh). Here every
//! event is sealed with the publishing node's Ed25519 key, encoded to wire bytes,
//! decoded again and verified on the "server" side, in the same order a server does it:
//! decode, verify the signature, then the per-node replay window. No network, no
//! threads, no wall clock.
//!
//! Node keys are derived from the module seed and the node id, so a run is
//! reproducible. They are simulation keys only and never leave the process.

use std::collections::BTreeMap;

use fusion::VerifiedEvent;
use rfn_envelope::{ReplayWindow, Signer, VerifyingKey};
use rfn_types::{Event, NodeId, Timestamp};

/// Why the verifier dropped an envelope.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Reject {
    /// The signature did not verify (or the envelope did not decode).
    Signature,
    /// The sequence number was already seen or is older than the replay window.
    Replay,
    /// The node is not in the key registry, or the event could not be sealed.
    Other,
}

impl Reject {
    pub fn label(self) -> &'static str {
        match self {
            Reject::Signature => "signature check failed",
            Reject::Replay => "replayed sequence number",
            Reject::Other => "unknown node or oversized event",
        }
    }
}

/// Outcome of one delivery attempt.
#[derive(Clone, Debug, PartialEq)]
pub enum Delivery {
    Verified(VerifiedEvent),
    Rejected { node: NodeId, reason: Reject },
}

/// SplitMix64 step (Steele, Lea and Flood, 2014).
fn splitmix(state: &mut u64) -> u64 {
    *state = state.wrapping_add(0x9e37_79b9_7f4a_7c15);
    let mut z = *state;
    z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    z ^ (z >> 31)
}

/// Deterministic 32-byte Ed25519 seed for one node.
fn node_key_seed(module_seed: u64, node: &NodeId) -> [u8; 32] {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325 ^ module_seed;
    for b in node.0 {
        h ^= u64::from(b);
        h = h.wrapping_mul(0x0000_0100_0000_01b3);
    }
    let mut out = [0u8; 32];
    for chunk in out.chunks_mut(8) {
        chunk.copy_from_slice(&splitmix(&mut h).to_le_bytes());
    }
    out
}

/// Signs on the node side, verifies on the server side.
pub struct Bus {
    signers: BTreeMap<NodeId, Signer>,
    keys: BTreeMap<NodeId, VerifyingKey>,
    next_seq: BTreeMap<NodeId, u64>,
    replay: BTreeMap<NodeId, ReplayWindow>,
    sign_every: u64,
    tamper_every: u64,
    replay_every: u64,
    offered: u64,
    published: u64,
    pub verified: u64,
    /// Events delivered without an envelope because of `sign_every` sampling.
    pub unsigned: u64,
    pub rejected_signature: u64,
    pub rejected_replay: u64,
    pub rejected_other: u64,
}

impl Bus {
    /// One key pair per node id. `tamper_every = N` corrupts one envelope in N after it
    /// was signed; `replay_every = N` delivers one envelope in N a second time. Zero
    /// turns a fault off.
    pub fn new(module_seed: u64, nodes: &[NodeId], tamper_every: u64, replay_every: u64) -> Self {
        Self::sampled(module_seed, nodes, 1, tamper_every, replay_every)
    }

    /// As [`Bus::new`], but only one event in `sign_every` goes through an envelope;
    /// the others are handed over unsigned and counted in [`Bus::unsigned`]. For slow
    /// unoptimised builds; 1 (or 0) signs everything.
    pub fn sampled(
        module_seed: u64,
        nodes: &[NodeId],
        sign_every: u64,
        tamper_every: u64,
        replay_every: u64,
    ) -> Self {
        let mut signers = BTreeMap::new();
        let mut keys = BTreeMap::new();
        for n in nodes {
            let s = Signer::from_seed(node_key_seed(module_seed, n));
            keys.insert(*n, s.verifying_key());
            signers.insert(*n, s);
        }
        Self {
            signers,
            keys,
            next_seq: BTreeMap::new(),
            replay: BTreeMap::new(),
            sign_every: sign_every.max(1),
            tamper_every,
            replay_every,
            offered: 0,
            published: 0,
            verified: 0,
            unsigned: 0,
            rejected_signature: 0,
            rejected_replay: 0,
            rejected_other: 0,
        }
    }

    pub fn rejected(&self) -> u64 {
        self.rejected_signature + self.rejected_replay + self.rejected_other
    }

    fn reject(&mut self, node: NodeId, reason: Reject, out: &mut Vec<Delivery>) {
        match reason {
            Reject::Signature => self.rejected_signature += 1,
            Reject::Replay => self.rejected_replay += 1,
            Reject::Other => self.rejected_other += 1,
        }
        out.push(Delivery::Rejected { node, reason });
    }

    /// Server side: decode, verify, replay window.
    fn receive(&mut self, claimed: NodeId, wire: &[u8], out: &mut Vec<Delivery>) {
        let Ok(env) = rfn_envelope::decode(wire) else {
            return self.reject(claimed, Reject::Signature, out);
        };
        let Some(key) = self.keys.get(&env.node) else {
            return self.reject(env.node, Reject::Other, out);
        };
        let Ok(event) = rfn_envelope::verify(&env, key) else {
            return self.reject(env.node, Reject::Signature, out);
        };
        // Only after the signature verified, so a forger cannot burn sequence numbers.
        if self
            .replay
            .entry(env.node)
            .or_default()
            .accept(env.seq)
            .is_err()
        {
            return self.reject(env.node, Reject::Replay, out);
        }
        self.verified += 1;
        out.push(Delivery::Verified(VerifiedEvent {
            node: env.node,
            ts: env.ts,
            event,
        }));
    }

    /// Node side: seal and publish one event; the outcome(s) are appended to `out`.
    pub fn publish(&mut self, node: NodeId, ts: Timestamp, event: &Event, out: &mut Vec<Delivery>) {
        self.offered += 1;
        if self.sign_every > 1 && self.offered % self.sign_every != 1 {
            self.unsigned += 1;
            out.push(Delivery::Verified(VerifiedEvent {
                node,
                ts,
                event: event.clone(),
            }));
            return;
        }
        let Some(signer) = self.signers.get(&node) else {
            return self.reject(node, Reject::Other, out);
        };
        let seq = self.next_seq.entry(node).or_insert(0);
        let Ok(mut env) = signer.seal(node, *seq, ts, event) else {
            return self.reject(node, Reject::Other, out);
        };
        *seq += 1;
        self.published += 1;
        if self.tamper_every > 0 && self.published % self.tamper_every == 0 {
            // Demonstration fault: one bit changed after signing.
            match env.payload.first_mut() {
                Some(b) => *b ^= 0x01,
                None => env.sig[0] ^= 0x01,
            }
        }
        let Ok(wire) = rfn_envelope::encode(&env) else {
            return self.reject(node, Reject::Other, out);
        };
        self.receive(node, &wire, out);
        if self.replay_every > 0 && self.published % self.replay_every == 0 {
            // Demonstration fault: the same bytes arrive a second time.
            self.receive(node, &wire, out);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rfn_types::{Band, FloorRise, TimeQuality};

    fn ev() -> Event {
        Event::FloorRise(FloorRise {
            band: Band::GnssL1,
            baseline_cdb: -900,
            current_cdb: -700,
            duration_ms: 2000,
        })
    }

    fn ts(n: u64) -> Timestamp {
        Timestamp {
            unix_ns: n,
            quality: TimeQuality::Ntp,
        }
    }

    #[test]
    fn clean_bus_verifies_everything_and_keys_are_reproducible() {
        let node = NodeId([7; 16]);
        let mut bus = Bus::new(1, &[node], 0, 0);
        let mut out = Vec::new();
        for i in 0..200 {
            bus.publish(node, ts(i), &ev(), &mut out);
        }
        assert_eq!((bus.verified, bus.rejected()), (200, 0));
        assert!(matches!(&out[0], Delivery::Verified(v) if v.event == ev() && v.node == node));
        assert_eq!(node_key_seed(1, &node), node_key_seed(1, &node));
        assert_ne!(node_key_seed(1, &node), node_key_seed(2, &node));
        assert_ne!(node_key_seed(1, &node), node_key_seed(1, &NodeId([8; 16])));
    }

    #[test]
    fn tampered_and_replayed_envelopes_are_rejected() {
        let node = NodeId([7; 16]);
        let mut bus = Bus::new(1, &[node], 10, 25);
        let mut out = Vec::new();
        for i in 0..100 {
            bus.publish(node, ts(i), &ev(), &mut out);
        }
        // 10 tampered. 4 duplicates, of which the 50th and 100th are also tampered and
        // fail the signature check twice.
        assert_eq!(bus.rejected_signature, 12);
        assert_eq!(bus.rejected_replay, 2);
        assert_eq!(bus.verified, 90);
    }

    #[test]
    fn sampling_signs_one_in_n_and_counts_the_rest() {
        let node = NodeId([7; 16]);
        let mut bus = Bus::sampled(1, &[node], 10, 0, 0);
        let mut out = Vec::new();
        for i in 0..100 {
            bus.publish(node, ts(i), &ev(), &mut out);
        }
        assert_eq!((bus.verified, bus.unsigned, bus.rejected()), (10, 90, 0));
        assert_eq!(out.len(), 100);
    }

    #[test]
    fn unknown_node_is_rejected() {
        let mut bus = Bus::new(1, &[NodeId([7; 16])], 0, 0);
        let mut out = Vec::new();
        bus.publish(NodeId([9; 16]), ts(0), &ev(), &mut out);
        assert_eq!((bus.verified, bus.rejected_other), (0, 1));
    }
}
