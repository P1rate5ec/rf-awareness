//! Envelope construction on the node.
//!
//! Signing is not done here: `sig` is left zeroed and must be filled by `rfn-envelope`
//! (Ed25519 over [`rfn_types::Envelope::signed_part`]) before uplink.
//! TODO(phase1): sign in the firmware encoder task once `rfn-envelope` is available and the
//! node key lives in an encrypted NVS partition (plan section 4.4).

use rfn_types::{
    ENVELOPE_VERSION, Envelope, Event, MAX_PAYLOAD, NodeId, SCHEMA_VERSION, Timestamp,
};

/// Errors building an envelope.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BuildError {
    /// Event did not fit in `MAX_PAYLOAD` bytes.
    PayloadTooLarge,
}

/// Builds unsigned envelopes with a monotonically increasing per-node sequence number.
#[derive(Clone, Debug)]
pub struct EnvelopeBuilder {
    node: NodeId,
    next_seq: u64,
}

impl EnvelopeBuilder {
    /// `first_seq` should be restored from persistent storage (or derived from boot count)
    /// so sequence numbers stay monotonic across reboots (replay window, plan 4.4).
    pub const fn new(node: NodeId, first_seq: u64) -> Self {
        Self {
            node,
            next_seq: first_seq,
        }
    }

    pub fn node(&self) -> NodeId {
        self.node
    }

    pub fn next_seq(&self) -> u64 {
        self.next_seq
    }

    /// Encode `event` into an unsigned envelope. The sequence number is consumed only on
    /// success.
    pub fn build(&mut self, event: &Event, ts: Timestamp) -> Result<Envelope, BuildError> {
        let mut buf = [0u8; MAX_PAYLOAD];
        let used = postcard::to_slice(event, &mut buf).map_err(|_| BuildError::PayloadTooLarge)?;
        let payload = heapless::Vec::from_slice(used).map_err(|_| BuildError::PayloadTooLarge)?;
        let env = Envelope {
            v: ENVELOPE_VERSION,
            node: self.node,
            seq: self.next_seq,
            ts,
            schema: SCHEMA_VERSION,
            payload,
            sig: [0; 64],
        };
        self.next_seq = self.next_seq.wrapping_add(1);
        Ok(env)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rfn_types::{ChannelStats, TimeQuality};

    #[test]
    fn builds_sequenced_envelopes_that_decode() {
        let mut b = EnvelopeBuilder::new(NodeId([1; 16]), 10);
        let ev = Event::ChannelStats(ChannelStats {
            channel: 6,
            window_ms: 5000,
            frames: 100,
            mgmt_frames: 40,
            mean_rssi_dbm: -70,
            max_rssi_dbm: -40,
        });
        let ts = Timestamp {
            unix_ns: 0,
            quality: TimeQuality::Free,
        };
        let e1 = b.build(&ev, ts).unwrap();
        let e2 = b.build(&ev, ts).unwrap();
        assert_eq!((e1.seq, e2.seq), (10, 11));
        assert_eq!(e1.event().unwrap(), ev);
        assert_eq!(e1.sig, [0; 64]);
        assert_eq!(e1.v, ENVELOPE_VERSION);
    }
}
