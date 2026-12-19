//! Seal and verify [`rfn_types::Envelope`] with Ed25519, plus a per-node replay window.
//!
//! - [`Signer::seal`] postcard-encodes an [`Event`] into the payload and signs the postcard
//!   encoding of [`Envelope::signed_part`] (all fields except `sig`, in wire order).
//! - [`verify`] checks version, schema and signature (strict Ed25519, rejects malleable
//!   signatures and weak keys) and returns the decoded [`Event`].
//! - [`ReplayWindow`] is a 64-entry sliding bitmap per node; [`ReplayTable`] (no_std,
//!   fixed capacity) and, with `std`, [`ReplayMap`] hold one window per [`NodeId`].
//!
//! Order on ingest: `decode` -> `verify` -> replay `accept`. Only accept a seq after the
//! signature verified, otherwise a forger could burn sequence numbers.
//!
//! See section 4.4 of the implementation plan ("Messaging and security").
#![cfg_attr(not(any(feature = "std", test)), no_std)]

pub use ed25519_dalek::VerifyingKey;
use ed25519_dalek::{Signature, Signer as _, SigningKey};
use heapless::Vec;
use rfn_types::{
    ENVELOPE_VERSION, Envelope, Event, MAX_PAYLOAD, NodeId, SCHEMA_VERSION, Timestamp,
};

/// Upper bound of the postcard encoding of [`Envelope::signed_part`]:
/// v(1) + node(16) + seq(10) + ts(10 + 1) + schema(3) + payload len(2) + payload.
pub const MAX_SIGNED_LEN: usize = 1 + 16 + 10 + 11 + 3 + 2 + MAX_PAYLOAD;
/// Upper bound of a postcard-encoded [`Envelope`] (signed part + 64-byte signature).
pub const MAX_ENVELOPE_LEN: usize = MAX_SIGNED_LEN + 64;

/// Errors from sealing, verifying and decoding envelopes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, thiserror::Error)]
pub enum Error {
    #[error("event does not fit in the {MAX_PAYLOAD}-byte payload")]
    PayloadTooLarge,
    #[error("postcard encoding failed")]
    Encode,
    #[error("postcard decoding failed")]
    Decode,
    #[error("trailing bytes after envelope")]
    TrailingBytes,
    #[error("unsupported envelope version {0}")]
    BadVersion(u8),
    #[error("unsupported payload schema {0}")]
    UnsupportedSchema(u16),
    #[error("signature verification failed")]
    BadSignature,
}

pub type Result<T> = core::result::Result<T, Error>;

/// An Ed25519 signing identity for one node (or hub).
pub struct Signer {
    key: SigningKey,
}

impl core::fmt::Debug for Signer {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        // Never print the secret key.
        f.debug_struct("Signer")
            .field("verifying_key", &self.key.verifying_key())
            .finish()
    }
}

impl Signer {
    /// Build a signer from a 32-byte Ed25519 secret seed (from the device RNG or key store).
    pub fn from_seed(seed: [u8; 32]) -> Self {
        Self {
            key: SigningKey::from_bytes(&seed),
        }
    }

    /// The public key to register in the provisioning database.
    pub fn verifying_key(&self) -> VerifyingKey {
        self.key.verifying_key()
    }

    /// Encode `event` into a new envelope and sign it.
    pub fn seal(&self, node: NodeId, seq: u64, ts: Timestamp, event: &Event) -> Result<Envelope> {
        let mut buf = [0u8; MAX_PAYLOAD];
        let used = postcard::to_slice(event, &mut buf).map_err(|e| match e {
            postcard::Error::SerializeBufferFull => Error::PayloadTooLarge,
            _ => Error::Encode,
        })?;
        let payload = Vec::from_slice(used).map_err(|_| Error::PayloadTooLarge)?;
        let mut env = Envelope {
            v: ENVELOPE_VERSION,
            node,
            seq,
            ts,
            schema: SCHEMA_VERSION,
            payload,
            sig: [0u8; 64],
        };
        let mut sbuf = [0u8; MAX_SIGNED_LEN];
        let msg = postcard::to_slice(&env.signed_part(), &mut sbuf).map_err(|_| Error::Encode)?;
        env.sig = self.key.sign(msg).to_bytes();
        Ok(env)
    }
}

/// Verify an envelope's signature against `key` and decode its event.
///
/// Rejects unknown envelope versions and payload schemas (TODO(phase1): keep decoders for
/// the last two schema versions as the plan requires, once a v2 exists).
pub fn verify(env: &Envelope, key: &VerifyingKey) -> Result<Event> {
    if env.v != ENVELOPE_VERSION {
        return Err(Error::BadVersion(env.v));
    }
    if env.schema != SCHEMA_VERSION {
        return Err(Error::UnsupportedSchema(env.schema));
    }
    let mut sbuf = [0u8; MAX_SIGNED_LEN];
    let msg = postcard::to_slice(&env.signed_part(), &mut sbuf).map_err(|_| Error::Encode)?;
    let sig = Signature::from_bytes(&env.sig);
    key.verify_strict(msg, &sig)
        .map_err(|_| Error::BadSignature)?;
    let (ev, rest) = postcard::take_from_bytes::<Event>(&env.payload).map_err(|_| Error::Decode)?;
    if !rest.is_empty() {
        return Err(Error::TrailingBytes);
    }
    Ok(ev)
}

/// Postcard-encode an envelope for the wire.
pub fn encode(env: &Envelope) -> Result<Vec<u8, MAX_ENVELOPE_LEN>> {
    let mut buf = [0u8; MAX_ENVELOPE_LEN];
    let used = postcard::to_slice(env, &mut buf).map_err(|_| Error::Encode)?;
    Vec::from_slice(used).map_err(|_| Error::Encode)
}

/// Decode an envelope from wire bytes. Trailing bytes are rejected. Does not verify.
pub fn decode(bytes: &[u8]) -> Result<Envelope> {
    let (env, rest) = postcard::take_from_bytes::<Envelope>(bytes).map_err(|_| Error::Decode)?;
    if !rest.is_empty() {
        return Err(Error::TrailingBytes);
    }
    Ok(env)
}

/// Why a sequence number was rejected by a replay window.
#[derive(Debug, Clone, Copy, PartialEq, Eq, thiserror::Error)]
pub enum ReplayError {
    #[error("duplicate sequence number")]
    Duplicate,
    #[error("sequence number older than the replay window")]
    TooOld,
    #[error("replay table full")]
    TableFull,
}

/// Width of the sliding window in sequence numbers.
pub const REPLAY_WINDOW: u64 = 64;

/// Sliding 64-entry replay window for one node (bit `i` = `top - i` has been seen).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ReplayWindow {
    top: Option<u64>,
    bitmap: u64,
}

impl ReplayWindow {
    pub const fn new() -> Self {
        Self {
            top: None,
            bitmap: 0,
        }
    }

    /// Highest sequence number accepted so far.
    pub fn highest(&self) -> Option<u64> {
        self.top
    }

    /// Check `seq` without recording it.
    pub fn check(&self, seq: u64) -> core::result::Result<(), ReplayError> {
        let Some(top) = self.top else { return Ok(()) };
        if seq > top {
            return Ok(());
        }
        let diff = top - seq;
        if diff >= REPLAY_WINDOW {
            Err(ReplayError::TooOld)
        } else if self.bitmap & (1u64 << diff) != 0 {
            Err(ReplayError::Duplicate)
        } else {
            Ok(())
        }
    }

    /// Check `seq` and record it if fresh. Call only after the signature verified.
    pub fn accept(&mut self, seq: u64) -> core::result::Result<(), ReplayError> {
        self.check(seq)?;
        match self.top {
            Some(top) if seq <= top => self.bitmap |= 1u64 << (top - seq),
            Some(top) => {
                let shift = seq - top;
                self.bitmap = if shift >= REPLAY_WINDOW {
                    0
                } else {
                    self.bitmap << shift
                };
                self.bitmap |= 1;
                self.top = Some(seq);
            }
            None => {
                self.bitmap = 1;
                self.top = Some(seq);
            }
        }
        Ok(())
    }
}

/// Fixed-capacity per-node replay windows for no_std targets. `N` must be a power of two.
#[derive(Debug, Default)]
pub struct ReplayTable<const N: usize> {
    map: heapless::FnvIndexMap<NodeId, ReplayWindow, N>,
}

impl<const N: usize> ReplayTable<N> {
    pub fn new() -> Self {
        Self {
            map: heapless::FnvIndexMap::new(),
        }
    }
    /// Record `seq` for `node` if fresh.
    pub fn accept(&mut self, node: NodeId, seq: u64) -> core::result::Result<(), ReplayError> {
        if let Some(w) = self.map.get_mut(&node) {
            return w.accept(seq);
        }
        let mut w = ReplayWindow::new();
        w.accept(seq)?;
        self.map
            .insert(node, w)
            .map_err(|_| ReplayError::TableFull)?;
        Ok(())
    }
    pub fn window(&self, node: &NodeId) -> Option<&ReplayWindow> {
        self.map.get(node)
    }
}

#[cfg(any(feature = "std", test))]
mod std_map {
    use super::*;
    use std::collections::HashMap;

    /// Unbounded per-node replay windows (server side).
    #[derive(Debug, Default)]
    pub struct ReplayMap {
        map: HashMap<NodeId, ReplayWindow>,
    }

    impl ReplayMap {
        pub fn new() -> Self {
            Self::default()
        }
        /// Record `seq` for `node` if fresh.
        pub fn accept(&mut self, node: NodeId, seq: u64) -> core::result::Result<(), ReplayError> {
            self.map.entry(node).or_default().accept(seq)
        }
        pub fn window(&self, node: &NodeId) -> Option<&ReplayWindow> {
            self.map.get(node)
        }
    }
}
#[cfg(any(feature = "std", test))]
pub use std_map::ReplayMap;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn window_basic() {
        let mut w = ReplayWindow::new();
        assert_eq!(w.accept(10), Ok(()));
        assert_eq!(w.accept(10), Err(ReplayError::Duplicate));
        assert_eq!(w.accept(9), Ok(()));
        assert_eq!(w.accept(9), Err(ReplayError::Duplicate));
        assert_eq!(w.accept(100), Ok(()));
        assert_eq!(w.accept(36), Err(ReplayError::TooOld));
        assert_eq!(w.accept(37), Ok(()));
        assert_eq!(w.accept(37), Err(ReplayError::Duplicate));
        assert_eq!(w.accept(99), Ok(()));
        assert_eq!(w.highest(), Some(100));
        // Jump far ahead clears the bitmap.
        assert_eq!(w.accept(1_000), Ok(()));
        assert_eq!(w.accept(999), Ok(()));
        assert_eq!(w.accept(100), Err(ReplayError::TooOld));
    }

    #[test]
    fn window_seq_zero_and_max() {
        let mut w = ReplayWindow::new();
        assert_eq!(w.accept(0), Ok(()));
        assert_eq!(w.accept(0), Err(ReplayError::Duplicate));
        assert_eq!(w.accept(u64::MAX), Ok(()));
        assert_eq!(w.accept(u64::MAX), Err(ReplayError::Duplicate));
        assert_eq!(w.accept(0), Err(ReplayError::TooOld));
    }

    #[test]
    fn table_capacity() {
        let mut t: ReplayTable<2> = ReplayTable::new();
        assert!(t.accept(NodeId([1; 16]), 1).is_ok());
        assert!(t.accept(NodeId([2; 16]), 1).is_ok());
        assert_eq!(t.accept(NodeId([1; 16]), 1), Err(ReplayError::Duplicate));
        assert_eq!(t.accept(NodeId([3; 16]), 1), Err(ReplayError::TableFull));
        assert_eq!(t.window(&NodeId([2; 16])).unwrap().highest(), Some(1));
    }

    #[test]
    fn map_per_node() {
        let mut m = ReplayMap::new();
        assert!(m.accept(NodeId([1; 16]), 5).is_ok());
        assert!(m.accept(NodeId([2; 16]), 5).is_ok());
        assert_eq!(m.accept(NodeId([1; 16]), 5), Err(ReplayError::Duplicate));
    }
}
