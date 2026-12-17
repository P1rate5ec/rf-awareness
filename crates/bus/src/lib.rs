//! Zenoh transport for the RF awareness system (plan section 4.4).
//!
//! - [`keys`]: key expressions `rfn/v1/{site}/{node}/{stream}`, node as 32 hex chars.
//! - [`config`]: [`BusConfig`] -> `zenoh::Config` for hub (client), server (router) and peer
//!   mode, with TLS/mTLS and a deny-by-default ACL keyed on certificate common names.
//! - [`pki`]: private CA and leaf certificates (`rcgen`), CN = NodeId hex, 90 days.
//! - [`queue`]: SQLite (WAL) offline queue.
//! - [`publisher`]: hub side. Every envelope is queued durably, then published in queue order;
//!   rows are deleted when the server's `ack` reports them; unacked rows are re-sent after a
//!   reconnect or an ack timeout.
//! - [`subscriber`]: server side. [`subscriber::EnvelopeSubscriber`] decodes envelopes from
//!   `rfn/v1/{site}/**`; [`subscriber::Acker`] publishes the highest verified seq per node;
//!   [`subscriber::Ingest`] verifies signatures and replay windows.
//!
//! Ack wire format (`rfn/v1/{site}/{node}/ack`): postcard-encoded `u64` (varint).

pub mod config;
pub mod keys;
pub mod pki;
pub mod publisher;
pub mod queue;
pub mod subscriber;

pub use config::{AclConfig, BusConfig, HubAcl, Mode, TlsConfig};
pub use keys::Stream;
pub use publisher::{Publisher, PublisherConfig};
pub use queue::{OfflineQueue, QueueLimits};
pub use subscriber::{Acker, EnvelopeSubscriber, Ingest, IngestError, Received};

/// Errors from the bus crate.
#[derive(Debug, thiserror::Error)]
pub enum BusError {
    #[error("zenoh: {0}")]
    Zenoh(String),
    #[error("sqlite: {0}")]
    Sqlite(#[from] rusqlite::Error),
    #[error("envelope: {0}")]
    Envelope(#[from] rfn_envelope::Error),
    #[error("pki: {0}")]
    Pki(#[from] rcgen::Error),
    #[error("io: {0}")]
    Io(#[from] std::io::Error),
    #[error("config: {0}")]
    Config(String),
    #[error("invalid key expression: {0}")]
    InvalidKey(String),
    #[error("corrupt offline queue row: {0}")]
    Corrupt(&'static str),
    #[error("publisher closed")]
    Closed,
}

impl From<zenoh::Error> for BusError {
    fn from(e: zenoh::Error) -> Self {
        BusError::Zenoh(e.to_string())
    }
}

/// Encode an ack payload (highest verified seq).
pub fn encode_ack(seq: u64) -> Vec<u8> {
    postcard::to_allocvec(&seq).unwrap_or_default()
}

/// Decode an ack payload.
pub fn decode_ack(bytes: &[u8]) -> Option<u64> {
    match postcard::take_from_bytes::<u64>(bytes) {
        Ok((v, [])) => Some(v),
        _ => None,
    }
}

/// Open a zenoh session from a [`BusConfig`].
pub async fn open(cfg: &BusConfig) -> Result<zenoh::Session, BusError> {
    Ok(zenoh::open(cfg.to_zenoh()?).await?)
}

#[cfg(test)]
mod tests {
    #[test]
    fn ack_roundtrip() {
        for v in [0, 1, 127, 128, u64::MAX] {
            assert_eq!(super::decode_ack(&super::encode_ack(v)), Some(v));
        }
        assert_eq!(super::decode_ack(&[]), None);
        assert_eq!(super::decode_ack(&[1, 2]), None);
    }
}
