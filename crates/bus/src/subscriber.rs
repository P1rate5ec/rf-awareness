//! Server-side helpers: envelope subscriber, acker, and an ingest verifier.
//!
//! Ingest order: [`EnvelopeSubscriber`] (decode, key/node consistency) -> [`Ingest::process`]
//! (known key, signature, replay window) -> [`Acker::record`] (only after verification).

use crate::keys::{self, Stream};
use crate::{BusError, encode_ack};
use rfn_envelope::{ReplayError, ReplayMap, VerifyingKey};
use rfn_types::{Envelope, Event, NodeId};
use std::collections::HashMap;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;
use tokio::sync::mpsc;
use tokio::task::JoinHandle;
use zenoh::Session;
use zenoh::handlers::FifoChannel;
use zenoh::qos::{CongestionControl, Priority};

/// A decoded (not yet verified) envelope from the bus.
#[derive(Debug, Clone, PartialEq)]
pub struct Received {
    /// Node id from the key expression (equal to `envelope.node`, checked).
    pub node: NodeId,
    pub stream: Stream,
    pub envelope: Envelope,
}

/// Subscribes to `rfn/v1/{site}/**` and forwards decoded uplink envelopes to a channel.
/// Backpressure: a bounded zenoh FIFO plus `send().await`; nothing is dropped here.
pub struct EnvelopeSubscriber {
    task: JoinHandle<()>,
    rejected: Arc<AtomicU64>,
}

impl std::fmt::Debug for EnvelopeSubscriber {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("EnvelopeSubscriber")
            .field("rejected", &self.rejected())
            .finish()
    }
}

impl EnvelopeSubscriber {
    /// Declare the subscription. `capacity` bounds both the zenoh FIFO and the channel.
    pub async fn declare(
        session: &Session,
        site: &str,
        capacity: usize,
    ) -> Result<(Self, mpsc::Receiver<Received>), BusError> {
        keys::validate_site(site)?;
        let sub = session
            .declare_subscriber(keys::site_all(site))
            .with(FifoChannel::new(capacity))
            .await?;
        let (tx, rx) = mpsc::channel(capacity);
        let rejected = Arc::new(AtomicU64::new(0));
        let rej = rejected.clone();
        let task = tokio::spawn(async move {
            while let Ok(sample) = sub.recv_async().await {
                let Some(pk) = keys::parse_key(sample.key_expr().as_str()) else {
                    rej.fetch_add(1, Ordering::Relaxed);
                    continue;
                };
                if !Stream::UPLINK.contains(&pk.stream) {
                    continue; // our own ack/cfg traffic
                }
                let env = match rfn_envelope::decode(&sample.payload().to_bytes()) {
                    Ok(e) => e,
                    Err(e) => {
                        tracing::warn!(node = %pk.node, error = %e, "undecodable envelope");
                        rej.fetch_add(1, Ordering::Relaxed);
                        continue;
                    }
                };
                if env.node != pk.node {
                    tracing::warn!(key_node = %pk.node, env_node = %env.node, "envelope node does not match key");
                    rej.fetch_add(1, Ordering::Relaxed);
                    continue;
                }
                if tx
                    .send(Received {
                        node: pk.node,
                        stream: pk.stream,
                        envelope: env,
                    })
                    .await
                    .is_err()
                {
                    break;
                }
            }
            let _ = sub.undeclare().await;
        });
        Ok((Self { task, rejected }, rx))
    }

    /// Samples dropped for bad keys, undecodable payloads or key/node mismatch.
    pub fn rejected(&self) -> u64 {
        self.rejected.load(Ordering::Relaxed)
    }
}

impl Drop for EnvelopeSubscriber {
    fn drop(&mut self) {
        self.task.abort();
    }
}

struct AckerInner {
    session: Session,
    site: String,
    highest: Mutex<HashMap<NodeId, u64>>,
}

/// Publishes each node's highest verified seq on `rfn/v1/{site}/{node}/ack` every `interval`
/// (plan: every second). Republishing unchanged values lets a reconnecting hub catch up.
pub struct Acker {
    inner: Arc<AckerInner>,
    task: JoinHandle<()>,
}

impl std::fmt::Debug for Acker {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Acker")
            .field("site", &self.inner.site)
            .finish_non_exhaustive()
    }
}

impl Acker {
    pub fn start(session: Session, site: &str, interval: Duration) -> Result<Self, BusError> {
        keys::validate_site(site)?;
        let inner = Arc::new(AckerInner {
            session,
            site: site.to_owned(),
            highest: Mutex::new(HashMap::new()),
        });
        let i2 = inner.clone();
        let task = tokio::spawn(async move {
            let mut tick = tokio::time::interval(interval);
            tick.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Delay);
            loop {
                tick.tick().await;
                if let Err(e) = publish_all(&i2).await {
                    tracing::warn!(error = %e, "ack publish failed");
                }
            }
        });
        Ok(Self { inner, task })
    }

    /// Record a verified seq (keeps the maximum).
    pub fn record(&self, node: NodeId, seq: u64) {
        let mut h = self.inner.highest.lock().unwrap_or_else(|e| e.into_inner());
        let e = h.entry(node).or_insert(seq);
        *e = (*e).max(seq);
    }

    pub fn highest(&self, node: &NodeId) -> Option<u64> {
        self.inner
            .highest
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .get(node)
            .copied()
    }

    /// Publish every node's ack now.
    pub async fn flush(&self) -> Result<(), BusError> {
        publish_all(&self.inner).await
    }
}

impl Drop for Acker {
    fn drop(&mut self) {
        self.task.abort();
    }
}

async fn publish_all(inner: &AckerInner) -> Result<(), BusError> {
    let snapshot: Vec<(NodeId, u64)> = inner
        .highest
        .lock()
        .unwrap_or_else(|e| e.into_inner())
        .iter()
        .map(|(n, s)| (*n, *s))
        .collect();
    for (node, seq) in snapshot {
        inner
            .session
            .put(keys::key(&inner.site, &node, Stream::Ack), encode_ack(seq))
            .congestion_control(CongestionControl::Block)
            .priority(Priority::DataHigh)
            .await?;
    }
    Ok(())
}

/// Why [`Ingest::process`] refused an envelope.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
pub enum IngestError {
    /// No registered key: quarantine and alert (plan 4.4).
    #[error("unknown or revoked node {0}")]
    UnknownNode(NodeId),
    #[error("envelope rejected: {0}")]
    Envelope(#[from] rfn_envelope::Error),
    /// Signature valid but seq replayed or below the 64-entry window. `Duplicate` is normal
    /// after a hub re-send. `TooOld` can also be a late re-send of a never-seen seq: the
    /// store should dedupe on (node, seq) before discarding it.
    #[error("replay: {0}")]
    Replay(#[from] ReplayError),
    /// Signature valid, but the event was published on the wrong stream (e.g. a Remote ID
    /// observation, which carries `PersonalInfo`, on `det`, which read-only subscribers see).
    #[error("{event} event on stream {stream:?}")]
    WrongStream { event: &'static str, stream: Stream },
}

/// Signature + replay checks for one site; records acks for verified envelopes.
#[derive(Debug, Default)]
pub struct Ingest {
    keys: HashMap<NodeId, VerifyingKey>,
    replay: ReplayMap,
}

impl Ingest {
    pub fn new() -> Self {
        Self::default()
    }

    /// Register (or rotate) a node's Ed25519 public key.
    pub fn register(&mut self, node: NodeId, key: VerifyingKey) {
        self.keys.insert(node, key);
    }

    /// Revoke a node: its envelopes are refused from now on.
    pub fn revoke(&mut self, node: &NodeId) {
        self.keys.remove(node);
    }

    /// Verify, check the stream and replay-check. Records the ack for any signature-valid
    /// envelope on its proper stream.
    pub fn process(&mut self, r: &Received, acker: Option<&Acker>) -> Result<Event, IngestError> {
        let env = &r.envelope;
        let key = self
            .keys
            .get(&env.node)
            .ok_or(IngestError::UnknownNode(env.node))?;
        let ev = rfn_envelope::verify(env, key)?;
        // The key expression is not covered by the signature and decides who may subscribe
        // (readers see `det`/`psd`/`health` only): refuse events on the wrong stream.
        let want = Stream::for_event(&ev);
        if r.stream != want {
            return Err(IngestError::WrongStream {
                event: want.as_str(),
                stream: r.stream,
            });
        }
        if let Some(a) = acker {
            a.record(env.node, env.seq);
        }
        self.replay.accept(env.node, env.seq)?;
        Ok(ev)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rfn_envelope::Signer;
    use rfn_types::{
        GeoPoint, PersonalInfo, RidObs, RidTransport, TimeQuality, Timestamp, UasIdType,
    };

    #[test]
    fn ingest_refuses_event_on_wrong_stream() {
        let node = NodeId([7; 16]);
        let signer = Signer::from_seed([9; 32]);
        let mut ingest = Ingest::new();
        ingest.register(node, signer.verifying_key());
        let rid = Event::RidObservation(RidObs {
            transport: RidTransport::BleLegacy,
            rssi_dbm: -60,
            channel: 37,
            uas_id_type: UasIdType::SerialNumber,
            uas_id: "SER1".try_into().unwrap(),
            ua_position: None,
            speed_cms: None,
            track_cdeg: None,
            vertical_speed_cms: None,
            operator_id: None,
            operator_position: Some(PersonalInfo::new(GeoPoint {
                lat_e7: 1,
                lon_e7: 2,
                alt_dm: None,
            })),
        });
        let ts = Timestamp {
            unix_ns: 1,
            quality: TimeQuality::Ntp,
        };
        let env = signer.seal(node, 1, ts, &rid).unwrap();
        // RID (personal info) smuggled onto `det`, which read-only subscribers receive.
        let bad = Received {
            node,
            stream: Stream::Det,
            envelope: env.clone(),
        };
        assert!(matches!(
            ingest.process(&bad, None),
            Err(IngestError::WrongStream { .. })
        ));
        // The refused envelope did not burn its seq: the correct stream still accepts it.
        let good = Received {
            node,
            stream: Stream::Rid,
            envelope: env,
        };
        assert_eq!(ingest.process(&good, None), Ok(rid));
    }
}
