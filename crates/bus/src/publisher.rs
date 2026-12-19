//! Hub-side publisher with a durable offline queue.
//!
//! Flow: [`Publisher::publish`] encodes the envelope, writes it to the SQLite queue and wakes
//! a single drain task. The drain task publishes rows in queue (= per-node seq) order while
//! the session has at least one router/peer. Rows are deleted only when the server's ack
//! (`rfn/v1/{site}/{node}/ack`, highest verified seq) covers them.
//!
//! Re-send rules (at-least-once; the server's replay window drops duplicates):
//! - when the set of connected routers/peers changes (reconnect, server restart), the drain
//!   cursor rewinds and every unacked row is re-sent in order;
//! - when rows are outstanding and no ack arrived for `ack_timeout`, same.
//!
//! QoS: events reliable + `CongestionControl::Block` + `Priority::DataHigh`; PSD
//! `CongestionControl::Drop` + `Priority::Data`. Over TCP/TLS links every message is reliable
//! at the link level; per-message best-effort reliability is a zenoh `unstable` API and not
//! used. TODO(phase1): evaluate `zenoh-ext` AdvancedPublisher (sample-miss detection).

use crate::keys::{self, Stream};
use crate::queue::{Dropped, Entry, OfflineQueue, QueueLimits};
use crate::{BusError, decode_ack};
use rfn_types::{Envelope, NodeId};
use std::collections::{HashMap, HashSet};
use std::path::PathBuf;
use std::sync::{Arc, Mutex, OnceLock, Weak};
use std::time::Duration;
use tokio::sync::{Notify, watch};
use tokio::task::JoinHandle;
use tokio::time::Instant;
use zenoh::Session;
use zenoh::qos::{CongestionControl, Priority};

/// Publisher settings.
#[derive(Debug, Clone)]
pub struct PublisherConfig {
    pub site: String,
    /// SQLite file; `None` = in-memory (tests only: not durable).
    pub queue_path: Option<PathBuf>,
    pub limits: QueueLimits,
    /// Re-send all unacked rows if no ack arrives for this long (server acks every second).
    pub ack_timeout: Duration,
    /// Drain task wake-up interval (connectivity check).
    pub poll_interval: Duration,
    /// Rows read from SQLite per batch.
    pub batch: usize,
}

impl PublisherConfig {
    pub fn new(site: impl Into<String>, queue_path: Option<PathBuf>) -> Self {
        Self {
            site: site.into(),
            queue_path,
            limits: QueueLimits::default(),
            ack_timeout: Duration::from_secs(10),
            poll_interval: Duration::from_millis(250),
            batch: 256,
        }
    }
}

/// Counters for health reporting.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct PublisherStats {
    pub sent: u64,
    pub rewinds: u64,
    pub acked_rows: u64,
    pub dropped: u64,
}

struct Inner {
    /// Set once the zenoh session is open (see [`Publisher::connect`]).
    session: OnceLock<Session>,
    /// Nodes seen in the queue; each gets an ack subscriber once the session exists.
    nodes: Mutex<HashSet<NodeId>>,
    site: String,
    queue: Mutex<OfflineQueue>,
    notify: Notify,
    ack_subs: tokio::sync::Mutex<HashMap<NodeId, zenoh::pubsub::Subscriber<()>>>,
    last_ack: Mutex<Instant>,
    stats: Mutex<PublisherStats>,
    cfg: PublisherConfig,
}

/// Hub-side publisher. Dropping it stops the drain task; queued rows stay on disk.
pub struct Publisher {
    inner: Arc<Inner>,
    shutdown: watch::Sender<bool>,
    task: Option<JoinHandle<()>>,
}

impl std::fmt::Debug for Publisher {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Publisher")
            .field("site", &self.inner.site)
            .finish_non_exhaustive()
    }
}

impl Publisher {
    /// Start a publisher on an open session. Rows left in the queue from a previous run are
    /// re-sent once connected.
    pub async fn new(session: Session, cfg: PublisherConfig) -> Result<Self, BusError> {
        let p = Self::with_queue(cfg)?;
        let _ = p.inner.session.set(session);
        p.inner.notify.notify_one();
        Ok(p)
    }

    /// Start a publisher that opens its own session in the background, retrying until the
    /// server is reachable. Use this on hubs: zenoh client mode cannot open a session while
    /// the router is down, but envelopes must still be queued from the first second.
    pub fn connect(bus: crate::BusConfig, cfg: PublisherConfig) -> Result<Self, BusError> {
        let zcfg = bus.to_zenoh()?;
        let p = Self::with_queue(cfg)?;
        let inner = p.inner.clone();
        let mut shutdown = p.shutdown.subscribe();
        let (init, max) = (
            Duration::from_millis(bus.retry_init_ms.max(1)),
            Duration::from_millis(bus.retry_max_ms.max(1)),
        );
        tokio::spawn(async move {
            let mut backoff = init;
            loop {
                match zenoh::open(zcfg.clone()).await {
                    Ok(s) => {
                        let _ = inner.session.set(s);
                        inner.notify.notify_one();
                        return;
                    }
                    Err(e) => {
                        tracing::info!(error = %e, "bus not reachable yet; envelopes stay queued")
                    }
                }
                tokio::select! {
                    _ = tokio::time::sleep(backoff) => {}
                    _ = shutdown.changed() => return,
                }
                backoff = (backoff * 2).min(max);
            }
        });
        Ok(p)
    }

    /// The zenoh session, once open.
    pub fn session(&self) -> Option<&Session> {
        self.inner.session.get()
    }

    fn with_queue(cfg: PublisherConfig) -> Result<Self, BusError> {
        keys::validate_site(&cfg.site)?;
        let queue = match &cfg.queue_path {
            Some(p) => OfflineQueue::open(p, cfg.limits)?,
            None => OfflineQueue::in_memory(cfg.limits)?,
        };
        let pending_nodes = queue.nodes()?;
        let inner = Arc::new(Inner {
            session: OnceLock::new(),
            nodes: Mutex::new(pending_nodes.into_iter().collect()),
            site: cfg.site.clone(),
            queue: Mutex::new(queue),
            notify: Notify::new(),
            ack_subs: tokio::sync::Mutex::new(HashMap::new()),
            last_ack: Mutex::new(Instant::now()),
            stats: Mutex::new(PublisherStats::default()),
            cfg,
        });
        let (shutdown, rx) = watch::channel(false);
        let task = tokio::spawn(drain(inner.clone(), rx));
        Ok(Self {
            inner,
            shutdown,
            task: Some(task),
        })
    }

    /// Queue and publish an envelope on the stream matching its event.
    pub async fn publish(&self, env: &Envelope) -> Result<Dropped, BusError> {
        let ev = env
            .event()
            .map_err(|_| BusError::Envelope(rfn_envelope::Error::Decode))?;
        self.publish_on(env, Stream::for_event(&ev)).await
    }

    /// Queue and publish an envelope on an explicit uplink stream. The stream must be the
    /// one [`Stream::for_event`] picks for the envelope's event: the key decides which
    /// subscribers may read it, and only `rid` is kept from read-only consumers (R5).
    pub async fn publish_on(&self, env: &Envelope, stream: Stream) -> Result<Dropped, BusError> {
        if !Stream::UPLINK.contains(&stream) {
            return Err(BusError::InvalidKey(format!(
                "{} is not an uplink stream",
                stream.as_str()
            )));
        }
        let ev = env
            .event()
            .map_err(|_| BusError::Envelope(rfn_envelope::Error::Decode))?;
        if Stream::for_event(&ev) != stream {
            return Err(BusError::InvalidKey(format!(
                "event belongs on {}, not {}",
                Stream::for_event(&ev).as_str(),
                stream.as_str()
            )));
        }
        let bytes = rfn_envelope::encode(env)?;
        lock(&self.inner.nodes).insert(env.node);
        let dropped = lock(&self.inner.queue).push(&env.node, env.seq, stream, &bytes)?;
        lock(&self.inner.stats).dropped += dropped.best_effort + dropped.events + dropped.expired;
        self.inner.notify.notify_one();
        Ok(dropped)
    }

    /// Rows not yet acknowledged.
    pub fn pending(&self) -> Result<u64, BusError> {
        lock(&self.inner.queue).len()
    }

    pub fn stats(&self) -> PublisherStats {
        *lock(&self.inner.stats)
    }

    /// Stop the drain task (rows stay queued) and undeclare ack subscribers.
    pub async fn close(mut self) {
        let _ = self.shutdown.send(true);
        if let Some(t) = self.task.take() {
            let _ = t.await;
        }
        for (_, s) in self.inner.ack_subs.lock().await.drain() {
            let _ = s.undeclare().await;
        }
    }
}

impl Drop for Publisher {
    fn drop(&mut self) {
        if let Some(t) = self.task.take() {
            t.abort();
        }
    }
}

fn lock<T>(m: &Mutex<T>) -> std::sync::MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}

/// Declare ack subscribers for every known node that has none yet.
async fn ensure_ack_subs(inner: &Arc<Inner>, session: &Session) -> Result<(), BusError> {
    let nodes: Vec<NodeId> = lock(&inner.nodes).iter().copied().collect();
    let mut subs = inner.ack_subs.lock().await;
    for node in nodes {
        if let std::collections::hash_map::Entry::Vacant(slot) = subs.entry(node) {
            slot.insert(declare_ack_sub(inner, session, node).await?);
        }
    }
    Ok(())
}

async fn declare_ack_sub(
    inner: &Arc<Inner>,
    session: &Session,
    node: NodeId,
) -> Result<zenoh::pubsub::Subscriber<()>, BusError> {
    let weak: Weak<Inner> = Arc::downgrade(inner);
    let sub = session
        .declare_subscriber(keys::key(&inner.site, &node, Stream::Ack))
        .callback(move |sample| {
            let Some(inner) = weak.upgrade() else { return };
            let Some(seq) = decode_ack(&sample.payload().to_bytes()) else {
                tracing::warn!(%node, "malformed ack");
                return;
            };
            match lock(&inner.queue).ack(&node, seq) {
                Ok(n) => {
                    if n > 0 {
                        *lock(&inner.last_ack) = Instant::now();
                        lock(&inner.stats).acked_rows += n as u64;
                    }
                }
                Err(e) => tracing::error!(%node, error = %e, "offline queue ack failed"),
            }
        })
        .await?;
    Ok(sub)
}

async fn connected_set(s: &Session) -> HashSet<zenoh::session::ZenohId> {
    let info = s.info();
    let mut set: HashSet<_> = info.routers_zid().await.collect();
    set.extend(info.peers_zid().await);
    set
}

async fn put(session: &Session, site: &str, e: &Entry) -> Result<(), BusError> {
    let key = keys::key(site, &e.node, e.stream);
    let b = session.put(key, e.bytes.clone());
    let b = if e.stream.is_best_effort() {
        b.congestion_control(CongestionControl::Drop)
            .priority(Priority::Data)
    } else {
        b.congestion_control(CongestionControl::Block)
            .priority(Priority::DataHigh)
    };
    b.await?;
    Ok(())
}

async fn drain(inner: Arc<Inner>, mut shutdown: watch::Receiver<bool>) {
    let mut cursor: i64 = 0;
    let mut last_conn = HashSet::new();
    let mut last_rewind = Instant::now();
    loop {
        tokio::select! {
            _ = inner.notify.notified() => {}
            _ = tokio::time::sleep(inner.cfg.poll_interval) => {}
            _ = shutdown.changed() => return,
        }
        let Some(session) = inner.session.get() else {
            continue;
        };
        if let Err(e) = ensure_ack_subs(&inner, session).await {
            tracing::warn!(error = %e, "ack subscription failed; will retry");
            continue;
        }
        let conn = connected_set(session).await;
        if conn.is_empty() {
            last_conn.clear();
            continue;
        }
        let now = Instant::now();
        let mut rewind = false;
        if conn != last_conn {
            tracing::info!(
                links = conn.len(),
                "bus connectivity changed, re-sending unacked envelopes"
            );
            last_conn = conn;
            rewind = true;
        } else {
            let outstanding = !matches!(lock(&inner.queue).is_empty(), Ok(true));
            let last_progress = (*lock(&inner.last_ack)).max(last_rewind);
            if outstanding && now.duration_since(last_progress) >= inner.cfg.ack_timeout {
                tracing::info!("no ack within timeout, re-sending unacked envelopes");
                rewind = true;
            }
        }
        if rewind {
            cursor = 0;
            last_rewind = now;
            lock(&inner.stats).rewinds += 1;
        }
        'drain: loop {
            let batch = match lock(&inner.queue).fetch_after(cursor, inner.cfg.batch) {
                Ok(b) => b,
                Err(e) => {
                    tracing::error!(error = %e, "offline queue read failed");
                    break;
                }
            };
            if batch.is_empty() {
                break;
            }
            for e in &batch {
                if let Err(err) = put(session, &inner.site, e).await {
                    tracing::warn!(error = %err, "publish failed; will retry");
                    break 'drain;
                }
                cursor = e.id;
                lock(&inner.stats).sent += 1;
            }
            if *shutdown.borrow() {
                return;
            }
        }
    }
}
