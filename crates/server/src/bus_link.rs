//! Zenoh ingest: bus subscriber -> envelope verification -> store -> fusion (plan 4.4, 4.5).
//!
//! Enabled by a `[bus]` section in the configuration. The server opens a Zenoh session
//! in router mode on `listen`, subscribes to `rfn/v1/{site}/**` ([`bus::EnvelopeSubscriber`]),
//! checks every envelope against the public keys of the configured `[[nodes]]`
//! ([`bus::Ingest`]: signature, stream, replay window), acknowledges it to the hub
//! ([`bus::Acker`]), stores it with [`crate::ingest`] and feeds it to `fusion`.
//! The live tracks are served at `GET /api/tracks`.
//!
//! Plain `tcp/` is accepted on a loopback address only; anything else needs the mTLS
//! settings (`tls_ca`, `tls_cert`, `tls_key`). No ACL is generated here: every
//! envelope is still checked against its node's Ed25519 key.
//!
//! TODO(integration): alert engine on the fused tracks, link-health scoring.

use std::path::PathBuf;
use std::sync::{Arc, RwLock};
use std::time::Duration;

use anyhow::Context;
use axum::extract::Extension;
use axum::routing::get;
use axum::{Json, Router};
use bus::{Acker, BusConfig, EnvelopeSubscriber, Ingest, IngestError, TlsConfig};
use fusion::{Associator, Fusion, FusionConfig, NodeRegistry, Track, VerifiedEvent};
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use tokio::task::JoinHandle;

use crate::auth::{Principal, Role};
use crate::config::NodeConfig;
use crate::{AppState, IngestOutcome};

fn default_listen() -> String {
    "tcp/127.0.0.1:7447".to_owned()
}
fn default_site() -> String {
    "demo".to_owned()
}

/// Site origin for fusion's local frame.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct OriginConfig {
    pub lat: f64,
    pub lon: f64,
    #[serde(default)]
    pub alt_m: Option<f64>,
}

/// The `[bus]` section.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BusSection {
    /// Zenoh endpoint to listen on. Default `tcp/127.0.0.1:7447`.
    #[serde(default = "default_listen")]
    pub listen: String,
    /// Site name in the key expressions. Default `demo`.
    #[serde(default = "default_site")]
    pub site: String,
    /// Fusion origin; default: the mean position of the configured nodes.
    #[serde(default)]
    pub origin: Option<OriginConfig>,
    /// mTLS: private CA, this server's certificate and key (PEM). All three or none.
    #[serde(default)]
    pub tls_ca: Option<PathBuf>,
    #[serde(default)]
    pub tls_cert: Option<PathBuf>,
    #[serde(default)]
    pub tls_key: Option<PathBuf>,
}

/// True for a plain-TCP endpoint on a loopback address.
pub fn is_loopback_tcp(endpoint: &str) -> bool {
    let Some(rest) = endpoint.strip_prefix("tcp/") else {
        return false;
    };
    let host = match rest.rsplit_once(':') {
        Some((h, port)) if !port.is_empty() && port.bytes().all(|b| b.is_ascii_digit()) => h,
        _ => return false,
    };
    host == "localhost"
        || host == "[::1]"
        || host
            .parse::<std::net::Ipv4Addr>()
            .is_ok_and(|a| a.is_loopback())
}

impl BusSection {
    pub fn tls(&self) -> Option<TlsConfig> {
        match (&self.tls_ca, &self.tls_cert, &self.tls_key) {
            (Some(ca), Some(cert), Some(key)) => {
                Some(TlsConfig::mtls(ca.clone()).with_listen(cert.clone(), key.clone()))
            }
            _ => None,
        }
    }

    pub fn validate(&self) -> Result<(), String> {
        bus::keys::validate_site(&self.site).map_err(|e| format!("[bus] site: {e}"))?;
        let n = [&self.tls_ca, &self.tls_cert, &self.tls_key]
            .iter()
            .filter(|x| x.is_some())
            .count();
        match n {
            0 if !is_loopback_tcp(&self.listen) => Err(format!(
                "[bus] listen = {:?}: plain tcp/ is only allowed on a loopback address; set tls_ca, tls_cert and tls_key for anything else",
                self.listen
            )),
            0 => Ok(()),
            3 if !self.listen.starts_with("tls/") => Err(format!(
                "[bus] listen = {:?}: with TLS settings the endpoint must start with tls/",
                self.listen
            )),
            3 => Ok(()),
            _ => Err("[bus] give all of tls_ca, tls_cert and tls_key, or none".to_owned()),
        }
    }
}

/// Counters of the ingest pipeline.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize)]
pub struct LinkStats {
    /// Envelopes taken off the bus.
    pub received: u64,
    /// Signature, stream and replay window passed.
    pub verified: u64,
    /// Newly stored.
    pub stored: u64,
    /// Already stored (re-sent after a reconnect).
    pub duplicates: u64,
    /// Refused by the replay window (normal after a hub re-send).
    pub replays: u64,
    /// Unknown node, bad signature, wrong stream or refused by the store.
    pub rejected: u64,
}

#[derive(Default)]
struct BoardInner {
    tracks: Vec<Track>,
    stats: LinkStats,
}

/// Latest fused tracks and pipeline counters, shared with the HTTP handlers.
#[derive(Clone, Default)]
pub struct TrackBoard(Arc<RwLock<BoardInner>>);

impl TrackBoard {
    pub fn tracks(&self) -> Vec<Track> {
        self.0
            .read()
            .unwrap_or_else(|e| e.into_inner())
            .tracks
            .clone()
    }
    pub fn stats(&self) -> LinkStats {
        self.0.read().unwrap_or_else(|e| e.into_inner()).stats
    }
    fn update(&self, f: impl FnOnce(&mut BoardInner)) {
        f(&mut self.0.write().unwrap_or_else(|e| e.into_inner()));
    }
}

/// A running ingest pipeline. Dropping it stops the pipeline and closes the session.
pub struct BusLink {
    pub board: TrackBoard,
    session: zenoh::Session,
    task: JoinHandle<()>,
}

impl BusLink {
    /// The zenoh session (router mode).
    pub fn session(&self) -> &zenoh::Session {
        &self.session
    }

    /// Stop the pipeline and close the session.
    pub async fn close(self) {
        self.task.abort();
        let _ = self.session.close().await;
    }
}

impl Drop for BusLink {
    fn drop(&mut self) {
        self.task.abort();
    }
}

fn fusion_for(section: &BusSection, nodes: &[NodeConfig]) -> anyhow::Result<Fusion> {
    let mut registry = NodeRegistry::new();
    let mut sum = (0.0, 0.0, 0.0, 0usize);
    for n in nodes {
        let (Some(lat), Some(lon)) = (n.lat_e7, n.lon_e7) else {
            continue;
        };
        let (lat, lon) = (f64::from(lat) / 1e7, f64::from(lon) / 1e7);
        let alt = n.alt_dm.map(|a| f64::from(a) / 10.0);
        registry.insert(
            n.node_id()?,
            fusion::NodeInfo {
                name: n.name.clone(),
                position: fusion::geo::geo_point(lat, lon, alt),
            },
        );
        sum = (
            sum.0 + lat,
            sum.1 + lon,
            sum.2 + alt.unwrap_or(0.0),
            sum.3 + 1,
        );
    }
    let origin = match section.origin {
        Some(o) => fusion::geo::geo_point(o.lat, o.lon, o.alt_m),
        None if sum.3 > 0 => {
            let k = sum.3 as f64;
            fusion::geo::geo_point(sum.0 / k, sum.1 / k, Some(sum.2 / k))
        }
        None => anyhow::bail!("[bus] needs `origin` or [[nodes]] with lat_e7/lon_e7"),
    };
    Ok(Fusion::new(FusionConfig::new(origin), registry))
}

/// Open the router session, subscribe and start the pipeline.
pub async fn start(
    state: AppState,
    section: &BusSection,
    nodes: &[NodeConfig],
) -> anyhow::Result<BusLink> {
    section.validate().map_err(anyhow::Error::msg)?;
    let mut ingest = Ingest::new();
    for n in nodes {
        let pk = n.public_key()?;
        let key = rfn_envelope::VerifyingKey::from_bytes(&pk)
            .with_context(|| format!("public key of node '{}'", n.name))?;
        ingest.register(n.node_id()?, key);
    }
    let mut fusion = fusion_for(section, nodes)?;

    let cfg = BusConfig::server(section.listen.clone(), section.tls(), None);
    let session = bus::open(&cfg)
        .await
        .with_context(|| format!("opening the Zenoh router on {}", section.listen))?;
    let (sub, mut rx) = EnvelopeSubscriber::declare(&session, &section.site, 1024).await?;
    let acker = Acker::start(session.clone(), &section.site, Duration::from_secs(1))?;
    let board = TrackBoard::default();
    let b = board.clone();
    let task = tokio::spawn(async move {
        let _sub = sub; // kept alive with the task
        while let Some(r) = rx.recv().await {
            b.update(|i| i.stats.received += 1);
            let ev = match ingest.process(&r, Some(&acker)) {
                Ok(ev) => ev,
                Err(IngestError::Replay(_)) => {
                    b.update(|i| i.stats.replays += 1);
                    continue;
                }
                Err(e) => {
                    tracing::warn!(node = %r.node, error = %e, "envelope refused");
                    b.update(|i| i.stats.rejected += 1);
                    continue;
                }
            };
            b.update(|i| i.stats.verified += 1);
            let (node, seq, ts) = (r.envelope.node, r.envelope.seq, r.envelope.ts);
            match crate::ingest(&state, node, seq, ts, ev.clone()).await {
                Ok(IngestOutcome::Stored(_)) => b.update(|i| i.stats.stored += 1),
                Ok(IngestOutcome::Duplicate) => {
                    b.update(|i| i.stats.duplicates += 1);
                    continue;
                }
                Err(e) => {
                    tracing::warn!(%node, error = %e, "store refused event");
                    b.update(|i| i.stats.rejected += 1);
                    continue;
                }
            }
            let v = VerifiedEvent {
                node,
                ts,
                event: ev,
            };
            fusion.ingest(&v);
            fusion.tick(ts);
            let tracks = fusion.tracks();
            b.update(|i| i.tracks = tracks);
        }
    });
    tracing::info!(listen = %section.listen, site = %section.site, "Zenoh ingest running");
    Ok(BusLink {
        board,
        session,
        task,
    })
}

/// `GET /api/tracks` (any role). Operator information is never included: viewers get
/// none, other roles only whether an operator ID was broadcast and a ~100 m position
/// (personal information is read through `/api/personal`, audited).
pub fn routes() -> Router<AppState> {
    Router::new().route("/api/tracks", get(tracks))
}

async fn tracks(p: Principal, board: Option<Extension<TrackBoard>>) -> Json<Value> {
    let Some(Extension(board)) = board else {
        return Json(json!({ "enabled": false, "tracks": [] }));
    };
    let role = match p.role {
        Role::Viewer => fusion::Role::Viewer,
        Role::Operator | Role::Investigator => fusion::Role::Operator,
        Role::Admin => fusion::Role::Admin,
    };
    let list: Vec<Value> = board
        .tracks()
        .iter()
        .map(|t| {
            let mut r = fusion::redact_for_role(t, role).value;
            if p.is_redacted() {
                r.operator = None;
            }
            serde_json::to_value(&r).unwrap_or(Value::Null)
        })
        .collect();
    Json(json!({ "enabled": true, "bus": board.stats(), "tracks": list }))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn section(listen: &str) -> BusSection {
        BusSection {
            listen: listen.to_owned(),
            site: "demo".to_owned(),
            origin: None,
            tls_ca: None,
            tls_cert: None,
            tls_key: None,
        }
    }

    #[test]
    fn plain_tcp_only_on_loopback() {
        assert!(section("tcp/127.0.0.1:7447").validate().is_ok());
        assert!(section("tcp/[::1]:7447").validate().is_ok());
        assert!(section("tcp/0.0.0.0:7447").validate().is_err());
        assert!(section("tcp/192.168.1.2:7447").validate().is_err());
        let mut s = section("tcp/0.0.0.0:7447");
        s.tls_ca = Some("ca.pem".into());
        assert!(s.validate().is_err(), "partial TLS settings");
        s.tls_cert = Some("s.pem".into());
        s.tls_key = Some("s.key".into());
        assert!(s.validate().is_err(), "TLS needs a tls/ endpoint");
        s.listen = "tls/0.0.0.0:7447".into();
        assert!(s.validate().is_ok());
        let mut s = section("tcp/127.0.0.1:7447");
        s.site = "a/b".into();
        assert!(s.validate().is_err());
    }
}
