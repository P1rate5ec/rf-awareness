//! Simulator-to-server link over the real bus (Zenoh, `crates/bus`). Feature `zenoh`.
//!
//! The simulated fleet acts as one hub: every event is sealed in a signed envelope
//! (`rfn-envelope`, Ed25519) with its node's key and handed to [`bus::Publisher`], which
//! queues it, publishes it on `rfn/v1/{site}/{node}/{stream}` and deletes it when the
//! server acknowledges it. The server (`rfn-server` with a `[bus]` section) verifies,
//! stores and fuses it into tracks.
//!
//! Node keys are **demonstration keys**: derived from a key seed and the node id, so the
//! server configuration written by [`server_config_toml`] holds the matching public
//! keys. They protect nothing and must never be used for real nodes.
//!
//! Receive-only (R4): this only publishes metadata events over a network socket to
//! the server. Nothing here touches a radio.

use std::path::PathBuf;
use std::time::Duration;

use bus::{BusConfig, Publisher, PublisherConfig, TlsConfig};
use rfn_envelope::Signer;
use rfn_types::{Event, NodeId, Timestamp};
use sha2::{Digest, Sha256};

use crate::geo::{self, LatLon};
use crate::scenario::{Scenario, parse_node_id, resolve_position};
use crate::sim::Simulator;
use crate::sink::{VecSink, event_kind};

/// Domain separation for demonstration node keys.
const DEMO_KEY_DOMAIN: &[u8] = b"rfn-sim demo node key v1";

/// Errors of the bus link.
#[derive(Debug, thiserror::Error)]
pub enum LinkError {
    #[error("bus: {0}")]
    Bus(#[from] bus::BusError),
    #[error("envelope: {0}")]
    Envelope(#[from] rfn_envelope::Error),
    #[error("scenario: {0}")]
    Scenario(String),
    #[error("random token: {0}")]
    Random(String),
    #[error(
        "{0} envelope(s) still unacknowledged after {1:?}; is rfn-server running with a [bus] section on the same endpoint and site?"
    )]
    NotAcked(u64, Duration),
}

/// Demonstration signing key of `node`, derived from `key_seed` (SHA-256 of a fixed
/// label, the seed and the node id).
pub fn demo_signer(key_seed: u64, node: &NodeId) -> Signer {
    let mut h = Sha256::new();
    h.update(DEMO_KEY_DOMAIN);
    h.update(key_seed.to_le_bytes());
    h.update(node.0);
    Signer::from_seed(h.finalize().into())
}

/// One publishing node of a scenario: a sensor node or a ground control station.
#[derive(Clone, Debug, PartialEq)]
pub struct DemoNode {
    pub id: NodeId,
    pub name: String,
    pub lat: f64,
    pub lon: f64,
    pub alt_msl_m: f64,
}

/// Every node that publishes events in `sc` (sensor nodes, then ground stations).
pub fn demo_nodes(sc: &Scenario) -> Result<Vec<DemoNode>, LinkError> {
    let o = sc.site.origin;
    let ll = LatLon {
        lat: o.lat,
        lon: o.lon,
    };
    let place = |p| -> Result<(f64, f64, f64), LinkError> {
        let (e, n, u) = resolve_position(o, p).map_err(LinkError::Scenario)?;
        let q = geo::from_enu(ll, e, n);
        Ok((q.lat, q.lon, o.alt_m + u))
    };
    let mut out = Vec::new();
    for (i, n) in sc.nodes.iter().enumerate() {
        let id = parse_node_id(&n.id).map_err(LinkError::Scenario)?;
        let (lat, lon, alt_msl_m) = place(&n.position)?;
        out.push(DemoNode {
            id,
            name: n.name.clone().unwrap_or_else(|| format!("node-{}", i + 1)),
            lat,
            lon,
            alt_msl_m,
        });
    }
    for g in &sc.gcs {
        let id = parse_node_id(&g.node_id).map_err(LinkError::Scenario)?;
        let (lat, lon, alt_msl_m) = place(&g.position)?;
        out.push(DemoNode {
            id,
            name: format!("gcs-{}", g.id),
            lat,
            lon,
            alt_msl_m,
        });
    }
    Ok(out)
}

/// A fresh random API token (32 hex characters from the operating system's generator).
pub fn random_token() -> Result<String, LinkError> {
    let mut b = [0u8; 16];
    getrandom::fill(&mut b).map_err(|e| LinkError::Random(e.to_string()))?;
    Ok(crate::sink::hex(&b))
}

/// True for a plain-TCP Zenoh endpoint on this machine (`tcp/127.0.0.1:<port>`,
/// `tcp/localhost:<port>`, `tcp/[::1]:<port>`). Without TLS the demo link is refused
/// anywhere else.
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

/// What [`server_config_toml`] writes besides the nodes.
#[derive(Clone, Debug)]
pub struct ServerConfigOptions {
    pub key_seed: u64,
    /// Zenoh endpoint the server listens on, e.g. `tcp/127.0.0.1:7447`.
    pub listen: String,
    pub site: String,
    /// HTTP address of the server.
    pub http_bind: String,
    pub db_path: String,
    /// (name, token, role) for `[[tokens]]`.
    pub tokens: Vec<(String, String, String)>,
}

fn toml_str(s: &str) -> String {
    toml::Value::String(s.to_owned()).to_string()
}

/// An `rfn-server` configuration for scenario `sc`: HTTP bind address, database,
/// tokens, a `[bus]` section and one `[[nodes]]` entry per publishing node with the
/// public half of its demonstration key.
pub fn server_config_toml(sc: &Scenario, o: &ServerConfigOptions) -> Result<String, LinkError> {
    let mut s = String::new();
    s.push_str(&format!(
        "# rfn-server configuration for the simulated fleet of scenario {:?}.\n\
         # Written by `rfn-sim demo --write-server-config`. Holds API tokens: keep it 0600.\n\
         # Node keys are demonstration keys derived from key seed {}: never use them for real nodes.\n\n",
        sc.scenario.name, o.key_seed
    ));
    s.push_str(&format!("bind = {}\n", toml_str(&o.http_bind)));
    s.push_str(&format!("db_path = {}\n\n", toml_str(&o.db_path)));
    s.push_str("[bus]\n");
    s.push_str(&format!("listen = {}\n", toml_str(&o.listen)));
    s.push_str(&format!("site = {}\n", toml_str(&o.site)));
    let org = sc.site.origin;
    s.push_str(&format!(
        "origin = {{ lat = {}, lon = {}, alt_m = {} }}\n",
        org.lat, org.lon, org.alt_m
    ));
    for (name, token, role) in &o.tokens {
        s.push_str(&format!(
            "\n[[tokens]]\nname = {}\ntoken = {}\nrole = {}\n",
            toml_str(name),
            toml_str(token),
            toml_str(role)
        ));
    }
    for n in demo_nodes(sc)? {
        let pk = demo_signer(o.key_seed, &n.id).verifying_key().to_bytes();
        s.push_str(&format!(
            "\n[[nodes]]\nid = {}\nname = {}\npublic_key = {}\nlat_e7 = {}\nlon_e7 = {}\nalt_dm = {}\n",
            toml_str(&n.id.to_string()),
            toml_str(&n.name),
            toml_str(&crate::sink::hex(&pk)),
            (n.lat * 1e7).round() as i64,
            (n.lon * 1e7).round() as i64,
            (n.alt_msl_m * 10.0).round() as i64,
        ));
    }
    Ok(s)
}

/// How [`run_demo`] connects and paces.
#[derive(Clone, Debug)]
pub struct DemoOptions {
    /// Zenoh endpoint of the server's router, e.g. `tcp/127.0.0.1:7447`.
    pub connect: String,
    pub site: String,
    pub key_seed: u64,
    /// Simulated seconds per real second; `None` runs as fast as possible.
    pub speed: Option<f64>,
    /// mTLS settings for a `tls/` endpoint (CA, client certificate and key).
    pub tls: Option<TlsConfig>,
    /// Offline queue file; `None` keeps it in memory.
    pub queue_path: Option<PathBuf>,
    /// First envelope sequence number of every node. Use a value above any earlier
    /// run against the same server (the CLI uses the wall clock in microseconds), or
    /// the server drops the envelopes as replays.
    pub seq_base: u64,
    /// After the last step, wait this long for the server to acknowledge everything.
    pub ack_wait: Duration,
}

/// What [`run_demo`] did.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DemoSummary {
    pub published: u64,
    pub per_kind: std::collections::BTreeMap<&'static str, u64>,
    pub simulated_ms: u64,
    pub publisher: Option<bus::publisher::PublisherStats>,
}

struct Sealer {
    key_seed: u64,
    seq_base: u64,
    signers: std::collections::BTreeMap<NodeId, (Signer, u64)>,
}

impl Sealer {
    fn seal(
        &mut self,
        node: NodeId,
        ts: Timestamp,
        ev: &Event,
    ) -> Result<rfn_types::Envelope, LinkError> {
        let (signer, next) = self
            .signers
            .entry(node)
            .or_insert_with(|| (demo_signer(self.key_seed, &node), self.seq_base));
        let env = signer.seal(node, *next, ts, ev)?;
        *next += 1;
        Ok(env)
    }
}

/// Run `sim` to its end and publish every event over the bus to the server, then
/// wait up to `opts.ack_wait` until the server has acknowledged all of them.
///
/// `on_step` is called after each step with the simulated time (ms), for progress.
pub async fn run_demo(
    sim: &mut Simulator,
    opts: &DemoOptions,
    mut on_step: impl FnMut(u64),
) -> Result<DemoSummary, LinkError> {
    let mut bus_cfg = BusConfig::hub(opts.connect.clone(), opts.tls.clone());
    bus_cfg.retry_init_ms = 200;
    bus_cfg.retry_max_ms = 2000;
    let mut pcfg = PublisherConfig::new(opts.site.clone(), opts.queue_path.clone());
    pcfg.poll_interval = Duration::from_millis(50);
    pcfg.ack_timeout = Duration::from_secs(3);
    let publisher = Publisher::connect(bus_cfg, pcfg)?;

    let mut sealer = Sealer {
        key_seed: opts.key_seed,
        seq_base: opts.seq_base,
        signers: Default::default(),
    };
    let mut summary = DemoSummary::default();
    let mut tick = opts.speed.map(|speed| {
        let period = Duration::from_secs_f64(sim.dt_ms() as f64 / 1000.0 / speed);
        let mut t = tokio::time::interval(period);
        t.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Delay);
        t
    });
    loop {
        if let Some(t) = tick.as_mut() {
            t.tick().await;
        }
        let mut batch = VecSink::default();
        if !sim.step(&mut batch) {
            break;
        }
        for e in batch.events {
            let env = sealer.seal(e.node, e.ts, &e.event)?;
            publisher.publish(&env).await?;
            summary.published += 1;
            *summary.per_kind.entry(event_kind(&e.event)).or_default() += 1;
        }
        on_step(sim.now_ms());
        if tick.is_none() {
            // Fast mode: let the drain task and the acks keep up.
            tokio::task::yield_now().await;
        }
    }
    summary.simulated_ms = sim.now_ms();

    let deadline = tokio::time::Instant::now() + opts.ack_wait;
    loop {
        let pending = publisher.pending()?;
        if pending == 0 {
            break;
        }
        if tokio::time::Instant::now() >= deadline {
            summary.publisher = Some(publisher.stats());
            publisher.close().await;
            return Err(LinkError::NotAcked(pending, opts.ack_wait));
        }
        tokio::time::sleep(Duration::from_millis(100)).await;
    }
    summary.publisher = Some(publisher.stats());
    if let Some(s) = publisher.session().cloned() {
        publisher.close().await;
        let _ = s.close().await;
    } else {
        publisher.close().await;
    }
    Ok(summary)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn two_drones() -> Scenario {
        let p = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../scenarios/link-health-demo.toml");
        Scenario::load(p).unwrap()
    }

    #[test]
    fn keys_are_reproducible_and_distinct() {
        let a = NodeId([1; 16]);
        let b = NodeId([2; 16]);
        let k = |s, n: &NodeId| demo_signer(s, n).verifying_key().to_bytes();
        assert_eq!(k(1, &a), k(1, &a));
        assert_ne!(k(1, &a), k(1, &b));
        assert_ne!(k(1, &a), k(2, &a));
    }

    #[test]
    fn server_config_lists_every_publisher_with_its_key() {
        let sc = two_drones();
        let text = server_config_toml(
            &sc,
            &ServerConfigOptions {
                key_seed: 7,
                listen: "tcp/127.0.0.1:7447".into(),
                site: "demo".into(),
                http_bind: "127.0.0.1:8080".into(),
                db_path: "rfn-demo.sqlite".into(),
                tokens: vec![(
                    "op".into(),
                    "0123456789abcdef0123".into(),
                    "operator".into(),
                )],
            },
        )
        .unwrap();
        let v: toml::Table = toml::from_str(&text).unwrap();
        let nodes = v["nodes"].as_array().unwrap();
        // Four sensor nodes and one ground station.
        assert_eq!(nodes.len(), 5);
        let gcs = parse_node_id("c1000000000000000000000000000001").unwrap();
        let want = crate::sink::hex(&demo_signer(7, &gcs).verifying_key().to_bytes());
        assert!(
            nodes
                .iter()
                .any(|n| n["public_key"].as_str() == Some(want.as_str()))
        );
        assert_eq!(v["bus"]["site"].as_str(), Some("demo"));
        assert_eq!(random_token().unwrap().len(), 32);
        assert!(is_loopback_tcp("tcp/127.0.0.1:7447") && is_loopback_tcp("tcp/[::1]:1"));
        assert!(!is_loopback_tcp("tcp/0.0.0.0:7447") && !is_loopback_tcp("tls/127.0.0.1:7447"));
        assert!(!is_loopback_tcp("tcp/10.0.0.1:7447") && !is_loopback_tcp("tcp/127.0.0.1"));
        assert_ne!(random_token().unwrap(), random_token().unwrap());
    }
}
