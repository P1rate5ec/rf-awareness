//! [`BusConfig`] -> zenoh `Config` (as a JSON value), for hubs (client mode), the server
//! (router mode) and tests (peer mode). TLS/mTLS fields and an optional deny-by-default ACL
//! whose subjects are certificate common names (CN = NodeId hex).

use crate::BusError;
use crate::keys::{self, Stream};
use rfn_types::NodeId;
use serde_json::{Value, json};
use std::path::PathBuf;

/// Zenoh session mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    /// Hub: connects to the server's router.
    Client,
    /// Peer-to-peer (tests; Phase 2 hub-to-hub).
    Peer,
    /// Server: embedded router.
    Router,
}

impl Mode {
    fn as_str(self) -> &'static str {
        match self {
            Mode::Client => "client",
            Mode::Peer => "peer",
            Mode::Router => "router",
        }
    }
}

/// TLS link settings (`transport.link.tls`). Paths point at PEM files.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TlsConfig {
    /// Private CA that signs every server and node certificate.
    pub root_ca_certificate: PathBuf,
    /// Require client certificates (mutual TLS). Needed for CN-based ACL subjects.
    pub enable_mtls: bool,
    pub connect_certificate: Option<PathBuf>,
    pub connect_private_key: Option<PathBuf>,
    pub listen_certificate: Option<PathBuf>,
    pub listen_private_key: Option<PathBuf>,
    /// Check the server certificate SAN against the connect address (default true).
    pub verify_name_on_connect: bool,
    /// Close links when the peer certificate expires (default true: leaf certs live 90 days).
    pub close_link_on_expiration: bool,
}

impl TlsConfig {
    /// mTLS with the given CA, everything else unset.
    pub fn mtls(root_ca_certificate: impl Into<PathBuf>) -> Self {
        Self {
            root_ca_certificate: root_ca_certificate.into(),
            enable_mtls: true,
            connect_certificate: None,
            connect_private_key: None,
            listen_certificate: None,
            listen_private_key: None,
            verify_name_on_connect: true,
            close_link_on_expiration: true,
        }
    }
    pub fn with_connect(mut self, cert: impl Into<PathBuf>, key: impl Into<PathBuf>) -> Self {
        self.connect_certificate = Some(cert.into());
        self.connect_private_key = Some(key.into());
        self
    }
    pub fn with_listen(mut self, cert: impl Into<PathBuf>, key: impl Into<PathBuf>) -> Self {
        self.listen_certificate = Some(cert.into());
        self.listen_private_key = Some(key.into());
        self
    }

    fn to_json(&self) -> Value {
        let mut m = serde_json::Map::new();
        let p = |p: &PathBuf| Value::String(p.to_string_lossy().into_owned());
        m.insert("root_ca_certificate".into(), p(&self.root_ca_certificate));
        m.insert("enable_mtls".into(), Value::Bool(self.enable_mtls));
        for (k, v) in [
            ("connect_certificate", &self.connect_certificate),
            ("connect_private_key", &self.connect_private_key),
            ("listen_certificate", &self.listen_certificate),
            ("listen_private_key", &self.listen_private_key),
        ] {
            if let Some(v) = v {
                m.insert(k.into(), p(v));
            }
        }
        m.insert(
            "verify_name_on_connect".into(),
            Value::Bool(self.verify_name_on_connect),
        );
        m.insert(
            "close_link_on_expiration".into(),
            Value::Bool(self.close_link_on_expiration),
        );
        Value::Object(m)
    }
}

/// ACL entry for one hub: its certificate CN and the node ids it may publish for
/// (its own id plus the ESP32 nodes attached to it).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct HubAcl {
    pub cert_cn: String,
    pub nodes: Vec<NodeId>,
}

impl HubAcl {
    /// A hub whose CN is its own node id and that publishes for itself plus `extra` nodes.
    pub fn for_node(hub: NodeId, extra: &[NodeId]) -> Self {
        let mut nodes = vec![hub];
        nodes.extend_from_slice(extra);
        Self {
            cert_cn: keys::node_hex(&hub),
            nodes,
        }
    }
}

/// Router access control. Generated with `default_permission: deny`.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct AclConfig {
    pub site: String,
    /// Hubs: `put` only on their own nodes' uplink keys; subscribe only to their `ack`/`cfg`.
    pub hubs: Vec<HubAcl>,
    /// Read-only consumers (dashboards, MQTT bridge): subscribe to non-personal streams
    /// (`det`, `psd`, `health`) of every node. `rid` is excluded (it carries `PersonalInfo`).
    pub readers: Vec<String>,
    /// Full access to `rfn/v1/{site}/**` (e.g. a server ingest process connecting to zenohd).
    pub servers: Vec<String>,
}

fn rule(id: &str, messages: &[&str], flows: &[&str], key_exprs: Vec<String>) -> Value {
    json!({ "id": id, "messages": messages, "flows": flows, "permission": "allow", "key_exprs": key_exprs })
}

impl AclConfig {
    /// The `access_control` section.
    pub fn to_json(&self) -> Result<Value, BusError> {
        keys::validate_site(&self.site)?;
        let mut rules = Vec::new();
        let mut subjects = Vec::new();
        let mut policies = Vec::new();
        for (i, hub) in self.hubs.iter().enumerate() {
            if hub.cert_cn.trim().is_empty() || hub.nodes.is_empty() {
                return Err(BusError::Config(format!(
                    "hub ACL {i} needs a CN and at least one node"
                )));
            }
            let up: Vec<String> = hub
                .nodes
                .iter()
                .flat_map(|n| {
                    Stream::UPLINK
                        .into_iter()
                        .map(move |s| keys::key(&self.site, n, s))
                })
                .collect();
            let down: Vec<String> = hub
                .nodes
                .iter()
                .flat_map(|n| {
                    [Stream::Ack, Stream::Cfg]
                        .into_iter()
                        .map(move |s| keys::key(&self.site, n, s))
                })
                .collect();
            let (r_put, r_sub, r_recv, subj) = (
                format!("hub{i}-put"),
                format!("hub{i}-sub"),
                format!("hub{i}-recv"),
                format!("hub{i}"),
            );
            rules.push(rule(&r_put, &["put"], &["ingress"], up));
            rules.push(rule(
                &r_sub,
                &["declare_subscriber"],
                &["ingress"],
                down.clone(),
            ));
            rules.push(rule(&r_recv, &["put"], &["egress"], down));
            subjects.push(json!({ "id": subj, "cert_common_names": [hub.cert_cn] }));
            policies.push(json!({ "id": format!("hub{i}"), "rules": [r_put, r_sub, r_recv], "subjects": [subj] }));
        }
        if !self.readers.is_empty() {
            let ks: Vec<String> = Stream::NON_PERSONAL
                .into_iter()
                .map(|s| keys::site_stream(&self.site, s))
                .collect();
            rules.push(rule(
                "readers-sub",
                &["declare_subscriber"],
                &["ingress"],
                ks.clone(),
            ));
            rules.push(rule("readers-recv", &["put"], &["egress"], ks));
            subjects.push(json!({ "id": "readers", "cert_common_names": self.readers }));
            policies.push(json!({ "id": "readers", "rules": ["readers-sub", "readers-recv"], "subjects": ["readers"] }));
        }
        if !self.servers.is_empty() {
            rules.push(rule(
                "servers-all",
                &[
                    "put",
                    "delete",
                    "declare_subscriber",
                    "query",
                    "reply",
                    "declare_queryable",
                ],
                &["ingress", "egress"],
                vec![keys::site_all(&self.site)],
            ));
            subjects.push(json!({ "id": "servers", "cert_common_names": self.servers }));
            policies.push(
                json!({ "id": "servers", "rules": ["servers-all"], "subjects": ["servers"] }),
            );
        }
        Ok(json!({
            "enabled": true,
            "default_permission": "deny",
            "rules": rules,
            "subjects": subjects,
            "policies": policies,
        }))
    }
}

/// Transport settings for one zenoh session.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BusConfig {
    pub mode: Mode,
    /// e.g. `tls/server.example:7447`.
    pub connect: Vec<String>,
    /// e.g. `tls/0.0.0.0:7447`.
    pub listen: Vec<String>,
    pub tls: Option<TlsConfig>,
    pub acl: Option<AclConfig>,
    /// Multicast scouting (off by default: endpoints are explicit).
    pub multicast_scouting: bool,
    /// Connect retry backoff.
    pub retry_init_ms: u64,
    pub retry_max_ms: u64,
    /// Link lease (zenoh default 10 s). Lower values detect dead links faster.
    pub lease_ms: Option<u64>,
}

impl BusConfig {
    /// Hub: client mode, connects to the server router.
    pub fn hub(router: impl Into<String>, tls: Option<TlsConfig>) -> Self {
        Self {
            mode: Mode::Client,
            connect: vec![router.into()],
            listen: vec![],
            tls,
            acl: None,
            multicast_scouting: false,
            retry_init_ms: 1000,
            retry_max_ms: 4000,
            lease_ms: None,
        }
    }

    /// Server: router mode with an optional ACL.
    pub fn server(
        listen: impl Into<String>,
        tls: Option<TlsConfig>,
        acl: Option<AclConfig>,
    ) -> Self {
        Self {
            mode: Mode::Router,
            connect: vec![],
            listen: vec![listen.into()],
            acl,
            ..Self::hub("", tls)
        }
    }

    /// Peer mode (tests, Phase 2 hub-to-hub).
    pub fn peer(listen: Vec<String>, connect: Vec<String>, tls: Option<TlsConfig>) -> Self {
        Self {
            mode: Mode::Peer,
            connect,
            listen,
            ..Self::hub("", tls)
        }
    }

    fn validate(&self) -> Result<(), BusError> {
        if let Some(acl) = &self.acl {
            if self.mode == Mode::Client {
                return Err(BusError::Config(
                    "ACL is enforced by routers/peers, not clients".into(),
                ));
            }
            let mtls = self.tls.as_ref().is_some_and(|t| t.enable_mtls);
            if !mtls {
                return Err(BusError::Config(
                    "ACL subjects are cert CNs: enable_mtls is required".into(),
                ));
            }
            keys::validate_site(&acl.site)?;
        }
        if let Some(t) = &self.tls {
            if t.connect_certificate.is_some() != t.connect_private_key.is_some()
                || t.listen_certificate.is_some() != t.listen_private_key.is_some()
            {
                return Err(BusError::Config(
                    "certificate and private key must be set together".into(),
                ));
            }
            if !self.listen.is_empty() && t.listen_certificate.is_none() {
                return Err(BusError::Config(
                    "TLS listener needs listen_certificate/listen_private_key".into(),
                ));
            }
            if t.enable_mtls && !self.connect.is_empty() && t.connect_certificate.is_none() {
                return Err(BusError::Config(
                    "mTLS connect needs connect_certificate/connect_private_key".into(),
                ));
            }
            if self
                .connect
                .iter()
                .chain(&self.listen)
                .any(|e| !e.starts_with("tls/") && !e.starts_with("quic/"))
            {
                return Err(BusError::Config(
                    "TLS configured but an endpoint is not tls/ or quic/".into(),
                ));
            }
        }
        Ok(())
    }

    /// The zenoh configuration as a JSON value (JSON is valid JSON5).
    pub fn to_json(&self) -> Result<Value, BusError> {
        self.validate()?;
        let retry = json!({
            "period_init_ms": self.retry_init_ms,
            "period_max_ms": self.retry_max_ms,
            "period_increase_factor": 2,
        });
        let mut v = json!({
            "mode": self.mode.as_str(),
            "connect": {
                "endpoints": self.connect,
                // Hubs must keep running (and buffering) while the server is unreachable.
                "exit_on_failure": false,
                "timeout_ms": 0,
                "retry": retry,
            },
            "listen": { "endpoints": self.listen },
            "scouting": {
                "multicast": { "enabled": self.multicast_scouting },
                "gossip": { "enabled": self.mode != Mode::Client },
            },
        });
        if let Some(t) = &self.tls {
            v["transport"] = json!({ "link": { "tls": t.to_json() } });
        }
        if let Some(lease) = self.lease_ms {
            if v.get("transport").is_none() {
                v["transport"] = json!({ "link": {} });
            }
            v["transport"]["link"]["tx"] = json!({ "lease": lease });
        }
        if let Some(acl) = &self.acl {
            v["access_control"] = acl.to_json()?;
        }
        Ok(v)
    }

    /// Build the zenoh `Config`.
    pub fn to_zenoh(&self) -> Result<zenoh::Config, BusError> {
        let s = self.to_json()?.to_string();
        zenoh::Config::from_json5(&s).map_err(|e| BusError::Config(e.to_string()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const HUB: NodeId = NodeId([0x11; 16]);
    const ESP: NodeId = NodeId([0x22; 16]);

    fn server_tls() -> TlsConfig {
        TlsConfig::mtls("/pki/ca.pem").with_listen("/pki/server.pem", "/pki/server.key")
    }

    #[test]
    fn hub_client_json() {
        let tls = TlsConfig::mtls("/pki/ca.pem").with_connect("/pki/hub.pem", "/pki/hub.key");
        let v = BusConfig::hub("tls/server.local:7447", Some(tls))
            .to_json()
            .unwrap();
        assert_eq!(
            v,
            json!({
                "mode": "client",
                "connect": {
                    "endpoints": ["tls/server.local:7447"],
                    "exit_on_failure": false,
                    "timeout_ms": 0,
                    "retry": { "period_init_ms": 1000, "period_max_ms": 4000, "period_increase_factor": 2 }
                },
                "listen": { "endpoints": [] },
                "scouting": { "multicast": { "enabled": false }, "gossip": { "enabled": false } },
                "transport": { "link": { "tls": {
                    "root_ca_certificate": "/pki/ca.pem",
                    "enable_mtls": true,
                    "connect_certificate": "/pki/hub.pem",
                    "connect_private_key": "/pki/hub.key",
                    "verify_name_on_connect": true,
                    "close_link_on_expiration": true
                } } }
            })
        );
        BusConfig::hub("tls/server.local:7447", None)
            .to_zenoh()
            .unwrap();
    }

    #[test]
    fn server_acl_json() {
        let acl = AclConfig {
            site: "s1".into(),
            hubs: vec![HubAcl::for_node(HUB, &[ESP])],
            readers: vec!["dashboard".into()],
            servers: vec![],
        };
        let v = BusConfig::server("tls/0.0.0.0:7447", Some(server_tls()), Some(acl))
            .to_json()
            .unwrap();
        assert_eq!(v["mode"], "router");
        assert_eq!(v["listen"]["endpoints"], json!(["tls/0.0.0.0:7447"]));
        let ac = &v["access_control"];
        assert_eq!(ac["enabled"], true);
        assert_eq!(ac["default_permission"], "deny");
        let h = "11111111111111111111111111111111";
        let e = "22222222222222222222222222222222";
        assert_eq!(
            ac["subjects"][0],
            json!({ "id": "hub0", "cert_common_names": [h] })
        );
        assert_eq!(
            ac["rules"][0],
            json!({
                "id": "hub0-put", "messages": ["put"], "flows": ["ingress"], "permission": "allow",
                "key_exprs": [
                    format!("rfn/v1/s1/{h}/rid"), format!("rfn/v1/s1/{h}/det"),
                    format!("rfn/v1/s1/{h}/psd"), format!("rfn/v1/s1/{h}/health"),
                    format!("rfn/v1/s1/{h}/link"),
                    format!("rfn/v1/s1/{e}/rid"), format!("rfn/v1/s1/{e}/det"),
                    format!("rfn/v1/s1/{e}/psd"), format!("rfn/v1/s1/{e}/health"),
                    format!("rfn/v1/s1/{e}/link"),
                ]
            })
        );
        let down = json!([
            format!("rfn/v1/s1/{h}/ack"),
            format!("rfn/v1/s1/{h}/cfg"),
            format!("rfn/v1/s1/{e}/ack"),
            format!("rfn/v1/s1/{e}/cfg"),
        ]);
        assert_eq!(ac["rules"][1]["messages"], json!(["declare_subscriber"]));
        assert_eq!(ac["rules"][1]["flows"], json!(["ingress"]));
        assert_eq!(ac["rules"][1]["key_exprs"], down);
        assert_eq!(ac["rules"][2]["messages"], json!(["put"]));
        assert_eq!(ac["rules"][2]["flows"], json!(["egress"]));
        assert_eq!(ac["rules"][2]["key_exprs"], down);
        assert_eq!(
            ac["policies"][0],
            json!({ "id": "hub0", "rules": ["hub0-put", "hub0-sub", "hub0-recv"], "subjects": ["hub0"] })
        );
        // Readers: no rid (personal information).
        assert_eq!(
            ac["rules"][3]["key_exprs"],
            json!(["rfn/v1/s1/*/det", "rfn/v1/s1/*/psd", "rfn/v1/s1/*/health"])
        );
        assert_eq!(
            ac["subjects"][1],
            json!({ "id": "readers", "cert_common_names": ["dashboard"] })
        );
        // No rule anywhere grants a wildcard put.
        for r in ac["rules"].as_array().unwrap() {
            if r["messages"].as_array().unwrap().contains(&json!("put"))
                && r["flows"] == json!(["ingress"])
            {
                for k in r["key_exprs"].as_array().unwrap() {
                    assert!(!k.as_str().unwrap().contains('*'));
                }
            }
        }
    }

    #[test]
    fn generated_configs_parse_in_zenoh() {
        let acl = AclConfig {
            site: "s1".into(),
            hubs: vec![HubAcl::for_node(HUB, &[])],
            readers: vec![],
            servers: vec!["srv".into()],
        };
        BusConfig::server("tls/0.0.0.0:7447", Some(server_tls()), Some(acl))
            .to_zenoh()
            .unwrap();
        let mut p = BusConfig::peer(vec!["tcp/127.0.0.1:0".into()], vec![], None);
        p.lease_ms = Some(2000);
        let v = p.to_json().unwrap();
        assert_eq!(v["transport"]["link"]["tx"]["lease"], 2000);
        p.to_zenoh().unwrap();
    }

    #[test]
    fn validation() {
        // ACL without mTLS is useless (CN subjects never match).
        let acl = AclConfig {
            site: "s".into(),
            hubs: vec![HubAcl::for_node(HUB, &[])],
            ..Default::default()
        };
        assert!(
            BusConfig::server("tcp/0.0.0.0:7447", None, Some(acl.clone()))
                .to_json()
                .is_err()
        );
        // Bad site.
        let bad = AclConfig {
            site: "a/*".into(),
            ..acl.clone()
        };
        assert!(
            BusConfig::server("tls/0.0.0.0:7447", Some(server_tls()), Some(bad))
                .to_json()
                .is_err()
        );
        // TLS with a tcp endpoint.
        assert!(
            BusConfig::server("tcp/0.0.0.0:7447", Some(server_tls()), None)
                .to_json()
                .is_err()
        );
        // mTLS client without a client cert.
        assert!(
            BusConfig::hub("tls/x:7447", Some(TlsConfig::mtls("/ca.pem")))
                .to_json()
                .is_err()
        );
        // Client with ACL.
        let mut c = BusConfig::hub(
            "tls/x:7447",
            Some(TlsConfig::mtls("/ca.pem").with_connect("/a", "/b")),
        );
        c.acl = Some(acl);
        assert!(c.to_json().is_err());
    }
}
