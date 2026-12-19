//! TOML configuration for `rfn-server`. See `rfn-server.example.toml`.

use std::net::SocketAddr;
use std::path::{Path, PathBuf};

use serde::Deserialize;
use store::RetentionPolicy;

use crate::auth::Role;

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Config {
    /// Listen address. Default `127.0.0.1:8080`.
    #[serde(default = "default_bind")]
    pub bind: SocketAddr,
    /// SQLite database path (`":memory:"` for a throwaway database).
    pub db_path: String,
    /// Built dashboard directory. If it holds `index.html` it is served at `/`;
    /// otherwise the built-in placeholder page is served.
    #[serde(default = "default_static_dir")]
    pub static_dir: PathBuf,
    #[serde(default)]
    pub retention: RetentionPolicy,
    /// How often the retention job runs, in seconds. Default 3600.
    #[serde(default = "default_retention_interval")]
    pub retention_interval_s: u64,
    /// Directory of raw IQ (SigMF) captures. If set, each retention run deletes expired
    /// captures there (R7, `sdr_source::retention::purge_expired`). Default: none.
    #[serde(default)]
    pub raw_iq_dir: Option<PathBuf>,
    /// Static API tokens. Phase 0-1 only; TODO(phase1): local accounts (argon2) and
    /// short-lived session cookies, OIDC later (plan 4.5).
    #[serde(default)]
    pub tokens: Vec<TokenConfig>,
    /// Nodes to register at startup.
    #[serde(default)]
    pub nodes: Vec<NodeConfig>,
    /// Zenoh ingest (`crate::bus_link`); off when absent.
    #[serde(default)]
    pub bus: Option<crate::bus_link::BusSection>,
}

#[derive(Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TokenConfig {
    /// Who holds the token; recorded as the actor in the audit log.
    pub name: String,
    /// The bearer token. At least 16 characters.
    pub token: String,
    pub role: Role,
}

impl std::fmt::Debug for TokenConfig {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("TokenConfig")
            .field("name", &self.name)
            .field("token", &"<redacted>")
            .field("role", &self.role)
            .finish()
    }
}

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct NodeConfig {
    /// NodeId, 32 hex chars.
    pub id: String,
    pub name: String,
    /// Ed25519 public key, 64 hex chars.
    pub public_key: String,
    pub lat_e7: Option<i32>,
    pub lon_e7: Option<i32>,
    pub alt_dm: Option<i32>,
}

fn default_bind() -> SocketAddr {
    SocketAddr::from(([127, 0, 0, 1], 8080))
}
fn default_static_dir() -> PathBuf {
    PathBuf::from("web/dist")
}
fn default_retention_interval() -> u64 {
    3600
}

/// Environment variable that allows `bind` on a non-loopback address. The server
/// speaks plain HTTP with bearer tokens (no TLS yet); exposing it beyond the host is
/// only safe behind a TLS-terminating reverse proxy or on an isolated network.
pub const ALLOW_PUBLIC_HTTP_ENV: &str = "RFN_ALLOW_PUBLIC_HTTP";

/// `true` if `RFN_ALLOW_PUBLIC_HTTP` holds exactly `1`.
pub fn public_http_allowed_by_env() -> bool {
    std::env::var(ALLOW_PUBLIC_HTTP_ENV).is_ok_and(|v| v == "1")
}

/// Startup check for the listen address. Loopback addresses (`127.0.0.0/8`, `::1`,
/// IPv4-mapped loopback) are always fine. Anything else (including `0.0.0.0` / `::`)
/// is refused unless `allow_public_http`; with it, returns `Ok(true)` and the caller
/// must log a loud warning.
pub fn check_bind(addr: SocketAddr, allow_public_http: bool) -> Result<bool, ConfigError> {
    if addr.ip().to_canonical().is_loopback() {
        return Ok(false);
    }
    if allow_public_http {
        return Ok(true);
    }
    Err(ConfigError::Invalid(format!(
        "bind = {addr} is not a loopback address. rfn-server speaks plain HTTP: bearer \
         tokens and data would cross the network unencrypted. Bind to 127.0.0.1 behind a \
         TLS reverse proxy, or set {ALLOW_PUBLIC_HTTP_ENV}=1 (or pass --allow-public-http) \
         if the network is trusted."
    )))
}

/// Minimum accepted token length.
pub const MIN_TOKEN_LEN: usize = 16;

#[derive(Debug, thiserror::Error)]
pub enum ConfigError {
    #[error("reading config: {0}")]
    Io(#[from] std::io::Error),
    #[error("parsing config: {0}")]
    Toml(#[from] toml::de::Error),
    #[error("invalid config: {0}")]
    Invalid(String),
}

impl Config {
    pub fn from_toml_str(s: &str) -> Result<Self, ConfigError> {
        let c: Config = toml::from_str(s)?;
        c.validate()?;
        Ok(c)
    }

    pub fn load(path: &Path) -> Result<Self, ConfigError> {
        warn_if_world_readable(path);
        let c = Self::from_toml_str(&std::fs::read_to_string(path)?)?;
        if let Some(t) = c.tokens.iter().find(|t| t.token.contains("change-me")) {
            return Err(ConfigError::Invalid(format!(
                "token for '{}' is still the example value",
                t.name
            )));
        }
        Ok(c)
    }

    fn validate(&self) -> Result<(), ConfigError> {
        let mut seen = std::collections::HashSet::new();
        for t in &self.tokens {
            if t.token.len() < MIN_TOKEN_LEN {
                return Err(ConfigError::Invalid(format!(
                    "token for '{}' is shorter than {MIN_TOKEN_LEN} chars",
                    t.name
                )));
            }
            if t.name.trim().is_empty() {
                return Err(ConfigError::Invalid("token name must not be empty".into()));
            }
            if !seen.insert(t.token.as_str()) {
                return Err(ConfigError::Invalid(format!(
                    "token for '{}' is used twice",
                    t.name
                )));
            }
        }
        for n in &self.nodes {
            n.node_id()?;
            n.public_key()?;
        }
        if self.retention_interval_s == 0 {
            return Err(ConfigError::Invalid(
                "retention_interval_s must be > 0".into(),
            ));
        }
        if let Some(b) = &self.bus {
            b.validate().map_err(ConfigError::Invalid)?;
        }
        Ok(())
    }
}

impl NodeConfig {
    pub fn node_id(&self) -> Result<rfn_types::NodeId, ConfigError> {
        let mut b = [0u8; 16];
        hex::decode_to_slice(&self.id, &mut b)
            .map_err(|e| ConfigError::Invalid(format!("node id '{}': {e}", self.id)))?;
        Ok(rfn_types::NodeId(b))
    }
    pub fn public_key(&self) -> Result<[u8; 32], ConfigError> {
        let mut b = [0u8; 32];
        hex::decode_to_slice(&self.public_key, &mut b).map_err(|e| {
            ConfigError::Invalid(format!("public key of node '{}': {e}", self.name))
        })?;
        Ok(b)
    }
}

#[cfg(unix)]
fn warn_if_world_readable(path: &Path) {
    use std::os::unix::fs::PermissionsExt;
    if let Ok(m) = std::fs::metadata(path)
        && m.permissions().mode() & 0o077 != 0
    {
        tracing::warn!(path = %path.display(), "config file holds API tokens but is readable by group/others; chmod 600 it");
    }
}
#[cfg(not(unix))]
fn warn_if_world_readable(_path: &Path) {}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_example_config() {
        let c = Config::from_toml_str(include_str!("../rfn-server.example.toml")).unwrap();
        assert_eq!(c.retention.personal_info_days, 7);
        assert_eq!(c.retention.detections_days, 30);
        assert_eq!(c.tokens.len(), 4);
        assert_eq!(c.nodes.len(), 1);
        assert!(!format!("{:?}", c.tokens[0]).contains(&c.tokens[0].token));
    }

    #[test]
    fn bind_check_refuses_public_http_without_opt_in() {
        let ok_loopback = [
            "127.0.0.1:8080",
            "127.1.2.3:80",
            "[::1]:8080",
            "[::ffff:127.0.0.1]:8080",
        ];
        for a in ok_loopback {
            assert!(!check_bind(a.parse().unwrap(), false).unwrap(), "{a}");
            assert!(!check_bind(a.parse().unwrap(), true).unwrap(), "{a}");
        }
        let public = [
            "0.0.0.0:8080",
            "[::]:8080",
            "192.168.1.10:8080",
            "10.0.0.1:443",
            "[2001:db8::1]:8080",
            "[::ffff:192.0.2.1]:8080",
        ];
        for a in public {
            assert!(
                matches!(
                    check_bind(a.parse().unwrap(), false),
                    Err(ConfigError::Invalid(ref m)) if m.contains(ALLOW_PUBLIC_HTTP_ENV)
                ),
                "{a}"
            );
            // With the opt-in it starts, flagged for a warning.
            assert!(check_bind(a.parse().unwrap(), true).unwrap(), "{a}");
        }
        // The default bind passes without opt-in.
        assert!(!check_bind(default_bind(), false).unwrap());
    }

    #[test]
    fn raw_iq_dir_defaults_to_none() {
        let c = Config::from_toml_str("db_path = \":memory:\"").unwrap();
        assert_eq!(c.raw_iq_dir, None);
        let c =
            Config::from_toml_str("db_path = \"x\"\nraw_iq_dir = \"/var/lib/rfn/iq\"\n").unwrap();
        assert_eq!(c.raw_iq_dir, Some(PathBuf::from("/var/lib/rfn/iq")));
    }

    #[test]
    fn defaults_and_validation() {
        let c = Config::from_toml_str("db_path = \":memory:\"").unwrap();
        assert_eq!(c.bind, default_bind());
        assert_eq!(c.retention, RetentionPolicy::default());
        let short =
            "db_path = \"x\"\n[[tokens]]\nname = \"a\"\ntoken = \"short\"\nrole = \"viewer\"\n";
        assert!(matches!(
            Config::from_toml_str(short),
            Err(ConfigError::Invalid(_))
        ));
        let bad_role = "db_path = \"x\"\n[[tokens]]\nname = \"a\"\ntoken = \"0123456789abcdef\"\nrole = \"root\"\n";
        assert!(Config::from_toml_str(bad_role).is_err());
        let custom = "db_path = \"x\"\n[retention]\npersonal_info_days = 3\n";
        let c = Config::from_toml_str(custom).unwrap();
        assert_eq!(c.retention.personal_info_days, 3);
        assert_eq!(c.retention.detections_days, 30);
    }
}
