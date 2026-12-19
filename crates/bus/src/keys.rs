//! Key-expression scheme `rfn/v1/{site}/{node}/{stream}` (plan 4.4), node rendered as
//! 32 lowercase hex characters (the same string as the node's TLS certificate CN).

use crate::BusError;
use rfn_types::{Event, NodeId, keys};

/// One stream under a node.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Stream {
    /// Remote ID observations (contain `PersonalInfo` fields: not for read-only consumers).
    Rid,
    /// RF detections and floor-rise events.
    Det,
    /// Decimated spectrum / channel occupancy telemetry (<= 1 Hz). Best effort, droppable.
    Psd,
    /// Node health.
    Health,
    /// Server -> node configuration (signed).
    Cfg,
    /// Server -> hub delivery ack (highest verified seq).
    Ack,
    /// Own-link and GNSS telemetry from friendly vehicles, and link-health scores (plan 14).
    Link,
}

impl Stream {
    pub const ALL: [Stream; 7] = [
        Stream::Rid,
        Stream::Det,
        Stream::Psd,
        Stream::Health,
        Stream::Cfg,
        Stream::Ack,
        Stream::Link,
    ];
    /// Streams a hub publishes on.
    pub const UPLINK: [Stream; 5] = [
        Stream::Rid,
        Stream::Det,
        Stream::Psd,
        Stream::Health,
        Stream::Link,
    ];
    /// Streams without personal information (safe for dashboards / the MQTT bridge).
    pub const NON_PERSONAL: [Stream; 3] = [Stream::Det, Stream::Psd, Stream::Health];

    pub fn as_str(self) -> &'static str {
        match self {
            Stream::Rid => keys::STREAM_RID,
            Stream::Det => keys::STREAM_DET,
            Stream::Psd => keys::STREAM_PSD,
            Stream::Health => keys::STREAM_HEALTH,
            Stream::Cfg => keys::STREAM_CFG,
            Stream::Ack => keys::STREAM_ACK,
            Stream::Link => keys::STREAM_LINK,
        }
    }

    pub fn parse(s: &str) -> Option<Stream> {
        Stream::ALL.into_iter().find(|st| st.as_str() == s)
    }

    /// The stream an event is published on.
    ///
    /// `ChannelStats` (ESP32 per-channel counters) is periodic occupancy telemetry, so it goes
    /// on `psd` (best effort) rather than `det`.
    pub fn for_event(ev: &Event) -> Stream {
        match ev {
            Event::RidObservation(_) => Stream::Rid,
            Event::RfDetection(_) | Event::FloorRise(_) => Stream::Det,
            Event::ChannelStats(_) => Stream::Psd,
            Event::Health(_) => Stream::Health,
            Event::LinkTelemetry(_) | Event::GnssStatus(_) | Event::LinkHealth(_) => Stream::Link,
        }
    }

    /// Best-effort streams are dropped first from the offline queue and under congestion.
    pub fn is_best_effort(self) -> bool {
        matches!(self, Stream::Psd)
    }
}

/// Render a node id as 32 lowercase hex characters.
pub fn node_hex(node: &NodeId) -> String {
    node.to_string()
}

/// Parse 32 hex characters back into a node id.
pub fn parse_node_hex(s: &str) -> Option<NodeId> {
    if s.len() != 32
        || !s
            .bytes()
            .all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b))
    {
        return None;
    }
    let mut out = [0u8; 16];
    for (i, o) in out.iter_mut().enumerate() {
        *o = u8::from_str_radix(&s[2 * i..2 * i + 2], 16).ok()?;
    }
    Some(NodeId(out))
}

/// Validate a site name: one non-empty chunk, `[A-Za-z0-9_-]` only (no wildcards or `/`).
pub fn validate_site(site: &str) -> Result<(), BusError> {
    if site.is_empty()
        || !site
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || b == b'_' || b == b'-')
    {
        return Err(BusError::InvalidKey(format!("invalid site name {site:?}")));
    }
    Ok(())
}

/// `rfn/v1/{site}/{node}/{stream}`.
pub fn key(site: &str, node: &NodeId, stream: Stream) -> String {
    format!(
        "{}/{site}/{}/{}",
        keys::PREFIX,
        node_hex(node),
        stream.as_str()
    )
}

/// `rfn/v1/{site}/{node}/**` (everything for one node).
pub fn node_all(site: &str, node: &NodeId) -> String {
    format!("{}/{site}/{}/**", keys::PREFIX, node_hex(node))
}

/// `rfn/v1/{site}/**` (server subscription).
pub fn site_all(site: &str) -> String {
    format!("{}/{site}/**", keys::PREFIX)
}

/// `rfn/v1/{site}/*/{stream}` (one stream for every node).
pub fn site_stream(site: &str, stream: Stream) -> String {
    format!("{}/{site}/*/{}", keys::PREFIX, stream.as_str())
}

/// Parsed concrete key.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ParsedKey<'a> {
    pub site: &'a str,
    pub node: NodeId,
    pub stream: Stream,
}

/// Parse a concrete key `rfn/v1/{site}/{node}/{stream}`.
pub fn parse_key(k: &str) -> Option<ParsedKey<'_>> {
    let rest = k.strip_prefix(keys::PREFIX)?.strip_prefix('/')?;
    let mut it = rest.split('/');
    let site = it.next()?;
    let node = parse_node_hex(it.next()?)?;
    let stream = Stream::parse(it.next()?)?;
    if it.next().is_some() || validate_site(site).is_err() {
        return None;
    }
    Some(ParsedKey { site, node, stream })
}

#[cfg(test)]
mod tests {
    use super::*;

    const N: NodeId = NodeId([
        0xde, 0xad, 0xbe, 0xef, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 0xff,
    ]);

    #[test]
    fn builds_and_parses() {
        let k = key("site-1", &N, Stream::Det);
        assert_eq!(k, "rfn/v1/site-1/deadbeef000102030405060708090aff/det");
        let p = parse_key(&k).unwrap();
        assert_eq!(
            p,
            ParsedKey {
                site: "site-1",
                node: N,
                stream: Stream::Det
            }
        );
        assert_eq!(site_all("s"), "rfn/v1/s/**");
        assert_eq!(
            node_all("s", &N),
            "rfn/v1/s/deadbeef000102030405060708090aff/**"
        );
        assert_eq!(site_stream("s", Stream::Ack), "rfn/v1/s/*/ack");
        for s in Stream::ALL {
            assert_eq!(Stream::parse(s.as_str()), Some(s));
        }
        // All built keys are valid zenoh key expressions.
        for k in [
            key("s", &N, Stream::Psd),
            site_all("s"),
            node_all("s", &N),
            site_stream("s", Stream::Rid),
        ] {
            zenoh::key_expr::KeyExpr::try_from(k).unwrap();
        }
    }

    #[test]
    fn rejects_bad() {
        assert!(parse_key("rfn/v1/s/deadbeef/det").is_none());
        assert!(parse_key("rfn/v1/s/deadbeef000102030405060708090aff/xyz").is_none());
        assert!(parse_key("rfn/v1/s/deadbeef000102030405060708090aff/det/extra").is_none());
        assert!(parse_key("rfn/v2/s/deadbeef000102030405060708090aff/det").is_none());
        assert!(parse_node_hex("zz").is_none());
        assert!(
            parse_node_hex("DEADBEEF000102030405060708090AFF").is_none(),
            "CN form is lowercase only"
        );
        assert!(validate_site("a/b").is_err());
        assert!(validate_site("*").is_err());
        assert!(validate_site("").is_err());
        assert!(validate_site("north_field-2").is_ok());
    }
}
