//! Versioned wire schema for the RF awareness system (`rfn/v1`).
//!
//! Design rules enforced here (see 13-rf-implementation-plan.md, section 2):
//! - R1: no event carries a payload from a third-party frame. Only decoded Remote ID
//!   fields (public broadcast) and metadata (band, power, timing, counters).
//! - R5: operator ID and controller/operator location are wrapped in [`PersonalInfo`].
//!
//! Compatibility rules: enum variants are only ever appended; any field change bumps
//! [`SCHEMA_VERSION`]; golden tests lock the byte encoding.
#![cfg_attr(not(any(feature = "std", test)), no_std)]

use core::fmt;
use heapless::{String, Vec};
use serde::{Deserialize, Serialize};

/// Outer envelope format version. Stable forever.
pub const ENVELOPE_VERSION: u8 = 1;
/// Payload schema version (id 1 = `Event` v1).
pub const SCHEMA_VERSION: u16 = 1;
/// Max postcard-encoded payload size carried in an envelope.
pub const MAX_PAYLOAD: usize = 512;

/// 16-byte node identifier. Also the TLS certificate common name (hex).
#[derive(Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub struct NodeId(pub [u8; 16]);

impl fmt::Debug for NodeId {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        for b in self.0 {
            write!(f, "{b:02x}")?;
        }
        Ok(())
    }
}
impl fmt::Display for NodeId {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        fmt::Debug::fmt(self, f)
    }
}

/// How much a timestamp can be trusted.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum TimeQuality {
    /// Disciplined by GNSS PPS.
    Pps,
    /// Synced via NTP/SNTP.
    Ntp,
    /// Free-running local clock; use for ordering only.
    Free,
}

/// UTC time in nanoseconds since the Unix epoch, with its quality.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Timestamp {
    pub unix_ns: u64,
    pub quality: TimeQuality,
}

/// Wrapper for personal information (PIPEDA): operator ID, controller location.
///
/// `Debug`/`Display` never reveal the value. Reading it requires an explicit call to
/// [`PersonalInfo::expose`], which server code must route through the audited path.
#[derive(Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(transparent)]
pub struct PersonalInfo<T>(T);

impl<T> PersonalInfo<T> {
    pub const fn new(v: T) -> Self {
        Self(v)
    }
    /// Access the value. Server code must call this only via the audit layer (R5).
    pub fn expose(&self) -> &T {
        &self.0
    }
    pub fn into_inner(self) -> T {
        self.0
    }
}
impl<T> fmt::Debug for PersonalInfo<T> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("PersonalInfo(<redacted>)")
    }
}

/// WGS-84 position. Lat/lon in 1e-7 degrees, altitude in decimetres (WGS-84 HAE).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct GeoPoint {
    pub lat_e7: i32,
    pub lon_e7: i32,
    pub alt_dm: Option<i32>,
}

/// Which radio transport a Remote ID message arrived on.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum RidTransport {
    BleLegacy,
    BleLongRange,
    WifiBeacon,
    WifiNan,
}

/// ASTM F3411 UA ID type.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum UasIdType {
    None,
    SerialNumber,
    CaaRegistration,
    UtmAssigned,
    SpecificSession,
    Other(u8),
}

/// One decoded Remote ID observation (public broadcast, R2).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RidObs {
    pub transport: RidTransport,
    pub rssi_dbm: i8,
    pub channel: u8,
    pub uas_id_type: UasIdType,
    /// UAS ID (serial / session id). Up to 20 ASCII chars per F3411.
    pub uas_id: String<20>,
    pub ua_position: Option<GeoPoint>,
    /// Ground speed cm/s and track in 0.01 degrees.
    pub speed_cms: Option<u16>,
    pub track_cdeg: Option<u16>,
    pub vertical_speed_cms: Option<i16>,
    /// Operator ID (personal information, R5).
    pub operator_id: Option<PersonalInfo<String<20>>>,
    /// Operator / controller location (personal information, R5).
    pub operator_position: Option<PersonalInfo<GeoPoint>>,
}

/// Frequency band of interest.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Band {
    Ism900,
    Ism2400,
    Ism5800,
    GnssL1,
    Other,
}

/// Coarse emitter class (metadata only).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum EmitterClass {
    Unknown,
    DroneControl,
    DroneVideo,
    Wifi,
    Bluetooth,
    PttRadio,
    JammerLike,
    Noise,
}

/// An RF detection: features only, never IQ or demodulated content (R1/R7).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Detection {
    pub band: Band,
    pub center_hz: u64,
    pub bandwidth_hz: u32,
    /// Peak power in 0.1 dBFS (or dBm if calibrated).
    pub power_cdb: i16,
    pub snr_cdb: i16,
    pub duration_us: u32,
    /// Bursts per second over the detection window, x100.
    pub burst_rate_x100: u16,
    pub hopping: bool,
    pub class: EmitterClass,
    /// Classifier confidence 0..=1000.
    pub confidence_milli: u16,
}

/// Per-channel 2.4 GHz counters from the ESP32 (counters only, R1).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ChannelStats {
    pub channel: u8,
    pub window_ms: u32,
    pub frames: u32,
    pub mgmt_frames: u32,
    pub mean_rssi_dbm: i8,
    pub max_rssi_dbm: i8,
}

/// Noise-floor rise: possible jamming / interference (receive-only detection).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct FloorRise {
    pub band: Band,
    pub baseline_cdb: i16,
    pub current_cdb: i16,
    pub duration_ms: u32,
}

/// Node health.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Health {
    pub uptime_s: u32,
    pub temp_cdeg: Option<i16>,
    pub free_heap: Option<u32>,
    pub dropped_events: u32,
    pub fw_version: String<16>,
}

/// Which of a vehicle's own radio links a sample describes.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub enum LinkKind {
    Control,
    Telemetry,
    Video,
}

/// One sample from a friendly vehicle's **own** radio log (plan 14, R13): signal
/// strength, quality and packet counters only. Never payload (R1).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LinkTelemetry {
    /// Vehicle name from the operator's own fleet list.
    pub vehicle: String<20>,
    pub link: LinkKind,
    pub band: Band,
    pub center_hz: u64,
    pub rssi_dbm: i16,
    /// Signal-to-noise(+interference) ratio in 0.1 dB.
    pub snr_cdb: i16,
    /// Link quality 0..=100: share of expected packets received in the window.
    pub lq_pct: u8,
    pub tx_power_dbm: i8,
    pub window_ms: u32,
    pub packets_expected: u16,
    pub packets_lost: u16,
    pub failsafe: bool,
    /// Vehicle position at the sample, from its own log.
    pub position: Option<GeoPoint>,
}

/// GNSS fix state reported by the vehicle's own receiver.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum GnssFix {
    None,
    Fix2d,
    Fix3d,
}

/// One GNSS receiver status sample from a friendly vehicle's own log.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct GnssStatus {
    pub vehicle: String<20>,
    pub fix: GnssFix,
    pub sats_used: u8,
    pub hdop_x100: u16,
    /// Mean carrier-to-noise density of used satellites, 0.1 dB-Hz.
    pub cn0_cdbhz: u16,
    /// Receiver noise indicator (PX4 `noise_per_ms` style).
    pub noise_per_ms: u16,
    /// Receiver interference indicator 0..=255 (PX4 `jamming_indicator` style).
    pub jamming_indicator: u8,
    pub position: Option<GeoPoint>,
}

/// Health state of a link or of GNSS reception.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum LinkState {
    Good,
    Degraded,
    Critical,
    Lost,
}

/// Likely class of cause for a degradation (R14: always "likely", with a confidence).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum LinkCause {
    /// Healthy, nothing to attribute.
    None,
    /// Degraded, cause not determined.
    Unknown,
    RangeOrAntenna,
    CoChannelTraffic,
    WidebandNoise,
    NarrowbandInterferer,
    SweptInterferer,
    PulsedInterferer,
    GnssDegradation,
}

/// Which subject a [`LinkHealth`] score is about.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub enum HealthSubject {
    Link(LinkKind),
    Gnss,
}

/// Link-health score for one vehicle link (or its GNSS reception) at a point in time.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LinkHealth {
    pub vehicle: String<20>,
    pub subject: HealthSubject,
    pub band: Band,
    /// 0 (lost) ..= 100 (healthy).
    pub score: u8,
    pub state: LinkState,
    pub cause: LinkCause,
    /// Confidence in `cause`, 0..=1000.
    pub confidence_milli: u16,
    pub position: Option<GeoPoint>,
}

/// Payload of an envelope. Variants are only ever appended (schema rule).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum Event {
    RidObservation(RidObs),
    RfDetection(Detection),
    ChannelStats(ChannelStats),
    FloorRise(FloorRise),
    Health(Health),
    /// Own-link radio telemetry from a friendly vehicle (plan 14).
    LinkTelemetry(LinkTelemetry),
    /// Own GNSS receiver status from a friendly vehicle (plan 14).
    GnssStatus(GnssStatus),
    /// Link-health score and likely cause (plan 14).
    LinkHealth(LinkHealth),
}

/// The signed outer envelope. Field order is part of the wire format.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Envelope {
    pub v: u8,
    pub node: NodeId,
    /// Monotonic per node; replay protection and ack tracking.
    pub seq: u64,
    pub ts: Timestamp,
    pub schema: u16,
    /// postcard-encoded [`Event`].
    pub payload: Vec<u8, MAX_PAYLOAD>,
    /// Ed25519 signature over the postcard encoding of all fields above.
    #[serde(with = "sig_serde")]
    pub sig: [u8; 64],
}

mod sig_serde {
    use serde::{Deserialize, Deserializer, Serialize, Serializer};
    pub fn serialize<S: Serializer>(v: &[u8; 64], s: S) -> Result<S::Ok, S::Error> {
        let (a, b) = v.split_at(32);
        let a: [u8; 32] = a.try_into().unwrap();
        let b: [u8; 32] = b.try_into().unwrap();
        (a, b).serialize(s)
    }
    pub fn deserialize<'de, D: Deserializer<'de>>(d: D) -> Result<[u8; 64], D::Error> {
        let (a, b): ([u8; 32], [u8; 32]) = Deserialize::deserialize(d)?;
        let mut out = [0u8; 64];
        out[..32].copy_from_slice(&a);
        out[32..].copy_from_slice(&b);
        Ok(out)
    }
}

/// Fields covered by the signature, in wire order.
#[derive(Serialize)]
pub struct SignedPart<'a> {
    pub v: u8,
    pub node: &'a NodeId,
    pub seq: u64,
    pub ts: &'a Timestamp,
    pub schema: u16,
    pub payload: &'a [u8],
}

impl Envelope {
    pub fn signed_part(&self) -> SignedPart<'_> {
        SignedPart {
            v: self.v,
            node: &self.node,
            seq: self.seq,
            ts: &self.ts,
            schema: self.schema,
            payload: &self.payload,
        }
    }
    /// Decode the payload as an `Event` (schema v1). Does **not** verify the signature.
    ///
    /// Like `rfn_envelope::verify`, a payload with bytes after the event is rejected
    /// (as [`postcard::Error::DeserializeBadEncoding`]): the payload must be exactly one
    /// event, so two decoders can never disagree about what was signed.
    pub fn event(&self) -> Result<Event, postcard::Error> {
        let (ev, rest) = postcard::take_from_bytes::<Event>(&self.payload)?;
        if !rest.is_empty() {
            return Err(postcard::Error::DeserializeBadEncoding);
        }
        Ok(ev)
    }
}

/// Zenoh key-expression helpers: `rfn/v1/{site}/{node}/{stream}`.
pub mod keys {
    pub const PREFIX: &str = "rfn/v1";
    pub const STREAM_RID: &str = "rid";
    pub const STREAM_DET: &str = "det";
    pub const STREAM_PSD: &str = "psd";
    pub const STREAM_HEALTH: &str = "health";
    pub const STREAM_CFG: &str = "cfg";
    pub const STREAM_ACK: &str = "ack";
    /// Own-link and GNSS telemetry from friendly vehicles, and link-health scores.
    pub const STREAM_LINK: &str = "link";
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn personal_info_is_redacted() {
        let p = PersonalInfo::new(GeoPoint {
            lat_e7: 438_500_000,
            lon_e7: -790_200_000,
            alt_dm: None,
        });
        let s = format!("{p:?}");
        assert!(!s.contains("438"));
    }

    #[test]
    fn event_roundtrip() {
        let ev = Event::FloorRise(FloorRise {
            band: Band::GnssL1,
            baseline_cdb: -900,
            current_cdb: -600,
            duration_ms: 1200,
        });
        let mut buf = [0u8; 64];
        let b = postcard::to_slice(&ev, &mut buf).unwrap();
        let back: Event = postcard::from_bytes(b).unwrap();
        assert_eq!(ev, back);
    }

    #[test]
    fn envelope_event_rejects_trailing_bytes() {
        let ev = Event::FloorRise(FloorRise {
            band: Band::GnssL1,
            baseline_cdb: -900,
            current_cdb: -600,
            duration_ms: 1200,
        });
        let mut buf = [0u8; 64];
        let b = postcard::to_slice(&ev, &mut buf).unwrap();
        let mut env = Envelope {
            v: 1,
            node: NodeId([1; 16]),
            seq: 1,
            ts: Timestamp {
                unix_ns: 0,
                quality: TimeQuality::Free,
            },
            schema: 1,
            payload: Vec::from_slice(b).unwrap(),
            sig: [0; 64],
        };
        assert_eq!(env.event().unwrap(), ev);
        env.payload.push(0).unwrap();
        assert_eq!(
            env.event(),
            Err(postcard::Error::DeserializeBadEncoding),
            "trailing byte after the event must be rejected"
        );
        env.payload.clear();
        assert!(env.event().is_err());
    }

    #[test]
    fn link_events_roundtrip_and_fit_payload() {
        let pos = Some(GeoPoint {
            lat_e7: 438_500_000,
            lon_e7: -790_300_000,
            alt_dm: Some(1500),
        });
        let mut vehicle = String::new();
        vehicle.push_str("friendly-vehicle-0001").unwrap_err();
        vehicle.push_str("friendly-vehicle-001").unwrap();
        let evs = [
            Event::LinkTelemetry(LinkTelemetry {
                vehicle: vehicle.clone(),
                link: LinkKind::Control,
                band: Band::Ism2400,
                center_hz: 2_440_000_000,
                rssi_dbm: -92,
                snr_cdb: 45,
                lq_pct: 71,
                tx_power_dbm: 20,
                window_ms: 1000,
                packets_expected: 250,
                packets_lost: 72,
                failsafe: false,
                position: pos,
            }),
            Event::GnssStatus(GnssStatus {
                vehicle: vehicle.clone(),
                fix: GnssFix::Fix3d,
                sats_used: 14,
                hdop_x100: 80,
                cn0_cdbhz: 420,
                noise_per_ms: 95,
                jamming_indicator: 12,
                position: pos,
            }),
            Event::LinkHealth(LinkHealth {
                vehicle,
                subject: HealthSubject::Link(LinkKind::Control),
                band: Band::Ism2400,
                score: 38,
                state: LinkState::Critical,
                cause: LinkCause::WidebandNoise,
                confidence_milli: 810,
                position: pos,
            }),
        ];
        for ev in evs {
            let mut buf = [0u8; MAX_PAYLOAD];
            let b = postcard::to_slice(&ev, &mut buf).unwrap();
            let back: Event = postcard::from_bytes(b).unwrap();
            assert_eq!(ev, back);
        }
    }

    #[test]
    fn appended_variants_keep_earlier_indices() {
        // Schema rule: variants are only appended, so `Health` stays at index 4.
        let ev = Event::Health(Health {
            uptime_s: 1,
            temp_cdeg: None,
            free_heap: None,
            dropped_events: 0,
            fw_version: String::new(),
        });
        let mut buf = [0u8; 64];
        let b = postcard::to_slice(&ev, &mut buf).unwrap();
        assert_eq!(b[0], 4);
    }
}
