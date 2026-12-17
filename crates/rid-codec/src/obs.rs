//! Aggregate messages from one UA and convert to [`rfn_types::RidObs`].

use crate::message::{
    BasicId, IdType, Location, Message, OperatorId, SelfId, System, latlon_valid, trim_nul,
};
use heapless::String;
use rfn_types::{GeoPoint, PersonalInfo, RidObs, RidTransport, UasIdType};

/// Latest messages seen from one UA (keyed by the caller, e.g. by transmitter address).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct UasData {
    /// Up to two Basic ID messages (F3411-22a allows two with different ID types).
    pub basic_ids: [Option<BasicId>; 2],
    /// Latest Location/Vector.
    pub location: Option<Location>,
    /// Latest Self-ID.
    pub self_id: Option<SelfId>,
    /// Latest System message (contains operator location, R5).
    pub system: Option<System>,
    /// Latest Operator ID (R5).
    pub operator_id: Option<OperatorId>,
    /// Bitmask of authentication pages seen (header only). TODO(phase1): auth assembly.
    pub auth_pages_seen: u16,
}

impl UasData {
    /// Record one message, replacing older data of the same kind.
    pub fn ingest(&mut self, m: &Message) {
        match m {
            Message::BasicId(b) => {
                let slot = self
                    .basic_ids
                    .iter()
                    .position(|s| s.is_some_and(|x| x.id_type == b.id_type))
                    .or_else(|| self.basic_ids.iter().position(Option::is_none))
                    .unwrap_or(1);
                self.basic_ids[slot] = Some(*b);
            }
            Message::Location(l) => self.location = Some(*l),
            Message::Auth(a) => self.auth_pages_seen |= 1 << (a.page & 0x0F),
            Message::SelfId(s) => self.self_id = Some(*s),
            Message::System(s) => self.system = Some(*s),
            Message::OperatorId(o) => self.operator_id = Some(*o),
        }
    }

    /// Record several messages.
    pub fn ingest_all(&mut self, msgs: &[Message]) {
        msgs.iter().for_each(|m| self.ingest(m));
    }

    /// Preferred Basic ID: serial number, then CAA registration, then any.
    pub fn primary_basic_id(&self) -> Option<&BasicId> {
        let ids = || self.basic_ids.iter().flatten();
        ids()
            .find(|b| b.id_type == IdType::SerialNumber)
            .or_else(|| ids().find(|b| b.id_type == IdType::CaaRegistration))
            .or_else(|| ids().next())
    }
}

fn map_id_type(t: IdType) -> UasIdType {
    match t {
        IdType::None => UasIdType::None,
        IdType::SerialNumber => UasIdType::SerialNumber,
        IdType::CaaRegistration => UasIdType::CaaRegistration,
        IdType::UtmAssigned => UasIdType::UtmAssigned,
        IdType::SpecificSession => UasIdType::SpecificSession,
        IdType::Reserved(r) => UasIdType::Other(r),
    }
}

/// Printable ASCII is kept as-is; binary IDs (UUID, session IDs) become lowercase hex of
/// the first 10 bytes, because `RidObs` holds at most 20 chars (see crate README).
fn id_string(raw: &[u8]) -> String<20> {
    let b = trim_nul(raw);
    let mut s = String::new();
    if b.iter().all(|c| (0x20..=0x7E).contains(c)) {
        if let Ok(t) = core::str::from_utf8(b) {
            let _ = s.push_str(t);
        }
    } else {
        const HEX: &[u8; 16] = b"0123456789abcdef";
        for &c in b.iter().take(10) {
            let _ = s.push(char::from(HEX[usize::from(c >> 4)]));
            let _ = s.push(char::from(HEX[usize::from(c & 0x0F)]));
        }
    }
    s
}

/// Convert aggregated messages into an observation for the wire schema.
///
/// - UA position from Location (lat/lon 0,0 or out of range = none), altitude = geodetic
///   (HAE) in decimetres.
/// - Speed in cm/s, track in 0.01 degrees (whole-degree resolution on the wire),
///   vertical speed in cm/s.
/// - Operator ID and operator location are wrapped in [`PersonalInfo`] (R5).
pub fn to_rid_obs(uas: &UasData, transport: RidTransport, rssi_dbm: i8, channel: u8) -> RidObs {
    let basic = uas.primary_basic_id();
    let loc = uas.location.as_ref();
    RidObs {
        transport,
        rssi_dbm,
        channel,
        uas_id_type: basic.map_or(UasIdType::None, |b| map_id_type(b.id_type)),
        uas_id: basic.map(|b| id_string(&b.uas_id)).unwrap_or_default(),
        ua_position: loc.and_then(|l| {
            l.position().map(|(lat_e7, lon_e7)| GeoPoint {
                lat_e7,
                lon_e7,
                alt_dm: l.alt_geo.decimetres(),
            })
        }),
        speed_cms: loc.and_then(Location::speed_cms),
        track_cdeg: loc.and_then(Location::direction_deg).map(|d| d * 100),
        vertical_speed_cms: loc.and_then(Location::vspeed_cms),
        operator_id: uas
            .operator_id
            .as_ref()
            .map(|o| id_string(o.id.expose()))
            .filter(|s| !s.is_empty())
            .map(PersonalInfo::new),
        operator_position: uas.system.as_ref().and_then(|s| {
            let op = s.operator.expose();
            latlon_valid(op.lat_e7, op.lon_e7).then(|| {
                PersonalInfo::new(GeoPoint {
                    lat_e7: op.lat_e7,
                    lon_e7: op.lon_e7,
                    alt_dm: op.alt_geo.decimetres(),
                })
            })
        }),
    }
}
