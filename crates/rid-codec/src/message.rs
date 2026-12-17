//! The 25-byte ODID messages: parse and encode.
//!
//! Structs keep the *wire* representation of each field (raw integers) so that
//! encode -> parse is an exact round trip. Accessors convert to physical units using
//! integers only (no floats: `no_std` has no `round`).
//!
//! Byte 0 of every message is `[type:4 | version:4]`. Multi-byte fields are little-endian.

use crate::{Error, MESSAGE_SIZE, PROTOCOL_VERSION};
use rfn_types::PersonalInfo;

/// ODID message type (high nibble of byte 0).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum MessageType {
    /// 0x0 Basic ID.
    BasicId = 0x0,
    /// 0x1 Location/Vector.
    Location = 0x1,
    /// 0x2 Authentication.
    Auth = 0x2,
    /// 0x3 Self-ID.
    SelfId = 0x3,
    /// 0x4 System.
    System = 0x4,
    /// 0x5 Operator ID.
    OperatorId = 0x5,
    /// 0xF Message Pack.
    Pack = 0xF,
}

impl MessageType {
    /// Map a 4-bit type value to a message type.
    pub fn from_nibble(n: u8) -> Option<Self> {
        Some(match n & 0x0F {
            0x0 => Self::BasicId,
            0x1 => Self::Location,
            0x2 => Self::Auth,
            0x3 => Self::SelfId,
            0x4 => Self::System,
            0x5 => Self::OperatorId,
            0xF => Self::Pack,
            _ => return None,
        })
    }
}

/// Read the header byte: `(message type, protocol version)`.
pub fn header(bytes: &[u8]) -> Result<(MessageType, u8), Error> {
    let b0 = *bytes.first().ok_or(Error::Truncated)?;
    let t = b0 >> 4;
    let ty = MessageType::from_nibble(t).ok_or(Error::UnknownMessageType(t))?;
    Ok((ty, b0 & 0x0F))
}

const fn header_byte(t: MessageType) -> u8 {
    ((t as u8) << 4) | PROTOCOL_VERSION
}

fn nibble(v: u8) -> Result<u8, Error> {
    if v <= 0x0F {
        Ok(v)
    } else {
        Err(Error::FieldOutOfRange)
    }
}

fn le16(b: &[u8], at: usize) -> u16 {
    u16::from_le_bytes([b[at], b[at + 1]])
}
fn le32(b: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]])
}

/// Round-half-up integer division for a non-negative numerator.
const fn div_round(n: u32, d: u32) -> u32 {
    (n + d / 2) / d
}

macro_rules! nibble_enum {
    (
        $(#[$m:meta])* $name:ident { $( $(#[$vm:meta])* $var:ident = $val:literal ),* $(,)? }
    ) => {
        $(#[$m])*
        #[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
        pub enum $name {
            $( $(#[$vm])* $var, )*
            /// Value reserved by the standard (kept so it can be re-encoded).
            Reserved(u8),
        }
        impl $name {
            /// Decode from a 4-bit field.
            pub fn from_nibble(n: u8) -> Self {
                match n & 0x0F {
                    $( $val => Self::$var, )*
                    r => Self::Reserved(r),
                }
            }
            /// Encode to a 4-bit field. A `Reserved` value that collides with a defined
            /// value or does not fit 4 bits is rejected.
            pub fn to_nibble(self) -> Result<u8, Error> {
                match self {
                    $( Self::$var => Ok($val), )*
                    Self::Reserved(r) => {
                        if r > 0x0F || matches!(Self::from_nibble(r), $(Self::$var)|*) {
                            Err(Error::FieldOutOfRange)
                        } else {
                            Ok(r)
                        }
                    }
                }
            }
        }
    };
}

nibble_enum! {
    /// UAS ID type (Basic ID byte 1, high nibble).
    IdType {
        /// No ID.
        None = 0,
        /// ANSI/CTA-2063-A serial number.
        SerialNumber = 1,
        /// Civil aviation authority registration ID.
        CaaRegistration = 2,
        /// UTM-assigned UUID.
        UtmAssigned = 3,
        /// Specific session ID (first byte is a session ID type managed by ICAO).
        SpecificSession = 4,
    }
}

nibble_enum! {
    /// Operational status (Location byte 1, high nibble).
    Status {
        /// Undeclared.
        Undeclared = 0,
        /// On the ground.
        Ground = 1,
        /// Airborne.
        Airborne = 2,
        /// Emergency.
        Emergency = 3,
        /// Remote ID system failure (F3411-22a).
        RemoteIdSystemFailure = 4,
    }
}

/// UA type (Basic ID byte 1, low nibble). All 16 values are defined.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[allow(missing_docs)]
pub enum UaType {
    None,
    Aeroplane,
    HelicopterOrMultirotor,
    Gyroplane,
    HybridLift,
    Ornithopter,
    Glider,
    Kite,
    FreeBalloon,
    CaptiveBalloon,
    Airship,
    FreeFallParachute,
    Rocket,
    TetheredPoweredAircraft,
    GroundObstacle,
    Other,
}

impl UaType {
    const ALL: [UaType; 16] = [
        UaType::None,
        UaType::Aeroplane,
        UaType::HelicopterOrMultirotor,
        UaType::Gyroplane,
        UaType::HybridLift,
        UaType::Ornithopter,
        UaType::Glider,
        UaType::Kite,
        UaType::FreeBalloon,
        UaType::CaptiveBalloon,
        UaType::Airship,
        UaType::FreeFallParachute,
        UaType::Rocket,
        UaType::TetheredPoweredAircraft,
        UaType::GroundObstacle,
        UaType::Other,
    ];
    /// Decode from a 4-bit field.
    pub fn from_nibble(n: u8) -> Self {
        Self::ALL[usize::from(n & 0x0F)]
    }
    /// Encode to a 4-bit field.
    pub fn to_nibble(self) -> u8 {
        self as u8
    }
}

/// Height reference for [`Location::height`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum HeightRef {
    /// Height above the takeoff location.
    OverTakeoff,
    /// Height above ground level.
    OverGround,
}

/// Encoded altitude/height: `raw = (metres + 1000) * 2`, i.e. 0.5 m units from -1000 m.
/// `raw == 0` (-1000 m) means invalid / unknown.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Altitude(pub u16);

impl Altitude {
    /// Invalid / unknown altitude.
    pub const INVALID: Altitude = Altitude(0);

    /// Encode from decimetres (rounded to the nearest 0.5 m, clamped to the wire range).
    pub fn from_dm(dm: i32) -> Self {
        let shifted = i64::from(dm) + 10_000; // decimetres above -1000 m
        if shifted <= 0 {
            return Self(0);
        }
        let raw = (shifted + 2) / 5;
        Self(raw.min(i64::from(u16::MAX)) as u16)
    }

    /// Decode to decimetres; `None` if invalid.
    pub fn decimetres(self) -> Option<i32> {
        if self.0 == 0 {
            None
        } else {
            Some(i32::from(self.0) * 5 - 10_000)
        }
    }
}

// ---------------------------------------------------------------------------------------
// Basic ID (0x0)
// ---------------------------------------------------------------------------------------

/// Basic ID message.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BasicId {
    /// ID type.
    pub id_type: IdType,
    /// UA type.
    pub ua_type: UaType,
    /// UAS ID, 20 bytes, NUL-padded (ASCII for serial / CAA IDs; binary for UUID/session).
    pub uas_id: [u8; 20],
}

impl BasicId {
    /// Build from an ID byte string (truncated to 20 bytes, NUL-padded).
    pub fn new(id_type: IdType, ua_type: UaType, id: &[u8]) -> Self {
        Self {
            id_type,
            ua_type,
            uas_id: pad::<20>(id),
        }
    }
    /// The ID with trailing NUL padding removed.
    pub fn id_bytes(&self) -> &[u8] {
        trim_nul(&self.uas_id)
    }
    fn parse(b: &[u8]) -> Self {
        Self {
            id_type: IdType::from_nibble(b[1] >> 4),
            ua_type: UaType::from_nibble(b[1]),
            uas_id: arr::<20>(&b[2..22]),
        }
    }
    fn encode(&self, out: &mut [u8; MESSAGE_SIZE]) -> Result<(), Error> {
        out[0] = header_byte(MessageType::BasicId);
        out[1] = (self.id_type.to_nibble()? << 4) | self.ua_type.to_nibble();
        out[2..22].copy_from_slice(&self.uas_id);
        Ok(())
    }
}

// ---------------------------------------------------------------------------------------
// Location / Vector (0x1)
// ---------------------------------------------------------------------------------------

/// Location/Vector message, wire representation. Use the accessor methods for units.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Location {
    /// Operational status.
    pub status: Status,
    /// Reference for [`Location::height`].
    pub height_ref: HeightRef,
    /// Direction byte: degrees, plus 180 when `direction_west` is set.
    pub direction_raw: u8,
    /// East/West flag (set when direction >= 180 degrees).
    pub direction_west: bool,
    /// Horizontal speed byte (see [`Location::speed_cms`]).
    pub speed_raw: u8,
    /// Speed multiplier flag (0.25 m/s steps when clear, 0.75 m/s steps above 63.75 m/s).
    pub speed_mult: bool,
    /// Vertical speed, 0.5 m/s units (up positive). 63 m/s (raw 126) = invalid.
    pub vspeed_raw: i8,
    /// Latitude, 1e-7 degrees. 0 with longitude 0 = unknown.
    pub lat_e7: i32,
    /// Longitude, 1e-7 degrees.
    pub lon_e7: i32,
    /// Pressure altitude.
    pub alt_baro: Altitude,
    /// Geodetic altitude (WGS-84 HAE).
    pub alt_geo: Altitude,
    /// Height above takeoff or ground (see `height_ref`).
    pub height: Altitude,
    /// Horizontal accuracy enum (4 bits).
    pub horiz_accuracy: u8,
    /// Vertical accuracy enum (4 bits).
    pub vert_accuracy: u8,
    /// Barometric altitude accuracy enum (4 bits).
    pub baro_accuracy: u8,
    /// Speed accuracy enum (4 bits).
    pub speed_accuracy: u8,
    /// Tenths of a second since the start of the current UTC hour; 0xFFFF = unknown.
    pub timestamp_ds: u16,
    /// Timestamp accuracy, 0.1 s units (4 bits, 0 = unknown).
    pub timestamp_accuracy: u8,
}

/// Raw vertical speed meaning "invalid" (63 m/s).
pub const VSPEED_INVALID_RAW: i8 = 126;
/// Timestamp value meaning "unknown".
pub const TIMESTAMP_INVALID: u16 = 0xFFFF;

impl Default for Location {
    fn default() -> Self {
        Self::unknown()
    }
}

impl Location {
    /// A location message with every field set to its "unknown/invalid" value.
    pub const fn unknown() -> Self {
        Self {
            status: Status::Undeclared,
            height_ref: HeightRef::OverTakeoff,
            direction_raw: 181, // 361 degrees = invalid
            direction_west: true,
            speed_raw: 255, // 255 m/s = invalid
            speed_mult: true,
            vspeed_raw: VSPEED_INVALID_RAW,
            lat_e7: 0,
            lon_e7: 0,
            alt_baro: Altitude::INVALID,
            alt_geo: Altitude::INVALID,
            height: Altitude::INVALID,
            horiz_accuracy: 0,
            vert_accuracy: 0,
            baro_accuracy: 0,
            speed_accuracy: 0,
            timestamp_ds: TIMESTAMP_INVALID,
            timestamp_accuracy: 0,
        }
    }

    /// Track (direction over ground) in whole degrees from true north, `0..360`.
    /// `None` if invalid (361) or out of range.
    pub fn direction_deg(&self) -> Option<u16> {
        let d = u16::from(self.direction_raw) + if self.direction_west { 180 } else { 0 };
        (d < 360).then_some(d)
    }

    /// Set the direction in whole degrees (taken modulo 360); `None` = invalid.
    pub fn set_direction_deg(&mut self, deg: Option<u16>) {
        match deg {
            None => {
                self.direction_raw = 181;
                self.direction_west = true;
            }
            Some(d) => {
                let d = d % 360;
                self.direction_west = d >= 180;
                self.direction_raw = (if self.direction_west { d - 180 } else { d }) as u8;
            }
        }
    }

    /// Horizontal ground speed in cm/s; `None` if invalid (255 m/s).
    pub fn speed_cms(&self) -> Option<u16> {
        let raw = u16::from(self.speed_raw);
        if self.speed_mult {
            if self.speed_raw == 255 {
                None
            } else {
                Some(raw * 75 + 6375)
            }
        } else {
            Some(raw * 25)
        }
    }

    /// Set horizontal speed from cm/s (quantised as F3411 does); `None` = invalid.
    pub fn set_speed_cms(&mut self, cms: Option<u32>) {
        match cms {
            None => {
                self.speed_raw = 255;
                self.speed_mult = true;
            }
            Some(v) if v <= 6375 => {
                self.speed_raw = div_round(v, 25) as u8;
                self.speed_mult = false;
            }
            Some(v) => {
                self.speed_raw = div_round(v - 6375, 75).min(254) as u8;
                self.speed_mult = true;
            }
        }
    }

    /// Vertical speed in cm/s (up positive); `None` if invalid.
    pub fn vspeed_cms(&self) -> Option<i16> {
        (self.vspeed_raw != VSPEED_INVALID_RAW).then_some(i16::from(self.vspeed_raw) * 50)
    }

    /// Set vertical speed from cm/s (0.5 m/s steps, clamped to +/-62 m/s); `None` = invalid.
    pub fn set_vspeed_cms(&mut self, cms: Option<i32>) {
        self.vspeed_raw = match cms {
            None => VSPEED_INVALID_RAW,
            Some(v) => (v.saturating_add(25)).div_euclid(50).clamp(-124, 124) as i8,
        };
    }

    /// Timestamp in tenths of seconds after the hour; `None` if unknown or out of range.
    pub fn timestamp(&self) -> Option<u16> {
        (self.timestamp_ds <= 36_000).then_some(self.timestamp_ds)
    }

    /// Position `(lat_e7, lon_e7)` if known and in range.
    pub fn position(&self) -> Option<(i32, i32)> {
        latlon_valid(self.lat_e7, self.lon_e7).then_some((self.lat_e7, self.lon_e7))
    }

    fn parse(b: &[u8]) -> Self {
        Self {
            status: Status::from_nibble(b[1] >> 4),
            height_ref: if b[1] & 0x04 != 0 {
                HeightRef::OverGround
            } else {
                HeightRef::OverTakeoff
            },
            direction_west: b[1] & 0x02 != 0,
            speed_mult: b[1] & 0x01 != 0,
            direction_raw: b[2],
            speed_raw: b[3],
            vspeed_raw: b[4] as i8,
            lat_e7: le32(b, 5) as i32,
            lon_e7: le32(b, 9) as i32,
            alt_baro: Altitude(le16(b, 13)),
            alt_geo: Altitude(le16(b, 15)),
            height: Altitude(le16(b, 17)),
            horiz_accuracy: b[19] & 0x0F,
            vert_accuracy: b[19] >> 4,
            speed_accuracy: b[20] & 0x0F,
            baro_accuracy: b[20] >> 4,
            timestamp_ds: le16(b, 21),
            timestamp_accuracy: b[23] & 0x0F,
        }
    }

    fn encode(&self, out: &mut [u8; MESSAGE_SIZE]) -> Result<(), Error> {
        out[0] = header_byte(MessageType::Location);
        out[1] = (self.status.to_nibble()? << 4)
            | (u8::from(self.height_ref == HeightRef::OverGround) << 2)
            | (u8::from(self.direction_west) << 1)
            | u8::from(self.speed_mult);
        out[2] = self.direction_raw;
        out[3] = self.speed_raw;
        out[4] = self.vspeed_raw as u8;
        out[5..9].copy_from_slice(&self.lat_e7.to_le_bytes());
        out[9..13].copy_from_slice(&self.lon_e7.to_le_bytes());
        out[13..15].copy_from_slice(&self.alt_baro.0.to_le_bytes());
        out[15..17].copy_from_slice(&self.alt_geo.0.to_le_bytes());
        out[17..19].copy_from_slice(&self.height.0.to_le_bytes());
        out[19] = (nibble(self.vert_accuracy)? << 4) | nibble(self.horiz_accuracy)?;
        out[20] = (nibble(self.baro_accuracy)? << 4) | nibble(self.speed_accuracy)?;
        out[21..23].copy_from_slice(&self.timestamp_ds.to_le_bytes());
        out[23] = nibble(self.timestamp_accuracy)?;
        Ok(())
    }
}

pub(crate) fn latlon_valid(lat_e7: i32, lon_e7: i32) -> bool {
    !(lat_e7 == 0 && lon_e7 == 0)
        && (-900_000_000..=900_000_000).contains(&lat_e7)
        && (-1_800_000_000..=1_800_000_000).contains(&lon_e7)
}

// ---------------------------------------------------------------------------------------
// Authentication (0x2) - header only
// ---------------------------------------------------------------------------------------

/// Extra header fields present only on authentication page 0.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AuthPage0 {
    /// Index of the last page (total pages - 1).
    pub last_page_index: u8,
    /// Total authentication data length in bytes.
    pub length: u8,
    /// Seconds since 2019-01-01T00:00:00Z.
    pub timestamp: u32,
}

/// Authentication message header. The signature/data bytes are deliberately not parsed
/// in Phase 0. TODO(phase1): assemble multi-page auth data and verify (DRIP etc.).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AuthHeader {
    /// Authentication type (4 bits).
    pub auth_type: u8,
    /// Page number (4 bits).
    pub page: u8,
    /// Page-0 fields; `Some` iff `page == 0`.
    pub page0: Option<AuthPage0>,
}

impl AuthHeader {
    fn parse(b: &[u8]) -> Self {
        let page = b[1] & 0x0F;
        Self {
            auth_type: b[1] >> 4,
            page,
            page0: (page == 0).then(|| AuthPage0 {
                last_page_index: b[2],
                length: b[3],
                timestamp: le32(b, 4),
            }),
        }
    }
    /// Encodes the header; the data bytes are written as zero.
    fn encode(&self, out: &mut [u8; MESSAGE_SIZE]) -> Result<(), Error> {
        out[0] = header_byte(MessageType::Auth);
        out[1] = (nibble(self.auth_type)? << 4) | nibble(self.page)?;
        match (self.page, self.page0) {
            (0, Some(p0)) => {
                out[2] = p0.last_page_index;
                out[3] = p0.length;
                out[4..8].copy_from_slice(&p0.timestamp.to_le_bytes());
            }
            (0, None) => return Err(Error::FieldOutOfRange),
            (_, Some(_)) => return Err(Error::FieldOutOfRange),
            (_, None) => {}
        }
        Ok(())
    }
}

// ---------------------------------------------------------------------------------------
// Self-ID (0x3)
// ---------------------------------------------------------------------------------------

/// Self-ID message: free-text description (operator supplied, public broadcast).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SelfId {
    /// Description type (0 text, 1 emergency, 2 extended status, 201..=255 private).
    pub desc_type: u8,
    /// 23 bytes ASCII, NUL-padded.
    pub desc: [u8; 23],
}

impl SelfId {
    /// Build from text (truncated to 23 bytes).
    pub fn new(desc_type: u8, text: &[u8]) -> Self {
        Self {
            desc_type,
            desc: pad::<23>(text),
        }
    }
    /// The description with trailing NUL padding removed.
    pub fn desc_bytes(&self) -> &[u8] {
        trim_nul(&self.desc)
    }
    fn parse(b: &[u8]) -> Self {
        Self {
            desc_type: b[1],
            desc: arr::<23>(&b[2..25]),
        }
    }
    fn encode(&self, out: &mut [u8; MESSAGE_SIZE]) -> Result<(), Error> {
        out[0] = header_byte(MessageType::SelfId);
        out[1] = self.desc_type;
        out[2..25].copy_from_slice(&self.desc);
        Ok(())
    }
}

// ---------------------------------------------------------------------------------------
// System (0x4)
// ---------------------------------------------------------------------------------------

/// Operator (remote pilot / controller) location. Personal information (R5): it only
/// ever travels inside [`PersonalInfo`].
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct OperatorLocation {
    /// Latitude, 1e-7 degrees.
    pub lat_e7: i32,
    /// Longitude, 1e-7 degrees.
    pub lon_e7: i32,
    /// Geodetic altitude (WGS-84 HAE).
    pub alt_geo: Altitude,
}

impl core::fmt::Debug for OperatorLocation {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str("OperatorLocation(<redacted>)")
    }
}

/// System message.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct System {
    /// Operator location type (2 bits): 0 takeoff, 1 live GNSS, 2 fixed.
    pub operator_location_type: u8,
    /// Classification type (3 bits): 0 undeclared, 1 EU.
    pub classification_type: u8,
    /// Operator location (R5 personal information).
    pub operator: PersonalInfo<OperatorLocation>,
    /// Number of aircraft in the area (group operations). Default 1.
    pub area_count: u16,
    /// Area radius in units of 10 m.
    pub area_radius_raw: u8,
    /// Area ceiling.
    pub area_ceiling: Altitude,
    /// Area floor.
    pub area_floor: Altitude,
    /// EU category (4 bits).
    pub category_eu: u8,
    /// EU class (4 bits).
    pub class_eu: u8,
    /// Seconds since 2019-01-01T00:00:00Z.
    pub timestamp: u32,
}

impl System {
    /// Area radius in metres.
    pub fn area_radius_m(&self) -> u16 {
        u16::from(self.area_radius_raw) * 10
    }
    fn parse(b: &[u8]) -> Self {
        Self {
            operator_location_type: b[1] & 0x03,
            classification_type: (b[1] >> 2) & 0x07,
            operator: PersonalInfo::new(OperatorLocation {
                lat_e7: le32(b, 2) as i32,
                lon_e7: le32(b, 6) as i32,
                alt_geo: Altitude(le16(b, 18)),
            }),
            area_count: le16(b, 10),
            area_radius_raw: b[12],
            area_ceiling: Altitude(le16(b, 13)),
            area_floor: Altitude(le16(b, 15)),
            class_eu: b[17] & 0x0F,
            category_eu: b[17] >> 4,
            timestamp: le32(b, 20),
        }
    }
    fn encode(&self, out: &mut [u8; MESSAGE_SIZE]) -> Result<(), Error> {
        if self.operator_location_type > 0x03 || self.classification_type > 0x07 {
            return Err(Error::FieldOutOfRange);
        }
        let op = self.operator.expose();
        out[0] = header_byte(MessageType::System);
        out[1] = (self.classification_type << 2) | self.operator_location_type;
        out[2..6].copy_from_slice(&op.lat_e7.to_le_bytes());
        out[6..10].copy_from_slice(&op.lon_e7.to_le_bytes());
        out[10..12].copy_from_slice(&self.area_count.to_le_bytes());
        out[12] = self.area_radius_raw;
        out[13..15].copy_from_slice(&self.area_ceiling.0.to_le_bytes());
        out[15..17].copy_from_slice(&self.area_floor.0.to_le_bytes());
        out[17] = (nibble(self.category_eu)? << 4) | nibble(self.class_eu)?;
        out[18..20].copy_from_slice(&op.alt_geo.0.to_le_bytes());
        out[20..24].copy_from_slice(&self.timestamp.to_le_bytes());
        Ok(())
    }
}

// ---------------------------------------------------------------------------------------
// Operator ID (0x5)
// ---------------------------------------------------------------------------------------

/// Operator ID message. The ID is personal information (R5).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OperatorId {
    /// Operator ID type (0 = operator ID; 201..=255 private).
    pub id_type: u8,
    /// 20 bytes ASCII, NUL-padded.
    pub id: PersonalInfo<[u8; 20]>,
}

impl OperatorId {
    /// Build from an ID string (truncated to 20 bytes).
    pub fn new(id_type: u8, id: &[u8]) -> Self {
        Self {
            id_type,
            id: PersonalInfo::new(pad::<20>(id)),
        }
    }
    fn parse(b: &[u8]) -> Self {
        Self {
            id_type: b[1],
            id: PersonalInfo::new(arr::<20>(&b[2..22])),
        }
    }
    fn encode(&self, out: &mut [u8; MESSAGE_SIZE]) -> Result<(), Error> {
        out[0] = header_byte(MessageType::OperatorId);
        out[1] = self.id_type;
        out[2..22].copy_from_slice(self.id.expose());
        Ok(())
    }
}

// ---------------------------------------------------------------------------------------
// Message
// ---------------------------------------------------------------------------------------

/// One decoded 25-byte message (never a pack; see [`crate::pack`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Message {
    /// Basic ID.
    BasicId(BasicId),
    /// Location/Vector.
    Location(Location),
    /// Authentication (header only).
    Auth(AuthHeader),
    /// Self-ID.
    SelfId(SelfId),
    /// System.
    System(System),
    /// Operator ID.
    OperatorId(OperatorId),
}

impl Message {
    /// Parse a single message from the first 25 bytes of `bytes`. Extra bytes are ignored.
    /// Any protocol version is accepted (fields are laid out the same in v0..v2).
    pub fn parse(bytes: &[u8]) -> Result<Self, Error> {
        let (ty, _version) = header(bytes)?;
        if ty == MessageType::Pack {
            return Err(Error::IsPack);
        }
        let b = bytes.get(..MESSAGE_SIZE).ok_or(Error::Truncated)?;
        Ok(match ty {
            MessageType::BasicId => Self::BasicId(BasicId::parse(b)),
            MessageType::Location => Self::Location(Location::parse(b)),
            MessageType::Auth => Self::Auth(AuthHeader::parse(b)),
            MessageType::SelfId => Self::SelfId(SelfId::parse(b)),
            MessageType::System => Self::System(System::parse(b)),
            MessageType::OperatorId => Self::OperatorId(OperatorId::parse(b)),
            MessageType::Pack => return Err(Error::IsPack),
        })
    }

    /// Message type.
    pub fn message_type(&self) -> MessageType {
        match self {
            Self::BasicId(_) => MessageType::BasicId,
            Self::Location(_) => MessageType::Location,
            Self::Auth(_) => MessageType::Auth,
            Self::SelfId(_) => MessageType::SelfId,
            Self::System(_) => MessageType::System,
            Self::OperatorId(_) => MessageType::OperatorId,
        }
    }

    /// Encode to 25 bytes with protocol version [`PROTOCOL_VERSION`]. Reserved bits/bytes
    /// are zero.
    pub fn encode(&self) -> Result<[u8; MESSAGE_SIZE], Error> {
        let mut out = [0u8; MESSAGE_SIZE];
        match self {
            Self::BasicId(m) => m.encode(&mut out)?,
            Self::Location(m) => m.encode(&mut out)?,
            Self::Auth(m) => m.encode(&mut out)?,
            Self::SelfId(m) => m.encode(&mut out)?,
            Self::System(m) => m.encode(&mut out)?,
            Self::OperatorId(m) => m.encode(&mut out)?,
        }
        Ok(out)
    }
}

fn arr<const N: usize>(b: &[u8]) -> [u8; N] {
    let mut out = [0u8; N];
    out.copy_from_slice(&b[..N]);
    out
}

fn pad<const N: usize>(b: &[u8]) -> [u8; N] {
    let mut out = [0u8; N];
    let n = b.len().min(N);
    out[..n].copy_from_slice(&b[..n]);
    out
}

pub(crate) fn trim_nul(b: &[u8]) -> &[u8] {
    let end = b.iter().rposition(|&c| c != 0).map_or(0, |i| i + 1);
    &b[..end]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn altitude_scaling() {
        assert_eq!(Altitude::from_dm(0).0, 2000);
        assert_eq!(Altitude::from_dm(1205).0, 2241); // 120.5 m
        assert_eq!(Altitude(2241).decimetres(), Some(1205));
        assert_eq!(Altitude::from_dm(-10_000), Altitude::INVALID);
        assert_eq!(Altitude::from_dm(i32::MAX).0, u16::MAX);
        assert_eq!(Altitude::INVALID.decimetres(), None);
    }

    #[test]
    fn speed_and_direction_scaling() {
        let mut l = Location::unknown();
        assert_eq!(
            (l.direction_deg(), l.speed_cms(), l.vspeed_cms()),
            (None, None, None)
        );
        l.set_speed_cms(Some(1250));
        assert_eq!(
            (l.speed_raw, l.speed_mult, l.speed_cms()),
            (50, false, Some(1250))
        );
        l.set_speed_cms(Some(10_000)); // 100 m/s -> (100-63.75)/0.75 = 48.33 -> 48
        assert_eq!(
            (l.speed_raw, l.speed_mult, l.speed_cms()),
            (48, true, Some(9975))
        );
        l.set_direction_deg(Some(270));
        assert_eq!(
            (l.direction_raw, l.direction_west, l.direction_deg()),
            (90, true, Some(270))
        );
        l.set_vspeed_cms(Some(-250));
        assert_eq!((l.vspeed_raw, l.vspeed_cms()), (-5, Some(-250)));
        l.set_vspeed_cms(Some(100_000));
        assert_eq!(l.vspeed_raw, 124);
    }

    #[test]
    fn reserved_enum_values_are_checked() {
        assert_eq!(IdType::Reserved(2).to_nibble(), Err(Error::FieldOutOfRange));
        assert_eq!(
            IdType::Reserved(16).to_nibble(),
            Err(Error::FieldOutOfRange)
        );
        assert_eq!(IdType::Reserved(9).to_nibble(), Ok(9));
        assert_eq!(IdType::from_nibble(9), IdType::Reserved(9));
    }

    #[test]
    fn operator_location_debug_is_redacted() {
        let s = System::parse(&[
            0x42, 0, 0x11, 0x22, 0x33, 0x44, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
            0,
        ]);
        let dbg = format!("{s:?}");
        assert!(dbg.contains("redacted"));
        assert!(!dbg.contains("lat_e7"));
    }
}
