//! `rid-codec`: ASTM F3411-22a / Open Drone ID (ODID) Remote ID codec.
//!
//! `no_std`, no allocation, no `unsafe`. This is the only crate in the workspace that
//! parses payload bytes, and it only parses Remote ID, which is a public broadcast (R2).
//!
//! Layers:
//! - [`message`]: the 25-byte messages (Basic ID, Location/Vector, Authentication header,
//!   Self-ID, System, Operator ID), parse and encode.
//! - [`pack`]: Message Pack (type 0xF), parse and encode; [`decode_payload`] flattens a
//!   single message or a pack into a list of [`Message`]s.
//! - [`transport`]: unwrappers (and builders, for simulation/tests) for BLE legacy
//!   advertising, BLE 5 long range / extended advertising, the Wi-Fi beacon vendor IE and
//!   the Wi-Fi NAN service discovery frame.
//! - [`filter`]: [`filter_wifi_mgmt`], the R1 gate for raw 802.11 frames: Remote ID out,
//!   or frame-type counters and nothing else.
//! - [`obs`]: [`UasData`] aggregation and [`to_rid_obs`] conversion to
//!   [`rfn_types::RidObs`], with operator ID / operator location kept in
//!   [`rfn_types::PersonalInfo`] (R5).
//!
//! Field layouts and scaling follow the Apache-2.0 opendroneid-core-c reference
//! (`libopendroneid/opendroneid.h`, `wifi.c`); no code was copied from it.
#![cfg_attr(not(test), no_std)]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

pub mod filter;
pub mod message;
pub mod obs;
pub mod pack;
pub mod transport;

pub use filter::{FilterResult, RidFrame, filter_wifi_mgmt};
pub use message::{
    Altitude, AuthHeader, AuthPage0, BasicId, HeightRef, IdType, Location, Message, MessageType,
    OperatorId, OperatorLocation, SelfId, Status, System, UaType,
};
pub use obs::{UasData, to_rid_obs};
pub use pack::{MessagePack, Messages, decode_payload, encode_pack};
pub use transport::RidPayload;

/// Size of every ODID message, in bytes.
pub const MESSAGE_SIZE: usize = 25;
/// Protocol version written by the encoders (2 = ASTM F3411-22a).
pub const PROTOCOL_VERSION: u8 = 2;
/// Maximum number of messages in a Message Pack.
pub const MAX_PACK_MESSAGES: usize = 9;
/// Maximum encoded Message Pack size: 3-byte header + 9 x 25.
pub const MAX_PACK_SIZE: usize = 3 + MAX_PACK_MESSAGES * MESSAGE_SIZE;

/// Decode / encode errors. Parsers return these; they never panic.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// Input shorter than the structure requires.
    Truncated,
    /// Message type nibble is not one defined by F3411-22a.
    UnknownMessageType(u8),
    /// Bytes are a valid message of a different type than the one requested.
    WrongMessageType,
    /// A Message Pack was found where a single message was required.
    IsPack,
    /// Message Pack header is inconsistent (message size != 25, count > 9, ...).
    BadPack,
    /// The frame / advertisement does not carry Remote ID.
    NotRemoteId,
    /// The payload decoded to zero usable messages.
    Empty,
    /// A field value does not fit its wire encoding (encoder only).
    FieldOutOfRange,
    /// The output buffer is too small (encoder only).
    BufferTooSmall,
}

impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Error::Truncated => f.write_str("input truncated"),
            Error::UnknownMessageType(t) => write!(f, "unknown message type {t:#x}"),
            Error::WrongMessageType => f.write_str("wrong message type"),
            Error::IsPack => f.write_str("message pack where single message expected"),
            Error::BadPack => f.write_str("malformed message pack"),
            Error::NotRemoteId => f.write_str("not a Remote ID frame"),
            Error::Empty => f.write_str("no usable Remote ID messages"),
            Error::FieldOutOfRange => f.write_str("field out of range"),
            Error::BufferTooSmall => f.write_str("output buffer too small"),
        }
    }
}

impl core::error::Error for Error {}
