//! Standards sinks (plan 14, `sink-std`): fusion tracks, alerts and link-health events
//! out as **Cursor on Target** (CoT, for TAK) and **SAPIENT** (BSI Flex 335 v2.0).
//!
//! - [`cot`]: builds CoT `<event>`s with the `cottak` crate (MIT OR Apache-2.0), which
//!   owns the XML model and escaping. Every free-text value from the air (Remote ID
//!   UAS IDs, vehicle names, alert text) is also cleaned here first ([`text`]).
//! - [`sapient`]: builds SAPIENT `DetectionReport` and `Alert` messages with the
//!   `sapient-rs` bindings (MIT OR Apache-2.0, pre-generated `prost` code, so no
//!   `protoc` at build time), plus the 4-byte little-endian length framing.
//! - [`net`]: an optional runtime writer that sends CoT XML to a TAK server or TAK
//!   clients over UDP (unicast or multicast) or a TCP stream.
//!
//! Sending CoT over a socket is ordinary data networking through the host's network
//! stack. Nothing in this crate touches an SDR or keys a radio (R4).
//!
//! # Privacy (R5)
//!
//! Operator ID and operator/controller location are personal information and stay in
//! `PersonalInfo<T>` inside `fusion::Track::operator` and `alerts::Alert::operator`.
//! **This sink never reads those fields**: no function here calls
//! `PersonalInfo::expose`, and no output contains operator data, rounded or not (the
//! privacy defaults put external subscribers and alert sinks on non-personal streams
//! only). `tests/privacy.rs` checks both the outputs and this crate's source.

pub mod cot;
pub mod net;
pub mod sapient;
pub mod text;

pub use cot::CotConfig;
pub use net::{CotWriter, Transport};
pub use sapient::SapientConfig;

/// Errors from building or sending standards messages.
#[derive(Debug, thiserror::Error)]
pub enum SinkError {
    /// The CoT model rejected a value (out-of-range coordinate, bad type string, ...).
    #[error("CoT: {0}")]
    Cot(#[from] cottak::core::Error),
    /// A timestamp could not be represented.
    #[error("timestamp out of range: {0} ns")]
    Time(u64),
    /// A configured identifier is not valid (for example the SAPIENT node UUID).
    #[error("invalid configuration: {0}")]
    Config(String),
    /// Socket error from the runtime writer.
    #[error("network: {0}")]
    Io(#[from] std::io::Error),
}

/// Result alias for this crate.
pub type Result<T> = std::result::Result<T, SinkError>;
