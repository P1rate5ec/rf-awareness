//! LoRa as a receiver experiences it: time on air, sensitivity, link budget, packet
//! error rate, collisions with capture, and a small pure-ALOHA network simulation.
//!
//! Receiver-side quantities only. Nothing here produces a waveform or drives a radio.
//! Every model, its source and its limits are listed in `MODELS.md`.
//!
//! Units follow the platform contract: Hz, m, s, dBm, dB (loss positive).

pub mod airtime;
pub mod aloha;
pub mod collision;
pub mod link;
pub mod per;
pub mod region;
pub mod rng;

pub use airtime::{Airtime, CodingRate, HeaderMode, LdroMode, LoraParams};
pub use aloha::{AlohaConfig, AlohaNode, AlohaResult, NodeStats, simulate_aloha};
pub use collision::{CollisionRule, InterSfModel, Reception, sir_threshold_db, survives};
pub use link::{
    LinkBudget, demod_snr_limit_db, noise_floor_dbm, sensitivity_dbm,
    sx1276_datasheet_sensitivity_dbm,
};
pub use per::{bit_error_rate, packet_error_rate};
pub use region::{ChannelGroup, RegionPreset, SubBand};
pub use rng::SplitMix64;

/// Errors returned by this crate.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum LoraError {
    /// Spreading factor outside 5 to 12.
    #[error("spreading factor {0} is outside 5..=12")]
    SpreadingFactor(u8),
    /// Bandwidth is not a positive, finite number.
    #[error("bandwidth {0} Hz is not valid")]
    Bandwidth(f64),
    /// Payload longer than the 255-byte LoRa limit.
    #[error("payload of {0} bytes is longer than 255")]
    Payload(usize),
    /// A simulation parameter is out of range.
    #[error("invalid parameter: {0}")]
    Parameter(&'static str),
}
