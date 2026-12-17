//! Host-testable core logic for RF awareness sensor nodes (ESP32 firmware and simulators).
//!
//! Everything here is `no_std`, allocation-free and independent of any HAL, so the same
//! code runs inside the Embassy firmware (`firmware/node-esp32`) and in `cargo test` on
//! the host.
//!
//! Modules:
//! - [`hop`]: Wi-Fi channel-hop scheduler (default 1/6/11, configurable dwell per channel).
//! - [`counters`]: per-channel frame counters aggregated into [`rfn_types::ChannelStats`] windows.
//! - [`queue`]: bounded FIFO with drop accounting, plus a lock-free [`queue::DropCounter`].
//! - [`filter`]: the R1 boundary. An 802.11 pre-filter that only lets through the bytes of
//!   Remote ID information elements (ASTM OUI `FA:0B:BC`) and NAN Remote ID service
//!   descriptors; everything else becomes a counter increment. Also the [`filter::RidFilter`]
//!   trait the firmware implements with `rid-codec`.
//! - [`framing`]: serial uplink framing: postcard([`rfn_types::Envelope`]) + CRC-32, COBS
//!   encoded, `0x00` delimited, and a streaming [`framing::Deframer`].
//! - [`envelope`]: unsigned envelope builder with per-node sequence numbers.
//!
//! Design rules: R1 (metadata only) is enforced by [`filter`]; R4 (never transmit) holds
//! trivially: nothing in this crate touches a radio.
#![cfg_attr(not(any(feature = "std", test)), no_std)]
#![forbid(unsafe_code)]

pub mod counters;
pub mod envelope;
pub mod filter;
pub mod framing;
pub mod hop;
pub mod queue;

pub use counters::ChannelCounters;
pub use envelope::EnvelopeBuilder;
pub use filter::{FrameClass, RidCandidate, RidFilter, prefilter};
pub use framing::{Deframer, FrameError, MAX_FRAME, MAX_RAW, encode_frame};
pub use hop::{HopConfig, HopScheduler};
pub use queue::{DropCounter, EventQueue};
