//! Deterministic in-process network simulator.
//!
//! Runs a **real TCP stack** ([`smoltcp`] 0.14) over simulated links on simulated time,
//! and a **Bundle Protocol style store-and-forward model** over a contact plan, so the
//! platform can show how protocols behave over any link the signal models produce: a
//! lossy LoRa hop, a GEO satellite hop, an Earth-Mars link with minutes of light time
//! and scheduled outages.
//!
//! Nothing here touches a network interface, a radio, the wall clock or a thread. Time
//! is a virtual clock in integer microseconds; every run is a pure function of its
//! scenario (including the seed), so results are byte-for-byte reproducible.
//!
//! # Public API
//!
//! | Item | Purpose |
//! |---|---|
//! | [`LinkParams`], [`LinkProfile`], [`SimLink`] | One-way link: delay, jitter, loss or BER, rate, drop-tail queue, MTU, up/down, over time |
//! | [`TcpScenario`], [`run_tcp_transfer`], [`run_tcp_transfer_with`], [`TcpResult`] | Client sends N bytes to a server through the real stack |
//! | [`BundleScenario`], [`run_bundle_scenario`], [`BundleResult`] | Store-and-forward over scheduled contacts |
//! | [`compare`] | Ready-made scenarios: LAN, loss sweep against Mathis, GEO, Earth-Mars, bundles over an outage |
//! | [`Sample`], [`Event`], [`LinkSample`] | Plot-ready series and event log (`serde`) |
//!
//! ```
//! use netsim::{LinkParams, LinkProfile, TcpScenario, run_tcp_transfer};
//!
//! let scn = TcpScenario {
//!     payload_bytes: 50_000,
//!     link: LinkProfile::Constant(LinkParams { delay_s: 0.25, ..LinkParams::default() }),
//!     ..TcpScenario::default()
//! };
//! let r = run_tcp_transfer(&scn);
//! assert!(r.completed);
//! // SYN out, SYN-ACK back: the client is established after one round trip.
//! assert!((r.handshake.client_established_s.unwrap() - 0.5).abs() < 0.01);
//! ```
//!
//! # How the real stack is driven
//!
//! Each host owns a `smoltcp` `Interface` and one TCP socket on a custom `phy::Device`
//! (IP medium, no Ethernet or ARP). The device's transmit token hands each IP packet to
//! a [`SimLink`], which decides at once whether and when it arrives; arrivals sit in a
//! time-ordered heap. The loop polls both interfaces with
//! `smoltcp::time::Instant::from_micros(virtual_now)` and then jumps the clock to the
//! earliest of: next frame arrival, the stacks' own `poll_delay` timers, next sample.
//! This is the manual drive used by `smoltcp`'s loopback example, with the mock clock
//! replaced by the event queue.
//!
//! # What `smoltcp` 0.14 TCP does and does not implement
//!
//! From its README and source (`src/socket/tcp.rs`), checked 2026-12-18:
//!
//! * Implemented: MSS negotiation; window scaling (used here when the receive buffer is
//!   above 65535 bytes); out-of-order reassembly (bounded number of gaps); retransmission
//!   timer from an RTT estimate with exponential backoff; fast retransmit on three
//!   duplicate ACKs; delayed ACK; Nagle; keep-alive; zero-window probes; user timeout;
//!   congestion control `Reno` or `CUBIC` (optional cargo features, both enabled here and
//!   chosen per run) or none.
//! * Not implemented: selective acknowledgement (SACK), silly-window avoidance, path
//!   MTU discovery, urgent data. TCP timestamps are off (the README lists them as not
//!   supported; 0.14 has an opt-in generator hook that this crate does not use), so there
//!   is no PAWS and no timestamp-based RTT.
//! * Fixed constants that matter on long links: initial RTO 1 s, minimum RTO 1 s,
//!   **maximum RTO 60 s**; no limit on SYN retries; no user timeout unless set. The
//!   initial congestion window is 2 x 536 bytes.
//!
//! See `MODELS.md` for every model, its source, its simplifications and its checks.

pub mod bundle;
pub mod compare;
pub mod link;
pub mod output;
mod phy;
pub mod rng;
pub mod tcp;

pub use bundle::{
    BundleError, BundleFate, BundleNode, BundleOutcome, BundleResult, BundleScenario, BundleSpec,
    Contact, ConvergenceLayer, NodeStorage, run_bundle_scenario,
};
pub use link::{DropReason, LinkParams, LinkProfile, LinkStats, LinkStep, LinkVerdict, SimLink};
pub use output::{Event, LinkSample, Sample};
pub use tcp::{
    CongestionControl, Handshake, TcpFailure, TcpResult, TcpScenario, TcpTunables,
    run_tcp_transfer, run_tcp_transfer_with,
};
