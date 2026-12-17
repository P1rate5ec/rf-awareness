//! `rfn-sim`: scenario simulator and zero-hardware harness (plan section 4.6).
//!
//! Loads a TOML [`Scenario`], steps a deterministic fixed-`dt` simulation of drones,
//! background emitters and interference, and emits the same `rfn_types::Event`s a
//! real node fleet would (Remote ID observations, RF detections, channel counters,
//! noise-floor rises, health) into an [`EventSink`].
//!
//! Receive-only by construction (R4): nothing here touches an SDR or a radio.
//! Metadata only (R1): RF emitters produce feature-level `Detection`s, never content.
//! Operator ID and position are always wrapped in `PersonalInfo` (R5) and are stripped
//! from JSON-lines output unless explicitly requested.
//!
//! ```no_run
//! use rfn_sim::{Scenario, Simulator, VecSink};
//! let sc = Scenario::load("scenarios/two-drones.toml").unwrap();
//! let mut sim = Simulator::new(&sc).unwrap();
//! let mut sink = VecSink::default();
//! sim.run(&mut sink);
//! println!("{} events", sink.events.len());
//! ```
//!
//! TODO(phase0 wk3): `rid-codec` encode of each observation into BLE/Wi-Fi transport
//! frames, and a bus sink that signs envelopes per node and publishes over Zenoh.
//! TODO(phase0 wk4): synthetic IQ per node per band for the DSP pipeline.

pub mod geo;
pub mod radio;
pub mod rng;
pub mod scenario;
pub mod sim;
pub mod sink;

pub use scenario::{Issue, Scenario, ScenarioError, parse_node_id};
pub use sim::{DroneTruth, Simulator};
pub use sink::{
    EventSink, JsonLine, JsonlSink, SimEvent, StatsSink, StreamHasher, VecSink, event_kind,
    read_jsonl, redact_personal,
};
