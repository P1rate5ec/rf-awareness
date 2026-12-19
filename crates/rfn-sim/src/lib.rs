//! `rfn-sim`: scenario simulator and zero-hardware harness (plan section 4.6).
//!
//! Loads a TOML [`Scenario`], steps a deterministic fixed-`dt` simulation of drones,
//! background emitters and interference, and emits the same `rfn_types::Event`s a
//! real node fleet would (Remote ID observations, RF detections, channel counters,
//! noise-floor rises, health) into an [`EventSink`].
//!
//! The same run also feeds the link-health function (plan 14): scenario tables
//! `[[interferer]]` (positioned interference sources), `[[gcs]]` and friendly drones
//! with `[[drone.link]]` produce `LinkTelemetry` and `GnssStatus` events from the
//! GCS node id, and the simulator exposes ground truth
//! ([`Simulator::link_truth`], [`Simulator::gnss_truth`],
//! [`Simulator::interferer_truth`]), an interference map
//! ([`Simulator::interference_dbm_at`], [`Simulator::interference_grid`]) and two
//! seams ([`PathModel`], [`GnssReceiverModel`]). This is a numeric model only:
//! interference sources are numbers, nothing is transmitted and no waveform is
//! generated (R11). Each model, its simplifications and its checks are in
//! `MODELS.md`; reported causes are labels of the model, to score a "likely cause"
//! estimate against (R14).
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
//! With the default feature `zenoh`, `bus_link` signs every event into an envelope
//! per node and publishes it over the real bus to `rfn-server` (`rfn-sim demo`).
//!
//! TODO(phase0 wk3): `rid-codec` encode of each observation into BLE/Wi-Fi transport
//! frames.
//! TODO(phase0 wk4): synthetic IQ per node per band for the DSP pipeline.

#[cfg(feature = "zenoh")]
pub mod bus_link;
pub mod geo;
pub mod gnss;
pub mod interferer;
pub mod link;
pub mod propagation;
pub mod radio;
pub mod rng;
pub mod scenario;
pub mod sim;
pub mod sink;

pub use gnss::{GnssInput, GnssReceiverModel, GnssSample, SimpleGnssReceiver};
pub use link::{
    GnssTruth, InterfererTruth, LinkTruth, NO_INTERFERENCE_DBM, SourceShare, packet_success,
};
pub use propagation::{LogDistance, PathModel};
pub use scenario::{BandName, InterfererKind};
pub use scenario::{Issue, Scenario, ScenarioError, parse_node_id};
pub use sim::{DroneTruth, ExternalDroneState, GridSpec, InterferenceGrid, Simulator};
pub use sink::{
    EventSink, JsonLine, JsonlSink, SimEvent, StatsSink, StreamHasher, VecSink, event_kind,
    read_jsonl, redact_personal,
};
