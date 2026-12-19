//! Alert rule engine and sinks (plan sections 4.5 "Alert rules" and 4.7).
//!
//! - [`AlertConfig`]: TOML rules (`drone_without_remote_id`, `drone_in_zone`,
//!   `floor_rise`, `node_offline`) with severity, cooldown and quiet hours.
//! - [`AlertEngine`]: feed it [`fusion::TrackUpdate`]s, verified events and ticks; it
//!   returns [`Alert`]s, deduplicated per (rule, subject) within the cooldown.
//! - [`AlertSink`]: async delivery trait; [`LogSink`], [`WebhookSink`] (JSON POST, the
//!   generic route to a customer's PTT gateway), and SMS/email sinks over stub traits.
//!
//! Receive-only system: no sink keys a radio or transmits RF (R4). Alert text never
//! contains operator ID or location (R5), and no sink ever sends personal information.

pub mod config;
pub mod engine;
pub mod geofence;
pub mod sink;

pub use config::{AlertConfig, Condition, ConfigError, QuietHours, RuleConfig, Severity};
pub use engine::AlertEngine;
pub use geofence::Polygon;
pub use sink::{
    AlertSink, DeliveryReceipt, EmailSink, EmailTransport, LogSink, SinkError, SinkRouter,
    SmsGateway, SmsSink, Unconfigured, WebhookConfig, WebhookPayload, WebhookSink,
};

use fusion::{OperatorInfo, TrackId};
use rfn_types::{GeoPoint, NodeId, Timestamp};
use serde::Serialize;

/// Which rule kind raised an alert.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum AlertKind {
    DroneWithoutRemoteId,
    DroneInZone,
    FloorRise,
    NodeOffline,
}

/// An alert. Serialises **without** operator information.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Alert {
    /// Monotonic per engine.
    pub id: u64,
    pub rule_id: String,
    pub kind: AlertKind,
    pub severity: Severity,
    pub ts: Timestamp,
    /// Dedup subject, e.g. `track:7` or `node:<hex>`.
    pub subject: String,
    pub title: String,
    /// Plain text suitable for SMS / PTT text / TTS. Never contains personal information.
    pub text: String,
    /// Sink ids this alert should go to.
    pub sinks: Vec<String>,
    pub track_id: Option<TrackId>,
    pub node: Option<NodeId>,
    /// Drone / emitter location (not the operator's).
    pub location: Option<GeoPoint>,
    pub location_uncertainty_m: Option<f64>,
    /// Operator information from Remote ID, still wrapped (R5). Never serialised here.
    #[serde(skip)]
    pub operator: Option<OperatorInfo>,
}
