//! SAPIENT (BSI Flex 335 v2.0) messages, built with the `sapient-rs` bindings.
//!
//! - A fusion track becomes a `DetectionReport` inside a `SapientMessage`.
//! - An alert, a link-health score or a link-health episode becomes an `Alert`.
//!
//! IDs: SAPIENT asks for a UUID per node (`node_id`, from [`SapientConfig`]) and ULIDs
//! for reports and objects. Object ULIDs are derived from the track's first-seen time
//! and the track id (plus a fold of the node UUID), so every report about one track
//! carries the same `object_id`. Report and alert ULIDs use the message time and a
//! per-encoder counter, so output is deterministic for a given input.
//!
//! Locations are WGS-84 latitude/longitude in degrees with height above the ellipsoid
//! in metres (`LOCATION_COORDINATE_SYSTEM_LAT_LNG_DEG_M`, `LOCATION_DATUM_WGS84_E`); the
//! horizontal uncertainty in metres is converted to degrees for `x_error`/`y_error`.
//!
//! Not verified here: the classification strings against the SAPIENT taxonomy, and
//! the whole message set against a SAPIENT conformance harness / middleware. A
//! `Registration` message (needed before a fusion node accepts reports) is not built
//! yet.
//!
//! No operator information is ever written (R5).

use fusion::geo::{alt_m, lat_deg, lon_deg};
use fusion::{Change, Lifecycle, Track, TrackKind, TrackUpdate};
use link_health::Episode;
use prost::Message;
use rfn_types::{Band, GeoPoint, LinkHealth, LinkState};
use sap::alert::{AlertStatus, AlertType, DiscretePriority};
use sap::detection_report::{
    DetectionReportClassification, LocationOneof, Signal, SubClass, TrackObjectInfo, VelocityOneof,
};
use sap::sapient_message::Content;
use sap::{
    Alert, DetectionReport, EnuVelocity, Location, LocationCoordinateSystem, LocationDatum,
    SapientMessage,
};
use sapient_rs::bsi_flex_335_v2_0 as sap;

use crate::cot::{link_health_summary, track_summary};
use crate::text::{MAX_LONG, MAX_SHORT, clean};
use crate::{Result, SinkError};

/// ICD version string for `Registration.icd_version`.
pub const ICD_VERSION: &str = "BSI Flex 335 v2.0";

/// Top-level classification used for drone tracks (taxonomy not yet verified).
pub const CLASS_AIR: &str = "Air Vehicle";
/// Sub-class used for drone tracks (taxonomy not yet verified).
pub const SUBCLASS_UAV: &str = "UAV";

const M_PER_DEG_LAT: f64 = 111_320.0;

/// SAPIENT output settings.
#[derive(Clone, Debug, PartialEq)]
pub struct SapientConfig {
    /// This sensor's (ASM's) node UUID, as registered with the SAPIENT fusion node.
    pub node_id: uuid::Uuid,
    /// Skip RF-emitter tracks matched to a Remote ID track (as in the CoT sink).
    pub skip_rid_matched_emitters: bool,
}

impl SapientConfig {
    /// Config for a node UUID given as text.
    pub fn new(node_id: &str) -> Result<Self> {
        let node_id = uuid::Uuid::parse_str(node_id)
            .map_err(|e| SinkError::Config(format!("SAPIENT node_id is not a UUID: {e}")))?;
        Ok(Self {
            node_id,
            skip_rid_matched_emitters: true,
        })
    }
}

/// Builds SAPIENT messages; holds the counter used for report / alert ULIDs.
#[derive(Clone, Debug)]
pub struct SapientEncoder {
    cfg: SapientConfig,
    fold: u128,
    seq: u64,
}

fn timestamp(unix_ns: u64) -> prost_types::Timestamp {
    prost_types::Timestamp {
        seconds: i64::try_from(unix_ns / 1_000_000_000).unwrap_or(i64::MAX),
        nanos: i32::try_from(unix_ns % 1_000_000_000).unwrap_or(0),
    }
}

fn location(p: &GeoPoint, err_m: Option<f64>) -> Location {
    let lat = lat_deg(p);
    let err = err_m.filter(|v| v.is_finite() && *v >= 0.0);
    Location {
        x: Some(lon_deg(p)),
        y: Some(lat),
        z: alt_m(p).filter(|v| v.is_finite()),
        x_error: err.map(|m| m / (M_PER_DEG_LAT * lat.to_radians().cos().max(1e-6))),
        y_error: err.map(|m| m / M_PER_DEG_LAT),
        z_error: None,
        coordinate_system: Some(LocationCoordinateSystem::LatLngDegM as i32),
        datum: Some(LocationDatum::Wgs84E as i32),
        utm_zone: None,
    }
}

fn info(ty: &str, value: impl Into<String>) -> TrackObjectInfo {
    TrackObjectInfo {
        r#type: Some(ty.to_owned()),
        value: Some(value.into()),
        error: None,
    }
}

/// Band edges in Hz (licence-exempt band plan / GNSS L1 receive window).
fn band_edges_hz(b: Band) -> Option<(f64, f64)> {
    match b {
        Band::Ism900 => Some((902e6, 928e6)),
        Band::Ism2400 => Some((2400e6, 2483.5e6)),
        Band::Ism5800 => Some((5725e6, 5850e6)),
        Band::GnssL1 => Some((1559e6, 1610e6)),
        Band::Other => None,
    }
}

fn unit_conf(x: f64) -> Option<f32> {
    x.is_finite().then(|| x.clamp(0.0, 1.0) as f32)
}

impl SapientEncoder {
    pub fn new(cfg: SapientConfig) -> Self {
        let u = cfg.node_id.as_u128();
        // 16-bit fold of the node UUID, so object ids from two nodes differ.
        let fold = (0..8).fold(0u128, |acc, i| acc ^ ((u >> (16 * i)) & 0xFFFF));
        Self { cfg, fold, seq: 0 }
    }

    pub fn config(&self) -> &SapientConfig {
        &self.cfg
    }

    fn envelope(&self, unix_ns: u64, content: Content) -> SapientMessage {
        SapientMessage {
            timestamp: Some(timestamp(unix_ns)),
            node_id: Some(self.cfg.node_id.hyphenated().to_string()),
            destination_id: None,
            additional_information: None,
            content: Some(content),
        }
    }

    fn next_ulid(&mut self, unix_ns: u64) -> String {
        self.seq += 1;
        let rand = (self.fold << 64) | u128::from(self.seq);
        ulid::Ulid::from_parts(unix_ns / 1_000_000, rand).to_string()
    }

    /// Stable ULID for a track's object (same for every report about the track).
    pub fn object_id(&self, t: &Track) -> String {
        let rand = (1u128 << 79) | (self.fold << 64) | u128::from(t.id.0);
        ulid::Ulid::from_parts(t.first_seen.unix_ns / 1_000_000, rand).to_string()
    }

    /// `DetectionReport` for a track. `None` when the track has no position, or it is
    /// an RF emitter matched to Remote ID and the config skips those.
    pub fn track_report(&mut self, t: &Track) -> Option<SapientMessage> {
        let pos = t.position.as_ref()?;
        if self.cfg.skip_rid_matched_emitters
            && matches!(t.kind, TrackKind::RfEmitter { .. })
            && t.rid_match.is_some()
        {
            return None;
        }
        let conf = unit_conf(f64::from(t.confidence));
        let mut object_info = vec![
            info(
                "track_kind",
                match t.kind {
                    TrackKind::RemoteId { .. } => "remote_id",
                    TrackKind::RfEmitter { .. } => "rf_emitter",
                },
            ),
            info(
                "lifecycle",
                match t.lifecycle {
                    Lifecycle::Tentative => "tentative",
                    Lifecycle::Confirmed => "confirmed",
                    Lifecycle::Coasting => "coasting",
                    Lifecycle::Dropped => "dropped",
                },
            ),
            info("nodes", t.sources.len().to_string()),
            info("summary", track_summary(t)),
        ];
        if t.is_non_cooperative() {
            object_info.push(info("non_cooperative", "possible"));
        }
        let mut signal = Vec::new();
        let mut id = None;
        match &t.kind {
            TrackKind::RemoteId { uas_id, .. } => {
                id = Some(clean(uas_id, MAX_SHORT));
            }
            TrackKind::RfEmitter {
                band,
                class,
                hopping,
            } => {
                object_info.push(info("emitter_class", format!("{class:?}")));
                object_info.push(info("hopping", hopping.to_string()));
                let amp = t
                    .sources
                    .iter()
                    .map(|s| f32::from(s.last_power_cdb) / 10.0)
                    .reduce(f32::max);
                let (lo, hi) = band_edges_hz(*band).unzip();
                signal.push(Signal {
                    amplitude: amp,
                    start_frequency: lo.map(|v| v as f32),
                    centre_frequency: lo.zip(hi).map(|(a, b)| ((a + b) / 2.0) as f32),
                    stop_frequency: hi.map(|v| v as f32),
                    pulse_duration: None,
                });
            }
        }
        let velocity_oneof = t.kf.as_ref().and_then(|kf| {
            (kf.vel.e.is_finite() && kf.vel.n.is_finite()).then(|| {
                VelocityOneof::EnuVelocity(EnuVelocity {
                    east_rate: Some(kf.vel.e),
                    north_rate: Some(kf.vel.n),
                    up_rate: (kf.vertical_observed && kf.vel.u.is_finite()).then_some(kf.vel.u),
                    east_rate_error: None,
                    north_rate_error: None,
                    up_rate_error: None,
                })
            })
        });
        let report = DetectionReport {
            report_id: Some(self.next_ulid(t.last_seen.unix_ns)),
            object_id: Some(self.object_id(t)),
            task_id: None,
            state: (t.lifecycle == Lifecycle::Dropped).then(|| "lost".to_owned()),
            detection_confidence: conf,
            track_info: Vec::new(),
            prediction_location: None,
            object_info,
            classification: vec![DetectionReportClassification {
                r#type: Some(CLASS_AIR.to_owned()),
                confidence: conf,
                sub_class: vec![SubClass {
                    r#type: Some(SUBCLASS_UAV.to_owned()),
                    confidence: conf,
                    level: Some(1),
                    sub_class: Vec::new(),
                }],
            }],
            behaviour: Vec::new(),
            associated_file: Vec::new(),
            signal,
            associated_detection: Vec::new(),
            derived_detection: Vec::new(),
            colour: None,
            id,
            location_oneof: Some(LocationOneof::Location(location(pos, t.uncertainty_m))),
            velocity_oneof,
        };
        Some(self.envelope(t.last_seen.unix_ns, Content::DetectionReport(report)))
    }

    /// `DetectionReport` for a fusion [`TrackUpdate`]; a dropped track is reported
    /// with `state = "lost"`.
    pub fn track_update_report(&mut self, u: &TrackUpdate) -> Option<SapientMessage> {
        let mut msg = self.track_report(&u.track)?;
        if matches!(u.change, Change::Dropped)
            && let Some(Content::DetectionReport(r)) = msg.content.as_mut()
        {
            r.state = Some("lost".to_owned());
        }
        Some(msg)
    }

    #[allow(clippy::too_many_arguments)]
    fn alert_msg(
        &mut self,
        unix_ns: u64,
        ty: AlertType,
        status: AlertStatus,
        priority: DiscretePriority,
        description: String,
        confidence: Option<f32>,
        loc: Option<Location>,
        extra: Option<String>,
    ) -> SapientMessage {
        let alert = Alert {
            alert_id: Some(self.next_ulid(unix_ns)),
            alert_type: Some(ty as i32),
            status: Some(status as i32),
            description: Some(clean(&description, MAX_LONG)),
            region_id: None,
            priority: Some(priority as i32),
            ranking: None,
            confidence,
            associated_file: Vec::new(),
            associated_detection: Vec::new(),
            additional_information: extra.map(|s| clean(&s, MAX_LONG)),
            location_oneof: loc.map(sap::alert::LocationOneof::Location),
        };
        self.envelope(unix_ns, Content::Alert(alert))
    }

    /// SAPIENT `Alert` for an alert from the `alerts` engine. Uses only its title,
    /// text, severity and drone location, never its operator field.
    pub fn alert(&mut self, a: &alerts::Alert) -> SapientMessage {
        use alerts::Severity as S;
        let (ty, prio) = match a.severity {
            S::Info => (AlertType::Information, DiscretePriority::Low),
            S::Low => (AlertType::Warning, DiscretePriority::Low),
            S::Medium => (AlertType::Warning, DiscretePriority::Medium),
            S::High => (AlertType::Critical, DiscretePriority::High),
            S::Critical => (AlertType::Critical, DiscretePriority::High),
        };
        self.alert_msg(
            a.ts.unix_ns,
            ty,
            AlertStatus::Active,
            prio,
            format!("{}: {}", a.title, a.text),
            None,
            a.location
                .as_ref()
                .map(|p| location(p, a.location_uncertainty_m)),
            a.track_id.map(|t| format!("track {}", t.0)),
        )
    }

    /// SAPIENT `Alert` for a link-health score at time `t_unix_ns`: `Information` +
    /// `Clear` when good, `Warning` when degraded, `Critical` when critical or lost.
    pub fn link_health_alert(&mut self, h: &LinkHealth, t_unix_ns: u64) -> SapientMessage {
        let (ty, status, prio) = match h.state {
            LinkState::Good => (
                AlertType::Information,
                AlertStatus::Clear,
                DiscretePriority::Low,
            ),
            LinkState::Degraded => (
                AlertType::Warning,
                AlertStatus::Active,
                DiscretePriority::Medium,
            ),
            LinkState::Critical | LinkState::Lost => (
                AlertType::Critical,
                AlertStatus::Active,
                DiscretePriority::High,
            ),
        };
        self.alert_msg(
            t_unix_ns,
            ty,
            status,
            prio,
            link_health_summary(h),
            unit_conf(f64::from(h.confidence_milli) / 1000.0),
            h.position.as_ref().map(|p| location(p, None)),
            Some(format!("link_health score={}", h.score)),
        )
    }

    /// SAPIENT `Alert` for a link-health degradation episode (`Clear` once closed).
    pub fn episode_alert(&mut self, e: &Episode) -> SapientMessage {
        let ty = match e.worst_state {
            LinkState::Good => AlertType::Information,
            LinkState::Degraded => AlertType::Warning,
            LinkState::Critical | LinkState::Lost => AlertType::Critical,
        };
        let status = if e.open {
            AlertStatus::Active
        } else {
            AlertStatus::Clear
        };
        let desc = format!(
            "{} {} ({}): degraded for {:.0} s, worst {:?}, lowest score {:.0}. Likely cause: {} (confidence {:.2}).",
            e.vehicle,
            link_health::subject_label(e.subject),
            link_health::band_label(e.band),
            e.duration_s(),
            e.worst_state,
            e.min_score,
            link_health::cause_label(e.likely_cause),
            e.confidence
        );
        let loc = e.mean_position.map(|p| Location {
            x: Some(p.lon_deg),
            y: Some(p.lat_deg),
            z: p.alt_m.filter(|v| v.is_finite()),
            x_error: None,
            y_error: None,
            z_error: None,
            coordinate_system: Some(LocationCoordinateSystem::LatLngDegM as i32),
            datum: Some(LocationDatum::Wgs84E as i32),
            utm_zone: None,
        });
        self.alert_msg(
            e.end_unix_ns,
            ty,
            status,
            DiscretePriority::Medium,
            desc,
            unit_conf(e.confidence),
            loc,
            Some(format!("link_health episode {}", e.id)),
        )
    }
}

/// Protobuf encoding of one message.
pub fn encode(msg: &SapientMessage) -> Vec<u8> {
    msg.encode_to_vec()
}

/// SAPIENT stream framing: 4-byte little-endian length, then the protobuf message.
pub fn encode_framed(msg: &SapientMessage) -> Vec<u8> {
    let body = msg.encode_to_vec();
    let len = u32::try_from(body.len()).unwrap_or(u32::MAX);
    let mut out = Vec::with_capacity(body.len() + 4);
    out.extend_from_slice(&len.to_le_bytes());
    out.extend_from_slice(&body);
    out
}

/// Decode one protobuf message (tests and tools).
pub fn decode(bytes: &[u8]) -> std::result::Result<SapientMessage, prost::DecodeError> {
    SapientMessage::decode(bytes)
}
