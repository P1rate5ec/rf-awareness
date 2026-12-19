//! Cursor on Target events for TAK.
//!
//! | Input | CoT `type` | `uid` |
//! |---|---|---|
//! | Remote ID track, UAS ID in [`CotConfig::friendly_uas_ids`] | `a-f-A` + suffix | `<prefix>.track.<id>` |
//! | any other drone track (Remote ID or RF-only) | `a-u-A` + suffix | `<prefix>.track.<id>` |
//! | alert with a location | `b-m-p-s-m` (spot marker) | `<prefix>.alert.<id>` |
//! | link-health score / episode of an own vehicle | `b-m-p-s-m` | `<prefix>.link.<vehicle>.<subject>` |
//!
//! Times: `time` and `start` are the observation time (track `last_seen`, alert time,
//! sample time), so output is deterministic; `stale` is `start` plus the configured
//! lifetime. A dropped track is sent with `stale == start` so TAK clients remove it.
//! Position: `hae` is WGS-84 height above ellipsoid when known, `ce` is the track's
//! horizontal uncertainty (Remote ID: 1-sigma filter estimate; RF-only: coarse
//! bounding radius), `le` is unknown.
//!
//! No operator information is ever written (R5): see the crate docs.

use cottak::core::detail::{Contact, Link, Remarks, Track as CotTrack};
use cottak::core::{CotType, Event, Point};
use fusion::geo::{alt_m, lat_deg, lon_deg};
use fusion::{Change, Lifecycle, MatchStrength, Track, TrackKind, TrackUpdate};
use link_health::{Episode, band_label, cause_label, subject_label};
use rfn_types::{EmitterClass, GeoPoint, HealthSubject, LinkHealth, LinkKind, LinkState};
use time::{Duration, OffsetDateTime};

use crate::text::{MAX_LONG, MAX_SHORT, clean, uid_part};
use crate::{Result, SinkError};

/// `how` for a position that came from the drone's own GNSS via Remote ID.
pub const HOW_GPS: &str = "m-g";
/// `how` for a fused / estimated position (RF-only centroid, alert, link-health marker).
pub const HOW_FUSED: &str = "m-f";
/// Spot map marker, used for alerts and link-health markers.
pub const TYPE_MARKER: &str = "b-m-p-s-m";

/// CoT output settings.
#[derive(Clone, Debug, PartialEq)]
pub struct CotConfig {
    /// Prefix of every `uid`; make it unique per site / fusion instance, because
    /// track ids are only unique within one fusion engine.
    pub uid_prefix: String,
    /// Appended to the air type, e.g. `-M-F-Q` for the MIL-STD-2525 UAV symbol.
    /// Empty by default: plain `a-u-A` / `a-f-A`.
    pub air_type_suffix: String,
    /// Remote ID UAS IDs of the customer's own drones, shown as friendly (`a-f-A`).
    pub friendly_uas_ids: Vec<String>,
    /// Skip RF-emitter tracks that are matched to a Remote ID track (the RID track
    /// already shows that drone, with a better position).
    pub skip_rid_matched_emitters: bool,
    /// Lifetime of track events, seconds.
    pub track_stale_s: f64,
    /// Lifetime of alert markers, seconds.
    pub alert_stale_s: f64,
    /// Lifetime of link-health markers, seconds.
    pub link_stale_s: f64,
}

impl Default for CotConfig {
    fn default() -> Self {
        Self {
            uid_prefix: "rfn".into(),
            air_type_suffix: String::new(),
            friendly_uas_ids: Vec::new(),
            skip_rid_matched_emitters: true,
            track_stale_s: 30.0,
            alert_stale_s: 300.0,
            link_stale_s: 60.0,
        }
    }
}

impl CotConfig {
    fn prefix(&self) -> String {
        uid_part(&self.uid_prefix)
    }

    /// The `uid` used for a fusion track.
    pub fn track_uid(&self, id: fusion::TrackId) -> String {
        format!("{}.track.{}", self.prefix(), id.0)
    }

    fn air_type(&self, friendly: bool) -> Result<CotType> {
        let aff = if friendly { 'f' } else { 'u' };
        let suffix = clean(&self.air_type_suffix, MAX_SHORT);
        Ok(CotType::new(format!("a-{aff}-A{suffix}"))?)
    }
}

/// Nanosecond timestamp to `OffsetDateTime`.
pub fn to_datetime(unix_ns: u64) -> Result<OffsetDateTime> {
    OffsetDateTime::from_unix_timestamp_nanos(i128::from(unix_ns))
        .map(cottak::core::timestamp::truncate_ms)
        .map_err(|_| SinkError::Time(unix_ns))
}

fn stale_after(s: f64) -> Duration {
    Duration::seconds_f64(if s.is_finite() { s.max(0.0) } else { 0.0 })
}

/// Round to `digits` decimals so the XML carries no float noise (`92.80000000000001`).
fn round(x: f64, digits: i32) -> f64 {
    let k = 10f64.powi(digits);
    (x * k).round() / k
}

fn point(p: &GeoPoint, ce_m: Option<f64>) -> Result<Point> {
    // GeoPoint holds 1e-7 degrees and decimetres: keep exactly that precision.
    let mut pt = Point::new(round(lat_deg(p), 7), round(lon_deg(p), 7))?;
    pt.hae = alt_m(p).filter(|v| v.is_finite()).map(|v| round(v, 1));
    pt.ce = ce_m
        .filter(|v| v.is_finite() && *v >= 0.0)
        .map(|v| round(v, 1));
    pt.validate()?;
    Ok(pt)
}

fn base(uid: String, ty: CotType, how: &str, pt: Point, t_ns: u64, stale_s: f64) -> Result<Event> {
    let t = to_datetime(t_ns)?;
    let mut ev = Event::new(uid, ty, pt).with_how(how);
    ev.time = t;
    ev.start = t;
    ev.stale = t + stale_after(stale_s);
    Ok(ev)
}

fn class_label(c: EmitterClass) -> &'static str {
    match c {
        EmitterClass::DroneControl => "drone control link",
        EmitterClass::DroneVideo => "drone video link",
        EmitterClass::Wifi => "Wi-Fi",
        EmitterClass::Bluetooth => "Bluetooth",
        EmitterClass::PttRadio => "PTT radio",
        EmitterClass::JammerLike => "interference-like emitter",
        EmitterClass::Noise => "noise",
        EmitterClass::Unknown => "unknown emitter",
    }
}

fn lifecycle_label(l: Lifecycle) -> &'static str {
    match l {
        Lifecycle::Tentative => "tentative",
        Lifecycle::Confirmed => "confirmed",
        Lifecycle::Coasting => "coasting",
        Lifecycle::Dropped => "dropped",
    }
}

/// Short human-readable name of a track (CoT callsign; also used by SAPIENT).
pub fn track_callsign(t: &Track) -> String {
    match &t.kind {
        TrackKind::RemoteId { uas_id, .. } => clean(&format!("RID {uas_id}"), MAX_SHORT),
        TrackKind::RfEmitter { band, .. } => format!("RF {} #{}", band_label(*band), t.id.0),
    }
}

/// Plain-language summary of a track. Never contains operator information.
pub fn track_summary(t: &Track) -> String {
    let nodes = t.sources.len();
    let mut s = match &t.kind {
        TrackKind::RemoteId { uas_id, .. } => format!(
            "Remote ID drone {}: {}, confidence {:.2}, heard by {nodes} node(s). Position from its Remote ID broadcast, filtered.",
            clean(uas_id, MAX_SHORT),
            lifecycle_label(t.lifecycle),
            t.confidence
        ),
        TrackKind::RfEmitter {
            band,
            class,
            hopping,
        } => {
            let hop = if *hopping { ", frequency hopping" } else { "" };
            let mut s = format!(
                "RF detection: {} {}{hop}, {}, confidence {:.2}, {nodes} node(s).",
                band_label(*band),
                class_label(*class),
                lifecycle_label(t.lifecycle),
                t.confidence
            );
            match t.rid_match {
                Some(m) => s.push_str(&format!(
                    " {} match to Remote ID track {}.",
                    match m.strength {
                        MatchStrength::Possible => "Possible",
                        MatchStrength::Probable => "Probable",
                    },
                    m.track.0
                )),
                None if t.is_non_cooperative() => {
                    s.push_str(" No matching Remote ID: non-cooperative drone, possible.")
                }
                None => s.push_str(" No matching Remote ID yet."),
            }
            s.push_str(" Location is a coarse estimate from the detecting nodes.");
            s
        }
    };
    if let Some(u) = t.uncertainty_m.filter(|u| u.is_finite()) {
        s.push_str(&format!(" Uncertainty about {u:.0} m."));
    }
    clean(&s, MAX_LONG)
}

/// CoT event for a track. `Ok(None)` when the track has no position yet, or it is an
/// RF emitter matched to a Remote ID track and [`CotConfig::skip_rid_matched_emitters`]
/// is set.
pub fn track_event(t: &Track, cfg: &CotConfig) -> Result<Option<Event>> {
    let Some(pos) = t.position.as_ref() else {
        return Ok(None);
    };
    let (friendly, how) = match &t.kind {
        TrackKind::RemoteId { uas_id, .. } => {
            (cfg.friendly_uas_ids.iter().any(|f| f == uas_id), HOW_GPS)
        }
        TrackKind::RfEmitter { .. } => {
            if cfg.skip_rid_matched_emitters && t.rid_match.is_some() {
                return Ok(None);
            }
            (false, HOW_FUSED)
        }
    };
    let stale_s = if t.lifecycle == Lifecycle::Dropped {
        0.0
    } else {
        cfg.track_stale_s
    };
    let mut ev = base(
        cfg.track_uid(t.id),
        cfg.air_type(friendly)?,
        how,
        point(pos, t.uncertainty_m)?,
        t.last_seen.unix_ns,
        stale_s,
    )?;
    ev.detail.set(Contact::new(track_callsign(t)));
    if let Some(kf) = &t.kf {
        let (e, n) = (kf.vel.e, kf.vel.n);
        if e.is_finite() && n.is_finite() {
            let course = e.atan2(n).to_degrees().rem_euclid(360.0);
            ev.detail.set(CotTrack::new(
                (course * 10.0).round() / 10.0,
                (e.hypot(n) * 100.0).round() / 100.0,
            ));
        }
    }
    ev.detail.set(Remarks::new(track_summary(t)));
    Ok(Some(ev))
}

/// CoT event for a fusion [`TrackUpdate`]: as [`track_event`], and a
/// [`Change::Dropped`] update is sent already stale so TAK clients remove the icon.
pub fn track_update_event(u: &TrackUpdate, cfg: &CotConfig) -> Result<Option<Event>> {
    let Some(mut ev) = track_event(&u.track, cfg)? else {
        return Ok(None);
    };
    if matches!(u.change, Change::Dropped) {
        ev.stale = ev.start;
    }
    Ok(Some(ev))
}

fn severity_label(s: alerts::Severity) -> &'static str {
    match s {
        alerts::Severity::Info => "info",
        alerts::Severity::Low => "low",
        alerts::Severity::Medium => "medium",
        alerts::Severity::High => "high",
        alerts::Severity::Critical => "critical",
    }
}

/// CoT spot marker for an alert. `Ok(None)` when the alert has no location (for
/// example "node offline"). Uses only the alert's title, text and drone location,
/// never its operator field.
pub fn alert_event(a: &alerts::Alert, cfg: &CotConfig) -> Result<Option<Event>> {
    let Some(loc) = a.location.as_ref() else {
        return Ok(None);
    };
    let mut ev = base(
        format!("{}.alert.{}", cfg.prefix(), a.id),
        CotType::new(TYPE_MARKER)?,
        HOW_FUSED,
        point(loc, a.location_uncertainty_m)?,
        a.ts.unix_ns,
        cfg.alert_stale_s,
    )?;
    ev.detail.set(Contact::new(clean(&a.title, MAX_SHORT)));
    ev.detail.set(Remarks::new(clean(
        &format!("[{}] {}", severity_label(a.severity), a.text),
        MAX_LONG,
    )));
    if let Some(id) = a.track_id {
        ev.detail.set(Link {
            uid: Some(cfg.track_uid(id)),
            relation: Some("p-p".into()),
            ..Link::default()
        });
    }
    Ok(Some(ev))
}

fn subject_uid(s: HealthSubject) -> &'static str {
    match s {
        HealthSubject::Link(LinkKind::Control) => "control",
        HealthSubject::Link(LinkKind::Telemetry) => "telemetry",
        HealthSubject::Link(LinkKind::Video) => "video",
        HealthSubject::Gnss => "gnss",
    }
}

fn state_label(s: LinkState) -> &'static str {
    match s {
        LinkState::Good => "good",
        LinkState::Degraded => "degraded",
        LinkState::Critical => "critical",
        LinkState::Lost => "lost",
    }
}

fn link_uid(cfg: &CotConfig, vehicle: &str, s: HealthSubject) -> String {
    format!(
        "{}.link.{}.{}",
        cfg.prefix(),
        uid_part(vehicle),
        subject_uid(s)
    )
}

/// Plain-language line for a link-health score (R14: a cause is always "likely").
pub fn link_health_summary(h: &LinkHealth) -> String {
    let mut s = format!(
        "{} {} ({}): score {}, {}.",
        clean(&h.vehicle, MAX_SHORT),
        subject_label(h.subject),
        band_label(h.band),
        h.score,
        state_label(h.state)
    );
    if !matches!(h.cause, rfn_types::LinkCause::None) {
        s.push_str(&format!(
            " Likely cause: {} (confidence {:.2}).",
            cause_label(h.cause),
            f64::from(h.confidence_milli.min(1000)) / 1000.0
        ));
    }
    clean(&s, MAX_LONG)
}

/// CoT marker for a link-health score of an own vehicle at time `t_unix_ns`.
/// `Ok(None)` when the sample has no vehicle position.
pub fn link_health_event(h: &LinkHealth, t_unix_ns: u64, cfg: &CotConfig) -> Result<Option<Event>> {
    let Some(pos) = h.position.as_ref() else {
        return Ok(None);
    };
    let mut ev = base(
        link_uid(cfg, &h.vehicle, h.subject),
        CotType::new(TYPE_MARKER)?,
        HOW_FUSED,
        point(pos, None)?,
        t_unix_ns,
        cfg.link_stale_s,
    )?;
    ev.detail.set(Contact::new(clean(
        &format!(
            "{} {}: {}",
            h.vehicle,
            subject_label(h.subject),
            state_label(h.state)
        ),
        MAX_SHORT,
    )));
    ev.detail.set(Remarks::new(link_health_summary(h)));
    Ok(Some(ev))
}

/// CoT marker for a link-health degradation episode, at the vehicle's mean position.
/// `Ok(None)` when the episode has no position.
pub fn episode_event(e: &Episode, cfg: &CotConfig) -> Result<Option<Event>> {
    let Some(p) = e.mean_position else {
        return Ok(None);
    };
    let mut pt = Point::new(round(p.lat_deg, 7), round(p.lon_deg, 7))?;
    pt.hae = p.alt_m.filter(|v| v.is_finite()).map(|v| round(v, 1));
    let mut ev = base(
        format!("{}.episode.{}", link_uid(cfg, &e.vehicle, e.subject), e.id),
        CotType::new(TYPE_MARKER)?,
        HOW_FUSED,
        pt,
        e.end_unix_ns,
        cfg.link_stale_s,
    )?;
    ev.start = to_datetime(e.start_unix_ns)?.min(ev.time);
    ev.detail.set(Contact::new(clean(
        &format!("{} {} episode", e.vehicle, subject_label(e.subject)),
        MAX_SHORT,
    )));
    let mut s = format!(
        "{} {} ({}): degraded for {:.0} s{}, worst {}, lowest score {:.0}. Likely cause: {} (confidence {:.2}).",
        e.vehicle,
        subject_label(e.subject),
        band_label(e.band),
        e.duration_s(),
        if e.open { " (ongoing)" } else { "" },
        state_label(e.worst_state),
        e.min_score,
        cause_label(e.likely_cause),
        e.confidence,
    );
    if let Some((c, p)) = e.runner_up {
        s.push_str(&format!(" Runner-up: {} ({p:.2}).", cause_label(c)));
    }
    ev.detail.set(Remarks::new(clean(&s, MAX_LONG)));
    Ok(Some(ev))
}

/// The XML declaration TAK clients expect before each event.
pub const XML_DECLARATION: &str = r#"<?xml version="1.0" encoding="UTF-8" standalone="yes"?>"#;

/// One event as a standalone XML document (declaration + `<event>`), as sent in a UDP
/// datagram or on a TCP stream.
pub fn to_document(ev: &Event) -> Result<String> {
    Ok(format!("{XML_DECLARATION}{}", ev.to_xml_string()?))
}

/// Many events as one file: one document per line. Each line parses on its own.
pub fn to_lines<'a>(evs: impl IntoIterator<Item = &'a Event>) -> Result<String> {
    let mut out = String::new();
    for ev in evs {
        out.push_str(&to_document(ev)?);
        out.push('\n');
    }
    Ok(out)
}
