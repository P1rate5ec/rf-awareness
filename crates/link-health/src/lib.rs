//! Link health: what is the radio spectrum doing to our own vehicles' links and GNSS
//! reception, and what is the likely cause?
//!
//! The [`Engine`] consumes a vehicle's own radio telemetry (`LinkTelemetry`,
//! `GnssStatus`) and what receive-only sensor nodes observe (`FloorRise`,
//! `RfDetection`, `ChannelStats`). It produces:
//!
//! - a 0 to 100 health score over time with a Good/Degraded/Critical/Lost state
//!   ([`score`]),
//! - degradation episodes ([`Episode`]),
//! - a **likely** cause with a confidence below 1.0, from an explainable evidence
//!   scorer ([`cause`]), and
//! - an evaluation against a truth timeline ([`eval`]).
//!
//! Everything here is receive-side arithmetic on logged numbers. Nothing transmits.
//! Rule R14: a cause is always "likely", never certain. See `MODELS.md` for every
//! formula, default and limit.

pub mod cause;
pub mod config;
pub mod context;
pub mod engine;
pub mod eval;
pub mod geo;
pub mod score;

pub use cause::{Attribution, ClassScore, Evidence};
pub use config::{AttributionConfig, Config, EpisodeConfig, GnssScoreConfig, LinkScoreConfig};
pub use engine::{Engine, Episode, LinkSnapshot, NodeInfo, TimelinePoint};
pub use eval::{ClassMetrics, Evaluation, PredictedPoint, TruthPoint, evaluate};
pub use geo::LatLon;

/// Every cause class, in the fixed order used by reports and confusion matrices.
pub const ALL_CAUSES: [rfn_types::LinkCause; 9] = [
    rfn_types::LinkCause::None,
    rfn_types::LinkCause::Unknown,
    rfn_types::LinkCause::RangeOrAntenna,
    rfn_types::LinkCause::CoChannelTraffic,
    rfn_types::LinkCause::WidebandNoise,
    rfn_types::LinkCause::NarrowbandInterferer,
    rfn_types::LinkCause::SweptInterferer,
    rfn_types::LinkCause::PulsedInterferer,
    rfn_types::LinkCause::GnssDegradation,
];

/// Plain-language name of a cause class (R9/R14 wording).
pub fn cause_label(c: rfn_types::LinkCause) -> &'static str {
    use rfn_types::LinkCause as C;
    match c {
        C::None => "none (healthy)",
        C::Unknown => "not determined",
        C::RangeOrAntenna => "range or antenna",
        C::CoChannelTraffic => "co-channel traffic",
        C::WidebandNoise => "wideband noise",
        C::NarrowbandInterferer => "narrowband interferer",
        C::SweptInterferer => "swept interferer",
        C::PulsedInterferer => "pulsed interferer",
        C::GnssDegradation => "GNSS interference",
    }
}

/// Plain-language name of a band.
pub fn band_label(b: rfn_types::Band) -> &'static str {
    use rfn_types::Band as B;
    match b {
        B::Ism900 => "900 MHz",
        B::Ism2400 => "2.4 GHz",
        B::Ism5800 => "5.8 GHz",
        B::GnssL1 => "GNSS L1",
        B::Other => "other band",
    }
}

/// Plain-language name of a subject, for example "control link" or "GNSS reception".
pub fn subject_label(s: rfn_types::HealthSubject) -> &'static str {
    use rfn_types::{HealthSubject as S, LinkKind as K};
    match s {
        S::Link(K::Control) => "control link",
        S::Link(K::Telemetry) => "telemetry link",
        S::Link(K::Video) => "video link",
        S::Gnss => "GNSS reception",
    }
}
