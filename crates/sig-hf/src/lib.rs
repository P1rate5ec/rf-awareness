//! A simplified HF (3 to 30 MHz) propagation model for the simulation platform.
//!
//! **This is not VOACAP and not ITU-R P.533.** It is a compact, documented model that
//! gets the first-order behaviour right (MUF by the secant law over a curved Earth,
//! skip zone, D-layer absorption by day, noise by ITU-R P.372 man-made formulas) so a
//! map can show where and when a band is open. `MODELS.md` lists each formula, its
//! source and exactly how the result differs from VOACAP.
//!
//! Receiver-side quantities only: nothing here produces a waveform or drives a radio.
//! Time is always passed in as unix seconds; there is no wall clock.
//!
//! Units follow the platform contract: Hz, m, s, dBm, dB (loss positive), degrees.

pub mod geo;
pub mod groundwave;
pub mod iono;
pub mod loss;
pub mod noise;
pub mod predict;
pub mod solar;

pub use geo::{HopGeometry, Site};
pub use groundwave::Ground;
pub use iono::IonoParams;
pub use noise::Environment;
pub use predict::{
    CoverageGrid, HfLink, Mode, MufLufPoint, Prediction, Reliability, muf_luf_curve,
};

/// Errors returned by this crate.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum HfError {
    /// Frequency outside the 2 to 30 MHz range the model accepts.
    #[error("frequency {0} Hz is outside 2 MHz to 30 MHz")]
    Frequency(f64),
    /// A parameter is out of range.
    #[error("invalid parameter: {0}")]
    Parameter(&'static str),
}
