//! Path-loss models for the simulation platform, behind one [`PathModel`] trait.
//!
//! Everything here is a receiver-side number: basic transmission loss in dB between
//! isotropic antennas, delay, and link-budget arithmetic. Nothing is transmitted and no
//! waveform is produced.
//!
//! Models: [`FreeSpace`], [`LogDistance`], [`TwoRay`], [`TerrainDiffraction`] (ITU-R
//! P.526), [`Tr38901`] (3GPP RMa / UMa / UMi), [`Tr36777`] (3GPP aerial vehicles), and
//! [`Composite`] to add further loss terms (clutter, rain, gas) from other crates.
//! See `MODELS.md` for sources, validity ranges, simplifications and checks.
//!
//! Units: Hz, m, s, dB (loss positive), dBm, degrees (WGS-84).

mod basic;
mod composite;
mod diffraction;
mod rng;
pub mod tr36777;
pub mod tr38901;
pub mod units;

pub use basic::{FreeSpace, LogDistance, TwoRay, TwoRayMode, free_space_loss_db};
pub use composite::{Composite, ExtraLoss, FnLoss};
pub use diffraction::{
    DiffractionMethod, TerrainDiffraction, bullington_loss_db, dominant_edge, knife_edge_loss_db,
    knife_edge_v,
};
pub use terrain::Profile;
pub use tr36777::{AerialScenario, Tr36777};
pub use tr38901::{BsEnd, LosMode, Scenario, Tr38901};
pub use units::{LinkBudget, LinkBudgetInput};

use serde::{Deserialize, Serialize};

/// Speed of light in vacuum, m/s.
pub const SPEED_OF_LIGHT_M_S: f64 = 299_792_458.0;

/// One end of a link.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Endpoint {
    /// WGS-84 latitude, degrees.
    pub lat: f64,
    /// WGS-84 longitude, degrees.
    pub lon: f64,
    /// Antenna height above local ground, metres.
    pub height_agl_m: f64,
    /// Antenna gain towards the other end, dBi. Not included in `PathResult::loss_db`;
    /// used by [`LinkBudgetInput::for_path`].
    pub antenna_gain_dbi: f64,
}

impl Endpoint {
    /// An endpoint with an isotropic (0 dBi) antenna.
    pub fn new(lat: f64, lon: f64, height_agl_m: f64) -> Self {
        Self {
            lat,
            lon,
            height_agl_m,
            antenna_gain_dbi: 0.0,
        }
    }
}

/// Coarse land-use class around the path. The models here do not read it directly (each
/// 3GPP scenario is chosen explicitly); it selects a default model in
/// [`default_model_for`] and is available to plug-in loss terms such as clutter.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Environment {
    /// Open ground or water, no clutter.
    #[default]
    Open,
    /// Countryside, scattered low buildings.
    Rural,
    /// Residential, low-rise.
    Suburban,
    /// City, antennas above rooftops.
    Urban,
    /// Street canyons, antennas below rooftops.
    DenseUrban,
}

/// Everything a model needs to evaluate one path at one instant.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PathInput {
    /// Transmitting end.
    pub tx: Endpoint,
    /// Receiving end.
    pub rx: Endpoint,
    /// Carrier frequency, Hz.
    pub freq_hz: f64,
    /// Terrain profile from `tx` to `rx` (first sample under `tx`). `None` = flat ground.
    pub profile: Option<Profile>,
    /// Time availability, percent (for models with time variability such as ITM).
    /// The models in this crate ignore it and return median values.
    pub time_pct: Option<f64>,
    /// Location availability, percent. Ignored by the models in this crate.
    pub location_pct: Option<f64>,
    /// Land-use class around the path.
    pub environment: Environment,
}

impl PathInput {
    /// A path between two endpoints with no terrain profile.
    pub fn new(tx: Endpoint, rx: Endpoint, freq_hz: f64) -> Self {
        Self {
            tx,
            rx,
            freq_hz,
            profile: None,
            time_pct: None,
            location_pct: None,
            environment: Environment::Open,
        }
    }

    /// A flat-ground path of a given ground distance, for callers that have no
    /// coordinates. The endpoints are placed on the equator, where the WGS-84 geodesic
    /// length is exactly `a * delta_lon`.
    pub fn from_distance(distance_m: f64, freq_hz: f64, tx_agl_m: f64, rx_agl_m: f64) -> Self {
        let dlon = (distance_m / terrain::geo::WGS84_A_M).to_degrees();
        Self::new(
            Endpoint::new(0.0, 0.0, tx_agl_m),
            Endpoint::new(0.0, dlon, rx_agl_m),
            freq_hz,
        )
    }

    /// Attaches a terrain profile.
    #[must_use]
    pub fn with_profile(mut self, profile: Profile) -> Self {
        self.profile = Some(profile);
        self
    }

    /// Sets the environment class.
    #[must_use]
    pub fn with_environment(mut self, environment: Environment) -> Self {
        self.environment = environment;
        self
    }

    /// Ground (2D) distance, metres: the profile length when a profile with at least two
    /// samples is attached, otherwise the WGS-84 geodesic distance between the endpoints.
    pub fn distance_2d_m(&self) -> f64 {
        match &self.profile {
            Some(p) if p.len() >= 2 && p.total_distance_m() > 0.0 => p.total_distance_m(),
            _ => terrain::geo::distance_m((self.tx.lat, self.tx.lon), (self.rx.lat, self.rx.lon)),
        }
    }

    /// Antenna heights `(tx, rx)` used for the slant distance: terrain height plus height
    /// above ground when a profile is attached, otherwise height above ground only.
    pub fn antenna_heights_m(&self) -> (f64, f64) {
        match &self.profile {
            Some(p) if p.len() >= 2 => (
                p.elevation_m[0] + self.tx.height_agl_m,
                p.elevation_m[p.len() - 1] + self.rx.height_agl_m,
            ),
            _ => (self.tx.height_agl_m, self.rx.height_agl_m),
        }
    }

    /// Slant (3D) distance between the antennas, metres (flat-earth approximation of the
    /// height difference, as in the 3GPP definitions).
    pub fn distance_3d_m(&self) -> f64 {
        let (ht, hr) = self.antenna_heights_m();
        self.distance_2d_m().hypot(ht - hr)
    }

    /// Checks the fields every model relies on and returns `(d2d, d3d)` in metres.
    pub(crate) fn checked_distances(&self) -> Result<(f64, f64), PropError> {
        if !(self.freq_hz.is_finite() && self.freq_hz > 0.0) {
            return Err(PropError::InvalidInput("frequency must be positive".into()));
        }
        if !(self.tx.height_agl_m.is_finite() && self.rx.height_agl_m.is_finite()) {
            return Err(PropError::InvalidInput(
                "antenna heights must be finite".into(),
            ));
        }
        let (d2, d3) = (self.distance_2d_m(), self.distance_3d_m());
        if !(d3.is_finite() && d3 > 0.0) {
            return Err(PropError::InvalidInput(
                "endpoints coincide or have invalid coordinates".into(),
            ));
        }
        Ok((d2, d3))
    }

    /// Terrain line of sight when a usable profile is attached (`k` = effective earth
    /// radius factor), otherwise `None`.
    pub(crate) fn terrain_los(&self, k: f64) -> Option<bool> {
        let p = self.profile.as_ref()?;
        terrain::curvature::los_clearance(
            p,
            self.tx.height_agl_m,
            self.rx.height_agl_m,
            self.freq_hz,
            k,
        )
        .map(|c| c.los)
    }
}

/// What a model says about one path.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PathResult {
    /// Basic transmission loss between isotropic antennas, dB (positive). Antenna gains
    /// are not included. Always equals the sum of `components`.
    pub loss_db: f64,
    /// Named parts of the loss, dB, in the order they were applied.
    pub components: Vec<(String, f64)>,
    /// Whether the path is line of sight according to the model (terrain clearance for
    /// deterministic models, the LOS state used for statistical ones).
    pub los: bool,
    /// Ground distance, metres.
    pub distance_m: f64,
    /// Free-space propagation delay over the slant distance, seconds.
    pub delay_s: f64,
    /// Human-readable remarks: validity warnings, LOS probability, shadowing sigma.
    pub notes: Vec<String>,
}

impl PathResult {
    pub(crate) fn new(d2d: f64, d3d: f64, los: bool) -> Self {
        Self {
            loss_db: 0.0,
            components: Vec::new(),
            los,
            distance_m: d2d,
            delay_s: d3d / SPEED_OF_LIGHT_M_S,
            notes: Vec::new(),
        }
    }

    /// Appends a loss term and keeps `loss_db` equal to the sum of the components.
    pub fn add(&mut self, name: impl Into<String>, db: f64) {
        self.components.push((name.into(), db));
        self.loss_db = self.components.iter().map(|c| c.1).sum();
    }

    /// Looks up a component by name.
    pub fn component(&self, name: &str) -> Option<f64> {
        self.components.iter().find(|c| c.0 == name).map(|c| c.1)
    }
}

/// Where a model is meant to be used. Outside these ranges a model still answers but
/// adds a note to [`PathResult::notes`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Validity {
    /// Frequency range `(min, max)`, Hz.
    pub freq_hz: (f64, f64),
    /// Ground-distance range `(min, max)`, metres.
    pub distance_m: (f64, f64),
    /// Base-station / higher-antenna height range above ground, metres, when the model
    /// defines one.
    pub bs_height_m: Option<(f64, f64)>,
    /// Terminal height range above ground, metres, when the model defines one.
    pub ut_height_m: Option<(f64, f64)>,
    /// Source and caveats in one line.
    pub notes: String,
}

impl Validity {
    /// Adds a note to `result` for each input outside the range.
    pub(crate) fn annotate(&self, model: &str, freq_hz: f64, d2d: f64, result: &mut PathResult) {
        if freq_hz < self.freq_hz.0 || freq_hz > self.freq_hz.1 {
            result.notes.push(format!(
                "{model}: frequency {:.4} GHz is outside the model range {:.3} to {:.3} GHz",
                freq_hz / 1e9,
                self.freq_hz.0 / 1e9,
                self.freq_hz.1 / 1e9
            ));
        }
        if d2d < self.distance_m.0 || d2d > self.distance_m.1 {
            result.notes.push(format!(
                "{model}: distance {d2d:.1} m is outside the model range {:.0} to {:.0} m",
                self.distance_m.0, self.distance_m.1
            ));
        }
    }
}

/// Errors from path-loss models.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum PropError {
    /// An input is missing, non-finite or non-physical.
    #[error("invalid input: {0}")]
    InvalidInput(String),
    /// The model needs a terrain profile and none (or too short a one) was given.
    #[error("{0} needs a terrain profile with at least 3 samples")]
    MissingProfile(String),
    /// A plug-in loss term failed.
    #[error("loss term '{name}' failed: {reason}")]
    Extra {
        /// Name of the term.
        name: String,
        /// What went wrong.
        reason: String,
    },
}

/// A path-loss model.
pub trait PathModel: Send + Sync {
    /// Short stable name, for logs and panels.
    fn name(&self) -> &str;
    /// Median basic transmission loss for one path.
    fn path_loss(&self, input: &PathInput) -> Result<PathResult, PropError>;
    /// Where the model is meant to be used.
    fn validity(&self) -> Validity;
}

impl<T: PathModel + ?Sized> PathModel for Box<T> {
    fn name(&self) -> &str {
        (**self).name()
    }
    fn path_loss(&self, input: &PathInput) -> Result<PathResult, PropError> {
        (**self).path_loss(input)
    }
    fn validity(&self) -> Validity {
        (**self).validity()
    }
}

/// A reasonable default model for an environment class: free space for open ground and
/// 3GPP TR 38.901 RMa / UMa / UMi (probability-weighted LOS) for the built-up classes.
/// With `aerial = true` the TR 36.777 aerial-vehicle variants are used instead.
pub fn default_model_for(environment: Environment, aerial: bool) -> Box<dyn PathModel> {
    let scenario = match environment {
        Environment::Open => return Box::new(FreeSpace),
        Environment::Rural => Scenario::RMa,
        Environment::Suburban | Environment::Urban => Scenario::UMa,
        Environment::DenseUrban => Scenario::UMi,
    };
    if aerial {
        Box::new(Tr36777::new(match scenario {
            Scenario::RMa => AerialScenario::RmaAv,
            Scenario::UMa => AerialScenario::UmaAv,
            Scenario::UMi => AerialScenario::UmiAv,
        }))
    } else {
        Box::new(Tr38901::new(scenario))
    }
}
