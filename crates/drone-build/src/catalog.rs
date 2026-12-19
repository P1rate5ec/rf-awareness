//! Parts catalogue: serde structs for each part class, the TOML loader and the build
//! selection. The committed starter catalogue lives in `catalog/*.toml` and is embedded
//! in the library, so [`Catalog::builtin`] needs no file access.

use serde::{Deserialize, Serialize};
use std::path::Path;

/// Fields common to every catalogue entry.
///
/// `verified` is true only when every physical value of the entry was checked on a
/// manufacturer page or datasheet on the `as_of` date. Otherwise the entry is an
/// estimate, and `note` says which values (if any) were checked.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PartInfo {
    /// Stable identifier, unique inside its part class.
    pub id: String,
    /// Display name.
    pub name: String,
    /// Price estimate in Canadian dollars. Always an estimate, never a quote.
    pub price_cad_est: f64,
    /// Where the values come from (URL or description).
    pub source: String,
    /// Date the values were entered or checked (ISO 8601).
    pub as_of: String,
    /// True only if all physical values were checked at `source` on `as_of`.
    pub verified: bool,
    /// Free text: what is estimated, what was checked.
    #[serde(default)]
    pub note: String,
}

/// Airframe without propulsion or electronics.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Frame {
    #[serde(flatten)]
    pub info: PartInfo,
    /// Mass of the bare frame with landing gear, grams.
    pub mass_g: f64,
    /// Diagonal motor-to-motor distance, millimetres.
    pub wheelbase_mm: f64,
    /// Number of rotors.
    pub motor_count: u32,
    /// Largest propeller the maker allows, inches. If absent, a geometric limit is used.
    #[serde(default)]
    pub max_prop_in: Option<f64>,
    /// Equivalent flat-plate drag area (Cd times frontal area) in forward flight, m^2.
    pub drag_area_m2: f64,
    /// Maker's maximum take-off mass, grams, if stated.
    #[serde(default)]
    pub max_takeoff_g: Option<f64>,
}

/// Brushless outrunner motor, three-constant model.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Motor {
    #[serde(flatten)]
    pub info: PartInfo,
    pub mass_g: f64,
    /// Speed constant, RPM per volt.
    pub kv_rpm_per_v: f64,
    /// Winding resistance, ohms.
    pub resistance_ohm: f64,
    /// No-load current, amperes.
    pub no_load_current_a: f64,
    /// Maximum continuous current, amperes.
    pub max_current_a: f64,
    /// Lowest and highest battery cell count (series) the maker allows.
    pub min_cells: u32,
    pub max_cells: u32,
}

/// Fixed-pitch propeller.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Propeller {
    #[serde(flatten)]
    pub info: PartInfo,
    pub mass_g: f64,
    pub diameter_in: f64,
    pub pitch_in: f64,
    /// Static thrust coefficient. If absent, the pitch-ratio formula in MODELS.md is used.
    #[serde(default)]
    pub ct_static: Option<f64>,
    /// Static power coefficient. If absent, the pitch-ratio formula in MODELS.md is used.
    #[serde(default)]
    pub cp_static: Option<f64>,
}

/// Electronic speed controller. `motors_served` is 1 for single ESCs, 4 for a 4-in-1.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Esc {
    #[serde(flatten)]
    pub info: PartInfo,
    pub mass_g: f64,
    /// Continuous current per motor output, amperes.
    pub max_current_a: f64,
    pub min_cells: u32,
    pub max_cells: u32,
    pub motors_served: u32,
}

/// Cell chemistry, which sets nominal cell voltage and the cold-derating label.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Chemistry {
    /// Lithium polymer pouch, 3.7 V nominal.
    Lipo,
    /// Cylindrical lithium-ion (18650/21700), 3.6 V nominal.
    LiIon,
}

impl Chemistry {
    /// Nominal cell voltage, volts.
    pub fn nominal_cell_v(self) -> f64 {
        match self {
            Chemistry::Lipo => 3.7,
            Chemistry::LiIon => 3.6,
        }
    }
}

/// Battery pack.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Battery {
    #[serde(flatten)]
    pub info: PartInfo,
    pub mass_g: f64,
    pub chemistry: Chemistry,
    /// Cells in series.
    pub cells: u32,
    /// Rated capacity at room temperature, milliampere-hours.
    pub capacity_mah: f64,
    /// Maximum continuous discharge rate as a multiple of capacity.
    pub max_discharge_c: f64,
    /// Internal resistance of one series cell position at 25 C, milliohms.
    pub cell_resistance_mohm: f64,
    /// Fraction of rated capacity planned for use (reserve excluded).
    pub usable_fraction: f64,
}

/// Flight controller (autopilot).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FlightController {
    #[serde(flatten)]
    pub info: PartInfo,
    pub mass_g: f64,
    /// Electrical draw, watts.
    pub power_w: f64,
    /// Lowest operating temperature, degrees C, if known.
    #[serde(default)]
    pub min_temp_c: Option<f64>,
}

/// Companion computer.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Companion {
    #[serde(flatten)]
    pub info: PartInfo,
    pub mass_g: f64,
    pub power_w: f64,
    #[serde(default)]
    pub min_temp_c: Option<f64>,
}

/// What the link is used for.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RadioRole {
    Control,
    Telemetry,
    Video,
    Cellular,
    Other,
}

/// Regulatory band family, used only for the informational notes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RadioBand {
    /// 902 to 928 MHz licence-exempt band.
    Ism900,
    /// 2400 to 2483.5 MHz licence-exempt band.
    Ism2400,
    /// 5725 to 5850 MHz licence-exempt band.
    Ism5800,
    /// Licensed mobile (cellular) spectrum.
    Cellular,
    Other,
}

/// Modulation family, used only for the informational notes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RadioScheme {
    /// Frequency hopping.
    Fhss,
    /// Digital transmission system (wideband digital).
    Dts,
    /// Analog FM video.
    Analog,
    /// Cellular user equipment.
    Cellular,
    Other,
}

/// One data-rate mode of a radio with its receiver sensitivity.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RadioMode {
    pub name: String,
    /// Sensitivity of the vehicle-side receiver in this mode, dBm.
    pub sensitivity_dbm: f64,
    /// Sensitivity of the ground-side receiver, dBm. Defaults to `sensitivity_dbm`.
    #[serde(default)]
    pub ground_sensitivity_dbm: Option<f64>,
    #[serde(default)]
    pub bitrate_bps: Option<f64>,
}

/// Radio carried on the vehicle, with the parameters of its ground-side partner.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Radio {
    #[serde(flatten)]
    pub info: PartInfo,
    /// Mass of the vehicle-side unit, grams.
    pub mass_g: f64,
    /// Average electrical draw of the vehicle-side unit, watts.
    pub power_w: f64,
    pub role: RadioRole,
    pub band: RadioBand,
    pub scheme: RadioScheme,
    /// Centre frequency used for the link budget, Hz.
    pub freq_hz: f64,
    /// Conducted transmit power of the vehicle-side unit, dBm.
    pub tx_power_dbm: f64,
    /// Conducted transmit power of the ground-side unit, dBm. Absent for a one-way
    /// downlink such as video.
    #[serde(default)]
    pub ground_tx_power_dbm: Option<f64>,
    /// Modes, first is the default.
    pub modes: Vec<RadioMode>,
}

/// Antenna (vehicle or ground side).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Antenna {
    #[serde(flatten)]
    pub info: PartInfo,
    pub mass_g: f64,
    /// Peak gain, dBi.
    pub gain_dbi: f64,
    /// Usable frequency range, Hz.
    pub freq_min_hz: f64,
    pub freq_max_hz: f64,
}

/// Payload or accessory.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Payload {
    #[serde(flatten)]
    pub info: PartInfo,
    pub mass_g: f64,
    #[serde(default)]
    pub power_w: f64,
    /// Extra drag area in forward flight, m^2.
    #[serde(default)]
    pub drag_area_m2: f64,
}

/// One radio in a build: the radio, its mode and the antennas at both ends.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RadioSelection {
    pub radio: String,
    /// Mode name. Defaults to the radio's first mode.
    #[serde(default)]
    pub mode: Option<String>,
    pub vehicle_antenna: String,
    pub ground_antenna: String,
}

/// A complete build: catalogue ids for each slot.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BuildSelection {
    #[serde(default)]
    pub name: String,
    pub frame: String,
    pub motor: String,
    pub propeller: String,
    pub esc: String,
    pub battery: String,
    /// Identical packs in parallel.
    #[serde(default = "one")]
    pub battery_count: u32,
    pub flight_controller: String,
    #[serde(default)]
    pub companion: Option<String>,
    #[serde(default)]
    pub radios: Vec<RadioSelection>,
    /// Payload ids; an id may be listed more than once.
    #[serde(default)]
    pub payloads: Vec<String>,
    /// Wiring, connectors, fasteners and mounts not in the catalogue, grams.
    #[serde(default)]
    pub extra_mass_g: f64,
}

fn one() -> u32 {
    1
}

/// Errors from loading a catalogue or a build file.
#[derive(Debug, thiserror::Error)]
pub enum CatalogError {
    #[error("cannot read {path}: {source}")]
    Io {
        path: String,
        source: std::io::Error,
    },
    #[error("cannot parse {file}: {message}")]
    Parse { file: String, message: String },
    #[error("duplicate id `{id}` in part class `{class}`")]
    DuplicateId { class: String, id: String },
    #[error("invalid value in `{class}` entry `{id}`: {message}")]
    Invalid {
        class: String,
        id: String,
        message: String,
    },
}

/// The whole catalogue, grouped by part class. Each list is sorted by id, so the JSON
/// form is deterministic.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
pub struct Catalog {
    /// Reminder shown with every price.
    pub price_note: String,
    pub frames: Vec<Frame>,
    pub motors: Vec<Motor>,
    pub propellers: Vec<Propeller>,
    pub escs: Vec<Esc>,
    pub batteries: Vec<Battery>,
    pub flight_controllers: Vec<FlightController>,
    pub companions: Vec<Companion>,
    pub radios: Vec<Radio>,
    pub antennas: Vec<Antenna>,
    pub payloads: Vec<Payload>,
}

const PRICE_NOTE: &str = "Prices are rough estimates in Canadian dollars, not quotes. Check a supplier before budgeting.";

#[derive(Deserialize)]
struct FileOf<T> {
    #[serde(default = "Vec::new")]
    item: Vec<T>,
}

fn parse<T: serde::de::DeserializeOwned>(file: &str, text: &str) -> Result<Vec<T>, CatalogError> {
    toml::from_str::<FileOf<T>>(text)
        .map(|f| f.item)
        .map_err(|e| CatalogError::Parse {
            file: file.to_string(),
            message: e.to_string(),
        })
}

trait HasInfo {
    fn info(&self) -> &PartInfo;
    /// Positive, finite numbers that the physics divides by or takes roots of.
    fn positives(&self) -> Vec<(&'static str, f64)>;
}

macro_rules! has_info {
    ($t:ty, |$s:ident| $pos:expr) => {
        impl HasInfo for $t {
            fn info(&self) -> &PartInfo {
                &self.info
            }
            fn positives(&self) -> Vec<(&'static str, f64)> {
                let $s = self;
                $pos
            }
        }
    };
}

has_info!(Frame, |s| vec![
    ("wheelbase_mm", s.wheelbase_mm),
    ("motor_count", f64::from(s.motor_count)),
    ("mass_g", s.mass_g)
]);
has_info!(Motor, |s| vec![
    ("kv_rpm_per_v", s.kv_rpm_per_v),
    ("resistance_ohm", s.resistance_ohm),
    ("max_current_a", s.max_current_a)
]);
has_info!(Propeller, |s| vec![
    ("diameter_in", s.diameter_in),
    ("pitch_in", s.pitch_in),
    ("ct_static", s.ct_static.unwrap_or(1.0)),
    ("cp_static", s.cp_static.unwrap_or(1.0))
]);
has_info!(Esc, |s| vec![
    ("max_current_a", s.max_current_a),
    ("motors_served", f64::from(s.motors_served))
]);
has_info!(Battery, |s| vec![
    ("cells", f64::from(s.cells)),
    ("capacity_mah", s.capacity_mah),
    ("max_discharge_c", s.max_discharge_c),
    ("cell_resistance_mohm", s.cell_resistance_mohm),
    ("usable_fraction", s.usable_fraction)
]);
has_info!(FlightController, |_s| vec![]);
has_info!(Companion, |_s| vec![]);
has_info!(Radio, |s| vec![
    ("freq_hz", s.freq_hz),
    ("modes", s.modes.len() as f64)
]);
has_info!(Antenna, |s| vec![("freq_max_hz", s.freq_max_hz)]);
has_info!(Payload, |_s| vec![]);

fn finish<T: HasInfo>(class: &str, mut v: Vec<T>) -> Result<Vec<T>, CatalogError> {
    v.sort_by(|a, b| a.info().id.cmp(&b.info().id));
    for w in v.windows(2) {
        if w[0].info().id == w[1].info().id {
            return Err(CatalogError::DuplicateId {
                class: class.to_string(),
                id: w[0].info().id.clone(),
            });
        }
    }
    for p in &v {
        for (name, value) in p.positives() {
            if !(value.is_finite() && value > 0.0) {
                return Err(CatalogError::Invalid {
                    class: class.to_string(),
                    id: p.info().id.clone(),
                    message: format!("`{name}` must be a positive number, got {value}"),
                });
            }
        }
    }
    Ok(v)
}

/// File names of a catalogue directory, in part-class order.
pub const CATALOG_FILES: [&str; 10] = [
    "frames.toml",
    "motors.toml",
    "propellers.toml",
    "escs.toml",
    "batteries.toml",
    "flight_controllers.toml",
    "companions.toml",
    "radios.toml",
    "antennas.toml",
    "payloads.toml",
];

const BUILTIN: [&str; 10] = [
    include_str!("../catalog/frames.toml"),
    include_str!("../catalog/motors.toml"),
    include_str!("../catalog/propellers.toml"),
    include_str!("../catalog/escs.toml"),
    include_str!("../catalog/batteries.toml"),
    include_str!("../catalog/flight_controllers.toml"),
    include_str!("../catalog/companions.toml"),
    include_str!("../catalog/radios.toml"),
    include_str!("../catalog/antennas.toml"),
    include_str!("../catalog/payloads.toml"),
];

const REFERENCE_BUILD: &str = include_str!("../catalog/builds/reference.toml");

/// The project's reference prototype build (Holybro X650 class), from
/// `catalog/builds/reference.toml`.
pub fn reference_build() -> Result<BuildSelection, CatalogError> {
    BuildSelection::from_toml(REFERENCE_BUILD)
}

impl BuildSelection {
    /// Parse a build selection from TOML text.
    pub fn from_toml(text: &str) -> Result<Self, CatalogError> {
        toml::from_str(text).map_err(|e| CatalogError::Parse {
            file: "build".to_string(),
            message: e.to_string(),
        })
    }
}

impl Catalog {
    /// The starter catalogue committed with the crate.
    pub fn builtin() -> Result<Self, CatalogError> {
        Self::from_toml_texts(&BUILTIN)
    }

    /// Load a catalogue from a directory holding the files in [`CATALOG_FILES`].
    /// A missing file gives an empty part class.
    pub fn from_dir(dir: &Path) -> Result<Self, CatalogError> {
        let mut texts: Vec<String> = Vec::with_capacity(CATALOG_FILES.len());
        for name in CATALOG_FILES {
            let path = dir.join(name);
            if path.exists() {
                texts.push(
                    std::fs::read_to_string(&path).map_err(|e| CatalogError::Io {
                        path: path.display().to_string(),
                        source: e,
                    })?,
                );
            } else {
                texts.push(String::new());
            }
        }
        let refs: Vec<&str> = texts.iter().map(String::as_str).collect();
        let mut arr = [""; 10];
        arr.copy_from_slice(&refs);
        Self::from_toml_texts(&arr)
    }

    /// Build a catalogue from the ten TOML texts, in [`CATALOG_FILES`] order.
    pub fn from_toml_texts(t: &[&str; 10]) -> Result<Self, CatalogError> {
        let f = CATALOG_FILES;
        Ok(Catalog {
            price_note: PRICE_NOTE.to_string(),
            frames: finish("frames", parse(f[0], t[0])?)?,
            motors: finish("motors", parse(f[1], t[1])?)?,
            propellers: finish("propellers", parse(f[2], t[2])?)?,
            escs: finish("escs", parse(f[3], t[3])?)?,
            batteries: finish("batteries", parse(f[4], t[4])?)?,
            flight_controllers: finish("flight_controllers", parse(f[5], t[5])?)?,
            companions: finish("companions", parse(f[6], t[6])?)?,
            radios: finish("radios", parse(f[7], t[7])?)?,
            antennas: finish("antennas", parse(f[8], t[8])?)?,
            payloads: finish("payloads", parse(f[9], t[9])?)?,
        })
    }

    pub fn frame(&self, id: &str) -> Option<&Frame> {
        self.frames.iter().find(|p| p.info.id == id)
    }
    pub fn motor(&self, id: &str) -> Option<&Motor> {
        self.motors.iter().find(|p| p.info.id == id)
    }
    pub fn propeller(&self, id: &str) -> Option<&Propeller> {
        self.propellers.iter().find(|p| p.info.id == id)
    }
    pub fn esc(&self, id: &str) -> Option<&Esc> {
        self.escs.iter().find(|p| p.info.id == id)
    }
    pub fn battery(&self, id: &str) -> Option<&Battery> {
        self.batteries.iter().find(|p| p.info.id == id)
    }
    pub fn flight_controller(&self, id: &str) -> Option<&FlightController> {
        self.flight_controllers.iter().find(|p| p.info.id == id)
    }
    pub fn companion(&self, id: &str) -> Option<&Companion> {
        self.companions.iter().find(|p| p.info.id == id)
    }
    pub fn radio(&self, id: &str) -> Option<&Radio> {
        self.radios.iter().find(|p| p.info.id == id)
    }
    pub fn antenna(&self, id: &str) -> Option<&Antenna> {
        self.antennas.iter().find(|p| p.info.id == id)
    }
    pub fn payload(&self, id: &str) -> Option<&Payload> {
        self.payloads.iter().find(|p| p.info.id == id)
    }
}
