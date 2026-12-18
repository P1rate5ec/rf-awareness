//! Enumerations, warning flags, error codes and data structures of the reference
//! (`Enums.h`, `Errors.h`, `Warnings.h`, `itm.h`).

use core::fmt;

/// Radio climate (`CLIMATE__*`), with the reference's integer values.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(rename_all = "snake_case"))]
pub enum Climate {
    /// 1
    Equatorial = 1,
    /// 2
    ContinentalSubtropical = 2,
    /// 3
    MaritimeSubtropical = 3,
    /// 4
    Desert = 4,
    /// 5
    ContinentalTemperate = 5,
    /// 6
    MaritimeTemperateOverLand = 6,
    /// 7
    MaritimeTemperateOverSea = 7,
}

/// Polarization (`POLARIZATION__*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(rename_all = "snake_case"))]
pub enum Polarization {
    /// 0
    Horizontal = 0,
    /// 1
    Vertical = 1,
}

/// Siting criteria for area mode (`SITING_CRITERIA__*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(rename_all = "snake_case"))]
pub enum SitingCriteria {
    /// 0
    Random = 0,
    /// 1
    Careful = 1,
    /// 2
    VeryCareful = 2,
}

/// Mode of variability (`MDVAR__*`), before the optional +10 / +20 modifiers.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(rename_all = "snake_case"))]
pub enum ModeOfVariability {
    /// 0: time, location and situation variability are combined (one quantile).
    SingleMessage = 0,
    /// 1: location and situation combined; reliability is in time.
    Accidental = 1,
    /// 2: time and location combined; confidence is in situation.
    Mobile = 2,
    /// 3: time, location and situation treated separately.
    Broadcast = 3,
}

/// Mode of propagation selected by the model (`MODE__*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(rename_all = "snake_case"))]
pub enum PropagationMode {
    /// 0: not computed.
    NotSet = 0,
    /// 1
    LineOfSight = 1,
    /// 2
    Diffraction = 2,
    /// 3
    Troposcatter = 3,
}

impl PropagationMode {
    /// The reference's integer value.
    #[must_use]
    pub const fn code(self) -> i32 {
        self as i32
    }
}

/// Raw integer values used by the reference-level functions.
pub mod raw {
    /// `SINGLE_MESSAGE_MODE`
    pub const SINGLE_MESSAGE_MODE: i32 = 0;
    /// `ACCIDENTAL_MODE`
    pub const ACCIDENTAL_MODE: i32 = 1;
    /// `MOBILE_MODE`
    pub const MOBILE_MODE: i32 = 2;
    /// `BROADCAST_MODE`
    pub const BROADCAST_MODE: i32 = 3;
    /// `POLARIZATION__HORIZONTAL`
    pub const POLARIZATION_HORIZONTAL: i32 = 0;
    /// `POLARIZATION__VERTICAL`
    pub const POLARIZATION_VERTICAL: i32 = 1;
    /// `SITING_CRITERIA__RANDOM`
    pub const SITING_CRITERIA_RANDOM: i32 = 0;
    /// `SITING_CRITERIA__CAREFUL`
    pub const SITING_CRITERIA_CAREFUL: i32 = 1;
    /// `SITING_CRITERIA__VERY_CAREFUL`
    pub const SITING_CRITERIA_VERY_CAREFUL: i32 = 2;
    /// `MODE__P2P` (mode of operation)
    pub const MODE_P2P: i32 = 0;
    /// `MODE__AREA` (mode of operation)
    pub const MODE_AREA: i32 = 1;
    /// `SUCCESS`
    pub const SUCCESS: i32 = 0;
    /// `SUCCESS_WITH_WARNINGS`
    pub const SUCCESS_WITH_WARNINGS: i32 = 1;
}

/// Warning flags (`WARN__*`), a bit set with the reference's bit values.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(transparent))]
pub struct Warnings(u32);

impl Warnings {
    /// `NO_WARNINGS`
    pub const NONE: Self = Self(0);
    /// TX terminal height is near its limits.
    pub const TX_TERMINAL_HEIGHT: Self = Self(0x0001);
    /// RX terminal height is near its limits.
    pub const RX_TERMINAL_HEIGHT: Self = Self(0x0002);
    /// Frequency is near its limits.
    pub const FREQUENCY: Self = Self(0x0004);
    /// Path distance is near its upper limit.
    pub const PATH_DISTANCE_TOO_BIG_1: Self = Self(0x0008);
    /// Path distance is large: care must be taken with the result.
    pub const PATH_DISTANCE_TOO_BIG_2: Self = Self(0x0010);
    /// Path distance is near its lower limit.
    pub const PATH_DISTANCE_TOO_SMALL_1: Self = Self(0x0020);
    /// Path distance is small: care must be taken with the result.
    pub const PATH_DISTANCE_TOO_SMALL_2: Self = Self(0x0040);
    /// TX horizon angle is large: small-angle approximations could break down.
    pub const TX_HORIZON_ANGLE: Self = Self(0x0080);
    /// RX horizon angle is large: small-angle approximations could break down.
    pub const RX_HORIZON_ANGLE: Self = Self(0x0100);
    /// TX horizon distance is less than 1/10 of the smooth-earth horizon distance.
    pub const TX_HORIZON_DISTANCE_1: Self = Self(0x0200);
    /// RX horizon distance is less than 1/10 of the smooth-earth horizon distance.
    pub const RX_HORIZON_DISTANCE_1: Self = Self(0x0400);
    /// TX horizon distance is greater than 3 times the smooth-earth horizon distance.
    pub const TX_HORIZON_DISTANCE_2: Self = Self(0x0800);
    /// RX horizon distance is greater than 3 times the smooth-earth horizon distance.
    pub const RX_HORIZON_DISTANCE_2: Self = Self(0x1000);
    /// One of the variabilities is far in the tail of its distribution.
    pub const EXTREME_VARIABILITIES: Self = Self(0x2000);
    /// Internally computed surface refractivity is small.
    pub const SURFACE_REFRACTIVITY: Self = Self(0x4000);

    const NAMES: [(Self, &'static str); 15] = [
        (Self::TX_TERMINAL_HEIGHT, "TX_TERMINAL_HEIGHT"),
        (Self::RX_TERMINAL_HEIGHT, "RX_TERMINAL_HEIGHT"),
        (Self::FREQUENCY, "FREQUENCY"),
        (Self::PATH_DISTANCE_TOO_BIG_1, "PATH_DISTANCE_TOO_BIG_1"),
        (Self::PATH_DISTANCE_TOO_BIG_2, "PATH_DISTANCE_TOO_BIG_2"),
        (Self::PATH_DISTANCE_TOO_SMALL_1, "PATH_DISTANCE_TOO_SMALL_1"),
        (Self::PATH_DISTANCE_TOO_SMALL_2, "PATH_DISTANCE_TOO_SMALL_2"),
        (Self::TX_HORIZON_ANGLE, "TX_HORIZON_ANGLE"),
        (Self::RX_HORIZON_ANGLE, "RX_HORIZON_ANGLE"),
        (Self::TX_HORIZON_DISTANCE_1, "TX_HORIZON_DISTANCE_1"),
        (Self::RX_HORIZON_DISTANCE_1, "RX_HORIZON_DISTANCE_1"),
        (Self::TX_HORIZON_DISTANCE_2, "TX_HORIZON_DISTANCE_2"),
        (Self::RX_HORIZON_DISTANCE_2, "RX_HORIZON_DISTANCE_2"),
        (Self::EXTREME_VARIABILITIES, "EXTREME_VARIABILITIES"),
        (Self::SURFACE_REFRACTIVITY, "SURFACE_REFRACTIVITY"),
    ];

    /// The raw flag word, identical to the reference's `long warnings`.
    #[must_use]
    pub const fn bits(self) -> u32 {
        self.0
    }

    /// Builds from a raw flag word (unknown bits are kept).
    #[must_use]
    pub const fn from_bits(bits: u32) -> Self {
        Self(bits)
    }

    /// True when no flag is set.
    #[must_use]
    pub const fn is_empty(self) -> bool {
        self.0 == 0
    }

    /// True when every flag of `other` is set.
    #[must_use]
    pub const fn contains(self, other: Self) -> bool {
        self.0 & other.0 == other.0
    }

    /// Sets the flags of `other` (the reference's `*warnings |= ...`).
    pub fn insert(&mut self, other: Self) {
        self.0 |= other.0;
    }

    /// Names of the flags that are set, in bit order.
    pub fn names(self) -> impl Iterator<Item = &'static str> {
        Self::NAMES
            .iter()
            .filter(move |(flag, _)| self.contains(*flag))
            .map(|(_, name)| *name)
    }
}

impl core::ops::BitOr for Warnings {
    type Output = Self;
    fn bitor(self, rhs: Self) -> Self {
        Self(self.0 | rhs.0)
    }
}

impl core::ops::BitOrAssign for Warnings {
    fn bitor_assign(&mut self, rhs: Self) {
        self.0 |= rhs.0;
    }
}

impl fmt::Debug for Warnings {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "Warnings({:#06x}", self.0)?;
        for name in self.names() {
            write!(f, " {name}")?;
        }
        write!(f, ")")
    }
}

/// Error codes of the reference (`ERROR__*`), with its integer values.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(rename_all = "snake_case"))]
pub enum ErrorCode {
    /// 1000: TX terminal height is out of range.
    TxTerminalHeight = 1000,
    /// 1001: RX terminal height is out of range.
    RxTerminalHeight = 1001,
    /// 1002: invalid value for radio climate.
    InvalidRadioClimate = 1002,
    /// 1003: time percentage is out of range.
    InvalidTime = 1003,
    /// 1004: location percentage is out of range.
    InvalidLocation = 1004,
    /// 1005: situation percentage is out of range.
    InvalidSituation = 1005,
    /// 1006: confidence percentage is out of range.
    InvalidConfidence = 1006,
    /// 1007: reliability percentage is out of range.
    InvalidReliability = 1007,
    /// 1008: refractivity is out of range.
    Refractivity = 1008,
    /// 1009: frequency is out of range.
    Frequency = 1009,
    /// 1010: invalid value for polarization.
    Polarization = 1010,
    /// 1011: epsilon is out of range.
    Epsilon = 1011,
    /// 1012: sigma is out of range.
    Sigma = 1012,
    /// 1013: the imaginary part of the ground impedance is larger than the real part.
    GroundImpedance = 1013,
    /// 1014: invalid value for mode of variability.
    Mdvar = 1014,
    /// 1016: internally computed effective earth radius is invalid.
    EffectiveEarth = 1016,
    /// 1017: path distance is out of range.
    PathDistance = 1017,
    /// 1018: delta H (terrain irregularity parameter) is out of range.
    DeltaH = 1018,
    /// 1019: invalid value for TX siting criteria.
    TxSitingCriteria = 1019,
    /// 1020: invalid value for RX siting criteria.
    RxSitingCriteria = 1020,
    /// 1021: internally computed surface refractivity is too small.
    SurfaceRefractivitySmall = 1021,
    /// 1022: internally computed surface refractivity is too large.
    SurfaceRefractivityLarge = 1022,
}

impl ErrorCode {
    /// The reference's integer return code.
    #[must_use]
    pub const fn code(self) -> i32 {
        self as i32
    }

    /// The description from the reference's `Errors.h`.
    #[must_use]
    pub const fn description(self) -> &'static str {
        match self {
            Self::TxTerminalHeight => "TX terminal height is out of range",
            Self::RxTerminalHeight => "RX terminal height is out of range",
            Self::InvalidRadioClimate => "invalid value for radio climate",
            Self::InvalidTime => "time percentage is out of range",
            Self::InvalidLocation => "location percentage is out of range",
            Self::InvalidSituation => "situation percentage is out of range",
            Self::InvalidConfidence => "confidence percentage is out of range",
            Self::InvalidReliability => "reliability percentage is out of range",
            Self::Refractivity => "refractivity is out of range",
            Self::Frequency => "frequency is out of range",
            Self::Polarization => "invalid value for polarization",
            Self::Epsilon => "epsilon is out of range",
            Self::Sigma => "sigma is out of range",
            Self::GroundImpedance => {
                "the imaginary portion of the complex impedance is larger than the real portion"
            }
            Self::Mdvar => "invalid value for mode of variability",
            Self::EffectiveEarth => "internally computed effective earth radius is invalid",
            Self::PathDistance => "path distance is out of range",
            Self::DeltaH => "delta H (terrain irregularity parameter) is out of range",
            Self::TxSitingCriteria => "invalid value for TX siting criteria",
            Self::RxSitingCriteria => "invalid value for RX siting criteria",
            Self::SurfaceRefractivitySmall => {
                "internally computed surface refractivity value is too small"
            }
            Self::SurfaceRefractivityLarge => {
                "internally computed surface refractivity value is too large"
            }
        }
    }
}

/// Error returned by this crate.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(rename_all = "snake_case"))]
pub enum ItmError {
    /// An error code of the NTIA reference.
    Reference(ErrorCode),
    /// Not in the reference: the terrain profile is malformed (too few points, a length
    /// that disagrees with its header, a non-positive or non-finite spacing, a non-finite
    /// elevation) or the calculation did not produce a finite loss. The C++ reference has
    /// undefined behaviour or returns NaN in these cases.
    InvalidProfile,
}

impl ItmError {
    /// The reference's integer return code, when this is a reference error.
    #[must_use]
    pub const fn code(self) -> Option<i32> {
        match self {
            Self::Reference(c) => Some(c.code()),
            Self::InvalidProfile => None,
        }
    }
}

impl From<ErrorCode> for ItmError {
    fn from(c: ErrorCode) -> Self {
        Self::Reference(c)
    }
}

impl fmt::Display for ItmError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Reference(c) => write!(f, "ITM error {}: {}", c.code(), c.description()),
            Self::InvalidProfile => write!(
                f,
                "invalid terrain profile or non-finite result (not an NTIA reference code)"
            ),
        }
    }
}

impl core::error::Error for ItmError {}

/// Intermediate values of a prediction (`struct IntermediateValues`).
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct IntermediateValues {
    /// Terminal horizon angles, radians (TX, RX).
    pub theta_hzn: [f64; 2],
    /// Terminal horizon distances, m (TX, RX).
    pub d_hzn_meter: [f64; 2],
    /// Terminal effective heights, m (TX, RX).
    pub h_e_meter: [f64; 2],
    /// Surface refractivity, N-units.
    pub n_s: f64,
    /// Terrain irregularity parameter, m.
    pub delta_h_meter: f64,
    /// Reference attenuation, dB.
    pub a_ref_db: f64,
    /// Free-space basic transmission loss, dB.
    pub a_fs_db: f64,
    /// Path distance, km.
    pub d_km: f64,
    /// Mode of propagation.
    pub mode: PropagationMode,
}

/// Successful output of the reference-level entry points: the C++ out-parameters
/// `A__db`, `warnings` and `interValues`.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ItmOutput {
    /// Basic transmission loss, dB.
    pub a_db: f64,
    /// Warning flags.
    pub warnings: Warnings,
    /// Intermediate values.
    pub inter_values: IntermediateValues,
}

impl ItmOutput {
    /// The integer the C++ function would have returned: `SUCCESS` (0) or
    /// `SUCCESS_WITH_WARNINGS` (1).
    #[must_use]
    pub const fn return_code(&self) -> i32 {
        if self.warnings.is_empty() {
            raw::SUCCESS
        } else {
            raw::SUCCESS_WITH_WARNINGS
        }
    }
}
