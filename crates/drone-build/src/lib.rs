//! Multirotor build calculator.
//!
//! A parts catalogue ([`Catalog`]) plus a pure function [`evaluate`] that turns a
//! [`BuildSelection`] and [`Conditions`] into a [`BuildReport`]: mass, thrust-to-weight,
//! hover power, endurance with a cold-weather band, range, per-radio link range, cost,
//! warnings, and a [`VehicleDefinition`] the simulator can fly.
//!
//! Every model is described in `MODELS.md` with its source, validity range and the
//! reference numbers it was checked against. Catalogue values are estimates unless an
//! entry says `verified = true`. Regulatory notes are informational only.
//!
//! Nothing here transmits anything: radio figures are link-budget arithmetic.

pub mod catalog;
pub mod evaluate;
pub mod import;
pub mod physics;
pub mod radio;

pub use catalog::{
    Antenna, Battery, BuildSelection, Catalog, CatalogError, Chemistry, Companion, Esc,
    FlightController, Frame, Motor, PartInfo, Payload, Propeller, Radio, RadioBand, RadioMode,
    RadioRole, RadioScheme, RadioSelection, reference_build,
};
pub use evaluate::{
    Band, BuildReport, Conditions, CostReport, Issue, MassBreakdown, MassItem, Performance,
    PowerPoint, Severity, SweepAxis, SweepPoint, VehicleDefinition, VehicleRadio, evaluate, sweep,
};
pub use radio::{LinkBudget, RadioReport};
