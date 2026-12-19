//! Service types shared between modules through `simkit::Shared`.
//!
//! A provider module inserts one of these; modules listed later in the scenario read
//! it with `ctx.shared.get::<T>()`. Every consumer must work when a service is absent
//! (fall back to flat terrain, or to its own vehicle motion).

use std::collections::BTreeMap;
use std::sync::Arc;

pub use terrain::Elevation;
pub use vehicle::VehicleState;

/// Terrain elevation for the run (metres above mean sea level). Provided by the
/// `terrain` module kind.
#[derive(Clone)]
pub struct TerrainService {
    pub elevation: Arc<dyn Elevation>,
    /// Plain-language description of the source, e.g. "terrarium tiles z11 (cache)".
    pub source: String,
}

/// Latest state of every vehicle moved by the `vehicles` module kind, by vehicle id.
/// Updated every step.
#[derive(Clone, Default)]
pub struct VehicleStates {
    pub by_id: BTreeMap<String, VehicleState>,
}
