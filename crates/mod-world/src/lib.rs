//! Simulation platform modules that give a run its real-world base
//! (docs/sim-platform.md):
//!
//! - kind `terrain`: builds the elevation stack, provides
//!   [`sim_services::TerrainService`], an elevation field and planning profiles.
//! - kind `vehicles`: moves vehicles with the `vehicle` crate's backends and keeps
//!   [`sim_services::VehicleStates`] up to date.
//! - kind `build-check`: evaluates a drone build with the `drone-build` crate while one
//!   condition sweeps (cold-weather derating without the Build tab).
//!
//! Every setting is documented in this crate's `README.md`.

mod build_check;
mod terrain_mod;
mod vehicles;

pub use terrain_mod::{SourceAt, TerrainSources};

use serde::de::DeserializeOwned;
use simkit::{BuildCtx, Registry, SimError};

/// Registers every module kind of this crate.
pub fn register(reg: &mut Registry) {
    reg.register(
        "terrain",
        "Terrain elevation service (GeoTIFF, cached terrarium tiles, fixture, synthetic or flat), elevation field and line-of-sight planning profiles",
        terrain_mod::build,
    );
    reg.register(
        "vehicles",
        "Vehicles flying missions (kinematic, point-mass or read-only MAVLink), with battery from a drone build and terrain clearance",
        vehicles::build,
    );
    reg.register(
        "build-check",
        "Drone build evaluated while temperature, wind or payload sweeps: endurance band, thrust-to-weight, hover power, warnings",
        build_check::build,
    );
}

/// Deserialises a module's settings table, with the module name in the error.
fn parse_settings<T: DeserializeOwned>(name: &str, settings: &toml::Table) -> Result<T, SimError> {
    toml::Value::Table(settings.clone())
        .try_into::<T>()
        .map_err(|e| SimError::module(name, format!("bad settings: {e}")))
}

/// Rounds for display so panels and props stay short. Non-finite input becomes 0.
fn round_to(v: f64, decimals: i32) -> f64 {
    if !v.is_finite() {
        return 0.0;
    }
    let k = 10f64.powi(decimals);
    let r = (v * k).round() / k;
    // Avoid "-0.0" in the JSON.
    if r == 0.0 { 0.0 } else { r }
}

/// Loads a drone build selection: `"reference"` or a path to a build TOML file
/// (relative to the scenario file).
fn load_build(
    name: &str,
    spec: &str,
    ctx: &BuildCtx<'_>,
) -> Result<drone_build::BuildSelection, SimError> {
    if spec == "reference" {
        return drone_build::reference_build()
            .map_err(|e| SimError::module(name, format!("reference build: {e}")));
    }
    let path = ctx.resolve(spec);
    let text = std::fs::read_to_string(&path).map_err(|e| {
        SimError::module(
            name,
            format!(
                "cannot read drone build file {}: {e} (use build = \"reference\" or a path to a build selection TOML)",
                path.display()
            ),
        )
    })?;
    drone_build::BuildSelection::from_toml(&text)
        .map_err(|e| SimError::module(name, format!("drone build file {}: {e}", path.display())))
}

fn builtin_catalog(name: &str) -> Result<drone_build::Catalog, SimError> {
    drone_build::Catalog::builtin()
        .map_err(|e| SimError::module(name, format!("drone parts catalogue: {e}")))
}
