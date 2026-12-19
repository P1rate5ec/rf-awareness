//! Simulation platform module for 3D route planning (docs/sim-platform.md).
//!
//! - kind `route-planner`: plans a route between origin and destination over the
//!   terrain of the run (from [`sim_services::TerrainService`] when a `terrain` module
//!   is listed before it, else flat ground), keeping a minimum height above the terrain,
//!   under a maximum height and away from no-fly polygons. Each route is offered to
//!   later modules as a `vehicle::Mission` in [`PlannedRoutes`], flown by a built-in
//!   kinematic vehicle that joins [`sim_services::VehicleStates`], and drawn on the map
//!   as waypoint entities joined by `route` links (no-fly zones as `no-fly` rings).
//!
//! The planner itself ([`planner`]) is plain Rust with no `simkit` types. It is a
//! partial port of the dronefare-nav planner; see `README.md`.
//!
//! Simulated only: nothing here talks to a real vehicle or radio.

mod module;
pub mod planner;

use std::collections::BTreeMap;

use simkit::Registry;

pub use planner::{LatLon, NoFlyZone, PlanConfig, PlanError, Route, RouteWaypoint, plan_route};

/// Routes planned in this run, by route id, for modules listed later.
#[derive(Clone, Debug, Default)]
pub struct PlannedRoutes {
    pub by_id: BTreeMap<String, PlannedRoute>,
}

/// One planned route and the mission that flies it.
#[derive(Clone, Debug)]
pub struct PlannedRoute {
    /// Name of the module that planned it.
    pub module: String,
    pub route: Route,
    /// The route as a `vehicle` mission (origin on the ground at the start).
    pub mission: vehicle::Mission,
}

/// Registers every module kind of this crate.
pub fn register(reg: &mut Registry) {
    reg.register(
        "route-planner",
        "3D route planning over terrain around no-fly polygons (min height above terrain, max altitude), flown by a kinematic vehicle and drawn on the map",
        module::build,
    );
}
