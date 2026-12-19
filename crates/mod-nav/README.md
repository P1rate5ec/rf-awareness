# mod-nav

Simulation platform module for 3D drone route planning. `mod_nav::register` adds one
module kind to a `simkit::Registry`:

| Kind | What it does | Provides to later modules |
|---|---|---|
| `route-planner` | Plans each route over the run's terrain around no-fly polygons, flies it with a kinematic vehicle and draws it on the map | `mod_nav::PlannedRoutes` (route + `vehicle::Mission`), adds its drones to `sim_services::VehicleStates` |

List it after `terrain`: it reads `sim_services::TerrainService` at build time. Without a
terrain module it plans over flat ground at `flat_ground_m`. Ready-made scenario:
`scenarios/platform/route-plan.toml`. Everything is simulated.

## Settings

| Key | Default | Meaning |
|---|---|---|
| `min_agl_m` | 30 | Lowest height above the terrain on the airborne part |
| `cruise_agl_m` | 60 | Preferred height above the terrain |
| `max_agl_m` | 120 | Highest height above the terrain (a warning when steep terrain forces more) |
| `max_alt_msl_m` | none | Ceiling above mean sea level; terrain that breaks it is flown around |
| `buffer_m` | 20 | Horizontal distance kept from every no-fly polygon |
| `grid_m` | 20 | Search grid cell |
| `margin_m` | 1000 | Search area: box around both ends grown by this much |
| `max_cells`, `max_expansions` | 250000, 500000 | Search limits |
| `altitude_weight` | 1 | Cost of 1 m of terrain-following climb or descent, in metres of distance |
| `climb_gradient`, `descent_gradient` | 0.25, 0.2 | Steepest profile; when flying, also capped at 80 % of `max_climb_mps` / `max_descent_mps` over `cruise_speed_mps` |
| `waypoint_spacing_m` | 25 | Profile spacing before waypoints are thinned |
| `fly` | true | Fly every route with a built-in kinematic vehicle |
| `cruise_speed_mps`, `max_climb_mps`, `max_descent_mps` | 10, 3, 2 | Vehicle limits |
| `flat_ground_m` | 0 | Ground height when no terrain module runs first |

`[[module.route]]`: `id`, optional `label`, `from`/`to` = `{ lat, lon, label? }`,
optional `vehicle` (default: the route id), `fly`, `start_s`.
`[[module.no_fly]]`: `id`, optional `name`, `points` = `[[lat, lon], ...]` (at least
three; surface to unlimited height).

Bad settings (non-finite numbers, out-of-range values, unknown keys, bad coordinates or
polygons) stop the scenario from loading with a message. A route that cannot be planned
(endpoint inside a zone, cut off, no terrain data) is reported as an alert event and a
red panel row; the rest of the run continues.

## Frame output

- `waypoint` entities `<module>/<route>/wp<k>` joined by `route` links; the first carries
  `props.geometry`, a GeoJSON LineString `[lon, lat, alt_msl_m]` of the whole route.
- `no-fly` vertex entities joined by `no-fly` links into a ring; the first vertex carries
  `props.polygon` (GeoJSON Polygon) and `props.buffer_m`.
- A `drone` entity per flown route, a panel per route, a series `<module>/<vehicle>/agl_m`,
  and `route-planned` / `route-failed` / `route-complete` events.

## Model

Lazy Theta* over square cells in a local east-north-up frame. A cell is blocked when it
lies within `buffer_m + grid_m` of a no-fly polygon, has no terrain data, or its highest
terrain plus `min_agl_m` breaks `max_alt_msl_m`. The cost is distance plus
`altitude_weight` times the terrain-following altitude change. The path is
string-pulled, densified, and each point gets
`max(ground + cruise_agl_m, highest terrain on both adjacent segments + min_agl_m)`,
capped at the ceiling but never below the clearance. Gradient passes only raise the
heights. Points are then thinned where the straight line keeps every removed point
between its required and allowed height. The result is checked by sampling the legs.
It is not a flight-certified planner: terrain only (no buildings, wires or trees), no
wind, and a tangent-plane frame valid for tens of kilometres (routes up to 100 km).

Partly ported from the owner's earlier dronefare-nav planner (`nav-planner`). Ported: the
Lazy Theta* search, string pulling and clearance-based altitude assignment. Not ported:
H3 cells and altitude bands, vertical datums and geoids, surface and obstacle layers,
zone floors and ceilings, population cost, 4D intents, deconfliction, MAVLink upload,
QGC export, server and web UI. No new third-party crates.
