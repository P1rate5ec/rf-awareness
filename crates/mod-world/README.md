# mod-world

Simulation platform modules that give a run its real-world base. `mod_world::register`
adds three module kinds to a `simkit::Registry`:

| Kind | What it does | Provides to later modules |
|---|---|---|
| `terrain` | Builds the elevation stack, an elevation field and line-of-sight planning profiles | `sim_services::TerrainService`, `mod_world::TerrainSources` |
| `vehicles` | Moves vehicles with the `vehicle` crate's backends | `sim_services::VehicleStates`, updated every step |
| `build-check` | Evaluates a drone build while temperature, wind or payload sweeps | nothing |

List `terrain` before `vehicles` in a scenario: modules are built in order and a
reader must come after its provider. Everything is simulated; nothing here sends
anything to a radio. Ready-made scenarios: `scenarios/platform/world-terrain.toml` and
`scenarios/platform/vehicles-demo.toml`.

## Kind `terrain`

Sources are tried in this order, as one `terrain::Layered`:

1. **Local GeoTIFF files** (`geotiff`), in the order listed. High detail, for example
   NRCan HRDEM extracts. Must be single-band, geographic CRS (see `crates/terrain/MODELS.md`).
   A listed file that cannot be read is an error.
2. **Terrarium tile cache** (`terrarium_dir`). Read only: tiles are fetched beforehand
   (below) and never during a run. A missing directory is not an error; the panel says
   it was not used.
3. **Built-in fixture tiles**: the two tiles committed in
   `crates/terrain/tests/fixtures/terrarium/11/574/` are compiled into this crate. They
   cover longitude -79.102 to -78.926 and latitude about 43.71 to 43.96 (Ajax, Ontario
   and the lake shore) at about 55 m per pixel, so the Ajax demos have real terrain
   with no cache and no network.
4. **Fill**: `synthetic` (seeded hills) or `flat`. Neither is real terrain and both are
   labelled "NOT real terrain" wherever they appear.

The "Terrain source" panel names the source answering for most of the box, the share
of the box's grid points that had real data, and the share answered by each source.
Each profile panel gives the share of its own path that had real data. An event is
logged at the start when any of it is fill.

| Setting | Default | Meaning |
|---|---|---|
| `geotiff` | `[]` | GeoTIFF files, highest priority first. Paths relative to the scenario file. |
| `terrarium_dir` | `<cache dir>/terrarium` when the simulator has a cache directory, else none | Tile cache laid out as `{dir}/{zoom}/{x}/{y}.png`. |
| `terrarium_zoom` | highest zoom folder found in the directory | Zoom level to read, 0 to 15. One zoom per run. |
| `fixture` | `true` | Use the built-in Ajax fixture tiles after the cache. |
| `fallback` | `"flat"` | Fill where no real data exists: `"synthetic"`, `"flat"` or `"none"` (no data there). |
| `flat_height_m` | `0.0` | Height of the flat fill, m above sea level. |
| `synthetic_base_m`, `synthetic_amplitude_m`, `synthetic_wavelength_m`, `synthetic_octaves` | `120`, `60`, `8000`, `4` | Shape of the synthetic hills. The seed comes from the scenario seed. |
| `box` | `{ south = 43.78, west = -79.10, north = 43.95, east = -78.93 }` | Area of the elevation field and of the real-data share. |
| `rows`, `cols` | `96`, `96` | Grid size of the field, 2 to 512 each. |
| `k_factor` | `1.333` | Effective earth radius factor for the profiles. |
| `[[module.profile]]` | none | Planning profiles, below. |

Profile settings:

| Setting | Default | Meaning |
|---|---|---|
| `id` | required | Unique within the module. Entities are `<module>/<id>/a` and `/b`, the link is `<module>/<id>`. |
| `label` | "A to B" from the end labels | Title in the panel and on the link. |
| `from`, `to` | required | `{ lat, lon, label, height_m }`; `height_m` is the antenna height above ground (default 10). |
| `freq_hz` | required | Frequency for the Fresnel zone, Hz. |
| `samples` | about one per 30 m, 16 to 4096 | Terrain samples along the path. |

Frame output: field `<module>/elevation` (metres, computed once at build); per profile
two `station` entities and one link of kind `profile` whose status is `good` (line of
sight and at least 60 % of the first Fresnel zone clear), `warn` (line of sight, Fresnel
zone partly blocked) or `bad` (blocked), with metrics `distance_km`, `freq_mhz`,
`min_clearance_m`, `min_fresnel_pct`, `real_terrain_pct`; a panel per profile with line
of sight, worst clearance, worst Fresnel clearance, the highest obstruction and where it
is. The check uses `terrain::profile` and `terrain::curvature::los_clearance`: terrain
and earth bulge only, no buildings or trees, and a ridge narrower than the sample
spacing can be missed.

```toml
[[module]]
kind = "terrain"
name = "terrain"
geotiff = ["data/hrdem-ajax.tif"]
terrarium_dir = "/home/me/sim-cache/terrarium"
terrarium_zoom = 12
fixture = true
fallback = "synthetic"
flat_height_m = 0.0
synthetic_base_m = 120.0
synthetic_amplitude_m = 60.0
synthetic_wavelength_m = 8000.0
synthetic_octaves = 4
rows = 120
cols = 120
k_factor = 1.333
box = { south = 43.78, west = -79.10, north = 43.95, east = -78.93 }

[[module.profile]]
id = "lake-greenwood"
label = "Ajax waterfront to Greenwood, 915 MHz"
freq_hz = 915e6
samples = 400
from = { lat = 43.8170, lon = -79.0260, label = "Ajax waterfront", height_m = 10 }
to = { lat = 43.9270, lon = -79.0610, label = "Greenwood", height_m = 10 }
```

### Fetching more terrain

The simulator never downloads. Fetch tiles into the cache beforehand with the
`terrain-fetch` tool of the `terrain` crate (usage checked against
`crates/terrain/src/bin/terrain_fetch.rs`):

```sh
# a bounding box: south,west,north,east
cargo run -p terrain --features fetch --bin terrain-fetch -- \
  --bbox 43.7,-79.3,44.0,-78.8 --zoom 12 --out ~/sim-cache/terrarium

# or a centre and radius
cargo run -p terrain --features fetch --bin terrain-fetch -- \
  --center 43.85,-79.03 --radius-km 10 --zoom 11 --out ~/sim-cache/terrarium
```

It refuses more than 400 tiles unless `--max-tiles N` is given, skips tiles already
present, and honours `HTTPS_PROXY`. Data: AWS Terrain Tiles
(<https://registry.opendata.aws/terrain-tiles/>). Then point `terrarium_dir` at the
`--out` directory or start the simulator with that cache directory.

`mod_world::TerrainSources` (in `Shared`) answers `source_at(lat, lon)` with the name of
the answering source, whether it is real data, and the height.

## Kind `vehicles`

Each vehicle flies its mission with one backend of the `vehicle` crate. None is a
6-DOF model; the entity and panel carry the backend's fidelity label.

| `backend` | What it is |
|---|---|
| `"kinematic"` (default) | Path follower with speed, acceleration, climb and turn limits. No forces. Reproducible. |
| `"point-mass"` | Thrust, gravity, quadratic drag, RK4 at 100 Hz. Reproducible. |
| `"mavlink"` | Read-only listener for PX4 SITL or ArduPilot SITL telemetry over UDP. Not reproducible. Needs the cargo feature `mavlink` of this crate (`--features mod-world/mavlink` when building the simulator); without it a scenario asking for it stops with an error that says so. |

Module settings:

| Setting | Default | Meaning |
|---|---|---|
| `clearance_warn_m` | `20.0` | Warn (entity `warn`, one event) below this height above terrain. Needs a terrain module. |
| `takeoff_radius_m` | `40.0` | No clearance warnings this close (horizontally) to the vehicle's origin. |
| `low_battery_pct` | `[30.0, 15.0]` | Battery levels that log an event when crossed. |
| `land_at_pct` | `5.0` | A built-in vehicle stops its mission at this level and descends where it is (straight kinematic descent to the terrain; a simplification). `0` turns this off. |
| `[[module.vehicle]]` | at least one | Vehicles, below. |

Vehicle settings:

| Setting | Default | Meaning |
|---|---|---|
| `id` | required | Entity id and key in `VehicleStates`. Unique in the run. |
| `label` | the id | Name shown. |
| `backend` | `"kinematic"` | See above. |
| `origin` | required | `{ lat, lon, alt_m }`: home point and origin of local waypoints. `alt_m` (above sea level) defaults to the terrain height there, or 0 without terrain. |
| `waypoints` | `[]` (hover at the origin) | Each is `{ east_m, north_m, up_m }` in metres from the origin or `{ lat, lon, alt_m }` with altitude above sea level, plus optional `speed_mps`, `hold_s`, `fly_through` (kinematic only). |
| `loop` | `false` | Repeat the waypoint list for the whole run. |
| `cruise_speed_mps` | `8.0` | Leg speed (kinematic). |
| `max_speed_mps` | kinematic 15, point-mass 10, or the build's top speed | Airspeed limit (kinematic) or speed setpoint limit (point-mass). |
| `max_climb_mps`, `max_descent_mps` | `3.0`, `2.0` | Vertical limits. |
| `max_accel_mps2`, `max_turn_rate_dps` | `3.0`, `45.0` | Kinematic limits. |
| `accept_radius_m` | `1.0` | A waypoint counts as reached inside this distance. |
| `wind` | calm | `{ east_mps, north_mps, turbulence_sigma_mps, turbulence_tau_s }`: velocity of the air (the direction it blows towards) and seeded gusts. |
| `build` | none | `"reference"` or a path to a build selection TOML (as `crates/drone-build/catalog/builds/reference.toml`). Evaluated with `drone_build::evaluate`; its vehicle definition supplies mass, thrust limit, drag area, top speed, the power-versus-airspeed curve and the usable battery energy. |
| `temperature_c` | `15.0` | Outside air temperature for the build. Colder air means less usable energy: the cold curve is an approximation (`crates/drone-build/MODELS.md`). |
| `battery_temperature_c` | outside air | Cell temperature, for a pre-heated or insulated pack. |
| `payload_g` | `0.0` | Extra mass added to the build. |
| `initial_battery_pct` | `100.0` | Charge at the start. |
| `battery`, `power` | none | Hand-entered energy model for a kinematic vehicle without a build: `{ capacity_wh, voltage_full_v, voltage_empty_v }` and `{ hover_w, drag_w_per_mps3, climb_w_per_mps }`. Give both. |
| `mass_kg`, `max_thrust_n`, `drag_area_m2` | 1.5 kg, twice the weight, 0.05 | Hand-entered airframe for a point-mass vehicle (override the build's values when both are given). |
| `mavlink_bind`, `mavlink_system_id`, `mavlink_stale_after_s` | `"0.0.0.0:14550"`, `1`, `3.0` | MAVLink listener address, system id and staleness limit. |

The build's wind condition is the vehicle's mean wind speed and its altitude is the
origin altitude. With a build, the kinematic backend draws the build's level-flight
power at the current airspeed plus weight times climb rate over the drive efficiency
(a simplification); the point-mass backend uses momentum-theory rotor power scaled so
that hover draws the build's hover power. Battery percent is of the usable energy at
the evaluated temperature. Without a build the point-mass backend reports no battery.

Frame output per vehicle: an entity of kind `drone` with heading and props
`speed_mps`, `climb_mps`, `height_above_ground_m` (altitude minus terrain, when a
terrain module runs), `height_above_home_m`, `battery_pct`, `time_remaining_s`, `mode`,
`backend`, `fidelity`, `speed_limit_mps`; a panel (mode, motion model, battery, time
remaining, power draw, speed, height above ground, distance flown, wind, planned lowest
height above terrain, build); series `<id>/battery_pct`,
`<id>/height_above_ground_m` (or `<id>/height_above_home_m` without terrain) and
`<id>/speed_mps`; events for waypoints reached, battery levels, the battery landing,
terrain clearance, mission complete, stale MAVLink telemetry and build warnings.
Status is `warn` below the clearance limit and `bad` below the terrain surface.

Terrain following is not modelled: vehicles fly the altitudes the waypoints give. At
build time each mission is checked against the terrain (one sample every 25 m) and an
event at t = 0 warns when a leg passes below `clearance_warn_m`.

```toml
[[module]]
kind = "vehicles"
name = "vehicles"
clearance_warn_m = 20.0
takeoff_radius_m = 40.0
low_battery_pct = [30.0, 15.0]
land_at_pct = 5.0

[[module.vehicle]]
id = "d1"
label = "Survey loop"
backend = "kinematic"
origin = { lat = 43.8500, lon = -79.0300, alt_m = 99.0 }
loop = true
cruise_speed_mps = 10.0
max_speed_mps = 15.0
max_climb_mps = 3.0
max_descent_mps = 2.0
max_accel_mps2 = 3.0
max_turn_rate_dps = 45.0
accept_radius_m = 1.0
initial_battery_pct = 100.0
wind = { east_mps = 3.0, north_mps = 0.0, turbulence_sigma_mps = 0.5, turbulence_tau_s = 3.0 }
battery = { capacity_wh = 130.0, voltage_full_v = 25.2, voltage_empty_v = 19.8 }
power = { hover_w = 260.0, drag_w_per_mps3 = 0.05, climb_w_per_mps = 30.0 }
waypoints = [
  { east_m = 0.0, north_m = 0.0, up_m = 60.0 },
  { east_m = 600.0, north_m = 0.0, up_m = 60.0, fly_through = true, speed_mps = 12.0 },
  { lat = 43.8536, lon = -79.0300, alt_m = 160.0, hold_s = 10.0 },
]

[[module.vehicle]]
id = "d2"
backend = "point-mass"
build = "reference"            # or "builds/my-quad.toml"
temperature_c = -20.0
battery_temperature_c = 5.0
payload_g = 250.0
origin = { lat = 43.8420, lon = -79.0450 }
waypoints = [{ east_m = 0.0, north_m = 0.0, up_m = 50.0 }]

[[module.vehicle]]             # only with --features mod-world/mavlink
id = "px4"
backend = "mavlink"
mavlink_bind = "0.0.0.0:14550"
mavlink_system_id = 1
mavlink_stale_after_s = 3.0
origin = { lat = 43.85, lon = -79.03 }

[[module.vehicle]]             # hand-entered point-mass airframe, no battery
id = "d4"
backend = "point-mass"
mass_kg = 2.0
max_thrust_n = 45.0
drag_area_m2 = 0.06
origin = { lat = 43.86, lon = -79.02 }
```

## Kind `build-check`

Evaluates one drone build with `drone_build::evaluate` while one condition moves
linearly from `from` at the start of the run to `to` at the end. It shows cold-weather
derating without the Build tab. The panel labels the cold curve as an approximation,
as `crates/drone-build/MODELS.md` does.

| Setting | Default | Meaning |
|---|---|---|
| `build` | `"reference"` | `"reference"` or a path to a build selection TOML. |
| `axis` | `"temperature_c"` | What sweeps: `"temperature_c"`, `"wind_mps"` or `"payload_g"`. |
| `from`, `to` | `20.0`, `-30.0` | Value at the start and at the end of the run. |
| `table_points` | `6` | Rows of the fixed table in the panel (endurance at evenly spaced values), 0 to 24. |
| `temperature_c` | `15.0` | Outside temperature when it is not the swept axis. |
| `battery_temperature_c` | outside air | Cell temperature. |
| `wind_mps` | `0.0` | Wind when it is not the swept axis. |
| `payload_g` | `0.0` | Extra mass when it is not the swept axis. |
| `altitude_m` | `0.0` | Flight altitude above sea level, for air density. |

Frame output: a panel (current value, hover endurance expected / low / high,
thrust-to-weight, hover power, usable energy, still-air range, mass, each warning of
the build report, the fixed table); series `<module>/<axis>`,
`<module>/endurance_expected_min`, `<module>/endurance_low_min`,
`<module>/endurance_high_min`, `<module>/thrust_to_weight`, `<module>/hover_power_w`;
an event when a warning first appears.

```toml
[[module]]
kind = "build-check"
name = "build-check"
build = "reference"
axis = "temperature_c"
from = 20.0
to = -30.0
table_points = 6
temperature_c = 15.0
battery_temperature_c = 10.0
wind_mps = 0.0
payload_g = 0.0
altitude_m = 100.0
```

## Tests

```sh
cargo test -p mod-world                      # offline; uses the built-in fixture tiles
cargo test -p mod-world --features mavlink   # also builds the MAVLink listener
```

`tests/scenarios.rs` runs both scenario files to the end through `simkit::Engine` and
checks the frames (finite numbers, expected entities, links and panels, identical JSON
on a second run), the terrain service against the `terrain` crate's own reader on the
fixture tiles, the real / not-real labelling, speed limits, the battery landing of the
cold vehicle, shorter endurance at lower temperature for both built-in backends, the
mission clearance warning, and the error for `mavlink` without the feature.

## Known limits

- Terrain is bare earth at the source's resolution; no buildings or trees.
- No terrain following and no ground collision away from the home point.
- The battery landing is a straight descent with the kinematic backend, also for a
  point-mass vehicle, starting from rest.
- The MAVLink backend was compiled and its start-up tested; it was not run against a
  live autopilot here.
