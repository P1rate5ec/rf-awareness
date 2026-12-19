# vehicle

Vehicle motion for the simulation platform from interchangeable sources. Standalone
library: it depends on no other workspace crate.

```rust
pub trait VehicleBackend: Send {
    fn id(&self) -> &str;
    fn advance(&mut self, t_s: f64) -> Result<(), VehicleError>;
    fn state(&self) -> VehicleState;
    fn capabilities(&self) -> Capabilities;
}
```

| Backend | Feature | What it is | Reproducible |
|---|---|---|---|
| `Kinematic` | default | Waypoint follower with speed, acceleration, climb-rate and turn-rate limits, wind drift, energy hook. No forces. | Yes, bit for bit |
| `PointMass` | default | Point-mass multirotor: thrust, gravity, quadratic drag, cascaded controller, RK4 at 100 Hz. | Yes, bit for bit |
| `MavlinkBackend` | `mavlink` | Read-only listener for PX4 SITL (including SIH) or ArduPilot SITL telemetry over UDP. | No |

None of these is a 6-DOF rigid-body model. `MODELS.md` says what each one models, what
it leaves out and what it was checked against.

## Use

```rust
use vehicle::{GeoPoint, Kinematic, KinematicConfig, Mission, VehicleBackend, Waypoint};

let mission = Mission {
    origin: GeoPoint { lat_deg: 43.851, lon_deg: -79.031, alt_msl_m: 170.0 },
    waypoints: vec![
        Waypoint::local(0.0, 0.0, 40.0),                  // east, north, up from the origin
        Waypoint::local(200.0, 0.0, 40.0).fly_through(),
        Waypoint::geo(43.853, -79.029, 230.0).with_hold(10.0),
    ],
};
let mut v: Box<dyn VehicleBackend> = Box::new(Kinematic::new(KinematicConfig::new("d1", mission))?);
v.advance(12.0)?;            // absolute simulated seconds since scenario start
let s = v.state();           // lat/lon/alt MSL, height above home, velocity NED, attitude, ...
```

- `advance` takes absolute time. The built-in backends step at a fixed rate inside
  (kinematic 50 Hz by default, point mass 100 Hz), so the result is the same whether
  the caller advances every 10 ms or every second. `state().t_s` is the time of the
  last whole step.
- Energy: `Kinematic::with_energy(battery, power)` takes any
  `Fn(airspeed_mps, climb_rate_mps) -> watts` (or a `PowerModel`); the battery state is
  integrated from it. `PointMass` estimates power itself when `propulsion` is set.
- Wind: `WindConfig { east_mps, north_mps, turbulence_sigma_mps, turbulence_tau_s, seed }`.
  The components are the velocity of the air (the direction it blows towards).
- The origin of the mission is the home point. Neither built-in backend knows about
  terrain: the point mass has a flat ground at the home altitude and the kinematic
  vehicle flies wherever the waypoints say. Check clearance with the `terrain` crate.
- `VehicleState.radio` and `.gnss` are `None` from the built-in backends. They describe
  what the vehicle's own radio and GNSS receiver report, which only a real autopilot
  stack can tell us. The simulator's modelled link and GNSS quality come from other crates.

## MAVLink backend (feature `mavlink`)

```toml
vehicle = { path = "../vehicle", features = ["mavlink"] }
```

```rust
use vehicle::{DEFAULT_GCS_BIND, MavlinkListener, VehicleBackend};

let listener = MavlinkListener::bind(DEFAULT_GCS_BIND)?;   // 0.0.0.0:14550, non-blocking
let mut d1 = listener.vehicle("d1", 1);                    // one backend per MAVLink system id
let mut d2 = listener.vehicle("d2", 2);
// in the simulator loop:
match d1.advance(t_s) {
    Ok(()) => {}
    Err(vehicle::VehicleError::Stale { .. }) => { /* no telemetry for 3 s; state() is the last known */ }
    Err(e) => return Err(e.into()),
}
```

- **Read-only.** The module binds a UDP socket and only receives. It has no code path
  that sends anything, so it cannot command the vehicle, and it does not send a
  heartbeat or request streams either. There is no mission-upload helper; one would be
  a separate, clearly named type.
- **Never blocks.** `advance` drains whatever has arrived and returns. At most 2048
  datagrams are handled per call.
- **Staleness.** After `with_stale_after(seconds)` (default 3 s, wall clock) without a
  message from the system id, `advance` returns `VehicleError::Stale` and `state()`
  keeps the last values with `age_s` growing. `position_valid` is false until the first
  `GLOBAL_POSITION_INT`.
- **Messages used:** `HEARTBEAT` (armed flag, flight mode; only from an autopilot
  component), `GLOBAL_POSITION_INT` (position, height above home, velocity),
  `ATTITUDE`, `SYS_STATUS` and `BATTERY_STATUS` (battery; `BATTERY_STATUS` id 0 wins
  where it has a value), `GPS_RAW_INT`, `GNSS_INTEGRITY`, `RADIO_STATUS`, `VFR_HUD`
  (airspeed, throttle). MAVLink 1 and 2 frames are both accepted. Signed links are not
  verified.
- Uses the [`mavlink`](https://crates.io/crates/mavlink) crate (MIT OR Apache-2.0),
  parser and generated `development` dialect only, with no transports. Pinned to
  0.19.x because 0.20 and 0.21 (the newest, 2026-10-23) need Rust 1.88 and this
  workspace declares 1.85.

### What MAVLink does and does not carry about GNSS interference

Checked against `mavlink/mavlink` `message_definitions/v1.0` on 2026-12-18:

- `GPS_RAW_INT` (#24, `common.xml`) has `fix_type`, `satellites_visible`, `eph`, `epv`,
  `vel`, `cog` and accuracy extension fields. `eph` and `epv` are defined as HDOP and
  VDOP (unitless, times 100, 65535 = unknown). They are exposed as `gnss.hdop` and
  `gnss.vdop`.
- `noise_per_ms` and `jamming_indicator` are **not** in `GPS_RAW_INT` or in any other
  message of `common.xml`, `standard.xml`, `development.xml` or `ardupilotmega.xml`.
  They are u-blox receiver values that PX4 has kept in its internal uORB GPS topic and
  flight logs. They do not reach a MAVLink listener, so this crate has no such fields.
- What MAVLink does carry is `GNSS_INTEGRITY` (#441, `development.xml`, marked work in
  progress since 2024-06): `jamming_state` and `spoofing_state` (unknown / not detected
  / mitigated / detected) and abstract 0..10 quality values. PX4 `main` streams it at
  1 Hz in its normal, onboard and config stream sets when built with that dialect.
  It is exposed as `gnss.jamming`, `gnss.spoofing` and `gnss.signal_quality`. It is a
  receiver's own verdict, not a measurement of noise power, and a simulated GPS in SITL
  will normally report "unknown" or "not jammed". ArduPilot support was not checked.
- `RADIO_STATUS` (#109) is produced by a telemetry radio (for example SiK firmware) and
  passed along. RSSI and noise are device units, not dBm. A SITL run has no radio, so
  expect `radio: None` there.

## Running an autopilot for it to listen to

Nothing here is installed or built by this crate. Commands were checked against the
PX4 documentation (`docs/en/sim_sih/index.md`,
`docs/en/simulation/px4_sitl_prebuilt_packages.md`, `px4-rc.mavlink` on `main`) and
ArduPilot's `Tools/autotest/sim_vehicle.py` on 2026-12-18. They were not run in this
repository's CI: no autopilot was available where this crate was written.

### PX4 SITL with SIH (no Gazebo)

SIH is PX4's built-in physics. It runs inside the PX4 process, headless by default.

Prebuilt container (smallest setup; Linux needs host networking so the UDP stream
reaches the host):

```sh
docker run --rm -it --network host px4io/px4-sitl:latest
# other airframes:
docker run --rm -it --network host -e PX4_SIM_MODEL=sihsim_airplane px4io/px4-sitl:latest
```

On Docker Desktop (macOS, Windows) leave out `--network host`; the container sends to
`host.docker.internal` by itself. There is also a `px4` `.deb` package for Ubuntu 22.04
and 24.04 on the PX4 releases page (`sudo apt install ./px4_*.deb`, then run `px4`).

From source:

```sh
make px4_sitl_sih sihsim_quadx                           # quadrotor, real time
PX4_SIM_SPEED_FACTOR=10 make px4_sitl_sih sihsim_quadx   # ten times faster than real time
```

Other targets: `sihsim_hex`, `sihsim_airplane`, `sihsim_xvert`, `sihsim_standard_vtol`,
`sihsim_rover_ackermann`. Use the `px4_sitl_sih` build target; plain `px4_sitl` works
but also builds the Gazebo libraries.

- **Lockstep and speed:** SIH runs in lockstep with PX4 by default.
  `PX4_SIM_SPEED_FACTOR` sets the speed (documented for the source build; the prebuilt
  package page does not mention it, so treat it as untested there). At a speed factor
  other than 1 the vehicle's clock runs faster than this simulator's wall clock, so
  either run the scenario at the same speed or keep the factor at 1.
- **UDP ports PX4 SITL sends to** (instance N; PX4's own port in brackets):
  14550 for ground stations (from 18570 + N), 14540 + N for the offboard API (from
  14580 + N, capped at 14549), 14030 + N payload, 13280 + N gimbal, 19410 + N Hawkeye
  viewer (SIH only). Bind this backend to `0.0.0.0:14550` (`DEFAULT_GCS_BIND`) or
  `0.0.0.0:14540` (`DEFAULT_OFFBOARD_BIND`). Only one program can bind a port: if
  QGroundControl is on 14550, use 14540 here, or the other way round.
- **Multiple vehicles:** `./Tools/simulation/sitl_multiple_run.sh 3 sihsim_quadx px4_sitl_sih`.
  All instances send their ground-station stream to 14550 with different system ids,
  which is why one `MavlinkListener` serves several backends.
- Because this backend never sends, the vehicle has to be flown by something else
  (QGroundControl, MAVSDK, a PX4 mission). Whether PX4 raises "no ground station"
  failsafes with only a silent listener attached was not tested.

### ArduPilot SITL

```sh
# from an ArduPilot checkout with its prerequisites installed
Tools/autotest/sim_vehicle.py -v ArduCopter --out udp:127.0.0.1:14550
Tools/autotest/sim_vehicle.py -v ArduCopter --speedup 5 --out udp:127.0.0.1:14560   # extra output on a free port
Tools/autotest/sim_vehicle.py -v ArduPlane -L CMAC --console --map
```

`sim_vehicle.py` builds and starts the SITL binary and MAVProxy. MAVProxy forwards the
vehicle's stream to UDP 14550 (+10 per instance) by default and to every `--out`
address; `-S`/`--speedup` sets the speed (1 = wall clock). With `--no-mavproxy` there
is only TCP 5760, which this UDP backend cannot read, so keep MAVProxy.

### Licences

- **PX4 Autopilot: BSD-3-Clause.** It could be linked, but it is used only as a
  separate process here.
- **ArduPilot: GPLv3.** It is only ever a separate process that we talk to over a
  network socket. No ArduPilot code, headers or generated files are linked or copied
  into this workspace. The MAVLink message definitions used here come through the
  `mavlink` crate (MIT OR Apache-2.0), built from the `common`/`development` XML, not
  from ArduPilot.
- MAVProxy is GPLv3 as well and is likewise only a separate process.

## Determinism

- `Kinematic` and `PointMass`: the same configuration and seed give the same states,
  bit for bit, independent of how `advance` is called. There is no wall clock, no
  thread and no network. Elementary functions come from the pure-Rust `libm` crate so
  the bits do not depend on the platform's C library. Tests compare whole runs as
  serialised JSON.
- `MavlinkBackend`: not reproducible. The autopilot is another process with its own
  scheduler; which telemetry message is the latest when `advance` runs depends on wall
  clock and UDP timing, staleness is wall-clock, and UDP may drop or reorder. PX4
  documents SIH lockstep as deterministic for the flight itself, but what this
  backend samples from the stream still varies from run to run. For a repeatable
  scenario, record the states from a SITL run and replay them, or use a built-in backend.
  `Capabilities::deterministic` is `false` for this backend so the integrator can
  label such runs.
