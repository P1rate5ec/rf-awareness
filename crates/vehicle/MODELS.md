# Models in `vehicle`

Every model here is deliberately small. None is a 6-DOF rigid-body simulation: there
are no moments of inertia, no rotor dynamics, no aerodynamics beyond one drag term, no
ground effect, no sensor or estimator models, and no terrain.

## 1. Local frame (`LocalFrame`)

- **Source:** WGS-84 ellipsoid constants (NGA TR8350.2: a = 6 378 137 m,
  1/f = 298.257 223 563). East/north offsets are scaled by the prime-vertical and
  meridional radii of curvature at the origin; longitude uses the cosine of the
  mid latitude.
- **Validity:** tens of kilometres around the origin, |latitude| up to 89 degrees.
  It is a local tangent approximation, not a geodesic solution.
- **Simplified:** the radii are held at their origin values; height is added to the
  radius at the origin only; altitude is treated as height on the ellipsoid normal
  (the geoid undulation is ignored, which cancels for offsets).
- **Checked against:** published WGS-84 lengths of one degree of latitude and
  longitude at 0, 15, 30, 45, 60 and 75 degrees (Wikipedia "Latitude", table "Length of
  one degree"; e.g. 111 132 m and 78 847 m at 45 degrees). Agreement within 2 m per
  degree, i.e. 2e-5 (the table is rounded to 1 m). Round trip ENU -> geographic -> ENU
  exact to 1e-6 m at 47 km. Accuracy against a geodesic solver at long range was not
  measured.

## 2. Kinematic vehicle (`Kinematic`)

- **What it is:** a point that follows the mission under limits. Not physics.
- **Model:** per step (default 20 ms)
  - along-track speed command = min(leg speed, square-root braking law to the target,
    flight-path-angle limit so climb or descent finishes on arrival). The braking law
    is the usual "linear near the target, constant deceleration far away" form (as in
    ArduPilot's `sqrt_controller`), planned with 70 % of the acceleration limit;
  - above 1 m/s the course turns towards the target at no more than the turn-rate
    limit and no more than `a_max / v`, and the speed command is scaled by the cosine
    of the course error so the turn radius shrinks; below 1 m/s the velocity vector
    moves straight to its target (a multirotor does not need an arc at walking pace);
  - the change of commanded horizontal velocity per step is clamped to `a_max * dt`,
    vertical speed to the climb/descent limits and vertical acceleration limit;
  - a waypoint is reached inside the 3D acceptance radius; a stop waypoint then holds
    for `hold_s`; a fly-through waypoint is not braked for; after the last waypoint the
    vehicle hovers on it.
- **Wind:** mean wind is cancelled completely (it costs airspeed, not position). The
  gust is a first-order Gauss-Markov process per horizontal axis (exact discretisation,
  seeded SplitMix64 + Box-Muller). The controller learns the gust with a first-order
  lag (`gust_rejection_tau_s`), and the part not yet learnt moves the vehicle; the
  position loop then flies it back. If the airspeed needed exceeds `max_airspeed_mps`,
  ground speed drops. This is a plain coloured-noise gust, not Dryden or von Karman,
  and there is no vertical gust.
- **Attitude:** yaw is the course above 0.5 m/s. Roll and pitch are estimated as
  `atan(a / g)` from the commanded acceleration. They ignore the tilt needed against
  drag and wind, so they are indicative only.
- **Energy:** the caller supplies electrical power as a function of horizontal
  airspeed and climb rate. The battery is an energy bucket: energy falls by `P dt`,
  voltage is linear in state of charge between the empty and full values, current is
  `P / V`. No internal resistance, no sag, no temperature or discharge-rate effect, no
  regeneration; temperature is a constant passed through. An empty battery does not
  stop the vehicle. `SimplePower` is a placeholder curve, not fitted to any airframe.
- **Validity:** multirotor-like vehicles on gentle missions. The acceleration limit
  applies to the commanded velocity; the residual gust adds motion on top of it. A
  fixed-wing aircraft (minimum speed, no hover) is not represented.
- **Checked (tests/kinematic.rs):** on a five-waypoint mission with a fly-through
  corner, a climb, a hold and a slow leg: ground speed never above cruise, horizontal
  and vertical acceleration never above their limits (to 1e-9 relative), climb and
  descent rates within limits, turn rate within 0.1 % of the limit, the speed and
  acceleration limits actually reached and the turn limit exercised, position equal to the integral of velocity to 1e-6 m per step, every
  waypoint accepted within the radius and in order, final hover within 5 cm; hold time
  and leg speed honoured; identical JSON for identical seeds and for 20 ms versus 1 s
  advance calls; in a 6 m/s headwind with 1 m/s gusts airspeed stays at the 15 m/s
  limit, ground speed falls to about 9 m/s, and the hover stays within 2 m of the
  waypoint; hover at 180 W for 600 s uses exactly 30 Wh. There is no external reference
  for this model: it is a path generator, and the checks are that it obeys its own
  limits.

## 3. Point-mass multirotor (`PointMass`)

- **Equations:** `m dv/dt = T - m g z - k |v - w| (v - w)`, `k = 0.5 rho CdA`, with
  `T` the thrust vector, `w` the horizontal wind. Standard Newtonian point mass with
  quadratic drag (e.g. Taylor, *Classical Mechanics*, section 2.4).
- **Integration:** classical fourth-order Runge-Kutta at a fixed 100 Hz on position,
  velocity and the two work integrals, with thrust and wind held over the step.
- **Thrust:** the commanded thrust vector is limited to `max_thrust_n`, to
  `max_tilt_deg` from vertical (vertical component has priority) and to at least 5 %
  of weight; the actual thrust follows it through a first-order lag `thrust_tau_s`
  (default 0.1 s) that stands in for attitude and motor response.
- **Controller:** cascaded, in the style of PX4's multicopter position controller:
  position P (square-root braking law limited to half of `g tan(tilt)`) to a velocity
  setpoint; velocity PI to an acceleration setpoint with gravity feed-forward;
  conditional anti-windup. Default gains are PX4's documented defaults for
  `MPC_XY_P` (0.95), `MPC_XY_VEL_P_ACC` (1.8), `MPC_XY_VEL_I_ACC` (0.4),
  `MPC_Z_VEL_P_ACC` (4.0), `MPC_Z_VEL_I_ACC` (2.0); they were taken from memory of the
  PX4 parameter reference and not re-read for this work. There is no derivative term
  and no jerk-limited trajectory generator.
- **Ground:** flat, at the home altitude, perfectly inelastic, with enough friction to
  hold a resting vehicle. No terrain.
- **Electrical power (optional):** ideal induced power in hover from momentum theory,
  `P = T^1.5 / sqrt(2 rho A)` (Leishman, *Principles of Helicopter Aerodynamics*,
  hover momentum theory), divided by a single overall efficiency, plus a constant
  avionics load. Valid near hover only: in forward flight real induced power falls and
  profile and parasitic power rise, none of which is modelled, so cruise endurance
  from this number is rough.
- **Not modelled:** rotation (attitude is derived from the thrust direction; yaw
  follows the ground track and has no effect), rotor inflow and thrust loss with speed,
  ground effect, air-density change with altitude, vertical wind, battery sag limiting
  thrust.
- **Validity:** small multirotors in ordinary flight where translation matters and
  attitude dynamics are much faster than the path. Not for aggressive manoeuvres,
  failures, or anything that depends on torque.
- **Checked (tests/pointmass.rs), defaults 1.5 kg, CdA 0.05 m^2, rho 1.225, 35 degree
  tilt, thrust-to-weight 2:**
  - hover: thrust equals weight to 1e-6 relative, throttle 50 %, zero tilt;
  - hover in an 8 m/s wind: horizontal thrust equals `k w^2` to 1e-3, position held to 1 cm;
  - free fall, motors off, against the closed form `v = vt tanh(g t / vt)`,
    `z = z0 - (vt^2/g) ln cosh(g t / vt)`, `vt = sqrt(m g / k)` = 21.92 m/s: speed
    within 1e-7 vt at 0.5 to 8 s, height within 1e-6 m, terminal speed within 1e-6;
  - level top speed at the tilt limit against `v = sqrt(m g tan(tilt) / k)` = 18.34 m/s:
    within 1e-4, pitch at the limit;
  - step response (20 m sideways, 10 m up): horizontal overshoot under 10 %, vertical
    under 0.5 m, settles within 0.1 m in under 15 s and stays, tilt and thrust never
    above their limits;
  - work-energy balance: kinetic + potential energy equals thrust work plus drag work
    minus ground loss to 1e-3 of the thrust work over a 180 s mission, and to 1e-3 J
    over a 1000 m drop including impact; drag work never positive in still air;
  - hover power 80.1 W ideal for 14.71 N on 0.2027 m^2 (hand calculation), battery
    falls monotonically;
  - take-off from the ground, mission with gusts, identical JSON for identical seeds
    and for 10 ms versus 0.5 s advance calls.
  The closed-form checks validate the integrator and force model. The controller and
  the thrust lag were not compared with flight data or with PX4 SITL.

## 4. MAVLink adapter (`MavlinkBackend`, feature `mavlink`)

- **What it is:** not a model. It reports what an external autopilot says.
- **Source:** MAVLink `common.xml` and `development.xml` field definitions, units and
  invalid-value sentinels (read 2026-12-18), through the `mavlink` crate 0.19.1.
  Flight-mode names from PX4 `px4_custom_mode.h` and ArduPilot `ArduCopter/mode.h`,
  `ArduPlane/mode.h` (read the same day); a subset is named, the rest shows as
  `custom:<number>`. ArduPilot rover, sub and other vehicle types are not named.
- **Simplified:** only battery id 0; `GLOBAL_POSITION_INT` is the autopilot's fused
  estimate, not truth; state fields come from different messages at different times
  and are not interpolated to `t_s`; `t_s` is the simulator's time, not the
  autopilot's; message signing is not checked; extension fields (`h_acc`, `v_acc`,
  `alt_ellipsoid`) are not decoded.
- **Checked (tests/mavlink_udp.rs):** a thread encodes HEARTBEAT, GLOBAL_POSITION_INT,
  ATTITUDE, SYS_STATUS, BATTERY_STATUS, GPS_RAW_INT, GNSS_INTEGRITY, RADIO_STATUS and
  VFR_HUD with the `mavlink` crate and sends them over localhost UDP for two system
  ids (MAVLink 2, and MAVLink 1 with two frames in one datagram), with junk bytes and a
  camera heartbeat mixed in; the decoded `VehicleState` matches every value, the two
  systems stay separate, an empty poll returns at once, and staleness is reported.
  Encoder and decoder are the same library, so this proves our mapping and plumbing,
  not the library's wire format. It was **not** tested against a running PX4 or
  ArduPilot.

## Random numbers

SplitMix64 (Vigna), checked against the reference outputs for seed 1234567, with
Box-Muller for Gaussian draws (sample mean within 0.01 and variance within 0.02 of the
standard normal over 200 000 draws).
