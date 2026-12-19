# drone-build: models

A parts catalogue plus `evaluate()`: pick parts, get mass, thrust, hover power,
endurance, cold derating, radio range, cost, warnings, and a vehicle definition for the
simulator. The idea (catalogue + pure analysis function + live metrics) comes from
"PC build simulator" projects; no code was reused.

This is a sizing calculator, not a flight-test substitute. Read "What was checked" for
each model before quoting a number. Nothing here transmits: radio figures are
link-budget arithmetic.

All units are SI except where a field name carries its unit (`_g`, `_in`, `_mah`).

## 1. Atmosphere

- **Model.** ISA troposphere pressure, `p = 101325 (1 - 2.25577e-5 h)^5.25588` Pa, and
  density `rho = p / (R T)` with `R = 287.05287` J/(kg K) and `T` the outside air
  temperature given by the caller. So a temperature offset from ISA is honoured.
- **Source.** ICAO Standard Atmosphere (Doc 7488); the same form as ISO 2533.
- **Valid.** 0 to 11 km. Altitude is clamped to that range.
- **Simplified.** Dry air. Pressure is taken from the standard day, not from the
  station pressure. Humidity lowers density by up to about 1 %.
- **Checked.** 1.2250, 1.1117 and 0.9093 kg/m^3 at 0, 1000 and 3000 m (standard
  atmosphere table values), within 0.1 %.

## 2. Propeller: static thrust and power

- **Model.** `T = CT rho n^2 D^4`, `P = CP rho n^3 D^5` (n in rev/s), static
  coefficients held constant with speed of rotation.
- **Source.** Standard propeller coefficient definitions (e.g. McCormick, *Aerodynamics,
  Aeronautics and Flight Mechanics*; Leishman, *Principles of Helicopter Aerodynamics*).
  The project research names PyThrust (Setuav/PyThrust, Apache-2.0) as a reference
  implementation of the same textbook models. It was not consulted or run while writing
  this crate: no code was copied and it was not used as an oracle.
- **Coefficients.** A catalogue entry may give `ct_static` and `cp_static`. If not, our
  own two-constant form is used: `CT = 0.22 (p/D)`, `CP = 0.12 (p/D)^1.5`, which fixes
  the figure of merit near 0.69. The two constants were chosen by us to match one
  manufacturer bench test (below). No UIUC or APC table is bundled or used: those data
  sets carry no explicit reuse grant.
- **Valid.** Thin carbon multirotor propellers, pitch ratio 0.25 to 0.6, static or slow
  flight. Expect about +/-15 % on thrust for a propeller of another family. Flexible
  plastic propellers are worse: the 10x4.5 entry has hand-set coefficients with a figure
  of merit of 0.60.
- **Simplified.** No Reynolds-number effect, no blade flex, no arm or body blockage
  (typically 2 to 5 % thrust loss in a real airframe, so the model is slightly
  optimistic in hover), no change of coefficients with advance ratio.
- **Checked.** T-Motor's published bench test of the MN4014 KV330 at 22.2 V with 15x5,
  16x5.4 and 17x5.8 carbon propellers
  (https://store.tmotor.com/product/mn4014-kv330-motor-navigator-type.html, read
  2026-12-18), air density assumed 1.225. Thrust at the measured RPM, seven rows:
  -7.8 % to +1.5 %. The constants were fitted to the 15x5 rows, so only the 16 and 17
  inch rows are an independent check. Test tolerance 12 %.

### Importing your own measured data

`import::fit_static_coefficients(csv, diameter_m, air_density)` fits CT and CP by least
squares through the origin and reports the worst relative error. CSV format:

```text
# comment
rpm,thrust_n,power_w
3000,6.1,48
4000,10.9,113
```

`power_w` is mechanical shaft power, rows are static points. Put the two fitted numbers
in the propeller's catalogue entry. A user who is entitled to use UIUC or APC files can
convert the static rows to this form; the crate does not read those files directly.

## 3. Hover: momentum theory and figure of merit

- **Model.** Ideal induced power `P = T^1.5 / sqrt(2 rho A)`; shaft power is that over
  the figure of merit. With the coefficient definitions and `A = pi D^2 / 4`,
  `FM = CT^1.5 / (CP sqrt(pi/2))`, so the coefficient form and the momentum form are the
  same calculation. The report gives both the ideal power and the figure of merit.
- **Source.** Rankine-Froude momentum theory (Leishman, ch. 2).
- **Valid.** Hover out of ground effect, isolated rotors (no overlap, not coaxial).
- **Checked.** Closed form for T = 10 N, rho = 1.225, A = 0.1 m^2: 63.888 W, to 1e-4.
  Identity between the two forms to 1e-10.

## 4. Motor and ESC

- **Model.** Three constants: `I = Q Kv + I0`, `V = I R + omega / Kv` (Kv in rad/s per
  volt, torque constant `1/Kv`). ESC efficiency is a constant 0.95. Wiring adds 5 mOhm.
- **Full throttle.** The ideal model over-predicts full-throttle speed. An extra series
  resistance of 3 times the winding resistance is added at full throttle only
  (`FULL_THROTTLE_LOSS_FACTOR`). This is an empirical correction calibrated on one motor
  family (below), standing in for commutation and timing losses, hot windings and ESC
  drop. Treat maximum thrust for other motors as +/-15 %.
- **Operating voltage.** Hover and full throttle are computed at nominal cell voltage
  (3.7 V LiPo, 3.6 V Li-ion) with sag. A full pack gives up to about 25 % more maximum
  thrust; a nearly empty one gives less.
- **Hover throttle.** Reported as hover motor voltage over full-throttle motor voltage.
  Real stick-to-voltage mapping depends on the ESC, so use `hover_thrust_fraction`
  (1 / thrust-to-weight) in a simulator.
- **Source.** Standard DC-equivalent brushless motor model (e.g. Drela, "First-Order DC
  Electric Motor Model", MIT, 2007).
- **Checked.** Same T-Motor bench test. Electrical input power at the measured RPM,
  seven rows: -2.8 % to +4.7 % (test tolerance 15 %). Full-throttle RPM: -1.3 % to
  -4.1 %; full-throttle thrust: -4.0 %, -10.1 %, -6.6 % for 15, 16 and 17 inch (test
  tolerances 7 % and 15 %). The loss factor was calibrated on these same rows, so this
  is a fit, not an independent validation.
- **Limits checked by `evaluate`.** Motor current against the maker's rating (hover:
  error; full throttle: warning), ESC current, and battery current against the C rate.

## 5. Battery

- **Model.** Constant open-circuit voltage at the nominal value, series resistance,
  `I = (V - sqrt(V^2 - 4 R P)) / 2R` for a constant-power load, endurance from usable
  amp-hours over current. `usable_fraction` (0.8 for LiPo, 0.85 for Li-ion in the starter
  catalogue) is the planned depth of discharge.
- **Peukert-like effect.** Above 1C the delivered capacity is multiplied by
  `(C rate)^-(k-1)` with `k = 1.05`. Lithium cells show a small rate effect at room
  temperature; the form follows Traub, "Range and Endurance Estimates for
  Battery-Powered Aircraft", J. Aircraft 48(2), 2011, who used a larger exponent. The
  value 1.05 is our choice, not a fitted one: at 3C it removes about 5 %.
- **Simplified.** No discharge curve (voltage is flat at nominal), no ageing, no
  recovery effect.
- **Checked.** `P = V I` and the maximum-power limit `V^2 / 4R` in unit tests.

### Cold-weather derating: an approximation

**No open, licensed cold-discharge data set for LiPo pouch packs was found** (project
research file `sim/51`, section 7.3). The curve below is therefore our own
approximation, not a fit. It is anchored on one statement in the project's hardware
research ("-10 C unheated: 20 to 30 % capacity loss") and on the general shape seen in
the open 18650 data sets named in that file (Kollmeyer, Panasonic 18650PF and LG HG2,
CC BY 4.0), which were not downloaded or fitted here. Pouch LiPo packs are expected to
do worse than cylindrical cells, which is why the band is wide.

| Cell temp (C) | Capacity low | expected | high | Resistance multiplier (expected) |
|---|---|---|---|---|
| 25 | 1.00 | 1.00 | 1.00 | 1.0 |
| 10 | 0.90 | 0.95 | 0.98 | 1.4 |
| 0 | 0.80 | 0.88 | 0.94 | 2.0 |
| -10 | 0.65 | 0.75 | 0.85 | 3.0 |
| -20 | 0.40 | 0.58 | 0.72 | 4.5 |
| -30 | 0.20 | 0.40 | 0.58 | 7.0 |

Linear interpolation; held constant below -30 C (not valid there) and above 25 C. The
resistance band is `1 + (m - 1) x 1.5` for the pessimistic case and `x 0.6` for the
optimistic one. Every endurance and range figure is reported as low / expected / high:
low uses the low capacity with the high resistance. The same curve is used for Li-ion.

**Self-heating and insulation.** By default the cells are taken to be at outside air
temperature for the whole flight, which is pessimistic for an insulated pack that
starts warm: the report gives the heat generated in the pack in hover (`I^2 R`). Set
`Conditions::battery_temperature_c` to model a pre-heated or insulated pack. No thermal
model of the pack is included.

Replace this curve with bench data from the project's own packs as soon as it exists.

## 6. Forward flight

- **Model.** Thrust `T = sqrt(W^2 + D^2)` with flat-plate drag `D = 0.5 rho CdA v^2`
  and tilt `atan(D / W)`. Induced velocity from Glauert's formula
  `vi = vh^2 / sqrt((v cos a)^2 + (v sin a + vi)^2)`. Shaft power
  `P = kappa T vi + T vh (1/FM - kappa) + D v` with `kappa = 1.15`: induced, profile
  (held at its hover fraction) and parasite. At zero speed this equals the hover power.
  Battery power is shaft power over the hover drive efficiency, plus avionics.
- **Outputs.** Best-endurance speed (minimum power), best-range speed (maximum v / P),
  on a 0.5 m/s grid up to 40 m/s or until thrust runs out.
- **Source.** Leishman, ch. 2 and 5 (momentum theory in forward flight).
- **Valid.** A rough guide only. `drag_area_m2` in the catalogue is an estimate for
  every frame, and it dominates the result above about 10 m/s.
- **Simplified.** No rotor H-force, no blade-flapping losses, profile power does not
  grow with speed, coefficients fixed at static values, body lift ignored. Real
  multirotors usually show a shallower power dip than this model, so best-range speed
  and range are probably optimistic. Not checked against flight data.
- **Checked.** Reduction to hover at v = 0 (1e-9), parasite power cubic in speed,
  high-speed limit `vi -> vh^2 / v` within 2 %.

## 7. Wind

Steady wind `w`, headwind outbound and tailwind on return, airspeed `v`:

- one-way range into wind: `(v - w) t(v)`, at the speed that maximises it;
- out-and-back radius: `t(v) (v^2 - w^2) / (2 v)`, at the speed that maximises it.

No gusts, no extra power for station-keeping in turbulence, no crosswind crab.

## 8. Radio range

- **Model.** Per direction: `max path loss = Ptx + Gtx + Grx - sensitivity - fade
  margin`. Free-space range `d = c / (4 pi f) 10^(L/20)`. Log-distance range with the
  caller's exponent `n` and a 1 m free-space reference: `d = 10^((L - FSPL(1 m)) / 10n)`.
  The shorter direction limits. Radio horizon over smooth earth with 4/3 earth radius,
  `4.12 km (sqrt(h1) + sqrt(h2))`. First Fresnel zone radius at mid-path
  `0.5 sqrt(lambda d)`: keep 60 % of it clear.
- **Source.** Friis free-space equation; log-distance model (Rappaport, *Wireless
  Communications*, ch. 4); ITU-R P.526 for Fresnel clearance.
- **Simplified.** No terrain, no antenna pattern or polarisation loss, no cable loss,
  no interference, no body shadowing. Sensitivities in the catalogue are estimates.
  For terrain-aware range use the `propagation` and `terrain` crates with the EIRP and
  sensitivity in the vehicle definition.
- **Cellular.** The figure is an upper bound for one cell; real coverage is set by the
  network.
- **Checked.** FSPL 100.05 dB at 1 km, 2.4 GHz and 111.68 dB at 10 km, 915 MHz
  (0.01 dB); Fresnel radius 5.59 m at 1 km, 2.4 GHz; horizon 47.0 km for 100 m and 2 m.

### Regulatory notes (Canada): informational only

Every note carries the text "check before relying on this" and a `source` field.

| Note | What the code assumes | Status |
|---|---|---|
| `reg_ism_power`, 2.4 GHz hopping | 1 W conducted, 4 W e.i.r.p. with 75 or more channels (ISED RSS-247 Issue 4, 2025-07-24) | Read today in a secondary summary (ib-lenhardt.com glossary), not in the standard itself |
| `reg_ism_power`, 902-928 MHz, 5725-5850 MHz, 2.4 GHz digital | same 30 dBm / 36 dBm ceiling | From memory, **not checked** |
| `reg_analog_video` | analog 5.8 GHz video is commonly flown under an amateur certificate | From memory, **not checked** |
| `reg_cellular_airborne` | none: no band list is encoded | The brief names ISED SMSE-016-26. It is not in the two research files this crate was written from, so nothing from it is stated |
| `over_25kg` | 25 kg small-RPAS boundary, Canadian Aviation Regulations Part IX | From memory, **not checked** |
| `icing` | propeller icing below about 2 C | Project research file `drone-plan/03` (NRC tests) |

## 9. Whole-build checks

| Reference | Published | Model | Note |
|---|---|---|---|
| Holybro X650 kit, 6S 10000 mAh, no payload (docs.holybro.com, read 2026-12-18): kit 2000 g without battery, "about 30 minutes" hover | 30 min | 30.3 min at 3220 g, 329 W | Bare-frame mass was chosen so the kit sums to 2000 g. Propeller coefficients come from the formula; pack resistance and the 80 % usable fraction are estimates. The maker's end point and conditions are not stated. Test band 24 to 36 min |
| Holybro X500 V2 kit, 4S 5000 mAh, no payload: "~18 minutes hover" | 18 min | 17.0 min at 1565 g, 188 W | Weak check: motor constants, masses and the plastic propeller's coefficients are our estimates. Test band +/-20 % |
| Holybro X650: maximum take-off 6300 g "at 70 % throttle" | 70 % | 94 % (thrust-to-weight 1.12) | **Disagrees.** The model works at nominal voltage with sag and is 4 to 10 % low on full-throttle thrust; the maker's figure is probably for a full pack. Treat our maximum thrust as conservative |

## 10. Vehicle definition

`VehicleDefinition` carries mass, rotor count, arm length, maximum thrust, hover thrust
fraction, drag area, a battery-power-versus-airspeed curve at 1 m/s steps, usable and
nominal battery energy, and each radio's EIRP, sensitivity and antenna gain at both
ends. The inertia is a rough estimate: motors, propellers and single ESCs as point
masses at the arm tips, everything else with a radius of gyration of 0.3 arm lengths;
roll and pitch inertia are half the yaw inertia. Do not use it for controller tuning.

## 11. Catalogue

See `catalog/README.md`. One entry is `verified = true` (T-Motor MN4014 KV330: every
physical value read on the maker's page on 2026-12-18). Every other entry is an
estimate; its `note` says which values, if any, were checked. All prices are estimates
in Canadian dollars.
