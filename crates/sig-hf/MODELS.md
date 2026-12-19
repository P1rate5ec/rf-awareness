# sig-hf: models, sources and checks

**This crate is not VOACAP and not ITU-R P.533.** It is a small, documented HF model
(2 to 30 MHz) that reproduces first-order behaviour for a map: where the band is open,
where the skip zone is, how day and night differ, and a median SNR. Use it to see
shapes and trends. Do not use it to engineer a circuit. Section 9 lists the
differences from VOACAP exactly.

Receiver-side quantities only. Dependencies: `serde`, `thiserror`. Status date:
2026-12-18. "Checked" means a unit test compares against the stated number.

## 1. Geometry (`geo.rs`)

- **Source:** K. Davies, "Ionospheric Radio" (IEE/Peter Peregrinus, 1990), chapter 6:
  mirror reflection at a virtual height over a spherical Earth (R = 6371 km).
  `tan(elev) = (cos t - R/(R+h)) / sin t`, `t = d / 2R`; `sin(phi) = R cos(elev)/(R+h)`;
  longest hop `2R (acos(R cos(e)/(R+h)) - e)`; hops = `ceil(d / longest hop)`, all hops
  equal; skip distance by bisection on `sec(phi) = f / fc`.
- **Simplifications:** a mirror at one fixed height per layer (defaults E 110 km, F2
  300 km; real virtual height varies with frequency, time and place); spherical
  Earth; great-circle paths only, short path only; no ray tracing, no tilts, no
  high-angle ray.
- **Checked:** quarter-circumference and London to New York distances (5 km);
  zero-elevation hop limits 2351 km (110 km), 3836 km (300 km), 4401 km (400 km)
  against the closed form, consistent with the textbook "about 2000 km for E, about
  4000 km for F2"; flat-Earth secant law `sqrt(1 + (d/2h)^2)` at short range (2 %);
  the 3000 km factor against Shimazaki's published relation `M(3000)F2 = 1490 / (hmF2
  + 176)` for 250 to 400 km (within 8 %; the mirror model is the higher of the two);
  grazing limits 3.37 (300 km) and 5.45 (110 km).
- **Not done:** a comparison with a specific numbered worked example from Davies or
  the ARRL Handbook. The checks above are closed-form and published-relation checks.

## 2. Solar position (`solar.rs`)

- **Source:** The Astronomical Almanac, low-precision formulas for the Sun (about
  0.01 degree, 1950 to 2050), and its low-precision GMST expression. Time is unix
  seconds passed in by the caller.
- **Checked:** declination 0 at the March 2024 equinox instant (0.02 degree) and
  +/-23.44 at the 2024 solstices; zenith angle at (0, 0) at 12:00 UTC on the equinox
  about 2 degrees (the equation of time, -7.4 min, puts the subsolar point near 1.9 E);
  equation of time +16.4 min in early November and -14.2 min in mid February (0.3
  min); minimum zenith angle at 45 N on the June solstice 21.56 degrees.

## 3. Critical frequencies (`iono.rs`)

- **foE:** ITU-R P.1239 section 4, `foE^4 = A B C D`, with the night minimum.
  Simplification: at night only the zenith-angle form of `D` is used (the form that
  needs hours since sunset is left out). F10.7 from R12 by `63.7 + 0.728 R + 0.00089
  R^2`. The constants were entered from the Recommendation as known to the author; the
  formula is continuous at its three breakpoints (tested), which catches most slips,
  and it agrees within 6 % with the independent classical formula
  `0.9 [(180 + 1.44 R) cos(chi)]^0.25` MHz for R12 = 10, 100, 150, latitudes 0 to 60 and
  zenith angles up to 70 degrees (tested).
- **foF2: a coarse approximation made for this crate.** Day level `5.3 + 0.058 R12`
  MHz, night level `2.8 + 0.022 R12` MHz, a smooth day/night blend on the solar zenith
  angle 1.5 h earlier, a low-latitude bump, a polar fall-off, a winter-anomaly term
  and a summer-night term. Geographic latitude stands in for magnetic latitude.
  **Expect errors of 30 % or more.** It is not the CCIR/URSI coefficient maps. Checked
  only for plausible size (mid-latitude noon 9 to 12 MHz at R12 = 100, 4 to 6.5 MHz at
  R12 = 0, night 3.5 to 6 MHz) and behaviour (day above night, low latitude above high,
  winter above summer at noon at solar maximum, continuous in time).
- **Measured values:** `IonoParams::fo_f2_override_hz` and `fo_e_override_hz` replace
  the models (for example ionosonde data). With an override, the MUF and skip zone are
  pure geometry and are as good as the measurement and the assumed height.

## 4. MUF, modes and skip zone (`predict.rs`)

- **MUF:** secant law, `MUF = fc * sec(phi) * k`, with curved-Earth geometry and `k =
  obliquity_correction` (default 1.0; the classical 1.0 to 1.2 correction is left to
  the caller because the geometry is already curved). Control point at the middle of
  each hop; the path MUF is the lowest hop MUF. F2 and E are both evaluated; the
  reported path MUF is the larger.
- **Mode choice:** the E mode and the F2 mode are compared by total loss. The F2 mode
  is dropped when the frequency is below `foE * sec(phi_E)` for the F2 ray's angle (E
  screening). This switch is abrupt, so a prediction can jump when screening starts.
- **Skip zone:** `open` is false when the frequency is above the MUF of the chosen
  mode; `in_skip_zone` marks the single-hop case where a longer hop would work.
- **Checked:** with foF2 = 7 MHz and a 300 km mirror, a 2500 km path gives elevation
  7.53 degrees and MUF 21.75 MHz (hand calculation); 14 MHz is closed inside the skip
  distance (about 1130 km) and open beyond; 5 MHz (below foF2) is open at all ranges;
  28 MHz (above 3.37 foF2) is closed everywhere. Day against night with the built-in
  climatology: MUF more than 1.5 times higher at noon; 21 MHz over 2870 km open by day
  and closed at night.
- **Not modelled:** F1 layer, sporadic E, mixed modes (for example 1F1E), different hop
  lengths, the M(3000)F2 map, MUF day-to-day variability (so no "probability of
  propagation"), scatter modes, long path.

## 5. Losses (`loss.rs`)

- **Free space:** along the total slant length of all hops.
- **D-layer absorption:** Lucas and Haydon (ESSA Tech. Report IER 1-ITSA 1, 1966), the
  form used in ITS-78/IONCAP and given in Davies 1990, chapter 7:
  `L = 677.2 sec(phi_D) I / ((f + fH)^1.98 + 10.2)` dB per hop,
  `I = (1 + 0.0037 R12) cos(0.881 chi)^1.3`, night floor 0.1 (tunable),
  `fH` = 1.3 MHz everywhere (tunable; the real gyrofrequency is 0.7 to 1.6 MHz),
  `phi_D` at 100 km. **This is neither the ITU-R P.533 absorption procedure nor George
  and Bradley's**; it was chosen because its complete closed form could be written
  down with confidence. Zenith angle at each hop midpoint rather than at the two
  D-layer crossing points. Checked by hand values (62.1 dB at 7 MHz, 20.4 dB at 14 MHz
  for an overhead Sun, R12 = 100, 5 degree take-off) and monotonic behaviour.
- **Ground reflection:** a fixed 2 dB per intermediate reflection (parameter). No
  dependence on ground type, angle or frequency.
- **Above the MUF:** ITU-R P.533 form, F2 `36 sqrt(f/fb - 1) + 5` dB capped at 62 dB, E
  `130 (f/fb - 1)^2` dB capped at 81 dB. **Caveat:** these constants were entered from
  memory of the Recommendation and not re-read; treat the size of the above-MUF loss
  as indicative.
- **Not modelled:** auroral and polar-cap absorption, deviative absorption near the
  MUF, sporadic-E obscuration loss, polarisation coupling loss, P.533's "excess system
  loss" table, focusing, fading statistics.

## 6. Noise (`noise.rs`)

- **Man-made and galactic:** ITU-R P.372, `Fam = c - d log10(f/MHz)`: city 76.8/27.7,
  residential 72.5/27.7, rural 67.2/27.7, quiet rural 53.6/28.6, galactic 52.0/23.0.
  Checked: residential 44.8 dB and rural 39.5 dB at 10 MHz, city 63.58 dB at 3 MHz and
  35.88 dB at 30 MHz, quiet rural 25.0 dB at 10 MHz, galactic 22.08 dB at 20 MHz.
  Galactic noise is added at all frequencies (it really arrives only above foF2).
- **Atmospheric: a rough approximation made for this crate**, not the P.372 maps:
  1 MHz level `55 + 30 cos^2(lat) + 5 season - 20 day` dB, frequency law
  `-35 log10 f - 0.02 f^2`. Expect errors of 10 dB or more, more near storms.
- **Combination:** power sum of the three; noise power `-174 + Fa + 10 log10 b` dBm.
  Median values only; no decile variation, so no statistical reliability.

## 7. Ground wave (`groundwave.rs`)

- **Source:** Norton (Proc. IRE, 1941) flat-Earth surface-wave attenuation in the
  empirical form given by Terman and by Jordan and Balmain; ground constants from the
  ITU-R P.368 curve families.
- **Limits:** vertical polarisation, antennas at the ground, homogeneous flat ground,
  distances up to `80 / f_MHz^(1/3)` km (47 km at 5 MHz, 26 km at 30 MHz). Beyond that
  the function returns `None` and no ground wave is offered, so there is a visible
  edge on a map at that range. Off unless `HfLink::ground` is set.
- **Checked:** one hand value (5 MHz, average land, 20 km: 37.4 dB below free space)
  and orderings (sea better than land, loss rising with frequency and distance). **Not
  checked against GRWAVE / P.368 curves.**

## 8. Outputs

`HfLink::predict` (one receiver, one time), `predict_at` (another frequency),
`coverage_grid` (rows south to north, row-major: SNR, open, usable), `luf_hz`, and
`muf_luf_curve` (any step; 24 h hourly is `3600, 25`). The LUF is the lowest frequency
in 100 kHz steps from 2 MHz that is open and meets the required SNR, so it depends on
power, antennas, bandwidth and noise. `Reliability` is a class from the median SNR
margin (closed / poor / marginal below 10 dB / good), not a percentage.

## 9. How this differs from VOACAP and ITU-R P.533

| Topic | VOACAP / P.533 | This crate |
|---|---|---|
| foF2, M(3000)F2 | CCIR/URSI numerical coefficient maps by month, hour, sunspot number, in magnetic coordinates | coarse parametric formula, geographic latitude, or a caller-supplied value; fixed mirror height |
| foE | P.1239 / own E model | P.1239 formula, simplified at night |
| F1 layer, sporadic E | modelled | not modelled |
| Electron density profile and ray path | VOACAP builds a profile and finds virtual heights per frequency (quasi-parabolic layers); P.533 uses mirror heights from maps | one mirror height per layer |
| Modes | several E and F2 modes, mixed modes, all summed or ranked | lowest hop count E and F2 only, best one chosen |
| Control points | defined sets (path ends minus 1000/2000 km, midpoint) | middle of each hop |
| Long paths | P.533 blends ray-path (to 7000 km) and an empirical long-path method (beyond 9000 km); VOACAP has a long-path method | equal hops at any length; unreliable beyond about 7000 km |
| Absorption | P.533 procedure with maps of gyrofrequency and absorption factors; VOACAP's IONCAP loss model with E-layer deviative terms | Lucas and Haydon closed form, fixed gyrofrequency |
| Auroral and high-latitude loss | excess system loss tables | none |
| Above-MUF loss | modelled | P.533 form, constants not re-verified |
| Antennas | pattern files, gain at the take-off angle of each mode | one fixed gain per end |
| Noise | P.372 maps for atmospheric noise, man-made, galactic, with deciles | P.372 man-made and galactic formulas; rough atmospheric formula; medians only |
| Day-to-day variability | MUF distribution (FOT, HPF), signal and noise deciles | none |
| Outputs | REL, SNRxx, MUFday, service probability, required power gain | median SNR, open/closed, a class |
| Validation | decades of comparison with measured circuits | unit tests on geometry, formulas and trends only |

In short: with a measured foF2 the MUF and skip-zone geometry here are sound to first
order; the SNR can be off by 10 to 20 dB, and the built-in foF2 can misplace band
openings by hours.

## 10. Plugging in a full model later

A Rust port of VOACAP exists as the crate `hfcast` (Apache-2.0; new and
single-author at the time of writing, so it needs review before adoption). It is not
a dependency of this crate. `Prediction`, `CoverageGrid` and `MufLufPoint` are plain
data, so a second engine can fill the same structures behind the same `HfLink` inputs
(for example as a cargo feature or a trait implemented by both engines) without
changes to callers. VOACAP itself may be run as a separate process to check numbers.
