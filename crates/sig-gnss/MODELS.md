# sig-gnss models

Receiver-side only. Nothing in this crate produces samples, IQ or a waveform; interference
is a received power number that lowers the modelled C/N0.

| Model | Source | Validity | Simplifications | Checked against | Tolerance reached |
|---|---|---|---|---|---|
| WGS-84 geodetic/ECEF, az/el (`geo`) | WGS-84 constants (NIMA TR8350.2) | Surface to GNSS altitude | Altitude treated as ellipsoidal height; no refraction | Equator point (a,0,0), pole (0,0,b = 6 356 752.314 m), round trips | 1 mm, 1e-9 deg |
| Nominal GPS constellation (`constellation`) | GPS SPS Performance Standard, 4th ed. 2008, Table 3.2-1 (24 baseline slots, epoch 1993-07-01 00:00Z, GHA 18h36m14.4s), a = 26 559.7 km, i = 55 deg | Representative geometry at any date | Circular two-body orbits, no J2, no eccentricity, no real almanac; 24 slots (the real constellation has about 31), so counts and DOP are slightly pessimistic; leap seconds ignored | Period 43 078 s vs published half sidereal day 43 082 s; ground-track repeat after one sidereal day | 5 s; < 50 km (0.1 deg of orbit) |
| Visibility, terrain mask (`visibility`) | Geometry | Terrain within `max_distance_m` | Straight rays over a 6371 km sphere; no refraction, no diffraction (blocked = lost) | Hand-computed horizon of a 1000 m ridge at 10 km: 5.655 deg; visible count over 24 h at five mid-latitude sites, 5 deg mask | 0.05 deg; counts 5 to 12 (commonly quoted 6 to 12; the 24-slot design dips to 5 briefly) |
| DOP (`dop`) | Kaplan & Hegarty, *Understanding GPS*, 2nd ed., 7.3.1 | 4 or more satellites, one constellation | Equal weights | One zenith + three horizon satellites: HDOP = VDOP = 1.1547, TDOP = 0.5774, PDOP = 1.633, GDOP = sqrt(3) = 1.732 (hand derivation; the textbook optimum for four satellites); PDOP <= 6 in 100 % of 1440 samples (SPS PS requires >= 98 %) | 1e-6 |
| C/N0 budget (`cn0`) | IS-GPS-200 section 3.3.1.6: L1 C/A minimum -158.5 dBW (= -128.5 dBm) into a 3 dBi linear antenna, i.e. 0 dBic RHCP | L1 C/A, open sky | Patch gain is linear in sin(elevation) between a horizon and zenith value; satellite excess power is a 2 dB half-sine (shape of IS-GPS-200 Fig. 6-1); no multipath, foliage, ionosphere or troposphere loss | Hand budget: N0 = -174.3 dBm/Hz, zenith C/N0 = 47.8 dB-Hz; 44 to 50 dB-Hz for 30 to 90 deg | 0.1 dB |
| Effective C/N0 under interference (`interference`) | Betz, "Effect of Narrowband Interference on GPS Code Tracking Accuracy", ION NTM 2000 (spectral separation coefficient); Kaplan & Hegarty 2nd ed. 6.2.2: (C/N0)eff = 1/(1/(C/N0) + (J/S)/(Q Rc)) | BPSK-R(1) C/A code, interference well inside the front-end bandwidth | Infinite front-end bandwidth; smooth sinc^2 code spectrum (the real C/A code has 1 kHz spectral lines, so a CW tone landing on a strong line can be several dB worse); same received interference power on every channel; no AGC/ADC saturation; no adaptive antenna | Q = 1 (centred narrowband), 1.5 (matched), 2.215 for flat noise over 2.046 MHz (main-lobe power fraction 0.9028; the book rounds to 2). Hand-evaluated example from the equation: 45 dB-Hz, J/S 30 dB, Q 2 gives 32.84 dB-Hz; tolerable J/S for a 28 dB-Hz threshold = 35.02 dB | 0.01 dB |
| Tracking loss (`TrackingConfig`) | 28 dB-Hz default, the figure used in Kaplan & Hegarty's J/S examples | Unaided consumer loops | One hard threshold; real loops lose lock gradually and reacquire with hysteresis | Sweep test: satellites drop weakest first, DOP never improves | n/a |
| `jamming_indicator`, `noise_per_ms` | Field names from PX4 `SensorGps.msg` (u-blox MON-HW `jamInd`, `noisePerMS`) | Relative indication only | **Our own mapping**: `jamming_indicator = clamp(10 x mean C/N0 drop in dB, 0, 255)`; `noise_per_ms = 100 x 10^(drop/20)`. u-blox does not publish its algorithm, so absolute values will not match a real receiver | Mapping unit test | exact |

## Honest notes

- The slot table was typed from the SPS Performance Standard table as I know it and was
  not re-read from the PDF during this work (the document host was not reachable). The
  checks above (six planes 60 deg apart, period, repeat, visible counts, PDOP availability)
  confirm it behaves like the baseline constellation; a wrong digit in one slot would not
  be caught by them.
- The Kaplan & Hegarty numeric check is a hand evaluation of the book's equation, not a
  number copied from a page of the book (no copy available offline).
- Real-almanac/TLE propagation (via `sgp4`) is not implemented in this crate.
