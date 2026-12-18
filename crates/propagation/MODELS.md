# propagation: models, validity and checks

Every model returns the **median basic transmission loss between isotropic antennas** in
dB (`PathResult::loss_db`, always the sum of `components`). Antenna gains are not
included; `LinkBudgetInput::for_path` applies them. `time_pct` and `location_pct` are
carried in `PathInput` for models in other crates (ITM) and are ignored here. Outside a
model's validity range the model still answers and adds a note to `PathResult::notes`;
only non-physical inputs (zero distance, non-positive frequency, antenna on or below the
ground where the formula needs a height) are errors. Nothing here transmits or generates
waveforms.

Tests are in `tests/models.rs` and `src/units.rs`. "Hand value" means the arithmetic was
worked step by step from the standard's formula and is written out in the test comment;
it guards against coding slips, not against a mis-transcribed constant.

## Free space (`FreeSpace`, `free_space_loss_db`)

- Source: Friis; ITU-R P.525. `20·log10(4πdf/c)` over the slant (3D) distance.
- Validity: far field, unobstructed. Ignores terrain (but `los` reports terrain clearance
  when a profile is attached, with a note if blocked).
- Checked: 92.45 dB (1 km, 1 GHz), 100.05 dB (1 km, 2.4 GHz), 112.45 dB (100 km, 100 MHz),
  205.1 dB (35 786 km, 12 GHz). Tolerance reached 0.01 dB (0.05 for the last).

## Log-distance (`LogDistance`)

- Source: standard empirical law (Rappaport, *Wireless Communications*, section 4.9):
  `PL(d0) + 10·n·log10(d/d0) + X`. `PL(d0)` defaults to free space at `d0` = 1 m.
- Shadowing: optional zero-mean normal in dB with the given sigma, drawn from SplitMix64 +
  Box-Muller seeded by the caller's seed mixed with the endpoints and frequency, so one
  link always gets the same draw. Simplification: draws for nearby links are independent
  (no spatial correlation distance).
- Validity: only as good as the exponent and sigma supplied.
- Checked: slope exactly `10n` dB per decade; `n = 2` equals free space; 4000 draws give
  mean within 0.5 dB of 0 and standard deviation within 0.4 dB of 8.

## Two-ray ground reflection (`TwoRay`)

- Source: Rappaport section 4.6. `Exact`: coherent sum of the direct ray and one ground
  ray with a real reflection coefficient (default −1). `Asymptotic`: free space up to the
  crossover `4π·ht·hr/λ`, then `40·log10(d) − 20·log10(ht·hr)`.
- Simplifications: flat, smooth ground; no earth curvature; coefficient does not vary
  with angle or polarisation; nulls capped at 40 dB below free space. The asymptotic
  variant has a step of up to about 2 dB at the crossover. Any attached profile is ignored.
- Validity: 30 MHz to 30 GHz, below the radio horizon.
- Checked: exact mode converges to the fourth-power law (within 0.1 dB at 20 and 50
  crossover distances); 12.04 dB per doubling; peaks reach −6 dB relative to free space.

## Terrain diffraction (`TerrainDiffraction`, `knife_edge_loss_db`, `bullington_loss_db`)

- Source: Recommendation ITU-R P.526-15.
  - `J(v)`: equation (31), `6.9 + 20·log10(sqrt((v−0.1)² + 1) + v − 0.1)` for `v > −0.78`, else 0.
  - `SingleKnifeEdge`: section 4.1 applied to the profile sample with the largest `v`.
  - `Bullington` (default, the multiple-edge method chosen): section 4.5.1, equations
    (60) to (70), including the `(1 − exp(−Luc/6))·(10 + 0.02·d[km])` term.
- Earth curvature: effective earth radius `k·R` (default `k = 4/3`), added as bulge.
- Simplifications: this is the Bullington **part** of the delta-Bullington method only;
  the spherical-earth correction (sections 4.5.2 to 4.5.4) is not applied, so loss over
  very smooth long paths (sea) is under-estimated compared with full P.526. No rounded
  obstacles, no clutter, no troposcatter or ducting, no time variability. Deygout is not
  implemented. Total loss = free space + diffraction.
- Validity: 30 MHz to 100 GHz, profile with at least 3 samples, 10 m to 1000 km.
- Checked:
  - `J(0)` = 6.02 dB (published 6.0 dB); `J(v)` = 0 at and below −0.78.
  - Against the exact Fresnel-integral expression (P.526 equations 27 to 30), integrated
    numerically in the test: within 0.15 dB for `v` = 0 to 8, within 0.6 dB for −0.7 to −0.25.
  - Rappaport Example 4.7 (λ = 1/3 m, 1 km + 1 km): `v` = 2.74, 21.7 dB. Reached 0.1 dB,
    both from `J(v)` and through a profile with the model.
  - Bullington for one blocking edge equals `J(v)` plus the P.526 correction (hand value
    29.98 dB at 1 GHz, 60 m edge, 8 km + 12 km); two equal edges reduce to the
    horizon-ray intersection. Monotonic in hill height and in antenna height.
  - Not checked against the ITU's own P.526 validation spreadsheet or SPLAT!.

## 3GPP TR 38.901 (`Tr38901`, module `tr38901`)

- Source: 3GPP TR 38.901, section 7.4.1 Table 7.4.1-1 (path loss) and section 7.4.2
  Table 7.4.2-1 (LOS probability). RMa, UMa, UMi street canyon. `c = 3.0e8 m/s` as in the report.
- LOS state (`LosMode`): forced LOS, forced NLOS, `Expected` (probability-weighted mean of
  the two dB values, a planning average and not a physical state), `Sampled { seed }`
  (one reproducible draw per link), `Terrain` (clearance from the profile at k = 4/3).
- Validity: 0.5 to 30 GHz (RMa) or 100 GHz (UMa, UMi); 10 m to 10 km RMa LOS (5 km NLOS),
  10 m to 5 km UMa and UMi; `h_BS` 10 to 150 m RMa, 25 m UMa, 10 m UMi; `h_UT` 1 to 10 m
  RMa, 1.5 to 22.5 m UMa and UMi.
- Simplifications:
  - UMa effective environment height `h_E` is fixed at 1 m. The report draws `h_E` at
    random for `h_UT` ≥ 13 m; here the 1 m value is always used.
  - Shadow fading is not applied; the sigma is reported in the notes.
  - Only the path-loss and LOS-probability tables: no O2I, no fast fading, no optional
    UMa/UMi alternative NLOS formulas.
  - `BsEnd::Higher` (default) takes the higher antenna as base station.
- Checked (hand values, tolerance 0.01 to 0.03 dB):
  - UMa 3.5 GHz, 25 m / 1.5 m: LOS 83.14 dB and NLOS 103.04 dB at 100 m; LOS 109.41 dB at 1 km; breakpoint 560 m; P(LOS) 0.3477 at 100 m.
  - UMi 28 GHz, 10 m / 1.5 m, 50 m: LOS 97.15 dB, NLOS 113.42 dB; P(LOS) 0.2310 at 100 m.
  - RMa 0.7 GHz, 35 m / 1.5 m, 500 m: LOS 84.63 dB, NLOS 104.84 dB; breakpoint 769.69 m; P(LOS) 0.3679 at 1010 m.
  - Breakpoint: continuous (step < 0.2 dB), 40 dB per decade beyond it. Loss never
    decreases with distance or frequency; NLOS ≥ LOS; P(LOS) never increases with distance.
  - Not checked against an independent implementation (for example ns-3 or Sionna) in
    this session; the constants were transcribed from the report without the document
    open, so compare with the report before relying on them.

## 3GPP TR 36.777 aerial vehicles (`Tr36777`, module `tr36777`)

- Source: 3GPP TR 36.777, Annex B, Table B-1 (LOS probability) and Table B-2 (path loss),
  RMa-AV, UMa-AV, UMi-AV.
- Height ranges implemented (terminal height `h_UT` above ground):

  | Scenario | TR 38.901 formulas used | Annex B LOS loss and P(LOS) | Annex B NLOS loss | P(LOS) = 1 | Max 2D distance |
  |---|---|---|---|---|---|
  | RMa-AV (BS 35 m) | `h_UT` ≤ 10 m | 10 < `h_UT` ≤ 300 m | 10 < `h_UT` ≤ 40 m | above 40 m | 10 km |
  | UMa-AV (BS 25 m) | `h_UT` ≤ 22.5 m (NLOS: ≤ 10 m) | 22.5 < `h_UT` ≤ 300 m | 10 < `h_UT` ≤ 100 m | above 100 m | 4 km |
  | UMi-AV (BS 10 m) | `h_UT` ≤ 22.5 m | 22.5 < `h_UT` ≤ 300 m | 22.5 < `h_UT` ≤ 300 m | never below 300 m | 4 km |

  Above 300 m the formulas are extrapolated with a note (LOS probability is evaluated at
  300 m). Forcing NLOS above the "P(LOS) = 1" height extrapolates the NLOS formula with a note.
- Frequency: the report's evaluations used 700 MHz and 2 GHz; `validity()` states 0.5 to 6 GHz.
- Simplifications: median loss only (sigma reported in the notes); no fast-fading
  (Annex B alternatives) model; P(LOS) and loss are discontinuous at the height
  boundaries, as in the report. `BsEnd::Lower` (default) takes the lower antenna as base
  station, which is wrong when the aircraft is below the base-station height: set
  `bs` to `Tx` or `Rx` when the roles are known.
- Checked (hand values, tolerance 0.01 to 0.02 dB):
  - UMa-AV 2 GHz, `h_UT` 100 m, 1 km: LOS 100.05 dB, NLOS 117.00 dB, P(LOS) 0.8533.
  - RMa-AV 0.7 GHz: LOS 104.43 dB (`h_UT` 100 m, 5 km); NLOS 107.04 dB (`h_UT` 30 m, 2 km slant); P(LOS) 0.5880 (`h_UT` 40 m, 5 km).
  - UMi-AV 2 GHz, `h_UT` 50 m, 200 m: LOS 86.35 dB, NLOS 108.37 dB, P(LOS) 0.7359.
  - Fallback to TR 38.901 below the aerial range; P(LOS) non-decreasing with height and
    non-increasing with distance; loss non-decreasing with distance.
  - One external cross-check only: a published paper (arXiv 1910.04237) restates that
    RMa-AV LOS probability is 1 between 40 and 300 m and that the model spans 10 to 300 m.
    The numeric constants of Tables B-1 and B-2 were transcribed without the report open
    and were **not** re-checked against the 3GPP document or an independent
    implementation in this session. Treat this model as unverified until someone
    compares it with the report.

## Helpers (`units`)

- `thermal_noise_dbm` = `10·log10(kTB) + 30`; `noise_floor_dbm` adds the noise figure at
  290 K. Checked: −173.975 dBm/Hz, −113.975 dBm in 1 MHz, −117.0 dBm for 125 kHz with NF 6 dB.
- `power_sum_db`, dB/linear conversions: checked on textbook cases (two equal powers = +3.01 dB).
- `LinkBudget`: EIRP, received power, noise floor, SNR and margin against a required SNR.
  Checked by hand on one case.

## Composite (`Composite`, `ExtraLoss`, `FnLoss`)

Adds named loss terms (trait objects or closures) to any base model, in order; each term
sees the input and the result so far. A term that fails or returns a non-finite number
makes the whole evaluation fail. No physics of its own.
