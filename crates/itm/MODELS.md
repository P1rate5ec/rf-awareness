# Models in `itm-ntia`

One model: the NTIA/ITS Irregular Terrain Model (ITM, "Longley-Rice"), ported from the
NTIA C++ reference.

## Source

- Code ported: `NTIA/itm` on GitHub, branch `master`, retrieved 2026-12-18 from
  `raw.githubusercontent.com`. The example outputs in that repository are stamped
  `itm.dll Version v1.4`. NTIA states that v1.3 of the C++ is functionally identical
  to version 1.2.2 of the FORTRAN.
- Underlying references (as cited in the NTIA README and source comments):
  - G.A. Hufford, A.G. Longley, W.A. Kissick, *A Guide to the Use of the ITS Irregular
    Terrain Model in the Area Prediction Mode*, NTIA Report TR-82-100, 1982.
  - G.A. Hufford, *The ITS Irregular Terrain Model, version 1.2.2: The Algorithm*.
  - A.G. Longley, P.L. Rice, *Prediction of Tropospheric Radio Transmission Loss Over
    Irregular Terrain: A Computer Method*, ESSA Tech. Report ERL 79-ITS 67, 1968.
  - P.L. Rice et al., *Transmission Loss Predictions for Tropospheric Communication
    Circuits*, NBS Technical Note 101, 1967.
  - L.E. Vogler, *Calculation of Groundwave Attenuation in the Far Diffraction
    Region*, 1964 (smooth-earth diffraction).

## Licence of the source

Not copyrighted in the United States (17 U.S.C. 105, work of US government
employees), with a royalty-free worldwide grant elsewhere. The licence allows
derivative works and their distribution, including in proprietary products. It asks
for two things, both done in `NOTICE`: a notice that the software was changed, with
the date and nature of the change, and an acknowledgment that NTIA created it. The
licence also says the software "is not intended to be used in any situation where a
failure could cause risk of injury or damage to property". Exact terms, quoted from
`LICENSE.md` of the repository:

> This software was developed by employees of the National Telecommunications and
> Information Administration (NTIA), an agency of the Federal Government and is
> provided to you as a public service. Pursuant to Title 17 United States Code Section
> 105, works of NTIA employees are not subject to copyright protection within the
> United States.
>
> The software is provided by NTIA "AS IS." NTIA MAKES NO WARRANTY OF ANY KIND,
> EXPRESS, IMPLIED OR STATUTORY, INCLUDING, WITHOUT LIMITATION, THE IMPLIED WARRANTY
> OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE, NON-INFRINGEMENT AND DATA
> ACCURACY. NTIA does not warrant or make any representations regarding the use of the
> software or the results thereof, including but not limited to the correctness,
> accuracy, reliability or usefulness of the software.
>
> To the extent that NTIA holds rights in countries other than the United States, you
> are hereby granted the non-exclusive irrevocable and unconditional right to print,
> publish, prepare derivative works and distribute the NTIA software, in any medium,
> or authorize others to do so on your behalf, on a royalty-free basis throughout the
> World.
>
> You may improve, modify, and create derivative works of the software or any portion
> of the software, and you may copy and distribute such modifications or works.
> Modified works should carry a notice stating that you changed the software and
> should note the date and nature of any such change.
>
> You are solely responsible for determining the appropriateness of using and
> distributing the software and you assume all risks associated with its use,
> including but not limited to the risks and costs of program errors, compliance with
> applicable laws, damage to or loss of data, programs or equipment, and the
> unavailability or interruption of operation. This software is not intended to be
> used in any situation where a failure could cause risk of injury or damage to
> property.
>
> Please provide appropriate acknowledgments of NTIA's creation of the software in any
> copies or derivative works of this software.

(The byte-exact text, with the original typographic quotes, is in `NOTICE`.)

## What the model computes

Basic transmission loss in dB (positive) between two terminals, as free-space loss
plus an attenuation that depends on distance, terminal heights, terrain, ground
constants, surface refractivity and climate, at a chosen quantile of time, location and
situation variability.

- **Point-to-point mode** (`p2p`, `reference::itm_p2p_*`): takes an equally spaced
  terrain elevation profile. From it the model derives the horizon angles and
  distances, the effective terminal heights and the terrain irregularity delta-h.
- **Area mode** (`area`, `reference::itm_area_*`): no profile; terrain is described by
  delta-h and a siting criterion per terminal.

The reference attenuation comes from one of three regions, reported as the mode of
propagation: line of sight (two-ray plus extended diffraction), diffraction (blend of
double knife-edge and Vogler smooth-earth) and troposcatter.

## Validity range (enforced by the reference's checks, kept in the port)

| Input | Hard limits (error) | Warning outside |
|---|---|---|
| Frequency | 20 MHz to 20 GHz | 40 MHz to 10 GHz |
| Terminal heights | 0.5 m to 3000 m | 1 m to 1000 m |
| Surface refractivity N0 | 250 to 400 N-units | computed Ns below 250 |
| Path distance | greater than 0 | under 1 km, over 1000 km, over 2000 km |
| Percentages | strictly between 0 and 100 | beyond about 0.1 % / 99.9 % (z over 3.10) |
| Horizon angles | none | magnitude over 200 mrad |

Things to know when using the numbers:

- ITM is a semi-empirical model for irregular terrain. It has no clutter (buildings,
  vegetation) term: add clutter loss separately.
- It is a statistical model. Even with a real profile, point-to-point mode uses the
  profile only through five derived parameters (two horizons, two effective heights,
  delta-h). It is not a ray tracer and does not resolve individual obstacles beyond
  the two horizons.
- The "mode of propagation" is decided by comparing the path length with the
  smooth-earth horizon distance of the effective heights, not by geometric
  obstruction. A path blocked by a hill can still report "line of sight" while its
  loss is taken from the diffraction-dominated blend. (Seen in `tests/api.rs`,
  `physical_sanity`: a 400 m hill on a 20 km path raises the loss by 35 dB and the mode
  stays line of sight.)
- It does not model ducting, ionospheric propagation, rain or gas attenuation. Below
  about 20 MHz and for skywave use the HF crate; above 10 GHz add gas and rain terms.
- Deterministic: no random numbers, no clock, no I/O.

## Simplifications and differences from the reference

The numerical algorithm is not simplified. Differences:

1. Out-of-range array reads (undefined behaviour in C++) yield NaN, and a malformed
   profile or a non-finite result returns `ItmError::InvalidProfile`, which is not an
   NTIA code. A profile needs at least two points, a finite positive spacing and finite
   elevations.
2. NaN inputs fail the range checks with the corresponding NTIA error code. In C++ a
   NaN passes the checks and produces a NaN loss.
3. `std::nth_element` in `ComputeDeltaH` is replaced by a full descending sort (same
   order statistics).
4. `pow(x, 2)` is `x * x` (`powi(2)`). Results can differ from a C++ build in the last
   bits of a double, far below the 0.1 dB tolerance.
5. Not ported: DLL exports, the C#/.NET wrapper, the command-line driver.
6. On an error the C++ leaves the warning flags set so far in its output parameter; the
   port returns only the error.

## Validation

Every example input and output that NTIA ships in the repository is committed
unmodified under `tests/fixtures/` (116 KB, no subsampling) and run by
`tests/vectors.rs`. NTIA notes: "A select set of example inputs and outputs are
provided for testing purposes. This is not a comprehensive validation test set." No
separate `NTIA/itm-test-data` repository could be checked (GitHub access from the build
environment was limited to raw file downloads of known paths).

| Fixture | Cases | Pass | Worst difference | Precision of the fixture |
|---|---|---|---|---|
| `p2p.csv` + `pfls.csv` (P2P, TLS, 230 MHz to 8.8 GHz, 5 profiles, mdvar 12) | 5 | 5 | 0.0048 dB | 0.01 dB |
| `area.csv` (area, TLS, all four modes of variability) | 5 | 5 | 0.048 dB | 0.1 dB |
| `cmd_examples/o_p2ptls.txt`, `o_p2pcr.txt` | 2 | 2 | within print rounding | 0.1 dB |
| `cmd_examples/o_p2pcr_tbl.txt` (3 reliabilities x 3 confidences) | 9 | 9 | 0.049 dB | 0.1 dB |
| `cmd_examples/o_areatls.txt`, `o_areacr.txt` | 2 | 2 | within print rounding | 0.1 dB |
| `cmd_examples/o_areacr_tbl.txt` (10 km to 1000 km x 3 confidences) | 57 | 57 | 0.050 dB | 0.1 dB |

Total: 80 loss values, 80 pass at the required 0.1 dB tolerance. Every difference is at
or below half of the last digit printed in the fixture, so the port agrees with the
reference to the precision NTIA published. The area table covers all three propagation
modes (3 line-of-sight, 6 diffraction and 48 troposcatter values).

For the six command-line examples the tests also compare, to the printed precision: the
warning flags (all `0x0000`), the return code, free-space loss, path distance, both
horizon angles and distances, both effective heights, Ns, delta-h, the reference
attenuation and the mode of propagation.

Limits of this validation, stated plainly:

- The NTIA vectors contain no case with a warning or an error. Warning flags and error
  codes are tested in `tests/api.rs` against the conditions and values in NTIA's
  `ERRORS_AND_WARNINGS.md` and source, not against reference outputs. Covered there:
  19 of the 22 error codes and 8 of the 15 warning flags. Not exercised by a test:
  errors 1013, 1016 and 1022 (not reachable, or hard to reach, with inputs that pass
  the range checks), and the warnings for a path shorter than the height-difference
  limit (0x0020), large horizon angles and unusual horizon distances.
- Only one point-to-point vector set (5 profiles) plus one short profile exists, and
  the P2P vectors do not state which propagation mode they exercise.
- The reference C++ was not compiled and run side by side; a differential test against
  a build of the C++ over random inputs would be the next step for stronger assurance.

Other checks in `tests/api.rs`: a seeded sweep of 3000 random profiles and parameter
sets (no panic, finite results, identical output on a second run), the CR to TLS
mapping, and the order of input checks.
