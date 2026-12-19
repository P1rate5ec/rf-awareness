# sig-sat models

Receiver-side only: geometry, delay, C/N0, Es/N0, fade and MODCOD selection. No waveform.

| Model | Source | Validity | Simplifications | Checked against | Tolerance reached |
|---|---|---|---|---|---|
| GEO look angles, slant range, delay (`geo_look`) | WGS-84 ellipsoid geometry, GEO radius 42 164.17 km | Any site | Perfectly geostationary satellite (no inclination or station-keeping box); geometric elevation, no refraction | D. Roddy, *Satellite Communications*, Example 3.2 (35 N 100 W to 90 W): Az 162.9 deg, El 48.0 deg, d 37 215 km (book uses a spherical Earth); independent spherical formulas in `geo_look_spherical`; sub-satellite range 35 786.03 km; horizon at 81.3 deg | Az 0.15 deg, El 0.3 deg, range 30 km (sphere vs ellipsoid) |
| LEO passes (`LeoSat`) | SGP4 via the `sgp4` crate (MIT), TEME rotated to Earth-fixed by GMST | Within a few days of the TLE epoch | No polar motion or equation of equinoxes (tens of metres); 20 s stepping can miss a pass that peaks less than about 0.1 deg above the mask | ISS element set of 2008-09-20: orbit radius 6700 to 6750 km, latitude within inclination, 5 passes/day above 10 deg at 43.65 N, each under 7 min, pass edges on the mask | edges 0.01 deg |
| Free-space loss, dish gain, G/T, C/N0, Es/N0 (`budget`) | Standard link equation: C/N0 = EIRP - FSPL - L + G/T - k | Far field | Noise bandwidth = symbol rate, so C/N = Es/N0; uplink noise, intermodulation and adjacent-satellite interference not modelled | 12 GHz over 38 000 km = 205.63 dB; 1 m dish at 60 % and 12 GHz = 39.77 dBi; NF 0.7 dB = 50.7 K (hand calculations) | 0.02 dB |
| Rain noise (`rain_noise_temp_k`) | ITU-R P.618 section 3: T = 275 (1 - 10^(-A/10)) K | | Medium temperature fixed at 275 K | Hand value | 0.1 K |
| Gaseous loss (`gas_loss_simple_db`) | Order-of-magnitude zenith values read from ITU-R P.676 curves, cosecant scaling | 1 to 40 GHz, elevation >= 5 deg, temperate sea-level site | **Coarse table**, not P.676 line-by-line; fixed humidity | none beyond the hand value | n/a |
| Rain specific attenuation (`p838_coefficients`) | ITU-R P.838-3, equations 1 to 5 with the full coefficient tables | 1 to 1000 GHz | none | The Recommendation's own Table 5 at 4, 12, 20 and 30 GHz (kH, alphaH, kV, alphaV); coefficient tables also compared with the independent `itu-rs` 1.2.2 source | 0.1 % on k, 1e-4 on alpha |
| Slant-path rain attenuation (`rain_attenuation_db`) | ITU-R P.618-13 section 2.2.1.1 steps 1 to 10 | Up to 55 GHz, elevation 5 to 90 deg, p from 0.001 to 5 % | Rain rate R0.01 and rain height are **inputs**; the fallbacks are the old P.837-1 rain-zone table (`RainZone`) and the P.839-2 latitude formula (`rain_height_simple_m`) rather than the current digital maps; no scintillation, cloud or melting-layer terms; no low-elevation (< 5 deg) branch | Formula-by-formula comparison with the `itu-rs` 1.2.2 implementation (a port of ITU-Rpy); scaling law reproduced exactly; plausibility: 12 GHz, 30 deg, 42 mm/h gives A0.01 = 8.6 dB, A0.1 = 2.8 dB. **Not** checked against the ITU-R validation spreadsheet (no access) | n/a |
| DVB-S2 MODCODs (`dvbs2`) | ETSI EN 302 307-1 Table 13: ideal Es/N0 at PER 1e-7 (AWGN, normal FECFRAME) and spectral efficiency, 28 MODCODs | AWGN, ideal demodulator | Add your own implementation margin; short frames not tabulated; pilots handled by the frame-length ratio | Efficiency of QPSK 3/5 from first principles (38 608 / 32 490 = 1.188304); monotonic thresholds; spot values | 1e-6 |
| Block delivery (`datalayer`) | Our own simple model | | Ideal erasure code: an outage only adds its own duration; mean time = clear time / availability; Bitcoin Satellite / FIBRE (UDP multicast with FEC) is described, not reimplemented | Hand arithmetic | exact |

## Parameter file `params/blockstream_satellite.toml` (as of 2026-12-18)

Read the same day from the Blockstream/satellite repository via raw.githubusercontent.com:
beams, bands, polarisations and downlink frequencies (`doc/frequency.md`); symbol rate
1 Mbaud, roll-off 0.2, pilots on, normal frames, dish options 45 cm to 2.4 m
(`blocksatcli/defs.py`); default MODCOD QPSK 3/5 (`blocksatcli/sdr.py`); minimum SNR
2.23 dB and recommended 8 dB clear-sky SNR (`doc/antenna-pointing.md`); bit rate "around
1.09 Mbps" (`doc/bitcoin.md`).

Marked **unverified** in the file: orbital longitudes (from general public operator data),
region wording, the per-region recommended dish size, whether QPSK 3/5 is the only
stream, and above all `assumed_carrier_eirp_dbm`, which the operator does not publish.

## Budget comparison with Blockstream's documentation

Galaxy 18 received in Toronto (az 234.1, el 23.6 deg, 39 194 km) with the smallest
offered dish (45 cm, 60 % efficiency, 0.7 dB LNB, 40 K antenna noise, 0.8 dB pointing and
other losses) and an **assumed** carrier EIRP of 34 dBW: FSPL 205.9 dB, G/T 13.3 dB/K,
C/N0 69.0 dB-Hz, Es/N0 9.0 dB. Blockstream recommends 8 dB or more in clear sky (minimum
2.23 dB): agreement within 1 dB, margin 6.8 dB over the minimum. Because the EIRP is
assumed (34 dBW = a bandwidth-proportional 1.2 MHz share of a 52 dBW / 36 MHz
transponder with 3 dB back-off), this shows the model, the dish size and the stated SNR
are consistent; it does not verify the EIRP. BBFRAME bit rate for QPSK 3/5 with pilots at
1 Mbaud is 1.160 Mbit/s versus the stated 1.09 Mbit/s (7 % apart: MPEG-TS and MPE
encapsulation, not modelled).

Rain at the same site (P.618, old zone K 42 mm/h, 0.1 % of the year): 3.35 dB of fade,
system temperature 91 K to 238 K, Es/N0 1.4 dB. Under the assumed EIRP the 45 cm dish
drops below the 2.23 dB minimum for that 0.1 %, while a 60 cm dish holds. This is a model
result, not a statement by Blockstream.

## Honest notes

- Roddy's example values are quoted from memory of the textbook and reproduced by hand in
  the test comment; the book was not open during this work.
- `itu-rs` was inspected but not linked: its maps need a separately downloaded data set,
  which conflicts with the offline rule. The self-contained P.838/P.618 code is the only
  implementation; a trait wrapper for `itu-rs` is not provided.

## Rain result for the Blockstream example

Same site (P.618, old zone K 42 mm/h, 0.1 % of the year): 3.35 dB of fade, system
temperature 91 K rising to 238 K, Es/N0 1.4 dB. Under the assumed EIRP the 45 cm dish
drops below the 2.23 dB minimum for that 0.1 %, while a 60 cm dish holds. This is a
result of our model, not a statement by Blockstream.
