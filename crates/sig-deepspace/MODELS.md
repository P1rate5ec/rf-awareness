# sig-deepspace models

Receiver-side numbers only (positions, delays, visibility, supportable data rate).

| Model | Source | Validity | Simplifications | Checked against | Tolerance reached |
|---|---|---|---|---|---|
| Planet positions (`position_m`) | VSOP87A, Bretagnon & Francou 1988, full series through the `vsop87` crate (MIT/Apache-2.0): heliocentric ecliptic rectangular, equinox J2000 | Years 0 to 4000 for the inner planets at about 1 arcsecond; a few arcseconds for the outer planets | Julian date in UTC is passed where TDB is meant (69 s; under 2500 km of planet motion); planet centre, not system barycentre, for Earth; VSOP87's dynamical ecliptic differs from the ICRF-based ecliptic by under 0.1 arcsecond | NASA/JPL published Mars close approaches: 2003-08-27 09:51 UTC 55 758 006 km (ours 55 758 007 km, minimum at the published minute); 2018-07-31 57.59 Gm (ours 57.5896); 2020-10-06 62.07 Gm (ours 62.0705). Earth perihelion 2020-01-05 0.9832436 AU (USNO). Mars solar conjunctions 2021-10-08 and 2023-11-18 (SEP 0.66 and 0.14 deg) | 2e-8 relative on the exact figure; within rounding on the others; 2e-6 AU |
| Moon (`Body::Moon`) | *Astronomical Almanac* low-precision geocentric series | Decades around 2000 | About 0.3 deg in longitude, 0.2 % in distance (some 2000 km in position); ecliptic of date used as J2000 | Distance stays within 357 378 to 406 018 km over a year, mean 385 358 km (known extremes 356 400 to 406 700 km, mean 385 000 km) | range check only |
| Light time (`light_time_s`, `received_light_time_s`) | distance / c; iterated for emission time | | No relativistic (Shapiro) delay, under 0.3 ms | 2003 approach: 185.99 s; Mars range over 2000 to 2036: 3.10 to 22.25 min (published "about 3 to 22 minutes") | 0.05 s |
| Site direction on Earth (`Endpoint::Surface`) | Earth rotation angle (IERS Conventions 2010 eq. 5.15) with the precessing pole of the IAU WGCCRE 2009 report | 1950 to 2100 | Spherical Earth of mean radius, geodetic latitude used as geocentric (up to 0.19 deg), UT1 = UTC, no nutation or polar motion | Sun at zenith at the sub-solar point of 2024-03-20 12:00 UTC (89.98 deg); Sun on the horizon at the pole at equinox; solstice noon elevation at Goldstone 78.0 deg | 0.1 to 0.3 deg |
| Site direction on Mars | IAU WGCCRE 2009 (Archinal et al. 2011): pole and W = 176.630 + 350.89198226 d | | Spherical Mars, planetocentric coordinates, no periodic terms | Sidereal rotation 24.6229 h (NSSDC): site returns within 2 km | 2 km |
| Occultation by the body, elevation (`elevation_deg`) | Geometry | Surface sites on Earth and Mars | Smooth sphere, no terrain, no atmosphere/refraction; a `Center` endpoint (orbiter) is never occulted by its planet: **orbits are not modelled** | Opposite-side site sees the Sun below -85 deg | n/a |
| Solar conjunction (`sun_separation_deg`) | Sun-Earth-probe angle against a threshold | | Hard threshold (default suggestion 3 deg at X band); real links degrade gradually with solar activity | NASA conjunction moratoria of October 2021 and November 2023 (SEP < 3 deg on the stated boundary dates) | n/a |
| Contact windows (`contact_windows`) | Station elevation mask + SEP limit + remote-site elevation at emission time | | Edges accurate to one step; three sites from DSN 810-005 module 301, rounded; antenna scheduling, keyholes and horizon masks not modelled | Three days in January 2027: each site sees Mars 9 to 11.5 h a day, union coverage 100 %; a Mars lander gets 58 % of the orbiter-style time; no windows at conjunction | n/a |
| Link budget (`deep_space_link`) | DSN 810-005 design-control-table form: EIRP, space loss, G, T, Pt/N0, rate at required Eb/N0 | S, X, Ka | Gains from diameter and efficiency (no surface-error or elevation dependence); one lumped loss; system temperature is an input; no weather statistics | MRO-class X-band downlink (DESCANSO Article 12, Taylor, Lee & Shambayati 2006): 100 W, 3 m HGA 46.7 dBi, 34 m BWG 68.2 dBi, published about 500 kbit/s at maximum range 2.67 AU. Ours: gains 46.7 / 68.2 dBi, space loss 283.0 dB, Pt/N0 63.7 dB-Hz, 931 kbit/s with turbo 1/2, 2 dB losses, 3 dB margin, 30 K | +2.7 dB versus the published rate |
| Code thresholds (`CODES`) | CCSDS 130.1-G-3 performance curves; DSN 810-005 module 208; Q-function for uncoded BPSK | Ideal receiver | Rounded to about 0.2 dB; no receiver (radio) loss | not independently re-derived | about 0.2 dB |

## Honest notes

- JPL Horizons could not be queried from the build environment (host not allowed), so the
  distance checks use NASA's published close-approach figures, which JPL computes from
  the same ephemerides. The 2003 figure is exact to the kilometre; the 2018 and 2020
  figures are published rounded to four digits.
- The MRO figures and the code thresholds are quoted from memory of the cited documents;
  they were not re-read during this work. Treat the 2.7 dB agreement as a plausibility
  check of the budget arithmetic, not as a calibration.
- Not done: spacecraft trajectories and orbiters' own orbits, Moon surface sites,
  uplink budgets with DSN transmitter tables, Ka-band weather statistics.
