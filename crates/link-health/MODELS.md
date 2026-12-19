# link-health: models

Everything here is receive-side arithmetic on logged numbers. Nothing transmits. The
scores, thresholds and rule weights are **engineering heuristics chosen by us**, not a
standard. No published reference values exist for them, so the tests check each formula
against hand-worked numbers and the classifier against synthetic streams generated
inside the tests. Nothing has been checked against real flight logs yet.

## 1. Link score (`score::link_raw_score`)

`raw = 100 * (w_lq * LQ/100 + w_snr * margin + w_del * delivery) / (w_lq + w_snr + w_del)`

- `LQ`: link quality, 0 to 100 % (share of expected packets received; ExpressLRS and
  Crossfire both report it this way).
- `margin`: SNR mapped linearly from 0 at `snr_floor_db` (0 dB) to 1 at `snr_full_db`
  (12 dB), clamped.
- `delivery`: `1 - packets_lost / packets_expected`; falls back to LQ when the log has
  no packet counters.
- Defaults: weights 0.5 / 0.3 / 0.2. A failsafe sample scores 0.
- Simplified: one SNR ramp for every radio. LoRa-based links work at negative SNR, so
  for those the SNR term is pessimistic; set `snr_floor_db`/`snr_full_db` per radio.
- Checked: hand-worked cases to 1e-9 (LQ 70 %, SNR 6 dB, 30 % loss gives 64).

## 2. GNSS score (`score::gnss_raw_score`)

Weighted sum of five terms, each 0 to 1: fix (3D 1, 2D 0.5; no fix makes the whole
score 0), satellites used (4 to 10), mean C/N0 (25 to 40 dB-Hz), HDOP (5 down to 1) and
the receiver's indicators (worse of: interference indicator 40 to 200 of 255; noise
indicator relative to the lowest value seen on that vehicle, 1x to 2x). Default weights
0.25 / 0.20 / 0.25 / 0.15 / 0.15.

- The indicator fields follow PX4 `SensorGps` (`jamming_indicator`, `noise_per_ms`),
  which mirror u-blox UBX-MON-HW (`jamInd` 0 to 255, `noisePerMS`). u-blox states that
  `jamInd` is uncalibrated and antenna-dependent, so the 40/200 ramp is a starting
  point only and needs tuning per receiver.
- Checked: hand-worked cases to 1e-9 (mid values give 62.5).

## 3. Smoothing and states (`score::smooth`, `score::next_state`)

- Exponential smoothing with a time constant: `s += (1 - exp(-dt/tau)) * (raw - s)`,
  `tau` = 3 s. Checked: after one time constant a step is 63.2 % complete (1e-9).
- States from the smoothed score: Degraded below 70, Critical below 40, Lost below 10.
  A state worsens at once and improves only when the score clears the threshold by the
  hysteresis (5 points). Failsafe forces Lost. `Engine::tick` marks a subject Lost after
  5 s without data.
- Checked: a raw score alternating between 66 and 74 crosses 70 more than 20 times
  after smoothing but changes state once.

## 4. Episodes

An episode starts at the first sample outside Good and ends at the last such sample,
once the subject has been Good for `merge_gap_s` (5 s). Episodes shorter than
`min_episode_s` (3 s) are dropped. Because of the smoothing, an episode typically starts
1 to 2 s after the true onset and ends about 3 s after the true end (the sample run's
48 s event is reported as 51 s).

## 5. Likely cause (`cause::attribute`)

An evidence scorer: every rule that fires adds a weight to one or more classes and
records a sentence. Class scores `s_i` and a fixed score for "not determined" (1.0) go
through a softmax with temperature 1.25. The best class is reported if its share is at
least 0.40 and above "not determined"; otherwise the answer is `Unknown`. Confidence is
that share, capped at 0.95 (0.75 when no node observed the band near the vehicle).

**The confidence is a relative weight of evidence, not a calibrated probability.** It
has not been fitted to data. Calibrating it needs labelled real recordings.

Quantities from the vehicle log, medians over the episode's samples outside Good:

- Implied noise level `N = RSSI - 10 log10(1 + 10^(SNR/10))`. This treats RSSI as total
  in-channel power (signal plus noise plus interference), which is how LoRa transceiver
  RSSI behaves at low SNR. If a radio reports signal-only RSSI the formula
  under-reports a noise rise by at most 3 dB at 0 dB SNR and less above; it never
  invents a rise.
- Quiet reference: 10th percentile of `N` over the 600 s before the episode. Strongest
  signal: 90th percentile of RSSI over the same window. "Before" values: medians from
  20 s to 5 s before the start.
- Distance: from `Config::ground_station`, or from the vehicle's first logged position.

| Rule | Class | Weight |
|---|---|---|
| Implied noise rose >= 3 dB | wideband +1.5k, other interference classes +0.3k, range -1.5, with k = rise/6 capped at 1.5 | |
| Noise within 2 dB of quiet level and SNR below `snr_full_db` | range or antenna | +2.0 |
| Then: RSSI >= 6 dB below the strongest seen | range or antenna | drop/10, max 1.5 |
| Then: >= 1.3x further than earlier (1.5 if 20 log10 of the ratio is within 8 dB of the RSSI drop) | range or antenna | +1.0 / +1.5 |
| Hopping link, LQ 35 to 93 % and down >= 5 points, SNR within 3 dB, no noise rise | narrowband +2.5, pulsed +1.0 | |
| LQ dips at regular intervals (>= 4 dips, spacing CV <= 0.3, LQ std >= 10) | pulsed | +1.5 |
| Nodes: sustained floor rise in the band | wideband | +2.5 |
| Then, if a bursting emitter (pulsed rule below) is also detected in the band: the rise is shared instead | wideband +1.25, pulsed +1.25 | |
| Nodes: floor rise that restarts (>= 4 reports, 70 % of them shorter than 0.7 of the gap) | pulsed | +3.5 |
| Nodes: detections reporting a burst rate >= 0.1/s with duty <= 0.7 | pulsed | +3.5 |
| Nodes: >= 5 detections whose centre keeps its direction in 70 % of steps and spans >= max(4 bandwidths, 2 MHz) | swept | +3.5 |
| Nodes: >= 3 narrow (<= 2 MHz) detections at a steady centre covering half the episode | narrowband | +3.0 |
| Nodes: noise-like wide detections that are not bursting (burst rate < 0.1/s or duty > 0.7) | wideband | +1.0 |
| Nodes: overlapping Wi-Fi channel >= 150 frames/s (only +1.0 if it was as busy before) | co-channel | +3.0 |
| Nodes: >= 3 Wi-Fi-class detections whose span covers the link's centre (any in the band for a hopping link) | co-channel | +3.0 (+1.0 if at least 2/3 as many per second in the pre-episode window) |
| Nodes: otherwise >= 3 Wi-Fi-class detections in the band | co-channel | +0.5 |
| Nodes observing the band saw nothing (no floor rise, no interferer, no busy or overlapping Wi-Fi) | range or antenna | +1.0 |
| GNSS: interference indicator >= 80 or up >= 40 | GNSS interference | +2.0 |
| GNSS: noise indicator up >= 20 % | GNSS interference | +1.0 |
| GNSS: C/N0 down >= 4 dB | GNSS interference | +0.8 |
| GNSS: floor rise in L1 at the nodes | GNSS interference | +2.5 |
| GNSS: detection inside L1 | GNSS interference | +1.5 |

Node observations count when the node is within `node_radius_m` (5 km) of the episode's
mean position. Detections flagged `hopping` or classed as drone control, drone video or
Bluetooth are left out of the interferer rules (they are most likely the link itself).
Wi-Fi channel centres follow IEEE 802.11 (channel 1 = 2412 MHz, 5 MHz spacing, channel
14 = 2484 MHz; checked in a test).

Known limits:

- From logs alone, swept, pulsed and co-channel interference cannot be told from
  wideband noise; the answer is then wideband noise at reduced confidence or `Unknown`.
  A pulsed interferer faster than the telemetry rate looks like a narrowband one (partial
  LQ loss at steady SNR). A test asserts the logs-only swept case is never called range.
- GNSS loss from sky obstruction or poor geometry has no class of its own and is reported
  as `Unknown` with a sentence saying so. `GnssDegradation` here means interference-like
  degradation.
- A sweep faster than the nodes' detection cadence aliases and is not recognised as swept.
- The floor on/off rule assumes `FloorRise.duration_ms` is the time since the rise began
  (as `rfn-sim` emits it).
- Mixed causes get one label; the runner-up is kept for that reason.
- The wire schema has no hopping flag for a link; `hopping_links` (control, telemetry) is
  an assumption per link kind.
- Timelines and context are kept in memory without a limit.

Checked (synthetic streams in `tests/scenarios.rs`, one seed each): healthy flight (no
episode), range, antenna shadowing near a quiet node, wideband, narrowband, swept,
pulsed, co-channel, GNSS interference, GNSS loss without indicators, logs-only wideband
and range. Each gets the intended class. These streams were written together with the
rules, so this shows the rules do what they say, not that they are right about real
interference.

Change of 2026-12-19 (overlapping Wi-Fi detections, bursting detections no longer count
as stationary wide noise, floor rise shared with a detected bursting emitter). Measured
on the 15-minute platform demo (`mod-rf` test `link_health_demo_runs_end_to_end`, seed
2027, default `Config`): accuracy while truly degraded 0.449 -> 0.667, overall 0.929 ->
0.953; the range-only control case is unchanged in kind (0.979 overall, 0.972 degraded).
Co-channel (5.8 GHz, where there are no Wi-Fi channel counters) went from "not
determined" to co-channel, and the 50 Hz pulsed source from wideband to pulsed. Still
wrong there: the 3 MHz narrowband source is wider than `narrow_bw_hz` (2 MHz) and is
called wideband; the swept source aliases in the simulator's 1 s detection reports into
a steady 1 MHz signal and is called narrowband; and 70 s of swept truth fall where the
link loses more than 2 % of packets (the truth threshold) but its score stays Good. These
rules were changed after looking at that demo, so the demo number is not an independent
test; the new cases in `tests/scenarios.rs` only show the rules do what they say.

## 6. Evaluation (`eval::evaluate`)

Time-weighted confusion matrix: each verdict holds until the subject's next sample (at
most 5 s), truth is step-wise, time before a subject's first truth point is skipped.
Precision, recall and accuracy follow from the matrix. Checked against a hand-worked
40 s example (accuracy 33/40, wideband recall 13/20) to 1e-9.

## 7. Distance (`geo::distance_m`)

Haversine on a sphere of radius 6 371 008.8 m (IUGG mean radius). Error against the
WGS-84 ellipsoid is up to about 0.5 %, which is irrelevant for a distance trend.
Checked: one degree of latitude = 111 195 m (2 pi R / 360), within 1 m.
