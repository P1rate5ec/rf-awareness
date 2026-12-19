# rfn-sim models

Everything in this crate is a numeric, receiver-side model. Nothing is transmitted,
no waveform is generated, and interference sources exist only as numbers (R4, R11).
The models are deliberately simple; each section says what was simplified and what
its numbers were checked against. Ground-truth labels are the model's own truth, to
score a "likely cause" estimate against (R14); they are not a claim about real radios.

## 1. Path loss (`propagation::LogDistance`, default `PathModel`)

- Model: `PL = 20 log10(f) - 147.55 + 10 n log10(d)` dB, `d` clamped to >= 1 m, `n`
  from `site.propagation.exponent`. With `n = 2` this is the Friis free-space loss.
- Source: log-distance model, e.g. Rappaport, *Wireless Communications*, section 4.9.
- Validity: line-of-sight or lightly cluttered paths of metres to a few km. No
  terrain, no ground reflection, no antenna patterns.
- Shadowing: AR(1) log-normal, `sigma` and time constant from the site. Applied to
  drone-to-node paths (detection side, unchanged) and to each friendly link (same
  value on both directions). **Not** applied to paths from interference sources, so
  the interference map is a smooth function of position.
- Checked: free-space loss at 2.4 GHz over 1 km = 100.05 dB (Friis), within 0.05 dB
  (`propagation::tests`); 10x distance adds `10 n` dB exactly (`radio::tests`).
- Seam: `Simulator::set_path_model(Box<dyn PathModel>)` replaces it for every path
  (nodes, friendly links, interference sources). Positions are local east/north/up
  metres; `Simulator::origin()` gives the WGS-84 origin.

## 2. Interference sources (`interferer::hit`)

Each source has a position, an EIRP, an occupied spectrum and a time shape. Its total
power at a receiver is `EIRP - PL + G_rx`. For one receiver ("victim") the model
gives a **hit share** `h` (share of packets, or of a packet's subcarriers, that the
source reaches) and the **in-channel power** `I` when it does. `B` is the victim's
channel bandwidth, `W` the source's bandwidth, `T_p` the packet airtime.

| Kind | Fixed-frequency link | Hopping link (hop set of width `H`) |
|---|---|---|
| `wideband_noise` | `h = 1`; `I = P * overlap / W`: raises the floor by its in-band power | `h` = share of hop channels touched = `overlap(source widened by B/2 each side, hop set) / H`; `I = P * min(1, B/W)` |
| `narrowband` | Channel >= 5 MHz (treated as multi-carrier): `h = overlap / B` (share of subcarriers, at least 1/64), `I` at the local power density, `P * B / max(W, B/64)`. Narrower channel: as wideband | as wideband: only the hop channels it overlaps |
| `swept` | sweep period `T_s = span / rate`; dwell in the channel `(B + W) / rate`; `h = min(1, (dwell + T_p) / T_s)`; `I = P * min(1, B/W)` averaged over the packet | the same, times the share of the hop set inside the sweep range |
| `pulsed` | `h = min(1, (width + T_p) / period)`: the duty cycle, widened by the packet airtime; `I` as wideband | times the share of hop channels touched |
| `co_channel_wifi` | `h = occupancy`; `I = P * overlap / W` | times the share of hop channels touched |

Background `[[wifi_ap]]` emitters act on friendly 2.4 GHz links as `co_channel_wifi`
with a 20 MHz channel and occupancy `beacon_rate * 1.0 ms + data_rate * 1.5 ms`
(capped at 0.95). Other drones' links are not treated as interference.

- Simplifications: flat spectra with hard edges (no skirts, no adjacent-channel
  leakage); a hit packet sees the source for its whole airtime (except swept, which
  is averaged over the packet); sources are independent; no capture effect, no
  adaptive hopping, no receiver blocking or AGC compression; the multi-carrier rule
  treats lost subcarriers as lost packets in the same share, which ignores coding
  across subcarriers (real OFDM links can do better or worse).
- Checked: hand-computed shares in `interferer::tests` and
  `tests/link_health.rs::hit_shares_follow_the_documented_rules` (e.g. 2 MHz inside
  10 MHz gives h = 0.2 and 20% packet loss; pulsed 6 ms / 20 ms with 4 ms packets on
  40 MHz of an 83.5 MHz hop set gives h = 0.5 * 41 / 83.5), exact to 1e-9. There is
  no published reference for these rules; they are bookkeeping, not a standard.

## 3. Friendly link budget and packet success (`link`)

- Signal: `S = P_tx + G_vehicle + G_gcs - PL - shadowing - antenna_fault`. Computed
  for both directions (`signal_vehicle_dbm`, `signal_gcs_dbm`). The **reported**
  direction is the one the link exists for: control as received at the vehicle,
  telemetry and video as received at the GCS. Interference is taken at that end.
- Noise: `N = -174 dBm/Hz + 10 log10(B) + NF` (kTB at 290 K).
- Packet success at SINR `x` for required SNR `r`:
  `PSR = 1 / (1 + exp(-(x - r)/1 dB - ln 9))`: 90% at `r`, 50% at `r - 2.2 dB`, 99% at
  `r + 2.4 dB`. A generic coded-modem waterfall, not a specific radio; put the
  radio's own sensitivity SNR in `required_snr_db`.
- Mixture: sources with `h >= 0.999` add to the floor. Each other source removes the
  packets it reaches and spoils: `PSR = PSR(S / floor) * prod(1 - h_i (1 - r_i))`,
  `r_i = PSR(S / (floor + I_i)) / PSR(S / floor)`.
- Per window (default 1 s): packets expected = `rate * window`; packets lost are
  binomial draws (normal approximation above 500 packets) from the seeded generator;
  `lq_pct` = share received; `snr_cdb` = SINR against noise plus time-averaged
  interference, with 0.5 dB measurement noise; `rssi_dbm` = total in-channel power
  (signal + noise + averaged interference) with 1 dB noise, as a radio that measures
  power in its channel would report. A window is "lost" at `lq_pct <= 10`;
  `failsafe` is set after `failsafe_windows` lost windows in a row and clears on the
  first window that is not lost.
- Simplifications: one evaluation per window at the window end (no fading inside a
  window); no retransmission, rate adaptation or power control; both ends share one
  shadowing value; the GCS antenna gain applies to interference as well as signal
  (no pattern).
- Checked: curve points and mixture arithmetic in `link::tests`; kTB noise of 1 MHz
  at NF 6 dB = -108 dBm (`radio::tests`).

## 4. Ground truth (`Simulator::link_truth`, `gnss_truth`, `interferer_truth`)

- A link has a cause when its expected packet loss is at least 2%
  (`TRUTH_MIN_LOSS`). The loss that noise alone would give is the range/antenna
  share; each source's share is the packet success regained with that source left
  out. The largest share names the cause: `RangeOrAntenna`, or the kind of the
  dominant source (`WidebandNoise`, `NarrowbandInterferer`, `SweptInterferer`,
  `PulsedInterferer`, `CoChannelTraffic`). `sources` lists every share so a
  different rule can be applied downstream.
- GNSS: `GnssDegradation` when the nominal-satellite C/N0 loss is at least 3 dB.
- A source that lowers SINR without costing packets (large margin) gives cause
  `None`; `sinr_db` and `interference_dbm` still show it.

## 5. GNSS receiver status (`gnss::SimpleGnssReceiver`)

- Effective C/N0: `(C/N0)_eff = 1 / ( 1/(C/N0) + (J/S) / (Q R_c) )`, ratios linear,
  `R_c = 1.023e6` chips/s (GPS L1 C/A), `Q = 1` for a `narrowband` source and `2` for
  all others (power-weighted when several are active).
  Source: Kaplan and Hegarty, *Understanding GPS: Principles and Applications*,
  2nd ed., section 6.2.2 (Betz's effective C/N0 with the Q-factor form).
- `J` is the time-averaged power inside the 2.046 MHz L1 C/A main lobe at the
  vehicle through a 0 dBi antenna; `S = -128.5 dBm` per satellite (IS-GPS-200 minimum
  of -158.5 dBW), scaled per satellite with its nominal C/N0.
- Receiver: `sats` satellites (10 to 14) with nominal C/N0 spread evenly over
  +/-5 dB around the mean (45 dB-Hz default). A satellite is used while its effective
  C/N0 is >= 25 dB-Hz. Fix: 3D with >= 4 used, 2D with 3, none below. HDOP
  `0.8 * (n_nominal / n_used)^1.5`. Reported C/N0 is the mean of the used satellites
  plus 0.3 dB noise.
- Indicators (illustrative mappings, not a vendor algorithm): `noise_per_ms`
  = `90 * 10^(loss_dB / 20)`; `jamming_indicator` rises linearly from 10 to 255 over
  30 dB of C/N0 loss.
- Simplifications: no constellation geometry, elevation mask, multipath, receiver
  AGC, front-end saturation, or reacquisition delay; all satellites see the same J.
  The detailed `sig-gnss` crate is meant to replace this through
  `Simulator::set_gnss_model` (`GnssReceiverModel` trait).
- Checked: C/N0 45 dB-Hz, J/S 30 dB, Q 2 gives 32.84 dB-Hz (hand calculation from
  the relation, 0.01 dB); strong-interference limit `Q R_c / (J/S)`; Q = 1 against
  Q = 2 differs by 3.0 dB (`gnss::tests`). These are arithmetic checks of the
  formula; no printed worked example was compared.

## 6. What sensor nodes report about a source

- `FloorRise`: rise of band-integrated power, `10 log10(1 + I_band / N_band)`, with
  `I_band` the time-averaged source power inside the band and `N_band` the node's
  thermal noise over the band. Reported 2 s after the rise first reaches 6 dB, then
  every 5 s while it lasts (same cadence as the fixed `[[interference]]` delta,
  which is unchanged and reported separately). A narrow source usually does not
  move the band floor by 6 dB; it shows up as a detection instead.
- `RfDetection`: one per source per node per `rf_report_interval_s` when the node
  observes the band, with the existing logistic detection curve on SNR in the
  source's instantaneous bandwidth. Class: `Noise` for `wideband_noise`, `Wifi` for
  `co_channel_wifi`, `JammerLike` for `narrowband`, `swept` and `pulsed`.
  `burst_rate_x100` carries the pulse rate or sweep repetition rate.
- Drone detections at a node see the source as extra noise in the detection
  bandwidth.
- Simplification: the class is assigned from the scenario, standing in for a
  classifier; a real classifier will confuse classes.

## 7. Determinism

The detection side keeps its original generator and draw order. Friendly links, GNSS
status and source reports use a second generator seeded from the scenario seed, so
scenarios without the new tables produce a byte-identical stream to earlier builds
(pinned in `tests/link_health.rs::earlier_scenarios_keep_their_stream_hash`).
