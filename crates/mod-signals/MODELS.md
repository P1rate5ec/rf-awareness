# mod-signals: models

This crate holds no propagation or protocol model of its own. Each kind calls a model
crate, and that crate's `MODELS.md` gives the source, validity range, simplifications
and reference checks:

| Kind | Models used | Documented in |
|---|---|---|
| `p2p-link`, `lora-network` (path loss) | free space, two-ray, P.526 Bullington, TR 38.901, TR 36.777 | `crates/propagation/MODELS.md` |
| | Longley-Rice ITM, NTIA reference port | `crates/itm` |
| | terrain profiles, earth bulge, Fresnel clearance | `crates/terrain/MODELS.md` |
| `lora-network` | sensitivity, airtime, capture, pure ALOHA | `crates/sig-lora/MODELS.md` |
| `hf-link` | simplified HF skywave (not VOACAP, not P.533) | `crates/sig-hf/MODELS.md` |
| `gnss` | nominal GPS constellation, DOP, C/N0, spectral separation | `crates/sig-gnss/MODELS.md` |
| `satcom` | GEO look angles, downlink budget, P.838, P.618, DVB-S2 thresholds | `crates/sig-sat/MODELS.md` |
| `deep-space` | VSOP87 positions, DSN-style budget, contact windows | `crates/sig-deepspace/MODELS.md` |
| `net-transfer` | `smoltcp` TCP on simulated links, bundle store and forward | `crates/netsim/MODELS.md` |

## What this crate adds, and its simplifications

These are choices made in the glue. Each is small, and each is stated in a panel or in
`README.md`.

1. **Link budget of `p2p-link`.** `rx = tx power + gains - path loss`, noise floor
   `k T B` at 290 K plus the noise figure (`propagation::LinkBudgetInput`), no feeder
   losses. Median values only: no fading margin and no time or location variability
   (ITM is run at 50/50/50).
   Check: `p2p_free_space_matches_the_formula` compares the loss with
   `20 log10(4 pi d f / c)` to 0.01 dB and the SNR with the hand-computed noise floor
   (-127.006 dBm for 12.5 kHz and 6 dB) to 0.01 dB.
2. **ITM settings.** Point-to-point mode with `CommonParams::new`: continental
   temperate climate, N0 = 301, average ground, vertical polarisation. Not settable
   yet. ITM's own "region" (line of sight, diffraction, troposcatter) comes from its
   horizon distances and can differ from the straight-ray clearance shown beside it.
3. **Coverage cells too close for the model** fall back to free space; the panel gives
   the count. 3GPP models are used outside their distance ranges in large grids; the
   model crates add notes for that, which coverage grids do not show.
4. **LoRa spreading factor choice.** The lowest of SF7 to SF12 whose margin (after
   `fade_margin_db`) is at least 0 dB; devices that close on none use SF12 and are lost
   to noise. No adaptive data rate over time. Traffic windows are independent runs of
   `simulate_aloha` (packets do not overlap across a window edge).
5. **GNSS interference** is one received power per receiver, the same for every
   satellite channel; overlapping periods are not summed, the strongest applies.
   Receiver motion is linear in latitude and longitude.
6. **Rain fade at a given rain rate** (`satcom`): `rain_attenuation_db` of P.618-13 is
   called with the present rain rate in place of R0.01 and p = 0.01 %, which gives
   specific attenuation times the effective path length that P.618 defines for the
   0.01 % rate. Used at other rates this is an approximation, not part of the
   Recommendation. Rain is uniform over the path, rain height is the simple latitude
   formula, and the rate steps instantly between events.
   Check: at Ajax towards Galaxy 18 (elevation 23.3 degrees, 12.035 GHz, horizontal)
   the module gives 4.0 dB at 12 mm/h and 12.7 dB at 60 mm/h; the test asserts ranges
   and that the margin falls by more than the fade (noise temperature rise).
7. **Deep-space geometry in the panel** uses planet centres at the same instant for
   distance and light time (no light-time iteration; the contact search in
   `sig-deepspace` does iterate). For Mars the difference is under 0.1 % of the distance.
   Check: light time equals distance times 8.3167 min/AU to 0.001 min, stays within
   3 to 23 min for Mars over a synodic period, and the data rate scales with the
   inverse square of the distance to 1e-6.
8. **`net-transfer` bundle plan.** Two nodes and one contact (split by the outage), all
   bundles created at time 0, reliable convergence layer. The TCP run and the bundle
   run share the link values but are separate simulations: they do not compete for the
   link.
9. **Replay.** TCP byte counts are `netsim`'s samples (one per `sample_interval_s` of
   model time, at most 20 000 per run), so a displayed value can lag the true one by
   one sample. Retransmission counts over time come from the event log (4000 lines at
   most; the panel says when it was full).
