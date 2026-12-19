# sig-lora: models, sources and checks

Receiver-side LoRa models. Nothing here generates a waveform or drives a radio.
Dependencies: `serde`, `thiserror` only. Status date: 2026-12-18.

"Checked" below means a unit test in this crate compares against the stated number.
Where a number was computed by hand from the published formula rather than read from
a published table, that is said.

## 1. Time on air (`airtime.rs`)

- **Source:** Semtech SX1276/77/78/79 datasheet, sections 4.1.1.6 and 4.1.1.7; AN1200.13
  "LoRa Modem Designer's Guide", section 4. For SF5 and SF6: SX1261/2 datasheet,
  section 6.1.4.
- **Formulas:** `Ts = 2^SF / BW`. SF7 to SF12: preamble `(n + 4.25) Ts`, payload symbols
  `8 + max(ceil((8PL - 4SF + 28 + 16CRC - 20IH) / (4(SF - 2DE))) (CR + 4), 0)`.
  SF5 and SF6: preamble `(n + 6.25) Ts`, payload symbols
  `8 + ceil(max(8PL + 16CRC - 4SF + Nhdr, 0) / (4SF)) (CR + 4)`, `Nhdr` = 20 explicit, 0
  implicit. Bit rate `SF / Ts * 4 / (4 + CR)`.
- **Validity:** SF 5 to 12, any positive bandwidth, payload 0 to 255 bytes, CR 4/5 to
  4/8, explicit or implicit header, CRC on or off. Low data rate optimisation: forced
  on/off, or automatic (on when `Ts >= 16 ms`).
- **Simplifications:** none for SF7 to SF12. The SF5/SF6 branch is entered from the
  SX126x datasheet formula and was checked only by hand calculation, not against a
  vendor calculator. Long-interleaver modes of newer chips (LR11xx, SX126x CR 4/5 LI)
  are not included.
- **Checked (exact, tolerance 1e-9 ms):** SF7/125 kHz/CR 4/5/8-symbol preamble/explicit
  header/CRC: 10 bytes 41.216 ms, 51 bytes 102.656 ms. SF12/125 kHz/51 bytes with LDRO
  2465.792 ms. SF10/125 kHz/11 bytes 288.768 ms. SF8/500 kHz/20 bytes 25.728 ms. These
  are hand calculations from the formula (the working is in the test comments); the
  SF7 and SF12 values are the same ones the Semtech LoRa Calculator and the public
  LoRaWAN airtime calculators show. Bit rates 5469 and 293 bit/s (SX1276 datasheet
  table of spreading factors).

## 2. Sensitivity, noise floor, link budget, range (`link.rs`)

- **Source:** AN1200.22 "LoRa Modulation Basics", section 4.3:
  `S = -174 + 10 log10(BW) + NF + SNR_limit`. Demodulator SNR limits from the SX1276
  datasheet (SF6 -5 dB to SF12 -20 dB in 2.5 dB steps); SF5 -2.5 dB (SX1261/2).
- **Datasheet table:** `sx1276_datasheet_sensitivity_dbm` holds the typical
  sensitivities for 125/250/500 kHz, SF6 to SF12 (band 1, LNA boost). **Caveat:** the
  table was entered from the datasheet as known to the author and was not re-read from
  the PDF during this work (no network copy was available). Re-check it before using it
  for anything contractual. The formula does not depend on it.
- **Checked:** formula values -137.03 dBm (SF12/125 kHz/NF 6) and -124.53 dBm
  (SF7/125 kHz); formula against the table within 3 dB for all 18 SF7 to SF12 entries
  (largest difference about 2.5 dB); the table spot values -123, -136, -130 dBm.
- **Range:** `LinkBudget::max_range_m` takes `&dyn Fn(distance_m) -> loss_db`, scans
  400 log-spaced steps for the first outage and bisects it. Checked against the closed
  form for free space at 868 MHz (relative error below 1e-6). For a non-monotonic loss
  (terrain) it returns the first outage, which is cautious.
- **Simplifications:** thermal noise only (no external noise or interference term);
  the fade margin is a single number supplied by the caller.

## 3. Packet error rate (`per.rs`): an approximation

- **Source:** T. Elshabrawy and J. Robert, "Closed-Form Approximation of LoRa
  Modulation BER Performance", IEEE Communications Letters 22(9), 2018:
  `Pb ~= 0.5 Q(sqrt(snr 2^(SF+1)) - sqrt(1.386 SF + 1.154))`, AWGN.
- **Packet level (our own simplification):** independent bit errors; CR 4/5 and 4/6
  need every coded bit right; CR 4/7 and 4/8 tolerate one wrong bit per codeword.
- **Not modelled:** interleaving, Gray mapping, header and synchronisation failures,
  frequency offset, fading. The result is a smooth waterfall near the datasheet SNR
  limit, not a measured curve.
- **Checked:** Q-function against table values (1e-3 relative); the closed form by hand
  for SF7 at -7.5 dB (1.39e-4, 2 %); for every SF 5 to 12 and a 20-byte packet the error
  rate is below 10 % at the datasheet limit, above 90 % 4 dB below it and below 1e-4
  3 dB above it.

## 4. Collisions (`collision.rs`)

- **Sources:** C. Goursaud and J.-M. Gorce, "Dedicated networks for IoT: PHY/MAC state
  of the art and challenges", EAI Endorsed Transactions on IoT, 2015 (6 dB same-SF
  capture threshold and the inter-SF rejection matrix, SF7 to SF12). M. Bor et al., "Do
  LoRa Low-Power Wide-Area Networks Scale?", MSWiM 2016 (a receiver needs about 5
  clean preamble symbols, so interference that ends before the last 5 preamble symbols
  does no harm).
- **Rule:** packets on different channels never collide. Under `Capture`, interferers
  that overlap the wanted packet from its last `lock_symbols` preamble symbols onward
  are summed in power per spreading factor; the wanted packet survives when its power
  exceeds each sum by the matrix threshold. `Destructive` is textbook ALOHA: any
  overlap with the same SF on the same channel loses the packet.
- **Simplifications:** interference counts at full power however short the overlap
  (the ns-3 `lorawan` module averages interferer energy over the packet, which is less
  pessimistic); no partial-overlap or timing-offset capture effects; SF5 and SF6 use
  the SF7 row/column (extrapolation); thresholds for other bandwidth pairs are not
  modelled. Croce et al. 2018 ("Impact of LoRa imperfect orthogonality", IEEE Comm.
  Letters) report weaker isolation (about -8 to -25 dB); that matrix is not included
  and would be a useful second option.
- **Checked:** the matrix was compared entry by entry with the copy in the ns-3
  `lorawan` module's interference helper (read only to check numbers); spot values in
  tests; capture at 6.5 dB yes and 5 dB no; power summing; preamble rule timing.

## 5. Pure-ALOHA network simulation (`aloha.rs`)

- **Model:** N nodes, Poisson traffic per node, random channel per packet, fixed SF and
  received power per node (the caller's path model supplies the power), optional
  duty-cycle back-off (`next start >= last start + T / duty_cycle`), optional noise
  losses through the packet error model. Seeded `SplitMix64`; same seed, same result.
- **Not modelled:** acknowledgements, retries, ADR, downlinks, the gateway's limit of 8
  (or 16) simultaneous demodulators, gateway half-duplex, multiple gateways, clock
  drift. Packets blocked by the duty cycle are dropped, not queued.
- **Checked:** with the `Destructive` rule, one channel, one SF: delivery ratio against
  `exp(-2G)` (Abramson 1970) at G = 0.05 and G = 0.25, within 0.01 with about 24 000 and
  120 000 packets. Duty-cycle use never above the limit. Capture, more channels and SF
  spreading each raise the delivery ratio. Noise: a node 5 dB under sensitivity
  delivers under 5 %, one 5 dB over delivers over 95 %.

## 6. Regional presets (`region.rs`): data, dated 2026-12-18

- **EU868:** LoRaWAN Regional Parameters RP002-1.0.4; ETSI EN 300 220-2 and ERC
  Recommendation 70-03 Annex 1. Default channels 868.1/868.3/868.5 MHz, 125 kHz, 1 %
  duty cycle, 14 dBm ERP (16.15 dBm EIRP); sub-band list with duty cycles.
- **US915 and Canada:** RP002-1.0.4 (US902-928); FCC 47 CFR 15.247; ISED RSS-247 for
  Canada. 64 x 125 kHz and 8 x 500 kHz uplink channels, 0.4 s dwell per 20 s on the
  hopping channels, 30 dBm LoRaWAN default and 36 dBm regulatory EIRP.
- **Caveat:** entered from the author's knowledge of these documents on the date above,
  without the documents at hand. They are planning figures for a simulation. Check the
  current regulation before any real deployment; this is not legal advice.
- **Checked:** internal consistency only (channel arithmetic, ERP to EIRP conversion,
  and that the 0.4 s dwell limit admits SF10 with 11 application bytes and excludes
  SF11 and SF12, which matches the US915 data-rate table).
