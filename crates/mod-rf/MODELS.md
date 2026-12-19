# mod-rf models

This crate wires other crates' models together. It adds two small things of its own.
Everything is receiver-side arithmetic; nothing is radiated.

## 1. Terrain path adapter (`terrain_path::TerrainPath`)

Used when `propagation = "terrain"` or `"itm"`. Installed through
`rfn_sim::Simulator::set_path_model`, so it applies to every path: drones to nodes,
friendly links, and interference sources.

- **Loss** = free-space loss over the exact slant distance (Friis,
  `propagation::free_space_loss_db`, distance at least 1 m) + terrain excess.
- **Excess, `"terrain"`:** the `diffraction` component of
  `propagation::TerrainDiffraction::bullington()` (ITU-R P.526-15 section 4.5.1, k = 4/3)
  over a `terrain::profile` between the two points.
- **Excess, `"itm"`:** `itm_ntia::p2p` loss minus its free-space loss (median: time,
  location and situation 50 %; continental temperate climate, average ground,
  vertical polarisation), never below 0, when the ground distance is at least 1 km,
  both antenna heights are 0.5 m to 3000 m and the frequency is 20 MHz to 20 GHz.
  Outside those limits, or when ITM returns an error, the P.526 excess is used.
- **Profile:** one sample per 15 m of ground distance, between 8 and 96 samples.
  Paths under 20 m have no excess.
- **Coordinates:** local east/north to latitude/longitude with rfn-sim's
  equirectangular conversion around the site origin. The local "up" coordinate is
  taken as height above the local ground.
- **Cache and purity:** the excess is computed for endpoints snapped to a 10 m
  horizontal and 2 m vertical lattice and for the frequency rounded to 1 MHz, with the
  two ends in a fixed order, and cached under that key. The result is therefore the
  same whatever the cache holds, and the same in both directions. The cache is cleared
  at 400 000 entries.
- **Simplifications:** no clutter, buildings, vegetation or ground reflection; the
  excess is piecewise constant over the lattice (a drone moving 10 m can see a step);
  ITM and P.526 are not blended at 1 km; ITM is run in one fixed order of the ends.
- **Validity:** that of the underlying models (see `crates/propagation/MODELS.md` and
  `crates/itm`). Free-space based, so it predicts less loss than a cluttered site.
- **Checked:** flat ground with clear line of sight at 2.4 GHz over 1 km gives 100.05 dB
  (Friis), within 0.1 dB. A 60 m ridge half-way along a 1 km path between 4 m antennas
  adds between 25 dB and 60 dB (P.526 single knife edge with v of about 10 gives about
  33 dB, plus the Bullington correction); 300 m above it the path is within 1 dB of
  free space. Below 1 km the ITM mode equals the diffraction mode bit for bit; at 5 km
  with 2 m antennas ITM gives more than 10 dB over free space. Same answer for
  repeated, reversed and fresh-cache calls. These are checks of the wiring; the
  models' own reference checks are in their crates.

## 2. Detection-coverage field (`<name>/coverage`)

- **Value per cell:** the largest, over the sensor nodes, of
  `20 dBm - path loss(2.44 GHz, cell at 60 m above ground, node antenna)`, with the
  path model in use. dBm into a 0 dBi antenna.
- **Simplifications:** median path loss only (no shadowing, no antenna pattern), one
  reference emitter, one frequency. It is a received-power map, not a probability of
  detection: compare it with a node's sensitivity to read a range from it.
- **Checked:** only through the path models it calls.

## 3. Bus (`bus::Bus`)

Not a model of a network: no delay, loss or reordering. It exists so that every event
really passes through `rfn-envelope` (seal, encode, decode, verify, replay window).
Fault injection flips one payload bit after signing (`tamper_every`) or delivers the
same bytes twice (`replay_every`). Node keys come from SplitMix64 seeded with the
module seed and the node id; they are simulation keys and are never written anywhere.

## 4. Truth used for the evaluation

Once per simulated second the module reads `Simulator::link_truth` and `gnss_truth`
and stores a truth point whenever a subject's true cause changes. The evaluation is
`link_health::Engine::evaluate` on those points. Truth is the simulator's own label
(rfn-sim `MODELS.md` section 4), not a claim about real radios. A telemetry sample is
reported at the end of its one-second window, so the verdict lags the truth by about a
second plus the score smoothing; no time shift is applied to hide that.
