# mod-signals

Module kinds for the general signal layer of the simulation platform
(`docs/sim-platform.md`). Each kind is thin: settings in, calls into the model crates,
a frame out. Everything is a receiver-side model result. Nothing is transmitted and no
waveform is produced; interference is only ever a received-power number.

`mod_signals::register(&mut registry)` adds seven kinds:

| Kind | What it shows | Model crates |
|---|---|---|
| `p2p-link` | A terrestrial radio link between two sites, with the terrain profile and a coverage field | `propagation`, `itm`, `terrain` |
| `lora-network` | A LoRa gateway and its devices: link budgets, spreading factors, pure-ALOHA collisions | `sig-lora`, `propagation`, `itm` |
| `hf-link` | An HF skywave circuit through the day: MUF, LUF, SNR per frequency, skip zone | `sig-hf` |
| `gnss` | GNSS receivers: satellites in view, DOP, C/N0, interference periods, terrain masking | `sig-gnss` |
| `satcom` | A GEO broadcast downlink (default Blockstream Satellite): look angles, C/N0, rain fade, MODCODs, block delivery | `sig-sat` |
| `deep-space` | Earth to a planet: positions, light time, data rate, contact windows, conjunction | `sig-deepspace` |
| `net-transfer` | Real TCP and a bundle store-and-forward model over a link, replayed against simulated time | `netsim` |

Scenario files that use them: `scenarios/platform/signals-earth.toml`,
`signals-space.toml` and `signals-all.toml`. `MODELS.md` lists what this crate adds on
top of the model crates and where it simplifies.

## Common rules

- **Ids.** Entities, links, series and fields are prefixed with the module's `name`
  (`uhf/link`, `lora/gateway`, `hf/snr`), so several instances of a kind can run together.
- **Terrain.** `p2p-link`, `lora-network` and `gnss` use `sim_services::TerrainService`
  when a terrain provider module is listed **before** them in the scenario. Without one
  they use flat ground at sea level and their panel says
  `flat (no terrain service in this run)`. Where the service has no data, profile gaps
  are interpolated, a site's ground height is taken as 0, and GNSS masking skips those
  samples.
- **Model clocks.** `hf-link`, `deep-space` and `net-transfer` have a `time_scale`:
  `model time = platform time x time_scale` (for the first two, counted from the
  scenario's `start_utc`). The frame's own `utc` stays on the platform clock; these
  kinds show their model time in the panel.
- **Errors.** Bad settings stop the run at build time with the setting's name. A model
  that refuses an input during the run (ITM outside its range, for example) is reported
  as a `Model error` row; the run continues.
- **Path-loss models** (`model` in `p2p-link` and `lora-network`):

  | Name | Model | Terrain |
  |---|---|---|
  | `itm` | Longley-Rice ITM, NTIA reference port, point-to-point mode, median (50/50/50), continental temperate, average ground, vertical polarisation | profile |
  | `diffraction` | free space + ITU-R P.526 Bullington diffraction, k = 4/3 | profile |
  | `free-space` | free space | none |
  | `two-ray` | flat-ground two-ray, asymptotic form | none |
  | `tr38901-rma`, `tr38901-uma`, `tr38901-umi` | 3GPP TR 38.901, LOS and NLOS loss weighted by the LOS probability | none |
  | `tr36777-rma-av`, `tr36777-uma-av`, `tr36777-umi-av` | 3GPP TR 36.777 aerial-vehicle variants | none |

  `p2p-link` reports the terrain profile summary (line of sight, tightest point, highest
  terrain) for every model, but only `itm` and `diffraction` use the profile for loss.
- **Coverage tables** (`[module.coverage]` in `p2p-link` and `lora-network`): a square
  grid centred on the first site or the gateway, computed once on the first step.

  | Setting | Default | Meaning |
  |---|---|---|
  | `enabled` | `true` | Compute and announce the field |
  | `radius_m` | `20000` | Half-width of the square |
  | `rows`, `cols` | `21` | Grid size (2 to 200) |
  | `rx_height_agl_m` | `2.0` | Height of the antenna assumed in each cell |
  | `rx_gain_dbi` | `0.0` | Gain of that antenna |

  Cells too close for the chosen model (ITM needs about 1 km) use free space; the
  `p2p-link` panel says how many.

## `p2p-link`

```toml
[[module]]
kind = "p2p-link"
name = "uhf"
model = "itm"              # see the model table; default "itm"
frequency_hz = 450e6       # required
bandwidth_hz = 12500       # receiver noise bandwidth; default 12500
tx_power_dbm = 30          # default 37
required_snr_db = 12       # default 10
noise_figure_db = 6        # default 6
profile_points = 128       # terrain samples along the path; default 128
[module.a]                 # the sending site; the coverage field is drawn around it
name = "Ajax waterfront"
lat = 43.8170
lon = -79.0260
height_agl_m = 15          # antenna height above ground; default 10
gain_dbi = 6               # default 0
[module.b]                 # the receiving site, same fields
name = "Greenwood"
lat = 43.9270
lon = -79.0610
height_agl_m = 10
gain_dbi = 6
[module.coverage]          # optional, see the coverage table
radius_m = 14000
rows = 25
cols = 25
```

Output: entities `<name>/a` and `<name>/b` (kind `station`); link `<name>/link` (kind
`p2p`) with `rx_power_dbm`, `snr_db`, `margin_db`, `path_loss_db`, `delay_s`,
`distance_km` and props `line_of_sight`, `min_clearance_m`, `obstruction_at_km`,
`obstruction_elev_m`, `highest_terrain_m`, `min_fresnel_ratio`; a panel with each loss
component; series `<name>/link/margin_db` and `/rx_power_dbm`; field `<name>/coverage`
(received power, dBm). The link does not change during a run.

## `lora-network`

```toml
[[module]]
kind = "lora-network"
name = "lora"
model = "tr38901-uma"      # default "tr38901-uma"
frequency_hz = 915e6       # default 915e6
bandwidth_hz = 125e3       # default 125e3
tx_power_dbm = 14          # device power; default 14
# sf = 9                   # fixed spreading factor 7..12 for every device.
                           # Left out: the lowest one whose link closes, else 12.
payload_len = 20           # bytes, 1..255; default 20
mean_interval_s = 30       # mean time between packets of one device; default 60
channels = 8               # default 8
# duty_cycle = 0.01        # limit as a fraction; left out: none
fade_margin_db = 0         # held back in every budget; default 0
noise_figure_db = 6        # gateway; default 6
fixed_losses_db = 0        # cables and connectors; default 0
window_s = 20              # length of one traffic window; default 60
profile_points = 48        # default 48
[module.gateway]
name = "Ajax gateway"
lat = 43.8509
lon = -79.0204
height_agl_m = 25
gain_dbi = 3
[[module.devices]]         # devices at fixed places (any number, may be left out)
name = "Shed"
lat = 43.853
lon = -79.02
height_agl_m = 2
[module.scatter]           # and/or devices scattered around the gateway with the seed
count = 24
radius_m = 6000            # default 5000
min_radius_m = 300         # default 200
height_agl_m = 1.5         # default 1.5
gain_dbi = 0               # default 0
[module.coverage]          # optional, see the coverage table
radius_m = 7000
```

Traffic is `sig_lora::simulate_aloha` (Poisson arrivals, capture and inter-SF rules of
`CollisionRule::realistic()`), run once per `window_s` of simulated time at the end of
each window; totals add up over the windows, and each window starts with idle devices.
Devices whose link does not close still send and are lost to noise.

Output: entity `<name>/gateway` (kind `gateway`), one `node` per device with status by
margin (10 dB good, 0 dB marginal); a `lora` link per device with `rssi_dbm`, `snr_db`,
`margin_db`, `sf`, `airtime_ms`, `path_loss_db`, `lq_pct`; panel with delivery ratio,
collisions, noise losses, airtime, load and the busiest device's duty cycle; series
`<name>/delivery_ratio`, `/window_delivery_ratio`, `/window_collisions`, `/window_sent`;
counters `<name>/packets_sent`, `/packets_delivered`; field `<name>/best_sf` (lowest
spreading factor that closes; no data where none does).

## `hf-link`

```toml
[[module]]
kind = "hf-link"
name = "hf"
frequencies_hz = [3.6e6, 7.1e6, 14.2e6, 21.3e6]   # required, 1..12 entries, 2 to 30 MHz
tx_power_dbm = 50          # default 50 (100 W)
tx_gain_dbi = 2            # default 2
rx_gain_dbi = 2            # default 2
bandwidth_hz = 3000        # default 3000
required_snr_db = 10       # default 10
environment = "residential" # man-made noise: city, residential, rural, quiet-rural
r12 = 100                  # smoothed sunspot number; default 80
# fo_f2_override_hz = 7e6  # a measured foF2 instead of the coarse built-in model
# ground_wave = "land"     # add the ground wave: sea, wet, land or dry
time_scale = 360           # model s per platform s; default 1 (360: a day in 240 s)
update_s = 600             # recompute the link after this much model time; default 300
[module.tx]
name = "Toronto"
lat = 43.65
lon = -79.38
[module.rx]
name = "Vancouver"
lat = 49.28
lon = -123.12
[module.coverage]          # optional SNR map for one frequency
enabled = true             # default true
frequency_hz = 14.2e6      # default: the first of frequencies_hz
span_lat_deg = 25          # half-height of the map around tx; default 25
span_lon_deg = 50          # half-width; default 45
rows = 15                  # default 17
cols = 29                  # default 31
update_s = 900             # recompute after this much model time; default 900, min 60
```

**This is the simplified HF model of `sig-hf`, not VOACAP and not ITU-R P.533.** The
panel, every link and every open/close event say so. Its foF2 is a coarse parametric
approximation; see `crates/sig-hf/MODELS.md`.

Output: entities `<name>/tx`, `<name>/rx` (kind `station`); one `hf` link per frequency
(`<name>/14.2MHz`) with `snr_db`, `margin_db`, `rx_power_dbm`, `noise_dbm`,
`path_loss_db`, `absorption_db`, `muf_mhz`, `hops`, `elevation_deg` and props `open`,
`usable`, `in_skip_zone`, `mode`; panel with model time, MUF, foF2, LUF and one row per
frequency; series `<name>/muf_mhz`, `/luf_mhz`, `/fo_f2_mhz`, `<link>/snr_db`,
`<link>/usable`; events `hf_open` / `hf_closed`; field `<name>/snr` (median SNR in dB
where the band is open; no data in the skip zone and where the band is closed).

## `gnss`

```toml
[[module]]
kind = "gnss"
name = "gnss"
mask_deg = 5                    # elevation mask; default 5
tracking_threshold_dbhz = 28    # a satellite is dropped below this; default 28
update_s = 1                    # recompute cadence; default 1
antenna_agl_m = 2               # default 2
terrain_max_distance_m = 30000  # horizon search range; default 30000
terrain_step_m = 250            # default 250
show_satellites = true          # satellites as entities and links; default true
[[module.receivers]]            # 1..16 receivers
name = "Ajax receiver"
lat = 43.8509
lon = -79.0204
# alt_m = 92                    # left out: terrain height (0 without terrain) + antenna_agl_m
# path = [ { t_s = 0, lat = 43.85, lon = -79.02 }, { t_s = 60, lat = 43.90, lon = -79.02 } ]
[[module.interference]]         # any number of periods
start_s = 90
end_s = 120
received_power_dbm = -93        # power at the receiver's antenna output. A number in
                                # the model: nothing is generated.
kind = "wideband_noise"         # wideband_noise (default), narrowband, matched_spectrum
bandwidth_hz = 2e6              # for wideband_noise; default 2e6
# offset_hz = 0                 # for narrowband
# receiver = "Ajax receiver"    # left out: every receiver
```

A receiver cannot follow another module's entity; give a fixed place or a `path` of
waypoints (straight lines in latitude and longitude between them). When several periods
overlap at a receiver, the strongest one is applied. The constellation is the nominal
24-slot GPS table of `sig-gnss`, not a live almanac; the receiver front end is
`Cn0Config::default()`.

Output: 24 `satellite` entities `<name>/sv-<slot>` at their sub-satellite point and
altitude (status from the first receiver: tracked, visible only, or below the horizon);
a `receiver` entity per receiver; a `gnss` link per visible satellite with `cn0_dbhz`,
`cn0_eff_dbhz`, `elevation_deg`, `azimuth_deg`; a panel per receiver with visible and
tracked counts, fix, HDOP, PDOP, C/N0, degradation and the PX4-style `jamming_indicator`
(0 to 255) and `noise_per_ms`; series `<receiver id>/visible`, `/tracked`, `/hdop`,
`/pdop`, `/cn0_mean_dbhz`, `/jamming_indicator`; events for interference start and end
and for fix lost and regained.

## `satcom`

```toml
[[module]]
kind = "satcom"
name = "blocksat"
system = "blockstream"     # or the path of a parameter file with the layout of
                           # crates/sig-sat/params/blockstream_satellite.toml
beam = "G18"               # beam alias or satellite name; default: the first beam
dish_diameter_m = 0.60     # default 0.9
dish_efficiency = 0.6      # default 0.6
lnb_noise_figure_db = 0.7  # default 0.7
antenna_noise_temp_k = 35  # clear-sky antenna noise; default 35
pointing_loss_db = 0.3     # default 0.3
other_loss_db = 0          # default 0
implementation_margin_db = 1.0   # taken off Es/N0 before MODCOD thresholds; default 1
rain_mm_h = 0              # rain rate outside the events; default 0
block_bytes = 1.5e6        # size of one Bitcoin block; default 1.5e6
stream_share = 1.0         # share of the link carrying new blocks; default 1
overhead = 0.1             # encapsulation and FEC overhead; default 0.1
[module.site]
name = "Ajax"
lat = 43.8509
lon = -79.0204
alt_m = 90                 # default 0
[[module.rain_events]]     # any number; the highest active rate applies
start_s = 60
end_s = 100
rate_mm_h = 12
```

What is assumed is said in the panel on every frame:

- **The carrier EIRP is not published by the operator.** The parameter file's
  `assumed_carrier_eirp_dbm` is an assumption, and every C/N0, Es/N0 and margin here
  follows from it. The file's `unverified` list (orbital longitudes, EIRP, MODCOD,
  region wording, dish recommendation) is shown row by row and carried in the link's
  `unverified` prop.
- The receive side (LNB noise figure, antenna noise, efficiency, pointing loss,
  implementation margin, stream share, overhead) is settings with typical defaults.
- **Rain fade at a rain rate** is P.838 specific attenuation times the P.618-13
  effective path length, evaluated with the present rain rate in place of the
  statistical R0.01 (`rain_attenuation_db` at 0.01 %). P.618 defines that path length
  for the 0.01 % rate; using it at other rates is this module's simplification. Rain
  also raises the noise temperature (`rain_noise_temp_k`), so the margin falls by more
  than the fade.
- Block time is block size over the bit rate of the system's MODCOD
  (`sig_sat::block_delivery`). FIBRE and the real FEC are not reimplemented.

Output: `satellite` entity `<name>/satellite` at latitude 0, the beam's orbital
longitude, 35 786 km; `station` entity `<name>/site`; `satcom` link `<name>/downlink`
with `azimuth_deg`, `elevation_deg`, `slant_range_km`, `delay_s`, `cn0_dbhz`,
`esn0_db`, `margin_db`, `rain_fade_db`, `rain_mm_h`, `rx_power_dbm`, `modcods_closing`,
`block_delivery_s`; series `<name>/downlink/esn0_db`, `/margin_db`, `/rain_fade_db`,
`/cn0_dbhz` and `<name>/block_delivery_s` (absent while the link is down); events
`rain_start`, `rain_end`, `satcom_down`, `satcom_up`. A satellite below 5 degrees of
elevation is reported as no link.

## `deep-space`

```toml
[[module]]
kind = "deep-space"
name = "deep"
time_scale = 3600          # model s per platform s; default 3600
remote = "mars"            # the far end; default "mars". Any of: mercury, venus, moon,
                           # mars, jupiter, saturn, uranus, neptune
also = ["jupiter"]         # more targets with the same link settings; default none
show = ["mercury", "venus", "earth", "mars"]   # other bodies drawn; this is the default
station_mask_deg = 10      # minimum elevation at a ground station; default 10
min_sun_earth_probe_deg = 3   # below this the link is treated as unavailable; default 3
contact_horizon_s = 172800 # how far ahead contact windows are searched; default 2 days
contact_step_s = 600       # search step, window edges are good to one step; default 600
[module.link]              # all optional
tx_power_w = 100           # default 100
tx_dish_diameter_m = 3.0   # default 3
tx_dish_efficiency = 0.55  # default 0.55
rx_dish_diameter_m = 34    # default 34
rx_dish_efficiency = 0.7   # default 0.7
frequency_hz = 8.4e9       # default 8.4e9 (X band)
system_noise_temp_k = 25   # default 25
losses_db = 1.0            # default 1
modulation_loss_db = 0.5   # default 0.5
margin_db = 3              # default 3
code = "turbo-1/6"         # uncoded, conv-7-1/2, rs-conv, turbo-1/2, turbo-1/3, turbo-1/6
[[module.stations]]        # left out: Goldstone, Madrid, Canberra
name = "Goldstone"
lat = 35.426
lon = -116.890
alt_m = 1002
```

**Time scale.** Interesting changes here take hours (a station's pass), weeks (the
distance) or two years (a synodic period), so this kind does not follow the platform
clock one to one: `model time = start_utc + platform time x time_scale`. With the
default 3600, one second of platform time is one hour, and a 240 s scenario covers ten
days. With 864000, one second is ten days and 80 s covers the 780 days between two
closest approaches of Mars. The panel shows the model date on every frame; the frame's
`utc` stays on the platform clock. Contact events are detected on display ticks, so
with a time scale that jumps more than a pass per frame they stop being meaningful.

The far end is the planet's centre: no spacecraft orbit, no occultation by the planet.
The contact search costs about a third of a second in a debug build with the default
horizon and step, and runs once per half `contact_horizon_s` of model time; shorten the
horizon when the time scale is very large.

Output: solar-frame entities `<name>/sun` (kind `star`) and one `planet` per body
(`pos_au`, heliocentric ecliptic J2000); earth-frame `station` entities
`<name>/station-<name>`; a `deepspace` link `<name>/earth-<body>` from the body to
Earth with `distance_au`, `distance_km`, `delay_s`, `light_time_min`, `data_rate_bps`,
`rx_power_dbm`, `pt_n0_dbhz`, `sun_earth_probe_deg`, `stations_in_view`; a panel per
target with the model date, distance, light time, conjunction status, the budget and
each station's current or next contact; series for the light time, distance, data rate,
Sun-Earth-probe angle and stations in view; events `contact_start`, `contact_end`,
`conjunction_start`, `conjunction_end`.

## `net-transfer`

```toml
[[module]]
kind = "net-transfer"
name = "mars-net"
protocol = "both"          # tcp, bundle or both; default both
preset = "mars"            # lan, geo, lora-hop or mars; or leave out and give
                           # delay_s and rate_bps
# delay_s = 240            # one-way delay (overrides the preset)
# rate_bps = 1e6           # link rate (overrides the preset)
# loss_prob = 0.0          # frame loss probability (overrides the preset)
# mtu = 1500               # largest IP packet (overrides the preset)
# payload_bytes = 100000   # (overrides the preset)
time_scale = 60            # model s per platform s (overrides the preset)
# max_model_time_s = 14400 # the transfer is stopped at this model time
# tcp_timeout_s = 60       # TCP user timeout; left out: retry for ever
bundle_bytes = 10000       # size of one bundle; default 10000
from_entity = "deep/earth" # optional: ids of entities of other modules to draw the
to_entity = "deep/mars"    # `tcp` and `bundle` links between (both or neither)
[module.outage]            # optional: the link is down for both protocols
start_s = 0                # model time; 0 means no contact at the start
end_s = 1200
```

| Preset | Delay | Rate | Loss | MTU | Payload | Stops at | Time scale |
|---|---|---|---|---|---|---|---|
| `lan` | 0.5 ms | 100 Mbit/s | 0 | 1500 | 1 MB | 30 s | 0.01 |
| `geo` | 250 ms | 10 Mbit/s | 0 | 1500 | 500 kB | 120 s | 0.1 |
| `lora-hop` | 1 ms | 1.76 kbit/s (SF9, 125 kHz, CR 4/5) | 5 % | 255 | 4 kB | 1 h | 1 |
| `mars` | 240 s | 1 Mbit/s | 0 | 1500 | 100 kB | 4 h | 60 |

Without a preset the defaults are no loss, MTU 1500, 100 kB, stop at 600 s, time scale 1.

`netsim` runs a whole transfer as one deterministic discrete-event run, so this kind
runs it **once, when the module is built**, and then replays the recorded series and
event log: `model time = platform time x time_scale`. A time scale below 1 slows a
short transfer down so it can be watched.

- **TCP** is the real `smoltcp` 0.14 stack (CUBIC, defaults) sending real segments over
  the simulated link in both directions. What it does is reported as it comes out.
- **Bundles** are `netsim`'s Bundle Protocol style store-and-forward model, not an
  implementation: one sender, one receiver, a contact plan made of the link and the
  outage, a reliable convergence layer (loss lowers the effective rate). All bundles
  exist at time 0 and live until the run stops.
- Both get the same link, payload and outage, in separate runs: they do not share the
  link's capacity.

Output: panels `Link: <preset>`, `TCP over <preset>` and `Bundles over <preset>`; series
`<name>/tcp/bytes_delivered`, `/tcp/syn_sent`, `/tcp/retransmissions`,
`<name>/bundle/bytes_delivered`, `/bundle/bundles_delivered`,
`/bundle/stored_bytes/<node>`; the recorded events as `tcp_<kind>` and `bundle_<kind>`
(`syn`, `syn_ack`, `handshake`, `retransmit`, `drop`, `queued`, `delivered`, ...); one
`tcp_result` and one `bundle_result` event. A long link produces hundreds of
retransmissions, so the log carries the first three events of each kind and then
numbers 10, 30, 100, 300, ...; the counters `<name>/<kind>` and the series carry the
full counts. Whole-run TCP totals appear when the replay reaches the end of the
transfer.

## Scenario files

| File | Modules | Clock |
|---|---|---|
| `signals-earth.toml` | `terrain`, `p2p-link` (Ajax waterfront to Greenwood, 450 MHz, ITM), `lora-network` (24 devices around Ajax), `hf-link` (Toronto to Vancouver, 24 model hours), `gnss` (Ajax, two interference periods) | 240 s, 1 s steps |
| `signals-space.toml` | `satcom` (Blockstream G18 at Ajax, rain), `deep-space` (Mars, ten model days), `net-transfer` (TCP and bundles on `mars`; TCP on `geo`) | 240 s, 1 s steps |
| `signals-all.toml` | all of the above; the Mars link has no contact for its first 20 model minutes | 240 s, 1 s steps |

The first and third name the `terrain` kind of the `mod-world` crate (elevation tiles
built into the program for the Ajax area, `fallback = "none"`). Remove that module and
the signal modules run on flat ground and say so. This crate's tests do not depend on
`mod-world`: they register a stand-in `terrain` kind with synthetic hills.

Debug-build run time through the `sim` binary: about 0.8 s, 4.2 s and 4.9 s.

## Tests

`cargo test -p mod-signals`: `tests/kinds.rs` (each kind: frame contract, bad settings,
physics checks such as free-space loss against the formula, margin falling with
distance, MUF by day and night, tracking through interference, margin in rain, Mars
light time over a synodic period, bundles against TCP) and `tests/scenarios.rs` (each
scenario file: runs to the end, finite numbers, links between existing entities,
announced fields served, two runs byte-identical).
