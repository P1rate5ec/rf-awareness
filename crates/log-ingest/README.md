# log-ingest

Reads a vehicle's **own** flight logs into one time-aligned link table and feeds it to
`link-health` (plan 14, stage A, week 6). Receive-side parsing of files on disk only;
nothing here transmits.

```text
cargo run -p log-ingest -- flight.ulg --control-band 2400      # report
cargo run -p log-ingest -- flight.tlog --csv 100                # aligned table as CSV
```

## The table

`LinkTable.records` holds one `Record` per sample, in time order, for four channels:
control link, telemetry link, video link (no parser fills it yet) and GNSS.

- Link: RSSI (dBm, or % when the log has no dBm), LQ %, SNR dB, noise dBm, packets
  expected/lost in the window, failsafe.
- GNSS: fix, satellites, HDOP, mean C/N0, interference indicator (0 to 255), jamming and
  spoofing state, noise indicator, position.

Partial messages (satellite C/N0, receiver jamming state, tlog sequence loss) are merged
into the main sample of their channel when they are at most 2 s older. `aligned(step,
hold)` resamples everything onto a fixed grid (sample-and-hold). `convert::to_events`
turns records into `Event::LinkTelemetry` / `Event::GnssStatus`; `run_link_health` runs
them through a fresh engine (logs only, no sensor nodes).

## Formats and how far each is checked

| Format | Read | Checked against |
|---|---|---|
| PX4 ULog | `input_rc`, `radio_status` (and pre-1.9 `telemetry_status`), `sensor_gps`/`vehicle_gps_position`, `satellite_info` | ULog spec; synthetic logs; one real log (pyulog `sample_log_small.ulg`, values cross-checked with an independent decoder); appended-data logs from pyulog by hand |
| ArduPilot DataFlash | `RSSI`, `RAD`, `GPS`, `UBX1` | `LogStructure.h` layouts; synthetic logs only |
| MAVLink tlog | `RADIO_STATUS`, `RC_CHANNELS(_RAW)`, `GPS_RAW_INT`, `GPS_STATUS`, `GNSS_INTEGRITY`, sequence loss | frames encoded by the independent `mavlink` crate; CRC_EXTRA values recomputed from the XML; no real tlog |
| EdgeTX CSV (ELRS/Crossfire) | `1RSS 2RSS RQly RSNR ANT TRSS TQly TSNR Sats GPS` | column names from EdgeTX sensor names; synthetic only |
| Raw CRSF stream | `LINK_STATISTICS` (0x14) | CRC-8/DVB-S2 check value; synthetic frames |

Known limits:

- Units are receiver-specific in places. RADIO_STATUS/RAD/`radio_status` are converted
  with the SiK formula (`dBm = value/1.9 - 127`); other radios that send RADIO_STATUS
  (for example ExpressLRS in MAVLink mode) use other scales. ArduPilot `RSSI.RXRSSI`
  and MAVLink `RC_CHANNELS.rssi` are kept as percent, not dBm.
- `GPS_RAW_INT` reports satellites *visible*, stored as satellites used.
- tlog sequence loss counts frames from the vehicle's system id (first non-GCS
  heartbeat), so it measures the downlink as seen by the ground station.
- EdgeTX times are the radio's clock, often local time.
- Newer PX4 `telemetry_status` (MAVLink counters) is not read.

## Untrusted input

Every parser works on a byte slice with bounds-checked reads (`clippy::indexing_slicing`
is denied), never panics, caps input size, records, formats, fields, warnings and
aligned rows (`Limits`), and on corrupt data resynchronises (sync marker, message header
or CRC) or stops with a warning, keeping what was read. Tests feed every truncation,
random mutations and random bytes to all parsers in debug builds (overflow checks on).

## Conversion gaps

`LinkTelemetry` and `GnssStatus` have no "unknown" for SNR, RSSI, C/N0 and HDOP. Link
samples without LQ or packet counters are skipped; missing SNR/C/N0 are filled with
values at the top of link-health's ramps (neutral) and missing RSSI with a constant, and
every fill is counted in `ConvertStats` and printed by the CLI.
