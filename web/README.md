# Simulation dashboard (`web/`)

One page that shows any simulation run on a real map of the Earth. It is driven only by
the frame contract in [`docs/sim-platform.md`](../docs/sim-platform.md), so a new module
appears on the map, in the panels and in the charts without changes here.

Simulation only. Nothing in this directory transmits anything. An "interference source"
on the map is a number in the model.

## No build step (differs from ADR 0002)

[ADR 0002](../docs/adr/0002-dashboard.md) proposes TypeScript with Vite. For this
dashboard the decision is **plain ES modules with JSDoc types and no build step**, because:

- the `sim` binary serves this directory as static files, exactly as it is on disk;
- `sim export --html` embeds the same files into one HTML file that replays without a
  server, which is simple only if the files need no bundler;
- there is no npm dependency tree to audit: the one library, MapLibre GL JS, is vendored
  (see [`vendor/README.md`](vendor/README.md)).

Types are JSDoc (`// @ts-check` at the top of each module; the frame types are in
`js/store.js`). An editor checks them; nothing has to be compiled.

## Layout

| File | Role |
|---|---|
| `index.html` | Page structure. No inline scripts, styles or event handlers. |
| `styles.css` | All styling, dark and light. |
| `boot.js` | Classic script that starts the app, served or embedded. |
| `mock.js` | Built-in demo data (Ajax, Ontario) written from the contract. Placeholder formulas, not the models. |
| `js/main.js` | Start-up, transport, toggles, tabs, theme, report tab. |
| `js/sources.js` | Data sources: embedded, live, replay, mock. |
| `js/store.js` | Current frame and accumulated history; frame types. |
| `js/map.js` | MapLibre map, base layers, simulation layers. |
| `js/fields.js` | Field grid to heat-map overlay and legend. |
| `js/solar.js` | Solar-system inset for `frame: "solar"` entities. |
| `js/charts.js` | Hand-written canvas line and bar charts. |
| `js/panels.js` | Counters, panels, event log, inspector. |
| `js/build.js` | Build tab (drone build configurator). |
| `js/util.js` | DOM, formatting, colours, great-circle maths. |
| `vendor/` | MapLibre GL JS and Natural Earth land outline. |

## Where the data comes from

Checked in this order at start-up:

1. **Embedded**: `window.__SIM_EMBED__` has frames (single-file export).
2. **Live**: `GET /api/sim/meta` answers with JSON within 1.5 s. Frames then come from the
   WebSocket `/ws/sim`; controls go to `POST /api/sim/control`; fields come from
   `GET /api/sim/field/{id}`. The socket reconnects by itself.
3. **Replay**: `?replay=URL` points at a `frames.jsonl`. The "Open replay…" button loads a
   local file at any time.
4. **Mock**: `mock.js`. The header badge says "Demo data (no server)".

URL options: `?source=mock` skips 1 to 3, `?replay=URL` skips the live check,
`?scenario=ajax-busy` (mock with 300 extra entities at 20 frames per second), `?fps=N` and
`?entities=N` (mock), `?theme=dark|light`, `?offline` (never contact a tile server).

In mock mode the browser console shows one 404 for `/api/sim/meta`: that is the live check.

### Embedded data

```js
window.__SIM_EMBED__ = {
  meta:   { /* same object as GET /api/sim/meta */ },
  frames: [ /* Frame objects in time order */ ],   // or one string of JSON lines
  fields: { "interference/ism2400": { /* grid as GET /api/sim/field/{id} */ } },
          // a value may also be an array of grids, each with `updated_t_ms`;
          // the latest one at or before the current time is shown
  report_html: "<!doctype html>…",                 // optional, shown in the Report tab
  files:  { "js/main.js": "…", "styles.css": "…" } // only for the single-file export
};
```

### Single-file export

`index.html` has one marked block:

```html
<!--SIM:ASSETS-->
<link rel="stylesheet" href="vendor/maplibre-gl.css">
<link rel="stylesheet" href="styles.css">
<script src="boot.js" defer></script>
<!--/SIM:ASSETS-->
```

The exporter replaces that whole block with two inline scripts:

```html
<script>window.__SIM_EMBED__ = { meta, frames, fields, files };</script>
<script>/* contents of boot.js */</script>
```

`files` maps every `.js`, `.mjs`, `.css` and `.geojson` path under `web/` (relative, with
`/`, for example `vendor/maplibre-gl.mjs`) to its text. `boot.js` injects the CSS and
loads the modules from `blob:` URLs, rewriting relative imports. Inside the JSON, write
`<` as `\u003c` so no `</script>` can end the block early. The result opens from disk
(`file://`) with no server. Checked with MapLibre 6.23.0: about 1.7 MB plus the frames.

## Conventions the dashboard assumes

Where the contract leaves room, the dashboard does this (the server does not need to
change, but should know):

- **`events`** may be the events new in that frame or a rolling window: duplicates
  (same `t_ms`, module, kind, entity, text) are dropped.
- **The same `t_ms` again** means the server re-sent the current frame with a new `state`
  or `speed` (pause, play, speed change): series keep one point for that time.
- **Time going backwards** (a frame with a lower `t_ms` than the last) means restart or
  seek: charts, trails and the event log start again.
- **Field ids contain `/`** and are sent as path segments:
  `GET /api/sim/field/interference/ism2400`. A field is fetched again when its
  `updated_t_ms` in `frame.fields` changes.
- **`seek`** sends `value` in simulated milliseconds; **`speed`** a number; **`load`** a
  scenario id from `meta.scenarios`. After `load` the dashboard reads `/api/sim/meta`
  again. A WebSocket message `{"type":"meta",…}` is also accepted as new meta; when both
  carry the same meta it is applied once. A meta with another `scenario` id clears the
  layer list and the charts.
- **Replay files** may start with a `{"type":"meta",…}` line; without one, title, origin
  and duration are worked out from the frames.
- **Links** whose two ends are both on Earth are drawn on the map (as a great-circle arc
  above 50 km). A link with either end in the solar frame is listed in the solar inset,
  with `metrics.delay_s` (or `light_time_s`) and `metrics.range_au` when present.
- **Entities above 100 km** (`alt_m`) are drawn at their sub-satellite point and left out
  of "Fit local" and "Follow".
- **Altitude columns** (3D, visible when the map is tilted) use `props.agl_m` when given,
  otherwise `alt_m` minus the lowest entity nearby.
- **Link label**: the first of `score`, `snr_db`, `cn0_dbhz`, `margin_db`, `rssi_dbm`,
  `lq_pct`, `loss_pct`, `delay_s`, `rtt_s` in `metrics`, else the first number.
- **Units** in the inspector are read from key suffixes (`_dbm`, `_db`, `_s`, `_m`, …).
- **`props.cause`** is shown as "Likely cause"; `props.truth_cause` as "Scenario truth".
- **Default charts**: series keys ending in `/score`, then `snr_db`, up to four.
- **Build tab**: the catalogue is read as "every top-level array of objects is a part
  class" (also accepts `{classes: […]}` or `{parts: […]}`); parts need `id` and `name`.
  The request is `{ "selection": { frame, motor, propeller, esc, battery, battery_count,
  flight_controller, companion, payloads: [ids], radios: [{ radio, mode, vehicle_antenna,
  ground_antenna }] }, "conditions": { temperature_c, payload_g, wind_mps } }`. Selection
  keys are the singular of the catalogue keys. The answer is drawn by shape: numbers
  become cards, `warnings` a list (strings or `{severity, text}`), a map of numbers named
  like `*_breakdown*` a bar chart, an array of rows with two or more numeric columns a
  line chart, `vehicle*` raw JSON. A `default_selection` object in the catalogue
  preselects parts, and its `extra_mass_g` sets the extra-payload slider. A
  `metric_order` array of metric keys gives the order of the cards. `report` keys are
  shown as raw JSON. Without the server the tab says so and shows no numbers. `sim serve`
  shapes the `drone-build` report for this in `crates/sim/src/build_api.rs`.
- **Report tab**: live, `GET /api/sim/report` is asked each time the tab opens (the
  report covers the run so far). HTML is shown in a sandboxed frame; a 404 with a JSON
  `error` is shown as "No report for this scenario". The browser console logs that 404.
  An export without `report_html` says the recording has no report.

## Map layers and network use

The base map always works offline: a background, the Natural Earth 1:110m land outline
and a graticule. When a tile server answers, OpenStreetMap raster tiles are switched on,
and hillshade and 3D terrain (AWS Terrain Tiles, terrarium encoding) can be switched on
by hand. A failed tile never breaks the page. No other outside request is made: no
fonts (labels are drawn with local fonts), no analytics.

Viewing positions against a public tile server tells that server roughly where you are
looking. Use `?offline` when that matters.

## Content-Security-Policy

The page works under this header (tested):

```
default-src 'self'; script-src 'self'; style-src 'self';
img-src 'self' data: blob: https://tile.openstreetmap.org https://s3.amazonaws.com;
connect-src 'self' ws: wss: https://tile.openstreetmap.org https://s3.amazonaws.com;
worker-src 'self' blob:; frame-src 'self'; object-src 'none'; base-uri 'none'
```

`sim serve` sends this policy plus `frame-ancestors 'self'` (`crates/sim/src/server.rs`),
and a stricter one with `sandbox` for the report page.

The single-file export needs inline scripts and `blob:` modules by its nature, so it is
meant to be opened from disk, not served under this policy.

## Checking by hand

Serve this directory with any static file server and open it: with no API it runs on the
mock. Chrome, Edge, Firefox and Safari with WebGL 2 are expected to work; without WebGL
the map area says so and the rest of the page still works.

Performance note: with 325 entities at 20 frames per second, headless Chromium with
software rendering (no GPU) drew about 14 frames per second, and about 19 with the data
paused, so the limit there is software WebGL, not the data path. Not yet measured on a
real GPU.
