# Vendored files

Nothing here is edited by hand except as noted. To update, replace the files and this table.

| File | What | Version | Licence | Source |
|---|---|---|---|---|
| `maplibre-gl.mjs` | MapLibre GL JS, ES module build | 6.23.0 | BSD-3-Clause | npm `maplibre-gl@6.23.0`, `dist/maplibre-gl.mjs` |
| `maplibre-gl-worker.mjs` | MapLibre GL JS worker (loaded by the file above from the same directory) | 6.23.0 | BSD-3-Clause | same package, `dist/maplibre-gl-worker.mjs` |
| `maplibre-gl.css` | MapLibre GL JS stylesheet | 6.23.0 | BSD-3-Clause | same package, `dist/maplibre-gl.css` |
| `maplibre-gl.LICENSE.txt` | Licence text for the three files above (includes third-party notices) | 6.23.0 | | same package, `LICENSE.txt` |
| `ne_110m_land.geojson` | Natural Earth 1:110m land polygons | fetched 2026-12-18 | Public domain | `nvkelso/natural-earth-vector`, `geojson/ne_110m_land.geojson` |

Fetched on 2026-12-18 with `npm pack maplibre-gl` (latest on npm that day).

Local changes:

- `maplibre-gl.mjs`, `maplibre-gl-worker.mjs`: the trailing `//# sourceMappingURL=` line
  was removed (the source maps are not vendored). No other change.
- `ne_110m_land.geojson`: coordinates rounded to 0.01 degrees and attributes dropped
  (139 KB down to 87 KB).

Natural Earth: "Made with Natural Earth. Free vector and raster map data @ naturalearthdata.com."
