# report: what it computes and the `report.json` schema

The report crate adds no physical model. It restates the output of `link-health` and
draws it. See `crates/link-health/MODELS.md` for the score and the likely-cause rules.

## Summary

- Longest episode: greatest `end - start`; ties keep the earliest.
- `degraded_s`: sum of episode durations. Episodes on different links can overlap in
  time, so this can exceed the wall time.
- Headline wording: "likely cause X, confidence 0.N" (rule R14); `Unknown` is written as
  "likely cause not determined".

## Charts

- Inline SVG written by `src/svg.rs`; no scripts and no external assets, so the file
  prints to PDF from a browser.
- One y-axis per panel: score and link quality share a 0 to 100 panel; SNR (or C/N0 for
  GNSS) has its own panel on the same time axis.
- Long series are thinned to about 700 points per line by keeping the lowest and highest
  value in each bucket, so short dips stay visible (tested). Lines break across data gaps
  longer than 5 s or 1 % of the span.
- Site sketch: equirectangular projection around the mean of all plotted points, in
  metres, north up. Good to well under 1 % over a few kilometres; it is a sketch, not a
  map, and an episode's mark is where the vehicle was, not where a source is.
- Dates: Unix time to UTC with the `civil_from_days` algorithm (H. Hinnant). Checked
  against 1970-01-01, 2000-02-29 and 2027-01-15 08:00:00 (1 800 000 000 s).

## `report.json` (schema id `rfn-link-health-report/v1`)

Top-level keys:

| Key | Content |
|---|---|
| `schema` | `"rfn-link-health-report/v1"`; `parse_json` refuses any other value |
| `summary` | `headline`, `episode_count`, `degraded_s`, `longest` (id, vehicle, subject, band, duration_s, likely_cause, confidence), `by_cause[]` |
| `meta` | title, operator, vehicles[], scenario, start_unix_ns, end_unix_ns, data_sources[], synthetic, notes |
| `links[]` | vehicle, subject, band, label, `points[]` (`link_health::TimelinePoint`: t_unix_ns, score, raw_score, state, cause, confidence and the inputs; absent inputs are omitted) |
| `episodes[]` | `link_health::Episode`: id, vehicle, subject, band, start/end_unix_ns, open, min_score, worst_state, likely_cause, confidence, runner_up, evidence[] (cause, weight, text), node_data_used, mean_position |
| `evaluation` | `link_health::Evaluation` or null |
| `map_points[]` | label, kind (`Node`, `GroundStation`, `Other`), position |
| `thresholds` | degraded_below, critical_below, lost_below |

Enums are written as their Rust variant names (`"WidebandNoise"`); a link subject is
`{"Link": "Control"}` and GNSS is `"Gnss"`. Times are Unix nanoseconds as integers.
Numbers are written and read back exactly (`serde_json` with `float_roundtrip`). Adding
a key is not a breaking change; renaming or removing one bumps the schema suffix.

## Wording

"Likely cause", "interference", "detection". The report never states a cause as fact
and never certifies a link against interference. Suggestions per cause are general
starting points. All text placed in the HTML is escaped (tested with markup in every
text field).
