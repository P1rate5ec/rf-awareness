//! `sim export`: one self-contained HTML file that replays a run from `file://`
//! (recipe in web/README.md, "Single-file export").

use std::collections::BTreeMap;
use std::path::Path;

use anyhow::{Context, anyhow, bail};
use serde_json::{Map, Value, json};
use simkit::{Frame, LogEvent, Registry, Scenario};

use crate::runner::{self, RunItem, RunOptions, Summary};
use crate::web::WebAssets;

const ASSETS_OPEN: &str = "<!--SIM:ASSETS-->";
const ASSETS_CLOSE: &str = "<!--/SIM:ASSETS-->";

/// Options of `sim export`.
#[derive(Clone, Copy, Debug)]
pub struct ExportOptions {
    pub run: RunOptions,
    /// Keep at most about this many frames (every k-th, and always the last).
    /// `0` keeps every frame.
    pub max_frames: usize,
}

/// What `sim export` reports.
#[derive(Clone, Debug)]
pub struct ExportReport {
    pub summary: Summary,
    pub frames_run: u64,
    pub frames_kept: u64,
    /// Every `keep_every`-th frame was kept.
    pub keep_every: u64,
    pub fields: usize,
    pub has_report: bool,
    pub bytes: u64,
}

/// Runs the scenario and returns the HTML text and a report of what went in.
pub fn export_html(
    scenario: &Scenario,
    registry: &Registry,
    cache_dir: Option<&Path>,
    assets: &WebAssets,
    opts: ExportOptions,
) -> anyhow::Result<(String, ExportReport)> {
    let total = runner::expected_frames(scenario, opts.run.until_s).max(1);
    let keep_every = if opts.max_frames == 0 {
        1
    } else {
        total.div_ceil(opts.max_frames as u64).max(1)
    };

    let mut kept: Vec<Value> = Vec::new();
    let mut index = 0u64;
    // Events of frames that are dropped move to the next kept frame, with their own
    // times, so the event log of the export is complete.
    let mut carried: Vec<LogEvent> = Vec::new();
    let mut last_dropped: Option<Frame> = None;
    let result = runner::run(scenario, registry, cache_dir, opts.run, |item| {
        let RunItem::Frame(frame) = item else {
            return Ok(());
        };
        index += 1;
        if index % keep_every == 0 {
            kept.push(thin_frame(frame, &mut carried)?);
            last_dropped = None;
        } else {
            carried.extend(frame.events.iter().cloned());
            last_dropped = Some(frame.clone());
        }
        Ok(())
    })?;
    // The last frame of the run is always kept.
    if let Some(mut f) = last_dropped.take() {
        // Its own events are already in `carried`.
        f.events.clear();
        kept.push(thin_frame(&f, &mut carried)?);
    }
    if kept.is_empty() {
        bail!("the run produced no frames");
    }

    let mut fields = Map::new();
    for (id, snaps) in &result.fields {
        let mut grids = Vec::with_capacity(snaps.len());
        for s in snaps {
            let mut g = serde_json::to_value(&s.grid)?;
            round_numbers(&mut g, 6);
            if let Value::Object(m) = &mut g {
                m.insert("updated_t_ms".to_owned(), json!(s.updated_t_ms));
            }
            grids.push(g);
        }
        // One grid is embedded as an object, several as an array (web/README.md).
        let v = if grids.len() == 1 {
            grids.remove(0)
        } else {
            Value::Array(grids)
        };
        fields.insert(id.clone(), v);
    }

    let mut files = BTreeMap::new();
    for path in assets.list() {
        let ext = path.rsplit('.').next().unwrap_or("");
        if !matches!(ext, "js" | "mjs" | "css" | "geojson") || path == "boot.js" {
            continue;
        }
        let text = assets
            .text(&path)
            .ok_or_else(|| anyhow!("dashboard file {path} is not UTF-8 text"))?;
        files.insert(path, text);
    }
    for needed in ["js/main.js", "styles.css", "vendor/maplibre-gl.mjs"] {
        if !files.contains_key(needed) {
            bail!("dashboard file {needed} is missing from the web directory");
        }
    }

    let mut meta = serde_json::to_value(&result.meta)?;
    if let Value::Object(m) = &mut meta {
        // A recording cannot load another scenario.
        m.remove("scenarios");
    }
    let report_html = result
        .artifacts
        .iter()
        .find(|a| a.name == "report.html")
        .map(|a| String::from_utf8_lossy(&a.bytes).into_owned());
    let has_report = report_html.is_some();

    let mut embed = Map::new();
    embed.insert("meta".to_owned(), meta);
    embed.insert("frames".to_owned(), Value::Array(kept));
    embed.insert("fields".to_owned(), Value::Object(fields));
    if let Some(r) = report_html {
        embed.insert("report_html".to_owned(), Value::String(r));
    }
    embed.insert("files".to_owned(), serde_json::to_value(&files)?);
    let frames_kept = embed
        .get("frames")
        .and_then(Value::as_array)
        .map_or(0, Vec::len) as u64;

    let index_html = assets
        .text("index.html")
        .context("index.html is missing from the web directory")?;
    let boot = assets
        .text("boot.js")
        .context("boot.js is missing from the web directory")?;
    let html = assemble(&index_html, &boot, &Value::Object(embed))?;
    let report = ExportReport {
        frames_run: result.summary.frames,
        frames_kept,
        keep_every,
        fields: result.fields.len(),
        has_report,
        bytes: html.len() as u64,
        summary: result.summary,
    };
    Ok((html, report))
}

/// Replaces the `SIM:ASSETS` block of `index.html` with the embed object and boot script.
pub fn assemble(index_html: &str, boot_js: &str, embed: &Value) -> anyhow::Result<String> {
    let start = index_html
        .find(ASSETS_OPEN)
        .ok_or_else(|| anyhow!("index.html has no {ASSETS_OPEN} marker"))?;
    let end = index_html[start..]
        .find(ASSETS_CLOSE)
        .map(|i| start + i + ASSETS_CLOSE.len())
        .ok_or_else(|| anyhow!("index.html has no {ASSETS_CLOSE} marker"))?;
    // Inside a script element only "</script" and "<!--" matter; writing every "<" as
    // \u003c covers both. U+2028 and U+2029 are escaped for older JavaScript parsers.
    let json = serde_json::to_string(embed)?
        .replace('<', "\\u003c")
        .replace('\u{2028}', "\\u2028")
        .replace('\u{2029}', "\\u2029");
    let boot = boot_js
        .replace("</script", "<\\/script")
        .replace("<!--", "<\\!--");
    let mut out = String::with_capacity(index_html.len() + json.len() + boot.len() + 64);
    out.push_str(&index_html[..start]);
    out.push_str("<script>window.__SIM_EMBED__ = ");
    out.push_str(&json);
    out.push_str(";</script>\n<script>");
    out.push_str(&boot);
    out.push_str("</script>");
    out.push_str(&index_html[end..]);
    Ok(out)
}

/// A frame as compact JSON: carried events first, numbers cut to 9 significant digits.
fn thin_frame(frame: &Frame, carried: &mut Vec<LogEvent>) -> anyhow::Result<Value> {
    let mut v = if carried.is_empty() {
        serde_json::to_value(frame)?
    } else {
        let mut f = frame.clone();
        let mut events = std::mem::take(carried);
        events.append(&mut f.events);
        f.events = events;
        serde_json::to_value(&f)?
    };
    round_numbers(&mut v, 9);
    Ok(v)
}

/// Rounds every non-integer number to `digits` significant digits, to keep the file
/// small. Nine digits keep a latitude to about a centimetre.
fn round_numbers(v: &mut Value, digits: usize) {
    match v {
        Value::Number(n) if n.is_f64() => {
            if let Some(x) = n.as_f64() {
                let short = format!("{:.*e}", digits.saturating_sub(1), x)
                    .parse::<f64>()
                    .ok()
                    .and_then(serde_json::Number::from_f64);
                if let Some(s) = short {
                    *n = s;
                }
            }
        }
        Value::Array(a) => a.iter_mut().for_each(|x| round_numbers(x, digits)),
        Value::Object(o) => o.values_mut().for_each(|x| round_numbers(x, digits)),
        _ => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rounding_keeps_small_and_large_numbers() {
        let mut v =
            json!({"a": 43.851_234_567_891_23, "b": 1.234_567_890_123e-9, "c": 12, "d": [0.1]});
        round_numbers(&mut v, 9);
        assert_eq!(v["a"], json!(43.851_234_6));
        assert_eq!(v["b"], json!(1.234_567_89e-9));
        assert_eq!(v["c"], json!(12));
        assert_eq!(v["d"][0], json!(0.1));
    }

    #[test]
    fn assemble_replaces_block_and_escapes() {
        let html = "<head>\n<!--SIM:ASSETS-->\n<script src=\"boot.js\" defer></script>\n<!--/SIM:ASSETS-->\n</head>";
        let out = assemble(html, "boot();", &json!({"x": "</script><b>"})).unwrap();
        assert!(!out.contains("boot.js"));
        assert!(out.contains("window.__SIM_EMBED__ = {\"x\":\"\\u003c/script>\\u003cb>\"};"));
        assert!(out.contains("<script>boot();</script>"));
        assert_eq!(out.matches("</script>").count(), 2);
    }
}
