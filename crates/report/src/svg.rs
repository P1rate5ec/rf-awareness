//! Inline SVG charts, drawn as plain strings. Static (print-friendly): no scripts.
//!
//! Chart rules followed here: one y-axis per panel (score and link quality share the
//! 0 to 100 panel; SNR or C/N0 gets its own panel on the same time axis), 2 px lines,
//! recessive grid, labels in text ink, a legend when a panel has two series, and
//! episodes shaded in neutral grey with their number.

use crate::text::{clock, esc};
use crate::{LinkTimeline, MapPointKind, ReportInput, ScoreThresholds};
use link_health::{Episode, LatLon, TimelinePoint};
use rfn_types::HealthSubject;

const INK: &str = "#191919";
const INK2: &str = "#666666";
const GRID: &str = "#e7e7e7";
const AXIS: &str = "#c2c2c2";
const BLUE: &str = "#257de0";
const ORANGE: &str = "#f47230";
const AQUA: &str = "#00b894";
const FONT: &str = "font-family=\"system-ui, -apple-system, 'Segoe UI', sans-serif\"";

type Series = Vec<(f64, f64)>;

/// Split a series where samples are further apart than `gap_s`, then thin each piece
/// to about `max_points` by keeping the lowest and highest value of every bucket (so
/// short dips survive).
fn segments(series: &Series, gap_s: f64, max_points: usize) -> Vec<Series> {
    let mut segs: Vec<Series> = Vec::new();
    for &(t, v) in series {
        match segs.last_mut() {
            Some(seg) if seg.last().is_some_and(|l| t - l.0 <= gap_s) => seg.push((t, v)),
            _ => segs.push(vec![(t, v)]),
        }
    }
    let total = series.len().max(1);
    segs.into_iter()
        .map(|seg| {
            let budget = (max_points * seg.len() / total).max(4);
            if seg.len() <= budget {
                return seg;
            }
            let chunk = (2 * seg.len()).div_ceil(budget).max(2);
            let mut out = Series::new();
            for c in seg.chunks(chunk) {
                let mut lo = c[0];
                let mut hi = c[0];
                for &p in c {
                    if p.1 < lo.1 {
                        lo = p;
                    }
                    if p.1 > hi.1 {
                        hi = p;
                    }
                }
                if lo.0 <= hi.0 {
                    out.push(lo);
                    if hi.0 != lo.0 {
                        out.push(hi);
                    }
                } else {
                    out.push(hi);
                    out.push(lo);
                }
            }
            out
        })
        .collect()
}

fn nice_time_step(span_s: f64) -> f64 {
    const STEPS: [f64; 13] = [
        1.0, 2.0, 5.0, 10.0, 15.0, 30.0, 60.0, 120.0, 300.0, 600.0, 900.0, 1800.0, 3600.0,
    ];
    STEPS
        .iter()
        .copied()
        .find(|s| span_s / s <= 10.0)
        .unwrap_or(7200.0)
}

/// A "nice" step (1, 2 or 5 times a power of ten) giving at most `max_ticks` ticks.
fn nice_step(span: f64, max_ticks: f64) -> f64 {
    if span.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater) {
        return 1.0;
    }
    let raw = span / max_ticks;
    let mag = 10f64.powf(raw.log10().floor());
    for m in [1.0, 2.0, 5.0, 10.0] {
        if m * mag >= raw {
            return m * mag;
        }
    }
    10.0 * mag
}

#[derive(Clone, Copy)]
struct Panel {
    x0: f64,
    w: f64,
    y0: f64,
    h: f64,
    v_min: f64,
    v_max: f64,
    t_span: f64,
}

impl Panel {
    fn x(&self, t: f64) -> f64 {
        self.x0 + (t / self.t_span).clamp(0.0, 1.0) * self.w
    }
    fn y(&self, v: f64) -> f64 {
        let f = ((v - self.v_min) / (self.v_max - self.v_min)).clamp(0.0, 1.0);
        self.y0 + self.h * (1.0 - f)
    }
    fn frame(&self, out: &mut String, step: f64, t_step: f64) {
        let mut v = (self.v_min / step).ceil() * step;
        while v <= self.v_max + 1e-9 {
            let y = self.y(v);
            out.push_str(&format!(
                "<line x1=\"{:.1}\" y1=\"{y:.1}\" x2=\"{:.1}\" y2=\"{y:.1}\" stroke=\"{GRID}\" stroke-width=\"1\"/>\
                 <text x=\"{:.1}\" y=\"{:.1}\" text-anchor=\"end\" font-size=\"11\" fill=\"{INK2}\">{v:.0}</text>",
                self.x0,
                self.x0 + self.w,
                self.x0 - 6.0,
                y + 4.0
            ));
            v += step;
        }
        let mut t = 0.0;
        while t <= self.t_span + 1e-9 {
            let x = self.x(t);
            out.push_str(&format!(
                "<line x1=\"{x:.1}\" y1=\"{:.1}\" x2=\"{x:.1}\" y2=\"{:.1}\" stroke=\"{GRID}\" stroke-width=\"1\"/>",
                self.y0,
                self.y0 + self.h
            ));
            t += t_step;
        }
        out.push_str(&format!(
            "<line x1=\"{:.1}\" y1=\"{:.1}\" x2=\"{:.1}\" y2=\"{:.1}\" stroke=\"{AXIS}\" stroke-width=\"1\"/>",
            self.x0,
            self.y0 + self.h,
            self.x0 + self.w,
            self.y0 + self.h
        ));
    }
    fn line(&self, out: &mut String, series: &Series, color: &str, gap_s: f64) {
        for seg in segments(series, gap_s, 700) {
            if seg.len() == 1 {
                out.push_str(&format!(
                    "<circle cx=\"{:.1}\" cy=\"{:.1}\" r=\"1.5\" fill=\"{color}\"/>",
                    self.x(seg[0].0),
                    self.y(seg[0].1)
                ));
                continue;
            }
            let pts: Vec<String> = seg
                .iter()
                .map(|(t, v)| format!("{:.1},{:.1}", self.x(*t), self.y(*v)))
                .collect();
            out.push_str(&format!(
                "<polyline fill=\"none\" stroke=\"{color}\" stroke-width=\"2\" stroke-linejoin=\"round\" stroke-linecap=\"round\" points=\"{}\"/>",
                pts.join(" ")
            ));
        }
    }
}

fn series_of(
    points: &[TimelinePoint],
    t0_ns: u64,
    f: impl Fn(&TimelinePoint) -> Option<f64>,
) -> Series {
    points
        .iter()
        .filter(|p| p.t_unix_ns >= t0_ns)
        .filter_map(|p| Some(((p.t_unix_ns - t0_ns) as f64 / 1e9, f(p)?)))
        .filter(|(_, v)| v.is_finite())
        .collect()
}

/// Timeline chart of one link: score (and link quality) on a 0 to 100 panel, SNR or
/// C/N0 on a second panel with the same time axis, episodes shaded and numbered.
pub fn timeline_chart(
    link: &LinkTimeline,
    episodes: &[&Episode],
    thresholds: &ScoreThresholds,
    t0_ns: u64,
    t1_ns: u64,
    title: &str,
) -> String {
    let (w, ml, mr) = (920.0, 48.0, 14.0);
    let (top, ha, gap, hb, bottom) = (40.0, 150.0, 36.0, 96.0, 40.0);
    let h = top + ha + gap + hb + bottom;
    let t_span = (t1_ns.saturating_sub(t0_ns) as f64 / 1e9).max(1.0);
    let gap_s = (t_span / 100.0).max(5.0);
    let is_gnss = link.subject == HealthSubject::Gnss;

    let score = series_of(&link.points, t0_ns, |p| Some(p.score));
    let lq = series_of(&link.points, t0_ns, |p| p.lq_pct);
    let second = if is_gnss {
        series_of(&link.points, t0_ns, |p| p.cn0_dbhz)
    } else {
        series_of(&link.points, t0_ns, |p| p.snr_db)
    };
    let (second_name, second_unit) = if is_gnss {
        ("Mean C/N0 of satellites in use", "dB-Hz")
    } else {
        ("SNR", "dB")
    };

    let pa = Panel {
        x0: ml,
        w: w - ml - mr,
        y0: top,
        h: ha,
        v_min: 0.0,
        v_max: 100.0,
        t_span,
    };
    let lo = second.iter().map(|x| x.1).fold(f64::MAX, f64::min);
    let hi = second.iter().map(|x| x.1).fold(f64::MIN, f64::max);
    let (lo, hi) = if second.is_empty() {
        (0.0, 10.0)
    } else {
        (lo, hi)
    };
    let step_b = nice_step((hi - lo).max(5.0), 4.0);
    let v_min = (lo / step_b).floor() * step_b;
    let mut v_max = (hi / step_b).ceil() * step_b;
    if v_max <= v_min {
        v_max = v_min + step_b;
    }
    let pb = Panel {
        y0: top + ha + gap,
        h: hb,
        v_min,
        v_max,
        ..pa
    };

    let mut s = format!(
        "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 0 {w:.0} {h:.0}\" role=\"img\" {FONT} class=\"chart\">\
         <title>{}</title>",
        esc(title)
    );

    // Episode bands behind everything, numbered above the top panel.
    let mut last_label_x = f64::MIN;
    let mut raised = false;
    for e in episodes {
        let a = e.start_unix_ns.saturating_sub(t0_ns) as f64 / 1e9;
        let b = e.end_unix_ns.saturating_sub(t0_ns) as f64 / 1e9;
        let (xa, xb) = (pa.x(a), pa.x(b).max(pa.x(a) + 2.0));
        s.push_str(&format!(
            "<rect x=\"{xa:.1}\" y=\"{:.1}\" width=\"{:.1}\" height=\"{:.1}\" fill=\"{INK}\" fill-opacity=\"0.08\"/>",
            top,
            xb - xa,
            ha + gap + hb
        ));
        let cx = (xa + xb) / 2.0;
        raised = cx - last_label_x < 30.0 && !raised;
        last_label_x = cx;
        s.push_str(&format!(
            "<text x=\"{cx:.1}\" y=\"{:.1}\" text-anchor=\"middle\" font-size=\"11\" font-weight=\"600\" fill=\"{INK}\">E{}</text>",
            if raised { top - 16.0 } else { top - 5.0 },
            e.id
        ));
    }

    let t_step = nice_time_step(t_span);
    pa.frame(&mut s, 25.0, t_step);
    pb.frame(&mut s, step_b, t_step);

    // State thresholds on the score panel.
    for (v, name) in [
        (thresholds.degraded_below, "Degraded below"),
        (thresholds.critical_below, "Critical below"),
    ] {
        let y = pa.y(v);
        s.push_str(&format!(
            "<line x1=\"{:.1}\" y1=\"{y:.1}\" x2=\"{:.1}\" y2=\"{y:.1}\" stroke=\"{AXIS}\" stroke-width=\"1\" stroke-dasharray=\"4 3\"/>\
             <text x=\"{:.1}\" y=\"{:.1}\" text-anchor=\"end\" font-size=\"10\" fill=\"{INK2}\">{name} {v:.0}</text>",
            pa.x0,
            pa.x0 + pa.w,
            pa.x0 + pa.w - 4.0,
            y - 3.0
        ));
    }

    if !lq.is_empty() {
        pa.line(&mut s, &lq, ORANGE, gap_s);
    }
    pa.line(&mut s, &score, BLUE, gap_s);
    pb.line(&mut s, &second, AQUA, gap_s);

    // Legend (two series) or a plain title (one series), in text ink.
    let ly = 14.0;
    s.push_str(&format!(
        "<line x1=\"{:.1}\" y1=\"{:.1}\" x2=\"{:.1}\" y2=\"{:.1}\" stroke=\"{BLUE}\" stroke-width=\"2\"/>\
         <text x=\"{:.1}\" y=\"{:.1}\" font-size=\"11\" fill=\"{INK2}\">Health score (0 to 100)</text>",
        ml,
        ly - 4.0,
        ml + 18.0,
        ly - 4.0,
        ml + 23.0,
        ly
    ));
    if !lq.is_empty() {
        s.push_str(&format!(
            "<line x1=\"{:.1}\" y1=\"{:.1}\" x2=\"{:.1}\" y2=\"{:.1}\" stroke=\"{ORANGE}\" stroke-width=\"2\"/>\
             <text x=\"{:.1}\" y=\"{:.1}\" font-size=\"11\" fill=\"{INK2}\">Link quality (%)</text>",
            ml + 170.0,
            ly - 4.0,
            ml + 188.0,
            ly - 4.0,
            ml + 193.0,
            ly
        ));
    }
    s.push_str(&format!(
        "<line x1=\"{:.1}\" y1=\"{:.1}\" x2=\"{:.1}\" y2=\"{:.1}\" stroke=\"{AQUA}\" stroke-width=\"2\"/>\
         <text x=\"{:.1}\" y=\"{:.1}\" font-size=\"11\" fill=\"{INK2}\">{} ({})</text>",
        ml,
        pb.y0 - 12.0,
        ml + 18.0,
        pb.y0 - 12.0,
        ml + 23.0,
        pb.y0 - 8.0,
        esc(second_name),
        esc(second_unit)
    ));
    if second.is_empty() {
        s.push_str(&format!(
            "<text x=\"{:.1}\" y=\"{:.1}\" text-anchor=\"middle\" font-size=\"11\" fill=\"{INK2}\">no data</text>",
            pb.x0 + pb.w / 2.0,
            pb.y0 + pb.h / 2.0
        ));
    }

    // Time axis labels under the lower panel.
    let mut t = 0.0;
    while t <= t_span + 1e-9 {
        s.push_str(&format!(
            "<text x=\"{:.1}\" y=\"{:.1}\" text-anchor=\"middle\" font-size=\"11\" fill=\"{INK2}\">{}</text>",
            pb.x(t),
            pb.y0 + pb.h + 15.0,
            clock(t)
        ));
        t += t_step;
    }
    s.push_str(&format!(
        "<text x=\"{:.1}\" y=\"{:.1}\" text-anchor=\"middle\" font-size=\"11\" fill=\"{INK2}\">Time since start (min:s)</text></svg>",
        ml + pa.w / 2.0,
        h - 6.0
    ));
    s
}

/// Site sketch: where episodes happened relative to the sensor nodes, on a local flat
/// projection in metres (north up). `None` when there is nothing to place.
pub fn site_sketch(input: &ReportInput) -> Option<String> {
    let eps: Vec<(&Episode, LatLon)> = input
        .episodes
        .iter()
        .filter_map(|e| Some((e, e.mean_position?)))
        .collect();
    if eps.is_empty() && input.map_points.is_empty() {
        return None;
    }
    // Flight track: the timeline with the most logged positions.
    let track: Vec<LatLon> = input
        .links
        .iter()
        .map(|l| {
            l.points
                .iter()
                .filter_map(|p| p.position)
                .collect::<Vec<_>>()
        })
        .max_by_key(Vec::len)
        .unwrap_or_default();
    let track: Vec<LatLon> = track
        .iter()
        .step_by((track.len() / 400).max(1))
        .copied()
        .collect();

    let all: Vec<LatLon> = eps
        .iter()
        .map(|x| x.1)
        .chain(input.map_points.iter().map(|m| m.position))
        .chain(track.iter().copied())
        .collect();
    let n = all.len() as f64;
    let lat0 = all.iter().map(|p| p.lat_deg).sum::<f64>() / n;
    let lon0 = all.iter().map(|p| p.lon_deg).sum::<f64>() / n;
    let m_per_deg = link_health::geo::EARTH_RADIUS_M.to_radians();
    let east = |p: &LatLon| (p.lon_deg - lon0) * lat0.to_radians().cos() * m_per_deg;
    let north = |p: &LatLon| (p.lat_deg - lat0) * m_per_deg;
    let half = all
        .iter()
        .map(|p| east(p).abs().max(north(p).abs()))
        .fold(50.0, f64::max);

    let (w, h, pad): (f64, f64, f64) = (560.0, 420.0, 56.0);
    let scale = ((w - 2.0 * pad) / 2.0).min((h - 2.0 * pad) / 2.0) / half;
    let px = |p: &LatLon| w / 2.0 + east(p) * scale;
    let py = |p: &LatLon| h / 2.0 - north(p) * scale;

    let mut s = format!(
        "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 0 {w:.0} {h:.0}\" role=\"img\" {FONT} class=\"sketch\">\
         <title>Site sketch</title>\
         <rect x=\"0.5\" y=\"0.5\" width=\"{:.0}\" height=\"{:.0}\" fill=\"#ffffff\" stroke=\"{GRID}\"/>",
        w - 1.0,
        h - 1.0
    );
    if track.len() >= 2 {
        let pts: Vec<String> = track
            .iter()
            .map(|p| format!("{:.1},{:.1}", px(p), py(p)))
            .collect();
        s.push_str(&format!(
            "<polyline fill=\"none\" stroke=\"{AXIS}\" stroke-width=\"1.5\" points=\"{}\"/>",
            pts.join(" ")
        ));
    }
    for m in &input.map_points {
        let (x, y) = (px(&m.position), py(&m.position));
        match m.kind {
            MapPointKind::Node => s.push_str(&format!(
                "<rect x=\"{:.1}\" y=\"{:.1}\" width=\"10\" height=\"10\" fill=\"{INK2}\" stroke=\"#ffffff\" stroke-width=\"2\"/>",
                x - 5.0,
                y - 5.0
            )),
            MapPointKind::GroundStation => s.push_str(&format!(
                "<path d=\"M{:.1},{:.1} l6,11 l-12,0 z\" fill=\"{INK}\" stroke=\"#ffffff\" stroke-width=\"2\"/>",
                x,
                y - 6.0
            )),
            MapPointKind::Other => s.push_str(&format!(
                "<circle cx=\"{x:.1}\" cy=\"{y:.1}\" r=\"4\" fill=\"none\" stroke=\"{INK2}\" stroke-width=\"1.5\"/>"
            )),
        }
        s.push_str(&format!(
            "<text x=\"{:.1}\" y=\"{:.1}\" font-size=\"11\" fill=\"{INK2}\">{}</text>",
            x + 9.0,
            y + 15.0,
            esc(&m.label)
        ));
    }
    for (e, p) in &eps {
        let (x, y) = (px(p), py(p));
        s.push_str(&format!(
            "<circle cx=\"{x:.1}\" cy=\"{y:.1}\" r=\"6\" fill=\"{BLUE}\" stroke=\"#ffffff\" stroke-width=\"2\"/>\
             <text x=\"{:.1}\" y=\"{:.1}\" font-size=\"11\" font-weight=\"600\" fill=\"{INK}\">E{}</text>",
            x + 9.0,
            y - 6.0,
            e.id
        ));
    }
    // Scale bar and north mark.
    let bar_m = {
        let step = nice_step(half * 2.0, 4.0);
        if step >= 1.0 { step } else { 1.0 }
    };
    let bar_px = bar_m * scale;
    let bar_label = if bar_m >= 1000.0 {
        format!("{:.0} km", bar_m / 1000.0)
    } else {
        format!("{bar_m:.0} m")
    };
    s.push_str(&format!(
        "<line x1=\"16\" y1=\"{:.1}\" x2=\"{:.1}\" y2=\"{:.1}\" stroke=\"{INK}\" stroke-width=\"2\"/>\
         <text x=\"16\" y=\"{:.1}\" font-size=\"11\" fill=\"{INK2}\">{}</text>\
         <text x=\"{:.1}\" y=\"20\" text-anchor=\"end\" font-size=\"11\" fill=\"{INK2}\">North is up</text>",
        h - 14.0,
        16.0 + bar_px,
        h - 14.0,
        h - 20.0,
        esc(&bar_label),
        w - 12.0
    ));
    // Legend, in text ink beside each mark.
    s.push_str(&format!(
        "<circle cx=\"22\" cy=\"18\" r=\"6\" fill=\"{BLUE}\" stroke=\"#ffffff\" stroke-width=\"2\"/>\
         <text x=\"34\" y=\"22\" font-size=\"11\" fill=\"{INK2}\">Episode (mean position)</text>\
         <rect x=\"17\" y=\"31\" width=\"10\" height=\"10\" fill=\"{INK2}\"/>\
         <text x=\"34\" y=\"40\" font-size=\"11\" fill=\"{INK2}\">Sensor node</text>\
         <line x1=\"14\" y1=\"54\" x2=\"30\" y2=\"54\" stroke=\"{AXIS}\" stroke-width=\"1.5\"/>\
         <text x=\"34\" y=\"58\" font-size=\"11\" fill=\"{INK2}\">Flight track</text></svg>"
    ));
    Some(s)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn thinning_keeps_short_dips() {
        let mut series: Series = (0..10_000).map(|i| (f64::from(i) * 0.1, 95.0)).collect();
        series[4321].1 = 3.0;
        let segs = segments(&series, 5.0, 700);
        assert_eq!(segs.len(), 1);
        assert!(segs[0].len() <= 800, "{}", segs[0].len());
        assert!(segs[0].iter().any(|p| p.1 == 3.0));
        assert!(segs[0].windows(2).all(|w| w[0].0 < w[1].0));
    }

    #[test]
    fn gaps_split_the_line() {
        let series: Series = vec![(0.0, 1.0), (1.0, 1.0), (30.0, 1.0), (31.0, 1.0)];
        assert_eq!(segments(&series, 5.0, 700).len(), 2);
    }

    #[test]
    fn nice_steps() {
        assert_eq!(nice_step(40.0, 4.0), 10.0);
        assert_eq!(nice_step(7.0, 4.0), 2.0);
        assert_eq!(nice_time_step(300.0), 30.0);
    }
}
