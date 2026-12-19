//! The HTML report: one self-contained document, inline CSS and SVG, no scripts.

use crate::svg::{site_sketch, timeline_chart};
use crate::text::{
    cause_phrase, clock, duration, esc, state_label, subject_phrase, suggestions, utc,
};
use crate::{ReportInput, summarize};
use link_health::{Episode, Evaluation, cause_label};
use rfn_types::LinkCause;

const CSS: &str = "\
:root{color-scheme:light}\
*{box-sizing:border-box}\
body{margin:0;background:#f9f9f9;color:#191919;font:14px/1.5 system-ui,-apple-system,'Segoe UI',sans-serif}\
main{max-width:1000px;margin:0 auto;padding:28px 24px 48px}\
h1{font-size:24px;margin:0 0 4px}\
h2{font-size:18px;margin:36px 0 10px;padding-top:12px;border-top:1px solid #e7e7e7}\
h3{font-size:14px;margin:20px 0 6px}\
p{margin:6px 0}\
.sub,.note,figcaption{color:#666666;font-size:12.5px}\
.lead{font-size:17px;line-height:1.45;margin:10px 0 14px}\
.banner{border:1px solid #c2c2c2;border-left:4px solid #666666;background:#ffffff;padding:8px 12px;margin:14px 0;font-size:13px}\
.tiles{display:flex;flex-wrap:wrap;gap:12px;margin:12px 0}\
.tile{background:#ffffff;border:1px solid #e7e7e7;border-radius:6px;padding:10px 14px;min-width:150px;flex:1}\
.tile b{display:block;font-size:20px;font-weight:600}\
.tile span{color:#666666;font-size:12px}\
dl.meta{display:grid;grid-template-columns:max-content 1fr;gap:2px 16px;margin:10px 0;font-size:13px}\
dl.meta dt{color:#666666}dl.meta dd{margin:0}\
figure{margin:14px 0 22px;background:#ffffff;border:1px solid #e7e7e7;border-radius:6px;padding:12px 12px 8px;break-inside:avoid}\
svg.chart{width:100%;height:auto;display:block}\
svg.sketch{width:100%;max-width:560px;height:auto;display:block}\
table{border-collapse:collapse;width:100%;background:#ffffff;font-size:12.5px}\
th,td{border:1px solid #e7e7e7;padding:6px 8px;text-align:left;vertical-align:top}\
th{background:#f3f3f3;font-weight:600}\
td.num,th.num{text-align:right;font-variant-numeric:tabular-nums}\
tr{break-inside:avoid}\
td ul{margin:0;padding-left:16px}td li{margin:0 0 4px}\
.tag{display:inline-block;border:1px solid #c2c2c2;border-radius:3px;padding:0 5px;font-size:11px;color:#666666;margin-top:3px}\
footer{margin-top:36px;color:#666666;font-size:12px}\
@media print{body{background:#ffffff}main{max-width:none;padding:0}h2{break-after:avoid}.tile,figure,table{box-shadow:none}}\
@page{margin:14mm}";

fn push(out: &mut String, s: &str) {
    out.push_str(s);
    out.push('\n');
}

fn episode_when(e: &Episode, t0: u64) -> String {
    let a = e.start_unix_ns.saturating_sub(t0) as f64 / 1e9;
    let b = e.end_unix_ns.saturating_sub(t0) as f64 / 1e9;
    format!(
        "{} to {} ({})",
        clock(a),
        clock(b),
        duration(e.duration_s())
    )
}

fn pct(v: Option<f64>) -> String {
    v.map_or("n/a".to_string(), |x| format!("{:.0} %", x * 100.0))
}

fn evaluation_section(out: &mut String, ev: &Evaluation) {
    push(
        out,
        "<section id=\"evaluation\"><h2>Check against known truth</h2>",
    );
    push(
        out,
        &format!(
            "<p>This run came with a truth timeline (what was really degrading each link, as \
             set by the scenario). Over {} of labelled time (all links added together) the reported class matched the \
             truth {:.0} % of the time{}. \"None\" means healthy.</p>",
            esc(&duration(ev.evaluated_s)),
            ev.accuracy * 100.0,
            ev.accuracy_when_degraded.map_or(String::new(), |a| format!(
                ", and {:.0} % of the time during true degradations",
                a * 100.0
            ))
        ),
    );
    push(
        out,
        "<table><thead><tr><th>Class</th><th class=\"num\">True time</th>\
         <th class=\"num\">Reported time</th><th class=\"num\">Precision</th>\
         <th class=\"num\">Recall</th></tr></thead><tbody>",
    );
    for c in &ev.per_class {
        if c.truth_s <= 0.0 && c.predicted_s <= 0.0 {
            continue;
        }
        push(
            out,
            &format!(
                "<tr><td>{}</td><td class=\"num\">{}</td><td class=\"num\">{}</td>\
                 <td class=\"num\">{}</td><td class=\"num\">{}</td></tr>",
                esc(cause_label(c.cause)),
                esc(&duration(c.truth_s)),
                esc(&duration(c.predicted_s)),
                pct(c.precision),
                pct(c.recall)
            ),
        );
    }
    push(out, "</tbody></table>");

    // Confusion matrix, restricted to classes that occur.
    let used: Vec<usize> = (0..ev.classes.len())
        .filter(|i| {
            ev.confusion_s
                .get(*i)
                .is_some_and(|r| r.iter().sum::<f64>() > 0.0)
                || ev
                    .confusion_s
                    .iter()
                    .any(|r| r.get(*i).is_some_and(|v| *v > 0.0))
        })
        .collect();
    if !used.is_empty() {
        push(
            out,
            "<h3>Confusion matrix (seconds; rows are the truth, columns what was reported)</h3>\
             <table><thead><tr><th>Truth</th>",
        );
        for j in &used {
            push(
                out,
                &format!(
                    "<th class=\"num\">{}</th>",
                    esc(cause_label(ev.classes[*j]))
                ),
            );
        }
        push(out, "</tr></thead><tbody>");
        for i in &used {
            push(
                out,
                &format!("<tr><th>{}</th>", esc(cause_label(ev.classes[*i]))),
            );
            for j in &used {
                let v = ev
                    .confusion_s
                    .get(*i)
                    .and_then(|r| r.get(*j))
                    .copied()
                    .unwrap_or(0.0);
                push(out, &format!("<td class=\"num\">{v:.0}</td>"));
            }
            push(out, "</tr>");
        }
        push(out, "</tbody></table>");
    }
    push(
        out,
        "<p class=\"note\">Precision: of the time a class was reported, the share that was \
         right. Recall: of the time a class was truly present, the share that was found. A \
         weak interference that never pushed the score out of Good counts as missed.</p></section>",
    );
}

/// Render the complete HTML document.
#[allow(clippy::too_many_lines)]
pub fn render_html(input: &ReportInput) -> String {
    let m = &input.meta;
    let sum = summarize(input);
    let (t0, t1) = (m.start_unix_ns, m.end_unix_ns.max(m.start_unix_ns));
    let title = if m.title.is_empty() {
        "Link-health report"
    } else {
        &m.title
    };
    let mut o = String::with_capacity(64 * 1024);
    push(&mut o, "<!DOCTYPE html>");
    push(&mut o, "<html lang=\"en\"><head><meta charset=\"utf-8\">");
    push(
        &mut o,
        "<meta name=\"viewport\" content=\"width=device-width, initial-scale=1\">",
    );
    push(&mut o, &format!("<title>{}</title>", esc(title)));
    push(&mut o, &format!("<style>{CSS}</style></head><body><main>"));

    // Header and summary.
    push(&mut o, &format!("<header><h1>{}</h1>", esc(title)));
    push(
        &mut o,
        &format!(
            "<p class=\"sub\">{} · {} · {}</p></header>",
            esc(&m.operator),
            esc(&m.scenario),
            esc(&utc(t0))
        ),
    );
    push(&mut o, "<section id=\"summary\"><h2>Summary</h2>");
    push(
        &mut o,
        &format!("<p class=\"lead\">{}</p>", esc(&sum.headline)),
    );
    if m.synthetic {
        push(
            &mut o,
            "<p class=\"banner\"><strong>Simulated run.</strong> The telemetry and the \
             interference in this report come from a software model. Nothing was \
             transmitted, and the numbers are not measurements of a real flight.</p>",
        );
    }
    push(&mut o, "<div class=\"tiles\">");
    push(
        &mut o,
        &format!(
            "<div class=\"tile\"><b>{}</b><span>degradation episodes</span></div>",
            sum.episode_count
        ),
    );
    push(
        &mut o,
        &format!(
            "<div class=\"tile\"><b>{}</b><span>total time in episodes</span></div>",
            esc(&duration(sum.degraded_s))
        ),
    );
    push(
        &mut o,
        &format!(
            "<div class=\"tile\"><b>{}</b><span>time span covered</span></div>",
            esc(&duration(t1.saturating_sub(t0) as f64 / 1e9))
        ),
    );
    push(
        &mut o,
        &format!(
            "<div class=\"tile\"><b>{}</b><span>links and GNSS receivers scored</span></div></div>",
            input.links.len()
        ),
    );
    if !sum.by_cause.is_empty() {
        push(
            &mut o,
            "<table><thead><tr><th>Likely cause</th><th class=\"num\">Episodes</th><th class=\"num\">Total time</th></tr></thead><tbody>",
        );
        for c in &sum.by_cause {
            push(
                &mut o,
                &format!(
                    "<tr><td>{}</td><td class=\"num\">{}</td><td class=\"num\">{}</td></tr>",
                    esc(cause_label(c.likely_cause)),
                    c.episodes,
                    esc(&duration(c.total_s))
                ),
            );
        }
        push(&mut o, "</tbody></table>");
    }
    push(&mut o, "<dl class=\"meta\">");
    for (k, v) in [
        ("Operator", m.operator.clone()),
        ("Vehicles", m.vehicles.join(", ")),
        ("Scenario or flight", m.scenario.clone()),
        ("Time span", format!("{} to {}", utc(t0), utc(t1))),
        ("Data sources", m.data_sources.join("; ")),
    ] {
        push(&mut o, &format!("<dt>{}</dt><dd>{}</dd>", esc(k), esc(&v)));
    }
    if let Some(n) = &m.notes {
        push(&mut o, &format!("<dt>Notes</dt><dd>{}</dd>", esc(n)));
    }
    push(&mut o, "</dl></section>");

    // Timelines.
    push(&mut o, "<section id=\"timelines\"><h2>Timelines</h2>");
    push(
        &mut o,
        "<p class=\"note\">Each chart shows one link. Grey bands are degradation episodes, \
         numbered as in the episode table (E1, E2, ...).</p>",
    );
    if input.links.is_empty() {
        push(&mut o, "<p>No link data was provided.</p>");
    }
    for l in &input.links {
        let eps: Vec<&Episode> = input
            .episodes
            .iter()
            .filter(|e| e.vehicle == l.vehicle && e.subject == l.subject)
            .collect();
        let name = match &l.label {
            Some(x) => format!("{}: {x}", l.vehicle),
            None => format!("{}: {}", l.vehicle, subject_phrase(l.subject, l.band)),
        };
        push(&mut o, "<figure class=\"timeline\">");
        push(&mut o, &format!("<h3>{}</h3>", esc(&name)));
        push(
            &mut o,
            &timeline_chart(l, &eps, &input.thresholds, t0, t1, &name),
        );
        let lowest = l.points.iter().map(|p| p.score).fold(100.0, f64::min);
        push(
            &mut o,
            &format!(
                "<figcaption>{} samples, lowest score {:.0}, {} episode(s).</figcaption></figure>",
                l.points.len(),
                lowest,
                eps.len()
            ),
        );
    }
    push(&mut o, "</section>");

    // Episodes.
    push(
        &mut o,
        "<section id=\"episodes\"><h2>Degradation episodes</h2>",
    );
    if input.episodes.is_empty() {
        push(&mut o, "<p>None found.</p>");
    } else {
        push(
            &mut o,
            "<table class=\"episodes\"><thead><tr><th>#</th><th>When (min:s from start)</th>\
             <th>Link</th><th>Lowest score</th><th>Likely cause</th><th>Evidence</th>\
             <th>What to change</th></tr></thead><tbody>",
        );
        for e in &input.episodes {
            push(
                &mut o,
                &format!("<tr id=\"episode-{}\"><td>E{}</td>", e.id, e.id),
            );
            push(
                &mut o,
                &format!(
                    "<td>{}{}</td>",
                    esc(&episode_when(e, t0)),
                    if e.open {
                        "<br><span class=\"tag\">still degraded at end of data</span>"
                    } else {
                        ""
                    }
                ),
            );
            push(
                &mut o,
                &format!(
                    "<td>{}<br>{}</td>",
                    esc(&e.vehicle),
                    esc(&subject_phrase(e.subject, e.band))
                ),
            );
            push(
                &mut o,
                &format!(
                    "<td>{:.0}<br>{}</td>",
                    e.min_score,
                    esc(state_label(e.worst_state))
                ),
            );
            let mut cause = format!(
                "<strong>{}</strong>",
                esc(&cause_phrase(e.likely_cause, e.confidence))
            );
            if e.likely_cause != LinkCause::Unknown {
                cause = format!(
                    "<strong>Likely {}</strong><br>confidence {:.2}",
                    esc(cause_label(e.likely_cause)),
                    e.confidence
                );
            }
            if let Some((c, p)) = e.runner_up {
                cause.push_str(&format!(
                    "<br><span class=\"sub\">next: {} ({p:.2})</span>",
                    esc(cause_label(c))
                ));
            }
            if !e.node_data_used {
                cause.push_str("<br><span class=\"tag\">vehicle log only</span>");
            }
            push(&mut o, &format!("<td>{cause}</td>"));
            push(&mut o, "<td><ul>");
            // Evidence for the likely cause first, then what points elsewhere.
            let own = |c: LinkCause| c == e.likely_cause || c == LinkCause::Unknown;
            for ev in e.evidence.iter().filter(|x| own(x.cause)) {
                push(&mut o, &format!("<li>{}</li>", esc(&ev.text)));
            }
            for ev in e.evidence.iter().filter(|x| !own(x.cause)) {
                push(
                    &mut o,
                    &format!(
                        "<li><span class=\"sub\">Also seen, pointing to {}:</span> {}</li>",
                        esc(cause_label(ev.cause)),
                        esc(&ev.text)
                    ),
                );
            }
            if e.evidence.is_empty() {
                push(&mut o, "<li>No evidence was recorded.</li>");
            }
            push(&mut o, "</ul></td><td><ul>");
            for s in suggestions(e.likely_cause) {
                push(&mut o, &format!("<li>{}</li>", esc(s)));
            }
            push(&mut o, "</ul></td></tr>");
        }
        push(&mut o, "</tbody></table>");
        push(
            &mut o,
            "<p class=\"note\">Suggestions are general starting points for the likely cause \
             named. They are not a certification of the link and should be checked with a \
             repeat flight.</p>",
        );
    }
    push(&mut o, "</section>");

    // Site sketch.
    push(&mut o, "<section id=\"site\"><h2>Site sketch</h2>");
    match site_sketch(input) {
        Some(svg) => {
            push(&mut o, "<figure>");
            push(&mut o, &svg);
            push(
                &mut o,
                "<figcaption>Where each episode happened (mean vehicle position during the \
                 episode) relative to the sensor nodes. A flat local sketch, not a map; the \
                 position of an episode is where the vehicle was, not where a source is.</figcaption></figure>",
            );
        }
        None => push(&mut o, "<p>No positions were available for this run.</p>"),
    }
    push(&mut o, "</section>");

    if let Some(ev) = &input.evaluation {
        evaluation_section(&mut o, ev);
    }

    // Methods and limits.
    push(
        &mut o,
        "<section id=\"methods\"><h2>Methods and limits</h2><ul>",
    );
    for item in [
        format!(
            "The health score runs from 0 (lost) to 100 (healthy). For a radio link it \
             combines link quality, SNR margin and packet delivery from the vehicle's own \
             log; for GNSS it combines fix type, satellites in use, C/N0, HDOP and the \
             receiver's own noise and interference indicators. The score is smoothed over a \
             few seconds. States: Degraded below {:.0}, Critical below {:.0}, Lost below \
             {:.0} or on failsafe, with a margin before a state improves so that it does \
             not flicker.",
            input.thresholds.degraded_below,
            input.thresholds.critical_below,
            input.thresholds.lost_below
        ),
        "The score is a summary of logged numbers. It is not a measurement standard and \
         is not comparable between different radio systems without care."
            .to_string(),
        "An episode is a stretch of time outside the Good state. Short gaps are merged \
         and very short dips are left out."
            .to_string(),
        "\"Likely cause\" is the best-supported class from a fixed list of written rules, \
         each of which adds a line to the evidence column. The confidence is a relative \
         weight of that evidence between 0 and 1. It is not a measured probability, it is \
         capped below 1, and it is capped lower when only the vehicle's log was available. \
         A cause is never stated as fact."
            .to_string(),
        "The classes are: range or antenna, co-channel traffic, wideband noise, \
         narrowband interferer, swept interferer, pulsed interferer, GNSS interference, \
         and not determined. Real events can be a mix; the next most likely class is \
         shown for that reason."
            .to_string(),
        "From a vehicle log alone, different kinds of interference look alike. Telling a \
         swept or pulsed signal from wideband noise needs a receive-only sensor node near \
         the flight."
            .to_string(),
        "Interference in simulated runs is a software model added to numbers. Nothing is \
         ever transmitted. Results from simulated interference show that the method works \
         on the model; they do not show how a link behaves against real equipment."
            .to_string(),
        "This report describes what was observed in one data set. It does not certify \
         that a link or receiver will withstand interference."
            .to_string(),
    ] {
        push(&mut o, &format!("<li>{}</li>", esc(&item)));
    }
    push(&mut o, "</ul></section>");

    // Data handling.
    push(
        &mut o,
        "<section id=\"data-handling\"><h2>Data handling</h2><ul>",
    );
    for item in [
        "Flight logs and recordings belong to the customer and are used under written \
         agreement only (rule R12). Nothing from them goes into a public data set without \
         separate written consent.",
        "Recordings made for a report cover the customer's own links at their own test, \
         with their consent (rule R13).",
        "Sensor nodes are receive-only and keep metadata only: band, power, timing and \
         counters. No content of anyone's communications is decoded or stored (rule R1).",
    ] {
        push(&mut o, &format!("<li>{}</li>", esc(item)));
    }
    push(&mut o, "</ul></section>");
    push(
        &mut o,
        &format!(
            "<footer>Schema {} · generated from the data listed above; no wall-clock time \
             is embedded, so the same input gives the same file.</footer>",
            esc(crate::SCHEMA)
        ),
    );
    push(&mut o, "</main></body></html>");
    o
}
