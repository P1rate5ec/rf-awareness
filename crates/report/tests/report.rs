//! Structural checks of the HTML, HTML escaping, JSON round trip and determinism.

use link_health::{Episode, Evidence, LatLon, TimelinePoint};
use report::{
    LinkTimeline, MapPoint, MapPointKind, ReportInput, RunMeta, SCHEMA, parse_json, render_html,
    render_json, sample::sample_input, summarize,
};
use rfn_types::{Band, HealthSubject, LinkCause, LinkKind, LinkState};

const SECTIONS: [&str; 7] = [
    "id=\"summary\"",
    "id=\"timelines\"",
    "id=\"episodes\"",
    "id=\"site\"",
    "id=\"evaluation\"",
    "id=\"methods\"",
    "id=\"data-handling\"",
];

#[test]
fn sample_report_has_every_section_and_episode() {
    let input = sample_input(7);
    assert_eq!(input.episodes.len(), 3, "{:#?}", input.episodes);
    let causes: Vec<LinkCause> = input.episodes.iter().map(|e| e.likely_cause).collect();
    assert_eq!(
        causes,
        [
            LinkCause::WidebandNoise,
            LinkCause::NarrowbandInterferer,
            LinkCause::GnssDegradation
        ]
    );
    let html = render_html(&input);
    assert!(html.starts_with("<!DOCTYPE html>"));
    assert!(html.trim_end().ends_with("</html>"));
    let mut at = 0;
    for s in SECTIONS {
        let i = html[at..]
            .find(s)
            .unwrap_or_else(|| panic!("missing or out of order: {s}"));
        at += i;
    }
    for e in &input.episodes {
        assert!(html.contains(&format!("<tr id=\"episode-{}\">", e.id)));
        assert!(
            html.contains(&format!(">E{}</text>", e.id)),
            "chart label E{}",
            e.id
        );
        for ev in &e.evidence {
            assert!(html.contains(&report::text::esc(&ev.text)));
        }
    }
    // One chart per link plus the site sketch; tags balance.
    assert_eq!(html.matches("<svg").count(), input.links.len() + 1);
    for tag in ["svg", "section", "table", "figure", "ul", "tr", "td"] {
        assert_eq!(
            html.matches(&format!("<{tag}")).count() - html.matches(&format!("<{tag}s")).count(),
            html.matches(&format!("</{tag}>")).count(),
            "unbalanced <{tag}>"
        );
    }
    assert!(html.contains("<polyline"));
    assert!(html.contains("Likely wideband noise"));
    assert!(html.contains("Simulated run."));
    assert!(html.contains("rule R12"));
    // Self-contained and static: no scripts, no external assets.
    let lower = html.to_lowercase();
    for banned in [
        "<script", "<link", "<img", "src=", "@import", "url(", "onclick", "onload",
    ] {
        assert!(!lower.contains(banned), "found {banned}");
    }
    assert_eq!(
        lower.matches("http").count(),
        lower.matches("http://www.w3.org/2000/svg").count()
    );
    // Wording (R9, R14). The R9 list is read from compliance/banned-words.toml rather
    // than spelled out here: R9 scans string literals in this file too.
    for banned in r9_banned_words()
        .into_iter()
        .chain(["guarantee", "certainly"].map(String::from))
    {
        assert!(!r9_contains(&lower, &banned), "found {banned}");
    }
    assert!(!html.contains("NaN") && !html.contains("inf"));
}

/// The `words = [...]` list of `compliance/banned-words.toml` (R9), lower-cased.
fn r9_banned_words() -> Vec<String> {
    let cfg = include_str!("../../../compliance/banned-words.toml");
    let line = cfg
        .lines()
        .find(|l| l.trim_start().starts_with("words"))
        .expect("banned-words.toml has a words line");
    let words: Vec<String> = line
        .split('"')
        .skip(1)
        .step_by(2)
        .map(str::to_lowercase)
        .collect();
    assert!(words.len() >= 5, "parsed {words:?}");
    words
}

/// Same matching as the R9 checker: substring, and a `-` in a word also matches a
/// space, an underscore or nothing.
fn r9_contains(text: &str, word: &str) -> bool {
    let parts: Vec<&str> = word.split('-').collect();
    let mut variants = vec![String::new()];
    for (i, p) in parts.iter().enumerate() {
        let seps: &[&str] = if i == 0 { &[""] } else { &["-", " ", "_", ""] };
        variants = variants
            .iter()
            .flat_map(|v| seps.iter().map(move |s| format!("{v}{s}{p}")))
            .collect();
    }
    variants.iter().any(|v| text.contains(v.as_str()))
}

#[test]
fn r9_word_list_is_read_and_matched_like_the_checker() {
    let words = r9_banned_words();
    // The jamming-immunity overclaim is on the list (checked without spelling it).
    assert!(
        words
            .iter()
            .any(|w| w.starts_with("jam-") && w.ends_with("of"))
    );
    let w = words.iter().find(|w| w.starts_with("jam-")).unwrap();
    assert!(r9_contains(&format!("a {} link", w.replace('-', " ")), w));
    assert!(r9_contains(&w.replace('-', ""), w));
    assert!(!r9_contains("jam-resilient", w));
}

#[test]
fn summary_reads_in_plain_language() {
    let input = sample_input(7);
    let s = summarize(&input);
    assert_eq!(s.episode_count, 3);
    let longest = s.longest.as_ref().unwrap();
    assert_eq!(longest.likely_cause, LinkCause::WidebandNoise);
    // True length 48 s; the smoothed score needs a few seconds to return to Good.
    assert!(
        (46.0..=54.0).contains(&longest.duration_s),
        "{}",
        longest.duration_s
    );
    assert!(
        s.headline
            .starts_with("3 degradation episodes; the longest was ")
            && s.headline.contains(
                "s on the 2.4 GHz control link, likely cause wideband noise, confidence 0."
            ),
        "{}",
        s.headline
    );
    let ev = input.evaluation.as_ref().unwrap();
    assert!(ev.accuracy > 0.9, "accuracy {}", ev.accuracy);

    let empty = summarize(&ReportInput::default());
    assert!(empty.headline.starts_with("No degradation episodes"));
    assert!(empty.longest.is_none());
}

#[test]
fn json_round_trip_and_schema() {
    let input = sample_input(7);
    let json = render_json(&input).unwrap();
    let back = parse_json(&json).unwrap();
    assert_eq!(back.schema, SCHEMA);
    assert!(back.input == input, "input changed in the round trip");
    assert!(
        back.summary == summarize(&input),
        "summary changed in the round trip"
    );
    // Documented top-level keys.
    let v: serde_json::Value = serde_json::from_str(&json).unwrap();
    for k in [
        "schema",
        "summary",
        "meta",
        "links",
        "episodes",
        "evaluation",
        "map_points",
        "thresholds",
    ] {
        assert!(v.get(k).is_some(), "missing key {k}");
    }
    assert_eq!(v["episodes"][0]["likely_cause"], "WidebandNoise");
    assert_eq!(v["links"][0]["subject"]["Link"], "Control");
    // A different schema id is refused.
    let other = json.replacen(SCHEMA, "rfn-link-health-report/v0", 1);
    assert!(matches!(
        parse_json(&other),
        Err(report::ReportError::Schema(_))
    ));
}

#[test]
fn deterministic_output() {
    assert_eq!(render_html(&sample_input(7)), render_html(&sample_input(7)));
    assert_eq!(
        render_json(&sample_input(7)).unwrap(),
        render_json(&sample_input(7)).unwrap()
    );
    assert_ne!(
        render_json(&sample_input(7)).unwrap(),
        render_json(&sample_input(8)).unwrap()
    );
}

fn hostile() -> ReportInput {
    let x = "<script>alert('x')</script>&\"q\"";
    let point = |t: u64, score: f64| TimelinePoint {
        t_unix_ns: t * 1_000_000_000,
        score,
        raw_score: score,
        state: if score < 70.0 {
            LinkState::Degraded
        } else {
            LinkState::Good
        },
        cause: LinkCause::None,
        confidence: 0.0,
        rssi_dbm: Some(-70.0),
        snr_db: Some(10.0),
        lq_pct: Some(score),
        loss_pct: None,
        failsafe: false,
        distance_m: None,
        fix: None,
        sats_used: None,
        cn0_dbhz: None,
        hdop: None,
        jamming_indicator: None,
        noise_per_ms: None,
        position: Some(LatLon::new(43.0, -79.0)),
    };
    ReportInput {
        meta: RunMeta {
            title: x.into(),
            operator: x.into(),
            vehicles: vec![x.into()],
            scenario: x.into(),
            start_unix_ns: 0,
            end_unix_ns: 60_000_000_000,
            data_sources: vec![x.into()],
            synthetic: false,
            notes: Some(x.into()),
        },
        links: vec![LinkTimeline {
            vehicle: x.into(),
            subject: HealthSubject::Link(LinkKind::Video),
            band: Band::Ism5800,
            label: Some(x.into()),
            points: (0..60)
                .map(|t| point(t, if (20..40).contains(&t) { 50.0 } else { 95.0 }))
                .collect(),
        }],
        episodes: vec![Episode {
            id: 1,
            vehicle: x.into(),
            subject: HealthSubject::Link(LinkKind::Video),
            band: Band::Ism5800,
            start_unix_ns: 20_000_000_000,
            end_unix_ns: 39_000_000_000,
            open: true,
            min_score: 50.0,
            worst_state: LinkState::Degraded,
            likely_cause: LinkCause::Unknown,
            confidence: 0.3,
            runner_up: Some((LinkCause::RangeOrAntenna, 0.25)),
            evidence: vec![Evidence {
                cause: LinkCause::Unknown,
                weight: 0.0,
                text: x.into(),
            }],
            node_data_used: false,
            mean_position: Some(LatLon::new(43.0, -79.0)),
        }],
        evaluation: None,
        map_points: vec![MapPoint {
            label: x.into(),
            kind: MapPointKind::Node,
            position: LatLon::new(43.001, -79.001),
        }],
        thresholds: Default::default(),
    }
}

#[test]
fn all_text_is_escaped() {
    let html = render_html(&hostile());
    assert!(!html.contains("<script"));
    assert!(!html.contains("alert('x')"));
    assert!(
        html.matches("&lt;script&gt;alert(&#39;x&#39;)&lt;/script&gt;&amp;&quot;q&quot;")
            .count()
            >= 9
    );
    // Optional parts: no evaluation section, an open episode, a log-only tag.
    assert!(!html.contains("id=\"evaluation\""));
    assert!(html.contains("still degraded at end of data"));
    assert!(html.contains("vehicle log only"));
    assert!(html.contains("likely cause not determined"));
}

#[test]
fn empty_input_renders() {
    let html = render_html(&ReportInput::default());
    assert!(html.contains("No degradation episodes were found"));
    assert!(html.contains("No positions were available"));
    assert!(html.contains("id=\"methods\""));
}

#[test]
fn write_report_creates_both_files() {
    let dir = std::env::temp_dir().join(format!("rfn-report-test-{}", std::process::id()));
    report::write_report(&sample_input(7), &dir).unwrap();
    let html = std::fs::read_to_string(dir.join("report.html")).unwrap();
    let json = std::fs::read_to_string(dir.join("report.json")).unwrap();
    assert!(html.contains("id=\"summary\""));
    assert!(parse_json(&json).is_ok());
    std::fs::remove_dir_all(&dir).unwrap();
}
