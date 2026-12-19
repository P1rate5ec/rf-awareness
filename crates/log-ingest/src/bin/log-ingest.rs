//! `log-ingest`: read one flight log, run it through link-health (logs only, no sensor
//! nodes) and print the episodes with their likely causes. Optionally print the
//! time-aligned table as CSV.

use link_health::{Config, cause_label, subject_label};
use log_ingest::{ConvertOptions, Limits, LogFormat, ingest_file, run_link_health};
use rfn_types::Band;
use std::io::Write;
use std::path::PathBuf;
use std::process::ExitCode;

const USAGE: &str = "\
usage: log-ingest LOG [options]

Reads a PX4 ULog, ArduPilot DataFlash .bin, MAVLink .tlog or EdgeTX telemetry CSV,
runs it through link-health and prints a short report.

options:
  --format F        ulog | bin | tlog | edgetx   (default: detect)
  --vehicle NAME    vehicle name in the report  (default: file stem)
  --control-band B  900 | 2400 | 5800 | other   (default: other)
  --telemetry-band B
  --csv STEP_MS     print the time-aligned table as CSV instead of the report
";

struct Args {
    path: PathBuf,
    format: Option<LogFormat>,
    vehicle: Option<String>,
    control: Band,
    telemetry: Band,
    csv_step_ms: Option<u64>,
}

fn band(s: &str) -> Option<Band> {
    Some(match s {
        "900" => Band::Ism900,
        "2400" | "2.4" => Band::Ism2400,
        "5800" | "5.8" => Band::Ism5800,
        "other" => Band::Other,
        _ => return None,
    })
}

fn center(b: Band) -> u64 {
    match b {
        Band::Ism900 => 915_000_000,
        Band::Ism2400 => 2_440_000_000,
        Band::Ism5800 => 5_800_000_000,
        Band::GnssL1 => 1_575_420_000,
        Band::Other => 0,
    }
}

fn parse_args() -> Result<Args, String> {
    let mut it = std::env::args().skip(1);
    let mut a = Args {
        path: PathBuf::new(),
        format: None,
        vehicle: None,
        control: Band::Other,
        telemetry: Band::Other,
        csv_step_ms: None,
    };
    let mut path = None;
    while let Some(x) = it.next() {
        let mut val = |n: &str| it.next().ok_or(format!("{n} needs a value"));
        match x.as_str() {
            "-h" | "--help" => return Err(String::new()),
            "--format" => {
                let v = val("--format")?;
                a.format = Some(LogFormat::from_name(&v).ok_or(format!("unknown format {v}"))?);
            }
            "--vehicle" => a.vehicle = Some(val("--vehicle")?),
            "--control-band" => {
                let v = val("--control-band")?;
                a.control = band(&v).ok_or(format!("unknown band {v}"))?;
            }
            "--telemetry-band" => {
                let v = val("--telemetry-band")?;
                a.telemetry = band(&v).ok_or(format!("unknown band {v}"))?;
            }
            "--csv" => {
                let v = val("--csv")?;
                a.csv_step_ms = Some(v.parse().map_err(|_| format!("bad step {v}"))?);
            }
            _ if path.is_none() && !x.starts_with('-') => path = Some(PathBuf::from(x)),
            _ => return Err(format!("unexpected argument {x}")),
        }
    }
    a.path = path.ok_or("no log file given")?;
    Ok(a)
}

/// Print a line; stop quietly when stdout is closed (for example piped into `head`).
macro_rules! out {
    ($o:ident) => {
        if writeln!($o).is_err() {
            return ExitCode::SUCCESS;
        }
    };
    ($o:ident, $($t:tt)*) => {
        if writeln!($o, $($t)*).is_err() {
            return ExitCode::SUCCESS;
        }
    };
}

fn main() -> ExitCode {
    let stdout = std::io::stdout();
    let mut o = stdout.lock();
    let a = match parse_args() {
        Ok(a) => a,
        Err(e) => {
            if !e.is_empty() {
                eprintln!("error: {e}");
            }
            eprint!("{USAGE}");
            return ExitCode::from(2);
        }
    };
    let table = match ingest_file(&a.path, a.format, &Limits::default()) {
        Ok(t) => t,
        Err(e) => {
            eprintln!("error: {}: {e}", a.path.display());
            return ExitCode::FAILURE;
        }
    };
    if let Some(step) = a.csv_step_ms {
        let t0 = table.span_us().map_or(0, |s| s.0);
        out!(o, "{}", log_ingest::AlignedRow::csv_header());
        for r in table.aligned(step.max(1).saturating_mul(1000), 2_000_000) {
            out!(o, "{}", r.csv_line(t0));
        }
        return ExitCode::SUCCESS;
    }
    let vehicle = a.vehicle.unwrap_or_else(|| {
        a.path
            .file_stem()
            .map_or("vehicle".into(), |s| s.to_string_lossy().into_owned())
    });
    let opts = ConvertOptions {
        vehicle,
        control_band: a.control,
        control_center_hz: center(a.control),
        telemetry_band: a.telemetry,
        telemetry_center_hz: center(a.telemetry),
        ..ConvertOptions::default()
    };
    let (engine, st) = run_link_health(&table, &opts, Config::default());

    let (c, t, v, g) = table.counts();
    let span = table
        .span_us()
        .map_or(0.0, |(a, b)| b.saturating_sub(a) as f64 / 1e6);
    out!(
        o,
        "log:      {} ({})",
        a.path.display(),
        table.format.name()
    );
    out!(
        o,
        "records:  control {c}, telemetry {t}, video {v}, GNSS {g} over {span:.1} s ({} messages)",
        table.messages
    );
    out!(
        o,
        "clock:    {}",
        if st.unix_time {
            "Unix time from the log"
        } else {
            "time since boot (no GPS time found)"
        }
    );
    for w in &table.warnings {
        out!(o, "warning:  {w}");
    }
    if table.warnings_dropped > 0 {
        out!(o, "warning:  {} more warnings", table.warnings_dropped);
    }
    out!(
        o,
        "to link-health: {} link and {} GNSS samples; skipped {} link samples without LQ \
         and {} GNSS samples without a fix",
        st.link_events,
        st.gnss_events,
        st.link_skipped_no_lq,
        st.gnss_skipped_no_fix
    );
    if st.rssi_filled + st.snr_filled + st.cn0_filled + st.hdop_filled > 0 {
        out!(
            o,
            "filled (not in the log): RSSI {}, SNR {}, C/N0 {}, HDOP {} samples",
            st.rssi_filled,
            st.snr_filled,
            st.cn0_filled,
            st.hdop_filled
        );
    }
    out!(o);
    let t0_ns = table
        .span_us()
        .and_then(|(a, _)| {
            let off = opts.unix_offset_us.or(table.utc_offset_us).unwrap_or(0);
            u64::try_from((i128::from(a) + i128::from(off)).max(0) * 1000).ok()
        })
        .unwrap_or(0);
    for s in engine.snapshot() {
        let tl = engine.timeline(&s.vehicle, s.subject);
        let min = tl.iter().map(|p| p.score).fold(f64::INFINITY, f64::min);
        let mean = tl.iter().map(|p| p.score).sum::<f64>() / tl.len().max(1) as f64;
        out!(
            o,
            "{:<16} {} samples, mean score {mean:.0}, lowest {min:.0}, now {:?}",
            subject_label(s.subject),
            tl.len(),
            s.state
        );
    }
    let eps = engine.episodes();
    out!(o, "\n{} degradation episode(s)", eps.len());
    for e in &eps {
        out!(
            o,
            "\n#{} {} from +{:.1} s for {:.1} s{}: worst {:?}, lowest score {:.0}",
            e.id,
            subject_label(e.subject),
            e.start_unix_ns.saturating_sub(t0_ns) as f64 / 1e9,
            e.duration_s(),
            if e.open { " (not recovered)" } else { "" },
            e.worst_state,
            e.min_score
        );
        out!(
            o,
            "   likely cause: {} (confidence {:.0} %, from logs only)",
            cause_label(e.likely_cause),
            e.confidence * 100.0
        );
        if let Some((c, p)) = e.runner_up {
            out!(o, "   next: {} ({:.0} %)", cause_label(c), p * 100.0);
        }
        for ev in &e.evidence {
            out!(o, "   - {}", ev.text);
        }
    }
    ExitCode::SUCCESS
}
