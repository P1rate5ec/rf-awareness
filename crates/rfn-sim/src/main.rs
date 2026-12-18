//! `rfn-sim` command-line interface.
//!
//! ```text
//! rfn-sim run scenarios/two-drones.toml --fast --out events.jsonl
//! rfn-sim run scenarios/two-drones.toml --speed 4        # real time x4, JSON lines to stdout
//! rfn-sim validate scenarios/two-drones.toml
//! rfn-sim run scenarios/link-health-demo.toml --fast --out events.jsonl --truth truth.jsonl
//! ```

use std::fs::File;
use std::io::{self, BufWriter, Write};
use std::path::PathBuf;
use std::process::ExitCode;
use std::time::Duration;

use anyhow::{Context, Result, bail};
use clap::{Parser, Subcommand};
use rfn_sim::sink::hex;
use rfn_sim::{JsonlSink, Scenario, Simulator, StatsSink};

#[derive(Parser)]
#[command(
    name = "rfn-sim",
    version,
    about = "RF awareness scenario simulator (receive-only, zero hardware)"
)]
struct Cli {
    #[command(subcommand)]
    cmd: Cmd,
}

#[derive(Subcommand)]
enum Cmd {
    /// Run a scenario and write events as JSON lines.
    Run {
        /// Scenario TOML file.
        scenario: PathBuf,
        /// Fast-forward (as fast as possible) instead of real time.
        #[arg(long)]
        fast: bool,
        /// Output file (JSON lines). Defaults to stdout.
        #[arg(long, short)]
        out: Option<PathBuf>,
        /// Real-time speed multiplier (ignored with --fast).
        #[arg(long, default_value_t = 1.0)]
        speed: f64,
        /// Override the scenario seed.
        #[arg(long)]
        seed: Option<u64>,
        /// Override the scenario duration (seconds).
        #[arg(long)]
        duration_s: Option<f64>,
        /// Keep operator ID / operator position in the output (synthetic data only; R5).
        #[arg(long)]
        include_personal_info: bool,
        /// Also write ground truth as JSON lines, one per simulated second: friendly
        /// link causes and SINR components, GNSS state, interference sources.
        #[arg(long)]
        truth: Option<PathBuf>,
    },
    /// Parse and validate a scenario file; print problems and exit non-zero if invalid.
    Validate { scenario: PathBuf },
}

fn main() -> ExitCode {
    let cli = Cli::parse();
    let res = match cli.cmd {
        Cmd::Validate { scenario } => validate(scenario),
        Cmd::Run {
            scenario,
            fast,
            out,
            speed,
            seed,
            duration_s,
            include_personal_info,
            truth,
        } => run(RunArgs {
            scenario,
            fast,
            out,
            speed,
            seed,
            duration_s,
            include_personal_info,
            truth,
        }),
    };
    match res {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("error: {e:#}");
            ExitCode::FAILURE
        }
    }
}

fn validate(path: PathBuf) -> Result<()> {
    match Scenario::load(&path) {
        Ok(sc) => {
            for w in sc.warnings() {
                eprintln!("warning: {w}");
            }
            println!(
                "OK: {} ({}): {} node(s), {} drone(s) ({} friendly, {} own link(s)), {} GCS, {} interference source(s), {} Wi-Fi AP(s), {} PTT radio(s), {} interference event(s), {} s, seed {}",
                path.display(),
                sc.scenario.name,
                sc.nodes.len(),
                sc.drones.len(),
                sc.drones.iter().filter(|d| d.friendly).count(),
                sc.drones.iter().map(|d| d.links.len()).sum::<usize>(),
                sc.gcs.len(),
                sc.interferers.len(),
                sc.wifi_aps.len(),
                sc.ptt_radios.len(),
                sc.interference.len(),
                sc.scenario.duration_s,
                sc.scenario.seed
            );
            Ok(())
        }
        Err(e) => bail!("{}: {e}", path.display()),
    }
}

struct RunArgs {
    scenario: PathBuf,
    fast: bool,
    out: Option<PathBuf>,
    speed: f64,
    seed: Option<u64>,
    duration_s: Option<f64>,
    include_personal_info: bool,
    truth: Option<PathBuf>,
}

/// Writes one ground-truth JSON line per simulated second.
struct TruthLog {
    w: BufWriter<File>,
    next_ms: u64,
}

impl TruthLog {
    fn record(&mut self, sim: &Simulator) -> Result<()> {
        while sim.now_ms() >= self.next_ms {
            let line = serde_json::json!({
                "t_ms": sim.now_ms(),
                "links": sim.link_truth(),
                "gnss": sim.gnss_truth(),
                "interferers": sim.interferer_truth(),
            });
            writeln!(self.w, "{line}").context("writing truth")?;
            self.next_ms += 1000;
        }
        Ok(())
    }
}

fn run(a: RunArgs) -> Result<()> {
    let text = std::fs::read_to_string(&a.scenario)
        .with_context(|| format!("reading {}", a.scenario.display()))?;
    let mut sc: Scenario =
        Scenario::from_toml_str(&text).with_context(|| a.scenario.display().to_string())?;
    if let Some(s) = a.seed {
        sc.scenario.seed = s;
    }
    if let Some(d) = a.duration_s {
        sc.scenario.duration_s = d;
    }
    if !a.fast && !(a.speed > 0.0 && a.speed.is_finite()) {
        bail!("--speed must be > 0");
    }
    for w in sc.warnings() {
        eprintln!("warning: {w}");
    }
    let mut sim = Simulator::new(&sc)?;

    let writer: Box<dyn Write> = match &a.out {
        Some(p) => Box::new(File::create(p).with_context(|| format!("creating {}", p.display()))?),
        None => Box::new(io::stdout().lock()),
    };
    let jsonl =
        JsonlSink::new(BufWriter::new(writer)).include_personal_info(a.include_personal_info);
    let mut sink = StatsSink::new(jsonl);

    let mut truth = match &a.truth {
        Some(p) => Some(TruthLog {
            w: BufWriter::new(
                File::create(p).with_context(|| format!("creating {}", p.display()))?,
            ),
            next_ms: 1000,
        }),
        None => None,
    };

    let started = std::time::Instant::now();
    if a.fast {
        while sim.step(&mut sink) {
            if let Some(t) = truth.as_mut() {
                t.record(&sim)?;
            }
        }
    } else {
        run_realtime(&mut sim, &mut sink, a.speed, truth.as_mut())?;
    }
    if let Some(mut t) = truth {
        t.w.flush().context("writing truth")?;
    }
    let (jsonl, counts, hash) = sink.finish();
    jsonl.finish().context("writing events")?;

    eprintln!(
        "scenario {:?}: {:.1} s simulated in {:.2} s wall, seed {}",
        sc.scenario.name,
        sim.now_ms() as f64 / 1000.0,
        started.elapsed().as_secs_f64(),
        sc.scenario.seed
    );
    for (k, v) in &counts {
        eprintln!("  {k:<16} {v}");
    }
    eprintln!("  stream sha256    {}", hex(&hash));
    Ok(())
}

/// Real-time mode: one simulation step per tokio interval tick (dt / speed).
fn run_realtime<W: Write>(
    sim: &mut Simulator,
    sink: &mut StatsSink<JsonlSink<W>>,
    speed: f64,
    mut truth: Option<&mut TruthLog>,
) -> Result<()> {
    let rt = tokio::runtime::Builder::new_current_thread()
        .enable_time()
        .enable_io()
        .build()?;
    rt.block_on(async {
        let period = Duration::from_secs_f64(sim.dt_ms() as f64 / 1000.0 / speed);
        let mut tick = tokio::time::interval(period);
        tick.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Delay);
        let ctrl_c = tokio::signal::ctrl_c();
        tokio::pin!(ctrl_c);
        loop {
            tokio::select! {
                _ = tick.tick() => {
                    if !sim.step(sink) {
                        break;
                    }
                    // Flush each step so `tail -f` and pipes see events promptly.
                    sink.inner.flush().context("writing events")?;
                    if let Some(t) = truth.as_mut() {
                        t.record(sim)?;
                    }
                }
                _ = &mut ctrl_c => {
                    eprintln!("interrupted at t = {:.1} s", sim.now_ms() as f64 / 1000.0);
                    break;
                }
            }
        }
        Ok::<(), anyhow::Error>(())
    })?;
    Ok(())
}
