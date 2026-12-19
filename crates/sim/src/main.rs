//! `sim`: command line of the simulation platform.

use std::net::SocketAddr;
use std::path::{Path, PathBuf};
use std::process::ExitCode;

use anyhow::{Context, bail};
use clap::{Parser, Subcommand};
use sim::export::{ExportOptions, export_html};
use sim::runner::{RunOptions, run_to_dir};
use sim::server::{AppState, serve};
use sim::simloop::{SimConfig, SimHandle};
use sim::web::WebAssets;
use sim::{NOTICE, scenarios};
use simkit::{Engine, Scenario};

#[derive(Parser)]
#[command(
    name = "sim",
    version,
    about = "Simulation platform: run scenarios, serve the dashboard, export replays. Simulation only. Nothing is transmitted."
)]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

#[derive(Subcommand)]
enum Command {
    /// List module kinds in this build and scenario files in the scenarios directory.
    List {
        /// Directory with scenario files.
        #[arg(long, default_value = scenarios::DEFAULT_DIR)]
        scenarios: PathBuf,
    },
    /// Load a scenario and build every module; exit non-zero when something is wrong.
    Validate {
        scenario: PathBuf,
        /// Directory with downloaded data (terrain tiles and the like).
        #[arg(long)]
        cache: Option<PathBuf>,
    },
    /// Run a scenario as fast as possible and write frames, fields and artifacts.
    Run {
        scenario: PathBuf,
        /// Output directory (created when missing).
        #[arg(long)]
        out: PathBuf,
        /// Stop at this simulated time, seconds.
        #[arg(long, value_name = "SECONDS")]
        until: Option<f64>,
        /// Also capture every field every this many simulated seconds.
        #[arg(long, value_name = "SECONDS")]
        field_every: Option<f64>,
        #[arg(long)]
        cache: Option<PathBuf>,
    },
    /// Serve the dashboard and the simulation API.
    Serve {
        /// Scenario to start with (default: clock-demo).
        #[arg(long)]
        scenario: Option<PathBuf>,
        /// Directory with the scenarios the dashboard may switch to.
        #[arg(long, default_value = scenarios::DEFAULT_DIR)]
        scenarios: PathBuf,
        /// Address to listen on. Keep it on localhost unless you mean to share it.
        #[arg(long, default_value = "127.0.0.1:8787")]
        bind: SocketAddr,
        /// Serve the dashboard from this directory instead of the built-in copy.
        #[arg(long)]
        web: Option<PathBuf>,
        #[arg(long)]
        cache: Option<PathBuf>,
    },
    /// Run a scenario and write one self-contained HTML file that replays it.
    Export {
        scenario: PathBuf,
        /// The HTML file to write.
        #[arg(long, value_name = "OUT.html")]
        html: PathBuf,
        /// Stop at this simulated time, seconds.
        #[arg(long, value_name = "SECONDS")]
        until: Option<f64>,
        /// Keep at most about this many frames (every k-th one); 0 keeps all.
        #[arg(long, default_value_t = 2000)]
        max_frames: usize,
        /// Also capture every field every this many simulated seconds.
        #[arg(long, value_name = "SECONDS")]
        field_every: Option<f64>,
        /// Take the dashboard from this directory instead of the built-in copy.
        #[arg(long)]
        web: Option<PathBuf>,
        #[arg(long)]
        cache: Option<PathBuf>,
    },
}

/// `--cache`, else `$SIM_CACHE`, else `~/.cache/dronefare-sim` when it exists.
fn cache_dir(flag: Option<PathBuf>) -> Option<PathBuf> {
    if flag.is_some() {
        return flag;
    }
    if let Some(v) = std::env::var_os("SIM_CACHE").filter(|v| !v.is_empty()) {
        return Some(PathBuf::from(v));
    }
    let home = std::env::var_os("HOME")?;
    let p = Path::new(&home).join(".cache").join("dronefare-sim");
    p.is_dir().then_some(p)
}

fn main() -> ExitCode {
    match run_cli(Cli::parse()) {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("error: {e:#}");
            ExitCode::FAILURE
        }
    }
}

fn run_cli(cli: Cli) -> anyhow::Result<()> {
    let registry = sim::registry();
    match cli.command {
        Command::List { scenarios: dir } => {
            println!("Module kinds:");
            for k in registry.kinds() {
                println!("  {:<16} {}", k.kind, k.summary);
            }
            let (entries, problems) = scenarios::list(Some(&dir), None);
            println!("\nScenarios in {}:", dir.display());
            for e in &entries {
                let from = match &e.path {
                    Some(p) => p.display().to_string(),
                    None => "(built in)".to_owned(),
                };
                println!("  {:<24} {}  [{}]", e.id, e.title, from);
            }
            for p in &problems {
                println!("  not readable: {}: {}", p.path.display(), p.message);
            }
            Ok(())
        }
        Command::Validate { scenario, cache } => {
            let cache = cache_dir(cache);
            let sc = Scenario::load(&scenario)?;
            let engine = Engine::new(&sc, &registry, cache.as_deref())?;
            println!(
                "ok: {} ({}), {} s, step {} ms, frame {} ms",
                sc.sim.id, sc.sim.title, sc.sim.duration_s, sc.sim.dt_ms, sc.sim.frame_ms
            );
            for m in engine.modules() {
                println!("  module {:<20} kind {:<16} {}", m.name, m.kind, m.title);
            }
            if sc.modules.iter().all(|m| !m.enabled) {
                bail!("the scenario has no enabled module");
            }
            Ok(())
        }
        Command::Run {
            scenario,
            out,
            until,
            field_every,
            cache,
        } => {
            let cache = cache_dir(cache);
            let sc = Scenario::load(&scenario)?;
            let opts = RunOptions {
                until_s: until,
                field_every_s: field_every,
            };
            let r = run_to_dir(&sc, &registry, cache.as_deref(), opts, &out)?;
            let s = &r.summary;
            println!("{}: {}", sc.sim.id, sc.sim.title);
            println!(
                "  {} frames, {:.1} s simulated in {:.2} s{}",
                s.frames,
                s.simulated_ms as f64 / 1000.0,
                s.wall_ms as f64 / 1000.0,
                if s.finished { "" } else { " (stopped early)" }
            );
            let kinds: Vec<String> = s
                .events_by_kind
                .iter()
                .map(|(k, n)| format!("{k} {n}"))
                .collect();
            println!("  events: {} ({})", s.events_total, kinds.join(", "));
            let counters: Vec<String> = s
                .final_counters
                .iter()
                .map(|(k, v)| format!("{k} {v}"))
                .collect();
            println!("  counters: {}", counters.join(", "));
            println!("  fields: {}", s.fields.join(", "));
            println!("  artifacts: {}", s.artifacts.join(", "));
            println!("  written to {}", out.display());
            println!("{NOTICE}");
            Ok(())
        }
        Command::Serve {
            scenario,
            scenarios: dir,
            bind,
            web,
            cache,
        } => {
            let sc = match &scenario {
                Some(p) => Scenario::load(p)?,
                None => scenarios::builtin()?,
            };
            let config = SimConfig {
                scenarios_dir: Some(dir),
                scenario_file: scenario,
                cache_dir: cache_dir(cache),
            };
            if let Some(w) = &web
                && !w.join("index.html").is_file()
            {
                bail!("{} has no index.html", w.display());
            }
            let rt = tokio::runtime::Builder::new_multi_thread()
                .enable_all()
                .build()?;
            rt.block_on(async move {
                let title = sc.sim.title.clone();
                let sim = SimHandle::start(sc, registry, config)?;
                let listener = tokio::net::TcpListener::bind(bind)
                    .await
                    .with_context(|| format!("cannot listen on {bind}"))?;
                let addr = listener.local_addr()?;
                println!("Scenario: {title}");
                println!("Dashboard: http://{addr}/");
                println!("{NOTICE}");
                if !addr.ip().is_loopback() {
                    println!(
                        "Warning: listening on {addr}, which other machines can reach. There is no login."
                    );
                }
                let state = AppState {
                    sim,
                    web: WebAssets::new(web),
                    local_only: addr.ip().is_loopback(),
                };
                serve(state, listener).await?;
                Ok(())
            })
        }
        Command::Export {
            scenario,
            html,
            until,
            max_frames,
            field_every,
            web,
            cache,
        } => {
            let cache = cache_dir(cache);
            let sc = Scenario::load(&scenario)?;
            let opts = ExportOptions {
                run: RunOptions {
                    until_s: until,
                    field_every_s: field_every,
                },
                max_frames,
            };
            let (text, rep) =
                export_html(&sc, &registry, cache.as_deref(), &WebAssets::new(web), opts)?;
            std::fs::write(&html, &text).with_context(|| format!("writing {}", html.display()))?;
            println!("{}: {}", sc.sim.id, sc.sim.title);
            println!(
                "  {} of {} frames kept (every {}), {} fields, report {}",
                rep.frames_kept,
                rep.frames_run,
                rep.keep_every,
                rep.fields,
                if rep.has_report { "embedded" } else { "none" }
            );
            println!(
                "  {} written: {} bytes ({:.2} MB)",
                html.display(),
                rep.bytes,
                rep.bytes as f64 / 1e6
            );
            println!("Open it in a browser from disk; it needs no server and no network.");
            Ok(())
        }
    }
}
