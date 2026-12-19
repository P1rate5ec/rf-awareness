//! `rfn-sim` command-line interface.
//!
//! ```text
//! rfn-sim run scenarios/two-drones.toml --fast --out events.jsonl
//! rfn-sim run scenarios/two-drones.toml --speed 4        # real time x4, JSON lines to stdout
//! rfn-sim validate scenarios/two-drones.toml
//! rfn-sim run scenarios/link-health-demo.toml --fast --out events.jsonl --truth truth.jsonl
//! rfn-sim demo --write-server-config rfn-demo.toml     # then: rfn-server --config rfn-demo.toml
//! rfn-sim demo                                         # fleet -> Zenoh -> rfn-server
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
    /// Publish the simulated fleet's signed envelopes over Zenoh to a running
    /// `rfn-server` (localhost). First write the server's configuration with
    /// `--write-server-config`.
    #[cfg(feature = "zenoh")]
    Demo(DemoArgs),
}

#[cfg(feature = "zenoh")]
#[derive(clap::Args)]
struct DemoArgs {
    /// Scenario TOML file.
    #[arg(default_value = "scenarios/two-drones.toml")]
    scenario: PathBuf,
    /// Write an rfn-server configuration for this scenario (node keys, tokens, [bus]
    /// section) to this file and exit.
    #[arg(long)]
    write_server_config: Option<PathBuf>,
    /// Zenoh endpoint of the server (`tcp/` only on localhost; `tls/` needs --tls-*).
    #[arg(long, default_value = "tcp/127.0.0.1:7447")]
    connect: String,
    /// Site name in the key expressions.
    #[arg(long, default_value = "demo")]
    site: String,
    /// Seed of the demonstration node keys (must match the server configuration).
    #[arg(long, default_value_t = 1)]
    key_seed: u64,
    /// Real-time speed multiplier.
    #[arg(long, default_value_t = 10.0)]
    speed: f64,
    /// As fast as possible instead of real time.
    #[arg(long)]
    fast: bool,
    /// Override the scenario duration (seconds).
    #[arg(long)]
    duration_s: Option<f64>,
    /// Keep the scenario's own start time instead of starting at the current time.
    #[arg(long)]
    scenario_clock: bool,
    /// Offline queue file (default: in memory).
    #[arg(long)]
    queue: Option<PathBuf>,
    /// HTTP address written into the server configuration.
    #[arg(long, default_value = "127.0.0.1:8080")]
    http_bind: String,
    /// Database path written into the server configuration.
    #[arg(long, default_value = "rfn-demo.sqlite")]
    db: String,
    /// mTLS: private CA certificate (PEM), with --tls-cert and --tls-key.
    #[arg(long, requires_all = ["tls_cert", "tls_key"])]
    tls_ca: Option<PathBuf>,
    /// mTLS: this hub's certificate (PEM).
    #[arg(long, requires = "tls_ca")]
    tls_cert: Option<PathBuf>,
    /// mTLS: this hub's private key (PEM).
    #[arg(long, requires = "tls_ca")]
    tls_key: Option<PathBuf>,
}

fn main() -> ExitCode {
    let cli = Cli::parse();
    let res = match cli.cmd {
        Cmd::Validate { scenario } => validate(scenario),
        #[cfg(feature = "zenoh")]
        Cmd::Demo(a) => demo(a),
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

#[cfg(feature = "zenoh")]
fn demo(a: DemoArgs) -> Result<()> {
    use rfn_sim::bus_link::{self, DemoOptions, ServerConfigOptions};

    let mut sc = Scenario::load(&a.scenario)
        .map_err(|e| anyhow::anyhow!("{}: {e}", a.scenario.display()))?;
    if let Some(d) = a.duration_s {
        sc.scenario.duration_s = d;
    }
    let tls = match (&a.tls_ca, &a.tls_cert, &a.tls_key) {
        (Some(ca), Some(cert), Some(key)) => {
            Some(bus::TlsConfig::mtls(ca.clone()).with_connect(cert.clone(), key.clone()))
        }
        _ => None,
    };
    let endpoint = a.connect.clone();
    if tls.is_none() && !bus_link::is_loopback_tcp(&endpoint) {
        bail!(
            "{endpoint}: without --tls-ca/--tls-cert/--tls-key the demo only connects to tcp/ on localhost (e.g. tcp/127.0.0.1:7447)"
        );
    }
    if tls.is_some() && !endpoint.starts_with("tls/") {
        bail!("{endpoint}: with TLS settings the endpoint must start with tls/");
    }

    if let Some(path) = &a.write_server_config {
        let operator = bus_link::random_token()?;
        let viewer = bus_link::random_token()?;
        // The server listens where the demo connects.
        let text = bus_link::server_config_toml(
            &sc,
            &ServerConfigOptions {
                key_seed: a.key_seed,
                listen: endpoint,
                site: a.site.clone(),
                http_bind: a.http_bind.clone(),
                db_path: a.db.clone(),
                tokens: vec![
                    ("demo-operator".into(), operator.clone(), "operator".into()),
                    ("demo-viewer".into(), viewer, "viewer".into()),
                ],
            },
        )?;
        write_private(path, &text)?;
        eprintln!(
            "wrote {} ({} publishing nodes). Start the server with\n  cargo run -p server --bin rfn-server -- --config {}\nthen run `rfn-sim demo` with the same scenario. Operator token (also in the file):\n  {operator}",
            path.display(),
            bus_link::demo_nodes(&sc)?.len(),
            path.display()
        );
        return Ok(());
    }

    let now = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .context("system clock before 1970")?;
    if !a.scenario_clock {
        // Live demo: event times start now, so the server's views and retention work.
        sc.scenario.start_unix_s = now.as_secs();
    }
    if !a.fast && !(a.speed > 0.0 && a.speed.is_finite()) {
        bail!("--speed must be > 0");
    }
    let mut sim = Simulator::new(&sc)?;
    let opts = DemoOptions {
        connect: a.connect.clone(),
        site: a.site.clone(),
        key_seed: a.key_seed,
        speed: (!a.fast).then_some(a.speed),
        tls,
        queue_path: a.queue.clone(),
        // Above every earlier run against the same server (its replay window and store
        // drop repeated sequence numbers).
        seq_base: u64::try_from(now.as_micros()).unwrap_or(u64::MAX / 2),
        ack_wait: Duration::from_secs(30),
    };
    eprintln!(
        "publishing scenario {:?} to {} (site {:?}), {}",
        sc.scenario.name,
        a.connect,
        a.site,
        if a.fast {
            "as fast as possible".to_owned()
        } else {
            format!("x{} real time", a.speed)
        }
    );
    let rt = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(2)
        .enable_all()
        .build()?;
    let mut last_report = 0u64;
    let summary = rt.block_on(async {
        tokio::select! {
            r = bus_link::run_demo(&mut sim, &opts, |t_ms| {
                if t_ms >= last_report + 30_000 {
                    last_report = t_ms;
                    eprintln!("  t = {:.0} s", t_ms as f64 / 1000.0);
                }
            }) => r.map_err(anyhow::Error::from),
            _ = tokio::signal::ctrl_c() => Err(anyhow::anyhow!("interrupted")),
        }
    })?;
    eprintln!(
        "done: {:.1} s simulated, {} envelopes published and acknowledged",
        summary.simulated_ms as f64 / 1000.0,
        summary.published
    );
    for (k, v) in &summary.per_kind {
        eprintln!("  {k:<16} {v}");
    }
    Ok(())
}

#[cfg(feature = "zenoh")]
fn write_private(path: &std::path::Path, text: &str) -> Result<()> {
    let mut o = std::fs::OpenOptions::new();
    o.write(true).create(true).truncate(true);
    #[cfg(unix)]
    {
        use std::os::unix::fs::OpenOptionsExt;
        o.mode(0o600);
    }
    let mut f = o
        .open(path)
        .with_context(|| format!("creating {}", path.display()))?;
    f.write_all(text.as_bytes())
        .with_context(|| format!("writing {}", path.display()))?;
    Ok(())
}
