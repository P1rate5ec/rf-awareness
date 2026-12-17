//! `cargo xtask <command>`. See README.md.

use std::path::PathBuf;
use std::process::ExitCode;

use anyhow::{Context, bail};
use xtask::{Check, Config, default_root, run_all};

const USAGE: &str = "\
usage: cargo xtask compliance [options]

Checks design rules R1, R3, R4, R8 and R9 (docs/design-rules.md). Exit code 1 if any
rule is broken, 2 on a usage or configuration error.

options:
  --root DIR       repository root (default: this workspace)
  --config DIR     compliance config directory (default: ROOT/compliance)
  --only LIST      comma-separated subset: r1,r3,r4,r8,r9
  --binary PATH    also check a compiled binary's symbols for SDR transmit APIs (R4);
                   may be repeated
  -h, --help       show this help

TODO(phase1): `cargo xtask dataset-fetch`, `cargo xtask package`.";

struct Args {
    root: PathBuf,
    config: Option<PathBuf>,
    only: Vec<Check>,
    binaries: Vec<PathBuf>,
}

fn parse_args(mut it: impl Iterator<Item = String>) -> anyhow::Result<Option<Args>> {
    match it.next().as_deref() {
        Some("compliance") => {}
        Some("-h" | "--help" | "help") | None => return Ok(None),
        Some(other) => bail!("unknown command `{other}`"),
    }
    let mut a = Args {
        root: default_root(),
        config: None,
        only: Vec::new(),
        binaries: Vec::new(),
    };
    while let Some(arg) = it.next() {
        let mut val = |name: &str| it.next().with_context(|| format!("{name} needs a value"));
        match arg.as_str() {
            "--root" => a.root = PathBuf::from(val("--root")?),
            "--config" => a.config = Some(PathBuf::from(val("--config")?)),
            "--binary" => a.binaries.push(PathBuf::from(val("--binary")?)),
            "--only" => {
                for t in val("--only")?.split(',').filter(|t| !t.is_empty()) {
                    a.only
                        .push(Check::parse(t).with_context(|| format!("unknown check `{t}`"))?);
                }
            }
            "-h" | "--help" => return Ok(None),
            other => bail!("unknown option `{other}`"),
        }
    }
    if a.only.is_empty() {
        a.only = Check::ALL.to_vec();
    }
    Ok(Some(a))
}

fn run() -> anyhow::Result<bool> {
    let Some(args) = parse_args(std::env::args().skip(1))? else {
        println!("{USAGE}");
        return Ok(true);
    };
    let cfg_dir = args
        .config
        .clone()
        .unwrap_or_else(|| args.root.join("compliance"));
    let cfg = Config::load(&cfg_dir)?;
    let results = run_all(&args.root, &cfg, &args.only, &args.binaries)?;
    let mut failed = 0;
    for (name, violations) in &results {
        if violations.is_empty() {
            println!("ok    {name}");
        } else {
            println!("FAIL  {name}");
            for v in violations {
                println!("      {v}");
            }
            failed += violations.len();
        }
    }
    if failed > 0 {
        println!("\ncompliance: {failed} violation(s). See docs/design-rules.md.");
        Ok(false)
    } else {
        println!("\ncompliance: all checks passed");
        Ok(true)
    }
}

fn main() -> ExitCode {
    match run() {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::from(1),
        Err(e) => {
            eprintln!("error: {e:#}\n\n{USAGE}");
            ExitCode::from(2)
        }
    }
}
