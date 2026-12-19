//! `rfn-server [--config <path>]` (default `rfn-server.toml`).

use std::path::PathBuf;
use std::time::Duration;

use anyhow::Context;
use server::config::Config;
use tracing_subscriber::EnvFilter;

#[tokio::main]
async fn main() -> anyhow::Result<()> {
    tracing_subscriber::fmt()
        .with_env_filter(
            EnvFilter::try_from_default_env().unwrap_or_else(|_| EnvFilter::new("info")),
        )
        .init();

    let mut args = std::env::args().skip(1);
    let mut cfg_path = PathBuf::from("rfn-server.toml");
    while let Some(a) = args.next() {
        match a.as_str() {
            "--config" | "-c" => {
                cfg_path = args
                    .next()
                    .map(PathBuf::from)
                    .context("--config needs a path")?
            }
            "--help" | "-h" => {
                println!(
                    "usage: rfn-server [--config <path>]   (see crates/server/rfn-server.example.toml)"
                );
                return Ok(());
            }
            other => anyhow::bail!("unknown argument {other}"),
        }
    }
    let cfg = Config::load(&cfg_path).with_context(|| format!("loading {}", cfg_path.display()))?;
    let state = server::build_state(&cfg).await?;

    tokio::spawn(server::retention_loop(
        state.store.clone(),
        cfg.retention,
        Duration::from_secs(cfg.retention_interval_s),
    ));
    // TODO(integration): spawn the Zenoh subscriber -> envelope verification -> fusion
    // -> server::ingest / server::publish_alert pipeline here.

    let app = server::router(state, Some(cfg.static_dir.clone()));
    let listener = tokio::net::TcpListener::bind(cfg.bind)
        .await
        .with_context(|| format!("binding {}", cfg.bind))?;
    tracing::info!(addr = %cfg.bind, "rfn-server listening");
    axum::serve(listener, app)
        .with_graceful_shutdown(async {
            let _ = tokio::signal::ctrl_c().await;
        })
        .await?;
    Ok(())
}
