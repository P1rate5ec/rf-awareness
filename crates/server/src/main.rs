//! `rfn-server [--config <path>] [--allow-public-http]` (default `rfn-server.toml`).
//!
//! The server speaks plain HTTP with bearer tokens. It refuses to listen on a
//! non-loopback address unless `--allow-public-http` or `RFN_ALLOW_PUBLIC_HTTP=1` is given
//! (see [`server::config::check_bind`]).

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
    let mut allow_public_http = server::config::public_http_allowed_by_env();
    while let Some(a) = args.next() {
        match a.as_str() {
            "--config" | "-c" => {
                cfg_path = args
                    .next()
                    .map(PathBuf::from)
                    .context("--config needs a path")?
            }
            "--allow-public-http" => allow_public_http = true,
            "--help" | "-h" => {
                println!(
                    "usage: rfn-server [--config <path>] [--allow-public-http]   (see crates/server/rfn-server.example.toml)"
                );
                return Ok(());
            }
            other => anyhow::bail!("unknown argument {other}"),
        }
    }
    let cfg = Config::load(&cfg_path).with_context(|| format!("loading {}", cfg_path.display()))?;
    if server::config::check_bind(cfg.bind, allow_public_http)? {
        let banner = "!".repeat(72);
        tracing::warn!("{banner}");
        tracing::warn!(
            addr = %cfg.bind,
            "PUBLIC PLAIN-HTTP BIND: bearer tokens, tracks and alerts cross the network \
             UNENCRYPTED (no TLS). Use only on a trusted network or behind a TLS reverse proxy."
        );
        tracing::warn!("{banner}");
    }
    let state = server::build_state(&cfg).await?;

    tokio::spawn(server::retention_loop(
        state.store.clone(),
        cfg.retention,
        Duration::from_secs(cfg.retention_interval_s),
        cfg.raw_iq_dir.clone(),
    ));
    // Zenoh subscriber -> envelope verification -> store -> fusion (`[bus]` section).
    // TODO(integration): alert engine -> server::publish_alert.
    let bus_link = match &cfg.bus {
        Some(b) => Some(server::bus_link::start(state.clone(), b, &cfg.nodes).await?),
        None => None,
    };

    let mut app = server::router(state, Some(cfg.static_dir.clone()));
    if let Some(l) = &bus_link {
        app = app.layer(axum::Extension(l.board.clone()));
    }
    let listener = tokio::net::TcpListener::bind(cfg.bind)
        .await
        .with_context(|| format!("binding {}", cfg.bind))?;
    tracing::info!(addr = %cfg.bind, "rfn-server listening");
    axum::serve(listener, app)
        .with_graceful_shutdown(async {
            let _ = tokio::signal::ctrl_c().await;
        })
        .await?;
    if let Some(l) = bus_link {
        l.close().await;
    }
    Ok(())
}
