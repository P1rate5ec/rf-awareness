//! Run a shipped scenario (default `two-drones.toml`) through `fusion` and write the
//! tracks as a CoT file, one event document per line:
//!
//! ```sh
//! cargo run -p sink-std --example scenario_cot -- two-drones.toml out.cot.xml
//! ```
//!
//! Each line can be replayed to a TAK client, e.g. sent as UDP datagrams to
//! `239.2.3.1:6969` (TAK mesh SA) or to a TAK server's plain CoT TCP input.

#[path = "../tests/common/mod.rs"]
mod common;

use sink_std::cot::{self, CotConfig};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut args = std::env::args().skip(1);
    let scenario = args.next().unwrap_or_else(|| "two-drones.toml".into());
    let out = args.next().unwrap_or_else(|| "two-drones.cot.xml".into());
    let run = common::simulate(&scenario);
    let updates = common::fused_updates(&run, 1.0);
    let cfg = CotConfig {
        uid_prefix: format!("rfn.{}", run.scenario.site.name),
        ..CotConfig::default()
    };
    let mut events = Vec::new();
    for u in &updates {
        if let Some(ev) = cot::track_update_event(u, &cfg)? {
            events.push(ev);
        }
    }
    std::fs::write(&out, cot::to_lines(&events)?)?;
    println!(
        "{} track updates -> {} CoT events in {out}",
        updates.len(),
        events.len()
    );
    Ok(())
}
