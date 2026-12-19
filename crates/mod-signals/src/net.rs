//! `net-transfer`: real TCP and a Bundle Protocol model over one link, replayed against
//! simulated time.
//!
//! `netsim` runs a whole transfer as one deterministic discrete-event run. This kind
//! runs it once when the module is built and then replays the recorded series and event
//! log: `model time = platform time x time_scale`.

use netsim::{
    BundleNode, BundleOutcome, BundleResult, BundleScenario, BundleSpec, Contact, ConvergenceLayer,
    Event, LinkParams, LinkProfile, LinkStep, Sample, TcpResult, TcpScenario, TcpTunables,
    run_bundle_scenario, run_tcp_transfer,
};
use std::collections::BTreeMap;

use serde::Deserialize;
use simkit::{BuildCtx, LinkView, LogEvent, Module, Panel, Severity, SimError, Status, StepCtx};

use crate::common::{check, duration_text, num, parse, rate_text};

pub(crate) const KIND: &str = "net-transfer";
pub(crate) const SUMMARY: &str =
    "Real TCP and store-and-forward bundles over a link (LAN, GEO, LoRa hop, Mars), replayed";

/// After the first three events of a kind, only these occurrence numbers are logged.
const LATER_EVENTS: [u64; 8] = [10, 30, 100, 300, 1000, 3000, 10_000, 30_000];

#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
enum Protocol {
    Tcp,
    Bundle,
    Both,
}

#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct Outage {
    start_s: f64,
    end_s: f64,
}

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct Cfg {
    #[serde(default = "d_protocol")]
    protocol: Protocol,
    /// lan, geo, lora-hop or mars. Left out: give `delay_s` and `rate_bps`.
    #[serde(default)]
    preset: Option<String>,
    /// One-way delay, s (overrides the preset).
    #[serde(default)]
    delay_s: Option<f64>,
    /// Link rate, bit/s (overrides the preset).
    #[serde(default)]
    rate_bps: Option<f64>,
    /// Frame loss probability, 0 to 1 (overrides the preset).
    #[serde(default)]
    loss_prob: Option<f64>,
    /// Largest IP packet, bytes (overrides the preset).
    #[serde(default)]
    mtu: Option<usize>,
    #[serde(default)]
    payload_bytes: Option<u64>,
    /// Model seconds per second of platform time.
    #[serde(default)]
    time_scale: Option<f64>,
    /// Stop the transfer at this model time, s.
    #[serde(default)]
    max_model_time_s: Option<f64>,
    /// TCP user timeout, s. Left out: retry for ever (the stack's default).
    #[serde(default)]
    tcp_timeout_s: Option<f64>,
    /// Size of one bundle, bytes.
    #[serde(default = "d_bundle")]
    bundle_bytes: u64,
    /// A period in model time when the link is down, for both protocols.
    #[serde(default)]
    outage: Option<Outage>,
    /// Ids of entities from other modules to draw the link between (both or neither).
    #[serde(default)]
    from_entity: Option<String>,
    #[serde(default)]
    to_entity: Option<String>,
}

fn d_protocol() -> Protocol {
    Protocol::Both
}
fn d_bundle() -> u64 {
    10_000
}

/// Link and run values after the preset and the overrides.
#[derive(Clone, Copy, Debug)]
struct Resolved {
    delay_s: f64,
    rate_bps: f64,
    loss_prob: f64,
    mtu: usize,
    queue_bytes: u64,
    payload_bytes: u64,
    max_time_s: f64,
    sample_s: f64,
    time_scale: f64,
}

fn preset(module: &str, name: Option<&str>) -> Result<Resolved, SimError> {
    Ok(match name {
        Some("lan") => Resolved {
            delay_s: 0.0005,
            rate_bps: 100e6,
            loss_prob: 0.0,
            mtu: 1500,
            queue_bytes: 1_000_000,
            payload_bytes: 1_000_000,
            max_time_s: 30.0,
            sample_s: 0.005,
            time_scale: 0.01,
        },
        Some("geo") => Resolved {
            delay_s: 0.25,
            rate_bps: 10e6,
            loss_prob: 0.0,
            mtu: 1500,
            queue_bytes: 1_000_000,
            payload_bytes: 500_000,
            max_time_s: 120.0,
            sample_s: 0.05,
            time_scale: 0.1,
        },
        Some("lora-hop") => Resolved {
            delay_s: 0.001,
            // LoRa SF9, 125 kHz, CR 4/5: about 1.76 kbit/s.
            rate_bps: sig_lora::LoraParams::lorawan_uplink(9, 125e3)
                .bit_rate_bps()
                .unwrap_or(1758.0),
            loss_prob: 0.05,
            mtu: 255,
            queue_bytes: 16_000,
            payload_bytes: 4000,
            max_time_s: 3600.0,
            sample_s: 1.0,
            time_scale: 1.0,
        },
        Some("mars") => Resolved {
            delay_s: 240.0,
            rate_bps: 1e6,
            loss_prob: 0.0,
            mtu: 1500,
            queue_bytes: 256_000,
            payload_bytes: 100_000,
            max_time_s: 4.0 * 3600.0,
            sample_s: 10.0,
            time_scale: 60.0,
        },
        None => Resolved {
            delay_s: 0.01,
            rate_bps: 1e6,
            loss_prob: 0.0,
            mtu: 1500,
            queue_bytes: 256_000,
            payload_bytes: 100_000,
            max_time_s: 600.0,
            sample_s: 0.1,
            time_scale: 1.0,
        },
        Some(other) => {
            return Err(SimError::module(
                module,
                format!("unknown preset `{other}`; use lan, geo, lora-hop or mars"),
            ));
        }
    })
}

/// Cursor over a recorded event log.
struct Replay {
    events: Vec<Event>,
    next: usize,
}

impl Replay {
    fn new(events: Vec<Event>) -> Self {
        Self { events, next: 0 }
    }

    /// Events up to model time `t_s` that have not been handed out yet.
    fn take(&mut self, t_s: f64) -> &[Event] {
        let start = self.next;
        while self.next < self.events.len() && self.events[self.next].t_s <= t_s {
            self.next += 1;
        }
        &self.events[start..self.next]
    }
}

/// Value of a step series at `t_s` (0 before the first sample).
fn value_at(series: &[Sample], t_s: f64) -> f64 {
    let n = series.partition_point(|s| s.t_s <= t_s);
    if n == 0 { 0.0 } else { series[n - 1].value }
}

pub(crate) struct NetTransfer {
    name: String,
    cfg: Cfg,
    r: Resolved,
    tcp: Option<TcpResult>,
    tcp_replay: Replay,
    bundle: Option<BundleResult>,
    bundle_replay: Replay,
    pending: Vec<LogEvent>,
    kind_counts: BTreeMap<String, u64>,
    announced_tcp_done: bool,
    announced_bundle_done: bool,
}

pub(crate) fn build(
    name: &str,
    settings: &toml::Table,
    ctx: &mut BuildCtx<'_>,
) -> Result<Box<dyn Module>, SimError> {
    let cfg: Cfg = parse(name, settings)?;
    let mut r = preset(name, cfg.preset.as_deref())?;
    if cfg.preset.is_none() && (cfg.delay_s.is_none() || cfg.rate_bps.is_none()) {
        return Err(SimError::module(
            name,
            "give a preset (lan, geo, lora-hop, mars) or both delay_s and rate_bps",
        ));
    }
    r.delay_s = cfg.delay_s.unwrap_or(r.delay_s);
    r.rate_bps = cfg.rate_bps.unwrap_or(r.rate_bps);
    r.loss_prob = cfg.loss_prob.unwrap_or(r.loss_prob);
    r.mtu = cfg.mtu.unwrap_or(r.mtu);
    r.payload_bytes = cfg.payload_bytes.unwrap_or(r.payload_bytes);
    r.max_time_s = cfg.max_model_time_s.unwrap_or(r.max_time_s);
    r.time_scale = cfg.time_scale.unwrap_or(r.time_scale);
    check(name, "delay_s", r.delay_s, 0.0, 100_000.0)?;
    check(name, "rate_bps", r.rate_bps, 10.0, 1e11)?;
    check(name, "loss_prob", r.loss_prob, 0.0, 0.9)?;
    check(name, "mtu", r.mtu as f64, 100.0, 9000.0)?;
    check(name, "payload_bytes", r.payload_bytes as f64, 1.0, 50e6)?;
    check(name, "max_model_time_s", r.max_time_s, 0.1, 1e7)?;
    check(name, "time_scale", r.time_scale, 1e-4, 1e6)?;
    check(name, "bundle_bytes", cfg.bundle_bytes as f64, 1.0, 50e6)?;
    if let Some(t) = cfg.tcp_timeout_s {
        check(name, "tcp_timeout_s", t, 0.1, 1e6)?;
    }
    if let Some(o) = cfg.outage
        && !(o.start_s.is_finite()
            && o.end_s.is_finite()
            && o.start_s >= 0.0
            && o.end_s > o.start_s)
    {
        return Err(SimError::module(
            name,
            "outage: start_s must not be negative and end_s must be after start_s",
        ));
    }
    if cfg.from_entity.is_some() != cfg.to_entity.is_some() {
        return Err(SimError::module(
            name,
            "give both from_entity and to_entity, or neither",
        ));
    }
    r.sample_s = r.sample_s.max(r.max_time_s / 20_000.0);
    let seed = ctx.seed_for(name);
    let label = cfg.preset.clone().unwrap_or_else(|| "custom".to_owned());

    let tcp = (cfg.protocol != Protocol::Bundle).then(|| {
        let up = LinkParams {
            delay_s: r.delay_s,
            loss_prob: r.loss_prob,
            rate_bps: r.rate_bps,
            queue_bytes: r.queue_bytes,
            mtu: r.mtu,
            ..LinkParams::default()
        };
        let link = match cfg.outage {
            None => LinkProfile::Constant(up),
            Some(o) => {
                let down = LinkParams { up: false, ..up };
                let mut steps = Vec::new();
                if o.start_s > 0.0 {
                    steps.push(LinkStep {
                        t_s: 0.0,
                        params: up,
                    });
                }
                steps.push(LinkStep {
                    t_s: o.start_s,
                    params: down,
                });
                steps.push(LinkStep {
                    t_s: o.end_s,
                    params: up,
                });
                LinkProfile::Steps(steps)
            }
        };
        run_tcp_transfer(&TcpScenario {
            name: format!("TCP over {label}"),
            seed,
            payload_bytes: r.payload_bytes,
            link,
            reverse_link: None,
            tunables: TcpTunables {
                timeout_s: cfg.tcp_timeout_s,
                ..TcpTunables::default()
            },
            max_sim_time_s: r.max_time_s,
            sample_interval_s: r.sample_s,
            max_events: 4000,
        })
    });

    let bundle = if cfg.protocol == Protocol::Tcp {
        None
    } else {
        let size = cfg.bundle_bytes.min(r.payload_bytes).max(1);
        let n = r.payload_bytes.div_ceil(size);
        if n > 5000 {
            return Err(SimError::module(
                name,
                "more than 5000 bundles: raise bundle_bytes",
            ));
        }
        let contact = |start_s: f64, end_s: f64| Contact {
            from: "sender".to_owned(),
            to: "receiver".to_owned(),
            start_s,
            end_s,
            rate_bps: r.rate_bps,
            owlt_s: r.delay_s,
            segment_loss_prob: r.loss_prob,
        };
        let contacts = match cfg.outage {
            Some(o) if o.start_s < r.max_time_s => {
                let mut v = Vec::new();
                if o.start_s > 0.0 {
                    v.push(contact(0.0, o.start_s));
                }
                if o.end_s < r.max_time_s {
                    v.push(contact(o.end_s, r.max_time_s));
                }
                v
            }
            _ => vec![contact(0.0, r.max_time_s)],
        };
        let node = |id: &str| BundleNode {
            id: id.to_owned(),
            storage_bytes: r.payload_bytes.saturating_mul(2),
        };
        let scn = BundleScenario {
            name: format!("Bundles over {label}"),
            seed,
            nodes: vec![node("sender"), node("receiver")],
            contacts,
            bundles: (0..n)
                .map(|i| BundleSpec {
                    id: format!("b{i}"),
                    src: "sender".to_owned(),
                    dst: "receiver".to_owned(),
                    created_s: 0.0,
                    size_bytes: size.min(r.payload_bytes - i * size),
                    lifetime_s: r.max_time_s,
                })
                .collect(),
            convergence_layer: ConvergenceLayer::Reliable,
            segment_bytes: (r.mtu as u64).saturating_sub(100).clamp(50, 1400),
        };
        Some(run_bundle_scenario(&scn).map_err(|e| SimError::module(name, e))?)
    };

    Ok(Box::new(NetTransfer {
        name: name.to_owned(),
        tcp_replay: Replay::new(tcp.as_ref().map(|t| t.events.clone()).unwrap_or_default()),
        bundle_replay: Replay::new(
            bundle
                .as_ref()
                .map(|b| b.events.clone())
                .unwrap_or_default(),
        ),
        cfg,
        r,
        tcp,
        bundle,
        pending: Vec::new(),
        kind_counts: BTreeMap::new(),
        announced_tcp_done: false,
        announced_bundle_done: false,
    }))
}

impl NetTransfer {
    fn label(&self) -> String {
        self.cfg
            .preset
            .clone()
            .unwrap_or_else(|| "custom link".to_owned())
    }

    fn queue_events(&mut self, model_t: f64, t_ms: u64) {
        for (proto, replay) in [
            ("TCP", &mut self.tcp_replay),
            ("Bundle", &mut self.bundle_replay),
        ] {
            for e in replay.take(model_t) {
                let kind = format!("{}_{}", proto.to_lowercase(), e.kind);
                let n = self.kind_counts.entry(kind.clone()).or_insert(0);
                *n += 1;
                // A long link produces thousands of retransmissions: the log gets the
                // first few of each kind and then a thinning sample; counters and
                // series carry the full counts.
                let always = matches!(e.kind.as_str(), "handshake" | "failure" | "rst");
                if !(always || *n <= 3 || LATER_EVENTS.contains(n)) {
                    continue;
                }
                self.pending.push(LogEvent {
                    t_ms,
                    module: self.name.clone(),
                    severity: match e.kind.as_str() {
                        "failure" | "expired" | "lost" | "storage_full" => Severity::Alert,
                        "rst" | "no_route" => Severity::Warn,
                        _ => Severity::Info,
                    },
                    kind,
                    text: if *n > 3 && !always {
                        format!(
                            "{proto} at {}: {} (number {} of this kind; not all are listed)",
                            duration_text(e.t_s),
                            e.text,
                            *n
                        )
                    } else {
                        format!("{proto} at {}: {}", duration_text(e.t_s), e.text)
                    },
                    lat: None,
                    lon: None,
                    entity: None,
                });
            }
        }
    }

    fn count(&self, kind: &str) -> u64 {
        self.kind_counts.get(kind).copied().unwrap_or(0)
    }
}

impl Module for NetTransfer {
    fn name(&self) -> &str {
        &self.name
    }

    fn kind(&self) -> &str {
        KIND
    }

    fn title(&self) -> String {
        format!("Transfer over {}", self.label())
    }

    fn step(&mut self, ctx: &mut StepCtx<'_>) -> Result<(), SimError> {
        let model_t = ctx.time.t_s() * self.r.time_scale;
        self.queue_events(model_t, ctx.time.t_ms);
        let Some(f) = ctx.frame.as_deref_mut() else {
            return Ok(());
        };
        for e in self.pending.drain(..) {
            f.event(e);
        }
        let m = &self.name;
        let r = self.r;
        let payload = r.payload_bytes as f64;
        let mut link_rows = Panel::new(m, format!("Link: {}", self.label()))
            .row("Model time", duration_text(model_t), "", Status::Unknown)
            .row(
                "Time scale",
                format!(
                    "1 s of platform time = {} of model time",
                    duration_text(r.time_scale)
                ),
                "",
                Status::Unknown,
            )
            .row(
                "One-way delay",
                duration_text(r.delay_s),
                "",
                Status::Unknown,
            )
            .row("Rate", rate_text(r.rate_bps), "", Status::Unknown)
            .row(
                "Frame loss",
                num(100.0 * r.loss_prob, 2),
                "%",
                Status::Unknown,
            )
            .row("Payload", num(payload / 1000.0, 1), "kB", Status::Unknown);
        if let Some(o) = self.cfg.outage {
            let down = model_t >= o.start_s && model_t < o.end_s;
            link_rows = link_rows.row(
                "Outage",
                format!(
                    "{} to {} model time{}",
                    duration_text(o.start_s),
                    duration_text(o.end_s),
                    if down { " (link down now)" } else { "" }
                ),
                "",
                if down { Status::Bad } else { Status::Unknown },
            );
        }
        for (kind, n) in &self.kind_counts {
            f.set_counter(&format!("{m}/{kind}"), *n as f64);
        }
        f.panel(link_rows);

        if let Some(t) = &self.tcp {
            let bytes = value_at(&t.delivered, model_t).min(t.bytes_delivered as f64);
            let syn = t
                .events
                .iter()
                .filter(|e| e.kind == "syn" && e.t_s <= model_t)
                .count();
            let established = t
                .handshake
                .client_established_s
                .is_some_and(|s| s <= model_t);
            let done = t.completion_time_s.filter(|s| *s <= model_t);
            let failed = t.failure.as_ref().filter(|x| x.t_s <= model_t);
            let ended = model_t >= t.end_time_s;
            let (state, status) = if let Some(s) = done {
                (format!("complete after {}", duration_text(s)), Status::Good)
            } else if let Some(x) = failed {
                // The run's own time limit is not a protocol failure.
                let word = if x.reason.contains("time limit") {
                    "not complete after"
                } else {
                    "failed after"
                };
                (
                    format!("{word} {}: {}", duration_text(x.t_s), x.reason),
                    Status::Bad,
                )
            } else if ended {
                (
                    format!(
                        "not complete when the run stopped at {} ({} of {} bytes)",
                        duration_text(t.end_time_s),
                        t.bytes_delivered,
                        t.bytes_requested
                    ),
                    Status::Bad,
                )
            } else if established {
                ("connected, sending".to_owned(), Status::Warn)
            } else {
                ("handshake in progress".to_owned(), Status::Warn)
            };
            let mut panel = Panel::new(m, format!("TCP over {}", self.label()))
                .row(
                    "Stack",
                    "smoltcp 0.14, CUBIC, real segments on a simulated link",
                    "",
                    Status::Unknown,
                )
                .row("State", state.clone(), "", status)
                .row(
                    "SYN segments sent so far",
                    syn as u64,
                    "",
                    if syn > 1 {
                        Status::Warn
                    } else {
                        Status::Unknown
                    },
                )
                .row(
                    "Handshake",
                    match t.handshake.client_established_s {
                        Some(s) if s <= model_t => {
                            format!("client connected at {}", duration_text(s))
                        }
                        _ => "not complete yet".to_owned(),
                    },
                    "",
                    if established {
                        Status::Good
                    } else {
                        Status::Warn
                    },
                )
                .row("Bytes delivered", bytes, "", Status::Unknown)
                .row(
                    "Progress",
                    num(100.0 * bytes / payload, 1),
                    "%",
                    Status::Unknown,
                );
            if model_t > 0.0 {
                panel = panel.row(
                    "Goodput so far",
                    rate_text(bytes * 8.0 / done.unwrap_or(model_t.min(t.end_time_s)).max(1e-9)),
                    "",
                    Status::Unknown,
                );
            }
            let retransmits = self.count("tcp_retransmit");
            panel = panel.row(
                "Data retransmissions so far",
                retransmits,
                "",
                if retransmits > 0 {
                    Status::Warn
                } else {
                    Status::Good
                },
            );
            if t.events_truncated > 0 {
                panel = panel.row(
                    "Event log",
                    format!(
                        "full after {} lines; {} later events are not in the counts above",
                        t.events.len(),
                        t.events_truncated
                    ),
                    "",
                    Status::Warn,
                );
            }
            if ended || done.is_some() || failed.is_some() {
                panel = panel
                    .row(
                        "Data segments sent (whole run)",
                        t.data_segments_sent,
                        "",
                        Status::Unknown,
                    )
                    .row(
                        "Retransmitted segments (whole run)",
                        t.retransmitted_segments,
                        "",
                        if t.retransmitted_segments > 0 {
                            Status::Warn
                        } else {
                            Status::Good
                        },
                    )
                    .row(
                        "SYN segments (whole run)",
                        u64::from(t.handshake.syn_sent),
                        "",
                        Status::Unknown,
                    )
                    .row(
                        "Frames dropped by the link (whole run)",
                        t.forward.dropped_loss + t.forward.dropped_queue + t.forward.dropped_down,
                        "",
                        Status::Unknown,
                    );
            }
            f.series(format!("{m}/tcp/retransmissions"), retransmits as f64);
            f.panel(panel);
            f.series(format!("{m}/tcp/bytes_delivered"), bytes);
            f.series(format!("{m}/tcp/syn_sent"), syn as f64);
            if let (Some(a), Some(b)) = (&self.cfg.from_entity, &self.cfg.to_entity) {
                f.link(
                    LinkView::new(
                        m,
                        "tcp",
                        format!("{m}/tcp"),
                        a.clone(),
                        b.clone(),
                        format!("TCP: {state}"),
                    )
                    .status(status)
                    .metric("delay_s", r.delay_s)
                    .metric("bytes_delivered", bytes)
                    .metric("progress_pct", 100.0 * bytes / payload)
                    .metric("syn_sent", syn as f64),
                );
            }
            if (done.is_some() || failed.is_some() || ended) && !self.announced_tcp_done {
                self.announced_tcp_done = true;
                f.event(LogEvent {
                    t_ms: ctx.time.t_ms,
                    module: m.clone(),
                    severity: if done.is_some() {
                        Severity::Info
                    } else {
                        Severity::Alert
                    },
                    kind: "tcp_result".to_owned(),
                    text: format!(
                        "TCP over {}: {state}; {} SYN, {} retransmitted data segments",
                        self.label(),
                        t.handshake.syn_sent,
                        t.retransmitted_segments
                    ),
                    lat: None,
                    lon: None,
                    entity: None,
                });
            }
        }

        if let Some(b) = &self.bundle {
            let bytes = value_at(&b.delivered, model_t);
            let total = b.bundles.len();
            let delivered = b
                .bundles
                .iter()
                .filter(|x| x.outcome == BundleOutcome::Delivered && x.t_s <= model_t)
                .count();
            let failed = b
                .bundles
                .iter()
                .filter(|x| x.outcome != BundleOutcome::Delivered && x.t_s <= model_t)
                .count();
            let all_done = delivered == total && total > 0;
            let last_delivery = b
                .bundles
                .iter()
                .filter(|x| x.outcome == BundleOutcome::Delivered)
                .map(|x| x.t_s)
                .fold(0.0, f64::max);
            let ended = model_t >= b.end_time_s;
            let status = if all_done {
                Status::Good
            } else if failed > 0 || ended {
                Status::Bad
            } else {
                Status::Warn
            };
            let state = if all_done {
                format!(
                    "all {total} bundles delivered after {}",
                    duration_text(last_delivery)
                )
            } else if ended {
                format!("{delivered} of {total} bundles delivered when the run ended")
            } else {
                format!("{delivered} of {total} bundles delivered")
            };
            let mut panel = Panel::new(m, format!("Bundles over {}", self.label()))
                .row(
                    "Model",
                    "Bundle Protocol style store and forward over a contact plan (a model, not an implementation)",
                    "",
                    Status::Unknown,
                )
                .row("State", state.clone(), "", status)
                .row("Bytes delivered", bytes, "", Status::Unknown)
                .row("Progress", num(100.0 * bytes / payload, 1), "%", Status::Unknown)
                .row(
                    "Bundles expired, lost or refused",
                    failed as u64,
                    "",
                    if failed > 0 { Status::Bad } else { Status::Good },
                );
            for s in &b.storage {
                let stored = value_at(&s.series, model_t);
                panel = panel.row(
                    &format!("Stored at {}", s.node),
                    stored,
                    "bytes",
                    Status::Unknown,
                );
                f.series(format!("{m}/bundle/stored_bytes/{}", s.node), stored);
            }
            f.panel(panel);
            f.series(format!("{m}/bundle/bytes_delivered"), bytes);
            f.series(format!("{m}/bundle/bundles_delivered"), delivered as f64);
            if let (Some(a), Some(z)) = (&self.cfg.from_entity, &self.cfg.to_entity) {
                f.link(
                    LinkView::new(
                        m,
                        "bundle",
                        format!("{m}/bundle"),
                        a.clone(),
                        z.clone(),
                        format!("Bundles: {state}"),
                    )
                    .status(status)
                    .metric("delay_s", r.delay_s)
                    .metric("bytes_delivered", bytes)
                    .metric("progress_pct", 100.0 * bytes / payload)
                    .metric("bundles_delivered", delivered as f64),
                );
            }
            if (all_done || ended) && !self.announced_bundle_done {
                self.announced_bundle_done = true;
                f.event(LogEvent {
                    t_ms: ctx.time.t_ms,
                    module: m.clone(),
                    severity: if all_done {
                        Severity::Info
                    } else {
                        Severity::Alert
                    },
                    kind: "bundle_result".to_owned(),
                    text: format!("Bundles over {}: {state}", self.label()),
                    lat: None,
                    lon: None,
                    entity: None,
                });
            }
        }
        Ok(())
    }
}
