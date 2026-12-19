//! `lora-network`: one gateway, many end devices, pure-ALOHA traffic.

use propagation::Endpoint;
use serde::Deserialize;
use sig_lora::{
    AlohaConfig, AlohaNode, CodingRate, CollisionRule, LinkBudget, LoraParams, SplitMix64,
    simulate_aloha,
};
use simkit::{
    BuildCtx, Entity, FieldGrid, FieldRef, LinkView, LogEvent, Module, Panel, Severity, SimError,
    Status, StepCtx,
};

use crate::common::{
    CoverageCfg, Grid, Ground, ModelKind, SiteCfg, check, evaluate, margin_status, num, parse, slug,
};

pub(crate) const KIND: &str = "lora-network";
pub(crate) const SUMMARY: &str =
    "LoRa gateway and end devices: link budgets, spreading factors, pure-ALOHA collisions";

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct Scatter {
    count: usize,
    #[serde(default = "d_scatter_radius")]
    radius_m: f64,
    #[serde(default = "d_scatter_min")]
    min_radius_m: f64,
    #[serde(default = "d_dev_height")]
    height_agl_m: f64,
    #[serde(default)]
    gain_dbi: f64,
}

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct Cfg {
    gateway: SiteCfg,
    /// Devices at fixed places.
    #[serde(default)]
    devices: Vec<SiteCfg>,
    /// Devices scattered around the gateway with the module seed.
    #[serde(default)]
    scatter: Option<Scatter>,
    #[serde(default = "d_model")]
    model: String,
    #[serde(default = "d_freq")]
    frequency_hz: f64,
    #[serde(default = "d_bw")]
    bandwidth_hz: f64,
    #[serde(default = "d_power")]
    tx_power_dbm: f64,
    /// Fixed spreading factor for every device. Left out: each device gets the lowest
    /// spreading factor (7 to 12) whose link closes.
    #[serde(default)]
    sf: Option<u8>,
    #[serde(default = "d_payload")]
    payload_len: usize,
    #[serde(default = "d_interval")]
    mean_interval_s: f64,
    #[serde(default = "d_channels")]
    channels: u32,
    /// Duty-cycle limit as a fraction (0.01 = 1 %). Left out: no limit.
    #[serde(default)]
    duty_cycle: Option<f64>,
    #[serde(default)]
    fade_margin_db: f64,
    #[serde(default = "d_nf")]
    noise_figure_db: f64,
    #[serde(default)]
    fixed_losses_db: f64,
    /// Length of one traffic window, s of simulated time.
    #[serde(default = "d_window")]
    window_s: f64,
    #[serde(default = "d_points")]
    profile_points: usize,
    #[serde(default)]
    coverage: Option<CoverageCfg>,
}

fn d_scatter_radius() -> f64 {
    5000.0
}
fn d_scatter_min() -> f64 {
    200.0
}
fn d_dev_height() -> f64 {
    1.5
}
fn d_model() -> String {
    "tr38901-uma".to_owned()
}
fn d_freq() -> f64 {
    915e6
}
fn d_bw() -> f64 {
    125e3
}
fn d_power() -> f64 {
    14.0
}
fn d_payload() -> usize {
    20
}
fn d_interval() -> f64 {
    60.0
}
fn d_channels() -> u32 {
    8
}
fn d_nf() -> f64 {
    6.0
}
fn d_window() -> f64 {
    60.0
}
fn d_points() -> usize {
    48
}

struct Device {
    id: String,
    site: SiteCfg,
    sf: u8,
    loss_db: Option<f64>,
    rx_power_dbm: f64,
    snr_db: f64,
    margin_db: f64,
    airtime_s: f64,
    sent: u64,
    delivered: u64,
}

#[derive(Default, Clone, Copy)]
struct Totals {
    offered: u64,
    sent: u64,
    delivered: u64,
    lost_collision: u64,
    lost_noise: u64,
    blocked_duty_cycle: u64,
    blocked_busy: u64,
    airtime_s: f64,
}

#[derive(Clone, Copy)]
struct Window {
    pdr: f64,
    sent: u64,
    lost_collision: u64,
    load_per_channel: f64,
    max_duty_used: f64,
}

pub(crate) struct LoraNetwork {
    name: String,
    cfg: Cfg,
    model: ModelKind,
    rng: SplitMix64,
    devices: Vec<Device>,
    ground: Option<Ground>,
    coverage: Option<FieldGrid>,
    totals: Totals,
    last: Option<Window>,
    windows_run: u64,
    next_window_ms: u64,
    error: Option<String>,
    pending: Vec<LogEvent>,
}

pub(crate) fn build(
    name: &str,
    settings: &toml::Table,
    ctx: &mut BuildCtx<'_>,
) -> Result<Box<dyn Module>, SimError> {
    let cfg: Cfg = parse(name, settings)?;
    cfg.gateway.validate(name)?;
    let model = ModelKind::from_name(name, &cfg.model)?;
    check(name, "frequency_hz", cfg.frequency_hz, 100e6, 3e9)?;
    check(name, "bandwidth_hz", cfg.bandwidth_hz, 7_800.0, 500e3)?;
    check(name, "tx_power_dbm", cfg.tx_power_dbm, -10.0, 36.0)?;
    check(name, "payload_len", cfg.payload_len as f64, 1.0, 255.0)?;
    check(name, "mean_interval_s", cfg.mean_interval_s, 0.1, 1e7)?;
    check(name, "channels", f64::from(cfg.channels), 1.0, 128.0)?;
    check(name, "window_s", cfg.window_s, 1.0, 86_400.0)?;
    check(name, "noise_figure_db", cfg.noise_figure_db, 0.0, 30.0)?;
    check(name, "fade_margin_db", cfg.fade_margin_db, 0.0, 40.0)?;
    check(
        name,
        "profile_points",
        cfg.profile_points as f64,
        3.0,
        1024.0,
    )?;
    if let Some(sf) = cfg.sf {
        check(name, "sf", f64::from(sf), 7.0, 12.0)?;
    }
    if let Some(dc) = cfg.duty_cycle {
        check(name, "duty_cycle", dc, 1e-6, 1.0)?;
    }
    if let Some(c) = &cfg.coverage {
        c.validate(name)?;
    }
    let seed = ctx.seed_for(name);
    let mut place = SplitMix64::new(seed ^ 0x5ca7_7e12_0000_0001);
    let mut sites: Vec<SiteCfg> = cfg.devices.clone();
    for s in &sites {
        s.validate(name)?;
    }
    if let Some(sc) = &cfg.scatter {
        check(name, "scatter.count", sc.count as f64, 1.0, 2000.0)?;
        check(name, "scatter.radius_m", sc.radius_m, 10.0, 200_000.0)?;
        check(
            name,
            "scatter.min_radius_m",
            sc.min_radius_m,
            0.0,
            sc.radius_m,
        )?;
        check(name, "scatter.height_agl_m", sc.height_agl_m, 0.5, 3000.0)?;
        let (r0, r1) = (sc.min_radius_m, sc.radius_m);
        for i in 0..sc.count {
            // Uniform over the ring's area.
            let r = (r0 * r0 + place.next_f64() * (r1 * r1 - r0 * r0)).sqrt();
            let bearing = 360.0 * place.next_f64();
            let (lat, lon) =
                terrain::geo::destination((cfg.gateway.lat, cfg.gateway.lon), bearing, r);
            sites.push(SiteCfg {
                name: format!("dev{:02}", i + 1),
                lat,
                lon,
                height_agl_m: sc.height_agl_m,
                gain_dbi: sc.gain_dbi,
            });
        }
    }
    if sites.is_empty() {
        return Err(SimError::module(
            name,
            "no devices: give `devices` or a `scatter` table",
        ));
    }
    let mut devices: Vec<Device> = Vec::with_capacity(sites.len());
    for site in sites {
        let id = format!("{name}/{}", slug(&site.name));
        if devices.iter().any(|d| d.id == id) {
            return Err(SimError::module(
                name,
                format!("two devices are both called `{}`", site.name),
            ));
        }
        devices.push(Device {
            id,
            site,
            sf: cfg.sf.unwrap_or(12),
            loss_db: None,
            rx_power_dbm: -200.0,
            snr_db: -200.0,
            margin_db: -200.0,
            airtime_s: 0.0,
            sent: 0,
            delivered: 0,
        });
    }
    let window_ms = (cfg.window_s * 1000.0).round().max(1.0) as u64;
    Ok(Box::new(LoraNetwork {
        name: name.to_owned(),
        cfg,
        model,
        rng: SplitMix64::new(seed),
        devices,
        ground: None,
        coverage: None,
        totals: Totals::default(),
        last: None,
        windows_run: 0,
        next_window_ms: window_ms,
        error: None,
        pending: Vec::new(),
    }))
}

impl LoraNetwork {
    fn budget(&self, sf: u8, tx_gain_dbi: f64, rx_gain_dbi: f64) -> LinkBudget {
        LinkBudget {
            tx_power_dbm: self.cfg.tx_power_dbm,
            tx_antenna_gain_dbi: tx_gain_dbi,
            rx_antenna_gain_dbi: rx_gain_dbi,
            fixed_losses_db: self.cfg.fixed_losses_db,
            fade_margin_db: self.cfg.fade_margin_db,
            noise_figure_db: self.cfg.noise_figure_db,
            sf,
            bandwidth_hz: self.cfg.bandwidth_hz,
        }
    }

    /// Lowest spreading factor whose link closes at this path loss, with its margin.
    fn best_sf(&self, loss_db: f64, tx_gain_dbi: f64, rx_gain_dbi: f64) -> Option<(u8, f64)> {
        (7u8..=12).find_map(|sf| {
            self.budget(sf, tx_gain_dbi, rx_gain_dbi)
                .margin_db(loss_db)
                .ok()
                .filter(|m| *m >= 0.0)
                .map(|m| (sf, m))
        })
    }

    fn field_id(&self) -> String {
        format!("{}/best_sf", self.name)
    }

    /// Link budgets and the coverage field: once, on the first step.
    fn prepare(&mut self, ground: Ground) {
        let gw = self.cfg.gateway.endpoint();
        let f_hz = self.cfg.frequency_hz;
        let n = self.cfg.profile_points;
        for i in 0..self.devices.len() {
            let site = self.devices[i].site.clone();
            let eval = evaluate(self.model, &ground, site.endpoint(), gw, f_hz, n, false);
            let loss = match eval {
                Ok(e) => e.loss_db,
                Err(e) => {
                    if self.error.is_none() {
                        self.error = Some(format!("{}: {e}", site.name));
                    }
                    continue;
                }
            };
            let sf = match self.cfg.sf {
                Some(sf) => sf,
                None => self
                    .best_sf(loss, site.gain_dbi, gw.antenna_gain_dbi)
                    .map_or(12, |b| b.0),
            };
            let b = self.budget(sf, site.gain_dbi, gw.antenna_gain_dbi);
            let airtime = LoraParams::lorawan_uplink(sf, self.cfg.bandwidth_hz)
                .airtime(self.cfg.payload_len)
                .map_or(0.0, |a| a.total_s);
            let d = &mut self.devices[i];
            d.loss_db = Some(loss);
            d.sf = sf;
            d.rx_power_dbm = b.rx_power_dbm(loss);
            d.snr_db = b.snr_db(loss);
            d.margin_db = b.margin_db(loss).unwrap_or(-200.0);
            d.airtime_s = airtime;
        }
        if let Some(cov) = self.cfg.coverage.clone().filter(|c| c.enabled) {
            let g = &self.cfg.gateway;
            let grid = Grid::around(g.lat, g.lon, cov.radius_m, cov.rows, cov.cols);
            let points = (n / 2).clamp(16, 64);
            let field = grid.fill(
                &self.field_id(),
                &format!("{}: lowest spreading factor that closes", self.name),
                "SF",
                |lat, lon| {
                    let cell = Endpoint {
                        lat,
                        lon,
                        height_agl_m: cov.rx_height_agl_m,
                        antenna_gain_dbi: cov.rx_gain_dbi,
                    };
                    let loss = match evaluate(self.model, &ground, cell, gw, f_hz, points, false) {
                        Ok(e) => e.loss_db,
                        Err(_) => {
                            let d = terrain::geo::distance_m((g.lat, g.lon), (lat, lon)).max(1.0);
                            propagation::free_space_loss_db(d, f_hz)
                        }
                    };
                    self.best_sf(loss, cov.rx_gain_dbi, gw.antenna_gain_dbi)
                        .map(|b| f64::from(b.0))
                },
            );
            self.coverage = Some(field);
        }
        self.ground = Some(ground);
    }

    /// One window of pure-ALOHA traffic from every device with a link budget.
    fn run_window(&mut self, t_ms: u64) {
        let index: Vec<usize> = (0..self.devices.len())
            .filter(|i| self.devices[*i].loss_db.is_some())
            .collect();
        if index.is_empty() {
            return;
        }
        let cfg = AlohaConfig {
            nodes: index
                .iter()
                .map(|i| AlohaNode {
                    sf: self.devices[*i].sf,
                    rx_power_dbm: self.devices[*i].rx_power_dbm,
                })
                .collect(),
            mean_interval_s: self.cfg.mean_interval_s,
            payload_len: self.cfg.payload_len,
            bandwidth_hz: self.cfg.bandwidth_hz,
            coding_rate: CodingRate::Cr4_5,
            preamble_symbols: 8,
            channels: self.cfg.channels,
            duty_cycle: self.cfg.duty_cycle,
            duration_s: self.cfg.window_s,
            rule: CollisionRule::realistic(),
            noise_figure_db: Some(self.cfg.noise_figure_db),
        };
        let r = match simulate_aloha(&cfg, &mut self.rng) {
            Ok(r) => r,
            Err(e) => {
                if self.error.is_none() {
                    self.error = Some(format!("ALOHA simulation: {e}"));
                }
                return;
            }
        };
        let t = &mut self.totals;
        t.offered += r.offered;
        t.sent += r.sent;
        t.delivered += r.delivered;
        t.lost_collision += r.lost_collision;
        t.lost_noise += r.lost_noise;
        t.blocked_duty_cycle += r.blocked_duty_cycle;
        t.blocked_busy += r.blocked_busy;
        let mut max_duty = 0.0f64;
        for (k, i) in index.iter().enumerate() {
            if let Some(s) = r.per_node.get(k) {
                self.devices[*i].sent += s.sent;
                self.devices[*i].delivered += s.delivered;
                t.airtime_s += s.airtime_s;
                max_duty = max_duty.max(s.duty_cycle_used);
            }
        }
        self.windows_run += 1;
        let prev_collisions = self.last.map_or(0, |w| w.lost_collision);
        self.last = Some(Window {
            pdr: if r.sent > 0 { r.pdr } else { 1.0 },
            sent: r.sent,
            lost_collision: r.lost_collision,
            load_per_channel: r.load_per_channel,
            max_duty_used: max_duty,
        });
        if r.lost_collision > 0 && prev_collisions == 0 {
            self.pending.push(LogEvent {
                t_ms,
                module: self.name.clone(),
                severity: Severity::Info,
                kind: "lora_collisions".to_owned(),
                text: format!(
                    "{} of {} LoRa packets lost to collisions in the last {:.0} s window",
                    r.lost_collision, r.sent, self.cfg.window_s
                ),
                lat: Some(self.cfg.gateway.lat),
                lon: Some(self.cfg.gateway.lon),
                entity: Some(format!("{}/gateway", self.name)),
            });
        }
    }
}

impl Module for LoraNetwork {
    fn name(&self) -> &str {
        &self.name
    }

    fn kind(&self) -> &str {
        KIND
    }

    fn title(&self) -> String {
        format!("LoRa network at {}", self.cfg.gateway.name)
    }

    fn step(&mut self, ctx: &mut StepCtx<'_>) -> Result<(), SimError> {
        if self.ground.is_none() {
            self.prepare(Ground::from_shared(ctx.shared));
        }
        let window_ms = (self.cfg.window_s * 1000.0).round().max(1.0) as u64;
        while ctx.time.t_ms >= self.next_window_ms {
            self.run_window(self.next_window_ms);
            self.next_window_ms += window_ms;
        }
        let Some(f) = ctx.frame.as_deref_mut() else {
            return Ok(());
        };
        let m = &self.name;
        let c = &self.cfg;
        let Some(ground) = self.ground.as_ref() else {
            return Ok(());
        };
        for e in self.pending.drain(..) {
            f.event(e);
        }
        let gw_id = format!("{m}/gateway");
        let closing = self.devices.iter().filter(|d| d.margin_db >= 0.0).count();
        let gw_status = if closing == self.devices.len() {
            Status::Good
        } else if closing > 0 {
            Status::Warn
        } else {
            Status::Bad
        };
        let g = &c.gateway;
        f.entity(
            Entity::earth(
                m,
                "gateway",
                gw_id.clone(),
                g.name.clone(),
                g.lat,
                g.lon,
                ground.elevation_m(g.lat, g.lon) + g.height_agl_m,
            )
            .status(gw_status)
            .prop("devices", self.devices.len() as u64)
            .prop("devices_closing", closing as u64),
        );
        let mut sf_counts = [0usize; 6];
        for d in &self.devices {
            let status = if d.loss_db.is_some() {
                margin_status(d.margin_db)
            } else {
                Status::Unknown
            };
            if d.margin_db >= 0.0 {
                sf_counts[usize::from(d.sf.clamp(7, 12) - 7)] += 1;
            }
            let s = &d.site;
            f.entity(
                Entity::earth(
                    m,
                    "node",
                    d.id.clone(),
                    s.name.clone(),
                    s.lat,
                    s.lon,
                    ground.elevation_m(s.lat, s.lon) + s.height_agl_m,
                )
                .status(status)
                .prop("sf", u64::from(d.sf))
                .prop("margin_db", num(d.margin_db, 1)),
            );
            if d.loss_db.is_some() {
                let mut link = LinkView::new(
                    m,
                    "lora",
                    format!("{}/uplink", d.id),
                    d.id.clone(),
                    gw_id.clone(),
                    format!("SF{}", d.sf),
                )
                .status(status)
                .metric("rssi_dbm", d.rx_power_dbm)
                .metric("snr_db", d.snr_db)
                .metric("margin_db", d.margin_db)
                .metric("sf", f64::from(d.sf))
                .metric("airtime_ms", d.airtime_s * 1000.0)
                .metric("path_loss_db", d.loss_db.unwrap_or(0.0));
                if d.sent > 0 {
                    link = link.metric("lq_pct", 100.0 * d.delivered as f64 / d.sent as f64);
                }
                f.link(link);
            }
        }
        let t = self.totals;
        let ratio = (t.sent > 0).then(|| t.delivered as f64 / t.sent as f64);
        let sf_text = (7u8..=12)
            .zip(sf_counts)
            .filter(|(_, n)| *n > 0)
            .map(|(sf, n)| format!("SF{sf}: {n}"))
            .collect::<Vec<_>>()
            .join(", ");
        let mut panel = Panel::new(m, self.title())
            .row("Model", self.model.label(), "", Status::Unknown)
            .row(
                "Terrain",
                ground.label(),
                "",
                if ground.has_terrain() {
                    Status::Good
                } else {
                    Status::Warn
                },
            )
            .row(
                "Devices with a closing link",
                format!("{closing} of {}", self.devices.len()),
                "",
                gw_status,
            )
            .row(
                if c.sf.is_some() {
                    "Spreading factor (fixed)"
                } else {
                    "Spreading factors (lowest that closes)"
                },
                if sf_text.is_empty() {
                    "none".to_owned()
                } else {
                    sf_text
                },
                "",
                Status::Unknown,
            )
            .row(
                "Traffic",
                format!(
                    "pure ALOHA, {} bytes every {:.0} s on average, {} channels",
                    c.payload_len, c.mean_interval_s, c.channels
                ),
                "",
                Status::Unknown,
            );
        match (ratio, self.last) {
            (Some(r), Some(w)) => {
                let st = if r >= 0.9 {
                    Status::Good
                } else if r >= 0.7 {
                    Status::Warn
                } else {
                    Status::Bad
                };
                panel = panel
                    .row("Delivery ratio (all windows)", num(100.0 * r, 1), "%", st)
                    .row(
                        "Delivery ratio (last window)",
                        num(100.0 * w.pdr, 1),
                        "%",
                        Status::Unknown,
                    )
                    .row("Packets sent", t.sent, "", Status::Unknown)
                    .row("Lost to collisions", t.lost_collision, "", Status::Unknown)
                    .row("Lost to noise", t.lost_noise, "", Status::Unknown)
                    .row(
                        "Held back (duty cycle / busy)",
                        format!("{} / {}", t.blocked_duty_cycle, t.blocked_busy),
                        "",
                        Status::Unknown,
                    )
                    .row("Total airtime", num(t.airtime_s, 1), "s", Status::Unknown)
                    .row(
                        "Load per channel (last window)",
                        num(w.load_per_channel, 4),
                        "erlang",
                        Status::Unknown,
                    )
                    .row(
                        "Busiest device duty cycle (last window)",
                        num(100.0 * w.max_duty_used, 3),
                        "%",
                        match c.duty_cycle {
                            Some(dc) if w.max_duty_used > dc => Status::Warn,
                            _ => Status::Unknown,
                        },
                    );
                f.series(format!("{m}/delivery_ratio"), r);
                f.series(format!("{m}/window_delivery_ratio"), w.pdr);
                f.series(format!("{m}/window_collisions"), w.lost_collision as f64);
                f.series(format!("{m}/window_sent"), w.sent as f64);
            }
            _ => {
                panel = panel.row(
                    "Delivery ratio",
                    format!("first {:.0} s traffic window still running", c.window_s),
                    "",
                    Status::Unknown,
                );
            }
        }
        if let Some(e) = &self.error {
            panel = panel.row("Model error", e.clone(), "", Status::Bad);
        }
        if let Some(cov) = &self.coverage {
            f.field(FieldRef {
                id: cov.id.clone(),
                module: m.clone(),
                title: cov.title.clone(),
                unit: cov.unit.clone(),
                updated_t_ms: 0,
            });
        }
        f.set_counter(&format!("{m}/packets_sent"), t.sent as f64);
        f.set_counter(&format!("{m}/packets_delivered"), t.delivered as f64);
        f.panel(panel);
        Ok(())
    }

    fn field(&self, id: &str) -> Option<FieldGrid> {
        self.coverage.as_ref().filter(|g| g.id == id).cloned()
    }
}
