//! `p2p-link`: a terrestrial point-to-point radio link between two named sites.

use propagation::{Endpoint, LinkBudgetInput};
use serde::Deserialize;
use simkit::{
    BuildCtx, Entity, FieldGrid, FieldRef, LinkView, Module, Panel, SimError, Status, StepCtx,
};

use crate::common::{
    CoverageCfg, Grid, Ground, ModelKind, PathEval, SiteCfg, check, evaluate, margin_status, num,
    parse,
};

pub(crate) const KIND: &str = "p2p-link";
pub(crate) const SUMMARY: &str =
    "Terrestrial point-to-point radio link between two sites, with terrain and coverage";

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct Cfg {
    /// The sending site. The coverage field is drawn around it.
    a: SiteCfg,
    /// The receiving site.
    b: SiteCfg,
    #[serde(default = "d_model")]
    model: String,
    frequency_hz: f64,
    #[serde(default = "d_bw")]
    bandwidth_hz: f64,
    #[serde(default = "d_power")]
    tx_power_dbm: f64,
    #[serde(default = "d_snr")]
    required_snr_db: f64,
    #[serde(default = "d_nf")]
    noise_figure_db: f64,
    /// Number of terrain samples along the path.
    #[serde(default = "d_points")]
    profile_points: usize,
    #[serde(default)]
    coverage: Option<CoverageCfg>,
}

fn d_model() -> String {
    "itm".to_owned()
}
fn d_bw() -> f64 {
    12_500.0
}
fn d_power() -> f64 {
    37.0
}
fn d_snr() -> f64 {
    10.0
}
fn d_nf() -> f64 {
    6.0
}
fn d_points() -> usize {
    128
}

struct Computed {
    ground: Ground,
    eval: Result<PathEval, String>,
    budget: Option<propagation::LinkBudget>,
    coverage: Option<FieldGrid>,
    coverage_note: String,
}

pub(crate) struct P2pLink {
    name: String,
    cfg: Cfg,
    model: ModelKind,
    computed: Option<Computed>,
}

pub(crate) fn build(
    name: &str,
    settings: &toml::Table,
    _ctx: &mut BuildCtx<'_>,
) -> Result<Box<dyn Module>, SimError> {
    let cfg: Cfg = parse(name, settings)?;
    cfg.a.validate(name)?;
    cfg.b.validate(name)?;
    let model = ModelKind::from_name(name, &cfg.model)?;
    check(name, "frequency_hz", cfg.frequency_hz, 1e6, 100e9)?;
    check(name, "bandwidth_hz", cfg.bandwidth_hz, 1.0, 1e9)?;
    check(name, "tx_power_dbm", cfg.tx_power_dbm, -50.0, 100.0)?;
    check(name, "required_snr_db", cfg.required_snr_db, -40.0, 60.0)?;
    check(name, "noise_figure_db", cfg.noise_figure_db, 0.0, 40.0)?;
    check(
        name,
        "profile_points",
        cfg.profile_points as f64,
        3.0,
        4096.0,
    )?;
    if let Some(c) = &cfg.coverage {
        c.validate(name)?;
    }
    Ok(Box::new(P2pLink {
        name: name.to_owned(),
        cfg,
        model,
        computed: None,
    }))
}

impl P2pLink {
    fn field_id(&self) -> String {
        format!("{}/coverage", self.name)
    }

    /// The link and its coverage do not change during a run: computed once, on the
    /// first step, when every provider module has had its chance to publish terrain.
    fn compute(&self, ground: Ground) -> Computed {
        let c = &self.cfg;
        let tx = c.a.endpoint();
        let rx = c.b.endpoint();
        let eval = evaluate(
            self.model,
            &ground,
            tx,
            rx,
            c.frequency_hz,
            c.profile_points,
            true,
        );
        let budget = eval
            .as_ref()
            .ok()
            .map(|e| self.budget(e.loss_db, c.b.gain_dbi));
        let mut coverage = None;
        let mut coverage_note = String::new();
        if let Some(cov) = c.coverage.as_ref().filter(|cov| cov.enabled) {
            let grid = Grid::around(c.a.lat, c.a.lon, cov.radius_m, cov.rows, cov.cols);
            let points = (c.profile_points / 2).clamp(24, 96);
            let mut fallback = 0usize;
            let field = grid.fill(
                &self.field_id(),
                &format!("{}: received power from {}", self.name, c.a.name),
                "dBm",
                |lat, lon| {
                    let cell = Endpoint {
                        lat,
                        lon,
                        height_agl_m: cov.rx_height_agl_m,
                        antenna_gain_dbi: cov.rx_gain_dbi,
                    };
                    let loss = match evaluate(
                        self.model,
                        &ground,
                        tx,
                        cell,
                        c.frequency_hz,
                        points,
                        false,
                    ) {
                        Ok(e) => e.loss_db,
                        Err(_) => {
                            // Too close for the model (ITM needs about 1 km): free space.
                            fallback += 1;
                            let d = terrain::geo::distance_m((tx.lat, tx.lon), (lat, lon)).max(1.0);
                            propagation::free_space_loss_db(d, c.frequency_hz)
                        }
                    };
                    Some(c.tx_power_dbm + c.a.gain_dbi + cov.rx_gain_dbi - loss)
                },
            );
            coverage_note = format!(
                "{} x {} cells, receiver at {} m above ground{}",
                cov.rows,
                cov.cols,
                cov.rx_height_agl_m,
                if fallback > 0 {
                    format!(", {fallback} near cells by free space")
                } else {
                    String::new()
                }
            );
            coverage = Some(field);
        }
        Computed {
            ground,
            eval,
            budget,
            coverage,
            coverage_note,
        }
    }

    fn budget(&self, loss_db: f64, rx_gain_dbi: f64) -> propagation::LinkBudget {
        let c = &self.cfg;
        LinkBudgetInput {
            tx_power_dbm: c.tx_power_dbm,
            tx_gain_dbi: c.a.gain_dbi,
            tx_loss_db: 0.0,
            path_loss_db: loss_db,
            rx_gain_dbi,
            rx_loss_db: 0.0,
            bandwidth_hz: c.bandwidth_hz,
            noise_figure_db: c.noise_figure_db,
            required_snr_db: c.required_snr_db,
        }
        .evaluate()
    }
}

impl Module for P2pLink {
    fn name(&self) -> &str {
        &self.name
    }

    fn kind(&self) -> &str {
        KIND
    }

    fn title(&self) -> String {
        format!("Link {} to {}", self.cfg.a.name, self.cfg.b.name)
    }

    fn step(&mut self, ctx: &mut StepCtx<'_>) -> Result<(), SimError> {
        if self.computed.is_none() {
            self.computed = Some(self.compute(Ground::from_shared(ctx.shared)));
        }
        let Some(f) = ctx.frame.as_deref_mut() else {
            return Ok(());
        };
        let Some(k) = self.computed.as_ref() else {
            return Ok(());
        };
        let c = &self.cfg;
        let m = &self.name;
        let id_a = format!("{m}/a");
        let id_b = format!("{m}/b");
        let status = k
            .budget
            .map_or(Status::Unknown, |b| margin_status(b.margin_db));
        for (id, s) in [(&id_a, &c.a), (&id_b, &c.b)] {
            let ground_m = k.ground.elevation_m(s.lat, s.lon);
            f.entity(
                Entity::earth(
                    m,
                    "station",
                    id.clone(),
                    s.name.clone(),
                    s.lat,
                    s.lon,
                    ground_m + s.height_agl_m,
                )
                .status(status)
                .prop("antenna_height_agl_m", num(s.height_agl_m, 1))
                .prop("ground_m", num(ground_m, 1))
                .prop("gain_dbi", num(s.gain_dbi, 1)),
            );
        }
        let mut panel = Panel::new(m, self.title())
            .row("Model", self.model.label(), "", Status::Unknown)
            .row(
                "Terrain",
                k.ground.label(),
                "",
                if k.ground.has_terrain() {
                    Status::Good
                } else {
                    Status::Warn
                },
            )
            .row(
                "Frequency",
                num(c.frequency_hz / 1e6, 3),
                "MHz",
                Status::Unknown,
            );
        let link_id = format!("{m}/link");
        let mut link = LinkView::new(
            m,
            "p2p",
            link_id.clone(),
            id_a,
            id_b,
            format!("{:.1} MHz, {}", c.frequency_hz / 1e6, c.model),
        )
        .status(status)
        .prop("model", c.model.clone())
        .prop("terrain", k.ground.label());
        match (&k.eval, k.budget) {
            (Ok(e), Some(b)) => {
                link = link
                    .metric("rx_power_dbm", b.rx_power_dbm)
                    .metric("snr_db", b.snr_db)
                    .metric("margin_db", b.margin_db)
                    .metric("path_loss_db", e.loss_db)
                    .metric("delay_s", e.delay_s)
                    .metric("distance_km", e.distance_m / 1000.0);
                panel = panel.row(
                    "Distance",
                    num(e.distance_m / 1000.0, 2),
                    "km",
                    Status::Unknown,
                );
                for (name, db) in &e.components {
                    panel = panel.row(&format!("Loss: {name}"), num(*db, 1), "dB", Status::Unknown);
                }
                panel = panel
                    .row("Path loss", num(e.loss_db, 1), "dB", Status::Unknown)
                    .row(
                        "Received power",
                        num(b.rx_power_dbm, 1),
                        "dBm",
                        Status::Unknown,
                    )
                    .row(
                        "Noise floor",
                        num(b.noise_floor_dbm, 1),
                        "dBm",
                        Status::Unknown,
                    )
                    .row("SNR", num(b.snr_db, 1), "dB", status)
                    .row(
                        &format!("Margin over {} dB", c.required_snr_db),
                        num(b.margin_db, 1),
                        "dB",
                        status,
                    )
                    .row("Delay", num(e.delay_s * 1e6, 1), "us", Status::Unknown);
                if let Some(p) = e.profile {
                    let los_status = if p.los { Status::Good } else { Status::Warn };
                    link = link
                        .prop("line_of_sight", p.los)
                        .prop("min_clearance_m", num(p.min_clearance_m, 1))
                        .prop("obstruction_at_km", num(p.at_distance_m / 1000.0, 2))
                        .prop("obstruction_elev_m", num(p.obstruction_elev_m, 1))
                        .prop("highest_terrain_m", num(p.max_elev_m, 1))
                        .prop("min_fresnel_ratio", num(p.min_fresnel_ratio, 2));
                    panel = panel
                        .row(
                            "Line of sight (k = 4/3)",
                            if p.los { "clear" } else { "blocked" },
                            "",
                            los_status,
                        )
                        .row(
                            "Tightest point",
                            format!(
                                "{:.1} m {} the ray, {:.1} km from {}, ground {:.0} m",
                                p.min_clearance_m.abs(),
                                if p.min_clearance_m >= 0.0 {
                                    "below"
                                } else {
                                    "above"
                                },
                                p.at_distance_m / 1000.0,
                                c.a.name,
                                p.obstruction_elev_m
                            ),
                            "",
                            los_status,
                        )
                        .row(
                            "Highest terrain on path",
                            num(p.max_elev_m, 0),
                            "m",
                            Status::Unknown,
                        );
                }
                for n in &e.notes {
                    panel = panel.row("Note", n.clone(), "", Status::Unknown);
                }
                f.series(format!("{link_id}/margin_db"), b.margin_db);
                f.series(format!("{link_id}/rx_power_dbm"), b.rx_power_dbm);
            }
            (Err(e), _) => {
                link = link.prop("error", e.clone());
                panel = panel.row("Model error", e.clone(), "", Status::Bad);
            }
            (Ok(_), None) => {}
        }
        if let Some(cov) = &k.coverage {
            panel = panel.row(
                "Coverage field",
                k.coverage_note.clone(),
                "",
                Status::Unknown,
            );
            f.field(FieldRef {
                id: cov.id.clone(),
                module: m.clone(),
                title: cov.title.clone(),
                unit: cov.unit.clone(),
                updated_t_ms: 0,
            });
        }
        f.link(link);
        f.panel(panel);
        Ok(())
    }

    fn field(&self, id: &str) -> Option<FieldGrid> {
        self.computed
            .as_ref()
            .and_then(|k| k.coverage.as_ref())
            .filter(|g| g.id == id)
            .cloned()
    }
}
