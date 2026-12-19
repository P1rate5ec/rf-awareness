//! `hf-link`: HF skywave between two stations through the simulated day.

use serde::Deserialize;
use sig_hf::{Environment, Ground as HfGround, HfLink, IonoParams, Mode, Prediction, Site};
use simkit::{
    BuildCtx, Entity, FieldGrid, FieldRef, LatLon, LinkView, LogEvent, Module, Panel, Severity,
    SimError, Status, StepCtx,
};

use crate::common::{NODATA, check, field_from, margin_status, num, parse, utc_text};

pub(crate) const KIND: &str = "hf-link";
pub(crate) const SUMMARY: &str =
    "HF skywave link through the day: MUF, LUF, SNR per frequency, skip zone (simplified model)";

/// The sentence every panel of this kind carries.
pub(crate) const HONESTY: &str = "simplified HF model, not VOACAP";

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct Station {
    name: String,
    lat: f64,
    lon: f64,
}

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct Coverage {
    #[serde(default = "d_true")]
    enabled: bool,
    /// Frequency of the map. Left out: the first of `frequencies_hz`.
    #[serde(default)]
    frequency_hz: Option<f64>,
    /// Half-height and half-width of the map around the sending station, degrees.
    #[serde(default = "d_span_lat")]
    span_lat_deg: f64,
    #[serde(default = "d_span_lon")]
    span_lon_deg: f64,
    #[serde(default = "d_rows")]
    rows: usize,
    #[serde(default = "d_cols")]
    cols: usize,
    /// Recompute after this much model time, s.
    #[serde(default = "d_cov_update")]
    update_s: f64,
}

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct Cfg {
    tx: Station,
    rx: Station,
    frequencies_hz: Vec<f64>,
    #[serde(default = "d_power")]
    tx_power_dbm: f64,
    #[serde(default = "d_gain")]
    tx_gain_dbi: f64,
    #[serde(default = "d_gain")]
    rx_gain_dbi: f64,
    #[serde(default = "d_bw")]
    bandwidth_hz: f64,
    #[serde(default = "d_snr")]
    required_snr_db: f64,
    /// Man-made noise at the receiver: city, residential, rural or quiet-rural.
    #[serde(default = "d_env")]
    environment: String,
    /// Smoothed sunspot number R12.
    #[serde(default = "d_r12")]
    r12: f64,
    /// Measured foF2 to use instead of the coarse built-in model, Hz.
    #[serde(default)]
    fo_f2_override_hz: Option<f64>,
    /// Ground for the ground wave: sea, wet, land or dry. Left out: sky wave only.
    #[serde(default)]
    ground_wave: Option<String>,
    /// Model seconds per second of platform time.
    #[serde(default = "d_one")]
    time_scale: f64,
    /// Recompute the link after this much model time, s.
    #[serde(default = "d_update")]
    update_s: f64,
    #[serde(default)]
    coverage: Option<Coverage>,
}

fn d_true() -> bool {
    true
}
fn d_span_lat() -> f64 {
    25.0
}
fn d_span_lon() -> f64 {
    45.0
}
fn d_rows() -> usize {
    17
}
fn d_cols() -> usize {
    31
}
fn d_cov_update() -> f64 {
    900.0
}
fn d_power() -> f64 {
    50.0
}
fn d_gain() -> f64 {
    2.0
}
fn d_bw() -> f64 {
    3000.0
}
fn d_snr() -> f64 {
    10.0
}
fn d_env() -> String {
    "residential".to_owned()
}
fn d_r12() -> f64 {
    80.0
}
fn d_one() -> f64 {
    1.0
}
fn d_update() -> f64 {
    300.0
}

struct State {
    model_unix_s: f64,
    preds: Vec<Result<Prediction, String>>,
    luf_hz: Option<f64>,
}

pub(crate) struct HfModule {
    name: String,
    cfg: Cfg,
    link: HfLink,
    rx: Site,
    state: Option<State>,
    was_open: Vec<Option<bool>>,
    field: Option<FieldGrid>,
    field_model_unix_s: f64,
    field_t_ms: u64,
    pending: Vec<LogEvent>,
}

pub(crate) fn build(
    name: &str,
    settings: &toml::Table,
    _ctx: &mut BuildCtx<'_>,
) -> Result<Box<dyn Module>, SimError> {
    let cfg: Cfg = parse(name, settings)?;
    for s in [&cfg.tx, &cfg.rx] {
        check(name, &format!("{}: lat", s.name), s.lat, -90.0, 90.0)?;
        check(name, &format!("{}: lon", s.name), s.lon, -180.0, 180.0)?;
    }
    if cfg.frequencies_hz.is_empty() || cfg.frequencies_hz.len() > 12 {
        return Err(SimError::module(
            name,
            "frequencies_hz needs 1 to 12 frequencies",
        ));
    }
    for f in &cfg.frequencies_hz {
        check(name, "frequencies_hz entry", *f, 2e6, 30e6)?;
    }
    check(name, "tx_power_dbm", cfg.tx_power_dbm, 0.0, 90.0)?;
    check(name, "bandwidth_hz", cfg.bandwidth_hz, 1.0, 100e3)?;
    check(name, "r12", cfg.r12, 0.0, 300.0)?;
    check(name, "time_scale", cfg.time_scale, 1e-3, 1e6)?;
    check(name, "update_s", cfg.update_s, 1.0, 86_400.0)?;
    if let Some(f) = cfg.fo_f2_override_hz {
        check(name, "fo_f2_override_hz", f, 1e6, 20e6)?;
    }
    let environment = match cfg.environment.as_str() {
        "city" => Environment::City,
        "residential" => Environment::Residential,
        "rural" => Environment::Rural,
        "quiet-rural" => Environment::QuietRural,
        other => {
            return Err(SimError::module(
                name,
                format!("environment `{other}`: use city, residential, rural or quiet-rural"),
            ));
        }
    };
    let ground = match cfg.ground_wave.as_deref() {
        None => None,
        Some("sea") => Some(HfGround::SEA),
        Some("wet") => Some(HfGround::WET),
        Some("land") => Some(HfGround::LAND),
        Some("dry") => Some(HfGround::DRY),
        Some(other) => {
            return Err(SimError::module(
                name,
                format!("ground_wave `{other}`: use sea, wet, land or dry"),
            ));
        }
    };
    if let Some(c) = &cfg.coverage {
        check(name, "coverage.rows", c.rows as f64, 2.0, 120.0)?;
        check(name, "coverage.cols", c.cols as f64, 2.0, 240.0)?;
        check(name, "coverage.span_lat_deg", c.span_lat_deg, 1.0, 80.0)?;
        check(name, "coverage.span_lon_deg", c.span_lon_deg, 1.0, 170.0)?;
        check(name, "coverage.update_s", c.update_s, 60.0, 86_400.0)?;
        if let Some(f) = c.frequency_hz {
            check(name, "coverage.frequency_hz", f, 2e6, 30e6)?;
        }
    }
    let link = HfLink {
        tx: Site::new(cfg.tx.lat, cfg.tx.lon),
        frequency_hz: cfg.frequencies_hz[0],
        tx_power_dbm: cfg.tx_power_dbm,
        tx_antenna_gain_dbi: cfg.tx_gain_dbi,
        rx_antenna_gain_dbi: cfg.rx_gain_dbi,
        bandwidth_hz: cfg.bandwidth_hz,
        required_snr_db: cfg.required_snr_db,
        environment,
        ground,
        iono: IonoParams {
            r12: cfg.r12,
            fo_f2_override_hz: cfg.fo_f2_override_hz,
            ..IonoParams::default()
        },
    };
    let rx = Site::new(cfg.rx.lat, cfg.rx.lon);
    link.predict(rx, 0.0)
        .map_err(|e| SimError::module(name, e))?;
    let n = cfg.frequencies_hz.len();
    Ok(Box::new(HfModule {
        name: name.to_owned(),
        cfg,
        link,
        rx,
        state: None,
        was_open: vec![None; n],
        field: None,
        field_model_unix_s: f64::NEG_INFINITY,
        field_t_ms: 0,
        pending: Vec::new(),
    }))
}

fn mode_text(p: &Prediction) -> String {
    match p.mode {
        Mode::GroundWave => "ground wave".to_owned(),
        Mode::F2 => format!("{} hop F2", p.hops),
        Mode::E => format!("{} hop E", p.hops),
    }
}

impl HfModule {
    fn field_id(&self) -> String {
        format!("{}/snr", self.name)
    }

    fn mhz_label(f_hz: f64) -> String {
        format!("{:.3}", f_hz / 1e6)
            .trim_end_matches('0')
            .trim_end_matches('.')
            .to_owned()
    }

    fn update_link(&mut self, model_unix_s: f64, t_ms: u64) {
        let preds: Vec<Result<Prediction, String>> = self
            .cfg
            .frequencies_hz
            .iter()
            .map(|f| {
                self.link
                    .predict_at(self.rx, model_unix_s, *f)
                    .map_err(|e| e.to_string())
            })
            .collect();
        let luf_hz = self.link.luf_hz(self.rx, model_unix_s).ok().flatten();
        for (i, p) in preds.iter().enumerate() {
            let Ok(p) = p else { continue };
            let usable = p.open && p.margin_db >= 0.0;
            if let Some(before) = self.was_open[i]
                && before != usable
            {
                let f_txt = Self::mhz_label(self.cfg.frequencies_hz[i]);
                self.pending.push(LogEvent {
                    t_ms,
                    module: self.name.clone(),
                    severity: if usable { Severity::Info } else { Severity::Warn },
                    kind: if usable { "hf_open" } else { "hf_closed" }.to_owned(),
                    text: if usable {
                        format!(
                            "{f_txt} MHz opened {} to {} at {} model time ({}, SNR {:.0} dB; {HONESTY})",
                            self.cfg.tx.name,
                            self.cfg.rx.name,
                            utc_text(model_unix_s),
                            mode_text(p),
                            p.snr_db
                        )
                    } else {
                        format!(
                            "{f_txt} MHz closed {} to {} at {} model time ({}; {HONESTY})",
                            self.cfg.tx.name,
                            self.cfg.rx.name,
                            utc_text(model_unix_s),
                            if p.open {
                                "SNR below the required value"
                            } else {
                                "frequency above the MUF"
                            }
                        )
                    },
                    lat: None,
                    lon: None,
                    entity: Some(format!("{}/{f_txt}MHz", self.name)),
                });
            }
            self.was_open[i] = Some(usable);
        }
        self.state = Some(State {
            model_unix_s,
            preds,
            luf_hz,
        });
    }

    fn update_field(&mut self, model_unix_s: f64, t_ms: u64) {
        let Some(c) = self.cfg.coverage.as_ref().filter(|c| c.enabled) else {
            return;
        };
        let f_hz = c.frequency_hz.unwrap_or(self.cfg.frequencies_hz[0]);
        let sw = Site::new(
            (self.cfg.tx.lat - c.span_lat_deg).max(-85.0),
            self.cfg.tx.lon - c.span_lon_deg,
        );
        let ne = Site::new(
            (self.cfg.tx.lat + c.span_lat_deg).min(85.0),
            self.cfg.tx.lon + c.span_lon_deg,
        );
        let link = HfLink {
            frequency_hz: f_hz,
            ..self.link
        };
        let Ok(g) = link.coverage_grid(sw, ne, c.rows, c.cols, model_unix_s) else {
            return;
        };
        let values: Vec<f64> = g
            .snr_db
            .iter()
            .zip(&g.open)
            .map(|(snr, open)| {
                if *open && snr.is_finite() {
                    *snr
                } else {
                    NODATA
                }
            })
            .collect();
        self.field = Some(field_from(
            &self.field_id(),
            &format!(
                "{}: median SNR from {} at {} MHz where the band is open (no data = skip zone or closed; {HONESTY})",
                self.name,
                self.cfg.tx.name,
                Self::mhz_label(f_hz)
            ),
            "dB",
            LatLon {
                lat: sw.lat_deg,
                lon: sw.lon_deg,
            },
            LatLon {
                lat: ne.lat_deg,
                lon: ne.lon_deg,
            },
            c.rows,
            c.cols,
            values,
        ));
        self.field_model_unix_s = model_unix_s;
        self.field_t_ms = t_ms;
    }
}

impl Module for HfModule {
    fn name(&self) -> &str {
        &self.name
    }

    fn kind(&self) -> &str {
        KIND
    }

    fn title(&self) -> String {
        format!("HF {} to {}", self.cfg.tx.name, self.cfg.rx.name)
    }

    fn step(&mut self, ctx: &mut StepCtx<'_>) -> Result<(), SimError> {
        let model_unix_s = ctx.time.start_unix_s as f64 + ctx.time.t_s() * self.cfg.time_scale;
        let due = self
            .state
            .as_ref()
            .is_none_or(|s| model_unix_s - s.model_unix_s >= self.cfg.update_s);
        if due {
            self.update_link(model_unix_s, ctx.time.t_ms);
        }
        let cov_update = self.cfg.coverage.as_ref().map_or(900.0, |c| c.update_s);
        if model_unix_s - self.field_model_unix_s >= cov_update {
            self.update_field(model_unix_s, ctx.time.t_ms);
        }
        let Some(f) = ctx.frame.as_deref_mut() else {
            return Ok(());
        };
        for e in self.pending.drain(..) {
            f.event(e);
        }
        let Some(st) = self.state.as_ref() else {
            return Ok(());
        };
        let m = &self.name;
        let c = &self.cfg;
        let tx_id = format!("{m}/tx");
        let rx_id = format!("{m}/rx");
        let any_usable = st
            .preds
            .iter()
            .any(|p| p.as_ref().is_ok_and(|p| p.open && p.margin_db >= 0.0));
        let station_status = if any_usable {
            Status::Good
        } else {
            Status::Bad
        };
        f.entity(
            Entity::earth(
                m,
                "station",
                tx_id.clone(),
                c.tx.name.clone(),
                c.tx.lat,
                c.tx.lon,
                0.0,
            )
            .status(station_status),
        );
        f.entity(
            Entity::earth(
                m,
                "station",
                rx_id.clone(),
                c.rx.name.clone(),
                c.rx.lat,
                c.rx.lon,
                0.0,
            )
            .status(station_status),
        );
        let mut panel = Panel::new(m, self.title())
            .row("Model", HONESTY, "", Status::Warn)
            .row(
                "Model time (UTC)",
                utc_text(model_unix_s),
                "",
                Status::Unknown,
            );
        if (c.time_scale - 1.0).abs() > 1e-9 {
            panel = panel.row(
                "Time scale",
                format!("1 s of platform time = {} s of model time", c.time_scale),
                "",
                Status::Unknown,
            );
        }
        if let Some(Ok(p)) = st.preds.first() {
            panel = panel
                .row(
                    "Distance",
                    num(p.distance_m / 1000.0, 0),
                    "km",
                    Status::Unknown,
                )
                .row(
                    "MUF (path basic)",
                    num(p.muf_hz / 1e6, 2),
                    "MHz",
                    Status::Unknown,
                )
                .row(
                    "foF2 (lowest on path)",
                    num(p.fo_f2_hz / 1e6, 2),
                    "MHz",
                    Status::Unknown,
                );
            f.series(format!("{m}/muf_mhz"), p.muf_hz / 1e6);
            f.series(format!("{m}/fo_f2_mhz"), p.fo_f2_hz / 1e6);
        }
        match st.luf_hz {
            Some(l) => {
                panel = panel.row("LUF (this link)", num(l / 1e6, 1), "MHz", Status::Unknown);
                f.series(format!("{m}/luf_mhz"), l / 1e6);
            }
            None => {
                panel = panel.row("LUF (this link)", "no usable frequency", "", Status::Bad);
            }
        }
        for (f_hz, p) in c.frequencies_hz.iter().zip(&st.preds) {
            let f_txt = Self::mhz_label(*f_hz);
            let link_id = format!("{m}/{f_txt}MHz");
            match p {
                Ok(p) => {
                    let status = if p.open {
                        margin_status(p.margin_db)
                    } else {
                        Status::Bad
                    };
                    let state = if !p.open {
                        if p.in_skip_zone {
                            "closed (skip zone)"
                        } else {
                            "closed (above MUF)"
                        }
                    } else if p.margin_db >= 0.0 {
                        "open"
                    } else {
                        "open, too weak"
                    };
                    panel = panel.row(
                        &format!("{f_txt} MHz"),
                        format!(
                            "{state}, {}, SNR {:.1} dB, margin {:.1} dB",
                            mode_text(p),
                            p.snr_db,
                            p.margin_db
                        ),
                        "",
                        status,
                    );
                    f.link(
                        LinkView::new(
                            m,
                            "hf",
                            link_id.clone(),
                            tx_id.clone(),
                            rx_id.clone(),
                            format!("{f_txt} MHz {state}"),
                        )
                        .status(status)
                        .metric("snr_db", p.snr_db)
                        .metric("margin_db", p.margin_db)
                        .metric("rx_power_dbm", p.rx_power_dbm)
                        .metric("noise_dbm", p.noise_dbm)
                        .metric("path_loss_db", p.total_loss_db)
                        .metric("absorption_db", p.absorption_db)
                        .metric("muf_mhz", p.muf_hz / 1e6)
                        .metric("hops", f64::from(p.hops))
                        .metric("elevation_deg", p.elevation_deg)
                        .prop("open", p.open)
                        .prop("usable", p.open && p.margin_db >= 0.0)
                        .prop("in_skip_zone", p.in_skip_zone)
                        .prop("mode", mode_text(p))
                        .prop("reliability_class", format!("{:?}", p.reliability))
                        .prop("model", HONESTY),
                    );
                    f.series(format!("{link_id}/snr_db"), p.snr_db);
                    f.series(
                        format!("{link_id}/usable"),
                        if p.open && p.margin_db >= 0.0 {
                            1.0
                        } else {
                            0.0
                        },
                    );
                }
                Err(e) => {
                    panel = panel.row(&format!("{f_txt} MHz"), e.clone(), "", Status::Bad);
                }
            }
        }
        if let Some(g) = &self.field {
            f.field(FieldRef {
                id: g.id.clone(),
                module: m.clone(),
                title: g.title.clone(),
                unit: g.unit.clone(),
                updated_t_ms: self.field_t_ms,
            });
        }
        f.panel(panel);
        Ok(())
    }

    fn field(&self, id: &str) -> Option<FieldGrid> {
        self.field.as_ref().filter(|g| g.id == id).cloned()
    }
}
