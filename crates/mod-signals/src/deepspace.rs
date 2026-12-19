//! `deep-space`: Earth to another planet. Positions, light time, data rate from the
//! link budget, contact windows of ground stations, solar conjunction.
//!
//! Interesting changes take hours to months, so this kind runs on its own clock:
//! `model time = scenario start + platform time x time_scale`.

use serde::Deserialize;
use sig_deepspace::{
    AU_M, Body, ContactConfig, ContactWindow, DeepSpaceLink, Endpoint, Station, contact_windows,
    deep_space_link, dsn_stations, elevation_deg, find_code, jd_from_unix_s, position_m,
    sun_separation_deg,
};
use simkit::{
    BuildCtx, Entity, LinkView, LogEvent, Module, Panel, Severity, SimError, Status, StepCtx,
};

use crate::common::{C_M_S, check, duration_text, num, parse, rate_text, slug, utc_text};

pub(crate) const KIND: &str = "deep-space";
pub(crate) const SUMMARY: &str =
    "Earth to planet link: planet positions, light time, data rate, contact windows, conjunction";

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct StationCfg {
    name: String,
    lat: f64,
    lon: f64,
    #[serde(default)]
    alt_m: f64,
}

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct LinkCfg {
    #[serde(default = "d_tx_w")]
    tx_power_w: f64,
    #[serde(default = "d_tx_dish")]
    tx_dish_diameter_m: f64,
    #[serde(default = "d_tx_eff")]
    tx_dish_efficiency: f64,
    #[serde(default = "d_rx_dish")]
    rx_dish_diameter_m: f64,
    #[serde(default = "d_rx_eff")]
    rx_dish_efficiency: f64,
    #[serde(default = "d_freq")]
    frequency_hz: f64,
    #[serde(default = "d_tsys")]
    system_noise_temp_k: f64,
    #[serde(default = "d_losses")]
    losses_db: f64,
    #[serde(default = "d_mod_loss")]
    modulation_loss_db: f64,
    #[serde(default = "d_margin")]
    margin_db: f64,
    /// One of: uncoded, conv-7-1/2, rs-conv, turbo-1/2, turbo-1/3, turbo-1/6.
    #[serde(default = "d_code")]
    code: String,
}

impl Default for LinkCfg {
    fn default() -> Self {
        Self {
            tx_power_w: d_tx_w(),
            tx_dish_diameter_m: d_tx_dish(),
            tx_dish_efficiency: d_tx_eff(),
            rx_dish_diameter_m: d_rx_dish(),
            rx_dish_efficiency: d_rx_eff(),
            frequency_hz: d_freq(),
            system_noise_temp_k: d_tsys(),
            losses_db: d_losses(),
            modulation_loss_db: d_mod_loss(),
            margin_db: d_margin(),
            code: d_code(),
        }
    }
}

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct Cfg {
    /// Model seconds per second of platform time. 3600 = one hour per second.
    #[serde(default = "d_scale")]
    time_scale: f64,
    /// The far end of the link.
    #[serde(default = "d_remote")]
    remote: Body,
    /// More link targets, each with the same link settings.
    #[serde(default)]
    also: Vec<Body>,
    /// Bodies drawn in the solar-system view besides the link ends.
    #[serde(default = "d_show")]
    show: Vec<Body>,
    /// Ground stations. Left out: Goldstone, Madrid, Canberra.
    #[serde(default)]
    stations: Vec<StationCfg>,
    #[serde(default)]
    link: LinkCfg,
    #[serde(default = "d_mask")]
    station_mask_deg: f64,
    #[serde(default = "d_sep")]
    min_sun_earth_probe_deg: f64,
    /// How far ahead contact windows are searched, model s.
    #[serde(default = "d_horizon")]
    contact_horizon_s: f64,
    #[serde(default = "d_step")]
    contact_step_s: f64,
}

fn d_tx_w() -> f64 {
    100.0
}
fn d_tx_dish() -> f64 {
    3.0
}
fn d_tx_eff() -> f64 {
    0.55
}
fn d_rx_dish() -> f64 {
    34.0
}
fn d_rx_eff() -> f64 {
    0.7
}
fn d_freq() -> f64 {
    8.4e9
}
fn d_tsys() -> f64 {
    25.0
}
fn d_losses() -> f64 {
    1.0
}
fn d_mod_loss() -> f64 {
    0.5
}
fn d_margin() -> f64 {
    3.0
}
fn d_code() -> String {
    "turbo-1/6".to_owned()
}
fn d_scale() -> f64 {
    3600.0
}
fn d_remote() -> Body {
    Body::Mars
}
fn d_show() -> Vec<Body> {
    vec![Body::Mercury, Body::Venus, Body::Earth, Body::Mars]
}
fn d_mask() -> f64 {
    10.0
}
fn d_sep() -> f64 {
    3.0
}
fn d_horizon() -> f64 {
    2.0 * 86_400.0
}
fn d_step() -> f64 {
    600.0
}

fn body_name(b: Body) -> String {
    format!("{b:?}")
}

struct Target {
    body: Body,
    windows: Vec<ContactWindow>,
    /// Model unix time the window search started at.
    search_unix_s: f64,
    in_conjunction: Option<bool>,
    in_view: Vec<Option<bool>>,
}

pub(crate) struct DeepSpace {
    name: String,
    cfg: Cfg,
    stations: Vec<Station>,
    code: sig_deepspace::Code,
    targets: Vec<Target>,
}

pub(crate) fn build(
    name: &str,
    settings: &toml::Table,
    _ctx: &mut BuildCtx<'_>,
) -> Result<Box<dyn Module>, SimError> {
    let cfg: Cfg = parse(name, settings)?;
    check(name, "time_scale", cfg.time_scale, 1e-3, 1e8)?;
    check(name, "station_mask_deg", cfg.station_mask_deg, 0.0, 60.0)?;
    check(
        name,
        "min_sun_earth_probe_deg",
        cfg.min_sun_earth_probe_deg,
        0.0,
        30.0,
    )?;
    check(name, "contact_step_s", cfg.contact_step_s, 10.0, 86_400.0)?;
    check(
        name,
        "contact_horizon_s",
        cfg.contact_horizon_s,
        cfg.contact_step_s * 4.0,
        cfg.contact_step_s * 2000.0,
    )?;
    let l = &cfg.link;
    check(name, "link.tx_power_w", l.tx_power_w, 1e-3, 1e6)?;
    check(
        name,
        "link.tx_dish_diameter_m",
        l.tx_dish_diameter_m,
        0.05,
        100.0,
    )?;
    check(
        name,
        "link.rx_dish_diameter_m",
        l.rx_dish_diameter_m,
        0.05,
        500.0,
    )?;
    check(
        name,
        "link.tx_dish_efficiency",
        l.tx_dish_efficiency,
        0.05,
        1.0,
    )?;
    check(
        name,
        "link.rx_dish_efficiency",
        l.rx_dish_efficiency,
        0.05,
        1.0,
    )?;
    check(name, "link.frequency_hz", l.frequency_hz, 1e8, 1e11)?;
    check(
        name,
        "link.system_noise_temp_k",
        l.system_noise_temp_k,
        1.0,
        10_000.0,
    )?;
    let code = find_code(&l.code).ok_or_else(|| {
        SimError::module(
            name,
            format!(
                "link.code `{}`: use one of {}",
                l.code,
                sig_deepspace::CODES
                    .iter()
                    .map(|c| c.name)
                    .collect::<Vec<_>>()
                    .join(", ")
            ),
        )
    })?;
    let stations: Vec<Station> = if cfg.stations.is_empty() {
        dsn_stations()
    } else {
        for s in &cfg.stations {
            check(name, &format!("{}: lat", s.name), s.lat, -90.0, 90.0)?;
            check(name, &format!("{}: lon", s.name), s.lon, -180.0, 180.0)?;
        }
        cfg.stations
            .iter()
            .map(|s| Station {
                name: s.name.clone(),
                lat_deg: s.lat,
                lon_deg: s.lon,
                alt_m: s.alt_m,
            })
            .collect()
    };
    let mut bodies = vec![cfg.remote];
    for b in &cfg.also {
        if !bodies.contains(b) {
            bodies.push(*b);
        }
    }
    if bodies.iter().any(|b| matches!(b, Body::Earth | Body::Sun)) {
        return Err(SimError::module(
            name,
            "remote and also must be bodies other than Earth and the Sun",
        ));
    }
    let n = stations.len();
    Ok(Box::new(DeepSpace {
        name: name.to_owned(),
        cfg,
        stations,
        code,
        targets: bodies
            .into_iter()
            .map(|body| Target {
                body,
                windows: Vec::new(),
                search_unix_s: f64::NEG_INFINITY,
                in_conjunction: None,
                in_view: vec![None; n],
            })
            .collect(),
    }))
}

fn au(p: [f64; 3]) -> [f64; 3] {
    [p[0] / AU_M, p[1] / AU_M, p[2] / AU_M]
}

impl Module for DeepSpace {
    fn name(&self) -> &str {
        &self.name
    }

    fn kind(&self) -> &str {
        KIND
    }

    fn title(&self) -> String {
        format!("Deep space: Earth to {}", body_name(self.cfg.remote))
    }

    fn step(&mut self, ctx: &mut StepCtx<'_>) -> Result<(), SimError> {
        // Everything here is a function of model time, so it is evaluated on display
        // ticks only.
        let Some(f) = ctx.frame.as_deref_mut() else {
            return Ok(());
        };
        let m = &self.name;
        let c = &self.cfg;
        let err = |e: sig_deepspace::DeepSpaceError| SimError::module(m, e);
        let model_unix_s = ctx.time.start_unix_s as f64 + ctx.time.t_s() * c.time_scale;
        let jd = jd_from_unix_s(model_unix_s);
        let earth = position_m(Body::Earth, jd);
        let earth_id = format!("{m}/earth");

        f.entity(
            Entity::solar(m, "star", format!("{m}/sun"), "Sun", [0.0, 0.0, 0.0])
                .status(Status::Good),
        );
        let mut drawn: Vec<Body> = vec![Body::Earth];
        drawn.extend(self.targets.iter().map(|t| t.body));
        for b in &c.show {
            if !drawn.contains(b) && *b != Body::Sun {
                drawn.push(*b);
            }
        }
        for b in &drawn {
            let p = position_m(*b, jd);
            if p.iter().all(|v| v.is_finite()) {
                f.entity(
                    Entity::solar(
                        m,
                        "planet",
                        format!("{m}/{}", slug(&body_name(*b))),
                        body_name(*b),
                        au(p),
                    )
                    .status(Status::Good)
                    .prop(
                        "distance_from_sun_au",
                        num((p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt() / AU_M, 4),
                    ),
                );
            }
        }

        let mut any_in_view = vec![false; self.stations.len()];
        let mut station_props: Vec<Vec<(String, f64)>> = vec![Vec::new(); self.stations.len()];
        for target in &mut self.targets {
            let body = target.body;
            let bname = body_name(body);
            let remote = position_m(body, jd);
            let range_m = {
                let d = [
                    remote[0] - earth[0],
                    remote[1] - earth[1],
                    remote[2] - earth[2],
                ];
                (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt()
            };
            let light_s = range_m / C_M_S;
            let sep = sun_separation_deg(earth, remote);
            let conjunction = sep < c.min_sun_earth_probe_deg;
            let l = &c.link;
            let budget = deep_space_link(
                &DeepSpaceLink {
                    tx_power_w: l.tx_power_w,
                    tx_dish_diameter_m: l.tx_dish_diameter_m,
                    tx_dish_efficiency: l.tx_dish_efficiency,
                    rx_dish_diameter_m: l.rx_dish_diameter_m,
                    rx_dish_efficiency: l.rx_dish_efficiency,
                    freq_hz: l.frequency_hz,
                    range_m,
                    system_noise_temp_k: l.system_noise_temp_k,
                    losses_db: l.losses_db,
                    modulation_loss_db: l.modulation_loss_db,
                    margin_db: l.margin_db,
                },
                self.code,
            )
            .map_err(err)?;

            // Which stations see the target now.
            let mut in_view_now = Vec::with_capacity(self.stations.len());
            for (i, st) in self.stations.iter().enumerate() {
                let el = elevation_deg(
                    &Endpoint::Surface {
                        body: Body::Earth,
                        lat_deg: st.lat_deg,
                        lon_deg: st.lon_deg,
                        alt_m: st.alt_m,
                    },
                    remote,
                    jd,
                )
                .map_err(err)?;
                let up = el >= c.station_mask_deg;
                in_view_now.push(up);
                any_in_view[i] |= up && !conjunction;
                station_props[i].push((format!("{}_elevation_deg", slug(&bname)), el));
                if let Some(before) = target.in_view[i]
                    && before != up
                {
                    f.event(LogEvent {
                        t_ms: ctx.time.t_ms,
                        module: m.clone(),
                        severity: Severity::Info,
                        kind: if up { "contact_start" } else { "contact_end" }.to_owned(),
                        text: format!(
                            "{} {} {bname} at {} model time",
                            st.name,
                            if up {
                                "rises above the mask for"
                            } else {
                                "loses"
                            },
                            utc_text(model_unix_s)
                        ),
                        lat: Some(st.lat_deg),
                        lon: Some(st.lon_deg),
                        entity: Some(format!("{m}/station-{}", slug(&st.name))),
                    });
                }
                target.in_view[i] = Some(up);
            }
            if let Some(before) = target.in_conjunction
                && before != conjunction
            {
                f.event(LogEvent {
                    t_ms: ctx.time.t_ms,
                    module: m.clone(),
                    severity: if conjunction {
                        Severity::Warn
                    } else {
                        Severity::Info
                    },
                    kind: if conjunction {
                        "conjunction_start"
                    } else {
                        "conjunction_end"
                    }
                    .to_owned(),
                    text: format!(
                        "{bname}: Sun-Earth-probe angle {sep:.1} deg, {} the {} deg limit",
                        if conjunction { "below" } else { "back above" },
                        c.min_sun_earth_probe_deg
                    ),
                    lat: None,
                    lon: None,
                    entity: Some(format!("{m}/{}", slug(&bname))),
                });
            }
            target.in_conjunction = Some(conjunction);

            // Contact windows ahead, searched again when half the horizon has passed.
            if model_unix_s - target.search_unix_s >= c.contact_horizon_s / 2.0 {
                target.windows = contact_windows(
                    &ContactConfig {
                        remote: Endpoint::Center { body },
                        stations: self.stations.clone(),
                        station_mask_deg: c.station_mask_deg,
                        remote_mask_deg: 0.0,
                        min_sun_earth_probe_deg: c.min_sun_earth_probe_deg,
                    },
                    jd,
                    c.contact_horizon_s,
                    c.contact_step_s,
                )
                .map_err(err)?;
                target.search_unix_s = model_unix_s;
            }
            let since_search = model_unix_s - target.search_unix_s;

            let n_view = in_view_now.iter().filter(|v| **v).count();
            let status = if conjunction {
                Status::Bad
            } else if n_view == 0 {
                Status::Warn
            } else {
                Status::Good
            };
            let link_id = format!("{m}/earth-{}", slug(&bname));
            f.link(
                LinkView::new(
                    m,
                    "deepspace",
                    link_id.clone(),
                    format!("{m}/{}", slug(&bname)),
                    earth_id.clone(),
                    format!("{bname} to Earth, {:.1} GHz", l.frequency_hz / 1e9),
                )
                .status(status)
                .metric("distance_au", range_m / AU_M)
                .metric("distance_km", range_m / 1000.0)
                .metric("delay_s", light_s)
                .metric("light_time_min", light_s / 60.0)
                .metric("data_rate_bps", budget.max_data_rate_bps)
                .metric("rx_power_dbm", budget.rx_power_dbm)
                .metric("pt_n0_dbhz", budget.pt_n0_dbhz)
                .metric("sun_earth_probe_deg", sep)
                .metric("stations_in_view", n_view as f64)
                .prop("conjunction", conjunction)
                .prop("code", self.code.name)
                .prop("model_utc", utc_text(model_unix_s)),
            );
            f.series(format!("{link_id}/light_time_min"), light_s / 60.0);
            f.series(format!("{link_id}/distance_au"), range_m / AU_M);
            f.series(format!("{link_id}/data_rate_bps"), budget.max_data_rate_bps);
            f.series(format!("{link_id}/sun_earth_probe_deg"), sep);
            f.series(format!("{link_id}/stations_in_view"), n_view as f64);

            let mut panel = Panel::new(m, format!("Deep space: {bname} to Earth"))
                .row(
                    "Model date (UTC)",
                    utc_text(model_unix_s),
                    "",
                    Status::Unknown,
                )
                .row(
                    "Time scale",
                    format!(
                        "1 s of platform time = {} of model time",
                        duration_text(c.time_scale)
                    ),
                    "",
                    Status::Unknown,
                )
                .row("Distance", num(range_m / AU_M, 4), "AU", Status::Unknown)
                .row(
                    "Distance in km",
                    num(range_m / 1e9, 2),
                    "million km",
                    Status::Unknown,
                )
                .row(
                    "One-way light time",
                    num(light_s / 60.0, 2),
                    "min",
                    Status::Unknown,
                )
                .row(
                    "Round trip",
                    num(2.0 * light_s / 60.0, 2),
                    "min",
                    Status::Unknown,
                )
                .row(
                    "Sun-Earth-probe angle",
                    num(sep, 1),
                    "deg",
                    if conjunction {
                        Status::Bad
                    } else {
                        Status::Good
                    },
                )
                .row(
                    "Solar conjunction",
                    if conjunction {
                        format!(
                            "yes: below {} deg, link treated as unavailable",
                            c.min_sun_earth_probe_deg
                        )
                    } else {
                        "no".to_owned()
                    },
                    "",
                    if conjunction {
                        Status::Bad
                    } else {
                        Status::Good
                    },
                )
                .row(
                    "Link",
                    format!(
                        "{} W, {} m dish to a {} m dish, {:.1} GHz, {}",
                        l.tx_power_w,
                        l.tx_dish_diameter_m,
                        l.rx_dish_diameter_m,
                        l.frequency_hz / 1e9,
                        self.code.name
                    ),
                    "",
                    Status::Unknown,
                )
                .row(
                    "Space loss",
                    num(budget.space_loss_db, 1),
                    "dB",
                    Status::Unknown,
                )
                .row(
                    "Received power",
                    num(budget.rx_power_dbm, 1),
                    "dBm",
                    Status::Unknown,
                )
                .row("Pt/N0", num(budget.pt_n0_dbhz, 1), "dB-Hz", Status::Unknown)
                .row(
                    &format!("Data rate with {} dB margin", l.margin_db),
                    rate_text(budget.max_data_rate_bps),
                    "",
                    status,
                )
                .row(
                    "Stations in view now",
                    {
                        let names: Vec<&str> = self
                            .stations
                            .iter()
                            .zip(&in_view_now)
                            .filter(|(_, up)| **up)
                            .map(|(s, _)| s.name.as_str())
                            .collect();
                        if names.is_empty() {
                            "none".to_owned()
                        } else {
                            names.join(", ")
                        }
                    },
                    "",
                    status,
                );
            for st in &self.stations {
                // The window in progress, or else the next one, for this station.
                let w = target
                    .windows
                    .iter()
                    .find(|w| w.station == st.name && w.end_s > since_search);
                let text = match w {
                    Some(w) if w.start_s <= since_search => {
                        format!("in contact, {} left", duration_text(w.end_s - since_search))
                    }
                    Some(w) => format!(
                        "next in {}, lasting {}",
                        duration_text(w.start_s - since_search),
                        duration_text(w.end_s - w.start_s)
                    ),
                    None => format!(
                        "none in the next {}",
                        duration_text(c.contact_horizon_s - since_search)
                    ),
                };
                panel = panel.row(&format!("Contact: {}", st.name), text, "", Status::Unknown);
            }
            panel = panel.row(
                "Model",
                "planet centres (VSOP87), no spacecraft orbit, no occultation by the planet, clear-sky budget",
                "",
                Status::Unknown,
            );
            f.panel(panel);
        }

        for (i, st) in self.stations.iter().enumerate() {
            let mut e = Entity::earth(
                m,
                "station",
                format!("{m}/station-{}", slug(&st.name)),
                st.name.clone(),
                st.lat_deg,
                st.lon_deg,
                st.alt_m,
            )
            .status(if any_in_view[i] {
                Status::Good
            } else {
                Status::Off
            });
            for (k, v) in &station_props[i] {
                e = e.prop(k, num(*v, 1));
            }
            f.entity(e);
        }
        Ok(())
    }
}
