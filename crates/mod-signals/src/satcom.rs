//! `satcom`: a GEO broadcast downlink (default: Blockstream Satellite) at a ground site.

use serde::Deserialize;
use sig_sat::budget::{gas_loss_simple_db, noise_temp_from_nf_k};
use sig_sat::{
    LinkInput, Polarization, RainPath, SatSystem, Site, SystemBeam, block_delivery,
    closing_modcods, find_modcod, geo_look, link_budget, rain_attenuation_db, rain_height_simple_m,
};
use simkit::{
    BuildCtx, Entity, LinkView, LogEvent, Module, Panel, Severity, SimError, Status, StepCtx,
};

use crate::common::{check, duration_text, margin_status, num, parse, rate_text};

pub(crate) const KIND: &str = "satcom";
pub(crate) const SUMMARY: &str = "GEO satellite broadcast downlink: look angles, C/N0, rain fade, DVB-S2 MODCODs, block delivery";

/// Height of the geostationary orbit above the equator, m.
const GEO_ALT_M: f64 = 35_786_000.0;

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct SiteCfg {
    name: String,
    lat: f64,
    lon: f64,
    #[serde(default)]
    alt_m: f64,
}

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct RainEvent {
    start_s: f64,
    end_s: f64,
    rate_mm_h: f64,
}

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct Cfg {
    site: SiteCfg,
    /// `blockstream`, or the path of a system parameter file (TOML, same layout as
    /// `crates/sig-sat/params/blockstream_satellite.toml`), relative to the scenario.
    #[serde(default = "d_system")]
    system: String,
    /// Beam alias or satellite name in the system file. Left out: the first beam.
    #[serde(default)]
    beam: Option<String>,
    #[serde(default = "d_dish")]
    dish_diameter_m: f64,
    #[serde(default = "d_eff")]
    dish_efficiency: f64,
    #[serde(default = "d_lnb")]
    lnb_noise_figure_db: f64,
    #[serde(default = "d_tant")]
    antenna_noise_temp_k: f64,
    #[serde(default = "d_point")]
    pointing_loss_db: f64,
    #[serde(default)]
    other_loss_db: f64,
    #[serde(default = "d_impl")]
    implementation_margin_db: f64,
    /// Rain rate outside the rain events, mm/h.
    #[serde(default)]
    rain_mm_h: f64,
    #[serde(default)]
    rain_events: Vec<RainEvent>,
    #[serde(default = "d_block")]
    block_bytes: f64,
    /// Share of the link that carries new-block data, 0 to 1.
    #[serde(default = "d_one")]
    stream_share: f64,
    /// Encapsulation and FEC overhead as a fraction.
    #[serde(default = "d_overhead")]
    overhead: f64,
}

fn d_system() -> String {
    "blockstream".to_owned()
}
fn d_dish() -> f64 {
    0.9
}
fn d_eff() -> f64 {
    0.6
}
fn d_lnb() -> f64 {
    0.7
}
fn d_tant() -> f64 {
    35.0
}
fn d_point() -> f64 {
    0.3
}
fn d_impl() -> f64 {
    1.0
}
fn d_block() -> f64 {
    1.5e6
}
fn d_one() -> f64 {
    1.0
}
fn d_overhead() -> f64 {
    0.1
}

pub(crate) struct Satcom {
    name: String,
    cfg: Cfg,
    system: SatSystem,
    beam: SystemBeam,
    polarization: Polarization,
    outage_s: f64,
    was_up: Option<bool>,
    was_raining: bool,
}

pub(crate) fn build(
    name: &str,
    settings: &toml::Table,
    ctx: &mut BuildCtx<'_>,
) -> Result<Box<dyn Module>, SimError> {
    let cfg: Cfg = parse(name, settings)?;
    check(name, "site.lat", cfg.site.lat, -90.0, 90.0)?;
    check(name, "site.lon", cfg.site.lon, -180.0, 180.0)?;
    check(name, "site.alt_m", cfg.site.alt_m, -500.0, 9000.0)?;
    check(name, "dish_diameter_m", cfg.dish_diameter_m, 0.1, 40.0)?;
    check(name, "dish_efficiency", cfg.dish_efficiency, 0.1, 1.0)?;
    check(
        name,
        "lnb_noise_figure_db",
        cfg.lnb_noise_figure_db,
        0.0,
        10.0,
    )?;
    check(
        name,
        "antenna_noise_temp_k",
        cfg.antenna_noise_temp_k,
        1.0,
        1000.0,
    )?;
    check(name, "pointing_loss_db", cfg.pointing_loss_db, 0.0, 30.0)?;
    check(name, "other_loss_db", cfg.other_loss_db, 0.0, 30.0)?;
    check(
        name,
        "implementation_margin_db",
        cfg.implementation_margin_db,
        0.0,
        10.0,
    )?;
    check(name, "rain_mm_h", cfg.rain_mm_h, 0.0, 300.0)?;
    check(name, "block_bytes", cfg.block_bytes, 1.0, 1e9)?;
    check(name, "stream_share", cfg.stream_share, 0.001, 1.0)?;
    check(name, "overhead", cfg.overhead, 0.0, 10.0)?;
    for e in &cfg.rain_events {
        check(name, "rain_events.rate_mm_h", e.rate_mm_h, 0.0, 300.0)?;
        if !(e.start_s.is_finite() && e.end_s.is_finite() && e.end_s > e.start_s) {
            return Err(SimError::module(
                name,
                "rain_events: end_s must be after start_s",
            ));
        }
    }
    let system = if cfg.system == "blockstream" {
        sig_sat::blockstream().map_err(|e| SimError::module(name, e))?
    } else {
        let path = ctx.resolve(&cfg.system);
        let text = std::fs::read_to_string(&path)
            .map_err(|e| SimError::module(name, format!("system file {}: {e}", path.display())))?;
        SatSystem::from_toml(&text).map_err(|e| SimError::module(name, e))?
    };
    let beam = match &cfg.beam {
        Some(key) => system.beam(key).cloned().ok_or_else(|| {
            SimError::module(
                name,
                format!(
                    "no beam `{key}` in {}; beams: {}",
                    system.name,
                    system
                        .beams
                        .iter()
                        .map(|b| b.alias.as_str())
                        .collect::<Vec<_>>()
                        .join(", ")
                ),
            )
        })?,
        None => system
            .beams
            .first()
            .cloned()
            .ok_or_else(|| SimError::module(name, "the system file has no beams"))?,
    };
    if find_modcod(&system.modcod).is_none() {
        return Err(SimError::module(
            name,
            format!(
                "the system file names an unknown MODCOD `{}`",
                system.modcod
            ),
        ));
    }
    let polarization = match beam.polarization.to_ascii_uppercase().as_str() {
        "H" => Polarization::Horizontal,
        "V" => Polarization::Vertical,
        _ => Polarization::Circular,
    };
    Ok(Box::new(Satcom {
        name: name.to_owned(),
        cfg,
        system,
        beam,
        polarization,
        outage_s: 0.0,
        was_up: None,
        was_raining: false,
    }))
}

impl Satcom {
    fn rain_rate(&self, t_s: f64) -> f64 {
        self.cfg
            .rain_events
            .iter()
            .filter(|e| t_s >= e.start_s && t_s < e.end_s)
            .map(|e| e.rate_mm_h)
            .fold(self.cfg.rain_mm_h, f64::max)
    }
}

impl Module for Satcom {
    fn name(&self) -> &str {
        &self.name
    }

    fn kind(&self) -> &str {
        KIND
    }

    fn title(&self) -> String {
        format!("{} at {}", self.system.name, self.cfg.site.name)
    }

    fn step(&mut self, ctx: &mut StepCtx<'_>) -> Result<(), SimError> {
        let c = &self.cfg;
        let m = &self.name;
        let t_s = ctx.time.t_s();
        let rain = self.rain_rate(t_s);
        let look = geo_look(
            Site {
                lat_deg: c.site.lat,
                lon_deg: c.site.lon,
                alt_m: c.site.alt_m,
            },
            self.beam.orbital_lon_deg,
        );
        let visible = look.el_deg >= 5.0;
        let f_hz = self.beam.downlink_freq_hz;
        // Rain fade at the present rain rate: P.838 specific attenuation times the
        // P.618 effective path length, evaluated with the present rate in place of the
        // statistical R0.01.
        let rain_db = if visible && rain > 0.0 {
            rain_attenuation_db(
                &RainPath {
                    freq_hz: f_hz,
                    el_deg: look.el_deg,
                    site_lat_deg: c.site.lat,
                    site_alt_m: c.site.alt_m,
                    rain_height_m: rain_height_simple_m(c.site.lat),
                    r001_mm_h: rain,
                    polarization: self.polarization,
                },
                0.01,
            )
            .map_err(|e| SimError::module(m, e))?
        } else {
            0.0
        };
        let gas_db = gas_loss_simple_db(f_hz, look.el_deg);
        let budget = link_budget(&LinkInput {
            eirp_dbm: self.beam.assumed_carrier_eirp_dbm,
            freq_hz: f_hz,
            slant_range_m: look.slant_range_m,
            pointing_loss_db: c.pointing_loss_db,
            gas_loss_db: gas_db,
            rain_loss_db: rain_db,
            other_loss_db: c.other_loss_db,
            dish_diameter_m: c.dish_diameter_m,
            dish_efficiency: c.dish_efficiency,
            lnb_noise_temp_k: noise_temp_from_nf_k(c.lnb_noise_figure_db),
            antenna_noise_temp_k: c.antenna_noise_temp_k,
            symbol_rate_baud: self.system.symbol_rate_baud,
        })
        .map_err(|e| SimError::module(m, e))?;
        let Some(modcod) = find_modcod(&self.system.modcod) else {
            return Err(SimError::module(m, "unknown system MODCOD"));
        };
        // Margin of the MODCOD the system uses, after the implementation margin.
        let margin_db = budget.esn0_db - c.implementation_margin_db - modcod.esn0_db;
        let up = visible && margin_db >= 0.0;
        if up {
            self.outage_s = 0.0;
        } else {
            self.outage_s += ctx.time.dt_s();
        }
        let raining = rain > 0.0;
        let rain_changed = raining != self.was_raining;
        self.was_raining = raining;
        let up_changed = self.was_up.is_some_and(|w| w != up);
        self.was_up = Some(up);
        let Some(f) = ctx.frame.as_deref_mut() else {
            // Changes between display ticks are reported on the next display tick.
            if rain_changed {
                self.was_raining = !raining;
            }
            if up_changed {
                self.was_up = Some(!up);
            }
            return Ok(());
        };
        let sat_id = format!("{m}/satellite");
        let site_id = format!("{m}/site");
        if rain_changed {
            f.event(LogEvent {
                t_ms: ctx.time.t_ms,
                module: m.clone(),
                severity: Severity::Info,
                kind: if raining { "rain_start" } else { "rain_end" }.to_owned(),
                text: if raining {
                    format!(
                        "Rain at {}: {rain:.0} mm/h, modelled fade {rain_db:.1} dB at {:.1} GHz",
                        c.site.name,
                        f_hz / 1e9
                    )
                } else {
                    format!("Rain ended at {}", c.site.name)
                },
                lat: Some(c.site.lat),
                lon: Some(c.site.lon),
                entity: Some(site_id.clone()),
            });
        }
        if up_changed {
            f.event(LogEvent {
                t_ms: ctx.time.t_ms,
                module: m.clone(),
                severity: if up { Severity::Info } else { Severity::Alert },
                kind: if up { "satcom_up" } else { "satcom_down" }.to_owned(),
                text: if up {
                    format!(
                        "{} downlink closes again at {} (margin {margin_db:.1} dB on {})",
                        self.system.name, c.site.name, modcod.name
                    )
                } else {
                    format!(
                        "{} downlink below the {} threshold at {} (margin {margin_db:.1} dB)",
                        self.system.name, modcod.name, c.site.name
                    )
                },
                lat: Some(c.site.lat),
                lon: Some(c.site.lon),
                entity: Some(site_id.clone()),
            });
        }
        let status = if !visible {
            Status::Bad
        } else {
            match margin_status(margin_db) {
                // A broadcast link with a few dB in hand is healthy.
                Status::Warn if margin_db >= 3.0 => Status::Good,
                s => s,
            }
        };
        f.entity(
            Entity::earth(
                m,
                "satellite",
                sat_id.clone(),
                format!("{} ({})", self.beam.satellite, self.beam.alias),
                0.0,
                self.beam.orbital_lon_deg,
                GEO_ALT_M,
            )
            .status(Status::Good)
            .prop("orbital_lon_deg", num(self.beam.orbital_lon_deg, 2))
            .prop("orbital_lon_unverified", true)
            .prop("band", self.beam.band.clone())
            .prop("region", self.beam.region.clone()),
        );
        f.entity(
            Entity::earth(
                m,
                "station",
                site_id.clone(),
                c.site.name.clone(),
                c.site.lat,
                c.site.lon,
                c.site.alt_m,
            )
            .status(status)
            .prop("dish_diameter_m", num(c.dish_diameter_m, 2))
            .prop("azimuth_deg", num(look.az_deg, 1))
            .prop("elevation_deg", num(look.el_deg, 1)),
        );
        let closing = closing_modcods(
            budget.esn0_db,
            self.system.symbol_rate_baud,
            self.system.pilots,
            c.implementation_margin_db,
        );
        let system_rate = modcod.bit_rate_bps(self.system.symbol_rate_baud, self.system.pilots);
        let delivery = up
            .then(|| {
                block_delivery(
                    c.block_bytes,
                    system_rate,
                    c.stream_share,
                    c.overhead,
                    0.0,
                    1.0,
                )
                .ok()
            })
            .flatten();
        let unverified: Vec<serde_json::Value> = self
            .system
            .unverified
            .iter()
            .map(|s| serde_json::Value::from(s.clone()))
            .collect();
        let mut link = LinkView::new(
            m,
            "satcom",
            format!("{m}/downlink"),
            sat_id,
            site_id,
            format!("{:.1} MHz {}", f_hz / 1e6, self.system.modcod),
        )
        .status(status)
        .metric("elevation_deg", look.el_deg)
        .metric("azimuth_deg", look.az_deg)
        .metric("slant_range_km", look.slant_range_m / 1000.0)
        .metric("delay_s", look.delay_s)
        .metric("cn0_dbhz", budget.cn0_dbhz)
        .metric("esn0_db", budget.esn0_db)
        .metric("snr_db", budget.esn0_db)
        .metric("margin_db", margin_db)
        .metric("rain_fade_db", rain_db)
        .metric("rain_mm_h", rain)
        .metric("rx_power_dbm", budget.rx_power_dbm)
        .metric("modcods_closing", closing.len() as f64)
        .prop("system", self.system.name.clone())
        .prop("source", self.system.source.clone())
        .prop("as_of", self.system.as_of.clone())
        .prop("unverified", serde_json::Value::Array(unverified))
        .prop("notes", self.system.notes.clone());
        let mut panel = Panel::new(m, self.title())
            .row(
                "Satellite",
                format!(
                    "{} at {:.1} deg E, {} beam, {:.1} MHz {}",
                    self.beam.satellite,
                    self.beam.orbital_lon_deg,
                    self.beam.band,
                    f_hz / 1e6,
                    self.beam.polarization
                ),
                "",
                Status::Unknown,
            )
            .row(
                "Parameters read on",
                self.system.as_of.clone(),
                "",
                Status::Unknown,
            );
        if visible {
            panel = panel
                .row(
                    "Azimuth (true)",
                    num(look.az_deg, 1),
                    "deg",
                    Status::Unknown,
                )
                .row("Elevation", num(look.el_deg, 1), "deg", Status::Unknown);
        } else {
            panel = panel.row(
                "Elevation",
                format!("{:.1} deg: below the 5 deg limit, no link", look.el_deg),
                "",
                Status::Bad,
            );
        }
        panel = panel
            .row(
                "Slant range",
                num(look.slant_range_m / 1000.0, 0),
                "km",
                Status::Unknown,
            )
            .row(
                "One-way delay",
                num(look.delay_s * 1000.0, 1),
                "ms",
                Status::Unknown,
            )
            .row(
                "Free-space loss",
                num(budget.fspl_db, 1),
                "dB",
                Status::Unknown,
            )
            .row(
                "Dish",
                format!(
                    "{:.2} m, gain {:.1} dBi, G/T {:.1} dB/K",
                    c.dish_diameter_m, budget.rx_gain_dbi, budget.g_over_t_db_k
                ),
                "",
                Status::Unknown,
            )
            .row("Rain rate", num(rain, 1), "mm/h", Status::Unknown)
            .row(
                "Rain fade",
                num(rain_db, 2),
                "dB",
                if rain_db >= 3.0 {
                    Status::Warn
                } else {
                    Status::Unknown
                },
            )
            .row(
                "System noise temperature",
                num(budget.system_noise_temp_k, 0),
                "K",
                Status::Unknown,
            )
            .row("C/N0", num(budget.cn0_dbhz, 1), "dB-Hz", Status::Unknown)
            .row("Es/N0", num(budget.esn0_db, 1), "dB", status)
            .row(
                &format!("Margin on {} (system MODCOD)", modcod.name),
                num(margin_db, 1),
                "dB",
                status,
            )
            .row(
                "Operator's stated minimum / recommended SNR",
                format!(
                    "{:.2} dB / {:.1} dB",
                    self.system.min_snr_db, self.system.recommended_snr_db
                ),
                "",
                if budget.esn0_db >= self.system.recommended_snr_db {
                    Status::Good
                } else if budget.esn0_db >= self.system.min_snr_db {
                    Status::Warn
                } else {
                    Status::Bad
                },
            )
            .row(
                "DVB-S2 MODCODs that would close",
                match closing.last() {
                    Some(best) => format!(
                        "{} of 28, up to {} ({})",
                        closing.len(),
                        best.modcod.name,
                        rate_text(best.bit_rate_bps)
                    ),
                    None => "none".to_owned(),
                },
                "",
                Status::Unknown,
            )
            .row(
                "Bit rate on the system MODCOD",
                rate_text(system_rate),
                "",
                Status::Unknown,
            );
        match delivery {
            Some(d) => {
                link = link.metric("block_delivery_s", d.clear_s);
                panel = panel.row(
                    &format!("Bitcoin block of {:.1} MB arrives in", c.block_bytes / 1e6),
                    duration_text(d.clear_s),
                    "",
                    Status::Good,
                );
                f.series(format!("{m}/block_delivery_s"), d.clear_s);
            }
            None => {
                panel = panel.row(
                    &format!("Bitcoin block of {:.1} MB", c.block_bytes / 1e6),
                    format!(
                        "not arriving: link down for {} so far",
                        duration_text(self.outage_s)
                    ),
                    "",
                    Status::Bad,
                );
            }
        }
        panel = panel
            .row(
                "Assumed, not published",
                format!(
                    "carrier EIRP {:.0} dBm ({:.0} dBW); every C/N0 and margin here follows from it",
                    self.beam.assumed_carrier_eirp_dbm,
                    self.beam.assumed_carrier_eirp_dbm - 30.0
                ),
                "",
                Status::Warn,
            )
            .row(
                "Assumed receive side",
                format!(
                    "LNB noise figure {} dB, antenna noise {} K, dish efficiency {}, pointing loss {} dB, implementation margin {} dB, stream share {}, overhead {}",
                    c.lnb_noise_figure_db,
                    c.antenna_noise_temp_k,
                    c.dish_efficiency,
                    c.pointing_loss_db,
                    c.implementation_margin_db,
                    c.stream_share,
                    c.overhead
                ),
                "",
                Status::Warn,
            )
            .row(
                "Rain model",
                "P.838 specific attenuation x P.618 effective path at the present rain rate; simple rain height and gas loss",
                "",
                Status::Unknown,
            );
        for (i, u) in self.system.unverified.iter().enumerate() {
            panel = panel.row(
                &format!("Unverified in the parameter file ({})", i + 1),
                u.clone(),
                "",
                Status::Warn,
            );
        }
        panel = panel.row(
            "Data layer",
            "block time is size over bit rate; FIBRE and the real FEC are not reimplemented",
            "",
            Status::Unknown,
        );
        f.series(format!("{m}/downlink/esn0_db"), budget.esn0_db);
        f.series(format!("{m}/downlink/margin_db"), margin_db);
        f.series(format!("{m}/downlink/rain_fade_db"), rain_db);
        f.series(format!("{m}/downlink/cn0_dbhz"), budget.cn0_dbhz);
        f.link(link);
        f.panel(panel);
        Ok(())
    }
}
