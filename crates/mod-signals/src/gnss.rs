//! `gnss`: GNSS receivers under a nominal GPS constellation, with optional interference
//! periods (a received power number in the model; nothing is generated).

use serde::Deserialize;
use sig_gnss::{
    Cn0Config, Constellation, Geodetic, GnssStatus, Interference, InterferenceKind, TerrainMask,
    TrackingConfig, assess, ecef_to_geodetic, gps_time_from_unix_s,
};
use simkit::{
    BuildCtx, Entity, LinkView, LogEvent, Module, Panel, Severity, SimError, Status, StepCtx,
};

use crate::common::{Ground, check, num, parse, slug};

pub(crate) const KIND: &str = "gnss";
pub(crate) const SUMMARY: &str =
    "GNSS receivers: satellites in view, DOP, C/N0, effect of interference, terrain masking";

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct Waypoint {
    t_s: f64,
    lat: f64,
    lon: f64,
}

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct Receiver {
    name: String,
    lat: f64,
    lon: f64,
    /// Antenna height above mean sea level, m. Left out: ground height from the terrain
    /// service (0 without one) plus `antenna_agl_m`.
    #[serde(default)]
    alt_m: Option<f64>,
    /// Optional path: the receiver moves in straight lines between waypoints and holds
    /// the first and last position outside their times.
    #[serde(default)]
    path: Vec<Waypoint>,
}

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct Period {
    start_s: f64,
    end_s: f64,
    /// Interference power received at the antenna output, dBm.
    received_power_dbm: f64,
    /// wideband_noise, narrowband or matched_spectrum.
    #[serde(default = "d_kind")]
    kind: String,
    #[serde(default = "d_noise_bw")]
    bandwidth_hz: f64,
    #[serde(default)]
    offset_hz: f64,
    /// Receiver name. Left out: every receiver.
    #[serde(default)]
    receiver: Option<String>,
}

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct Cfg {
    receivers: Vec<Receiver>,
    #[serde(default = "d_mask")]
    mask_deg: f64,
    #[serde(default = "d_threshold")]
    tracking_threshold_dbhz: f64,
    /// Recompute after this much simulated time, s.
    #[serde(default = "d_one")]
    update_s: f64,
    #[serde(default = "d_agl")]
    antenna_agl_m: f64,
    #[serde(default = "d_tmax")]
    terrain_max_distance_m: f64,
    #[serde(default = "d_tstep")]
    terrain_step_m: f64,
    #[serde(default = "d_true")]
    show_satellites: bool,
    #[serde(default)]
    interference: Vec<Period>,
}

fn d_kind() -> String {
    "wideband_noise".to_owned()
}
fn d_noise_bw() -> f64 {
    2.0e6
}
fn d_mask() -> f64 {
    5.0
}
fn d_threshold() -> f64 {
    28.0
}
fn d_one() -> f64 {
    1.0
}
fn d_agl() -> f64 {
    2.0
}
fn d_tmax() -> f64 {
    30_000.0
}
fn d_tstep() -> f64 {
    250.0
}
fn d_true() -> bool {
    true
}

struct RxState {
    id: String,
    lat: f64,
    lon: f64,
    alt_m: f64,
    status: Option<GnssStatus>,
    interference_dbm: Option<f64>,
    had_fix: Option<bool>,
    error: Option<String>,
}

pub(crate) struct GnssModule {
    name: String,
    cfg: Cfg,
    kinds: Vec<InterferenceKind>,
    constellation: Constellation,
    ground: Option<Ground>,
    rx: Vec<RxState>,
    sats: Vec<(String, Geodetic)>,
    last_update_ms: Option<u64>,
    active: Vec<bool>,
    pending: Vec<LogEvent>,
}

pub(crate) fn build(
    name: &str,
    settings: &toml::Table,
    _ctx: &mut BuildCtx<'_>,
) -> Result<Box<dyn Module>, SimError> {
    let cfg: Cfg = parse(name, settings)?;
    if cfg.receivers.is_empty() || cfg.receivers.len() > 16 {
        return Err(SimError::module(name, "receivers needs 1 to 16 entries"));
    }
    let mut rx = Vec::new();
    for r in &cfg.receivers {
        check(name, &format!("{}: lat", r.name), r.lat, -90.0, 90.0)?;
        check(name, &format!("{}: lon", r.name), r.lon, -180.0, 180.0)?;
        for w in r.path.windows(2) {
            if w[1].t_s <= w[0].t_s {
                return Err(SimError::module(
                    name,
                    format!("{}: path times must rise", r.name),
                ));
            }
        }
        for w in &r.path {
            check(name, &format!("{}: path lat", r.name), w.lat, -90.0, 90.0)?;
            check(name, &format!("{}: path lon", r.name), w.lon, -180.0, 180.0)?;
        }
        let id = format!("{name}/{}", slug(&r.name));
        if rx.iter().any(|x: &RxState| x.id == id) {
            return Err(SimError::module(
                name,
                format!("two receivers are both called `{}`", r.name),
            ));
        }
        rx.push(RxState {
            id,
            lat: r.lat,
            lon: r.lon,
            alt_m: r.alt_m.unwrap_or(0.0),
            status: None,
            interference_dbm: None,
            had_fix: None,
            error: None,
        });
    }
    check(name, "mask_deg", cfg.mask_deg, 0.0, 45.0)?;
    check(
        name,
        "tracking_threshold_dbhz",
        cfg.tracking_threshold_dbhz,
        10.0,
        50.0,
    )?;
    check(name, "update_s", cfg.update_s, 0.01, 3600.0)?;
    check(name, "antenna_agl_m", cfg.antenna_agl_m, 0.0, 1000.0)?;
    check(
        name,
        "terrain_max_distance_m",
        cfg.terrain_max_distance_m,
        100.0,
        200_000.0,
    )?;
    check(name, "terrain_step_m", cfg.terrain_step_m, 10.0, 10_000.0)?;
    let mut kinds = Vec::new();
    for p in &cfg.interference {
        if !(p.start_s.is_finite()
            && p.end_s.is_finite()
            && p.end_s > p.start_s
            && p.start_s >= 0.0)
        {
            return Err(SimError::module(
                name,
                "interference: end_s must be after start_s",
            ));
        }
        check(
            name,
            "interference.received_power_dbm",
            p.received_power_dbm,
            -200.0,
            30.0,
        )?;
        let kind = match p.kind.as_str() {
            "wideband_noise" => {
                check(
                    name,
                    "interference.bandwidth_hz",
                    p.bandwidth_hz,
                    1e3,
                    100e6,
                )?;
                InterferenceKind::WidebandNoise {
                    bandwidth_hz: p.bandwidth_hz,
                }
            }
            "narrowband" => {
                check(name, "interference.offset_hz", p.offset_hz, -20e6, 20e6)?;
                InterferenceKind::Narrowband {
                    offset_hz: p.offset_hz,
                }
            }
            "matched_spectrum" => InterferenceKind::MatchedSpectrum,
            other => {
                return Err(SimError::module(
                    name,
                    format!(
                        "interference kind `{other}`: use wideband_noise, narrowband or matched_spectrum"
                    ),
                ));
            }
        };
        if let Some(r) = &p.receiver
            && !cfg.receivers.iter().any(|x| &x.name == r)
        {
            return Err(SimError::module(
                name,
                format!("interference names an unknown receiver `{r}`"),
            ));
        }
        kinds.push(kind);
    }
    let n = cfg.interference.len();
    Ok(Box::new(GnssModule {
        name: name.to_owned(),
        cfg,
        kinds,
        constellation: Constellation::gps_nominal(),
        ground: None,
        rx,
        sats: Vec::new(),
        last_update_ms: None,
        active: vec![false; n],
        pending: Vec::new(),
    }))
}

fn position(r: &Receiver, t_s: f64) -> (f64, f64) {
    let (Some(first), Some(last)) = (r.path.first(), r.path.last()) else {
        return (r.lat, r.lon);
    };
    if t_s <= first.t_s {
        return (first.lat, first.lon);
    }
    if t_s >= last.t_s {
        return (last.lat, last.lon);
    }
    for w in r.path.windows(2) {
        if t_s <= w[1].t_s {
            let k = (t_s - w[0].t_s) / (w[1].t_s - w[0].t_s);
            return (
                w[0].lat + (w[1].lat - w[0].lat) * k,
                w[0].lon + (w[1].lon - w[0].lon) * k,
            );
        }
    }
    (last.lat, last.lon)
}

impl GnssModule {
    fn update(&mut self, t_s: f64, t_ms: u64, unix_s: f64) {
        let Some(ground) = self.ground.clone() else {
            return;
        };
        let gps_t = gps_time_from_unix_s(unix_s);
        // Interference periods starting and ending.
        for (i, p) in self.cfg.interference.iter().enumerate() {
            let on = t_s >= p.start_s && t_s < p.end_s;
            if on != self.active[i] {
                self.active[i] = on;
                let who = p
                    .receiver
                    .clone()
                    .unwrap_or_else(|| "every receiver".to_owned());
                self.pending.push(LogEvent {
                    t_ms,
                    module: self.name.clone(),
                    severity: if on { Severity::Warn } else { Severity::Info },
                    kind: if on {
                        "gnss_interference_start"
                    } else {
                        "gnss_interference_end"
                    }
                    .to_owned(),
                    text: if on {
                        format!(
                            "Modelled interference period starts at {who}: {:.0} dBm received in band ({})",
                            p.received_power_dbm, p.kind
                        )
                    } else {
                        format!("Modelled interference period ends at {who}")
                    },
                    lat: None,
                    lon: None,
                    entity: None,
                });
            }
        }
        let tracking = TrackingConfig {
            tracking_threshold_dbhz: self.cfg.tracking_threshold_dbhz,
        };
        let cn0 = Cn0Config::default();
        let mask = TerrainMask {
            max_distance_m: self.cfg.terrain_max_distance_m,
            step_m: self.cfg.terrain_step_m,
            antenna_agl_m: self.cfg.antenna_agl_m,
        };
        let lookup = |lat: f64, lon: f64| ground.lookup(lat, lon);
        for (k, r) in self.cfg.receivers.iter().enumerate() {
            let (lat, lon) = position(r, t_s);
            let alt_m = r
                .alt_m
                .unwrap_or_else(|| ground.elevation_m(lat, lon) + self.cfg.antenna_agl_m);
            // The strongest active period that applies to this receiver.
            let interference = self
                .cfg
                .interference
                .iter()
                .zip(&self.kinds)
                .zip(&self.active)
                .filter(|((p, _), on)| **on && p.receiver.as_ref().is_none_or(|n| n == &r.name))
                .map(|((p, kind), _)| Interference {
                    received_power_dbm: p.received_power_dbm,
                    kind: *kind,
                })
                .max_by(|a, b| a.received_power_dbm.total_cmp(&b.received_power_dbm));
            let site = Geodetic {
                lat_deg: lat,
                lon_deg: lon,
                alt_m,
            };
            let terrain = ground
                .has_terrain()
                .then_some((&lookup as &dyn Fn(f64, f64) -> Option<f64>, mask));
            let result = assess(
                &self.constellation,
                site,
                gps_t,
                self.cfg.mask_deg,
                terrain,
                &cn0,
                &tracking,
                interference.as_ref(),
            );
            let st = &mut self.rx[k];
            st.lat = lat;
            st.lon = lon;
            st.alt_m = alt_m;
            st.interference_dbm = interference.map(|i| i.received_power_dbm);
            match result {
                Ok(s) => {
                    if let Some(before) = st.had_fix
                        && before != s.fix_possible
                    {
                        self.pending.push(LogEvent {
                            t_ms,
                            module: self.name.clone(),
                            severity: if s.fix_possible {
                                Severity::Info
                            } else {
                                Severity::Alert
                            },
                            kind: if s.fix_possible {
                                "gnss_fix_regained"
                            } else {
                                "gnss_fix_lost"
                            }
                            .to_owned(),
                            text: if s.fix_possible {
                                format!(
                                    "{}: position fix possible again, {} satellites tracked",
                                    r.name, s.n_tracked
                                )
                            } else {
                                format!(
                                    "{}: position fix lost, {} of {} visible satellites tracked",
                                    r.name, s.n_tracked, s.n_visible
                                )
                            },
                            lat: Some(lat),
                            lon: Some(lon),
                            entity: Some(st.id.clone()),
                        });
                    }
                    st.had_fix = Some(s.fix_possible);
                    st.status = Some(s);
                    st.error = None;
                }
                Err(e) => {
                    st.status = None;
                    st.error = Some(e.to_string());
                }
            }
        }
        self.sats = self
            .constellation
            .all_ecef(gps_t)
            .into_iter()
            .map(|(id, p)| (id, ecef_to_geodetic(p)))
            .collect();
    }
}

impl Module for GnssModule {
    fn name(&self) -> &str {
        &self.name
    }

    fn kind(&self) -> &str {
        KIND
    }

    fn title(&self) -> String {
        "GNSS receivers".to_owned()
    }

    fn step(&mut self, ctx: &mut StepCtx<'_>) -> Result<(), SimError> {
        if self.ground.is_none() {
            self.ground = Some(Ground::from_shared(ctx.shared));
        }
        let update_ms = (self.cfg.update_s * 1000.0).round().max(1.0) as u64;
        if self
            .last_update_ms
            .is_none_or(|t| ctx.time.t_ms >= t + update_ms)
        {
            self.update(ctx.time.t_s(), ctx.time.t_ms, ctx.time.unix_s());
            self.last_update_ms = Some(ctx.time.t_ms);
        }
        let Some(f) = ctx.frame.as_deref_mut() else {
            return Ok(());
        };
        for e in self.pending.drain(..) {
            f.event(e);
        }
        let m = &self.name;
        let Some(ground) = self.ground.as_ref() else {
            return Ok(());
        };
        if self.cfg.show_satellites {
            let first = self.rx.first().and_then(|r| r.status.as_ref());
            for (id, g) in &self.sats {
                let obs = first.and_then(|s| s.sats.iter().find(|o| &o.id == id));
                let status = match obs {
                    Some(o) if o.tracked => Status::Good,
                    Some(_) => Status::Warn,
                    None => Status::Off,
                };
                if !(g.lat_deg.is_finite() && g.lon_deg.is_finite() && g.alt_m.is_finite()) {
                    continue;
                }
                let mut e = Entity::earth(
                    m,
                    "satellite",
                    format!("{m}/sv-{id}"),
                    format!("GPS slot {id}"),
                    g.lat_deg,
                    g.lon_deg,
                    g.alt_m,
                )
                .status(status)
                .prop("nominal_slot", true);
                if let Some(o) = obs {
                    e = e
                        .prop("elevation_deg", num(o.el_deg, 1))
                        .prop("azimuth_deg", num(o.az_deg, 1))
                        .prop("cn0_dbhz", num(o.cn0_eff_dbhz, 1));
                }
                f.entity(e);
            }
        }
        for (r, st) in self.cfg.receivers.iter().zip(&self.rx) {
            let mut panel = Panel::new(m, format!("GNSS at {}", r.name));
            let status = match &st.status {
                Some(s) if s.fix_possible && s.mean_degradation_db < 3.0 => Status::Good,
                Some(s) if s.fix_possible => Status::Warn,
                Some(_) => Status::Bad,
                None => Status::Unknown,
            };
            let mut e = Entity::earth(
                m,
                "receiver",
                st.id.clone(),
                r.name.clone(),
                st.lat,
                st.lon,
                st.alt_m,
            )
            .status(status);
            panel = panel.row(
                "Constellation",
                "GPS nominal 24 slots (not a live almanac)",
                "",
                Status::Unknown,
            );
            panel = panel.row(
                "Terrain masking",
                if ground.has_terrain() {
                    ground.label()
                } else {
                    format!("none: {}", ground.label())
                },
                "",
                if ground.has_terrain() {
                    Status::Good
                } else {
                    Status::Warn
                },
            );
            match (&st.status, &st.error) {
                (Some(s), _) => {
                    let n_eff = s.sats.len().max(1) as f64;
                    let mean_cn0 = s.sats.iter().map(|o| o.cn0_eff_dbhz).sum::<f64>() / n_eff;
                    e = e
                        .prop("visible", s.n_visible as u64)
                        .prop("tracked", s.n_tracked as u64)
                        .prop("fix", s.fix_possible)
                        .prop("jamming_indicator", u64::from(s.jamming_indicator))
                        .prop("noise_per_ms", u64::from(s.noise_per_ms));
                    panel = panel
                        .row(
                            "Satellites visible",
                            s.n_visible as u64,
                            "",
                            Status::Unknown,
                        )
                        .row(
                            "Satellites tracked",
                            s.n_tracked as u64,
                            "",
                            if s.n_tracked >= 6 {
                                Status::Good
                            } else if s.n_tracked >= 4 {
                                Status::Warn
                            } else {
                                Status::Bad
                            },
                        )
                        .row(
                            "Position fix",
                            if s.fix_possible {
                                "possible"
                            } else {
                                "not possible"
                            },
                            "",
                            if s.fix_possible {
                                Status::Good
                            } else {
                                Status::Bad
                            },
                        );
                    match s.dop_tracked {
                        Some(d) => {
                            panel = panel
                                .row("HDOP (tracked)", num(d.hdop, 2), "", Status::Unknown)
                                .row("PDOP (tracked)", num(d.pdop, 2), "", Status::Unknown);
                            f.series(format!("{}/hdop", st.id), d.hdop);
                            f.series(format!("{}/pdop", st.id), d.pdop);
                        }
                        None => {
                            panel = panel.row("HDOP (tracked)", "no solution", "", Status::Bad);
                        }
                    }
                    panel = panel
                        .row(
                            "Mean effective C/N0",
                            num(mean_cn0, 1),
                            "dB-Hz",
                            Status::Unknown,
                        )
                        .row(
                            "Interference (received, modelled)",
                            match st.interference_dbm {
                                Some(p) => format!("{p:.0} dBm"),
                                None => "none".to_owned(),
                            },
                            "",
                            if st.interference_dbm.is_some() {
                                Status::Warn
                            } else {
                                Status::Good
                            },
                        )
                        .row(
                            "C/N0 degradation",
                            num(s.mean_degradation_db, 1),
                            "dB",
                            Status::Unknown,
                        )
                        .row(
                            "Jamming indicator (PX4 style, 0 to 255)",
                            u64::from(s.jamming_indicator),
                            "",
                            if s.jamming_indicator >= 128 {
                                Status::Bad
                            } else if s.jamming_indicator >= 40 {
                                Status::Warn
                            } else {
                                Status::Good
                            },
                        )
                        .row(
                            "Noise per ms (PX4 style)",
                            u64::from(s.noise_per_ms),
                            "",
                            Status::Unknown,
                        );
                    f.series(format!("{}/visible", st.id), s.n_visible as f64);
                    f.series(format!("{}/tracked", st.id), s.n_tracked as f64);
                    f.series(format!("{}/cn0_mean_dbhz", st.id), mean_cn0);
                    f.series(
                        format!("{}/jamming_indicator", st.id),
                        f64::from(s.jamming_indicator),
                    );
                    for o in s.sats.iter().filter(|_| self.cfg.show_satellites) {
                        f.link(
                            LinkView::new(
                                m,
                                "gnss",
                                format!("{}/sv-{}", st.id, o.id),
                                format!("{m}/sv-{}", o.id),
                                st.id.clone(),
                                format!("{} {:.0} dB-Hz", o.id, o.cn0_eff_dbhz),
                            )
                            .status(if !o.tracked {
                                Status::Bad
                            } else if o.cn0_eff_dbhz >= 35.0 {
                                Status::Good
                            } else {
                                Status::Warn
                            })
                            .metric("cn0_dbhz", o.cn0_dbhz)
                            .metric("cn0_eff_dbhz", o.cn0_eff_dbhz)
                            .metric("elevation_deg", o.el_deg)
                            .metric("azimuth_deg", o.az_deg)
                            .prop("tracked", o.tracked),
                        );
                    }
                }
                (None, Some(err)) => {
                    panel = panel.row("Model error", err.clone(), "", Status::Bad);
                }
                (None, None) => {}
            }
            f.entity(e);
            f.panel(panel);
        }
        Ok(())
    }
}
