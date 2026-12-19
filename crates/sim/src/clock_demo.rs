//! `clock-demo`: the built-in module kind used to develop and test the platform end to
//! end, and the template for a new kind (scenarios/platform/README.md).
//!
//! A hub and a few points that circle it. Everything shown is geometry: ranges,
//! bearings and the light travel time over a range. There is no radio model here.

use serde::Deserialize;
use simkit::{
    BuildCtx, Entity, FieldGrid, FieldRef, LatLon, LinkView, LogEvent, Module, Panel, Registry,
    Severity, SimError, Status, StepCtx,
};

/// Kind name used in scenario files.
pub const KIND: &str = "clock-demo";

const EARTH_RADIUS_M: f64 = 6_371_000.0;
const SPEED_OF_LIGHT_MPS: f64 = 299_792_458.0;
const FIELD_CELLS: usize = 48;

/// Registers the `clock-demo` kind.
pub fn register(reg: &mut Registry) {
    reg.register(
        KIND,
        "Platform self-test: points circling a hub (geometry only, no radio model).",
        build,
    );
}

#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct Center {
    lat: f64,
    lon: f64,
}

/// Settings of one `clock-demo` module (every field has a default).
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields, default)]
struct Settings {
    /// Centre of the circles; `sim.origin` when absent.
    center: Option<Center>,
    /// Number of moving points, 1 to 12.
    count: usize,
    /// Radius of the first circle, m. Each further point is 35 % farther out.
    radius_m: f64,
    /// Lap time of the first point, s. Each further point is 30 % slower.
    period_s: f64,
    /// Hub altitude above mean sea level, m.
    ground_alt_m: f64,
    /// Height of the points above the hub, m.
    height_agl_m: f64,
    /// The link between the first two points turns "warn" beyond this range, m.
    warn_range_m: f64,
    /// The distance field is recomputed this often, simulated seconds.
    field_every_s: f64,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            center: None,
            count: 3,
            radius_m: 600.0,
            period_s: 90.0,
            ground_alt_m: 90.0,
            height_agl_m: 60.0,
            warn_range_m: 1200.0,
            field_every_s: 5.0,
        }
    }
}

struct Mover {
    id: String,
    label: String,
    radius_m: f64,
    period_s: f64,
    /// Starting angle, degrees clockwise from north.
    phase_deg: f64,
    laps: u64,
}

struct Pose {
    lat: f64,
    lon: f64,
    east_m: f64,
    north_m: f64,
    heading_deg: f64,
}

struct ClockDemo {
    name: String,
    s: Settings,
    lat0: f64,
    lon0: f64,
    movers: Vec<Mover>,
    t_s: f64,
    field_t_ms: u64,
    field_points: Vec<(f64, f64)>,
    pair_far: bool,
    started: bool,
    total_laps: u64,
    /// Events found on steps between display ticks, shown on the next frame.
    pending: Vec<LogEvent>,
}

fn build(
    name: &str,
    settings: &toml::Table,
    ctx: &mut BuildCtx<'_>,
) -> Result<Box<dyn Module>, SimError> {
    let s: Settings = settings
        .clone()
        .try_into()
        .map_err(|e| SimError::module(name, format!("bad settings: {e}")))?;
    let positive = |v: f64| v.is_finite() && v > 0.0;
    if !(1..=12).contains(&s.count) {
        return Err(SimError::module(name, "count must be between 1 and 12"));
    }
    if !positive(s.radius_m) || !positive(s.period_s) || !positive(s.field_every_s) {
        return Err(SimError::module(
            name,
            "radius_m, period_s and field_every_s must be positive",
        ));
    }
    if !positive(s.warn_range_m) || !s.ground_alt_m.is_finite() || !s.height_agl_m.is_finite() {
        return Err(SimError::module(
            name,
            "warn_range_m must be positive; ground_alt_m and height_agl_m must be numbers",
        ));
    }
    let (lat0, lon0) = match s.center {
        Some(c) => (c.lat, c.lon),
        None => (ctx.sim.origin.lat, ctx.sim.origin.lon),
    };
    if !(lat0.abs() <= 85.0 && lon0.abs() <= 180.0) {
        return Err(SimError::module(
            name,
            "center must have |lat| <= 85 and |lon| <= 180",
        ));
    }
    // The scenario seed only chooses where on its circle each point starts.
    let mut rng = SplitMix64(ctx.seed_for(name));
    let movers = (0..s.count)
        .map(|i| Mover {
            id: format!("{name}/m{}", i + 1),
            label: format!("Point {}", i + 1),
            radius_m: s.radius_m * (1.0 + 0.35 * i as f64),
            period_s: s.period_s * (1.0 + 0.3 * i as f64),
            phase_deg: rng.unit() * 360.0,
            laps: 0,
        })
        .collect();
    Ok(Box::new(ClockDemo {
        name: name.to_owned(),
        s,
        lat0,
        lon0,
        movers,
        t_s: 0.0,
        field_t_ms: 0,
        field_points: Vec::new(),
        pair_far: false,
        started: false,
        total_laps: 0,
        pending: Vec::new(),
    }))
}

/// Tiny deterministic generator (SplitMix64), so the crate needs no RNG dependency.
struct SplitMix64(u64);

impl SplitMix64 {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }

    /// Uniform in [0, 1).
    fn unit(&mut self) -> f64 {
        (self.next() >> 11) as f64 / (1u64 << 53) as f64
    }
}

impl ClockDemo {
    fn m_per_deg_lon(&self) -> f64 {
        EARTH_RADIUS_M.to_radians() * self.lat0.to_radians().cos()
    }

    fn pose(&self, m: &Mover, t_s: f64) -> Pose {
        let angle_deg = (m.phase_deg + 360.0 * t_s / m.period_s).rem_euclid(360.0);
        let a = angle_deg.to_radians();
        let (east_m, north_m) = (m.radius_m * a.sin(), m.radius_m * a.cos());
        Pose {
            lat: round(self.lat0 + north_m / EARTH_RADIUS_M.to_radians(), 7),
            lon: round(self.lon0 + east_m / self.m_per_deg_lon(), 7),
            east_m,
            north_m,
            heading_deg: round((angle_deg + 90.0).rem_euclid(360.0), 1),
        }
    }

    fn field_id(&self) -> String {
        format!("{}/distance", self.name)
    }

    /// Half the side of the field box, m.
    fn field_half_m(&self) -> f64 {
        self.movers
            .iter()
            .map(|m| m.radius_m)
            .fold(self.s.radius_m, f64::max)
            * 1.25
    }
}

impl Module for ClockDemo {
    fn name(&self) -> &str {
        &self.name
    }

    fn kind(&self) -> &str {
        KIND
    }

    fn title(&self) -> String {
        "Clock demo (geometry only)".to_owned()
    }

    fn step(&mut self, ctx: &mut StepCtx<'_>) -> Result<(), SimError> {
        // Simulated time comes from the context only.
        self.t_s = ctx.time.t_s();
        let poses: Vec<Pose> = self.movers.iter().map(|m| self.pose(m, self.t_s)).collect();

        // State changes are tracked on every step so no event is missed between frames.
        let mut events: Vec<LogEvent> = Vec::new();
        if !self.started {
            self.started = true;
            events.push(LogEvent {
                t_ms: ctx.time.t_ms,
                module: self.name.clone(),
                severity: Severity::Info,
                kind: "start".to_owned(),
                text: format!(
                    "Clock demo started with {} points. Geometry only, no radio model.",
                    self.movers.len()
                ),
                lat: Some(self.lat0),
                lon: Some(self.lon0),
                entity: Some(format!("{}/hub", self.name)),
            });
        }
        for (m, p) in self.movers.iter_mut().zip(&poses) {
            let laps = (self.t_s / m.period_s).floor() as u64;
            if laps > m.laps {
                m.laps = laps;
                self.total_laps += 1;
                events.push(LogEvent {
                    t_ms: ctx.time.t_ms,
                    module: self.name.clone(),
                    severity: Severity::Info,
                    kind: "lap".to_owned(),
                    text: format!("{} completed lap {}", m.label, laps),
                    lat: Some(p.lat),
                    lon: Some(p.lon),
                    entity: Some(m.id.clone()),
                });
            }
        }
        let pair_range_m = (poses.len() >= 2).then(|| {
            (poses[0].east_m - poses[1].east_m).hypot(poses[0].north_m - poses[1].north_m)
        });
        if let Some(r) = pair_range_m {
            let far = r > self.s.warn_range_m;
            if far != self.pair_far {
                self.pair_far = far;
                events.push(LogEvent {
                    t_ms: ctx.time.t_ms,
                    module: self.name.clone(),
                    severity: if far { Severity::Warn } else { Severity::Info },
                    kind: "range".to_owned(),
                    text: if far {
                        format!(
                            "Points 1 and 2 are more than {:.0} m apart",
                            self.s.warn_range_m
                        )
                    } else {
                        format!(
                            "Points 1 and 2 are back within {:.0} m",
                            self.s.warn_range_m
                        )
                    },
                    lat: None,
                    lon: None,
                    entity: Some(self.movers[0].id.clone()),
                });
            }
        }
        // The field is heavy compared with the rest, so it is refreshed only now and then.
        let every_ms = (self.s.field_every_s * 1000.0).round().max(1.0) as u64;
        if self.field_points.is_empty() || ctx.time.t_ms >= self.field_t_ms + every_ms {
            self.field_t_ms = ctx.time.t_ms;
            self.field_points = poses.iter().map(|p| (p.east_m, p.north_m)).collect();
        }

        // Events found between display ticks are held back until the next frame.
        let Some(frame) = ctx.frame.as_deref_mut() else {
            self.pending.extend(events);
            return Ok(());
        };
        for e in self.pending.drain(..).chain(events) {
            frame.event(e);
        }

        let hub_id = format!("{}/hub", self.name);
        let alt = self.s.ground_alt_m + self.s.height_agl_m;
        frame.entity(
            Entity::earth(
                &self.name,
                "station",
                hub_id.clone(),
                "Hub",
                self.lat0,
                self.lon0,
                self.s.ground_alt_m,
            )
            .status(Status::Good)
            .prop("agl_m", 0.0),
        );
        for (m, p) in self.movers.iter().zip(&poses) {
            let speed_mps = std::f64::consts::TAU * m.radius_m / m.period_s;
            frame.entity(
                Entity::earth(
                    &self.name,
                    "drone",
                    m.id.clone(),
                    m.label.clone(),
                    p.lat,
                    p.lon,
                    alt,
                )
                .status(Status::Good)
                .heading(p.heading_deg)
                .prop("agl_m", self.s.height_agl_m)
                .prop("speed_mps", round(speed_mps, 2))
                .prop("laps", m.laps),
            );
            let slant_m = m.radius_m.hypot(self.s.height_agl_m);
            frame.link(
                LinkView::new(
                    &self.name,
                    "telemetry",
                    format!("{}/hub", m.id),
                    hub_id.clone(),
                    m.id.clone(),
                    format!("Hub to {}", m.label),
                )
                .status(Status::Good)
                .metric("range_m", round(slant_m, 1))
                .metric("delay_s", light_time_s(slant_m))
                .prop("model", "geometry only"),
            );
        }
        if let Some(r) = pair_range_m {
            let id = format!("{}/pair", self.name);
            frame.link(
                LinkView::new(
                    &self.name,
                    "p2p",
                    id.clone(),
                    self.movers[0].id.clone(),
                    self.movers[1].id.clone(),
                    "Point 1 to point 2",
                )
                .status(if self.pair_far {
                    Status::Warn
                } else {
                    Status::Good
                })
                .metric("range_m", round(r, 1))
                .metric("delay_s", light_time_s(r))
                .prop("model", "geometry only"),
            );
            frame.series(format!("{id}/range_m"), round(r, 1));
        }
        if let Some(p) = poses.first() {
            frame.series(
                format!("{}/bearing_deg", self.movers[0].id),
                round(p.east_m.atan2(p.north_m).to_degrees().rem_euclid(360.0), 2),
            );
        }

        let mut panel = Panel::new(&self.name, "Clock demo")
            .row("Model", "geometry only, no radio", "", Status::Unknown)
            .row("Simulated time", round(self.t_s, 1), "s", Status::Good)
            .row("Points", self.movers.len() as u64, "", Status::Good)
            .row("Laps completed", self.total_laps, "", Status::Good);
        if let Some(r) = pair_range_m {
            panel = panel.row(
                "Range, point 1 to 2",
                round(r, 0),
                "m",
                if self.pair_far {
                    Status::Warn
                } else {
                    Status::Good
                },
            );
        }
        frame.panel(panel);

        frame.field(FieldRef {
            id: self.field_id(),
            module: self.name.clone(),
            title: "Distance to nearest point".to_owned(),
            unit: "m".to_owned(),
            updated_t_ms: self.field_t_ms,
        });
        frame.set_counter("points", self.movers.len() as f64);
        frame.set_counter("laps", self.total_laps as f64);
        Ok(())
    }

    fn field(&self, id: &str) -> Option<FieldGrid> {
        if id != self.field_id() || self.field_points.is_empty() {
            return None;
        }
        let half = self.field_half_m();
        let n = FIELD_CELLS;
        let cell = 2.0 * half / n as f64;
        let mut values = Vec::with_capacity(n * n);
        let (mut min, mut max) = (f64::INFINITY, 0.0_f64);
        // Row-major, south to north; each value is taken at the cell centre.
        for row in 0..n {
            let north = -half + (row as f64 + 0.5) * cell;
            for col in 0..n {
                let east = -half + (col as f64 + 0.5) * cell;
                let d = self
                    .field_points
                    .iter()
                    .map(|(e, nn)| (east - e).hypot(north - nn))
                    .fold(f64::INFINITY, f64::min);
                let d = round(d, 1);
                min = min.min(d);
                max = max.max(d);
                values.push(d);
            }
        }
        let dlat = half / EARTH_RADIUS_M.to_radians();
        let dlon = half / self.m_per_deg_lon();
        Some(FieldGrid {
            id: id.to_owned(),
            unit: "m".to_owned(),
            title: "Distance to nearest point".to_owned(),
            sw: LatLon {
                lat: self.lat0 - dlat,
                lon: self.lon0 - dlon,
            },
            ne: LatLon {
                lat: self.lat0 + dlat,
                lon: self.lon0 + dlon,
            },
            rows: n,
            cols: n,
            min,
            max,
            values,
            nodata: -1.0,
        })
    }
}

/// Light travel time over a range, rounded to a picosecond.
fn light_time_s(range_m: f64) -> f64 {
    round(range_m / SPEED_OF_LIGHT_MPS, 12)
}

fn round(v: f64, decimals: i32) -> f64 {
    let k = 10f64.powi(decimals);
    (v * k).round() / k
}
