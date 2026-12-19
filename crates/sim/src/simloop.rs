//! The simulation loop: one dedicated thread owns the [`Engine`].
//!
//! Commands arrive over a channel; frames leave on a `tokio::sync::broadcast` channel
//! and are also kept in a bounded recording.
//!
//! Design choices:
//! - **Pacing.** One frame covers `frame_ms` of simulated time, so the loop emits a
//!   frame every `frame_ms / speed` real milliseconds. If stepping is slower than that,
//!   the run simply falls behind real time; lost time is not made up in a burst.
//! - **Seek.** The engine cannot run backwards. Seeking back rebuilds the engine from
//!   the same scenario (the run is deterministic, so this reproduces it exactly) and
//!   steps to the target without pacing; seeking forward steps on from where it is.
//!   The frames on the way are recorded but not sent one by one: clients get the last
//!   [`HISTORY_FRAMES`] frames up to the target, which rebuilds their charts and trails.
//! - **Recording bound.** The last [`MAX_RECORDED_FRAMES`] frames, and at most
//!   [`MAX_RECORDED_BYTES`] of JSON, whichever is hit first; older frames are dropped.
//! - **Late subscriber.** `meta`, then up to [`HISTORY_FRAMES`] recorded frames, the
//!   latest one last, then live frames.

use std::collections::VecDeque;
use std::path::PathBuf;
use std::sync::mpsc::{Receiver, RecvTimeoutError, Sender, TryRecvError};
use std::sync::{Arc, RwLock, RwLockReadGuard, RwLockWriteGuard};
use std::time::{Duration, Instant};

use serde::Serialize;
use simkit::{Artifact, Engine, FieldGrid, Frame, LogEvent, Registry, Scenario, Severity};
use tokio::sync::{broadcast, oneshot};

use crate::Meta;
use crate::scenarios::{self, ScenarioEntry};

/// Frames kept for `/api/sim/frames`, reconnects and seeking.
pub const MAX_RECORDED_FRAMES: usize = 20_000;
/// Upper bound on the JSON held by the recording.
pub const MAX_RECORDED_BYTES: usize = 256 * 1024 * 1024;
/// Frames replayed to a client that connects late or after a seek.
pub const HISTORY_FRAMES: usize = 600;
/// Capacity of the broadcast channel; must exceed [`HISTORY_FRAMES`].
pub const BROADCAST_CAPACITY: usize = 1024;
const MIN_SPEED: f64 = 0.01;
const MAX_SPEED: f64 = 10_000.0;

/// One message for WebSocket clients: a `meta` object or a frame, as JSON text.
#[derive(Clone, Debug)]
pub struct Out {
    /// Grows by one per message; lets a new subscriber drop what its snapshot covers.
    pub seq: u64,
    pub text: Arc<str>,
}

/// A transport command (`POST /api/sim/control`).
#[derive(Clone, Debug, PartialEq)]
pub enum Control {
    Play,
    Pause,
    Restart,
    /// Simulated seconds per real second.
    Speed(f64),
    /// Simulated milliseconds since scenario start.
    Seek(u64),
    /// Scenario id from `meta.scenarios`.
    Load(String),
}

/// State after a control command.
#[derive(Clone, Debug, Serialize)]
pub struct Status {
    pub ok: bool,
    pub scenario: String,
    /// `running`, `paused` or `finished`.
    pub state: String,
    pub t_ms: u64,
    pub speed: f64,
    /// Set when a module failed and the run was stopped.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub error: Option<String>,
}

enum Cmd {
    Control(Control, oneshot::Sender<Result<Status, String>>),
    Field(String, oneshot::Sender<Option<FieldGrid>>),
    Artifacts(oneshot::Sender<Vec<Artifact>>),
}

/// What HTTP handlers read without asking the simulation thread.
#[derive(Default)]
pub struct Inner {
    /// Current meta (without the scenario list, which is read fresh from disk).
    pub meta: Option<Meta>,
    /// Recorded frames as JSON, oldest first.
    pub recording: VecDeque<Arc<str>>,
    recorded_bytes: usize,
    /// The newest frame with the current transport state.
    pub latest: Option<Arc<str>>,
    /// `seq` of the last message sent.
    pub last_seq: u64,
}

/// Where the simulation finds scenarios and cached data.
#[derive(Clone, Debug, Default)]
pub struct SimConfig {
    pub scenarios_dir: Option<PathBuf>,
    /// The scenario named on the command line, listed even when outside the directory.
    pub scenario_file: Option<PathBuf>,
    pub cache_dir: Option<PathBuf>,
}

impl SimConfig {
    /// Scenarios that can be loaded right now.
    pub fn scenario_list(&self) -> Vec<ScenarioEntry> {
        scenarios::list(self.scenarios_dir.as_deref(), self.scenario_file.as_deref()).0
    }
}

/// Handle to the running simulation, shared by all HTTP handlers.
#[derive(Clone)]
pub struct SimHandle {
    cmd: Sender<Cmd>,
    inner: Arc<RwLock<Inner>>,
    out: broadcast::Sender<Out>,
    pub config: Arc<SimConfig>,
}

fn read(inner: &RwLock<Inner>) -> RwLockReadGuard<'_, Inner> {
    inner.read().unwrap_or_else(|e| e.into_inner())
}

fn write(inner: &RwLock<Inner>) -> RwLockWriteGuard<'_, Inner> {
    inner.write().unwrap_or_else(|e| e.into_inner())
}

/// What a WebSocket client is sent on connect.
pub struct Snapshot {
    pub meta: Option<Meta>,
    /// Recent frames in time order; the last is the latest frame.
    pub frames: Vec<Arc<str>>,
    pub last_seq: u64,
}

impl SimHandle {
    /// Builds the engine for `scenario` and starts the simulation thread, playing.
    pub fn start(
        scenario: Scenario,
        registry: Registry,
        config: SimConfig,
    ) -> anyhow::Result<Self> {
        let engine = Engine::new(&scenario, &registry, config.cache_dir.as_deref())?;
        let (cmd, rx) = std::sync::mpsc::channel();
        let (out, _) = broadcast::channel(BROADCAST_CAPACITY);
        let inner = Arc::new(RwLock::new(Inner::default()));
        let config = Arc::new(config);
        let speed = clamp_speed(scenario.sim.speed);
        let mut sim = SimLoop {
            engine,
            scenario,
            registry,
            config: Arc::clone(&config),
            inner: Arc::clone(&inner),
            out: out.clone(),
            playing: true,
            speed,
            latest: None,
            error: None,
            next_due: Instant::now(),
        };
        sim.publish_meta();
        sim.tick();
        std::thread::Builder::new()
            .name("sim-loop".to_owned())
            .spawn(move || sim.run(rx))?;
        Ok(Self {
            cmd,
            inner,
            out,
            config,
        })
    }

    /// Current meta with a fresh scenario list.
    pub fn meta(&self) -> Option<Meta> {
        let mut meta = read(&self.inner).meta.clone()?;
        meta.scenarios = self.config.scenario_list();
        Some(meta)
    }

    /// Sends a transport command and waits until the simulation has acted on it.
    pub async fn control(&self, c: Control) -> Result<Status, String> {
        let (tx, rx) = oneshot::channel();
        self.cmd
            .send(Cmd::Control(c, tx))
            .map_err(|_| "the simulation thread has stopped".to_owned())?;
        rx.await
            .map_err(|_| "the simulation thread has stopped".to_owned())?
    }

    /// The named field for the simulation's current state.
    pub async fn field(&self, id: String) -> Option<FieldGrid> {
        let (tx, rx) = oneshot::channel();
        self.cmd.send(Cmd::Field(id, tx)).ok()?;
        rx.await.ok().flatten()
    }

    /// Module artifacts for the run so far.
    pub async fn artifacts(&self) -> Vec<Artifact> {
        let (tx, rx) = oneshot::channel();
        if self.cmd.send(Cmd::Artifacts(tx)).is_err() {
            return Vec::new();
        }
        rx.await.unwrap_or_default()
    }

    /// The recording so far as JSON lines, the meta object first.
    pub fn frames_jsonl(&self) -> String {
        let meta = self.meta();
        let inner = read(&self.inner);
        let mut s = String::with_capacity(inner.recorded_bytes + inner.recording.len() + 512);
        if let Some(line) = meta.and_then(|m| serde_json::to_string(&m).ok()) {
            s.push_str(&line);
            s.push('\n');
        }
        for f in &inner.recording {
            s.push_str(f);
            s.push('\n');
        }
        s
    }

    /// Subscribes to live messages and takes a consistent snapshot: every message with
    /// `seq` above `Snapshot::last_seq` is new to the caller.
    pub fn subscribe(&self) -> (broadcast::Receiver<Out>, Snapshot) {
        let rx = self.out.subscribe();
        (rx, self.snapshot())
    }

    pub fn snapshot(&self) -> Snapshot {
        let scenarios = self.config.scenario_list();
        let inner = read(&self.inner);
        let n = inner.recording.len();
        // The last recorded frame is the latest frame before its state was stamped.
        let older = n.saturating_sub(1);
        let mut frames: Vec<Arc<str>> = inner
            .recording
            .iter()
            .skip(older.saturating_sub(HISTORY_FRAMES - 1))
            .take(older.min(HISTORY_FRAMES - 1))
            .cloned()
            .collect();
        frames.extend(inner.latest.clone());
        Snapshot {
            meta: inner.meta.clone().map(|mut m| {
                m.scenarios = scenarios;
                m
            }),
            frames,
            last_seq: inner.last_seq,
        }
    }
}

fn clamp_speed(s: f64) -> f64 {
    if s.is_finite() && s > 0.0 {
        s.clamp(MIN_SPEED, MAX_SPEED)
    } else {
        1.0
    }
}

struct SimLoop {
    engine: Engine,
    scenario: Scenario,
    registry: Registry,
    config: Arc<SimConfig>,
    inner: Arc<RwLock<Inner>>,
    out: broadcast::Sender<Out>,
    playing: bool,
    speed: f64,
    latest: Option<Frame>,
    error: Option<String>,
    next_due: Instant,
}

impl SimLoop {
    fn run(mut self, rx: Receiver<Cmd>) {
        loop {
            loop {
                match rx.try_recv() {
                    Ok(c) => self.handle(c),
                    Err(TryRecvError::Empty) => break,
                    Err(TryRecvError::Disconnected) => return,
                }
            }
            if !self.advancing() {
                match rx.recv() {
                    Ok(c) => self.handle(c),
                    Err(_) => return,
                }
                continue;
            }
            let now = Instant::now();
            if now < self.next_due {
                match rx.recv_timeout(self.next_due - now) {
                    Ok(c) => self.handle(c),
                    Err(RecvTimeoutError::Timeout) => {}
                    Err(RecvTimeoutError::Disconnected) => return,
                }
                continue;
            }
            self.tick();
            self.next_due += self.interval();
            // Behind real time (slow modules or a very high speed): do not catch up.
            let now = Instant::now();
            if self.next_due + Duration::from_millis(250) < now {
                self.next_due = now;
            }
        }
    }

    fn advancing(&self) -> bool {
        self.playing && self.error.is_none() && !self.engine.is_finished()
    }

    /// Real time between two frames.
    fn interval(&self) -> Duration {
        Duration::from_secs_f64(self.scenario.sim.frame_ms as f64 / 1000.0 / self.speed)
    }

    fn state(&self) -> &'static str {
        if self.engine.is_finished() || self.error.is_some() {
            "finished"
        } else if self.playing {
            "running"
        } else {
            "paused"
        }
    }

    fn status(&self) -> Status {
        Status {
            ok: true,
            scenario: self.scenario.sim.id.clone(),
            state: self.state().to_owned(),
            t_ms: self.engine.t_ms(),
            speed: self.speed,
            error: self.error.clone(),
        }
    }

    fn handle(&mut self, cmd: Cmd) {
        match cmd {
            Cmd::Field(id, reply) => {
                let _ = reply.send(self.engine.field(&id));
            }
            Cmd::Artifacts(reply) => {
                let _ = reply.send(self.engine.artifacts());
            }
            Cmd::Control(c, reply) => {
                let result = self.control(c).map(|()| self.status());
                let _ = reply.send(result);
            }
        }
    }

    fn control(&mut self, c: Control) -> Result<(), String> {
        match c {
            Control::Play => {
                if self.engine.is_finished() || self.error.is_some() {
                    // Playing a finished run starts it again, as the local player does.
                    return self.control(Control::Restart);
                }
                self.playing = true;
                self.next_due = Instant::now();
                self.republish_latest();
            }
            Control::Pause => {
                self.playing = false;
                self.republish_latest();
            }
            Control::Speed(s) => {
                if !(s.is_finite() && s > 0.0) {
                    return Err("speed must be a number above zero".to_owned());
                }
                self.speed = clamp_speed(s);
                self.next_due = Instant::now() + self.interval();
                self.republish_latest();
            }
            Control::Restart => {
                self.rebuild()?;
                self.playing = true;
                self.tick();
                self.next_due = Instant::now() + self.interval();
            }
            Control::Seek(t_ms) => self.seek(t_ms)?,
            Control::Load(id) => {
                let entry = self
                    .config
                    .scenario_list()
                    .into_iter()
                    .find(|e| e.id == id)
                    .ok_or_else(|| format!("no scenario with id `{id}`"))?;
                let scenario = scenarios::load(&entry).map_err(|e| e.to_string())?;
                let engine =
                    Engine::new(&scenario, &self.registry, self.config.cache_dir.as_deref())
                        .map_err(|e| e.to_string())?;
                self.engine = engine;
                self.speed = clamp_speed(scenario.sim.speed);
                self.scenario = scenario;
                self.playing = true;
                self.error = None;
                self.latest = None;
                self.clear_recording();
                self.publish_meta();
                self.tick();
                self.next_due = Instant::now() + self.interval();
            }
        }
        Ok(())
    }

    /// A fresh engine for the current scenario and an empty recording.
    fn rebuild(&mut self) -> Result<(), String> {
        self.engine = Engine::new(
            &self.scenario,
            &self.registry,
            self.config.cache_dir.as_deref(),
        )
        .map_err(|e| e.to_string())?;
        self.error = None;
        self.latest = None;
        self.clear_recording();
        Ok(())
    }

    fn clear_recording(&mut self) {
        let mut inner = write(&self.inner);
        inner.recording.clear();
        inner.recorded_bytes = 0;
        inner.latest = None;
    }

    fn seek(&mut self, t_ms: u64) -> Result<(), String> {
        let frame_ms = self.scenario.sim.frame_ms;
        let target = t_ms.min(self.engine.duration_ms());
        let rebuilt = target < self.engine.t_ms() || self.error.is_some();
        if rebuilt {
            self.rebuild()?;
        }
        let before = read(&self.inner).recording.len();
        // Step without pacing while the next frame would still be at or before the
        // target; always produce at least one frame after a rebuild.
        while !self.engine.is_finished()
            && self.error.is_none()
            && (self.latest.is_none() || self.engine.t_ms() + frame_ms <= target)
        {
            let t_before = self.engine.t_ms();
            match self.engine.next_frame() {
                Ok(Some(f)) => self.record(f),
                Ok(None) => break,
                Err(e) => self.fail(e.to_string()),
            }
            if self.engine.t_ms() == t_before {
                break;
            }
        }
        let produced = read(&self.inner).recording.len().saturating_sub(before);
        if rebuilt {
            self.send_history(HISTORY_FRAMES);
        } else if produced > 0 {
            // Seeking forward: only the frames that are new to the clients.
            self.send_history(produced.min(HISTORY_FRAMES));
        } else {
            self.republish_latest();
        }
        self.next_due = Instant::now() + self.interval();
        Ok(())
    }

    /// One paced step: the next frame, recorded and sent.
    fn tick(&mut self) {
        match self.engine.next_frame() {
            Ok(Some(f)) => {
                self.record(f);
                self.republish_latest();
            }
            Ok(None) => self.republish_latest(),
            Err(e) => {
                self.fail(e.to_string());
                self.republish_latest();
            }
        }
    }

    /// A module failed: stop the run and say so in the event log.
    fn fail(&mut self, message: String) {
        let mut f = self.latest.clone().unwrap_or_else(|| Frame {
            kind: "frame".to_owned(),
            t_ms: self.engine.t_ms(),
            ..Frame::default()
        });
        f.events = vec![LogEvent {
            t_ms: f.t_ms,
            module: "sim".to_owned(),
            severity: Severity::Alert,
            kind: "error".to_owned(),
            text: format!("Simulation stopped: {message}"),
            ..LogEvent::default()
        }];
        self.error = Some(message);
        self.latest = Some(f);
    }

    /// Adds a frame to the recording without sending it.
    fn record(&mut self, mut frame: Frame) {
        if frame.state != "finished" {
            frame.state = "running".to_owned();
        }
        frame.speed = self.speed;
        if let Ok(json) = serde_json::to_string(&frame) {
            let text: Arc<str> = Arc::from(json);
            let mut inner = write(&self.inner);
            inner.recorded_bytes += text.len();
            inner.recording.push_back(text);
            while inner.recording.len() > MAX_RECORDED_FRAMES
                || (inner.recorded_bytes > MAX_RECORDED_BYTES && inner.recording.len() > 1)
            {
                if let Some(old) = inner.recording.pop_front() {
                    inner.recorded_bytes -= old.len();
                }
            }
        }
        self.latest = Some(frame);
    }

    /// The latest frame with the current state and speed, as JSON.
    fn stamped_latest(&self) -> Option<Arc<str>> {
        let mut f = self.latest.clone()?;
        f.state = self.state().to_owned();
        f.speed = self.speed;
        serde_json::to_string(&f).ok().map(Arc::from)
    }

    /// Sends the latest frame (again) so clients see the current state and speed.
    fn republish_latest(&mut self) {
        let Some(text) = self.stamped_latest() else {
            return;
        };
        let mut inner = write(&self.inner);
        inner.latest = Some(Arc::clone(&text));
        inner.last_seq += 1;
        // No receivers is fine.
        let _ = self.out.send(Out {
            seq: inner.last_seq,
            text,
        });
    }

    /// Sends the last `count` recorded frames, the newest with the current state
    /// (after a seek).
    fn send_history(&mut self, count: usize) {
        let count = count.max(1);
        let latest = self.stamped_latest();
        let mut inner = write(&self.inner);
        let n = inner.recording.len();
        let older = n.saturating_sub(1);
        let tail: Vec<Arc<str>> = inner
            .recording
            .iter()
            .skip(older.saturating_sub(count - 1))
            .take(older.min(count - 1))
            .cloned()
            .collect();
        for text in tail.into_iter().chain(latest.clone()) {
            inner.last_seq += 1;
            let _ = self.out.send(Out {
                seq: inner.last_seq,
                text,
            });
        }
        inner.latest = latest;
    }

    fn publish_meta(&mut self) {
        let mut meta = Meta::of(&self.engine, Vec::new());
        let mut inner = write(&self.inner);
        inner.meta = Some(meta.clone());
        meta.scenarios = self.config.scenario_list();
        if let Ok(json) = serde_json::to_string(&meta) {
            inner.last_seq += 1;
            let _ = self.out.send(Out {
                seq: inner.last_seq,
                text: Arc::from(json),
            });
        }
    }
}
