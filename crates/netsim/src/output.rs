//! Plot-ready output types shared by the TCP and bundle simulations.

use serde::{Deserialize, Serialize};

/// One point of a time series.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Sample {
    /// Simulated time, s.
    pub t_s: f64,
    /// Value (unit given by the series).
    pub value: f64,
}

/// One line of the event log.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Event {
    /// Simulated time, s.
    pub t_s: f64,
    /// Short machine-readable kind, for example `syn`, `retransmit`, `drop`, `delivered`.
    pub kind: String,
    /// Human-readable text.
    pub text: String,
}

/// Link properties sampled over time (forward direction).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct LinkSample {
    /// Simulated time, s.
    pub t_s: f64,
    /// Link usable.
    pub up: bool,
    /// One-way delay, s.
    pub delay_s: f64,
    /// Rate, bit/s (0 = unlimited).
    pub rate_bps: f64,
    /// Frame loss probability for a full-size frame.
    pub loss_prob: f64,
}

/// Bounded event log that keeps simulated-time order.
#[derive(Debug, Default)]
pub(crate) struct EventLog {
    events: Vec<(i64, u64, Event)>,
    seq: u64,
    max: usize,
    pub(crate) truncated: u64,
}

impl EventLog {
    pub(crate) fn new(max: usize) -> Self {
        Self {
            events: Vec::new(),
            seq: 0,
            max,
            truncated: 0,
        }
    }

    pub(crate) fn push(&mut self, t_us: i64, kind: &str, text: String) {
        if self.events.len() >= self.max {
            self.truncated += 1;
            return;
        }
        self.seq += 1;
        self.events.push((
            t_us,
            self.seq,
            Event {
                t_s: t_us as f64 / 1e6,
                kind: kind.to_owned(),
                text,
            },
        ));
    }

    pub(crate) fn finish(mut self) -> (Vec<Event>, u64) {
        self.events.sort_by_key(|e| (e.0, e.1));
        (
            self.events.into_iter().map(|e| e.2).collect(),
            self.truncated,
        )
    }
}

/// Append a sample only when the value changed (step series stay small).
pub(crate) fn push_if_changed(series: &mut Vec<Sample>, t_us: i64, value: f64) {
    if series.last().is_none_or(|s| s.value != value) {
        series.push(Sample {
            t_s: t_us as f64 / 1e6,
            value,
        });
    }
}
