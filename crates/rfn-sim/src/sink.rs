//! Event sinks: where simulated node events go.
//!
//! The simulator does not know about the bus or envelopes. The integrator wraps an
//! [`EventSink`] that signs each event into an `rfn_types::Envelope` and publishes it
//! over Zenoh (TODO(phase0 wk3): `BusSink` in the hub/bus integration).

use std::collections::BTreeMap;
use std::io::{self, BufRead, Write};

use rfn_types::{Event, NodeId, Timestamp};
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};

use crate::scenario::parse_node_id;

/// Receives events produced by simulated nodes, in simulation-time order.
pub trait EventSink {
    fn emit(&mut self, node: NodeId, ts: Timestamp, ev: Event);
}

impl<S: EventSink + ?Sized> EventSink for &mut S {
    fn emit(&mut self, node: NodeId, ts: Timestamp, ev: Event) {
        (**self).emit(node, ts, ev)
    }
}

/// One emitted event.
#[derive(Clone, Debug, PartialEq)]
pub struct SimEvent {
    pub node: NodeId,
    pub ts: Timestamp,
    pub event: Event,
}

/// Collects events in memory (tests, CI regression).
#[derive(Clone, Debug, Default)]
pub struct VecSink {
    pub events: Vec<SimEvent>,
}

impl EventSink for VecSink {
    fn emit(&mut self, node: NodeId, ts: Timestamp, ev: Event) {
        self.events.push(SimEvent {
            node,
            ts,
            event: ev,
        });
    }
}

impl VecSink {
    /// SHA-256 over the canonical JSON-lines encoding (personal info included).
    pub fn stream_hash(&self) -> [u8; 32] {
        let mut h = StreamHasher::default();
        for e in &self.events {
            h.emit(e.node, e.ts, e.event.clone());
        }
        h.finish()
    }
}

/// JSON-lines record. `node` is lowercase hex.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct JsonLine {
    pub node: String,
    pub ts: Timestamp,
    pub event: Event,
}

impl JsonLine {
    pub fn node_id(&self) -> Result<NodeId, String> {
        parse_node_id(&self.node)
    }
}

/// Remove personal information (operator ID, operator position) from an event (R5).
pub fn redact_personal(ev: Event) -> Event {
    match ev {
        Event::RidObservation(mut o) => {
            o.operator_id = None;
            o.operator_position = None;
            Event::RidObservation(o)
        }
        other => other,
    }
}

fn to_line(node: NodeId, ts: Timestamp, event: Event) -> JsonLine {
    JsonLine {
        node: node.to_string(),
        ts,
        event,
    }
}

/// Writes one JSON object per line.
///
/// By default personal information is stripped before writing (R5: the file is an
/// unaudited copy). Use [`JsonlSink::include_personal_info`] only for synthetic data
/// that must be replayed into the fusion server's audited path.
pub struct JsonlSink<W: Write> {
    w: W,
    include_personal: bool,
    error: Option<io::Error>,
    written: u64,
}

impl<W: Write> JsonlSink<W> {
    pub fn new(w: W) -> Self {
        Self {
            w,
            include_personal: false,
            error: None,
            written: 0,
        }
    }
    pub fn include_personal_info(mut self, yes: bool) -> Self {
        self.include_personal = yes;
        self
    }
    pub fn written(&self) -> u64 {
        self.written
    }
    pub fn flush(&mut self) -> io::Result<()> {
        if let Some(e) = self.error.take() {
            return Err(e);
        }
        self.w.flush()
    }
    /// Flush and return the first write error, if any.
    pub fn finish(mut self) -> io::Result<W> {
        self.flush()?;
        Ok(self.w)
    }
}

impl<W: Write> EventSink for JsonlSink<W> {
    fn emit(&mut self, node: NodeId, ts: Timestamp, ev: Event) {
        if self.error.is_some() {
            return;
        }
        let ev = if self.include_personal {
            ev
        } else {
            redact_personal(ev)
        };
        let res = serde_json::to_writer(&mut self.w, &to_line(node, ts, ev))
            .map_err(io::Error::other)
            .and_then(|_| self.w.write_all(b"\n"));
        match res {
            Ok(()) => self.written += 1,
            Err(e) => self.error = Some(e),
        }
    }
}

/// Read a JSON-lines event file back (for replay into the bus or tests).
pub fn read_jsonl<R: BufRead>(r: R) -> io::Result<Vec<SimEvent>> {
    let mut out = Vec::new();
    for (i, line) in r.lines().enumerate() {
        let line = line?;
        if line.trim().is_empty() {
            continue;
        }
        let jl: JsonLine = serde_json::from_str(&line).map_err(|e| {
            io::Error::new(io::ErrorKind::InvalidData, format!("line {}: {e}", i + 1))
        })?;
        let node = jl.node_id().map_err(|e| {
            io::Error::new(io::ErrorKind::InvalidData, format!("line {}: {e}", i + 1))
        })?;
        out.push(SimEvent {
            node,
            ts: jl.ts,
            event: jl.event,
        });
    }
    Ok(out)
}

/// Hashes the event stream (SHA-256 of canonical JSON lines, personal info included).
#[derive(Clone, Default)]
pub struct StreamHasher {
    h: Sha256,
}

impl StreamHasher {
    pub fn finish(self) -> [u8; 32] {
        self.h.finalize().into()
    }
}

impl EventSink for StreamHasher {
    fn emit(&mut self, node: NodeId, ts: Timestamp, ev: Event) {
        let bytes = serde_json::to_vec(&to_line(node, ts, ev)).expect("event serialises to JSON");
        self.h.update(&bytes);
        self.h.update(b"\n");
    }
}

/// Short stable name of an event kind.
pub fn event_kind(ev: &Event) -> &'static str {
    match ev {
        Event::RidObservation(_) => "rid_observation",
        Event::RfDetection(_) => "rf_detection",
        Event::ChannelStats(_) => "channel_stats",
        Event::FloorRise(_) => "floor_rise",
        Event::Health(_) => "health",
        Event::LinkTelemetry(_) => "link_telemetry",
        Event::GnssStatus(_) => "gnss_status",
        Event::LinkHealth(_) => "link_health",
    }
}

/// Wraps a sink; counts events per kind and hashes the stream on the way through.
pub struct StatsSink<S> {
    pub inner: S,
    pub counts: BTreeMap<&'static str, u64>,
    hasher: StreamHasher,
}

impl<S: EventSink> StatsSink<S> {
    pub fn new(inner: S) -> Self {
        Self {
            inner,
            counts: BTreeMap::new(),
            hasher: StreamHasher::default(),
        }
    }
    /// Returns (inner sink, per-kind counts, stream hash).
    pub fn finish(self) -> (S, BTreeMap<&'static str, u64>, [u8; 32]) {
        (self.inner, self.counts, self.hasher.finish())
    }
}

impl<S: EventSink> EventSink for StatsSink<S> {
    fn emit(&mut self, node: NodeId, ts: Timestamp, ev: Event) {
        *self.counts.entry(event_kind(&ev)).or_default() += 1;
        self.hasher.emit(node, ts, ev.clone());
        self.inner.emit(node, ts, ev);
    }
}

/// Lowercase hex of a hash.
pub fn hex(bytes: &[u8]) -> String {
    bytes.iter().map(|b| format!("{b:02x}")).collect()
}
