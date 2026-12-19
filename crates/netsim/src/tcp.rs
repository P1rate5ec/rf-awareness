//! Real TCP (`smoltcp`) between two hosts over a simulated link on simulated time.

use std::cmp::Reverse;
use std::collections::BinaryHeap;

use serde::{Deserialize, Serialize};
use smoltcp::iface::{Config, Interface, SocketHandle, SocketSet};
use smoltcp::socket::tcp;
use smoltcp::time::{Duration, Instant};
use smoltcp::wire::{
    HardwareAddress, IpAddress, IpCidr, IpProtocol, Ipv4Address, Ipv4Packet, TcpPacket,
};

use crate::link::{
    DropReason, LinkParams, LinkProfile, LinkStats, LinkVerdict, Micros, SimLink, s_to_us, us_to_s,
};
use crate::output::{Event, EventLog, LinkSample, Sample, push_if_changed};
use crate::phy::SimDevice;
use crate::rng::SplitMix64;

const CLIENT_ADDR: Ipv4Address = Ipv4Address::new(10, 0, 0, 1);
const SERVER_ADDR: Ipv4Address = Ipv4Address::new(10, 0, 0, 2);
const SERVER_PORT: u16 = 5001;
const CLIENT_PORT: u16 = 49152;
/// IPv4 header (20) plus TCP header without options (20), bytes.
pub const IP_TCP_HEADER_BYTES: usize = 40;

/// Congestion control algorithm of the sending socket (what `smoltcp` 0.14 offers).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum CongestionControl {
    /// No congestion window: the sender is limited only by the peer's receive window.
    None,
    /// Reno (slow start, congestion avoidance, fast recovery).
    Reno,
    /// CUBIC (`smoltcp` default when compiled in).
    #[default]
    Cubic,
}

/// The `smoltcp` socket settings that matter for link studies. Applied to both hosts.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct TcpTunables {
    /// Congestion control algorithm.
    pub congestion: CongestionControl,
    /// Receive buffer, bytes. Sets the advertised window; above 65535 the window scale
    /// option is negotiated.
    pub rx_buffer_bytes: usize,
    /// Send buffer, bytes.
    pub tx_buffer_bytes: usize,
    /// User timeout, s: the socket aborts when the peer has been silent this long while
    /// a reply is due. `None` (the `smoltcp` default) retries for ever.
    pub timeout_s: Option<f64>,
    /// Keep-alive interval, s. `None` disables keep-alive.
    pub keep_alive_s: Option<f64>,
    /// Delayed-ACK time, s. `None` acknowledges at once. `smoltcp` default is 0.010.
    pub ack_delay_s: Option<f64>,
    /// Nagle's algorithm.
    pub nagle: bool,
}

impl Default for TcpTunables {
    fn default() -> Self {
        Self {
            congestion: CongestionControl::Cubic,
            rx_buffer_bytes: 262_144,
            tx_buffer_bytes: 262_144,
            timeout_s: None,
            keep_alive_s: None,
            ack_delay_s: Some(0.010),
            nagle: true,
        }
    }
}

/// One TCP transfer: the client connects to the server and sends `payload_bytes`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TcpScenario {
    /// Label copied into the result.
    pub name: String,
    /// Seed for link loss and jitter and for the stacks' initial sequence numbers.
    pub seed: u64,
    /// Bytes the client sends.
    pub payload_bytes: u64,
    /// Client-to-server link over time.
    pub link: LinkProfile,
    /// Server-to-client link over time. `None` uses `link` (with its own random stream).
    pub reverse_link: Option<LinkProfile>,
    /// Socket settings for both hosts.
    pub tunables: TcpTunables,
    /// Stop the run at this simulated time, s.
    pub max_sim_time_s: f64,
    /// Spacing of the time-series samples, s.
    pub sample_interval_s: f64,
    /// Upper bound on event-log lines; further events are counted, not stored.
    pub max_events: usize,
}

impl Default for TcpScenario {
    fn default() -> Self {
        Self {
            name: "tcp".to_owned(),
            seed: 1,
            payload_bytes: 1_000_000,
            link: LinkProfile::Constant(LinkParams::default()),
            reverse_link: None,
            tunables: TcpTunables::default(),
            max_sim_time_s: 600.0,
            sample_interval_s: 0.1,
            max_events: 2000,
        }
    }
}

/// Outcome of the three-way handshake.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Handshake {
    /// Both ends reached the established state.
    pub completed: bool,
    /// Time the client socket became established (it received SYN-ACK), s.
    pub client_established_s: Option<f64>,
    /// Time the server socket became established (it received the final ACK), s.
    pub server_established_s: Option<f64>,
    /// SYN segments the client put on the wire (1 = no retransmission).
    pub syn_sent: u32,
    /// SYN-ACK segments the server put on the wire.
    pub syn_ack_sent: u32,
}

/// Why and when a transfer did not complete.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TcpFailure {
    /// Simulated time of the failure, s.
    pub t_s: f64,
    /// Factual description.
    pub reason: String,
}

/// Result of [`run_tcp_transfer`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TcpResult {
    /// Scenario name.
    pub name: String,
    /// Handshake outcome.
    pub handshake: Handshake,
    /// All payload bytes reached the server application.
    pub completed: bool,
    /// Time the last payload byte reached the server application, s.
    pub completion_time_s: Option<f64>,
    /// Set when the transfer did not complete.
    pub failure: Option<TcpFailure>,
    /// Bytes requested.
    pub bytes_requested: u64,
    /// Bytes the server application received.
    pub bytes_delivered: u64,
    /// Received bytes equal the sent pattern.
    pub data_intact: bool,
    /// Delivered payload bits divided by the time from connect to completion (or to the
    /// end of the run), bit/s.
    pub goodput_bps: f64,
    /// Client data segments that carried sequence numbers already sent before, counted
    /// on the wire where frames enter the link.
    pub retransmitted_segments: u64,
    /// Payload bytes in those segments.
    pub retransmitted_bytes: u64,
    /// Client data segments put on the wire, including retransmissions.
    pub data_segments_sent: u64,
    /// RST segments seen on the wire (either direction).
    pub resets_seen: u32,
    /// Maximum segment size the client used (link MTU minus 40), bytes.
    pub mss_bytes: usize,
    /// Simulated time at which the run stopped, s.
    pub end_time_s: f64,
    /// Client socket state at the end (`smoltcp` name, e.g. `ESTABLISHED`, `SYN-SENT`).
    pub client_state: String,
    /// Server socket state at the end.
    pub server_state: String,
    /// Client-to-server link counters.
    pub forward: LinkStats,
    /// Server-to-client link counters.
    pub reverse: LinkStats,
    /// Cumulative bytes delivered to the server application (unit: bytes).
    pub delivered: Vec<Sample>,
    /// Forward queue depth at the sample instants (unit: bytes).
    pub queue_depth: Vec<Sample>,
    /// Forward link properties at the sample instants, recorded when they change.
    pub link_state: Vec<LinkSample>,
    /// Event log in time order.
    pub events: Vec<Event>,
    /// Events not stored because `max_events` was reached.
    pub events_truncated: u64,
}

/// Run one TCP transfer over the scenario's link schedule. See the crate docs.
#[must_use]
pub fn run_tcp_transfer(scn: &TcpScenario) -> TcpResult {
    let fwd = |t: f64| scn.link.params_at(t);
    match &scn.reverse_link {
        Some(r) => {
            let rev = |t: f64| r.params_at(t);
            run_tcp_transfer_with(scn, &fwd, &rev)
        }
        None => run_tcp_transfer_with(scn, &fwd, &fwd),
    }
}

/// Like [`run_tcp_transfer`], but the link properties come from caller-supplied
/// functions of simulated time (seconds), so another module (a contact window, a fade
/// model) can drive the link. `scn.link` and `scn.reverse_link` are ignored. The
/// functions must be pure: the same time must always give the same answer.
#[must_use]
pub fn run_tcp_transfer_with(
    scn: &TcpScenario,
    forward: &dyn Fn(f64) -> LinkParams,
    reverse: &dyn Fn(f64) -> LinkParams,
) -> TcpResult {
    Sim::new(scn, forward, reverse).run()
}

/// Deterministic payload byte at `offset` (so the receiver can verify without a copy).
fn pattern(offset: u64) -> u8 {
    ((offset ^ (offset >> 8) ^ (offset >> 16)) as u8)
        .wrapping_mul(167)
        .wrapping_add(13)
}

struct Host {
    iface: Interface,
    dev: SimDevice,
    sockets: SocketSet<'static>,
    handle: SocketHandle,
}

impl Host {
    fn new(addr: Ipv4Address, mtu: usize, seed: u64, tun: &TcpTunables) -> Option<Self> {
        let mut dev = SimDevice::new(mtu);
        let mut cfg = Config::new(HardwareAddress::Ip);
        cfg.random_seed = seed;
        let mut iface = Interface::new(cfg, &mut dev, Instant::from_micros(0));
        let mut ok = true;
        iface.update_ip_addrs(|a| {
            ok = a.push(IpCidr::new(IpAddress::Ipv4(addr), 24)).is_ok();
        });
        if !ok {
            return None;
        }
        let mut sock = tcp::Socket::new(
            tcp::SocketBuffer::new(vec![0u8; tun.rx_buffer_bytes]),
            tcp::SocketBuffer::new(vec![0u8; tun.tx_buffer_bytes]),
        );
        sock.set_congestion_control(match tun.congestion {
            CongestionControl::None => tcp::CongestionControl::None,
            CongestionControl::Reno => tcp::CongestionControl::Reno,
            CongestionControl::Cubic => tcp::CongestionControl::Cubic,
        });
        let dur = |s: f64| Duration::from_micros(s_to_us(s).max(1) as u64);
        sock.set_timeout(tun.timeout_s.map(dur));
        sock.set_keep_alive(tun.keep_alive_s.map(dur));
        sock.set_ack_delay(tun.ack_delay_s.filter(|d| *d > 0.0).map(dur));
        sock.set_nagle_enabled(tun.nagle);
        let mut sockets = SocketSet::new(Vec::new());
        let handle = sockets.add(sock);
        Some(Self {
            iface,
            dev,
            sockets,
            handle,
        })
    }

    fn sock(&mut self) -> &mut tcp::Socket<'static> {
        self.sockets.get_mut::<tcp::Socket>(self.handle)
    }

    /// Poll the stack once. Returns true when it consumed or produced a frame.
    fn poll(&mut self, now: Micros) -> bool {
        let had_rx = !self.dev.rx.is_empty();
        self.iface
            .poll(Instant::from_micros(now), &mut self.dev, &mut self.sockets);
        had_rx || !self.dev.tx.is_empty()
    }

    fn next_poll(&mut self, now: Micros) -> Option<Micros> {
        self.iface
            .poll_delay(Instant::from_micros(now), &self.sockets)
            .map(|d| now.saturating_add(d.total_micros().min(i64::MAX as u64) as i64))
    }
}

/// What the wire observer learned from one frame.
#[derive(Default)]
struct Wire {
    syn_sent: u32,
    syn_ack_sent: u32,
    resets: u32,
    server_resets: u32,
    data_segments: u64,
    retx_segments: u64,
    retx_bytes: u64,
    /// Highest sequence number (exclusive end) of client data seen so far.
    client_high: Option<u32>,
}

struct Sim<'a> {
    scn: &'a TcpScenario,
    forward: &'a dyn Fn(f64) -> LinkParams,
    reverse: &'a dyn Fn(f64) -> LinkParams,
    log: EventLog,
    wire: Wire,
}

/// In-flight frame: (arrival, tie-break sequence, to_server, bytes).
type Flight = Reverse<(Micros, u64, bool, Vec<u8>)>;

impl<'a> Sim<'a> {
    fn new(
        scn: &'a TcpScenario,
        forward: &'a dyn Fn(f64) -> LinkParams,
        reverse: &'a dyn Fn(f64) -> LinkParams,
    ) -> Self {
        Self {
            scn,
            forward,
            reverse,
            log: EventLog::new(scn.max_events),
            wire: Wire::default(),
        }
    }

    fn failed(self, reason: String) -> TcpResult {
        let scn = self.scn;
        TcpResult {
            name: scn.name.clone(),
            handshake: Handshake {
                completed: false,
                client_established_s: None,
                server_established_s: None,
                syn_sent: 0,
                syn_ack_sent: 0,
            },
            completed: false,
            completion_time_s: None,
            failure: Some(TcpFailure { t_s: 0.0, reason }),
            bytes_requested: scn.payload_bytes,
            bytes_delivered: 0,
            data_intact: true,
            goodput_bps: 0.0,
            retransmitted_segments: 0,
            retransmitted_bytes: 0,
            data_segments_sent: 0,
            resets_seen: 0,
            mss_bytes: 0,
            end_time_s: 0.0,
            client_state: "CLOSED".to_owned(),
            server_state: "CLOSED".to_owned(),
            forward: LinkStats::default(),
            reverse: LinkStats::default(),
            delivered: Vec::new(),
            queue_depth: Vec::new(),
            link_state: Vec::new(),
            events: Vec::new(),
            events_truncated: 0,
        }
    }

    /// Look at a frame entering the link: count SYNs, resets and repeated data.
    fn observe(&mut self, now: Micros, to_server: bool, frame: &[u8]) {
        let Ok(ip) = Ipv4Packet::new_checked(frame) else {
            return;
        };
        if ip.next_header() != IpProtocol::Tcp {
            return;
        }
        let Ok(seg) = TcpPacket::new_checked(ip.payload()) else {
            return;
        };
        let seq = seg.seq_number().0 as u32;
        let len = seg.payload().len();
        if seg.rst() {
            self.wire.resets += 1;
            if !to_server {
                self.wire.server_resets += 1;
            }
            let who = if to_server { "client" } else { "server" };
            self.log.push(now, "rst", format!("{who} sent RST"));
        }
        if seg.syn() && !seg.ack() && to_server {
            self.wire.syn_sent += 1;
            let n = self.wire.syn_sent;
            let text = if n == 1 {
                "client sent SYN".to_owned()
            } else {
                format!("client retransmitted SYN (transmission {n})")
            };
            self.log.push(now, "syn", text);
        }
        if seg.syn() && seg.ack() && !to_server {
            self.wire.syn_ack_sent += 1;
            let n = self.wire.syn_ack_sent;
            self.log.push(
                now,
                "syn_ack",
                format!("server sent SYN-ACK (transmission {n})"),
            );
        }
        if to_server && len > 0 && !seg.syn() {
            self.wire.data_segments += 1;
            let end = seq.wrapping_add(len as u32);
            match self.wire.client_high {
                Some(high) if (seq.wrapping_sub(high) as i32) < 0 => {
                    self.wire.retx_segments += 1;
                    self.wire.retx_bytes += len as u64;
                    self.log.push(
                        now,
                        "retransmit",
                        format!("client retransmitted {len} bytes at seq {seq}"),
                    );
                    if (end.wrapping_sub(high) as i32) > 0 {
                        self.wire.client_high = Some(end);
                    }
                }
                _ => self.wire.client_high = Some(end),
            }
        }
    }

    #[allow(clippy::too_many_lines)]
    fn run(mut self) -> TcpResult {
        let scn = self.scn;
        let tun = scn.tunables;
        let p0 = (self.forward)(0.0);
        let r0 = (self.reverse)(0.0);
        let mtu = p0.mtu.min(r0.mtu);
        if !(68..=65_535).contains(&mtu) {
            return self.failed(format!(
                "invalid scenario: link MTU {mtu} outside 68..=65535"
            ));
        }
        if tun.rx_buffer_bytes == 0 || tun.tx_buffer_bytes == 0 {
            return self.failed("invalid scenario: socket buffers must not be empty".to_owned());
        }
        let times_ok = scn.sample_interval_s > 0.0
            && scn.max_sim_time_s > 0.0
            && scn.sample_interval_s.is_finite()
            && scn.max_sim_time_s.is_finite();
        if !times_ok {
            return self.failed(
                "invalid scenario: sample interval and time limit must be positive".to_owned(),
            );
        }
        let mut seeds = SplitMix64::new(scn.seed);
        let (Some(mut client), Some(mut server)) = (
            Host::new(CLIENT_ADDR, mtu, seeds.next_u64(), &tun),
            Host::new(SERVER_ADDR, mtu, seeds.next_u64(), &tun),
        ) else {
            return self.failed("could not configure the interfaces".to_owned());
        };
        let mut link_fwd = SimLink::new(seeds.next_u64());
        let mut link_rev = SimLink::new(seeds.next_u64());

        if let Err(e) = server.sock().listen(SERVER_PORT) {
            return self.failed(format!("server listen failed: {e}"));
        }
        {
            let cx = client.iface.context();
            let sock = client.sockets.get_mut::<tcp::Socket>(client.handle);
            if let Err(e) =
                sock.connect(cx, (IpAddress::Ipv4(SERVER_ADDR), SERVER_PORT), CLIENT_PORT)
            {
                return self.failed(format!("client connect failed: {e}"));
            }
        }

        let total = scn.payload_bytes;
        let deadline = s_to_us(scn.max_sim_time_s);
        let sample_us = s_to_us(scn.sample_interval_s).max(1);
        let mut now: Micros = 0;
        let mut next_sample: Micros = 0;
        let mut flights: BinaryHeap<Flight> = BinaryHeap::new();
        let mut flight_seq = 0u64;
        let mut sent = 0u64;
        let mut delivered = 0u64;
        let mut intact = true;
        let mut closed_sent = false;
        let mut client_est: Option<Micros> = None;
        let mut server_est: Option<Micros> = None;
        let mut completion: Option<Micros> = None;
        let mut failure: Option<TcpFailure> = None;
        let mut delivered_series: Vec<Sample> = Vec::new();
        let mut queue_series: Vec<Sample> = Vec::new();
        let mut link_series: Vec<LinkSample> = Vec::new();
        let mut idle_steps = 0u32;

        loop {
            // 1. Run both stacks at `now` until nothing more happens at this instant.
            for _ in 0..10_000 {
                let mut active = false;
                while let Some(Reverse((t, _, _, _))) = flights.peek() {
                    if *t > now {
                        break;
                    }
                    if let Some(Reverse((_, _, to_server, bytes))) = flights.pop() {
                        if to_server {
                            server.dev.rx.push_back(bytes);
                        } else {
                            client.dev.rx.push_back(bytes);
                        }
                        active = true;
                    }
                }

                // Client application: write the payload, then close.
                {
                    let s = client.sock();
                    if client_est.is_none() && s.state() == tcp::State::Established {
                        client_est = Some(now);
                        self.log.push(
                            now,
                            "handshake",
                            "client established (SYN-ACK received)".to_owned(),
                        );
                    }
                    while sent < total && s.can_send() {
                        let base = sent;
                        let n = s
                            .send(|buf| {
                                let n = (buf.len() as u64).min(total - base) as usize;
                                for (i, b) in buf[..n].iter_mut().enumerate() {
                                    *b = pattern(base + i as u64);
                                }
                                (n, n)
                            })
                            .unwrap_or(0);
                        if n == 0 {
                            break;
                        }
                        sent += n as u64;
                        active = true;
                    }
                    if sent == total && !closed_sent && s.may_send() {
                        s.close();
                        closed_sent = true;
                        active = true;
                    }
                }
                // Server application: read and verify.
                {
                    let s = server.sock();
                    if server_est.is_none() && s.state() == tcp::State::Established {
                        server_est = Some(now);
                        self.log.push(
                            now,
                            "handshake",
                            "server established (handshake ACK received)".to_owned(),
                        );
                    }
                    while s.can_recv() {
                        let base = delivered;
                        let mut ok = true;
                        let n = s
                            .recv(|buf| {
                                for (i, b) in buf.iter().enumerate() {
                                    ok &= *b == pattern(base + i as u64);
                                }
                                (buf.len(), buf.len())
                            })
                            .unwrap_or(0);
                        if n == 0 {
                            break;
                        }
                        intact &= ok;
                        delivered += n as u64;
                        active = true;
                    }
                }

                active |= client.poll(now);
                active |= server.poll(now);

                for to_server in [true, false] {
                    let frames = if to_server {
                        std::mem::take(&mut client.dev.tx)
                    } else {
                        std::mem::take(&mut server.dev.tx)
                    };
                    for frame in frames {
                        self.observe(now, to_server, &frame);
                        let verdict = if to_server {
                            link_fwd.offer(now, frame.len(), self.forward)
                        } else {
                            link_rev.offer(now, frame.len(), self.reverse)
                        };
                        match verdict {
                            LinkVerdict::Deliver { arrive_us } => {
                                flight_seq += 1;
                                flights.push(Reverse((arrive_us, flight_seq, to_server, frame)));
                            }
                            LinkVerdict::Drop { at_us, reason } => {
                                let dir = if to_server { "forward" } else { "reverse" };
                                let why = match reason {
                                    DropReason::Loss => "random loss",
                                    DropReason::QueueFull => "queue full",
                                    DropReason::LinkDown => "link down",
                                    DropReason::Mtu => "larger than MTU",
                                };
                                self.log.push(
                                    at_us,
                                    "drop",
                                    format!("{dir} link dropped {} bytes: {why}", frame.len()),
                                );
                            }
                        }
                    }
                }
                if !active {
                    break;
                }
            }

            // 2. Outcome checks.
            if completion.is_none() && delivered >= total && server_est.is_some() {
                completion = Some(now);
                self.log.push(
                    now,
                    "complete",
                    format!("all {total} bytes delivered to the server application"),
                );
            }
            if completion.is_none() && client.sock().state() == tcp::State::Closed {
                let est = if client_est.is_some() {
                    "after the handshake"
                } else {
                    "before any SYN-ACK arrived"
                };
                let reason = if self.wire.server_resets > 0 {
                    format!("connection reset by the server {est}")
                } else if let Some(t) = tun.timeout_s {
                    format!(
                        "client socket aborted {est}: user timeout of {t} s expired with no \
                         reply from the server"
                    )
                } else {
                    "client socket closed before the transfer finished".to_owned()
                };
                self.log.push(now, "failure", reason.clone());
                failure = Some(TcpFailure {
                    t_s: us_to_s(now),
                    reason,
                });
            }

            // 3. Samples.
            if now >= next_sample || completion.is_some() || failure.is_some() {
                push_if_changed(&mut delivered_series, now, delivered as f64);
                push_if_changed(
                    &mut queue_series,
                    now,
                    link_fwd.queue_depth_bytes(now) as f64,
                );
                let p = (self.forward)(us_to_s(now));
                let ls = LinkSample {
                    t_s: us_to_s(now),
                    up: p.up,
                    delay_s: p.delay_s,
                    rate_bps: p.rate_bps,
                    loss_prob: p.frame_loss_prob(mtu),
                };
                let changed = link_series.last().is_none_or(|l| {
                    l.up != ls.up
                        || l.delay_s != ls.delay_s
                        || l.rate_bps != ls.rate_bps
                        || l.loss_prob != ls.loss_prob
                });
                if changed {
                    link_series.push(ls);
                }
                while next_sample <= now {
                    next_sample += sample_us;
                }
            }
            if completion.is_some() || failure.is_some() {
                break;
            }

            // 4. Advance the virtual clock to the next thing that can happen.
            let mut next = next_sample.min(deadline);
            if let Some(Reverse((t, _, _, _))) = flights.peek() {
                next = next.min(*t);
            }
            for t in [client.next_poll(now), server.next_poll(now)]
                .into_iter()
                .flatten()
            {
                next = next.min(t);
            }
            if next <= now {
                // A stack asks to be polled again at once although nothing changed:
                // step the clock so the run cannot stall (1 us, then 1 ms).
                idle_steps += 1;
                next = now + if idle_steps > 100 { 1000 } else { 1 };
            } else {
                idle_steps = 0;
            }
            if next >= deadline {
                now = deadline;
                let state = client.sock().state();
                let reason = format!(
                    "simulation time limit of {} s reached with the client in state {state} \
                     and {delivered} of {total} bytes delivered",
                    scn.max_sim_time_s
                );
                self.log.push(now, "failure", reason.clone());
                failure = Some(TcpFailure {
                    t_s: us_to_s(now),
                    reason,
                });
                push_if_changed(&mut delivered_series, now, delivered as f64);
                break;
            }
            now = next;
        }

        // Close the step series with a final point so plots extend to the end.
        if delivered_series
            .last()
            .is_some_and(|s| s.t_s < us_to_s(now))
        {
            delivered_series.push(Sample {
                t_s: us_to_s(now),
                value: delivered as f64,
            });
        }
        let elapsed = us_to_s(completion.unwrap_or(now));
        let goodput_bps = if elapsed > 0.0 {
            delivered as f64 * 8.0 / elapsed
        } else {
            0.0
        };
        let client_state = client.sock().state().to_string();
        let server_state = server.sock().state().to_string();
        let (events, events_truncated) = self.log.finish();
        TcpResult {
            name: scn.name.clone(),
            handshake: Handshake {
                completed: client_est.is_some() && server_est.is_some(),
                client_established_s: client_est.map(us_to_s),
                server_established_s: server_est.map(us_to_s),
                syn_sent: self.wire.syn_sent,
                syn_ack_sent: self.wire.syn_ack_sent,
            },
            completed: completion.is_some(),
            completion_time_s: completion.map(us_to_s),
            failure,
            bytes_requested: total,
            bytes_delivered: delivered,
            data_intact: intact,
            goodput_bps,
            retransmitted_segments: self.wire.retx_segments,
            retransmitted_bytes: self.wire.retx_bytes,
            data_segments_sent: self.wire.data_segments,
            resets_seen: self.wire.resets,
            mss_bytes: mtu.saturating_sub(IP_TCP_HEADER_BYTES),
            end_time_s: us_to_s(now),
            client_state,
            server_state,
            forward: link_fwd.stats(),
            reverse: link_rev.stats(),
            delivered: delivered_series,
            queue_depth: queue_series,
            link_state: link_series,
            events,
            events_truncated,
        }
    }
}
