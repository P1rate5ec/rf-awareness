# netsim: models, sources, simplifications, checks

Everything runs in one process on a virtual clock in integer microseconds. No network
interface, radio, wall clock or thread is used. A run is a pure function of its scenario
and seed (test `runs_are_byte_for_byte_reproducible` compares the JSON of two runs).

Numbers below marked "measured" come from this crate's own runs (seed 1 unless stated)
on 2026-12-18 with `smoltcp` 0.14.0; they are observations, not guarantees.

## 1. Simulated link (`link.rs`)

- **Model.** One direction is a single FIFO server of rate `rate_bps` with a drop-tail
  queue of `queue_bytes` (counting the frame in service), followed by a pipe of
  `delay_s` plus uniform jitter in `[0, jitter_s)`. A frame is lost with probability
  `1 - (1 - loss_prob) (1 - BER)^(8 n)` for `n` bytes (independent bit errors; any
  error loses the frame). `up = false` drops everything. Properties are a function of
  time: a step schedule (`LinkProfile::Steps`) or a caller closure
  (`run_tcp_transfer_with`).
- **Source.** Standard queueing abstraction used by ns-3 `PointToPointChannel` with a
  `DropTailQueue` and `RateErrorModel`. No code taken from ns-3.
- **Simplifications.** Loss is independent per frame (no burst/Gilbert-Elliott model:
  drive `loss_prob` over time from a fade model instead). Rate, queue limit and MTU
  are sampled when the frame is offered; up/down, loss, delay and jitter when it leaves
  the queue; a frame already in the pipe is not affected by a later outage. Queue limit
  is in bytes only. No fragmentation: frames above the MTU are dropped (the TCP MSS is
  set from the MTU at time 0, so this only happens if the MTU shrinks later). In-order
  delivery is enforced by holding a frame until the previous one has arrived, unless
  `allow_reorder`.
- **Checks** (unit tests, exact): 1500 bytes at 1 Mbit/s = 12 ms serialisation, + 250 ms
  delay = arrival at 262 000 us, second frame at 274 000 us; drop-tail at the byte
  limit; BER 1e-5 on 10^4 bits gives 0.095163 (= 1 - e^-0.1 to 5 digits); measured loss
  rate over 20 000 frames at p = 0.1 within 4 sigma; SplitMix64 against the published
  outputs for seed 1234567 (6457827717110365317, 3203168211198807973,
  9817491932198370423).

## 2. Real TCP (`tcp.rs`, `phy.rs`)

- **Model.** Not a model: the TCP state machines are `smoltcp` 0.14.0 (0BSD), unmodified,
  one `Interface` and one socket per host, IPv4, IP medium (no Ethernet/ARP). The
  stacks see `smoltcp::time::Instant::from_micros(virtual_now)`. The loop polls both
  stacks, hands every produced packet to the link, then jumps the clock to the earliest
  of next arrival, the stacks' own `poll_delay`, and the next sample.
- **What smoltcp 0.14 implements** (README and `src/socket/tcp.rs`): MSS negotiation,
  window scaling, out-of-order reassembly (bounded gaps), RTT-estimated retransmission
  timer with exponential backoff, fast retransmit on 3 duplicate ACKs, delayed ACK
  (default 10 ms), Nagle, keep-alive, zero-window probes, user timeout, congestion
  control Reno or CUBIC (cargo features; both compiled in here, selected per run) or
  none. **Not implemented:** SACK, silly-window avoidance, path MTU discovery, urgent
  data. Timestamps: README says not supported; 0.14 has an opt-in timestamp generator
  hook, not used here. Constants: initial and minimum RTO 1 s, maximum RTO 60 s, no SYN
  retry limit, no user timeout by default, initial congestion window 2 x 536 bytes,
  time-wait 10 s.
- **Exposed tunables** (`TcpTunables`): congestion control, receive and send buffer
  sizes, user timeout, keep-alive interval, delayed-ACK time, Nagle. The RTO constants
  are private to smoltcp and cannot be changed.
- **Retransmission count.** Counted on the wire where client frames enter the link:
  a data segment whose first sequence number is below the highest sequence number
  already sent counts once. Keep-alive probes (if enabled) reuse an old sequence number
  and are counted too. SYN repeats are reported separately (`handshake.syn_sent`).
- **Simplifications.** Two hosts, one connection, one direction of data; no router or
  cross traffic, so no competing flows. The run stops when the last byte reaches the
  server application; connection teardown is not simulated to the end. Goodput is
  measured from the connect call, so it includes the handshake. Embedded-stack
  behaviour (1 s minimum RTO, no SACK, small initial window) differs from Linux; results
  describe this stack, not every TCP.

### Ready-made comparisons (`compare.rs`, `tests/comparisons.rs`)

| Case | Setup | Result (measured) | Reference and tolerance |
|---|---|---|---|
| (a) LAN | 100 Mbit/s, 0.5 ms, no loss, 10 MB | 95.5 Mbit/s goodput, 0 retransmissions, 0.838 s | Ceiling 100 x 1460/1500 = 97.3 Mbit/s; test requires 90 to 97.3 |
| (b) loss sweep | RTT 50 ms, Reno, no delayed ACK, lossless ACK path | see below | Mathis et al. 1997 |
| (c) GEO | 250 ms one way, 10 Mbit/s, 2 MB | client established at 0.500 s, server 0.750 s; bytes per RTT 1460, 2920, 4380, 7300, 11680, 17520, 24820 ...; 1.70 Mbit/s average, 9.38 s | Handshake = 1 RTT (exact to 5 ms); test requires growth of at least 1.3x per RTT for 6 RTTs |
| (d) Earth-Mars | 240 s one way, 1 Mbit/s, 100 kB | see below | SYN times against RFC 6298 backoff with smoltcp's 60 s cap, exact to 10 ms |
| (e) bundles | same payload, contact plan with outage | all 10 delivered, last at 5400.21 s | Hand calculation, exact to 1 us |

**(b) Mathis comparison.** `BW = (MSS/RTT) sqrt(3/2) / sqrt(p)` (M. Mathis, J. Semke,
J. Mahdavi, T. Ott, "The macroscopic behavior of the TCP congestion avoidance
algorithm", ACM CCR 27(3), 1997). Worked value checked: MSS 1460, RTT 0.1 s, p = 0.01
gives 1.4305 Mbit/s. Measured goodput / Mathis, three seeds:

| loss | seed 1 | seed 2 | seed 3 |
|---|---|---|---|
| 0.1 % | 0.78 | 0.97 | 1.06 |
| 0.3 % | 0.86 | 0.99 | 1.01 |
| 1 % | 0.77 | 0.82 | 0.88 |
| 3 % | 0.36 | 0.38 | 0.39 |
| 10 % | 0.14 | 0.14 | 0.15 |

So the real stack is within about 25 % of Mathis up to 1 % loss and falls well below it
at 3 % and more. That is expected: the formula assumes no retransmission timeouts, and
here each timeout costs at least 1 s (20 round trips) and there is no SACK. The test
asserts a strictly falling trend, a ratio of 0.6 to 1.2 at 0.3 % and 1 %, and below 0.3
at 10 %. Each point has only about 60 loss events, so single-seed values move by
roughly +/- 15 %.

**(d) What the real stack does over an Earth-Mars link (240 s one way, RTT 480 s).**

- smoltcp defaults (no user timeout): the client sends 13 SYNs, at 0, 1, 3, 7, 15, 31,
  63, 123, 183, 243, 303, 363, 423 s (RTO doubles from 1 s to the 60 s cap). The server
  answers each with a SYN-ACK from 240 s on (13 in total). The client is established at
  480.0 s, the server at 720.0 s. The transfer then does complete, but the RTO can
  never exceed 60 s while the RTT is 480 s, so every segment times out and is resent
  several times and the congestion window keeps collapsing: 251 of 320 data segments
  on the wire are repeats, and 100 kB takes 7140 s (112 bit/s on a 1 Mbit/s link).
- At 1200 s one way: 45 SYNs, client established at 2400 s, 40 kB of 100 kB delivered
  when the 4 h limit is reached.
- With a 60 s user timeout (a common application setting): the client aborts at 60.0 s
  after 6 SYNs, before the first SYN has reached Mars (it arrives at 240 s). Nothing is
  delivered.

## 3. Bundle store-and-forward (`bundle.rs`)

- **Model.** Bundles in the style of Bundle Protocol version 7 (RFC 9171) without
  custody transfer: each node stores a bundle until it has been sent on the next
  contact. Contact plan entries `(from, to, start, end, rate_bps, owlt_s,
  segment_loss_prob)`. Route choice follows the idea of CCSDS 734.3-B-1 Schedule-Aware
  Bundle Routing (SABR, 2019): at each node, Dijkstra over the contact plan for the
  earliest projected arrival at the destination, respecting contact start and end,
  the time earlier bundles already occupy on each contact, one-way light time, and the
  bundle's expiry; the bundle is queued on the first contact of that route and the
  search is repeated at the next node.
- **Convergence layer.** `Reliable` stands for LTP (RFC 5326, CCSDS 734.1-B-1) red-part
  transfer as an efficiency factor: effective rate `rate (1 - p)` for segment loss `p`
  (expected `1/(1-p)` transmissions per segment). `Unreliable`: a bundle of `n`
  segments arrives with probability `(1 - p)^n`, seeded draw, else it is lost.
- **Simplifications against SABR and RFC 9171.** No bundle encoding, fragmentation,
  status reports, priorities, critical bundles, extension blocks or security blocks:
  bundles are plain structs with a size. One route (the best) instead of SABR's list of
  candidate routes; no range/"OWLT margin" intervals: light time is a constant per
  contact; contact volume is tracked as "busy until" on a FIFO per contact, not as
  per-priority residual volume; contact end is judged at the sender only. The plan is
  static and known to all nodes; no re-forwarding after a lost transmission. The LTP
  factor ignores the extra round trips (2 x light time each) that real LTP needs to
  learn about and repair losses, and ignores LTP session and header overhead. Storage
  is checked when a bundle arrives (no back-pressure): a bundle arriving at a full
  node is dropped. Storage is released when transmission ends. A bundle with no route
  that arrives before its expiry stays in storage until it expires.
- **Checks** (unit tests, hand calculation, exact to 1 us): relay route (arrive 104 s)
  preferred over a later direct contact (1006 s), and the direct contact used when the
  relay's second hop is moved late; a 2.5 s contact at 8000 bit/s carries two 1000-byte
  bundles and the third goes on the next contact (arrivals 2, 3, 52 s); expiry at 50 s
  before a contact at 100 s; storage-full drop; LTP factor: 2000 bytes at 8000 bit/s
  and 20 % loss take 2.5 s; unreliable delivery ratio over 2000 two-segment bundles at
  20 % loss is 0.64 within 4 sigma. Deep-space case: first bundle delivered at
  900.05 s = wait for the lander pass at 900 s + 0.04 s + 0.01 s; bundles created
  inside the outage delivered at 5400.05 s and later.
- **Not checked against** ION or another SABR implementation (no reference run was
  available offline). Treat multi-route and congested plans as indicative.
