# ADR 0003: R4 allow-list entry for the network simulator's smoltcp device

- Status: **Proposed (needs the founder's review)**
- Date: 2026-12-18

## Context

Rule R4 (never transmit) is enforced by a source scan that fails on identifiers such as
`transmit` anywhere under `crates/`. The `netsim` crate runs a real TCP stack (`smoltcp`)
over simulated links on simulated time. `smoltcp` talks to its network through the
`phy::Device` trait, and that trait requires a method named `transmit`.

## Decision

Allow the identifier in exactly one file, `crates/netsim/src/phy.rs`. The method there
hands `smoltcp` a token that appends an IP packet to an in-memory `Vec`. The simulated
link then delays, drops or delivers it to the other simulated host.

## Why this keeps R4 intact

- `netsim` depends on no SDR, radio, socket or operating-system network crate.
- Packets never leave the process. There is no path from this file to hardware.
- The allow entry is one file, not the crate, so the scan still covers the rest.
- `netsim` is a simulation crate and is not part of any field build (hub or firmware).

## Consequences

The allow-list is no longer empty. Any further entry needs its own ADR.
