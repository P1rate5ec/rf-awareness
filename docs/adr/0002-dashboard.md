# ADR 0002: Dashboard in TypeScript with MapLibre GL JS

- Status: **Proposed (default; changeable)**
- Date: 2026-12-17
- Decision owner: the founder (plan section 9, open question 2)
- Context source: plan section 4.5

## Context

The dashboard shows a live map (tracks, node positions, geofences), per-node spectrum
waterfall, alerts, node health, the audit log and retention settings. The map is the
product. The rest of the system is Rust, and "Rust throughout" is a stated preference.

Options: **TypeScript + Vite + MapLibre GL JS**, or **Leptos 0.8** (Rust/WASM) calling
MapLibre through bindings.

## Decision (default)

Build a small **TypeScript** front end (Vite, MapLibre GL JS) in `web/`.

- All logic, data and types stay in Rust. `ts-rs` generates TypeScript types from
  `rfn-types` and the API structs; CI fails if the generated types are stale.
- Map tiles: OpenStreetMap data in a self-hosted PMTiles file (Protomaps) for the pilot
  area, so the dashboard works offline and leaks no positions to a tile provider
  [unverified current Protomaps licence terms].
- Real-time data over the server's `/ws` WebSocket; REST under `/api/v1`.
- UI copy follows R9 (checked by `cargo xtask compliance`, which scans `web/`).

## Why

- MapLibre GL JS is a JavaScript library; a Rust/WASM framework would call it through
  bindings anyway, which costs weeks of binding work for a solo founder.
- TypeScript + Vite + MapLibre ships faster, and front-end contractors are easy to hire.
- Type generation keeps the wire contract single-sourced in Rust.

## Consequences

- Two languages and two toolchains (Rust + Node) in CI.
- A front-end dependency tree to audit (npm), separate from `cargo deny`.
- Security headers matter more: CSP without inline scripts (threat model, dashboard).

## How to change this decision

Leptos 0.8 is mature enough and remains the choice if the founder prefers one language.
Switching later is contained: the API and WebSocket contract, `ts-rs`-generated types
and tile setup are independent of the front-end framework. Record a superseding ADR.
