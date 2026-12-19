# compliance/

Configuration for `cargo xtask compliance`. See [docs/design-rules.md](../docs/design-rules.md).

| File | Rule | What it configures |
|---|---|---|
| `allowlist.toml` | R1 | Byte-buffer fields allowed in `rfn-types`, each with a reason |
| `banned-crates.toml` | R1, R4, R8 | Crates that must not appear in any lockfile or manifest (mirrored in `deny.toml`) |
| `features.toml` | R3 | Features that must never be on by default (`proprietary-droneid`) |
| `tx-apis.toml` | R4 | SDR transmit identifiers and binary symbols; allow-list (empty) |
| `banned-words.toml` | R9 | Words never used in docs, UI or strings |

This directory and `crates/xtask/fixtures/` are excluded from the R9 scan because they
must name the banned words. Changes here are reviewed like code; loosening a rule needs
an ADR.
