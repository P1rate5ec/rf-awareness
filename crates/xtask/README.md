# xtask

Repository automation. Today: `cargo xtask compliance`, the CI checks for the design
rules in [docs/design-rules.md](../../docs/design-rules.md).

```sh
cargo xtask compliance                       # all checks on this workspace
cargo xtask compliance --only r1,r9          # a subset: r1, r3, r4, r8, r9
cargo xtask compliance --binary target/release/hub-daemon   # + R4 symbol check
cargo xtask compliance --root DIR --config DIR              # another tree / config
```

Exit codes: 0 all rules hold, 1 violations (printed as `[Rn] path:line: message`),
2 usage or configuration error.

## Checks

| Module | Rule | What fails |
|---|---|---|
| `r1_fields` | R1 | A struct/enum field in `crates/rfn-types/src` whose type is or contains a byte buffer (`Vec<u8>`, `&[u8]`, `heapless::Vec<u8, N>`, `[u8; N]`, `Bytes`, local aliases) not in `compliance/allowlist.toml` (parsed with `syn`) |
| `banned_crates` | R1/R4/R8 | A name from `compliance/banned-crates.toml` in `Cargo.lock`, `crates/**/Cargo.lock`, `firmware/**/Cargo.lock` or any manifest's dependency tables (renames and git URLs too) |
| `r3_features` | R3 | `proprietary-droneid` reachable from `default`, or enabled on a non-optional dependency |
| `r4_tx` | R4 | Identifiers such as `tx_stream`, `activate_tx`, `write_stream`, `transmit` in `crates/**` or `firmware/**` source outside the allow-list; with `--binary`, transmit symbols in a compiled binary (via `object` + `rustc-demangle`) |
| `r9_words` | R9 | Banned words in `README.md`, `docs/`, `web/`, crate READMEs, scenarios, and Rust string literals / doc comments |

Library API (`xtask` lib): `Config::load(dir)`, `run_check(Check, root, &Config)`,
`run_all(root, &Config, &[Check], &[binaries])`, and per-module `check*` functions that
return `Vec<Violation>`.

## Tests

```sh
cargo test -p xtask
```

Unit tests cover each check with passing and failing inputs, using the fixture trees in
`fixtures/` (miniature repositories; see `fixtures/README.md`) and the real
`compliance/` configuration. `tests/cli.rs` runs the built binary against every fixture
and checks exit codes, `--only`, and the symbol check on a real binary. A test also
keeps `compliance/banned-crates.toml` and `deny.toml` in sync.

TODO(phase1): `dataset-fetch` (public RF datasets with licence flags) and `package`
(release packaging) subcommands.
