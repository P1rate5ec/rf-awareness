# xtask fixtures

Miniature repository trees used by the `xtask` unit and integration tests. Each
directory is passed as `--root`. They are excluded from the real compliance scans
(see `compliance/*.toml`) because the failing ones break the rules on purpose.
Nothing here is compiled.

| Tree | Expected |
|---|---|
| `clean/` | every check passes |
| `r1-fail/` | R1: unlisted byte-buffer fields in `rfn-types` |
| `banned-fail/` | R8: mcudeck in the root `Cargo.lock` |
| `banned-firmware-fail/` | R1: codec2 in `firmware/Cargo.lock` and a firmware manifest |
| `r3-fail/` | R3: `proprietary-droneid` on by default / enabled on a dependency |
| `r4-fail/` | R4: SDR transmit calls in source |
| `r9-fail/` | R9: banned words in docs, web, READMEs and Rust strings |
