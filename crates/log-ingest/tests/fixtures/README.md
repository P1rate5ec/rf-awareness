# Test fixtures

`px4_sample_log_small.ulg` is `test/sample_log_small.ulg` from
[PX4/pyulog](https://github.com/PX4/pyulog) (main branch, fetched 2026-12-19,
SHA-256 `68d1020f688109f027dba08d2950247cc0ae34aaefdcf37e4a7d60838f3e1aa3`),
a real PX4 flight-controller log. It is redistributed under pyulog's BSD 3-Clause
licence; see `LICENSE-pyulog.md`.

The values asserted in `tests/real_ulog.rs` were read independently with a separate
script (Python `struct`, using the log's own format definitions).
