# sdr-source

Receive-only IQ source abstraction for the RF awareness hub (plan section 4.2).

Everything that produces complex baseband samples implements one trait:

```rust
pub struct IqBlock { pub center_hz: u64, pub sample_rate: f64, pub t0_ns: u64, pub samples: Vec<Complex32> }
pub trait IqSource {
    fn info(&self) -> SourceInfo;
    fn next_block(&mut self, n: usize) -> Result<Option<IqBlock>>; // None = end of stream
}
```

`IqBlock` is defined identically in the DSP crate; keep the two in sync.

| Source | Module | Notes |
|---|---|---|
| `SigmfReader` | `sigmf` | `.sigmf-meta` + `.sigmf-data`; `cf32_le`, `ci16_le`, `ci8`, `cu8`; capture segments (frequency/datetime) and annotations. Blocks never straddle a capture boundary. |
| `RawFileSource` | `raw` | Raw interleaved files with caller-supplied `RawParams` (format, centre, rate, header bytes, t0). `open_rtl_cu8` for `rtl_sdr` dumps. |
| `SyntheticSource` | `synthetic` | Deterministic, seeded: AWGN floor, CW, OFDM-like wideband bursts (10/20 MHz, period/duty), FHSS-like hopping bursts (hop set, dwell, duty), GNSS-L1-style noise-floor rise. `ground_truth()` gives labelled intervals (also as SigMF annotations). |
| `soapy::SoapyRxSource` | `soapy` (feature `soapy`) | SoapySDR **RX stream only**. Needs libSoapySDR 0.8 (`apt install libsoapysdr-dev`). |

Writing: `SigmfWriter::create_synthetic` (synthetic/lab IQ, `rfn:synthetic: true`) and
`SigmfWriter::create_capture` (real receiver IQ, needs an R7 `CapturePermit`).
`sigmf::record(src, base, datatype, n, &policy)` picks the right one from the source kind.

## Legal lines

* **R4 never transmit.** Only receive streams are wrapped. The SoapySDR TX API is never
  called and `soapysdr` is not re-exported; a test scans `src/` for TX calls. Synthetic IQ
  goes to memory or files only.
* **R7 raw IQ is research data.** `CapturePolicy::r7().check(center_hz, sample_rate, now_ns)`
  only permits captures whose whole span (`centre ± fs/2`) lies in 902-928 MHz,
  2400-2483.5 MHz, 5725-5850 MHz or GNSS L1 1575.42 MHz ± 10 MHz. Permitted captures get
  `rfn:expires` = creation + 72 h in the SigMF metadata (written before any samples).
  450 MHz is refused (test). The band list is fixed in code.
* **R1.** Nothing here demodulates.

## SNR convention (synthetic)

`snr_db` is full-band: signal power while on / AWGN power over the whole sample-rate
bandwidth. In-band SNR = `snr_db + 10 log10(fs / B)` (`SyntheticConfig::in_band_snr_db`).

## Testing

```sh
cargo test -p sdr-source                    # default build, no C deps
cargo test -p sdr-source --features soapy   # needs libSoapySDR
cargo clippy -p sdr-source --all-targets -- -D warnings
```

Tests cover SigMF round trips per datatype (plus a proptest), capture segments, `cu8`
decoding values, synthetic determinism and block-size independence, measured SNR within
1 dB for CW/OFDM/FHSS, floor-rise level, and the R7 policy (450 MHz refused, nothing
written to disk).

## Later (TODO)

* phase1: SigMF `core:header_bytes`, `.sigmf` archives, sha512, mmap reads; retention job
  that deletes expired captures; PPS timestamps and retune for live sources; `rtl-sdr-rs`
  backend; wide signals partly visible in narrow captures.
* phase2: multi-channel SigMF; HackRF sweep scheduling.
