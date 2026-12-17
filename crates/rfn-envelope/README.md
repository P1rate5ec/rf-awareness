# rfn-envelope

Seal and verify `rfn_types::Envelope` with Ed25519, plus per-node replay protection.
`no_std` by default (no allocator needed); the `std` feature adds `ReplayMap`.
Plan reference: section 4.4 (Messaging and security), milestone M1.

## API

- `Signer::from_seed([u8; 32])`, `signer.verifying_key()`
- `signer.seal(node, seq, ts, &Event) -> Result<Envelope>`: postcard-encodes the event into
  `payload` (max 512 bytes), signs the postcard encoding of `Envelope::signed_part()`
  (`v, node, seq, ts, schema, payload` in wire order).
- `verify(&Envelope, &VerifyingKey) -> Result<Event>`: checks envelope version, payload
  schema, then `verify_strict` (rejects malleable signatures / weak keys), then decodes.
- `encode(&Envelope)` / `decode(&[u8])`: wire bytes (`MAX_ENVELOPE_LEN` = 619); `decode`
  rejects trailing bytes.
- `ReplayWindow`: sliding 64-entry bitmap for one node; `accept(seq)` rejects
  `Duplicate` and `TooOld` (more than 63 below the highest seen).
  `ReplayTable<N>` (fixed capacity, no_std) and `ReplayMap` (`std`) hold one per `NodeId`.

Ingest order: decode -> verify -> replay `accept`. Accept a seq only after its signature
verified, otherwise a forger could burn sequence numbers.

## Tests

```
cargo test -p rfn-envelope            # no_std lib + tests
cargo test -p rfn-envelope --features std
cargo build -p rfn-envelope --target riscv32imac-unknown-none-elf   # no_std check
```

- `golden_encoding`: locks the exact bytes of a fixed envelope (seed `[7; 32]`). The signature
  was cross-checked with Python `cryptography`. A failure means the wire format changed:
  bump `ENVELOPE_VERSION`/`SCHEMA_VERSION`, do not just update the hex.
- `tamper_any_byte_fails`: flips every byte (3 masks) of the wire encoding; decode+verify never
  succeeds.
- Property tests: the bitmap window matches a reference model; changed `seq`/`ts` break the
  signature.

TODO(phase1): keep decoders for the last two schema versions once schema v2 exists.
