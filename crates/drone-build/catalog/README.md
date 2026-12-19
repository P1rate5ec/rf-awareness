# Parts catalogue

Ten TOML files, one per part class, each a list of `[[item]]` tables. The library embeds
these files (`Catalog::builtin()`); `Catalog::from_dir(path)` loads a directory with the
same file names, so a project can keep its own catalogue.

Every entry has:

| Field | Meaning |
|---|---|
| `id` | Stable identifier, unique in its class |
| `name` | Display name |
| `price_cad_est` | Rough price in Canadian dollars. Always an estimate |
| `source` | URL or description of where the values come from |
| `as_of` | Date the values were entered or checked |
| `verified` | `true` only if every physical value was read on a maker's page or datasheet on that date |
| `note` | What is estimated and what was checked |

Class-specific fields are documented on the structs in `src/catalog.rs`.

Rules for adding entries:

- Do not copy tables from data sets without a clear reuse licence (UIUC and APC
  propeller files, Tyto database). Enter values by hand from the maker's page with the
  URL, or use your own measurements.
- For a propeller with measured data, fit `ct_static` and `cp_static` with
  `drone_build::import::fit_static_coefficients` (CSV: `rpm,thrust_n,power_w`).
- Leave `verified = false` unless you checked every physical value yourself that day.

`builds/reference.toml` is the project's reference prototype as a `BuildSelection`.
