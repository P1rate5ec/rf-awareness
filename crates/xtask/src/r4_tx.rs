//! R4 (never transmit): no code path may send IQ to an SDR.
//!
//! Source check: every `.rs` file in scope is tokenised (so comments and string literals
//! do not count) and any identifier that equals a banned name, or starts with it followed
//! by `_` (`tx_stream_args`), fails unless the file is on the allow-list. This backs up the
//! clippy `disallowed-methods` list, which only sees methods it can resolve.
//!
//! Binary check (`--binary PATH`): reads the symbol, dynamic-symbol and import tables of a
//! compiled binary (ELF, Mach-O, PE) with the `object` crate, demangles Rust names and
//! fails if any contains a banned substring (`tx_stream`, `SoapySDRDevice_writeStream`, ...).

use std::path::Path;
use std::str::FromStr;

use anyhow::Context;
use object::{Object, ObjectSymbol};
use proc_macro2::{TokenStream, TokenTree};

use crate::Violation;
use crate::config::TxApisConfig;
use crate::walk::{files, globset, line_of};

/// Source check over the configured tree.
pub fn check_source(root: &Path, cfg: &TxApisConfig) -> anyhow::Result<Vec<Violation>> {
    let allow: Vec<String> = cfg.allow.iter().map(|a| a.path.clone()).collect();
    let allow = globset(&allow)?;
    let mut out = Vec::new();
    for f in files(root, &cfg.scan, &cfg.exclude)? {
        if allow.is_match(&f.rel) {
            continue;
        }
        let src = std::fs::read_to_string(&f.abs).with_context(|| format!("reading {}", f.rel))?;
        match banned_idents(&src, &cfg.identifiers) {
            Ok(hits) => out.extend(hits.into_iter().map(|(id, line)| {
                Violation::new(
                    "R4",
                    &f.rel,
                    line,
                    format!("transmit API `{id}`: the system is receive-only; SDR access goes through sdr-source (rx only)"),
                )
            })),
            Err(e) => out.push(Violation::new("R4", &f.rel, None, format!("cannot tokenise: {e}"))),
        }
    }
    Ok(out)
}

fn ident_matches(ident: &str, banned: &str) -> bool {
    let ident = ident.strip_prefix("r#").unwrap_or(ident);
    ident == banned
        || ident
            .strip_prefix(banned)
            .is_some_and(|rest| rest.starts_with('_'))
}

/// Banned identifiers in one source file, with line numbers.
pub fn banned_idents(
    src: &str,
    banned: &[String],
) -> Result<Vec<(String, Option<usize>)>, proc_macro2::LexError> {
    let ts = TokenStream::from_str(src)?;
    let mut out = Vec::new();
    walk(ts, banned, &mut out);
    Ok(out)
}

fn walk(ts: TokenStream, banned: &[String], out: &mut Vec<(String, Option<usize>)>) {
    for tt in ts {
        match tt {
            TokenTree::Ident(i) => {
                let s = i.to_string();
                if banned.iter().any(|b| ident_matches(&s, b)) {
                    out.push((s, line_of(i.span())));
                }
            }
            TokenTree::Group(g) => walk(g.stream(), banned, out),
            _ => {}
        }
    }
}

/// Symbol check on a compiled binary or object file.
pub fn check_binary(path: &Path, cfg: &TxApisConfig) -> anyhow::Result<Vec<Violation>> {
    let data = std::fs::read(path).with_context(|| format!("reading {}", path.display()))?;
    let names = symbol_names(&data).with_context(|| format!("parsing {}", path.display()))?;
    let shown = path.display().to_string();
    let mut out = Vec::new();
    for name in names {
        let demangled = format!("{:#}", rustc_demangle::demangle(&name));
        if let Some(p) = cfg
            .symbols
            .iter()
            .find(|p| name.contains(p.as_str()) || demangled.contains(p.as_str()))
        {
            out.push(Violation::new(
                "R4",
                &shown,
                None,
                format!("binary references transmit symbol `{demangled}` (matched `{p}`)"),
            ));
        }
    }
    Ok(out)
}

/// All symbol, dynamic-symbol and import names of an object file, deduplicated.
pub fn symbol_names(data: &[u8]) -> anyhow::Result<Vec<String>> {
    let file = object::File::parse(data)?;
    let mut names = Vec::new();
    for s in file.symbols().chain(file.dynamic_symbols()) {
        if let Ok(n) = s.name()
            && !n.is_empty()
        {
            names.push(n.to_string());
        }
    }
    if let Ok(imports) = file.imports() {
        for i in imports.into_iter().flatten() {
            if let object::read::NameOrOrdinal::Name(n) = i.name() {
                names.push(String::from_utf8_lossy(n).into_owned());
            }
        }
    }
    names.sort();
    names.dedup();
    Ok(names)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::AllowedPath;
    use crate::testutil::{fixture, real_config};

    fn ids() -> Vec<String> {
        real_config().tx_apis.identifiers
    }

    #[test]
    fn finds_calls_but_not_comments_or_strings() {
        let src = r#"
            // dev.tx_stream() in a comment is fine
            /// so is a doc comment mentioning activate_tx
            fn f(dev: &Device) {
                let s = "write_stream in a string is fine";
                let rx = dev.rx_stream(&[0]);
                let tx = dev.tx_stream_args(&[0], "");
            }
        "#;
        let hits = banned_idents(src, &ids()).unwrap();
        assert_eq!(hits, vec![("tx_stream_args".to_string(), Some(7))]);
    }

    #[test]
    fn prefix_match_needs_underscore() {
        assert!(ident_matches("transmit", "transmit"));
        assert!(ident_matches("transmit_iq", "transmit"));
        assert!(ident_matches("r#transmit", "transmit"));
        assert!(!ident_matches("transmitter_count", "transmit"));
        assert!(!ident_matches("retransmit", "transmit"));
        assert!(!ident_matches("rx_stream", "tx_stream"));
    }

    #[test]
    fn fixtures() {
        let cfg = real_config().tx_apis;
        assert!(check_source(&fixture("clean"), &cfg).unwrap().is_empty());
        let v = check_source(&fixture("r4-fail"), &cfg).unwrap();
        let ids: Vec<_> = v
            .iter()
            .map(|v| v.message.split('`').nth(1).unwrap())
            .collect();
        assert_eq!(
            ids,
            ["activate_tx", "tx_stream", "write_stream", "transmit_burst"],
            "{v:#?}"
        );
    }

    #[test]
    fn allow_list_exempts_a_path() {
        let mut cfg = real_config().tx_apis;
        cfg.allow.push(AllowedPath {
            path: "crates/sdr-source/**".into(),
            reason: "test".into(),
        });
        let v = check_source(&fixture("r4-fail"), &cfg).unwrap();
        assert!(
            v.iter().all(|v| !v.path.starts_with("crates/sdr-source/")),
            "{v:#?}"
        );
        assert!(!v.is_empty());
    }

    fn elf_with(symbols: &[&str]) -> Vec<u8> {
        use object::write::{Object as WObject, Symbol, SymbolSection};
        use object::{
            Architecture, BinaryFormat, Endianness, SymbolFlags, SymbolKind, SymbolScope,
        };
        let mut obj = WObject::new(BinaryFormat::Elf, Architecture::X86_64, Endianness::Little);
        for s in symbols {
            obj.add_symbol(Symbol {
                name: s.as_bytes().to_vec(),
                value: 0,
                size: 0,
                kind: SymbolKind::Text,
                scope: SymbolScope::Linkage,
                weak: false,
                section: SymbolSection::Undefined,
                flags: SymbolFlags::None,
            });
        }
        obj.write().unwrap()
    }

    #[test]
    fn binary_with_tx_symbol_fails() {
        let d = tempfile::tempdir().unwrap();
        let p = d.path().join("hub.o");
        // Mangled `soapysdr::device::Device::tx_stream` plus an rx symbol and a C import.
        std::fs::write(
            &p,
            elf_with(&[
                "_ZN8soapysdr6device6Device9rx_stream17h0123456789abcdefE",
                "_ZN8soapysdr6device6Device9tx_stream17h0123456789abcdefE",
                "SoapySDRDevice_writeStream",
            ]),
        )
        .unwrap();
        let v = check_binary(&p, &real_config().tx_apis).unwrap();
        assert_eq!(v.len(), 2, "{v:#?}");
        assert!(
            v.iter()
                .any(|v| v.message.contains("soapysdr::device::Device::tx_stream"))
        );
    }

    #[test]
    fn binary_with_rx_only_passes() {
        let d = tempfile::tempdir().unwrap();
        let p = d.path().join("hub.o");
        std::fs::write(
            &p,
            elf_with(&[
                "_ZN8soapysdr6device6Device9rx_stream17h0123456789abcdefE",
                "SoapySDRDevice_readStream",
            ]),
        )
        .unwrap();
        assert!(check_binary(&p, &real_config().tx_apis).unwrap().is_empty());
    }

    #[test]
    fn own_test_binary_is_clean() {
        // The running test executable is a real ELF/Mach-O/PE with thousands of symbols.
        let exe = std::env::current_exe().unwrap();
        assert!(symbol_names(&std::fs::read(&exe).unwrap()).unwrap().len() > 100);
        assert!(
            check_binary(&exe, &real_config().tx_apis)
                .unwrap()
                .is_empty()
        );
    }
}
