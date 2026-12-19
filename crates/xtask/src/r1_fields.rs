//! R1 (metadata only): wire types must have no field that could carry a third-party
//! frame payload. Every struct field, and every enum-variant field, whose type is or
//! contains a byte buffer must be on `compliance/allowlist.toml` with a reason.
//!
//! Byte buffers: `[u8; N]`, `[u8]` (behind any reference or pointer), `Vec<u8>` and any
//! `Vec`-like container whose first type argument is `u8` (`heapless::Vec<u8, N>`,
//! `ArrayVec<u8, N>`, `VecDeque<u8>`), `Bytes`/`BytesMut`/`ByteBuf`, and type aliases
//! that resolve to one of these. Generic arguments are searched, so `Option<Vec<u8>>`
//! and `PersonalInfo<[u8; 6]>` count too. `i8` and local aliases of `u8`/`i8` count as byte
//! elements. Only modules marked exactly `#[cfg(test)]` are skipped.
//!
//! Known limits (documented in docs/design-rules.md): `String`/`heapless::String`
//! fields and aliases defined in other crates are not treated as byte buffers.

use std::collections::{BTreeMap, BTreeSet};
use std::path::Path;

use anyhow::Context;
use quote::ToTokens;
use syn::spanned::Spanned;
use syn::{Fields, GenericArgument, Item, PathArguments, Type};

use crate::Violation;
use crate::config::AllowlistConfig;
use crate::walk::{files, line_of};

const VEC_LIKE: &[&str] = &[
    "Vec",
    "VecDeque",
    "ArrayVec",
    "SmallVec",
    "TinyVec",
    "LinkedList",
];
const BYTE_TYPES: &[&str] = &["Bytes", "BytesMut", "ByteBuf", "ByteArray"];

/// A byte-buffer field found in a source file.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ByteField {
    /// `Type.field`, `Type.0` or `Enum::Variant.field`.
    pub path: String,
    pub ty: String,
    pub line: Option<usize>,
}

/// Run the check over the configured files.
pub fn check(root: &Path, cfg: &AllowlistConfig) -> anyhow::Result<Vec<Violation>> {
    let allowed: BTreeSet<&str> = cfg.fields.iter().map(|f| f.path.as_str()).collect();
    let mut out = Vec::new();
    for f in files(root, &cfg.scan, &cfg.exclude)? {
        let src = std::fs::read_to_string(&f.abs).with_context(|| format!("reading {}", f.rel))?;
        let found = match byte_fields(&src) {
            Ok(v) => v,
            Err(e) => {
                out.push(Violation::new(
                    "R1",
                    &f.rel,
                    line_of(e.span()),
                    format!("cannot parse: {e}"),
                ));
                continue;
            }
        };
        for bf in found {
            if !allowed.contains(bf.path.as_str()) {
                out.push(Violation::new(
                    "R1",
                    &f.rel,
                    bf.line,
                    format!(
                        "field `{}` has byte-buffer type `{}`; wire types carry metadata only. \
                         Change the type, or add it to compliance/allowlist.toml with a reason",
                        bf.path, bf.ty
                    ),
                ));
            }
        }
    }
    Ok(out)
}

/// All byte-buffer fields declared in one Rust source file.
pub fn byte_fields(src: &str) -> syn::Result<Vec<ByteField>> {
    let file = syn::parse_file(src)?;
    let mut aliases = BTreeMap::new();
    collect_aliases(&file.items, &mut aliases);
    // Resolve aliases of aliases to a fixed point. Aliases of the byte element itself
    // (`type Octet = u8;`) are stored with an `ELEM_ALIAS` prefix so `Vec<Octet>` counts.
    let mut byte_aliases: BTreeSet<String> = BTreeSet::new();
    loop {
        let before = byte_aliases.len();
        for (name, ty) in &aliases {
            if is_u8(ty, &byte_aliases) {
                byte_aliases.insert(format!("{ELEM_ALIAS}{name}"));
            }
        }
        if byte_aliases.len() == before {
            break;
        }
    }
    loop {
        let before = byte_aliases.len();
        for (name, ty) in &aliases {
            if byte_buffer(ty, &byte_aliases).is_some() {
                byte_aliases.insert(name.clone());
            }
        }
        if byte_aliases.len() == before {
            break;
        }
    }
    let mut out = Vec::new();
    collect_fields(&file.items, &byte_aliases, &mut out);
    Ok(out)
}

/// Exactly `#[cfg(test)]`. Not `cfg(not(test))` (compiled into every build) and not a
/// feature whose name happens to contain "test" (`cfg(feature = "attestation")`).
fn is_cfg_test(attrs: &[syn::Attribute]) -> bool {
    attrs.iter().any(|a| {
        a.path().is_ident("cfg") && a.parse_args::<syn::Ident>().is_ok_and(|i| i == "test")
    })
}

fn collect_aliases(items: &[Item], out: &mut BTreeMap<String, Type>) {
    for item in items {
        match item {
            Item::Type(t) => {
                out.insert(t.ident.to_string(), (*t.ty).clone());
            }
            Item::Mod(m) if !is_cfg_test(&m.attrs) => {
                if let Some((_, items)) = &m.content {
                    collect_aliases(items, out);
                }
            }
            _ => {}
        }
    }
}

fn collect_fields(items: &[Item], aliases: &BTreeSet<String>, out: &mut Vec<ByteField>) {
    for item in items {
        match item {
            Item::Struct(s) => fields_of(&s.ident.to_string(), &s.fields, aliases, out),
            Item::Enum(e) => {
                for v in &e.variants {
                    fields_of(
                        &format!("{}::{}", e.ident, v.ident),
                        &v.fields,
                        aliases,
                        out,
                    );
                }
            }
            Item::Union(u) => {
                for f in &u.fields.named {
                    push_if_bytes(&u.ident.to_string(), f, 0, aliases, out);
                }
            }
            Item::Mod(m) if !is_cfg_test(&m.attrs) => {
                if let Some((_, items)) = &m.content {
                    collect_fields(items, aliases, out);
                }
            }
            _ => {}
        }
    }
}

fn fields_of(owner: &str, fields: &Fields, aliases: &BTreeSet<String>, out: &mut Vec<ByteField>) {
    for (i, f) in fields.iter().enumerate() {
        push_if_bytes(owner, f, i, aliases, out);
    }
}

fn push_if_bytes(
    owner: &str,
    f: &syn::Field,
    idx: usize,
    aliases: &BTreeSet<String>,
    out: &mut Vec<ByteField>,
) {
    if byte_buffer(&f.ty, aliases).is_some() {
        let name = f
            .ident
            .as_ref()
            .map(|i| i.to_string())
            .unwrap_or_else(|| idx.to_string());
        out.push(ByteField {
            path: format!("{owner}.{name}"),
            ty: f.ty.to_token_stream().to_string(),
            line: line_of(f.ty.span()),
        });
    }
}

/// Prefix marking an alias of the byte element type in the alias set.
const ELEM_ALIAS: &str = "elem:";

/// A byte element: `u8`, `i8` (signed bytes carry a frame just as well), or a local alias
/// of either.
fn is_u8(ty: &Type, aliases: &BTreeSet<String>) -> bool {
    match ty {
        Type::Path(p) => {
            p.qself.is_none()
                && p.path.segments.last().is_some_and(|s| {
                    s.ident == "u8"
                        || s.ident == "i8"
                        || (p.path.segments.len() == 1
                            && aliases.contains(&format!("{ELEM_ALIAS}{}", s.ident)))
                })
        }
        Type::Group(g) => is_u8(&g.elem, aliases),
        Type::Paren(p) => is_u8(&p.elem, aliases),
        _ => false,
    }
}

/// If `ty` is or contains a byte buffer, a short description of the offending part.
pub fn byte_buffer(ty: &Type, aliases: &BTreeSet<String>) -> Option<String> {
    match ty {
        Type::Array(a) if is_u8(&a.elem, aliases) => Some("[u8; N]".into()),
        Type::Array(a) => byte_buffer(&a.elem, aliases),
        Type::Slice(s) if is_u8(&s.elem, aliases) => Some("[u8]".into()),
        Type::Slice(s) => byte_buffer(&s.elem, aliases),
        Type::Reference(r) => byte_buffer(&r.elem, aliases),
        Type::Ptr(p) => byte_buffer(&p.elem, aliases),
        Type::Paren(p) => byte_buffer(&p.elem, aliases),
        Type::Group(g) => byte_buffer(&g.elem, aliases),
        Type::Tuple(t) => t.elems.iter().find_map(|e| byte_buffer(e, aliases)),
        Type::Path(p) => {
            if let Some(q) = &p.qself
                && let Some(d) = byte_buffer(&q.ty, aliases)
            {
                return Some(d);
            }
            let last = p.path.segments.last()?;
            let name = last.ident.to_string();
            if BYTE_TYPES.contains(&name.as_str()) {
                return Some(name);
            }
            if p.path.segments.len() == 1 && aliases.contains(&name) {
                return Some(format!("alias {name}"));
            }
            let mut found = None;
            for seg in &p.path.segments {
                if let PathArguments::AngleBracketed(args) = &seg.arguments {
                    let types: Vec<&Type> = args
                        .args
                        .iter()
                        .filter_map(|a| {
                            if let GenericArgument::Type(t) = a {
                                Some(t)
                            } else {
                                None
                            }
                        })
                        .collect();
                    if VEC_LIKE.contains(&seg.ident.to_string().as_str())
                        && types.first().is_some_and(|t| is_u8(t, aliases))
                    {
                        return Some(format!("{}<u8>", seg.ident));
                    }
                    if found.is_none() {
                        found = types.iter().find_map(|t| byte_buffer(t, aliases));
                    }
                }
            }
            found
        }
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testutil::{fixture, real_config};

    fn paths(src: &str) -> Vec<String> {
        byte_fields(src)
            .unwrap()
            .into_iter()
            .map(|f| f.path)
            .collect()
    }

    #[test]
    fn detects_every_byte_buffer_shape() {
        let src = r#"
            type Raw = Vec<u8>;
            type Raw2 = Raw;
            pub struct A<'a> {
                a: Vec<u8>,
                b: &'a [u8],
                c: heapless::Vec<u8, 64>,
                d: [u8; 6],
                e: Option<alloc::vec::Vec<u8>>,
                f: Raw2,
                g: bytes::Bytes,
                h: (u32, [u8; 4]),
                i: Box<[u8]>,
                ok1: u8,
                ok2: Vec<u16>,
                ok3: heapless::String<20>,
                ok4: [u16; 4],
            }
            pub struct T(pub [u8; 16], pub u32);
            pub enum E { X { raw: Vec<u8> }, Y(u8), Z(&'static [u8]) }
        "#;
        assert_eq!(
            paths(src),
            [
                "A.a", "A.b", "A.c", "A.d", "A.e", "A.f", "A.g", "A.h", "A.i", "T.0", "E::X.raw",
                "E::Z.0"
            ]
        );
    }

    #[test]
    fn skips_cfg_test_modules_but_not_other_modules() {
        let src = r#"
            mod wire { pub struct W { pub iq: Vec<u8> } }
            #[cfg(test)] mod tests { struct Fixture { buf: Vec<u8> } }
        "#;
        assert_eq!(paths(src), ["W.iq"]);
    }

    #[test]
    fn only_exact_cfg_test_is_skipped() {
        // `cfg(not(test))` and features containing "test" are compiled into real builds.
        let src = r#"
            #[cfg(not(test))] mod a { pub struct A { pub raw: Vec<u8> } }
            #[cfg(feature = "attestation")] mod b { pub struct B { pub raw: [u8; 64] } }
            #[cfg(any(test, feature = "x"))] mod c { pub struct C { pub raw: Vec<u8> } }
            #[cfg(test)] mod tests { struct Fixture { buf: Vec<u8> } }
        "#;
        assert_eq!(paths(src), ["A.raw", "B.raw", "C.raw"]);
    }

    #[test]
    fn byte_element_aliases_and_signed_bytes_count() {
        let src = r#"
            type Octet = u8;
            type O2 = Octet;
            pub struct A { a: Vec<Octet>, b: [O2; 32], c: heapless::Vec<i8, 256>, ok: i8 }
        "#;
        assert_eq!(paths(src), ["A.a", "A.b", "A.c"]);
    }

    #[test]
    fn reports_line_numbers() {
        let f = byte_fields("struct A {\n  x: u32,\n  y: [u8; 2],\n}\n").unwrap();
        assert_eq!(f[0].line, Some(3));
    }

    #[test]
    fn pass_fixture_is_clean() {
        let v = check(&fixture("clean"), &real_config().allowlist).unwrap();
        assert!(v.is_empty(), "{v:#?}");
    }

    #[test]
    fn fail_fixture_reports_unlisted_fields_only() {
        let v = check(&fixture("r1-fail"), &real_config().allowlist).unwrap();
        let msgs: Vec<_> = v
            .iter()
            .map(|v| v.message.split('`').nth(1).unwrap().to_string())
            .collect();
        // Envelope.payload / Envelope.sig / NodeId.0 are allow-listed; these are not.
        assert_eq!(
            msgs,
            [
                "Detection.iq",
                "ChannelStats.last_frame",
                "Event::RawFrame.0"
            ]
        );
        assert!(
            v.iter()
                .all(|v| v.rule == "R1" && v.path == "crates/rfn-types/src/lib.rs")
        );
    }

    #[test]
    fn seed_allowlist_entries_are_present() {
        let cfg = real_config().allowlist;
        for p in ["Envelope.payload", "Envelope.sig", "NodeId.0"] {
            assert!(
                cfg.fields
                    .iter()
                    .any(|f| f.path == p && !f.reason.is_empty()),
                "{p}"
            );
        }
    }
}
