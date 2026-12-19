//! Robustness: no scenario setting, however wrong, may panic a module. Every numeric
//! setting of every shipped scenario is replaced in turn by NaN, an infinity, zero or a
//! negative number; building the engine and running a few frames must give `Ok` or an
//! `Err`, never a panic.
//!
//! About 900 cases; slow in a debug build (minutes), so it is opt-in:
//! `cargo test --release -p sim --test bad_settings -- --ignored`.
//! Set `BAD_SETTINGS_TRACE=1` to print each case (finds hangs).

use std::panic::{AssertUnwindSafe, catch_unwind};
use std::path::Path;

use simkit::{Engine, Scenario};

/// Paths (`a.b.0.c`) of every number inside a settings value.
fn number_paths(v: &toml::Value, prefix: &str, out: &mut Vec<String>) {
    match v {
        toml::Value::Integer(_) | toml::Value::Float(_) => out.push(prefix.to_owned()),
        toml::Value::Table(t) => {
            for (k, x) in t {
                number_paths(x, &format!("{prefix}.{k}"), out);
            }
        }
        toml::Value::Array(a) => {
            for (i, x) in a.iter().enumerate() {
                number_paths(x, &format!("{prefix}.{i}"), out);
            }
        }
        _ => {}
    }
}

fn set(v: &mut toml::Value, path: &[&str], new: toml::Value) {
    let Some((head, rest)) = path.split_first() else {
        *v = new;
        return;
    };
    let next = match v {
        toml::Value::Table(t) => t.get_mut(*head),
        toml::Value::Array(a) => head.parse::<usize>().ok().and_then(|i| a.get_mut(i)),
        _ => None,
    };
    if let Some(n) = next {
        set(n, rest, new);
    }
}

#[test]
#[ignore = "slow: about 900 engine builds; run with --release -- --ignored"]
fn bad_numbers_in_settings_never_panic() {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenarios/platform");
    let reg = sim::registry();
    let bad = [
        toml::Value::Float(f64::NAN),
        toml::Value::Float(f64::INFINITY),
        toml::Value::Float(-1.0),
        toml::Value::Integer(0),
        toml::Value::Integer(-1),
    ];
    let mut panics = Vec::new();
    let mut tried = 0usize;
    let mut seen = std::collections::BTreeSet::new();
    let mut files: Vec<_> = std::fs::read_dir(&dir)
        .unwrap()
        .filter_map(Result::ok)
        .map(|e| e.path())
        .filter(|p| p.extension().is_some_and(|x| x == "toml"))
        .collect();
    files.sort();
    for file in files {
        let base = Scenario::load(&file).unwrap();
        for (mi, m) in base.modules.iter().enumerate() {
            let mut paths = Vec::new();
            number_paths(&toml::Value::Table(m.settings.clone()), "", &mut paths);
            for path in paths {
                // Each (kind, setting) once across all scenarios keeps the run short.
                if !seen.insert((m.kind.clone(), path.clone())) {
                    continue;
                }
                let parts: Vec<&str> = path.trim_start_matches('.').split('.').collect();
                for b in &bad {
                    let mut sc = base.clone();
                    // Providers come first; modules after this one are not needed.
                    sc.modules.truncate(mi + 1);
                    sc.sim.duration_s =
                        sc.sim.duration_s.min(3.0 * sc.sim.frame_ms as f64 / 1000.0);
                    let mut t = toml::Value::Table(sc.modules[mi].settings.clone());
                    set(&mut t, &parts, b.clone());
                    let toml::Value::Table(t) = t else {
                        unreachable!()
                    };
                    sc.modules[mi].settings = t;
                    tried += 1;
                    if std::env::var_os("BAD_SETTINGS_TRACE").is_some() {
                        eprintln!("case {}: {} {path} = {b}", file.display(), m.kind);
                    }
                    let r = catch_unwind(AssertUnwindSafe(|| {
                        if let Ok(mut e) = Engine::new(&sc, &reg, None) {
                            for _ in 0..3 {
                                if !matches!(e.next_frame(), Ok(Some(_))) {
                                    break;
                                }
                            }
                            let _ = e.artifacts();
                        }
                    }));
                    if r.is_err() {
                        panics.push(format!(
                            "{}: module {} ({}) {path} = {b}",
                            file.file_name().unwrap().to_string_lossy(),
                            m.name.as_deref().unwrap_or(&m.kind),
                            m.kind
                        ));
                    }
                }
            }
        }
    }
    assert!(tried > 100, "only {tried} cases");
    assert!(
        panics.is_empty(),
        "{} panics:\n{}",
        panics.len(),
        panics.join("\n")
    );
}
