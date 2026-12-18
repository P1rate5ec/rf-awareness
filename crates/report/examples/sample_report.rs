//! Writes a sample link-health report from synthetic data.
//!
//! Usage: `cargo run -p report --example sample_report -- <out.html> [seed]`
//! The JSON goes next to the HTML with a `.json` extension.

use std::path::PathBuf;
use std::process::ExitCode;

fn main() -> ExitCode {
    let mut args = std::env::args().skip(1);
    let Some(path) = args.next().map(PathBuf::from) else {
        eprintln!("usage: sample_report <out.html> [seed]");
        return ExitCode::from(2);
    };
    let seed = args.next().and_then(|s| s.parse().ok()).unwrap_or(7);
    let input = report::sample::sample_input(seed);
    let run = || -> Result<(), report::ReportError> {
        if let Some(dir) = path.parent().filter(|d| !d.as_os_str().is_empty()) {
            std::fs::create_dir_all(dir)?;
        }
        std::fs::write(&path, report::render_html(&input))?;
        std::fs::write(path.with_extension("json"), report::render_json(&input)?)?;
        Ok(())
    };
    match run() {
        Ok(()) => {
            println!("{}", report::summarize(&input).headline);
            println!(
                "wrote {} and {}",
                path.display(),
                path.with_extension("json").display()
            );
            ExitCode::SUCCESS
        }
        Err(e) => {
            eprintln!("error: {e}");
            ExitCode::FAILURE
        }
    }
}
