mod check_deps;
use std::path::PathBuf;

mod build_docs;
mod check_docs;

fn main() -> anyhow::Result<()> {
    let args: Vec<String> = std::env::args().collect();
    match args.get(1).map(String::as_str) {
        Some("check-deps") => check_deps::run(),
        Some("check-docs") => run_check_docs(),
        Some("build-docs") if args.len() <= 3 => {
            let output = args.get(2).map(String::as_str);
            match output {
                Some("--with-api") => build_docs::run(None, true),
                path => build_docs::run(path.map(PathBuf::from), false),
            }
        }
        _ => {
            eprintln!("Usage: cargo run -p xtask -- check-deps");
            eprintln!("       cargo run -p xtask -- check-docs");
            eprintln!("       cargo run -p xtask -- build-docs [output-dir | --with-api]");
            std::process::exit(1);
        }
    }
}

fn run_check_docs() -> anyhow::Result<()> {
    let workspace_root = workspace_root()?;
    let report = check_docs::check_at(&workspace_root)?;
    if !report.errors.is_empty() {
        for error in &report.errors {
            eprintln!("{}", error);
        }
        anyhow::bail!(
            "Document check failed with {} problem(s)",
            report.errors.len()
        );
    }
    println!(
        "All doc links OK (summary: {}, links: {}, impl refs: {})",
        report.summary_links, report.doc_links, report.impl_refs
    );
    Ok(())
}

fn workspace_root() -> anyhow::Result<PathBuf> {
    let output = std::process::Command::new(env!("CARGO"))
        .args(["metadata", "--format-version", "1", "--no-deps"])
        .output()?;
    anyhow::ensure!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    let metadata: serde_json::Value = serde_json::from_slice(&output.stdout)?;
    metadata["workspace_root"]
        .as_str()
        .map(PathBuf::from)
        .ok_or_else(|| anyhow::anyhow!("cargo metadata に workspace_root がありません"))
}
