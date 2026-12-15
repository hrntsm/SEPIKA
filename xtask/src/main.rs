use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

mod build_docs;
mod check_docs;

fn main() -> anyhow::Result<()> {
    let args: Vec<String> = std::env::args().collect();
    match args.get(1).map(String::as_str) {
        Some("check-deps") => run_check_deps(),
        Some("check-docs") => run_check_docs(),
        Some("build-docs") if args.len() <= 3 => build_docs::run(args.get(2).map(PathBuf::from)),
        _ => {
            eprintln!("Usage: cargo run -p xtask -- check-deps");
            eprintln!("       cargo run -p xtask -- check-docs");
            eprintln!("       cargo run -p xtask -- build-docs [output-dir]");
            std::process::exit(1);
        }
    }
}

fn run_check_docs() -> anyhow::Result<()> {
    let workspace_root = Path::new(env!("CARGO_MANIFEST_DIR")).parent().unwrap();
    let report = check_docs::check_at(workspace_root)?;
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

fn run_check_deps() -> anyhow::Result<()> {
    let layers: &[&[&str]] = &[
        &["sepika-core", "sepika-math", "sepika-material"],
        &["sepika-section", "sepika-load"],
        &["sepika-edit"],
        &["sepika-element"],
        &["sepika-solver", "sepika-io"],
        &["sepika-design-jp"],
        &["sepika-job"],
        &["sepika-app"],
        &["sepika-gui"],
    ];

    let layer_map: BTreeMap<&str, usize> = layers
        .iter()
        .enumerate()
        .flat_map(|(i, names)| names.iter().map(move |&n| (n, i)))
        .collect();

    let workspace_root = Path::new(env!("CARGO_MANIFEST_DIR")).parent().unwrap();
    let crate_root = workspace_root.join("crates");

    let mut ok_count = 0usize;
    let mut violations = Vec::new();

    for (name, &layer_idx) in &layer_map {
        let cargo_toml = crate_root.join(name).join("Cargo.toml");
        if !cargo_toml.exists() {
            continue;
        }
        let content = std::fs::read_to_string(&cargo_toml)?;
        let parsed: toml::Value = content.parse()?;

        for (table, verb) in [
            ("dependencies", "depends on"),
            ("dev-dependencies", "dev-depends on"),
        ] {
            let Some(deps) = parsed.get(table).and_then(|d| d.as_table()) else {
                continue;
            };
            for (dep_name, _) in deps {
                let Some(&dep_layer) = layer_map.get(dep_name.as_str()) else {
                    continue;
                };
                if dep_layer < layer_idx {
                    ok_count += 1;
                } else {
                    violations.push(format!(
                        "VIOLATION: {} (layer {}) {} DOWNSTREAM {} (layer {})",
                        name, layer_idx, verb, dep_name, dep_layer
                    ));
                }
            }
        }
    }

    if !violations.is_empty() {
        for v in &violations {
            eprintln!("{}", v);
        }
        anyhow::bail!(
            "Dependency direction check failed with {} violation(s)",
            violations.len()
        );
    }

    println!(
        "All dependency directions OK ({} upstream checks)",
        ok_count
    );
    Ok(())
}
