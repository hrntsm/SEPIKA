use serde::Deserialize;
use std::process::Command;

#[derive(Deserialize)]
struct Metadata {
    packages: Vec<Package>,
}

#[derive(Deserialize)]
struct Package {
    name: String,
    dependencies: Vec<Dependency>,
}

#[derive(Deserialize)]
struct Dependency {
    name: String,
    kind: Option<String>,
}

fn allowed(package: &str) -> anyhow::Result<&'static [&'static str]> {
    Ok(match package {
        "core" | "math" | "material" | "xtask" => &[],
        "section" => &["core", "material"],
        "edit" | "io" | "load" => &["core"],
        "element" => &["core", "material", "math", "section"],
        "solver" => &["core", "element", "load", "material", "math", "section"],
        "design-jp" => &["core", "element", "load", "section", "solver"],
        "job" => &["core", "design-jp", "element", "load", "math", "solver"],
        "app" => &[
            "core",
            "design-jp",
            "edit",
            "element",
            "io",
            "job",
            "solver",
        ],
        "gui" => &[
            "app",
            "core",
            "design-jp",
            "edit",
            "element",
            "job",
            "section",
            "solver",
        ],
        _ => anyhow::bail!("依存先が未定義のクレート: {package}"),
    })
}

fn check(packages: &[Package]) -> anyhow::Result<usize> {
    let mut count = 0;
    for package in packages {
        let from = match package.name.as_str() {
            "xtask" => "xtask",
            name => name
                .strip_prefix("sepika-")
                .ok_or_else(|| anyhow::anyhow!("未登録のクレート: {name}"))?,
        };
        let normal = allowed(from)?;
        for dep in &package.dependencies {
            if dep.kind.is_none() {
                anyhow::ensure!(
                    from == "gui"
                        || !matches!(
                            dep.name.as_str(),
                            "egui" | "egui_extras" | "egui_plot" | "eframe" | "rfd"
                        ),
                    "画面ライブラリは sepika-gui のみが使用できます: {} → {}",
                    package.name,
                    dep.name
                );
                anyhow::ensure!(
                    from != "gui"
                        || !matches!(
                            dep.name.as_str(),
                            "rmp-serde" | "bincode" | "zip" | "parquet"
                        ),
                    "保存形式への直接依存は GUI のテスト専用です: {}",
                    dep.name
                );
            }
            if !dep.name.starts_with("sepika-") && dep.name != "xtask" {
                continue;
            }
            let to = dep.name.strip_prefix("sepika-").unwrap_or(&dep.name);
            let permitted = match dep.kind.as_deref() {
                None => normal.contains(&to),
                Some("dev") => matches!(
                    (from, to),
                    ("edit" | "app" | "gui", "load") | ("io", "element") | ("gui", "app" | "io")
                ),
                _ => false,
            };
            anyhow::ensure!(
                permitted,
                "許可されていない依存: {} → {} ({})",
                package.name,
                dep.name,
                dep.kind.as_deref().unwrap_or("normal")
            );
            count += 1;
        }
    }
    Ok(count)
}

pub fn run() -> anyhow::Result<()> {
    let output = Command::new(env!("CARGO"))
        .current_dir(env!("CARGO_MANIFEST_DIR"))
        .args(["metadata", "--format-version", "1", "--locked", "--no-deps"])
        .output()?;
    anyhow::ensure!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    let metadata: Metadata = serde_json::from_slice(&output.stdout)?;
    println!(
        "クレート間の直接依存 {} 件を確認しました",
        check(&metadata.packages)?
    );
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn disallows_unrelated_lower_layers_and_unregistered_packages() {
        for (from, to) in [("solver", "edit"), ("design-jp", "io"), ("unknown", "core")] {
            assert!(edge(from, to, None).is_err());
        }
    }

    #[test]
    fn load_calculations_are_test_only_for_frontends() {
        for from in ["app", "gui"] {
            assert_eq!(edge(from, "load", Some("dev")).unwrap(), 1);
            assert!(edge(from, "load", None).is_err());
        }
    }

    #[test]
    fn gui_file_io_is_test_only() {
        assert_eq!(edge("gui", "io", Some("dev")).unwrap(), 1);
        assert!(edge("gui", "io", None).is_err());
        assert!(edge("gui", "io", Some("build")).is_err());
    }

    #[test]
    fn separates_user_interface_and_storage_dependencies() {
        let external = |from: &str, to: &str, kind: Option<&str>| {
            check(&[Package {
                name: format!("sepika-{from}"),
                dependencies: vec![Dependency {
                    name: to.to_string(),
                    kind: kind.map(str::to_owned),
                }],
            }])
        };
        assert!(external("gui", "eframe", None).is_ok());
        assert!(external("app", "eframe", None).is_err());
        assert!(external("solver", "egui", None).is_err());
        assert!(external("gui", "rmp-serde", Some("dev")).is_ok());
        assert!(external("gui", "rmp-serde", None).is_err());
        assert!(external("io", "rmp-serde", None).is_ok());
    }

    fn edge(from: &str, to: &str, kind: Option<&str>) -> anyhow::Result<usize> {
        let name = format!("sepika-{to}");
        check(&[
            Package {
                name: format!("sepika-{from}"),
                dependencies: vec![Dependency {
                    name: name.clone(),
                    kind: kind.map(str::to_owned),
                }],
            },
            Package {
                name,
                dependencies: vec![],
            },
        ])
    }
}
