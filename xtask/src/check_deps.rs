use serde::Deserialize;
use std::path::PathBuf;
use std::process::Command;

mod diagnostics;
mod exports;
mod responsibilities;

#[derive(Deserialize)]
struct Metadata {
    packages: Vec<Package>,
    workspace_root: PathBuf,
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
    #[serde(default)]
    features: Vec<String>,
}

fn allowed(package: &str) -> anyhow::Result<&'static [&'static str]> {
    Ok(match package {
        "core" | "math" | "material" | "pdf" | "xtask" => &[],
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
            "pdf",
            "section",
            "solver",
        ],
        "gui" | "desktop" => &["app"],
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
                    dep.name != "sepika-app" || !dep.features.iter().any(|f| f == "test-support"),
                    "{} の通常依存で sepika-app/test-support を有効にできません",
                    package.name
                );
                anyhow::ensure!(
                    from == "pdf" || !matches!(dep.name.as_str(), "typst" | "typst-pdf"),
                    "PDF 組版ライブラリは sepika-pdf のみが使用できます: {} → {}",
                    package.name,
                    dep.name
                );
                anyhow::ensure!(
                    matches!(from, "gui" | "desktop")
                        || !matches!(
                            dep.name.as_str(),
                            "egui"
                                | "egui_extras"
                                | "egui_plot"
                                | "eframe"
                                | "rfd"
                                | "gpui"
                                | "gpui_platform"
                                | "wgpu"
                        ),
                    "画面ライブラリは sepika-gui と sepika-desktop のみが使用できます: {} → {}",
                    package.name,
                    dep.name
                );
                anyhow::ensure!(
                    !matches!(from, "gui" | "desktop")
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
                Some("dev") if from == "gui" => matches!(
                    to,
                    "app"
                        | "core"
                        | "design-jp"
                        | "edit"
                        | "element"
                        | "io"
                        | "job"
                        | "load"
                        | "section"
                        | "solver"
                ),
                Some("dev") => matches!(
                    (from, to),
                    ("edit" | "app", "load") | ("app", "app") | ("io", "element")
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
        .args(["metadata", "--format-version", "1", "--locked", "--no-deps"])
        .output()?;
    anyhow::ensure!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    let metadata: Metadata = serde_json::from_slice(&output.stdout)?;
    let root = &metadata.workspace_root;
    let count = check(&metadata.packages)?;
    exports::check(&root.join("crates/sepika-app/src"))?;
    let ledger = diagnostics::load(root)?;
    responsibilities::check(&root.join("crates"), &ledger)?;
    println!(
        "クレート間の直接依存 {count} 件と sepika-app の再公開・各層の責務・診断台帳を確認しました"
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
    fn gui_uses_only_app_in_production() {
        assert_eq!(edge("gui", "app", None).unwrap(), 1);
        for name in [
            "core",
            "design-jp",
            "edit",
            "element",
            "io",
            "job",
            "section",
            "solver",
        ] {
            assert_eq!(edge("gui", name, Some("dev")).unwrap(), 1);
            assert!(edge("gui", name, None).is_err());
            assert!(edge("gui", name, Some("build")).is_err());
        }
    }

    #[test]
    fn pdf_receives_documents_from_app_without_domain_dependencies() {
        assert_eq!(edge("app", "pdf", None).unwrap(), 1);
        for name in ["app", "io", "core", "job", "solver", "design-jp", "gui"] {
            assert!(edge("pdf", name, None).is_err());
        }
    }

    #[test]
    fn app_self_dependency_is_test_only() {
        assert_eq!(edge("app", "app", Some("dev")).unwrap(), 1);
        assert!(edge("app", "app", None).is_err());
    }

    #[test]
    fn desktop_uses_the_same_application_boundary_as_gui() {
        assert_eq!(edge("desktop", "app", None).unwrap(), 1);
        assert!(edge("desktop", "solver", None).is_err());
        assert!(edge("desktop", "io", None).is_err());
    }

    #[test]
    fn gui_cannot_hide_solver_behind_a_conditional_alias() {
        let metadata: Metadata = serde_json::from_str(
            r#"{
            "workspace_root": ".",
            "packages": [{"name":"sepika-gui","dependencies":[{
                "name":"sepika-solver","rename":"analysis","kind":null,
                "optional":true,"target":"cfg(windows)"
            }]}]
        }"#,
        )
        .unwrap();
        let error = check(&metadata.packages).unwrap_err();
        assert!(error.to_string().contains("sepika-gui → sepika-solver"));
    }

    #[test]
    fn gui_test_support_is_dev_only_even_for_other_targets() {
        let mut metadata: Metadata = serde_json::from_str(
            r#"{
            "workspace_root": ".",
            "packages": [{"name":"sepika-gui","dependencies":[{
                "name":"sepika-app","rename":"api","kind":null,
                "features":["test-support"],"target":"cfg(windows)"
            }]}]
        }"#,
        )
        .unwrap();
        let error = check(&metadata.packages).unwrap_err();
        assert!(error.to_string().contains("sepika-app/test-support"));
        metadata.packages[0].dependencies[0].kind = Some("dev".to_owned());
        assert_eq!(check(&metadata.packages).unwrap(), 1);
    }

    #[test]
    fn separates_user_interface_and_storage_dependencies() {
        let external = |from: &str, to: &str, kind: Option<&str>| {
            check(&[Package {
                name: format!("sepika-{from}"),
                dependencies: vec![Dependency {
                    name: to.to_string(),
                    kind: kind.map(str::to_owned),
                    features: vec![],
                }],
            }])
        };
        assert!(external("app", "typst", None).is_err());
        assert!(external("pdf", "typst-pdf", None).is_ok());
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
                    features: vec![],
                }],
            },
            Package {
                name,
                dependencies: vec![],
            },
        ])
    }
}
