use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

use anyhow::Context;

pub fn run(output: Option<PathBuf>) -> anyhow::Result<()> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("..");
    let source = root.join("docs");
    let output = match output {
        Some(path) => std::env::current_dir()?.join(path),
        None => root.join("book"),
    };

    for book in ["guide", "theory", "design"] {
        let status = Command::new("mdbook")
            .arg("build")
            .arg(source.join(book))
            .arg("--dest-dir")
            .arg(output.join(book))
            .status()
            .with_context(|| format!("mdBook を起動できません ({book})"))?;
        anyhow::ensure!(status.success(), "mdBook のビルドに失敗しました ({book})");
    }

    for asset in ["index.html", "landing.css"] {
        let destination = output.join(asset);
        fs::copy(source.join(asset), &destination)
            .with_context(|| format!("{} を配置できません", destination.display()))?;
    }
    Ok(())
}
