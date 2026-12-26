use std::fs::{read_to_string, File};
use std::process::{Command, Stdio};

#[test]
fn check_docs_uses_the_runtime_worktree_root() {
    let root =
        std::env::temp_dir().join(format!("sepika_xtask_runtime_root_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&root);
    std::fs::create_dir_all(&root).unwrap();
    std::fs::write(
        root.join("Cargo.toml"),
        "[package]\nname = \"runtime-root-probe\"\nversion = \"0.0.0\"\nedition = \"2021\"\n",
    )
    .unwrap();
    std::fs::create_dir_all(root.join("src")).unwrap();
    std::fs::write(root.join("src/lib.rs"), "").unwrap();
    let stderr = File::create(root.join("stderr.txt")).unwrap();

    let status = Command::new(env!("CARGO_BIN_EXE_xtask"))
        .arg("check-docs")
        .current_dir(&root)
        .stderr(Stdio::from(stderr))
        .status()
        .unwrap();

    assert!(!status.success());
    let message = read_to_string(root.join("stderr.txt")).unwrap();
    assert!(message.contains("docs"), "{message}");
    assert!(message.contains(&root.display().to_string()), "{message}");

    std::fs::remove_dir_all(&root).unwrap();
}

#[test]
fn check_docs_accepts_a_workspace_subdirectory() {
    let output_root = std::env::temp_dir().join(format!(
        "sepika_xtask_runtime_subdir_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&output_root);
    std::fs::create_dir_all(&output_root).unwrap();
    let stderr = File::create(output_root.join("stderr.txt")).unwrap();
    let workspace_root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap();

    let status = Command::new(env!("CARGO_BIN_EXE_xtask"))
        .arg("check-docs")
        .current_dir(workspace_root.join("xtask"))
        .stderr(Stdio::from(stderr))
        .status()
        .unwrap();

    assert!(status.success());
    std::fs::remove_dir_all(&output_root).unwrap();
}
