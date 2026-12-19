//! 利用者ごとの配置設定。プロジェクトの保存先には依存しない。

use serde::{de::DeserializeOwned, Serialize};
use std::path::{Path, PathBuf};

fn preference_path() -> Option<PathBuf> {
    std::env::var_os("LOCALAPPDATA")
        .or_else(|| std::env::var_os("XDG_CONFIG_HOME"))
        .map(|root| PathBuf::from(root).join("SEPIKA").join("workspace.msgpack"))
}

/// ファイルを読み取れない場合は未設定として扱い、形式の不一致だけをエラーとする。
pub fn load<T: DeserializeOwned>() -> Result<Option<T>, rmp_serde::decode::Error> {
    preference_path().as_deref().map_or(Ok(None), load_from)
}

fn load_from<T: DeserializeOwned>(path: &Path) -> Result<Option<T>, rmp_serde::decode::Error> {
    std::fs::read(path)
        .ok()
        .map(|bytes| rmp_serde::from_slice(&bytes))
        .transpose()
}

/// 直前の保存要求と内容が異なる場合だけ書き込む。保存先がなければ何もしない。
pub fn save<T: Serialize>(preferences: &T, previous: &mut Vec<u8>) -> std::io::Result<()> {
    if let Some(path) = preference_path() {
        save_to(&path, preferences, previous)?;
    }
    Ok(())
}

fn save_to<T: Serialize>(
    path: &Path,
    preferences: &T,
    previous: &mut Vec<u8>,
) -> std::io::Result<()> {
    let Ok(bytes) = rmp_serde::to_vec_named(preferences) else {
        return Ok(());
    };
    if bytes == *previous {
        return Ok(());
    }
    // 同じ設定で書き込みに失敗し続けてもフレームごとに通知しない。
    *previous = bytes;
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent)?;
    }
    std::fs::write(path, previous)
}

#[test]
fn reads_named_fields_and_only_writes_changed_settings() {
    #[derive(serde::Serialize, serde::Deserialize, Debug, PartialEq)]
    struct Settings {
        left_pinned: bool,
    }

    let path = crate::test_util::test_tmp().join("workspace.msgpack");
    let mut previous = Vec::new();
    let settings = Settings { left_pinned: true };
    save_to(&path, &settings, &mut previous).unwrap();
    let values: std::collections::BTreeMap<String, bool> = load_from(&path).unwrap().unwrap();
    assert!(values["left_pinned"]);
    std::fs::write(&path, [0xc1]).unwrap();
    save_to(&path, &settings, &mut previous).unwrap();
    assert!(load_from::<Settings>(&path).is_err());
    let changed = Settings { left_pinned: false };
    save_to(&path, &changed, &mut previous).unwrap();
    assert_eq!(load_from(&path).unwrap(), Some(changed));
    std::fs::remove_file(&path).unwrap();
    assert_eq!(load_from::<Settings>(&path).unwrap(), None);
}
