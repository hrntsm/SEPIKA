//! 利用者ごとの配置設定と材料ライブラリ。

use sepika_core::model::Material;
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

fn desktop_directory() -> std::io::Result<PathBuf> {
    std::env::var_os("LOCALAPPDATA")
        .map(|root| PathBuf::from(root).join("SEPIKA").join("desktop"))
        .ok_or_else(|| {
            std::io::Error::new(
                std::io::ErrorKind::NotFound,
                "ユーザー設定フォルダーが見つかりません",
            )
        })
}

fn desktop_file(project: &Path) -> std::io::Result<PathBuf> {
    use std::hash::{DefaultHasher, Hash, Hasher};
    let mut hash = DefaultHasher::new();
    project
        .canonicalize()
        .unwrap_or_else(|_| project.to_owned())
        .hash(&mut hash);
    Ok(desktop_directory()?.join(format!("{:016x}.json", hash.finish())))
}

fn read_json<T: DeserializeOwned>(path: &Path) -> std::io::Result<Option<T>> {
    match std::fs::read(path) {
        Ok(bytes) => Ok(Some(serde_json::from_slice(&bytes)?)),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(None),
        Err(e) => Err(e),
    }
}

fn write_json<T: Serialize>(path: &Path, value: &T) -> std::io::Result<()> {
    let dir = path
        .parent()
        .ok_or_else(|| std::io::Error::other("保存先がありません"))?;
    std::fs::create_dir_all(dir)?;
    let mut tmp = tempfile::NamedTempFile::new_in(dir)?;
    serde_json::to_writer_pretty(&mut tmp, value)?;
    tmp.persist(path)?;
    Ok(())
}

pub fn load_desktop<T: DeserializeOwned>(project: &Path) -> Option<T> {
    read_json(&desktop_file(project).ok()?).ok().flatten()
}

pub fn save_desktop<T: Serialize>(project: &Path, value: &T) -> std::io::Result<()> {
    write_json(&desktop_file(project)?, value)
}

/// 成功した読込・保存の順で物件のパスを返す。物件自体は読み込まない。
pub fn recent_projects() -> std::io::Result<Vec<PathBuf>> {
    Ok(read_json(&desktop_directory()?.join("recent.json"))?.unwrap_or_default())
}

pub fn remember_project(path: &Path) -> std::io::Result<()> {
    remember_in(&desktop_directory()?, std::path::absolute(path)?)
}

fn remember_in(dir: &Path, path: PathBuf) -> std::io::Result<()> {
    update_list(dir, "recent", |list| {
        add_recent(list, path);
        Ok(())
    })?;
    Ok(())
}

fn add_recent(list: &mut Vec<PathBuf>, path: PathBuf) {
    list.retain(|p| p != &path);
    list.insert(0, path);
    list.truncate(30);
}

#[test]
fn 複数の画面から更新した履歴に両方の物件が残る() {
    let dir = tempfile::tempdir().unwrap();
    let start = std::sync::Barrier::new(2);
    std::thread::scope(|scope| {
        for name in ["A.ovika", "B.ovika"] {
            let (path, barrier) = (dir.path(), &start);
            scope.spawn(move || {
                barrier.wait();
                remember_in(path, name.into()).unwrap();
            });
        }
    });
    let mut paths: Vec<PathBuf> = read_json(&dir.path().join("recent.json")).unwrap().unwrap();
    paths.sort();
    assert_eq!(paths, [PathBuf::from("A.ovika"), PathBuf::from("B.ovika")]);
}

#[test]
fn 同名の別物件を区別して直近三十件を重複なく並べる() {
    let mut list = Vec::new();
    for i in 0..32 {
        add_recent(&mut list, PathBuf::from(format!("{i}/事務所.ovika")));
    }
    add_recent(&mut list, PathBuf::from("6/事務所.ovika"));
    assert_eq!(list.len(), 30);
    assert_eq!(list[0], Path::new("6/事務所.ovika"));
    assert_eq!(list[1], Path::new("31/事務所.ovika"));
    assert_eq!(list[29], Path::new("2/事務所.ovika"));
    assert_eq!(
        list.iter()
            .filter(|&item| item == Path::new("6/事務所.ovika"))
            .count(),
        1
    );
}

pub fn user_materials() -> std::io::Result<Vec<Material>> {
    Ok(read_json(&desktop_directory()?.join("materials.json"))?.unwrap_or_default())
}

pub fn update_user_materials(
    edit: impl FnOnce(&mut Vec<Material>) -> std::io::Result<()>,
) -> std::io::Result<Vec<Material>> {
    update_materials_in(&desktop_directory()?, edit)
}

fn update_materials_in(
    dir: &Path,
    edit: impl FnOnce(&mut Vec<Material>) -> std::io::Result<()>,
) -> std::io::Result<Vec<Material>> {
    update_list(dir, "materials", edit)
}

fn update_list<T: Serialize + DeserializeOwned>(
    dir: &Path,
    name: &str,
    edit: impl FnOnce(&mut Vec<T>) -> std::io::Result<()>,
) -> std::io::Result<Vec<T>> {
    std::fs::create_dir_all(dir)?;
    // ファイルの置換をまたいで複数ウィンドウの読み直しと追記を直列化する。
    let lock = std::fs::File::options()
        .create(true)
        .truncate(false)
        .write(true)
        .open(dir.join(format!("{name}.lock")))?;
    lock.lock()?;
    let path = dir.join(format!("{name}.json"));
    let mut values = read_json(&path)?.unwrap_or_default();
    edit(&mut values)?;
    write_json(&path, &values)?;
    Ok(values)
}

#[test]
fn 複数の画面から材料を追記しても登録済みの内容と順序を保持する() {
    let dir = tempfile::tempdir().unwrap();
    for name in ["鋼材A", "鋼材B"] {
        update_materials_in(dir.path(), |items| {
            items.push(Material {
                id: sepika_core::ids::MaterialId(0),
                name: name.into(),
                category: sepika_core::model::MaterialCategory::Steel,
                young: 205_000.,
                poisson: 0.3,
                density: 7850.,
                shear: None,
                fc: None,
                fy: None,
                concrete_class: Default::default(),
                approved_rebar: Default::default(),
                strength_factor: None,
            });
            Ok(())
        })
        .unwrap();
    }
    let items: Vec<Material> = read_json(&dir.path().join("materials.json"))
        .unwrap()
        .unwrap();
    assert_eq!(
        items.iter().map(|m| m.name.as_str()).collect::<Vec<_>>(),
        ["鋼材A", "鋼材B"]
    );
}

#[test]
fn 材料一覧の読込失敗や登録の拒否では既存ファイルを置換しない() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("materials.json");
    let list = update_materials_in(dir.path(), |_| Ok(())).unwrap();
    assert!(list.is_empty());
    std::fs::write(&path, b"[ ]").unwrap();
    assert!(update_materials_in(dir.path(), |_| Err(std::io::Error::other("登録拒否"))).is_err());
    assert_eq!(std::fs::read(&path).unwrap(), b"[ ]");
    std::fs::write(&path, b"{").unwrap();
    assert!(update_materials_in(dir.path(), |_| panic!("不正な一覧を変更した")).is_err());
    assert_eq!(std::fs::read(&path).unwrap(), b"{");
}
