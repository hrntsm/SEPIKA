use crate::state::{Camera, Dock, Layout, State, View};
use serde::{Deserialize, Serialize};
use std::{
    fs,
    hash::{DefaultHasher, Hash, Hasher},
    path::PathBuf,
};

#[derive(Serialize, Deserialize)]
struct Workspace {
    layout: Layout,
    view: View,
    dock: Dock,
    nav: bool,
    inspect: bool,
    level: String,
    axis: String,
    cameras: [Camera; 3],
}
fn file(s: &State) -> Option<PathBuf> {
    let path = s.project.path.as_ref()?;
    let mut hash = DefaultHasher::new();
    path.canonicalize()
        .unwrap_or_else(|_| path.clone())
        .hash(&mut hash);
    Some(
        PathBuf::from(std::env::var_os("LOCALAPPDATA")?)
            .join("SEPIKA")
            .join("desktop")
            .join(format!("{:016x}.json", hash.finish())),
    )
}
pub fn save(s: &State) -> anyhow::Result<()> {
    let Some(path) = file(s) else { return Ok(()) };
    let workspace = Workspace::capture(s);
    fs::create_dir_all(path.parent().unwrap())?;
    fs::write(path, serde_json::to_vec(&workspace)?)?;
    Ok(())
}
pub fn restore(s: &mut State) {
    if let Some(path) = file(s)
        && let Ok(bytes) = fs::read(path)
        && let Ok(workspace) = serde_json::from_slice::<Workspace>(&bytes)
    {
        workspace.apply(s)
    }
}
impl Workspace {
    fn capture(s: &State) -> Self {
        Self {
            layout: s.layout,
            view: s.view,
            dock: s.dock,
            nav: s.nav,
            inspect: s.inspect,
            level: s.project.level(s.level).into(),
            axis: s.project.axis(s.axis).into(),
            cameras: s.cameras,
        }
    }
    fn apply(self, s: &mut State) {
        s.set_layout(self.layout);
        s.view = self.view;
        s.nav = self.nav;
        s.inspect = self.inspect;
        s.dock = self.dock;
        if let Some(i) = s
            .project
            .model()
            .stories
            .iter()
            .position(|v| v.name == self.level)
        {
            s.set_level(i)
        }
        if let Some(i) = s.project.axes.iter().position(|v| v.name == self.axis) {
            s.set_axis(i)
        }
        if self
            .cameras
            .iter()
            .all(|c| (-1.8..=2.8).contains(&c.zoom_log) && c.pan.iter().all(|d| d.abs() < 1e6))
        {
            s.cameras = self.cameras;
        }
    }
}
fn library_path() -> anyhow::Result<PathBuf> {
    Ok(PathBuf::from(
        std::env::var_os("LOCALAPPDATA")
            .ok_or_else(|| anyhow::anyhow!("ユーザー設定フォルダーが見つかりません"))?,
    )
    .join("SEPIKA")
    .join("desktop")
    .join("materials.json"))
}

pub fn user_materials() -> anyhow::Result<Vec<sepika_app::model::Material>> {
    match fs::read(library_path()?) {
        Ok(bytes) => Ok(serde_json::from_slice(&bytes)?),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(vec![]),
        Err(e) => Err(e.into()),
    }
}

pub fn save_user_material(
    v: &sepika_app::model::Material,
) -> anyhow::Result<Vec<sepika_app::model::Material>> {
    let path = library_path()?;
    let mut values = user_materials()?;
    anyhow::ensure!(
        !values.iter().any(|u| u.name == v.name),
        "同名のユーザー標準があります"
    );
    values.push(v.clone());
    fs::create_dir_all(path.parent().unwrap())?;
    let tmp = path.with_extension(format!("{}.tmp", std::process::id()));
    fs::write(&tmp, serde_json::to_vec_pretty(&values)?)?;
    fs::rename(tmp, path)?;
    Ok(values)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn 物件ごとの表示を復元して選択状態は持ち越さない() {
        let mut s = State::default();
        s.set_layout(Layout::Triple);
        s.set_axis(3);
        s.set_level(1);
        s.cameras[1].pan = [10., 30.];
        let saved = serde_json::to_vec(&Workspace::capture(&s)).unwrap();
        let mut t = State::default();
        t.load(crate::project::Project::example());
        serde_json::from_slice::<Workspace>(&saved)
            .unwrap()
            .apply(&mut t);
        assert_eq!((t.axis, t.level, t.layout), (3, 1, Layout::Triple));
        assert_eq!(t.cameras[1].pan, [10., 30.]);
        assert!(t.selection.is_empty());
    }
}
