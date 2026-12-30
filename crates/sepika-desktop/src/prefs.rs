use crate::state::{Camera, Dock, Layout, State, View};
use sepika_app::app::App;
use serde::{Deserialize, Serialize};

#[derive(Serialize, Deserialize)]
struct Workspace {
    #[serde(default)]
    cad: crate::cad::Settings,
    #[serde(default)]
    brace_marks: crate::editing::brace::Marks,
    layout: Layout,
    view: View,
    dock: Dock,
    nav: bool,
    inspect: bool,
    level: String,
    axis: String,
    cameras: [Camera; 3],
    #[serde(default)]
    styles: [crate::state::MemberStyle; 3],
}
pub fn save(s: &State) -> anyhow::Result<()> {
    if let Some(path) = &s.project.path {
        App::save_desktop_workspace(path, &Workspace::capture(s))?;
    }
    Ok(())
}
pub fn restore(s: &mut State) {
    if let Some(path) = &s.project.path
        && let Some(workspace) = App::load_desktop_workspace::<Workspace>(path)
    {
        workspace.apply(s)
    }
}
impl Workspace {
    fn capture(s: &State) -> Self {
        Self {
            cad: s.cad.clone(),
            brace_marks: s.brace_marks.clone(),
            layout: s.layout,
            view: s.view,
            dock: s.dock,
            nav: s.nav,
            inspect: s.inspect,
            level: s.project.level(s.level).into(),
            axis: s.project.axis(s.axis).into(),
            cameras: s.cameras,
            styles: s.styles,
        }
    }
    fn apply(self, s: &mut State) {
        s.styles = self.styles;
        s.cad = self.cad;
        s.brace_marks = self.brace_marks;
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
        s.cameras[1].perspective = true;
        s.styles[1] = crate::state::MemberStyle::Solid;
        crate::cad::command(&mut s, "plane 3p 10,20,30 10,21,30 10,20,31").unwrap();
        crate::cad::command(&mut s, "plane save A").unwrap();
        crate::cad::command(&mut s, "plane lock").unwrap();
        s.brace_marks = crate::editing::brace::Marks::parse("marks V K").unwrap();
        let saved = serde_json::to_vec(&Workspace::capture(&s)).unwrap();
        let mut t = State::default();
        t.load(crate::project::Project::example());
        serde_json::from_slice::<Workspace>(&saved)
            .unwrap()
            .apply(&mut t);
        assert_eq!((t.axis, t.level, t.layout), (3, 1, Layout::Triple));
        assert_eq!(t.cameras[1].pan, [10., 30.]);
        assert!(t.cameras[1].perspective);
        assert_eq!(t.styles, s.styles);
        assert!(t.selection.is_empty());
        assert!(t.brace_marks.matches(View::Plan, "K12"));
        assert!(t.brace_marks.matches(View::Elevation, "V1"));
        assert!(t.cad.restrict);
        assert_eq!(
            crate::cad::coordinate(&t, "uv 5,7", None).unwrap(),
            [10., 25., 37.]
        );
        crate::cad::command(&mut t, "plane auto").unwrap();
        crate::cad::command(&mut t, "plane use A").unwrap();
        assert_eq!(
            crate::cad::coordinate(&t, "uv 0,0", None).unwrap(),
            [10., 20., 30.]
        );
        t.load(crate::project::Project::example());
        assert_eq!(t.brace_marks.horizontal, "HBR");
        assert!(!t.cad.restrict && t.cad.saved.is_empty());
    }
}
