use super::*;
use crate::cad::{self, Mode};
use crate::project::Coord;
mod drawing;
mod geometry;
mod sections_panel;
use crate::editing::layout;
use crate::editing::sections;
mod transform;
use crate::editing::attributes::{self, Fields, Property};
use crate::editing::{self, Draft, RegionId, Snap, Tool};
use crate::editing::{connections, foundation, loads, weights};
mod column_base_panel;
mod floor_panel;
mod frame_panel;
mod levels_panel;
use crate::editing::frame as frame_edit;
mod materials_panel;
use crate::editing::column_base;
use crate::editing::levels;
use crate::editing::materials;
mod foundation_panel;
mod weights_panel;
use anyhow::{Result, anyhow, bail, ensure};
use sepika_app::model::{FixedSlabReinforcement, FrameConnection, SlabBars, SlabSpanBasis};
use sepika_app::{
    edit::SnapPoint,
    ids::{NodeId, SectionId},
    model::FrameSectionUse,
};

#[derive(Clone, Copy, PartialEq)]
pub(super) enum Command {
    Geometry(layout::Pick),
    Library(sections::Pick),
    KeepEnd(usize, Option<bool>),
    Cad(&'static str),
    SnapMode(Mode),
    CopyLoads(bool),
    ArrayCount(usize, i32),
    Reselect,
    PickPlane,
    BackPoint,
    Revise,
    PickFace(&'static str),
    Recall(usize),
    Begin(Tool),
    CopyMode(usize, usize),
    CopyTo(usize),
    CopyScoped(bool),
    CopyShared(usize),
    CopyLink(usize),
    CopyPlacement(bool),
    LocateCopy(usize),
    Grid(editing::batch::Pick),
    Load(loads::Pick),
    Weight(weights::Pick),
    Foundation(foundation::Pick),
    ColumnBase(column_base::Pick),
    Levels(levels::Pick),
    FramePick(frame_edit::Pick),
    Materials(materials::Pick),
    SharedResize,
    ProfileEnd(usize),
    SpliceSpec(usize),
    EdgeRow(usize),
    EdgeWhole,
    EdgeVertex(usize),
    EdgeDelete(usize),
    NewEdge(usize),
    OpeningMark(usize, usize),
    SpliceOrigin(&'static str),
    ProfileField(usize),
    RemoveSetting,
    RetrySave,
    Save(bool),
    History(bool),
    Section(Option<SectionId>),
    FloorSpan(SlabSpanBasis),
    FloorPreset(SlabBars),
    Choice(usize),
    Direction(bool),
    BeamMode(usize),
    BeamDir(usize),
    BeamLevel(usize),
    Sample,
    PostMode(bool),
    PostPreset([bool; 6]),
    Continuous,
    Target(usize),
    Apply,
    Cancel,
    Proceed,
    Clear,
    Toggle(usize),
    Check(usize),
    RepairRow(usize),
}
pub(super) const FRAME_DEFAULT: &str = "6000,9000,6000 / 6000,6000 / 3600,3600,3600";
pub(super) enum Guard {
    Close,
    Open,
    New(Box<Project>),
    #[cfg(windows)]
    Overwrite(PathBuf),
    #[cfg(windows)]
    Recover(sepika_app::app::Recovery),
}

#[derive(Default)]
pub(super) struct Editor {
    pub tool: Option<Tool>,
    loads: loads::Form,
    weights: weights::Form,
    foundation: foundation::Form,
    column_base: column_base::Form,
    levels: levels::Form,
    frame: frame_edit::Form,
    materials: materials::Form,
    pub guard: Option<Guard>,
    section: Option<SectionId>,
    first: Option<Snap>,
    binding: Option<connections::Binding>,
    second_start: Option<editing::brace::End>,
    first_brace: Option<sepika_app::ids::ElemId>,
    end: Option<Snap>,
    pub hover: Option<Snap>,
    pub hover_mode: Option<Mode>,
    transform: editing::transform::Form,
    geometry: layout::Form,
    library: Option<sections::Form>,
    suspended: Option<(Box<Editor>, String)>,
    keep_end: [Option<bool>; 2],
    pub handle_drag: Option<(View, [f32; 2])>,
    plane_points: Option<Vec<Coord>>,
    pub face_side: Option<&'static str>,
    source: Option<View>,
    areas: Vec<RegionId>,
    mode: usize,
    continuous: bool,
    y_direction: bool,
    frame_post: bool,
    floors: editing::floors::Form,
    targets: [bool; 4],
    target: usize,
    pub(super) draft: Draft,
    pub(super) transfer: editing::batch::Transfer,
    pub(super) sheet: editing::batch::Sheet,
    pub(super) profile_preview: Option<editing::profile::Preview>,
    profile_field: Option<(usize, bool)>,
    edge_row: Option<usize>,
    edge_vertex: Option<usize>,
    edge_whole: bool,
    pub(super) repairs: Vec<connections::Repair>,
    fields: Fields,
}
impl Editor {
    pub(super) fn numeric_input(&self) -> bool {
        use editing::batch::Page;
        match self.tool {
            Some(Tool::Resize | Tool::Profile | Tool::Frame(_)) => true,
            Some(Tool::Sections) => self
                .library
                .as_ref()
                .is_some_and(|form| matches!(form.focus, sections::Field::Value(_))),
            Some(Tool::Grid) => match self.sheet.page {
                Page::Nodes
                | Page::Factors
                | Page::Ends
                | Page::Point
                | Page::Distributed
                | Page::Nodal => true,
                Page::Properties => self.sheet.grid.rect().c0 > 0,
                _ => false,
            },
            _ => false,
        }
    }

    fn edge_fields(&mut self, form: editing::edge::Form) -> String {
        self.edge_row = form.row;
        self.edge_whole = false;
        self.edge_vertex = None;
        self.mode = form.mode;
        self.target = form.continuity;
        self.targets[0] = form.replace;
        self.y_direction = form.left;
        self.section = form.section;
        form.input
    }
    pub(super) fn backspace(&mut self, command: &mut String) {
        self.input_changed();
        if !self.edit_field(command, "") {
            command.pop();
        }
    }

    pub(super) fn edit_field(&mut self, command: &mut String, key: &str) -> bool {
        if let Some(f) = &mut self.library {
            if std::mem::take(&mut f.replace) && !key.is_empty() {
                command.clear();
            }
            return false;
        }
        let Some((index, replace)) = self.profile_field else {
            return false;
        };
        let last = if self.target == 3 { 3 } else { 2 };
        if key.trim().is_empty() && !key.is_empty() {
            self.profile_field = Some(((index + 1) % (last + 1), true));
            return true;
        }
        let mut values: Vec<_> = command.split_whitespace().map(str::to_owned).collect();
        if values.len() <= index {
            values.resize(index + 1, "…".into())
        }
        let field = &mut values[index];
        if replace || field == "…" {
            field.clear()
        }
        if key.is_empty() {
            field.pop();
        } else {
            field.push_str(key)
        }
        if field.is_empty() && index != last {
            field.push('…')
        }
        *command = values.join(" ").trim_end().to_owned();
        self.profile_field = Some((index, false));
        true
    }
    pub(super) fn reset_draft(&mut self) {
        self.geometry.failure.clear();
        if let Some(f) = &mut self.library {
            f.preview = None;
        }
        self.transform.clear_points();
        self.handle_drag = None;
        self.transfer.details.clear();
        self.transfer.highlighted = None;
        self.sheet.changes.clear();
        self.profile_preview = None;
        self.first = None;
        self.binding = None;
        self.second_start = None;
        self.end = None;
        self.hover = None;
        self.hover_mode = None;
        self.plane_points = None;
        self.face_side = None;
        self.source = None;
        self.areas.clear();
        self.draft = Draft::default();
    }
    pub(super) fn input_changed(&mut self) {
        self.geometry.failure.clear();
        if self.frame.choice == Some(frame_edit::Pick::Reset) {
            self.frame.choice = None;
        }
        self.loads.delete = false;
        self.repairs.clear();
        if !self.draft.ops.is_empty() && self.tool != Some(Tool::Transform(Transform::Copy)) {
            self.reset_draft()
        }
    }
    fn load_profile(&mut self, s: &State, mode: usize) -> Result<String> {
        let (input, face, alignment) = editing::profile::fields(s, mode)?;
        self.profile_field = None;
        self.mode = mode;
        self.targets[0] = face;
        self.target = alignment;
        Ok(input)
    }
    pub(super) fn in_progress(&self) -> bool {
        self.first.is_some()
            || self.plane_points.is_some()
            || self.face_side.is_some()
            || !self.draft.ops.is_empty()
    }
    pub(super) fn selection_changed(&mut self, s: &State) {
        if self.tool == Some(Tool::Geometry) {
            self.reset_draft();
        }
        if matches!(self.tool, Some(Tool::Transform(_))) {
            self.reset_draft();
            self.transform = Default::default();
        }
        if self.tool == Some(Tool::Copy) && self.transfer.scoped {
            self.reset_draft();
        }
        if matches!(
            self.tool,
            Some(
                Tool::Assign
                    | Tool::GirderRun
                    | Tool::Ends
                    | Tool::Offset
                    | Tool::Delete
                    | Tool::Resize
                    | Tool::Duplicate
            )
        ) {
            self.reset_draft();
            if self.tool == Some(Tool::Resize) {
                self.mode = usize::from(editing::story_resize_member(s).is_some());
            }
            self.section = if self.tool == Some(Tool::Assign) {
                s.selected.and_then(|i| s.project.members[i].sections[1])
            } else {
                None
            };
        }
    }
    pub(super) fn set_section_for_story(&mut self, s: &State) {
        if !self.drawing() {
            return;
        }
        if let Some(usage) = self.usage(s) {
            let floor = s.project.level(s.level);
            self.section = s
                .project
                .model()
                .sections
                .iter()
                .filter(|sec| sec.frame_use == Some(usage))
                .filter(|sec| sec.floor.as_deref().is_none_or(|name| name == floor))
                .min_by_key(|sec| {
                    (
                        self.tool == Some(Tool::Brace) && !s.brace_marks.matches(s.view, &sec.name),
                        sec.floor.is_none(),
                    )
                })
                .map(|s| s.id)
        }
    }
    fn usage(&self, s: &State) -> Option<FrameSectionUse> {
        let t = self.tool?;
        if t == Tool::Post && self.frame_post {
            return Some(FrameSectionUse::Column);
        }
        if matches!(t, Tool::Assign | Tool::Ends) {
            editing::member_usage(&s.project, &s.project.members[s.selected?])
        } else {
            t.usage()
        }
    }
    pub(super) fn drawing(&self) -> bool {
        if self.tool == Some(Tool::Geometry) {
            return true;
        }
        if matches!(self.tool, Some(Tool::Transform(_))) {
            return self.transform.ready;
        }
        self.tool.is_some_and(|t| {
            t.line()
                || t == Tool::Edge && self.edge_vertex.is_some()
                || t.area()
                || t == Tool::Loads(loads::Kind::Nodal)
                || t == Tool::Levels && self.levels.field.picking()
                || t == Tool::Foundation && self.foundation.picking()
                || matches!(t, Tool::Weight(_)) && self.weights.picking()
        })
    }
    pub(super) fn overlay(&self, s: &State, view: View, sheet: &mut Sheet) {
        if self.tool == Some(Tool::Geometry) {
            self.geometry_overlay(s, sheet);
        }
        let Some(t) = self.tool else { return };
        if t == Tool::Copy
            && view == View::Plan
            && self.transfer.revision == editing::batch::revision(s)
        {
            for (i, detail) in self.transfer.details.iter().enumerate() {
                if detail.story.index() != sheet.key.level || detail.points_mm.is_empty() {
                    continue;
                }
                let active = self.transfer.highlighted == Some(i);
                let color = if active { ORANGE } else { 0x008171 };
                sheet.trace(&detail.points_mm, color, if active { 5. } else { 2.5 });
                sheet.marker(detail.points_mm[0], if active { 10. } else { 5. }, color);
            }
        }
        if t == Tool::Loads(loads::Kind::Member)
            && let Ok(e) = loads::primary(s)
            && let Ok([a, b]) = s.project.model().member_load_ends_mm(e.id)
        {
            for (pt, name) in [(a, "i"), (b, "j")] {
                sheet.note(sheet.map(pt), name, false, None);
            }
            let length_mm = sepika_app::geometry::vec3::dist(a, b);
            if length_mm > 0. {
                let at = |x: f64| std::array::from_fn(|j| a[j] + (b[j] - a[j]) * x / length_mm);
                let c = &s.project.model().load_cases[self.loads.case];
                for (index, l) in c.manual_member().filter(|(_, l)| l.elem == e.id) {
                    let color = if Some(index) == self.loads.row {
                        ORANGE
                    } else {
                        0x207594
                    };
                    match l.kind {
                        sepika_app::model::MemberLoadKind::Point { a, .. } => {
                            sheet.marker(at(a), 11., color)
                        }
                        sepika_app::model::MemberLoadKind::Distributed { a, b, .. } => {
                            sheet.trace(&[at(a), at(b)], color, 3.);
                            sheet.marker(at(a), 7., color);
                            sheet.marker(at(b), 7., color);
                        }
                    }
                }
            }
        }
        if t == Tool::Levels
            && self.levels.field.picking()
            && let Some(story) = s.project.model().stories.get(self.levels.index)
        {
            let model = s.project.model();
            let groups = levels::groups(model, story.id);
            let mut owners: std::collections::HashMap<_, _> = model
                .floor_nodes(story.id)
                .into_iter()
                .map(|n| (n, None))
                .collect();
            for (i, g) in groups.iter().enumerate() {
                for n in &g.nodes {
                    if let Some(owner) = owners.get_mut(n) {
                        *owner = Some(i);
                    }
                }
            }
            for i in 0..sheet.sites.len() {
                let a = sheet.sites[i];
                let SnapPoint::Node(n) = a.point else {
                    continue;
                };
                let Some(owner) = owners.get(&n) else {
                    continue;
                };
                let selected = self.levels.nodes.contains(&n);
                let color = match owner {
                    _ if selected => ORANGE,
                    None => 0x949a9d,
                    Some(k) if *k == self.levels.group => 0x238e87,
                    _ => 0x6685b5,
                };
                sheet.marker(a.mm, if selected { 14. } else { 8. }, color);
                if owners.len() <= 32 || selected {
                    let [x, y] = sheet.map(a.mm);
                    let group = owner.map_or_else(|| "解除".into(), |k| format!("D{}", k + 1));
                    sheet.note([x + 9., y - 12.], format!("{group} N{}", n.0), false, None);
                }
            }
        }
        if t == Tool::Loads(loads::Kind::Nodal)
            || t == Tool::Foundation && self.foundation.picking()
            || matches!(t, Tool::Weight(_)) && self.weights.picking()
        {
            let chosen = if matches!(t, Tool::Weight(_)) {
                self.weights.node
            } else {
                self.loads.node
            };
            for i in 0..sheet.sites.len() {
                let a = sheet.sites[i];
                if let SnapPoint::Node(n) = a.point {
                    let selected = if t == Tool::Foundation {
                        self.foundation.nodes.contains(&n)
                    } else {
                        chosen == Some(n)
                    };
                    if selected {
                        sheet.marker(a.mm, 14., ORANGE)
                    } else {
                        sheet.marker(a.mm, 6., 0x5393ad)
                    }
                }
            }
        }
        if t.line() && self.drawing() {
            sheet.guides_for_input(s);
            if let Some(points) = &self.plane_points {
                for &q in points {
                    sheet.marker(q, 9., ORANGE)
                }
                if let Some(q) = self.hover
                    && let Some(&o) = points.first()
                {
                    sheet.trace(&[o, q.mm], ORANGE, 1.5)
                }
            }
            if let Some(a) = self.first {
                sheet.marker(a.mm, 10., ORANGE);
                if let Some((q, _)) = &self.second_start {
                    sheet.marker(q.mm, 10., ORANGE);
                    if let Some(b) = self.hover
                        && self.end.is_none()
                    {
                        sheet.trace(&[q.mm, b.mm], 0x3381ca, 2.);
                    }
                }
                if let Some(b) = self.hover
                    && self.end.is_none()
                {
                    sheet.trace(&[a.mm, b.mm], 0x3381ca, 2.);
                    if let Tool::Transform(kind) = t
                        && let Ok(motion) = editing::transform::Motion::new(
                            s,
                            kind,
                            self.source.unwrap_or(s.view),
                            a.mm,
                            b.mm,
                        )
                    {
                        for &i in &s.selection {
                            if let [p, q] = s.project.members[i].reference[..] {
                                sheet.trace(
                                    &[motion.point(p, 0), motion.point(q, 1)],
                                    0x3381ca,
                                    2.,
                                );
                            }
                        }
                    }
                }
            }
            if let Some(a) = self.hover {
                sheet.marker(a.mm, 9., 0x178bdd)
            }
        }
        if t.area()
            && ((matches!(t, Tool::Beam | Tool::Slab) && view == View::Plan)
                || (matches!(t, Tool::Wall | Tool::Post) && view == View::Elevation))
        {
            for r in editing::regions(s, view) {
                sheet.trace(
                    &r.points,
                    if r.state == "版なし" {
                        0xba8049
                    } else {
                        0x5ba898
                    },
                    1.5,
                );
                if !r.points.is_empty() {
                    let mid = std::array::from_fn(|k| {
                        r.points.iter().map(|q| q[k]).sum::<f64>() / r.points.len() as f64
                    });
                    let [x, y] = sheet.map(mid);
                    let polygon = r.points.iter().map(|&q| sheet.map(q)).collect::<Vec<_>>();
                    if matches!(t, Tool::Slab | Tool::Wall)
                        && let Some(pos) =
                            [[x, y], [x, y - 24.], [x, y + 24.]]
                                .into_iter()
                                .find(|&pos| {
                                    sheet.rect.contains(pos)
                                        && crate::pick::polygon_contains(&polygon, pos)
                                        && !sheet.notes.iter().any(|n| {
                                            (pos[0] - n.point[0]).abs() < 42.
                                                && (pos[1] - n.point[1]).abs() < 20.
                                        })
                                })
                    {
                        let name = if self.areas.contains(&r.id) {
                            "選択中"
                        } else {
                            r.state
                        };
                        sheet.note(pos, name, false, None);
                    } else {
                        sheet.marker(
                            mid,
                            6.,
                            if r.state == "割当済" {
                                0x265d50
                            } else {
                                0x5e8acf
                            },
                        );
                    }
                }
            }
        }
        if t == Tool::Repair {
            for r in &self.repairs {
                if view == View::Orbit
                    || s.project
                        .members
                        .iter()
                        .any(|m| m.element == Some(r.end.source.index()) && s.visible(m, view))
                {
                    sheet.marker(r.end.new_mm, 10., if r.checked { ORANGE } else { 0x207594 });
                }
            }
        }
        if self.source.is_none_or(|v| v == view) || view == View::Orbit {
            for l in &self.draft.lines {
                if let [pt] = l[..] {
                    sheet.marker(pt, 14., ORANGE)
                } else {
                    sheet.trace(l, 0xe0641e, 4.5);
                }
            }
        }
    }
}

impl Shell {
    pub(super) fn note_build(&mut self, result: Result<String>, cx: &mut Context<Self>) {
        let msg = match result {
            Ok(v) => v,
            Err(e) => {
                self.state.dock = Dock::Command;
                format!("Error　{e}")
            }
        };
        if !msg.is_empty() {
            self.log(msg)
        }
        self.dirty = true;
        cx.notify()
    }
    pub(super) fn ask(&mut self, guard: Guard, cx: &mut Context<Self>) {
        self.editor.guard = Some(guard);
        self.state.expanded = false;
        self.state.inspect = true;
        self.dirty = true;
        cx.notify();
    }
    pub(super) fn refresh_after_edit(&mut self, keys: &[String]) {
        #[cfg(target_arch = "wasm32")]
        {
            self.mobile.dismiss_candidates();
            self.mobile.invalidate_results();
        }
        let s = &mut self.state;
        s.set_level(
            s.level
                .min(s.project.model().stories.len().saturating_sub(1)),
        );
        s.set_axis(s.axis);
        let ids = s
            .project
            .members
            .iter()
            .enumerate()
            .filter_map(|(i, m)| keys.contains(&m.key).then_some(i))
            .collect::<Vec<_>>();
        s.select(ids, Selection::Replace);
        s.hover = None;
        if let Some(i) = s.selected {
            self.table_scroll
                .scroll_to_item(i, gpui::ScrollStrategy::Center)
        }
        s.commit_pick();
        self.sheets.clear();
        self.command.clear();
        self.picking = None;
    }
    pub(super) fn build_action(
        &mut self,
        action: Command,
        cx: &mut Context<Self>,
    ) -> Result<String> {
        use Command::*;
        ensure!(!self.loading, "ファイル操作中です");
        if matches!(
            action,
            CopyShared(_) | CopyTo(_) | CopyMode(..) | CopyPlacement(_) | CopyScoped(_)
        ) {
            self.editor.transfer.expected_target = None;
        }
        match action {
            Library(pick) if self.editor.guard.is_none() => return self.section_action(pick),
            Library(_) => bail!("確認中の操作を完了してください"),
            Cancel if self.editor.guard.is_none() && self.editor.library.is_some() => {
                return self.section_action(sections::Pick::Back);
            }
            Clear if self.editor.library.is_some() => {
                self.editor.reset_draft();
                self.command.clear();
                return Ok("入力欄を消去しました".into());
            }
            Geometry(pick) => {
                self.editor.reset_draft();
                self.editor
                    .geometry
                    .pick(&self.state, pick, &mut self.command)?;
                return Ok("対象と条件を指定して Enter でプレビュー".into());
            }
            KeepEnd(i, keep) => {
                self.editor.keep_end[i] = keep;
                self.editor.reset_draft();
                return Ok("新設端の位置保持方法を変更しました。始点から指定してください".into());
            }
            CopyLoads(copy) => {
                self.editor.transform.loads = Some(copy);
                self.editor.transform.clear_points();
                self.editor.draft = Draft::default();
                self.editor.end = None;
                return Ok("複写する荷重の設定を変更しました".into());
            }
            ArrayCount(axis, step) => {
                let mut n = self.editor.transform.counts();
                n[axis] = (n[axis] as i32 + step).clamp(1, 1000) as usize;
                self.editor.transform.counts = Some(n);
                self.editor.transform.clear_points();
                self.editor.draft = Draft::default();
                self.editor.end = None;
                return Ok(format!("配列　{} × {}（元を含む）", n[0], n[1]));
            }
            Reselect => {
                self.editor.reset_draft();
                self.editor.transform = Default::default();
                self.command.clear();
                return Ok("部材を選択し、Enter で対象を決めてください".into());
            }
            Cad(text) => return self.cad_command(text),
            SnapMode(mode) => {
                self.editor.hover = None;
                self.editor.hover_mode = None;
                self.state.cad.mode = mode;
                return Ok(format!("スナップ　{}", mode.label()));
            }
            Recall(i) => {
                let name = self
                    .state
                    .cad
                    .saved
                    .keys()
                    .nth(i)
                    .ok_or_else(|| anyhow!("未登録の平面です"))?;
                return self.cad_command(&format!("plane use {name}"));
            }
            PickPlane => {
                ensure!(
                    !self.editor.in_progress(),
                    "入力点を解除してから作業平面を定義してください"
                );
                self.editor.plane_points = Some(vec![]);
                return Ok("作業平面の原点を指定してください".into());
            }
            PickFace(side) => {
                ensure!(
                    self.editor.first.is_none()
                        && self.editor.plane_points.is_none()
                        && self.editor.draft.ops.is_empty(),
                    "入力点を解除してから部材を選択してください"
                );
                self.editor.face_side = Some(side);
                self.editor.hover = None;
                return Ok(format!(
                    "作業平面の基準にする線材を指定してください（局所 {side} 側）"
                ));
            }
            Proceed => match self.editor.guard.take() {
                Some(Guard::Open) => {
                    self.choose_file(cx);
                    return Ok(String::new());
                }
                Some(Guard::New(p)) => {
                    self.install_project(*p, ProjectOrigin::New);
                    return Ok("新規物件を作成しました".into());
                }
                #[cfg(windows)]
                Some(Guard::Overwrite(p)) => return self.persist(p),
                #[cfg(windows)]
                Some(Guard::Recover(copy)) => {
                    let project = Project::recovered(&copy)?;
                    self.install_project(project, ProjectOrigin::Opened);
                    self.recovery = Some(copy);
                    return Ok("復元しました。正式な保存先を指定して保存してください".into());
                }
                _ => return Ok(String::new()),
            },
            Cancel => {
                if self.editor.guard.take().is_none() {
                    self.editor = Editor::default();
                    self.command.clear();
                }
                return Ok("取消".into());
            }
            _ if self.editor.guard.is_some() => bail!("確認中の操作を完了してください"),
            RetrySave => {
                self.autosave.retry();
                cx.notify();
                return Ok(String::new());
            }
            Save(as_new) => {
                ensure!(
                    !self.editor.in_progress(),
                    "プレビューを確定または取消してから保存してください"
                );
                return self.request_save(as_new, cx);
            }
            History(redo) => {
                self.state.project.history(redo)?;
                self.editor = Editor::default();
                self.refresh_after_edit(&[]);
                return Ok(if redo {
                    "やり直しました"
                } else {
                    "元に戻しました"
                }
                .into());
            }
            ProfileEnd(mode) => {
                if self
                    .state
                    .selected
                    .is_some_and(|i| self.state.project.members[i].kind == "大梁")
                {
                    self.build_action(Begin(Tool::Profile), cx)?;
                    self.command = self.editor.load_profile(&self.state, mode)?;
                    return Ok("端部断面長とハンチ長を入力してください".into());
                }
                self.build_action(Begin(Tool::Ends), cx)?;
                self.editor.mode = mode;
                return Ok("割当断面を選んでください".into());
            }
            SpliceOrigin(prefix) => {
                if self.command == "clear" {
                    self.command.clear();
                }
                if !self.command.is_empty() && !self.command.ends_with(' ') {
                    self.command.push(' ');
                }
                self.command.push_str(prefix);
            }
            SpliceSpec(pos) => {
                self.build_action(Begin(Tool::Splice), cx)?;
                self.build_action(Choice(pos + 1), cx)?;
                return Ok("継手仕様を入力してください".into());
            }
            OpeningMark(row, index) => {
                let mark = &self.state.project.model().wall_layouts[row].openings[index].mark;
                self.command = format!("{mark} ");
            }
            NewEdge(mode) => {
                self.build_action(Begin(Tool::Edge), cx)?;
                if self.editor.edge_row.is_none() {
                    self.editor.mode = mode;
                }
            }
            EdgeVertex(i) => {
                self.editor.edge_vertex = if self.editor.edge_vertex == Some(i) {
                    None
                } else {
                    Some(i)
                };
            }
            EdgeDelete(i) => {
                self.command = editing::edge::change_vertex(
                    &self.state,
                    self.editor.edge_row,
                    &self.command,
                    self.editor.y_direction,
                    i,
                    None,
                )?;
                self.editor.edge_vertex = None;
            }
            EdgeWhole => {
                let e = &mut self.editor;
                e.edge_vertex = None;
                e.edge_whole = !e.edge_whole;
                if let Some(i) = e.edge_row {
                    if e.edge_whole {
                        self.command = format!(
                            "* {}",
                            self.command
                                .split_whitespace()
                                .skip(1)
                                .collect::<Vec<_>>()
                                .join(" ")
                        )
                    } else {
                        self.command = e.edge_fields(editing::edge::fields(&self.state, Some(i))?)
                    }
                }
            }
            EdgeRow(i) => {
                self.command = self
                    .editor
                    .edge_fields(editing::edge::fields(&self.state, Some(i))?);
            }
            ProfileField(index) => {
                if self.command == "clear" {
                    self.command.clear()
                }
                self.editor.profile_field = Some((index, true));
            }
            RemoveSetting => {
                self.editor.profile_field = None;
                self.command = "clear".into();
            }
            SharedResize => {
                self.build_action(Begin(Tool::Resize), cx)?;
                self.editor.mode = 0;
                return Ok("共有先すべての寸法を変更します。対象を確認してください".into());
            }
            FramePick(pick) => {
                self.editor.reset_draft();
                self.command = self.editor.frame.pick(&self.state, pick)?;
                self.editor.tool = Some(Tool::Frame(self.editor.frame.page));
            }
            Materials(pick) => {
                self.editor.reset_draft();
                self.command.clear();
                return self.editor.materials.pick(self.state.project.model(), pick);
            }
            Levels(pick) => {
                if let Some(input) = self.editor.levels.pick(self.state.project.model(), pick)? {
                    self.command = input
                }
                if let levels::Pick::Story(i) = pick {
                    self.state.set_level(i);
                    self.sheets.clear();
                }
            }
            ColumnBase(pick) => {
                self.command = self.editor.column_base.pick(
                    self.state.project.model(),
                    pick,
                    &self.command,
                )?;
            }
            Foundation(pick) => {
                if let Some(input) = self.editor.foundation.pick(&self.state, pick)? {
                    self.command = input;
                }
            }
            Weight(pick) => {
                if let Some(input) = self.editor.weights.pick(&self.state, pick)? {
                    self.command = input;
                }
            }
            Load(pick) => {
                let Some(Tool::Loads(k)) = self.editor.tool else {
                    bail!("荷重を選んでください")
                };
                if let Some(input) = self.editor.loads.pick(&self.state, k, pick)? {
                    self.command = input;
                }
            }
            Grid(pick) => return self.grid_pick(pick, cx),
            CopyMode(k, i) => self.editor.transfer.modes[k] = editing::batch::MODES[i],
            CopyTo(i) => {
                self.editor.transfer.focus = i;
                if !self.editor.transfer.to.insert(i) {
                    self.editor.transfer.to.remove(&i);
                }
            }
            CopyPlacement(enabled) => self.editor.transfer.placement = enabled,
            CopyScoped(scoped) => self.editor.transfer.scoped = scoped,
            CopyShared(i) => self.editor.transfer.shared = i,
            CopyLink(i) => {
                self.editor.reset_draft();
                self.editor.transfer.pick_link(&mut self.state, i)?;
                self.sheets.clear();
                return Ok(
                    "対象の部材・階・項目だけを選択しました。Enter で変更を確認してください".into(),
                );
            }
            LocateCopy(i) => {
                ensure!(
                    self.editor.transfer.revision == editing::batch::revision(&self.state),
                    "モデルが変わりました。見込みを更新してください"
                );
                self.editor.transfer.highlighted = Some(i);
                let detail = self
                    .editor
                    .transfer
                    .details
                    .get(i)
                    .ok_or_else(|| anyhow!("見込みを更新してください"))?;
                self.editor.transfer.focus = detail.story.index();
                if let Some(id) = detail.elem
                    && let Some(j) = self
                        .state
                        .project
                        .members
                        .iter()
                        .position(|m| m.element == Some(id.index()))
                {
                    if !self.editor.transfer.scoped {
                        self.state.select([j], Selection::Replace);
                    }
                    self.state.locate(j);
                }
                if let Some(sh) = self.sheets.last() {
                    let points = detail
                        .elem
                        .and_then(|id| self.state.project.model().element(id))
                        .map_or_else(
                            || detail.points_mm.clone(),
                            |e| {
                                e.nodes
                                    .iter()
                                    .map(|n| self.state.project.model().nodes[n.index()].coord)
                                    .collect()
                            },
                        );
                    crate::scene::focus_points(&mut self.state, View::Plan, sh.rect, &points);
                }
                self.sheets.clear();
                return Ok(format!(
                    "{}　{} → {}　{}",
                    detail.item, detail.before, detail.after, detail.reason
                ));
            }
            Begin(t) => {
                let compact = self.compact();
                if self.state.layer == Layer::Prepared {
                    self.state.layer = Layer::Input;
                }
                self.state.stage = usize::from(matches!(t, Tool::Loads(_) | Tool::Weight(_)));
                self.state.inspect = true;
                self.state.expanded = false;
                self.state.dock = Dock::Command;
                self.command.clear();
                self.state.commit_pick();
                self.state.hover = None;
                let s = &mut self.state;
                let mut editor = Editor {
                    tool: Some(t),
                    targets: [true, false, false, false],
                    target: if s.level == 0 { 1 } else { s.level - 1 },
                    ..Default::default()
                };
                if matches!(t, Tool::Wall | Tool::Post) && (s.layout != Layout::Triple || compact) {
                    s.view = View::Elevation
                }
                if matches!(t, Tool::Slab | Tool::Beam | Tool::Edge)
                    && (s.layout != Layout::Triple || compact)
                {
                    s.view = View::Plan
                }
                editor.set_section_for_story(s);
                if t == Tool::Edge {
                    self.command = editor.edge_fields(editing::edge::fields(s, None)?);
                }
                if matches!(t, Tool::Beam | Tool::Post) {
                    editor.mode = 2
                }
                if t == Tool::Beam {
                    self.command = editor
                        .floors
                        .begin(s, &mut editor.mode, &mut editor.section);
                }
                if t == Tool::Copy {
                    editor.transfer.from = s.level;
                    self.table_scroll = Default::default();
                }
                if t == Tool::Geometry {
                    editor.geometry = layout::Form::begin(s, s.axis);
                }
                if t == Tool::Grid {
                    let selected = !s.selection.is_empty();
                    let page = if selected {
                        editing::batch::Page::Sections
                    } else {
                        editing::batch::Page::Nodes
                    };
                    editor.sheet.reset(s, page, selected);
                    self.table_scroll = Default::default();
                }
                if t == Tool::Offset {
                    editor.mode = 2
                }
                if t == Tool::Brace {
                    editor.targets = [false; 4];
                    if s.selection.len() == 1
                        && let Some(i) = s.selected
                        && s.project.members[i].kind == "ブレース"
                    {
                        editor.first_brace = s.project.members[i]
                            .element
                            .map(|j| sepika_app::ids::ElemId(j as u32));
                    }
                }
                if t == Tool::Crossing {
                    let ids = connections::selected_pair(s)?;
                    editor.targets = [false; 4];
                    for c in &s.project.model().frame_connections {
                        if let FrameConnection::Crossing {
                            members,
                            transfer,
                            buckling_restraint,
                        } = c
                            && ids.iter().all(|m| members.contains(m))
                        {
                            editor.targets[0] = *transfer;
                            editor.targets[1] = *buckling_restraint;
                        }
                    }
                }
                if let Tool::Frame(page) = t {
                    s.stage = 2;
                    (editor.frame, self.command) = frame_edit::Form::begin(s, page);
                }
                if t == Tool::Materials {
                    editor.materials = materials::Form::begin(s);
                }
                if t == Tool::Levels {
                    editor.levels = levels::Form::begin(s.level);
                }
                if t == Tool::ColumnBase {
                    editor.column_base = column_base::Form::begin(s);
                }
                if t == Tool::Foundation {
                    (editor.foundation, self.command) = foundation::Form::begin(s);
                }
                if let Tool::Weight(extra) = t {
                    (editor.weights, self.command) = weights::Form::begin(s, extra);
                }
                if let Tool::Loads(k) = t {
                    (editor.loads, self.command) = loads::Form::begin(s, k)?;
                }
                if let Tool::Attribute(Property::Support(side)) = t
                    && let Ok(e) = loads::primary(s)
                    && s.project.model().foundations.at(e.nodes[side]).is_some()
                {
                    editor.tool = Some(Tool::Foundation);
                    self.command = editor
                        .foundation
                        .pick(s, foundation::Pick::Ends(side))?
                        .unwrap_or_default();
                    self.editor = editor;
                    return Ok("基礎に割当済みです。支点条件を選んで再割当できます".into());
                }
                if let Tool::Attribute(a) = t {
                    editor.fields = a.fields(s, 0)?;
                    editor.mode = editor.fields.mode;
                    self.command = std::mem::take(&mut editor.fields.input);
                }
                if t == Tool::Resize {
                    editor.mode = usize::from(editing::story_resize_member(s).is_some());
                    self.command = editing::dimensions(s)?.2
                }
                if t == Tool::Splice {
                    editor.mode = if s.selection.len() > 1 {
                        editing::splice::GROUP
                    } else {
                        0
                    };
                    self.command = editing::splice::fields(s, editor.mode)?;
                }
                if t == Tool::Profile {
                    self.command = editor.load_profile(s, 0)?;
                    if !self.detached {
                        s.dock = Dock::Sections;
                    }
                    s.section_drawing = true;
                }
                if let Tool::Transform(k) = t {
                    if !s.selection.is_empty() {
                        editor.first = editor.transform.arm(s, k)?;
                    }
                } else if editor.drawing() && t != Tool::Geometry {
                    s.select([], Selection::Replace)
                }
                if t == Tool::Ends {
                    editor.section = None
                }
                if t == Tool::Assign {
                    editor.section = s.selected.and_then(|i| s.project.members[i].sections[1])
                }
                if t == Tool::New {
                    self.command = FRAME_DEFAULT.into()
                }
                self.editor = editor;
                return Ok(format!("{}　設定を確認して入力してください", t.name()));
            }
            RepairRow(i) => {
                self.editor.repairs[i].checked = !self.editor.repairs[i].checked;
            }
            Revise => {
                self.editor.reset_draft();
                return Ok("変更案を取り下げました。入力を修正してください".into());
            }
            BackPoint => {
                self.editor.back_point();
                return Ok("直前の指定を戻しました".into());
            }
            Clear => {
                self.editor.profile_field = None;
                self.editor.repairs.clear();
                self.editor.reset_draft();
                self.command.clear();
                return Ok("入力点を解除しました".into());
            }
            BeamMode(i) => {
                self.editor.floors.action = i;
                self.command.clear();
                self.editor.continuous = false;
                if i == 0 && self.editor.floors.member.is_some() {
                    self.editor.floors.reference = self
                        .editor
                        .floors
                        .member
                        .map(sepika_app::model::SupportMemberId::Secondary);
                    self.editor.floors.direction = 0;
                }
            }
            BeamDir(i) => {
                self.editor.floors.direction = i;
                self.editor.floors.vector.clear();
                self.command.clear();
            }
            BeamLevel(i) => {
                let list = &mut self.editor.floors.levels;
                if list.contains(&i) {
                    list.retain(|v| *v != i)
                } else {
                    list.push(i)
                }
            }
            Sample => {
                self.editor.floors.eyedropper = !self.editor.floors.eyedropper;
                self.editor.floors.sample = None;
                self.editor.mode = 0;
            }
            Section(id) => {
                self.editor.section = id;
                self.editor.floors.sample = None;
                self.editor.floors.eyedropper = false;
            }
            FloorSpan(basis) => self.editor.fields.slab_span = basis,
            FloorPreset(bars) => {
                let f = &mut self.editor.fields;
                if self.editor.mode == 6 {
                    f.slab_bars.fill(Some(bars));
                } else {
                    f.slab_bars[self.editor.mode] = Some(bars);
                }
            }
            Choice(i) => {
                if self.editor.tool == Some(Tool::New) && (self.editor.mode >= 4) != (i >= 4) {
                    self.command.clear();
                }
                if self.editor.tool == Some(Tool::Edge) {
                    self.editor.edge_whole = false;
                    self.editor.edge_vertex = None;
                }
                if self.editor.tool == Some(Tool::Slab) {
                    self.editor.floors.eyedropper = false;
                    self.editor.floors.sample = None;
                }
                if self.editor.tool == Some(Tool::Splice) {
                    self.command = editing::splice::fields(&self.state, i)?;
                }
                if self.editor.tool == Some(Tool::Profile) {
                    self.command = self.editor.load_profile(&self.state, i)?;
                }
                if let Some(Tool::Attribute(
                    a @ (Property::Opening
                    | Property::ShearArea
                    | Property::BraceJoint
                    | Property::Cuts
                    | Property::Bars
                    | Property::SlitFactors),
                )) = self.editor.tool
                {
                    self.editor.fields = a.fields(&self.state, i)?;
                    self.command = std::mem::take(&mut self.editor.fields.input);
                }
                self.editor.mode = i;
            }
            Check(i) => self.editor.fields.checked[i] = !self.editor.fields.checked[i],
            Target(i) => {
                if self.editor.tool == Some(Tool::Profile) && (i == 3) != (self.editor.target == 3)
                {
                    self.editor.profile_field = None;
                    let mut values: Vec<_> = self.command.split_whitespace().collect();
                    if values.len() >= 3 {
                        if i == 3 {
                            values.insert(2, "0")
                        } else {
                            values.remove(2);
                        }
                        self.command = values.join(" ");
                    }
                }
                self.editor.target = i;
            }
            Toggle(i) => self.editor.targets[i] = !self.editor.targets[i],
            Direction(y) => self.editor.y_direction = y,
            PostMode(frame) => {
                self.editor.frame_post = frame;
                self.editor.set_section_for_story(&self.state);
            }
            PostPreset(fixed) => self.editor.fields.checked[..6].copy_from_slice(&fixed),
            Continuous => {
                self.editor.continuous = !self.editor.continuous;
                return Ok("連続配置を切り替えました".into());
            }
            Apply => return self.submit_build(cx),
        }
        self.editor.reset_draft();
        Ok("設定を変更しました".into())
    }
    fn submit_build(&mut self, cx: &mut Context<Self>) -> Result<String> {
        let t = self
            .editor
            .tool
            .ok_or_else(|| anyhow!("作業を選択してください"))?;
        if t == Tool::Sections {
            return self.submit_section();
        }
        if t == Tool::New && self.editor.mode < 4 {
            let p = editing::frame(&self.command, self.editor.mode)?;
            if self.autosave.needs_confirmation(&self.state.project) {
                self.ask(Guard::New(Box::new(p)), cx);
                return Ok("未保存の変更があります".into());
            }
            self.install_project(p, ProjectOrigin::New);
            return Ok("新規物件を作成しました".into());
        }
        if let Tool::Transform(k) = t
            && let Some(message) = self.submit_transform(k)?
        {
            return Ok(message);
        }
        if t.line() && !self.command.is_empty() {
            let model = self.state.project.model();
            let raw = self.command.trim();
            if t == Tool::Brace && raw.split_whitespace().next() == Some("marks") {
                ensure!(
                    !self.editor.in_progress(),
                    "配置の確定または取消後に符号を変更してください"
                );
                self.state.brace_marks = editing::brace::Marks::parse(raw)?;
                self.editor.set_section_for_story(&self.state);
                self.command.clear();
                return Ok(
                    "この物件のブレース符号を変更しました。登録済みの符号は維持します".into(),
                );
            }
            if matches!(raw.split_whitespace().next(), Some("plane" | "snap")) {
                let text = raw.to_owned();
                let result = self.cad_command(&text)?;
                self.command.clear();
                return Ok(result);
            }
            ensure!(
                self.editor.face_side.is_none(),
                "基準になる線材を指定してください"
            );
            if raw.contains(':')
                && matches!(t, Tool::Girder | Tool::Brace)
                && editing::arrangement::direction(t, self.editor.mode).is_none()
            {
                let (q, binding) = connections::reference(model, raw)?;
                self.command.clear();
                return self.draw_point(q, self.state.view, Some(binding));
            }
            let q = if let Some(id) = raw.strip_prefix('#') {
                let id = NodeId(id.parse()?);
                let n = model
                    .node(id)
                    .ok_or_else(|| anyhow!("節点番号を確認してください"))?;
                Snap {
                    mm: n.coord,
                    point: SnapPoint::Node(id),
                }
            } else {
                let mm = cad::coordinate(&self.state, raw, self.editor.base_point())?;
                editing::point_at(model, mm)?
            };
            self.command.clear();
            return self.draw_point(q, self.state.view, None);
        }
        if self.editor.draft.ops.is_empty() {
            if t == Tool::Repair && self.editor.repairs.is_empty() {
                self.editor.repairs = connections::candidates(&self.state, &self.command)?;
                return Ok(format!(
                    "修正候補 {} 件　修正する行を選択してください",
                    self.editor.repairs.len()
                ));
            }
            if t == Tool::Geometry
                && let ["shift", name, _] = self
                    .command
                    .split_whitespace()
                    .collect::<Vec<_>>()
                    .as_slice()
                && *name != self.state.project.axis(self.editor.geometry.axis)
                && self.editor.geometry.revision == editing::batch::revision(&self.state)
                && let Some(index) = self.state.project.axes.iter().position(|a| a.name == *name)
            {
                self.editor.geometry = layout::Form::begin(&self.state, index);
            }
            let e = &self.editor;
            ensure!(
                !t.line() && (!t.area() || t == Tool::Beam && e.floors.action != 0),
                "図面で配置位置を指定してください"
            );
            let draft = if t == Tool::New {
                editing::arrangement::extend(&self.state.project, &self.command, e.mode == 5)?
            } else if t == Tool::Beam {
                e.floors
                    .beam(&self.state, None, e.section, e.mode, &self.command)?
            } else if t == Tool::Geometry {
                match e.geometry.prepare(&self.state, &self.command) {
                    Ok(d) => d,
                    Err(err) => {
                        self.editor.geometry.failure = err.to_string();
                        return Err(err);
                    }
                }
            } else if t == Tool::GirderRun {
                editing::girder_run::preview(&self.state, e.mode == 1, &self.command)?
            } else if t == Tool::Repair {
                connections::repair(&self.state.project, &e.repairs)?
            } else if t == Tool::Crossing {
                connections::crossing(&self.state, e.targets[0], e.targets[1], e.mode == 1)?
            } else if let Tool::Attachment(index) = t {
                connections::change_attachment(&self.state, index, &self.command, e.mode == 1)?
            } else if matches!(t, Tool::Frame(_)) {
                frame_edit::edit(&self.state, &e.frame, &self.command)?
            } else if t == Tool::Materials {
                materials::edit(&self.state, &e.materials, &self.command)?
            } else if t == Tool::Levels {
                levels::edit(&self.state, &e.levels, &self.command)?
            } else if t == Tool::ColumnBase {
                column_base::edit(&self.state, &e.column_base, &self.command)?
            } else if t == Tool::Foundation {
                foundation::edit(&self.state, &e.foundation, &self.command)?
            } else if let Tool::Weight(_) = t {
                weights::edit(&self.state, &e.weights, &self.command)?
            } else if let Tool::Loads(k) = t {
                loads::edit(&self.state, k, &e.loads, &self.command)?
            } else if t == Tool::Attribute(Property::FloorBars) {
                attributes::edit_floor_bars(&self.state, &e.fields)?
            } else if let Tool::Attribute(a) = t {
                attributes::edit(&self.state, a, e.mode, e.fields.checked, &self.command)?
            } else if t == Tool::Edge {
                editing::edge::edit(
                    &self.state,
                    &editing::edge::Form {
                        row: e.edge_row,
                        whole: e.edge_whole,
                        mode: e.mode,
                        continuity: e.target,
                        replace: e.targets[0],
                        left: e.y_direction,
                        section: e.section,
                        input: self.command.clone(),
                    },
                )?
            } else if t == Tool::Splice {
                editing::splice::edit(&self.state, e.mode, &self.command)?
            } else if t == Tool::Profile {
                let (d, preview) = editing::profile::edit(
                    &self.state,
                    e.mode,
                    e.targets[0],
                    e.target,
                    &self.command,
                )?;
                self.editor.profile_preview = Some(preview);
                if !self.detached {
                    self.state.dock = Dock::Sections;
                }
                d
            } else if t == Tool::Resize {
                editing::resize(&self.state, &self.command, e.mode == 1)?
            } else if t == Tool::Copy {
                self.state.dock = Dock::Command;
                self.editor.transfer.symbol = self.command.clone();
                self.editor.transfer.prepare(&self.state)?
            } else if t == Tool::Grid {
                self.editor.sheet.paste(&self.state, &self.command)?
            } else {
                editing::selected(&self.state, t, e.section, e.mode, &self.command)?
            };
            let msg = format!(
                "{}　{}",
                draft.text,
                if self.compact() {
                    "変更案を確認して確定してください"
                } else {
                    "確認後に Enter で確定"
                }
            );
            self.editor.draft = draft;
            return Ok(msg);
        }
        if t == Tool::Geometry {
            ensure!(
                self.editor.geometry.revision == editing::batch::revision(&self.state),
                "モデルが変わりました。作図拘束を開き直してください"
            );
        }
        if let Tool::Transform(_) = t {
            ensure!(
                self.editor.transform.revision == editing::batch::revision(&self.state),
                "モデルが変わりました。対象を選び直してください"
            );
        }
        if t == Tool::Copy || t == Tool::Grid {
            let rev = if t == Tool::Copy {
                self.editor.transfer.revision
            } else {
                self.editor.sheet.revision
            };
            if rev != editing::batch::revision(&self.state) {
                self.editor.reset_draft();
                bail!("モデルが変わりました。入力を開き直してください");
            }
        }
        if t == Tool::Beam {
            ensure!(
                self.editor.floors.revision == editing::batch::revision(&self.state),
                "モデルが変わりました。小梁を選び直してください"
            );
        }
        let draft = std::mem::take(&mut self.editor.draft);
        let proceed = self.editor.continuous && (t != Tool::Beam || self.editor.floors.action == 0);
        let last = self.editor.end;
        self.editor.reset_draft();
        let result = self.state.project.commit(draft.ops, t.name());
        result?;
        self.editor.floors.revision = editing::batch::revision(&self.state);
        if t == Tool::Grid {
            let sheet = &self.editor.sheet;
            let (page, filtered, end, pos) =
                (sheet.page, sheet.filtered, sheet.end, sheet.grid.anchor);
            let keys = self
                .state
                .selection
                .iter()
                .map(|&i| self.state.project.members[i].key.clone())
                .collect::<Vec<_>>();
            self.refresh_after_edit(&keys);
            let sheet = &mut self.editor.sheet;
            sheet.reset(&self.state, page, filtered);
            sheet.end = end;
            sheet.grid.click(pos, false);
            #[cfg(target_arch = "wasm32")]
            self.mobile.follow_column(sheet.grid.anchor.col);
            self.table_scroll
                .scroll_to_item(sheet.grid.anchor.row, gpui::ScrollStrategy::Center);
        } else if let Tool::Frame(page) = t {
            let selected = self
                .state
                .selected
                .map(|i| self.state.project.members[i].key.clone());
            self.refresh_after_edit(selected.as_slice());
            let side = self.editor.frame.side;
            (self.editor.frame, self.command) = frame_edit::Form::begin(&self.state, page);
            self.editor.frame.side = side;
        } else if t == Tool::Materials {
            let selected = self
                .state
                .selected
                .map(|i| self.state.project.members[i].key.clone());
            self.refresh_after_edit(selected.as_slice());
            if self.editor.materials.choice == materials::Choice::Separate {
                self.editor.materials = materials::Form::begin(&self.state);
            }
            self.editor.materials.choice = materials::Choice::None;
        } else {
            self.refresh_after_edit(&draft.select);
        }
        if !matches!(t, Tool::Grid | Tool::Materials | Tool::Frame(_)) && !proceed {
            self.editor = Editor::default()
        } else if matches!(t, Tool::Girder | Tool::Brace)
            && let Some(end) = last
        {
            self.editor.first = Some(editing::point_at(self.state.project.model(), end.mm)?);
        }
        if let Some(reason) = &self.state.project.analysis_stop {
            return Ok(format!("Error　解析停止　{reason}　確定　{}", draft.text));
        }
        if matches!(
            t,
            Tool::Move
                | Tool::New
                | Tool::Geometry
                | Tool::Transform(_)
                | Tool::Girder
                | Tool::Column
                | Tool::Brace
                | Tool::Repair
                | Tool::Crossing
                | Tool::Attachment(_)
        ) {
            let s = &self.state;
            let p = &s.project;
            let scope = s
                .selection
                .iter()
                .filter_map(|&i| p.members[i].element.map(|j| p.model().elements[j].id))
                .collect::<std::collections::BTreeSet<_>>();
            if !scope.is_empty() {
                match p.model().review_connections(&p.topology, Some(&scope), 1.) {
                    Ok(r) => {
                        let count = r.ends.len() + r.duplicates.len() + r.intersections.len();
                        if count > 0 {
                            return Ok(format!(
                                "Warn　局所確認　未接続端 {}・交差 {}・重複 {}　診断の「選択材」で確認　確定　{}",
                                r.ends.len(),
                                r.intersections.len(),
                                r.duplicates.len(),
                                draft.text
                            ));
                        }
                    }
                    Err(e) => return Ok(format!("Error　局所確認　{e}　確定　{}", draft.text)),
                }
            }
        }
        Ok(format!("確定　{}", draft.text))
    }

    pub(super) fn draw_point(
        &mut self,
        q: Snap,
        view: View,
        binding: Option<connections::Binding>,
    ) -> Result<String> {
        let e = &mut self.editor;
        let t = e.tool.unwrap();
        if let Some(points) = &mut e.plane_points {
            if points.len() == 2 {
                cad::three_points(&mut self.state, view, [points[0], points[1], q.mm])?;
                e.plane_points = None;
                e.hover = None;
                return Ok("3点で作業平面を設定しました".into());
            }
            ensure!(
                points.first() != Some(&q.mm),
                "原点と異なる点を指定してください"
            );
            points.push(q.mm);
            return Ok(if points.len() == 1 {
                "U軸の正方向の点を指定してください"
            } else {
                "V軸の正側の点を指定してください"
            }
            .into());
        }
        if let Tool::Transform(k) = t {
            return self.transform_point(k, q, view);
        }
        ensure!(
            e.draft.ops.is_empty(),
            "変更案を確定するか、入力点を解除してください"
        );
        let range = editing::arrangement::direction(t, e.mode).is_some();
        let (a, b) = if t == Tool::Column && !range && view == View::Plan {
            (editing::below(&self.state, q)?, q)
        } else if let Some(a) = e.first {
            (a, q)
        } else {
            e.first = Some(q);
            e.binding = binding;
            e.source = Some(view);
            return Ok(if t == Tool::Brace && (2..=5).contains(&e.mode) {
                "もう一方の始点を指定してください"
            } else {
                "始点を指定しました。終点を選択してください"
            }
            .into());
        };
        let explicit = [e.binding.is_some(), binding.is_some()];
        let mut draft = if range {
            ensure!(
                binding.is_none() && e.binding.is_none(),
                "範囲は取付位置ではなく通り芯の交点で指定してください"
            );
            let d = editing::arrangement::range(&self.state, t, e.mode, [a.mm, b.mm], e.section)?;
            e.continuous = false;
            d
        } else if t == Tool::Brace && e.mode == 1 {
            editing::brace::cross(
                &self.state.project,
                [(a, e.binding.clone()), (b, binding)],
                e.section,
                e.targets,
            )?
        } else if t == Tool::Brace && (2..=5).contains(&e.mode) {
            let Some(second) = e.second_start.clone() else {
                e.second_start = Some((q, binding));
                return Ok("2本が集まる柱・大梁の取付位置を指定してください".into());
            };
            editing::brace::converging(
                &self.state.project,
                [(a, e.binding.clone()), second, (b, binding)],
                e.section,
                editing::brace::SHAPES[e.mode - 2],
            )?
        } else if t == Tool::Girder && e.mode == 1 {
            editing::girder_row(&self.state.project, a, b, e.section)?
        } else {
            editing::line_at(
                &self.state.project,
                t,
                a,
                b,
                e.section,
                [e.binding.clone(), binding],
            )?
        };
        if matches!(t, Tool::Column | Tool::Girder | Tool::Brace) && e.mode == 0 {
            layout::retain_ends(&self.state, &mut draft, [a, b], e.keep_end, explicit)?;
        }
        if t == Tool::Brace
            && e.mode == 6
            && let Some(first) = e.first_brace
        {
            connections::pair_new_brace(self.state.project.model(), &mut draft, first, e.targets)?;
            e.continuous = false;
        }
        if t == Tool::Brace && e.mode != 0 {
            e.continuous = false;
        }
        e.draft = draft;
        e.first = Some(a);
        e.end = Some(b);
        e.source = Some(view);
        Ok(self.drawing_preview())
    }
    pub(super) fn draw_click(&mut self, view: View, pos: [f32; 2]) -> Result<String> {
        let sheet = self
            .sheets
            .iter()
            .find(|sh| sh.rect.contains(pos))
            .ok_or_else(|| anyhow!("図面上を指定してください"))?;
        let t = self.editor.tool.unwrap();
        if t == Tool::Edge
            && let Some(i) = self.editor.edge_vertex
        {
            ensure!(view == View::Plan, "伏図で自由辺を指定してください");
            let (snap, _) = sheet.drawing_point(&self.state, pos, None)?;
            let e = &mut self.editor;
            self.command = editing::edge::change_vertex(
                &self.state,
                e.edge_row,
                &self.command,
                e.y_direction,
                i,
                Some(snap.mm),
            )?;
            e.edge_vertex = None;
            e.reset_draft();
            return Ok("自由辺を変更しました。形状・荷重を確認してください".into());
        }
        if t == Tool::Geometry {
            let pick = geometry::pick_at(
                &self.state,
                &self.editor.geometry,
                sheet,
                pos,
                &mut self.command,
            )?;
            self.editor.reset_draft();
            if let Some(p) = pick {
                self.editor
                    .geometry
                    .pick(&self.state, p, &mut self.command)?
            }
            return Ok("対象を指定しました。Enter で変更を確認してください".into());
        }
        if t == Tool::Levels && self.editor.levels.field.picking() {
            let m = self.state.project.model();
            let id = m
                .stories
                .get(self.editor.levels.index)
                .ok_or_else(|| anyhow!("階を指定してください"))?
                .id;
            let candidates: std::collections::HashSet<_> = m.floor_nodes(id).into_iter().collect();
            let n = sheet
                .snap_where(
                    pos,
                    |s| matches!(s.point,SnapPoint::Node(n) if candidates.contains(&n)),
                )
                .ok_or_else(|| anyhow!("節点を指定してください"))?
                .node_id()?;
            self.editor
                .levels
                .pick(self.state.project.model(), levels::Pick::Node(n))?;
            self.command.clear();
            self.editor.reset_draft();
            return Ok(format!(
                "剛床の対象節点 {} 点",
                self.editor.levels.nodes.len()
            ));
        }
        if t == Tool::Foundation && self.editor.foundation.picking() {
            let n = sheet
                .snap(pos)
                .ok_or_else(|| anyhow!("節点を指定してください"))?
                .node_id()?;
            if let Some(input) = self
                .editor
                .foundation
                .pick(&self.state, foundation::Pick::Node(n))?
            {
                self.command = input;
            }
            self.editor.reset_draft();
            return Ok(format!("節点 N{} を選択しました", n.0));
        }
        if matches!(t, Tool::Weight(_)) && self.editor.weights.picking() {
            let n = sheet
                .snap(pos)
                .ok_or_else(|| anyhow!("節点を指定してください"))?
                .node_id()?;
            self.editor
                .weights
                .pick(&self.state, weights::Pick::Node(n))?;
            self.editor.reset_draft();
            return Ok(format!("節点 N{} を選択しました", n.0));
        }
        if t == Tool::Loads(loads::Kind::Nodal) {
            let n = sheet
                .snap(pos)
                .ok_or_else(|| anyhow!("節点を指定してください"))?
                .node_id()?;
            self.editor
                .loads
                .pick(&self.state, loads::Kind::Nodal, loads::Pick::Node(n))?;
            self.command.clear();
            self.editor.reset_draft();
            return Ok(format!("節点 N{} を選択しました", n.0));
        }
        if t.line() {
            if let Some(side) = self.editor.face_side {
                let id = sheet
                    .pick(pos, None, false)
                    .first()
                    .copied()
                    .ok_or_else(|| anyhow!("基準になる線材を指定してください"))?;
                let key = &self.state.project.members[id].key;
                let text = format!("plane member {side} {key}");
                self.state.view = view;
                return self.cad_command(&text);
            }
            ensure!(
                !self.compact() || self.command.is_empty(),
                "入力欄を送信または消去してください"
            );
            let (snap, mode) = sheet.drawing_point(&self.state, pos, self.editor.base_point())?;
            self.state.view = view;
            let message = self.draw_point(snap, view, None)?;
            return Ok(if self.compact() {
                format!("{}　{message}", mode.label())
            } else {
                message
            });
        }
        let floor = matches!(t, Tool::Beam | Tool::Slab);
        ensure!(
            view == if floor { View::Plan } else { View::Elevation },
            "{}の領域を指定してください",
            if floor { "伏図" } else { "軸組図" }
        );
        if t == Tool::Beam {
            let form = &mut self.editor.floors;
            if form.action < 2 && form.direction == 5 && form.vector.len() < 2 {
                let (snap, _) = sheet.drawing_point(&self.state, pos, None)?;
                if let Some(first) = form.vector.first() {
                    ensure!(
                        (first[0] - snap.mm[0]).hypot(first[1] - snap.mm[1]) > 1e-6,
                        "異なる2点を指定してください"
                    )
                }
                form.vector.push(snap.mm);
                return Ok(if form.vector.len() == 1 {
                    "方向の2点目を指定してください"
                } else if form.action == 0 {
                    "配置範囲を指定してください"
                } else {
                    "Enter で変更を確認してください"
                }
                .into());
            }
            ensure!(
                form.action == 0,
                "グループ変更は Enter、新規配置は「新規」を選んでください"
            );
        }
        let rs = editing::regions(&self.state, view);
        let matches = rs
            .iter()
            .filter(|r| {
                crate::pick::polygon_contains(
                    &r.points.iter().map(|&q| sheet.map(q)).collect::<Vec<_>>(),
                    pos,
                )
            })
            .collect::<Vec<_>>();
        ensure!(
            matches.len() == 1,
            "閉じた領域を一つ特定できる位置を指定してください"
        );
        let r = matches[0];
        let e = &mut self.editor;
        let m = self.state.project.model();
        if matches!(t, Tool::Beam | Tool::Post) {
            e.draft = if t == Tool::Post {
                let distance = (!self.command.trim().is_empty())
                    .then(|| self.command.trim().parse::<f64>())
                    .transpose()?;
                editing::divide_posts(m, r, e.section, e.mode, e.frame_post, distance)?
            } else {
                e.draft = Draft::default();
                e.floors
                    .beam(&self.state, Some(r), e.section, e.mode, &self.command)?
            };
        } else {
            if t == Tool::Slab && e.floors.eyedropper {
                e.section = e.floors.sample(m, r)?;
                e.reset_draft();
                return Ok("床板仕様を取得しました。割当先を選択してください".into());
            }
            let mut areas = e.areas.clone();
            if let Some(i) = areas.iter().position(|&a| a == r.id) {
                areas.remove(i);
            } else {
                areas.push(r.id)
            }
            let mut draft = Draft::default();
            let mut assigned = 0;
            for a in &areas {
                let region = rs
                    .iter()
                    .find(|r| r.id == *a)
                    .ok_or_else(|| anyhow!("表示領域が変わりました。選び直してください"))?;
                if let (RegionId::Floor(id), Some(sample)) = (region.id, &e.floors.sample) {
                    draft.ops.push(Box::new(sepika_app::edit::ApplySlabSpec {
                        region: id,
                        plate: sample.clone(),
                    }));
                } else {
                    draft
                        .ops
                        .push(editing::plate(m, region, e.section, e.mode)?);
                }
                assigned += usize::from(region.state == "割当済");
                draft.lines.push(region.points.clone());
            }
            draft.text = format!(
                "{}　{} 領域（割当済 {}）→ {}",
                t.name(),
                areas.len(),
                assigned,
                ["割当", "版なし", "未設定"][e.mode]
            );
            e.draft = draft;
            e.areas = areas;
            if e.areas.is_empty() {
                e.reset_draft();
                return Ok("領域の選択を解除しました".into());
            }
        }
        e.source = Some(view);
        Ok(self.drawing_preview())
    }
}

impl Controls<'_, '_> {
    pub(super) fn build_panel(&self, f: &Frame, w: f32, input: &str) -> impl IntoElement + use<> {
        use Command::*;
        let s = self.s;
        let e = self.editor;
        let p = &s.project;
        let c = self.c;
        let btn = |label: &str, cmd, on| {
            self.panel_button(label, Action::Build(cmd), on)
                .px(px(5.))
                .min_h(px(27.))
        };
        let tip = |text: &str| {
            div()
                .my(px(5.))
                .p(px(7.))
                .rounded(px(8.))
                .bg(rgb(c.rail))
                .child(text.to_owned())
        };
        let mut box_ = at(w - f.inspector, f.top, f.inspector, f.bottom - f.top)
            .id(if self.compact && !e.draft.ops.is_empty() {
                "build-confirm"
            } else {
                "build-panel"
            })
            .overflow_y_scroll()
            .bg(rgb(WHITE))
            .border_l_1()
            .border_color(rgb(c.line))
            .px(px(10.))
            .py(px(8.));
        if let Some(guard) = &e.guard {
            let (title, desc, ok): (&str, String, &str) = match guard {
                Guard::Close => (
                    "未保存の変更",
                    "変更を保存する場合は、戻って保存してください。".into(),
                    "破棄して閉じる",
                ),
                Guard::New(_) => (
                    "未保存の変更",
                    "現在の物件を閉じて、新規物件を作成しますか？".into(),
                    "破棄して作成",
                ),
                Guard::Open => (
                    "未保存の変更",
                    "次の物件を開くと、現在の未保存の変更を破棄します。".into(),
                    "開く",
                ),
                #[cfg(windows)]
                Guard::Recover(copy) => (
                    "前回の作業を復元",
                    format!(
                        "{} の復元用コピーがあります。戻るとコピーを残して起動します。",
                        copy.title()
                    ),
                    "復元する",
                ),
                #[cfg(windows)]
                Guard::Overwrite(path) => (
                    "上書き保存",
                    format!(
                        "{} を更新します。編集で古くなった解析結果は保存されません。",
                        path.display()
                    ),
                    "上書きする",
                ),
            };
            box_ = box_
                .child(bold(title))
                .child(tip(&desc))
                .child(btn("戻る", Cancel, true).w_full().mb(px(8.)));
            return if matches!(guard, Guard::Close) {
                box_.child(
                    row()
                        .justify_center()
                        .h(px(32.))
                        .cursor_pointer()
                        .bg(rgb(PEACH))
                        .text_color(rgb(HOT))
                        .rounded(px(8.))
                        .child(ok)
                        .on_mouse_down(
                            MouseButton::Left,
                            self.cx.listener(|_shell, _, w, _| {
                                #[cfg(windows)]
                                _shell.discard_recovery();
                                w.remove_window()
                            }),
                        ),
                )
            } else {
                box_.child(
                    btn(ok, Proceed, false)
                        .w_full()
                        .bg(rgb(PEACH))
                        .text_color(rgb(HOT)),
                )
            };
        }
        let t = e.tool.unwrap();
        if let Some(f) = &e.library {
            return box_.child(self.section_fields(f, input));
        }
        let help = match t {
            Tool::Sections => "符号、用途、形状を指定してください。",
            Tool::GirderRun => {
                "同階・同符号の連続した大梁を選択。柱をまたげません。解析材ごとに3点を照査し、端部形状は全長の両端だけに適用します。"
            }
            Tool::Edge => {
                "平面形状、仕上げ、積載（大梁用・地震用）、先端を順に入力します。床板の自重は選択断面から自動計算します。"
            }
            Tool::Splice if e.mode == editing::splice::GROUP => {
                "柱の節の下端から材軸に沿った距離を mm で入力。選択した柱の継手位置を一括更新します。例 900 8100"
            }
            Tool::Splice if e.mode == 0 => {
                "位置をまとめて入力（mm）。材端 i900 j900、柱フェース fi600 fj600、中央 mid、中央から j 側 mid+300。空白で区切ります。"
            }
            Tool::Splice => {
                "断面を共有する部材に継手仕様を登録します。例 SP1 M22 2x4。部材ごとの位置は「位置」で入力します。"
            }
            Tool::Repair => {
                "探索距離（mm）を入力。選択材の単独端から、柱・梁途中の候補が一つだけのものを示します。"
            }
            Tool::Crossing => {
                "投影の重なりを除き、空間内の交点に設定します。X形の力の伝達と座屈拘束は独立です。"
            }
            Tool::Attachment(_) => {
                "i2400、j900、1/3、mid（中央）、X2、@補助レベル名、fix（座標保持）のいずれかを入力。解除時は節点を残します。"
            }
            Tool::Frame(_) if self.compact => "条件を1項目選び、変更内容を確認して確定します。",
            Tool::Materials if self.compact => {
                "物件材料を登録し、断面や標準・階別の材料に指定します。"
            }
            Tool::Frame(_) => "1項目ずつ変更します。Enter で確認し、もう一度 Enter で確定します。",
            Tool::Materials => {
                "材料を物件に登録し、標準または断面に指定します。Enter で変更内容を確認します。"
            }
            Tool::Levels => "階を選び、変更内容を確認して確定します。高さは mm です。",
            Tool::ColumnBase => "鉄骨柱の下端に割当。柱脚詳細は任意です。",
            Tool::Foundation => "支点符号を登録し、図上の節点または選択材の端に割り当てます。",
            Tool::Weight(_) => "荷重ケースの手入力分は別途加算されます。重複に注意してください。",
            Tool::Loads(k) => k.help(),
            Tool::Attribute(a) => a.help(),
            Tool::New if e.mode >= 4 => {
                "現在の物件に柱と大梁を追加。原点とスパンは mm、階は現在の階名で指定。既存材の断面や支点は変更しません。"
            }
            Tool::New => {
                "下のコマンド欄に Xスパン / Yスパン / 階高 を mm で入力。複数はカンマ区切り。Ctrl＋A で入力を消去。"
            }
            Tool::Column => "伏図で上端を指定。軸組図・立体図は上下の2点を指定。",
            Tool::Girder => "節点または格子点を始点、終点の順に指定。",
            Tool::Brace => match e.mode {
                1 => "矩形の対角2点を指定。伏図はX・Y方向、鉛直構面は高さ方向で展開します。",
                2..=5 => {
                    "両側の始点を順に選び、最後に共通の取付点を指定。2本とも取付側が j 端です。"
                }
                _ => "既存節点・柱梁途中を指定。配置後のX形は2本を選んで交差部を設定。",
            },
            Tool::Beam => {
                "伏図で配置範囲を選択。配置済みの小梁を選んで開始すると等分規則を編集できます。"
            }
            Tool::Post => "軸組図で上下の支持梁に囲まれた四辺の領域を選択。",
            Tool::Slab => "伏図で床領域を選択。再選択で除外。版なしと未設定を区別します。",
            Tool::Wall => {
                "軸組図で壁領域を選択。EW は耐震壁、W は雑壁等の想定です。配置後は壁を選択して自重支持・開口・スリットを設定します。"
            }
            Tool::Resize if self.compact => {
                "符号を保って変更します。下の欄に寸法を mm で入力し、対象と変更案を確認して確定します。"
            }
            Tool::Resize => {
                "符号を保って寸法を変更します。Ctrl＋A で寸法を消去し、下のコマンド欄に mm で入力。"
            }
            Tool::Duplicate => {
                "選択した1部材の中央断面を別符号に複製します。他の部材の断面は維持されます。"
            }
            Tool::Assign => "選択した部材に登録済みの符号を割り当てます。",
            Tool::Ends => "i・j は部材の入力順です。指定を解除すると中央断面を使います。",
            Tool::Profile => {
                "同じ階・符号の大梁に適用します。通り側の指定を優先します。線形解析は実形状の自重と中央断面の弾性剛性を使います。"
            }
            Tool::Offset => "コマンド欄に X,Y,Z 偏心量を mm で入力。現在値を置き換えます。",
            Tool::Delete => "対象と支持関係を確認してください。削除は一度の Undo で戻せます。",
            Tool::Move => "既存節点と移動先を指定。接続する部材も移動します。",
            Tool::Transform(_) => {
                "主架構の線材を編集します。共有節点は接続を維持します。オレンジの変更案を確認して確定してください。"
            }
            Tool::Copy => {
                "「元に揃える」「連動」は解除・削除を含みます。確定前に変更一覧を確認してください。"
            }
            Tool::Geometry => "移動量は mm。図上で追従点を切替。変更案を確認して確定。",
            Tool::Grid => "セルを選択し、F2 または直接入力。Shift で範囲選択。Enter で確認・確定。",
        };
        let preview = || tip(&e.draft.text).bg(rgb(PEACH)).text_color(rgb(HOT));
        box_ = box_
            .child(
                row()
                    .child(bold(t.name()).text_size(px(16.)).text_color(rgb(c.bar)))
                    .child(spacer())
                    .child(btn("終了", Cancel, false)),
            )
            .when(self.compact && !e.draft.text.is_empty(), |d| {
                d.child(preview())
            })
            .child(tip(help));
        let choices = |items: &[&str]| {
            row().my(px(4.)).children(
                items
                    .iter()
                    .enumerate()
                    .map(|(i, n)| btn(n, Choice(i), i == e.mode).flex_1()),
            )
        };
        if t == Tool::GirderRun {
            box_ = box_
                .child(choices(&["一本材に指定", "分離"]))
                .child(bold("元の軸圧縮座屈長さ"));
            for line in editing::girder_run::details(s) {
                box_ = box_.child(tip(&line));
            }
            if e.mode == 0 {
                box_=box_.child(bold("一本材の強軸,弱軸（mm）")).child(tip("コマンド欄に全長は full、直接値は数値を入力。例 full,4000。元の指定がない軸は - でも全長です。"))
                .child(tip(input));
            } else {
                box_ = box_.child(tip(
                    "選択した一本材を全て分離し、元の指定を再び使用します。",
                ));
            }
        }
        if matches!(t, Tool::Weight(_)) {
            box_ = box_.child(self.weight_fields(input));
        }
        if t == Tool::Foundation {
            box_ = box_.child(self.foundation_fields(input));
        }
        if t == Tool::Levels {
            box_ = box_.child(self.level_fields());
        }
        if matches!(t, Tool::Frame(_)) {
            box_ = box_.child(self.frame_fields(input));
        }
        if t == Tool::Materials {
            box_ = box_.child(self.material_fields());
        }
        if t == Tool::ColumnBase {
            box_ = box_.child(self.column_base_fields(input));
        }
        if let Tool::Loads(k) = t {
            use loads::{FloorMode as F, Kind, Pick as P, Shape};
            let form = &e.loads;
            let model = p.model();
            let button = |text: &str, pick, on| btn(text, Load(pick), on);
            if k == Kind::Floor {
                let mut tabs = row().flex_wrap();
                for (name, mode) in [
                    ("仕上げ", F::Finish),
                    ("個別追加", F::Extra),
                    ("積載", F::Usage),
                    ("符号登録", F::Save),
                ] {
                    tabs = tabs.child(button(name, P::Floor(mode), form.floor == mode));
                }
                box_ = box_
                    .child(bold(format!("床板 {} 枚", s.selection.len())))
                    .child(tabs);
                if let Some(slab) = s
                    .selection
                    .first()
                    .and_then(|&i| p.members[i].slab)
                    .and_then(|id| model.slab(id))
                {
                    box_ = box_.child(tip(&format!(
                        "先頭の床板　{}　{}\n{}\n{}",
                        model
                            .stories
                            .iter()
                            .find(|v| Some(v.id) == slab.reference_story)
                            .map_or("基準階未入力", |v| v.name.as_str()),
                        slab.vertical_eccentricity_mm.map_or_else(
                            || "床上面未入力".into(),
                            |mm| format!("{} {mm:+} mm", loads::datum_label(slab.plate.datum))
                        ),
                        loads::usage_label(slab.plate.usage),
                        slab.plate
                            .loads
                            .iter()
                            .map(|l| format!("{} {} kN/m²", l.kind, l.value * 1e3))
                            .collect::<Vec<_>>()
                            .join("\n")
                    )));
                }
                let mut stories = row().flex_wrap();
                for story in &model.stories {
                    let level = F::Level(story.id);
                    stories =
                        stories.child(button(&story.name, P::Floor(level), form.floor == level));
                }
                box_ = box_.child(bold("床上面の基準階")).child(stories);
                match form.floor{
                    F::Level(_)=>{
                        use sepika_app::model::SlabDatum;
                        let mut list=vec![SlabDatum::Fl,SlabDatum::Sl];
                        if let Some(region)=s.selection.first().and_then(|&i|p.members[i].slab).and_then(|id|model.slab_assignment_region(id)){
                            for edge in &region.boundary{
                                let option=SlabDatum::Beam(edge.support);
                                if !list.contains(&option){list.push(option)}
                            }
                        }
                        box_=box_.child(row().flex_wrap().children(list.into_iter().map(|v|button(&loads::datum_label(v),P::Datum(v),form.datum==v))))
                            .child(tip("基準から床上面までの偏心（mm）。上向き正、一致する場合は 0。梁は支持区間の上端が一定のものを選択。"));
                    },
                    F::Usage=>{
                        let mut tabs=row().flex_wrap().child(button("なし",P::Usage(None),form.usage.is_none()));
                        for &(label,u) in loads::USES{
                            tabs=tabs.child(button(label,P::Usage(Some(u)),form.usage==Some(u)));
                        }
                        box_=box_.child(bold("床,小梁,架構,地震用")).child(tabs).child(tip("4値を直接変更すると任意入力になります。"));
                    }
                    F::Finish|F::Extra=>box_=box_.child(tip("内訳一覧を置換します。例　床材=0.45 天井=0.2　解除は clear")),
                    F::Save=>box_=box_.child(tip("床断面・仕上げ・積載を登録。符号を入力してください。個別追加は各床に保持します。")),
                    _=>{}
                }
                box_ = box_.child(bold("登録済みの床荷重"));
                for (i, (key, set)) in model.floor_load_sets.iter().enumerate() {
                    let section = set
                        .section
                        .and_then(|id| model.section(id))
                        .map_or_else(|| "断面なし".into(), |s| s.display_name());
                    box_ = box_.child(tip(&format!(
                        "{key}　{section}\n{}\n{}",
                        loads::usage_label(set.usage),
                        set.loads
                            .iter()
                            .map(|l| format!("{} {}", l.kind, l.value * 1e3))
                            .collect::<Vec<_>>()
                            .join("　")
                    )));
                    let mut options = row().flex_wrap();
                    for (label, mode) in [
                        ("仕上げのみ", F::FinishOnly(i)),
                        ("一式", F::Apply(i)),
                        ("登録削除", F::Remove(i)),
                    ] {
                        options = options.child(button(label, P::Floor(mode), form.floor == mode));
                    }
                    box_ = box_.child(options);
                }
            } else {
                let mut tabs = row().flex_wrap();
                for (i, c) in model
                    .load_cases
                    .iter()
                    .enumerate()
                    .filter(|(_, c)| loads::available(c))
                {
                    tabs = tabs.child(button(&c.name, P::Case(i), i == form.case));
                }
                box_ = box_.child(bold("荷重ケース")).child(tabs);
                let c = &model.load_cases[form.case];
                let mut list = vec![];
                if k == Kind::Nodal {
                    if let Ok(el) = loads::primary(s) {
                        let mut ends = row().flex_wrap();
                        for (name, &n) in ["i", "j"].iter().zip(&el.nodes) {
                            ends = ends.child(button(
                                &format!("{name}端 N{}", n.0),
                                P::Node(n),
                                form.node == Some(n),
                            ));
                        }
                        box_ = box_.child(ends);
                    }
                    if let Some(n) = form.node {
                        box_ = box_.child(bold(format!("節点 N{}", n.0)));
                        for (i, l) in c.manual_nodal().filter(|(_, l)| l.node == n) {
                            list.push((i, loads::node_text(l)));
                        }
                    }
                    box_ = box_.child(tip("例　0,0,-12,0,3,0 設備"));
                } else if let Ok(el) = loads::primary(s) {
                    box_ = box_.child(bold(format!(
                        "部材 #{}　L = {:.1} mm",
                        el.id.0,
                        model.member_length(el)
                    )));
                    for (i, l) in c.manual_member().filter(|(_, l)| l.elem == el.id) {
                        list.push((i, loads::member_text(l).1));
                    }
                    let mut tabs = row().flex_wrap();
                    for (label, shape) in [
                        ("集中", Shape::Point),
                        ("全長等分布", Shape::Uniform),
                        ("区間分布", Shape::Distributed),
                    ] {
                        tabs = tabs.child(button(label, P::Shape(shape), form.shape == shape));
                    }
                    box_ = box_.child(tabs);
                    if el.kind == sepika_app::model::ElementKind::Brace {
                        box_ = box_.child(tip("ブレースは材軸方向（i → j）"));
                    } else {
                        let mut dirs = row().flex_wrap();
                        for (i, (label, _)) in loads::DIRECTIONS.iter().enumerate() {
                            dirs = dirs.child(button(label, P::Direction(i), form.direction == i));
                        }
                        if let Some(l) = form.row.and_then(|i| c.member.get(i)) {
                            let i = loads::DIRECTIONS.len();
                            dirs = dirs.child(button(
                                &format!("元の方向 {:?}", l.dir),
                                P::Direction(i),
                                form.direction == i,
                            ));
                        }
                        box_ = box_.child(dirs);
                    }
                    box_ = box_.child(tip(match form.shape {
                        Shape::Point => "位置,集中荷重（kN）　例　1/2,10 設備",
                        Shape::Distributed => {
                            "始点,終点,始端強度,終端強度（kN/m）　例　i500,j500,2,4"
                        }
                        Shape::Uniform => "強度（kN/m）　例　2.4 間仕切",
                    }));
                }
                box_ = box_
                    .child(bold("手入力荷重"))
                    .child(button("＋ 新規", P::Row(None), form.row.is_none()).w_full());
                for (i, text) in list {
                    box_ = box_.child(button(&text, P::Row(Some(i)), form.row == Some(i)).w_full());
                }
                if form.row.is_some() {
                    box_ = box_.child(button("選んだ荷重を削除", P::Delete, form.delete));
                }
            }
            box_ = box_.child(tip(input));
        }
        if t == Tool::Edge {
            box_ = box_.child(self.floor_fields(t, input));
        }
        if t == Tool::Splice {
            if e.mode != editing::splice::GROUP {
                box_ = box_.child(choices(&["位置", "i 端", "中央", "j 端"]));
                if let Some(i) = s.selected {
                    let m = &s.project.members[i];
                    if e.mode == 0 {
                        box_ = box_.child(
                            row()
                                .child(btn("i 端から", SpliceOrigin("i"), false).flex_1())
                                .child(btn("中央", SpliceOrigin("mid"), false).flex_1())
                                .child(btn("j 端から", SpliceOrigin("j"), false).flex_1()),
                        );
                        if m.kind == "大梁" {
                            box_ = box_.child(
                                row()
                                    .child(btn("i 柱面から", SpliceOrigin("fi"), false).flex_1())
                                    .child(btn("j 柱面から", SpliceOrigin("fj"), false).flex_1()),
                            );
                        }
                    }
                    if e.mode > 0 {
                        box_ = box_.child(bold(format!(
                            "{}　{}　継手仕様",
                            s.project.mark(m),
                            s.project.size(m, e.mode - 1)
                        )));
                    } else if let Ok(id) = editing::splice::primary(&s.project, m)
                        && let Some(row) = s.project.splice_mm.get(&id)
                    {
                        match row {
                            Ok(values) => {
                                for &x in values {
                                    box_ = box_.child(tip(&format!(
                                        "i + {x:.1} mm　{}",
                                        editing::splice::description(&s.project, m, x)
                                    )));
                                }
                            }
                            Err(message) => box_ = box_.child(tip(message)),
                        }
                    }
                }
            }
            box_ = box_
                .child(tip(input))
                .child(row().child(btn("入力を消去", Clear, false)).child(btn(
                    "登録を解除",
                    RemoveSetting,
                    input == "clear",
                )))
                .child(tip(
                    "作図用です。継手耐力・異断面間の仕様選定は未検定です。",
                ));
        }
        if let Tool::Attribute(a) = t {
            box_ = box_.child(tip(&e.fields.caption));
            if a == Property::FloorBars {
                let fixed = e.fields.checked[0];
                box_ = box_.child(
                    btn(
                        if fixed {
                            "✓ 周辺固定・等分布荷重（押して解除）"
                        } else {
                            "周辺固定・等分布荷重を指定"
                        },
                        Check(0),
                        fixed,
                    )
                    .w_full(),
                );
                if fixed {
                    box_ = box_.child(row().children(
                        [SlabSpanBasis::BeamCenter, SlabSpanBasis::Clear].map(|basis| {
                            btn(basis.label(), FloorSpan(basis), basis == e.fields.slab_span)
                                .flex_1()
                        }),
                    ));
                    box_ = box_.child(tip(
                        "選択したスパンで短手を決めます。同寸法の場合はXが短手です。",
                    ));
                    box_ = box_.child(btn("全箇所", Choice(6), e.mode == 6).w_full());
                    for (i, name) in FixedSlabReinforcement::POSITIONS.iter().enumerate() {
                        let bars = e.fields.slab_bars[i]
                            .map_or_else(|| "未選択".into(), |b| b.to_string());
                        box_ = box_.child(
                            btn(&format!("{name}　{bars}"), Choice(i), e.mode == i).w_full(),
                        );
                    }
                    let bars = e.fields.slab_bars;
                    let selected = if e.mode == 6 {
                        bars[0].filter(|b| bars.iter().all(|x| *x == Some(*b)))
                    } else {
                        bars[e.mode]
                    };
                    box_ = box_.child(
                        row().flex_wrap().children(
                            SlabBars::choices()
                                .map(|b| btn(&b.to_string(), FloorPreset(b), selected == Some(b))),
                        ),
                    );
                    box_ = box_.child(tip("交互@100は各径@200。外側中心30 mm、長期195 N/mm²。固定度が不足すると中央曲げを過小評価します。"));
                }
            } else if a == Property::Cuts {
                box_ = box_.child(
                    row().flex_wrap().children(
                        e.fields
                            .labels
                            .iter()
                            .enumerate()
                            .map(|(i, label)| btn(label, Choice(i), i == e.mode)),
                    ),
                );
                for (j, pair) in editing::wall::CUTS.chunks(2).enumerate() {
                    box_ = box_.child(row().my(px(2.)).children(pair.iter().enumerate().map(
                        |(k, name)| {
                            let i = j * 2 + k;
                            btn(name, Check(i), e.fields.checked[i]).flex_1()
                        },
                    )));
                }
            } else if matches!(
                a,
                Property::Slit | Property::Support(_) | Property::PostEnd(_)
            ) {
                if matches!(a, Property::PostEnd(_)) {
                    box_ = box_.child(
                        row().children(
                            [
                                ("剛接", [true; 6]),
                                ("ピン", [true, true, true, false, false, false]),
                                ("鉛直滑り", [false, true, true, false, false, false]),
                            ]
                            .map(|(label, mask)| {
                                btn(label, PostPreset(mask), e.fields.checked[..6] == mask).flex_1()
                            }),
                        ),
                    );
                }
                for (j, chunk) in e.fields.labels.chunks(2).enumerate() {
                    box_ = box_.child(row().my(px(2.)).children(chunk.iter().enumerate().map(
                        |(k, label)| {
                            let i = 2 * j + k;
                            let checked = e.fields.checked[i];
                            btn(
                                &format!("{} {label}", if checked { "✓" } else { "　" }),
                                Check(i),
                                checked,
                            )
                            .flex_1()
                        },
                    )))
                }
            } else {
                for (j, chunk) in e.fields.labels.chunks(2).enumerate() {
                    box_ = box_.child(row().my(px(2.)).children(chunk.iter().enumerate().map(
                        |(k, label)| {
                            let i = 2 * j + k;
                            btn(label, Choice(i), i == e.mode).flex_1()
                        },
                    )))
                }
            }
            if a == Property::Opening {
                let mut seen = std::collections::BTreeSet::new();
                for (i, layout) in p.model().wall_layouts.iter().enumerate() {
                    for (j, attr) in layout.openings.iter().enumerate() {
                        if attr.mark.is_empty() || !seen.insert(&attr.mark) {
                            continue;
                        }
                        if let Some(o) = p
                            .model()
                            .wall_plate(layout.id)
                            .and_then(|w| w.openings.get(j))
                        {
                            box_ = box_.child(
                                btn(
                                    &format!("{}　{} × {} mm を使用", attr.mark, o.width, o.height),
                                    OpeningMark(i, j),
                                    false,
                                )
                                .w_full(),
                            );
                        }
                    }
                }
            }
            if matches!(
                a,
                Property::Opening
                    | Property::ShearArea
                    | Property::Buckling
                    | Property::BraceJoint
                    | Property::Support(_)
                    | Property::SlitFactors
                    | Property::Bars
                    | Property::Strip
                    | Property::PostShare
                    | Property::Rectangles
                    | Property::WallLoads
            ) || (a == Property::Pier && e.mode != 0)
                || (a == Property::Weight && e.mode == 4)
                || (a == Property::Alignment && e.mode == 1)
                || (a == Property::Zone && e.mode == 0)
            {
                box_ = box_
                    .child(tip(input))
                    .child(btn("入力を消去", Clear, false));
            }
            if (a == Property::Opening && e.mode != 0)
                || matches!(a, Property::Bars | Property::Rectangles)
            {
                box_ = box_.child(btn(
                    match a {
                        Property::Opening => "この開口と付属する補強筋・スリットを削除",
                        Property::Bars => "補強筋を未指定に戻す",
                        _ => "直接配置を解除",
                    },
                    RemoveSetting,
                    input == "clear",
                ));
            }
        }
        if t == Tool::Repair {
            for (i, r) in e.repairs.iter().enumerate() {
                box_ = box_.child(
                    btn(
                        &format!(
                            "#{} 節点{} → #{}　{:.2} mm",
                            r.end.source.0,
                            r.end.node.0,
                            r.end.host.0,
                            sepika_app::geometry::vec3::dist(r.end.old_mm, r.end.new_mm)
                        ),
                        RepairRow(i),
                        r.checked,
                    )
                    .w_full()
                    .text_size(px(12.)),
                );
            }
        }
        if t == Tool::Brace {
            box_ = box_
                .child(tip(&format!(
                    "鉛直 {} ／ 水平 {}　変更例 marks BR HBR　新規登録時に採番",
                    s.brace_marks.vertical, s.brace_marks.horizontal
                )))
                .child(choices(&["単独", "X形", "V形", "逆V形"]));
            box_ =
                box_.child(
                    row().children(editing::brace::SHAPES[2..].iter().enumerate().map(
                        |(k, shape)| btn(shape.label(), Choice(4 + k), e.mode == 4 + k).flex_1(),
                    )),
                );
            if let Some(first) = e.first_brace {
                box_ = box_.child(
                    btn(&format!("#{} とX形を組む", first.0), Choice(6), e.mode == 6).w_full(),
                );
            }
        }
        if t == Tool::Crossing {
            box_ = box_.child(choices(&["組を設定", "組を解除"]))
        }
        if (t == Tool::Crossing && e.mode == 0) || (t == Tool::Brace && matches!(e.mode, 1 | 6)) {
            box_ = box_.child(
                btn(
                    if e.targets[0] {
                        "力の伝達　接続"
                    } else {
                        "力の伝達　非接続"
                    },
                    Toggle(0),
                    e.targets[0],
                )
                .w_full(),
            );
            if t == Tool::Brace || s.selection.iter().all(|&i| p.members[i].kind == "ブレース")
            {
                box_ = box_.child(
                    btn(
                        if e.targets[1] {
                            "座屈拘束　あり"
                        } else {
                            "座屈拘束　なし"
                        },
                        Toggle(1),
                        e.targets[1],
                    )
                    .w_full(),
                );
            }
        }
        if (t == Tool::Brace && matches!(e.mode, 1 | 6))
            || (t == Tool::Crossing
                && e.mode == 0
                && s.selection.iter().all(|&i| p.members[i].kind == "ブレース"))
        {
            if e.targets[0] {
                box_=box_.child(tip("交点は面内の力だけを伝達。水平構面の自重など、面外荷重が残ると解析を停止します。"));
            }
            box_=box_.child(tip("交点では自動短縮しません。各材の「座屈長さ」で指定した値は交差条件を変えても残ります。"));
        }
        if matches!(t, Tool::Attachment(_)) {
            box_ = box_.child(choices(&["位置を変更", "接続を解除"]))
        }
        if matches!(t, Tool::Girder | Tool::Brace) {
            box_ = box_.child(tip("材内は比率を保持。例 #12:i2400 ／ #12:1/3 ／ #12:X2"));
        }
        if t == Tool::Column {
            box_ = box_.child(choices(&["単独", "範囲一括"]));
        }
        if editing::arrangement::direction(t, e.mode).is_some() {
            box_ = box_.child(tip(
                "通り芯の交点で対角2点を指定。両端階を含み、柱は上端階で指定。新規節点は支点なし。",
            ));
        }
        if t == Tool::Girder {
            box_ = box_.child(choices(&["単独", "通り一括"])).child(
                row().children(
                    ["範囲 X", "範囲 Y", "範囲 XY"]
                        .into_iter()
                        .enumerate()
                        .map(|(i, n)| btn(n, Choice(i + 2), e.mode == i + 2).flex_1()),
                ),
            );
            if e.mode == 1 {
                box_ = box_.child(tip(
                    "同じ高さの既存節点を2点指定。間にある各節点で区切り、別々の梁を作ります。",
                ))
            }
        }
        if t == Tool::New {
            box_ = box_
                .child(bold("新規物件"))
                .child(choices(&["柱＋梁", "柱のみ", "格子", "空の建物"]))
                .child(btn("＋ 現物件に架構を追加", Choice(4), e.mode >= 4).w_full());
            if e.mode >= 4 {
                box_ = box_
                    .child(
                        row()
                            .child(btn("重複で停止", Choice(4), e.mode == 4).flex_1())
                            .child(btn("既存材を除外", Choice(5), e.mode == 5).flex_1()),
                    )
                    .child(tip(
                        "原点X,Y / Xスパン / Yスパン / 下階,上階 / 柱符号,大梁符号",
                    ))
                    .child(tip("例 6000,0 / 4000 / 6000 / 1F,2F / C1,G1"))
                    .child(tip("未割当は - 。下階の梁も作成。新規支点は作成しません。"))
                    .child(tip(input));
            } else {
                let note = if e.mode == 3 {
                    "階・通り芯・見本断面のみ。節点と支点はありません。作図後に基礎・支点を設定してください。"
                } else {
                    "各階 ΔSL 0 mm、最下階 FL 0 mm、最下階支点ピン。床・壁は未配置です。"
                };
                box_ = box_
                    .child(bold("スパン・階高（mm）"))
                    .child(tip(input))
                    .child(btn("入力を消去",Clear,false))
                    .child(tip(note))
                    .child(tip("見本断面は鋼材、S1（Fc21・150 mm）、EW1（Fc21・180 mm、縦横 SD295 D10@200 単筋）です。"));
            }
        }
        if matches!(t, Tool::Slab | Tool::Wall) {
            box_ = box_.child(choices(&["割当", "版なし", "未設定"]));
            if t == Tool::Slab {
                box_ = box_.child(btn("スポイト", Sample, e.floors.eyedropper));
                if e.floors.eyedropper {
                    box_ = box_.child(tip("取得元の床板を選択"))
                }
                if let Some(p) = &e.floors.sample {
                    box_ = box_.child(tip(&format!(
                        "取得済　{}　仕上げ {} kN/m²　{}　高さ・配筋は複写しません",
                        loads::usage_label(p.usage),
                        loads::area_load_label(p.finish_intensity()),
                        editing::floors::distribution(p)
                    )));
                }
            }
        }
        if matches!(t, Tool::Ends | Tool::Offset | Tool::Profile) {
            box_ = box_.child(choices(&["i 端", "j 端", "両端"]));
            if let Some(i) = s.selected
                && let [a, b] = p.members[i].reference[..]
            {
                for (j, ax) in p.axes.iter().enumerate() {
                    if ax.contains(a) != ax.contains(b) {
                        box_ = box_.child(
                            btn(&format!("{}端", ax.name), Choice(3 + j), e.mode == 3 + j).w_full(),
                        )
                    }
                }
            }
        }
        if t == Tool::Profile {
            let mut labels = vec!["端部断面長", "ハンチ長"];
            if e.target == 3 {
                labels.push("偏心量")
            }
            labels.push("端部寸法");
            for (index, label) in labels.into_iter().enumerate() {
                let value = if input == "clear" {
                    None
                } else {
                    input.split_whitespace().nth(index)
                };
                let active = e.profile_field.is_some_and(|(at, _)| at == index);
                box_ = box_.child(
                    btn(
                        &format!("{label}　{}", value.unwrap_or("…")),
                        ProfileField(index),
                        active,
                    )
                    .w_full()
                    .my(px(1.))
                    .text_size(px(12.)),
                );
            }
            let face = e.targets[0];
            box_ = box_
                .child(bold("長さの起点"))
                .child(
                    btn(
                        if face {
                            "柱フェース"
                        } else {
                            "柱芯・材端"
                        },
                        Toggle(0),
                        face,
                    )
                    .w_full(),
                )
                .child(bold("端部の揃え"))
                .child(
                    row().children(
                        ["上端", "中心", "下端", "偏心"]
                            .into_iter()
                            .enumerate()
                            .map(|(n, label)| btn(label, Target(n), n == e.target).flex_1()),
                    ),
                )
                .child(tip(if e.target == 3 {
                    "端部断面長　ハンチ長　偏心量（上向き正 mm）　寸法"
                } else {
                    "端部断面長　ハンチ長　寸法（省略で割当断面）"
                }))
                .child(tip(
                    "各欄を選択して入力。長さは mm・1/6・15% など。比率は全長基準。",
                ))
                .child(tip(if e.target == 3 {
                    "例　900 600 -75"
                } else {
                    "例　900 600"
                }));
            if let Ok((_, labels, dims)) = editing::dimensions(s) {
                box_ = box_.child(tip(&format!("寸法 mm　{labels}　中央 {dims}")));
            }
            box_ = box_.child(row().child(btn("入力を消去", Clear, false)).child(btn(
                "条件解除",
                RemoveSetting,
                input == "clear",
            )));
        }
        if t == Tool::Resize
            && let Ok((sec, labels, _)) = editing::dimensions(s)
        {
            if editing::story_resize_member(s).is_some() {
                box_ = box_.child(choices(&["共有先すべて", "選択階のみ"]));
            }
            let scope = if e.mode == 1 {
                format!(
                    "{} の {} が対象です。別断面を指定した端部は維持します。",
                    p.story(&p.members[s.selected.unwrap()]),
                    sec.name
                )
            } else {
                "階を問わず、この断面を使う部材と端部を変更します。".into()
            };
            box_ = box_
                .child(bold(sec.display_name()))
                .when(sec.frame_use != Some(FrameSectionUse::Wall), |b| {
                    b.child(
                        btn("規格寸法・詳細編集", Library(sections::Pick::Change), false).w_full(),
                    )
                })
                .child(tip(&scope))
                .child(tip(labels))
                .child(tip(input))
                .child(btn("寸法を消去", Clear, false));
        }
        if matches!(t, Tool::Beam | Tool::Post) {
            if t == Tool::Post {
                box_=box_.child(row().children([("荷重のみ伝達",false),("柱として解析",true)].map(|(label,on)|btn(label,PostMode(on),e.frame_post==on).flex_1())))
                .child(tip(if e.frame_post{"上下の梁に節点を設け、柱断面で解析。初期は両端剛接。配置後に各端の接続を変更できます。"}else{"壁面内の荷重と自重を伝達。配置後に下端負担率を指定してください。"}))
                .child(tip("1本だけ置くときは X（同じなら Y）の小さい側からの距離 mm を入力し、領域を選択。空欄で等分。"))
                .child(tip(input)).child(btn("距離を消去",Clear,false));
            }
            box_ = box_.child(bold("等分数")).child(row().children(
                (2..=5).map(|n| btn(&format!("1/{n}"), Choice(n), e.mode == n).flex_1()),
            ));
            if t == Tool::Beam {
                box_ = box_.child(self.floor_fields(t, input));
            }
        }
        if t == Tool::Copy {
            box_ = box_.child(self.transfer_fields());
        }
        if t == Tool::Grid {
            box_ = box_.child(self.grid_fields());
        }
        if t == Tool::Geometry {
            box_ = box_.child(self.geometry_fields(input));
        }
        if matches!(t, Tool::Column | Tool::Girder | Tool::Brace) && e.mode == 0 {
            box_ = box_.child(self.hold_fields());
        }
        if matches!(
            t,
            Tool::Assign
                | Tool::Ends
                | Tool::Offset
                | Tool::Delete
                | Tool::Resize
                | Tool::Duplicate
        ) {
            box_ = box_.child(tip(&s.summary()))
        }
        if matches!(t, Tool::Transform(_) | Tool::Move) {
            box_ = box_.child(self.transform_controls(t));
        }
        if t.line() && e.drawing() {
            box_ = box_.child(self.drawing_controls()).child(
                div()
                    .text_size(px(12.))
                    .child("座標 X,Y,Z　平面 uv U,V　相対は先頭に @　節点 #番号"),
            );
            for (name, q) in [
                ("始点", e.first),
                ("始点②", e.second_start.as_ref().map(|q| q.0)),
                (
                    if e.first.is_none() {
                        "候補"
                    } else if e.second_start.is_some() {
                        "取付点"
                    } else {
                        "終点"
                    },
                    e.end.or(e.hover),
                ),
            ] {
                if let Some(q) = q {
                    let [x, y, z] = q.mm;
                    box_ = box_
                        .child(bold(format!("{name}　{x:.1}, {y:.1}, {z:.1}")).text_size(px(12.)));
                }
            }
        }
        if t.line() || t.area() {
            box_ = box_.child(
                row()
                    .my(px(6.))
                    .child(btn("入力を解除", Clear, false))
                    .when(e.can_back_point() && !self.compact, |d| {
                        d.child(btn("1点戻す", BackPoint, false))
                    })
                    .child(spacer())
                    .when(
                        !matches!(t, Tool::Transform(_)) && (t != Tool::Brace || e.mode == 0),
                        |d| d.child(btn("連続", Continuous, e.continuous)),
                    ),
            );
        }
        if !self.compact && !e.draft.text.is_empty() {
            box_ = box_.child(preview())
        }
        let caption = if matches!(t, Tool::Transform(_)) && !e.drawing() {
            if self.compact {
                "対象を決定"
            } else {
                "対象を決定　Enter"
            }
        } else if t == Tool::Repair && e.repairs.is_empty() {
            "候補を検索"
        } else if t == Tool::New && e.mode < 4 {
            "作成"
        } else if e.draft.ops.is_empty() {
            "プレビュー"
        } else {
            if self.compact {
                "確定"
            } else {
                "確定　Enter"
            }
        };
        box_ = box_.child(
            btn(caption, Apply, true)
                .w_full()
                .when(!self.compact, |b| b.h(px(32.)))
                .my(px(5.)),
        );
        if let Some(u) = e.usage(s)
            && !(matches!(t, Tool::Slab | Tool::Wall) && e.mode != 0)
        {
            box_ = box_.child(bold("断面・符号").mt(px(7.)).mb(px(5.)));
            if u != FrameSectionUse::Wall && e.draft.ops.is_empty() {
                box_ = box_.child(
                    btn("＋ 断面を登録", Library(sections::Pick::Add), false)
                        .w_full()
                        .mb(px(5.)),
                );
            }
            if !(matches!(t, Tool::Slab | Tool::Wall | Tool::Edge)
                || t == Tool::Post && e.frame_post)
            {
                box_ = box_.child(
                    btn(
                        if t == Tool::Ends {
                            "中央に従う"
                        } else {
                            "未割当"
                        },
                        Section(None),
                        e.section.is_none(),
                    )
                    .w_full(),
                )
            }
            for sec in p
                .model()
                .sections
                .iter()
                .filter(|sec| sec.frame_use == Some(u))
            {
                let mark = sec.display_name();
                let intent = if t == Tool::Wall && sec.name.starts_with("EW") {
                    "耐震壁　"
                } else if t == Tool::Wall && sec.name.starts_with('W') {
                    "雑壁等　"
                } else {
                    ""
                };
                let size = sec
                    .shape
                    .as_ref()
                    .map(|shape| shape.dimension_label())
                    .unwrap_or_else(|| format!("{}×{}", sec.depth, sec.width));
                box_ = box_.child(
                    btn(
                        &format!("{intent}{mark}　{size}"),
                        Section(Some(sec.id)),
                        e.section == Some(sec.id),
                    )
                    .w_full()
                    .text_size(px(12.))
                    .my(px(2.)),
                )
            }
        }
        box_
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn ブレース符号の候補と新規採番は伏図と軸組図で切り替わる() {
        let mut s = State::default();
        let mut e = Editor {
            tool: Some(Tool::Brace),
            ..Default::default()
        };
        for (view, mark, next) in [
            (View::Plan, "HBR1", "HBR2"),
            (View::Elevation, "BR1", "BR2"),
        ] {
            s.view = view;
            e.set_section_for_story(&s);
            assert_eq!(
                s.project.model().section(e.section.unwrap()).unwrap().name,
                mark
            );
            assert_eq!(sections::Form::new(&s, e.usage(&s)).name, next);
        }
        s.brace_marks = editing::brace::Marks::parse("marks VB HB").unwrap();
        assert_eq!(sections::Form::new(&s, e.usage(&s)).name, "VB1");
        assert!(editing::brace::Marks::parse("marks BR BR").is_err());
    }
    #[test]
    fn ハンチ長だけを再入力しても端部断面長と断面寸法を維持する() {
        let mut editor = Editor {
            tool: Some(Tool::Profile),
            profile_field: Some((1, true)),
            ..Default::default()
        };
        let mut command = "1/6 600 650,200,10,16,13".to_owned();
        for key in ["7", "5", "0", "0", ""] {
            assert!(editor.edit_field(&mut command, key));
        }
        assert_eq!(command, "1/6 750 650,200,10,16,13");
        editor.edit_field(&mut command, " ");
        editor.edit_field(&mut command, "");
        assert_eq!(command, "1/6 750");
    }
}
