use crate::project::{Member, Project};
use sepika_app::geometry::Frame as Slice;
use std::collections::BTreeSet;
#[derive(Clone, Copy, PartialEq, Debug, Default, serde::Serialize, serde::Deserialize)]
pub struct Camera {
    pub pan: [f32; 2],
    pub turn: f32,
    pub tilt: f32,
    pub zoom_log: f32,
    #[serde(default)]
    pub perspective: bool,
}

impl Camera {
    pub fn zoom(&self) -> f32 {
        self.zoom_log.exp()
    }

    pub fn scale_at(&mut self, anchor: [f32; 2], amount: f32) {
        let old = self.zoom();
        self.zoom_log = (self.zoom_log + amount).clamp(-1.8, 2.8);
        let k = self.zoom() / old;
        for (v, a) in self.pan.iter_mut().zip(anchor) {
            *v = a + (*v - a) * k;
        }
    }

    pub fn drag(&mut self, view: View, delta: [f32; 2], shift: bool, ctrl: bool, anchor: [f32; 2]) {
        if ctrl {
            self.scale_at(anchor, -delta[1] * 0.01);
        } else if view == View::Orbit && !shift {
            self.turn += delta[0] * 0.012;
            self.tilt = (self.tilt + delta[1] * 0.008).clamp(-0.36, 0.92);
        } else {
            self.pan[0] += delta[0];
            self.pan[1] += delta[1];
        }
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum View {
    Plan,
    Orbit,
    Elevation,
}
impl View {
    pub const ALL: [Self; 3] = [Self::Plan, Self::Orbit, Self::Elevation];
    pub fn title(self) -> &'static str {
        ["伏図", "立体図", "軸組図"][self as usize]
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Layout {
    Standard,
    Orbit,
    Pair,
    Triple,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Dock {
    Calculation,
    Output,
    Command,
    Members,
    Messages,
    Review,
    Sections,
    Palette,
    Help,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rect {
    pub x: f32,
    pub y: f32,
    pub w: f32,
    pub h: f32,
}
impl Rect {
    pub fn center(self) -> [f32; 2] {
        [self.x + self.w / 2., self.y + self.h / 2.]
    }
    pub fn contains(self, p: [f32; 2]) -> bool {
        p[0] >= self.x && p[0] < self.x + self.w && p[1] >= self.y && p[1] < self.y + self.h
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Frame {
    pub panes: Vec<(View, Rect)>,
    pub top: f32,
    pub bottom: f32,
    pub nav: f32,
    pub inspector: f32,
}

impl Frame {
    pub fn reserve_dock(&mut self, h: f32, height: f32) {
        self.bottom = h - FOOT - DOCK_TAB - height;
        for (_, r) in &mut self.panes {
            r.h = self.bottom - r.y;
        }
    }
}

pub const SHEET_HEADER: f32 = 38.;
pub const HEADER: f32 = 148.;
pub const FOOT: f32 = 58.;
pub const DOCK_TAB: f32 = 32.;
pub const THEMES: [&str; 3] = ["若葉", "藍", "胡桃"];
pub const STAGES: [&str; 6] = ["建物入力", "荷重", "解析", "解析結果", "断面算定", "出力"];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Selection {
    Replace,
    Add,
    Remove,
    Segment(usize),
}
impl Selection {
    pub fn modifiers(shift: bool, ctrl: bool) -> Self {
        match (shift, ctrl) {
            (true, true) => Self::Segment(0),
            (true, false) => Self::Add,
            (false, true) => Self::Remove,
            _ => Self::Replace,
        }
    }
}

pub use sepika_app::diagram_view::ForceComponent;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Plot {
    Force(ForceComponent),
    Deformation,
    Reaction(usize),
}

impl Plot {
    pub fn scale(step: i8) -> f64 {
        2_f64.powi(step.into())
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::Force(c) => c.label(),
            Self::Deformation => "変形",
            Self::Reaction(i) => ["Fx", "Fy", "Fz", "Mx", "My", "Mz"][i],
        }
    }
    pub fn unit(self) -> &'static str {
        match self {
            Self::Force(c) => c.unit(),
            Self::Deformation => "mm",
            Self::Reaction(i) => {
                if i < 3 {
                    "kN"
                } else {
                    "kN·m"
                }
            }
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Layer {
    Building,
    Input,
    Overlay,
    Prepared,
}
impl Layer {
    pub fn label(self) -> &'static str {
        match self {
            Self::Building => "建物",
            Self::Input => "解析モデル",
            Self::Overlay => "重ね",
            Self::Prepared => "準備後のモデル",
        }
    }
}

pub(crate) struct SavedSelection {
    ids: BTreeSet<usize>,
    current: Option<usize>,
    segment: bool,
    part: usize,
    mpc: Option<usize>,
    cursor_mm: Option<f64>,
    ratio_xi: Option<f64>,
    detail: bool,
}

#[derive(Default, Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum MemberStyle {
    #[default]
    Axis,
    Outline,
    Solid,
}
impl MemberStyle {
    pub fn label(self) -> &'static str {
        match self {
            Self::Axis => "芯線",
            Self::Outline => "輪郭",
            Self::Solid => "立体",
        }
    }
    pub fn next(self, view: View) -> Self {
        match self {
            Self::Axis => Self::Outline,
            Self::Outline if view == View::Orbit => Self::Solid,
            _ => Self::Axis,
        }
    }
}
pub struct State {
    pub cad: crate::cad::Settings,
    pub brace_marks: crate::editing::brace::Marks,
    pub(crate) before_pick: Option<SavedSelection>,
    pub project: Project,
    pub axis: usize,
    pub plan: Option<Slice>,
    pub elevation: Option<Slice>,
    pub selection: BTreeSet<usize>,
    pub hover: Option<usize>,
    pub through: bool,
    pub styles: [MemberStyle; 3],
    pub show_constraints: bool,
    pub show_supports: bool,
    pub rigidity: Option<usize>,
    pub mpc: Option<usize>,
    pub segment: bool,
    pub part: usize,
    pub theme: usize,
    pub paper: usize,
    pub grid: usize,
    pub ink: usize,
    pub layout: Layout,
    pub view: View,
    pub dual: bool,
    pub nav: bool,
    pub inspect: bool,
    pub dock: Dock,
    pub section_drawing: bool,
    pub expanded: bool,
    pub stage: usize,
    pub plot: Plot,
    pub short_checks: bool,
    pub ratio_xi: Option<f64>,
    pub plot_step: i8,
    pub plot_values: bool,
    pub sources_open: bool,
    pub detail: bool,
    pub cursor_mm: Option<f64>,
    pub weak_axis: bool,
    pub level: usize,
    pub layer: Layer,
    pub cameras: [Camera; 3],
    pub selected: Option<usize>,
    pub tab: usize,
    pub labels: bool,
    pub dimensions: bool,
}

impl Default for State {
    fn default() -> Self {
        let project = Project::example();
        let mut s = Self {
            plan: project.plan(2),
            elevation: project.elevation(6),
            axis: 6,
            project,
            before_pick: None,
            cad: Default::default(),
            brace_marks: Default::default(),
            selection: Default::default(),
            hover: None,
            through: false,
            styles: Default::default(),
            show_constraints: true,
            show_supports: true,
            rigidity: None,
            mpc: None,
            segment: false,
            part: 0,
            theme: 0,
            paper: 0,
            grid: 0,
            ink: 0,
            layout: Layout::Standard,
            view: View::Plan,
            dual: false,
            nav: true,
            inspect: true,
            dock: Dock::Command,
            section_drawing: false,
            expanded: false,
            stage: 0,
            short_checks: false,
            ratio_xi: None,
            plot: Plot::Force(ForceComponent::Mz),
            plot_step: 0,
            plot_values: true,
            sources_open: false,
            detail: true,
            cursor_mm: None,
            weak_axis: false,
            level: 2,
            layer: Layer::Building,
            cameras: [Camera::default(); 3],
            selected: None,
            tab: 0,
            labels: true,
            dimensions: true,
        };
        if let Some(i) = s
            .project
            .members
            .iter()
            .position(|m| m.reference == [[6000., 12000., 7200.], [15000., 12000., 7200.]])
        {
            s.select([i], Selection::Replace);
        }
        s
    }
}

impl State {
    pub fn set_layout(&mut self, l: Layout) {
        self.layout = l;
        self.view = if l == Layout::Orbit {
            View::Orbit
        } else {
            View::Plan
        };
        self.dual = matches!(l, Layout::Pair | Layout::Triple);
        self.nav = l != Layout::Orbit;
        self.inspect = true;
        self.expanded = false;
        self.dock = if l == Layout::Pair {
            Dock::Members
        } else {
            Dock::Command
        };
    }

    pub fn frame(&self, w: f32, h: f32) -> Frame {
        let nav = if self.nav {
            if w >= 1160. { 166. } else { 137. }
        } else {
            0.
        };
        let inspector = if self.inspect && (self.show_detail() || self.stage == 4 && self.detail) {
            (w * 0.35).clamp(348., 540.)
        } else if self.inspect {
            if w >= 1160. { 233. } else { 208. }
        } else {
            0.
        };
        let bottom = if self.expanded {
            HEADER
        } else {
            h - FOOT
                - DOCK_TAB
                - match self.dock {
                    Dock::Command => 32.,
                    Dock::Sections if self.section_drawing => 232.,
                    Dock::Members | Dock::Sections => 110.,
                    Dock::Help | Dock::Palette => 88.,
                    Dock::Messages => 66.,
                    Dock::Calculation | Dock::Output => 205.,
                    Dock::Review => 185.,
                }
        };
        let mut panes = Vec::new();
        if !self.expanded {
            let count = if self.layout == Layout::Triple {
                3
            } else if self.dual {
                2
            } else {
                1
            };
            let width = (w - nav - inspector) / count as f32;
            let rect = Rect {
                x: nav + 1.,
                y: HEADER + SHEET_HEADER,
                w: width - 2.,
                h: bottom - HEADER - SHEET_HEADER,
            };
            panes.push((self.view, rect));
            if count == 3 {
                for (j, v) in View::ALL
                    .into_iter()
                    .filter(|&v| v != self.view)
                    .enumerate()
                {
                    panes.push((
                        v,
                        Rect {
                            x: rect.x + (j + 1) as f32 * width,
                            ..rect
                        },
                    ));
                }
            } else if count == 2 {
                let other = if self.view == View::Orbit {
                    View::Plan
                } else {
                    View::Orbit
                };
                panes.push((
                    other,
                    Rect {
                        x: rect.x + width,
                        ..rect
                    },
                ));
            }
        }
        Frame {
            panes,
            top: HEADER,
            bottom,
            nav,
            inspector,
        }
    }

    pub fn check_period(&self) -> &'static str {
        if self.short_checks {
            "短期"
        } else {
            "長期"
        }
    }
    pub fn ratios(&self) -> Option<&sepika_app::app::ratio_preview::PeriodChecks> {
        if self.stage != 4 {
            return None;
        }
        self.current_checks()
    }
    fn current_checks(&self) -> Option<&sepika_app::app::ratio_preview::PeriodChecks> {
        let report = self.project.ratios.as_ref()?.as_ref().ok()?;
        Some(if self.short_checks {
            &report.short
        } else {
            &report.long
        })
    }
    pub fn active_plot(&self) -> Option<Plot> {
        (self.stage == 3 && self.project.linear.is_some()).then_some(self.plot)
    }
    pub fn member_ratios(
        &self,
        index: usize,
    ) -> Option<&sepika_app::app::ratio_preview::MemberRatios> {
        if self.stage != 4 {
            return None;
        }
        self.current_member_checks(index)
    }
    fn current_member_checks(
        &self,
        index: usize,
    ) -> Option<&sepika_app::app::ratio_preview::MemberRatios> {
        let period = self.current_checks()?;
        let elem = self.project.members[index].element?;
        period.members.get(&self.project.model().elements[elem].id)
    }
    pub fn check_summary(&self, index: usize) -> String {
        if self.project.members[index].element.is_none() {
            return "主架構の一括検定対象外".into();
        }
        let Some(period) = self.current_checks() else {
            return if matches!(self.project.ratios, Some(Err(_))) {
                "検定停止".into()
            } else {
                "未検定".into()
            };
        };
        let Some(member) = self.current_member_checks(index) else {
            return if !period.failures.is_empty() {
                "未検定（組合せエラー）"
            } else if period.combinations.is_empty() {
                "対象組合せなし"
            } else {
                "検定結果なし"
            }
            .into();
        };
        let peak = &member.peak;
        let mut text = peak.verdict.to_string();
        if peak.ratio.is_some() {
            text.push_str(&format!("　{}", crate::scene::results::ratio_text(peak)));
        }
        if !period.failures.is_empty() {
            text.push_str("　未検定の組合せあり");
        }
        text
    }
    pub fn gravity_trace(&self) -> Option<&sepika_app::analysis::GravityTrace> {
        self.project
            .linear
            .as_ref()
            .filter(|_| self.stage == 3)?
            .gravity_trace()
    }
    pub fn show_envelope(&self) -> bool {
        self.project
            .linear
            .as_ref()
            .is_some_and(|p| p.envelope.is_some())
    }
    pub fn result_label(&self) -> String {
        let Some(preview) = &self.project.linear else {
            return String::new();
        };
        if self.show_envelope() {
            return "短期 ± 包絡".into();
        }
        let item = &preview.single.sources[preview.single.active];
        format!("{}　{}", duration_label(item.duration), item.name)
    }
    pub fn show_detail(&self) -> bool {
        self.detail
            && self.active_plot().is_some()
            && self.selected.is_some_and(|i| {
                self.project.members[i].element.is_some_and(|index| {
                    let id = self.project.model().elements[index].id;
                    self.project
                        .linear
                        .as_ref()
                        .is_some_and(|p| p.single.response.members.contains_key(&id))
                })
            })
    }
    pub fn load(&mut self, p: Project) {
        self.cad = Default::default();
        self.brace_marks = Default::default();
        self.commit_pick();
        self.sources_open = false;
        self.stage = 0;
        self.plot_step = 0;
        self.project = p;
        self.rigidity = None;
        self.layer = Layer::Building;
        self.cameras = Default::default();
        self.hover = None;
        self.select([], Selection::Replace);
        self.set_level(1.min(self.project.model().stories.len().saturating_sub(1)));
        self.set_layout(Layout::Standard);
        if !self
            .project
            .members
            .iter()
            .any(|m| self.visible(m, View::Plan))
            && let Some(level) = self
                .project
                .model()
                .stories
                .iter()
                .position(|s| self.project.members.iter().any(|m| m.story == Some(s.id)))
        {
            self.set_level(level)
        }
        self.set_axis(0);
        if !self
            .project
            .members
            .iter()
            .any(|m| self.visible(m, View::Elevation))
            && let Some(i) = self.project.axes.iter().position(|a| {
                self.project
                    .members
                    .iter()
                    .any(|m| self.project.on_axis(m, a))
            })
        {
            self.set_axis(i)
        }
        self.expanded = false;
    }
    pub fn set_level(&mut self, i: usize) {
        self.level = i;
        self.plan = self.project.plan(i);
    }
    pub fn set_axis(&mut self, i: usize) {
        self.axis = i;
        self.elevation = self.project.elevation(i);
    }
    pub fn prepared(&self) -> Option<&sepika_app::app::frame_review::PreparedFrame> {
        if self.layer == Layer::Prepared && self.stage == 2 {
            self.project.prepared()
        } else {
            None
        }
    }
    pub fn show_mpc(&mut self, index: usize) -> String {
        let Some(frame) = self.project.prepared() else {
            return "先に準備計算を実行してください".into();
        };
        let Some(row) = frame.mpcs.get(index) else {
            return format!(
                "多点拘束は {} 成分です。表示する番号を確認してください",
                frame.mpcs.len()
            );
        };
        let message = format!(
            "多点拘束 {}　対象節点 #{} {:?}　青線は縮約後の参照先",
            index + 1,
            row.target.0,
            row.dof
        );
        self.layer = Layer::Prepared;
        self.stage = 2;
        self.expanded = false;
        self.inspect = true;
        self.mpc = Some(index);
        message
    }

    pub fn view_layer(&self) -> Layer {
        if self.layer == Layer::Prepared && self.prepared().is_none() {
            Layer::Input
        } else {
            self.layer
        }
    }
    pub fn prepared_parts(
        &self,
        m: &Member,
    ) -> Option<&[sepika_app::app::frame_review::PreparedSegment]> {
        let frame = self.prepared()?;
        let id = self.project.model().elements.get(m.element?)?.id;
        frame.segments(id)
    }
    pub fn segment_count(&self, m: &Member) -> usize {
        if self.prepared().is_some() {
            self.prepared_parts(m).map_or(0, |parts| parts.len())
        } else {
            self.project.segments(m).len()
        }
    }
    pub fn displayed_segment(&self, m: &Member, i: usize) -> Option<[[f64; 3]; 2]> {
        if let Some(frame) = self.prepared() {
            let part = self.prepared_parts(m)?.get(i)?;
            return Some(frame.axis_mm(part));
        }
        self.project
            .segment_line(m, i, self.view_layer() != Layer::Input)
    }
    pub fn visible(&self, m: &Member, view: View) -> bool {
        let frame = match view {
            View::Plan => &self.plan,
            View::Elevation => &self.elevation,
            View::Orbit => &None,
        };
        self.visible_in(m, view, frame, self.level)
    }
    pub fn visible_in(&self, m: &Member, view: View, frame: &Option<Slice>, level: usize) -> bool {
        if let Some(mesh) = self.prepared()
            && self.prepared_parts(m).is_none()
            && !m.wall.is_some_and(|id| mesh.walls.contains_key(&id))
        {
            return false;
        }
        let Some(f) = frame else { return true };
        if let Some(i) = m.element {
            return f.elem_on[i];
        }
        if view == View::Plan {
            return m.story == Some(self.project.model().stories[level].id);
        }
        m.reference
            .iter()
            .all(|&p| self.project.axes[self.axis].contains(p))
    }
    pub fn pick_active(&self) -> bool {
        self.before_pick.is_some()
    }
    pub fn begin_pick(&mut self) {
        self.before_pick.get_or_insert_with(|| SavedSelection {
            ids: self.selection.clone(),
            current: self.selected,
            segment: self.segment,
            part: self.part,
            mpc: self.mpc,
            cursor_mm: self.cursor_mm,
            ratio_xi: self.ratio_xi,
            detail: self.detail,
        });
    }
    pub fn commit_pick(&mut self) {
        self.before_pick = None;
    }
    pub fn cancel_pick(&mut self) -> bool {
        let Some(saved) = self.before_pick.take() else {
            return false;
        };
        self.selection = saved.ids;
        self.selected = saved.current;
        self.segment = saved.segment;
        self.part = saved.part;
        self.mpc = saved.mpc.filter(|_| self.prepared().is_some());
        self.cursor_mm = saved.cursor_mm;
        self.ratio_xi = saved.ratio_xi;
        self.detail = saved.detail;
        true
    }
    pub fn select(&mut self, ids: impl IntoIterator<Item = usize>, mode: Selection) {
        self.cursor_mm = None;
        self.ratio_xi = None;
        self.detail = true;
        self.mpc = None;
        self.segment = matches!(mode, Selection::Segment(_));
        self.part = match mode {
            Selection::Segment(part) => part,
            _ => 0,
        };
        if matches!(mode, Selection::Replace | Selection::Segment(_)) {
            self.selection.clear();
            self.selected = None
        }
        for i in ids {
            if mode == Selection::Remove {
                self.selection.remove(&i);
            } else {
                self.selection.insert(i);
                self.selected = Some(i);
            }
        }
        if self.selected.is_some_and(|i| !self.selection.contains(&i)) {
            self.selected = self.selection.last().copied()
        }
        if self.segment
            && self.prepared().is_some()
            && self
                .selected
                .is_some_and(|i| self.project.members[i].plate())
        {
            self.segment = false;
        }
        if self.show_detail() || self.stage == 4 && self.selected.is_some() {
            self.inspect = true;
        }
    }
    pub fn describe(&self, i: usize) -> String {
        let p = &self.project;
        let m = &p.members[i];
        format!("{}　{} {}　{}", p.story(m), m.kind, p.mark(m), m.key)
    }
    pub fn summary(&self) -> String {
        match self.selected {
            Some(i) if self.selection.len() == 1 => format!(
                "{}　{}",
                self.describe(i),
                if self.segment {
                    format!("区間 {}", self.part + 1)
                } else {
                    "全体".into()
                }
            ),
            Some(i) => format!("{} 件選択　{}", self.selection.len(), self.describe(i)),
            None => "未選択".into(),
        }
    }
    pub fn locate(&mut self, i: usize) {
        let m = &self.project.members[i];
        let level = self
            .project
            .model()
            .stories
            .iter()
            .position(|s| Some(s.id) == m.story);
        let axis = self
            .project
            .axes
            .iter()
            .position(|a| self.project.on_axis(m, a));
        if let Some(j) = level
            && j != self.level
            && !self.visible(m, View::Plan)
        {
            self.set_level(j)
        }
        if let Some(j) = axis
            && j != self.axis
            && !self.visible(&self.project.members[i], View::Elevation)
        {
            self.set_axis(j)
        }
        if !self.dual && !self.visible(&self.project.members[i], self.view) {
            self.view = View::Orbit;
        }
    }
}

fn duration_label(duration: Option<sepika_app::design::LoadDuration>) -> &'static str {
    use sepika_app::design::LoadDuration;
    match duration {
        Some(LoadDuration::Long) => "長期",
        Some(LoadDuration::Short) => "短期",
        None => "未判定",
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn 選択の再開でも当初の区間を復元し確定した選択は戻さない() {
        let mut s = State::default();
        s.select([1], Selection::Segment(2));
        s.cursor_mm = Some(1520.);
        s.begin_pick();
        s.select([2], Selection::Replace);
        s.begin_pick();
        s.select([3], Selection::Add);
        assert!(s.cancel_pick());
        assert_eq!(s.selection, [1].into());
        assert_eq!(s.selected, Some(1));
        assert!(s.segment);
        assert_eq!(s.part, 2);
        assert_eq!(s.cursor_mm, Some(1520.));
        s.begin_pick();
        s.select([2], Selection::Replace);
        s.commit_pick();
        assert!(!s.cancel_pick());
        assert_eq!(s.selected, Some(2));
    }
    #[test]
    fn 選択の追加と除外は最後の有効な対象を残す() {
        let mut s = State::default();
        s.select([2, 3], Selection::Replace);
        s.select([3, 4], Selection::modifiers(true, false));
        assert_eq!(s.selection, [2, 3, 4].into());
        s.select([3, 4], Selection::modifiers(false, true));
        assert_eq!(s.selection, [2].into());
        assert_eq!(s.selected, Some(2));
        s.select([1], Selection::modifiers(true, true));
        assert!(s.segment);
        assert_eq!(s.selection, [1].into());
        s.select([], Selection::Replace);
        assert!(s.selected.is_none());
    }
    #[test]
    fn 物件を切り替えて梁を選ぶと三図が同じ梁を指す() {
        let mut s = State::default();
        let p = Project::open(
            std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
                .join("../sepika-app/tests/fixtures/full_model.ovika"),
        )
        .unwrap();
        s.load(p);
        assert!(s.selection.is_empty());
        assert!(
            s.project
                .members
                .iter()
                .any(|m| s.visible(m, View::Elevation))
        );
        s.set_layout(Layout::Triple);
        s.set_level(0);
        let i = s
            .project
            .members
            .iter()
            .position(|m| m.key == "#58")
            .unwrap();
        s.locate(i);
        s.select([i], Selection::Replace);
        assert_eq!(
            (s.project.level(s.level), s.project.axis(s.axis)),
            ("2FL", "Y3")
        );
        let f = s.frame(1280., 822.);
        assert_eq!(f.panes.len(), 3);
        for (view, rect) in f.panes {
            use crate::scene::{Key, Sheet};
            let key = Key::new(&s, view, rect, 0);
            let mut sheet = Sheet::new(&s, key, 0);
            let n = sheet.lines.len();
            sheet.highlight(&s);
            assert!(sheet.shapes.iter().any(|sh| sh.id == i));
            assert!(sheet.lines.len() > n);
            s.cameras[View::Plan as usize].pan = [100., 10.];
            assert_eq!(sheet.key == Key::new(&s, view, rect, 0), view != View::Plan);
        }
        s.set_level(0);
        assert!(!s.visible(&s.project.members[i], View::Plan));
        assert_eq!(s.selected, Some(i));
    }
    #[test]
    fn 伏図の柱芯で梁と重なる柱を選べる() {
        use crate::{
            pick,
            scene::{Key, Sheet},
        };
        let s = State::default();
        let (view, r) = s.frame(1280., 822.).panes[0];
        let sheet = Sheet::new(&s, Key::new(&s, view, r, 0), 0);
        let column = sheet
            .shapes
            .iter()
            .find(|shape| s.project.members[shape.id].kind == "柱")
            .unwrap();
        let center = column.points[0];
        assert_eq!(
            pick::point(&sheet.shapes, center, false),
            [column.id].into()
        );
        assert!(pick::point(&sheet.shapes, center, true).len() >= 3);
    }
    #[test]
    fn 最小画面でも二図が重ならず部材表が収まる() {
        let mut s = State::default();
        s.set_layout(Layout::Pair);
        let f = s.frame(960., 640.);
        let [(v, a), (u, b)] = f.panes[..] else {
            panic!()
        };
        assert_eq!((v, u, s.dock), (View::Plan, View::Orbit, Dock::Members));
        assert!(a.h >= 250. && a.x + a.w < b.x && b.x + b.w < 960. - f.inspector);
        assert_eq!(a.y + a.h, 440.);
        s.expanded = true;
        assert!(s.frame(960., 640.).panes.is_empty());
    }
    #[test]
    fn 右ドラッグは伏図と軸組図で移動し立体図で回転する() {
        for v in View::ALL {
            let mut c = Camera::default();
            c.drag(v, [12., 2.], false, false, [0.; 2]);
            if v == View::Orbit {
                assert_ne!(c.turn, 0.);
                assert_eq!(c.pan, [0.; 2]);
            } else {
                assert_eq!(c.turn, 0.);
                assert_eq!(c.pan, [12., 2.]);
            }
            c.drag(v, [1., 3.], true, false, [0.; 2]);
            assert_eq!(
                c.pan,
                if v == View::Orbit {
                    [1., 3.]
                } else {
                    [13., 5.]
                }
            );
        }
    }
    #[test]
    fn 拡大してもカーソル直下の点が動かない() {
        let mut c = Camera {
            pan: [10., 5.],
            ..Default::default()
        };
        c.scale_at([50., 25.], 2_f32.ln());
        assert_eq!(c.pan, [-30., -15.]);
        assert_eq!(c.zoom(), 2.);
    }
}
