use crate::editing::transform::Kind as Transform;
use crate::editing::{Tool, attributes::Property};
use crate::{
    gpu::Renderer,
    icons::icon,
    scene::{Key, ORANGE, Sheet},
    state::*,
};
use crate::{pick, project::Project};
use build::{Command as Build, Editor, Guard};
use gpui::{
    Context, Div, Entity, FocusHandle, KeyDownEvent, MouseButton, MouseDownEvent, MouseMoveEvent,
    MouseUpEvent, Render, ScrollDelta, ScrollEvent, Window, div, prelude::*, px, rgb, svg,
};
use sepika_app::model::DiagSeverity;
#[cfg(windows)]
use std::path::PathBuf;
const UI_FONT: &str = if cfg!(windows) {
    "Yu Gothic UI"
} else {
    "BIZ UDPGothic"
};

fn severity_label(level: DiagSeverity) -> &'static str {
    match level {
        DiagSeverity::Info => "Info",
        DiagSeverity::Warning => "Warn",
        DiagSeverity::Error => "Error",
    }
}

fn diagnostic_text(level: DiagSeverity, message: &str) -> String {
    format!("{}　{message}", severity_label(level))
}

#[derive(Clone, Copy)]
struct Colors {
    bar: u32,
    accent: u32,
    ink: u32,
    mint: u32,
    rail: u32,
    line: u32,
    paper: u32,
    beam: u32,
}
impl Colors {
    fn new(s: &State) -> Self {
        let (bar, accent, ink, mint, rail, line) = [
            (0x1f594f, 0x146c55, 0x203e37, 0xdceee3, 0xf1f5ee, 0xcdded3),
            (0x234c69, 0x27688c, 0x20394d, 0xddebf6, 0xf0f5fa, 0xcadbe6),
            (0x754c36, 0x8a5536, 0x513c2e, 0xf4e5d5, 0xf9f4ec, 0xe1d4c6),
        ][s.theme];
        Self {
            bar,
            accent,
            ink,
            mint,
            rail,
            line,
            paper: [0xfefffc, 0xfffbef, 0xf2f6fa][s.paper],
            beam: [accent, 0x416585, 0x705b51][s.ink],
        }
    }
}
const WHITE: u32 = 0xffffff;
const PEACH: u32 = 0xffecd0;
const HOT: u32 = 0xb94712;
fn at(x: f32, y: f32, w: f32, h: f32) -> Div {
    div().absolute().left(px(x)).top(px(y)).w(px(w)).h(px(h))
}
fn row() -> Div {
    div().flex().items_center().gap(px(4.))
}
fn spacer() -> Div {
    div().flex_1()
}
fn bold(t: impl Into<String>) -> Div {
    div()
        .font_weight(gpui::FontWeight::SEMIBOLD)
        .child(t.into())
}
fn xy(p: gpui::Point<gpui::Pixels>) -> [f32; 2] {
    [p.x.into(), p.y.into()]
}
fn offset(p: [f32; 2], origin: [f32; 2]) -> [f32; 2] {
    [p[0] - origin[0], p[1] - origin[1]]
}

#[derive(Clone, Copy, PartialEq)]
enum Action {
    Contact(contact::Source),
    Home,
    Lesson(lesson::Step),
    Review(review::Cmd),
    Calculation(calculation::Cmd),
    Output(output::Cmd),
    Layout(Layout),
    Dock(Dock),
    SectionView(bool),
    Expand,
    Detach,
    Nav,
    Inspector,
    Stage(usize),
    Check,
    Recorded,
    Period(bool),
    CheckPosition(f64),
    Plot(Plot),
    PlotScale(i8),
    PlotValues,
    Detail(bool),
    DetailAxis(bool),
    #[cfg(target_arch = "wasm32")]
    ToggleReadoutSnap,
    Station(f64),
    Sources,
    Source(Option<usize>),
    Trace(sepika_app::analysis::GravitySource),
    Receiver(sepika_app::model::SupportMemberId),
    Level(usize),
    View(View),
    Layer(Layer),
    Select(usize),
    Part(usize, usize),
    Connection(usize),
    Axis(usize),
    Open,
    Build(Build),
    Through,
    Perspective(Option<bool>),
    Profiles(Option<View>),
    Solid,
    Constraints,
    Supports,
    Rigidity(Option<usize>),
    Mpc(Option<usize>),
    Tab(usize),
    Theme(usize),
    Paper(usize),
    Grid(usize),
    Ink(usize),
    Fit,
    Split,
    Labels,
    Dimensions,
    Tool(&'static str),
    Submit,
    Cancel,
    Pick,
}
struct Drag {
    view: View,
    start: [f32; 2],
    last: [f32; 2],
    center: [f32; 2],
    moved: bool,
}

struct WindowPick {
    view: View,
    start: [f32; 2],
    end: [f32; 2],
    mode: Selection,
    #[cfg(target_arch = "wasm32")]
    open_member: bool,
    #[cfg(target_arch = "wasm32")]
    touch_point: bool,
}
impl WindowPick {
    fn new(view: View, start: [f32; 2], mode: Selection) -> Self {
        Self {
            view,
            start,
            end: start,
            mode,
            #[cfg(target_arch = "wasm32")]
            open_member: false,
            #[cfg(target_arch = "wasm32")]
            touch_point: false,
        }
    }
    fn moved(&self) -> bool {
        let d = offset(self.end, self.start);
        d[0].hypot(d[1]) > 3.
    }
}
#[derive(Clone, Copy, PartialEq)]
enum ProjectOrigin {
    Opened,
    New,
    Example,
}

pub struct Shell {
    contact: Option<contact::Form>,
    start: start::Start,
    lesson: lesson::Lesson,
    autosave: autosave::Autosave,
    #[cfg(windows)]
    recovery: Option<sepika_app::app::Recovery>,
    #[cfg(target_arch = "wasm32")]
    waiting: Option<(u64, WindowPick)>,
    #[cfg(target_arch = "wasm32")]
    mobile: mobile::Mobile,
    #[cfg(target_arch = "wasm32")]
    hover_wait: Option<(u64, [f32; 2])>,
    picking: Option<WindowPick>,
    calculation: calculation::Panel,
    loading: bool,
    editor: Editor,
    review: review::Panel,
    table_scroll: gpui::UniformListScrollHandle,
    focus: FocusHandle,
    renderer: Result<Renderer, String>,
    state: State,
    sheets: Vec<Sheet>,
    drag: Option<Drag>,
    preedit: Option<String>,
    command: String,
    previous: String,
    repeat_tool: Option<Tool>,
    history: Vec<String>,
    started: bool,
    dirty: bool,
    detached: bool,
    last: Option<([f32; 2], f32)>,
}

impl Shell {
    pub fn new(window: &mut Window, cx: &mut Context<Self>) -> Self {
        let focus = cx.focus_handle();
        window.focus(&focus, cx);
        #[cfg(windows)]
        cx.on_release(|shell, _| {
            let _ = crate::prefs::save(&shell.state);
        })
        .detach();
        let owner = cx.entity().downgrade();
        window.on_window_should_close(cx, move |_, cx| {
            owner
                .update(cx, |shell, cx| {
                    if shell.autosave.needs_confirmation(&shell.state.project) {
                        shell.ask(Guard::Close, cx);
                        false
                    } else {
                        true
                    }
                })
                .unwrap_or(true)
        });
        let state = State::default();
        let mut shell = Self {
            contact: None,
            start: start::Start::default(),
            lesson: lesson::Lesson::default(),
            autosave: autosave::Autosave::opened(&state.project),
            #[cfg(windows)]
            recovery: None,
            #[cfg(target_arch = "wasm32")]
            waiting: None,
            #[cfg(target_arch = "wasm32")]
            mobile: Default::default(),
            #[cfg(target_arch = "wasm32")]
            hover_wait: None,
            picking: None,
            calculation: Default::default(),
            loading: false,
            editor: Editor::default(),
            review: Default::default(),
            table_scroll: Default::default(),
            focus,
            renderer: Renderer::new(window).map_err(|e| format!("{e:#}")),
            state,
            sheets: vec![],
            drag: None,
            preedit: None,
            command: String::new(),
            previous: String::new(),
            repeat_tool: None,
            history: vec!["Ctrl＋O で物件を開く　F1 で操作ガイド".into()],
            started: false,
            dirty: true,
            detached: false,
            last: None,
        };
        shell.start.visible = true;
        #[cfg(windows)]
        shell.start.load_recent();
        #[cfg(windows)]
        if let Some(path) = std::env::args_os().nth(1) {
            shell.open(path.into(), cx)
        } else {
            shell.offer_recovery(cx);
        }
        #[cfg(target_arch = "wasm32")]
        {
            shell.listen_storage(cx);
            shell.listen_gestures(cx);
        }
        shell
    }
    fn install_project(&mut self, p: Project, origin: ProjectOrigin) {
        for warning in &p.warnings {
            self.log(format!("Warn　{warning}"))
        }
        self.drag = None;
        self.picking = None;
        #[cfg(target_arch = "wasm32")]
        {
            self.mobile = Default::default();
            self.waiting = None;
            self.hover_wait = None;
        }
        self.command.clear();
        self.previous.clear();
        self.repeat_tool = None;
        #[cfg(windows)]
        if let Err(e) = crate::prefs::save(&self.state) {
            self.log(format!("Warn　配置の保存に失敗しました　{e}"))
        }
        self.editor = Editor::default();
        self.review = Default::default();
        self.calculation = Default::default();
        #[cfg(windows)]
        self.discard_recovery();
        self.start = start::Start::default();
        self.lesson = lesson::Lesson::default();
        self.autosave.reset(&p, origin == ProjectOrigin::New);
        self.state.load(p);
        self.state.dock = Dock::Command;
        self.preedit = None;
        #[cfg(windows)]
        if origin == ProjectOrigin::Opened {
            crate::prefs::restore(&mut self.state);
        }
        #[cfg(target_arch = "wasm32")]
        if origin != ProjectOrigin::Opened {
            storage::new_project(&self.state.project.title);
        }
        if origin == ProjectOrigin::Example {
            self.begin_lesson();
        }
        self.table_scroll = Default::default();
        self.sheets.clear();
        self.dirty = true;
        #[cfg(target_arch = "wasm32")]
        {
            self.mobile = Default::default();
            self.waiting = None;
            self.hover_wait = None;
        }
    }
    fn choose(&mut self, i: usize, mode: Selection, cx: &mut Context<Self>) {
        if self.loading
            || self.editor.tool == Some(Tool::Sections)
            || self.editor.guard.is_some()
            || i >= self.state.project.members.len()
        {
            return;
        }
        self.state.hover = None;
        self.editor.reset_draft();
        self.state.select([i], mode);
        if mode != Selection::Remove {
            self.state.locate(i);
        }
        self.changed(cx);
    }
    fn changed(&mut self, cx: &mut Context<Self>) {
        #[cfg(target_arch = "wasm32")]
        self.mobile.dismiss_candidates();
        if matches!(
            self.editor.tool,
            Some(
                Tool::Profile
                    | Tool::Splice
                    | Tool::Edge
                    | Tool::Repair
                    | Tool::Loads(_)
                    | Tool::Frame(_)
                    | Tool::Materials
                    | Tool::Levels
                    | Tool::ColumnBase
                    | Tool::Foundation
                    | Tool::Weight(_)
                    | Tool::Attribute(_)
                    | Tool::Crossing
                    | Tool::Attachment(_)
            )
        ) {
            self.editor = Editor::default();
            self.command.clear()
        }
        self.editor.selection_changed(&self.state);
        if self.editor.tool == Some(Tool::Resize) {
            self.command = crate::editing::dimensions(&self.state)
                .map(|d| d.2)
                .unwrap_or_default()
        }
        if let Some(i) = self.state.selected {
            self.table_scroll
                .scroll_to_item(i, gpui::ScrollStrategy::Center)
        }
        self.log(self.state.summary());
        self.dirty = true;
        cx.notify();
    }
    fn drawing_hover(&mut self, p: [f32; 2], cx: &mut Context<Self>) {
        if self.editor.face_side.is_some() {
            return;
        }
        let hit = self
            .sheets
            .iter()
            .find(|sh| sh.rect.contains(p))
            .and_then(|sh| {
                if self.editor.tool?.line() {
                    sh.drawing_point(&self.state, p, self.editor.base_point())
                        .ok()
                        .map(|(q, m)| (q, Some(m)))
                } else {
                    sh.snap(p).map(|q| (q, None))
                }
            });
        let (snap, mode) = hit.map_or((None, None), |(q, m)| (Some(q), m));
        if self.editor.hover.map(|a| a.mm) != snap.map(|a| a.mm) || self.editor.hover_mode != mode {
            self.editor.hover = snap;
            self.editor.hover_mode = mode;
            self.dirty = true;
            cx.notify()
        }
    }
    fn begin_pick(&mut self, pick: WindowPick, cx: &mut Context<Self>) -> bool {
        if self.loading || self.editor.guard.is_some() || self.editor.tool == Some(Tool::Sections) {
            return false;
        }
        if self.editor.drawing() {
            let result = self.draw_click(pick.view, pick.start);
            self.note_build(result, cx);
            return false;
        }
        #[cfg(target_arch = "wasm32")]
        {
            self.waiting = None;
            self.hover_wait = None;
        }
        self.picking = Some(pick);
        cx.notify();
        true
    }

    fn finish_pick(&mut self, p: [f32; 2], cx: &mut Context<Self>) {
        if let Some((view, start)) = self.editor.handle_drag.take() {
            if (p[0] - start[0]).hypot(p[1] - start[1]) > 3.
                && self
                    .sheets
                    .iter()
                    .any(|sh| sh.rect.contains(start) && sh.rect.contains(p))
            {
                let result = self.draw_click(view, p);
                self.note_build(result, cx);
            }
            return;
        }
        let Some(mut drag) = self.picking.take() else {
            return;
        };
        let Some(sheet) = self.sheets.iter().find(|sh| sh.rect.contains(drag.start)) else {
            return;
        };
        drag.end = p;
        #[cfg(target_arch = "wasm32")]
        if !self.state.through && sheet.solid.is_some() {
            self.hover_wait = None;
            if let Some(gen_id) = sheet.gpu.pending() {
                self.waiting = Some((gen_id, drag));
                cx.notify();
                return;
            }
            if let Some(reason) = sheet.gpu.error() {
                self.log(format!("Error　部材選択の読取り失敗　{reason}"));
                cx.notify();
                return;
            }
            if sheet.gpu.generation().is_none() {
                return;
            }
        }
        let r = sheet.rect;
        let b = [p[0].clamp(r.x, r.x + r.w), p[1].clamp(r.y, r.y + r.h)];
        #[cfg(target_arch = "wasm32")]
        if drag.touch_point && !self.state.through && self.editor.tool.is_none() {
            let hits = mobile::nearby(sheet, drag.start);
            if hits.len() > 1 {
                self.mobile.show_candidates(hits, drag.mode);
                self.dirty = true;
                cx.notify();
                return;
            }
            self.state.select(hits, drag.mode);
            self.after_pick(drag.mode, cx);
            return;
        }
        let ids = if drag.moved() {
            sheet.pick(drag.start, Some(b), self.state.through)
        } else {
            sheet.pick(drag.start, None, self.state.through)
        };
        let mode = if matches!(drag.mode, Selection::Segment(_))
            && !drag.moved()
            && ids.len() == 1
            && let Some(&i) = ids.first()
        {
            Selection::Segment(sheet.nearest_part(&self.state, i, drag.start))
        } else {
            drag.mode
        };
        self.state.select(ids, mode);
        #[cfg(target_arch = "wasm32")]
        if drag.open_member {
            self.mobile.member();
        }
        self.after_pick(mode, cx);
    }
    fn after_pick(&mut self, mode: Selection, cx: &mut Context<Self>) {
        if self.state.selection.len() == 1
            && matches!(mode, Selection::Replace | Selection::Segment(_))
            && let Some(i) = self.state.selected
        {
            self.state.locate(i);
        }
        self.state.hover = None;
        self.changed(cx);
    }
    fn log(&mut self, msg: String) {
        self.history.insert(0, msg);
        self.history.truncate(30);
    }
    fn solve(&mut self, name: String, cx: &mut Context<Self>) {
        let task = self.state.project.session.linear_preview_task(name.clone());
        self.start_solve(name, task, cx);
    }
    fn start_solve(
        &mut self,
        name: String,
        solve: impl FnOnce() -> Result<sepika_app::analysis::LinearPreview, String> + Send + 'static,
        cx: &mut Context<Self>,
    ) {
        self.state.sources_open = false;
        self.state.dock = Dock::Command;
        self.state.inspect = true;
        self.state.project.linear = None;
        self.state.cursor_mm = None;
        self.state.detail = true;
        self.sheets.clear();
        self.dirty = true;
        self.loading = true;
        self.log(format!("線形応力解析　{name}　準備計算中"));
        let task = cx.background_executor().spawn(async move { solve() });
        cx.spawn(async move |this, cx| {
            let result = task.await;
            let _ = this.update(cx, |shell, cx| {
                shell.loading = false;
                match result {
                    Err(e) => shell.log(format!("Error　{e}")),
                    Ok(preview) => {
                        for notice in &preview.single.notices {
                            shell.log(diagnostic_text(notice.severity, &notice.message));
                        }
                        let r = &preview.single.response;
                        let count = r.members.values().map(Vec::len).sum::<usize>();
                        let reaction = r.support_reactions.as_ref().map_or_else(
                            || "反力未記録".to_owned(),
                            |support| {
                                let xyz =
                                    support.total_n.map(sepika_app::units::to_display::force_kn);
                                format!("反力計 XYZ　{} kN", sidebars::values(xyz, 3))
                            },
                        );
                        shell.log(format!(
                            "線形応力解析　{}　{count} 区間　{reaction}　部材を選択して確認",
                            r.loads.name
                        ));
                        if preview.gravity_trace().is_some() {
                            shell.state.plot = Plot::Force(ForceComponent::N);
                            shell.state.plot_values = true;
                        }
                        shell.state.project.linear = Some(preview);
                        shell.state.stage = 3;
                        shell.sheets.clear();
                        shell.dirty = true;
                    }
                }
                cx.notify();
            });
        })
        .detach();
        cx.notify();
    }
    fn compact(&self) -> bool {
        #[cfg(target_arch = "wasm32")]
        {
            self.mobile.active
        }
        #[cfg(not(target_arch = "wasm32"))]
        {
            false
        }
    }
    fn run(&mut self, a: Action, cx: &mut Context<Self>) {
        if self.contact.is_some() {
            return;
        }
        #[cfg(target_arch = "wasm32")]
        if self.mobile.active && a == Action::Inspector {
            self.mobile.close();
            self.dirty = true;
            cx.notify();
            return;
        }
        let navigation = self.calculation.running.is_some()
            && matches!(
                a,
                Action::View(_)
                    | Action::Level(_)
                    | Action::Axis(_)
                    | Action::Fit
                    | Action::Layout(_)
                    | Action::Solid
            );
        if self.loading && !navigation {
            if matches!(
                a,
                Action::Calculation(calculation::Cmd::Stop) | Action::Cancel
            ) {
                self.stop_calculation(cx);
            }
            return;
        }
        if self.editor.guard.is_some()
            && !matches!(
                a,
                Action::Build(Build::Proceed | Build::Cancel) | Action::Cancel
            )
        {
            return;
        }
        if self.preedit.is_some() {
            return;
        }
        #[cfg(target_arch = "wasm32")]
        if matches!(
            a,
            Action::View(_) | Action::Level(_) | Action::Axis(_) | Action::Fit | Action::Solid
        ) {
            self.mobile.dismiss_candidates();
        }
        if self.review.editing_conditions() && self.editor.guard.is_none() {
            let action = match a {
                Action::Review(review::Cmd::Change(change)) => change,
                Action::Cancel => review::Change::Cancel,
                Action::Submit => review::Change::Apply,
                _ => {
                    self.log("地震力条件を適用または取消してから操作してください".into());
                    cx.notify();
                    return;
                }
            };
            self.condition_change(action, cx);
            return;
        }
        if self.editor.tool == Some(Tool::Sections)
            && self.editor.guard.is_none()
            && !matches!(
                a,
                Action::Submit
                    | Action::Cancel
                    | Action::Build(
                        Build::Library(_)
                            | Build::Clear
                            | Build::Revise
                            | Build::Cancel
                            | Build::Apply
                    )
            )
        {
            self.log("断面の入力を確定するか、Esc で元の作業に戻ってください".into());
            cx.notify();
            return;
        }
        if a == Action::Cancel
            && self.editor.tool == Some(Tool::Sections)
            && self.editor.guard.is_none()
        {
            self.run(Action::Build(Build::Cancel), cx);
            return;
        }
        if matches!(a, Action::Cancel)
            && (self.editor.guard.is_some() || self.editor.tool.is_some())
        {
            let cmd = if self.editor.guard.is_none() && self.editor.in_progress() {
                Build::Clear
            } else {
                Build::Cancel
            };
            self.run(Action::Build(cmd), cx);
            return;
        }
        if a == Action::Submit
            && self.command.is_empty()
            && self.editor.tool.is_none()
            && !self.state.pick_active()
            && let Some(t) = self.repeat_tool
        {
            self.run(Action::Build(Build::Begin(t)), cx);
            return;
        }
        let input = if self.command.is_empty() {
            &self.previous
        } else {
            &self.command
        };
        if a == Action::Submit
            && self.editor.tool.is_none()
            && matches!(input.split_whitespace().next(), Some("plane" | "snap"))
            && !self.state.pick_active()
        {
            let text = input.clone();
            let result = self.cad_command(&text);
            if result.is_ok() && !self.command.is_empty() {
                self.repeat_tool = None;
                self.previous = std::mem::take(&mut self.command);
            }
            self.note_build(result, cx);
            return;
        }
        if a == Action::Submit && self.editor.tool.is_some() {
            self.run(Action::Build(Build::Apply), cx);
            return;
        }
        if matches!(
            a,
            Action::Level(_) | Action::Axis(_) | Action::View(_) | Action::Layout(_)
        ) {
            self.editor.reset_draft()
        }
        if matches!(a, Action::Pick | Action::Stage(_) | Action::Tab(_)) {
            self.editor = Editor::default();
            self.command.clear();
        }
        let compact = self.compact();
        let s = &mut self.state;
        if a != Action::Sources && std::mem::take(&mut s.sources_open) && a == Action::Cancel {
            cx.notify();
            return;
        }
        #[cfg(target_arch = "wasm32")]
        if self.mobile.active
            && matches!(
                a,
                Action::Period(_)
                    | Action::Check
                    | Action::Plot(_)
                    | Action::Stage(_)
                    | Action::Calculation(_)
                    | Action::Tool("応力解析")
            )
        {
            self.mobile.invalidate_results();
            if s.dock == Dock::Review {
                s.dock = Dock::Command;
            }
        }
        let msg = match a {
            Action::Contact(source) => {
                self.open_contact(source, cx);
                return;
            }
            Action::Home => {
                self.show_start(cx);
                return;
            }
            Action::Lesson(step) => {
                self.lesson_step(step, cx);
                return;
            }
            Action::Sources => {
                s.sources_open = !s.sources_open;
                cx.notify();
                return;
            }
            Action::Trace(source) => {
                let task = s.project.session.gravity_preview_task(source);
                self.start_solve(source.name(), task, cx);
                return;
            }
            Action::Receiver(id) => {
                if let Some(i) = s.project.members.iter().position(|m| m.support == Some(id)) {
                    self.choose(i, Selection::Replace, cx);
                    return;
                }
                "伝達先の部材を図に表示できません".into()
            }
            Action::Source(index) => {
                self.switch_source(index, cx);
                return;
            }
            Action::Layout(l) => {
                s.set_layout(l);
                format!(
                    "画面配置　{}",
                    ["標準", "立体図", "二図＋表", "三図"][l as usize]
                )
            }
            Action::SectionView(drawing) => {
                s.section_drawing = drawing;
                if drawing
                    && s.selected.is_none()
                    && let Some(i) = s.project.members.iter().position(|m| m.kind == "大梁")
                {
                    s.select([i], Selection::Replace);
                }
                if !self.detached {
                    s.dock = Dock::Sections;
                }
                "断面リストの表示を変更しました".into()
            }
            Action::Dock(d) => {
                #[cfg(target_arch = "wasm32")]
                if self.mobile.active && d == Dock::Sections {
                    self.mobile.sections();
                    self.dirty = true;
                    cx.notify();
                    return;
                }
                s.dock = if s.dock == d && matches!(d, Dock::Help | Dock::Palette) {
                    Dock::Command
                } else {
                    d
                };
                s.expanded = false;
                "表示を切り替えました".into()
            }
            Action::Detach => {
                if self.detached {
                    return;
                }
                self.detached = true;
                let dock = s.dock;
                s.dock = Dock::Command;
                s.expanded = false;
                table::open(cx, dock);
                "表を別ウィンドウで開きました".into()
            }
            Action::Expand => {
                s.expanded = !s.expanded;
                "下部の表示領域を変更しました".into()
            }
            Action::Recorded => {
                #[cfg(target_arch = "wasm32")]
                if self.mobile.active {
                    self.mobile.member();
                }
                s.stage = 4;
                s.inspect = true;
                s.detail = true;
                s.expanded = false;
                "検定記録　小梁・間柱・床板を選択してください".into()
            }
            Action::Calculation(cmd) => {
                self.calculation_action(cmd, cx);
                return;
            }
            Action::Output(cmd) => {
                self.export_action(cmd, cx);
                return;
            }
            Action::Check => {
                self.check_members(cx);
                return;
            }
            Action::Period(short) => {
                s.short_checks = short;
                s.stage = 4;
                if s.project.ratios.is_none() {
                    self.check_members(cx);
                    return;
                }
                format!("{}　検定比図", s.check_period())
            }
            Action::CheckPosition(xi) => {
                s.ratio_xi = Some(xi);
                cx.notify();
                return;
            }
            Action::Stage(i) => {
                s.stage = i;
                if i == 4 {
                    s.detail = true;
                    s.inspect = true;
                    if s.project.ratios.is_none() && !floor_checks::is_floor_selection(s) {
                        self.check_members(cx);
                        return;
                    }
                }
                if i == 3 && s.project.linear.is_none() {
                    "「DLを計算」または solve ケース名 で線形応力解析を実行してください".into()
                } else {
                    STAGES[i].into()
                }
            }
            Action::Plot(plot) => {
                if !matches!(plot, Plot::Force(_)) && s.show_envelope() {
                    self.log(
                        "包絡図は断面力のみです。「荷重」で単独ケースか組合せを選んでください"
                            .into(),
                    );
                    cx.notify();
                    return;
                }
                use ForceComponent::{My, Mz, Qy, Qz};
                match plot {
                    Plot::Force(My | Qz) => s.weak_axis = true,
                    Plot::Force(Mz | Qy) => s.weak_axis = false,
                    _ => {}
                }
                s.plot = plot;
                s.stage = 3;
                s.expanded = false;
                if s.project.linear.is_none() {
                    "解析結果がありません。DLを計算 または solve ケース名 を実行してください".into()
                } else {
                    format!("解析結果　{}　{}", plot.label(), plot.unit())
                }
            }
            Action::Detail(show) => {
                #[cfg(target_arch = "wasm32")]
                if self.mobile.active {
                    self.mobile.member();
                }
                s.detail = show;
                if show {
                    "部材詳細図"
                } else {
                    "部材情報"
                }
                .into()
            }
            #[cfg(target_arch = "wasm32")]
            Action::ToggleReadoutSnap => {
                self.mobile.free_readout = !self.mobile.free_readout;
                cx.notify();
                return;
            }
            Action::DetailAxis(weak) => {
                use ForceComponent::{My, Mz, Qy, Qz};
                s.weak_axis = weak;
                s.plot = match s.plot {
                    Plot::Force(My | Mz) => Plot::Force(if weak { My } else { Mz }),
                    Plot::Force(Qy | Qz) => Plot::Force(if weak { Qz } else { Qy }),
                    p => p,
                };
                if weak { "My・Qz" } else { "Mz・Qy" }.into()
            }
            Action::Station(x_mm) => {
                s.cursor_mm = Some(x_mm);
                cx.notify();
                return;
            }
            Action::PlotScale(change) => {
                s.plot_step = if change == 0 {
                    0
                } else {
                    (s.plot_step + change).clamp(-3, 3)
                };
                format!("図の倍率　自動 × {}", 2_f64.powi(s.plot_step.into()))
            }
            Action::PlotValues => {
                s.plot_values = !s.plot_values;
                "図上の数値表示を切り替えました".into()
            }
            Action::Level(i) => {
                s.set_level(i);
                if self.editor.tool == Some(Tool::Copy) {
                    self.editor.transfer.from = i;
                    self.editor.transfer.to.remove(&i);
                }
                self.editor.set_section_for_story(s);
                if compact || !s.dual || s.view == View::Elevation {
                    s.view = View::Plan
                }
                s.expanded = false;
                format!("{} に移動", s.project.level(i))
            }
            Action::View(v) => {
                s.view = v;
                s.expanded = false;
                v.title().into()
            }
            Action::Layer(layer) => {
                if layer == Layer::Prepared && s.project.prepared().is_none() {
                    "「準備計算」または prepare を実行してください".into()
                } else if layer == Layer::Prepared && self.editor.tool.is_some() {
                    "編集中の操作を終了してから準備後のモデルを表示してください".into()
                } else {
                    s.mpc = None;
                    s.layer = layer;
                    if layer == Layer::Prepared {
                        s.stage = 2;
                        s.expanded = false;
                        s.hover = None;
                        "準備後のモデル　節点と解析要素を確認できます。編集対象は建物の元材です"
                            .into()
                    } else if layer != Layer::Building
                        && let Some(stop) = &s.project.analysis_stop
                    {
                        format!("Error　{stop}")
                    } else {
                        layer.label().into()
                    }
                }
            }
            Action::Connection(index) => {
                use sepika_app::model::FrameConnection;
                let p = &s.project;
                let Some(connection) = p.model().frame_connections.get(index) else {
                    return;
                };
                let ids = p
                    .members
                    .iter()
                    .enumerate()
                    .filter_map(|(i, m)| {
                        let id = m.element?;
                        let e = &p.model().elements[id];
                        let hit = match connection {
                            FrameConnection::Post { member, .. } => *member == e.id,
                            FrameConnection::Attachment { node, host, .. } => {
                                e.id == *host || e.nodes.contains(node)
                            }
                            FrameConnection::Crossing { members, .. }
                            | FrameConnection::BracePair { members, .. } => members.contains(&e.id),
                        };
                        hit.then_some(i)
                    })
                    .collect::<Vec<_>>();
                if let Some(&i) = ids.first() {
                    s.select(ids, Selection::Replace);
                    s.locate(i);
                    s.expanded = false;
                    s.inspect = true;
                    self.editor = Editor::default();
                    self.command.clear();
                    self.changed(cx);
                }
                return;
            }
            Action::Part(i, part) => {
                let Some(m) = s.project.members.get(i) else {
                    return;
                };
                if part >= s.segment_count(m) {
                    return;
                }
                s.select([i], Selection::Segment(part));
                s.locate(i);
                self.changed(cx);
                return;
            }
            Action::Select(i) => {
                self.choose(i, Selection::Replace, cx);
                return;
            }
            Action::Open => {
                if cfg!(windows) && s.project.unsaved() {
                    self.ask(Guard::Open, cx)
                } else {
                    self.choose_file(cx)
                }
                return;
            }
            Action::Build(cmd) => {
                let result = self.build_action(cmd, cx);
                if result.is_ok()
                    && let Build::Begin(t) = cmd
                {
                    self.repeat_tool = Some(t);
                    #[cfg(target_arch = "wasm32")]
                    if compact {
                        self.mobile.begin_tool();
                    }
                }
                self.note_build(result, cx);
                return;
            }
            Action::Axis(i) => {
                s.set_axis(i);
                if compact || s.layout != Layout::Triple {
                    s.view = View::Elevation
                }
                s.expanded = false;
                format!("{} 通り", s.project.axis(i))
            }
            Action::Through => {
                s.through = !s.through;
                if s.through {
                    "貫通選択"
                } else {
                    "通常選択"
                }
                .into()
            }
            Action::Mpc(Some(_)) if self.editor.tool.is_some() => {
                "編集中の操作を終了してから多点拘束を表示してください".into()
            }
            Action::Mpc(Some(index)) => s.show_mpc(index),
            Action::Mpc(None) => {
                s.mpc = None;
                "多点拘束の強調を解除しました".into()
            }
            Action::Rigidity(component) => {
                s.rigidity = component;
                if component.is_some() {
                    "部材剛性の算定過程を表示"
                } else {
                    "材端の採用条件を表示"
                }
                .into()
            }
            Action::Supports => {
                s.show_supports = !s.show_supports;
                if s.show_supports {
                    "支点記号を表示"
                } else {
                    "支点記号を非表示"
                }
                .into()
            }
            Action::Constraints => {
                s.show_constraints = !s.show_constraints;
                if s.show_constraints {
                    "剛床・剛体連結の対応線を表示"
                } else {
                    "剛床・剛体連結の対応線を非表示"
                }
                .into()
            }
            Action::Perspective(mode) => {
                if mode.is_some() {
                    s.view = View::Orbit;
                    s.expanded = false;
                }
                let c = &mut s.cameras[View::Orbit as usize];
                c.perspective = mode.unwrap_or(!c.perspective);
                if c.perspective {
                    "立体図を透視投影に変更"
                } else {
                    "立体図を平行投影に変更"
                }
                .into()
            }
            Action::Profiles(view) => {
                let v = view.unwrap_or(s.view);
                let style = &mut s.styles[v as usize];
                *style = style.next(v);
                format!("{}　{}表示", v.title(), style.label())
            }
            Action::Solid => {
                s.styles[View::Orbit as usize] = MemberStyle::Solid;
                if s.view_layer() != Layer::Building {
                    s.layer = Layer::Building
                }
                s.view = View::Orbit;
                s.expanded = false;
                "立体図　立体表示".into()
            }
            Action::Tab(i) => {
                s.inspect = true;
                if s.stage == 4 {
                    s.detail = false;
                }
                s.tab = i;
                ["属性", "断面", "検定範囲"][i].into()
            }
            Action::Theme(i) => {
                s.theme = i;
                format!("テーマ　{}", THEMES[i])
            }
            Action::Grid(i) => {
                s.grid = i;
                "グリッドを変更しました".into()
            }
            Action::Ink(i) => {
                s.ink = i;
                "部材色を変更しました".into()
            }
            Action::Paper(i) => {
                s.paper = i;
                "図面の背景色を変更しました".into()
            }
            Action::Split => {
                s.dual = !s.dual;
                s.layout = if s.dual {
                    Layout::Pair
                } else {
                    Layout::Standard
                };
                s.expanded = false;
                "図の分割を切り替えました".into()
            }
            Action::Nav => {
                s.nav = !s.nav;
                "建物構成の表示を変更しました".into()
            }
            Action::Inspector => {
                s.inspect = !s.inspect;
                "部材情報の表示を変更しました".into()
            }
            Action::Labels => {
                s.labels = !s.labels;
                "符号の表示を変更しました".into()
            }
            Action::Dimensions => {
                s.dimensions = !s.dimensions;
                "寸法の表示を変更しました".into()
            }
            Action::Fit => {
                for c in &mut s.cameras {
                    *c = Camera {
                        perspective: c.perspective,
                        ..Default::default()
                    };
                }
                s.expanded = false;
                "全体表示".into()
            }
            Action::Review(cmd) => {
                self.review_action(cmd, cx);
                return;
            }
            Action::Tool("応力解析") => {
                self.solve("DL".into(), cx);
                return;
            }
            Action::Tool(t) => {
                s.dock = Dock::Command;
                s.expanded = false;
                s.inspect = true;
                s.tab = if t == "断面" { 1 } else { 0 };
                format!("{t}　閲覧中です。モデル編集は未接続です")
            }
            Action::Pick => {
                s.begin_pick();
                s.expanded = false;
                s.dock = Dock::Command;
                self.command.clear();
                "部材を選択　Shift で追加、Ctrl で除外、Ctrl＋Shift で個別区間".into()
            }
            Action::Cancel => {
                if self.picking.take().is_none()
                    && self.drag.take().is_none()
                    && self.command.is_empty()
                {
                    if s.cancel_pick() {
                        if let Some(i) = s.selected {
                            self.table_scroll
                                .scroll_to_item(i, gpui::ScrollStrategy::Center)
                        }
                    } else if s.prepared().is_some() && s.mpc.is_some() {
                        s.mpc = None;
                    } else if s.expanded {
                        s.expanded = false;
                    } else if s.dock != Dock::Command {
                        s.dock = Dock::Command;
                    } else {
                        s.select([], Selection::Replace);
                    }
                }
                self.command.clear();
                "取消".into()
            }
            Action::Submit if self.command.is_empty() && s.pick_active() => {
                s.commit_pick();
                format!("確定　{}", s.summary())
            }
            Action::Submit => {
                let cmd = if self.command.is_empty() {
                    self.previous.clone()
                } else {
                    std::mem::take(&mut self.command)
                };
                if cmd.is_empty() {
                    return;
                }
                if cmd
                    .split_whitespace()
                    .next()
                    .is_some_and(|w| w.eq_ignore_ascii_case("bolts"))
                {
                    let result = s.project.beam_bolts(&cmd);
                    if result.is_ok() {
                        self.refresh_after_edit(&[]);
                    }
                    self.note_build(result, cx);
                    return;
                }
                if let Some(name) = solve_case(&cmd) {
                    self.repeat_tool = None;
                    self.previous = cmd.clone();
                    self.solve(name.to_owned(), cx);
                    return;
                }
                if let Some(a) = parse(&cmd, &s.project) {
                    self.repeat_tool = None;
                    self.previous = cmd;
                    self.run(a, cx);
                    return;
                }
                s.dock = Dock::Command;
                format!("コマンドを確認してください　{cmd}　F1 で操作ガイド")
            }
        };
        self.state.hover = None;
        self.log(msg);
        self.dirty = true;
        cx.notify();
    }
    fn key(&mut self, e: &KeyDownEvent, _: &mut Window, cx: &mut Context<Self>) {
        if self.preedit.is_some() {
            return;
        }
        // ブラウザの既定動作を残すと、Enter が改行入力からも再送される。
        #[cfg(target_arch = "wasm32")]
        if (e.keystroke.key_char.is_some() && !e.keystroke.modifiers.control)
            || matches!(
                e.keystroke.key.as_str(),
                "enter" | "tab" | "escape" | "backspace" | "up" | "down" | "f1"
            )
        {
            cx.stop_propagation();
        }
        if self.contact.is_some() {
            self.contact_key(e, cx);
            return;
        }
        if self.start.visible {
            self.start_key(e, cx);
            return;
        }
        if self.review.editing_conditions() && self.editor.guard.is_none() {
            self.conditions_key(e, cx);
            return;
        }
        let k = &e.keystroke;
        #[cfg(target_arch = "wasm32")]
        if k.key == "escape" {
            self.waiting = None;
            self.hover_wait = None;
        }
        if self.calculation.running.is_some() {
            if k.key == "escape" {
                self.stop_calculation(cx);
            }
            return;
        }
        if self.editor.tool == Some(Tool::Grid)
            && self.editor.guard.is_none()
            && self.grid_key(e, cx)
        {
            return;
        }
        if k.modifiers.control {
            if k.key == "v"
                && matches!(
                    self.editor.tool,
                    Some(
                        Tool::Loads(_)
                            | Tool::Weight(_)
                            | Tool::Foundation
                            | Tool::Frame(_)
                            | Tool::Materials
                            | Tool::Levels
                            | Tool::Geometry
                            | Tool::Sections
                            | Tool::ColumnBase
                    )
                )
            {
                if let Some(text) = cx.read_from_clipboard().and_then(|item| item.text()) {
                    self.editor.input_changed();
                    if self.editor.tool == Some(Tool::Sections) {
                        self.command.clear();
                    }
                    self.command
                        .extend(text.trim().chars().filter(|c| !c.is_control()).take(2048));
                    self.dirty = true;
                    cx.notify();
                }
                return;
            }
            let action = match k.key.as_str() {
                "s" => Some(Build::Save(k.modifiers.shift)),
                "n" => Some(Build::Begin(Tool::New)),
                "z" => Some(Build::History(k.modifiers.shift)),
                "y" => Some(Build::History(true)),
                "a" if self.editor.tool.is_some() => Some(Build::Clear),
                _ => None,
            };
            if let Some(cmd) = action {
                self.run(Action::Build(cmd), cx);
                return;
            }
        }
        if k.key == "delete" && self.editor.tool.is_none() {
            self.run(Action::Build(Build::Begin(Tool::Delete)), cx);
            return;
        }
        if k.modifiers.control && k.key == "o" {
            self.run(Action::Open, cx);
            return;
        }
        if k.modifiers.control || k.modifiers.alt {
            return;
        }
        match k.key.as_str() {
            "enter" => self.run(Action::Submit, cx),
            "escape" => self.run(Action::Cancel, cx),
            "f1" => self.run(Action::Dock(Dock::Help), cx),
            "backspace" => {
                self.editor.backspace(&mut self.command);
                self.dirty = true;
            }
            "tab" if self.editor.tool == Some(Tool::Sections) => {
                self.run(
                    Action::Build(Build::Library(crate::editing::sections::Pick::Next(
                        k.modifiers.shift,
                    ))),
                    cx,
                );
            }
            "tab" if self.editor.tool == Some(Tool::Profile) => {
                if !self.editor.edit_field(&mut self.command, " ") {
                    self.run(Action::Build(Build::ProfileField(0)), cx);
                }
            }
            "up" => {
                self.editor.input_changed();
                self.dirty = true;
                self.command = self.previous.clone();
            }
            // Windows では同じ文字が WM_CHAR で入力ハンドラに届く。
            #[cfg(target_arch = "wasm32")]
            _ => {
                if let Some(t) = k
                    .key_char
                    .as_ref()
                    .or_else(|| (k.key.len() == 1).then_some(&k.key))
                {
                    self.commit_text(None, t);
                }
            }
            #[cfg(windows)]
            _ => {}
        }
        cx.notify();
    }
}

fn solve_case(raw: &str) -> Option<&str> {
    let (verb, name) = raw
        .trim()
        .split_once(char::is_whitespace)
        .unwrap_or((raw.trim(), ""));
    verb.eq_ignore_ascii_case("solve").then(|| {
        if name.trim().is_empty() {
            "DL"
        } else {
            name.trim()
        }
    })
}

fn parse(raw: &str, project: &Project) -> Option<Action> {
    if let Some(action) = mpc::parse_command(raw) {
        return Some(action);
    }
    if let Some(cmd) = review::parse_command(raw) {
        return Some(Action::Review(cmd));
    }
    Some(match raw.trim().to_lowercase().as_str() {
        "mesh" | "準備後の軸材" | "準備後のモデル" => Action::Layer(Layer::Prepared),
        "building" | "建物" => Action::Layer(Layer::Building),
        "plan" | "top" | "伏図" => Action::View(View::Plan),
        "3d" | "立体図" => Action::View(View::Orbit),
        "front" | "軸組図" => Action::View(View::Elevation),
        "fit" | "ze" | "全体表示" => Action::Fit,
        "split" => Action::Split,
        "table" => Action::Dock(Dock::Members),
        "geometry" | "拘束" | "通り芯" => Action::Build(Build::Begin(Tool::Geometry)),
        "grid" | "表入力" | "一括編集" => Action::Build(Build::Begin(Tool::Grid)),
        "copystory" | "階複製" => Action::Build(Build::Begin(Tool::Copy)),
        "newsection" | "断面登録" => {
            Action::Build(Build::Library(crate::editing::sections::Pick::Add))
        }
        "editsection" | "断面詳細" => {
            Action::Build(Build::Library(crate::editing::sections::Pick::Change))
        }
        "sections" | "断面リスト" => Action::Dock(Dock::Sections),
        "drawing" | "断面図" => Action::SectionView(true),
        "haunch" | "ハンチ" => Action::Build(Build::Begin(Tool::Profile)),
        "splice" | "継手" => Action::Build(Build::Begin(Tool::Splice)),
        "cantilever" | "張出し床板" | "片持ちスラブ" => {
            Action::Build(Build::Begin(Tool::Edge))
        }
        "balcony" | "バルコニー" => Action::Build(Build::NewEdge(1)),
        "corner" | "出隅" => Action::Build(Build::NewEdge(2)),
        "size" | "断面寸法" => Action::Build(Build::Begin(Tool::Resize)),
        "sizeall" | "共有寸法" => Action::Build(Build::SharedResize),
        "help" | "?" => Action::Dock(Dock::Help),
        "reportissue" | "お問い合わせ" => Action::Contact(contact::Source::Screen),
        "theme" => Action::Dock(Dock::Palette),
        "calculate" | "計算実行" => Action::Calculation(calculation::Cmd::Show),
        "report" | "計算書" => {
            Action::Output(output::Cmd::Show(crate::project::OutputKind::Report))
        }
        "drawings" | "図面" => {
            Action::Output(output::Cmd::Show(crate::project::OutputKind::InputSheets))
        }
        "recorded" | "検定記録" => Action::Recorded,
        "check" | "断面算定" | "一括検定" => Action::Check,
        "triple" => Action::Layout(Layout::Triple),
        "start" | "スタート" => Action::Home,
        "open" => Action::Open,
        "save" => Action::Build(Build::Save(false)),
        "saveas" => Action::Build(Build::Save(true)),
        "undo" => Action::Build(Build::History(false)),
        "redo" => Action::Build(Build::History(true)),
        "new" => Action::Build(Build::Begin(Tool::New)),
        "column" => Action::Build(Build::Begin(Tool::Column)),
        "girder" => Action::Build(Build::Begin(Tool::Girder)),
        "一本材" | "girderrun" => Action::Build(Build::Begin(Tool::GirderRun)),
        "brace" => Action::Build(Build::Begin(Tool::Brace)),
        "beam" | "joist" => Action::Build(Build::Begin(Tool::Beam)),
        "解析条件" | "frame" => Action::Build(Build::Begin(Tool::Frame(
            crate::editing::frame::Page::Common,
        ))),
        "剛域" => Action::Build(Build::Begin(Tool::Frame(crate::editing::frame::Page::Zone))),
        "材端条件" => {
            Action::Build(Build::Begin(Tool::Frame(crate::editing::frame::Page::Ends)))
        }
        "部材剛性" => Action::Build(Build::Begin(Tool::Frame(
            crate::editing::frame::Page::Factors,
        ))),
        "スラブ取付き" => {
            Action::Build(Build::Begin(Tool::Frame(crate::editing::frame::Page::Slab)))
        }
        "仕口パネル" => Action::Build(Build::Begin(Tool::Frame(
            crate::editing::frame::Page::Panels,
        ))),
        "材料" | "材料管理" | "materials" => Action::Build(Build::Begin(Tool::Materials)),
        "階" | "剛床" | "階・剛床" | "levels" | "story" => {
            Action::Build(Build::Begin(Tool::Levels))
        }
        "柱脚" | "柱脚リスト" | "columnbase" => {
            Action::Build(Build::Begin(Tool::ColumnBase))
        }
        "基礎" | "支点条件" | "foundation" => Action::Build(Build::Begin(Tool::Foundation)),
        "基礎梁" => Action::Build(Build::Begin(Tool::Girder)),
        "自重" | "自重算定条件" | "selfweight" => {
            Action::Build(Build::Begin(Tool::Weight(false)))
        }
        "付加重量" | "weight" => Action::Build(Build::Begin(Tool::Weight(true))),
        "床荷重" | "floorload" => Action::Build(Build::Begin(Tool::Loads(
            crate::editing::loads::Kind::Floor,
        ))),
        "部材荷重" | "memberload" => Action::Build(Build::Begin(Tool::Loads(
            crate::editing::loads::Kind::Member,
        ))),
        "節点荷重" | "nodalload" => Action::Build(Build::Begin(Tool::Loads(
            crate::editing::loads::Kind::Nodal,
        ))),
        "post" => Action::Build(Build::Begin(Tool::Post)),
        "slab" => Action::Build(Build::Begin(Tool::Slab)),
        "wall" | "壁" => Action::Build(Build::Begin(Tool::Wall)),
        "opening" | "壁開口" => Action::Build(Build::Begin(Tool::Attribute(Property::Opening))),
        "slit" | "外周スリット" => {
            Action::Build(Build::Begin(Tool::Attribute(Property::Slit)))
        }
        "cut" | "開口際スリット" => {
            Action::Build(Build::Begin(Tool::Attribute(Property::Cuts)))
        }
        "walldl" | "壁自重" => Action::Build(Build::Begin(Tool::Attribute(Property::Weight))),
        "walloffset" | "壁位置" => {
            Action::Build(Build::Begin(Tool::Attribute(Property::Alignment)))
        }
        "move" | "移動" => Action::Build(Build::Begin(Tool::Transform(Transform::Translate))),
        "movenode" | "節点移動" => Action::Build(Build::Begin(Tool::Move)),
        "movei" | "i端移動" => Action::Build(Build::Begin(Tool::Transform(Transform::End(0)))),
        "movej" | "j端移動" => Action::Build(Build::Begin(Tool::Transform(Transform::End(1)))),
        "rotate" | "回転" => Action::Build(Build::Begin(Tool::Transform(Transform::Rotate))),
        "copy" | "複写" => Action::Build(Build::Begin(Tool::Transform(Transform::Copy))),
        "array" | "配列" => Action::Build(Build::Begin(Tool::Transform(Transform::Array))),
        "delete" => Action::Build(Build::Begin(Tool::Delete)),
        "through" => Action::Through,
        "perspective" | "透視" => Action::Perspective(Some(true)),
        "parallel" | "平行投影" => Action::Perspective(Some(false)),
        "投影" => Action::Perspective(None),
        "profile" => Action::Profiles(None),
        "solid" | "立体表示" => Action::Solid,
        "select" => Action::Pick,
        id => {
            if let Some(i) = project
                .model()
                .stories
                .iter()
                .position(|s| s.name.eq_ignore_ascii_case(id))
            {
                Action::Level(i)
            } else if let Some(i) = id
                .strip_suffix('f')
                .and_then(|n| n.parse::<usize>().ok())
                .and_then(|n| n.checked_sub(1))
                .filter(|&i| i < project.model().stories.len())
            {
                Action::Level(i)
            } else if let Some(i) = project
                .axes
                .iter()
                .position(|a| a.name.eq_ignore_ascii_case(id))
            {
                Action::Axis(i)
            } else {
                Action::Select(project.members.iter().position(|m| {
                    m.key.eq_ignore_ascii_case(id) || m.key.strip_prefix('#') == Some(id)
                })?)
            }
        }
    })
}
mod autosave;
mod batch;
mod build;
mod calculation;
mod contact;
mod detail;
mod dock;
#[cfg(windows)]
mod files;
mod floor_checks;
mod ime;
mod lesson;
#[cfg(target_arch = "wasm32")]
mod mobile;
mod mpc;
mod output;
mod ratios;
mod review;
mod ribbon;
mod schedule;
mod section_figure;
mod sidebars;
mod sources;
mod start;
mod table;
mod viewport;
struct Controls<'a, 'b> {
    compact: bool,
    #[cfg(target_arch = "wasm32")]
    free_readout: bool,
    c: Colors,
    s: &'a State,
    editor: &'a Editor,
    cx: &'a Context<'b, Shell>,
}

impl Controls<'_, '_> {
    fn panel_button(&self, label: impl Into<String>, a: Action, on: bool) -> Div {
        self.button(label, a, on)
            .when(self.compact, |b| b.h(px(40.)))
    }
    fn button(&self, label: impl Into<String>, a: Action, on: bool) -> Div {
        let c = self.c;
        let warm = matches!(a, Action::Select(_) | Action::Part(..));
        let fg = if on {
            if warm { HOT } else { WHITE }
        } else {
            c.ink
        };
        let bg = if warm { PEACH } else { c.accent };
        row()
            .justify_center()
            .px(px(8.))
            .h(px(26.))
            .rounded(px(9.))
            .cursor_pointer()
            .text_color(rgb(fg))
            .when(on, |d| {
                d.bg(rgb(bg)).font_weight(gpui::FontWeight::SEMIBOLD)
            })
            .when(!on, |d| d.hover(move |d| d.bg(rgb(c.mint))))
            .on_mouse_down(
                MouseButton::Left,
                self.cx
                    .listener(move |s, _: &MouseDownEvent, _, cx| s.run(a, cx)),
            )
            .children(Some(label.into()).filter(|s| !s.is_empty()))
    }
}

impl Render for Shell {
    fn render(&mut self, window: &mut Window, cx: &mut Context<Self>) -> impl IntoElement {
        self.observe_changes(cx);
        let size = window.viewport_size();
        let w = f32::from(size.width);
        let h = f32::from(size.height);
        let scale = window.scale_factor();
        if w < 1. || h < 1. {
            return div().into_any_element();
        }
        let visible_h = f32::from(window.fully_visible_bounds().bottom()).clamp(1., h);
        if self.start.visible || self.contact.is_some() {
            #[cfg(target_arch = "wasm32")]
            mobile::clear_bounds();
            if self.started
                && self.dirty
                && let Ok(gpu) = &mut self.renderer
            {
                match gpu.draw(&mut [], [w, h], scale) {
                    Ok(true) => self.dirty = false,
                    Ok(false) => window.request_animation_frame(),
                    Err(e) => self.renderer = Err(format!("{e:#}")),
                }
            }
            if let Some(form) = &self.contact {
                return form.view(self, w, visible_h, cx).into_any_element();
            }
            return self.start_view(w, visible_h, cx).into_any_element();
        }
        let mut f = self.state.frame(w, h);
        let comparison = if self.editor.tool == Some(Tool::Copy) {
            self.editor.transfer.comparison()
        } else {
            None
        };
        let table = self.state.dock == Dock::Command
            && (self.editor.tool == Some(Tool::Grid) || !self.editor.transfer.details.is_empty());
        if self.lesson.enabled && self.state.dock == Dock::Command && !self.state.expanded {
            f.reserve_dock(h, 124.);
        }
        batch::layout(&mut f, w, h, table, comparison.is_some());
        #[cfg(target_arch = "wasm32")]
        let panel = self.mobile_layout(&mut f, w, visible_h);
        let c = Colors::new(&self.state);
        if !self.started {
            self.started = true;
            window.request_animation_frame();
        } else if self.dirty || self.last != Some(([w, h], scale)) {
            self.last = Some(([w, h], scale));
            let mut old = std::mem::take(&mut self.sheets);
            self.sheets = f
                .panes
                .iter()
                .enumerate()
                .map(|(i, &(view, r))| {
                    let mut key = Key::new(&self.state, view, r, c.beam);
                    key.moving = view == View::Orbit
                        && self
                            .drag
                            .as_ref()
                            .is_some_and(|d| d.view == view && d.moved)
                        && self.editor.tool.is_none()
                        && self.state.view_layer() == Layer::Building;
                    if let Some(levels) = comparison {
                        key.level = levels[i];
                    }
                    let mut sheet = if let Some(i) = old.iter().position(|sh| sh.key == key) {
                        old.swap_remove(i)
                    } else {
                        Sheet::new(&self.state, key, c.beam)
                    };
                    sheet.highlight(&self.state);
                    if self.state.dock == Dock::Review {
                        if let Some(dir) = self.review.seismic {
                            if self.review.show_response() {
                                sheet.story_response(&self.state, dir);
                            } else {
                                sheet.seismic_loads(&self.state, dir);
                            }
                        } else if let Some(point) = self.review.marker(&self.state, view) {
                            sheet.marker(point, 9., ORANGE);
                        }
                    }
                    self.editor.overlay(&self.state, view, &mut sheet);
                    sheet
                })
                .collect();
            if let Ok(gpu) = &mut self.renderer {
                match gpu.draw(&mut self.sheets, [w, h], scale) {
                    Ok(true) => self.dirty = false,
                    Ok(false) => window.request_animation_frame(),
                    Err(e) => self.renderer = Err(format!("{e:#}")),
                }
            }
        }
        #[cfg(target_arch = "wasm32")]
        if let Some((g, drag)) = self.waiting.take()
            && let Some(sheet) = self.sheets.iter().find(|sh| sh.gpu.generation() == Some(g))
        {
            if sheet.gpu.pending().is_some() {
                self.waiting = Some((g, drag));
                window.request_animation_frame();
            } else {
                let end = drag.end;
                self.picking = Some(drag);
                self.finish_pick(end, cx);
            }
        }
        #[cfg(target_arch = "wasm32")]
        if let Some((g, p)) = self.hover_wait.take()
            && let Some(sheet) = self.sheets.iter().find(|sh| sh.gpu.generation() == Some(g))
        {
            if sheet.gpu.pending().is_some() {
                self.hover_wait = Some((g, p));
                window.request_animation_frame();
            } else {
                self.state.hover = sheet.pick(p, None, false).first().copied();
                self.dirty = true;
                cx.notify();
            }
        }
        let mut root = div()
            .relative()
            .size_full()
            .overflow_hidden()
            .bg(rgb(c.line))
            .font_family(UI_FONT)
            .text_size(px(13.))
            .line_height(px(18.))
            .text_color(rgb(c.ink))
            .track_focus(&self.focus)
            .on_key_down(cx.listener(Self::key))
            .on_mouse_move(cx.listener(|shell, e: &MouseMoveEvent, _, cx| {
                if shell.state.sources_open
                    || (shell.loading && shell.calculation.running.is_none())
                {
                    return;
                }
                let p = xy(e.position);
                if let Some(pick) = &mut shell.picking {
                    if e.pressed_button == Some(MouseButton::Left) {
                        pick.end = p
                    } else {
                        shell.picking = None
                    }
                    cx.notify();
                    return;
                }
                if shell.drag.is_none() && shell.editor.drawing() {
                    shell.drawing_hover(p, cx);
                    return;
                }
                if shell.drag.is_none() {
                    #[cfg(target_arch = "wasm32")]
                    {
                        shell.hover_wait = shell
                            .sheets
                            .iter()
                            .find(|sh| sh.rect.contains(p))
                            .and_then(|sh| sh.gpu.pending())
                            .map(|g| (g, p));
                        if shell.hover_wait.is_some() {
                            cx.notify();
                            return;
                        }
                    }
                    let id = shell
                        .sheets
                        .iter()
                        .find(|sh| sh.rect.contains(p))
                        .and_then(|sh| sh.pick(p, None, false).first().copied());
                    if shell.state.hover != id {
                        shell.state.hover = id;
                        shell.dirty = true;
                        cx.notify()
                    }
                }
                if let Some(d) = shell.drag.as_mut() {
                    if e.pressed_button != Some(MouseButton::Right) {
                        shell.drag = None;
                        shell.dirty = true;
                        cx.notify();
                        return;
                    }
                    let p = xy(e.position);
                    let v = offset(p, d.start);
                    if d.moved || v[0].hypot(v[1]) > 3. {
                        d.moved = true;
                        shell.state.cameras[d.view as usize].drag(
                            d.view,
                            offset(p, d.last),
                            e.modifiers.shift,
                            e.modifiers.control,
                            offset(d.start, d.center),
                        );
                        d.last = p;
                        shell.dirty = true;
                        cx.notify();
                    }
                }
            }))
            .on_mouse_up(
                MouseButton::Left,
                cx.listener(|shell, e: &MouseUpEvent, _, cx| shell.finish_pick(xy(e.position), cx)),
            )
            .on_mouse_up(
                MouseButton::Right,
                cx.listener(|shell, _: &MouseUpEvent, _, cx| {
                    if let Some(d) = shell.drag.take() {
                        if d.moved {
                            shell.dirty = true;
                            cx.notify()
                        } else {
                            shell.run(Action::Submit, cx)
                        }
                    }
                }),
            );
        let controls = Controls {
            compact: self.compact(),
            #[cfg(target_arch = "wasm32")]
            free_readout: self.mobile.active && self.mobile.free_readout,
            c,
            s: &self.state,
            editor: &self.editor,
            cx,
        };
        #[cfg(target_arch = "wasm32")]
        if let Some(panel) = panel {
            return controls
                .mobile_view(root, self, &f, panel, w)
                .into_any_element();
        }
        root = root
            .child(controls.header(w, &self.autosave))
            .child(controls.dock(self, &f, w, h));
        if !self.state.expanded {
            if f.nav > 0. {
                root = root.child(controls.nav(&f));
            }
            if f.inspector > 0. {
                root = if self.editor.tool.is_some() || self.editor.guard.is_some() {
                    root.child(controls.build_panel(&f, w, &self.command))
                } else {
                    root.child(controls.detail(&f, w))
                };
            }
            for ((v, _), sheet) in f.panes.iter().zip(&self.sheets) {
                root = root.child(controls.plane(*v, sheet, self.picking.as_ref()));
            }
            if let Err(e) = &self.renderer {
                root = root.child(
                    at(
                        f.nav + 12.,
                        HEADER + 60.,
                        w - f.nav - f.inspector - 24.,
                        96.,
                    )
                    .p(px(10.))
                    .bg(rgb(PEACH))
                    .text_color(rgb(HOT))
                    .child(format!("Error　図面を表示できません　{e}")),
                );
            }
        }
        if self.state.sources_open
            && self.state.stage == 3
            && let Some(menu) = controls.sources(w, h)
        {
            root = root.child(menu);
        }
        root.into_any_element()
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn 部材の編集と階複製と節点移動を区別する() {
        let p = Project::example();
        for (key, t) in [
            ("move", Tool::Transform(Transform::Translate)),
            ("movenode", Tool::Move),
            ("movei", Tool::Transform(Transform::End(0))),
            ("movej", Tool::Transform(Transform::End(1))),
            ("rotate", Tool::Transform(Transform::Rotate)),
            ("copy", Tool::Transform(Transform::Copy)),
            ("array", Tool::Transform(Transform::Array)),
            ("copystory", Tool::Copy),
        ] {
            assert!(
                parse(key, &p) == Some(Action::Build(Build::Begin(t))),
                "{key}"
            );
        }
    }
    #[test]
    fn 線形解析は省略時に固定荷重を選び明示したケース名を保持する() {
        assert_eq!(solve_case("SOLVE"), Some("DL"));
        assert_eq!(solve_case(" solve  P 2 "), Some("P 2"));
        assert_eq!(solve_case("solver"), None);
    }

    #[test]
    fn コマンドは実在する階と番号に限定する() {
        let p = Project::example();
        assert!(parse("solid", &p) == Some(Action::Solid));
        assert!(parse("透視", &p) == Some(Action::Perspective(Some(true))));
        assert!(parse("parallel", &p) == Some(Action::Perspective(Some(false))));
        assert!(parse("mesh", &p) == Some(Action::Layer(Layer::Prepared)));
        assert!(parse("準備後のモデル", &p) == Some(Action::Layer(Layer::Prepared)));
        assert!(parse("building", &p) == Some(Action::Layer(Layer::Building)));
        assert!(parse("sections", &p) == Some(Action::Dock(Dock::Sections)));
        assert!(parse("断面図", &p) == Some(Action::SectionView(true)));
        assert!(parse("haunch", &p) == Some(Action::Build(Build::Begin(Tool::Profile))));
        assert!(parse("SIZE", &p) == Some(Action::Build(Build::Begin(Tool::Resize))));
        assert!(parse("共有寸法", &p) == Some(Action::Build(Build::SharedResize)));
        assert!(parse(" #0 ", &p) == Some(Action::Select(0)));
        assert!(parse("#9000", &p).is_none());
        assert!(parse("5f", &p).is_none());
        assert!(parse("2F", &p) == Some(Action::Level(1)));
        assert!(parse("y1", &p) == Some(Action::Axis(4)));
        assert!(parse("FRONT", &p) == Some(Action::View(View::Elevation)));
    }
}

#[cfg(target_arch = "wasm32")]
mod storage;
