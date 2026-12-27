use crate::{
    gpu::Renderer,
    icons::icon,
    scene::{AXES, ORANGE, Sheet},
    state::*,
};
use gpui::{
    Context, Div, Entity, FocusHandle, KeyDownEvent, MouseButton, MouseDownEvent, MouseMoveEvent,
    MouseUpEvent, Render, ScrollDelta, ScrollEvent, Window, div, prelude::*, px, rgb, svg,
};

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
    Layout(Layout),
    Dock(Dock),
    Expand,
    Detach,
    Nav,
    Inspector,
    Stage(usize),
    Level(usize),
    View(View),
    Layer(usize),
    Select(usize),
    Part(usize),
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

pub struct Shell {
    focus: FocusHandle,
    renderer: Result<Renderer, String>,
    state: State,
    sheets: Vec<Sheet>,
    drag: Option<Drag>,
    command: String,
    previous: String,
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
        Self {
            focus,
            renderer: Renderer::new(window).map_err(|e| format!("{e:#}")),
            state: State::default(),
            sheets: vec![],
            drag: None,
            command: String::new(),
            previous: String::new(),
            history: vec!["表示例　3階　G1 #301　全体を選択".into()],
            started: false,
            dirty: true,
            detached: false,
            last: None,
        }
    }
    fn log(&mut self, msg: String) {
        self.history.insert(0, msg);
        self.history.truncate(30);
    }
    fn run(&mut self, a: Action, cx: &mut Context<Self>) {
        let s = &mut self.state;
        let msg = match a {
            Action::Layout(l) => {
                s.set_layout(l);
                format!("画面配置　{}", ["標準", "立体図", "二図＋表"][l as usize])
            }
            Action::Dock(d) => {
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
            Action::Stage(i) => {
                s.stage = i;
                format!("{}　画面プレビュー", STAGES[i])
            }
            Action::Level(i) => {
                s.level = i;
                format!("{} に移動", LEVELS[i])
            }
            Action::View(v) => {
                s.view = v;
                s.expanded = false;
                v.title().into()
            }
            Action::Layer(i) => {
                s.layer = i;
                format!("表示例　{}", ["建物", "解析", "重ね表示"][i])
            }
            Action::Select(i) => {
                s.select(Some(i));
                format!(
                    "{}　G1 #{}　{} を選択",
                    LEVELS[s.level],
                    s.member(i),
                    AXES[i]
                )
            }
            Action::Part(i) => {
                s.part = i;
                ["全体", "区間 A", "区間 B"][i].into()
            }
            Action::Tab(i) => {
                s.inspect = true;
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
                s.cameras = Default::default();
                s.expanded = false;
                "全体表示".into()
            }
            Action::Tool(t) => {
                s.dock = Dock::Command;
                s.expanded = false;
                s.inspect = true;
                s.tab = if t == "断面" { 1 } else { 0 };
                format!("{t}　表示例です。モデル編集は未接続です")
            }
            Action::Pick => {
                s.expanded = false;
                s.dock = Dock::Command;
                self.command.clear();
                "図面の G1 を選択　Ctrl＋Shift で区間選択".into()
            }
            Action::Cancel => {
                if self.drag.take().is_none() && self.command.is_empty() {
                    if s.expanded {
                        s.expanded = false;
                    } else if s.dock != Dock::Command {
                        s.dock = Dock::Command;
                    } else {
                        s.select(None);
                    }
                }
                self.command.clear();
                "取消".into()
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
                if let Some(a) = parse(&cmd, s.level) {
                    self.previous = cmd;
                    self.run(a, cx);
                    return;
                }
                s.dock = Dock::Command;
                format!("コマンドを確認してください　{cmd}　F1 で操作ガイド")
            }
        };
        self.log(msg);
        self.dirty = true;
        cx.notify();
    }
    fn key(&mut self, e: &KeyDownEvent, _: &mut Window, cx: &mut Context<Self>) {
        let k = &e.keystroke;
        if k.modifiers.control || k.modifiers.alt {
            return;
        }
        match k.key.as_str() {
            "enter" => self.run(Action::Submit, cx),
            "escape" => self.run(Action::Cancel, cx),
            "f1" => self.run(Action::Dock(Dock::Help), cx),
            "backspace" => {
                self.command.pop();
            }
            "up" => self.command = self.previous.clone(),
            _ => {
                if let Some(t) = k
                    .key_char
                    .as_ref()
                    .or_else(|| (k.key.len() == 1).then_some(&k.key))
                    && self.command.len() < 48
                    && !t.chars().any(char::is_control)
                {
                    self.command.push_str(t);
                }
            }
        }
        cx.notify();
    }
}

fn parse(raw: &str, level: usize) -> Option<Action> {
    Some(match raw.trim().to_lowercase().as_str() {
        "plan" | "top" | "伏図" => Action::View(View::Plan),
        "3d" | "perspective" | "立体図" => Action::View(View::Orbit),
        "front" | "軸組図" => Action::View(View::Elevation),
        "fit" | "ze" | "全体表示" => Action::Fit,
        "split" => Action::Split,
        "table" => Action::Dock(Dock::Members),
        "help" | "?" => Action::Dock(Dock::Help),
        "theme" => Action::Dock(Dock::Palette),
        "1f" => Action::Level(0),
        "2f" => Action::Level(1),
        "3f" => Action::Level(2),
        id => {
            let id = id.strip_prefix('#').unwrap_or(id).parse::<usize>().ok()?;
            Action::Select((0..3).find(|i| (level + 1) * 100 + i * 3 + 1 == id)?)
        }
    })
}
mod dock;
mod ribbon;
mod sidebars;
mod table;
mod viewport;
struct Controls<'a, 'b> {
    c: Colors,
    s: &'a State,
    cx: &'a Context<'b, Shell>,
}

impl Controls<'_, '_> {
    fn button(&self, label: impl Into<String>, a: Action, on: bool) -> Div {
        let c = self.c;
        let warm = matches!(a, Action::Select(_) | Action::Part(_));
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
        let size = window.viewport_size();
        let w = f32::from(size.width);
        let h = f32::from(size.height);
        let scale = window.scale_factor();
        let f = self.state.frame(w, h);
        let c = Colors::new(&self.state);
        if !self.started {
            self.started = true;
            window.request_animation_frame();
        } else if self.dirty || self.last != Some(([w, h], scale)) {
            self.last = Some(([w, h], scale));
            self.sheets = f
                .panes
                .iter()
                .map(|&(view, r)| Sheet::new(&self.state, view, r, c.beam))
                .collect();
            if let Ok(gpu) = &mut self.renderer {
                match gpu.draw(&self.sheets, [w, h], scale) {
                    Ok(true) => self.dirty = false,
                    Ok(false) => window.request_animation_frame(),
                    Err(e) => self.renderer = Err(format!("{e:#}")),
                }
            }
        }
        let mut root = div()
            .relative()
            .size_full()
            .overflow_hidden()
            .bg(rgb(c.line))
            .font_family("Yu Gothic UI")
            .text_size(px(13.))
            .line_height(px(18.))
            .text_color(rgb(c.ink))
            .track_focus(&self.focus)
            .on_key_down(cx.listener(Self::key))
            .on_mouse_move(cx.listener(|shell, e: &MouseMoveEvent, _, cx| {
                if let Some(d) = shell.drag.as_mut() {
                    if e.pressed_button != Some(MouseButton::Right) {
                        shell.drag = None;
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
                MouseButton::Right,
                cx.listener(|shell, _: &MouseUpEvent, _, cx| {
                    if let Some(d) = shell.drag.take()
                        && !d.moved
                    {
                        shell.run(Action::Submit, cx)
                    }
                }),
            );
        let controls = Controls {
            c,
            s: &self.state,
            cx,
        };
        root = root
            .child(controls.header(w))
            .child(controls.dock(self, &f, w, h));
        if !self.state.expanded {
            if f.nav > 0. {
                root = root.child(controls.nav(&f));
            }
            if f.inspector > 0. {
                root = root.child(controls.inspector(&f, w));
            }
            for ((v, _), sheet) in f.panes.iter().zip(&self.sheets) {
                root = root.child(controls.plane(*v, sheet));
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
        root
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn 表示階の部材番号だけを選択する() {
        assert!(parse(" #304 ", 2) == Some(Action::Select(1)));
        assert!(parse("#304", 1).is_none());
        assert!(parse("##304", 2).is_none());
    }
    #[test]
    fn 表示コマンドは大文字と小文字を区別しない() {
        assert!(parse("FRONT", 0) == Some(Action::View(View::Elevation)));
        assert!(parse("3D", 0) == Some(Action::View(View::Orbit)));
        assert!(parse("Top", 0) == Some(Action::View(View::Plan)));
        assert!(parse("table", 0) == Some(Action::Dock(Dock::Members)));
    }
}
