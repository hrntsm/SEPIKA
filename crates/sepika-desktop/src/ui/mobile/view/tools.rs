use super::*;

impl Controls<'_, '_> {
    pub(super) fn detail_tools(&self, sh: &Shell) -> Div {
        use crate::editing::{frame::Page as FramePage, sections::Pick};
        let tool = |t: Tool| self.key_button(t.name(), Action::Build(Build::Begin(t)), false);
        let library =
            |name: &str, pick| self.key_button(name, Action::Build(Build::Library(pick)), false);
        let group = || row().flex_wrap().gap(px(6.));
        let mut p = div()
            .flex()
            .flex_col()
            .gap(px(8.))
            .child(bold("詳細編集"))
            .child(
                group()
                    .child(library("断面登録", Pick::Add))
                    .child(tool(Tool::Materials))
                    .child(tool(Tool::Frame(FramePage::Common)))
                    .child(tool(Tool::Grid))
                    .child(self.key_button(
                        "地震力条件",
                        Action::Review(review::Cmd::Conditions),
                        false,
                    )),
            )
            .child(bold("選択した部材"))
            .child(self.s.summary());
        if !self.s.selection.is_empty() {
            p = p
                .child(
                    group()
                        .when(self.s.selection.len() == 1, |d| {
                            d.child(library("断面詳細", Pick::Change))
                        })
                        .children([Tool::Assign, Tool::Resize, Tool::Duplicate].map(tool)),
                )
                .child(
                    group().children(
                        [Tool::Profile, Tool::Ends, Tool::Splice, Tool::Offset].map(tool),
                    ),
                );
        } else {
            p = p.child("断面を変更するには図面で部材を選択してください。");
        }
        p.child(self.history_controls(sh))
            .child("表入力は図面で選んだ部材に絞って始めます。対象は「表設定」で変更できます。")
    }

    pub(super) fn drawing_tools(&self, sh: &Shell) -> Div {
        let s = self.s;
        let tools = |items: &[Tool]| {
            row().flex_wrap().gap(px(5.)).children(
                items
                    .iter()
                    .map(|&t| self.key_button(t.name(), Action::Build(Build::Begin(t)), false)),
            )
        };
        let mut menu = div().flex().flex_col().gap(px(7.))
            .child(bold("部材を配置"))
            .child(tools(&[Tool::Column, Tool::Girder, Tool::Brace, Tool::Move]))
            .child(tools(&[Tool::Beam, Tool::Slab, Tool::Post, Tool::Wall, Tool::Edge]))
            .child("点はタップ、または長押しして位置を調整し、指を離して指定。小梁・床板は伏図、間柱・壁は軸組図で領域を指定します。")
            .child(self.history_controls(sh))
            .child(bold("階・通り"));
        let levels = s
            .project
            .model()
            .stories
            .iter()
            .enumerate()
            .rev()
            .map(|(i, st)| {
                self.key_button(
                    &st.name,
                    Action::Level(i),
                    i == s.level && s.view == View::Plan,
                )
            });
        let axes = s.project.axes.iter().enumerate().map(|(i, a)| {
            self.key_button(
                &a.name,
                Action::Axis(i),
                i == s.axis && s.view == View::Elevation,
            )
        });
        menu = menu
            .child(row().flex_wrap().gap(px(4.)).children(levels))
            .child(row().flex_wrap().gap(px(4.)).children(axes))
            .child(bold("選択した部材を編集"));
        if s.selection.is_empty() {
            menu = menu.child(
                "図面で対象を選んでから作図を開くと、移動・回転・複写・配列・削除ができます。",
            );
        } else {
            menu = menu
                .child(tools(&Transform::ALL.map(Tool::Transform)))
                .child(tools(&[Tool::Delete, Tool::GirderRun, Tool::Crossing]));
        }
        menu.child(bold("建物の設定"))
            .child(tools(&[Tool::Geometry, Tool::Levels]))
    }

    pub(super) fn drawing_bar(&self, t: Tool, panel: &Panel, top: f32, w: f32) -> Div {
        let e = self.editor;
        let mut bar = at(0., top, w, DRAW_BAR)
            .flex()
            .items_center()
            .gap(px(5.))
            .px(px(5.))
            .bg(rgb(self.c.paper));
        if w < SIDE_WIDTH {
            let open = panel.page == Page::Edit;
            let label = if open {
                "図面"
            } else if e.draft.ops.is_empty() {
                "設定"
            } else {
                "変更案"
            };
            bar = bar.child(self.toggle(label, Toggle::Settings, open));
        }
        bar = bar.child(bold(e.drawing_hint(t, self.s)).flex_1().truncate());
        if e.can_back_point() {
            bar = bar.child(self.key_button("1点戻す", Action::Build(Build::BackPoint), false));
        }
        bar
    }
}
