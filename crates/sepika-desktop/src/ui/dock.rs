use super::*;

impl Controls<'_, '_> {
    pub(super) fn dock(&self, shell: &Shell, f: &Frame, w: f32, h: f32) -> Div {
        let s = self.s;
        let c = self.c;
        let mut tabs = row()
            .w_full()
            .h(px(DOCK_TAB))
            .px(px(10.))
            .bg(rgb(c.rail))
            .border_t_1()
            .border_color(rgb(c.line));
        for (d, n) in [
            (Dock::Command, "コマンド"),
            (Dock::Members, "部材表"),
            (Dock::Messages, "診断"),
            (Dock::Sections, "断面リスト"),
        ] {
            tabs = tabs.child(self.button(n, Action::Dock(d), s.dock == d));
        }
        tabs = tabs
            .child(spacer())
            .when(
                matches!(s.dock, Dock::Members | Dock::Sections) && !shell.detached,
                |d| d.child(self.button("別ウィンドウ", Action::Detach, false)),
            )
            .child(self.button("建物構成", Action::Nav, s.nav))
            .child(self.button("部材情報", Action::Inspector, s.inspect))
            .child(self.button(
                if s.expanded {
                    "元に戻す"
                } else {
                    "最大化"
                },
                Action::Expand,
                false,
            ));
        let mut area = div()
            .id("dock")
            .overflow_y_scroll()
            .px(px(12.))
            .w_full()
            .h(px(h - f.bottom - DOCK_TAB - FOOT));
        match s.dock {
            Dock::Command => {
                area = area.children(shell.history.iter().map(|msg| {
                    row()
                        .h(px(32.))
                        .child(bold("Info").rounded(px(9.)).bg(rgb(c.mint)).px(px(8.)))
                        .child(msg.clone())
                }));
            }
            Dock::Members | Dock::Sections => {
                area = area.child(table::contents(s, s.dock, self.cx.entity()));
            }
            Dock::Messages => {
                area = area.child(
                    div()
                        .pt(px(12.))
                        .child("準備計算は未実行です。表示例には解析結果がありません。"),
                );
            }
            Dock::Help => {
                let help = [
                    "右ドラッグ　平面は移動、立体は回転　／　Shift＋右　移動　／　ホイール　ズーム　／　Ctrl＋Shift＋クリック　G1 の区間選択",
                    "コマンド　plan ・ 3d ・ front ・ split ・ fit ・ 1f ～ 3f ・ #301 ・ table ・ theme　　Enter で確定、Esc で取消",
                    "表示例では G1 の選択と表示の変更ができます。物件の編集や計算は行いません。",
                ];
                area = area.children(help.into_iter().map(|line| div().mt(px(7.)).child(line)));
            }
            Dock::Palette => {
                let settings = |title: &'static str,
                                names: [&'static str; 3],
                                key: fn(usize) -> Action,
                                index: usize| {
                    row().child(bold(title)).children(
                        names
                            .into_iter()
                            .enumerate()
                            .map(|(i, n)| self.button(n, key(i), index == i)),
                    )
                };
                let colors = row()
                    .mt(px(10.))
                    .gap(px(32.))
                    .child(settings("テーマ", THEMES, Action::Theme, s.theme))
                    .child(settings(
                        "背景",
                        ["白", "生成り", "灰青"],
                        Action::Paper,
                        s.paper,
                    ))
                    .child(settings(
                        "部材",
                        ["テーマ色", "青", "茶"],
                        Action::Ink,
                        s.ink,
                    ));
                let grid = row()
                    .mt(px(6.))
                    .child(settings(
                        "グリッド",
                        ["点", "方眼", "なし"],
                        Action::Grid,
                        s.grid,
                    ))
                    .child(spacer())
                    .child(self.button("閉じる", Action::Dock(Dock::Command), true));
                area = area.child(colors).child(grid);
            }
        }
        let input =
            row()
                .h(px(33.))
                .px(px(12.))
                .w_full()
                .border_t_1()
                .border_color(rgb(c.line))
                .child(icon("cmd", 16.).text_color(rgb(c.accent)))
                .child(bold("コマンド"))
                .child(div().ml(px(10.)).text_color(rgb(c.bar)).child(
                    if shell.command.is_empty() {
                        format!(
                            "コマンドを入力　　plan  /  3d  /  front  /  fit  /  #{}",
                            s.member(0)
                        )
                    } else {
                        format!("{}│", shell.command)
                    },
                ))
                .child(spacer())
                .child(self.button("↵", Action::Submit, false).bg(rgb(c.rail)));
        let status = row()
            .h(px(25.))
            .w_full()
            .bg(rgb(c.bar))
            .text_color(rgb(WHITE))
            .px(px(12.))
            .gap(px(14.))
            .child(format!("{} SL", LEVELS[s.level]))
            .child("表示例")
            .child(STAGES[s.stage])
            .child(spacer())
            .child(if let Some(i) = s.selected {
                format!(
                    "G1　#{}　{}",
                    s.member(i),
                    ["全体", "区間 A", "区間 B"][s.part]
                )
            } else {
                "未選択".into()
            })
            .child("mm");
        at(0., f.bottom, w, h - f.bottom)
            .bg(rgb(WHITE))
            .child(tabs)
            .child(area)
            .child(input)
            .child(status)
    }
}
