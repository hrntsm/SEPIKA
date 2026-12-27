use super::*;

impl Controls<'_, '_> {
    pub(super) fn header(&self, w: f32) -> Div {
        let c = self.c;
        let s = self.s;
        let wide = w > 1120.;
        let brand = row()
            .absolute()
            .w_full()
            .h(px(40.))
            .px(px(14.))
            .gap(px(if wide { 10. } else { 5. }))
            .bg(rgb(c.bar))
            .text_color(rgb(WHITE))
            .child(
                div().size(px(30.)).rounded(px(7.)).bg(rgb(c.mint)).child(
                    svg()
                        .size(px(30.))
                        .data(crate::icons::squid())
                        .text_color(rgb(c.bar)),
                ),
            )
            .child(
                bold("S E P I K A")
                    .font_family("Segoe UI")
                    .text_size(px(16.)),
            )
            .child(
                div()
                    .ml(px(4.))
                    .pl(px(16.))
                    .border_l_1()
                    .border_color(rgb(c.mint))
                    .text_size(px(14.))
                    .max_w(px(w * 0.20))
                    .truncate()
                    .child(s.project.title.clone()),
            )
            .child(format!(
                "{} 階層　{} 件",
                s.project.model().stories.len(),
                s.project.members.len()
            ))
            .child(
                div()
                    .rounded(px(7.))
                    .px(px(8.))
                    .bg(rgb(c.mint))
                    .text_color(rgb(c.bar))
                    .child(if s.project.unsaved() {
                        "● 未保存"
                    } else if s.project.path.is_some() {
                        "保存済"
                    } else {
                        "表示例"
                    }),
            )
            .child(spacer())
            .children(
                [
                    ("新規", Action::Build(Build::Begin(Tool::New))),
                    ("開く", Action::Open),
                    ("保存", Action::Build(Build::Save(false))),
                    ("別名保存", Action::Build(Build::Save(true))),
                    ("元に戻す", Action::Build(Build::History(false))),
                    ("やり直す", Action::Build(Build::History(true))),
                    ("？", Action::Dock(Dock::Help)),
                ]
                .into_iter()
                .map(|(name, a)| {
                    self.button(name, a, false)
                        .px(px(if wide { 8. } else { 5. }))
                        .bg(rgb(c.mint))
                }),
            );
        let mut tabs = row()
            .absolute()
            .top(px(40.))
            .px(px(10.))
            .w_full()
            .h(px(43.))
            .bg(rgb(c.mint))
            .border_b_1()
            .border_color(rgb(c.line));
        for (i, txt) in STAGES.into_iter().enumerate() {
            let on = s.stage == i;
            let ico = ["house", "load", "solver", "result", "sect", "report"][i];
            tabs = tabs.child(
                self.button("", Action::Stage(i), false)
                    .mt(px(5.))
                    .h(px(37.))
                    .px(px(if wide { 14. } else { 8. }))
                    .border_1()
                    .border_color(rgb(c.line))
                    .rounded_b_none()
                    .rounded_t(px(10.))
                    .bg(rgb(if on { WHITE } else { c.rail }))
                    .when(on, |d| d.border_t_4().border_color(rgb(c.accent)))
                    .child(icon(ico, 18.).text_color(rgb(c.bar)))
                    .child(bold(txt).text_size(px(13.))),
            );
        }
        tabs = tabs.child(spacer()).child(
            row().rounded(px(15.)).p(px(3.)).bg(rgb(WHITE)).children(
                [
                    Layout::Standard,
                    Layout::Orbit,
                    Layout::Pair,
                    Layout::Triple,
                ]
                .into_iter()
                .enumerate()
                .map(|(i, l)| {
                    self.button("", Action::Layout(l), s.layout == l)
                        .rounded(px(13.))
                        .child(
                            icon(["plan", "cube", "split", "split"][i], 15.)
                                .text_color(rgb(if s.layout == l { WHITE } else { c.bar })),
                        )
                        .child(["標準", "立体図", "二図＋表", "三図"][i])
                }),
            ),
        );
        let mut strip = row()
            .absolute()
            .top(px(83.))
            .w_full()
            .h(px(65.))
            .bg(rgb(WHITE))
            .px(px(12.))
            .gap(px(if wide { 6. } else { 3. }))
            .border_b_1()
            .border_color(rgb(c.line));
        let tools: [&[(&str, &str)]; 6] = [
            &[
                ("選択", "pick"),
                ("柱", "column"),
                ("大梁", "girder"),
                ("小梁", "girder"),
                ("間柱", "column"),
                ("ブレース", "brace"),
                ("床板", "plane"),
                ("壁", "plane"),
                ("移動", "node"),
                ("複製", "stack"),
                ("削除", "minus"),
            ],
            &[
                ("床荷重", "plane"),
                ("部材荷重", "load"),
                ("付加重量", "stack"),
            ],
            &[
                ("準備計算", "solver"),
                ("応力解析", "flow"),
                ("解析条件", "edit"),
            ],
            &[("応力図", "result"), ("変形図", "flow"), ("反力", "load")],
            &[("断面", "sect"), ("検定範囲", "dim"), ("継手", "joint")],
            &[("計算書", "report"), ("図面", "plan")],
        ];
        let tile = |name: &'static str, ico: &str, a: Action, selected: bool| {
            self.button("", a, false)
                .flex_col()
                .gap(px(1.))
                .h(px(50.))
                .min_w(px(if wide { 51. } else { 40. }))
                .px(px(if wide { 6. } else { 3. }))
                .text_size(px(if wide { 13. } else { 12. }))
                .border_1()
                .border_color(rgb(if selected { 0xf2a268 } else { c.line }))
                .shadow_sm()
                .bg(rgb(if selected {
                    PEACH
                } else if matches!(a, Action::Tool(_) | Action::Dimensions | Action::Labels) {
                    c.rail
                } else {
                    WHITE
                }))
                .text_color(rgb(if selected { HOT } else { c.accent }))
                .child(icon(ico, 21.).text_color(rgb(if selected { HOT } else { c.accent })))
                .child(name)
        };
        for &(name, ico) in tools[s.stage] {
            let a = match name {
                "選択" => Action::Pick,
                "柱" => Action::Build(Build::Begin(Tool::Column)),
                "大梁" => Action::Build(Build::Begin(Tool::Girder)),
                "小梁" => Action::Build(Build::Begin(Tool::Beam)),
                "間柱" => Action::Build(Build::Begin(Tool::Post)),
                "床板" => Action::Build(Build::Begin(Tool::Slab)),
                "ブレース" => Action::Build(Build::Begin(Tool::Brace)),
                "壁" => Action::Build(Build::Begin(Tool::Wall)),
                "移動" => Action::Build(Build::Begin(Tool::Move)),
                "複製" => Action::Build(Build::Begin(Tool::Copy)),
                "削除" => Action::Build(Build::Begin(Tool::Delete)),
                "断面" => Action::Tab(1),
                "検定範囲" => Action::Tab(2),
                _ => Action::Tool(name),
            };
            let active = match a {
                Action::Pick => self.editor.tool.is_none(),
                Action::Build(Build::Begin(t)) => self.editor.tool == Some(t),
                _ => false,
            };
            strip = strip.child(tile(name, ico, a, active));
        }
        strip = strip
            .child(
                div()
                    .h(px(32.))
                    .mx(px(4.))
                    .border_l_1()
                    .border_color(rgb(c.line)),
            )
            .child(
                tile("寸法", "dim", Action::Dimensions, false)
                    .when(!s.dimensions, |d| d.opacity(0.55)),
            )
            .child(tile("符号", "doc", Action::Labels, false).when(!s.labels, |d| d.opacity(0.55)))
            .child(spacer())
            .child(tile(
                "断面リスト",
                "data",
                Action::Dock(Dock::Sections),
                s.dock == Dock::Sections,
            ))
            .child(tile(
                "配色",
                "palette",
                Action::Dock(Dock::Palette),
                s.dock == Dock::Palette,
            ))
            .child(tile("貫通", "pick", Action::Through, s.through))
            .child(tile("全体表示", "reset", Action::Fit, false));
        at(0., 0., w, HEADER).child(brand).child(tabs).child(strip)
    }
}
