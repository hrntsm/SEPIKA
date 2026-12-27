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
            .gap(px(12.))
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
                    .max_w(px(w * 0.29))
                    .truncate()
                    .child(s.project.title.clone()),
            )
            .child(format!(
                "{} 階層　{} 件",
                s.project.model.stories.len(),
                s.project.members.len()
            ))
            .child(
                div()
                    .rounded(px(7.))
                    .px(px(8.))
                    .bg(rgb(c.mint))
                    .text_color(rgb(c.bar))
                    .child(if s.project.path.is_some() {
                        "読取専用"
                    } else {
                        "表示例"
                    }),
            )
            .child(spacer())
            .child(
                self.button("開く　Ctrl＋O", Action::Open, false)
                    .bg(rgb(c.mint)),
            )
            .child(
                self.button("?　操作ガイド", Action::Dock(Dock::Help), false)
                    .bg(rgb(c.mint)),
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
            .gap(px(if wide { 9. } else { 5. }))
            .border_b_1()
            .border_color(rgb(c.line));
        let tools: [&[(&str, &str)]; 6] = [
            &[
                ("選択", "pick"),
                ("断面", "sect"),
                ("継手", "joint"),
                ("ブレース", "brace"),
                ("床板", "plane"),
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
                .min_w(px(if wide { 57. } else { 50. }))
                .px(px(7.))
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
                "断面" => Action::Tab(1),
                "検定範囲" => Action::Tab(2),
                _ => Action::Tool(name),
            };
            strip = strip.child(tile(name, ico, a, name == "選択"));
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
