use super::*;

impl Controls<'_, '_> {
    pub(super) fn header(&self, w: f32, autosave: &autosave::Autosave) -> Div {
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
                div()
                    .cursor_pointer()
                    .on_mouse_down(
                        MouseButton::Left,
                        self.cx
                            .listener(|s, _: &MouseDownEvent, _, cx| s.run(Action::Home, cx)),
                    )
                    .size(px(30.))
                    .flex_shrink_0()
                    .rounded(px(7.))
                    .bg(rgb(c.mint))
                    .child(
                        svg()
                            .size(px(30.))
                            .flex_shrink_0()
                            .data(crate::icons::squid())
                            .text_color(rgb(c.bar)),
                    ),
            )
            .child(
                bold("S E P I K A")
                    .font_family(if cfg!(windows) { "Segoe UI" } else { UI_FONT })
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
            .child(if autosave.failed() {
                self.button("保存失敗・再試行", Action::Build(Build::RetrySave), false)
                    .bg(rgb(PEACH))
            } else {
                div()
                    .rounded(px(7.))
                    .px(px(8.))
                    .bg(rgb(c.mint))
                    .text_color(rgb(c.bar))
                    .child(autosave.label().unwrap_or_else(|| {
                        if s.project.unsaved() {
                            "未保存"
                        } else if s.project.path.is_some() {
                            "保存済"
                        } else {
                            "例題"
                        }
                    }))
            })
            .child(spacer())
            .children(
                [
                    ("新規", Action::Build(Build::Begin(Tool::New))),
                    ("開く", Action::Open),
                    #[cfg(target_arch = "wasm32")]
                    ("OVIKA 出力", Action::Build(Build::Save(false))),
                    #[cfg(windows)]
                    ("保存", Action::Build(Build::Save(false))),
                    #[cfg(windows)]
                    ("別名保存", Action::Build(Build::Save(true))),
                    ("元に戻す", Action::Build(Build::History(false))),
                    ("やり直す", Action::Build(Build::History(true))),
                    ("お問い合わせ", Action::Contact(contact::Source::Screen)),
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
                ("階・剛床", "stack"),
                ("材料", "edit"),
                ("柱", "column"),
                ("大梁", "girder"),
                ("小梁", "girder"),
                ("間柱", "column"),
                ("ブレース", "brace"),
                ("床板", "plane"),
                ("張出し", "plane"),
                ("壁", "plane"),
                ("基礎・支点", "stack"),
                ("柱脚", "joint"),
                ("継手", "joint"),
                ("作図編集", "node"),
                ("作図拘束", "node"),
                ("階複製", "stack"),
                ("削除", "minus"),
            ],
            &[
                ("床荷重", "plane"),
                ("部材荷重", "load"),
                ("節点荷重", "load"),
                ("自重条件", "edit"),
                ("付加重量", "stack"),
            ],
            &[
                ("計算実行", "solver"),
                ("全体チェック", "solver"),
                ("準備計算", "solver"),
                ("地震力条件", "edit"),
                ("層応答", "flow"),
                ("応力解析", "flow"),
                ("解析条件", "edit"),
            ],
            &[],
            &[],
            &[("計算書", "report"), ("図面", "plan")],
        ];
        let tile =
            |name: &'static str, ico: &str, a: Action, selected: bool| {
                self.button("", a, false)
                    .flex_col()
                    .gap(px(1.))
                    .h(px(50.))
                    .min_w(px(if wide { 51. } else { 40. }))
                    .px(px(if cfg!(target_arch = "wasm32") {
                        2.
                    } else if wide {
                        6.
                    } else {
                        3.
                    }))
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
                    .child(
                        icon(ico, if cfg!(windows) { 21. } else { 19. })
                            .text_color(rgb(if selected { HOT } else { c.accent })),
                    )
                    .child(if cfg!(windows) {
                        name.into_any_element()
                    } else {
                        div()
                            .text_size(px(if wide { 11. } else { 10. }))
                            .line_height(px(13.))
                            .child(name)
                            .into_any_element()
                    })
            };
        if s.stage == 4 {
            strip = strip
                .child(tile("一括検定", "solver", Action::Check, false))
                .child(tile(
                    "検定記録",
                    "report",
                    Action::Recorded,
                    super::floor_checks::is_floor_selection(s) && s.detail,
                ))
                .child(bold("検定比図"))
                .child(
                    row()
                        .bg(rgb(c.rail))
                        .rounded(px(9.))
                        .p(px(3.))
                        .child(self.button("長期", Action::Period(false), !s.short_checks))
                        .child(self.button("短期", Action::Period(true), s.short_checks)),
                )
                .child(self.button("数値", Action::PlotValues, s.plot_values));
            if wide {
                for (label, color) in crate::scene::results::RATIO_LEGEND {
                    strip = strip.child(
                        row()
                            .child(div().size(px(10.)).rounded_full().bg(rgb(color)))
                            .child(label)
                            .text_size(px(12.)),
                    );
                }
            }
            strip = strip
                .child(spacer())
                .child(tile("断面", "sect", Action::Tab(1), false))
                .child(tile("検定範囲", "dim", Action::Tab(2), false))
                .child(tile(
                    "継手",
                    "joint",
                    Action::Build(Build::Begin(Tool::Splice)),
                    false,
                ))
                .child(tile("全体表示", "reset", Action::Fit, false));
            return at(0., 0., w, HEADER).child(brand).child(tabs).child(strip);
        }
        if s.stage == 3 {
            use ForceComponent::{My, Mz, N, Qy, Qz};
            use Plot::{Deformation, Force, Reaction};
            let weak = matches!(s.plot, Force(My | Qz));
            for (title, ico, plot, active) in [
                (
                    "曲げ",
                    "result",
                    Force(if weak { My } else { Mz }),
                    matches!(s.plot, Force(My | Mz)),
                ),
                (
                    "せん断",
                    "flow",
                    Force(if weak { Qz } else { Qy }),
                    matches!(s.plot, Force(Qy | Qz)),
                ),
                ("軸力", "girder", Force(N), s.plot == Force(N)),
                ("変形", "brace", Deformation, s.plot == Deformation),
                ("反力", "load", Reaction(2), matches!(s.plot, Reaction(_))),
            ] {
                strip = strip.child(tile(title, ico, Action::Plot(plot), active));
            }
            let choices: &[Plot] = match s.plot {
                Force(My | Mz) => &[Force(Mz), Force(My)],
                Force(Qy | Qz) => &[Force(Qy), Force(Qz)],
                Reaction(_) => &[
                    Reaction(0),
                    Reaction(1),
                    Reaction(2),
                    Reaction(3),
                    Reaction(4),
                    Reaction(5),
                ],
                _ => &[],
            };
            let mut group = row().rounded(px(10.)).bg(rgb(c.rail)).p(px(3.));
            for &p in choices {
                group = group.child(self.button(p.label(), Action::Plot(p), s.plot == p));
            }
            if !choices.is_empty() {
                strip = strip.child(group);
            }
            if s.project.linear.is_some() {
                let gain = 2_f64.powi(s.plot_step.into());
                strip = strip
                    .child(
                        row()
                            .child(self.button("−", Action::PlotScale(-1), false))
                            .child(
                                self.button(format!("×{gain}"), Action::PlotScale(0), false)
                                    .bg(rgb(c.mint)),
                            )
                            .child(self.button("＋", Action::PlotScale(1), false)),
                    )
                    .child(self.button("数値", Action::PlotValues, s.plot_values))
                    .child(spacer());
                strip = strip.child(
                    self.button("", Action::Sources, s.sources_open)
                        .bg(rgb(if s.sources_open { c.accent } else { c.mint }))
                        .h(px(36.))
                        .max_w(px(if wide { 325. } else { 196. }))
                        .child(bold("荷重"))
                        .child(div().truncate().child(s.result_label()))
                        .child("▼"),
                );
            } else {
                strip = strip.child(spacer()).child(self.button(
                    "DLを計算",
                    Action::Tool("応力解析"),
                    true,
                ));
            }
            strip = strip.child(tile("全体表示", "reset", Action::Fit, false));
            return at(0., 0., w, HEADER).child(brand).child(tabs).child(strip);
        }
        for &(name, ico) in tools[s.stage] {
            let a = match name {
                "計算実行" => Action::Calculation(calculation::Cmd::Show),
                "計算書" => {
                    Action::Output(output::Cmd::Show(crate::project::OutputKind::Report))
                }
                "図面" => {
                    Action::Output(output::Cmd::Show(crate::project::OutputKind::InputSheets))
                }
                "全体チェック" => Action::Review(review::Cmd::All(1.)),
                "準備計算" => Action::Review(review::Cmd::Prepare(1.)),
                "層応答" => Action::Review(review::Cmd::Response),
                "地震力条件" => Action::Review(review::Cmd::Conditions),
                "選択" => Action::Pick,
                "作図拘束" => Action::Build(Build::Begin(Tool::Geometry)),
                "解析条件" => Action::Build(Build::Begin(Tool::Frame(
                    crate::editing::frame::Page::Common,
                ))),
                "材料" => Action::Build(Build::Begin(Tool::Materials)),
                "階・剛床" => Action::Build(Build::Begin(Tool::Levels)),
                "柱脚" => Action::Build(Build::Begin(Tool::ColumnBase)),
                "基礎・支点" => Action::Build(Build::Begin(Tool::Foundation)),
                "自重条件" => Action::Build(Build::Begin(Tool::Weight(false))),
                "付加重量" => Action::Build(Build::Begin(Tool::Weight(true))),
                "床荷重" => Action::Build(Build::Begin(Tool::Loads(
                    crate::editing::loads::Kind::Floor,
                ))),
                "部材荷重" => Action::Build(Build::Begin(Tool::Loads(
                    crate::editing::loads::Kind::Member,
                ))),
                "節点荷重" => Action::Build(Build::Begin(Tool::Loads(
                    crate::editing::loads::Kind::Nodal,
                ))),
                "柱" => Action::Build(Build::Begin(Tool::Column)),
                "大梁" => Action::Build(Build::Begin(Tool::Girder)),
                "継手" => Action::Build(Build::Begin(Tool::Splice)),
                "張出し" => Action::Build(Build::Begin(Tool::Edge)),
                "小梁" => Action::Build(Build::Begin(Tool::Beam)),
                "間柱" => Action::Build(Build::Begin(Tool::Post)),
                "床板" => Action::Build(Build::Begin(Tool::Slab)),
                "ブレース" => Action::Build(Build::Begin(Tool::Brace)),
                "壁" => Action::Build(Build::Begin(Tool::Wall)),
                "作図編集" => {
                    Action::Build(Build::Begin(Tool::Transform(Transform::Translate)))
                }
                "階複製" => Action::Build(Build::Begin(Tool::Copy)),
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
            if name == "準備計算" && s.project.prepared().is_some() {
                let on = s.prepared().is_some();
                strip = strip.child(tile(
                    "準備後のモデル",
                    "node",
                    Action::Layer(if on { Layer::Input } else { Layer::Prepared }),
                    on,
                ));
            }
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
