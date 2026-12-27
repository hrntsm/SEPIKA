use super::*;

impl Controls<'_, '_> {
    pub(super) fn nav(&self, f: &Frame) -> impl IntoElement + use<> {
        let c = self.c;
        let s = self.s;
        let title = |t: &'static str| bold(t).text_color(rgb(c.bar)).mb(px(5.)).mt(px(8.));
        let mut tree = at(0., f.top, f.nav, f.bottom - f.top)
            .id("tree")
            .overflow_y_scroll()
            .px(px(10.))
            .py(px(5.))
            .bg(rgb(c.rail))
            .border_r_1()
            .border_color(rgb(c.line))
            .child(title("●　建物構成　FL"))
            .child(
                div()
                    .px(px(7.))
                    .mb(px(6.))
                    .truncate()
                    .child(s.project.title.clone()),
            );
        for i in (0..s.project.model().stories.len()).rev() {
            tree = tree.child(
                self.button("", Action::Level(i), false)
                    .h(px(33.))
                    .when(i == s.level, |d| {
                        d.bg(rgb(c.mint)).border_1().border_color(rgb(c.line))
                    })
                    .child(icon("story", 17.).text_color(rgb(c.bar)))
                    .child(bold(s.project.level(i)))
                    .child(spacer())
                    .child(
                        s.project.model().stories[i]
                            .fl_mm()
                            .map(|z| format!("{z:+.0}"))
                            .unwrap_or_else(|| "—".to_owned()),
                    ),
            );
        }
        tree = tree.child(
            title("●　図面")
                .border_t_1()
                .border_color(rgb(c.line))
                .pt(px(10.)),
        );
        for v in View::ALL {
            tree = tree.child(
                self.button("", Action::View(v), false)
                    .h(px(32.))
                    .justify_start()
                    .when(s.view == v, |d| d.bg(rgb(c.mint)))
                    .child(icon(["plan", "cube", "brace"][v as usize], 17.).text_color(rgb(c.bar)))
                    .child(v.title()),
            );
        }

        tree = tree.child(
            title("●　通り芯")
                .border_t_1()
                .border_color(rgb(c.line))
                .pt(px(8.)),
        );
        for (i, a) in s.project.axes.iter().enumerate() {
            tree = tree.child(
                self.button("", Action::Axis(i), false)
                    .justify_start()
                    .when(s.axis == i, |d| d.bg(rgb(c.mint)))
                    .child(icon("brace", 16.))
                    .child(a.name.clone()),
            );
        }
        tree
    }

    pub(super) fn inspector(&self, f: &Frame, w: f32) -> impl IntoElement + use<> {
        let c = self.c;
        let s = self.s;
        let mut box_ = at(w - f.inspector, f.top, f.inspector, f.bottom - f.top)
            .id("props")
            .overflow_y_scroll()
            .bg(rgb(WHITE))
            .px(px(10.))
            .py(px(10.))
            .border_l_1()
            .border_color(rgb(c.line))
            .child(
                row()
                    .child(bold("部材情報"))
                    .child(spacer())
                    .child(self.button("閉じる", Action::Inspector, false)),
            );
        let Some(i) = s.selected else {
            return box_
                .child(div().my(px(20.)).child("図または部材表で対象を選択"))
                .child(div().text_size(px(12.)).child("Shift で追加、Ctrl で除外"))
                .child(div().child("右へドラッグで完全包含"))
                .child(div().child("左へドラッグで交差選択"));
        };
        let p = &s.project;
        let m = &p.members[i];
        box_ = box_
            .child(
                row()
                    .my(px(8.))
                    .child(bold(format!("{}　{}", p.mark(m), m.kind)).text_size(px(17.)))
                    .child(spacer())
                    .child(m.key.clone()),
            )
            .child(
                row()
                    .my(px(5.))
                    .p(px(6.))
                    .rounded(px(8.))
                    .bg(rgb(PEACH))
                    .text_color(rgb(HOT))
                    .child(bold(format!("{} 件選択", s.selection.len())))
                    .child(spacer())
                    .child(if s.segment { "個別区間" } else { "全体" }),
            )
            .child(
                row().mb(px(6.)).children(
                    ["属性", "断面", "検定範囲"]
                        .into_iter()
                        .enumerate()
                        .map(|(i, t)| {
                            self.button(t, Action::Tab(i), i == s.tab)
                                .px(px(2.))
                                .flex_1()
                        }),
                ),
            );
        box_ = box_.child(
            row().mb(px(6.)).children(
                if m.plate() {
                    vec![("割当", Tool::Assign), ("削除", Tool::Delete)]
                } else {
                    vec![
                        ("割当", Tool::Assign),
                        ("端部", Tool::Ends),
                        ("偏心", Tool::Offset),
                        ("削除", Tool::Delete),
                    ]
                }
                .into_iter()
                .map(|(label, t)| {
                    self.button(label, Action::Build(Build::Begin(t)), false)
                        .px(px(2.))
                        .bg(rgb(c.rail))
                        .flex_1()
                }),
            ),
        );
        if s.selection.len() == 1 {
            use crate::editing::attributes::Property::*;
            let mut attrs = vec![];
            if m.wall.is_some() {
                attrs.extend([Opening, Slit])
            }
            if m.slab.is_some() {
                attrs.push(Transfer)
            }
            if m.element.is_some() && m.reference.len() == 2 {
                attrs.extend([Support(0), Support(1)]);
                if matches!(m.kind, "柱" | "大梁") {
                    attrs.push(Zone)
                }
            }
            if !attrs.is_empty() {
                box_ = box_.child(row().mb(px(6.)).children(attrs.into_iter().map(|a| {
                    self.button(
                        a.name(),
                        Action::Build(Build::Begin(Tool::Attribute(a))),
                        false,
                    )
                    .bg(rgb(c.rail))
                    .flex_1()
                    .px(px(2.))
                })))
            }
            box_ = box_.child(
                row()
                    .mb(px(6.))
                    .child(
                        self.button("寸法変更", Action::Build(Build::Begin(Tool::Resize)), false)
                            .bg(rgb(c.mint))
                            .flex_1()
                            .px(px(3.)),
                    )
                    .when(m.element.is_some() && m.sections[1].is_some(), |d| {
                        d.child(
                            self.button(
                                "符号を分ける",
                                Action::Build(Build::Begin(Tool::Duplicate)),
                                false,
                            )
                            .bg(rgb(c.rail))
                            .flex_1()
                            .px(px(3.)),
                        )
                    }),
            );
        }
        let grid = p.grid(m);
        let mut fields = match s.tab {
            0 => vec![
                ("種別", m.kind.to_owned()),
                ("符号", p.mark(m).to_owned()),
                ("階", p.story(m).to_owned()),
                ("通り", if grid.is_empty() { "—".into() } else { grid }),
                ("長さ mm", m.length()),
                ("材料", p.material(m).into()),
                ("断面 mm", p.size(m, 1)),
            ],
            1 => {
                let mut rows = vec![("材料", p.material(m).to_owned())];
                for (pos, label) in ["i 端", "中央", "j 端"].into_iter().enumerate() {
                    if m.plate() && pos != 1 {
                        continue;
                    }
                    let mark = p.section(m, pos).map_or("—", |s| &s.name);
                    rows.push((
                        if m.plate() { "板厚" } else { label },
                        format!("{}　{}", mark, p.size(m, pos)),
                    ));
                }
                rows
            }
            _ => vec![("入力 ID", m.key.clone()), ("検定範囲", "未接続".into())],
        };
        if s.tab == 0
            && let [a, b] = m.actual[..]
        {
            for (label, pt) in [("i 端", a), ("j 端", b)] {
                fields.push((label, format!("{:.0}, {:.0}, {:.0}", pt[0], pt[1], pt[2])));
            }
        }
        for (k, v) in fields {
            box_ = box_.child(
                row()
                    .h(px(28.))
                    .border_b_1()
                    .border_color(rgb(c.line))
                    .child(div().w(px(64.)).p(px(4.)).bg(rgb(c.rail)).child(k))
                    .child(spacer())
                    .child(bold(v).truncate()),
            );
        }
        if s.selection.len() > 1 {
            box_ = box_.child(div().mt(px(8.)).child("選択中の部材"));
            for &j in s.selection.iter().take(30) {
                box_ = box_.child(
                    self.button(s.describe(j), Action::Select(j), j == i)
                        .justify_start(),
                );
            }
        }
        box_.child(
            self.button("断面リストを開く", Action::Dock(Dock::Sections), false)
                .mt(px(9.))
                .h(px(32.))
                .bg(rgb(c.mint))
                .shadow_sm(),
        )
    }
}
