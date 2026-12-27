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
        if let Some(msg) = &s.project.analysis_stop {
            box_ = box_.child(
                div()
                    .bg(rgb(PEACH))
                    .text_color(rgb(HOT))
                    .text_size(px(12.))
                    .p(px(5.))
                    .child(format!("Error　解析停止　{msg}")),
            )
        }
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
        if s.selection.len() == 2 && s.selection.iter().all(|&j| p.members[j].element.is_some()) {
            box_ = box_.child(
                self.button(
                    if s.selection.iter().all(|&j| p.members[j].kind == "ブレース") {
                        "X形交差部"
                    } else {
                        "交差部の接続"
                    },
                    Action::Build(Build::Begin(Tool::Crossing)),
                    false,
                )
                .bg(rgb(c.mint))
                .w_full(),
            )
        }
        if m.element.is_some() {
            box_ = box_.child(
                self.button(
                    "未接続端を確認",
                    Action::Build(Build::Begin(Tool::Repair)),
                    false,
                )
                .w_full()
                .bg(rgb(c.rail)),
            );
        }
        let segments = p.segments(m);
        if segments.len() > 1 {
            box_ = box_.child(bold(format!("建物 1本 ／ 解析 {} 区間", segments.len())));
            for (j, part) in segments.iter().enumerate() {
                let [a, b] = part.range_mm;
                box_ = box_.child(
                    self.button(
                        format!("区間 {}　{a:.1} ～ {b:.1} mm", j + 1),
                        Action::Part(i, j),
                        s.segment && s.part == j,
                    )
                    .text_size(px(12.))
                    .w_full()
                    .justify_start(),
                );
            }
            box_ = box_.child(
                div()
                    .text_size(px(12.))
                    .child("i端基準・編集は元の一本に反映"),
            );
        }
        if s.selection.len() == 1
            && let Some(el) = m.element
        {
            use sepika_app::model::FrameConnection;
            for (idx, link) in p.model().frame_connections.iter().enumerate() {
                match link {
                    FrameConnection::Attachment {
                        host,
                        node,
                        position,
                        ..
                    } if host.index() == el || p.model().elements[el].nodes.contains(node) => {
                        box_ = box_.child(
                            self.button(
                                format!(
                                    "節点 #{}　{}",
                                    node.0,
                                    crate::editing::connections::position_name(position)
                                ),
                                Action::Build(Build::Begin(Tool::Attachment(idx))),
                                false,
                            )
                            .bg(rgb(c.mint))
                            .w_full(),
                        );
                    }
                    FrameConnection::Crossing {
                        members,
                        transfer,
                        buckling_restraint,
                    } if members.iter().any(|id| id.index() == el) => {
                        if !crate::editing::connections::is_brace_pair(p.model(), *members) {
                            box_ = box_.child(format!(
                                "交差 #{}・#{}　{}",
                                members[0].0,
                                members[1].0,
                                if *transfer { "接続" } else { "非接続" }
                            ));
                            continue;
                        }
                        box_ = box_.child(div().text_size(px(12.)).child(format!(
                            "X形 #{}・#{}　{}　座屈拘束{}",
                            members[0].0,
                            members[1].0,
                            if *transfer { "接続" } else { "非接続" },
                            if *buckling_restraint {
                                "あり"
                            } else {
                                "なし"
                            }
                        )));
                    }
                    _ => {}
                }
            }
        }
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
            _ => vec![
                ("入力 ID", m.key.clone()),
                (
                    "検定範囲",
                    if segments.len() > 1 {
                        "元の一本（未検定）"
                    } else {
                        "未検定"
                    }
                    .into(),
                ),
            ],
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
