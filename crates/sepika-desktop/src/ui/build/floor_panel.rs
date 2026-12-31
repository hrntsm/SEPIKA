use super::*;
impl Controls<'_, '_> {
    pub(super) fn floor_fields(&self, t: Tool, input: &str) -> Div {
        use Command::*;
        let s = self.s;
        let e = self.editor;
        let p = &s.project;
        let c = self.c;
        let btn = |label: &str, cmd, on| {
            self.panel_button(label, Action::Build(cmd), on)
                .px(px(5.))
                .min_h(px(27.))
        };
        let tip = |text: &str| {
            div()
                .my(px(5.))
                .p(px(7.))
                .rounded(px(8.))
                .bg(rgb(c.rail))
                .child(text.to_owned())
        };
        let choices = |items: &[&str]| {
            row().my(px(4.)).children(
                items
                    .iter()
                    .enumerate()
                    .map(|(i, n)| btn(n, Choice(i), i == e.mode).flex_1()),
            )
        };
        let mut box_ = div();
        if t == Tool::Edge {
            if e.edge_row.is_none() {
                for (i, r) in p.model().edge_slabs.iter().enumerate() {
                    if r.supports().any(|id| {
                        s.selection
                            .iter()
                            .any(|&k| p.members[k].element == Some(id.index()))
                    }) {
                        box_ = box_.child(
                            btn(
                                &format!("CS{} {}を編集", i + 1, r.name()),
                                EdgeRow(i),
                                false,
                            )
                            .w_full(),
                        );
                    }
                }
            }
            box_ = box_
                .child(bold(e.edge_row.map_or_else(
                    || "新規配置".into(),
                    |i| format!("CS{} を編集", i + 1),
                )))
                .child(choices(&["片持ち", "バルコニー", "出隅"]));
            if e.mode == 2 {
                let ids = if let Some(row) = e.edge_row {
                    p.model().edge_slabs[row]
                        .supports()
                        .map(|id| id.0.to_string())
                        .collect::<Vec<_>>()
                } else {
                    s.selection
                        .iter()
                        .filter_map(|&k| p.members[k].element.map(|id| id.to_string()))
                        .collect()
                };
                box_ = box_.child(tip(&format!(
                    "共有節点からの支持長 mm　#{} の順　例 3000,2000",
                    ids.join(" → #")
                )));
            } else {
                box_ = box_
                    .child(bold("i 端から j 端を見た張出し側"))
                    .child(
                        row()
                            .child(btn("左", Direction(true), e.y_direction).flex_1())
                            .child(btn("右", Direction(false), !e.y_direction).flex_1()),
                    )
                    .child(tip(
                        "出 mm または i端からの距離:出　例 0:1500,3000:1900,6000:1500",
                    ));
            }
            if e.mode == 1
                && (e.edge_row.is_none() && s.selection.len() > 1
                    || e.edge_row
                        .and_then(|i| p.model().edge_slabs.get(i)?.group)
                        .is_some())
            {
                box_ = box_.child(btn(
                    if e.edge_row.is_some() {
                        "グループ全体に適用"
                    } else {
                        "複数梁にまたがる自由辺"
                    },
                    EdgeWhole,
                    e.edge_whole,
                ));
                if e.edge_whole {
                    box_=box_.child(tip("一直線の支持梁全体で距離:出を入力。先頭梁の向きで最も手前を 0 mm とします。編集中は * で各形状を保ち、断面・荷重・連続条件を統一します。"));
                }
            }
            if e.mode != 2
                && !e.edge_whole
                && let Ok((_, points)) = editing::edge::vertices(s, e.edge_row, input)
            {
                box_ = box_.child(bold("自由辺　頂点を選び伏図で指定"));
                for (i, [x, d]) in points.iter().enumerate() {
                    box_ = box_.child(
                        row()
                            .child(
                                btn(
                                    &format!("{}　{x:.1} : {d:.1}", i + 1),
                                    EdgeVertex(i),
                                    e.edge_vertex == Some(i),
                                )
                                .flex_1(),
                            )
                            .when(points.len() > 2, |r| {
                                r.child(btn("削除", EdgeDelete(i), false))
                            }),
                    );
                }
                box_ = box_.child(btn(
                    "＋ 頂点を追加",
                    EdgeVertex(points.len()),
                    e.edge_vertex == Some(points.len()),
                ));
            }
            let continuity = ["自動", "連続", "非連続"]
                .into_iter()
                .enumerate()
                .map(|(i, text)| btn(text, Target(i), e.target == i).flex_1());
            let example = if e.mode == 2 { "3000,2000" } else { "1800" };
            box_ = box_
                .child(tip("仕上げ・大梁用積載・地震用積載は kN/m²。先端は kN/m または立上り幅×高さ mm（床と同材）"))
                .child(tip(&format!("例 {example} 0.6 1.8 0.6 120x900")))
                .child(tip(input))
                .child(btn("入力を消去", Clear, false))
                .child(bold("内側床板の連続"))
                .child(row().children(continuity))
                .child(btn("重複区間の外周スラブを置換", Toggle(0), e.targets[0]).w_full());
            if e.edge_row.is_some() {
                box_ = box_.child(btn(
                    if e.edge_whole {
                        "グループ全体を解除"
                    } else {
                        "この床板を解除"
                    },
                    RemoveSetting,
                    input == "clear",
                ));
            }
        }
        if t == Tool::Beam {
            box_ = box_.child(tip(
                "配置後の高力ボルト入力　bolts 符号 種類 径 摩擦面数 片端本数",
            ));
            let h = &e.floors;
            if h.member.is_some() {
                box_ = box_.child(tip(&h.summary(p.model()))).child(
                    row().flex_wrap().children(
                        ["新規", "規則変更", "一本解除", "全体解除"]
                            .into_iter()
                            .enumerate()
                            .map(|(i, l)| btn(l, BeamMode(i), h.action == i)),
                    ),
                );
            }
            if h.action >= 2 {
                box_=box_.child(tip("空欄は解除のみ。選択した一本を移動する場合は等分方向の距離 mm を入力（X・Y の大きい側が正）。"));
            } else {
                box_ = box_.child(bold("架ける方向")).child(
                    row().flex_wrap().children(
                        ["X", "Y", "平行", "直交", "角度", "自由"]
                            .into_iter()
                            .enumerate()
                            .map(|(i, l)| btn(l, BeamDir(i), h.direction == i)),
                    ),
                );
                if let Some(id) = h.reference {
                    box_ = box_.child(tip(&format!("基準材　{}", editing::floors::label(id))))
                }
                if matches!(h.direction, 2 | 3) && h.reference.is_none() {
                    box_ = box_.child(tip("基準材を1本選択してから開始してください"))
                }
                if h.direction == 4 {
                    box_ = box_.child(tip("X軸から反時計回りの角度（度）を入力"))
                }
                if h.direction == 5 {
                    box_ = box_.child(tip(&format!("伏図で方向を2点指定　{} / 2", h.vector.len())))
                }
                if h.action == 0 {
                    box_ = box_.child(bold("同時に配置する階")).child(
                        row().flex_wrap().children(
                            p.model()
                                .stories
                                .iter()
                                .enumerate()
                                .filter(|(i, _)| *i != s.level)
                                .map(|(i, st)| btn(&st.name, BeamLevel(i), h.levels.contains(&i))),
                        ),
                    );
                }
            }
        }
        box_
    }
}
