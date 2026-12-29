use super::*;
use layout::Pick;

pub(super) fn pick_at(
    s: &State,
    form: &layout::Form,
    sheet: &Sheet,
    pos: [f32; 2],
    input: &mut String,
) -> Result<Option<Pick>> {
    let mut words = input.split_whitespace();
    let mut op = words.next().unwrap_or("");
    if op == "edit" {
        words.next();
        op = words.next().unwrap_or("");
    }
    if op.is_empty() || op == "shift" || op.parse::<f64>().is_ok() {
        let snap = sheet
            .snap_where(pos, |q| match q.point {
                SnapPoint::Node(n) => {
                    form.candidates.members.contains(&n) || form.candidates.candidates.contains(&n)
                }
                SnapPoint::Grid(_) => false,
            })
            .ok_or_else(|| anyhow!("青・橙の節点を指定してください"))?;
        return Ok(Some(Pick::Toggle(snap.node_id()?)));
    }
    let number = if matches!(op, "parallel" | "perp") {
        let hits = crate::pick::point(&sheet.shapes, pos, false);
        let i = hits
            .first()
            .ok_or_else(|| anyhow!("基準材、対象材の順で指定してください"))?;
        let id = s.project.members[*i]
            .element
            .ok_or_else(|| anyhow!("主架構の線材を指定してください"))?;
        s.project.model().elements[id].id.0
    } else {
        sheet
            .snap_where(pos, |q| matches!(q.point, SnapPoint::Node(_)))
            .ok_or_else(|| anyhow!("節点を指定してください"))?
            .node_id()?
            .0
    };
    if !input.ends_with(' ') {
        input.push(' ')
    }
    input.push_str(&format!("#{number} "));
    Ok(None)
}

impl Editor {
    pub(super) fn geometry_overlay(&self, s: &State, sheet: &mut Sheet) {
        let form = &self.geometry;
        let c = &form.candidates;
        let sites = sheet
            .sites
            .iter()
            .filter_map(|q| {
                let SnapPoint::Node(n) = q.point else {
                    return None;
                };
                let color = if form.selected.contains(&n) || c.explicit.contains(&n) {
                    ORANGE
                } else if c.driven.contains(&n) {
                    0x54845c
                } else if c.candidates.contains(&n) || c.members.contains(&n) {
                    0x2578ae
                } else {
                    return None;
                };
                Some((q.mm, n, color))
            })
            .collect::<Vec<_>>();
        for (mm, n, color) in sites {
            sheet.marker(mm, 10., color);
            let [x, y] = sheet.map(mm);
            let mark = if c.explicit.contains(&n) {
                "追従"
            } else if form.selected.contains(&n) {
                "✓"
            } else if c.driven.contains(&n) {
                "基準"
            } else {
                "＋"
            };
            sheet.note([x + 7., y - 9.], format!("{mark} #{}", n.0), false, None);
        }
        if !form.failure.is_empty() {
            let model = s.project.model();
            let mut member = false;
            for part in form.failure.split_whitespace() {
                if part.ends_with("節点") {
                    member = false;
                }
                if part.ends_with("部材") || part.ends_with("基準材") {
                    member = true;
                }
                let Some(i) = part.strip_prefix('#').and_then(|x| x.parse::<usize>().ok()) else {
                    continue;
                };
                if member {
                    if let Some(e) = model.elements.get(i) {
                        for n in &e.nodes {
                            if let Some(n) = model.node(*n) {
                                sheet.marker(n.coord, 15., 0xc83228);
                            }
                        }
                    }
                } else if let Some(n) = model.nodes.get(i) {
                    sheet.marker(n.coord, 15., 0xc83228);
                }
            }
        }
    }
}

impl Controls<'_, '_> {
    pub(super) fn geometry_fields(&self, input: &str) -> Div {
        let s = self.s;
        let e = self.editor;
        let f = &e.geometry;
        let button = |text: &str, p: Pick, on: bool| {
            self.button(text, Action::Build(Command::Geometry(p)), on)
                .px(px(5.))
                .min_h(px(24.))
        };
        let mut axes = row().flex_wrap();
        for (i, a) in s.project.axes.iter().enumerate() {
            if a.line.is_some() {
                axes = axes.child(button(&a.name, Pick::Axis(i), i == f.axis))
            }
        }
        let mut panel = div()
            .text_size(px(12.))
            .child(bold("通り芯の移動（全階）"))
            .child(axes)
            .child(format!(
                "{}　選択 {} 点 ＋ 指定追従 {} 点",
                s.project.axis(f.axis),
                f.selected.len(),
                f.candidates.explicit.len()
            ))
            .child(
                row()
                    .flex_wrap()
                    .child(button("所属点", Pick::Members, false))
                    .child(button("線上も含む", Pick::All, false))
                    .child(button("選択解除", Pick::None, false)),
            )
            .child(
                "橙は追従、青は追加候補、緑は別の基準あり。指定追従は拘束の編集・解除で変更。選択に合わせて所属も更新。移動量の例　300、-300",
            )
            .child(bold("位置保持と幾何拘束").mt(px(7.)));
        let mut tools = row().flex_wrap();
        for (label, text) in [
            ("通り", "axis "),
            ("絶対", "fixed "),
            ("節点基準", "relative "),
            ("距離・比率", "span "),
            ("取付点", "attach "),
            ("平行", "parallel "),
            ("直交", "perp "),
            ("等間隔", "equal "),
        ] {
            tools = tools.child(button(label, Pick::Start(text), input.starts_with(text)))
        }
        let words = input.split_whitespace().collect::<Vec<_>>();
        let op = if words.first() == Some(&"edit") {
            words.get(2)
        } else {
            words.first()
        };
        let hint = match op.copied() {
            Some("axis") => "対象節点 → 通り名（1～2本）。例 axis 2 X1 Y1。現在の離れを保持。",
            Some("fixed") => "対象節点の現在座標を保持。例 fixed 2",
            Some("relative") => "対象節点 → 基準節点。現在の差を保持。例 relative 3 1",
            Some("span") => "対象節点 → 基準2点 → i端距離・j端距離・比率・中央。例 span 2 1 3 i800",
            Some("attach") => {
                "取付節点 → i800・j600・1/3・mid・X2・fix・release。release は接続も解除。"
            }
            Some("parallel" | "perp") => {
                "基準材 → 対象材 → 移動端 i / j。向きは末尾に + / -。例 perp 3 5 j +"
            }
            Some("equal") => "両端を含めて順番に節点を指定。例 equal 1 3 5",
            _ => "操作を選び図上で番号を追加するか、コマンド欄で指定します。",
        };
        panel = panel.child(tools).child(hint);
        if matches!(op, Some(&"parallel" | &"perp")) {
            let mut ends = row();
            for v in ["i +", "i -", "j +", "j -"] {
                ends = ends.child(button(v, Pick::End(v), false))
            }
            panel = panel.child(ends)
        }
        if !f.failure.is_empty() {
            panel = panel
                .child(div().text_color(rgb(0xb43226)).child(f.failure.clone()))
                .child("条件を修正・解除するか Esc で取消。")
        }
        if !e.draft.text.is_empty() {
            panel = panel.child(e.draft.text.clone())
        }
        panel = panel.child(
            row()
                .child(bold("登録した拘束"))
                .child(spacer())
                .child(button("再生成", Pick::Regenerate, false)),
        );
        for (i, r) in s.project.model().layout_rules.iter().enumerate() {
            panel = panel.child(
                div()
                    .child(format!("{}　{}", i + 1, layout::describe(r)))
                    .child(
                        row()
                            .child(button("編集", Pick::Edit(i), false))
                            .child(button("解除", Pick::Drop(i), false)),
                    ),
            )
        }
        panel
    }

    pub(super) fn hold_fields(&self) -> Div {
        let mut panel = div().text_size(px(12.)).child(bold("新設端の位置保持"));
        for (k, choice) in self.editor.keep_end.iter().enumerate() {
            let mut line = row().child(["i端", "j端"][k]);
            for (name, p) in [("既定", None), ("追従", Some(true)), ("絶対", Some(false))] {
                line = line.child(
                    self.button(name, Action::Build(Command::KeepEnd(k, p)), *choice == p)
                        .px(px(4.)),
                )
            }
            panel = panel.child(line);
        }
        if let Some(q) = self.editor.hover {
            let names = self.s.project.model().layout_axes_at(q.mm);
            let hint = match (q.point, self.editor.hover_mode) {
                (SnapPoint::Node(n), _) => format!("既存節点 #{} を共有", n.0),
                (_, Some(Mode::Mid)) => "候補　中央（1/2）".into(),
                _ if !names.is_empty() => format!("候補　{} に追従", names.join("・")),
                _ if self.s.project.model().elements.iter().any(|e| {
                    self.s
                        .project
                        .model()
                        .interior_fraction(e.id, q.mm)
                        .is_some()
                }) =>
                {
                    "候補　取付先の比率を保持".into()
                }
                _ => "候補　絶対座標".into(),
            };
            panel = panel.child(hint)
        }
        panel
    }
}
