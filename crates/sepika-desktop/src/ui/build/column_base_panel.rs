use super::*;
use crate::editing::column_base::{self, Field, Mode, Pick};
use sepika_app::model::{BaseSpringSource as Source, ColumnBaseKind as K};

impl Controls<'_, '_> {
    pub(super) fn column_base_fields(&self, input: &str) -> Div {
        let f = &self.editor.column_base;
        let s = self.s;
        let m = s.project.model();
        let btn = |name: &str, pick, on| {
            self.button(name, Action::Build(Command::ColumnBase(pick)), on)
                .min_h(px(27.))
                .px(px(6.))
        };
        let tip = |text: String| {
            div()
                .rounded(px(8.))
                .my(px(4.))
                .p(px(7.))
                .bg(rgb(self.c.rail))
                .child(text)
        };
        let mut p = div();
        if let Some(i) = s.selected
            && let Some(e) = s.project.members[i].element.and_then(|j| m.elements.get(j))
            && let Some((side, sid)) = m.column_foot(e)
        {
            let assigned = m.column_base(e);
            let key = assigned.map_or("未指定", |a| a.mark.as_str());
            let source = match m.member_bases.iter().find(|b| b.elem == e.id) {
                Some(b) if b.mark.is_none() => "個別に省略",
                Some(_) => "個別",
                None if assigned.is_some() => "標準を適用",
                None => "未割当",
            };
            let standard = m.standard_base(sid).unwrap_or("—");
            let analysis = if m.column_base_springs(e).is_some() {
                "柱脚ばねを使用"
            } else {
                "既存の材端条件"
            };
            let name = &m.sections[sid.index()].name;
            p = p.child(tip(format!(
                "選択 {} 本　{} {}端 N{}\n断面の標準 {standard}　{source} {key}\n解析　{analysis}",
                s.selection.len(),
                name,
                ["i", "j"][side],
                e.nodes[side].0
            )));
        }
        if !s.selection.is_empty() {
            p = p.child(btn(
                if f.mode == Mode::Zone {
                    "柱脚リストに戻る"
                } else {
                    "柱下端の剛域長"
                },
                if f.mode == Mode::Zone {
                    Pick::Back
                } else {
                    Pick::Mode(Mode::Zone)
                },
                f.mode == Mode::Zone,
            ));
        }
        if f.mode == Mode::Zone {
            return p.child(tip("局所 y,z 方向の剛域長 [mm]。柱上端は保持します。納まり寸法と独立した部材指定です。".into())).child(tip(input.into()));
        }
        for (i, a) in m.column_bases.iter().enumerate() {
            p = p.child(btn(&column_base::summary(a), Pick::Row(i), Some(i) == f.row).w_full());
        }
        let mode = |k: Mode| btn(k.label(), Pick::Mode(k), f.mode == k);
        let mut tabs = row().flex_wrap().child(mode(Mode::New));
        if f.row.is_some() {
            tabs = tabs
                .child(mode(Mode::Copy))
                .child(mode(Mode::Change))
                .child(mode(Mode::Delete));
        }
        p = p.child(tabs);
        if f.mode.register() {
            p = p.child(
                row().flex_wrap().children(
                    [K::Exposed, K::Wrapped, K::Embedded]
                        .map(|k| btn(column_base::label(k), Pick::Kind(k), f.kind == k)),
                ),
            );
            let field = |k: Field| {
                let v = f.text(k, input);
                btn(
                    &format!(
                        "{}　{}",
                        k.label(f.kind),
                        if v.is_empty() { "—" } else { v }
                    ),
                    Pick::Field(k),
                    f.field == k,
                )
                .w_full()
            };
            p = p
                .child(field(Field::Mark))
                .child(field(Field::Product))
                .child(
                    btn(
                        if f.detail {
                            "▾ 納まり詳細"
                        } else {
                            "▸ 納まり詳細（任意）"
                        },
                        Pick::Details,
                        f.detail,
                    )
                    .w_full(),
                );
            if f.detail {
                p = p.child(field(Field::Plate)).child(field(Field::Anchors));
                if f.kind != K::Exposed {
                    p = p.child(field(Field::Height));
                }
            }
            if f.kind == K::Exposed {
                p = p
                    .child(bold("柱と基礎の相対回転（任意）"))
                    .child(
                        row()
                            .child(btn(
                                "直接入力",
                                Pick::Source(Source::Direct),
                                f.source == Source::Direct,
                            ))
                            .child(btn(
                                "メーカー値",
                                Pick::Source(Source::Manufacturer),
                                f.source == Source::Manufacturer,
                            )),
                    )
                    .child(field(Field::Bending));
            }
            p = p.child(tip(f.field.help().into()));
            if f.mode == Mode::Change {
                p=p.child(tip("同じ柱脚符号を使う全ての割当を更新します。別仕様にするときは複製してください。".into()));
            }
        } else if f.mode == Mode::Delete {
            p = p.child(tip("未使用の柱脚符号を削除します。".into()));
        } else {
            if let Some(a) = f.chosen(m) {
                p = p.child(
                    btn(
                        if f.detail {
                            "▾ 納まり詳細"
                        } else {
                            "▸ 納まり詳細"
                        },
                        Pick::Details,
                        f.detail,
                    )
                    .w_full(),
                );
                if f.detail {
                    let mut lines = Vec::new();
                    for k in [Field::Plate, Field::Anchors, Field::Height] {
                        if k == Field::Height && a.kind == K::Exposed {
                            continue;
                        }
                        let v = f.text(k, "");
                        lines.push(format!(
                            "{}　{}",
                            k.label(a.kind),
                            if v.is_empty() { "—" } else { v }
                        ));
                    }
                    p = p.child(tip(lines.join("\n")));
                }
                p = p.child(
                    row()
                        .flex_wrap()
                        .child(mode(Mode::Assign))
                        .child(mode(Mode::Standard)),
                );
                if let Some(k) = a.springs {
                    let source = if k.source == Source::Manufacturer {
                        "メーカー値"
                    } else {
                        "直接入力"
                    };
                    p = p
                        .child(tip(format!(
                            "{source} [N·mm/rad]　y {} / z {}　ねじりは材端条件",
                            k.bending_nmm_rad[0], k.bending_nmm_rad[1]
                        )))
                        .child(mode(Mode::Spring).w_full());
                }
                p=p.child(tip("標準は下に鉄骨柱が続かない柱へ、ばねを含めて自動適用します。個別指定を優先します。".into()));
            }
            p = p.child(
                row()
                    .flex_wrap()
                    .child(mode(Mode::Omit))
                    .child(mode(Mode::Follow))
                    .child(mode(Mode::ClearStandard)),
            );
        }
        p.child(tip(
            "柱脚耐力・Dsの柱脚条件は別途確認。基礎と地盤の間のばねは「基礎・支点」で指定します。"
                .into(),
        ))
    }
}
