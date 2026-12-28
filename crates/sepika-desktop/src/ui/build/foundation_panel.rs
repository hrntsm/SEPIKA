use super::*;
use crate::editing::foundation::{self, Mode, Pick};
use sepika_app::model::{FoundationKind as K, SupportSpec};

impl Controls<'_, '_> {
    pub(super) fn foundation_fields(&self, input: &str) -> Div {
        let f = &self.editor.foundation;
        let s = self.s;
        let m = s.project.model();
        let btn = |name: &str, pick, on| {
            self.button(name, Action::Build(Command::Foundation(pick)), on)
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
        let mut p = div().child(bold("支点条件リスト")).child(tip(
            "Ux・Uy・Uz・Rx・Ry・Rz 順　並進 N/mm、回転 N·mm/rad".into(),
        ));
        for (i, (key, v)) in m.foundations.specs.iter().enumerate() {
            p = p.child(
                btn(
                    &format!("{key}　{}", foundation::describe(*v)),
                    Pick::Mark(i),
                    f.mark.as_ref() == Some(key),
                )
                .w_full(),
            );
        }
        let mut ops = row().flex_wrap();
        for (mode, name) in [
            (Mode::Register, "新規"),
            (Mode::Duplicate, "複製"),
            (Mode::Delete, "登録削除"),
            (Mode::Assign, "割当"),
            (Mode::Release, "支点解除"),
        ] {
            ops = ops.child(btn(name, Pick::Mode(mode), mode == f.mode));
        }
        p = p.child(ops);
        if matches!(f.mode, Mode::Register | Mode::Duplicate) {
            let mut fixed = row().flex_wrap();
            for (i, name) in ["Ux", "Uy", "Uz", "Rx", "Ry", "Rz"].into_iter().enumerate() {
                fixed = fixed.child(btn(name, Pick::Toggle(i), f.fixed & (1 << i) != 0));
            }
            return p
                .child(bold("固定する方向"))
                .child(
                    row()
                        .child(btn("ピン", Pick::Fixed(7), f.fixed == 7))
                        .child(btn("全固定", Pick::Fixed(63), f.fixed == 63))
                        .child(btn("全自由", Pick::Fixed(0), f.fixed == 0)),
                )
                .child(fixed)
                .child(tip(
                    "新しい符号とばね6成分を入力。固定方向とばねなしは 0。例　S2 0,0,50000,0,0,0"
                        .into(),
                ))
                .child(tip(input.into()));
        }
        if f.mode == Mode::Delete {
            return p.child(tip("未使用の支点符号だけを削除できます。".into()));
        }
        p = p.child(bold("図上の節点または選択材")).child(
            row()
                .child(btn("柱下端", Pick::Ends(2), false))
                .child(btn("i端", Pick::Ends(0), false))
                .child(btn("j端", Pick::Ends(1), false)),
        );
        if f.nodes.is_empty() {
            p = p.child(tip("節点をスナップしてください。".into()))
        } else if let [id] = f.nodes.as_slice() {
            if let Some(n) = m.node(*id) {
                let site = m.foundations.at(*id);
                let current = site.map_or_else(
                    || {
                        foundation::describe(SupportSpec {
                            restraint: n.restraint,
                            spring: n.support_spring,
                        })
                    },
                    |a| {
                        format!(
                            "{} {}　X {}　Y {} mm",
                            foundation::label(a.kind),
                            a.mark,
                            a.offset_mm[0],
                            a.offset_mm[1]
                        )
                    },
                );
                p = p.child(tip(format!("N{}　現在 {current}", id.0)));
                if let Some(a) = site
                    && let Some(preview) = &s.project.linear
                    && preview.envelope.is_none()
                    && let Some(r) = preview
                        .single
                        .response
                        .support_reactions
                        .as_ref()
                        .and_then(|r| r.at_foundation(a))
                {
                    let origin = if a.rigid() {
                        "実支点反力"
                    } else {
                        "柱芯反力を支持位置に換算"
                    };
                    p=p.child(tip(format!("{}　{origin}\nFxyz [kN]　{:.3} / {:.3} / {:.3}\nMxyz [kN·m]　{:.3} / {:.3} / {:.3}",s.result_label(),r[0]*1e-3,r[1]*1e-3,r[2]*1e-3,r[3]*1e-6,r[4]*1e-6,r[5]*1e-6)));
                }
            }
        } else {
            p = p.child(tip(format!("選択した {} 節点に一括適用", f.nodes.len())));
        }
        if f.mode == Mode::Release {
            return p.child(tip("基礎と支点拘束・ばねを解除します。".into()));
        }
        p = p.child(
            row().flex_wrap().children(
                [K::Support, K::Spread, K::Pile]
                    .map(|k| btn(foundation::label(k), Pick::Kind(k), k == f.kind)),
            ),
        );
        if f.kind != K::Support {
            p = p
                .child(
                    row()
                        .child(btn("柱芯支持", Pick::Rigid(false), !f.rigid))
                        .child(btn("実支持位置へ剛体接続", Pick::Rigid(true), f.rigid)),
                )
                .child(tip(format!(
                    "柱芯から支持位置への X,Y [mm]　{input}\n{}",
                    if f.rigid {
                        "偏心を上部架構の解析に反映します。"
                    } else {
                        "架構は柱芯支持。支持位置のモーメントは別途確認します。"
                    }
                )));
        }
        p.child(tip(
            "基礎・杭の自重は別途入力。杭・地盤の一体解析、支持力・基礎断面の検討は対象外。".into(),
        ))
        .child(
            self.button(
                "基礎梁を入力（大梁と共通）",
                Action::Build(Command::Begin(Tool::Girder)),
                false,
            )
            .w_full(),
        )
    }
}
