use super::*;
use frame_edit::{Page, Pick as P, label, slab_name, target};
use sepika_app::model::{GirderTorsionMode as Tor, PanelZoneMode as Panel, SlabAttachment as Side};
impl Controls<'_, '_> {
    pub(super) fn frame_fields(&self, input: &str) -> Div {
        let f = &self.editor.frame;
        let m = self.s.project.model();
        let btn = |name: &str, pick, on| {
            self.panel_button(name, Action::Build(Command::FramePick(pick)), on)
                .min_h(px(26.))
                .px(px(6.))
                .my(px(2.))
        };
        let opt = |name: &str, pick, on| {
            let selected = f.choice.map_or(on, |c| {
                let same_field = match (c, pick) {
                    (P::Rotation(a, _), P::Rotation(b, _)) | (P::Joint(a, _), P::Joint(b, _)) => {
                        a == b
                    }
                    _ => std::mem::discriminant(&c) == std::mem::discriminant(&pick),
                };
                if same_field { c == pick } else { on }
            });
            btn(name, pick, selected)
        };
        let tip = |text: &str| {
            div()
                .rounded(px(8.))
                .my(px(4.))
                .p(px(7.))
                .bg(rgb(self.c.rail))
                .child(text.to_owned())
        };
        let mut p = div().child(
            row().flex_wrap().children(
                [
                    ("共通", Page::Common),
                    ("剛域", Page::Zone),
                    ("材端条件", Page::Ends),
                    ("部材剛性", Page::Factors),
                    ("スラブ", Page::Slab),
                    ("仕口パネル", Page::Panels),
                ]
                .map(|(name, page)| btn(name, P::Tab(page), f.page == page)),
            ),
        );
        if f.page == Page::Common {
            let cfg = &m.stress_cfg;
            let common_help = "ねじり・仕口パネルは個別指定を優先します。剛域の無効化は手動欄にも適用し、仕口偏心は残ります。";
            return p
                .child(tip(common_help))
                .child("剛域")
                .child(
                    row()
                        .child(opt("考慮", P::Zones(true), cfg.consider_rigid_zones))
                        .child(opt("無効", P::Zones(false), !cfg.consider_rigid_zones)),
                )
                .child("剛域の自動算定")
                .child(
                    row()
                        .child(opt(
                            "壁を考慮",
                            P::Walls(true),
                            cfg.rigid_zone_consider_walls,
                        ))
                        .child(opt(
                            "壁を除外",
                            P::Walls(false),
                            !cfg.rigid_zone_consider_walls,
                        )),
                )
                .child("i 端ねじり")
                .child(
                    row()
                        .child(opt(
                            "自動解放",
                            P::Torsion(Tor::ReleaseIEnd),
                            m.girder_torsion == Tor::ReleaseIEnd,
                        ))
                        .child(opt(
                            "保持",
                            P::Torsion(Tor::Keep),
                            m.girder_torsion == Tor::Keep,
                        )),
                )
                .child("仕口パネル")
                .child(
                    row()
                        .child(opt(
                            "生成",
                            P::CommonPanel(Panel::Model),
                            m.panel_zone == Panel::Model,
                        ))
                        .child(opt(
                            "生成しない",
                            P::CommonPanel(Panel::None),
                            m.panel_zone == Panel::None,
                        )),
                );
        }
        if !f.info.is_empty() {
            p = p.child(tip(&f.info));
        }
        if f.page == Page::Slab {
            if let Ok(e) = target(self.s)
                && m.is_rc_rect_girder(e.id)
            {
                let set = m.girder_slab(e.id);
                p =
                    p.child(format!("個別指定（全長）　現在 {}倍", set.factor()))
                        .child(row().children(
                            [None, Some(Side::OneSide), Some(Side::BothSides)].map(|v| {
                                opt(slab_name(v), P::Slab(v), m.slab_attachment(e.id) == v)
                            }),
                        ));
                if let Some(P::Slab(Some(v))) = f.choice {
                    let note = "部材剛性の倍率は別途掛かります。";
                    p = p.child(tip(&format!(
                        "強軸曲げ剛性倍率　{input}\n空欄で既定の{}倍。{note}",
                        v.factor()
                    )));
                }
            }
            p = p
                .child(tip(
                    "全階の未指定RC矩形大梁が対象。部分取付き、段差などは個別に確認してください。",
                ))
                .child(opt(
                    &format!("候補 {} 本を一括採用", f.candidates.len()),
                    P::Batch,
                    false,
                ));
            for (id, v) in &f.candidates {
                p = p.child(format!(
                    "#{}　{} {}倍",
                    id.0,
                    slab_name(Some(*v)),
                    v.factor()
                ));
            }
            for text in &f.excluded {
                p = p.child(tip(&format!("除外　{text}")));
            }
            return p;
        }
        let Ok(e) = target(self.s) else {
            return p;
        };
        p = p.child(format!("部材 #{}", e.id.0));
        let zone_help = "局所 y の i,j、局所 z の i,j の順。各欄は auto または長さ mm。自動は直交材・自材寸法と共通の壁条件から算定。例 auto,120,0,auto";
        let factor_help = "自動算定後の弾性剛性に掛ける倍率。自重・耐力は変更しません。\n曲げ z, y ／ せん断 y, z ／ 軸 ／ ねじり\nEIz, EIy, GAy, GAz, EA, GJ";
        let panel_help = "接合部を共有する全材に反映。生成は適用条件を満たす接合部のみ。柱梁接合部の検定は独立です。";
        match f.page {
            Page::Zone => p.child(tip(zone_help)).child(tip(input)).child(opt(
                "全欄を自動に戻す",
                P::Reset,
                false,
            )),
            Page::Ends => {
                p = p.child(
                    row().children(
                        ["i 端", "j 端"]
                            .into_iter()
                            .enumerate()
                            .map(|(k, n)| btn(n, P::Side(k), f.side == k)),
                    ),
                );
                let a = m.elastic_member(e.id);
                for (axis, name) in [(2, "強軸曲げ z"), (1, "弱軸曲げ y"), (0, "ねじり x")]
                {
                    let c = a.rotations[f.side][axis];
                    let k = match c {
                        None => 0,
                        Some(sepika_app::model::EndCondition::Fixed) => 1,
                        Some(sepika_app::model::EndCondition::Pinned) => 2,
                        _ => 3,
                    };
                    p = p.child(format!("{name}　{}", label(c))).child(
                        row().flex_wrap().children(
                            ["継承", "剛接", "ピン", "半剛接"]
                                .into_iter()
                                .enumerate()
                                .map(|(j, n)| opt(n, P::Rotation(axis, j), j == k)),
                        ),
                    );
                }
                if matches!(f.choice, Some(P::Rotation(_, 3))) {
                    p = p.child(tip(&format!("回転剛性 N·mm/rad　{input}")));
                }
                if let Some((side, k)) = m.column_base_springs(e)
                    && side == f.side
                {
                    p = p.child(tip(&format!(
                        "下端曲げは柱脚ばね　y / z {:?} N·mm/rad",
                        k.bending_nmm_rad
                    )));
                }
                p.child(tip(&format!(
                    "継承元　{}。i 端ねじりは自動判定も適用。",
                    label(Some(e.end_cond[f.side]))
                )))
            }
            Page::Factors => p.child(tip(factor_help)).child(tip(input)).child(opt(
                "全成分を 1 に戻す",
                P::Reset,
                false,
            )),
            Page::Panels => {
                for (side, name) in ["i", "j"].into_iter().enumerate() {
                    let node = e.nodes[side];
                    let mode = m.panel_overrides.iter().find(|v| v.0 == node).map(|v| v.1);
                    p = p.child(format!("{name} 端　節点 #{}", node.0)).child(
                        row().flex_wrap().children(
                            [
                                ("共通", None),
                                ("生成", Some(Panel::Model)),
                                ("生成しない", Some(Panel::None)),
                            ]
                            .map(|(n, v)| opt(n, P::Joint(side, v), mode == v)),
                        ),
                    );
                }
                p.child(tip(panel_help))
            }
            _ => p,
        }
    }
}
