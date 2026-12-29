use super::*;
use sepika_app::{
    analysis::{
        EdgeAction, FloorAction, GravityBasis, GravitySource, GravityTrace, TransferTarget,
    },
    model::{LoadPurpose, Model, Slab, SupportMemberId},
    units::to_display::{area_load_kn_per_m2, area_m2, unit_weight_kn_per_m3},
};

fn basis(model: &Model, slab: &Slab) -> Result<Vec<String>, String> {
    model.validate_slab_design_self_weight(slab, "床荷重")?;
    let material = model
        .slab_plate_material(slab)
        .ok_or("床板の材料が未設定です")?;
    let thickness_mm = model.slab_plate_thickness(slab).ok_or("板厚が未設定です")?;
    let sw = model
        .slab_self_weight_intensity(slab)
        .ok_or("版自重が未確定です")?;
    use sepika_app::model::{DistributionMethod, OneWayDir};
    let method = match slab.method() {
        DistributionMethod::OneWay => match slab.one_way() {
            None => "一方向・辺 0 / 2 支持",
            Some(OneWayDir::X) => "一方向・X",
            Some(OneWayDir::Y) => "一方向・Y",
            Some(OneWayDir::Short) => "一方向・短辺",
        },
        DistributionMethod::TriTrapezoid => "三角形・台形",
        DistributionMethod::TributaryArea => "負担面積",
        DistributionMethod::TwoWayGrid => "100 mm 分割",
    };
    let mut lines = vec![
        format!("分配指定　{method}"),
        format!(
            "{}　{thickness_mm:.1} mm × {:.2} kN/m³",
            material.name,
            unit_weight_kn_per_m3(material.design_unit_weight_n_per_mm3())
        ),
        format!("版自重　{:.3} kN/m²", area_load_kn_per_m2(sw)),
    ];
    for load in &slab.plate.loads {
        lines.push(format!(
            "　{}　{:.3} kN/m²",
            load.kind,
            area_load_kn_per_m2(load.value)
        ));
    }
    lines.push(format!(
        "仕上げ等　計 {:.3} kN/m²",
        area_load_kn_per_m2(slab.plate.finish_intensity())
    ));
    lines.push(format!(
        "固定 DL　計 {:.3} kN/m²",
        area_load_kn_per_m2(model.slab_dead_intensity(slab))
    ));
    lines.push("積載 LL　床／小梁／架構／地震 (kN/m²)".into());
    lines.push(crate::editing::loads::usage_label(slab.usage()));
    lines.push(format!(
        "架構用 LL　{:.3} kN/m²",
        area_load_kn_per_m2(slab.live_intensity(LoadPurpose::Frame))
    ));
    Ok(lines)
}

impl Controls<'_, '_> {
    pub(super) fn gravity_controls(&self, m: &crate::project::Member) -> Option<Div> {
        let model = self.s.project.model();
        if let Some(id) = m.slab {
            return Some(self.floor_basis(model.slab(id)?, None));
        }
        if let Some(index) = m.edge {
            return Some(self.edge_controls(index, None));
        }
        let (label, source) = if let Some(id) = m.wall {
            ("この壁版の自重を追跡", GravitySource::Wall(id))
        } else {
            match m.support? {
                SupportMemberId::Secondary(id)
                    if model.secondary_member(id)?.kind
                        == sepika_app::model::SecondaryMemberKind::Post =>
                {
                    ("間柱を通る固定荷重を追跡", GravitySource::Post(id))
                }
                SupportMemberId::Primary(id) if model.post_restraints(id).is_some() => {
                    ("間柱自身の自重を追跡", GravitySource::FramePost(id))
                }
                _ => return None,
            }
        };
        Some(
            self.button(label, Action::Trace(source), false)
                .bg(rgb(self.c.mint))
                .w_full(),
        )
    }

    fn edge_controls(&self, index: usize, active: Option<EdgeAction>) -> Div {
        use EdgeAction::*;
        let slab = &self.s.project.model().edge_slabs[index];
        let mut d = div()
            .rounded(px(8.))
            .p(px(6.))
            .bg(rgb(self.c.rail))
            .text_size(px(12.))
            .child(bold(format!("{} CS{}　荷重伝達", slab.name(), index + 1)));
        for pair in [[SelfWeight, Finish], [Dead, Live]] {
            d = d.child(row().mt(px(3.)).children(pair.map(|a| {
                if (a == Finish && slab.finish_n_mm2 == 0.) || (a == Live && slab.frame_n_mm2 == 0.)
                {
                    return row()
                        .flex_1()
                        .justify_center()
                        .child(format!("{} 0", a.label()))
                        .opacity(0.55);
                }
                self.button(
                    a.label(),
                    Action::Trace(GravitySource::Edge(index, a)),
                    active == Some(a),
                )
                .px(px(2.))
                .flex_1()
            })));
        }
        if !matches!(slab.tip, sepika_app::model::EdgeTip::LineNPerMm(0.)) {
            d = d.child(
                self.button(
                    "先端荷重のみ",
                    Action::Trace(GravitySource::Edge(index, Tip)),
                    active == Some(Tip),
                )
                .w_full(),
            );
        }
        d.child(div().child("固定 DL は先端荷重を含みます"))
    }

    fn floor_basis(&self, slab: &Slab, active: Option<FloorAction>) -> Div {
        use FloorAction::*;
        let mut d = div()
            .rounded(px(8.))
            .p(px(6.))
            .bg(rgb(self.c.rail))
            .text_size(px(12.))
            .child(bold(format!("床板 S{}　面荷重の内訳", slab.id.0)));
        let model = self.s.project.model();
        match basis(model, slab) {
            Ok(lines) => d = d.children(lines.into_iter().map(|line| div().child(line))),
            Err(reason) => return d.child(div().text_color(rgb(HOT)).child(reason)),
        }
        d = d.child(bold("この床板だけで荷重伝達を確認").mt(px(6.)));
        for pair in [[SelfWeight, Finish], [Dead, Live]] {
            d = d.child(row().mt(px(3.)).children(pair.map(|action| {
                let disabled = match action {
                    Finish => slab.plate.finish_intensity() == 0.,
                    Live => slab.live_intensity(LoadPurpose::Frame) == 0.,
                    SelfWeight => model.slab_self_weight_intensity(slab) == Some(0.),
                    Dead => model.slab_dead_intensity(slab) == 0.,
                };
                if disabled {
                    row()
                        .flex_1()
                        .justify_center()
                        .child(format!("{} 0", action.label()))
                        .opacity(0.55)
                } else {
                    self.button(
                        action.label(),
                        Action::Trace(GravitySource::Slab(slab.id, action)),
                        active == Some(action),
                    )
                    .flex_1()
                    .px(px(2.))
                }
            })));
        }
        d
    }

    fn receiver(&self, id: SupportMemberId) -> Div {
        let label =
            match id {
                SupportMemberId::Primary(e) => format!("#{}", e.0),
                SupportMemberId::Secondary(b) => {
                    let post =
                        self.s.project.model().secondary_member(b).is_some_and(|m| {
                            m.kind == sepika_app::model::SecondaryMemberKind::Post
                        });
                    format!("{}{}", if post { "P" } else { "B" }, b.0)
                }
            };
        let selected = self
            .s
            .selected
            .is_some_and(|i| self.s.project.members[i].support == Some(id));
        self.button(label, Action::Receiver(id), selected)
            .px(px(3.))
            .h(px(22.))
    }

    pub(super) fn gravity_route(&self, path: &GravityTrace) -> Div {
        let model = self.s.project.model();
        let mut d = div().text_size(px(12.)).mt(px(4.));
        match path.source {
            GravitySource::Slab(id, action) => {
                if let Some(slab) = model.slab(id) {
                    d = d.child(self.floor_basis(slab, Some(action)));
                }
            }
            GravitySource::Edge(i, action) => d = d.child(self.edge_controls(i, Some(action))),
            _ => {}
        }
        d = d.child(bold(path.source.name()).mt(px(6.)));
        match &path.basis {
            GravityBasis::Surface {
                area_mm2,
                intensity_n_mm2,
                tip_mm,
                tip_n_mm,
            } => {
                d = d.child(div().child(format!(
                    "面　{:.3} m² × {:.3} kN/m²",
                    area_m2(*area_mm2),
                    area_load_kn_per_m2(*intensity_n_mm2)
                )));
                if *tip_n_mm != 0. {
                    d = d.child(div().child(format!(
                        "先端　{:.3} m × {:.3} kN/m",
                        sepika_app::units::to_display::length_m(*tip_mm),
                        tip_n_mm
                    )));
                }
            }
            GravityBasis::Wall {
                net_area_mm2,
                body_n,
                finish_n,
                opening_n,
                shares,
            } => {
                d = d
                    .child(div().child(format!(
                        "実面積 {:.3} m²　躯体 {:.3} kN",
                        area_m2(*net_area_mm2),
                        force_kn(*body_n)
                    )))
                    .child(div().child(format!(
                        "仕上げ {:.3}　開口 {:.3} kN",
                        force_kn(*finish_n),
                        force_kn(*opening_n)
                    )))
                    .child(bold("支持先　材軸上の範囲・負担 (kN)"));
                for share in shares {
                    let [a, b] = share.span.map(sepika_app::units::to_display::percent);
                    d = d.child(
                        row()
                            .child(self.receiver(share.support))
                            .child(format!("{a:.1}～{b:.1}%"))
                            .child(spacer())
                            .child(format!("{:.3}", force_kn(share.total))),
                    );
                }
            }
            GravityBasis::Post => {
                if let GravitySource::Post(id) = path.source
                    && let Some(post) = model.secondary_member(id)
                    && let Some(k) = post.vertical_post_lower_end(model)
                    && let Some(r) = post.valid_gravity_end_shares()
                {
                    let [lower, upper] =
                        [r[k], r[1 - k]].map(sepika_app::units::to_display::percent);
                    d = d.child(div().child(format!("下端 {lower:.1}％　上端 {upper:.1}％")));
                }
                d =
                    d.child(div().child(
                        "この間柱の自重と受け取った固定荷重の合計。壁版の追跡分と重複します。",
                    ));
            }
            GravityBasis::FramePost => {
                d = d.child(div().child("柱として解析。間柱自身の自重による応答のみ。"));
            }
        }
        d = d.child(bold(format!("荷重計 ↓　{:.3} kN", force_kn(path.source_n))));
        if !path.ends.is_empty() {
            d = d.child(
                bold("小梁・間柱端 → 支持先　中継分 (kN)")
                    .text_color(rgb(crate::scene::INTERMEDIATE))
                    .mt(px(5.)),
            );
            for end in &path.ends {
                let target = match end.target {
                    TransferTarget::Node(node) => div().child(format!("節点 #{}", node.0)),
                    TransferTarget::Member(id, a) => {
                        row().child(self.receiver(id)).child(format!("{a:.0} mm"))
                    }
                };
                d = d.child(
                    row()
                        .child(self.receiver(SupportMemberId::Secondary(end.sender)))
                        .child(
                            match model
                                .secondary_member(end.sender)
                                .and_then(|m| m.vertical_post_lower_end(model))
                            {
                                Some(k) if k == end.end => "下 →",
                                Some(_) => "上 →",
                                None if end.end == 0 => "i →",
                                None => "j →",
                            },
                        )
                        .child(target)
                        .child(spacer())
                        .child(format!("{:.3}", force_kn(end.down_n))),
                );
            }
        }
        d = d.child(
            bold("主架構への入力　中継分を含む")
                .text_color(rgb(crate::scene::RECEIVER))
                .mt(px(5.)),
        );
        for (&id, &n) in &path.members_n {
            d = d.child(
                row()
                    .child(self.receiver(SupportMemberId::Primary(id)))
                    .child(spacer())
                    .child(format!("{:.3} kN", force_kn(n))),
            );
        }
        for (node, n) in &path.nodes_n {
            d = d.child(
                row()
                    .child(format!("節点 #{}", node.0))
                    .child(spacer())
                    .child(format!("{:.3} kN", force_kn(*n))),
            );
        }
        d = d.child(bold(format!(
            "主架構入力計　{:.3} kN",
            force_kn(path.total_n)
        )));
        if let Some(support) = self
            .s
            .project
            .linear
            .as_ref()
            .and_then(|p| p.single.response.support_reactions.as_ref())
        {
            d = d.child(bold(format!(
                "支点反力計 ↑　{:.3} kN",
                force_kn(support.total_n[2])
            )));
        } else {
            d = d.child(div().child("支点反力は未記録"));
        }
        let axial = Plot::Force(ForceComponent::N);
        d.child(
            row()
                .mt(px(4.))
                .child(
                    self.button("柱の軸力", Action::Plot(axial), self.s.plot == axial)
                        .flex_1(),
                )
                .child(
                    self.button(
                        "反力 Fz",
                        Action::Plot(Plot::Reaction(2)),
                        self.s.plot == Plot::Reaction(2),
                    )
                    .flex_1(),
                ),
        )
        .child(div().child("選んだ荷重の寄与のみ。全体は上部の「荷重」から選択。"))
    }
}
