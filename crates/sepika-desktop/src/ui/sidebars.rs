pub(super) mod beam;
mod gravity;
pub(super) mod rigidity;
use super::*;
use sepika_app::units::to_display::{force_kn, moment_kn_m};

pub(super) fn values<const N: usize>(values: [f64; N], precision: usize) -> String {
    values
        .map(|value| {
            let text = format!("{value:.precision$}");
            if text.starts_with("-0.") && text[3..].bytes().all(|v| v == b'0') {
                text[1..].to_owned()
            } else {
                text
            }
        })
        .join(" / ")
}

fn components(mask: sepika_app::model::Dof6Mask) -> String {
    use sepika_app::model::{Dof, Dof6Mask};
    if mask == Dof6Mask::FREE {
        return "なし".into();
    }
    [Dof::Ux, Dof::Uy, Dof::Uz, Dof::Rx, Dof::Ry, Dof::Rz]
        .into_iter()
        .filter(|&d| mask.is_fixed(d))
        .map(|d| format!("{d:?}"))
        .collect::<Vec<_>>()
        .join(" ")
}

fn support_rows(
    frame: &sepika_app::app::frame_review::PreparedFrame,
    id: sepika_app::ids::NodeId,
) -> Div {
    use sepika_app::model::FoundationKind;
    let support = &frame.supports[&id];
    let mut rows = div()
        .text_size(px(12.))
        .mt(px(5.))
        .child(bold(format!("支点 #{}", id.0)))
        .child(div().child("解析位置 XYZ (mm)"))
        .child(div().child(values(frame.nodes_mm[id.index()], 2)));
    if let Some(site) = &support.foundation {
        let kind = match site.kind {
            FoundationKind::Pile => "杭基礎",
            FoundationKind::Spread => "直接基礎",
            FoundationKind::Support => "支点のみ",
        };
        rows = rows.child(div().child(format!("{kind}　{}", site.mark)));
        if site.kind != FoundationKind::Support {
            let mode = if site.rigid() {
                "実支点へ剛体接続"
            } else {
                "柱芯支持"
            };
            rows = rows
                .child(div().child(format!("{mode}　柱芯 #{}", site.center.0)))
                .child(div().child(format!("偏心 XY (mm)　{}", values(site.offset_mm, 2))));
        }
    }
    rows = rows.child(div().child(format!("固定　{}", components(support.fixed))));
    for line in spring_rows(support.spring) {
        rows = rows.child(div().child(line));
    }
    rows
}

fn stiffness(k: f64) -> String {
    if (0.0001..1e6).contains(&k.abs()) {
        k.to_string()
    } else {
        format!("{k:e}")
    }
}

fn spring_rows(spring: [f64; 6]) -> Vec<String> {
    let mut lines = Vec::new();
    for (i, (axis, k)) in ["Ux", "Uy", "Uz", "Rx", "Ry", "Rz"]
        .into_iter()
        .zip(spring)
        .enumerate()
    {
        if k == 0. {
            continue;
        }
        let unit = if i < 3 { "N/mm" } else { "N·mm/rad" };
        let value = stiffness(k);
        lines.push(format!("ばね {axis}　{value} {unit}"));
    }
    lines
}

fn constraint_row(
    label: String,
    specified: sepika_app::model::Dof6Mask,
    adopted: sepika_app::model::Dof6Mask,
) -> Div {
    div()
        .text_size(px(12.))
        .child(label)
        .child(div().child(format!("指定　{}", components(specified))))
        .child(div().child(format!("採用　{}", components(adopted))))
}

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
                    .child(self.panel_button("閉じる", Action::Inspector, false)),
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
        if let Some(frame) = s.prepared() {
            let (nodes, segments) = frame.mesh_counts();
            box_ = box_.child(
                div()
                    .bg(rgb(c.mint))
                    .p(px(5.))
                    .text_size(px(12.))
                    .child(bold("準備後のモデル　未求解"))
                    .child(div().child(format!("全体 {nodes} 節点 ／ 軸材 {segments} 区間")))
                    .child(div().child(format!(
                        "壁要素 {} ／ 剛床 {} ／ 剛体連結 {}",
                        frame.walls.len(),
                        frame.diaphragms.len(),
                        frame.links.len()
                    )))
                    .child(
                        self.panel_button(
                            "剛床・剛体連結の対応線",
                            Action::Constraints,
                            s.show_constraints,
                        )
                        .w_full(),
                    )
                    .child(
                        self.panel_button(
                            format!("支点記号　全体 {} 箇所", frame.supports.len()),
                            Action::Supports,
                            s.show_supports,
                        )
                        .w_full(),
                    )
                    .child(div().child("壁は四隅、床は剛床の拘束で表示"))
                    .children(self.mpc_details(frame)),
            );
        } else if super::floor_checks::is_floor_selection(s) {
            box_ = box_.child(
                self.panel_button("検定記録", Action::Recorded, false)
                    .bg(rgb(c.mint))
                    .w_full(),
            );
        } else if s.stage == 4 {
            box_ = box_.child(
                self.panel_button("部材詳細図", Action::Detail(true), false)
                    .bg(rgb(c.mint))
                    .w_full(),
            );
        } else if let Some(preview) = &s.project.linear {
            let loads = &preview.single.response.loads;
            box_ = box_.child(div().bg(rgb(c.mint)).p(px(5.)).text_size(px(12.)).child(
                if s.show_envelope() {
                    "短期 ± 包絡　部材詳細図で各断面の最大・最小を確認".to_owned()
                } else {
                    format!(
                        "線形解析　{}　節点荷重 {}件・部材荷重 {}件",
                        s.result_label(),
                        loads.nodal.len(),
                        loads.member.len()
                    )
                },
            ));
        }
        let trace = s.gravity_trace();
        if let Some(path) = trace {
            box_ = box_.child(self.gravity_route(path));
        } else if s.stage == 3
            && !s.show_envelope()
            && let Some(p) = &s.project.linear
        {
            let v = &p.single.vertical;
            box_ = box_.child(
                div()
                    .text_size(px(12.))
                    .p(px(5.))
                    .bg(rgb(c.rail))
                    .child(bold("鉛直荷重　全体・下向き正 (kN)"))
                    .child(div().child(format!(
                        "自動 {:.3}　手入力 {:.3}",
                        force_kn(v.automatic_n),
                        force_kn(v.manual_n)
                    )))
                    .child(div().child(format!("計 {:.3}", force_kn(v.automatic_n + v.manual_n)))),
            );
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
                    .child(bold(format!("{}　{}", p.mark(m), p.member_label(m))).text_size(px(17.)))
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
                            self.panel_button(t, Action::Tab(i), i == s.tab)
                                .px(px(2.))
                                .flex_1()
                        }),
                ),
            );
        if s.tab == 0
            && s.selection.len() == 1
            && s.stage <= 3
            && s.prepared().is_none()
            && trace.is_none_or(|path| !m.is_source(path.source))
            && let Some(controls) = self.gravity_controls(m)
        {
            box_ = box_.child(controls);
        }
        if s.stage == 3
            && !s.show_envelope()
            && s.selection.len() == 1
            && let Some(sepika_app::model::SupportMemberId::Primary(id)) = m.support
            && let Some(weight) = p.linear.as_ref().and_then(|v| v.single.member_weight(id))
        {
            let [i, j] = weight.ends_n.map(force_kn);
            box_ = box_.child(
                div()
                    .text_size(px(12.))
                    .p(px(6.))
                    .bg(rgb(c.rail))
                    .child(bold("DL　元材一本の設計自重 (kN)"))
                    .child(div().child("仕上げ・付加線重量を含む"))
                    .child(div().child(format!(
                        "材上 {:.3}　嵩上げ {:.3}",
                        force_kn(weight.line_n),
                        force_kn(weight.upstand_n)
                    )))
                    .child(div().child(format!("i 端 {i:.3}　j 端 {j:.3}")))
                    .child(bold(format!(
                        "計 {:.3}",
                        force_kn(weight.line_n + weight.upstand_n) + i + j
                    ))),
            );
        }
        if s.selection.len() == 2
            && s.selection.iter().all(|&j| p.members[j].element.is_some())
            && crate::editing::connections::selected_pair(s).is_ok()
        {
            box_ = box_.child(
                self.panel_button(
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
                self.panel_button(
                    "未接続端を確認",
                    Action::Build(Build::Begin(Tool::Repair)),
                    false,
                )
                .w_full()
                .bg(rgb(c.rail)),
            );
        }
        let segments = p.segments(m);
        if let Some(frame) = s.prepared() {
            use sepika_app::app::frame_review::{PreparedTarget, RelatedConstraint};
            let mut target = None;
            if let Some(id) = m.wall
                && let Some(wall) = frame.walls.get(&id)
            {
                target = Some(PreparedTarget::Wall(id));
                box_ = box_
                    .child(bold(format!("壁要素 #{}", wall.id.0)))
                    .child(div().text_size(px(12.)).child(format!(
                        "四隅　{}",
                        wall.nodes.map(|n| format!("#{}", n.0)).join(" → ")
                    )))
                    .child(
                        div()
                            .text_size(px(12.))
                            .child(format!("壁偏心 XYZ (mm)　{}", values(wall.arm_mm, 2))),
                    );
            } else if let Some(parts) = s.prepared_parts(m)
                && let Some(first) = parts.first()
            {
                let id = first.segment.member;
                target = Some(if s.segment {
                    PreparedTarget::Segment(id, s.part)
                } else {
                    PreparedTarget::Member(id)
                });
                box_ = box_.child(bold(format!("建物 1本 ／ 準備後 {} 区間", parts.len())));
                box_ = box_.child(
                    row()
                        .my(px(5.))
                        .child(
                            self.panel_button(
                                "採用条件",
                                Action::Rigidity(None),
                                s.rigidity.is_none(),
                            )
                            .flex_1(),
                        )
                        .child(
                            self.panel_button(
                                "部材剛性",
                                Action::Rigidity(Some(s.rigidity.unwrap_or(0))),
                                s.rigidity.is_some(),
                            )
                            .flex_1(),
                        ),
                );
                let comparison = s.rigidity.and_then(|k| rigidity::Comparison::new(parts, k));
                if let Some(chart) = &comparison {
                    box_ = box_.child(div().text_size(px(12.)).child(chart.caption()));
                }
                for (j, part) in parts.iter().enumerate() {
                    let [a, b] = part.segment.range_mm;
                    let [u, v] = part.segment.nodes;
                    box_ = box_
                        .child(
                            self.panel_button(
                                format!("区間 {}　要素 #{}", j + 1, part.id.0),
                                Action::Part(i, j),
                                s.segment && s.part == j,
                            )
                            .w_full()
                            .justify_start(),
                        )
                        .child(
                            div()
                                .text_size(px(12.))
                                .child(format!("節点 #{} → #{}", u.0, v.0)),
                        )
                        .child(
                            div()
                                .text_size(px(12.))
                                .child(format!("i端から {a:.1} ～ {b:.1} mm")),
                        );
                    if let Some(chart) = &comparison {
                        box_ = box_.child(chart.bar(part, f.inspector - 22., c));
                    }
                    for ((side, n), q) in [("i", u), ("j", v)].into_iter().zip(frame.axis_mm(part))
                    {
                        let arm = sepika_app::geometry::vec3::sub(q, frame.nodes_mm[n.index()]);
                        if arm != [0.; 3] {
                            box_ = box_.child(
                                div()
                                    .text_size(px(12.))
                                    .child(format!("{side}端偏心 XYZ (mm)　{}", values(arm, 2))),
                            );
                        }
                    }
                }
                for (j, part) in parts.iter().enumerate() {
                    if s.segment && s.part != j {
                        continue;
                    }
                    box_ = box_.child(self.panel_button(
                        format!("区間 {} の条件を問い合わせる", j + 1),
                        Action::Contact(contact::Source::Segment(j)),
                        false,
                    ));
                    if let Some(component) = s.rigidity {
                        box_ = box_.child(self.rigidity(part, j, component));
                        continue;
                    }
                    let rows = beam::details(frame, part, p.model());
                    box_ = box_.child(
                        div()
                            .mt(px(5.))
                            .px(px(5.))
                            .py(px(4.))
                            .bg(rgb(c.rail))
                            .rounded(px(5.))
                            .text_size(px(12.))
                            .child(bold(format!("区間 {}　採用条件", j + 1)))
                            .children(rows.into_iter().map(|text| div().child(text))),
                    );
                }
            } else {
                box_ = box_.child("この部材に対応する軸材・壁要素はありません");
            }
            if let (Some(target), Some(review)) = (target, &p.review) {
                box_ = box_.child(
                    div()
                        .text_size(px(12.))
                        .child("要素番号は今回の準備計算内のみ有効"),
                );
                for constraint in review.related_constraints(target) {
                    box_ = match constraint {
                        RelatedConstraint::Support(node) => box_.child(support_rows(frame, node)),
                        RelatedConstraint::Mpc(index) => {
                            let mpc = &frame.mpcs[index];
                            box_.child(
                                self.panel_button(
                                    format!(
                                        "多点拘束 {}　#{} {:?}",
                                        index + 1,
                                        mpc.target.0,
                                        mpc.dof
                                    ),
                                    Action::Mpc(Some(index)),
                                    s.mpc == Some(index),
                                )
                                .w_full(),
                            )
                        }
                        RelatedConstraint::Diaphragm {
                            master,
                            node,
                            specified,
                            adopted,
                        } => box_.child(constraint_row(
                            format!("節点 #{}　剛床代表 #{}", node.0, master.0),
                            specified,
                            adopted,
                        )),
                        RelatedConstraint::Link {
                            master,
                            node,
                            specified,
                            adopted,
                        } => box_.child(constraint_row(
                            format!("剛体連結 #{} → #{}", master.0, node.0),
                            specified,
                            adopted,
                        )),
                    };
                }
            }
        } else if segments.len() > 1 {
            box_ = box_.child(bold(format!("建物 1本 ／ 解析 {} 区間", segments.len())));
            for (j, part) in segments.iter().enumerate() {
                let [a, b] = part.range_mm;
                box_ = box_.child(
                    self.panel_button(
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
        if s.stage != 4
            && s.prepared().is_none()
            && let (Some(preview), Some(el)) = (&p.linear, m.element)
            && let Some(rows) = preview
                .single
                .response
                .members
                .get(&p.model().elements[el].id)
        {
            if s.active_plot().is_some() {
                box_ = box_.child(
                    self.panel_button("部材詳細図", Action::Detail(true), false)
                        .bg(rgb(c.mint))
                        .w_full(),
                );
            }
            if !s.show_envelope() {
                let nodes_only =
                    matches!(s.active_plot(), Some(Plot::Reaction(_) | Plot::Deformation));
                if !nodes_only {
                    for (j, pair) in rows.windows(2).enumerate() {
                        if s.segment && s.part != j && s.part != j + 1 {
                            continue;
                        }
                        let Some((_, left)) = pair[0].samples.last() else {
                            continue;
                        };
                        let Some((_, right)) = pair[1].samples.first() else {
                            continue;
                        };
                        let x = pair[0].segment.range_mm[1];
                        let mut cut = div()
                            .text_size(px(12.))
                            .bg(rgb(PEACH))
                            .rounded(px(7.))
                            .my(px(4.))
                            .p(px(6.))
                            .child(bold(format!(
                                "分割点　{x:.1} mm　#{}",
                                pair[0].segment.nodes[1].0
                            )))
                            .child("元材の i 端側 ／ j 端側");
                        let components = match s.active_plot() {
                            Some(Plot::Force(c)) => vec![c],
                            _ => ForceComponent::ALL.to_vec(),
                        };
                        for c in components {
                            let k = c.force_index();
                            let (l, r) =
                                (left[k] * c.display_scale(), right[k] * c.display_scale());
                            cut = cut
                                .child(div().child(format!("{} ({})", c.label(), c.unit())))
                                .child(bold(values([l, r], 3)));
                        }
                        box_ = box_.child(cut);
                    }
                }
                let mut results = div()
                    .text_size(px(12.))
                    .bg(rgb(c.mint))
                    .p(px(6.))
                    .my(px(6.))
                    .when(!nodes_only, |d| {
                        d.child(bold("局所断面力　kN・kN·m"))
                            .child("N / Qy / Qz　・　Mx / My / Mz")
                    });
                for (j, part) in rows.iter().enumerate() {
                    if s.segment && j != s.part {
                        continue;
                    }
                    let [lo, hi] = part.segment.range_mm;
                    results = results
                        .child(bold(format!("区間 {}　{lo:.1}～{hi:.1} mm", j + 1)).mt(px(6.)));
                    if !nodes_only {
                        for &(x, [n, vy, vz, mx, my, mz]) in &part.forces {
                            results = results
                                .child(div().mt(px(4.)).child(format!("{x:.1} mm")))
                                .child(div().child(values([n, vy, vz].map(force_kn), 3)))
                                .child(div().child(values([mx, my, mz].map(moment_kn_m), 3)));
                        }
                    }
                    for node in part.segment.nodes {
                        let [x, y, z, ..] = preview.single.response.disp[node.index()];
                        results = results
                            .child(
                                div()
                                    .mt(px(4.))
                                    .child(format!("節点 #{}　変位 XYZ (mm)", node.0)),
                            )
                            .child(div().child(values([x, y, z], 4)));
                        if let Some((_, force)) = preview
                            .single
                            .response
                            .support_reactions
                            .as_ref()
                            .and_then(|r| r.nodes.iter().find(|(id, _)| *id == node))
                        {
                            results =
                                results
                                    .child(div().child("反力 XYZ (kN・kN·m)"))
                                    .child(div().child(values(
                                        [force[0], force[1], force[2]].map(force_kn),
                                        3,
                                    )))
                                    .child(div().child(values(
                                        [force[3], force[4], force[5]].map(moment_kn_m),
                                        3,
                                    )));
                        }
                    }
                }
                box_ = box_.child(results);
            }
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
                            self.panel_button(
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
                    FrameConnection::BracePair { members, shape }
                        if members.iter().any(|id| id.index() == el) =>
                    {
                        box_ = box_.child(
                            self.panel_button(
                                format!(
                                    "{}　#{}・#{} を選択",
                                    shape.label(),
                                    members[0].0,
                                    members[1].0
                                ),
                                Action::Connection(idx),
                                false,
                            )
                            .w_full()
                            .bg(rgb(c.mint)),
                        );
                    }
                    FrameConnection::Post { member, .. } if member.index() == el => {
                        box_ = box_.child(bold("間柱　柱として解析"));
                        for k in 0..2 {
                            let a = crate::editing::attributes::Property::PostEnd(k);
                            if let Ok(f) = a.fields(s, 0) {
                                box_ = box_.child(
                                    self.panel_button(
                                        format!("{}　{}", a.name(), f.caption),
                                        Action::Build(Build::Begin(Tool::Attribute(a))),
                                        false,
                                    )
                                    .w_full()
                                    .bg(rgb(c.mint)),
                                );
                            }
                        }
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
                        box_ = box_.child(
                            self.panel_button(
                                format!(
                                    "X形 #{}・#{}　{}　座屈拘束{}",
                                    members[0].0,
                                    members[1].0,
                                    if *transfer { "接続" } else { "非接続" },
                                    if *buckling_restraint {
                                        "あり"
                                    } else {
                                        "なし"
                                    }
                                ),
                                Action::Connection(idx),
                                false,
                            )
                            .w_full()
                            .bg(rgb(c.mint))
                            .text_size(px(12.)),
                        );
                    }
                    _ => {}
                }
            }
        }
        box_ = box_.child(
            row().mb(px(6.)).children(
                if m.edge.is_some() {
                    vec![("張出し床板を編集", Tool::Edge), ("削除", Tool::Delete)]
                } else if m.plate() {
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
                    self.panel_button(label, Action::Build(Build::Begin(t)), false)
                        .px(px(2.))
                        .bg(rgb(c.rail))
                        .flex_1()
                }),
            ),
        );
        if let Some(sepika_app::model::SupportMemberId::Secondary(id)) = m.support
            && let Some(group) = p
                .model()
                .beam_layouts
                .iter()
                .find(|g| g.slots.contains(&Some(id)))
        {
            box_ = box_.child(
                self.panel_button(
                    format!("等分グループ　1/{}　規則変更・解除", group.slots.len() + 1),
                    Action::Build(Build::Begin(Tool::Beam)),
                    false,
                )
                .w_full()
                .bg(rgb(c.mint)),
            );
        }
        if m.kind == "大梁" {
            box_ = box_.child(
                self.panel_button(
                    "片持ちスラブ・バルコニー・出隅",
                    Action::Build(Build::Begin(Tool::Edge)),
                    false,
                )
                .w_full()
                .bg(rgb(c.rail)),
            );
        }
        if m.kind == "柱"
            && let Some(e) = m.element.and_then(|i| p.model().elements.get(i))
            && p.model().column_foot(e).is_some()
        {
            let name = p
                .model()
                .column_base(e)
                .map_or("未指定", |a| a.mark.as_str());
            box_ = box_.child(
                self.panel_button(
                    format!("柱脚　{name}"),
                    Action::Build(Build::Begin(Tool::ColumnBase)),
                    false,
                )
                .w_full()
                .bg(rgb(c.rail)),
            );
        }
        if (s.selection.len() == 1 || m.kind == "柱")
            && crate::editing::splice::primary(&s.project, m).is_ok()
        {
            box_ = box_.child(
                self.panel_button(
                    if s.selection.len() > 1 {
                        "柱の節・継手位置"
                    } else {
                        "継手位置・仕様"
                    },
                    Action::Build(Build::Begin(Tool::Splice)),
                    false,
                )
                .w_full()
                .bg(rgb(c.rail)),
            );
        }
        if s.selection.len() == 1 {
            if m.kind == "大梁" {
                box_ = box_.child(
                    self.panel_button(
                        "端部断面長・ハンチ",
                        Action::Build(Build::Begin(Tool::Profile)),
                        false,
                    )
                    .w_full()
                    .bg(rgb(c.mint)),
                );
            }
            use crate::editing::attributes::Property::*;
            let mut attrs = vec![];
            if matches!(m.kind, "ブレース" | "柱")
                && p.section(m, 1)
                    .and_then(|sec| sec.shape.as_ref())
                    .is_some_and(|shape| shape.is_steel())
                && let Ok(field) = Buckling.fields(s, 0)
            {
                box_ = box_
                    .child(
                        self.panel_button(
                            "座屈長さ",
                            Action::Build(Build::Begin(Tool::Attribute(Buckling))),
                            false,
                        )
                        .bg(rgb(c.mint))
                        .w_full(),
                    )
                    .child(div().text_size(px(12.)).child(field.caption));
            }
            if m.kind == "間柱" {
                box_ = box_.child(bold("荷重のみ伝達"));
                if let Ok(f) = PostShare.fields(s, 0) {
                    box_ = box_.child(f.caption);
                    attrs.push(PostShare);
                }
            }
            if m.kind == "ブレース" && m.sections[1].is_some() {
                attrs.push(BraceJoint);
                if let Ok(f) = BraceJoint.fields(s, 0) {
                    for i in 1..f.labels.len() {
                        if let Ok(joint) = BraceJoint.fields(s, i) {
                            let spec = if joint.input.is_empty() {
                                f.input.as_str()
                            } else {
                                joint.input.as_str()
                            };
                            box_ = box_.child(div().text_size(px(12.)).child(format!(
                                "{}　{}",
                                f.labels[i],
                                if spec.is_empty() { "未指定" } else { spec }
                            )));
                        }
                    }
                }
            }
            if let Some(id) = m.wall {
                use crate::editing::wall::{connected, ratio_text};
                let report = &p.walls[id.index()];
                let label = |v| match v {
                    Some(true) => "耐震壁",
                    Some(false) => "雑壁等",
                    None => "未判定",
                };
                box_ = box_.child(bold(format!(
                    "想定 {}　自動 {}",
                    label(report.intended),
                    label(report.seismic)
                )));
                if report.mismatch() {
                    box_ = box_.child(
                        div()
                            .text_color(rgb(HOT))
                            .child("Warn　符号と自動判定が異なります"),
                    );
                }
                if let Some(issue) = &report.issue {
                    box_ = box_.child(div().text_color(rgb(HOT)).child(format!("Error　{issue}")));
                }
                if let Some(g) = &report.diagram {
                    box_ = box_.child(div().child(format!(
                        "壁偏心 {:.1} mm　完全スリット {} 本",
                        g.offset_mm,
                        g.slits.len()
                    )));
                    if let Ok(ratios) = &report.support {
                        box_ =
                            box_.child(div().child(format!("自重支持　{}", ratio_text(g, ratios))));
                    } else if let Err(reason) = &report.support {
                        box_ = box_
                            .child(div().text_color(rgb(HOT)).child(format!("Error　{reason}")));
                    }
                    if g.parts.len() > 1 || g.parts.first().is_some_and(|v| v.name != "壁版") {
                        box_ = box_.child(bold("分割部分・軸基準面積・接続先"));
                        for part in &g.parts {
                            box_ = box_.child(div().child(format!(
                                "{} {}　{:.2} m²　{}",
                                p.mark(m),
                                part.name,
                                part.area_mm2 / 1e6,
                                connected(part.connected)
                            )));
                            for (side, label) in crate::editing::wall::SIDES.iter().enumerate() {
                                for [a, b] in g.contacts_mm(part, side) {
                                    box_ = box_.child(
                                        div()
                                            .text_size(px(12.))
                                            .child(format!("{label}　{a:.0} ～ {b:.0} mm")),
                                    );
                                }
                            }
                        }
                    }
                }
                for pair in [[Opening, Bars], [Slit, Cuts], [Weight, Alignment]] {
                    box_ = box_.child(row().my(px(3.)).children(pair.map(|a| {
                        self.panel_button(
                            a.name(),
                            Action::Build(Build::Begin(Tool::Attribute(a))),
                            false,
                        )
                        .flex_1()
                        .bg(rgb(c.mint))
                    })));
                }
                attrs.push(WallLoads);
                if report.intended == Some(false)
                    || p.model()
                        .wall_layout(id)
                        .is_some_and(|l| !l.rectangles_mm.is_empty())
                {
                    box_ = box_.child(row().children([Strip, Rectangles].map(|a| {
                        self.panel_button(
                            a.name(),
                            Action::Build(Build::Begin(Tool::Attribute(a))),
                            false,
                        )
                        .flex_1()
                        .bg(rgb(c.mint))
                    })));
                    box_ = box_.child(
                        div()
                            .text_size(px(12.))
                            .child("腰壁・垂れ壁・方立壁　直接配置は層加算の自動認識外"),
                    );
                }
                if let Ok(f) = Pier.fields(s, 0) {
                    let widths = report
                        .pier_widths_mm
                        .iter()
                        .map(|v| format!("{v:.0}"))
                        .collect::<Vec<_>>();
                    if !widths.is_empty() || f.mode != 0 || report.intended == Some(false) {
                        box_ = box_.child(div().text_size(px(12.)).child(format!(
                            "開口間の方立壁 {} 区間　{}　{}",
                            widths.len(),
                            if widths.is_empty() {
                                String::new()
                            } else {
                                format!("幅 {} mm", widths.join("・"))
                            },
                            f.labels[f.mode]
                        )));
                        box_ = box_.child(
                            self.panel_button(
                                "方立壁の層加算",
                                Action::Build(Build::Begin(Tool::Attribute(Pier))),
                                false,
                            )
                            .w_full()
                            .bg(rgb(c.mint)),
                        );
                    }
                }
            }
            if m.slab.is_some() {
                attrs.extend([Transfer, FloorBars])
            }
            if let Some(i) = m.element {
                let model = p.model();
                for link in model.story_links.iter().filter(|l| l.target.index() == i) {
                    let floor = p
                        .members
                        .iter()
                        .find(|v| v.element == Some(link.source.index()))
                        .and_then(|v| v.story)
                        .map_or("階未定", |id| p.level(id.index()));
                    box_ = box_.child(div().text_size(px(12.)).child(format!(
                        "{}　{}（基準 {} #{}）",
                        link.item.label(),
                        if link.active { "連動中" } else { "個別" },
                        floor,
                        link.source.0
                    )));
                }
            }
            if m.element.is_some() && m.reference.len() == 2 {
                attrs.extend([Support(0), Support(1)]);
                if matches!(m.kind, "柱" | "大梁") {
                    attrs.extend([Zone, SlitFactors])
                }
            }
            if !attrs.is_empty() {
                box_ = box_.child(row().mb(px(6.)).children(attrs.into_iter().map(|a| {
                    self.panel_button(
                        a.name(),
                        Action::Build(Build::Begin(Tool::Attribute(a))),
                        false,
                    )
                    .bg(rgb(c.rail))
                    .flex_1()
                    .px(px(2.))
                })))
            }
            if let Ok(fields) = ShearArea.fields(s, 0) {
                box_ = box_
                    .child(
                        self.panel_button(
                            ShearArea.name(),
                            Action::Build(Build::Begin(Tool::Attribute(ShearArea))),
                            false,
                        )
                        .bg(rgb(c.mint))
                        .w_full(),
                    )
                    .child(div().text_size(px(12.)).child(fields.caption));
            }
            box_ = box_.child(
                row()
                    .mb(px(6.))
                    .when(
                        p.section(m, 1).is_some_and(|s| {
                            s.shape.is_some()
                                && s.frame_use != Some(sepika_app::model::FrameSectionUse::Wall)
                        }),
                        |r| {
                            r.child(
                                self.panel_button(
                                    "詳細・規格",
                                    Action::Build(Build::Library(
                                        crate::editing::sections::Pick::Change,
                                    )),
                                    false,
                                )
                                .flex_1()
                                .px(px(3.)),
                            )
                        },
                    )
                    .when(crate::editing::dimensions(s).is_ok(), |r| {
                        r.child(
                            self.panel_button(
                                "寸法変更",
                                Action::Build(Build::Begin(Tool::Resize)),
                                false,
                            )
                            .bg(rgb(c.mint))
                            .flex_1()
                            .px(px(3.)),
                        )
                    })
                    .when(m.element.is_some() && m.sections[1].is_some(), |d| {
                        d.child(
                            self.panel_button(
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
                ("種別", p.member_label(m).to_owned()),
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
                    let mark = p
                        .section(m, pos)
                        .map_or_else(|| "—".to_string(), |s| s.display_name());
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
                    if m.element.is_none() {
                        "主架構外"
                    } else if m
                        .element
                        .is_some_and(|j| p.model().girder_run(p.model().elements[j].id).is_some())
                    {
                        "一本材 ／ 各材3点"
                    } else if segments.len() > 1 {
                        "元の一本"
                    } else {
                        "部材全体"
                    }
                    .into(),
                ),
                (s.check_period(), s.check_summary(i)),
            ],
        };
        if s.tab == 2
            && let Some(el) = m.element.and_then(|j| p.model().elements.get(j))
            && p.model().is_girder(el.id)
        {
            box_ = box_.child(
                self.panel_button(
                    "一本材の指定・分離",
                    Action::Build(Build::Begin(Tool::GirderRun)),
                    false,
                )
                .w_full(),
            );
            if let Some(run) = p.model().girder_run(el.id)
                && let Some((strong_mm, weak_mm)) =
                    sepika_app::frame_input::girder_run_lengths_mm(p.model(), el.id)
            {
                fields.push((
                    "一本材",
                    format!(
                        "{} 本 ／ {:.1} mm",
                        run.members.len(),
                        run.length_mm(p.model())
                    ),
                ));
                fields.push(("強軸", format!("{:.1} mm", strong_mm)));
                fields.push(("弱軸", format!("{:.1} mm", weak_mm)));
            }
        }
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
                    self.panel_button(s.describe(j), Action::Select(j), j == i)
                        .justify_start(),
                );
            }
        }
        box_.child(
            self.panel_button("断面リストを開く", Action::Dock(Dock::Sections), false)
                .mt(px(9.))
                .min_h(px(32.))
                .bg(rgb(c.mint))
                .shadow_sm(),
        )
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn 支点ばねの方向と単位を区別し微小値をゼロに丸めない() {
        assert_eq!(
            super::spring_rows([0., 1e-6, 50000., 0., 2e8, 0.]),
            [
                "ばね Uy　1e-6 N/mm",
                "ばね Uz　50000 N/mm",
                "ばね Ry　2e8 N·mm/rad"
            ]
        );
    }
}
