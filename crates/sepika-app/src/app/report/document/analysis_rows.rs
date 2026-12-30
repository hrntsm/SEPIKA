use super::*;
use crate::app::report::analysis::Analysis;

impl Report<'_> {
    pub(super) fn static_chapter(&self, c: &mut Chapter) {
        c.list([
            "線形静的解析の存在応力です。",
            "検定時の設計応力や割増しは第7章で確認してください。",
            "部材局所軸の軸力は引張正、材軸比 ξ は i 端から j 端へ向かいます。",
        ]);
        c.list([
            "支点反力は支持ばねを含み、構造物に作用する向きを全体軸で表示します。",
            "合計は全支点の並進3成分です。",
            "変位は全体座標系です。",
        ]);
        c.list([
            "力は kN、モーメントは kNm、変位は mm、回転は mrad です。",
            "丸めのため、表示値の和が合計と一致しない場合があります。",
            "丸め前の値は JSON に収録しています。",
        ]);
        for gap in &self.gaps {
            if gap.starts_with("応力解析　") {
                c.note(gap.clone());
            }
        }
        let inputs = self
            .model
            .load_cases
            .iter()
            .map(|l| {
                let case = SeismicDir::from_standard_case(l)
                    .map(StaticCaseKey::Seismic)
                    .filter(|case| case.recorded_id(self.model) == Some(l.id))
                    .unwrap_or(StaticCaseKey::User(l.id));
                (ResultInputKey::Static(case), &l.name)
            })
            .chain(
                self.model
                    .combinations
                    .iter()
                    .filter(|l| !l.display_only)
                    .map(|l| (ResultInputKey::Combo(l.id), &l.name)),
            );
        for (key, name) in inputs {
            if self.analysis.iter().any(|a| a.key == key) {
                continue;
            }
            let dir = self.load_direction(&key);
            let label = format!("{}　{name}", inputs::load_label(&key));
            for (id, element, status) in [
                ("C25", "部材応力表", "未算定"),
                ("C27", "応力図", "図面未作成"),
                ("C27", "支点反力図", "図面未作成"),
            ] {
                c.listing(
                    id,
                    dir,
                    &label,
                    element,
                    status,
                    "モデルの荷重に対応する解析記録なし。適用は要確認",
                );
            }
        }
        let t = c.table(
            "解析時の荷重状態",
            &[
                "荷重・実効係数",
                "実行ID",
                "条件ID",
                "全支点の合計 Fx / Fy / Fz (kN)",
                "記録の不足",
            ],
        );
        for (i, a) in self.analysis.iter().enumerate() {
            let sum = a
                .reactions
                .as_ref()
                .map(|r| r.total_n.map(display::force).join(" / "));
            t.row(cells![
                a.label,
                a.source_id,
                inputs::short(&a.snapshot_id),
                value(sum),
                a.gaps.join("、")
            ])
            .at(&a.evidence_id, &a.label, format!("/{i}"))
            .source(Some(&a.source_id))
            .flag(!a.gaps.is_empty());
        }
        for (i, a) in self.analysis.iter().enumerate() {
            a.moment_view(c, &self.inputs[&a.snapshot_id].model, i + 1);
        }
        let mut number = 0;
        for (i, a) in self.analysis.iter().enumerate() {
            let model = &self.inputs[&a.snapshot_id].model;
            c.note(format!(
                "{}　条件ID {}",
                a.label,
                inputs::short(&a.snapshot_id)
            ));
            let direction = self.load_direction(&a.key);
            a.list_tables(c, model, direction);
            if let Some(first) = a.cuts.first() {
                c.note(format!("取付点は元材の i 端からの材軸比で示します。左は i 端側、右は j 端側です。検定実行ID {}", first.design_run));
                let t = c.table(
                    format!("{}　取付点の左右の断面力（kN・kNm）", a.label),
                    &["部材", "ξ", "側", "N", "Qy", "Qz", "Mx", "My", "Mz"],
                );
                for (j, cut) in a.cuts.iter().enumerate() {
                    let point = cut.point;
                    for (k, (side, moments)) in
                        [("左（i側）", point.i_nmm), ("右（j側）", point.j_nmm)]
                            .into_iter()
                            .enumerate()
                    {
                        let [n, qy, qz] = point.force_sides_n[k].map(display::force);
                        let [mx, my, mz] = moments.map(display::moment);
                        t.row(cells![
                            format!("#{}", cut.member.0),
                            display::position(point.xi),
                            side,
                            n,
                            qy,
                            qz,
                            mx,
                            my,
                            mz
                        ])
                        .at(
                            format!("cut-{i}-{j}-{k}"),
                            format!("{} #{} ξ={} {side}", a.label, cut.member.0, point.xi),
                            format!("/{i}/cuts/{j}"),
                        )
                        .link(a.member_id(cut.member))
                        .source(Some(&a.source_id));
                    }
                }
            }
            if !a.wall_shares.is_empty() {
                c.list([
                    "耐力壁側は加力方向の耐力壁と端部柱を含みます。",
                    "分担率は符号付きの切断面水平力を Ai 層せん断力で除した計算時の値です。",
                    "暴風時の水平力分担は出力対象外です。",
                ]);
                let t = c.table(
                    "層別の耐力壁負担割合",
                    &[
                        "層",
                        "下端SL (mm)",
                        "層せん断力 (kN)",
                        "耐力壁側 (kN)",
                        "負担割合",
                        "未算定理由",
                    ],
                );
                for (j, w) in a.wall_shares.iter().enumerate() {
                    let v = w.result.as_ref().ok();
                    t.row(cells![
                        w.layer_name,
                        display::fixed(w.bottom_sl_mm, 1),
                        value(v.map(|s| display::force(s.total_n))),
                        value(v.map(|s| display::force(s.wall_n))),
                        value(v.map(|s| display::fixed(s.ratio, 4))),
                        w.result.as_ref().err().map_or("", String::as_str)
                    ])
                    .at(
                        format!("wall-share-{i}-{j}"),
                        format!("{} {} 耐力壁負担割合", a.label, w.layer_name),
                        format!("/{i}/wall_shares/{j}"),
                    )
                    .link(&a.evidence_id)
                    .flag(v.is_none());
                }
                for (j, w) in a.wall_shares.iter().enumerate() {
                    c.listing(
                        "C26",
                        direction,
                        format!("{}　{}", a.label, w.layer_name),
                        "耐力壁負担割合",
                        if w.result.is_ok() {
                            "記録あり"
                        } else {
                            "未算定"
                        },
                        w.result.as_ref().err().cloned().unwrap_or_default(),
                    )
                    .evidence_id = Some(format!("wall-share-{i}-{j}"));
                    let Ok(share) = &w.result else { continue };
                    if share.members.is_empty() {
                        c.listing(
                            "C26",
                            direction,
                            format!("{}　{}", a.label, w.layer_name),
                            "部材別の水平力分担",
                            "未記録",
                            "部材別の切断面記録なし",
                        );
                        continue;
                    }
                    let t = c.table(
                        "層切断面の部材別水平力分担",
                        &[
                            "層",
                            "解析部材",
                            "区分",
                            "水平力 (kN)",
                            "Ai 層せん断力 (kN)",
                            "分担率",
                        ],
                    );
                    for (k, m) in share.members.iter().enumerate() {
                        t.row(cells![
                            w.layer_name,
                            m.element.0,
                            if m.wall_group {
                                "耐力壁側"
                            } else {
                                "その他"
                            },
                            display::force(m.shear_n),
                            display::force(share.total_n),
                            display::fixed(m.ratio, 4)
                        ])
                        .at(
                            format!("share-{i}-{j}-{k}"),
                            format!(
                                "{} {} 部材 #{} 水平力分担",
                                a.label, w.layer_name, m.element.0
                            ),
                            format!("/{i}/wall_shares/{j}/result/Ok/members/{k}"),
                        )
                        .link(format!("wall-share-{i}-{j}"));
                    }
                    for (k, m) in share.members.iter().enumerate() {
                        c.listing(
                            "C26",
                            direction,
                            format!("{}　{}　部材 #{}", a.label, w.layer_name, m.element.0),
                            "部材別の水平力分担",
                            "記録あり",
                            "",
                        )
                        .evidence_id = Some(format!("share-{i}-{j}-{k}"));
                    }
                }
            }
            a.draw(c, model, &mut number, direction);
            if let Some(reactions) = &a.reactions {
                let t = c.table(
                    "支点反力・全体座標系",
                    &[
                        "節点", "Fx (kN)", "Fy (kN)", "Fz (kN)", "Mx (kNm)", "My (kNm)", "Mz (kNm)",
                    ],
                );
                for (j, (node, forces)) in reactions.nodes.iter().enumerate() {
                    let [x, y, z, mx, my, mz] = display::forces(forces);
                    t.row(cells![node.0, x, y, z, mx, my, mz])
                        .at(
                            a.reaction_id(node.index()),
                            format!("{} 支点 #{}", a.label, node.0),
                            format!("/{i}/reactions/nodes/{j}"),
                        )
                        .link(&a.evidence_id)
                        .link(a.displacement_id(node.index()));
                }
                if matches!(a.key, ResultInputKey::Combo(_)) {
                    a.pinned_columns(c, model, &reactions.nodes);
                }
            }
            let t = c.table(
                "節点変位・全体座標系",
                &[
                    "節点",
                    "X (mm)",
                    "Y (mm)",
                    "Z (mm)",
                    "Rx (mrad)",
                    "Ry (mrad)",
                    "Rz (mrad)",
                ],
            );
            for (j, d) in a.displacements.iter().enumerate() {
                let [x, y, z, mx, my, mz] = display::displacement(d);
                t.row(cells![j, x, y, z, mx, my, mz])
                    .at(
                        a.displacement_id(j),
                        format!("{} 節点 #{j}", a.label),
                        format!("/{i}/displacements/{j}"),
                    )
                    .link(&a.evidence_id);
            }
            let t = c.table(
                "解析断面力・部材局所座標系",
                &[
                    "部材", "位置", "N (kN)", "Qy (kN)", "Qz (kN)", "Mx (kNm)", "My (kNm)",
                    "Mz (kNm)",
                ],
            );
            for (j, (id, m)) in a.members.iter().enumerate() {
                let member = a.member_id(*id);
                for (k, (xi, forces)) in m.at.iter().enumerate() {
                    let [n, qy, qz, mx, my, mz] = display::forces(forces);
                    let pos = match *xi {
                        0. => "i端".to_string(),
                        1. => "j端".to_string(),
                        _ => format!("ξ={}", display::position(*xi)),
                    };
                    let row = t.row(cells![id.0, pos, n, qy, qz, mx, my, mz]);
                    let label = format!("{} 部材 #{}", a.label, id.0);
                    if k == 0 {
                        row.at(&member, label, format!("/{i}/members/{j}"))
                            .link(&a.evidence_id);
                    } else {
                        row.at(
                            format!("{member}-{k}"),
                            format!("{label} ξ={}", display::position(*xi)),
                            format!("/{i}/members/{j}/1/at/{k}"),
                        )
                        .link(&member);
                    }
                }
            }
            a.faces(c, i);
        }
    }
}

fn face_values(v: &[f64; 6]) -> String {
    display::forces(v).join(" / ")
}

impl Analysis<'_> {
    fn pinned_columns(
        &self,
        c: &mut Chapter,
        model: &Model,
        reactions: &[(sepika_core::ids::NodeId, [f64; 6])],
    ) {
        use sepika_core::dof::Dof6Mask;
        use sepika_core::geom::{is_vertical_axis, vec3::local_frame_axes};
        let mut rows = Vec::new();
        for (id, response) in self.members {
            let Some(column) = model.element(*id) else {
                continue;
            };
            if !model
                .element_section(column)
                .is_some_and(|s| s.frame_use == Some(sepika_core::model::FrameSectionUse::Column))
                || column.end_offsets_mm != [[0.0; 3]; 2]
            {
                continue;
            }
            let [i, j] = column.nodes.as_slice() else {
                continue;
            };
            let (Some(i), Some(j)) = (model.node(*i), model.node(*j)) else {
                continue;
            };
            let (base, xi, sign) = if i.coord[2] < j.coord[2] {
                (i, 0.0, 1.0)
            } else {
                (j, 1.0, -1.0)
            };
            if base.restraint != Dof6Mask::PINNED
                || base.support_spring.is_some()
                || !is_vertical_axis(i.coord, j.coord)
            {
                continue;
            }
            let Some((_, r)) = reactions.iter().find(|(n, _)| *n == base.id) else {
                continue;
            };
            let Some((_, q)) = response.at.iter().find(|(x, _)| *x == xi) else {
                continue;
            };
            let Ok([_, y, z]) = local_frame_axes(i.coord, j.coord, column.local_axis.ref_vector)
            else {
                continue;
            };
            let shear = |k: usize| display::force(sign * (q[1] * y[k] + q[2] * z[k]));
            rows.push((
                base.id,
                *id,
                cells![
                    base.id.0,
                    id.0,
                    display::force(r[0]),
                    shear(0),
                    display::force(r[1]),
                    shear(1)
                ],
            ));
        }
        if !rows.is_empty() {
            c.list([
                "同じ荷重組合せで、節点全体の水平反力と上柱1本に伝わるせん断力を全体座標系で比較します。",
                "反力には壁などの負担も含まれます。",
                "梁降伏時の接合部せん断力からは控除しません。",
            ]);
            let t = c.table(
                "ピン支点の水平反力と上柱せん断力",
                &[
                    "節点",
                    "上柱",
                    "反力 X (kN)",
                    "上柱 X (kN)",
                    "反力 Y (kN)",
                    "上柱 Y (kN)",
                ],
            );
            for (node, member, cells) in rows {
                t.row(cells)
                    .link(self.reaction_id(node.index()))
                    .link(self.member_id(member));
            }
        }
    }

    fn list_tables(&self, c: &mut Chapter, model: &Model, dir: Option<SeismicDir>) {
        for (id, m) in self.members {
            let status = if m.at.is_empty() {
                "未算定"
            } else {
                "記録あり"
            };
            let d = c.listing(
                "C25",
                dir,
                format!("{}　部材 #{}", self.label, id.0),
                "部材応力表",
                status,
                "",
            );
            if !m.at.is_empty() {
                d.evidence_id = Some(self.member_id(*id));
            }
        }
        if matches!(self.key, ResultInputKey::Static(StaticCaseKey::Seismic(_))) {
            use sepika_core::model::{ElementKind, FrameSectionUse};
            let recorded: std::collections::HashSet<_> = self
                .wall_shares
                .iter()
                .filter_map(|w| w.result.as_ref().ok())
                .flat_map(|v| v.members.iter().map(|m| m.element))
                .collect();
            for e in &model.elements {
                if matches!(e.kind, ElementKind::Brace | ElementKind::Wall)
                    || (e.kind == ElementKind::Beam
                        && !matches!(
                            model.element_section(e).and_then(|s| s.frame_use),
                            Some(FrameSectionUse::Girder | FrameSectionUse::Beam)
                        ))
                {
                    if recorded.contains(&e.id) {
                        continue;
                    }
                    c.listing(
                        "C26",
                        dir,
                        format!("{}　部材 #{}", self.label, e.id.0),
                        "水平力分担",
                        "未算定",
                        "該当する切断面の記録なし。対象部材・風荷重との関係は要確認",
                    );
                }
            }
        }
    }
    fn faces(&self, c: &mut Chapter, i: usize) {
        if self.girder_faces.is_empty()
            && self.column_faces.is_empty()
            && self.panel_faces.is_empty()
        {
            return;
        }
        let t = c.table(
            "フェイス位置の解析断面力・局所 N / Qy / Qz / Mx / My / Mz (kN、kNm)",
            &["部材", "評価面", "i端から (mm)", "断面力・理由", "反対側"],
        );
        let mut add = |id: sepika_core::ids::ElemId,
                       kind: &str,
                       j: usize,
                       k: usize,
                       name: &str,
                       pos: Option<f64>,
                       force: String,
                       other: Option<String>| {
            let row = t.row(cells![
                id.0,
                name,
                value(pos.map(|v| display::fixed(v, 2))),
                force,
                value(other)
            ]);
            let path = if kind == "panel_faces" {
                format!("/{i}/{kind}/{j}")
            } else {
                format!("/{i}/{kind}/{j}/1/{k}")
            };
            row.at(
                format!("{}-{kind}-{j}-{k}", self.evidence_id),
                format!("部材 #{} {name}", id.0),
                path,
            )
            .link(&self.evidence_id);
        };
        for (j, (id, ends)) in self.girder_faces.iter().enumerate() {
            for (k, r) in ends.iter().enumerate() {
                let name = ["大梁 i端柱面", "大梁 j端柱面"][k];
                let f = r.as_ref().map_err(Clone::clone);
                add(
                    *id,
                    "girder_faces",
                    j,
                    k,
                    name,
                    f.as_ref().ok().map(|s| s.face.position_mm),
                    f.and_then(|s| s.forces.clone())
                        .as_ref()
                        .map(face_values)
                        .unwrap_or_else(Clone::clone),
                    r.as_ref()
                        .ok()
                        .and_then(|s| s.opposite.as_ref())
                        .map(|v| v.as_ref().map(face_values).unwrap_or_else(Clone::clone)),
                );
            }
        }
        for (j, (id, ends)) in self.column_faces.iter().enumerate() {
            for (k, r) in ends.iter().enumerate() {
                let Some(r) = r else { continue };
                let name = ["RC柱 i端大梁面", "RC柱 j端大梁面"][k];
                let render = |result: &Result<
                    sepika_solver::statics::linear::RcColumnSectionForces,
                    String,
                >| match result {
                    Ok(v) => v
                        .iter()
                        .enumerate()
                        .map(|(i, v)| {
                            v.as_ref()
                                .map(|n| display::component(i, *n))
                                .unwrap_or_else(Clone::clone)
                        })
                        .collect::<Vec<_>>()
                        .join(" / "),
                    Err(reason) => reason.clone(),
                };
                match r {
                    Ok(s) => add(
                        *id,
                        "column_faces",
                        j,
                        k,
                        name,
                        Some(s.face.position_mm),
                        render(&s.forces),
                        s.opposite.as_ref().map(render),
                    ),
                    Err(reason) => add(*id, "column_faces", j, k, name, None, reason.clone(), None),
                }
            }
        }
        for (j, s) in self.panel_faces.iter().enumerate() {
            let [left, right] = s
                .forces
                .each_ref()
                .map(|v| v.as_ref().map(face_values).unwrap_or_else(Clone::clone));
            add(
                s.element,
                "panel_faces",
                j,
                0,
                "S造仕口フランジ面 i側 / j側",
                Some(s.position_mm),
                left,
                Some(right),
            );
        }
    }
}
