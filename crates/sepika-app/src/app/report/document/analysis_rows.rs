use super::*;
use crate::app::report::analysis::Analysis;

impl Report<'_> {
    pub(super) fn static_chapter(&self, c: &mut Chapter) {
        c.note("線形静的解析の存在応力です。検定時の設計応力や割増しは第7章で確認してください。部材局所軸の軸力は引張正、材軸比 ξ は i 端から j 端へ向かいます。");
        c.note("支点反力は支持ばねを含み、構造物に作用する向きを全体軸で表示します。合計は全支点の並進3成分です。変位は全体座標系です。");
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
                    "生成時の荷重に対応する解析記録なし。適用は要確認",
                );
            }
        }
        let t = c.table(
            "解析時の荷重状態",
            &[
                "荷重・実効係数",
                "実行ID",
                "入力版",
                "全支点の合計 Fx / Fy / Fz (N)",
                "記録の不足",
            ],
        );
        for (i, a) in self.analysis.iter().enumerate() {
            let sum = a
                .reactions
                .as_ref()
                .map(|r| format!("{} / {} / {}", r.total_n[0], r.total_n[1], r.total_n[2]));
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
        let mut number = 0;
        for (i, a) in self.analysis.iter().enumerate() {
            let model = &self.inputs[&a.snapshot_id].model;
            c.note(format!(
                "{}　入力版 {}",
                a.label,
                inputs::short(&a.snapshot_id)
            ));
            let direction = self.load_direction(&a.key);
            a.list_tables(c, model, direction);
            if !a.wall_shares.is_empty() {
                c.note("耐力壁側は加力方向の耐力壁と端部柱を含みます。分担率は符号付きの切断面水平力を Ai 層せん断力で除した計算時の値です。暴風時の検討要否は別途確認してください。");
                let t = c.table(
                    "層別の耐力壁負担割合",
                    &[
                        "層",
                        "下端SL (mm)",
                        "層せん断力 (N)",
                        "耐力壁側 (N)",
                        "負担割合",
                        "未算定理由",
                    ],
                );
                for (j, w) in a.wall_shares.iter().enumerate() {
                    let v = w.result.as_ref().ok();
                    t.row(cells![
                        w.layer_name,
                        w.bottom_sl_mm,
                        value(v.map(|s| s.total_n)),
                        value(v.map(|s| s.wall_n)),
                        value(v.map(|s| s.ratio)),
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
                            "水平力 (N)",
                            "Ai 層せん断力 (N)",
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
                            m.shear_n,
                            share.total_n,
                            m.ratio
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
                        "節点",
                        "Fx (N)",
                        "Fy (N)",
                        "Fz (N)",
                        "Mx (N·mm)",
                        "My (N·mm)",
                        "Mz (N·mm)",
                    ],
                );
                for (j, (node, [x, y, z, mx, my, mz])) in reactions.nodes.iter().enumerate() {
                    t.row(cells![node.0, x, y, z, mx, my, mz])
                        .at(
                            a.reaction_id(node.index()),
                            format!("{} 支点 #{}", a.label, node.0),
                            format!("/{i}/reactions/nodes/{j}"),
                        )
                        .link(&a.evidence_id)
                        .link(a.displacement_id(node.index()));
                }
            }
            let t = c.table(
                "節点変位・全体座標系",
                &[
                    "節点", "X (mm)", "Y (mm)", "Z (mm)", "Rx (rad)", "Ry (rad)", "Rz (rad)",
                ],
            );
            for (j, [x, y, z, mx, my, mz]) in a.displacements.iter().enumerate() {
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
                    "部材",
                    "位置",
                    "N (N)",
                    "Qy (N)",
                    "Qz (N)",
                    "Mx (N·mm)",
                    "My (N·mm)",
                    "Mz (N·mm)",
                ],
            );
            for (j, (id, m)) in a.members.iter().enumerate() {
                let member = a.member_id(*id);
                for (k, (xi, [n, qy, qz, mx, my, mz])) in m.at.iter().enumerate() {
                    let pos = match *xi {
                        0. => "i端".to_string(),
                        1. => "j端".to_string(),
                        _ => format!("ξ={xi}"),
                    };
                    let row = t.row(cells![id.0, pos, n, qy, qz, mx, my, mz]);
                    let label = format!("{} 部材 #{}", a.label, id.0);
                    if k == 0 {
                        row.at(&member, label, format!("/{i}/members/{j}"))
                            .link(&a.evidence_id);
                    } else {
                        row.at(
                            format!("{member}-{k}"),
                            format!("{label} ξ={xi}"),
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
    v.iter()
        .map(ToString::to_string)
        .collect::<Vec<_>>()
        .join(" / ")
}

impl Analysis<'_> {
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
            "フェイス位置の解析断面力・局所 N / Qy / Qz / Mx / My / Mz (N、N·mm)",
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
            let row = t.row(cells![id.0, name, value(pos), force, value(other)]);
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
                        .map(|v| {
                            v.as_ref()
                                .map(ToString::to_string)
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
