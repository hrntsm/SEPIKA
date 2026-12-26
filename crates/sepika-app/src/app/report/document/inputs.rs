use super::*;

impl Report<'_> {
    pub(in crate::app::report) fn design_input_record(&self) -> Option<(&str, &Model)> {
        let run = self.checks.source_id.as_ref()?;
        let key = &self.sources.iter().find(|s| &s.id == run)?.snapshot_id;
        Some((key, &self.inputs.get(key)?.model))
    }

    pub(super) fn inputs(&self, materials: &mut Chapter, structure: &mut Chapter) {
        materials.note("生成時と検定時の材料は入力版別に掲載します。検定結果への逆引きには検定時の断面を使用してください。");
        structure
            .note("全体座標系。拘束条件・部材端・配筋の詳細は各入力版のJSONを参照してください。");
        let t = structure.table("計算時入力", &["入力版", "区分", "設定の参照先"]);
        for (id, input) in &self.inputs {
            let kind = match input.settings {
                CalculationSettings::Analysis { .. } => "解析",
                CalculationSettings::Design(_) => "検定",
            };
            let ptr = format!("/calculation_inputs/{id}");
            t.row(cells![id, kind, format!("{ptr}/settings")]).at(
                format!("snapshot-{id}"),
                format!("{kind}入力 {}", short(id)),
                ptr,
            );
        }
        let t = structure.table(
            "階（生成時）",
            &["階ID", "階名", "FL (mm)", "SL−FL (mm)", "地震用重量 (N)"],
        );
        for s in &self.model.stories {
            t.row(cells![
                s.id.0,
                s.name,
                value(s.elevation),
                value(s.sl_offset_mm),
                value(s.seismic_weight)
            ]);
        }
        let t = structure.table(
            "節点（生成時）",
            &["節点ID", "X (mm)", "Y (mm)", "Z (mm)", "階ID"],
        );
        for n in &self.model.nodes {
            let [x, y, z] = n.coord;
            t.row(cells![n.id.0, x, y, z, value(n.story.map(|s| s.0))]);
        }
        for (key, model) in
            std::iter::once(("current", self.model)).chain(self.design_input_record())
        {
            let (scope, ptr) = if key == "current" {
                ("生成時".to_owned(), "/current".to_owned())
            } else {
                (
                    format!("検定時 {}", short(key)),
                    format!("/calculation_inputs/{key}/model"),
                )
            };
            let t = materials.table(
                &scope,
                &[
                    "ID",
                    "名称",
                    "区分",
                    "E (N/mm²)",
                    "ν",
                    "Fc (N/mm²)",
                    "fy (N/mm²)",
                ],
            );
            for (i, m) in model.materials.iter().enumerate() {
                t.row(cells![
                    m.id.0,
                    m.name,
                    m.category.label(),
                    m.young,
                    m.poisson,
                    value(m.fc),
                    value(m.fy)
                ])
                .at(
                    format!("material-{key}-{}", m.id.0),
                    format!("{scope} 材料 #{} {}", m.id.0, m.name),
                    format!("{ptr}/materials/{i}"),
                );
            }
            let t = structure.table(
                format!("部材（{scope}）"),
                &["部材ID", "種類", "節点ID", "断面ID"],
            );
            for (i, e) in model.elements.iter().enumerate() {
                let row = t.row(cells![
                    e.id.0,
                    match e.kind {
                        sepika_core::model::ElementKind::Beam => "柱・梁",
                        sepika_core::model::ElementKind::Wall => "壁",
                        sepika_core::model::ElementKind::Brace => "ブレース",
                        sepika_core::model::ElementKind::PanelZone => "仕口パネル",
                        sepika_core::model::ElementKind::NodalSpring => "節点バネ",
                        sepika_core::model::ElementKind::Damper => "制振ダンパー",
                    },
                    format!("{:?}", e.nodes.iter().map(|n| n.0).collect::<Vec<_>>()),
                    value(e.section.map(|s| s.0))
                ]);
                row.at(
                    format!("member-{key}-{}", e.id.0),
                    format!("{scope} 部材 #{}", e.id.0),
                    format!("{ptr}/members/{i}"),
                );
                if let Some(s) = model.element_section(e) {
                    let id = format!("section-{key}-{}", s.id.0);
                    row.jump(3, &id).link(id);
                }
            }
            let t = structure.table(
                format!("断面・配筋（{scope}）"),
                &[
                    "断面ID",
                    "符号",
                    "幅 (mm)",
                    "せい (mm)",
                    "主材料ID",
                    "主筋材料ID",
                    "補強筋材料ID",
                    "断面寸法 (mm)",
                ],
            );
            let ids: std::collections::HashSet<_> = model.materials.iter().map(|m| m.id).collect();
            for (i, s) in model.sections.iter().enumerate() {
                let shape = s
                    .shape
                    .as_ref()
                    .map_or_else(|| "—".to_owned(), |v| v.dimension_label());
                let row = t.row(cells![
                    s.id.0,
                    s.name,
                    s.width,
                    s.depth,
                    value(s.material.map(|m| m.0)),
                    value(s.rebar_material.map(|m| m.0)),
                    value(s.shear_rebar_material.map(|m| m.0)),
                    shape
                ]);
                row.at(
                    format!("section-{key}-{}", s.id.0),
                    format!("{scope} 断面 #{} {}", s.id.0, s.name),
                    format!("{ptr}/sections/{i}"),
                );
                for (column, id) in [
                    (4, s.material),
                    (5, s.rebar_material),
                    (6, s.shear_rebar_material),
                ] {
                    let Some(id) = id else { continue };
                    let target = format!("material-{key}-{}", id.0);
                    if ids.contains(&id) {
                        row.jump(column, &target);
                        if !row.links.contains(&target) {
                            row.link(target);
                        }
                    }
                }
                if key != "current" {
                    row.link(format!("snapshot-{key}"));
                }
            }
        }
    }

    pub(super) fn loads(&self, c: &mut Chapter) {
        c.note("生成時の入力係数と計算時の実効係数を分けて示します。節点・部材荷重の明細はJSONを参照してください。");
        let t = c.table(
            "荷重ケース（生成時）",
            &["ケースID", "名称", "種類", "節点荷重数", "部材荷重数"],
        );
        for l in &self.model.load_cases {
            t.row(cells![
                l.id.0,
                l.name,
                format!("{:?}", l.kind),
                l.nodal.len(),
                l.member.len()
            ]);
        }
        let t = c.table(
            "荷重組合せ（生成時）",
            &["組合せID", "名称", "ケースID × 入力係数", "用途"],
        );
        for l in &self.model.combinations {
            let terms = l
                .terms
                .iter()
                .map(|(id, k)| format!("{} × {k}", id.0))
                .collect::<Vec<_>>()
                .join("、");
            t.row(cells![
                l.id.0,
                l.name,
                terms,
                if l.display_only {
                    "表示専用"
                } else {
                    "検定対象"
                }
            ]);
        }
        let t = c.table(
            "計算時の組合せ",
            &["組合せ", "ケース × 実効係数", "応力源の実行ID"],
        );
        for s in &self.sources {
            for term in &s.terms {
                t.row(cells![
                    source_label(s),
                    format!("{} × {}", case_label(&term.case), term.factor),
                    term.source_id
                ])
                .source(Some(&s.id))
                .source(Some(&term.source_id));
            }
        }
    }

    pub(super) fn diagnoses(&self, c: &mut Chapter) {
        for (label, sections) in [
            ("現在の記録", self.diagnostics.as_slice()),
            ("プロジェクト保存時の記録（履歴）", self.saved_diagnostics),
        ] {
            c.note(label);
            if sections.is_empty() {
                c.note("記録なし");
            }
            for s in sections {
                let t = c.table(
                    format!("{} {}　{}", s.stage.label(), s.label, s.status.label()),
                    &[
                        "程度",
                        "コード",
                        "対象",
                        "位置",
                        "内容",
                        "件数",
                        "step",
                        "最大比",
                    ],
                );
                for g in &s.rows {
                    let d = &g.diagnostic;
                    t.row(cells![
                        g.level(),
                        d.code,
                        g.target_label(),
                        d.position.as_deref().unwrap_or(""),
                        d.message,
                        g.occurrences,
                        g.step_list(),
                        value(g.peak_ratio)
                    ]);
                }
            }
        }
    }
}

pub(super) fn short(id: &str) -> &str {
    id.get(..10).unwrap_or(id)
}

pub(super) fn source_label(s: &Source) -> String {
    format!(
        "{} {} ({})",
        load_label(&s.kind),
        s.name.as_deref().unwrap_or(""),
        short(&s.id)
    )
}

pub(super) fn case_label(case: &StaticCaseKey) -> String {
    match case {
        StaticCaseKey::Seismic(dir) => format!("地震 {dir:?}"),
        StaticCaseKey::User(id) => format!("ケース #{}", id.0),
    }
}

pub(in crate::app::report) fn load_label(key: &ResultInputKey) -> String {
    match key {
        ResultInputKey::Static(case) => case_label(case),
        ResultInputKey::Combo(id) => format!("組合せ #{}", id.0),
        ResultInputKey::Pushover(dir) => format!("静的増分解析 {dir:?}"),
        ResultInputKey::Design => "検定".into(),
        ResultInputKey::Modal => "固有値解析".into(),
        ResultInputKey::TimeHistory(id) => format!("時刻歴応答解析 #{}", id.0),
        ResultInputKey::LumpedTimeHistory(id) => format!("質点系時刻歴応答解析 #{}", id.0),
    }
}
