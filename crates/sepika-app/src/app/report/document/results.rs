use super::*;
use sepika_design_jp::design_load::{LoadAction, LoadDuration};
use sepika_design_jp::SectionComparison;
use std::fmt::Write;

fn comparison(section: Option<&SectionCheck>) -> String {
    let Some(section) = section else {
        return "—".into();
    };
    match &section.comparison {
        SectionComparison::RcBeamBending {
            demand_nmm,
            allowable_nmm,
            reference_nmm,
            ..
        } => {
            let mut row = format!("M {} / Ma {} N·mm", demand_nmm, value(*allowable_nmm));
            if let Some(reference) = reference_nmm {
                write!(row, "（参考 {reference} N·mm）").unwrap();
            }
            row
        }
        SectionComparison::RcShear {
            demand_n,
            allowable_n,
            method,
            ..
        } => ["y", "z"]
            .iter()
            .enumerate()
            .map(|(i, axis)| {
                let method = method[i].map_or_else(String::new, |m| format!(" {m:?}"));
                format!(
                    "{axis}{method}　QD {} / Qa {} N",
                    value(demand_n[i]),
                    value(allowable_n[i])
                )
            })
            .collect::<Vec<_>>()
            .join("、"),
        SectionComparison::RcBond {
            demand_mpa,
            allowable_mpa,
            ..
        } => format!("τ {} / τa {} N/mm²", demand_mpa, value(*allowable_mpa)),
        SectionComparison::RcAxial { compression_n, allowable_n, factor } => {
            format!("圧縮 {compression_n} / {allowable_n} N、係数 {factor}")
        }
        SectionComparison::RcBiaxial {
            concrete_mpa, concrete_limit_mpa, steel_compression_mpa, steel_tension_mpa, steel_limit_mpa, ..
        } => format!(
            "コンクリート {concrete_mpa} / {concrete_limit_mpa}、鉄筋 圧縮 {steel_compression_mpa}・引張 {steel_tension_mpa} / {steel_limit_mpa} N/mm²"
        ),
        SectionComparison::RcMomentBounds { limits_nmm } => {
            format!("曲げ限界 {}、{} N·mm", limits_nmm[0], limits_nmm[1])
        }
        SectionComparison::SteelSlenderness { lambda, limit, lower_bound } => {
            let bound = if *lower_bound { "下限" } else { "上限" };
            format!("細長比 {lambda}、{bound} {limit}")
        }
        SectionComparison::SteelStress { demand_mpa, allowable_mpa } => {
            format!("{demand_mpa} / {allowable_mpa} N/mm²")
        }
        SectionComparison::SteelInteraction {
            axial_mpa, strong_mpa, weak_mpa, strong_limit_mpa, weak_limit_mpa, ..
        } => format!(
            "軸 {axial_mpa}、強軸 {strong_mpa} / {}、弱軸 {weak_mpa} / {weak_limit_mpa} N/mm²",
            value(*strong_limit_mpa)
        ),
        SectionComparison::SteelCombinedShear {
            normal_mpa, shear_mpa, normal_limit_mpa, shear_limit_mpa
        } => format!(
            "垂直 {normal_mpa} / {normal_limit_mpa}、せん断 {shear_mpa} / {shear_limit_mpa} N/mm²"
        ),
    }
}

fn criterion(ok: Option<bool>) -> &'static str {
    match ok {
        Some(true) => "基準内",
        Some(false) => "基準外",
        None => "判定なし",
    }
}
fn assessment(a: Option<sepika_design_jp::CheckAssessment>) -> &'static str {
    use sepika_design_jp::CheckAssessment::*;
    match a {
        None => "対象外",
        Some(Checked(_)) => "検定済み",
        Some(KnownNg(_)) => "未検定あり・既知の超過",
        Some(Unchecked) => "未検定",
        Some(Reference(_)) => "参考",
        Some(Recommendation) => "推奨",
    }
}

fn verdict(ok: Option<bool>) -> &'static str {
    match ok {
        Some(true) => "許容値以下",
        Some(false) => "超過",
        None => "判定なし",
    }
}

impl Report<'_> {
    pub(super) fn overview(&self, c: &mut Chapter) {
        c.note(format!(
            "計算書ID {}　改訂 {}　SEPIKA {}　プロジェクト {}　編集世代 {}",
            self.id,
            self.info.revision,
            env!("CARGO_PKG_VERSION"),
            self.input.project,
            self.input.generation
        ));
        c.note(format!(
            "照合用ルート X {} ／ Y {}。法令適用・設計者確認は未確認です。",
            self.options.route_x.label(),
            self.options.route_y.label()
        ));
        for (selected, label) in [
            (self.options.checks, "断面検定・床板等"),
            (self.options.drift, "層間変形角"),
            (self.options.metrics, "剛性率・偏心率等"),
            (self.options.holding, "保有水平耐力"),
        ] {
            if !selected {
                c.note(format!("抜粋対象外　{label}"));
            }
        }
        let t = c.table("工程別の記録", &["工程", "範囲", "状態", "診断件数"]);
        for s in &self.diagnostics {
            t.row(cells![
                s.stage.label(),
                s.label,
                s.status.label(),
                s.rows.len()
            ]);
        }
        let t = c.table("記録の不足と既知の超過・参考値", &["対象", "記録"]);
        for gap in &self.gaps {
            t.row(cells!["記録不足", gap]).flag(true);
        }
        for d in &self.drift {
            if d.reason.is_some() || d.ok == Some(false) || !d.separate_checks.is_empty() {
                t.row(cells![
                    format!("{} {:?}", d.story, d.direction),
                    format!(
                        "{} {} {}",
                        verdict(d.ok),
                        d.reason.as_deref().unwrap_or(""),
                        d.separate_checks.join("、")
                    )
                ])
                .link(&d.evidence_id)
                .flag(true);
            }
        }
        for l in &self.checks.loads {
            if let Some(reason) = &l.reason {
                t.row(cells![format!("検定 {}", l.name), reason])
                    .flag(l.status == "failed");
            }
        }
        for p in &self.checks.positions {
            if p.reason.is_some() || p.ok == Some(false) {
                t.row(cells![
                    position_label(p),
                    format!(
                        "{} {}　{}",
                        verdict(p.ok),
                        p.reason.unwrap_or(""),
                        p.evidence_id
                    )
                ])
                .link(&p.evidence_id)
                .flag(true);
            }
        }
        for a in &self.checks.additional {
            let r = a.record;
            if r.ok != Some(true) {
                t.row(cells![
                    r.label,
                    format!("{}　{}", assessment(r.assessment), criterion(r.ok))
                ])
                .link(&r.evidence_id)
                .flag(r.ok == Some(false));
            }
        }
        for r in &self.metrics.rows {
            let m = &r.metric;
            if m.rs_ok != Some(true) || m.re_ok != Some(true) {
                t.row(cells![
                    format!("{} {:?}", m.name, r.direction),
                    format!("Rs {}、Re {}", criterion(m.rs_ok), criterion(m.re_ok))
                ])
                .link(&r.evidence_id)
                .flag(true);
            }
        }
        for r in self.holding.iter().filter_map(|h| h.record) {
            if let Some(e) = &r.details.evaluation {
                for l in &e.layers {
                    if let Ok((_, v)) = &l.comparison {
                        if !v.ok {
                            t.row(cells![
                                format!("{:?}{} 層{}", r.direction, r.sign.label(), l.layer + 1),
                                format!("評価点で耐力不足　Qu {} N、Qun {} N", v.qu_n, v.qun_n)
                            ])
                            .link(&r.evidence_id)
                            .flag(true);
                        }
                    }
                }
            }
        }
        c.note(
            "第13章に各工程の状態と発生箇所を示します。記載がない場合も全体の適合を意味しません。",
        );
        let t = c.table(
            "実行記録と上流の応力源",
            &[
                "工程・荷重",
                "実行ID",
                "編集世代",
                "契約版",
                "ケース × 実効係数",
            ],
        );
        for (i, s) in self.sources.iter().enumerate() {
            let label = inputs::source_label(s);
            let terms = s
                .terms
                .iter()
                .map(|v| format!("{} × {}", inputs::case_label(&v.case), v.factor))
                .collect::<Vec<_>>()
                .join("、");
            let row = t.row(cells![label, s.id, s.input.generation, s.contract, terms]);
            row.at(format!("run-{}", s.id), label, format!("/{i}"))
                .link(format!("snapshot-{}", s.snapshot_id));
            for id in &s.upstream {
                row.source(Some(id));
            }
        }
    }

    pub(super) fn sections(&self, c: &mut Chapter) {
        let t = c.table(
            "検定時の荷重",
            &["荷重", "名称", "荷重状態", "記録", "理由"],
        );
        for l in &self.checks.loads {
            let state = l.state.map_or_else(
                || "未判定".into(),
                |s| {
                    let duration = match s.duration {
                        LoadDuration::Long => "長期",
                        LoadDuration::Short => "短期",
                    };
                    let action = match s.action {
                        LoadAction::Gravity => "常時",
                        LoadAction::Snow => "積雪",
                        LoadAction::Wind => "風",
                        LoadAction::Seismic => "地震",
                    };
                    format!("{duration}・{action}")
                },
            );
            let status = match l.status {
                "checked" => "実行済み",
                "excluded" => "対象外",
                _ => "失敗",
            };

            t.row(cells![
                inputs::load_label(&l.key),
                l.name,
                state,
                status,
                l.reason.as_deref().unwrap_or("")
            ])
            .source(l.source_id.as_ref())
            .flag(l.status == "failed");
        }
        if self.checks.positions.is_empty() {
            c.note("位置別の記録はありません。計算概要を参照してください。");
        }
        if !self.checks.reference_only.is_empty() {
            let t = c.table(
                "参考検定比（総合判定には使用しません）",
                &["荷重", "部材ID", "ξ", "項目", "参考値", "数値根拠"],
            );
            for (i, r) in self.checks.reference_only.iter().enumerate() {
                for (j, v) in r.check.components.iter().enumerate() {
                    t.row(cells![
                        inputs::load_label(&r.load),
                        r.member.0,
                        r.xi,
                        v.kind.label(),
                        v.ratio,
                        v.detail
                    ])
                    .at(
                        format!("reference-{i}-{j}"),
                        format!("部材 #{} 参考 {}", r.member.0, v.kind.label()),
                        format!("/reference_only/{i}/check/components/{j}"),
                    )
                    .source(self.load_source(&r.load));
                }
            }
        }
        c.note("位置別の検定比から検定項目の先頭に移動できます。支配の有無は各項目の「最大」欄で確認してください。");
        let t = c.table(
            "部材の位置別検定",
            &[
                "部材・位置・荷重",
                "断面ID",
                "検定比",
                "判定",
                "理由",
                "根拠ID",
            ],
        );
        let design = self.design_input_record();
        for (i, p) in self.checks.positions.iter().enumerate() {
            let label = position_label(p);
            let row = t.row(cells![
                label,
                value(p.section.map(|s| s.0)),
                value(p.ratio),
                verdict(p.ok),
                p.reason.unwrap_or(""),
                p.evidence_id
            ]);
            row.at(&p.evidence_id, label, format!("/positions/{i}"))
                .source(self.checks.source_id.as_ref())
                .source(self.load_source(&p.load))
                .flag(p.ok != Some(true) || p.reason.is_some());
            if let Some(a) = self.analysis.iter().find(|a| a.key == p.load) {
                if a.members
                    .iter()
                    .any(|(id, m)| *id == p.member && !m.at.is_empty())
                {
                    row.link(a.member_id(p.member));
                }
            }
            if let Some(first) = p.components.first() {
                row.jump(2, &first.evidence_id);
            }
            if let Some((key, model)) = design {
                if model.element(p.member).is_some() {
                    row.link(format!("member-{key}-{}", p.member.0));
                }
                if let Some(id) = p.section {
                    let target = format!("section-{key}-{}", id.0);
                    row.jump(1, &target).link(target);
                }
            }
        }
        for (i, p) in self.checks.positions.iter().enumerate() {
            let label = position_label(p);
            let t = c.table(
                format!("{label}　{}　{}", p.basis, p.detail),
                &[
                    "検定項目",
                    "検定比",
                    "判定",
                    "最大",
                    "比較値",
                    "根拠ID",
                    "数値根拠",
                ],
            );
            for (j, v) in p.components.iter().enumerate() {
                let mark = match (v.governing, p.envelope_incomplete) {
                    (true, true) => "算定済み最大・支配未確定",
                    (true, false) => "支配",
                    _ => "",
                };
                let mark = if let Some(peak) = p.duration_peak.filter(|peak| peak.component == j) {
                    format!("{mark}　{}", duration_peak_label(peak))
                } else {
                    mark.into()
                };
                let row = t.row(cells![
                    v.kind.label(),
                    value(v.ratio),
                    v.reason.unwrap_or(verdict(v.ok)),
                    mark,
                    comparison(v.section_check),
                    v.evidence_id,
                    v.detail
                ]);
                if v.section_check.is_some() {
                    row.jump(1, format!("forces-{}", v.evidence_id));
                } else {
                    row.jump(1, format!("method-{}", v.method_id));
                }
                row.at(
                    &v.evidence_id,
                    format!("{label} {}", v.kind.label()),
                    format!("/positions/{i}/components/{j}"),
                )
                .link(&p.evidence_id)
                .link(format!("method-{}", v.method_id))
                .source(self.load_source(&p.load))
                .flag(v.ok != Some(true));
            }
        }
        let t = c.table(
            "検定時の局所断面力",
            &[
                "部材・検定項目",
                "区分",
                "N (N)",
                "Qy (N)",
                "Qz (N)",
                "Mx (N·mm)",
                "My (N·mm)",
                "Mz (N·mm)",
            ],
        );
        for (i, p) in self.checks.positions.iter().enumerate() {
            for (j, v) in p.components.iter().enumerate() {
                if let Some(s) = v.section_check {
                    for (field, label, forces) in [
                        ("forces", "存在応力", Some(&s.forces)),
                        ("amplified_forces", "割増し後", s.amplified_forces.as_ref()),
                    ] {
                        let Some(f) = forces else { continue };
                        let mut cells = cells![
                            format!("{} {}", position_label(p), v.kind.label()),
                            format!("{label}　{:?}", s.side)
                        ];
                        cells.extend(f.iter().map(|x| value(*x)));
                        t.row(cells)
                            .at(
                                format!("{field}-{}", v.evidence_id),
                                format!("局所断面力 {label}"),
                                format!("/positions/{i}/components/{j}/section_check/{field}"),
                            )
                            .link(&v.evidence_id)
                            .source(self.load_source(&p.load));
                    }
                }
            }
        }
        let t = c.table(
            "接合部・耐力壁",
            &["荷重", "対象", "検定比", "判定", "根拠・理由", "根拠ID"],
        );
        for (i, item) in self.checks.additional.iter().enumerate() {
            let r = item.record;
            let detail = match item.outcome {
                sepika_design_jp::CheckOutcome::Skipped { reason } => reason.clone(),
                sepika_design_jp::CheckOutcome::Checked(v) => format!("{}　{}", v.basis, v.detail),
            };

            let load = r
                .load
                .as_ref()
                .map_or_else(|| "荷重指定なし".into(), inputs::load_label);
            t.row(cells![
                load,
                r.label,
                value(r.ratio),
                format!("{} {}", assessment(r.assessment), criterion(r.ok)),
                detail,
                r.evidence_id
            ])
            .at(&r.evidence_id, &r.label, format!("/additional/{i}"))
            .link(format!("method-{}", item.method_id))
            .source(self.checks.source_id.as_ref())
            .source(r.load.as_ref().and_then(|l| self.load_source(l)))
            .flag(r.ok == Some(false));
        }
    }

    fn load_source(&self, key: &ResultInputKey) -> Option<&String> {
        self.checks
            .loads
            .iter()
            .find(|l| &l.key == key)?
            .source_id
            .as_ref()
    }

    pub(super) fn floor(&self, c: &mut Chapter) {
        c.note("床板・小梁・間柱の記録。荷重と支持条件は個別に確認してください。");
        let t = c.table(
            "床板",
            &[
                "床板ID",
                "スパン (mm)",
                "設計曲げモーメント (N·mm/mm)",
                "必要鉄筋量 (mm²/m)",
            ],
        );
        for (id, s) in self.checks.slabs {
            t.row(cells![id.0, s.span, s.moment, s.as_req_per_m])
                .source(self.checks.source_id.as_ref());
        }
        let t = c.table(
            "二次部材",
            &[
                "対象",
                "スパン (mm)",
                "曲げ (N·mm)",
                "せん断 (N)",
                "曲げ検定比",
                "記録",
            ],
        );
        for (_, target, s) in self.checks.secondary_members {
            t.row(cells![
                format!("{target:?}"),
                s.span,
                s.m_max,
                s.q_max,
                s.bending_ratio,
                if s.unchecked { "未検定あり" } else { "" }
            ])
            .source(self.checks.source_id.as_ref())
            .flag(s.unchecked);
        }
    }

    pub(super) fn drifts(&self, c: &mut Chapter) {
        c.note("標準地震ケース。θ = δ / h。δ は上下SL節点の水平変位差の絶対値、h はFL間高さです。1/200 との比較は解析時の記録です。");
        let t = c.table(
            "層間変形角",
            &[
                "階",
                "方向",
                "範囲",
                "最大位置",
                "δ (mm)",
                "h (mm)",
                "θ",
                "限度",
                "判定",
                "理由・別途照査",
                "根拠ID",
            ],
        );
        for (i, d) in self.drift.iter().enumerate() {
            let scope = match d.above_ground {
                Some(true) => "地上",
                Some(false) => "地下・参考",
                None => "—",
            };
            t.row(cells![
                d.story,
                format!("{:?}", d.direction),
                scope,
                d.target_label.as_deref().unwrap_or("—"),
                value(d.displacement_mm),
                value(d.height_mm),
                value(d.angle),
                value(d.limit),
                verdict(d.ok),
                format!(
                    "{} {}",
                    d.reason.as_deref().unwrap_or(""),
                    d.separate_checks.join("、")
                ),
                d.evidence_id
            ])
            .at(
                &d.evidence_id,
                format!("層間変形角 {} {:?}", d.story, d.direction),
                format!("/{i}"),
            )
            .link(format!("method-{}", d.method_id))
            .source(d.source_id.as_ref())
            .flag(d.ok != Some(true));
        }
        if self.drift.is_empty() {
            c.note("上下階を特定できません。");
        }
    }

    pub(super) fn story_metrics(&self, c: &mut Chapter) {
        c.note("標準地震ケース。Rs・Re の判定は計算時の比較結果です。参考値は判定に使いません。");
        let t = c.table(
            "層指標",
            &[
                "階",
                "方向",
                "範囲",
                "Rs",
                "Rsの比較",
                "Re",
                "Reの比較",
                "参考Re",
                "Fes",
                "根拠ID",
            ],
        );
        let number = |v: &Result<f64, String>| match v {
            Ok(x) => x.to_string(),
            Err(e) => e.clone(),
        };
        for (i, r) in self.metrics.rows.iter().enumerate() {
            let m = &r.metric;
            let row = t.row(cells![
                m.name,
                format!("{:?}", r.direction),
                if m.above_ground {
                    "地上"
                } else {
                    "地下・参考"
                },
                number(&m.rs),
                criterion(m.rs_ok),
                number(&m.re),
                criterion(m.re_ok),
                value(m.re_reference),
                number(&m.fes),
                r.evidence_id
            ]);
            row.at(
                &r.evidence_id,
                format!("層指標 {} {:?}", m.name, r.direction),
                format!("/rows/{i}"),
            )
            .link(format!("method-{}", self.metrics.method_id))
            .flag(m.rs_ok != Some(true) || m.re_ok != Some(true));
            for id in &self.metrics.sources {
                row.source(Some(id));
            }
        }
    }

    pub(super) fn capacity(&self, c: &mut Chapter) {
        c.note("層番号は下から1始まり（JSONの layer は0始まり）。評価点の比較結果と設計採用を分けて示します。");
        let mut number = 0;
        for (i, h) in self.holding.iter().enumerate() {
            let label = format!("{:?}方向 {}", h.direction, h.sign.label());
            if h.record
                .and_then(|r| r.details.evaluation.as_ref())
                .is_none()
            {
                for (id, element) in [
                    ("U07", "上層外力分布"),
                    ("U10", "Ds判定用の部材応力図・ヒンジ図"),
                    ("U12", "保有耐力比較用の部材応力図・ヒンジ図"),
                    ("U13", "層せん断力－層間変形角"),
                ] {
                    c.listing(
                        id,
                        Some(h.direction),
                        &label,
                        element,
                        "図面未作成",
                        h.missing.as_deref().unwrap_or("評価点の記録なし"),
                    );
                }
            }
            let Some(r) = h.record else {
                c.note(format!(
                    "{label}　{}",
                    h.missing.as_deref().unwrap_or("記録なし")
                ));
                continue;
            };
            let t = c.table(&label, &["記録", "根拠ID"]);
            let status = r.reason.as_ref().map_or_else(
                || "採用".to_owned(),
                |reason| format!("採用保留・算定不能　{reason}"),
            );
            let row = t.row(cells![status, r.evidence_id]);
            row.at(
                &r.evidence_id,
                format!("保有水平耐力 {label}"),
                format!("/{i}/record"),
            )
            .link(format!("method-{}", h.method_id))
            .flag(r.reason.is_some());
            for id in &r.sources {
                row.source(Some(id));
            }
            if let Some(e) = &r.details.evaluation {
                let t = c.table(
                    "評価点",
                    &[
                        "目的",
                        "実行ID",
                        "ステップ",
                        "選定理由",
                        "部材応答",
                        "ヒンジ事象",
                    ],
                );
                for (field, name, p) in [
                    ("ds", "Ds判定用", &e.ds),
                    ("capacity", "保有耐力比較用", &e.capacity),
                ] {
                    t.row(cells![
                        name,
                        p.run_id,
                        format!("step {}", p.step),
                        p.selection_reason,
                        p.members.len(),
                        p.hinges.len()
                    ])
                    .at(
                        format!("{field}-{}", r.evidence_id),
                        format!("{label} {name}"),
                        format!("/{i}/record/details/evaluation/{field}"),
                    )
                    .link(&r.evidence_id);
                }
                for (field, name, p) in [
                    ("ds", "Ds判定用", &e.ds),
                    ("capacity", "保有耐力比較用", &e.capacity),
                ] {
                    let id = format!("{field}-{}", r.evidence_id);
                    let path = format!("/{i}/record/details/evaluation/{field}");
                    let t = c.table(
                        format!("{label}　{name} step {}　切断面より上の外力", p.step),
                        &["層", "上層外力 (N)", "基準外力 (N)", "未算定理由"],
                    );
                    for (j, force) in p.forces.iter().enumerate() {
                        let row = match force {
                            Ok(v) => t.row(cells![v.layer + 1, v.external_n, v.reference_n, "—"]),
                            Err(reason) => t.row(cells!["—", "—", "—", reason]).flag(true),
                        };
                        row.at(
                            format!("{id}-external-{j}"),
                            format!("{label} {name} 外力 {}", j + 1),
                            format!("{path}/forces/{j}"),
                        )
                        .link(&id);
                    }
                    let t = c.table(
                        format!(
                            "{label}　{name} step {}　部材応答（Q・M は両端の最大絶対値）",
                            p.step
                        ),
                        &[
                            "部材",
                            "N 圧縮正 (N)",
                            "Qy (N)",
                            "Qz (N)",
                            "My (N·mm)",
                            "Mz (N·mm)",
                        ],
                    );
                    for (j, m) in p.members.iter().enumerate() {
                        t.row(cells![
                            m.elem.0,
                            m.axial,
                            m.shear_strong,
                            m.shear_weak,
                            m.m_weak,
                            m.m_strong
                        ])
                        .at(
                            format!("{id}-member-{j}"),
                            format!("{label} {name} 部材 #{}", m.elem.0),
                            format!("{path}/members/{j}"),
                        )
                        .link(&id);
                    }
                    if !p.hinges.is_empty() {
                        let t = c.table(
                            format!("{label}　{name} step {}　ヒンジ事象", p.step),
                            &["部材", "位置 ξ", "レベル", "塑性率"],
                        );
                        for (j, h) in p.hinges.iter().enumerate() {
                            t.row(cells![
                                h.elem.0,
                                h.pos,
                                format!("{:?}", h.level),
                                h.ductility
                            ])
                            .at(
                                format!("{id}-hinge-{j}"),
                                format!("{label} {name} ヒンジ #{}", h.elem.0),
                                format!("{path}/hinges/{j}"),
                            )
                            .link(&id);
                        }
                    }
                }
                c.note(format!("Ds判定用の崩壊形　{:?}", e.ds_mechanism));
                let t = c.table(
                    "層別の比較",
                    &[
                        "層",
                        "種別",
                        "Ds",
                        "Rs / Re",
                        "Fes",
                        "Qu (N)",
                        "Qud (N)",
                        "Qun (N)",
                        "評価点の比較",
                    ],
                );
                for (j, l) in e.layers.iter().enumerate() {
                    let row = match &l.comparison {
                        Ok((rank, v)) => t
                            .row(cells![
                                l.layer + 1,
                                format!("{rank:?}"),
                                v.ds,
                                format!("{} / {}", v.shape.ratios()[0], v.shape.ratios()[1]),
                                v.shape.fes(),
                                v.qu_n,
                                v.qud_n,
                                v.qun_n,
                                if v.ok {
                                    "必要耐力以上"
                                } else {
                                    "耐力不足"
                                }
                            ])
                            .flag(!v.ok),
                        Err(reason) => t
                            .row(cells![
                                l.layer + 1,
                                "—",
                                "—",
                                "—",
                                "—",
                                "—",
                                "—",
                                "—",
                                reason
                            ])
                            .flag(true),
                    };
                    row.at(
                        format!("comparison-{}-{j}", r.evidence_id),
                        format!("{label} 層{}", l.layer + 1),
                        format!("/{i}/record/details/evaluation/layers/{j}"),
                    )
                    .link(&r.evidence_id);
                }
                if let Some(history) = &e.history {
                    for (run, series) in history.series.iter().enumerate() {
                        let t = c.table(
                            format!("確定応答　{label}　実行 {}", series.run_id),
                            &[
                                "ステップ",
                                "屋上変位 (mm)",
                                "ベースシア (N)",
                                "下層からの層間変形角 (rad) ／ 層せん断力 (N)",
                            ],
                        );
                        for (k, p) in series.steps.iter().enumerate() {
                            let stories = p
                                .stories
                                .iter()
                                .map(|s| format!("{} ／ {}", value(s.angle_rad), value(s.shear_n)))
                                .collect::<Vec<_>>()
                                .join("、");
                            let row = t.row(cells![p.step, p.roof_mm, p.base_n, stories]);
                            row.at(
                                format!("trace-{}-{run}-{k}", r.evidence_id),
                                format!("{label} 実行 {} step {}", series.run_id, p.step),
                                format!(
                                    "/{i}/record/details/evaluation/history/series/{run}/steps/{k}"
                                ),
                            )
                            .link(&r.evidence_id);
                            for (field, point) in [("ds", &e.ds), ("capacity", &e.capacity)] {
                                if point.run_id == series.run_id && point.step == p.step {
                                    row.link(format!("{field}-{}", r.evidence_id));
                                }
                            }
                        }
                    }
                } else {
                    c.note("応答履歴と評価時の部材座標が未記録です。");
                }
                r.holding_drawings(c, e, &mut number);
            }
            for note in &r.notes {
                c.note(note);
            }
        }
    }
}

fn position_label(p: &Position<'_>) -> String {
    format!(
        "部材 #{} ξ={} {}",
        p.member.0,
        p.xi,
        inputs::load_label(&p.load)
    )
}
