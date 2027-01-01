use super::*;
use sepika_design_jp::design_load::{LoadAction, LoadDuration};
use sepika_design_jp::SectionComparison;
use std::fmt::Write;

pub(in crate::app::report) fn comparison(section: Option<&SectionCheck>) -> String {
    let Some(section) = section else {
        return "—".into();
    };
    match &section.comparison {
        SectionComparison::RcBeamBending {
            demand_nmm,
            allowable_nmm,
            reference_nmm,
            lever_arm
        } => {
            let mut row = format!(
                "M {} / Ma {} kNm",
                display::moment(*demand_nmm),
                value(allowable_nmm.map(display::moment)),
            );
            if let Some(used) = lever_arm {
                row.push_str(if *used {
                    "（応力中心距離による算定）"
                } else {
                    "（応力中心距離による略算なし）"
                });
            }
            if let Some(reference) = reference_nmm {
                write!(row, "（参考 {} kNm）", display::moment(*reference)).unwrap();
            }
            row
        }
        SectionComparison::RcShear {
            demand_n,
            allowable_n,
            method,
            gravity_n
        } => ["y", "z"]
            .iter()
            .enumerate()
            .map(|(i, axis)| {
                let method = method[i].map_or_else(String::new, |m| format!(" {m:?}"));
                format!(
                    "{axis}{method}　鉛直荷重時 {} kN、QD {} / Qa {} kN",
                    value(gravity_n[i].map(display::force)),
                    value(demand_n[i].map(display::force)),
                    value(allowable_n[i].map(display::force))
                )
            })
            .collect::<Vec<_>>()
            .join("、"),
        SectionComparison::RcBond {
            demand_mpa,
            allowable_mpa,
            long_term,
        } => format!(
            "{} τ {demand_mpa:.3} / τa {} N/mm²",
            if *long_term { "長期" } else { "短期" },
            value(allowable_mpa.map(|x| display::fixed(x, 3)))
        ),
        SectionComparison::RcAxial { compression_n, allowable_n, factor } => {
            format!(
                "圧縮 {} / {} kN、係数 {factor}",
                display::force(*compression_n),
                display::force(*allowable_n)
            )
        }
        SectionComparison::RcBiaxial {
            concrete_mpa, concrete_limit_mpa, steel_compression_mpa, steel_tension_mpa, steel_limit_mpa, wall_ratio, factor
        } => format!(
            "コンクリート {concrete_mpa:.3} / {concrete_limit_mpa:.3}、鉄筋 圧縮 {steel_compression_mpa:.3}・引張 {steel_tension_mpa:.3} / {steel_limit_mpa:.3} N/mm²、壁の検定比 {wall_ratio:.3}、係数 {factor}"
        ),
        SectionComparison::RcMomentBounds { limits_nmm } => {
            format!(
                "曲げ限界 {}、{} kNm",
                display::moment(limits_nmm[0]),
                display::moment(limits_nmm[1])
            )
        }
        SectionComparison::SteelSlenderness { lambda, limit, lower_bound } => {
            let bound = if *lower_bound { "下限" } else { "上限" };
            format!("細長比 {lambda:.3}、{bound} {limit}")
        }
        SectionComparison::SteelStress { demand_mpa, allowable_mpa } => {
            format!("{demand_mpa:.3} / {allowable_mpa:.3} N/mm²")
        }
        SectionComparison::SteelInteraction {
            axial_mpa, strong_mpa, weak_mpa, strong_limit_mpa, weak_limit_mpa, compression_limit_mpa, tension_limit_mpa, effective_edges_mpa
        } => format!(
            "軸 {axial_mpa:.3} / 圧縮 {}・引張 {tension_limit_mpa:.3}、強軸 {strong_mpa:.3} / {}、弱軸 {weak_mpa:.3} / {weak_limit_mpa:.3} N/mm²。有効断面の縁応力度 {} N/mm²",
            value(compression_limit_mpa.map(|x| display::fixed(x, 3))),
            value(strong_limit_mpa.map(|x| display::fixed(x, 3))),
            value(effective_edges_mpa.map(|[a, b]| format!("{a:.3} / {b:.3}")))
        ),
        SectionComparison::SteelCombinedShear {
            normal_mpa, shear_mpa, normal_limit_mpa, shear_limit_mpa
        } => format!(
            "垂直 {normal_mpa:.3} / {normal_limit_mpa:.3}、せん断 {shear_mpa:.3} / {shear_limit_mpa:.3} N/mm²"
        ),
    }
}

fn shape_factors(factors: Option<[f64; 2]>, fes: impl std::fmt::Display) -> String {
    match factors {
        Some([fs, fe]) => format!("{fs} / {fe} / {fes}"),
        None => format!("— / — / {fes}"),
    }
}

fn criterion(ok: Option<bool>) -> &'static str {
    match ok {
        Some(true) => "基準内",
        Some(false) => "基準外",
        None => "判定なし",
    }
}
pub(in crate::app::report) fn assessment(
    a: Option<sepika_design_jp::CheckAssessment>,
) -> &'static str {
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
    fn eccentricity_warning(&self, c: &mut Chapter) {
        if let Some(warning) = crate::summary::eccentricity_warning(
            self.metrics
                .rows
                .iter()
                .map(|r| (r.metric.name.as_str(), r.metric.rigidity_cases.as_ref())),
        ) {
            c.list(warning.split_inclusive('。'));
        }
    }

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
        let grouped = notices::Grouped::new(&self.checks);
        let t = c.table("工程別の記録", &["工程", "範囲", "状態", "個別診断件数"]);
        for s in &self.diagnostics {
            t.row(cells![
                s.stage.label(),
                s.label,
                s.status.label(),
                grouped.individual(s).count()
            ]);
        }
        if self
            .checks
            .additional
            .iter()
            .any(Additional::is_static_ultimate_notice)
            || self.diagnostics.iter().any(has_static_ultimate_notice)
        {
            let mut runs = self
                .diagnostics
                .iter()
                .filter(|s| s.stage == diagnostics::Stage::Pushover)
                .peekable();
            let status = if runs.peek().is_some() && runs.all(|s| s.status == Status::NotRun) {
                "増分解析が未実行のため未算定です"
            } else {
                "静的検定の対象外です"
            };
            c.list([format!("RC柱梁接合部の終局検定は{status}。Ds算定時の保証設計は保有水平耐力の検討で確認してください。")]);
        } else if self
            .saved_diagnostics
            .iter()
            .any(has_static_ultimate_notice)
        {
            c.list(["保存時の静的検定ではRC柱梁接合部の終局検定は対象外です。"]);
        }
        grouped.routes(c);
        let t = c.table("記録の不足と既知の超過・参考値", &["対象", "記録"]);
        t.kind = TableKind::Findings;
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
                    p.reason.map_or_else(
                        || verdict(p.ok).to_owned(),
                        |reason| format!("{}\n{reason}", verdict(p.ok))
                    )
                ])
                .link(&p.evidence_id)
                .flag(true);
            }
        }
        for (_, a) in self.checks.individual_additional() {
            let r = a.record;
            if r.ok != Some(true) && !grouped.shows_plane(a) {
                let status = format!("{}　{}", assessment(r.assessment), criterion(r.ok));
                let (target, mut record) = match &r.target {
                    crate::app::references::DesignCheckKey::Joint(node, _) => {
                        let load = r.load.as_ref().map_or_else(String::new, inputs::load_label);
                        (
                            format!("節点 #{} {load}", node.0),
                            format!("{}　{status}", r.label),
                        )
                    }
                    _ => (r.label.clone(), status),
                };
                if let sepika_design_jp::CheckOutcome::Skipped { reason } = a.outcome {
                    write!(record, "\n{reason}").unwrap();
                }
                if let Some(ratio) = r.ratio {
                    write!(record, "\n検定比 {}", display::ratio(ratio)).unwrap();
                }
                t.row(cells![target, record])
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
                                format!(
                                    "評価点で耐力不足　Qu {} kN、Qun {} kN",
                                    display::force(v.qu_n),
                                    display::force(v.qun_n)
                                )
                            ])
                            .link(&r.evidence_id)
                            .flag(true);
                        }
                    }
                }
            }
        }
        grouped.joints(c);
        self.eccentricity_warning(c);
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
        for (i, load) in self.checks.loads.iter().enumerate() {
            if load.column_beam_ratios.is_empty() {
                continue;
            }
            let t = c.table(
                format!("冷間成形角形鋼管の柱梁耐力比・階別検定　{}", load.name),
                &crate::check_view::COLUMN_BEAM_HEADINGS,
            );
            for (j, row) in load.column_beam_ratios.iter().enumerate() {
                let mut cells = crate::check_view::column_beam_cells(row);
                if notices::missing_route(row) {
                    cells[8] = "概要参照".into();
                    if row.result.is_ok() {
                        cells[11].clone_from(&row.detail);
                    }
                }
                t.row(cells.into())
                    .at(
                        format!("column-beam-{i}-{j}"),
                        &load.name,
                        format!("/loads/{i}/column_beam_ratios/{j}"),
                    )
                    .source(self.checks.source_id.as_ref())
                    .source(load.source_id.as_ref());
            }
        }
        for (i, l) in self.checks.loads.iter().enumerate() {
            let Some(dir) = self.load_direction(&l.key) else {
                continue;
            };
            for (j, s) in l.route_two_stories.iter().enumerate() {
                let key = format!("route-two-{i}-{j}");
                let label = format!("{}　階 #{}", inputs::load_label(&l.key), s.top.0);
                c.table(
                    "S造ルート2・地震時の割増し",
                    &["荷重・上階", "全体 kN", "筋かい kN", "割増率"],
                )
                .row(cells![
                    label,
                    display::force(s.total_n),
                    display::force(s.brace_n),
                    s.factor
                ])
                .at(&key, &label, format!("/loads/{i}/route_two_stories/{j}"))
                .source(self.checks.source_id.as_ref())
                .source(l.source_id.as_ref());
                for (id, status, reason) in [
                    ("R05", "記録あり", "割増率と対象範囲は各検定位置を参照"),
                    (
                        "R07",
                        "別途照査",
                        "割増しの記録のみ。告示基準全体の適否は未確認",
                    ),
                ] {
                    c.listing(
                        id,
                        Some(dir),
                        &label,
                        "S造ルート2・地震時の割増し",
                        status,
                        reason,
                    )
                    .evidence_id = Some(key.clone());
                }
            }
        }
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
                        display::position(r.xi),
                        v.kind.label(),
                        display::ratio(v.ratio),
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
        if self
            .checks
            .positions
            .iter()
            .any(|p| p.checked_shape.is_some() || p.run_position_mm.is_some())
        {
            c.note("一本材の距離は全体の i 端からの値です。ξ は各入力材の i 端からの材軸比です。変断面の形状は検定時に記録した位置だけに示します。");
        }
        c.note("位置別の検定比から検定項目の先頭に移動できます。支配の有無は各項目の「最大」欄で確認してください。");
        let t = c.table(
            "部材の位置別検定",
            &[
                "部材・位置・荷重",
                "入力断面ID",
                "検定比",
                "判定",
                "理由",
                "根拠ID",
            ],
        );
        for (i, p) in self.checks.positions.iter().enumerate() {
            let label = position_label(p);
            let mut location = label.clone();
            if let Some(x_mm) = p.run_position_mm {
                location.push_str(&format!("　一本材 i 端から {} mm", display::fixed(x_mm, 2)));
            }
            if let Some(shape) = p.checked_shape {
                location.push_str(&format!("　検定位置 {}", shape.dimension_label()));
            }
            let row = t.row(cells![
                location,
                value(p.section.map(|s| s.0)),
                value(p.ratio.map(display::ratio)),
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
            if self.model.element(p.member).is_some() {
                row.link(format!("member-current-{}", p.member.0));
            }
            if let Some(id) = p.section {
                let target = format!("section-current-{}", id.0);
                row.jump(1, &target).link(target);
            }
        }
        for (i, p) in self.checks.positions.iter().enumerate() {
            let label = position_label(p);
            let t = c.table(
                format!(
                    "{label}　{}　{}　{}",
                    p.basis,
                    p.detail,
                    p.seismic_scope.map_or("", |s| s.description())
                ),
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
                    value(v.ratio.map(display::ratio)),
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
                "N (kN)",
                "Qy (kN)",
                "Qz (kN)",
                "Mx (kNm)",
                "My (kNm)",
                "Mz (kNm)",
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
                        cells.extend(
                            f.iter()
                                .enumerate()
                                .map(|(i, x)| value(x.map(|v| display::component(i, v)))),
                        );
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
        for (i, item) in self.checks.individual_additional() {
            let r = item.record;
            let detail = match item.outcome {
                sepika_design_jp::CheckOutcome::Skipped { reason } => reason.clone(),
                sepika_design_jp::CheckOutcome::Checked(v) if item.joint_plane() => {
                    notices::plane_detail(v)
                }
                sepika_design_jp::CheckOutcome::Checked(v) => format!("{}　{}", v.basis, v.detail),
            };

            let load = r
                .load
                .as_ref()
                .map_or_else(|| "荷重指定なし".into(), inputs::load_label);
            t.row(cells![
                &load,
                notices::target_label(r),
                value(r.ratio.map(display::ratio)),
                format!("{} {}", assessment(r.assessment), criterion(r.ok)),
                format!(
                    "{detail}　{}",
                    item.seismic_scope.map_or("", |s| s.description())
                ),
                r.evidence_id
            ])
            .at(
                &r.evidence_id,
                format!("{load}　{}", r.label),
                format!("/additional/{i}"),
            )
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
        c.list([
            "床板・小梁・間柱の検定時の記録。",
            "床板IDは所属領域の代表または分配代表です。",
            "端部反力は下向き荷重に対して正です。",
        ]);
        c.note("二次部材の伏図の M は曲げ、たはたわみ、Q はウェブせん断の検定比です。部材中央の注記は最大値の発生位置を示しません。");
        self.floor_drawings(c);
        self.floor_evidence(c);
        let t = c.table(
            "床板の参考値（一方向版）",
            &[
                "床板ID",
                "スパン (mm)",
                "面荷重 (kN/m²)",
                "厚さ (mm)",
                "有効せい (mm)",
                "設計曲げモーメント (kNm/m)",
                "必要鉄筋量 (mm²/m)",
            ],
        );
        for (i, (id, s)) in self.checks.slabs.iter().enumerate() {
            t.row(cells![
                id.0,
                s.span,
                display::fixed(sepika_core::units::to_display::area_load_kn_per_m2(s.w), 3),
                s.thickness,
                s.effective_depth,
                display::fixed(
                    sepika_core::units::to_display::moment_kn_m_per_m(s.moment),
                    2
                ),
                value(
                    s.basis
                        .as_ref()
                        .filter(|b| b.reinforcement_available)
                        .map(|_| display::fixed(s.as_req_per_m, 1))
                )
            ])
            .at(
                format!("floor-slab-{i}"),
                format!("床板 #{}", id.0),
                format!("/slabs/{i}"),
            )
            .source(self.checks.source_id.as_ref());
        }
        let t = c.table(
            "二次部材",
            &[
                "対象",
                "スパン (mm)",
                "曲げ (kNm)",
                "せん断 (kN)",
                "曲げ検定比",
                "記録",
            ],
        );
        for (i, (_, target, s)) in self.checks.secondary_members.iter().enumerate() {
            let available =
                s.forces_available() && (s.post.is_some() || s.deflection_limit_denom.is_some());
            t.row(cells![
                display::secondary(*target),
                s.span,
                value(available.then(|| display::moment(s.m_max))),
                value(available.then(|| display::force(s.q_max))),
                value(available.then(|| display::fixed(s.bending_ratio, 4))),
                if s.unchecked || !available {
                    "未検定あり"
                } else if s.ok {
                    "総合OK"
                } else {
                    "総合NG"
                }
            ])
            .at(
                format!("secondary-{i}"),
                display::secondary(*target),
                format!("/secondary_members/{i}"),
            )
            .source(self.checks.source_id.as_ref())
            .flag(!s.ok || s.unchecked);
        }
        c.list([
            "代表等分布荷重は表示用です。",
            "たわみ検定比だけでは使用上の支障の検討対象・変形増大係数・制限値を確認できません。",
        ]);
        let t = c.table(
            "小梁の応力度・たわみ",
            &[
                "部材",
                "代表荷重 (kN/m)",
                "曲げ応力度 (N/mm²)",
                "許容値 (N/mm²)",
                "たわみ (mm)",
                "δ/L",
                "たわみ検定比",
            ],
        );
        for (i, (_, target, s)) in self.checks.secondary_members.iter().enumerate() {
            if s.post.is_none() && s.deflection_limit_denom.is_some() {
                t.row(cells![
                    display::secondary(*target),
                    display::fixed(s.w, 3),
                    display::fixed(s.sigma, 2),
                    display::fixed(s.sigma_allow, 2),
                    display::fixed(s.deflection, 3),
                    display::fixed(s.deflection_span_ratio, 6),
                    display::fixed(s.deflection_ratio, 4)
                ])
                .link(format!("secondary-{i}"));
            }
        }
        for (i, (id, s)) in self.checks.slabs.iter().enumerate() {
            let (status, reason, verdict) = match &s.flexure {
                Ok(f) => {
                    let (k, v) = f.governing();
                    (
                        "記録あり",
                        format!(
                            "最大 {}　比 {}",
                            sepika_core::model::FixedSlabReinforcement::POSITIONS[k],
                            display::ratio(v.ratio)
                        ),
                        Some(v.ok),
                    )
                }
                Err(reason) => ("未検定", reason.clone(), None),
            };
            let d = c.listing(
                "C33",
                None,
                format!("床板 #{}", id.0),
                "床配筋の長期曲げ（略算）",
                status,
                reason,
            );
            d.verdict = verdict;
            d.evidence_id = Some(s.flexure.as_ref().map_or_else(
                |_| format!("floor-slab-{i}"),
                |f| format!("floor-slab-{i}-bar-{}", f.governing().0),
            ));
        }
        for slab in &self.model.slabs {
            if slab.plate.fixed_reinforcement.is_some()
                && !self.checks.slabs.iter().any(|(id, _)| *id == slab.id)
            {
                c.listing(
                    "C33",
                    None,
                    format!("床板 #{}", slab.id.0),
                    "床配筋の長期曲げ（略算）",
                    "未検定",
                    "検定記録なし。矩形・断面・支持条件を確認してください",
                );
            }
        }
        for (i, (_, target, s)) in self.checks.secondary_members.iter().enumerate() {
            let d = c.listing(
                "C33",
                None,
                display::secondary(*target),
                "二次部材",
                if s.unchecked || !s.forces_available() {
                    "未検定"
                } else {
                    "記録あり"
                },
                s.unchecked_reason
                    .as_deref()
                    .unwrap_or("接合部・支持条件は要確認"),
            );
            d.verdict = (!s.unchecked && s.forces_available()).then_some(s.ok);
            d.evidence_id = Some(format!("secondary-{i}"));
            if s.post.is_none() && s.deflection_limit_denom.is_some() {
                c.listing(
                    "C34",
                    None,
                    display::secondary(*target),
                    "たわみ・検定比",
                    "記録あり",
                    "適用条件・増大係数を別途確認",
                )
                .evidence_id = Some(format!("secondary-{i}"));
            }
        }
    }

    fn floor_evidence(&self, c: &mut Chapter) {
        use sepika_design_jp::floor::BeamCheckTarget;
        use sepika_design_jp::floor::{PrimaryReceiver, SupportAt};
        if self.checks.slabs.iter().any(|(_, s)| s.flexure.is_ok()) {
            c.list([
                "周辺固定の長方形床の長期曲げはRC規準2024 第10条2項により略算します。",
                "固定荷重と床用積載荷重の合計を等分布とし、端部帯は低減しません。",
                "境界の第1点を始端、第2点への方向をX、第4点への方向をYとします。",
                "伏図の両矢印は採用スパンの短手方向です。同寸法ならXを短手とします。",
                "外側の鉄筋中心は引張縁から30 mmです。上端は短手筋、下端は長手筋を外側とします。",
                "交互配筋では各径の間隔を指定間隔の2倍とします。",
                "長期許容引張応力度は195 N/mm²、応力中心距離は有効せいの7/8とします。",
                "検定比は指定鉄筋量に対する必要鉄筋量の割合です。",
                "固定度が不足すると中央曲げを過小評価します。鉄筋中心までの距離が想定より大きい場合や許容応力度が低い場合は耐力を過大評価します。",
                "最小鉄筋量・間隔・定着・せん断・たわみは別途確認してください。",
            ]);
        }
        for (i, (id, s)) in self.checks.slabs.iter().enumerate() {
            match &s.flexure {
                Ok(f) => {
                    let [x, y] = f.spans_mm;
                    c.list([format!(
                        "床板 #{}　{} X {x:.1} mm、Y {y:.1} mm　短手 {}　面荷重 {:.3} kN/m²　厚さ {:.1} mm",
                        id.0,
                        f.span_basis.label(),
                        f.short_axis_label(),
                        sepika_core::units::to_display::area_load_kn_per_m2(s.w),
                        s.thickness
                    )]);
                    let t = c.table(
                        "床配筋の長期曲げ（略算）",
                        &[
                            "床板",
                            "位置",
                            "M (kN·m/m)",
                            "d (mm)",
                            "必要 (mm²/m)",
                            "配筋",
                            "指定 (mm²/m)",
                            "検定比",
                            "判定",
                        ],
                    );
                    for (k, (name, v)) in sepika_core::model::FixedSlabReinforcement::POSITIONS
                        .into_iter()
                        .zip(&f.checks)
                        .enumerate()
                    {
                        t.row(cells![
                            id.0,
                            name,
                            display::fixed(
                                sepika_core::units::to_display::moment_kn_m_per_m(
                                    v.moment_nmm_per_mm
                                ),
                                3
                            ),
                            v.depth_mm,
                            display::fixed(v.required_mm2_per_m, 1),
                            v.bars.to_string(),
                            display::fixed(v.provided_mm2_per_m, 1),
                            display::ratio(v.ratio),
                            if v.ok { "OK" } else { "NG" }
                        ])
                        .at(
                            format!("floor-slab-{i}-bar-{k}"),
                            format!("床板 #{}　{name}", id.0),
                            format!("/slabs/{i}/1/flexure/Ok/checks/{k}"),
                        )
                        .flag(!v.ok)
                        .source(self.checks.source_id.as_ref());
                    }
                }
                Err(reason) => c.note(format!("床板 #{}　床配筋は未検定（{reason}）", id.0)),
            }
            if let Some(b) = &s.basis {
                c.table(
                    "床板の算定条件（一方向版・参考）",
                    &[
                        "床板",
                        "曲げ係数",
                        "鉄筋中心距離 mm",
                        "鉄筋許容引張 N/mm²",
                        "応力中心距離比",
                        "必要鉄筋量",
                    ],
                )
                .row(cells![
                    id.0,
                    b.moment_coef,
                    b.cover_mm,
                    b.ft_rebar_mpa,
                    b.j_ratio,
                    if b.reinforcement_available {
                        "算定"
                    } else {
                        "算定不能"
                    }
                ])
                .link(format!("floor-slab-{i}"));
            } else {
                c.note(format!("床板 #{} 算定条件の記録なし", id.0));
            }
        }
        for (i, (slab, target, s)) in self.checks.secondary_members.iter().enumerate() {
            let BeamCheckTarget::SecondaryBeam { member } = target else {
                continue;
            };
            let key = format!("secondary-{i}");
            let Some(t) = &s.transfer else {
                c.note(format!(
                    "小梁 #{}　{}",
                    member.0,
                    s.unchecked_reason
                        .as_deref()
                        .unwrap_or("伝達経路の記録なし")
                ));
                c.listing(
                    "C34",
                    None,
                    format!("小梁 #{}", member.0),
                    "たわみ制限",
                    "未収録",
                    s.unchecked_reason
                        .as_deref()
                        .unwrap_or("算定条件の記録なし"),
                )
                .evidence_id = Some(key);
                continue;
            };
            let label = format!("小梁 #{}", member.0);
            let row = c
                .table(
                    format!("{label}　荷重伝達とたわみ制限"),
                    &[
                        "代表床板",
                        "断面ID",
                        "支持",
                        "制限 L/n の n",
                        "ウェブせん断",
                    ],
                )
                .row(cells![
                    value(slab.map(|id| id.0)),
                    t.section.0,
                    format!("{:?}", t.support),
                    value(s.deflection_limit_denom),
                    s.web_shear_issue.as_deref().map_or_else(
                        || s.web_shear.as_ref().map_or_else(
                            || "記録なし".into(),
                            |w| format!("{}　比 {:.4}", w.detail, w.ratio)
                        ),
                        str::to_owned
                    )
                ]);
            row.link(&key);
            if let Some(j) = self
                .checks
                .slabs
                .iter()
                .position(|(id, _)| Some(*id) == *slab)
            {
                row.link(format!("floor-slab-{j}"));
            }
            if self.model.section(t.section).is_some() {
                row.link(format!("section-current-{}", t.section.0));
            }
            let table = c.table(
                format!("{label}　端部反力"),
                &[
                    "端",
                    "座標 mm",
                    "反力 kN",
                    "伝達先",
                    "接合部の許容せん断力 kN・比",
                ],
            );
            for end in 0..2 {
                let mut receiver = None;
                let destination = match t.supports[end] {
                    SupportAt::Primary => match t.primary[end] {
                        Some(PrimaryReceiver::Node { node, .. }) => format!("節点 #{}", node.0),
                        Some(PrimaryReceiver::Span { elem, a, .. }) => {
                            if self.model.element(elem).is_some() {
                                receiver = Some(format!("member-current-{}", elem.0));
                            }
                            format!("主架構 #{}　{a} mm", elem.0)
                        }
                        None => "主架構（詳細未記録）".into(),
                    },
                    SupportAt::Secondary { key, a } => {
                        receiver=self.checks.secondary_members.iter().position(|(_,target,_)|matches!(target,BeamCheckTarget::SecondaryBeam{member} if *member==key)).map(|j|format!("secondary-{j}"));
                        format!("小梁 #{}　{a} mm", key.0)
                    }
                    SupportAt::Free => "自由端".into(),
                    SupportAt::Unresolved => "未確定".into(),
                };
                let bolt = s.bolts.as_ref().map_or_else(
                    || "記録なし".into(),
                    |b| {
                        format!(
                            "{}　{} / 比 {}　{}",
                            b.symbol,
                            value(b.qa_n.map(display::force)),
                            value(b.ratios[end].map(|x| display::fixed(x, 4))),
                            b.reasons.join("、")
                        )
                    },
                );
                let row = table.row(cells![
                    end,
                    format!("{:?}", t.endpoints_mm[end]),
                    display::force(t.reactions_n[end]),
                    destination,
                    bolt
                ]);
                row.at(
                    format!("{key}-reaction-{end}"),
                    format!("{label} 端{end} 反力"),
                    format!("/secondary_members/{i}/2/transfer/reactions_n/{end}"),
                )
                .link(&key);
                if let Some(id) = receiver {
                    row.link(id);
                }
            }
            let table = c.table(
                format!("{label}　材軸上の荷重"),
                &["端0からの距離 mm", "集中荷重 kN・分布荷重 kN/m"],
            );
            for load in &t.member_loads {
                use sepika_core::model::MemberLoadKind;
                let cells = match load {
                    MemberLoadKind::Point { a, p } => {
                        cells![display::fixed(*a, 2), format!("{} kN", display::force(*p))]
                    }
                    MemberLoadKind::Distributed { a, b, w1, w2 } => {
                        cells![format!("{a:.2}～{b:.2}"), format!("{w1:.3}→{w2:.3} kN/m")]
                    }
                };
                table.row(cells).link(&key);
            }
        }
    }

    pub(super) fn method_list(&self, c: &mut Chapter, id: &str) {
        let items = self.methods["methods"][id]["items"].as_array().unwrap();
        c.list(items.iter().map(|item| item.as_str().unwrap()));
    }

    pub(super) fn drifts(&self, c: &mut Chapter) {
        self.method_list(c, "story-drift");
        c.list([
            "層間変形角の分母は整数に丸めています。",
            "1/200 rad との比較は解析時の記録です。",
            "別途照査の有無は理由欄で確認してください。",
        ]);
        let t = c.table(
            "層間変形角（柱・耐震壁端の最大値）",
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
                value(d.displacement_mm.map(|v| display::fixed(v, 3))),
                value(d.height_mm),
                value(d.angle.map(|v| format!("{} rad", display::drift(v)))),
                value(d.limit.map(|v| format!("{} rad", display::drift(v)))),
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
        for d in &self.drift {
            let detail = c.listing(
                "D04",
                Some(d.direction),
                &d.story,
                "層間変形角",
                if d.angle.is_some() {
                    "記録あり"
                } else {
                    "未算定"
                },
                d.reason.as_deref().unwrap_or(""),
            );
            detail.evidence_id = Some(d.evidence_id.clone());
            detail.verdict = d.ok;
            if d.above_ground == Some(true) {
                let (status, reason) = match (d.ok, d.within_one_over_120) {
                    (Some(true), _) => ("記録あり", "1/200以下"),
                    (Some(false), Some(true)) => (
                        "設計者確認待ち",
                        "1/200超・1/120以下。緩和の採否・損傷のおそれを別途確認",
                    ),
                    (Some(false), Some(false)) => ("記録あり", "1/120超。緩和範囲を超過"),
                    _ => ("未確認", "比較または別途照査の記録不足"),
                };
                c.listing(
                    "D05",
                    Some(d.direction),
                    &d.story,
                    "緩和範囲の比較",
                    status,
                    reason,
                )
                .evidence_id = Some(d.evidence_id.clone());
            }
        }
        if self.drift.is_empty() {
            c.note("上下階を特定できません。");
        }
    }

    pub(super) fn story_metrics(&self, c: &mut Chapter) {
        self.method_list(c, "story-metrics");
        c.list([
            "Rs・Re の判定は計算時の比較結果です。",
            "参考値は判定に使いません。",
        ]);
        self.eccentricity_warning(c);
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
                "Fs / Fe / Fes",
                "根拠ID",
            ],
        );
        let number = |v: &Result<f64, String>| match v {
            Ok(x) => display::compact(*x, 4),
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
                value(m.re_reference.map(|v| display::compact(v, 4))),
                shape_factors(m.factors, number(&m.fes)),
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
        let t = c.table(
            "層別の算定条件",
            &[
                "階",
                "方向",
                "階高 (mm)",
                "雑壁無視 Rs",
                "雑壁考慮 Rs",
                "剛床重心 (mm)",
                "剛床剛心 (mm)",
            ],
        );
        for r in &self.metrics.rows {
            let m = &r.metric;
            t.row(cells![
                m.name,
                format!("{:?}", r.direction),
                m.height_mm,
                value(m.rs_cases.map(|p| display::compact(p[0], 4))),
                value(m.rs_cases.map(|p| display::compact(p[1], 4))),
                value(
                    m.rigid_floor
                        .as_ref()
                        .map(|v| format!("{:?}", v.gravity_mm))
                ),
                value(m.rigid_floor.as_ref().map(|v| format!("{:?}", v.center_mm)))
            ])
            .link(&r.evidence_id);
        }
        let t = c.table(
            "剛性率に使用した層間変位・相対剛性",
            &[
                "階・方向",
                "変位の算定",
                "採用条件",
                "雑壁",
                "変位 (mm)",
                "階高 / 変位",
                "地上層平均",
                "Rs",
            ],
        );
        for (i, r) in self.metrics.rows.iter().enumerate() {
            if let Some(b) = &r.metric.rs_basis {
                for (j, v) in b.cases.iter().enumerate() {
                    t.row(cells![
                        format!("{} {:?}", r.metric.name, r.direction),
                        if b.mean_column_drift {
                            "柱平均"
                        } else {
                            "並進架構"
                        },
                        if b.use_added_only {
                            "雑壁考慮"
                        } else {
                            "両条件の小さい方"
                        },
                        if j == 0 { "無視" } else { "考慮" },
                        display::fixed(v.displacement_mm, 3),
                        display::fixed(v.relative, 2),
                        display::fixed(v.mean, 2),
                        display::compact(v.rs, 4)
                    ])
                    .at(
                        format!("rs-basis-{i}-{j}"),
                        format!("{} {:?} 剛性率", r.metric.name, r.direction),
                        format!("/rows/{i}/metric/rs_basis/cases/{j}"),
                    )
                    .link(&r.evidence_id);
                }
            }
        }
        let t = c.table(
            "雑壁条件別の剛性・偏心",
            &[
                "階・方向",
                "条件",
                "重心 (mm)",
                "剛心 (mm)",
                "X・Y剛性 (N/mm)",
                "ねじり剛性 (N·mm/rad)",
                "ex / ey (mm)",
                "弾力半径 X / Y (mm)",
            ],
        );
        for r in &self.metrics.rows {
            let Some(cases) = &r.metric.rigidity_cases else {
                continue;
            };
            for (name, v) in [("無視", &cases.bare), ("考慮", &cases.added)] {
                let e = &v.eccentricity;
                t.row(cells![
                    format!("{} {:?}", r.metric.name, r.direction),
                    name,
                    format!("{:?}", cases.gravity_mm),
                    format!("{:?}", v.center_mm),
                    format!("{:?}", v.stiffness_n_per_mm),
                    e.kr,
                    format!("{} / {}", e.ex, e.ey),
                    format!("{} / {}", e.rex, e.rey)
                ])
                .link(&r.evidence_id);
            }
        }
        for r in &self.metrics.rows {
            for (name, result, ok) in [
                ("剛性率", &r.metric.rs, r.metric.rs_ok),
                ("偏心率", &r.metric.re, r.metric.re_ok),
            ] {
                let d = c.listing(
                    "R06",
                    Some(r.direction),
                    &r.metric.name,
                    name,
                    if result.is_ok() {
                        "記録あり"
                    } else {
                        "未算定"
                    },
                    result.as_ref().err().cloned().unwrap_or_default(),
                );
                d.verdict = ok;
                d.evidence_id = Some(r.evidence_id.clone());
            }
        }
    }

    fn verified_summary(&self, c: &mut Chapter) {
        fn eval<'a>(
            h: &super::super::Holding<'a>,
        ) -> Option<&'a sepika_job::holding::HoldingEvidence> {
            h.record.and_then(|r| r.details.evaluation.as_ref())
        }
        use sepika_design_jp::secondary::holding_ds::CapacityReview;
        let reviews = self
            .holding
            .iter()
            .map(|h| eval(h).and_then(|e| e.capacity_review.as_ref()));
        if !reviews.clone().any(|r| r.is_some()) {
            return;
        }
        let verdict = CapacityReview::overall(reviews);
        let adopted = sepika_design_jp::secondary::adoption::all_directions_adopted(
            self.holding.iter().map(|h| {
                let accepted = h.record.is_some_and(|r| r.reason.is_none())
                    && eval(h).and_then(|e| e.verdict()) == Some(true);
                (h.direction, h.sign, accepted)
            }),
        );
        c.note(if adopted {
            "増分解析結果の設計採用　X・Y正負の全方向で採用条件成立"
        } else {
            "増分解析結果の設計採用　保留。方向別の記録を確認してください。"
        });
        c.note(format!(
            "保有水平耐力・RC付着の総合判定　{}　対象はX・Y正負の地上全階です。",
            match verdict {
                Some(true) => "OK",
                Some(false) => "NG",
                None => "判定保留",
            }
        ));
        c.list([
            "非崩壊階のQuは先行破壊まで又は変形制限までに確認した層せん断力の絶対値です。",
            "総合判定では、全階でQuがQunを上回ることを確認します。",
            "非崩壊S造階の自動判定は群種別とβuの成立範囲を参照してください。",
            "初回崩壊時の分担だけでDsを求める場合、追加載荷で必要耐力が増えるおそれがあります。",
        ]);
        c.list(sepika_job::holding::CONNECTION_ASSUMPTION.split_inclusive('。'));
        c.list([
            "鉄骨柱脚の詳細未入力時は必要な応力を伝達できると仮定します。",
            "柱脚の耐力・定着、接合詳細など解析の前提は設計者が確認してください。",
        ]);
        let t = c.table(
            "地上各階の確認耐力と必要耐力",
            &[
                "加力",
                "層",
                "Ds",
                "Qu (kN)",
                "Qun (kN)",
                "Qun / Qu",
                "耐力比較",
                "方向別総合",
            ],
        );
        for h in &self.holding {
            let Some(e) = eval(h) else { continue };
            let status = match e.verdict() {
                Some(true) => "OK",
                Some(false) => "NG",
                _ => "保留",
            };
            for l in &e.layers {
                if let Ok((_, v)) = &l.comparison {
                    t.row(cells![
                        format!("{:?}{}", h.direction, h.sign.label()),
                        l.layer + 1,
                        v.ds,
                        display::force(v.qu_n),
                        display::force(v.qun_n),
                        v.required_ratio()
                            .map_or_else(|| "—".into(), |r| format!("{r:.4}")),
                        if v.ok { "OK" } else { "NG" },
                        status
                    ])
                    .flag(!v.ok);
                } else {
                    t.row(cells![
                        format!("{:?}{}", h.direction, h.sign.label()),
                        l.layer + 1,
                        "—",
                        "—",
                        "—",
                        "—",
                        "保留",
                        status
                    ]);
                }
            }
        }
        for h in &self.holding {
            let label = format!("{:?}{}", h.direction, h.sign.label());
            if let Some(review) = eval(h).and_then(|e| e.capacity_review.as_ref()) {
                for reason in &review.failures {
                    c.note(format!("{label}　NG　{reason}"));
                }
                for reason in &review.holds {
                    c.note(format!("{label}　保留理由　{reason}"));
                }
            } else {
                let reason = h
                    .missing
                    .as_deref()
                    .or_else(|| h.record.and_then(|r| r.reason.as_deref()))
                    .unwrap_or("確認耐力の判定が指定されていません");
                c.note(format!("{label}　保留理由　{reason}"));
            }
        }
    }

    pub(super) fn capacity(&self, c: &mut Chapter) {
        use sepika_solver::nonlinear::pushover::story_response::ForceGroup;

        self.method_list(c, "holding");
        if self
            .holding
            .iter()
            .filter_map(|h| h.record?.details.evaluation.as_ref())
            .any(|e| {
                e.manual_rank.is_none()
                    && e.groups
                        .iter()
                        .flat_map(|g| &g.members)
                        .any(|(_, group)| *group == Some(ForceGroup::Wall))
            })
        {
            c.list([
                "RC耐力壁の部材種別は昭和55年建設省告示第1792号第4第二号に従い、平均せん断応力度と急激な耐力低下の防止を確認します。",
                "Qu時は平成19年国土交通省告示第594号第4第三号ハに従い、せん断破壊を想定しない壁の地震時せん断力を用いて保証設計を行います。",
                "Ds時は2025年版技術基準解説書6.4.4の解説に従い、保証設計の方法を準用します。DsとQuが同じ解析の同じ評価点であれば、一度だけ照査します。",
                "曲げ圧縮は評価点までの壁板と側柱の圧縮ひずみで確認します。材端集中ばねの側柱では同じ載荷履歴の軸力と曲げを用います。",
                "壁面内は側柱を含む耐震壁として、面外は変動軸力を受ける側柱として照査します。",
            ]);
        }
        self.verified_summary(c);
        c.note("層番号は下から1始まり（JSONの layer は0始まり）。評価点の比較結果と設計採用を分けて示します。");
        c.list([
            "上層外力は切断面より上の合計です。各階の載荷値とは区別してください。",
            "ヒンジ図は当該ステップの事象です。同じ材端が複数の確定ステップで閾値を超える場合があります。",
            "過去の発生履歴から評価点の塑性状態を推定しません。",
        ]);
        let mut number = 0;
        for record in self.holding.iter().filter_map(|h| h.record) {
            record.story_curves(c, &mut number);
        }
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
                    if id == "U13" && h.record.is_some_and(|r| r.details.unevaluated.is_some()) {
                        continue;
                    }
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
            let status = match &r.reason {
                None => "採用".to_owned(),
                Some(reason) => format!("設計採用保留　確認事項 {} 件", reason.lines().count()),
            };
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
            if let Some(reason) = &r.reason {
                c.list(reason.lines());
            }
            if let Some(e) = &r.details.evaluation {
                for (j, group) in e.groups.iter().enumerate() {
                    let layer = group.layer + 1;
                    if let Some(ds) = group.maximum_ds {
                        c.list([
                            format!("{label}　層{layer}　最大Dsを指定。部材種別の表値は{:.2}、設計用Dsは{:.2}です。", ds.table, ds.design),
                            "2025年版技術基準解説書6.4.4（3）p.434の解説に基づき、Qu時のRC柱・耐力壁の設計用せん断力の割増しを省略し、Ds時にも準用します。".into(),
                        ]);
                    }
                    if group.wall_shear.is_empty() {
                        continue;
                    }
                    let t = c.table(
                        format!("{label}　層{layer}　RC耐力壁のせん断破壊防止"),
                        &[
                            "壁ID",
                            "評価点",
                            "ステップ",
                            "割増係数",
                            "設計用せん断力 (kN)",
                            "せん断耐力 (kN)",
                            "判定",
                        ],
                    );
                    for (k, check) in group.wall_shear.iter().enumerate() {
                        t.row(cells![
                            check.wall.0,
                            check.purpose,
                            check.step,
                            display::fixed(check.factor, 2),
                            display::force(check.required_n),
                            display::force(check.capacity_n),
                            if check.passes() { "OK" } else { "NG" }
                        ])
                        .at(
                            format!("wall-shear-{}-{j}-{k}", r.evidence_id),
                            format!(
                                "{label} 層{layer} RC壁 ID {} {} せん断破壊防止",
                                check.wall.0, check.purpose
                            ),
                            format!("/{i}/record/details/evaluation/groups/{j}/wall_shear/{k}"),
                        )
                        .link(&r.evidence_id)
                        .flag(!check.passes());
                    }
                }
                if !e.through_bar_results.is_empty() {
                    c.list([
                        "RC付着割裂の検定はRC規準2024年版第16条によります。",
                        "全長同一の一段配筋を全数通し筋・両端降伏として、主筋の強度上昇を考慮します。",
                        "梁はあばら筋2肢を算入します。",
                        "打切り筋がある場合や割裂面を横切る補強筋が少ない場合には再検討が必要です。",
                    ]);
                    let t = c.table(
                        format!("{label}　RC付着割裂の検定"),
                        &[
                            "部材",
                            "対象",
                            "内法 (mm)",
                            "付着応力度 (N/mm²)",
                            "付着強度 (N/mm²)",
                            "検定比",
                            "判定",
                        ],
                    );
                    for check in &e.through_bar_results {
                        match &check.result {
                            Ok(result) => {
                                t.row(cells![
                                    check.member.0,
                                    check.side,
                                    result.span_mm,
                                    format!("{:.4}", result.stress.demand_mpa),
                                    format!("{:.4}", result.stress.capacity_mpa),
                                    format!("{:.4}", result.ratio),
                                    if result.ok { "OK" } else { "NG" }
                                ])
                                .flag(!result.ok);
                            }
                            Err(reason) => {
                                t.row(cells![
                                    check.member.0,
                                    check.side,
                                    "—",
                                    "—",
                                    "—",
                                    "—",
                                    reason
                                ])
                                .flag(true);
                            }
                        }
                    }
                }
                let t = c.table(
                    format!("{label}　DsとQuの評価点別の応答"),
                    &[
                        "層",
                        "Ds用 step",
                        "層せん断力 (kN)",
                        "βu",
                        "Ds候補",
                        "Qu用 step",
                        "Qu用層せん断力 (kN)",
                    ],
                );
                for g in &e.groups {
                    let ds_force = e.ds.forces.get(g.layer).and_then(|f| f.as_ref().ok());
                    let qu_force = e.capacity.forces.get(g.layer).and_then(|f| f.as_ref().ok());
                    t.row(cells![
                        g.layer + 1,
                        e.ds.step,
                        value(ds_force.map(|f| display::force(f.qu_n))),
                        value(ds_force.map(|f| display::fixed(f.beta_u, 4))),
                        value(
                            g.candidate
                                .as_ref()
                                .ok()
                                .map(|(_, ds)| display::fixed(*ds, 2))
                                .or_else(|| g
                                    .invariant_ds
                                    .map(|ds| format!("{}（全列同値）", display::fixed(ds, 2))))
                        ),
                        e.capacity.step,
                        value(qu_force.map(|f| display::force(f.qu_n))),
                    ])
                    .link(&r.evidence_id);
                }
                c.list([
                    "各層の力は加力方向の符号を含みます。",
                    "非崩壊階にも同時点の応答を示します。",
                    "設計用の採否は層別の比較と確認事項を参照してください。",
                ]);
                if let Some(ds) = e.groups.iter().find_map(|g| g.invariant_ds) {
                    c.list([
                        format!(
                            "RC造の壁群Dでβuが0.7を超える場合は、柱梁群A～Dの全列でDs＝{}です。",
                            display::fixed(ds, 2)
                        ),
                        "壁面内の側柱は壁の一部として扱い、直交方向では柱として判定します。".into(),
                    ]);
                }
                let t = c.table(
                    "評価点",
                    &[
                        "目的",
                        "実行ID",
                        "ステップ",
                        "選定理由",
                        "荷重係数",
                        "解析終了理由",
                        "部材応答",
                        "ヒンジ事象",
                    ],
                );
                let shared_history = same_history(&e.ds, &e.capacity);
                for (field, name, p) in [
                    ("ds", "Ds判定用", &e.ds),
                    ("capacity", "保有耐力比較用", &e.capacity),
                ] {
                    t.row(cells![
                        name,
                        p.run_id,
                        format!("step {}", p.step),
                        p.selection_reason,
                        value(p.load_factor),
                        p.termination.describe(),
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
                        &["層", "上層外力 (kN)", "基準外力 (kN)", "未算定理由"],
                    );
                    for (j, force) in p.forces.iter().enumerate() {
                        let row = match force {
                            Ok(v) => t.row(cells![
                                v.layer + 1,
                                display::force(v.external_n),
                                display::force(v.reference_n),
                                "—"
                            ]),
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
                        format!("{label}　{name}　切断面の内訳"),
                        &[
                            "層",
                            "Qu (kN)",
                            "壁 (kN)",
                            "筋かい (kN)",
                            "架構 (kN)",
                            "支点 (kN)",
                            "残差 (kN)",
                            "許容差 (kN)",
                            "βu",
                        ],
                    );
                    for (j, force) in p.forces.iter().enumerate() {
                        if let Ok(v) = force {
                            t.row(cells![
                                v.layer + 1,
                                display::force(v.qu_n),
                                display::force(v.wall_n),
                                display::force(v.brace_n),
                                display::force(v.frame_n),
                                display::force(v.support_n),
                                display::force(v.residual_n),
                                display::force(v.tolerance_n),
                                v.beta_u
                            ])
                            .link(format!("{id}-external-{j}"));
                        }
                    }
                    let requirement = if field == "ds" { "U10" } else { "U12" };
                    holding_members(
                        c,
                        p,
                        &id,
                        &path,
                        &format!("{label}　{name}"),
                        h.direction,
                        requirement,
                    );
                    let status = match &p.earlier_hinges {
                        Some(events) => {
                            if !events.is_empty() && (!shared_history || field == "ds") {
                                let (name, parents, prefix) = if shared_history {
                                    (
                                        "Ds判定用・保有耐力比較用",
                                        vec![id.clone(), format!("capacity-{}", r.evidence_id)],
                                        format!("h{i}-both-"),
                                    )
                                } else {
                                    (name, vec![id.clone()], format!("h{i}-{field}-"))
                                };
                                let rows = events
                                    .iter()
                                    .enumerate()
                                    .map(|(j, h)| HingeRow {
                                        id: format!("{prefix}{j}"),
                                        #[cfg(not(target_arch = "wasm32"))]
                                        label: format!(
                                            "{label} {name} step {} 部材 #{}",
                                            h.step, h.elem.0
                                        ),
                                        cells: [
                                            h.step.to_string(),
                                            h.elem.0.to_string(),
                                            h.pos.to_string(),
                                            format!("{:?}", h.level),
                                            h.ductility.to_string(),
                                        ],
                                    })
                                    .collect();
                                c.blocks.push(Block::HingeHistory(HingeHistory {
                                    title: format!(
                                        "{label}　{name}　評価ステップより前のヒンジ事象"
                                    ),
                                    parents,
                                    prefix,
                                    rows,
                                }));
                            }
                            "記録あり"
                        }
                        None => "未収録",
                    };
                    c.listing(
                        requirement,
                        Some(h.direction),
                        format!("{label} step {}", p.step),
                        "過去のヒンジ事象",
                        status,
                        "評価点の塑性状態は要確認",
                    )
                    .evidence_id = Some(id.clone());
                    let t = c.table(
                        format!(
                            "{label}　{name} step {}　部材応答（Q・M は両端の最大絶対値）",
                            p.step
                        ),
                        &[
                            "部材",
                            "N 圧縮正 (kN)",
                            "Qy (kN)",
                            "Qz (kN)",
                            "My (kNm)",
                            "Mz (kNm)",
                        ],
                    );
                    for (j, m) in p.members.iter().enumerate() {
                        t.row(cells![
                            m.elem.0,
                            display::force(m.axial),
                            display::force(m.shear_strong),
                            display::force(m.shear_weak),
                            display::moment(m.m_weak),
                            display::moment(m.m_strong)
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
                c.list([format!("Ds判定用の崩壊形　{:?}", e.ds_mechanism)]);
                if let Some(rank) = e.manual_rank {
                    c.list([format!("Ds判定用の指定部材種別　{rank:?}")]);
                }
                for (j, g) in e.groups.iter().enumerate() {
                    let id = format!("ds-group-{}-{j}", r.evidence_id);
                    let target = format!(
                        "{label} 層{}{}",
                        g.layer + 1,
                        if g.noncollapsed {
                            "（非崩壊）"
                        } else {
                            ""
                        }
                    );
                    let members = g
                        .members
                        .iter()
                        .map(|(id, group)| {
                            format!(
                                "#{} {}",
                                id.0,
                                group.map_or_else(|| "群なし".into(), |v| format!("{v:?}"))
                            )
                        })
                        .collect::<Vec<_>>()
                        .join("、");
                    let candidate = match &g.candidate {
                        Ok((rank, ds)) => format!("{rank:?}　{ds}"),
                        Err(_) if g.invariant_ds.is_some() => format!(
                            "Ds＝{}（柱梁群A～Dの全列が同値）",
                            display::fixed(g.invariant_ds.unwrap(), 2)
                        ),
                        Err(reason) => format!("算定不能　{reason}"),
                    };
                    use sepika_design_jp::secondary::holding_ds::DsCandidateState;
                    let (state, calculation, adoption, reason) = match &g.state {
                        DsCandidateState::Unavailable => {
                            ("算定不能", "算定不能", None, "候補なし".into())
                        }
                        DsCandidateState::Held(reasons) => {
                            ("採用保留", "候補算定済み", Some("保留"), reasons.join("、"))
                        }
                        DsCandidateState::Adopted => (
                            "設計用Dsに採用",
                            "算定済み",
                            Some("採用"),
                            "非崩壊階のDsに採用。仮定と成立範囲は下記参照".into(),
                        ),
                        DsCandidateState::Candidate => (
                            "記録あり",
                            "候補算定済み",
                            Some("候補"),
                            "採否は層別の比較を参照".into(),
                        ),
                    };
                    c.table(
                        "Ds判定用の群種別と候補",
                        &[
                            "方向・層",
                            "柱梁群",
                            "壁・筋かい群",
                            "部材と所属",
                            "代表種別・Ds候補",
                            "確認事項",
                        ],
                    )
                    .row(cells![
                        target,
                        value(g.frame.map(|v| format!("{v:?}"))),
                        value(g.wall_or_brace.map(|v| format!("{v:?}"))),
                        if members.is_empty() {
                            "個別記録なし"
                        } else {
                            &members
                        },
                        candidate,
                        reason
                    ])
                    .at(
                        &id,
                        &target,
                        format!("/{i}/record/details/evaluation/groups/{j}"),
                    )
                    .link(&r.evidence_id);
                    if let Some(range) = &g.steel_range {
                        c.list([format!(
                            "{target}　{}",
                            crate::summary::steel_range_description(range)
                        )]);
                    }
                    for req in ["U03", "U11"] {
                        let d = c.listing(
                            req,
                            Some(h.direction),
                            &target,
                            "群種別・Ds候補",
                            state,
                            format!("{candidate}　{reason}"),
                        );
                        d.calculation = Some(calculation);
                        d.adoption = adoption;
                        d.evidence_id = Some(id.clone());
                    }
                }
                if !e.member_ranks.is_empty() {
                    let t = c.table(
                        "Ds判定用の部材種別（採用保留を含む）",
                        &["解析部材", "部材種別", "評価ステップ"],
                    );
                    for (j, (id, rank)) in e.member_ranks.iter().enumerate() {
                        t.row(cells![id.0, format!("{rank:?}"), e.ds.step])
                            .at(
                                format!("rank-{}-{j}", r.evidence_id),
                                format!("{label} 部材 #{} 種別", id.0),
                                format!("/{i}/record/details/evaluation/member_ranks/{j}"),
                            )
                            .link(&r.evidence_id);
                    }
                    for (j, (id, _)) in e.member_ranks.iter().enumerate() {
                        c.listing(
                            "U11",
                            Some(h.direction),
                            format!("{label} 部材 #{}", id.0),
                            "Ds判定用の部材種別",
                            "記録あり",
                            "採否は層別の比較を参照",
                        )
                        .evidence_id = Some(format!("rank-{}-{j}", r.evidence_id));
                    }
                }
                let t = c.table(
                    "層別の比較",
                    &[
                        "層",
                        "種別",
                        "Ds",
                        "Rs / Re",
                        "Fs / Fe / Fes",
                        "Qu (kN)",
                        "Qud (kN)",
                        "Qun (kN)",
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
                                shape_factors(v.shape.factors, v.shape.fes()),
                                display::force(v.qu_n),
                                display::force(v.qud_n),
                                display::force(v.qun_n),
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
                for (j, l) in e.layers.iter().enumerate() {
                    let d = c.listing(
                        "U09",
                        Some(h.direction),
                        format!("{label} 層{}", l.layer + 1),
                        "Qu・Ds・Fes・Qun",
                        if l.comparison.is_ok() {
                            "記録あり"
                        } else {
                            "未算定"
                        },
                        l.comparison.as_ref().err().cloned().unwrap_or_default(),
                    );
                    d.evidence_id = Some(format!("comparison-{}-{j}", r.evidence_id));
                    d.calculation = Some(if l.comparison.is_ok() {
                        "比較済み"
                    } else {
                        "比較記録なし"
                    });
                    d.adoption = Some(if r.reason.is_some() {
                        "保留"
                    } else {
                        "採用"
                    });
                    d.verdict = l.comparison.as_ref().ok().map(|(_, v)| v.ok);
                }
            }
            let evaluation = r.details.evaluation.as_ref();
            let (history, field) = if let Some(e) = evaluation {
                (e.history.as_ref(), "evaluation/history")
            } else {
                (r.details.unevaluated.as_ref(), "unevaluated")
            };
            if let Some(history) = history {
                for (run, series) in history.series.iter().enumerate() {
                    if !series.termination.is_empty() {
                        c.note(format!(
                            "{label}　増分解析の終了理由　{}",
                            series.termination
                        ));
                    }
                    if !series.end_forces.is_empty() && evaluation.is_none() {
                        c.note("最終確定点の層せん断力と負担率です。部材群種別・崩壊形などの採用条件は別途確認してください。");
                        let t = c.table(
                            format!("{label}　最終確定点の層せん断力と負担率"),
                            &[
                                "層",
                                "層せん断力 (kN)",
                                "柱 (kN)",
                                "耐力壁 (kN)",
                                "筋かい (kN)",
                                "βu",
                                "確認結果",
                            ],
                        );
                        for (i, forces) in series.end_forces.iter().enumerate() {
                            match forces {
                                Ok(f) => t.row(cells![
                                    i + 1,
                                    display::force(f.qu_n),
                                    display::force(f.frame_n),
                                    display::force(f.wall_n),
                                    display::force(f.brace_n),
                                    display::fixed(f.beta_u, 4),
                                    "釣合い確認"
                                ]),
                                Err(reason) => {
                                    t.row(cells![i + 1, "—", "—", "—", "—", "—", reason.clone()])
                                }
                            }
                            .link(&r.evidence_id);
                        }
                    }
                    let peaks = series
                        .steps
                        .iter()
                        .flat_map(|s| s.roof_panels.iter().map(move |p| (s.step, p)))
                        .fold(std::collections::BTreeMap::new(), |mut peaks, (step, p)| {
                            let m = p.moment_n_mm[0].hypot(p.moment_n_mm[1]);
                            let ratio = m / p.yield_n_mm;
                            let (peak, plastic) =
                                peaks.entry(p.node.0).or_insert(((ratio, step, p), None));
                            if ratio > peak.0 {
                                *peak = (ratio, step, p);
                            }
                            if p.plastic_loading {
                                plastic.get_or_insert(step);
                            }
                            peaks
                        });
                    if !peaks.is_empty() {
                        c.list([
                            "屋上の二軸仕口パネルは下柱の軸力全量を用い、主軸の全塑性耐力を半径とする円形降伏面、二次勾配ゼロとしました。",
                            "初降伏比は増分解析の材料強度による同一ステップの二軸モーメントの大きさを初降伏耐力で除した値です。",
                            "全塑性の欄は塑性変形が進んだ最初のステップです。",
                        ]);
                        let t = c.table(
                            format!("{label}　屋上仕口パネルの最大初降伏比と全塑性"),
                            &[
                                "節点",
                                "最大時 step",
                                "下柱軸力 (kN)",
                                "強軸 (kN·m)",
                                "弱軸 (kN·m)",
                                "初降伏耐力 (kN·m)",
                                "最大初降伏比",
                                "全塑性耐力 (kN·m)",
                                "全塑性",
                            ],
                        );
                        for (node, ((ratio, step, p), plastic)) in peaks {
                            t.row(cells![
                                node,
                                step,
                                display::force(p.axial_n),
                                display::moment(p.moment_n_mm[0]),
                                display::moment(p.moment_n_mm[1]),
                                display::moment(p.yield_n_mm),
                                display::fixed(ratio, 4),
                                display::moment(p.plastic_n_mm),
                                plastic.map_or_else(|| "未到達".into(), |v| format!("step {v}"))
                            ])
                            .link(&r.evidence_id);
                        }
                    }
                    let t = c.table(
                        format!("確定応答　{label}　実行 {}", series.run_id),
                        &[
                            "ステップ",
                            "屋上変位 (mm)",
                            "ベースシア (kN)",
                            "下層からの層間変形角 (rad) ／ 層せん断力 (kN)",
                        ],
                    );
                    for (k, p) in series.steps.iter().enumerate() {
                        let stories = p
                            .stories
                            .iter()
                            .map(|s| {
                                format!(
                                    "{} ／ {}",
                                    value(s.angle_rad.map(display::drift)),
                                    value(s.shear_n.map(display::force))
                                )
                            })
                            .collect::<Vec<_>>()
                            .join("、");
                        let row = t.row(cells![
                            p.step,
                            display::fixed(p.roof_mm, 3),
                            display::force(p.base_n),
                            stories
                        ]);
                        row.at(
                            r.trace_id(run, k),
                            format!("{label} 実行 {} step {}", series.run_id, p.step),
                            format!("/{i}/record/details/{field}/series/{run}/steps/{k}"),
                        )
                        .link(&r.evidence_id);
                        for (field, point) in evaluation
                            .into_iter()
                            .flat_map(|e| [("ds", &e.ds), ("capacity", &e.capacity)])
                        {
                            if point.run_id == series.run_id && point.step == p.step {
                                row.link(format!("{field}-{}", r.evidence_id));
                            }
                        }
                    }
                }
            } else {
                c.note("応答履歴と評価時の部材座標が未記録です。");
            }
            r.holding_drawings(c, evaluation, &mut number);
            if !r.notes.is_empty() {
                c.list(&r.notes);
            }
        }
    }
}

fn same_history(
    ds: &sepika_job::holding::PointRecord,
    capacity: &sepika_job::holding::PointRecord,
) -> bool {
    if ds.run_id.is_empty() || ds.run_id != capacity.run_id || ds.step != capacity.step {
        return false;
    }
    let signature = |h: &sepika_solver::nonlinear::pushover::HingeEvent| {
        (
            h.step,
            h.elem,
            h.pos.to_bits(),
            h.level,
            h.ductility.to_bits(),
        )
    };
    match (&ds.earlier_hinges, &capacity.earlier_hinges) {
        (Some(a), Some(b)) => a.iter().map(signature).eq(b.iter().map(signature)),
        _ => false,
    }
}

pub(in crate::app::report) fn position_label(p: &Position<'_>) -> String {
    format!(
        "部材 #{} ξ={} {}",
        p.member.0,
        display::position(p.xi),
        inputs::load_label(&p.load)
    )
}

fn holding_members(
    c: &mut Chapter,
    p: &sepika_job::holding::PointRecord,
    id: &str,
    path: &str,
    title: &str,
    dir: SeismicDir,
    requirement: &'static str,
) {
    use sepika_solver::nonlinear::pushover::story_response::ForceGroup;
    if let Some(cuts) = &p.cuts {
        let t = c.table(
            format!("{title}　切断位置と部材別の符号付き負担力"),
            &[
                "層",
                "高さ (mm)",
                "部材",
                "群",
                "切断面力 (kN)",
                "未算定理由",
            ],
        );
        for (j, cut) in cuts.iter().enumerate() {
            for (k, f) in cut.forces.iter().enumerate() {
                let group = match f.group {
                    ForceGroup::Wall => "壁",
                    ForceGroup::Frame => "架構",
                    ForceGroup::Brace => "筋かい",
                };
                t.row(cells![
                    cut.layer + 1,
                    cut.elevation_mm,
                    f.elem.0,
                    group,
                    display::force(f.force_n),
                    cut.unavailable.as_deref().unwrap_or("")
                ])
                .at(
                    format!("{id}-cut-{j}-{k}"),
                    format!("{title} 層{} 部材 #{}", cut.layer + 1, f.elem.0),
                    format!("{path}/cuts/{j}/forces/{k}"),
                )
                .link(id)
                .flag(cut.unavailable.is_some());
            }
        }
    }
    if !p.member_capacities_n.is_empty() {
        let t = c.table(
            format!("{title}　部材群判定用の設計入力"),
            &["部材", "耐力 (kN)"],
        );
        for (j, (elem, capacity)) in p.member_capacities_n.iter().enumerate() {
            t.row(cells![elem.0, display::force(*capacity)])
                .at(
                    format!("{id}-capacity-{j}"),
                    format!("{title} 部材 #{} 耐力", elem.0),
                    format!("{path}/member_capacities_n/{j}"),
                )
                .link(id);
        }
    }
    let t = c.table(
        format!("{title}　局所断面力（軸力は引張正）"),
        &[
            "部材", "位置", "N (kN)", "Qy (kN)", "Qz (kN)", "Mx (kNm)", "My (kNm)", "Mz (kNm)",
        ],
    );
    for (j, m) in p.members.iter().enumerate() {
        if let Some(forces) = &m.member_section_forces {
            for (k, v) in forces.iter().enumerate() {
                let pos = ["i端", "中央", "j端"][k];
                let mut cells = cells![m.elem.0, pos];
                cells.extend(display::forces(v));
                t.row(cells)
                    .at(
                        format!("{id}-local-{j}-{k}"),
                        format!("{title} 部材 #{} {pos}", m.elem.0),
                        format!("{path}/members/{j}/member_section_forces/{k}"),
                    )
                    .link(format!("{id}-member-{j}"));
            }
        }
    }
    for (j, m) in p.members.iter().enumerate() {
        let present = m.member_section_forces.is_some();
        c.listing(
            requirement,
            Some(dir),
            format!("{title} 部材 #{}", m.elem.0),
            "局所断面力",
            if present { "記録あり" } else { "未収録" },
            if present {
                "i端・中央・j端"
            } else {
                "代表値から端別の符号を復元できません"
            },
        )
        .evidence_id = Some(format!("{id}-member-{j}"));
    }
}
