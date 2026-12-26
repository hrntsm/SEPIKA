use super::*;
use sepika_design_jp::design_load::{LoadAction, LoadDuration};
use sepika_design_jp::SectionComparison;
use serde_json::json;
use std::fmt::Write;

fn text(value: &str) -> String {
    let mut out = String::new();
    for c in value.chars() {
        match c {
            '\n' | '\r' | '\t' => out.push(' '),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '&' => out.push_str("&amp;"),
            '|' => out.push_str("&#124;"),
            '\\' | '[' | ']' | '*' | '_' | '~' | '!' | '`' => {
                out.push('\\');
                out.push(c);
            }
            c if !c.is_control() => out.push(c),
            _ => {}
        }
    }
    out
}

fn value<T: std::fmt::Display>(v: Option<T>) -> String {
    v.map_or_else(|| "—".into(), |v| v.to_string())
}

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
        SectionComparison::RcAxial {compression_n,allowable_n,factor}=>format!("圧縮 {compression_n} / {allowable_n} N、係数 {factor}"),
        SectionComparison::RcBiaxial{concrete_mpa,concrete_limit_mpa,steel_compression_mpa,steel_tension_mpa,steel_limit_mpa,..}=>format!("コンクリート {concrete_mpa} / {concrete_limit_mpa}、鉄筋 圧縮 {steel_compression_mpa}・引張 {steel_tension_mpa} / {steel_limit_mpa} N/mm²"),
        SectionComparison::RcMomentBounds{limits_nmm}=>format!("曲げ限界 {}、{} N·mm",limits_nmm[0],limits_nmm[1]),
        SectionComparison::SteelSlenderness{lambda,limit,lower_bound}=>format!("細長比 {lambda}、{} {limit}",if *lower_bound {"下限"}else{"上限"}),
        SectionComparison::SteelStress{demand_mpa,allowable_mpa}=>format!("{demand_mpa} / {allowable_mpa} N/mm²"),
        SectionComparison::SteelInteraction{axial_mpa,strong_mpa,weak_mpa,strong_limit_mpa,weak_limit_mpa,..}=>format!("軸 {axial_mpa}、強軸 {strong_mpa} / {}、弱軸 {weak_mpa} / {weak_limit_mpa} N/mm²",value(*strong_limit_mpa)),
        SectionComparison::SteelCombinedShear{normal_mpa,shear_mpa,normal_limit_mpa,shear_limit_mpa}=>format!("垂直 {normal_mpa} / {normal_limit_mpa}、せん断 {shear_mpa} / {shear_limit_mpa} N/mm²"),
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
fn json_text(data: impl Serialize) -> serde_json::Result<String> {
    Ok(serde_json::to_string_pretty(&data)? + "\n")
}

impl Report<'_> {
    pub(super) fn files(&self) -> serde_json::Result<Vec<(&'static str, String)>> {
        #[derive(Serialize)]
        struct Models<'a> {
            #[serde(serialize_with = "serialize_model")]
            current: &'a Model,
            calculation_inputs: &'a BTreeMap<String, CalculationInput>,
        }
        let mut files = vec![
            (
                "report.schema.json",
                include_str!("report.schema.json").replace("\r\n", "\n"),
            ),
            ("data/sources.json", json_text(&self.sources)?),
            (
                "data/model.json",
                json_text(Models {
                    current: self.model,
                    calculation_inputs: &self.inputs,
                })?,
            ),
            (
                "data/methods.json",
                include_str!("methods.json").replace("\r\n", "\n"),
            ),
            (
                "data/diagnostics.json",
                json_text(
                    json!({"current":self.diagnostics,"at_project_save":self.saved_diagnostics}),
                )?,
            ),
        ];
        let coverage = self.coverage();
        files.push(("data/coverage.json", json_text(&coverage)?));
        if self.options.checks {
            files.push(("data/checks.json", json_text(&self.checks)?));
        }
        if self.options.drift {
            files.push(("data/drift.json", json_text(&self.drift)?));
        }
        if self.options.metrics {
            files.push(("data/metrics.json", json_text(&self.metrics)?));
        }
        if self.options.holding {
            files.push(("data/holding.json", json_text(&self.holding)?));
        }
        let mut readme="# SEPIKA　電子計算書（抜粋）\n\n[版情報と収録範囲](manifest.json) ・ [算出方法と単位](data/methods.json)\n\n".to_string();
        let mut chapters = Vec::new();
        for (path, data, write_chapter) in [
            (
                "markdown/00_計算概要.md",
                "sources",
                Self::overview as fn(&Self, &mut String),
            ),
            ("markdown/02_使用構造材料.md", "model", Self::materials),
            ("markdown/04_構造計算モデル.md", "model", Self::structure),
            ("markdown/05_荷重・外力.md", "model", Self::loads),
            ("markdown/07_断面検定.md", "checks", Self::sections),
            ("markdown/08_床板・二次部材.md", "checks", Self::floor),
            ("markdown/10_層間変形角.md", "drift", Self::drifts),
            (
                "markdown/11_剛性率・偏心率等.md",
                "metrics",
                Self::story_metrics,
            ),
            ("markdown/12_保有水平耐力.md", "holding", Self::capacity),
            ("markdown/13_計算診断.md", "diagnostics", Self::diagnoses),
        ] {
            if !files
                .iter()
                .any(|(file, _)| *file == format!("data/{data}.json"))
            {
                continue;
            }
            let title = path
                .trim_start_matches("markdown/")
                .trim_end_matches(".md")
                .replace('_', "　");
            let mut chapter=format!("# {title}\n\n[目次](../README.md) ・ [JSON](../data/{data}.json) ・ [実行記録](../data/sources.json) ・ [方法と単位](../data/methods.json)\n\n");
            write_chapter(self, &mut chapter);
            writeln!(readme, "- [{title}]({path}) ・ [JSON](data/{data}.json)").unwrap();
            chapters.push(json!({"markdown":path,"data":format!("data/{data}.json")}));
            files.push((path, chapter));
        }
        let path = "markdown/記載事項一覧.md";
        let mut table=format!("# 記載事項一覧　{}\n\n[目次](../README.md) ・ [JSON](../data/coverage.json)\n\nX {} ／ Y {}。適用条件と別途資料は設計者が確認してください。数値の記録状況と検定の合否は独立しています。取得元は入＝入力、算＝計算、設＝設計者、別＝別途資料です。\n\n|ID|明示事項|節|取得元|X|Y|\n|---|---|---|---|---|---|\n",coverage::CATALOG_VERSION,self.options.route_x.label(),self.options.route_y.label());
        for item in &coverage {
            let cell = |r: &coverage::Coverage<'_>| {
                let mut result = String::new();
                if r.in_route.is_none() {
                    result.push_str("適用未確認・");
                }
                if let Some(file) = r.file {
                    write!(result, "[{}](../data/{file}.json)", r.status).unwrap();
                } else {
                    result.push_str(r.status);
                }
                if !r.gaps.is_empty() {
                    write!(result, "　{}", text(&r.gaps.join("、"))).unwrap();
                }
                result
            };
            writeln!(
                table,
                "|{}|{}|{}|{}|{}|{}|",
                item.id,
                text(item.description),
                item.section,
                item.origin,
                cell(&item.x),
                cell(&item.y)
            )
            .unwrap();
        }
        files.push((path, table));
        chapters.push(json!({"markdown":path,"data":"data/coverage.json"}));
        writeln!(
            readme,
            "- [記載事項一覧]({path}) ・ [JSON](data/coverage.json)"
        )
        .unwrap();
        readme.push_str("\n申請図書の充足・計算ルートの成立・設計者確認は未確認です。図面、添付資料と抜粋対象外の章は収録していません。\n\n入力は生成時と計算時を分けています。根拠IDから同じ章のJSONへ進み、source_id → sources.id → snapshot_id → model.calculation_inputs の順で参照します。検定は検定時の断面・配筋を使用し、荷重別の応力源は load → loads.key → source_id で参照します。部材・断面・材料のIDは各入力内で照合します。記号 — は記録なし、未算定または適用なしです。\n");
        files.push(("README.md", readme));
        let mut paths: Vec<_> = files.iter().map(|f| f.0).collect();
        paths.push("manifest.json");
        files.push(("manifest.json",json_text(json!({
            "schema":"report.schema.json","schema_version":2,"catalog_version":coverage::CATALOG_VERSION,"options":self.options,"report_id":self.id,"revision":1,"generated_unix_ms":self.generated_unix_ms,"timezone":"UTC",
            "program":"SEPIKA","version":env!("CARGO_PKG_VERSION"),"input":self.input,"scope":"excerpt","files":paths,
            "legal_review":"unverified","designer_review":"unreviewed","building":null,
            "gaps":self.gaps,"chapters":chapters
        }))?));
        Ok(files)
    }

    fn overview(&self, out: &mut String) {
        writeln!(out,"計算書ID {}　初版　SEPIKA {}\n\nプロジェクト {}　編集世代 {}\n\n法令適用・設計者確認は未確認です。物件名・設計者は未収録です。\n\n|工程|範囲|状態|診断件数|\n|---|---|---|---:|",self.id,env!("CARGO_PKG_VERSION"),text(&self.input.project),self.input.generation).unwrap();
        for s in &self.diagnostics {
            writeln!(
                out,
                "|{}|{}|{}|{}|",
                s.stage.label(),
                text(&s.label),
                s.status.label(),
                s.rows.len()
            )
            .unwrap();
        }
        writeln!(
            out,
            "\n[記載事項一覧](記載事項一覧.md)　照合用ルート X {} ／ Y {}",
            self.options.route_x.label(),
            self.options.route_y.label()
        )
        .unwrap();
        for (selected, label) in [
            (self.options.checks, "断面検定・床板等"),
            (self.options.drift, "層間変形角"),
            (self.options.metrics, "剛性率・偏心率等"),
            (self.options.holding, "保有水平耐力"),
        ] {
            if !selected {
                writeln!(out, "\n抜粋対象外　{label}").unwrap();
            }
        }
        out.push_str("\n## 記録の不足と既知の超過\n\n");
        for gap in &self.gaps {
            writeln!(out, "- {}", text(gap)).unwrap();
        }
        for row in &self.drift {
            if row.reason.is_some() || row.ok == Some(false) || !row.separate_checks.is_empty() {
                writeln!(
                    out,
                    "- [{} {:?}](10_層間変形角.md)　{} {} {}",
                    text(&row.story),
                    row.direction,
                    verdict(row.ok),
                    text(row.reason.as_deref().unwrap_or("")),
                    text(&row.separate_checks.join("、"))
                )
                .unwrap();
            }
        }
        for load in &self.checks.loads {
            if let Some(reason) = &load.reason {
                writeln!(
                    out,
                    "- [検定 {}](07_断面検定.md)　{}",
                    text(&load.name),
                    text(reason)
                )
                .unwrap();
            }
        }
        for p in &self.checks.positions {
            if p.reason.is_some() || p.ok == Some(false) {
                writeln!(
                    out,
                    "- [部材 #{} ξ={}](07_断面検定.md)　{} {}　{}",
                    p.member.0,
                    p.xi,
                    verdict(p.ok),
                    text(p.reason.unwrap_or("")),
                    p.evidence_id
                )
                .unwrap();
            }
        }
        for c in &self.checks.additional {
            if c.record.ok != Some(true) {
                writeln!(
                    out,
                    "- [{}](07_断面検定.md)　{}　{}",
                    text(&c.record.label),
                    assessment(c.record.assessment),
                    c.record.evidence_id
                )
                .unwrap();
            }
        }
        for r in &self.metrics.rows {
            if r.metric.rs_ok != Some(true) || r.metric.re_ok != Some(true) {
                writeln!(
                    out,
                    "- [{} {:?}](11_剛性率・偏心率等.md)　Rs {}、Re {}",
                    text(&r.metric.name),
                    r.direction,
                    criterion(r.metric.rs_ok),
                    criterion(r.metric.re_ok)
                )
                .unwrap();
            }
        }
        for r in self.holding.iter().filter_map(|h| h.record) {
            if let Some(e) = &r.details.evaluation {
                for l in &e.layers {
                    if let Ok((_, c)) = &l.comparison {
                        if !c.ok {
                            writeln!(out,"- [{:?}{} 層{}](12_保有水平耐力.md)　評価点で耐力不足　Qu {} N、Qun {} N",r.direction,r.sign.label(),l.layer+1,c.qu_n,c.qun_n).unwrap();
                        }
                    }
                }
            }
        }
        out.push_str("\n[全診断](13_計算診断.md)に各工程の状態と発生箇所を示します。記載がない場合も全体の適合を意味しません。\n");
    }
    fn materials(&self, out: &mut String) {
        out.push_str("生成時入力。計算時の材料は各実行の入力記録を参照してください。\n\n|ID|名称|区分|E (N/mm²)|ν|Fc (N/mm²)|fy (N/mm²)|\n|---|---|---|---:|---:|---:|---:|\n");
        for m in &self.model.materials {
            writeln!(
                out,
                "|{}|{}|{:?}|{}|{}|{}|{}|",
                m.id.0,
                text(&m.name),
                m.category,
                m.young,
                m.poisson,
                value(m.fc),
                value(m.fy)
            )
            .unwrap();
        }
    }
    fn structure(&self, out: &mut String) {
        out.push_str("生成時入力。全体座標系。配筋、拘束、部材端の条件はJSONを参照してください。\n\n|階ID|階名|FL (mm)|SL−FL (mm)|地震用重量 (N)|\n|---|---|---:|---:|---:|\n");
        for s in &self.model.stories {
            writeln!(
                out,
                "|{}|{}|{}|{}|{}|",
                s.id.0,
                text(&s.name),
                value(s.elevation),
                value(s.sl_offset_mm),
                value(s.seismic_weight)
            )
            .unwrap();
        }
        out.push_str("\n|節点ID|X (mm)|Y (mm)|Z (mm)|階ID|\n|---|---:|---:|---:|---|\n");
        for n in &self.model.nodes {
            let [x, y, z] = n.coord;
            writeln!(
                out,
                "|{}|{x}|{y}|{z}|{}|",
                n.id.0,
                value(n.story.map(|s| s.0))
            )
            .unwrap();
        }
        out.push_str("\n|部材ID|種類|節点ID|断面ID|\n|---|---|---|---|\n");
        for e in &self.model.elements {
            writeln!(
                out,
                "|{}|{:?}|{:?}|{}|",
                e.id.0,
                e.kind,
                e.nodes.iter().map(|n| n.0).collect::<Vec<_>>(),
                value(e.section.map(|s| s.0))
            )
            .unwrap();
        }
        out.push_str("\n|断面ID|符号|幅 (mm)|せい (mm)|主材料ID|主筋材料ID|補強筋材料ID|\n|---|---|---:|---:|---|---|---|\n");
        for s in &self.model.sections {
            writeln!(
                out,
                "|{}|{}|{}|{}|{}|{}|{}|",
                s.id.0,
                text(&s.name),
                s.width,
                s.depth,
                value(s.material.map(|m| m.0)),
                value(s.rebar_material.map(|m| m.0)),
                value(s.shear_rebar_material.map(|m| m.0))
            )
            .unwrap();
        }
    }
    fn loads(&self, out: &mut String) {
        out.push_str("生成時入力。節点・部材荷重の明細はJSONを参照してください。\n\n|ケースID|名称|種類|節点荷重数|部材荷重数|\n|---|---|---|---:|---:|\n");
        for c in &self.model.load_cases {
            writeln!(
                out,
                "|{}|{}|{:?}|{}|{}|",
                c.id.0,
                text(&c.name),
                c.kind,
                c.nodal.len(),
                c.member.len()
            )
            .unwrap();
        }
        out.push_str("\n|組合せID|名称|ケースID × 入力係数|用途|\n|---|---|---|---|\n");
        for c in &self.model.combinations {
            writeln!(
                out,
                "|{}|{}|{}|{}|",
                c.id.0,
                text(&c.name),
                c.terms
                    .iter()
                    .map(|(id, k)| format!("{} × {k}", id.0))
                    .collect::<Vec<_>>()
                    .join("、"),
                if c.display_only {
                    "表示専用"
                } else {
                    "検定対象"
                }
            )
            .unwrap();
        }
        out.push_str("\n|検定に使用した組合せ|ケース × 実効係数|応力源の実行ID|\n|---|---|---|\n");
        for s in &self.sources {
            for t in &s.terms {
                writeln!(
                    out,
                    "|{:?} {}|{:?} × {}|{}|",
                    s.kind,
                    text(s.name.as_deref().unwrap_or("")),
                    t.case,
                    t.factor,
                    t.source_id
                )
                .unwrap();
            }
        }
    }
    fn drifts(&self, out: &mut String) {
        out.push_str("標準地震ケース。θ = δ / h。δ は上下SL節点の水平変位差の絶対値、h はFL間高さです。1/200 との比較は解析時の記録です。\n\n|階|方向|範囲|最大位置|δ (mm)|h (mm)|θ|限度|判定|理由・別途照査|根拠ID|\n|---|---|---|---|---:|---:|---:|---:|---|---|---|\n");
        for d in &self.drift {
            writeln!(
                out,
                "|{}|{:?}|{}|{}|{}|{}|{}|{}|{}|{} {}|{}|",
                text(&d.story),
                d.direction,
                match d.above_ground {
                    Some(true) => "地上",
                    Some(false) => "地下・参考",
                    None => "—",
                },
                text(d.target_label.as_deref().unwrap_or("—")),
                value(d.displacement_mm),
                value(d.height_mm),
                value(d.angle),
                value(d.limit),
                verdict(d.ok),
                text(d.reason.as_deref().unwrap_or("")),
                text(&d.separate_checks.join("、")),
                d.evidence_id
            )
            .unwrap();
        }
        if self.drift.is_empty() {
            out.push_str("\n上下階を特定できません。\n");
        }
    }
    fn sections(&self, out: &mut String) {
        out.push_str("[検定時の断面・配筋・材料](../data/model.json) ・ [荷重](05_荷重・外力.md)\n\n|荷重|名称|荷重状態|記録|理由|\n|---|---|---|---|---|\n");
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
            writeln!(
                out,
                "|{:?}|{}|{}|{}|{}|",
                l.key,
                text(&l.name),
                state,
                status,
                text(l.reason.as_deref().unwrap_or(""))
            )
            .unwrap();
        }
        if self.checks.positions.is_empty() {
            out.push_str(
                "\n位置別の記録はありません。[計算概要](00_計算概要.md)を参照してください。\n",
            );
        }
        if !self.checks.reference_only.is_empty() {
            out.push_str("\n## 参考検定比（総合判定には使用しません）\n\n|荷重|部材ID|ξ|項目|参考値|数値根拠|\n|---|---|---:|---|---:|---|\n");
            for r in &self.checks.reference_only {
                for c in &r.check.components {
                    writeln!(
                        out,
                        "|{:?}|{}|{}|{}|{}|{}|",
                        r.load,
                        r.member.0,
                        r.xi,
                        c.kind.label(),
                        c.ratio,
                        text(&c.detail)
                    )
                    .unwrap();
                }
            }
        }
        for p in &self.checks.positions {
            writeln!(
                out,
                "\n## 部材 #{}　断面 #{}　ξ={}　{:?}",
                p.member.0,
                value(p.section.map(|s| s.0)),
                p.xi,
                p.load
            )
            .unwrap();
            writeln!(
                out,
                "\n{}　検定比 {}　{}　{}\n\n{}　{}",
                text(&p.evidence_id),
                value(p.ratio),
                verdict(p.ok),
                text(p.reason.unwrap_or("")),
                text(p.basis),
                text(p.detail)
            )
            .unwrap();
            out.push_str("\n|検定項目|検定比|判定|最大|比較値|根拠ID|数値根拠|\n|---|---:|---|---|---|---|---|\n");
            for c in &p.components {
                let mark = match (c.governing, p.envelope_incomplete) {
                    (true, true) => "算定済み最大・支配未確定",
                    (true, false) => "支配",
                    _ => "",
                };
                writeln!(
                    out,
                    "|{}|{}|{}|{}|{}|{}|{}|",
                    c.kind.label(),
                    value(c.ratio),
                    c.reason.unwrap_or(verdict(c.ok)),
                    mark,
                    comparison(c.section_check),
                    text(&c.evidence_id),
                    text(c.detail)
                )
                .unwrap();
            }
        }
        out.push_str("\n## 接合部・耐力壁\n\n|荷重|対象|検定比|判定|根拠・理由|根拠ID|\n|---|---|---:|---|---|---|\n");
        for item in &self.checks.additional {
            let r = item.record;
            let detail = match item.outcome {
                sepika_design_jp::CheckOutcome::Skipped { reason } => reason.clone(),
                sepika_design_jp::CheckOutcome::Checked(v) => format!("{}　{}", v.basis, v.detail),
            };
            writeln!(
                out,
                "|{}|{}|{}|{} {}|{}|{}|",
                r.load
                    .as_ref()
                    .map_or_else(|| "荷重指定なし".into(), |l| format!("{l:?}")),
                text(&r.label),
                value(r.ratio),
                assessment(r.assessment),
                criterion(r.ok),
                text(&detail),
                r.evidence_id
            )
            .unwrap();
        }
    }

    fn floor(&self, out: &mut String) {
        out.push_str("床板・小梁・間柱の記録。荷重と支持条件は個別に確認してください。\n\n");
        for (id, s) in self.checks.slabs {
            writeln!(
                out,
                "- 床板 #{}　スパン {} mm、設計曲げモーメント {} N·mm/mm、必要鉄筋量 {} mm²/m",
                id.0, s.span, s.moment, s.as_req_per_m
            )
            .unwrap();
        }
        for (_, target, s) in self.checks.secondary_members {
            writeln!(
                out,
                "- {target:?}　スパン {} mm、曲げ {} N·mm、せん断 {} N、曲げ検定比 {}　{}",
                s.span,
                s.m_max,
                s.q_max,
                s.bending_ratio,
                if s.unchecked { "未検定あり" } else { "" }
            )
            .unwrap();
        }
        if self.checks.secondary_members.is_empty() && self.checks.slabs.is_empty() {
            out.push_str("記録なし\n");
        }
    }

    fn story_metrics(&self, out: &mut String) {
        out.push_str("標準地震ケース。Rs・Re の判定は計算時の比較結果です。参考値は判定に使いません。\n\n|階|方向|範囲|Rs|Rsの比較|Re|Reの比較|参考Re|Fes|根拠ID|\n|---|---|---|---|---|---|---|---|---|---|\n");
        let number = |v: &Result<f64, String>| match v {
            Ok(x) => x.to_string(),
            Err(e) => text(e),
        };
        for r in &self.metrics.rows {
            let m = &r.metric;
            writeln!(
                out,
                "|{}|{:?}|{}|{}|{}|{}|{}|{}|{}|{}|",
                text(&m.name),
                r.direction,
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
            )
            .unwrap();
        }
        if self.metrics.rows.is_empty() {
            out.push_str("\n記録なし\n");
        }
    }

    fn capacity(&self, out: &mut String) {
        out.push_str("層番号は下から1始まり（JSONの layer は0始まり）。評価点の比較結果と設計採用を分けて示します。\n");
        for h in &self.holding {
            writeln!(out, "\n## {:?}方向 {}\n", h.direction, h.sign.label()).unwrap();
            let Some(r) = h.record else {
                writeln!(out, "{}", text(h.missing.as_deref().unwrap_or("記録なし"))).unwrap();
                continue;
            };
            let status = r.reason.as_ref().map_or_else(
                || "採用".to_owned(),
                |reason| format!("採用保留・算定不能　{}", text(reason)),
            );
            writeln!(out, "{}　{}\n", r.evidence_id, status).unwrap();
            if let Some(e) = &r.details.evaluation {
                for (name, p) in [("Ds判定用", &e.ds), ("保有耐力比較用", &e.capacity)] {
                    writeln!(
                        out,
                        "- {name}　実行 {}　step {}　{}　部材応答 {} 件・ヒンジ事象 {} 件",
                        text(&p.run_id),
                        p.step,
                        text(&p.selection_reason),
                        p.members.len(),
                        p.hinges.len()
                    )
                    .unwrap();
                }
                writeln!(out, "\nDs判定用の崩壊形　{:?}\n", e.ds_mechanism).unwrap();
                out.push_str("|層|種別|Ds|Fes|Qu (N)|Qud (N)|Qun (N)|評価点の比較|\n|---|---|---|---|---|---|---|---|\n");
                for l in &e.layers {
                    match &l.comparison {
                        Ok((rank, c)) => writeln!(
                            out,
                            "|{}|{rank:?}|{}|{}|{}|{}|{}|{}|",
                            l.layer + 1,
                            c.ds,
                            c.shape.fes(),
                            c.qu_n,
                            c.qud_n,
                            c.qun_n,
                            if c.ok {
                                "必要耐力以上"
                            } else {
                                "耐力不足"
                            }
                        ),
                        Err(reason) => {
                            writeln!(out, "|{}|—|—|—|—|—|—|{}|", l.layer + 1, text(reason))
                        }
                    }
                    .unwrap();
                }
            }
            for note in &r.notes {
                writeln!(out, "\n- {}", text(note)).unwrap();
            }
        }
    }

    fn diagnoses(&self, out: &mut String) {
        for (label, sections) in [
            ("現在の記録", self.diagnostics.as_slice()),
            ("プロジェクト保存時の記録（履歴）", self.saved_diagnostics),
        ] {
            writeln!(out, "## {label}\n").unwrap();
            if sections.is_empty() {
                out.push_str("記録なし\n\n");
            }
            for s in sections {
                writeln!(
                    out,
                    "### {} {}　{}\n",
                    s.stage.label(),
                    text(&s.label),
                    s.status.label()
                )
                .unwrap();
                for g in &s.rows {
                    let d = &g.diagnostic;
                    writeln!(
                        out,
                        "- {} {} {} {}　{}（{}件、step {}、最大比 {}）",
                        g.level(),
                        text(&d.code),
                        text(&g.target_label()),
                        text(d.position.as_deref().unwrap_or("")),
                        text(&d.message),
                        g.occurrences,
                        g.step_list(),
                        value(g.peak_ratio)
                    )
                    .unwrap();
                }
                out.push('\n');
            }
        }
    }
}
