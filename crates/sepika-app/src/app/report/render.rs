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
        _ => "数値根拠を参照".into(),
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
            ("data/checks.json", json_text(&self.checks)?),
            ("data/drift.json", json_text(&self.drift)?),
            (
                "data/diagnostics.json",
                json_text(
                    json!({"current":self.diagnostics,"at_project_save":self.saved_diagnostics}),
                )?,
            ),
        ];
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
            ("markdown/07_RC大梁検定.md", "checks", Self::beams),
            ("markdown/10_層間変形角.md", "drift", Self::drifts),
            ("markdown/13_計算診断.md", "diagnostics", Self::diagnoses),
        ] {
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
        readme.push_str("\n申請図書の充足・計算ルート・設計者確認は未確認です。第1・3・6・8・9・11・12章、図面、添付資料と他部材の検定は収録していません。\n\n入力は生成時と計算時を分けています。根拠IDから同じ章のJSONへ進み、source_id → sources.id → snapshot_id → model.calculation_inputs の順で参照します。検定は検定時の断面・配筋を使用し、荷重別の応力源は load → loads.key → source_id で参照します。部材・断面・材料のIDは各入力内で照合します。記号 — は記録なし、未算定または適用なしです。\n");
        files.push(("README.md", readme));
        let mut paths: Vec<_> = files.iter().map(|f| f.0).collect();
        paths.push("manifest.json");
        files.push(("manifest.json",json_text(json!({
            "schema":"report.schema.json","schema_version":1,"report_id":self.id,"revision":1,"generated_unix_ms":self.generated_unix_ms,"timezone":"UTC",
            "program":"SEPIKA","version":env!("CARGO_PKG_VERSION"),"input":self.input,"scope":"excerpt","files":paths,
            "legal_review":"unverified","designer_review":"unreviewed","route":null,"building":null,
            "gaps":self.gaps,"chapters":chapters
        }))?));
        Ok(files)
    }

    fn overview(&self, out: &mut String) {
        writeln!(out,"計算書ID {}　初版　SEPIKA {}\n\nプロジェクト {}　編集世代 {}\n\n法令適用・設計者確認は未確認です。物件名・設計者・計算ルートは未収録です。\n\n|工程|範囲|状態|診断件数|\n|---|---|---|---:|",self.id,env!("CARGO_PKG_VERSION"),text(&self.input.project),self.input.generation).unwrap();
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
                    "- [検定 {}](07_RC大梁検定.md)　{}",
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
                    "- [RC大梁 #{} ξ={}](07_RC大梁検定.md)　{} {}　{}",
                    p.member.0,
                    p.xi,
                    verdict(p.ok),
                    text(p.reason.unwrap_or("")),
                    p.evidence_id
                )
                .unwrap();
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
    fn beams(&self, out: &mut String) {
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
                p.member.0, p.section.0, p.xi, p.load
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
