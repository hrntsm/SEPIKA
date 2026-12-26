use super::*;
use serde_json::json;
use std::fmt::Write;

fn json_text(data: impl Serialize) -> Result<String, String> {
    Ok(serde_json::to_string_pretty(&data).map_err(|e| e.to_string())? + "\n")
}

impl Report<'_> {
    pub(super) fn files(&self) -> Result<Vec<(&'static str, String)>, String> {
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

        let chapters = self.chapters(&coverage)?;
        let index = links::Index::build(&self.id, &chapters)?;
        files.push(("data/references.json", json_text(&index)?));
        files.push((
            "assets/report.css",
            include_str!("assets/report.css").replace("\r\n", "\n"),
        ));
        files.push((
            "assets/report.js",
            include_str!("assets/report.js").replace("\r\n", "\n"),
        ));
        files.push(("index.html", html::page(self, &chapters, None, &index)));
        let mut readme="# SEPIKA　電子計算書（抜粋）\n\n[ブラウザーで開く](index.html) ・ [版情報と収録範囲](manifest.json) ・ [根拠索引](data/references.json) ・ [算出方法と単位](data/methods.json)\n\n".to_owned();
        let mut contents = Vec::new();
        for c in &chapters {
            files.push((c.markdown, markdown::render(c, &index)));
            files.push((c.html, html::page(self, &chapters, Some(c), &index)));
            writeln!(
                readme,
                "- [{}]({}) ・ [HTML]({}) ・ [JSON]({})",
                c.title, c.markdown, c.html, c.data
            )
            .unwrap();
            contents.push(json!({"markdown":c.markdown,"html":c.html,"data":c.data}));
        }
        readme.push_str("\n申請図書の充足・計算ルートの成立・設計者確認は未確認です。図面、添付資料と抜粋対象外の章は収録していません。\n\n入力は生成時と計算時を分けています。根拠IDから同じ章のJSONへ進み、source_id → sources.id → snapshot_id → model.calculation_inputs の順で参照します。検定は検定時の断面・配筋を使用し、荷重別の応力源は load → loads.key → source_id で参照します。部材・断面・材料のIDは各入力内で照合します。記号 — は記録なし、未算定または適用なしです。\n");
        files.push(("README.md", readme));
        let mut paths: Vec<_> = files.iter().map(|f| f.0).collect();
        paths.push("manifest.json");
        files.push(("manifest.json",json_text(json!({
            "schema":"report.schema.json","schema_version":3,"entry":"index.html","references":"data/references.json","catalog_version":coverage::CATALOG_VERSION,"options":self.options,"report_id":self.id,"revision":1,"generated_unix_ms":self.generated_unix_ms,"timezone":"UTC",
            "program":"SEPIKA","version":env!("CARGO_PKG_VERSION"),"input":self.input,"scope":"excerpt","files":paths,
            "legal_review":"unverified","designer_review":"unreviewed","building":null,
            "gaps":self.gaps,"chapters":contents
        }))?));
        Ok(files)
    }
}
