use super::*;
use serde_json::json;

fn json_text(data: impl Serialize) -> Result<String, String> {
    Ok(serde_json::to_string_pretty(&data).map_err(|e| e.to_string())? + "\n")
}

impl Report<'_> {
    pub(super) fn files(&self) -> Result<Vec<(String, String)>, String> {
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
        if self.options.analysis {
            files.push(("data/analysis.json", json_text(&self.analysis)?));
        }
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
        let header = html::Header {
            generation: self.input.generation,
            route_x: self.options.route_x.label(),
            route_y: self.options.route_y.label(),
        };
        files.push(("index.html", html::page(&header, &chapters, None, &index)));
        let mut contents = Vec::new();
        for c in &chapters {
            files.push((c.markdown, markdown::render(c, &index)));
            files.push((c.html, html::page(&header, &chapters, Some(c), &index)));
            contents.push(json!({"markdown":c.markdown,"html":c.html,"data":c.data}));
        }
        files.push(("README.md", markdown::readme(&chapters)));
        let figures = chapters
            .iter()
            .flat_map(document::Chapter::figures)
            .collect::<Vec<_>>();
        files.push((
            "data/figures.json",
            json_text(json!({"report_id":self.id,"unit":"mm","figures":figures}))?,
        ));
        let mut files = files
            .into_iter()
            .map(|(path, data)| (path.to_owned(), data))
            .collect::<Vec<_>>();
        for f in figures {
            files.push((f.file.clone(), svg::render(f, &index, "../../")));
        }
        let mut paths: Vec<_> = files.iter().map(|f| f.0.as_str()).collect();
        paths.push("manifest.json");
        files.push(("manifest.json".into(),json_text(json!({
            "schema":"report.schema.json","schema_version":SCHEMA_VERSION,"entry":"index.html","references":"data/references.json","figures":"data/figures.json","catalog_version":coverage::CATALOG_VERSION,"options":self.options,"report_id":self.id,"revision":1,"generated_unix_ms":self.generated_unix_ms,"timezone":"UTC",
            "program":"SEPIKA","version":env!("CARGO_PKG_VERSION"),"input":self.input,"scope":"excerpt","files":paths,
            "legal_review":"unverified","designer_review":"unreviewed","building":null,
            "gaps":self.gaps,"chapters":contents
        }))?));
        Ok(files)
    }
}
