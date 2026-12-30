use super::*;
use serde_json::json;
use std::path::Path;

#[derive(Clone, Copy, Default, PartialEq, Eq)]
pub enum ReportFormat {
    #[default]
    Electronic,
    Pdf,
    Combined,
}

#[derive(Clone, Copy, Default, PartialEq, Eq, Serialize)]
pub struct PrintOptions {
    pub pages_per_volume: Option<std::num::NonZeroUsize>,
    pub a3: bool,
    pub binding_margin: bool,
}

impl ReportFormat {
    pub fn is_zip(self, print: PrintOptions) -> bool {
        self != Self::Pdf || print.pages_per_volume.is_some()
    }
}

/// 出力開始時点の文書。編集中のモデル・結果への参照を保持しない。
pub struct ReportSnapshot {
    id: String,
    input: InputReference,
    notes: Vec<String>,
    options: ReportOptions,
    info: ReportInfo,
    print: PrintOptions,
    format: ReportFormat,
    chapters: Vec<document::Chapter>,
    electronic: Option<Electronic>,
}

struct Electronic {
    cover: String,
    files: Vec<(&'static str, String)>,
    manifest: serde_json::Value,
}

pub struct ReportOutput {
    pub input: InputReference,
    pub notes: Vec<String>,
    files: Vec<(String, String)>,
    #[cfg(not(target_arch = "wasm32"))]
    layout: Option<sepika_pdf::Layout>,
    #[cfg(not(target_arch = "wasm32"))]
    pdf_names: Vec<String>,
    #[cfg(not(target_arch = "wasm32"))]
    zip: bool,
}

impl App {
    pub fn report_snapshot(
        &self,
        options: ReportOptions,
        format: ReportFormat,
        print: PrintOptions,
    ) -> Result<ReportSnapshot, String> {
        let report = Report::collect_with(self, options)?;
        report.snapshot(format, print)
    }
}

fn json_text(data: impl Serialize) -> Result<String, String> {
    Ok(serde_json::to_string_pretty(&data).map_err(|e| e.to_string())? + "\n")
}

impl Report<'_> {
    #[cfg(test)]
    pub(super) fn files(&self) -> Result<BTreeMap<String, String>, String> {
        Ok(self
            .snapshot(ReportFormat::Electronic, PrintOptions::default())?
            .generate()?
            .files
            .into_iter()
            .collect())
    }

    fn snapshot(
        &self,
        format: ReportFormat,
        print: PrintOptions,
    ) -> Result<ReportSnapshot, String> {
        let (chapters, coverage) = self.chapters()?;
        let electronic = if format == ReportFormat::Pdf {
            None
        } else {
            Some(self.electronic(&coverage)?)
        };
        Ok(ReportSnapshot {
            id: self.id.clone(),
            input: self.input.clone(),
            notes: std::iter::once(format!(
                "計算書 {}　収録した計算記録 {} 件",
                self.id,
                self.sources.len()
            ))
            .chain(self.summary())
            .chain(
                coverage
                    .iter()
                    .filter(|r| r.in_scope && r.needs_review())
                    .map(|r| {
                        format!(
                            "要確認 {}　{}　X {} ／ Y {}",
                            r.id, r.description, r.x.status, r.y.status
                        )
                    }),
            )
            .collect(),
            options: self.options,
            info: self.info.clone(),
            print,
            format,
            chapters,
            electronic,
        })
    }

    fn electronic(&self, coverage: &[ReportRequirement]) -> Result<Electronic, String> {
        #[derive(Serialize)]
        struct Models<'a> {
            #[serde(serialize_with = "serialize_model")]
            current: &'a Model,
            preparation: Option<&'a sepika_job::preparation_result::PreparationResult>,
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
                    preparation: self.preparation,
                    calculation_inputs: &self.inputs,
                })?,
            ),
            ("data/methods.json", METHODS_JSON.replace("\r\n", "\n")),
            (
                "data/diagnostics.json",
                json_text(
                    json!({"current":self.diagnostics,"at_project_save":self.saved_diagnostics}),
                )?,
            ),
        ];
        files.push(("data/report_info.json", json_text(self.info)?));
        files.push(("data/coverage.json", json_text(coverage)?));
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

        let manifest = json!({
            "schema":"report.schema.json","schema_version":SCHEMA_VERSION,"entry":"index.html","references":"data/references.json","figures":"data/figures.json","report_info":"data/report_info.json",
            "catalog_version":coverage::CATALOG_VERSION,"options":self.options,"report_id":self.id,"revision":self.info.revision,"generated_unix_ms":self.generated_unix_ms,"timezone":"UTC",
            "program":"SEPIKA","version":env!("CARGO_PKG_VERSION"),"input":self.input,"scope":"excerpt",
            "legal_review":"unverified","designer_review":"unreviewed","building":self.info.building,
            "gaps":self.gaps
        });
        Ok(Electronic {
            cover: html::cover(self.model, self.info),
            files,
            manifest,
        })
    }
}

impl ReportSnapshot {
    /// 組版・掲載先の照合が完了するまで保存先には触れない。
    pub fn generate(self) -> Result<ReportOutput, String> {
        #[cfg(target_arch = "wasm32")]
        if self.format != ReportFormat::Electronic {
            return Err("ブラウザでは電子版のみ作成できます".into());
        }
        #[cfg(target_arch = "wasm32")]
        let pages: Option<pdf::Pages> = None;
        let chapters = &self.chapters;
        let index = links::Index::build(&self.id, chapters)?;
        #[cfg(not(target_arch = "wasm32"))]
        let layout = if self.format == ReportFormat::Electronic {
            None
        } else {
            let document = pdf::print_document(
                chapters,
                &index,
                self.input.generation,
                self.options,
                &self.info,
                self.print,
            );
            Some(sepika_pdf::layout(&document)?)
        };
        #[cfg(not(target_arch = "wasm32"))]
        let pages = layout
            .as_ref()
            .map(|l| pdf::Pages::build(l, &index))
            .transpose()?;
        #[cfg(not(target_arch = "wasm32"))]
        let pdf_names = pages
            .as_ref()
            .map(|p| p.documents.iter().map(|d| d.file.clone()).collect())
            .unwrap_or_default();
        let zip = self.format.is_zip(self.print);
        let files = if let Some(electronic) = self.electronic {
            let header = html::Header {
                generation: self.input.generation,
                revision: self.info.revision,
                route_x: self.options.route_x.label(),
                route_y: self.options.route_y.label(),
                pages: pages.as_ref(),
            };
            electronic.finish(chapters, &index, header, self.print)?
        } else if zip {
            vec![("data/pages.json".into(), json_text(&pages)?)]
        } else {
            Vec::new()
        };
        Ok(ReportOutput {
            input: self.input,
            notes: self.notes,
            files,
            #[cfg(not(target_arch = "wasm32"))]
            layout,
            #[cfg(not(target_arch = "wasm32"))]
            pdf_names,
            #[cfg(not(target_arch = "wasm32"))]
            zip,
        })
    }
}

impl Electronic {
    fn finish(
        self,
        chapters: &[document::Chapter],
        index: &links::Index<'_>,
        header: html::Header<'_>,
        print: PrintOptions,
    ) -> Result<Vec<(String, String)>, String> {
        let Self {
            cover,
            mut files,
            mut manifest,
        } = self;
        files.push(("data/references.json", json_text(index)?));
        files.push((
            "assets/report.css",
            include_str!("assets/report.css").replace("\r\n", "\n"),
        ));
        files.push((
            "assets/report.js",
            include_str!("assets/report.js").replace("\r\n", "\n"),
        ));
        files.push((
            "index.html",
            html::page(&header, chapters, None, index, &cover),
        ));
        let mut contents = Vec::new();
        for c in chapters {
            files.push((c.markdown, markdown::render(c, index)));
            files.push((c.html, html::page(&header, chapters, Some(c), index, "")));
            contents.push(json!({"markdown":c.markdown,"html":c.html,"data":c.data}));
        }
        files.push(("README.md", markdown::readme(chapters)));
        let figures = chapters
            .iter()
            .flat_map(document::Chapter::figures)
            .collect::<Vec<_>>();
        files.push((
            "data/figures.json",
            json_text(json!({"report_id":index.report_id,"unit":"mm","figures":figures}))?,
        ));
        let mut files = files
            .into_iter()
            .map(|(path, data)| (path.to_owned(), data))
            .collect::<Vec<_>>();
        for f in figures {
            files.push((f.file.clone(), svg::render(f, index, "../../")));
        }

        manifest["chapters"] = contents.into();
        if let Some(pages) = header.pages {
            files.push(("data/pages.json".into(), json_text(pages)?));
            manifest["pages"] = json!("data/pages.json");
            manifest["print"] = json!(print);
        }
        let mut paths: Vec<_> = files.iter().map(|f| f.0.as_str()).collect();
        if let Some(pages) = header.pages {
            paths.extend(pages.documents.iter().map(|d| d.file.as_str()));
        }
        paths.push("manifest.json");
        manifest["files"] = json!(paths);
        files.push(("manifest.json".into(), json_text(manifest)?));
        Ok(files)
    }
}

impl ReportOutput {
    #[cfg(target_arch = "wasm32")]
    pub fn electronic_archive(&self) -> Result<Vec<u8>, String> {
        sepika_io::report::report_archive(&self.files).map_err(|e| e.to_string())
    }

    pub(super) fn drawings(
        input: InputReference,
        notes: Vec<String>,
        files: Vec<(String, String)>,
    ) -> Self {
        Self {
            input,
            notes,
            files,
            #[cfg(not(target_arch = "wasm32"))]
            layout: None,
            #[cfg(not(target_arch = "wasm32"))]
            pdf_names: vec![],
            #[cfg(not(target_arch = "wasm32"))]
            zip: true,
        }
    }

    #[cfg(not(target_arch = "wasm32"))]
    pub fn page_count(&self) -> usize {
        self.layout
            .as_ref()
            .map_or(0, sepika_pdf::Layout::page_count)
    }

    /// 通し頁は 1 始まり。PDF を含まない場合と範囲外では None。
    #[cfg(not(target_arch = "wasm32"))]
    pub fn preview_svg(&self, page: usize) -> Option<String> {
        self.layout.as_ref()?.preview(page)
    }

    pub fn save(&self, path: &Path) -> Result<(), String> {
        #[cfg(target_arch = "wasm32")]
        let bytes: Vec<(&String, Vec<u8>)> = Vec::new();
        #[cfg(not(target_arch = "wasm32"))]
        let mut bytes = Vec::new();
        #[cfg(not(target_arch = "wasm32"))]
        if let Some(layout) = &self.layout {
            for (i, name) in self.pdf_names.iter().enumerate() {
                let data = layout.pdf(i + 1)?;
                if !self.zip {
                    return sepika_io::report::save_report_pdf(path, &data)
                        .map_err(|e| e.to_string());
                }
                bytes.push((name, data));
            }
        }
        let files = self
            .files
            .iter()
            .map(|(path, data)| (path, data.as_bytes()))
            .chain(bytes.iter().map(|(path, data)| (*path, data.as_slice())))
            .collect::<Vec<_>>();
        sepika_io::report::save_report_zip(path, &files).map_err(|e| e.to_string())
    }
}
