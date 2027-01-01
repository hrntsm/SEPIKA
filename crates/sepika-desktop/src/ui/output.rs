use super::*;
use crate::project::{Output, OutputKind};
#[cfg(windows)]
use sepika_app::app::ReportFormat;
use sepika_app::app::{ReportOutput, ReportRoute};
use std::sync::Arc;

#[derive(Clone, Copy, PartialEq)]
pub(super) enum Cmd {
    Show(OutputKind),
    #[cfg(windows)]
    Format(ReportFormat),
    Route(bool),
    Analysis,
    Checks,
    Drift,
    Metrics,
    Holding,
    #[cfg(windows)]
    Size,
    #[cfg(windows)]
    Binding,
    Inspect,
    Generate,
    Save,
}

impl Output {
    fn update(&mut self, cmd: Cmd) {
        let o = &mut self.options;
        match cmd {
            Cmd::Show(kind) if kind == self.kind => return,
            Cmd::Show(kind) => self.kind = kind,
            #[cfg(windows)]
            Cmd::Format(f) => self.format = f,
            Cmd::Route(y) => {
                let route = if y { &mut o.route_y } else { &mut o.route_x };
                *route = match route {
                    ReportRoute::Unspecified => ReportRoute::Route1,
                    ReportRoute::Route1 => ReportRoute::Route2,
                    ReportRoute::Route2 => ReportRoute::Route3,
                    ReportRoute::Route3 => ReportRoute::Unspecified,
                };
            }
            Cmd::Analysis => o.analysis = !o.analysis,
            Cmd::Checks => o.checks = !o.checks,
            Cmd::Drift => o.drift = !o.drift,
            Cmd::Metrics => o.metrics = !o.metrics,
            Cmd::Holding => o.holding = !o.holding,
            #[cfg(windows)]
            Cmd::Size => self.print.a3 = !self.print.a3,
            #[cfg(windows)]
            Cmd::Binding => self.print.binding_margin = !self.print.binding_margin,
            Cmd::Inspect | Cmd::Generate | Cmd::Save => return,
        }
        self.ready = None;
        self.summary = None;
    }
    pub(super) fn description(&self) -> String {
        let o = self.options;
        let kind = match self.kind {
            OutputKind::Report => {
                format!("計算書　X {} ／ Y {}", o.route_x.label(), o.route_y.label())
            }
            OutputKind::InputSheets => return "入力図（ZIP）".into(),
            OutputKind::ResultSheets => "結果図".into(),
        };
        let report = self.kind == OutputKind::Report;
        let selected = [
            ("応力解析", o.analysis),
            ("断面検定・床", o.checks),
            ("層間変形角", report && o.drift),
            ("剛性率・偏心率等", report && o.metrics),
            ("保有水平耐力", report && o.holding),
        ];
        let chapters = selected
            .into_iter()
            .filter_map(|(name, on)| on.then_some(name))
            .collect::<Vec<_>>();
        format!("{kind}（{}）　{}", self.extension(), chapters.join(" ／ "))
    }
    fn extension(&self) -> &'static str {
        if self.kind != OutputKind::Report || self.format.is_zip(self.print) {
            "zip"
        } else {
            "pdf"
        }
    }
}

type Generate = Box<dyn FnOnce() -> Result<ReportOutput, String> + Send>;

fn generate(p: &Project) -> Result<Generate, String> {
    let cfg = &p.output;
    if cfg.kind != OutputKind::Report {
        let snapshot = if cfg.kind == OutputKind::ResultSheets {
            p.session
                .result_drawing_snapshot(cfg.options.analysis, cfg.options.checks)?
        } else {
            p.session.drawing_snapshot()
        };
        Ok(Box::new(move || snapshot.generate()))
    } else {
        let snapshot = p
            .session
            .report_snapshot(cfg.options, cfg.format, cfg.print)?;
        Ok(Box::new(move || snapshot.generate()))
    }
}

#[cfg(windows)]
pub(super) fn destination(mut path: PathBuf, ext: &str) -> Result<PathBuf, String> {
    if path.extension().is_none() {
        path.set_extension(ext);
        if path.exists() {
            return Err("拡張子を付けた保存先が既にあります。保存先を選び直してください".into());
        }
    }
    if !path
        .extension()
        .is_some_and(|x| x.eq_ignore_ascii_case(ext))
    {
        return Err(format!("保存先の拡張子は .{ext} です"));
    }
    Ok(path)
}

#[cfg(target_arch = "wasm32")]
#[wasm_bindgen::prelude::wasm_bindgen]
extern "C" {
    #[wasm_bindgen(js_name=sepikaDownloadZip)]
    pub(super) fn download_zip(data: &[u8], name: &str);
}
impl Shell {
    pub(super) fn export_action(&mut self, cmd: Cmd, cx: &mut Context<Self>) {
        if self.editor.in_progress() {
            self.log("編集中の操作を確定または取消してから出力してください".into());
            cx.notify();
            return;
        }
        self.editor = Editor::default();
        self.state.commit_pick();
        self.command.clear();
        self.state.stage = 5;
        self.state.dock = Dock::Output;
        self.dirty = true;
        cx.notify();
        let p = &mut self.state.project;
        match cmd {
            Cmd::Inspect => {
                p.output.ready = None;
                let o = p.output.options;
                let options = if p.output.kind == OutputKind::ResultSheets {
                    sepika_app::app::ReportOptions::for_drawings(o.analysis, o.checks)
                } else {
                    Ok(o)
                };
                p.output.summary = Some(options.and_then(|v| p.session.report_summary(v)));
            }
            Cmd::Generate => {
                p.output.ready = None;
                let work = match generate(p) {
                    Ok(v) => v,
                    Err(e) => {
                        p.output.ready = Some(Err(e));
                        return;
                    }
                };
                self.loading = true;
                self.log("出力内容を作成中…".into());
                let task = cx.background_executor().spawn(async move { work() });
                cx.spawn(async move |this, cx| {
                    let result = task.await;
                    let _ = this.update(cx, |sh, cx| {
                        sh.loading = false;
                        let p = &mut sh.state.project;
                        p.output.ready = Some(result.and_then(|output| {
                            if output.input != p.session.input_reference() {
                                return Err("入力変更のため出力を作り直してください".into());
                            }
                            Ok(Arc::new(output))
                        }));
                        let success = p.output.ready.as_ref().is_some_and(Result::is_ok);
                        sh.log(
                            if success {
                                "出力内容を確認して保存してください"
                            } else {
                                "Error　出力を作成できません"
                            }
                            .into(),
                        );
                        cx.notify();
                    });
                })
                .detach();
            }
            Cmd::Save => {
                let Some(Ok(output)) = &p.output.ready else {
                    return;
                };
                if output.input != p.session.input_reference() {
                    p.output.ready = Some(Err("入力変更のため出力を作り直してください".into()));
                    return;
                }
                #[cfg(windows)]
                {
                    let output = output.clone();
                    let dir = p
                        .path
                        .as_deref()
                        .and_then(|p| p.parent())
                        .map(PathBuf::from)
                        .unwrap_or_else(|| std::env::current_dir().unwrap_or_default());
                    let ext = p.output.extension();
                    let stem = match p.output.kind {
                        OutputKind::Report => "計算書",
                        OutputKind::InputSheets => "構造図",
                        OutputKind::ResultSheets => "計算結果図",
                    };
                    let prompt = cx.prompt_for_new_path(&dir, Some(&format!("{stem}.{ext}")));
                    self.loading = true;
                    cx.spawn(async move |this, cx| {
                        let msg = match prompt.await {
                            Ok(Ok(Some(path))) => match destination(path, ext) {
                                Err(e) => format!("Error　{e}"),
                                Ok(path) => {
                                    let name = path.display().to_string();
                                    match cx
                                        .background_executor()
                                        .spawn(async move { output.save(&path) })
                                        .await
                                    {
                                        Ok(()) => format!("保存完了　{name}"),
                                        Err(e) => format!("Error　保存失敗　{e}"),
                                    }
                                }
                            },
                            Ok(Ok(None)) => "保存を取り消しました".into(),
                            _ => "Error　保存先を選択できません".into(),
                        };
                        let _ = this.update(cx, |sh, cx| {
                            sh.loading = false;
                            sh.log(msg);
                            cx.notify();
                        });
                    })
                    .detach();
                }
                #[cfg(target_arch = "wasm32")]
                {
                    let result = output.electronic_archive();
                    let name = if p.output.kind == OutputKind::Report {
                        "SEPIKA-計算書.zip"
                    } else {
                        "SEPIKA-図面.zip"
                    };
                    match result {
                        Ok(data) => {
                            download_zip(&data, name);
                            self.log("ダウンロードを開始しました".into())
                        }
                        Err(e) => self.log(format!("Error　{e}")),
                    }
                }
            }
            _ => {
                p.output.update(cmd);
                self.log("現在の入力と出力条件で「内容を作成」を実行してください".into());
            }
        }
    }
}

impl Controls<'_, '_> {
    pub(super) fn output_rows(&self) -> Div {
        #[cfg(windows)]
        use ReportFormat::*;
        let p = &self.s.project;
        let cfg = &p.output;
        let o = cfg.options;
        let btn =
            |label: &str, cmd, on| self.panel_button(label.to_owned(), Action::Output(cmd), on);
        let mut top = row()
            .flex_wrap()
            .child(bold(p.title.clone()).truncate().flex_1())
            .child(btn(
                "計算書",
                Cmd::Show(OutputKind::Report),
                cfg.kind == OutputKind::Report,
            ))
            .child(btn(
                "入力図",
                Cmd::Show(OutputKind::InputSheets),
                cfg.kind == OutputKind::InputSheets,
            ))
            .child(btn(
                "結果図",
                Cmd::Show(OutputKind::ResultSheets),
                cfg.kind == OutputKind::ResultSheets,
            ))
            .when(cfg.kind != OutputKind::InputSheets, |row| {
                row.child(btn("記録を照合", Cmd::Inspect, false))
            })
            .child(btn("内容を作成", Cmd::Generate, false));
        if matches!(cfg.ready, Some(Ok(_))) {
            top = top.child(btn(&format!("保存 .{}", cfg.extension()), Cmd::Save, true));
        }
        let mut body = div().text_size(px(13.)).child(top);
        if cfg.kind == OutputKind::ResultSheets {
            body = body
                .child(
                    row()
                        .flex_wrap()
                        .child(bold("収録する結果図"))
                        .child(btn("応力解析", Cmd::Analysis, o.analysis))
                        .child(btn("断面検定・床", Cmd::Checks, o.checks)),
                )
                .child("現在の入力と照合できた結果図（SVG）と入力断面リストを ZIP に収録します。");
        } else if cfg.kind == OutputKind::InputSheets {
            body = body
                .child(
                    div().child("略伏図・略軸組図・断面図（SVG）と断面リストを ZIP に収録します。"),
                )
                .child(div().child("現在の入力が対象です。解析結果・検定時の配筋は含みません。"));
        } else {
            #[cfg(windows)]
            let forms = {
                let mut forms = row()
                    .flex_wrap()
                    .child(bold("計算書抜粋"))
                    .child(btn(
                        "電子版",
                        Cmd::Format(Electronic),
                        cfg.format == Electronic,
                    ))
                    .child(btn("PDF", Cmd::Format(Pdf), cfg.format == Pdf))
                    .child(btn("両方", Cmd::Format(Combined), cfg.format == Combined));
                if cfg.format != Electronic {
                    forms = forms
                        .child(btn(
                            if cfg.print.a3 { "A3" } else { "A4" },
                            Cmd::Size,
                            cfg.print.a3,
                        ))
                        .child(btn("とじしろ", Cmd::Binding, cfg.print.binding_margin));
                }
                forms
            };
            #[cfg(target_arch = "wasm32")]
            let forms = row().flex_wrap().child(bold("計算書抜粋　HTML（ZIP）"));
            body = body
                .child(forms)
                .child(
                    row()
                        .flex_wrap()
                        .child(bold("収録する章"))
                        .child(btn("応力解析", Cmd::Analysis, o.analysis))
                        .child(btn("断面検定・床", Cmd::Checks, o.checks))
                        .child(btn("層間変形角", Cmd::Drift, o.drift))
                        .child(btn("剛性率・偏心率等", Cmd::Metrics, o.metrics))
                        .child(btn("保有水平耐力", Cmd::Holding, o.holding)),
                )
                .child(
                    row()
                        .flex_wrap()
                        .child(bold("記載事項の照合ルート"))
                        .child(btn(
                            &format!("X {}", o.route_x.label()),
                            Cmd::Route(false),
                            false,
                        ))
                        .child(btn(
                            &format!("Y {}", o.route_y.label()),
                            Cmd::Route(true),
                            false,
                        ))
                        .child(
                            "入力・診断は常に収録。新画面の表示用解析・検定比図は収録しません。",
                        ),
                );
        }
        match &cfg.ready {
            Some(Ok(doc)) => {
                #[cfg(target_arch = "wasm32")]
                let pages = "";
                #[cfg(windows)]
                let pages = if doc.page_count() > 0 {
                    format!("　{} 頁", doc.page_count())
                } else {
                    String::new()
                };
                body.child(bold(format!(
                    "物件 {}　入力版 {}{pages}",
                    doc.input.project, doc.input.generation
                )))
                .children(doc.notes.iter().map(|t| {
                    div()
                        .child(t.clone())
                        .when(t.starts_with("要確認 "), |d| d.text_color(rgb(HOT)))
                }))
            }
            Some(Err(e)) => body.child(div().child(e.clone()).text_color(rgb(HOT))),
            None => match &cfg.summary {
                Some(Ok(lines)) => body
                    .child(bold("収録予定　記録件数は合否を示しません"))
                    .children(lines.iter().map(|t| div().child(t.clone()))),
                Some(Err(e)) => body.child(div().child(e.clone()).text_color(rgb(HOT))),
                None => body.child(
                    div().child("内容を作成後、物件・入力版と収録状況を確認して保存します。"),
                ),
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn 図面と計算書の条件や入力を変えると保存対象を破棄する() {
        let mut p = crate::editing::frame("9000 / 6000 / 3500", 0).unwrap();
        p.output.update(Cmd::Show(OutputKind::InputSheets));
        let drawings = Arc::new(generate(&p).unwrap()().unwrap());
        assert_eq!(drawings.input, p.session.input_reference());
        assert_eq!(p.output.extension(), "zip");
        for cmd in [
            Cmd::Show(OutputKind::ResultSheets),
            Cmd::Show(OutputKind::Report),
            Cmd::Format(ReportFormat::Pdf),
            Cmd::Size,
            Cmd::Binding,
            Cmd::Route(true),
            Cmd::Checks,
        ] {
            p.output.ready = Some(Ok(drawings.clone()));
            p.output.summary = Some(Ok(vec![]));
            p.output.update(cmd);
            assert!(p.output.summary.is_none());
            assert!(p.output.ready.is_none());
        }
        assert_eq!(p.output.extension(), "pdf");
        assert!(p.output.options.route_y == ReportRoute::Route1);
        assert!(p.output.options.route_x == ReportRoute::Unspecified);
        assert!(!p.output.options.checks);
        p.output.ready = Some(Ok(drawings));
        p.refresh();
        assert!(p.output.ready.is_none());
    }

    #[test]
    fn 計算実行の記録を計算書で参照し停止時は保持して応力だけの更新で検定を解除する() {
        use sepika_app::app::calculation::{CalculationScope as Scope, CalculationStage as Stage};
        let mut p = Project::example();
        let app = &mut p.session;
        let run = app.calculation_task(Scope::Preparation, |stage| {
            assert_eq!(stage, Stage::Preparation);
            Ok(())
        })()
        .unwrap();
        app.apply_calculation(run).unwrap();
        assert!(app.state().scoped.preparation.is_some());
        assert!(app.state().scoped.results.is_none());
        let run = app.calculation_task(Scope::Design, |_| Ok(()))().unwrap();
        app.apply_calculation(run).unwrap();
        assert!(p.unsaved());
        let doc = generate(&p).unwrap()().unwrap();
        assert!(
            !doc.notes
                .iter()
                .any(|n| n.contains("出力可能な静的解析結果なし")),
            "{:?}",
            doc.notes
        );
        let app = &mut p.session;
        let stopped = app.calculation_task(Scope::Design, |stage| {
            if stage == Stage::Frame {
                Err("停止".into())
            } else {
                Ok(())
            }
        })();
        assert_eq!(stopped.err().as_deref(), Some("停止"));
        assert!(app.recorded_ratios().is_ok());
        assert!(matches!(
            app.calculation_status(),
            sepika_app::app::calculation::CalculationStatus::Recorded { failed: 0, .. }
        ));
        let run = app.calculation_task(Scope::Static, |stage| {
            assert!(matches!(stage, Stage::Preparation | Stage::Static));
            Ok(())
        })()
        .unwrap();
        app.apply_calculation(run).unwrap();
        assert!(app.require_selected_static_input().is_ok());
        assert_eq!(
            app.calculation_status(),
            sepika_app::app::calculation::CalculationStatus::RecalculateDesign
        );
        assert!(app.recorded_ratios().is_err());
        assert!(app.recorded_floor_checks().is_err());
        assert!(app.result_drawing_snapshot(false, true).is_err());
        assert!(app.result_drawing_snapshot(true, false).is_ok());
        let preview = app.report_summary(p.output.options).unwrap();
        assert!(
            preview
                .iter()
                .any(|s| s.contains("断面検定　検定結果がありません"))
        );
        assert!(preview.iter().any(|s| s.contains("取付点の左右 0 組")));
    }

    #[test]
    fn 表示用解析は計算書の確定記録に加えず不足を示す() {
        let mut p = Project::example();
        p.linear = Some(p.session.linear_preview_task("DL".to_owned())().unwrap());
        let doc = generate(&p).unwrap()().unwrap();
        assert_eq!(doc.input, p.session.input_reference());
        assert!(
            doc.notes
                .iter()
                .any(|n| n.contains("出力可能な静的解析結果なし"))
        );
        assert!(doc.notes.iter().any(|n| n.starts_with("断面検定")));
        assert!(p.session.current_design_results().is_none());
        p.output.update(Cmd::Show(OutputKind::ResultSheets));
        assert!(generate(&p).is_err());
        p.output.update(Cmd::Show(OutputKind::InputSheets));
        assert!(generate(&p).is_ok());
    }
    #[test]
    fn 保存先は指定した形式の拡張子だけを受ける() {
        assert_eq!(
            destination("構造図".into(), "zip").unwrap(),
            PathBuf::from("構造図.zip")
        );
        assert!(destination("建物.ovika".into(), "pdf").is_err());
        assert!(destination("計算書.PDF".into(), "pdf").is_ok());
    }
}
