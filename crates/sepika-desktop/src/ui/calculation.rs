use super::*;
use sepika_app::app::calculation::{CalculationScope as Scope, CalculationStage as Stage};
use std::sync::{
    Arc,
    atomic::{AtomicBool, Ordering},
};

#[derive(Clone, Copy, PartialEq)]
pub(super) enum Cmd {
    Show,
    Select(Scope),
    Start,
    Stop,
    Recorded,
}

#[derive(Default)]
pub(super) struct Panel {
    scope: Scope,
    pub(super) running: Option<Arc<AtomicBool>>,
    message: String,
}
fn progress(stage: Stage) -> &'static str {
    match stage {
        Stage::Preparation => "準備計算　入力・接続・自動荷重を確認中",
        Stage::Static => "応力解析　全ケース・荷重組合せを計算中",
        Stage::Frame => "断面算定　主架構を検定中",
        Stage::Floor => "断面算定　小梁・間柱・床板を検定中",
    }
}
impl Shell {
    pub(super) fn stop_calculation(&mut self, cx: &mut Context<Self>) {
        if let Some(stop) = &self.calculation.running {
            stop.store(true, Ordering::Release);
            self.calculation.message = "停止待ち　現在の工程が終わったら結果を破棄します".into();
            cx.notify();
        }
    }

    pub(super) fn calculation_action(&mut self, cmd: Cmd, cx: &mut Context<Self>) {
        if self.editor.in_progress() {
            self.log("編集中の操作を確定または取消してから計算してください".into());
            cx.notify();
            return;
        }
        self.editor = Editor::default();
        self.state.commit_pick();
        self.command.clear();
        self.state.stage = 2;
        self.state.dock = Dock::Calculation;
        self.state.expanded = false;
        self.dirty = true;
        cx.notify();
        match cmd {
            Cmd::Stop => return,
            Cmd::Show => {
                self.calculation.message.clear();
                return;
            }
            Cmd::Select(scope) => {
                self.calculation.scope = scope;
                return;
            }
            Cmd::Recorded => {
                match self.state.project.session.recorded_ratios() {
                    Err(e) => {
                        self.calculation.message = format!("Error　{e}");
                    }
                    Ok(v) => {
                        self.state.project.ratios = Some(Ok(v));
                        self.state.stage = 4;
                        self.state.inspect = true;
                        self.state.detail = true;
                        self.state.dock = Dock::Command;
                        self.sheets.clear();
                        self.log("計算記録　主架構の検定比図を表示".into());
                    }
                }
                return;
            }
            Cmd::Start => {}
        }
        let scope = self.calculation.scope;
        let cancelled = Arc::new(AtomicBool::new(false));
        self.calculation.running = Some(cancelled.clone());
        self.calculation.message = progress(Stage::Preparation).into();
        self.loading = true;
        let (tx, rx) = std::sync::mpsc::channel();
        let work = self
            .state
            .project
            .session
            .calculation_task(scope, move |stage| {
                if cancelled.load(Ordering::Acquire) {
                    return Err("計算を停止しました".into());
                }
                tx.send(stage)
                    .map_err(|_| "画面を閉じたため計算を停止しました".to_string())
            });
        let task = cx.background_executor().spawn(async move {
            std::panic::catch_unwind(std::panic::AssertUnwindSafe(work))
                .unwrap_or_else(|_| Err("計算を完了できませんでした".into()))
        });
        cx.spawn(async move |this, cx| {
            loop {
                match rx.try_recv() {
                    Ok(stage) => {
                        if this
                            .update(cx, |sh, cx| {
                                if sh
                                    .calculation
                                    .running
                                    .as_ref()
                                    .is_some_and(|f| !f.load(Ordering::Acquire))
                                {
                                    sh.calculation.message = progress(stage).into();
                                    cx.notify();
                                }
                            })
                            .is_err()
                        {
                            return;
                        }
                    }
                    Err(std::sync::mpsc::TryRecvError::Empty) => {
                        cx.background_executor()
                            .timer(std::time::Duration::from_millis(80))
                            .await
                    }
                    Err(std::sync::mpsc::TryRecvError::Disconnected) => break,
                }
            }
            let result = task.await;
            let _ = this.update(cx, |sh, cx| {
                sh.loading = false;
                let stopped = sh
                    .calculation
                    .running
                    .take()
                    .is_some_and(|f| f.load(Ordering::Acquire));
                let message = if stopped {
                    "計算を停止しました。前回の記録は変更していません".into()
                } else {
                    match result.and_then(|run| {
                        for (level, msg) in run.notices() {
                            sh.log(diagnostic_text(level, msg));
                        }
                        sh.state.project.session.apply_calculation(run)
                    }) {
                        Ok(()) => {
                            let p = &mut sh.state.project;
                            p.clear_analysis_views();
                            sh.sheets.clear();
                            sh.dirty = true;
                            "計算記録を更新しました。物件を保存すると記録も保存されます".into()
                        }
                        Err(reason) => format!("Error　{reason}"),
                    }
                };
                sh.calculation.message = message.clone();
                sh.log(message);
                cx.notify();
            });
        })
        .detach();
    }
}

impl Controls<'_, '_> {
    pub(super) fn calculation_rows(&self, shell: &Shell) -> Div {
        let p = &self.s.project;
        let panel = &shell.calculation;
        let button =
            |label: &str, cmd, on| self.button(label.to_owned(), Action::Calculation(cmd), on);
        let mut top = row().child(bold("計算実行"));
        for (scope, label) in [
            (Scope::Preparation, "準備計算まで"),
            (Scope::Static, "応力解析まで"),
            (Scope::Design, "断面算定まで"),
        ] {
            top = top.child(button(label, Cmd::Select(scope), panel.scope == scope));
        }
        top = if panel.running.is_some() {
            top.child(button("停止（Esc）", Cmd::Stop, true))
        } else {
            top.child(button("実行", Cmd::Start, true))
                .child(button("記録から検定比図", Cmd::Recorded, false))
                .child(self.button("小梁・間柱・床板", Action::Recorded, false))
        };
        let m = p.model();
        let checks = m.combinations.iter().filter(|c| !c.display_only).count();
        let summary = p
            .calculation_status
            .get_or_init(|| p.session.calculation_status());
        use sepika_app::app::calculation::CalculationStatus::*;
        let state = p.session.state();
        let cfg = state.analysis_cfg;
        let prep = state
            .scoped
            .preparation
            .as_ref()
            .filter(|_| !state.scoped.staleness.preparation_stale)
            .map_or_else(
                || "準備計算 要計算".to_string(),
                |p| format!("準備計算 警告{}件", p.diag_warnings),
            );
        let result = match summary {
            Missing => "応力解析・断面算定 未記録".to_string(),
            RecalculateStatic => "応力解析から要再計算".to_string(),
            RecalculateDesign => "応力解析 記録あり　断面算定 要再計算".to_string(),
            Recorded {
                verdict,
                failed,
                beams,
                slabs,
            } => format!(
                "応力解析 記録あり　主架構 {verdict}（組合せ失敗 {failed}件）　小梁・間柱 {beams}件　床板 {slabs}件"
            ),
        };
        let condition = format!(
            "{}　荷重 {}ケース　組合せ {}組（検定対象 {}組）　Z {}　C₀ {}",
            p.title,
            m.load_cases.len(),
            m.combinations.len(),
            checks,
            cfg.z,
            cfg.c0
        );
        let hint = match panel.scope {
            Scope::Preparation => "準備計算の記録だけを更新します。",
            Scope::Static => "全ケース・全組合せの応力を更新し、前回の断面算定を解除します。",
            Scope::Design => {
                "全ケースを解析し、主架構・小梁・間柱・床板を検定します。各部材の未検定項目を確認してください。"
            }
        };
        let mut body = div()
            .text_size(px(13.))
            .child(top)
            .child(
                row()
                    .child(div().truncate().child(condition))
                    .child(self.button(
                        "地震力条件",
                        Action::Review(review::Cmd::Conditions),
                        false,
                    )),
            )
            .child(div().child(hint))
            .child(bold(format!("{prep}　{result}")));
        if !panel.message.is_empty() {
            body = body.child(div().child(panel.message.clone()));
        }
        body
    }
}
