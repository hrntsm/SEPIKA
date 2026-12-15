use super::*;
pub use sepika_app::app::study::*;
pub mod comparison;
#[derive(Default)]
pub(crate) struct StudyView {
    pub window_open: bool,
    comparison: Option<Box<comparison::ComparisonView>>,
    inactive: std::collections::HashMap<String, UiModelScoped>,
}
impl App {
    fn set_study_result_selection(&mut self, last: Option<StaticKey>) {
        self.ui.scoped.nav.focus_result = last;
        let view = self.active_viewport_mut();
        view.static_key = last;
        view.static_unavailable = last.is_none();
    }

    pub(crate) fn study_display_name(&self) -> String {
        match self.session.studies.active {
            Location::Main => "本案".into(),
            Location::Proposal(_, 0) => "基準案（読取専用）".into(),
            Location::Proposal(s, p) => {
                format!(
                    "比較案「{}」",
                    self.session.studies.items[s].proposals[p].name
                )
            }
            Location::History(s, r) => format!(
                "{} の準備後入力・結果（読取専用）",
                self.session.studies.items[s].runs[r].proposal_name
            ),
            Location::StartedInput(s, r) => format!(
                "{} の計算開始時入力（読取専用）",
                self.session.studies.items[s].runs[r].proposal_name
            ),
        }
    }
    pub(crate) fn study_window(&mut self, ctx: &egui::Context) {
        if !self.ui.study.window_open {
            return;
        }
        let mut open = true;
        let window = egui::Window::new("検討・設計案")
            .default_width(620.0)
            .max_width((ctx.content_rect().width()-24.0).max(240.0))
            .open(&mut open)
            .collapsible(self.session.studies.running.is_none())
            .vscroll(true)
            .show(ctx, |ui| {
                let active = self.study_display_name();
                ui.strong(format!("表示・編集先: {active}"));
                if ui.button("本案を表示").clicked() {
                    if let Err(reason) = self.switch_study(Location::Main) { self.report_error(reason); }
                }
                let create_button = egui::Button::new("選択した鉄骨大梁・全ケース・全組合せで検討作成");
                if ui.add_enabled(self.study_is_main(), create_button).clicked() {
                    let targets = self.ui.scoped.selection.members().to_vec();
                    if let Err(reason) = self.create_study("断面の検討".into(), targets) { self.report_error(reason); }
                }
                ui.label("条件: 作成時の解析・検定設定、全荷重ケース・全組合せを固定して計算します。");
                let mut switch = None;
                let mut create = None;
                let mut delete = None;
                let mut calculate = None;
                let mut compare = None;
                let current_main = self.main_study_input();
                for s in 0..self.studies.items.len() {
                    ui.separator();
                    let main_changed = self.study_main_changed(s);
                    let study = &mut self.session.studies.items[s];
                    let mut changed = ui.text_edit_singleline(&mut study.purpose).changed();
                    ui.label(format!("固定対象: {} 部材", study.fixed.len()));
                    changed |= ui.text_edit_multiline(&mut study.notes).changed();
                    if main_changed {
                        ui.colored_label(crate::theme::WARN_TEXT, "本案の入力・計算設定が基準案と異なります。本案を表示して新しい検討を作成してください。");
                    }
                    if ui.button("変更・結果を比較").clicked() { compare = Some(s); }
                    if ui.button("基準案から比較案を作成").clicked() { create = Some(s); }
                    for (p, proposal) in study.proposals.iter_mut().enumerate() {
                        ui.horizontal(|ui| {
                            if p == 0 { ui.label(&proposal.name); }
                            else { changed |= ui.text_edit_singleline(&mut proposal.name).changed(); }
                            if ui.button("表示").clicked() { switch = Some(Location::Proposal(s, p)); }
                            if ui.button("計算").clicked() { calculate = Some((s, p)); }
                            if p > 0 && ui.button("削除").clicked() { delete = Some((s, p)); }
                        });
                    }
                    for (d, decision) in study.decisions.iter().enumerate() {
                        let status = if !decision.accepted { "不採用" } else if !decision.is_applied() { "採用をUndoで取消" } else { "採用済み（現在の本案との一致は別）" };
                        ui.collapsing(format!("判断 {} · {} · {}", d+1, decision.confirmation.run.proposal_name, status), |ui| {
                            ui.label(format!("理由: {}", decision.reason));
                            if let Some(adopted) = &decision.adopted_input { ui.label(if adoption::same_input(adopted, &current_main) { "現在の本案は採用時入力と一致" } else { "現在の本案は採用時入力から変更されています（Undo取消状態とは別）" }); }
                            ui.label("採用・計算完了・検定OKは別の状態です。判断時の入力と結果を表示します。");
                            ui.label(format!("判断時入力世代 {}", decision.confirmation.input.references.generation));
                            ui.label(format!("判断時の変位: 節点{}・全体{}・{} / 検定: {} / 固定対象 {} 部材", decision.confirmation.node, ["X", "Y", "Z"].get(decision.confirmation.component).unwrap_or(&"方向不明"), comparison::decision_case_label(&decision.confirmation), if decision.confirmation.envelope { "同ケース集合内の最大" } else { "指定ケースのみ" }, decision.confirmation.fixed.len()));
                            if let Some(r) = study.runs.iter().position(|r| r.created == decision.confirmation.run.created && r.proposal == decision.confirmation.run.proposal) {
                                if ui.button("判断時の計算開始入力").clicked() { switch = Some(Location::StartedInput(s,r)); }
                                if ui.button("判断時の準備後入力・結果").clicked() { switch = Some(Location::History(s,r)); }
                            }
                        });
                    }
                    for (r, run) in study.runs.iter().enumerate() {
                        ui.horizontal(|ui| {
                            let outcome = if run.error.is_some() { "エラーを含む履歴" } else { "保持した結果" };
                            ui.label(format!("計算 {} · {} · 入力世代 {}: {outcome}", r + 1, run.proposal_name, run.input.references.generation));
                            if ui.button("準備後入力・結果を表示").clicked() { switch = Some(Location::History(s, r)); }
                            if ui.button("計算開始時入力を表示").clicked() { switch = Some(Location::StartedInput(s, r)); }
                        });
                        ui.collapsing(format!("計算 {} の注意・診断",r+1),|ui| {
                            for entry in &run.log {
                                if entry.level!=LogLevel::Info {ui.colored_label(log_color(entry.level),&entry.message);}
                            }
                            for diagnostic in &run.diagnostics {
                                if diagnostic.severity!=DiagSeverity::Info {ui.label(&diagnostic.message);}
                            }
                            if let Some(notice)=&run.notice {
                                if !run.log.iter().any(|e|e.message==*notice) {ui.label(notice);}
                            }
                            if let Some(error)=&run.error {
                                if !run.log.iter().any(|e|e.message==*error) {ui.colored_label(crate::theme::ERROR_RED,error);}
                            }
                        });
                    }
                    if changed { self.session.studies.dirty = true; }
                }
                if let Some(s) = compare {
                    match comparison::ComparisonView::new(self, s) {
                        Ok(view) => self.ui.study.comparison = Some(Box::new(view)),
                        Err(reason) => self.report_error(reason),
                    }
                }
                let result = if let Some(next) = switch { self.switch_study(next) }
                    else if let Some(s) = create { self.session.create_comparison(s, "比較案".into()).map(|_| ()) }
                    else if let Some((s, p)) = delete { self.delete_comparison(s, p) }
                    else if let Some((s, p)) = calculate { self.session.start_study_calculation(s, p) }
                    else { Ok(()) };
                if let Err(reason) = result { self.report_error(reason); }
                let mut resume=false;
                if let Some(running) = &self.session.studies.running {
                    ui.separator();
                    ui.label(format!("{} を計算中です。別の計算は開始できません。", running.name));
                    if let Some(model) = self.pending_study_confirmation() {
                        let (floors, walls) = model.unset_plate_assignment_regions();
                        ui.colored_label(crate::theme::WARN_TEXT, "未設定の床板・壁版割当領域が残っています。未設定の領域は床荷重・躯体自重と壁の剛性が解析に入らず、応力・変形を過小評価し得ます。計算前に内容を確認してください。");
                        ui.label(format!("床板割当領域: {floors:?} / 壁版割当領域: {walls:?}"));
                        if ui.button("続行して計算").clicked() { resume=true; }
                        if ui.button("キャンセル").clicked() { self.session.studies.running = None; }
                    }
                }
                if resume {self.session.resume_study_calculation();}
            });
        if let Some(window) = window {
            crate::theme::window_outline(&window.response);
        }
        self.ui.study.window_open = open;
    }
}

pub(super) type HistoryView = (Slot, UiModelScoped);
impl App {
    pub fn switch_study(&mut self, next: Location) -> Result<(), String> {
        self.switch_study_with_view(next).map(|_| ())
    }

    pub(super) fn switch_study_with_view(
        &mut self,
        next: Location,
    ) -> Result<Option<HistoryView>, String> {
        if self.session.studies.active == next {
            return Ok(None);
        }
        let prior = self.active_screen_key();
        let old = self.session.switch_study_with_view(next)?;
        let screen = self.swap_screen(prior);
        Ok(old.zip(screen))
    }

    fn active_screen_key(&self) -> Option<String> {
        match self.session.studies.active {
            Location::Main | Location::Proposal(..) => {
                Some(self.session.core.scoped.references.proposal.clone())
            }
            Location::History(..) | Location::StartedInput(..) => None,
        }
    }

    fn swap_screen(&mut self, prior: Option<String>) -> Option<UiModelScoped> {
        let next = self
            .active_screen_key()
            .and_then(|key| self.ui.study.inactive.remove(&key))
            .unwrap_or_default();
        let previous = std::mem::replace(&mut self.ui.scoped, next);
        if matches!(self.session.studies.active, Location::History(..)) {
            self.set_study_result_selection(self.session.core.scoped.last_static);
        }
        if let Some(key) = prior {
            self.ui.study.inactive.insert(key, previous);
            None
        } else {
            Some(previous)
        }
    }

    pub fn delete_comparison(&mut self, s: usize, p: usize) -> Result<(), String> {
        let prior = self.active_screen_key();
        let was_main = self.study_is_main();
        let deleted = self.session.delete_comparison(s, p)?;
        if !was_main {
            self.swap_screen(prior);
        }
        self.ui.study.inactive.remove(&deleted);
        self.ui.study.comparison = None;
        Ok(())
    }

    pub fn decide_study(
        &mut self,
        s: usize,
        confirmation: adoption::Confirmation,
        accepted: bool,
        reason: String,
    ) -> Result<(), String> {
        let prior = self.active_screen_key();
        let was_main = self.study_is_main();
        let (result, changes) = self
            .session
            .observe(|session| session.decide_study(s, confirmation, accepted, reason));
        if !was_main && self.study_is_main() {
            self.swap_screen(prior);
        }
        self.apply_changes(changes);
        result
    }

    pub fn create_study(&mut self, purpose: String, targets: Vec<ElemId>) -> Result<usize, String> {
        let index = self.session.create_study(purpose, targets)?;
        self.ui.study.window_open = true;
        Ok(index)
    }
    pub fn poll_study_calculation(&mut self) -> bool {
        let finished = self.session.poll_study_calculation();
        self.ui.study.window_open |= self.pending_study_confirmation().is_some();
        finished
    }
    pub(crate) fn activate_study_result_reference(
        &mut self,
        reference: &references::ResultReference,
    ) {
        if self.session.activate_study_result_reference(reference) {
            self.set_study_result_selection(self.session.core.scoped.last_static);
        }
    }
}

#[cfg(test)]
pub(super) mod tests;
