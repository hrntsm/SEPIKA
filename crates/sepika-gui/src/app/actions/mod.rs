use super::*;
mod view;
impl App {
    /// 下ドックを開き、ログタブを前面にする。
    ///
    /// ステータスバーのエラー行クリックと [`Self::report_error`] が同じ導線を使う。
    /// 別タブ（診断・テーブル）が表示中でもエラー本文が見えるようにする。
    pub(crate) fn open_log_dock(&mut self) {
        self.ui.view.bottom_dock_open = true;
        self.ui.view.bottom_tab = BottomTab::Log;
    }
    /// 節点編集バッファを model.nodes に同期する。
    /// 編集中でない（フォーカス外）セルのみ model 値で更新する。
    pub fn sync_node_edit(&mut self) {
        self.ui.scoped.node_edit.resize(
            self.session.core.model.nodes.len(),
            ["0".to_string(), "0".to_string(), "0".to_string()],
        );
        for (i, node) in self.session.core.model.nodes.iter().enumerate() {
            for (k, slot) in self.ui.scoped.node_edit[i].iter_mut().enumerate().take(3) {
                *slot = format!("{:.3}", node.coord[k]);
            }
        }
    }
    /// 工程を初めて開くとき、または推奨配置へ戻すときの補助領域を設定する。
    pub(crate) fn apply_tab_preset(&mut self, tab: Tab) {
        match tab {
            Tab::Model => {
                self.ui.view.left_dock_open = true;
                self.ui.view.left_panel = LeftPanel::Navigator;
                self.ui.view.bottom_dock_open = true;
                self.ui.view.bottom_tab = BottomTab::Model;
                self.ui.view.right_dock_open = true;
                self.ui.view.right_panel = RightPanel::Inspector;
            }
            Tab::Loads => {
                self.ui.view.left_dock_open = true;
                self.ui.view.left_panel = LeftPanel::Navigator;
                self.ui.view.bottom_dock_open = true;
                self.ui.view.bottom_tab = BottomTab::Loads;
                self.ui.view.right_dock_open = true;
                self.ui.view.right_panel = RightPanel::Inspector;
            }
            Tab::Analysis => {
                self.ui.view.right_dock_open = true;
                self.ui.view.right_panel = RightPanel::Preparation;
                self.ui.view.bottom_tab = BottomTab::Log;
            }
            Tab::Results => {
                self.ui.view.left_dock_open = true;
                self.ui.view.left_panel = LeftPanel::Navigator;
                self.ui.view.right_dock_open = true;
                self.ui.view.right_panel = RightPanel::Inspector;
            }
            Tab::Design => {
                self.ui.view.right_dock_open = true;
                self.ui.view.right_panel = RightPanel::Inspector;
            }
            Tab::Report => {}
        }
    }
    /// 作成モード（梁・壁・スラブ）とその選択バッファをすべて解除する。
    ///
    /// 作成パレットが見えていない間にモードが残ると、3D クリックで意図しない部材が
    /// 無言で生成されるため、パレットの非表示に合わせて呼ぶ。モデル差し替え時の解除は
    /// これらのフィールドが [`UiModelScoped`] にあることで自動的に行われるので、
    /// `load_model` からは呼ばない。
    pub(crate) fn reset_draw_modes(&mut self) {
        self.ui.scoped.beam_draw_mode = false;
        self.ui.scoped.beam_draw_first = None;
        self.ui.scoped.wall_draw_mode = false;
        self.ui.scoped.slab_draw_mode = false;
        self.ui.scoped.beam_place_mode = false;
        self.ui.scoped.post_place_mode = false;
        self.ui.scoped.work_scope = None;
        self.ui.scoped.member_place_first = None;
    }
    /// CMQ 図（ビューア）が表示対象とする荷重ケース。
    ///
    /// 応力図の `nav.focus_result`（解析結果ケース。解析未実行時は空）とは異なり、
    /// CMQ 図は解析実行前でも使える診断図であるため、荷重タブ・ナビゲータで
    /// 選択中の荷重ケース（`nav.focus_load_case`）をそのまま参照する。未選択時は
    /// 静解析の対象決定（`resolved_analysis_target`）と同じ規約で先頭ケースへ
    /// フォールバックする。
    pub(crate) fn cmq_display_load_case(&self) -> Option<&sepika_core::model::LoadCase> {
        self.ui
            .scoped
            .nav
            .focus_load_case
            .and_then(|id| {
                self.session
                    .core
                    .model
                    .load_cases
                    .iter()
                    .find(|lc| lc.id == id)
            })
            .or_else(|| self.session.core.model.load_cases.first())
    }
    pub(crate) fn handle_prepared_node_renumbering(&mut self, renumbered: bool) {
        if renumbered {
            self.clear_geometry_selection();
            self.ui.scoped.boundary_node = None;
        }
    }
    /// 質点系の固有モードを 3D ビューアの「質点モード」で表示する。
    ///
    /// 結果タブの「質点系」は表とグラフなので、そこに切り替えるとモード形が
    /// 見えない。立体の固有値と同じく、3D ビューア側の表示モードを切り替える。
    pub(crate) fn select_lumped_eigen_mode(&mut self, mode_idx: usize) {
        self.ui.scoped.nav.focus_result = None;
        self.ui.view.active_tab = Tab::Results;
        {
            self.open_result_workspace(ResultsView::Spatial);
            self.active_viewport_mut().view_mode = crate::viewer::ViewMode::LumpedMode;
            self.active_viewport_mut().view_mode_idx = mode_idx;
        }
    }
    /// 「🌊 波形を保存…」: ファイル選択ダイアログで CSV を選び、波形ライブラリへ
    /// コピーする（実行はしない）。同名の波形が既にあれば、上書き確認ダイアログの
    /// 表示待ちにする（`pending_wave_register`。確定は [`Self::confirm_register_wave`]）。
    pub fn register_wave_to_library_dialog(&mut self) {
        let Some(path) = rfd::FileDialog::new()
            .add_filter("波形 (CSV/テキスト)", &["csv", "txt", "dat"])
            .pick_file()
        else {
            return;
        };
        let Some(dir) = sepika_io::wave_library::wave_library_dir() else {
            self.report_error("波形ライブラリの保存先を特定できませんでした。".to_string());
            return;
        };
        let file_name = path
            .file_name()
            .map(|n| n.to_string_lossy().into_owned())
            .unwrap_or_default();
        if sepika_io::wave_library::wave_exists(&dir, &file_name) {
            self.ui.view.pending_wave_register = Some(path);
            return;
        }
        self.finish_register_wave(&dir, &path);
    }

    /// 上書き確認ダイアログ「上書きする」。
    pub fn confirm_register_wave(&mut self) {
        let Some(path) = self.ui.view.pending_wave_register.take() else {
            return;
        };
        let Some(dir) = sepika_io::wave_library::wave_library_dir() else {
            self.report_error("波形ライブラリの保存先を特定できませんでした。".to_string());
            return;
        };
        self.finish_register_wave(&dir, &path);
    }

    /// 上書き確認ダイアログ「キャンセル」。
    pub fn cancel_register_wave(&mut self) {
        self.ui.view.pending_wave_register = None;
    }

    fn finish_register_wave(&mut self, dir: &std::path::Path, src: &std::path::Path) {
        match sepika_io::wave_library::register_wave(dir, src) {
            Ok(name) => self
                .session
                .report_notice(format!("波形ライブラリへ保存しました: {name}")),
            Err(e) => self.report_error(format!("波形ライブラリへの保存に失敗しました: {e}")),
        }
    }
    pub(crate) fn focus_spatial_vibration_case(&mut self, id: VibrationCaseId) {
        self.ui.scoped.nav.focus_vibration_case = Some(id);
        self.ui.scoped.nav.focus_lumped_vibration_case = None;
        self.ui.scoped.nav.focus_load_case = None;
        if self.session.set_spatial_time_history_view(id) {
            self.open_result_workspace(ResultsView::TimeHistory);
            self.bind_spatial_case_to_active_view(id);
            {
                self.ui.view.results_view = ResultsView::TimeHistory;
                self.active_viewport_mut().view_mode = crate::viewer::ViewMode::TimeHistory;
            }
        }
    }

    /// 質点系振動ケースを選択（ナビ「振動荷重ケース」用）。
    pub(crate) fn focus_lumped_vibration_case(&mut self, id: LumpedVibrationCaseId) {
        self.ui.scoped.nav.focus_lumped_vibration_case = Some(id);
        self.ui.scoped.nav.focus_vibration_case = None;
        self.ui.scoped.nav.focus_load_case = None;
        if let Some(res) = self
            .session
            .core
            .scoped
            .results
            .as_ref()
            .and_then(|b| b.lumped_result_for(id))
            .cloned()
        {
            self.open_result_workspace(ResultsView::LumpedMass);
            self.session.set_lumped_mass_view(Some(id), &res);
            self.bind_lumped_case_to_active_view(id);
            self.active_viewport_mut().view_mode = crate::viewer::ViewMode::LumpedTimeHistory;
            {
                self.ui.view.results_view = ResultsView::LumpedMass;
            }
        }
    }
    /// 表示用の静的解析結果。ナビゲータの選択が無効なら最後に採用した結果を返す。
    pub fn current_static(&self) -> Option<&sepika_solver::statics::linear::StaticOnce> {
        self.ui
            .scoped
            .nav
            .focus_result
            .and_then(|key| self.static_result(key))
            .or_else(|| self.static_result(self.session.core.scoped.last_static?))
    }
    #[cfg(test)]
    pub(crate) fn adopted_wall_capacity(
        &self,
        elem: &sepika_core::model::ElementData,
        analysis: crate::viewer::ModelingAnalysis,
    ) -> Result<[f64; 2], String> {
        self.adopted_wall_capacity_for(
            elem,
            analysis.kind(),
            self.session.core.scoped.pushover_view_dir,
            self.session.core.scoped.view_vibration_case,
        )
    }
}

impl App {
    /// 操作中の編集・解析結果の変更を画面選択に反映する。
    pub fn update_session<T>(&mut self, action: impl FnOnce(&mut Session) -> T) -> T {
        let (result, changes) = self.session.observe(action);
        self.apply_changes(changes);
        result
    }
    pub(super) fn apply_changes(&mut self, changes: Vec<Change>) {
        for change in changes {
            match change {
                Change::Error => self.open_log_dock(),
                Change::ModelLoaded => {
                    self.ui.scoped = UiModelScoped::default();
                    self.ui.study = study::StudyView::default();
                    self.ui.view.viewport.reset_model_state();
                    self.ui.view.workspace.secondary.reset_model_state();
                    self.sync_node_edit();
                }
                Change::HistoryChanged => {
                    self.remap_model_focus();
                    self.clear_geometry_selection();
                    self.ui.scoped.boundary_node = None;
                }
                Change::Edited { boundaries } => {
                    if boundaries {
                        self.clear_generated_member_selection();
                    }
                    self.remap_model_focus();
                }
                Change::AssignmentsRebuilt => self.clear_generated_member_selection(),
                Change::NodesRenumbered => self.handle_prepared_node_renumbering(true),
                Change::StaticSelected(key) => self.ui.scoped.nav.focus_result = Some(key),
                Change::StaticRemoved(remap) => {
                    let focus = &mut self.ui.scoped.nav.focus_result;
                    *focus = remap.resolve(*focus);
                    for view in [
                        &mut self.ui.view.viewport,
                        &mut self.ui.view.workspace.secondary,
                    ] {
                        let next = remap.resolve(view.static_key);
                        if view.static_key.is_some() && next.is_none() {
                            view.static_unavailable = true;
                        }
                        view.static_key = next;
                    }
                }
            }
        }
    }
    pub fn select_displayed_result(&mut self, key: StaticKey) {
        if self.update_session(|s| s.select_displayed_result(key)) {
            self.active_viewport_mut().static_key = Some(key);
            self.active_viewport_mut().static_unavailable = false;
        }
    }
    pub fn set_pushover_view_dir(&mut self, dir: SeismicDir) {
        if self.session.core.scoped.pushover_view_dir != dir {
            self.session.set_pushover_view_dir(dir);
            self.ui.scoped.hinge_view_cache = None;
        }
    }
}

impl App {
    pub fn run_preparation(&mut self) {
        self.update_session(Session::run_preparation)
    }
    pub fn commit_analysis_settings(&mut self, next: AnalysisSettings) -> bool {
        self.update_session(|session| session.commit_analysis_settings(next))
    }
    #[cfg(test)]
    pub(crate) fn run_eigen(&mut self, n_modes: usize) {
        self.update_session(|session| session.run_eigen(n_modes))
    }
    pub fn load_model(&mut self, model: sepika_core::model::Model) -> bool {
        self.update_session(|session| session.load_model(model))
    }
    pub fn save_project_to(&mut self, path: std::path::PathBuf) {
        self.update_session(|session| session.save_project_to(path))
    }
    #[cfg(test)]
    pub(crate) fn save_project_to_opts(
        &mut self,
        path: std::path::PathBuf,
        include_recording: Option<bool>,
    ) {
        self.update_session(|session| session.save_project_to_opts(path, include_recording))
    }
    pub fn resolve_pending_save_recording(&mut self, include: Option<bool>) {
        self.update_session(|session| session.resolve_pending_save_recording(include))
    }
    pub fn open_project_from(&mut self, path: std::path::PathBuf) {
        self.update_session(|session| session.open_project_from(path))
    }
    pub fn rerun_after_steel_route_two_setting_changed(&mut self) {
        self.update_session(Session::rerun_after_steel_route_two_setting_changed)
    }
    #[cfg(test)]
    pub(crate) fn run_linear_static(&mut self, lc: LoadCaseId) {
        self.update_session(|session| session.run_linear_static(lc))
    }
    #[cfg(test)]
    pub(crate) fn run_static_target(&mut self, target: StaticTarget) {
        self.update_session(|session| session.run_static_target(target))
    }
    pub fn run_combination(&mut self, index: usize) {
        self.update_session(|session| session.run_combination(index))
    }
    pub fn run_static_all(&mut self) {
        self.update_session(Session::run_static_all)
    }
    #[cfg(test)]
    pub(crate) fn run_seismic(&mut self, dir: SeismicDir) {
        self.update_session(|session| session.run_seismic(dir))
    }
    #[cfg(test)]
    pub(crate) fn sync_gravity_load_cases_action(&mut self) {
        self.update_session(Session::sync_gravity_load_cases_action)
    }
    #[cfg(test)]
    pub(crate) fn sync_auto_load_cases_action(&mut self) {
        self.update_session(Session::sync_auto_load_cases_action)
    }
    pub fn start_lumped_mass_sample_th_job(&mut self) {
        self.update_session(Session::start_lumped_mass_sample_th_job)
    }
    pub fn start_lumped_mass_library_th_job(&mut self) {
        self.update_session(Session::start_lumped_mass_library_th_job)
    }
    pub fn undo_action(&mut self) {
        self.update_session(Session::undo_action)
    }
    pub fn redo_action(&mut self) {
        self.update_session(Session::redo_action)
    }
    pub fn apply_model_edit(&mut self, command: Box<dyn sepika_edit::EditCommand>) -> bool {
        self.update_session(|session| session.apply_model_edit(command))
    }
    pub fn resolve_plate_loss_edit(&mut self, confirmed: bool) {
        self.update_session(|session| session.resolve_plate_loss_edit(confirmed))
    }
    pub fn report_error(&mut self, msg: impl Into<String>) {
        self.update_session(|session| session.report_error(msg))
    }
    pub fn generate_axes_action(&mut self) {
        self.update_session(Session::generate_axes_action)
    }
    #[cfg(test)]
    pub(crate) fn generate_stories_action(&mut self) {
        self.update_session(Session::generate_stories_action)
    }
    pub fn auto_generate_combinations_action(&mut self) {
        self.update_session(Session::auto_generate_combinations_action)
    }
    pub fn poll_job(&mut self) -> bool {
        self.update_session(Session::poll_job)
    }
    pub fn request_analysis(&mut self, pending: PendingAnalysis) {
        self.update_session(|session| session.request_analysis(pending))
    }
    pub fn resume_pending_analysis(&mut self) {
        self.update_session(Session::resume_pending_analysis)
    }
    #[cfg(test)]
    pub(crate) fn run_pushover(&mut self) {
        self.update_session(Session::run_pushover)
    }
    pub fn run_time_history_from_library(&mut self) {
        self.update_session(Session::run_time_history_from_library)
    }
    pub fn run_design_check(&mut self) {
        self.update_session(Session::run_design_check)
    }
}
