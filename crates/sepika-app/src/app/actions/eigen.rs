//! 固有値解析。

use super::*;

impl App {
    /// 固有値解析を実行し、結果を `self.core.scoped.results` に格納する（同期）。
    pub fn run_eigen(&mut self, n_modes: usize) {
        if !self.begin_analysis() {
            return;
        }
        let res = sepika_job::compute::compute_eigen(self.core.model.clone(), n_modes)
            .map_err(|e| e.to_string());
        self.apply_eigen_result(res);
    }

    /// 固有値解析をバックグラウンドスレッドで実行する（解析パネル「▶ 実行」の入口）。
    pub fn start_eigen_job(&mut self, n_modes: usize) {
        if !self.begin_analysis_job() {
            return;
        }
        let model = self.core.model.clone();
        self.spawn_analysis_job(AnalysisJobKind::Eigen, move || {
            JobResult::Modal(Self::run_compute(|| {
                sepika_job::compute::compute_eigen(model, n_modes).map_err(|e| e.to_string())
            }))
        });
    }

    /// `compute_eigen` の結果を適用する（bundle 格納・最終実行時刻更新）。
    pub(super) fn apply_eigen_result(
        &mut self,
        res: Result<sepika_solver::dynamic::eigen::ModalResult, String>,
    ) {
        let input_key = ResultInputKey::Modal;
        let input = self.result_input(&input_key);
        let scope = DiagnosticScope::Modal;
        self.clear_attempt(&scope);
        match res {
            Ok(modal) => {
                let mut bundle = self.take_results_for_analysis();
                bundle.record_scoped_input(input_key, input, self.result_source_reference());
                bundle.modal = Some(modal);
                self.core.scoped.results = Some(bundle);
                self.core.scoped.staleness.last_run = Some(sepika_job::record_time());
                if self.core.analysis_cfg.ai_mode == AiMode::SemiPrecise {
                    self.invalidate_frame_preparation_if_auto_load_inputs_changed();
                }
            }
            Err(e) => self.calculation_error(scope, e),
        }
    }
}
