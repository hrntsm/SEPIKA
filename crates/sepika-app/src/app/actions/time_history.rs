//! 時刻歴応答解析。

use super::*;
use crate::app::vibration::vibration_th_dir_from_th;

impl App {
    pub fn time_history_input(
        &self,
        wave: sepika_solver::dynamic::timehistory::GroundMotion,
        wave_name: String,
    ) -> TimeHistoryInput<sepika_solver::dynamic::timehistory::GroundMotion> {
        let cfg = self.core.analysis_cfg;
        let raw_identity = crate::app::vibration::vibration_identity(&wave);
        let analysis_identity = crate::app::vibration::vibration_identity(&(
            &raw_identity,
            crate::app::vibration::vibration_settings(cfg, false),
        ));
        let identity = self.time_history_identity(&analysis_identity);
        let target = self
            .core
            .model
            .vibration_cases
            .iter()
            .find(|c| c.input_identity.as_ref() == Some(&identity))
            .map(|c| c.id.0);
        TimeHistoryInput {
            data: wave,
            source: TimeHistorySource {
                raw_identity,
                cfg,
                wave_name,
                identity,
                analysis_identity,
                dependency_identity: None,
                target,
            },
        }
    }

    pub(in crate::app) fn apply_time_history_result(
        &mut self,
        res: Result<sepika_solver::dynamic::timehistory::ResponseResult, String>,
        source: TimeHistorySource,
    ) {
        let scope = DiagnosticScope::history(&source, false);
        self.clear_attempt(&scope);
        match res {
            Ok(res) => {
                if source.target.is_some_and(|id| {
                    !self.core.model.vibration_cases.iter().any(|c| {
                        c.id.0 == id && c.input_identity.as_ref() == Some(&source.identity)
                    })
                }) {
                    self.report_error("開始時の振動ケースが存在しないか入力識別が変更されたため、解析結果を破棄しました。");
                    return;
                }
                let input = self.vibration_result_input(&source);
                let dir = vibration_th_dir_from_th(source.cfg.th_dir);
                let case_id = self.core.model.upsert_vibration_case(
                    source.wave_name,
                    dir,
                    source.cfg.th_nonlinear,
                    Some(source.identity),
                );
                let mut bundle = self.take_results_for_analysis();
                let key = ResultInputKey::TimeHistory(case_id);
                bundle
                    .reference_vibration_settings
                    .retain(|(saved, _)| *saved != key);
                bundle.reference_vibration_settings.push((key, source.cfg));
                bundle
                    .calculation_records
                    .damping
                    .retain(|(id, _)| *id != case_id);
                if let Some(diagnostic) = source.cfg.damping_diagnostic() {
                    bundle
                        .calculation_records
                        .damping
                        .push((case_id, diagnostic));
                }
                bundle.record_scoped_input(
                    ResultInputKey::TimeHistory(case_id),
                    input,
                    self.result_source_reference(),
                );
                bundle.upsert_time_history(case_id, res);
                self.core.scoped.results = Some(bundle);
                self.set_spatial_time_history_view(case_id);
                self.core.scoped.staleness.mark_non_calc_edited();
                self.core.scoped.staleness.mark_fresh();
                self.core.scoped.last_error = None;
            }
            Err(e) => self.calculation_error(scope, e),
        }
    }

    /// 入力波による時刻歴応答解析を実行する。表示名は「入力波」。
    pub fn run_time_history(&mut self, wave: sepika_solver::dynamic::timehistory::GroundMotion) {
        let input = self.time_history_input(wave, "入力波".into());
        self.run_time_history_input(input);
    }

    fn run_time_history_input(
        &mut self,
        mut input: TimeHistoryInput<sepika_solver::dynamic::timehistory::GroundMotion>,
    ) {
        if !self.begin_analysis() {
            return;
        }
        input.source.cfg.th_dt = input.data.dt;
        self.bind_time_history_source(&mut input.source, false);
        self.accept_time_history_reference(&input.source, false);
        let res = sepika_job::compute::compute_time_history(
            self.core.model.clone(),
            input.source.cfg,
            input.data,
        )
        .map_err(|e| e.to_string());
        self.apply_time_history_result(res, input.source);
    }

    /// 入力波による時刻歴をバックグラウンドで実行する。実行中なら起動しない。
    pub fn start_time_history_job(
        &mut self,
        wave: sepika_solver::dynamic::timehistory::GroundMotion,
    ) {
        let input = self.time_history_input(wave, "入力波".into());
        self.start_time_history_input_job(input);
    }

    pub fn start_time_history_input_job(
        &mut self,
        input: TimeHistoryInput<sepika_solver::dynamic::timehistory::GroundMotion>,
    ) {
        if !self.time_history_source_is_unchanged(&input.source) {
            return;
        }
        if !self.begin_analysis_job() {
            return;
        }
        let TimeHistoryInput {
            data: wave,
            mut source,
        } = input;
        source.cfg.th_dt = wave.dt;
        self.bind_time_history_source(&mut source, false);
        self.accept_time_history_reference(&source, false);
        let model = self.core.model.clone();
        let cfg = source.cfg;
        let kind = AnalysisJobKind::TimeHistory {
            nonlinear: cfg.th_nonlinear,
        };
        self.spawn_analysis_job(kind, move || {
            JobResult::TimeHistory(
                Box::new(Self::run_compute(|| {
                    sepika_job::compute::compute_time_history(model, cfg, wave)
                        .map_err(|e| e.to_string())
                })),
                Box::new(source),
            )
        });
    }

    pub(crate) fn time_history_source_is_unchanged(&mut self, source: &TimeHistorySource) -> bool {
        if bincode::serialize(&source.cfg).unwrap()
            != bincode::serialize(&self.core.analysis_cfg).unwrap()
        {
            self.report_error("波形生成後に計算設定が変更されたため起動できません。波形を生成・読込し直してください。");
            return false;
        }
        true
    }

    pub fn sample_wave(
        cfg: &AnalysisSettings,
    ) -> sepika_job::JobResult<sepika_solver::dynamic::timehistory::GroundMotion> {
        sepika_job::sample_ground_motion(cfg)
    }

    /// 正弦減衰のサンプル地震波で時刻歴解析を要求する。
    pub fn request_time_history_sample(&mut self) {
        if let Some(input) = self.sample_time_history_input() {
            self.request_analysis(PendingAnalysis::TimeHistory(Box::new(input)));
        }
    }

    /// 正弦減衰のサンプル地震波を生成して時刻歴解析を実行する（同期）。
    pub fn run_time_history_sample(&mut self) {
        self.core.analysis_cfg.apply_parallelism();
        if let Some(input) = self.sample_time_history_input() {
            self.run_time_history_input(input);
        }
    }

    fn sample_time_history_input(
        &mut self,
    ) -> Option<TimeHistoryInput<sepika_solver::dynamic::timehistory::GroundMotion>> {
        self.clear_attempt(&DiagnosticScope::Wave(false));
        match Self::sample_wave(&self.core.analysis_cfg) {
            Ok(wave) => Some(self.time_history_input(wave, "サンプル".into())),
            Err(e) => {
                self.calculation_error(DiagnosticScope::Wave(false), e.to_string());
                None
            }
        }
    }
}
