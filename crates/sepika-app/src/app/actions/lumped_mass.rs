//! 質点系解析。

use super::*;
use crate::app::vibration::{lumped_vibration_dim_from_stick, lumped_vibration_dir_from_seismic};
use sepika_solver::dynamic::lumped_mass::LumpedMassResult;

impl App {
    fn lumped_static_and_pushover(
        &self,
    ) -> (
        Option<sepika_solver::statics::linear::StaticOnce>,
        Option<sepika_solver::statics::linear::StaticOnce>,
        Option<sepika_solver::nonlinear::pushover::PushoverResult>,
        Option<sepika_solver::nonlinear::pushover::PushoverResult>,
    ) {
        let res_x = self
            .core
            .scoped
            .results
            .as_ref()
            .and_then(|r| r.seismic(SeismicDir::X))
            .cloned();
        let res_y = self
            .core
            .scoped
            .results
            .as_ref()
            .and_then(|r| r.seismic(SeismicDir::Y))
            .cloned();
        let po_x = self
            .core
            .scoped
            .results
            .as_ref()
            .and_then(|r| r.pushover_x.clone());
        let po_y = self
            .core
            .scoped
            .results
            .as_ref()
            .and_then(|r| r.pushover_y.clone());
        (res_x, res_y, po_x, po_y)
    }

    /// 質点系固有値（時刻歴なし）をバックグラウンドで実行する。
    pub fn start_lumped_mass_eigen_job(&mut self) {
        self.start_lumped_mass_job(None, None);
    }

    /// 質点系時刻歴をバックグラウンドで実行する（固有値も同時に算定する）。
    pub fn start_lumped_mass_th_job(&mut self, accel: Vec<f64>) {
        let input = self.lumped_time_history_input(accel, "入力波".into());
        self.start_lumped_mass_th_input_job(input);
    }

    pub fn lumped_time_history_input(
        &self,
        accel: Vec<f64>,
        wave_name: String,
    ) -> TimeHistoryInput<Vec<f64>> {
        let cfg = self.core.analysis_cfg;
        let raw_identity = crate::app::vibration::vibration_identity(&(cfg.lumped_th_dt, &accel));
        let dependency_identity = self.lumped_prerequisite_identity();
        let analysis_identity = crate::app::vibration::vibration_identity(&(
            &accel,
            crate::app::vibration::vibration_settings(cfg, true),
            &dependency_identity,
        ));
        let identity = self.time_history_identity(&analysis_identity);
        let target = self
            .core
            .model
            .lumped_vibration_cases
            .iter()
            .find(|c| c.input_identity.as_ref() == Some(&identity))
            .map(|c| c.id.0);
        TimeHistoryInput {
            data: accel,
            source: TimeHistorySource {
                raw_identity,
                cfg,
                wave_name,
                identity,
                analysis_identity,
                dependency_identity: Some(dependency_identity),
                target,
            },
        }
    }

    pub fn start_lumped_mass_th_input_job(&mut self, input: TimeHistoryInput<Vec<f64>>) {
        if !self.time_history_source_is_unchanged(&input.source) {
            return;
        }
        self.start_lumped_mass_job(Some(input.data), Some(input.source));
    }

    fn start_lumped_mass_job(
        &mut self,
        accel: Option<Vec<f64>>,
        mut source: Option<TimeHistorySource>,
    ) {
        if !self.begin_analysis_job() {
            return;
        }
        let scope = source.as_ref().map_or(DiagnosticScope::Lumped, |s| {
            DiagnosticScope::history(s, true)
        });
        if self.core.analysis_cfg.lumped_dim
            == sepika_solver::dynamic::lumped_mass::StickDim::Planar
        {
            if let Err(error) =
                sepika_job::lumped_mass::validate_planar_lumped_floors(&self.core.model)
            {
                self.calculation_error(scope, error.to_string());
                return;
            }
        }
        if let Err(error) = self.require_lumped_prerequisites() {
            self.calculation_error(scope, error);
            return;
        }
        if source.as_ref().is_some_and(|source| {
            source.dependency_identity.as_ref() != Some(&self.lumped_prerequisite_identity())
        }) {
            self.report_error("波形生成後に質点系が使う静的・増分結果の生成入力が変更されたため起動できません。波形を生成・読込し直してください。");
            return;
        }
        if let Some(source) = source.as_mut() {
            self.bind_time_history_source(source, true);
            self.accept_time_history_reference(source, true);
        }
        let build_identity = source.is_none().then(|| self.lumped_model_input_identity());
        let model = self.core.model.clone();
        let cfg = self.core.analysis_cfg;
        let (res_x, res_y, po_x, po_y) = self.lumped_static_and_pushover();
        let kind = AnalysisJobKind::LumpedMass {
            time_history: accel.is_some(),
        };
        self.spawn_analysis_job(kind, move || {
            let computed = Self::run_compute(|| {
                match sepika_job::compute::compute_lumped_mass(
                    model,
                    cfg,
                    res_x,
                    res_y,
                    po_x,
                    po_y,
                    accel.as_deref(),
                ) {
                    Ok(result) => Ok(Ok(result)),
                    Err(sepika_job::JobError::LumpedIdentification(diagnostic)) => {
                        Ok(Err(diagnostic))
                    }
                    Err(error) => Err(error.to_string()),
                }
            });
            match computed {
                Ok(Err(diagnostic)) => JobResult::LumpedMassUnidentified(diagnostic),
                other => JobResult::LumpedMass(
                    Box::new(other.map(|r| r.expect("未同定は別結果として処理済み"))),
                    source.map(Box::new),
                    build_identity,
                ),
            }
        });
    }

    fn lumped_prerequisite_keys(&self) -> Vec<ResultInputKey> {
        use sepika_solver::dynamic::lumped_mass::StickDim;
        let cfg = self.core.analysis_cfg;
        let dirs: &[SeismicDir] = if cfg.lumped_dim == StickDim::Spatial {
            &[SeismicDir::X, SeismicDir::Y]
        } else {
            std::slice::from_ref(&cfg.lumped_dir)
        };
        let mut keys = Vec::new();
        for &dir in dirs {
            keys.push(ResultInputKey::Static(StaticCaseKey::Seismic(dir)));
            if cfg.lumped_nonlinear {
                keys.push(ResultInputKey::Pushover(dir));
            }
        }
        keys
    }

    fn lumped_prerequisite_identity(&self) -> String {
        let inputs: Vec<_> = self
            .lumped_prerequisite_keys()
            .into_iter()
            .map(|key| {
                let input = self.core.scoped.results.as_ref().and_then(|bundle| {
                    bundle
                        .input_records
                        .iter()
                        .find(|(saved, _)| *saved == key)
                        .map(|(_, input)| input.as_slice())
                });
                (key, input)
            })
            .collect();
        crate::app::vibration::vibration_identity(&inputs)
    }

    pub(crate) fn lumped_model_input_identity(&self) -> String {
        let c = self.core.analysis_cfg;
        crate::app::vibration::vibration_identity(&(
            self.core.model.calculation_model(),
            c.lumped_mass_type,
            c.lumped_dim,
            c.lumped_stiffness_source(),
            c.lumped_dir,
            c.lumped_nonlinear,
            c.lumped_nonlinear.then_some(c.lumped_fit_method),
            c.lumped_n_modes,
            self.lumped_prerequisite_identity(),
        ))
    }

    pub fn lumped_window_is_current(&self) -> bool {
        self.core.scoped.view_lumped_vibration_case.is_some()
            || self
                .core
                .scoped
                .results
                .as_ref()
                .and_then(|b| b.lumped_input_identity.as_ref())
                .is_some_and(|identity| *identity == self.lumped_model_input_identity())
    }

    pub(crate) fn invalidate_lumped_mass_view(&mut self) {
        if let Some(bundle) = self.core.scoped.results.as_mut() {
            bundle.lumped = None;
            bundle.lumped_input_identity = None;
        }
        self.core.scoped.stick_response = None;
        self.core.scoped.view_lumped_vibration_case = None;
    }

    pub fn require_lumped_prerequisites(&self) -> Result<(), String> {
        for key in self.lumped_prerequisite_keys() {
            let (exists, label) = match key {
                ResultInputKey::Static(StaticCaseKey::Seismic(dir)) => (
                    self.core
                        .scoped
                        .results
                        .as_ref()
                        .and_then(|r| r.seismic(dir))
                        .is_some(),
                    format!("地震静的 {dir:?}"),
                ),
                ResultInputKey::Pushover(dir) => (
                    self.core
                        .scoped
                        .results
                        .as_ref()
                        .and_then(|r| r.pushover_for_dir(dir))
                        .is_some(),
                    format!("増分解析 {dir:?}"),
                ),
                _ => unreachable!(),
            };
            if !exists {
                return Err(format!(
                    "{label} の結果がありません。{label} を再実行してください。"
                ));
            }
            self.require_result_input(key)?;
        }
        Ok(())
    }

    pub(in crate::app) fn apply_lumped_identification_failure(
        &mut self,
        failure: sepika_solver::dynamic::lumped_mass::LumpedMassIdentificationFailure,
    ) {
        let reason = failure.reason.clone();
        let mut bundle = self.take_results_for_analysis();
        bundle.lumped = None;
        bundle.lumped_input_identity = None;
        bundle.lumped_identification_failure = Some(failure);
        self.core.scoped.stick_response = None;
        self.core.scoped.view_lumped_vibration_case = None;
        self.core.scoped.results = Some(bundle);
        self.core.scoped.staleness.mark_non_calc_edited();
        self.calculation_error(DiagnosticScope::Lumped, reason);
    }

    #[cfg(any(test, feature = "test-support"))]
    pub fn apply_lumped_mass_result(
        &mut self,
        res: Result<LumpedMassResult, String>,
        source: Option<TimeHistorySource>,
    ) {
        let identity = source.is_none().then(|| self.lumped_model_input_identity());
        self.apply_lumped_mass_result_with_identity(res, source, identity);
    }

    pub(in crate::app) fn apply_lumped_mass_result_with_identity(
        &mut self,
        res: Result<LumpedMassResult, String>,
        source: Option<TimeHistorySource>,
        build_identity: Option<String>,
    ) {
        if source.is_none()
            && build_identity
                .as_ref()
                .is_none_or(|identity| *identity != self.lumped_model_input_identity())
        {
            self.report_error("質点系の開始後に生成条件が変わったため結果を破棄しました。質点系を再実行してください。");
            return;
        }
        let scope = source.as_ref().map_or(DiagnosticScope::Lumped, |s| {
            DiagnosticScope::history(s, true)
        });
        self.clear_attempt(&scope);
        match res {
            Ok(result) => {
                if result.response.is_some() && source.is_none() {
                    self.report_error(
                        "質点系時刻歴の入力識別情報がありません。再実行してください。",
                    );
                    return;
                }
                if source.as_ref().is_some_and(|s| {
                    s.target.is_some_and(|id| {
                        !self
                            .core
                            .model
                            .lumped_vibration_cases
                            .iter()
                            .any(|c| c.id.0 == id && c.input_identity.as_ref() == Some(&s.identity))
                    })
                }) {
                    self.report_error("開始時の質点系振動ケースが存在しないか入力識別が変更されたため、解析結果を破棄しました。");
                    return;
                }
                for item in &result.model.identifications {
                    if item.fit.unstable_yield {
                        let [lo, hi] = item.fit.yield_range_mm;
                        let story = &self.core.model.stories[item.story.index()].name;
                        self.append_analysis_notice(format!("警告 階 {story} / {:?} 等価降伏変位の同定が不安定です。採用 {:.4} mm、競合候補 {:.4}〜{:.4} mm。塑性率を過小評価する可能性があります。",item.dir,item.fit.skeleton.d2,lo,hi));
                    }
                }
                let mut bundle = self.take_results_for_analysis();
                bundle.lumped_identification_failure = None;
                bundle.lumped_input_identity = build_identity;
                if let Some(source) = source {
                    let input = self.vibration_result_input(&source);
                    let dir = lumped_vibration_dir_from_seismic(source.cfg.lumped_dir);
                    let dim = lumped_vibration_dim_from_stick(source.cfg.lumped_dim);
                    let case_id = self.core.model.upsert_lumped_vibration_case(
                        source.wave_name,
                        dir,
                        source.cfg.lumped_nonlinear,
                        dim,
                        Some(source.identity),
                    );
                    let key = ResultInputKey::LumpedTimeHistory(case_id);
                    bundle
                        .reference_vibration_settings
                        .retain(|(saved, _)| *saved != key);
                    let mut recorded = source.cfg;
                    recorded.spatial_lumped_stiffness = recorded.lumped_stiffness_source();
                    bundle
                        .reference_vibration_settings
                        .push((key.clone(), recorded));
                    bundle.record_scoped_input(key, input, self.result_source_reference());
                    bundle.upsert_lumped_result(case_id, result.clone());
                    self.core.scoped.results = Some(bundle);
                    self.set_lumped_mass_view(Some(case_id), result);
                    self.core.scoped.staleness.mark_non_calc_edited();
                    self.core.scoped.staleness.mark_fresh();
                } else {
                    self.core.scoped.results = Some(bundle);
                    self.set_lumped_mass_view(None, result);
                    self.core.scoped.staleness.mark_non_calc_edited();
                    self.core.scoped.staleness.last_run = Some(sepika_job::record_time());
                }
                self.core.scoped.last_error = None;
            }
            Err(e) => self.calculation_error(scope, e),
        }
    }

    /// 質点系サンプル波で時刻歴を開始する。
    pub fn start_lumped_mass_sample_th_job(&mut self) {
        self.clear_attempt(&DiagnosticScope::Wave(true));
        let wave = match sepika_job::sample_lumped_ground_motion(&self.core.analysis_cfg) {
            Ok(wave) => wave,
            Err(e) => {
                self.calculation_error(DiagnosticScope::Wave(true), e.to_string());
                return;
            }
        };
        match sepika_job::lumped_accel_from_wave(&wave, self.core.analysis_cfg.lumped_dir) {
            Ok(accel) => {
                let input = self.lumped_time_history_input(accel, "サンプル".into());
                self.request_analysis(PendingAnalysis::LumpedMassTimeHistory(Box::new(input)));
            }
            Err(e) => self.calculation_error(DiagnosticScope::Wave(true), e),
        }
    }

    /// 波形ライブラリの選択波形で質点系時刻歴を開始する。
    pub fn start_lumped_mass_library_th_job(&mut self) {
        if self.core.scoped.lumped_wave_library_selection.is_none() {
            return;
        }
        let Some(dir) = sepika_io::wave_library::wave_library_dir() else {
            self.report_error("波形ライブラリの保存先を特定できませんでした。".to_string());
            return;
        };
        self.start_lumped_mass_library_th_job_in(&dir);
    }

    pub fn start_lumped_mass_library_th_job_in(&mut self, dir: &std::path::Path) {
        let Some(name) = self.core.scoped.lumped_wave_library_selection.clone() else {
            return;
        };
        let Some(file) = self.read_wave_file(&dir.join(&name)) else {
            return;
        };
        let accel = match sepika_io::wave_csv::parse_single(&file.content) {
            Ok(accel) => accel,
            Err(error) => {
                self.report_error(error);
                return;
            }
        };
        self.core.scoped.lumped_wave_library_selected_sha256 = Some(file.sha256);
        let input = self.lumped_time_history_input(accel, name);
        self.request_analysis(PendingAnalysis::LumpedMassTimeHistory(Box::new(input)));
    }

    pub fn set_lumped_wave_library_selection(&mut self, name: Option<String>) {
        if name != self.core.scoped.lumped_wave_library_selection {
            self.core.scoped.lumped_wave_library_selection = name;
            self.core.scoped.lumped_wave_library_selected_sha256 = None;
        }
    }
}

#[cfg(test)]
mod tests {

    use super::*;
    use sepika_solver::dynamic::lumped_mass::{LumpedStiffnessSource, StickDim};

    #[test]
    fn identified_bending_metadata_and_both_ductilities_survive_public_project_roundtrip() {
        use sepika_core::ids::StoryId;
        use sepika_core::model::Story;
        use sepika_solver::dynamic::lumped_mass::*;
        let fit = identify_story_trilinear(
            &[(2.0, 200.0), (5.0, 320.0), (10.0, 519.0)],
            StoryFitOptions {
                initial_stiffness: 100.0,
                method: StoryFitMethod::FixedThird {
                    third: ThirdStiffness::EndFraction(0.4),
                    secant_ratio: None,
                },
                identification_limit: 10.0,
                manual_interval: None,
            },
        )
        .unwrap();
        let mut model = LumpedMassModel::from_stories(
            LumpedMassType::EquivalentBendingShear,
            vec![StoryStick {
                story: StoryId(0),
                mass: 1.0,
                height: 3000.0,
                skeleton: fit.skeleton,
            }],
        );
        model.bending = vec![StoryBending {
            ei_x: 0.0,
            ei_y: 1e12,
            inertia: [0.0, 1e6, 0.0],
        }];
        model.identifications = vec![StoryIdentification {
            story: StoryId(0),
            dir: SeismicDir::X,
            fit,
            source_target: sepika_solver::nonlinear::pushover::PushoverTarget {
                max_disp: Some(20.0),
                max_drift_angle: None,
                min_stiffness_ratio: None,
            },
            bending_yield_drift: fit.skeleton.q2 * 0.009,
        }];
        let modal = lumped_mass_eigen(&model, 2).unwrap();
        let acceleration = vec![0.0, 10.0, -10.0, 0.0];
        let response = bending_shear_time_history(&model, &acceleration, 0.01, 0.02).unwrap();
        let expected_main = response.story_ductility.clone();
        let expected_response = response.directional.clone();
        let expected_modes = modal.participation.clone();
        let expected_energy = response.energy.clone();
        let expected_damping = response.initial_modal_damping.clone();
        let expected_total = response.story_total_ductility.clone().unwrap();
        let mut app = App::default();
        let building = sepika_core::model::Model {
            stories: vec![
                Story::new(StoryId(0), "1F".into(), Some(0.0), Some(0.0)),
                Story::new(StoryId(1), "2F".into(), Some(3000.0), Some(0.0)),
            ],
            ..Default::default()
        };
        app.load_model(building);
        app.core.analysis_cfg.lumped_mass_type = LumpedMassType::EquivalentBendingShear;
        app.core.analysis_cfg.lumped_nonlinear = true;
        let initial_model = app.lumped_model_input_identity();
        let initial_wave = app
            .lumped_time_history_input(acceleration.clone(), "独立骨格".into())
            .source;
        app.core.analysis_cfg.lumped_fit_method = fit.options.method;
        assert_ne!(initial_model, app.lumped_model_input_identity());
        let mut source = app
            .lumped_time_history_input(acceleration, "独立骨格".into())
            .source;
        assert_ne!(initial_wave.identity, source.identity);
        app.bind_time_history_source(&mut source, true);
        app.accept_time_history_reference(&source, true);
        app.apply_lumped_mass_result(
            Ok(LumpedMassResult {
                model,
                modal,
                response: Some(response),
            }),
            Some(source),
        );
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
        assert!(fit.unstable_yield);
        let notice = app.core.scoped.last_notice.as_deref().unwrap();
        assert!(
            notice.contains("過小評価") && notice.contains("競合候補"),
            "{notice}"
        );
        let path = crate::app::tests::test_tmp().join("issue1087_identified.ovika");
        app.save_project_to(path.clone());
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
        let mut restored = App::default();
        restored.open_project_from(path.clone());
        assert!(
            restored.core.scoped.last_error.is_none(),
            "{:?}",
            restored.core.scoped.last_error
        );
        let result = restored
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .lumped
            .as_ref()
            .unwrap();
        assert_eq!(
            restored.core.analysis_cfg.lumped_fit_method,
            fit.options.method
        );
        assert_eq!(result.model.identifications[0].fit, fit);
        assert_eq!(
            result.model.identifications[0].bending_yield_drift,
            fit.skeleton.q2 * 0.009
        );
        assert_eq!(
            result.model.identifications[0].source_target.max_disp,
            Some(20.0)
        );
        let response = result.response.as_ref().unwrap();
        assert_eq!(response.story_ductility, expected_main);
        assert_eq!(response.directional, expected_response);
        assert_eq!(result.modal.participation, expected_modes);
        assert_eq!(response.energy, expected_energy);
        assert_eq!(response.initial_modal_damping, expected_damping);
        assert_eq!(
            response.story_total_ductility.as_ref().unwrap(),
            &expected_total
        );
        std::fs::remove_file(path).unwrap();
    }

    include!("../../../tests/support/lumped_mass_fixtures.rs");

    #[test]
    fn planar_attempts_report_the_unsupported_floor_before_missing_static_results() {
        let mut app = App::default();
        app.load_model(crate::sample::portal_frame());
        app.core.model.stories[0].sl_offset_mm = Some(500.0);
        app.generate_stories_action();
        let base = &app.core.model.stories[0];
        assert!(app.core.model.diaphragms_of(base.id).next().is_none());
        let expected = format!("階 {} に剛床がありません", base.name);
        app.start_lumped_mass_eigen_job();
        assert!(app
            .core
            .scoped
            .last_error
            .as_ref()
            .is_some_and(|error| error.contains(&expected)));
        app.start_lumped_mass_th_job(vec![0.0, 1.0]);
        assert!(app
            .core
            .scoped
            .last_error
            .as_ref()
            .is_some_and(|error| error.contains(&expected)));
        assert!(app.core.scoped.job.is_none());
        assert!(app.core.model.lumped_vibration_cases.is_empty());
    }

    #[test]
    fn planar_column_ki_results_from_the_previous_contract_are_not_restored() {
        use sepika_core::result_contract::{ANALYSIS_CONTRACT_VERSION, DESIGN_CONTRACT_VERSION};
        let mut app = portal_app();
        let mut old = crate::app::tests::dummy_lumped(0.5, true);
        old.model.stiffness_source = LumpedStiffnessSource::ColumnKi;
        let input = app.lumped_time_history_input(vec![0.0, 1.0], "旧方式".into());
        app.apply_lumped_mass_result(Ok(old), Some(input.source));
        let old_case = app.core.model.lumped_vibration_cases[0].id;
        app.core.analysis_cfg.spatial_lumped_stiffness = LumpedStiffnessSource::ColumnKi;
        let (loaded, path) = crate::app::result_contract_tests::restore(
            &app,
            Some(ANALYSIS_CONTRACT_VERSION - 1),
            Some(DESIGN_CONTRACT_VERSION),
            "planar-column-ki",
        );
        let results = loaded.core.scoped.results.as_ref().unwrap();
        assert!(results.lumped.is_none());
        assert!(results.lumped_result_for(old_case).is_none());
        assert!(loaded
            .require_result_input(ResultInputKey::LumpedTimeHistory(old_case))
            .is_err());
        assert_eq!(
            loaded.core.analysis_cfg.lumped_stiffness_source(),
            LumpedStiffnessSource::StoryQd
        );
        assert_eq!(
            loaded.core.analysis_cfg.spatial_lumped_stiffness,
            LumpedStiffnessSource::ColumnKi
        );
        let _ = std::fs::remove_file(path);
    }

    #[test]
    fn planar_time_history_records_story_qd_even_with_spatial_column_ki_selected() {
        let mut app = App::default();
        let input = |app: &App| app.lumped_time_history_input(vec![0.0, 1.0], "波形".into());
        let recorded = |app: &App| {
            app.core
                .scoped
                .results
                .as_ref()
                .unwrap()
                .reference_vibration_settings
                .last()
                .unwrap()
                .1
                .spatial_lumped_stiffness
        };
        let before = input(&app).source;
        app.core.analysis_cfg.spatial_lumped_stiffness = LumpedStiffnessSource::ColumnKi;
        let planar = input(&app).source;
        assert_eq!(planar.identity, before.identity);
        app.apply_lumped_mass_result(Ok(crate::app::tests::dummy_lumped(0.5, true)), Some(planar));
        assert_eq!(recorded(&app), LumpedStiffnessSource::StoryQd);
        app.core.analysis_cfg.lumped_dim = StickDim::Spatial;
        let spatial = input(&app).source;
        assert_ne!(spatial.identity, before.identity);
        app.apply_lumped_mass_result(
            Ok(crate::app::tests::dummy_lumped(0.5, true)),
            Some(spatial),
        );
        assert_eq!(recorded(&app), LumpedStiffnessSource::ColumnKi);
    }

    #[test]
    fn both_nonlinear_model_types_require_current_elastic_static_and_pushover() {
        use sepika_solver::dynamic::lumped_mass::LumpedMassType;
        let mut app = portal_app();
        app.core.analysis_cfg.lumped_dim = StickDim::Planar;
        app.core.analysis_cfg.lumped_nonlinear = true;
        app.core.analysis_cfg.lumped_dir = SeismicDir::X;
        let key = ResultInputKey::Static(StaticCaseKey::Seismic(SeismicDir::X));
        remove_slot(app.core.scoped.results.as_mut().unwrap(), &key);
        assert!(app
            .require_lumped_prerequisites()
            .unwrap_err()
            .contains("地震静的 X"));
        app.core.analysis_cfg.lumped_mass_type = LumpedMassType::EquivalentBendingShear;
        let error = app.require_lumped_prerequisites().unwrap_err();
        assert!(error.contains("地震静的 X"), "{error}");
        app.run_seismic(SeismicDir::X);
        assert!(app.require_lumped_prerequisites().is_ok());
        app.core.model.materials[0].young *= 0.5;
        let error = app.require_lumped_prerequisites().unwrap_err();
        assert!(error.contains("再実行"), "{error}");
    }
}
