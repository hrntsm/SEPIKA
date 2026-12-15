use super::tests::{dummy_lumped, dummy_th, test_tmp, wait_for_job};
use super::*;

include!("../../../sepika-app/tests/support/vibration_ownership_fixtures.rs");

fn ownership_result(marker: f64) -> sepika_solver::dynamic::timehistory::ResponseResult {
    let mut result = dummy_th(vec![0.0, 0.02]);
    result.peak_disp = vec![[marker, 0.0, 0.0, 0.0, 0.0, 0.0]];
    result
}

fn ownership_job(app: &mut App, result: Option<JobResult>) {
    let (tx, rx) = std::sync::mpsc::channel();
    app.session.core.scoped.job = Some(app.test_job("所属fixture", rx));
    if let Some(result) = result {
        tx.send(result).unwrap();
    }
}

fn ownership_unset_portal() -> App {
    let mut model = crate::sample::portal_frame();
    let mut base = model.elements[2].clone();
    base.id = sepika_core::ids::ElemId(3);
    base.nodes = [NodeId(0), NodeId(1)].into_iter().collect();
    model.elements.push(base);
    let mut app = ownership_portal();
    app.load_model(crate::app::tests::with_explicit_pushover_gravity(model));
    app.generate_stories_action();
    app.update_session(Session::ensure_preparation);
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    let (floor, wall) = app.session.core.model.unset_plate_assignment_regions();
    assert!(!floor.is_empty() || !wall.is_empty());
    app
}

#[test]
fn lumped_time_history_ownership_distinguishes_current_pushover_generation_conditions() {
    use sepika_solver::dynamic::lumped_mass::{LumpedStiffnessSource, StickDim};
    let mut app = ownership_unset_portal();
    app.session.core.analysis_cfg.ai_mode = AiMode::Approx;
    app.session.core.analysis_cfg.lumped_dim = StickDim::Planar;
    app.session.core.analysis_cfg.spatial_lumped_stiffness = LumpedStiffnessSource::StoryQd;
    app.session.core.analysis_cfg.lumped_dir = SeismicDir::X;
    app.session.core.analysis_cfg.lumped_nonlinear = true;
    app.session.core.analysis_cfg.push_dir = SeismicDir::X;
    app.session.core.analysis_cfg.push_steps = 10;
    app.run_seismic(SeismicDir::X);
    let mut sources = Vec::new();
    let mut predecessors = Vec::new();
    for max_disp_mm in [30.0, 100.0] {
        app.session.core.analysis_cfg.push_use_max_disp = true;
        app.session.core.analysis_cfg.push_use_drift_angle = false;
        app.session.core.analysis_cfg.push_max_disp = max_disp_mm;
        app.run_pushover();
        assert!(
            app.session.core.scoped.last_error.is_none(),
            "{:?}",
            app.session.core.scoped.last_error
        );
        assert!(app
            .require_result_input(ResultInputKey::Pushover(SeismicDir::X))
            .is_ok());
        crate::app::tests::install_independent_lumped_backbone(&mut app, max_disp_mm);
        predecessors.push(
            bincode::serialize(
                app.session
                    .core
                    .scoped
                    .results
                    .as_ref()
                    .unwrap()
                    .pushover_x
                    .as_ref()
                    .unwrap(),
            )
            .unwrap(),
        );
        let input = app.lumped_time_history_input(vec![0.0, 1.0, -1.0], "同名.csv".into());
        sources.push(input.source.identity.clone());
        app.session.start_lumped_mass_th_input_job(input);
        assert!(
            app.session.core.scoped.job.is_some(),
            "{:?}",
            app.session.core.scoped.last_error
        );
        wait_for_job(&mut app);
        assert!(
            app.session.core.scoped.last_error.is_none(),
            "{:?}",
            app.session.core.scoped.last_error
        );
    }
    assert_ne!(predecessors[0], predecessors[1]);
    assert_ne!(sources[0], sources[1]);
    assert_eq!(app.session.core.model.lumped_vibration_cases.len(), 2);
    let first = app.session.core.model.lumped_vibration_cases[0].id;
    let second = app.session.core.model.lumped_vibration_cases[1].id;
    let original = bincode::serialize(
        app.session
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .lumped_result_for(first)
            .unwrap(),
    )
    .unwrap();
    let rerun = app.lumped_time_history_input(vec![0.0, 1.0, -1.0], "同名.csv".into());
    assert_eq!(rerun.source.target, Some(second.0));
    assert_eq!(rerun.source.identity, sources[1]);
    app.session.start_lumped_mass_th_input_job(rerun);
    assert!(
        app.session.core.scoped.job.is_some(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    wait_for_job(&mut app);
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    assert_eq!(app.session.core.model.lumped_vibration_cases.len(), 2);
    assert_eq!(
        app.session
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .lumped_results
            .len(),
        2
    );
    assert_eq!(
        original,
        bincode::serialize(
            app.session
                .core
                .scoped
                .results
                .as_ref()
                .unwrap()
                .lumped_result_for(first)
                .unwrap()
        )
        .unwrap()
    );
    let path = test_tmp().join("ownership611-upstream.ovika");
    app.save_project_to(path.clone());
    let mut loaded = App::default();
    loaded.open_project_from(path.clone());
    assert!(
        loaded.session.core.scoped.last_error.is_none(),
        "{:?}",
        loaded.session.core.scoped.last_error
    );
    assert_eq!(
        loaded.session.core.model.lumped_vibration_cases,
        app.session.core.model.lumped_vibration_cases
    );
    assert!(loaded
        .require_result_input(ResultInputKey::LumpedTimeHistory(first))
        .is_ok());
    assert!(loaded
        .require_result_input(ResultInputKey::LumpedTimeHistory(second))
        .is_ok());
    let _ = std::fs::remove_file(path);
    {
        let input = app.lumped_time_history_input(vec![0.0, 1.0, -1.0], "同名.csv".into());
        let cfg = app.session.core.analysis_cfg;
        app.request_analysis(PendingAnalysis::LumpedMassTimeHistory(Box::new(input)));
        assert!(app.session.core.scoped.pending_unset_analysis.is_some());
        assert!(app.session.core.scoped.job.is_none());
        app.session.core.analysis_cfg.push_max_disp = 5.0;
        app.run_pushover();
        assert!(
            app.session.core.scoped.last_error.is_none(),
            "{:?}",
            app.session.core.scoped.last_error
        );
        app.session.core.analysis_cfg = cfg;
        let before = bincode::serialize(app.session.core.scoped.results.as_ref().unwrap()).unwrap();
        let cases = app.session.core.model.lumped_vibration_cases.clone();
        let view = app.session.core.scoped.view_lumped_vibration_case;
        let fresh = (
            app.session.core.scoped.staleness.results_stale,
            app.session.core.scoped.staleness.last_run,
        );
        app.resume_pending_analysis();
        assert!(app.session.core.scoped.job.is_none());
        assert!(app
            .session
            .core
            .scoped
            .last_error
            .as_deref()
            .is_some_and(|e| e.contains("増分解析 X") || e.contains("生成入力が変更")));
        assert_eq!(
            before,
            bincode::serialize(app.session.core.scoped.results.as_ref().unwrap()).unwrap()
        );
        assert_eq!(cases, app.session.core.model.lumped_vibration_cases);
        assert_eq!(view, app.session.core.scoped.view_lumped_vibration_case);
        assert_eq!(
            fresh,
            (
                app.session.core.scoped.staleness.results_stale,
                app.session.core.scoped.staleness.last_run
            )
        );
    }
}

#[test]
fn time_history_ownership_real_request_waits_then_runs_original_input_after_selection_change() {
    let mut app = ownership_unset_portal();
    let input_a = app
        .time_history_input(ownership_wave(1.0, 0.02), "A.csv".into())
        .unwrap();
    app.session.apply_test_result(JobResult::TimeHistory(
        Box::new(Ok(ownership_result(11.0))),
        Box::new(input_a.source),
    ));
    let id_a = app.session.core.model.vibration_cases[0].id;
    let input = app
        .time_history_input(ownership_wave(0.0, 0.02), "B.csv".into())
        .unwrap();
    let expected_identity = input.source.identity.clone();
    app.request_analysis(PendingAnalysis::TimeHistory(Box::new(input)));
    assert!(app.session.core.scoped.pending_unset_analysis.is_some());
    assert!(app.session.core.scoped.job.is_none());
    app.session.set_wave_library_selection(Some("A.csv".into()));
    app.resume_pending_analysis();
    assert!(app.session.core.scoped.pending_unset_analysis.is_none());
    assert!(
        app.session.core.scoped.job.is_some(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    wait_for_job(&mut app);
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    assert_eq!(app.session.core.model.vibration_cases.len(), 2);
    assert_eq!(app.session.core.model.vibration_cases[1].wave_name, "B.csv");
    assert_eq!(
        app.session.core.model.vibration_cases[1]
            .input_identity
            .as_ref(),
        Some(&expected_identity)
    );
    assert_eq!(
        app.session
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .time_history_for(id_a)
            .unwrap()
            .peak_disp[0][0],
        11.0
    );
    let id_b = app.session.core.model.vibration_cases[1].id;
    assert!(app
        .session
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .time_history_for(id_b)
        .unwrap()
        .peak_disp
        .iter()
        .flatten()
        .all(|d| *d == 0.0));
    assert_eq!(app.session.core.scoped.view_vibration_case, Some(id_b));
}

#[test]
fn time_history_ownership_real_request_cancellation_preserves_both_result_kinds() {
    for lumped in [false, true] {
        let mut app = ownership_unset_portal();
        let source = app
            .time_history_input(ownership_wave(1.0, 0.02), "A".into())
            .unwrap()
            .source;
        app.session.apply_test_result(JobResult::TimeHistory(
            Box::new(Ok(ownership_result(11.0))),
            Box::new(source),
        ));
        let source = app
            .lumped_time_history_input(vec![0.0, 1.0], "A".into())
            .source;
        app.session
            .apply_lumped_mass_result(Ok(dummy_lumped(0.21, true)), Some(source));
        let before = bincode::serialize(app.session.core.scoped.results.as_ref().unwrap()).unwrap();
        let cases = (
            app.session.core.model.vibration_cases.clone(),
            app.session.core.model.lumped_vibration_cases.clone(),
        );
        let views = (
            app.session.core.scoped.view_vibration_case,
            app.session.core.scoped.view_lumped_vibration_case,
        );
        let fresh = (
            app.session.core.scoped.staleness.results_stale,
            app.session.core.scoped.staleness.design_stale,
            app.session.core.scoped.staleness.last_run,
        );
        let pending = if lumped {
            PendingAnalysis::LumpedMassTimeHistory(Box::new(
                app.lumped_time_history_input(vec![0.0, 2.0], "B".into()),
            ))
        } else {
            PendingAnalysis::TimeHistory(Box::new(
                app.time_history_input(ownership_wave(2.0, 0.02), "B".into())
                    .unwrap(),
            ))
        };
        app.request_analysis(pending);
        assert!(app.session.core.scoped.pending_unset_analysis.is_some());
        assert!(app.session.core.scoped.job.is_none());
        app.session.cancel_pending_analysis();
        assert!(app.session.core.scoped.pending_unset_analysis.is_none());
        assert!(app.session.core.scoped.job.is_none());
        assert!(app.session.core.scoped.unset_regions_ack.is_none());
        assert_eq!(
            before,
            bincode::serialize(app.session.core.scoped.results.as_ref().unwrap()).unwrap()
        );
        assert_eq!(
            cases,
            (
                app.session.core.model.vibration_cases.clone(),
                app.session.core.model.lumped_vibration_cases.clone()
            )
        );
        assert_eq!(
            views,
            (
                app.session.core.scoped.view_vibration_case,
                app.session.core.scoped.view_lumped_vibration_case
            )
        );
        assert_eq!(
            fresh,
            (
                app.session.core.scoped.staleness.results_stale,
                app.session.core.scoped.staleness.design_stale,
                app.session.core.scoped.staleness.last_run
            )
        );
    }
}

#[test]
fn time_history_ownership_existing_file_handlers_keep_read_payload_name_and_original_case() {
    use sepika_solver::dynamic::lumped_mass::{LumpedStiffnessSource, StickDim};
    for entry in 0..3 {
        let dir = test_tmp();
        let path = dir.join("B.csv");
        std::fs::write(&path, "0\n1\n-2\n").unwrap();
        let mut app = ownership_unset_portal();
        let lumped = entry == 2;
        app.session.core.analysis_cfg.th_dir = ThDir::Y;
        app.session.core.analysis_cfg.lumped_dim = StickDim::Planar;
        app.session.core.analysis_cfg.spatial_lumped_stiffness = LumpedStiffnessSource::StoryQd;
        app.session.core.analysis_cfg.lumped_dir = SeismicDir::X;
        app.session.core.analysis_cfg.lumped_nonlinear = false;
        if lumped {
            app.run_seismic(SeismicDir::X);
            assert!(
                app.session.core.scoped.last_error.is_none(),
                "{:?}",
                app.session.core.scoped.last_error
            );
        }
        let a = if lumped {
            let source = app
                .lumped_time_history_input(vec![0.0, 77.0], "A.csv".into())
                .source;
            app.session
                .apply_lumped_mass_result(Ok(dummy_lumped(0.77, true)), Some(source));
            app.session.core.model.lumped_vibration_cases[0].id.0
        } else {
            let source = app
                .time_history_input(ownership_wave(77.0, 0.02), "A.csv".into())
                .unwrap()
                .source;
            app.session.apply_test_result(JobResult::TimeHistory(
                Box::new(Ok(ownership_result(77.0))),
                Box::new(source),
            ));
            app.session.core.model.vibration_cases[0].id.0
        };
        app.session
            .set_wave_library_selection(Some(if entry == 0 { "A.csv" } else { "B.csv" }.into()));
        app.session
            .set_lumped_wave_library_selection(Some("B.csv".into()));
        match entry {
            0 => app.run_time_history_from_csv_path(&path),
            1 => app.session.run_time_history_from_library_in(&dir),
            _ => app.session.start_lumped_mass_library_th_job_in(&dir),
        }
        assert!(
            app.session.core.scoped.last_error.is_none(),
            "entry={entry}: {:?}",
            app.session.core.scoped.last_error
        );
        assert!(app.session.core.scoped.job.is_none());
        let identity = match app
            .session
            .core
            .scoped
            .pending_unset_analysis
            .as_ref()
            .unwrap()
        {
            PendingAnalysis::TimeHistory(input) => {
                assert_eq!(input.source.wave_name, "B.csv");
                assert_eq!(input.data.dt, 0.02);
                assert_eq!(input.data.accel_x, vec![0.0; 3]);
                assert_eq!(
                    input.data.accel_y.as_deref(),
                    Some([0.0, 10.0, -20.0].as_slice())
                );
                assert_eq!(input.source.cfg.th_dir, ThDir::Y);
                input.source.identity.clone()
            }
            PendingAnalysis::LumpedMassTimeHistory(input) => {
                assert_eq!(input.source.wave_name, "B.csv");
                assert_eq!(input.data, vec![0.0, 10.0, -20.0]);
                assert_eq!(input.source.cfg.lumped_th_dt, 0.02);
                assert_eq!(input.source.cfg.lumped_dir, SeismicDir::X);
                input.source.identity.clone()
            }
            _ => panic!("時刻歴以外の確認待ち"),
        };
        app.session
            .set_wave_library_selection(Some("別選択.csv".into()));
        app.session
            .set_lumped_wave_library_selection(Some("別選択.csv".into()));
        std::fs::write(&path, "99\n98\n97\n").unwrap();
        app.resume_pending_analysis();
        assert!(
            app.session.core.scoped.job.is_some(),
            "entry={entry}: {:?}",
            app.session.core.scoped.last_error
        );
        wait_for_job(&mut app);
        assert!(
            app.session.core.scoped.last_error.is_none(),
            "entry={entry}: {:?}",
            app.session.core.scoped.last_error
        );
        if lumped {
            assert_eq!(app.session.core.model.lumped_vibration_cases.len(), 2);
            let b = &app.session.core.model.lumped_vibration_cases[1];
            assert_eq!(b.wave_name, "B.csv");
            assert_eq!(b.input_identity.as_ref(), Some(&identity));
            assert_eq!(
                app.session.core.scoped.view_lumped_vibration_case,
                Some(b.id)
            );
            assert_eq!(
                app.session
                    .core
                    .scoped
                    .results
                    .as_ref()
                    .unwrap()
                    .lumped_result_for(sepika_core::ids::LumpedVibrationCaseId(a))
                    .unwrap()
                    .modal
                    .period,
                vec![0.77]
            );
        } else {
            assert_eq!(app.session.core.model.vibration_cases.len(), 2);
            let b = &app.session.core.model.vibration_cases[1];
            assert_eq!(b.wave_name, "B.csv");
            assert_eq!(b.input_identity.as_ref(), Some(&identity));
            assert_eq!(app.session.core.scoped.view_vibration_case, Some(b.id));
            assert_eq!(
                app.session
                    .core
                    .scoped
                    .results
                    .as_ref()
                    .unwrap()
                    .time_history_for(VibrationCaseId(a))
                    .unwrap()
                    .peak_disp[0][0],
                77.0
            );
        }
        let _ = std::fs::remove_file(path);
    }
}

#[test]
fn time_history_ownership_rejection_failure_and_disconnection_preserve_results() {
    for lumped in [false, true] {
        for failure in 0..5 {
            let mut app = App::default();
            let source = if lumped {
                app.lumped_time_history_input(vec![0.0, 1.0], "A".into())
                    .source
            } else {
                app.time_history_input(ownership_wave(1.0, 0.02), "A".into())
                    .unwrap()
                    .source
            };
            if lumped {
                app.session
                    .apply_lumped_mass_result(Ok(dummy_lumped(0.21, true)), Some(source));
            } else {
                app.session.apply_test_result(JobResult::TimeHistory(
                    Box::new(Ok(ownership_result(11.0))),
                    Box::new(source),
                ));
            }
            app.session
                .core
                .scoped
                .results
                .as_mut()
                .unwrap()
                .record_test_input(ResultInputKey::Design, vec![9, 8, 7]);
            let source = if lumped {
                app.lumped_time_history_input(vec![0.0, 1.0], "A".into())
                    .source
            } else {
                app.time_history_input(ownership_wave(1.0, 0.02), "A".into())
                    .unwrap()
                    .source
            };
            let result = if failure == 4 {
                None
            } else if lumped {
                Some(JobResult::LumpedMass(
                    Box::new(if failure == 3 {
                        Err("失敗fixture".into())
                    } else {
                        Ok(dummy_lumped(0.91, true))
                    }),
                    Some(Box::new(source)),
                    None,
                ))
            } else {
                Some(JobResult::TimeHistory(
                    Box::new(if failure == 3 {
                        Err("失敗fixture".into())
                    } else {
                        Ok(ownership_result(99.0))
                    }),
                    Box::new(source),
                ))
            };
            ownership_job(&mut app, result);
            {
                app.ui.view.active_tab = Tab::Model;
                app.ui.view.results_view = ResultsView::Spatial;
            }
            match failure {
                0 => {
                    app.session.core.model.slab_thickness += 1.0;
                }
                1 => {
                    if lumped {
                        app.session.core.analysis_cfg.lumped_th_damping = 0.12;
                    } else {
                        app.session.core.analysis_cfg.th_damping = 0.12;
                    }
                }
                2 => {
                    if lumped {
                        app.session.core.model.lumped_vibration_cases.clear();
                    } else {
                        app.session.core.model.vibration_cases.clear();
                    }
                }
                _ => {}
            }
            let before =
                bincode::serialize(app.session.core.scoped.results.as_ref().unwrap()).unwrap();
            let cases = (
                app.session.core.model.vibration_cases.clone(),
                app.session.core.model.lumped_vibration_cases.clone(),
            );
            let views = (
                app.session.core.scoped.view_vibration_case,
                app.session.core.scoped.view_lumped_vibration_case,
            );
            let fresh = (
                app.session.core.scoped.staleness.results_stale,
                app.session.core.scoped.staleness.design_stale,
                app.session.core.scoped.staleness.last_run,
            );
            assert!(app.poll_job());
            {
                assert_eq!(app.ui.view.active_tab, Tab::Model);
                assert_eq!(app.ui.view.results_view, ResultsView::Spatial);
            }
            assert!(
                app.session.core.scoped.last_error.is_some(),
                "{lumped}/{failure}"
            );
            assert_eq!(
                before,
                bincode::serialize(app.session.core.scoped.results.as_ref().unwrap()).unwrap()
            );
            assert_eq!(
                cases,
                (
                    app.session.core.model.vibration_cases.clone(),
                    app.session.core.model.lumped_vibration_cases.clone()
                )
            );
            assert_eq!(
                views,
                (
                    app.session.core.scoped.view_vibration_case,
                    app.session.core.scoped.view_lumped_vibration_case
                )
            );
            assert_eq!(
                fresh,
                (
                    app.session.core.scoped.staleness.results_stale,
                    app.session.core.scoped.staleness.design_stale,
                    app.session.core.scoped.staleness.last_run
                )
            );
        }
    }
}

#[test]
fn time_history_ownership_pending_freezes_input_and_rejects_setting_changes_or_cancel() {
    for lumped in [false, true] {
        let mut app = ownership_unset_portal();
        let input = app
            .time_history_input(ownership_wave(1.0, 0.02), "B.csv".into())
            .unwrap();
        let pending = if lumped {
            PendingAnalysis::LumpedMassTimeHistory(Box::new(
                app.lumped_time_history_input(vec![0.0, 1.0], "B.csv".into()),
            ))
        } else {
            PendingAnalysis::TimeHistory(Box::new(input))
        };
        app.request_analysis(pending);
        assert!(app.session.core.scoped.pending_unset_analysis.is_some());
        app.session.core.scoped.wave_library_selection = Some("A.csv".into());
        if lumped {
            app.session.core.analysis_cfg.lumped_th_dt = 0.04;
        } else {
            app.session.core.analysis_cfg.th_dt = 0.04;
        }
        app.resume_pending_analysis();
        assert!(app.session.core.scoped.job.is_none());
        assert!(app
            .session
            .core
            .scoped
            .last_error
            .as_deref()
            .unwrap()
            .contains("波形生成後"));
        assert!(app.session.core.model.vibration_cases.is_empty());
        assert!(app.session.core.model.lumped_vibration_cases.is_empty());
        let input = app
            .time_history_input(ownership_wave(1.0, 0.02), "B.csv".into())
            .unwrap();
        app.session.core.scoped.pending_unset_analysis =
            Some(PendingAnalysis::TimeHistory(Box::new(input)));
        app.session.cancel_pending_analysis();
        assert!(app.session.core.scoped.job.is_none());
        assert!(app.session.core.scoped.pending_unset_analysis.is_none());
        assert!(app.session.core.model.vibration_cases.is_empty());
    }
}

#[test]
fn time_history_ownership_asynchronous_sample_entries_preserve_selected_existing_case() {
    use sepika_solver::dynamic::lumped_mass::{LumpedStiffnessSource, StickDim};
    for lumped in [false, true] {
        let mut app = ownership_portal();
        app.session.core.analysis_cfg.th_dt = 0.02;
        app.session.core.analysis_cfg.th_duration = 0.05;
        app.session.core.analysis_cfg.lumped_th_dt = 0.02;
        app.session.core.analysis_cfg.lumped_th_duration = 0.05;
        app.session.core.analysis_cfg.ai_mode = AiMode::Approx;
        app.session.core.analysis_cfg.lumped_dim = StickDim::Planar;
        app.session.core.analysis_cfg.spatial_lumped_stiffness = LumpedStiffnessSource::StoryQd;
        app.session.core.analysis_cfg.lumped_dir = SeismicDir::X;
        app.session.core.analysis_cfg.lumped_nonlinear = false;
        app.run_seismic(SeismicDir::X);
        assert!(
            app.session.core.scoped.last_error.is_none(),
            "{:?}",
            app.session.core.scoped.last_error
        );
        if lumped {
            let input = app.lumped_time_history_input(vec![0.0, 77.0], "A.csv".into());
            app.session
                .apply_lumped_mass_result(Ok(dummy_lumped(0.77, true)), Some(input.source));
            let a = app.session.core.model.lumped_vibration_cases[0].clone();
            app.session.core.scoped.lumped_wave_library_selection = Some("A.csv".into());
            app.start_lumped_mass_sample_th_job();
            if app.session.core.scoped.pending_unset_analysis.is_some() {
                app.resume_pending_analysis();
            }
            assert!(
                app.session.core.scoped.job.is_some(),
                "{:?}",
                app.session.core.scoped.last_error
            );
            app.session.core.scoped.lumped_wave_library_selection = Some("C.csv".into());
            wait_for_job(&mut app);
            assert!(
                app.session.core.scoped.last_error.is_none(),
                "{:?}",
                app.session.core.scoped.last_error
            );
            assert_eq!(app.session.core.model.lumped_vibration_cases.len(), 2);
            assert_eq!(app.session.core.model.lumped_vibration_cases[0], a);
            let current_id = app.session.core.model.lumped_vibration_cases[1].id;
            assert_eq!(
                app.session
                    .core
                    .scoped
                    .results
                    .as_ref()
                    .unwrap()
                    .lumped_result_for(current_id)
                    .unwrap()
                    .response
                    .as_ref()
                    .unwrap()
                    .time,
                vec![0.0, 0.02, 0.04, 0.06]
            );
            assert_eq!(
                app.session.core.model.lumped_vibration_cases[1].wave_name,
                "サンプル"
            );
            assert_eq!(
                app.session
                    .core
                    .scoped
                    .results
                    .as_ref()
                    .unwrap()
                    .lumped_result_for(a.id)
                    .unwrap()
                    .modal
                    .period,
                vec![0.77]
            );
        } else {
            let input = app
                .time_history_input(ownership_wave(77.0, 0.02), "A.csv".into())
                .unwrap();
            app.session.apply_test_result(JobResult::TimeHistory(
                Box::new(Ok(ownership_result(77.0))),
                Box::new(input.source),
            ));
            let a = app.session.core.model.vibration_cases[0].clone();
            app.session.core.scoped.wave_library_selection = Some("A.csv".into());
            let input = app
                .time_history_input(
                    Session::sample_wave(&app.session.core.analysis_cfg).unwrap(),
                    "サンプル".into(),
                )
                .unwrap();
            {
                app.request_analysis(PendingAnalysis::TimeHistory(Box::new(input)));
                if app.session.core.scoped.pending_unset_analysis.is_some() {
                    app.resume_pending_analysis();
                }
            }
            assert!(
                app.session.core.scoped.job.is_some(),
                "{:?}",
                app.session.core.scoped.last_error
            );
            app.session.core.scoped.wave_library_selection = Some("C.csv".into());
            wait_for_job(&mut app);
            assert!(
                app.session.core.scoped.last_error.is_none(),
                "{:?}",
                app.session.core.scoped.last_error
            );
            assert_eq!(app.session.core.model.vibration_cases.len(), 2);
            assert_eq!(app.session.core.model.vibration_cases[0], a);
            let current_id = app.session.core.model.vibration_cases[1].id;
            assert_eq!(
                app.session
                    .core
                    .scoped
                    .results
                    .as_ref()
                    .unwrap()
                    .time_history_for(current_id)
                    .unwrap()
                    .time,
                vec![0.0, 0.02, 0.04, 0.06]
            );
            assert_eq!(
                app.session.core.model.vibration_cases[1].wave_name,
                "サンプル"
            );
            assert_eq!(
                app.session
                    .core
                    .scoped
                    .results
                    .as_ref()
                    .unwrap()
                    .time_history_for(a.id)
                    .unwrap()
                    .peak_disp[0][0],
                77.0
            );
        }
    }
}

#[test]
fn time_history_ownership_csv_parser_keeps_effective_arrays_and_source_name() {
    let mut app = App::default();
    app.session.core.analysis_cfg.th_dt = 0.02;
    app.session.core.analysis_cfg.th_dir = ThDir::Y;
    app.session.core.scoped.wave_library_selection = Some("A.csv".into());
    let cfg = app.session.core.analysis_cfg;
    let wave = app
        .session
        .ground_motion_or_report(&cfg, "1\n-2\n3\n")
        .unwrap();
    assert_eq!(wave.dt, 0.02);
    assert_eq!(wave.accel_x, vec![0.0; 3]);
    assert_eq!(
        wave.accel_y.as_deref(),
        Some([10.0, -20.0, 30.0].as_slice())
    );
    let input = app.time_history_input(wave, "B.csv".into()).unwrap();
    app.session.apply_test_result(JobResult::TimeHistory(
        Box::new(Ok(ownership_result(22.0))),
        Box::new(input.source),
    ));
    assert_eq!(app.session.core.model.vibration_cases[0].wave_name, "B.csv");
    app.session.core.analysis_cfg.lumped_dir = SeismicDir::Y;
    app.session.core.analysis_cfg.lumped_th_dt = 0.02;
    let wave = app
        .session
        .ground_motion_or_report(&cfg, "1\n-2\n3\n")
        .unwrap();
    let accel = sepika_job::lumped_accel_from_wave(&wave, SeismicDir::Y).unwrap();
    assert_eq!(accel, vec![10.0, -20.0, 30.0]);
    let input = app.lumped_time_history_input(accel, "B.csv".into());
    assert_eq!(input.data, vec![10.0, -20.0, 30.0]);
    app.session
        .apply_lumped_mass_result(Ok(dummy_lumped(0.21, true)), Some(input.source));
    assert_eq!(
        app.session.core.model.lumped_vibration_cases[0].wave_name,
        "B.csv"
    );
}

#[test]
fn time_history_missing_phase_y_rejects_csv_and_library_before_requesting_analysis() {
    for library in [false, true] {
        let dir = test_tmp();
        let path = dir.join("Yなし.csv");
        std::fs::write(&path, "0\n1\n-1\n").unwrap();
        let mut app = ownership_unset_portal();
        app.session.core.analysis_cfg.phase_diff_enabled = true;
        app.session.core.analysis_cfg.phase_diff_dir_y = true;
        app.session
            .set_wave_library_selection(Some("Yなし.csv".into()));
        if library {
            app.session.run_time_history_from_library_in(&dir);
        } else {
            app.run_time_history_from_csv_path(&path);
        }
        assert!(app
            .session
            .core
            .scoped
            .last_error
            .as_ref()
            .unwrap()
            .contains("Y方向加速度"));
        assert!(app.session.core.scoped.pending_unset_analysis.is_none());
        assert!(app.session.core.scoped.job.is_none());
        assert!(app.session.core.model.vibration_cases.is_empty());
        std::fs::remove_file(path).unwrap();
    }
}
