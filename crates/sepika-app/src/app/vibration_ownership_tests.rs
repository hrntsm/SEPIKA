use super::tests::{dummy_lumped, dummy_th, test_tmp};
use super::*;

include!("../../tests/support/vibration_ownership_fixtures.rs");

fn ownership_result(marker: f64) -> sepika_solver::dynamic::timehistory::ResponseResult {
    let mut result = dummy_th(vec![0.0, 0.02]);
    result.peak_disp = vec![[marker, 0.0, 0.0, 0.0, 0.0, 0.0]];
    result
}

fn ownership_job(app: &mut App, result: Option<JobResult>) {
    let (tx, rx) = std::sync::mpsc::channel();
    app.core.scoped.job = Some(AnalysisJob {
        reference_source: app.input_reference(),
        kind: AnalysisJobKind::TimeHistory { nonlinear: false },
        started: SystemTime::now(),
        input: app.job_input(),
        rx,
    });
    if let Some(result) = result {
        tx.send(result).unwrap();
    }
}

#[test]
fn lumped_view_only_falls_back_to_the_saved_result_during_restore() {
    use sepika_core::ids::LumpedVibrationCaseId;

    let id = LumpedVibrationCaseId(4);
    let missing = LumpedVibrationCaseId(8);
    let mut app = App::default();
    app.core.scoped.results = Some(ResultsBundle {
        lumped_results: vec![(id, dummy_lumped(0.4, true))],
        lumped: Some(dummy_lumped(0.7, false)),
        ..Default::default()
    });

    app.hydrate_saved_vibration_views(None, Some(id));
    assert!(!app.set_lumped_time_history_view(missing));
    assert_eq!(app.core.scoped.view_lumped_vibration_case, Some(id));
    assert!(app.core.scoped.stick_response.is_some());
    let results = app.core.scoped.results.as_mut().unwrap();
    assert_eq!(results.lumped.as_ref().unwrap().modal.period, vec![0.4]);
    results.lumped = Some(dummy_lumped(0.7, false));

    app.hydrate_saved_vibration_views(None, Some(missing));
    assert!(app.core.scoped.view_lumped_vibration_case.is_none());
    assert!(app.core.scoped.stick_response.is_none());
    let results = app.core.scoped.results.as_ref().unwrap();
    assert_eq!(results.lumped.as_ref().unwrap().modal.period, vec![0.7]);
    assert!(app.set_lumped_time_history_view(id));
    assert!(app.core.scoped.stick_response.is_some());
}

#[test]
fn time_history_ownership_sample_amplitude_changes_actual_input_and_preserves_other_settings() {
    let mut app = ownership_portal();
    for lumped in [false, true] {
        let make = |app: &App| {
            if lumped {
                let wave = sepika_job::sample_lumped_ground_motion(&app.core.analysis_cfg).unwrap();
                let accel =
                    sepika_job::lumped_accel_from_wave(&wave, app.core.analysis_cfg.lumped_dir)
                        .unwrap();
                app.lumped_time_history_input(accel, "同名サンプル".into())
                    .source
            } else {
                app.time_history_input(
                    App::sample_wave(&app.core.analysis_cfg).unwrap(),
                    "同名サンプル".into(),
                )
                .source
            }
        };
        let before = make(&app);
        let wave_before = if lumped {
            sepika_job::sample_lumped_ground_motion(&app.core.analysis_cfg).unwrap()
        } else {
            App::sample_wave(&app.core.analysis_cfg).unwrap()
        };
        if lumped {
            app.core.analysis_cfg.lumped_th_amp *= 2.0;
        } else {
            app.core.analysis_cfg.th_amp *= 2.0;
        }
        let wave_after = if lumped {
            sepika_job::sample_lumped_ground_motion(&app.core.analysis_cfg).unwrap()
        } else {
            App::sample_wave(&app.core.analysis_cfg).unwrap()
        };
        assert!(wave_before.accel_x.iter().any(|a| a.abs() > 0.0));
        assert_eq!(
            wave_after.accel_x,
            wave_before
                .accel_x
                .iter()
                .map(|a| 2.0 * a)
                .collect::<Vec<_>>()
        );
        assert_eq!(wave_after.dt, wave_before.dt);
        let after = make(&app);
        assert_ne!(before.identity, after.identity);
        if lumped {
            app.apply_lumped_mass_result(Ok(dummy_lumped(0.21, true)), Some(before));
            app.apply_lumped_mass_result(Ok(dummy_lumped(0.31, true)), Some(after));
            let rerun = make(&app);
            assert_eq!(
                rerun.target,
                Some(app.core.model.lumped_vibration_cases[1].id.0)
            );
            app.apply_lumped_mass_result(Ok(dummy_lumped(0.41, true)), Some(rerun));
            assert_eq!(
                app.core
                    .scoped
                    .results
                    .as_ref()
                    .unwrap()
                    .lumped_results
                    .len(),
                2
            );
        } else {
            app.apply_time_history_result(Ok(ownership_result(11.0)), before);
            app.apply_time_history_result(Ok(ownership_result(22.0)), after);
            let rerun = make(&app);
            assert_eq!(rerun.target, Some(app.core.model.vibration_cases[1].id.0));
            app.apply_time_history_result(Ok(ownership_result(33.0)), rerun);
            assert_eq!(
                app.core
                    .scoped
                    .results
                    .as_ref()
                    .unwrap()
                    .time_histories
                    .len(),
                2
            );
        }
    }
}

#[test]
fn time_history_ownership_fixed_results_follow_input_and_keep_one_slot() {
    let mut app = App::default();
    let input_a = app.time_history_input(ownership_wave(1.0, 0.02), "A.csv".into());
    app.apply_time_history_result(Ok(ownership_result(11.0)), input_a.source);
    let id_a = app.core.model.vibration_cases[0].id;
    app.core.scoped.wave_library_selection = Some("A.csv".into());
    let input_b = app.time_history_input(ownership_wave(2.0, 0.02), "B.csv".into());
    ownership_job(
        &mut app,
        Some(JobResult::TimeHistory(
            Box::new(Ok(ownership_result(22.0))),
            Box::new(input_b.source),
        )),
    );
    app.core.scoped.wave_library_selection = Some("C.csv".into());
    assert!(app.poll_job());
    assert!(app.core.scoped.last_error.is_none());
    let id_b = app.core.model.vibration_cases[1].id;
    assert_eq!(app.core.model.vibration_cases[1].wave_name, "B.csv");
    let bundle = app.core.scoped.results.as_ref().unwrap();
    assert_eq!(bundle.time_history_for(id_a).unwrap().peak_disp[0][0], 11.0);
    assert_eq!(bundle.time_history_for(id_b).unwrap().peak_disp[0][0], 22.0);
    let rerun = app.time_history_input(ownership_wave(1.0, 0.02), "A.csv".into());
    assert_eq!(rerun.source.target, Some(id_a.0));
    ownership_job(
        &mut app,
        Some(JobResult::TimeHistory(
            Box::new(Ok(ownership_result(33.0))),
            Box::new(rerun.source),
        )),
    );
    app.core.scoped.wave_library_selection = Some("B.csv".into());
    assert!(app.poll_job());
    assert_eq!(app.core.scoped.view_vibration_case, Some(id_a));
    let bundle = app.core.scoped.results.as_ref().unwrap();
    assert_eq!(bundle.time_histories.len(), 2);
    assert_eq!(bundle.time_history_for(id_a).unwrap().peak_disp[0][0], 33.0);
    assert_eq!(bundle.time_history_for(id_b).unwrap().peak_disp[0][0], 22.0);
}

#[test]
fn two_direction_inputs_distinguish_y_samples_with_the_same_x_wave() {
    let mut app = App::default();
    app.core.analysis_cfg.th_dir = sepika_job::settings::ThDir::Xy;
    let wave = |y| {
        let mut wave = ownership_wave(1.0, 0.02);
        wave.accel_y = Some(vec![0.0, y, -y]);
        wave
    };
    let input = app.time_history_input(wave(2.0), "同名.csv".into());
    app.apply_time_history_result(Ok(ownership_result(1.0)), input.source);
    let same = app.time_history_input(wave(2.0), "同名.csv".into());
    let changed = app.time_history_input(wave(3.0), "同名.csv".into());
    assert_eq!(
        same.source.target,
        Some(app.core.model.vibration_cases[0].id.0)
    );
    assert_eq!(changed.source.target, None);
}

#[test]
fn time_history_ownership_same_name_distinguishes_samples_dt_and_scale() {
    let mut app = App::default();
    for (value, dt) in [(1.0, 0.02), (2.0, 0.02), (1.0, 0.04), (10.0, 0.02)] {
        let input = app.time_history_input(ownership_wave(value, dt), "同名.csv".into());
        assert!(input.source.target.is_none());
        app.apply_time_history_result(Ok(ownership_result(value)), input.source);
    }
    assert_eq!(app.core.model.vibration_cases.len(), 4);
    let first = app.core.model.vibration_cases[0].id;
    let input = app.time_history_input(ownership_wave(1.0, 0.02), "同名.csv".into());
    assert_eq!(input.source.target, Some(first.0));
    app.apply_time_history_result(Ok(ownership_result(99.0)), input.source);
    assert_eq!(
        app.core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .time_histories
            .len(),
        4
    );
    app.core.analysis_cfg.rc_damage_control = !app.core.analysis_cfg.rc_damage_control;
    let input = app.time_history_input(ownership_wave(1.0, 0.02), "同名.csv".into());
    assert_eq!(input.source.target, Some(first.0));
}

#[test]
fn lumped_time_history_ownership_tracks_converted_acceleration_and_settings() {
    let mut app = App::default();
    app.core.analysis_cfg.lumped_dir = SeismicDir::Y;
    let wave = sepika_job::build_ground_motion(0.02, ThDir::Y, vec![10.0, -20.0, 30.0]);
    let accel = sepika_job::lumped_accel_from_wave(&wave, SeismicDir::Y).unwrap();
    assert_eq!(accel, vec![10.0, -20.0, 30.0]);
    app.core.analysis_cfg.lumped_th_dt = wave.dt;
    let input = app.lumped_time_history_input(accel.clone(), "B.csv".into());
    let identity = input.source.identity.clone();
    assert_eq!(input.data, vec![10.0, -20.0, 30.0]);
    app.core.scoped.lumped_wave_library_selection = Some("A.csv".into());
    app.apply_lumped_mass_result(Ok(dummy_lumped(0.21, true)), Some(input.source));
    let id = app.core.model.lumped_vibration_cases[0].id;
    assert_eq!(app.core.model.lumped_vibration_cases[0].wave_name, "B.csv");
    let rerun = app.lumped_time_history_input(accel.clone(), "B.csv".into());
    assert_eq!(rerun.source.target, Some(id.0));
    ownership_job(
        &mut app,
        Some(JobResult::LumpedMass(
            Box::new(Ok(dummy_lumped(0.31, true))),
            Some(Box::new(rerun.source)),
            None,
        )),
    );
    app.core.scoped.lumped_wave_library_selection = Some("C.csv".into());
    assert!(app.poll_job());
    assert_eq!(app.core.model.lumped_vibration_cases.len(), 1);
    assert_eq!(
        app.core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .lumped_result_for(id)
            .unwrap()
            .modal
            .period,
        vec![0.31]
    );
    for variant in 0..5 {
        let mut next = accel.clone();
        if variant == 0 {
            next[1] = -21.0;
        }
        if variant == 1 {
            app.core.analysis_cfg.lumped_th_dt = 0.04;
        }
        if variant == 2 {
            app.core.analysis_cfg.lumped_th_dt = 0.02;
            next.iter_mut().for_each(|v| *v *= 2.0);
        }
        use sepika_solver::dynamic::damping::StiffnessKind;
        if variant == 3 {
            app.core.analysis_cfg.lumped_damping_basis = StiffnessKind::Tangent;
        }
        if variant == 4 {
            app.core.analysis_cfg.lumped_damping_basis = StiffnessKind::TangentConstantH;
        }
        let input = app.lumped_time_history_input(next, "B.csv".into());
        assert_ne!(input.source.identity, identity);
        assert!(input.source.target.is_none());
        app.apply_lumped_mass_result(
            Ok(dummy_lumped(0.41 + variant as f64, true)),
            Some(input.source),
        );
    }
    assert_eq!(app.core.model.lumped_vibration_cases.len(), 6);
}

#[test]
fn time_history_ownership_save_reload_and_invalid_identity_are_not_recertified() {
    let path = test_tmp().join("ownership611.ovika");
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.generate_stories_action();
    app.run_linear_static(LoadCaseId(0));
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    app.run_design_check();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    assert!(app.require_design_input().is_ok());
    let static_key = ResultInputKey::Static(StaticCaseKey::User(LoadCaseId(0)));
    assert!(app.require_result_input(static_key.clone()).is_ok());
    let original_inputs: Vec<_> = app
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .input_records
        .iter()
        .filter(|(key, _)| *key == static_key || *key == ResultInputKey::Design)
        .cloned()
        .collect();
    assert_eq!(original_inputs.len(), 2);
    let original_static =
        bincode::serialize(&app.core.scoped.results.as_ref().unwrap().statics).unwrap();
    let original_design =
        bincode::serialize(&app.core.scoped.results.as_ref().unwrap().member_checks).unwrap();
    let input = app.time_history_input(ownership_wave(1.0, 0.02), "A.csv".into());
    app.apply_time_history_result(Ok(ownership_result(11.0)), input.source);
    let lumped = app.lumped_time_history_input(vec![0.0, 2.0], "B.csv".into());
    app.apply_lumped_mass_result(Ok(dummy_lumped(0.21, true)), Some(lumped.source));
    for (value, dt) in [(1.0, 0.04), (10.0, 0.02)] {
        app.core.analysis_cfg.th_dt = dt;
        app.core.scoped.staleness.mark_edited();
        let input = app.time_history_input(ownership_wave(value, dt), "A.csv".into());
        app.apply_time_history_result(Ok(ownership_result(value * 10.0)), input.source);
        app.core.analysis_cfg.lumped_th_dt = dt;
        app.core.scoped.staleness.mark_edited();
        let input = app.lumped_time_history_input(vec![0.0, value], "B.csv".into());
        app.apply_lumped_mass_result(Ok(dummy_lumped(value, true)), Some(input.source));
    }
    let spatial = app.core.model.vibration_cases.clone();
    let lumped = app.core.model.lumped_vibration_cases.clone();
    app.save_project_to(path.clone());
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let mut loaded = App::default();
    loaded.open_project_from(path.clone());
    assert!(
        loaded.core.scoped.last_error.is_none(),
        "{:?}",
        loaded.core.scoped.last_error
    );
    assert_eq!(spatial, loaded.core.model.vibration_cases);
    assert_eq!(lumped, loaded.core.model.lumped_vibration_cases);
    assert!(loaded.require_result_input(static_key.clone()).is_ok());
    assert!(loaded.require_design_input().is_ok());
    let loaded_bundle = loaded.core.scoped.results.as_ref().unwrap();
    for input in &original_inputs {
        assert!(loaded_bundle.input_records.contains(input));
    }
    assert_eq!(
        original_static,
        bincode::serialize(&loaded_bundle.statics).unwrap()
    );
    assert_eq!(
        original_design,
        bincode::serialize(&loaded_bundle.member_checks).unwrap()
    );
    assert_eq!(
        loaded
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .time_histories
            .len(),
        3
    );
    assert_eq!(
        loaded
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .lumped_results
            .len(),
        3
    );
    assert_eq!(
        loaded
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .time_history_for(spatial[0].id)
            .unwrap()
            .peak_disp[0][0],
        11.0
    );
    assert_eq!(
        loaded
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .lumped_result_for(lumped[0].id)
            .unwrap()
            .modal
            .period,
        vec![0.21]
    );
    for mismatch in [false, true] {
        let mut broken = App::default();
        broken.open_project_from(path.clone());
        broken.core.model.vibration_cases[0].input_identity = mismatch.then(|| "別入力".into());
        broken.core.model.lumped_vibration_cases[0].input_identity =
            mismatch.then(|| "別入力".into());
        assert!(broken
            .require_result_input(ResultInputKey::TimeHistory(spatial[0].id))
            .is_err());
        assert!(broken
            .require_result_input(ResultInputKey::LumpedTimeHistory(lumped[0].id))
            .is_err());
        let bad_path = test_tmp().join(format!("ownership611-invalid-{mismatch}.ovika"));
        broken.save_project_to(bad_path.clone());
        let mut reloaded = App::default();
        reloaded.open_project_from(bad_path.clone());
        assert_eq!(reloaded.core.model.vibration_cases.len(), 2);
        assert_eq!(reloaded.core.model.lumped_vibration_cases.len(), 2);
        assert!(reloaded
            .require_result_input(ResultInputKey::TimeHistory(spatial[0].id))
            .is_err());
        assert!(reloaded
            .require_result_input(ResultInputKey::LumpedTimeHistory(lumped[0].id))
            .is_err());
        let _ = std::fs::remove_file(bad_path);
    }
    for version in [
        None,
        Some(sepika_core::result_contract::ANALYSIS_CONTRACT_VERSION - 1),
    ] {
        let mut old = App::default();
        old.open_project_from(path.clone());
        old.core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .analysis_contract_version = version;
        assert!(old
            .require_result_input(ResultInputKey::TimeHistory(spatial[0].id))
            .is_err());
        assert!(old
            .require_result_input(ResultInputKey::LumpedTimeHistory(lumped[0].id))
            .is_err());
        let old_path = test_tmp().join(format!("ownership611-old-{version:?}.ovika"));
        old.save_project_to(old_path.clone());
        let mut reloaded = App::default();
        reloaded.open_project_from(old_path.clone());
        reloaded.set_wave_library_selection(Some("表示だけ変更.csv".into()));
        assert!(reloaded.core.model.vibration_cases.is_empty());
        assert!(reloaded.core.model.lumped_vibration_cases.is_empty());
        assert!(reloaded
            .require_result_input(ResultInputKey::TimeHistory(spatial[0].id))
            .is_err());
        assert!(reloaded
            .require_result_input(ResultInputKey::LumpedTimeHistory(lumped[0].id))
            .is_err());
        assert!(reloaded
            .core
            .scoped
            .results
            .as_ref()
            .is_none_or(
                |bundle| bundle.time_histories.is_empty() && bundle.lumped_results.is_empty()
            ));
        let _ = std::fs::remove_file(old_path);
    }
    let mut model_changed = App::default();
    model_changed.open_project_from(path.clone());
    model_changed.core.model.materials[0].young *= 0.9;
    model_changed.core.scoped.staleness.mark_edited();
    assert!(model_changed
        .require_result_input(ResultInputKey::TimeHistory(spatial[0].id))
        .is_err());
    let changed_path = test_tmp().join("ownership611-model-changed.ovika");
    model_changed.save_project_to(changed_path.clone());
    let mut reloaded = App::default();
    reloaded.open_project_from(changed_path.clone());
    assert!(reloaded.core.model.vibration_cases.is_empty());
    assert!(reloaded.core.model.lumped_vibration_cases.is_empty());
    let _ = std::fs::remove_file(changed_path);
    let _ = std::fs::remove_file(path);
}

#[test]
fn time_history_ownership_sample_entry_ignores_selected_library_name() {
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.core.analysis_cfg.threads = 1;
    app.core.analysis_cfg.th_duration = 0.04;
    app.generate_stories_action();
    let input = app.time_history_input(ownership_wave(1.0, 0.02), "A.csv".into());
    app.apply_time_history_result(Ok(ownership_result(11.0)), input.source);
    let id = app.core.model.vibration_cases[0].id;
    app.core.scoped.wave_library_selection = Some("A.csv".into());
    app.run_time_history_sample();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    assert_eq!(app.core.model.vibration_cases.len(), 2);
    assert_eq!(app.core.model.vibration_cases[1].wave_name, "サンプル");
    assert_eq!(
        app.core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .time_history_for(id)
            .unwrap()
            .peak_disp[0][0],
        11.0
    );
}

#[test]
fn lumped_model_type_separates_cases_and_survives_project_reload() {
    use sepika_solver::dynamic::lumped_mass::{LumpedMassType, StoryBending};
    let mut app = ownership_portal();
    let wave = vec![0.0, 1.0, -1.0];
    let shear = app.lumped_time_history_input(wave.clone(), "同じ波形".into());
    let shear_identity = shear.source.identity.clone();
    app.apply_lumped_mass_result(Ok(dummy_lumped(0.21, true)), Some(shear.source));
    let shear_id = app.core.model.lumped_vibration_cases[0].id;
    app.core.analysis_cfg.lumped_mass_type = LumpedMassType::EquivalentBendingShear;
    let bending = app.lumped_time_history_input(wave.clone(), "同じ波形".into());
    assert_ne!(shear_identity, bending.source.identity);
    assert!(bending.source.target.is_none());
    let mut result = dummy_lumped(0.31, true);
    result.model.model_type = LumpedMassType::EquivalentBendingShear;
    result.model.bending = vec![StoryBending {
        ei_x: 1e14,
        ei_y: 2e14,
        inertia: [1e6, 2e6, 3e5],
    }];
    result.modal.bending_rotations = vec![vec![[0.001, 0.002]]];
    result.response.as_mut().unwrap().bending_rotations = vec![vec![[0.003, 0.004]]];
    let serialized = bincode::serialize(&result).unwrap();
    app.apply_lumped_mass_result(Ok(result), Some(bending.source));
    assert_eq!(app.core.model.lumped_vibration_cases.len(), 2);
    let bending_id = app.core.model.lumped_vibration_cases[1].id;
    assert_ne!(shear_id, bending_id);
    app.core.analysis_cfg.lumped_mass_type = LumpedMassType::EquivalentShear;
    assert_eq!(
        app.lumped_time_history_input(wave.clone(), "表示名変更".into())
            .source
            .target,
        Some(shear_id.0)
    );
    app.core.analysis_cfg.lumped_mass_type = LumpedMassType::EquivalentBendingShear;
    assert_eq!(
        app.lumped_time_history_input(wave, "表示名変更".into())
            .source
            .target,
        Some(bending_id.0)
    );
    use sepika_solver::dynamic::damping::StiffnessKind;
    let frame_input = crate::app::vibration::vibration_identity(
        &crate::app::vibration::vibration_settings(app.core.analysis_cfg, false),
    );
    app.core.analysis_cfg.lumped_damping_basis = StiffnessKind::TangentConstantH;
    assert_eq!(
        frame_input,
        crate::app::vibration::vibration_identity(&crate::app::vibration::vibration_settings(
            app.core.analysis_cfg,
            false
        ))
    );
    use sepika_solver::dynamic::timehistory::NewmarkMethod;
    app.core.analysis_cfg.th_method = NewmarkMethod::Linear;
    app.core.analysis_cfg.th_substeps = 4_u16.try_into().unwrap();
    let path = test_tmp().join("issue834-bending-ownership.ovika");
    app.save_project_to(path.clone());
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let mut loaded = App::default();
    loaded.open_project_from(path.clone());
    assert!(
        loaded.core.scoped.last_error.is_none(),
        "{:?}",
        loaded.core.scoped.last_error
    );
    assert_eq!(
        loaded.core.analysis_cfg.lumped_mass_type,
        LumpedMassType::EquivalentBendingShear
    );
    assert_eq!(loaded.core.analysis_cfg.th_method, NewmarkMethod::Linear);
    assert_eq!(loaded.core.analysis_cfg.th_substeps.get(), 4);
    assert_eq!(
        loaded.core.analysis_cfg.lumped_damping_basis,
        StiffnessKind::TangentConstantH
    );
    let bundle = loaded.core.scoped.results.as_ref().unwrap();
    assert_eq!(
        bundle.lumped_result_for(shear_id).unwrap().model.model_type,
        LumpedMassType::EquivalentShear
    );
    assert_eq!(
        serialized,
        bincode::serialize(bundle.lumped_result_for(bending_id).unwrap()).unwrap()
    );
    std::fs::remove_file(path).unwrap();
}

#[test]
fn removed_multi_spring_in_saved_inputs_keeps_the_main_model_and_unaffected_results() {
    use sepika_io::ovika::{load_ovika, save_ovika, OvikaExtras};

    let mut app = ownership_portal();
    app.run_linear_static(LoadCaseId(0));
    let static_key = ResultInputKey::Static(StaticCaseKey::User(LoadCaseId(0)));
    assert!(app.require_result_input(static_key.clone()).is_ok());
    for marker in [11.0, 21.0] {
        let input = app.time_history_input(ownership_wave(marker, 0.02), format!("{marker}.csv"));
        app.apply_time_history_result(Ok(ownership_result(marker)), input.source);
    }
    let [retired, kept] = app
        .core
        .model
        .vibration_cases
        .iter()
        .map(|case| case.id)
        .collect::<Vec<_>>()[..]
    else {
        panic!("二つの時刻歴ケースが必要");
    };
    let path = test_tmp().join("removed-line-member-saved-inputs.ovika");
    app.save_project_to(path.clone());

    let mut loaded = App::default();
    loaded.open_project_from(path.clone());
    assert!(loaded
        .require_result_input(ResultInputKey::TimeHistory(retired))
        .is_ok());
    assert!(loaded
        .require_result_input(ResultInputKey::TimeHistory(kept))
        .is_ok());

    let contents = load_ovika(&path).unwrap();
    let mut saved: SavedResults =
        rmp_serde::from_slice(contents.results.as_deref().unwrap()).unwrap();
    let key = ResultInputKey::TimeHistory(retired);
    let (_, input_bytes) = saved
        .bundle
        .input_records
        .iter_mut()
        .find(|(k, _)| *k == key)
        .unwrap();
    let mut input: serde_json::Value = rmp_serde::from_slice(input_bytes).unwrap();
    input["model"]["elements"][0]["kind"] = serde_json::json!("MultiSpring");
    *input_bytes = rmp_serde::to_vec_named(&input).unwrap().into();
    assert!(result_validity::decode_recorded_input(&key, input_bytes, None).is_err());
    let results = rmp_serde::to_vec_named(&saved).unwrap();

    save_ovika(
        &path,
        &contents.model,
        OvikaExtras {
            results: Some(&results),
            preparation: contents.preparation.as_deref(),
            analysis_settings: contents.analysis_settings.as_deref(),
        },
    )
    .unwrap();
    let mut reopened = App::default();
    reopened.open_project_from(path.clone());
    assert!(
        reopened.core.scoped.last_error.is_none(),
        "{:?}",
        reopened.core.scoped.last_error
    );
    assert_eq!(
        reopened.core.model.elements[0].kind,
        sepika_core::model::ElementKind::Beam
    );
    assert!(reopened.require_result_input(static_key.clone()).is_ok());
    assert!(reopened
        .require_result_input(ResultInputKey::TimeHistory(kept))
        .is_ok());
    let notice = reopened.core.scoped.last_notice.as_deref().unwrap();
    assert!(notice.contains("該当結果を復元しません"), "{notice}");
    assert!(reopened.require_result_input(key.clone()).is_err());
    assert!(reopened
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .time_history_for(retired)
        .is_none());
    std::fs::remove_file(path).unwrap();
}

#[test]
fn vibration_identity_distinguishes_substeps_method_and_damping() {
    use crate::app::vibration::{vibration_identity, vibration_settings};
    use sepika_solver::dynamic::{damping::StiffnessKind, timehistory::NewmarkMethod};
    let mut cfg = App::default().core.analysis_cfg;
    assert_eq!(cfg.th_method, NewmarkMethod::Average);
    let mut frames = std::collections::HashSet::new();
    let mut lumped = std::collections::HashSet::new();
    assert_eq!(cfg.th_substeps.get(), 1);
    for n in [1_u16, 2, 4, 16] {
        cfg.th_substeps = n.try_into().unwrap();
        for method in [NewmarkMethod::Average, NewmarkMethod::Linear] {
            cfg.th_method = method;
            assert!(frames.insert(vibration_identity(&vibration_settings(cfg, false))));
            for basis in [
                StiffnessKind::Initial,
                StiffnessKind::Tangent,
                StiffnessKind::TangentConstantH,
            ] {
                cfg.lumped_damping_basis = basis;
                assert!(
                    lumped.insert(vibration_identity(&vibration_settings(cfg, true))),
                    "{method:?} {basis:?}"
                );
            }
        }
    }
}
