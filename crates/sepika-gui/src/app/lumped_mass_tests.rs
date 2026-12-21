//! 質点系解析。

use super::*;
use sepika_core::{dof::Dof6Mask, ids::NodeId, model::FrameSectionUse};
use sepika_solver::dynamic::lumped_mass::{LumpedStiffnessSource, StickDim};

fn start_eigen(app: &mut App) {
    app.request_analysis(PendingAnalysis::LumpedMassEigen);
}

fn start_static(app: &mut App, dir: SeismicDir) {
    app.request_analysis(PendingAnalysis::StaticTarget(StaticTarget::Case(
        app.seismic_case_id(dir).unwrap(),
    )));
}

#[test]
fn unidentified_diagnostic_survives_public_save_open_without_old_success_model() {
    use sepika_core::model::{LumpedSkeletonInterval, LumpedVibrationDir};
    use sepika_solver::dynamic::lumped_mass::{LumpedMassIdentificationFailure, LumpedMassType};
    for failed_dir in [SeismicDir::X, SeismicDir::Y] {
        let mut app = App::default();
        app.load_model(crate::sample::portal_frame());
        app.session.core.analysis_cfg.lumped_dir = if failed_dir == SeismicDir::X {
            SeismicDir::Y
        } else {
            SeismicDir::X
        };
        let interval = LumpedSkeletonInterval {
            story: sepika_core::ids::StoryId(0),
            dir: LumpedVibrationDir::Y,
            interval_mm: [12.0, 25.0],
        };
        app.session.core.model.lumped_skeleton_intervals = vec![interval];
        app.session.core.scoped.results = Some(ResultsBundle {
            lumped: Some(crate::app::tests::dummy_lumped(0.5, true)),
            ..Default::default()
        });
        app.session.core.scoped.stick_response = Some(Default::default());
        let failure = LumpedMassIdentificationFailure {
            reason: format!("{failed_dir:?}方向全層: 同定上限へ未到達"),
            model_type: LumpedMassType::EquivalentBendingShear,
            dim: StickDim::Spatial,
            dir: failed_dir,
            target_drift_angle: 0.005,
            secant_ratio: 0.75,
            manual_intervals: vec![interval],
            source_targets: vec![(
                SeismicDir::Y,
                Some(sepika_solver::nonlinear::pushover::PushoverTarget {
                    max_disp: Some(42.0),
                    max_drift_angle: Some(1.0 / 150.0),
                    min_stiffness_ratio: None,
                }),
            )],
        };
        app.session
            .apply_test_result(JobResult::LumpedMassUnidentified(Box::new(failure.clone())));
        assert!(app
            .session
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .lumped
            .is_none());
        assert!(app.session.core.scoped.stick_response.is_none());
        let path = crate::app::tests::test_tmp().join("issue1087_unidentified.ovika");
        app.save_project_to(path.clone());
        assert!(
            app.session.core.scoped.last_error.is_none(),
            "{:?}",
            app.session.core.scoped.last_error
        );
        let mut restored = App::default();
        restored.open_project_from(path.clone());
        assert!(
            restored.session.core.scoped.last_error.is_none(),
            "{:?}",
            restored.session.core.scoped.last_error
        );
        let bundle = restored
            .session
            .core
            .scoped
            .results
            .as_ref()
            .expect("診断を保存する");
        assert!(bundle.lumped.is_none());
        assert!(restored.session.core.scoped.stick_response.is_none());
        let diagnostic = bundle.lumped_identification_failure.as_ref().unwrap();
        assert_eq!(diagnostic.reason, failure.reason);
        assert_eq!(diagnostic.dir, failed_dir);
        assert_eq!(diagnostic.target_drift_angle, 0.005);
        assert_eq!(diagnostic.secant_ratio, 0.75);
        assert_eq!(diagnostic.manual_intervals, vec![interval]);
        assert_eq!(diagnostic.source_targets[0].1.unwrap().max_disp, Some(42.0));
        assert_eq!(
            restored.session.core.model.lumped_skeleton_intervals,
            vec![interval]
        );
        {
            restored.session.core.model.lumped_skeleton_intervals[0].interval_mm = [99.0, 100.0];
            let context = egui::Context::default();
            crate::app::install_japanese_fonts(&context);
            let output = context.run_ui(Default::default(), |ui| restored.lumped_mass_panel(ui));
            let visible = output
                .shapes
                .iter()
                .filter_map(|s| match &s.shape {
                    egui::Shape::Text(t) => Some(t.galley.text()),
                    _ => None,
                })
                .collect::<Vec<_>>()
                .join(" ");
            assert!(
                visible.contains("元の下端階ID 0 / Y: [12.000, 25.000] mm"),
                "{visible}"
            );
            assert!(!visible.contains("99.000"));
            assert!(
                visible.contains(&format!("Spatial / {failed_dir:?}")),
                "{visible}"
            );
        }
        std::fs::remove_file(path).unwrap();
    }
}

#[test]
fn manual_intervals_invalidate_only_lumped_window_on_edit_undo_redo_display_and_save() {
    use sepika_core::model::{LumpedSkeletonInterval, LumpedVibrationDir};
    let mut app = portal_app();
    app.session.core.analysis_cfg.lumped_nonlinear = true;
    app.session.core.analysis_cfg.lumped_dim = StickDim::Planar;
    app.session.core.analysis_cfg.lumped_dir = SeismicDir::X;
    app.session.core.analysis_cfg.push_dir = SeismicDir::X;
    app.session.core.analysis_cfg.push_use_max_disp = true;
    app.session.core.analysis_cfg.push_use_drift_angle = false;
    app.session.core.analysis_cfg.push_max_disp = 100.0;
    app.run_pushover();
    crate::app::tests::install_independent_lumped_backbone(&mut app, 100.0);
    let predecessors = bincode::serialize(&(
        &app.session.core.scoped.results.as_ref().unwrap().statics,
        &app.session.core.scoped.results.as_ref().unwrap().pushover_x,
    ))
    .unwrap();
    start_eigen(&mut app);
    crate::app::tests::wait_for_job(&mut app);
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    let old_result = app
        .session
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .lumped
        .clone()
        .unwrap();
    let old_identity = app
        .session
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .lumped_input_identity
        .clone()
        .unwrap();
    assert!(old_result.model.identifications[0]
        .fit
        .options
        .manual_interval
        .is_none());
    let interval = LumpedSkeletonInterval {
        story: sepika_core::ids::StoryId(0),
        dir: LumpedVibrationDir::X,
        interval_mm: [8.0, 100.0],
    };
    assert!(
        app.apply_model_edit(Box::new(sepika_edit::SetLumpedSkeletonIntervals {
            intervals: vec![interval]
        }))
    );
    assert!(app
        .session
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .lumped
        .is_none());
    assert!(app.session.core.scoped.stick_response.is_none());
    assert!(app.require_lumped_prerequisites().is_ok());
    app.session.core.scoped.results.as_mut().unwrap().lumped = Some(old_result.clone());
    app.session
        .core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .lumped_input_identity = Some(old_identity.clone());
    assert!(!app.lumped_window_is_current());
    let context = egui::Context::default();
    crate::app::install_japanese_fonts(&context);
    let output = context.run_ui(Default::default(), |ui| app.lumped_mass_panel(ui));
    fn text(shape: &egui::Shape) -> String {
        match shape {
            egui::Shape::Text(t) => t.galley.text().into(),
            egui::Shape::Vec(v) => v.iter().map(text).collect::<Vec<_>>().join(" "),
            _ => String::new(),
        }
    }
    let visible = output
        .shapes
        .iter()
        .map(|s| text(&s.shape))
        .collect::<Vec<_>>()
        .join(" ");
    assert!(visible.contains("生成条件が変わっています"), "{visible}");
    assert!(!visible.contains("第2折点"));
    let path = crate::app::tests::test_tmp().join("issue1087_manual_stale.ovika");
    app.save_project_to(path.clone());
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    let mut restored = App::default();
    restored.open_project_from(path.clone());
    assert!(restored
        .session
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .lumped
        .is_none());
    std::fs::remove_file(path).unwrap();
    app.session.apply_test_result(JobResult::LumpedMass(
        Box::new(Ok(old_result)),
        None,
        Some(old_identity),
    ));
    assert!(app
        .session
        .core
        .scoped
        .last_error
        .as_ref()
        .unwrap()
        .contains("破棄"));
    app.undo_action();
    assert!(app.session.core.model.lumped_skeleton_intervals.is_empty());
    assert!(app
        .session
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .lumped
        .is_none());
    start_eigen(&mut app);
    crate::app::tests::wait_for_job(&mut app);
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    app.redo_action();
    assert_eq!(
        app.session.core.model.lumped_skeleton_intervals,
        vec![interval]
    );
    assert!(app
        .session
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .lumped
        .is_none());
    start_eigen(&mut app);
    crate::app::tests::wait_for_job(&mut app);
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    assert_eq!(
        app.session
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .lumped
            .as_ref()
            .unwrap()
            .model
            .identifications[0]
            .fit
            .options
            .manual_interval,
        Some([8.0, 100.0])
    );
    app.undo_action();
    assert!(app
        .session
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .lumped
        .is_none());
    assert_eq!(
        bincode::serialize(&(
            &app.session.core.scoped.results.as_ref().unwrap().statics,
            &app.session.core.scoped.results.as_ref().unwrap().pushover_x
        ))
        .unwrap(),
        predecessors
    );
}

fn cantilever_app() -> App {
    let mut model = crate::sample::portal_frame();
    model.nodes.truncate(2);
    model.nodes[1].coord = [0.0, 0.0, 3000.0];
    model.stories = crate::app::tests::explicit_story_inputs(&[0.0, 3000.0]);
    model.nodes[1].restraint = Dof6Mask::FREE;
    model.elements.truncate(1);
    model.elements[0].nodes = [NodeId(0), NodeId(1)].into_iter().collect();
    model.sections = vec![sepika_core::section_shape::SectionShape::SteelFlatBar {
        width: 300.0,
        thick: 300.0,
    }
    .to_section(sepika_core::ids::SectionId(0), "片持柱".into())];
    model.sections[0].frame_use = Some(FrameSectionUse::Column);
    model.sections[0].material = Some(model.materials[0].id);
    model.materials[0].name = "独立検証用鋼材".into();
    model.materials[0].young = 200_000.0;
    model.materials[0].poisson = 0.3;
    model.materials[0].shear = None;
    model.load_cases.clear();
    let mut app = App::default();
    app.load_model(model);
    app.session.core.analysis_cfg.threads = 1;
    app.session.core.analysis_cfg.ai_mode = AiMode::Approx;
    app.session.core.analysis_cfg.lumped_dim = StickDim::Planar;
    app.session.core.analysis_cfg.spatial_lumped_stiffness = LumpedStiffnessSource::StoryQd;
    app.session.core.analysis_cfg.lumped_dir = SeismicDir::X;
    app.session.core.analysis_cfg.lumped_nonlinear = false;
    app.generate_stories_action();
    app.session.core.model.stories[1].weight_override = Some(100_000.0);
    app.generate_stories_action();
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    app
}

#[test]
fn lumped_story_qd_gui_rejects_static_before_young_modulus_edit() {
    let mut app = cantilever_app();
    start_static(&mut app, SeismicDir::X);
    crate::app::tests::wait_for_job(&mut app);
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    let mass_before = app.session.core.model.layers()[0]
        .dynamic_mass
        .unwrap()
        .mass_equiv_weight_n
        / sepika_core::units::GRAVITY_MM_S2;
    let sec = &app.session.core.model.sections[0];
    assert_eq!(sec.iy, 675_000_000.0);
    assert_eq!(sec.iz, 675_000_000.0);
    assert_eq!(sec.as_y, 75_000.0);
    assert_eq!(sec.as_z, 75_000.0);
    assert!((mass_before - 1.05975).abs() < 1e-12);
    assert_eq!(app.session.core.model.elements[0].rigid_zone.length_i, 0.0);
    assert_eq!(app.session.core.model.elements[0].rigid_zone.length_j, 0.0);
    assert_eq!(
        app.session.core.model.elements[0].rigid_zone.panel_offset_i,
        0.0
    );
    assert_eq!(
        app.session.core.model.elements[0].rigid_zone.panel_offset_j,
        0.0
    );
    assert!(
        (app.session.core.model.materials[0].shear_modulus() - 76_923.076_923_076_92).abs() < 1e-9
    );
    let reference = sepika_solver::nonlinear::pushover::story_reference_node(
        &app.session.core.model,
        &app.session.core.model.stories[1],
    )
    .unwrap();
    assert_eq!(
        app.session.core.model.nodes[reference.index()].coord,
        app.session.core.model.nodes[1].coord
    );
    assert!(app
        .session
        .core
        .model
        .diaphragms_of(app.session.core.model.stories[1].id)
        .any(|dia| dia.master == reference && dia.slaves.contains(&NodeId(1))));
    println!("fixture: L=3000 mm E=200000 N/mm2 nu=0.3 Iy={} Iz={} AsY={} AsZ={} mass={} N*s2/mm rigid_zone={:?}", sec.iy, sec.iz, sec.as_y, sec.as_z, mass_before, app.session.core.model.elements[0].rigid_zone);
    start_eigen(&mut app);
    crate::app::tests::wait_for_job(&mut app);
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    let initial = app
        .session
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .lumped
        .as_ref()
        .unwrap();
    assert!((initial.model.stories[0].skeleton.k1 - 14_883.905_536_812_86).abs() < 1e-7);
    assert!((initial.modal.period[0] - 0.053_017_974_078_015_15).abs() < 1e-12);
    let period_before = initial.modal.period[0];
    let results_before =
        bincode::serialize(app.session.core.scoped.results.as_ref().unwrap()).unwrap();
    app.session.core.model.materials[0].young *= 0.5;
    start_eigen(&mut app);
    assert_eq!(
        app.session.core.model.layers()[0]
            .dynamic_mass
            .unwrap()
            .mass_equiv_weight_n
            / sepika_core::units::GRAVITY_MM_S2,
        mass_before
    );
    assert!(
        app.session.core.scoped.job.is_none(),
        "E変更前のStaticで質点系ジョブを開始した"
    );
    let error = app.session.core.scoped.last_error.as_deref().unwrap();
    assert!(
        error.contains("地震静的 X") && error.contains("再実行"),
        "{error}"
    );
    assert_eq!(
        bincode::serialize(app.session.core.scoped.results.as_ref().unwrap()).unwrap(),
        results_before
    );
    start_static(&mut app, SeismicDir::X);
    crate::app::tests::wait_for_job(&mut app);
    start_eigen(&mut app);
    crate::app::tests::wait_for_job(&mut app);
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    let recovered = app
        .session
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .lumped
        .as_ref()
        .unwrap();
    assert_eq!(recovered.model.stories[0].mass, mass_before);
    assert!((recovered.model.stories[0].skeleton.k1 - 7_441.952_768_406_43).abs() < 1e-7);
    assert!((recovered.modal.period[0] - 0.074_978_737_990_674_23).abs() < 1e-12);
    assert!((recovered.modal.period[0] / period_before - 2.0_f64.sqrt()).abs() < 1e-12);
}

include!("../../../sepika-app/tests/support/lumped_mass_fixtures.rs");

#[test]
fn lumped_prerequisites_allow_current_attempts_and_reject_missing_or_stale_dependencies() {
    let mut app = portal_app();
    let all_results = app.session.core.scoped.results.as_ref().unwrap().clone();
    for source in [
        LumpedStiffnessSource::ColumnKi,
        LumpedStiffnessSource::StoryQd,
    ] {
        for dim in [StickDim::Planar, StickDim::Spatial] {
            for nonlinear in [false, true] {
                for dir in [SeismicDir::X, SeismicDir::Y] {
                    app.session.core.analysis_cfg.spatial_lumped_stiffness = source;
                    app.session.core.analysis_cfg.lumped_dim = dim;
                    app.session.core.analysis_cfg.lumped_nonlinear = nonlinear;
                    app.session.core.analysis_cfg.lumped_dir = dir;
                    let required: Vec<_> = [
                        ResultInputKey::Static(StaticCaseKey::Seismic(SeismicDir::X)),
                        ResultInputKey::Static(StaticCaseKey::Seismic(SeismicDir::Y)),
                        ResultInputKey::Pushover(SeismicDir::X),
                        ResultInputKey::Pushover(SeismicDir::Y),
                    ]
                    .into_iter()
                    .filter(|key| match key {
                        ResultInputKey::Static(StaticCaseKey::Seismic(d)) => {
                            dim == StickDim::Spatial || *d == dir
                        }
                        ResultInputKey::Pushover(d) => {
                            nonlinear && (dim == StickDim::Spatial || *d == dir)
                        }
                        _ => unreachable!(),
                    })
                    .collect();
                    let mut bundle = all_results.clone();
                    for (key, _) in all_results.input_records.iter() {
                        if matches!(key, ResultInputKey::Static(_) | ResultInputKey::Pushover(_))
                            && !required.contains(key)
                        {
                            remove_slot(&mut bundle, key);
                            bundle.input_records.retain(|(k, _)| k != key);
                        }
                    }
                    app.session.core.scoped.results = Some(bundle.clone());
                    start_eigen(&mut app);
                    assert!(
                        app.session.core.scoped.job.is_some(),
                        "{source:?}/{dim:?}/{nonlinear}/{dir:?}: {:?}",
                        app.session.core.scoped.last_error
                    );
                    crate::app::tests::wait_for_job(&mut app);
                    if nonlinear {
                        let diagnostic = app
                            .session
                            .core
                            .scoped
                            .results
                            .as_ref()
                            .unwrap()
                            .lumped_identification_failure
                            .as_ref()
                            .expect("降伏後枝が不足する元曲線は診断として返す");
                        assert!(
                            diagnostic.reason.contains("等価降伏未同定"),
                            "{diagnostic:?}"
                        );
                        assert!(app
                            .session
                            .core
                            .scoped
                            .results
                            .as_ref()
                            .unwrap()
                            .lumped
                            .is_none());
                    } else {
                        assert!(
                            app.session.core.scoped.last_error.is_none(),
                            "{:?}",
                            app.session.core.scoped.last_error
                        );
                        assert!(!app
                            .session
                            .core
                            .scoped
                            .results
                            .as_ref()
                            .unwrap()
                            .lumped
                            .as_ref()
                            .unwrap()
                            .modal
                            .period
                            .is_empty());
                    }
                    for key in &required {
                        for fault in 0..3 {
                            let mut bad = bundle.clone();
                            match fault {
                                0 => remove_slot(&mut bad, key),
                                1 => bad.input_records.retain(|(k, _)| k != key),
                                _ => {
                                    bad.input_records
                                        .iter_mut()
                                        .find(|(k, _)| k == key)
                                        .unwrap()
                                        .1 = vec![0].into()
                                }
                            }
                            let before = bincode::serialize(&bad).unwrap();
                            app.session.core.scoped.results = Some(bad);
                            start_eigen(&mut app);
                            assert!(
                                app.session.core.scoped.job.is_none(),
                                "{source:?}/{dim:?}/{nonlinear}/{dir:?}/{key:?}/{fault}"
                            );
                            let error = app.session.core.scoped.last_error.as_deref().unwrap();
                            let label = match key {
                                ResultInputKey::Static(StaticCaseKey::Seismic(d)) => {
                                    format!("地震静的 {d:?}")
                                }
                                ResultInputKey::Pushover(d) => format!("増分解析 {d:?}"),
                                _ => unreachable!(),
                            };
                            assert!(
                                error.contains(&label) && error.contains("再実行"),
                                "{error}"
                            );
                            assert_eq!(
                                bincode::serialize(
                                    app.session.core.scoped.results.as_ref().unwrap()
                                )
                                .unwrap(),
                                before
                            );
                        }
                    }
                }
            }
        }
    }
}

#[test]
fn lumped_edits_require_reanalysis_but_display_and_lumped_settings_do_not() {
    let mut app = cantilever_app();
    app.run_seismic(SeismicDir::X);
    let model = app.session.core.model.clone();
    let cfg = app.session.core.analysis_cfg;
    let bundle = app.session.core.scoped.results.as_ref().unwrap().clone();
    for edit in 0..6 {
        app.session.core.model = model.clone();
        app.session.core.analysis_cfg = cfg;
        app.session.core.scoped.results = Some(bundle.clone());
        match edit {
            0 => app.session.core.model.materials[0].young *= 0.9,
            1 => app.session.core.model.nodes[1].coord[0] += 100.0,
            2 => app.session.core.model.materials[0].density *= 0.9,
            3 => app.session.core.model.stories[1].weight_override = Some(90_000.0),
            4 => app.session.core.model.load_cases[0].nodal.push(
                sepika_core::model::NodalLoad::manual(NodeId(1), [100.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
            ),
            _ => app.session.core.analysis_cfg.c0 = 0.3,
        }
        start_eigen(&mut app);
        assert!(app.session.core.scoped.job.is_none(), "edit={edit}");
        assert!(app
            .session
            .core
            .scoped
            .last_error
            .as_deref()
            .unwrap()
            .contains("再実行"));
        assert!(
            app.session
                .core
                .scoped
                .results
                .as_ref()
                .unwrap()
                .input_records
                == bundle.input_records,
            "edit={edit}: {:?}",
            app.session.core.scoped.last_error
        );
    }
    app.session.core.model = model;
    app.session.core.analysis_cfg = cfg;
    app.session.core.scoped.results = Some(bundle);
    app.ui.view.active_tab = Tab::Results;
    app.session.core.analysis_cfg.lumped_n_modes = 1;
    app.session.core.analysis_cfg.lumped_th_dt = 0.02;
    start_eigen(&mut app);
    crate::app::tests::wait_for_job(&mut app);
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
}

#[test]
fn lumped_job_edit_failure_and_cancellation_keep_previous_results() {
    let mut app = cantilever_app();
    app.run_seismic(SeismicDir::X);
    start_eigen(&mut app);
    crate::app::tests::wait_for_job(&mut app);
    let before = bincode::serialize(app.session.core.scoped.results.as_ref().unwrap()).unwrap();
    start_eigen(&mut app);
    app.session.core.model.materials[0].young *= 0.5;
    crate::app::tests::wait_for_job(&mut app);
    assert!(app
        .session
        .core
        .scoped
        .last_error
        .as_deref()
        .unwrap()
        .contains("旧入力の解析結果を破棄"));
    assert_eq!(
        bincode::serialize(app.session.core.scoped.results.as_ref().unwrap()).unwrap(),
        before
    );
    app.session.core.model.materials[0].young *= 2.0;
    app.session.start_lumped_mass_th_job(vec![]);
    crate::app::tests::wait_for_job(&mut app);
    assert!(app.session.core.scoped.last_error.is_some());
    assert_eq!(
        bincode::serialize(app.session.core.scoped.results.as_ref().unwrap()).unwrap(),
        before
    );
    start_eigen(&mut app);
    assert!(app.session.core.scoped.job.take().is_some());
    assert!(!app.poll_job());
    assert_eq!(
        bincode::serialize(app.session.core.scoped.results.as_ref().unwrap()).unwrap(),
        before
    );
}

#[test]
fn lumped_nonlinear_rejects_changed_pushover_settings() {
    let mut app = portal_app();
    app.session.core.analysis_cfg.lumped_dim = StickDim::Planar;
    app.session.core.analysis_cfg.lumped_nonlinear = true;
    app.session.core.analysis_cfg.lumped_dir = SeismicDir::X;
    let before = app
        .session
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .input_records
        .clone();
    app.session.core.analysis_cfg.push_steps += 1;
    start_eigen(&mut app);
    assert!(app.session.core.scoped.job.is_none());
    let error = app.session.core.scoped.last_error.as_deref().unwrap();
    assert!(
        error.contains("増分解析 X") && error.contains("再実行"),
        "{error}"
    );
    assert_eq!(
        app.session
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .input_records,
        before
    );
}

#[test]
fn bending_planar_gui_job_retains_ei_and_rotations() {
    use sepika_solver::dynamic::lumped_mass::LumpedMassType;
    let mut app = portal_app();
    app.session.core.analysis_cfg.lumped_mass_type = LumpedMassType::EquivalentBendingShear;
    app.session.core.analysis_cfg.lumped_dim = StickDim::Planar;
    app.session.core.analysis_cfg.lumped_dir = SeismicDir::X;
    app.session.core.analysis_cfg.lumped_nonlinear = false;
    start_eigen(&mut app);
    crate::app::tests::wait_for_job(&mut app);
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    let result = app
        .session
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .lumped
        .as_ref()
        .unwrap();
    assert_eq!(
        result.model.model_type,
        LumpedMassType::EquivalentBendingShear
    );
    assert!(result.model.bending[0].ei_y > 0.0);
    assert!(!result.modal.bending_rotations.is_empty());
    assert_eq!(result.modal.period.len(), 2);
}
