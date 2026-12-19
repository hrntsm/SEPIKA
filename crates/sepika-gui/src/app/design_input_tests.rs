use super::*;
use result_validity::ResultInputKey;

include!("../../../sepika-app/tests/support/design_input_fixtures.rs");

fn bending(app: &App) -> f64 {
    app.current_design_results()
        .unwrap()
        .member_checks
        .iter()
        .flat_map(|m| &m.positions)
        .filter_map(|p| match &p.outcome {
            sepika_design_jp::CheckOutcome::Checked(c) => Some(c),
            _ => None,
        })
        .flat_map(|c| &c.components)
        .filter(|c| c.kind == sepika_design_jp::CheckKind::Bending)
        .map(|c| c.ratio)
        .fold(0.0, f64::max)
}

pub(crate) fn edit_steel_grade(app: &mut App) {
    assert!(app.apply_model_edit(Box::new(sepika_edit::SetMaterialName {
        id: sepika_core::ids::MaterialId(0),
        name: "SS400".into(),
    })));
}

#[test]
fn design602_pure_bending_th_save_undo_and_explicit_recheck() {
    let mut app = pure_bending();
    assert!((bending(&app) - 0.8).abs() < 1e-10);
    let forces = &app.session.core.scoped.results.as_ref().unwrap().statics[0]
        .1
        .member_forces[0]
        .1;
    let moment = (0.8 * 355.0 / 1.5) * (100.0 * 40.0_f64.powi(2) / 6.0);
    for (_, force) in &forces.at {
        assert!(force[..4].iter().all(|v| v.abs() < 1e-6), "{force:?}");
        assert!(force[4].abs() < 1e-6, "{force:?}");
        assert!((force[5].abs() - moment).abs() < 1e-6, "{force:?}");
    }
    edit_steel_grade(&mut app);
    assert!(app.require_design_input().is_err());
    app.session.run_time_history_sample();
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    assert!(!app.session.core.scoped.staleness.results_stale);
    assert!(app.require_design_input().is_err());
    let csv = crate::summary::build_report_csv(&app);
    assert!(csv.contains("[検定結果状態]"));
    assert!(!csv.contains("[部材検定]"));
    let path = std::env::temp_dir().join(format!("sepika602-{}.ovika", std::process::id()));
    app.save_project_to(path.clone());
    assert!(app.session.core.scoped.last_error.is_none());
    let mut reopened = App::default();
    reopened.open_project_from(path.clone());
    assert!(reopened.session.core.scoped.last_error.is_none());
    assert!(reopened
        .session
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .time_history
        .is_some());
    assert!(reopened.current_design_results().is_none());
    assert!(!reopened.session.core.scoped.staleness.results_stale);
    {
        app.undo_action();
        assert!(app.require_design_input().is_ok());
        assert!((bending(&app) - 0.8).abs() < 1e-10);
        app.redo_action();
        assert!(app.require_design_input().is_err());
    }
    app.run_linear_static(LoadCaseId(0));
    assert!(
        app.require_design_input().is_ok(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    assert!((bending(&app) - 284.0 / 235.0).abs() < 1e-10);
    assert!(app
        .current_design_results()
        .unwrap()
        .member_checks
        .iter()
        .flat_map(|m| &m.positions)
        .any(|p| matches!(&p.outcome, sepika_design_jp::CheckOutcome::Checked(c) if !c.ok())));
    let csv = crate::summary::build_report_csv(&app);
    assert!(csv.contains("1.2085,NG"), "{csv}");
    std::fs::remove_file(path).unwrap();
}

#[test]
fn design602_same_input_metadata_conditions_missing_and_failure() {
    let mut app = pure_bending();
    app.session.run_time_history_sample();
    assert!(app.require_design_input().is_ok());
    app.session.core.analysis_cfg.th_record_every += 1;
    app.generate_axes_action();
    {
        app.ui.view.check_ratio_label_all = true;
    }
    assert!(app.require_design_input().is_ok());
    app.session.core.analysis_cfg.rc_damage_control =
        !app.session.core.analysis_cfg.rc_damage_control;
    assert!(app.require_design_input().is_err());
    app.session.core.analysis_cfg.rc_damage_control =
        !app.session.core.analysis_cfg.rc_damage_control;
    assert!(app.require_design_input().is_ok());
    app.session.core.analysis_cfg.qd_method = sepika_design_jp::QdMethod::Qd1;
    assert!(app.require_design_input().is_err());
    app.session.core.analysis_cfg.qd_method = sepika_design_jp::QdMethod::Min;
    assert!(app.require_design_input().is_ok());
    app.session.core.analysis_cfg.steel_compression_method =
        sepika_design_jp::SteelCompressionMethod::Notice1024;
    assert!(app.require_design_input().is_err());
    app.session.core.analysis_cfg.steel_compression_method =
        sepika_design_jp::SteelCompressionMethod::Aij;
    assert!(app.require_design_input().is_ok());
    app.session
        .core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .input_records
        .retain(|(key, _)| *key != ResultInputKey::Design);
    assert!(app.require_design_input().is_err());
    app.run_design_check();
    assert!(app.require_design_input().is_ok());
    edit_steel_grade(&mut app);
    app.run_design_check();
    assert!(app.current_design_results().is_none());
    assert!(app
        .session
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .member_checks
        .is_empty());
    app.session.core.scoped.staleness.mark_fresh();
    assert!(app.require_design_input().is_err());
}

#[test]
fn design602_partial_analysis_never_certifies_old_design() {
    for run in 0..5 {
        for edited in [false, true] {
            let mut model = crate::sample::portal_frame();
            model.panel_zone = sepika_core::model::PanelZoneMode::None;
            let mut app = App::default();
            app.load_model(crate::app::tests::with_explicit_pushover_gravity(model));
            app.generate_stories_action();
            app.session.core.analysis_cfg.threads = 1;
            app.session.core.analysis_cfg.push_steps = 2;
            app.session.core.analysis_cfg.push_max_disp = 1.0;
            if run >= 3 {
                app.run_seismic(SeismicDir::X);
                app.run_seismic(SeismicDir::Y);
            }
            app.run_linear_static(LoadCaseId(0));
            assert!(app.require_design_input().is_ok());
            let input = app
                .session
                .core
                .scoped
                .results
                .as_ref()
                .unwrap()
                .input_records
                .iter()
                .find(|(key, _)| *key == ResultInputKey::Design)
                .unwrap()
                .1
                .clone();
            if edited {
                edit_steel_grade(&mut app);
            }
            match run {
                0 => app.run_eigen(1),
                1 | 2 => {
                    app.session.core.analysis_cfg.push_dir = if run == 1 {
                        SeismicDir::X
                    } else {
                        SeismicDir::Y
                    };
                    app.run_pushover();
                }
                3 => {
                    app.session.start_lumped_mass_eigen_job();
                    if app.session.core.scoped.job.is_some() {
                        super::tests::wait_for_job(&mut app);
                    }
                }
                _ => {
                    app.session.start_lumped_mass_th_job(vec![0.0; 3]);
                    if app.session.core.scoped.job.is_some() {
                        super::tests::wait_for_job(&mut app);
                    }
                }
            }
            assert!(
                app.session.core.scoped.last_error.is_none() == !(run >= 3 && edited),
                "run={run} edited={edited}: {:?}",
                app.session.core.scoped.last_error
            );
            if run >= 3 && edited {
                assert!(app.session.core.scoped.job.is_none());
                assert!(app
                    .session
                    .core
                    .scoped
                    .last_error
                    .as_deref()
                    .unwrap()
                    .contains("再実行"));
            }
            assert_eq!(app.require_design_input().is_ok(), !edited, "run={run}");
            assert_eq!(
                app.session
                    .core
                    .scoped
                    .results
                    .as_ref()
                    .unwrap()
                    .input_records
                    .iter()
                    .find(|(key, _)| *key == ResultInputKey::Design)
                    .unwrap()
                    .1,
                input
            );
        }
    }
}

#[test]
fn design602_actual_table_hides_old_ratios_after_th() {
    let mut app = pure_bending();
    let ctx = egui::Context::default();
    let labels = |app: &mut App| {
        ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(3000.0, 4000.0),
                )),
                ..Default::default()
            },
            |ui| app.design_tab_panel(ui),
        )
        .shapes
        .iter()
        .filter_map(|shape| match &shape.shape {
            egui::Shape::Text(text) => Some(text.galley.job.text.clone()),
            _ => None,
        })
        .collect::<Vec<_>>()
    };
    let text = labels(&mut app);
    assert!(text.iter().any(|cell| cell.starts_with("許容応力度: 長期")));
    assert!(text.iter().any(|cell| cell == "0.8000"), "{text:?}");
    for name in ["i端 (ξ=0.000)", "中央 (ξ=0.500)", "j端 (ξ=1.000)"] {
        assert!(text.iter().any(|cell| cell == name), "{text:?}");
    }
    assert!(!text.iter().any(|cell| cell.contains("部材全長")));
    edit_steel_grade(&mut app);
    app.session.run_time_history_sample();
    let text = labels(&mut app);
    assert!(!text
        .iter()
        .any(|text| text.split_whitespace().any(|part| part == "0.8000")));
    assert!(text.iter().any(|text| text.contains("要再計算")));
    assert!(text.iter().any(|cell| cell == "許容応力度: 未判定"));
    app.run_linear_static(LoadCaseId(0));
    let text = labels(&mut app);
    assert!(text.iter().any(|cell| cell.starts_with("許容応力度: 長期")));
    assert!(text.iter().any(|cell| cell == "1.2085"), "{text:?}");
}

#[test]
fn design602_combo_source_and_independent_selected_display() {
    let mut app = pure_bending();
    let live = LoadCaseId(
        app.session
            .core
            .model
            .load_cases
            .iter()
            .map(|case| case.id.0)
            .max()
            .unwrap()
            + 1,
    );
    app.session
        .core
        .model
        .load_cases
        .push(sepika_core::model::LoadCase {
            origin: Default::default(),
            id: live,
            name: "独立P0".into(),
            kind: sepika_core::model::LoadCaseKind::Live,
            nodal: vec![],
            member: vec![],
        });
    app.session
        .core
        .model
        .combinations
        .push(sepika_core::model::LoadCombination {
            id: sepika_core::ids::LoadCombinationId(0),
            display_only: false,
            name: "独立長期".into(),
            terms: vec![(LoadCaseId(0), 1.0), (live, 1.0)],
        });
    app.session.core.scoped.staleness.mark_edited();
    app.run_combination(0);
    assert!((bending(&app) - 0.8).abs() < 1e-10);
    assert_eq!(
        app.current_design_results().unwrap().design_source(),
        Some(ResultInputKey::Combo(sepika_core::ids::LoadCombinationId(
            0
        )))
    );
    app.ui.scoped.nav.focus_result = Some(StaticKey::Case(StaticCaseKey::User(LoadCaseId(0))));
    assert!(app.require_design_input().is_ok());
    edit_steel_grade(&mut app);
    app.session.run_time_history_sample();
    assert!(app.require_design_input().is_err());
    app.run_combination(0);
    assert!((bending(&app) - 284.0 / 235.0).abs() < 1e-10);
    assert!(crate::summary::build_report_csv(&app).contains("1.2085,NG"));
}

#[test]
fn design602_failed_analysis_and_rejected_job_do_not_make_design_current() {
    let mut app = pure_bending();
    let record = app
        .session
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .input_records
        .iter()
        .find(|(key, _)| *key == ResultInputKey::Design)
        .unwrap()
        .1
        .clone();
    app.session.start_eigen_job(1);
    edit_steel_grade(&mut app);
    super::tests::wait_for_job(&mut app);
    assert!(app
        .session
        .core
        .scoped
        .last_error
        .as_ref()
        .unwrap()
        .contains("旧入力の解析結果を破棄"));
    assert!(app.require_design_input().is_err());
    app.session
        .run_time_history(sepika_solver::dynamic::timehistory::GroundMotion {
            dt: 0.0,
            accel_x: vec![0.0; 3],
            accel_y: None,
        });
    assert!(app.session.core.scoped.last_error.is_some());
    assert!(app.require_design_input().is_err());
    let (sender, receiver) = std::sync::mpsc::channel();
    drop(sender);
    app.session.core.scoped.job = Some(app.test_job(AnalysisJobKind::LinearStatic, receiver));
    assert!(app.poll_job());
    assert!(app.session.core.scoped.last_error.is_some());
    assert!(app.require_design_input().is_err());
    let missing = std::env::temp_dir().join(format!(
        "sepika602-missing-{}/save.ovika",
        std::process::id()
    ));
    app.save_project_to(missing);
    assert!(app.session.core.scoped.last_error.is_some());
    assert!(app.require_design_input().is_err());
    assert_eq!(
        app.session
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .input_records
            .iter()
            .find(|(key, _)| *key == ResultInputKey::Design)
            .unwrap()
            .1,
        record
    );
}

#[test]
fn design602_pending_analysis_and_save_cancel_keep_old_input_unavailable() {
    let mut app = pure_bending();
    edit_steel_grade(&mut app);
    let records = app
        .session
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .input_records
        .clone();
    app.session.core.scoped.pending_unset_analysis = Some(PendingAnalysis::Eigen(1));
    app.session.cancel_pending_analysis();
    assert!(app.session.core.scoped.job.is_none());
    assert!(app.require_design_input().is_err());
    app.session.core.scoped.pending_save_recording =
        Some((std::env::temp_dir().join("602-cancel.ovika"), 513));
    app.resolve_pending_save_recording(None);
    assert!(app.session.core.scoped.pending_save_recording.is_none());
    assert!(app.require_design_input().is_err());
    assert_eq!(
        app.session
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .input_records,
        records
    );
}
