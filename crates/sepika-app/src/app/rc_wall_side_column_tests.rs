use super::*;
#[path = "../../../sepika-solver/tests/support/rc_wall_side_column_model.rs"]
pub(crate) mod fixture;

#[test]
fn diagnostics_show_a_damper_attr_with_the_number_used_by_an_expanded_wall() {
    let mut app = App::default();
    app.load_model(fixture::input_model());
    let model = &mut app.core.model;
    let id = ElemId(model.elements.len() as u32);
    let (_, index, _) = sepika_core::wall_expand::expand_wall_elements(model);
    assert!(index.plate_of(id).is_some());
    model.set_damper_props(id, Some(Default::default()));

    app.run_diagnostics();
    let expected = format!("制振ダンパー属性 -> 部材 {}", id.0);
    assert!(app.core.scoped.diagnostics.iter().any(|diagnostic| {
        diagnostic.severity == DiagSeverity::Error && diagnostic.message.contains(&expected)
    }));
}

include!("../../tests/support/rc_wall_side_column_fixtures.rs");

fn ready() -> App {
    let mut app = wall_app(fixture::input_model());
    app.run_preparation();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    app
}

fn ledger(app: &App) -> Vec<u8> {
    let r = app.core.scoped.results.as_ref().unwrap();
    serde_json::to_vec(&(&r.statics, &r.combos)).unwrap()
}

#[test]
fn pushover_preserves_static_ledger_and_wall_time_history_gate_keeps_recorded_capacity() {
    let mut app = ready();
    app.run_linear_static(LoadCaseId(0));
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let before = ledger(&app);
    app.run_pushover();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    assert_eq!(ledger(&app), before);
    let po = app.displayed_pushover().unwrap();
    assert_eq!(po.wall_capacities.len(), 1);
    assert!(po.wall_capacities[0]
        .1
        .iter()
        .all(|q| q.is_finite() && *q > 0.0));
    let capacities = po.wall_capacities.clone();
    assert_eq!(po.wall_history.as_ref().unwrap().len(), po.steps.len());
    reject_wall_time_history_without_mutating_recorded_runs(&mut app);
    assert_eq!(ledger(&app), before);
    assert_eq!(
        app.displayed_pushover().unwrap().wall_capacities,
        capacities
    );
}

#[test]
fn background_nonlinear_jobs_reject_results_after_input_edit() {
    for th in [false, true] {
        let mut app = ready();
        if th {
            app.start_time_history_job(App::sample_wave(&app.core.analysis_cfg).unwrap());
        } else {
            app.start_pushover_job();
        }
        assert!(app.core.scoped.job.is_some());
        app.core.model.materials[2].fy = Some(345.0);
        super::tests::wait_for_job(&mut app);
        assert!(app.core.scoped.last_error.is_some());
        assert!(app
            .core
            .scoped
            .results
            .as_ref()
            .is_none_or(|r| r.pushover_x.is_none() && r.time_history.is_none()));
    }
}

#[test]
fn selected_static_case_and_combo_reach_common_face_and_reject_missing_or_old_results() {
    use sepika_core::model::{LoadCase, LoadCaseKind, LoadCombination, NodalLoad};
    use sepika_design_jp::{wall_check::WallCheckKind, CheckOutcome};
    let mut app = ready();
    if let Some(sepika_core::section_shape::SectionShape::RcWall { thickness, bars }) =
        &mut app.core.model.sections[2].shape
    {
        bars.horizontal.pitch_mm = bars.horizontal.dia.area_mm2() / (*thickness * (0.006));
    }
    app.core.model.load_cases.push(LoadCase {
        origin: Default::default(),
        id: LoadCaseId(20),
        name: "独立水平P".into(),
        kind: LoadCaseKind::Live,
        nodal: vec![NodalLoad::manual(
            NodeId(2),
            [100_000.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        )],
        member: Vec::new(),
    });
    app.core.model.combinations.push(LoadCombination {
        id: sepika_core::ids::LoadCombinationId(app.core.model.combinations.len() as u32),
        display_only: false,
        name: "617同一バッチ".into(),
        terms: vec![(LoadCaseId(0), 1.0), (LoadCaseId(20), 1.0)],
    });
    let index = app.core.model.combinations.len() - 1;
    for combination in [false, true] {
        if combination {
            app.run_combination(index);
        } else {
            app.run_linear_static(LoadCaseId(20));
        }
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
        let (expanded, _, _) = sepika_core::wall_expand::expand_wall_elements(&app.core.model);
        let wall = expanded
            .elements
            .iter()
            .find(|e| e.kind == sepika_core::model::ElementKind::Wall)
            .unwrap();
        let result = app.core.scoped.results.as_ref().unwrap();
        let batch: Vec<_> = app
            .current_static()
            .unwrap()
            .member_forces
            .iter()
            .map(|(id, f)| (*id, f.at.as_slice()))
            .collect();
        let face = sepika_element::wall::static_face::StaticWallFace::new(wall, &expanded)
            .unwrap()
            .recover(&batch)
            .unwrap();
        assert_eq!(face.physical_area_mm2, 1_332_000.0);
        assert!((face.shear_n.abs() - 100_000.0).abs() < 1e-6);
        let check = result
            .wall_checks
            .iter()
            .find(|w| w.kind == WallCheckKind::ReferenceSkeleton)
            .unwrap();
        assert!(check
            .case
            .contains(if combination { "combo:" } else { "case:20" }));
        let CheckOutcome::Checked(output) = &check.outcome else {
            panic!("{:?}", check)
        };
        let detail = &output.components[0].detail;
        for expected in [
            format!("Nface={:.1} kN", face.compression_n / 1000.0),
            format!("Mface={:.1} kNm", face.moment_nmm / 1e6),
            format!("Qface={:.1} kN", face.shear_n / 1000.0),
        ] {
            assert!(detail.contains(&expected), "{detail}");
        }
    }
    for (_, case) in app.core.scoped.results.as_mut().unwrap().statics_mut() {
        case.member_forces.retain(|(id, _)| *id != ElemId(1));
    }
    app.run_design_check();
    let checks = &app.core.scoped.results.as_ref().unwrap().wall_checks;
    assert!(checks.iter().any(|w| w.kind == WallCheckKind::ReferenceSkeleton && matches!(&w.outcome, CheckOutcome::Skipped {reason} if reason.contains("部材 ID 1"))));
    assert!(checks
        .iter()
        .any(|w| w.kind == WallCheckKind::AllowableShear
            && matches!(w.outcome, CheckOutcome::Checked(_))));
    app.core.model.materials[2].fy = Some(345.0);
    app.run_design_check();
    assert!(app.core.scoped.last_error.is_some());
    assert!(app
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .wall_checks
        .is_empty());
}

#[test]
fn holding_capacity_uses_committed_wall_shear_check_and_current_input() {
    for method in [
        sepika_core::model::RcWallShearMethod::ArakawaMean,
        sepika_core::model::RcWallShearMethod::ArakawaMin,
    ] {
        let mut model = fixture::input_model();
        add_parallel_columns(&mut model);
        let mut app = wall_app(model);
        app.set_rc_wall_shear_method(method);
        use sepika_core::section_shape::{BeamStirrup, RcBeamRebar, SectionShape};
        let mut beam = SectionShape::RcBeamRect {
            b: 600.0,
            d: 600.0,
            rebar: RcBeamRebar {
                main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
                top: vec![4],
                bottom: vec![4],
                cover: 40.0,
                stirrup: BeamStirrup {
                    dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                    pitch: 100.0,
                    legs: 2,
                },
            },
        }
        .to_section(SectionId(1), "RC梁".into());
        beam.frame_use = Some(sepika_core::model::FrameSectionUse::Girder);
        beam.material = app.core.model.sections[1].material;
        beam.rebar_material = app.core.model.sections[1].rebar_material;
        beam.shear_rebar_material = app.core.model.sections[1].shear_rebar_material;
        app.core.model.sections[1] = beam;
        app.run_preparation();
        app.run_seismic(SeismicDir::X);
        app.run_seismic(SeismicDir::Y);
        app.run_pushover();
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
        super::tests::select_holding_points(&mut app);
        holding_column_rank::give_wall_candidate_fixture_independent_column_ranks(&mut app);
        app.core.design_rank_auto = true;
        app.confirm_test_rc_bonds();
        let valid = app.compute_unconfirmed_holding_capacity();
        assert!(valid.is_ok(), "{:?}", valid.err());
        let before = ledger(&app);
        let po = app.displayed_pushover().unwrap();
        assert_eq!(po.rc_wall_shear_method, method);
        let wall_id = po.wall_capacities[0].0;
        let step = po.ds_evaluation.as_ref().unwrap().step;
        let qw = po.wall_response_at(wall_id, step).unwrap().qw_n;
        assert!(qw.abs() > 0.0);
        let branch = usize::from(qw < 0.0);
        let mut ranks = Vec::new();
        for demand_ratio in [0.98, 1.0] {
            let bundle = app.core.scoped.results.as_mut().unwrap();
            let po = bundle.pushover_x.as_mut().unwrap();
            let qu = &mut po
                .wall_capacities
                .iter_mut()
                .find(|(id, _)| *id == wall_id)
                .unwrap()
                .1;
            qu[branch] = qw.abs() / demand_ratio;
            let (result, _) = app
                .compute_unconfirmed_holding_capacity()
                .unwrap_or_else(|reason| panic!("{reason}"));
            ranks.push(
                result
                    .member_ranks
                    .iter()
                    .find(|(id, _)| *id == wall_id)
                    .unwrap()
                    .1,
            );
        }
        assert_eq!(
            ranks,
            vec![
                sepika_design_jp::secondary::holding_capacity::MemberRank::FA,
                sepika_design_jp::secondary::holding_capacity::MemberRank::FA
            ]
        );
        assert_eq!(ledger(&app), before);
        let bundle = app.core.scoped.results.as_mut().unwrap();
        let po = bundle.pushover_x.as_mut().unwrap();
        po.rc_wall_shear.as_mut().unwrap().checks[step as usize]
            .checks
            .clear();
        let missing = app
            .compute_holding_capacity()
            .err()
            .expect("確定ステップの壁脚照査欠落は未算定");
        assert!(
            missing.contains("せん断照査が同じ確定壁応答と不整合"),
            "{missing}"
        );
        assert_eq!(ledger(&app), before);
        app.core.model.materials[2].fy = Some(345.0);
        assert!(app.compute_holding_capacity().is_err());
    }
}

#[test]
fn wall_method_default_runs_save_undo_and_reject_old_results_and_jobs() {
    use super::result_validity::ResultInputKey;
    use sepika_core::model::RcWallShearMethod::{ArakawaMean, ArakawaMin};
    let mut app = ready();
    assert_eq!(app.core.model.stress_cfg.rc_wall_shear_method, ArakawaMean);
    app.run_pushover();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let mean = app.displayed_pushover().unwrap().wall_capacities.clone();
    assert_eq!(
        app.displayed_pushover().unwrap().rc_wall_shear_method,
        ArakawaMean
    );
    let key = ResultInputKey::Pushover(SeismicDir::X);
    assert!(app.require_result_input(key.clone()).is_ok());
    app.set_rc_wall_shear_method(ArakawaMin);
    assert!(app.core.scoped.staleness.results_stale);
    assert!(app.require_result_input(key.clone()).is_err());
    app.run_linear_static(LoadCaseId(0));
    assert!(app.require_result_input(key.clone()).is_err());
    app.run_design_check();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    app.run_pushover();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let min = app.displayed_pushover().unwrap().wall_capacities.clone();
    assert_eq!(
        app.displayed_pushover().unwrap().rc_wall_shear_method,
        ArakawaMin
    );
    assert_ne!(mean, min);
    reject_wall_time_history_without_mutating_recorded_runs(&mut app);
    assert_eq!(
        app.displayed_pushover().unwrap().rc_wall_shear_method,
        ArakawaMin
    );
    assert_eq!(app.displayed_pushover().unwrap().wall_capacities, min);
    let path = std::env::temp_dir().join(format!("sepika572-method-{}.ovika", std::process::id()));
    app.save_project_to(path.clone());
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let mut loaded = App::default();
    loaded.open_project_from(path.clone());
    std::fs::remove_file(path).unwrap();
    assert!(
        loaded.core.scoped.last_error.is_none(),
        "{:?}",
        loaded.core.scoped.last_error
    );
    assert_eq!(
        loaded.core.model.stress_cfg.rc_wall_shear_method,
        ArakawaMin
    );
    assert!(loaded.require_result_input(key.clone()).is_ok());
    loaded.set_rc_wall_shear_method(ArakawaMean);
    assert!(loaded.require_result_input(key.clone()).is_err());
    loaded.core.scoped.undo.undo(&mut loaded.core.model);
    loaded.core.scoped.staleness.mark_edited();
    assert_eq!(
        loaded.core.model.stress_cfg.rc_wall_shear_method,
        ArakawaMin
    );
    loaded.core.scoped.undo.redo(&mut loaded.core.model);
    loaded.core.scoped.staleness.mark_edited();
    assert_eq!(
        loaded.core.model.stress_cfg.rc_wall_shear_method,
        ArakawaMean
    );
    loaded.run_linear_static(LoadCaseId(0));
    assert!(loaded.require_result_input(key).is_err());
    loaded.run_design_check();
    assert!(loaded.core.scoped.last_error.is_none());
    loaded.set_rc_wall_shear_method(ArakawaMin);
    loaded.run_design_check();
    assert!(loaded.core.scoped.last_error.is_some());
    assert!(loaded
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .wall_checks
        .is_empty());
    for th in [false, true] {
        let mut app = ready();
        if th {
            app.start_time_history_job(App::sample_wave(&app.core.analysis_cfg).unwrap());
        } else {
            app.start_pushover_job();
        }
        assert!(app.core.scoped.job.is_some());
        app.set_rc_wall_shear_method(ArakawaMin);
        super::tests::wait_for_job(&mut app);
        assert!(app.core.scoped.last_error.is_some());
        assert!(app
            .core
            .scoped
            .results
            .as_ref()
            .is_none_or(|r| r.pushover_x.is_none() && r.time_history.is_none()));
    }
}
