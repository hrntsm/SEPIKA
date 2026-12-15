use sepika_core::dof::DofMap;
use sepika_core::ids::{LoadCaseId, NodeId};
use sepika_core::model::{AnalysisKind, LoadCase, LoadCaseKind, LoadCombination, Model, NodalLoad};
use sepika_element::factory::{prepare_nonlinear_elements, StrengthBasis};
use sepika_job::compute::{compute_linear_static, compute_time_history};
use sepika_job::{
    apply_auto_load_cases, prepare_model_for_analysis, AnalysisSettings, AutoLoadCaseContent,
    JobError,
};
use sepika_math::solver::SolveError;
use sepika_solver::common::constraint::Reducer;
use sepika_solver::dynamic::damping::Damping;
use sepika_solver::dynamic::timehistory::{
    nonlinear_time_history_analysis, nonlinear_time_history_with_prepared_elements, GroundMotion,
    NewmarkCfg, NonlinearThCfg,
};
use sepika_solver::statics::analysis::Analysis;
use sepika_solver::statics::linear::linear_static_once;

#[path = "../../sepika-design-jp/tests/fixtures/rc_column_axial_boundary_model.rs"]
mod column;

const DEAD: LoadCaseId = LoadCaseId(0);
const LIVE: LoadCaseId = LoadCaseId(7);
const DUPLICATE_DIAGNOSTIC: &str = "荷重ケース番号 7 が重複";

fn loaded_column() -> Model {
    let mut model = column::column_model(false, 50_000.0);
    model.load_cases[0].nodal = vec![NodalLoad::manual(
        NodeId(1),
        [0.0, 10_000.0, -50_000.0, 0.0, 0.0, 0.0],
    )];
    model.load_cases.insert(
        0,
        LoadCase {
            id: LIVE,
            name: "架構用積載".into(),
            kind: LoadCaseKind::Live,
            origin: Default::default(),
            nodal: vec![NodalLoad::manual(
                NodeId(1),
                [0.0, 20_000.0, 0.0, 0.0, 0.0, 0.0],
            )],
            member: Vec::new(),
        },
    );
    model
}

#[test]
fn missing_wind_rejects_only_its_case_and_dependent_combinations() {
    use sepika_job::static_analysis::{compute_static_all, CombinationJob, StaticFailure};

    let mut model = loaded_column();
    let wind = LoadCaseId(12);
    model.load_cases.push(LoadCase {
        id: wind,
        name: "WX".into(),
        kind: LoadCaseKind::Wind,
        origin: Default::default(),
        nodal: Vec::new(),
        member: Vec::new(),
    });
    model.combinations = vec![
        LoadCombination {
            name: "風時".into(),
            terms: vec![(DEAD, 1.0), (wind, 1.0)],
        },
        LoadCombination {
            name: "長期".into(),
            terms: vec![(DEAD, 1.0), (LIVE, 1.0)],
        },
    ];

    assert!(matches!(CombinationJob::new(&model, 0, false), Err(reason) if reason.contains("WX")));
    let long = CombinationJob::new(&model, 1, false)
        .unwrap()
        .run()
        .unwrap();
    let batch = compute_static_all(model, false).unwrap();
    assert!(matches!(batch.cases.as_slice(), [(LIVE, _), (DEAD, _)]));
    assert!(matches!(batch.failures.as_slice(),
        [StaticFailure::Case(id, _), StaticFailure::Combination(name, reason)]
        if *id == wind && name == "風時" && reason.contains("WX")
    ));
    assert_eq!(batch.combos.len(), 1);
    assert_eq!(batch.combos[0].0, "長期");
    assert_eq!(batch.combos[0].1.member_forces, long.member_forces);
    let forces = long.member_forces[0].1.at[0].1;
    assert!((forces[1].hypot(forces[2]) - 30_000.0).abs() < 1.0);
}

#[test]
fn preparation_reports_case_totals_and_diagnostics_without_seismic_weights() {
    let model = loaded_column();
    let report = sepika_job::preparation_result::build_preparation_result(
        &model,
        &AnalysisSettings::default(),
        &[],
        Ok(0.3),
        (0, 2),
    )
    .unwrap();
    assert!(report.is_ready() && report.is_current_contract());
    assert_eq!(report.diag_warnings, 2);
    assert_eq!(report.load_cases[0].sum_force, [0.0, 20_000.0, 0.0]);
    assert_eq!(report.load_cases[1].sum_force, [0.0, 10_000.0, -50_000.0]);
    assert!(report.seismic.is_none());
    assert!(report.seismic_note.is_some());
}

fn stationary_wave() -> (AnalysisSettings, GroundMotion) {
    (
        AnalysisSettings {
            th_nonlinear: true,
            th_apply_long_term: true,
            th_damping: 0.0,
            th_record_every: 1,
            ..Default::default()
        },
        GroundMotion {
            dt: 0.02,
            accel_x: vec![0.0; 3],
            accel_y: None,
            accel_theta: None,
        },
    )
}

#[test]
fn duplicate_load_case_number_stops_preparation_and_both_analyses() {
    let mut model = loaded_column();
    model.load_cases[1].id = LIVE;
    model.load_cases.swap(0, 1);
    let (settings, wave) = stationary_wave();
    let original = model.load_cases.clone();

    assert!(matches!(
        prepare_model_for_analysis(&mut model, &settings, None),
        Err(JobError::InvalidInput(reason)) if reason.contains(DUPLICATE_DIAGNOSTIC)
    ));
    assert_eq!(model.load_cases, original);
    assert!(matches!(
        compute_linear_static(model.clone(), LIVE),
        Err(JobError::InvalidInput(reason)) if reason.contains(DUPLICATE_DIAGNOSTIC)
    ));
    assert!(matches!(
        Analysis::prepare(&model),
        Err(SolveError::InvalidInput(reason)) if reason.contains(DUPLICATE_DIAGNOSTIC)
    ));
    assert!(matches!(
        linear_static_once(&model, LIVE),
        Err(SolveError::InvalidInput(reason)) if reason.contains(DUPLICATE_DIAGNOSTIC)
    ));
    assert!(matches!(
        compute_time_history(model, settings, wave),
        Err(JobError::InvalidInput(reason)) if reason.contains(DUPLICATE_DIAGNOSTIC)
    ));
}

#[test]
fn nonlinear_time_history_rejects_duplicate_numbers_even_without_gravity() {
    let mut model = loaded_column();
    model.load_cases[1].id = LIVE;
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);
    let (_, wave) = stationary_wave();
    let newmark = NewmarkCfg::average_accel();
    let damping = Damping::MassProportional { h: 0.0, omega: 1.0 };
    let cfg = NonlinearThCfg {
        apply_long_term: false,
        ..Default::default()
    };
    let elements =
        prepare_nonlinear_elements(&model, AnalysisKind::TimeHistory, StrengthBasis::Nominal)
            .unwrap();

    let raw = nonlinear_time_history_analysis(
        &model,
        &dofmap,
        &reducer,
        &wave,
        &newmark,
        &damping,
        Default::default(),
        &[],
        &[],
        cfg,
    );
    let prepared = nonlinear_time_history_with_prepared_elements(
        elements,
        &dofmap,
        &reducer,
        &wave,
        &newmark,
        &damping,
        Default::default(),
        &[],
        &[],
        cfg,
        None,
    );
    for result in [raw, prepared] {
        assert!(
            matches!(result, Err(SolveError::InvalidInput(reason)) if reason.contains(DUPLICATE_DIAGNOSTIC))
        );
    }
}

#[test]
fn automatic_load_case_uses_a_free_number_without_changing_existing_loads() {
    let mut model = loaded_column();
    model.load_cases[0].id = LoadCaseId(2);
    let existing = model.load_cases.clone();
    let load = NodalLoad::auto(NodeId(1), [0.0, 5_000.0, 0.0, 0.0, 0.0, 0.0]);
    apply_auto_load_cases(
        &mut model,
        &[AutoLoadCaseContent {
            name: "自動生成ケース",
            kind: LoadCaseKind::Live,
            nodal: vec![load.clone()],
            member: Vec::new(),
        }],
    );
    assert_eq!(model.load_cases[..2], existing);
    let generated = model.load_cases.last().unwrap();
    assert!(![LoadCaseId(0), LoadCaseId(2)].contains(&generated.id));
    assert_eq!(generated.nodal, [load]);
    let id = generated.id;
    let result = compute_linear_static(model, id).unwrap();
    let forces = &result.member_forces[0].1.at[0].1;
    assert!((forces[1].hypot(forces[2]) - 5_000.0).abs() < 1.0);
}

#[test]
fn unique_nonconsecutive_numbers_preserve_static_and_initial_gravity_forces() {
    let model = loaded_column();
    let single = compute_linear_static(model.clone(), DEAD).unwrap();
    let combined = Analysis::prepare(&model)
        .unwrap()
        .linear_combination(&LoadCombination {
            name: "長期".into(),
            terms: vec![(LIVE, 0.5), (DEAD, 1.0), (LIVE, 0.5)],
        })
        .unwrap();
    let (settings, wave) = stationary_wave();
    let history = compute_time_history(model, settings, wave).unwrap();
    assert!(history.nonlinear && history.applied_long_term);
    assert_eq!(history.non_converged_steps, 0);
    let recording = history.recording.unwrap();
    assert_eq!(recording.frame_time[0], 0.0);
    let base_shear = |forces: &[f64; 6]| forces[1].hypot(forces[2]);
    let initial = &recording.member_forces[0][0].as_ref().unwrap().at[0].1;

    assert!((base_shear(&single.member_forces[0].1.at[0].1) - 10_000.0).abs() < 1.0);
    assert!((base_shear(&combined.member_forces[0].1.at[0].1) - 30_000.0).abs() < 1.0);
    assert!((base_shear(initial) - 30_000.0).abs() < 1.0, "{initial:?}");
}

#[test]
fn design_distinguishes_current_conditions_from_ambiguous_recorded_loads() {
    use sepika_design_jp::LoadTerm;
    use sepika_job::member_design::{DesignLoad, MemberDesignLoad};
    let mut model = loaded_column();
    model.combinations = vec![LoadCombination {
        name: "長期".into(),
        terms: vec![(DEAD, 1.0), (LIVE, 1.0)],
    }];
    let response = compute_linear_static(model.clone(), DEAD).unwrap();
    let load = DesignLoad::Combination("長期");
    assert_eq!(
        MemberDesignLoad::resolve(&model, Ok(load), LoadTerm::Short).term,
        LoadTerm::Long
    );
    let mut recorded = model.clone();
    recorded.combinations.push(recorded.combinations[0].clone());
    assert!(load
        .saved_steel_beam_input(&model, &recorded, &response, &response.member_forces)
        .is_err_and(|e| e.contains("生成入力の荷重組合せが重複")));
    assert!(load
        .state(&recorded)
        .is_err_and(|e| e.contains("同名組合せ")));
    assert_eq!(
        MemberDesignLoad::resolve(&recorded, Ok(load), LoadTerm::Short).term,
        LoadTerm::Short
    );
}

#[test]
fn proposal_load_comparison_uses_case_id_and_excludes_manual_loads() {
    use sepika_core::model::{MemberLoad, MemberLoadKind};
    use sepika_job::auto_loads::compare_auto_loads;
    let mut base = loaded_column();
    let case = base.load_cases.iter_mut().find(|c| c.id == DEAD).unwrap();
    case.nodal
        .push(NodalLoad::auto(NodeId(1), [2.0, -1.0, 5.0, 0.0, 0.0, 0.0]));
    let mut proposal = case.clone();
    proposal.nodal[0].values[0] = 99.0;
    proposal
        .nodal
        .push(NodalLoad::auto(NodeId(1), [3.0, 1.0, -2.0, 0.0, 0.0, 0.0]));
    let result = compare_auto_loads(&proposal, &base);
    assert_eq!(result.nodal_count, 2);
    assert_eq!(result.nodal_force_n, [5.0, 0.0, 3.0]);
    assert_eq!(result.nodal_difference_n, Some([3.0, 1.0, -2.0]));
    assert_eq!(result.member_changed, Some(false));
    proposal.member.push(MemberLoad::auto(
        base.elements[0].id,
        [0.0, 0.0, 1.0],
        MemberLoadKind::Point { a: 0.0, p: 1.0 },
    ));
    assert_eq!(
        compare_auto_loads(&proposal, &base).member_changed,
        Some(true)
    );
    proposal.id = LoadCaseId(418);
    let missing = compare_auto_loads(&proposal, &base);
    assert_eq!(missing.member_changed, None);
    assert_eq!(missing.nodal_difference_n, None);
}
