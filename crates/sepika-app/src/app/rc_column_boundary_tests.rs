use super::*;
use sepika_core::result_contract::DESIGN_CONTRACT_VERSION;
use sepika_design_jp::{CheckKind, CheckOutcome};
#[path = "../../../sepika-design-jp/tests/fixtures/rc_column_axial_boundary_model.rs"]
pub(crate) mod input;
#[path = "../../../sepika-design-jp/tests/fixtures/rc_column_axial_boundary_reference.rs"]
pub(crate) mod reference;

#[path = "../../../sepika-design-jp/tests/fixtures/rc_column_long_term_shear_model.rs"]
mod long_term_shear_input;

fn rc_column_long_term_shear_model(circle: bool) -> sepika_core::model::Model {
    long_term_shear_input::model(
        input::column_model(circle, 0.0),
        super::rc_beam_asymmetric_tests::input::section(300.0, 600.0, 19.0, &[3], &[3]),
        true,
    )
}

fn rc_column_long_term_shear_app(model: sepika_core::model::Model) -> App {
    let mut app = App::default();
    assert!(app.load_model(model));
    app.run_combination(0);
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    app
}

fn rc_column_seismic_app(method: sepika_design_jp::QdMethod) -> App {
    use sepika_core::ids::LoadCaseId;
    use sepika_core::model::{LoadCase, LoadCaseKind, LoadCombination, NodalLoad};

    let mut model = input::column_model(false, 0.0);
    model.load_cases.push(LoadCase {
        id: LoadCaseId(1),
        name: "X方向地震".into(),
        kind: LoadCaseKind::Seismic,
        origin: Default::default(),
        nodal: vec![NodalLoad::manual(
            NodeId(1),
            [120_000.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        )],
        member: Vec::new(),
    });
    model.load_cases.push(LoadCase {
        id: LoadCaseId(2),
        name: "架構用積載なし".into(),
        kind: LoadCaseKind::Live,
        origin: Default::default(),
        nodal: Vec::new(),
        member: Vec::new(),
    });
    model.combinations.push(LoadCombination {
        id: sepika_core::ids::LoadCombinationId(0),
        display_only: false,
        name: "短期地震".into(),
        terms: vec![
            (LoadCaseId(0), 1.0),
            (LoadCaseId(2), 1.0),
            (LoadCaseId(1), 1.0),
        ],
    });
    let mut app = App::default();
    assert!(app.load_model(model));
    app.core.analysis_cfg.rc_damage_control = false;
    app.core.analysis_cfg.qd_method = method;
    app.run_combination(0);
    assert!(app.require_selected_static_input().is_ok());
    app
}

fn verify_seismic_column_shear_held(app: &App, detail: &str) {
    let rows = &app.current_design_results().unwrap().member_checks[0].positions;
    assert!(rows.iter().any(|row| matches!(&row.outcome, CheckOutcome::Checked(result)
        if result.components.iter().any(|part| part.kind == CheckKind::AxialBending && part.ratio > 1.0))), "{rows:?}");
    assert!(
        rows.iter().any(
            |row| matches!(&row.outcome, CheckOutcome::Skipped { reason }
        if reason.contains(detail))
        ),
        "{rows:?}"
    );
    assert!(
        rows.iter()
            .all(|row| !matches!(&row.outcome, CheckOutcome::Checked(result)
        if result.components.iter().any(|part| part.kind == CheckKind::Shear))),
        "{rows:?}"
    );
}

#[test]
fn 重力参照が不足しても大梁のない柱の曲げ不適合を残す() {
    use sepika_design_jp::QdMethod;
    for method in [QdMethod::Min, QdMethod::Qd2] {
        let mut app = rc_column_seismic_app(method);
        app.run_design_check_with_gravity(|_, _| None);
        verify_seismic_column_shear_held(&app, "重力参照");
    }
}

#[test]
fn qd2_rejects_duplicate_saved_combinations() {
    let mut app = rc_column_seismic_app(sepika_design_jp::QdMethod::Qd2);
    let bundle = app.core.scoped.results.as_mut().unwrap();
    bundle.combos.push(bundle.combos[0].clone());
    app.run_design_check();
    assert!(app.current_design_results().is_none());
    assert!(app
        .core
        .scoped
        .last_error
        .as_deref()
        .unwrap()
        .contains("保存解析結果が重複しています"));
}

#[test]
fn 回転大梁の柱実面と判定を保存し旧版の成果を区別する() {
    use sepika_core::result_contract::ANALYSIS_CONTRACT_VERSION;

    let mut model = rc_column_long_term_shear_model(false);
    model.elements[1].local_axis.ref_vector = [0.0, 1.0, 0.0];
    model.load_cases[0].member.clear();
    model.load_cases[0].nodal = vec![sepika_core::model::NodalLoad::manual(
        NodeId(1),
        [36_100.0, 0.0, 8472.9456, 0.0, 0.0, 0.0],
    )];
    let app = rc_column_long_term_shear_app(model);
    let results = app.current_design_results().unwrap();
    let expected = serde_json::to_value(&results.member_checks).unwrap();
    let expected_faces = &results.combo_response(0).unwrap().rc_column_face_forces;
    let rows = &results
        .member_checks
        .iter()
        .find(|record| record.elem == long_term_shear_input::COLUMN)
        .unwrap()
        .positions;
    assert!(rows.iter().any(|row| row.xi == 0.05 && matches!(&row.outcome, CheckOutcome::Checked(result)
        if result.components.iter().any(|part| part.kind == CheckKind::AxialBending && part.ratio > 1.0))));
    assert!(rows.iter().all(|row| row.xi != 0.1));
    for (analysis, design) in [
        (ANALYSIS_CONTRACT_VERSION - 1, DESIGN_CONTRACT_VERSION),
        (ANALYSIS_CONTRACT_VERSION, DESIGN_CONTRACT_VERSION - 1),
        (ANALYSIS_CONTRACT_VERSION, DESIGN_CONTRACT_VERSION),
    ] {
        let (mut reopened, path) = super::result_contract_tests::restore(
            &app,
            Some(analysis),
            Some(design),
            &format!("rc-column-rotated-girder-{analysis}-{design}"),
        );
        std::fs::remove_file(path).unwrap();
        if analysis != ANALYSIS_CONTRACT_VERSION {
            assert!(reopened.require_selected_static_input().is_err());
            assert!(reopened.current_design_results().is_none());
            continue;
        }
        assert!(reopened.require_selected_static_input().is_ok());
        assert_eq!(
            reopened.current_design_results().is_some(),
            design == DESIGN_CONTRACT_VERSION
        );
        assert_eq!(
            &reopened
                .core
                .scoped
                .results
                .as_ref()
                .unwrap()
                .combo_response(0)
                .unwrap()
                .rc_column_face_forces,
            expected_faces
        );
        reopened.run_design_check();
        assert!(
            reopened.core.scoped.last_error.is_none(),
            "{:?}",
            reopened.core.scoped.last_error
        );
        assert_eq!(
            serde_json::to_value(&reopened.current_design_results().unwrap().member_checks)
                .unwrap(),
            expected
        );
    }
}

#[test]
fn 短期地震の重力再計算だけ失敗なら実面曲げと構造規定の不適合を保持する() {
    use sepika_core::ids::LoadCaseId;
    use sepika_core::model::{LoadCombination, NodalLoad};

    let mut model = rc_column_long_term_shear_model(false);
    model.elements[1].local_axis.ref_vector = [0.0, 1.0, 0.0];
    let Some(sepika_core::section_shape::SectionShape::RcColumnRect { rebar, .. }) =
        &mut model.sections[0].shape
    else {
        unreachable!()
    };
    rebar.hoop.pitch = 120.0;
    model.load_cases[0].nodal = vec![NodalLoad::manual(
        NodeId(1),
        [20_000.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    )];
    model.load_cases[0].member = vec![sepika_core::model::MemberLoad::manual(
        long_term_shear_input::COLUMN,
        [1.0, 0.0, 0.0],
        sepika_core::model::MemberLoadKind::Point {
            a: 225.0,
            p: 12_000.0,
        },
    )];
    model.load_cases[3].name = "試験用水平力".into();
    model.load_cases[3].nodal = vec![NodalLoad::manual(
        NodeId(1),
        [120_000.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    )];
    model.combinations = vec![LoadCombination {
        id: sepika_core::ids::LoadCombinationId(0),
        display_only: false,
        name: "短期地震の試験組合せ".into(),
        terms: vec![
            (LoadCaseId(0), 1.0),
            (LoadCaseId(1), 1.0),
            (LoadCaseId(3), 1.0),
        ],
    }];
    let mut app = App::default();
    assert!(app.load_model(model));
    app.core.analysis_cfg.rc_damage_control = false;
    app.core.analysis_cfg.qd_method = sepika_design_jp::QdMethod::Qd2;
    app.run_combination(0);
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    assert!(app.require_selected_static_input().is_ok());
    app.run_design_check_with_gravity(|model, case| {
        let mut solved = sepika_job::compute::compute_linear_static(model.clone(), case).ok()?;
        let (_, beam) = solved
            .member_forces
            .iter_mut()
            .find(|(id, _)| *id == ElemId(1))
            .unwrap();
        beam.at[0].1[0] = f64::NAN;
        Some(solved)
    });
    let bundle = app.current_design_results().unwrap();
    let rows = &bundle
        .member_checks
        .iter()
        .find(|record| record.elem == long_term_shear_input::COLUMN)
        .unwrap()
        .positions;
    for (xi, expected_n) in [(0.05, 212_000.0), (0.5, 200_000.0)] {
        let shear = rows
            .iter()
            .find_map(|row| match &row.outcome {
                CheckOutcome::Checked(result) if row.xi == xi => result
                    .components
                    .iter()
                    .find(|part| part.kind == CheckKind::Shear),
                _ => None,
            })
            .unwrap();
        let sepika_design_jp::SectionComparison::RcShear {
            demand_n,
            allowable_n,
            method,
            ..
        } = &shear.section.as_ref().unwrap().comparison
        else {
            panic!("柱せん断の採用値がありません")
        };
        assert_eq!(method[0], Some(sepika_design_jp::QdMethod::Qd2));
        assert!((demand_n[0].unwrap() - expected_n).abs() < 0.2);
        let capacity_n = allowable_n[0].unwrap();
        assert!(
            (shear.ratio * capacity_n - expected_n).abs() < 0.2,
            "{rows:?}"
        );
    }
    let mut requests = 0;
    app.run_design_check_with_gravity(|_, _| {
        requests += 1;
        None
    });
    assert!(requests > 0);
    let bundle = app.current_design_results().unwrap();
    let rows = &bundle
        .member_checks
        .iter()
        .find(|record| record.elem == long_term_shear_input::COLUMN)
        .unwrap()
        .positions;
    assert!(rows.iter().any(|row| row.xi == 0.05 && matches!(&row.outcome, CheckOutcome::Checked(result)
        if result.components.iter().any(|part| part.kind == CheckKind::AxialBending && part.ratio > 1.0))));
    assert!(rows.iter().any(|row| row.xi == 0.05
        && matches!(&row.outcome, CheckOutcome::Skipped { reason }
        if reason.contains("検定用重力応力が不足"))));
    assert!(rows.iter().any(|row| row.xi == 0.5 && matches!(&row.outcome, CheckOutcome::Checked(result)
        if result.components.iter().any(|part| part.kind == CheckKind::Provision && part.ratio > 1.0)
        && result.components.iter().any(|part| part.kind == CheckKind::AxialBending && part.ratio > 1.0))));
    assert!(rows
        .iter()
        .all(|row| !matches!(&row.outcome, CheckOutcome::Checked(result)
        if result.components.iter().any(|part| part.kind == CheckKind::Shear))));
    assert!(bundle
        .rc_column_ductility_advisories
        .iter()
        .filter(|a| a.elem == long_term_shear_input::COLUMN)
        .flat_map(|a| &a.positions)
        .any(|(xi, value)| *xi == 0.05
            && matches!(
                value,
                sepika_design_jp::RcColumnDuctilityComparison::Compared { .. }
            )));

    let stored = app
        .core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .statics_mut()
        .first_mut()
        .unwrap();
    let (_, column) = stored
        .1
        .member_forces
        .iter_mut()
        .find(|(id, _)| *id == long_term_shear_input::COLUMN)
        .unwrap();
    column.at[0].1[0] += 1.0;
    app.run_design_check_with_gravity(|_, _| None);
    let bundle = app.current_design_results().unwrap();
    let rows = &bundle
        .member_checks
        .iter()
        .find(|record| record.elem == long_term_shear_input::COLUMN)
        .unwrap()
        .positions;
    assert!(rows.iter().any(|row| matches!(&row.outcome, CheckOutcome::Checked(result)
        if result.components.iter().any(|part| part.kind == CheckKind::Provision && part.ratio > 1.0))));
    assert!(rows.iter().any(|row| matches!(&row.outcome, CheckOutcome::Checked(result)
        if result.components.iter().any(|part| part.kind == CheckKind::AxialBending && part.ratio > 1.0))));
    assert!(rows.iter().any(|row| matches!(&row.outcome, CheckOutcome::Skipped { reason } if reason.contains("検定用重力応力が不足"))));
}

#[test]
fn 実材端面の両側を保存し再検定でも最大検定比を表示する() {
    use sepika_core::ids::LoadCaseId;
    use sepika_core::model::{LoadCombination, MemberLoad, MemberLoadKind, NodalLoad};
    use sepika_core::result_contract::ANALYSIS_CONTRACT_VERSION;

    let mut model = rc_column_long_term_shear_model(false);
    model.elements[1].local_axis.ref_vector = [0.0, 1.0, 0.0];
    model.load_cases[0].nodal = vec![NodalLoad::manual(
        NodeId(1),
        [20_000.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    )];
    model.load_cases[0].member = vec![MemberLoad::manual(
        long_term_shear_input::COLUMN,
        [0.0, 0.0, 1.0],
        MemberLoadKind::Point {
            a: 150.0,
            p: 50_000.0,
        },
    )];
    model.load_cases[3].name = "試験用水平力".into();
    model.load_cases[3].nodal = vec![NodalLoad::manual(
        NodeId(1),
        [200_000.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    )];
    model.combinations = vec![LoadCombination {
        id: sepika_core::ids::LoadCombinationId(0),
        display_only: false,
        name: "短期地震の試験組合せ".into(),
        terms: vec![
            (LoadCaseId(0), 1.0),
            (LoadCaseId(1), 1.0),
            (LoadCaseId(3), 1.0),
        ],
    }];
    let mut app = App::default();
    assert!(app.load_model(model));
    app.core.analysis_cfg.rc_damage_control = false;
    app.core.analysis_cfg.qd_method = sepika_design_jp::QdMethod::Qd2;
    app.run_combination(0);
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let compare = |app: &App| {
        let bundle = app.current_design_results().unwrap();
        let column = bundle
            .member_checks
            .iter()
            .find(|record| record.elem == long_term_shear_input::COLUMN)
            .unwrap();
        let assert_face = || column.positions.iter().filter(|row| row.xi == 0.05);
        let parts = assert_face()
            .flat_map(|row| {
                let CheckOutcome::Checked(result) = &row.outcome else {
                    panic!("{row:?}")
                };
                result.components.iter()
            })
            .collect::<Vec<_>>();
        assert_eq!(
            parts
                .iter()
                .filter(|p| p.kind == CheckKind::FlexuralBond)
                .count(),
            2
        );
        assert_eq!(parts.len(), 4);
        let axial = parts
            .iter()
            .find(|part| part.kind == CheckKind::AxialBending)
            .unwrap();
        let shear = parts
            .iter()
            .find(|part| part.kind == CheckKind::Shear)
            .unwrap();
        assert!(shear.ratio > 1.0);
        assert_ne!(
            axial.section.as_ref().unwrap().side,
            shear.section.as_ref().unwrap().side
        );
        let face = bundle
            .combo_response(0)
            .unwrap()
            .rc_column_face_forces
            .iter()
            .find(|(id, _)| *id == long_term_shear_input::COLUMN)
            .unwrap()
            .1[0]
            .as_ref()
            .unwrap()
            .as_ref()
            .unwrap();
        let components = face.forces.as_ref().unwrap();
        let opposite = face.opposite.as_ref().unwrap().as_ref().unwrap();
        assert!(
            (components[0].as_ref().unwrap() - opposite[0].as_ref().unwrap() + 50_000.0).abs()
                < 0.2
        );
        assert!(components
            .iter()
            .chain(opposite)
            .all(|value| matches!(value, Ok(value) if value.is_finite())));
    };
    compare(&app);
    let (mut reopened, path) = super::result_contract_tests::restore(
        &app,
        Some(ANALYSIS_CONTRACT_VERSION),
        Some(DESIGN_CONTRACT_VERSION),
        "rc-column-face-both-sides",
    );
    std::fs::remove_file(path).unwrap();
    compare(&reopened);
    reopened.run_design_check();
    compare(&reopened);
}

#[test]
fn rc_column_long_term_shear_preserves_current_analysis_and_rechecks_old_ovika() {
    use sepika_core::result_contract::{ANALYSIS_CONTRACT_VERSION, DESIGN_CONTRACT_VERSION};

    for circle in [false, true] {
        let app = rc_column_long_term_shear_app(rc_column_long_term_shear_model(circle));
        let result = app.current_design_results().unwrap();
        let column = result
            .member_checks
            .iter()
            .find(|record| record.elem == long_term_shear_input::COLUMN)
            .unwrap();
        let positions = column.positions.iter().filter(|position| !matches!(&position.outcome, CheckOutcome::Skipped { reason } if reason.contains("細長さは別途照査"))).collect::<Vec<_>>();
        assert_eq!(positions.len(), 3);
        for position in positions {
            assert!(
                matches!(&position.outcome, CheckOutcome::Checked(result) if result.components.iter().any(|component| component.kind == CheckKind::Shear
                    && component.ratio < 1.0))
            );
        }
        let expected = serde_json::to_value(&result.member_checks).unwrap();
        let expected_forces = result.combo_response(0).unwrap().member_forces.clone();
        for version in [143, DESIGN_CONTRACT_VERSION] {
            let (mut reopened, path) = super::result_contract_tests::restore(
                &app,
                Some(ANALYSIS_CONTRACT_VERSION),
                Some(version),
                &format!("rc-column-long-term-shear-{circle}-{version}"),
            );
            std::fs::remove_file(path).unwrap();
            assert!(reopened.require_selected_static_input().is_ok());
            let bundle = reopened.core.scoped.results.as_ref().unwrap();
            assert_eq!(
                bundle.combo_response(0).unwrap().member_forces,
                expected_forces
            );
            assert_eq!(
                reopened.current_design_results().is_some(),
                version == DESIGN_CONTRACT_VERSION
            );
            if version != DESIGN_CONTRACT_VERSION {
                assert!(bundle.member_checks.is_empty());
            }
            reopened.run_design_check();
            assert!(
                reopened.core.scoped.last_error.is_none(),
                "{:?}",
                reopened.core.scoped.last_error
            );
            let rechecked = reopened.current_design_results().unwrap();
            assert_eq!(
                rechecked.design_contract_version,
                Some(DESIGN_CONTRACT_VERSION)
            );
            assert_eq!(
                rechecked.combo_response(0).unwrap().member_forces,
                expected_forces
            );
            assert_eq!(
                serde_json::to_value(&rechecked.member_checks).unwrap(),
                expected
            );
            println!("円形={circle} 解析版={ANALYSIS_CONTRACT_VERSION} 保存検定版={version} 再検定版={DESIGN_CONTRACT_VERSION}");
        }
    }
}

#[test]
fn rc_column_long_term_shear_keeps_independent_failure_with_invalid_saved_axial_force() {
    let mut app = rc_column_long_term_shear_app(rc_column_long_term_shear_model(false));
    let bundle = app.core.scoped.results.as_mut().unwrap();
    {
        let forces = &mut bundle.statics_mut()[0].1.member_forces;
        let (_, response) = forces
            .iter_mut()
            .find(|(id, _)| *id == long_term_shear_input::COLUMN)
            .unwrap();
        let (_, station) = response.at.iter_mut().find(|(xi, _)| *xi == 0.5).unwrap();
        station[0] = f64::NAN;
        station[1] = -313_900.0;
    }
    assert!(app.require_selected_static_input().is_ok());
    app.run_design_check();
    let result = app.current_design_results().unwrap();
    let column = result
        .member_checks
        .iter()
        .find(|record| record.elem == long_term_shear_input::COLUMN)
        .unwrap();
    let middle = || {
        column
            .positions
            .iter()
            .filter(|position| position.xi == 0.5)
    };
    assert!(middle().any(|position| matches!(&position.outcome,
        CheckOutcome::Skipped { reason } if reason.contains("軸力Nが欠落")
            && !reason.contains("αの断面力参照") && !reason.contains("生成入力が未確認")
    )));
    assert!(middle().any(|position| matches!(&position.outcome,
        CheckOutcome::Checked(result) if !result.ok() && result.components.iter().any(|c|c.kind==CheckKind::Shear && c.ratio>1.0)
            && result.components.iter().all(|c|matches!(c.kind,CheckKind::Shear|CheckKind::FlexuralBond))
    )));
}

#[test]
fn rc_column_long_term_shear_localizes_invalid_saved_section_position() {
    let mut model = rc_column_long_term_shear_model(false);
    let mut other_base = model.nodes[0].clone();
    other_base.id = NodeId(3);
    other_base.coord[0] = 6000.0;
    model.nodes.push(other_base);
    let mut other_tip = model.nodes[1].clone();
    other_tip.id = NodeId(4);
    other_tip.coord = [6000.0, 0.0, 2400.0];
    model.nodes.push(other_tip);
    let mut other = model.elements[0].clone();
    other.id = ElemId(2);
    other.nodes = [NodeId(3), NodeId(4)].into_iter().collect();
    let other_column = other.id;
    model.elements.push(other);
    let mut app = rc_column_long_term_shear_app(model);
    assert!(!app.core.model.node_on_rigid_diaphragm(NodeId(4)));
    let expected = app
        .current_design_results()
        .unwrap()
        .member_checks
        .iter()
        .find(|member| member.elem == long_term_shear_input::COLUMN)
        .unwrap();
    let positions = expected.positions.iter().filter(|position| !matches!(&position.outcome, CheckOutcome::Skipped { reason } if reason.contains("細長さは別途照査"))).collect::<Vec<_>>();
    assert_eq!(positions.len(), 3);
    assert!(
        positions.iter().all(|position| matches!(&position.outcome,
            CheckOutcome::Checked(result) if result.components.iter().any(|component| {
                component.kind == CheckKind::Shear && component.ratio < 1.0
            })
        )),
        "{expected:?}"
    );
    let expected = serde_json::to_value(&expected.positions).unwrap();

    let bundle = app.core.scoped.results.as_mut().unwrap();
    {
        let forces = &mut bundle.statics_mut()[0].1.member_forces;
        let (_, response) = forces
            .iter_mut()
            .find(|(id, _)| *id == other_column)
            .unwrap();
        response.at.iter_mut().find(|(xi, _)| *xi == 0.5).unwrap().0 = f64::NAN;
    }
    app.run_design_check();
    let result = app.current_design_results().unwrap();
    let affected = result
        .member_checks
        .iter()
        .find(|member| member.elem == other_column)
        .unwrap();
    assert!(affected
        .positions
        .iter()
        .any(|position| matches!(&position.outcome,
            CheckOutcome::Skipped { reason } if reason.contains("検定位置の解析断面力がありません")
        )));
    let unaffected = result
        .member_checks
        .iter()
        .find(|member| member.elem == long_term_shear_input::COLUMN)
        .unwrap();
    assert_eq!(
        serde_json::to_value(&unaffected.positions).unwrap(),
        expected
    );

    let bundle = app.core.scoped.results.as_mut().unwrap();
    let (_, response) = bundle.statics_mut()[0]
        .1
        .member_forces
        .iter_mut()
        .find(|(id, _)| *id == other_column)
        .unwrap();
    let position = &mut response
        .at
        .iter_mut()
        .find(|(xi, _)| xi.is_nan())
        .unwrap()
        .0;
    *position = f64::from_bits(position.to_bits() ^ 1);
    app.run_design_check();
    let result = app.current_design_results().unwrap();
    let unverified = result
        .member_checks
        .iter()
        .find(|member| member.elem == long_term_shear_input::COLUMN)
        .unwrap();
    assert_eq!(
        serde_json::to_value(&unverified.positions).unwrap(),
        expected
    );
}

#[test]
fn slender_column_review_is_unchecked_at_every_position_and_preserves_known_ng() {
    use sepika_core::model::{LoadCase, LoadCaseKind, LoadCombination};
    use sepika_design_jp::{design_batch::compare_positions, CheckRatioFilter};

    for (factor, verdict) in [(0.5, "未検定"), (1.01, "NG（未検定あり）")] {
        let mut model = input::column_model(false, factor * reference::axial_limit_n(false));
        model.load_cases.push(LoadCase {
            id: LoadCaseId(1),
            name: "積載".into(),
            kind: LoadCaseKind::Live,
            origin: Default::default(),
            nodal: Vec::new(),
            member: Vec::new(),
        });
        model.combinations.push(LoadCombination {
            id: sepika_core::ids::LoadCombinationId(0),
            display_only: false,
            name: "長期".into(),
            terms: vec![(LoadCaseId(0), 1.0), (LoadCaseId(1), 1.0)],
        });
        let mut app = App::default();
        assert!(app.load_model(model));
        app.run_static_all();
        let bundle = app.current_design_results().unwrap();
        let env = bundle.envelope(CheckScope::All, CheckRatioFilter::Max);
        let column = ElemId(0);
        let positions = compare_positions(&bundle.design_rows, column);
        let csv = crate::summary::build_report_csv(&app);
        let members = csv.split_once("[部材検定]\n").unwrap().1;
        let known_ng = factor > 1.0;
        assert_eq!(env.markers(column).count(), if known_ng { 3 } else { 0 });
        for xi in [0.0, 0.5, 1.0] {
            assert_eq!(env.position_maximum(column, xi).unwrap().verdict(), verdict);
            let pos = &positions[&xi.to_bits()];
            assert_eq!(pos.missing.len(), 1);
            assert!(pos.missing[0].1.unwrap().contains("細長さは別途照査"));
            assert_eq!(
                pos.components[&CheckKind::Shear].maximum.verdict(),
                "未検定"
            );
            let evidence = bundle.member_evidence(column, xi, Some(0));
            assert!(!evidence.complete());
            assert!(evidence.checks.iter().any(|(_, item)| matches!(item,
                references::CheckEvidence::Incomplete { reason, known_ng: ratio, .. }
                if reason.contains("細長さは別途照査") && ratio.is_some() == known_ng)));
            let label = format!("全組合せ,\"部材0 ξ={xi}\",");
            let maximum = csv.lines().find(|s| s.starts_with(&label)).unwrap();
            assert_eq!(maximum.split(',').nth(5), Some(verdict));
            let label = format!("0,{xi:.3},");
            let member = members.lines().find(|s| s.starts_with(&label)).unwrap();
            assert_eq!(member.split(',').nth(3), Some(verdict));
            assert!(member.contains("細長さは別途照査"));
        }
    }
}

#[test]
fn rc_column_boundary_gui_saves_biaxial_stress_and_shear_ng() {
    for circle in [false, true] {
        let mut app = App::default();
        let mut model = input::column_model(circle, 1.01 * reference::axial_limit_n(circle));
        model.load_cases[0].nodal[0].values[0] = 1_000_000.0;
        assert!(app.load_model(model));
        app.run_preparation();
        app.run_linear_static(LoadCaseId(0));
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
        let design = app.current_design_results().unwrap();
        assert_eq!(
            design.design_contract_version,
            Some(DESIGN_CONTRACT_VERSION)
        );
        let expected_forces = design.statics[0].1.member_forces.clone();
        let expected = design.member_checks.clone();
        assert_eq!(expected.len(), 1);
        assert_eq!(expected[0].positions.len(), 4);
        assert!(expected[0].positions.iter().any(|position| {
            position.xi == 0.5 && matches!(&position.outcome, CheckOutcome::Skipped { reason } if reason.contains("細長さは別途照査"))
        }));
        for xi in [0.0, 0.5, 1.0] {
            let at_xi = || {
                expected[0]
                    .positions
                    .iter()
                    .filter(|position| position.xi == xi)
            };
            let checked = at_xi()
                .find_map(|position| match &position.outcome {
                    CheckOutcome::Checked(result) => Some(result),
                    CheckOutcome::Skipped { .. } => None,
                })
                .unwrap();
            let [axial, shear, rest @ ..] = checked.components.as_slice() else {
                panic!("{checked:?}")
            };
            assert_eq!(rest.len(), if circle { 0 } else { 2 });
            assert_eq!(axial.kind, CheckKind::AxialBending);
            assert!(axial.ratio > 1.0 && axial.detail.contains("圧縮縁コンクリート"));
            assert_eq!(shear.kind, CheckKind::Shear);
            assert!(shear.ratio > 1.0);
        }
        let path =
            std::env::temp_dir().join(format!("sepika1813-{circle}-{}.ovika", std::process::id()));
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
            serde_json::to_value(&loaded.current_design_results().unwrap().member_checks).unwrap(),
            serde_json::to_value(&expected).unwrap()
        );
        let (mut stale, path) = super::result_contract_tests::restore(
            &app,
            Some(sepika_core::result_contract::ANALYSIS_CONTRACT_VERSION),
            Some(109),
            &format!("rc-column1813-old-{circle}"),
        );
        std::fs::remove_file(path).unwrap();
        let stale_results = stale.core.scoped.results.as_ref().unwrap();
        assert!(stale_results.has_analysis_results());
        assert!(stale_results.member_checks.is_empty());
        assert_eq!(stale_results.statics[0].1.member_forces, expected_forces);
        assert!(stale.require_selected_static_input().is_ok());
        assert!(stale.current_design_results().is_none());
        stale.run_design_check();
        let rechecked = stale.current_design_results().unwrap();
        assert_eq!(
            rechecked.design_contract_version,
            Some(DESIGN_CONTRACT_VERSION)
        );
        assert_eq!(rechecked.statics[0].1.member_forces, expected_forces);
        assert_eq!(
            serde_json::to_value(&rechecked.member_checks).unwrap(),
            serde_json::to_value(&expected).unwrap()
        );
    }
}

#[path = "../../../sepika-design-jp/tests/fixtures/rc_column_tension_model.rs"]
mod tension_input;
#[path = "../../../sepika-design-jp/tests/fixtures/rc_column_tension_reference.rs"]
mod tension_reference;

#[test]
fn rc_column_tension_gui_preserves_ng_and_invalidates_previous_contract() {
    for circle in [false, true] {
        let mut app = App::default();
        app.load_model(tension_input::tension_model(
            input::column_model(circle, 0.0),
            1_000_000.0,
            [0.0, 0.0],
        ));
        app.run_preparation();
        app.run_linear_static(LoadCaseId(0));
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
        let expected = app.current_design_results().unwrap().member_checks.clone();
        assert_eq!(expected.len(), 1);
        assert_eq!(expected[0].positions.len(), 4);
        for position in &expected[0].positions {
            if matches!(&position.outcome, CheckOutcome::Skipped { reason } if reason.contains("細長さは別途照査"))
            {
                continue;
            }
            let CheckOutcome::Checked(result) = &position.outcome else {
                panic!("{position:?}")
            };
            assert!(!result.ok());
            assert!(result.ratio() > 2.0);
            assert!(result.ratio() <= 1_000_000.0 / tension_reference::tension_limit_n(true));
        }
        let (mut loaded, path) = super::result_contract_tests::restore(
            &app,
            Some(sepika_core::result_contract::ANALYSIS_CONTRACT_VERSION),
            Some(sepika_core::result_contract::DESIGN_CONTRACT_VERSION),
            &format!("rc-column1393-current-{circle}"),
        );
        std::fs::remove_file(path).unwrap();
        assert_eq!(
            serde_json::to_value(&loaded.current_design_results().unwrap().member_checks).unwrap(),
            serde_json::to_value(&expected).unwrap()
        );
        loaded.run_design_check();
        let (mut stale, path) = super::result_contract_tests::restore(
            &app,
            Some(sepika_core::result_contract::ANALYSIS_CONTRACT_VERSION),
            Some(55),
            &format!("rc-column1393-old-{circle}"),
        );
        std::fs::remove_file(path).unwrap();
        assert!(stale
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .has_analysis_results());
        assert!(stale.current_design_results().is_none());
        stale.run_design_check();
        assert_eq!(
            serde_json::to_value(&stale.current_design_results().unwrap().member_checks).unwrap(),
            serde_json::to_value(&expected).unwrap()
        );
    }
}

#[test]
fn 保存した組合せは構成ケースを共有し表示用応答を再生成する() {
    let app = rc_column_seismic_app(sepika_design_jp::QdMethod::Qd2);
    let results = app.current_design_results().unwrap();
    let input = &results.input_records;
    let records: Vec<_> = input
        .iter()
        .filter(|(k, _)| matches!(k, ResultInputKey::Static(_) | ResultInputKey::Combo(_)))
        .collect();
    assert_eq!(records.len(), 4);
    assert!(records
        .iter()
        .all(|r| std::sync::Arc::ptr_eq(&r.1, &records[0].1)));
    let expected = results.combo_response(0).unwrap();
    let bytes = rmp_serde::to_vec_named(results).unwrap();
    let mut restored: ResultsBundle = rmp_serde::from_slice(&bytes).unwrap();
    let rows = &restored.input_records;
    assert!(std::sync::Arc::ptr_eq(&rows[0].1, &rows[1].1));
    assert_eq!(
        restored.combo_response(0).unwrap().member_forces,
        expected.member_forces
    );
    assert_eq!(rmp_serde::to_vec_named(&restored).unwrap(), bytes);
    restored.statics_mut().clear();
    assert!(restored.combo_response(0).is_none());
}
