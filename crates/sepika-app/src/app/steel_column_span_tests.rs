use super::shear_area_acceptance_tests::h_column_input as combined_column;
use super::*;
use sepika_core::ids::LoadCaseId;
use sepika_core::model::{LoadCase, LoadCaseKind, LoadCombination, LL_FRAME_CASE_NAME};
use sepika_core::result_contract::{ANALYSIS_CONTRACT_VERSION, DESIGN_CONTRACT_VERSION};
use sepika_design_jp::{CheckKind, CheckOutcome};

#[path = "../../../sepika-design-jp/tests/fixtures/steel_column_span_model.rs"]
mod input;
#[path = "../../../sepika-design-jp/tests/fixtures/steel_column_lateral_buckling_model.rs"]
#[allow(dead_code)]
pub(crate) mod support_column;

#[test]
fn named_h_column_keeps_independent_slenderness_failure_without_plate_geometry() {
    let mut model = combined_column::cantilever(-20_000.0, 10_000_000.0, 0.0);
    let section = &mut model.sections[0];
    section.thickness = Some(13.0);
    section.shape = None;
    section.property_basis = Default::default();
    model
        .steel_design_attrs
        .push(sepika_core::model::SteelDesignAttr {
            elem: model.elements[0].id,
            lb_direct: None,
            lateral_brace_count: None,
            lk_y_direct: Some(100_000.0),
            lk_z_direct: Some(100_000.0),
            shear_areas_mm2: [None; 2],
            column_lateral_buckling_end_supports: None,
        });

    let mut app = App::default();
    assert!(app.load_model(model));
    app.run_linear_static(input::CASE);
    let result = &app.current_design_results().unwrap().member_checks[0];
    assert!(
        result.positions.iter().any(|position| {
            matches!(&position.outcome, CheckOutcome::Checked(check) if check.components.iter().any(
                |component| component.kind == CheckKind::Provision && component.ratio > 1.0
            ))
        }),
        "{result:?}"
    );
    assert!(
        result.positions.iter().any(|position| {
            matches!(&position.outcome, CheckOutcome::Skipped { reason }
            if reason.contains("局部座屈の幅厚比条件は未確認"))
        }),
        "{result:?}"
    );
}

#[test]
fn named_h_column_keeps_independent_compression_failure_without_plate_geometry() {
    let mut model = combined_column::cantilever(-1_200_000.0, 10_000_000.0, 0.0);
    let section = &mut model.sections[0];
    section.thickness = Some(13.0);
    section.shape = None;
    section.property_basis = Default::default();
    model
        .steel_design_attrs
        .push(sepika_core::model::SteelDesignAttr {
            elem: model.elements[0].id,
            lb_direct: None,
            lateral_brace_count: None,
            lk_y_direct: Some(3000.0),
            lk_z_direct: Some(3000.0),
            shear_areas_mm2: [None; 2],
            column_lateral_buckling_end_supports: None,
        });

    let mut app = App::default();
    assert!(app.load_model(model));
    app.run_linear_static(input::CASE);
    let result = &app.current_design_results().unwrap().member_checks[0];
    // λ=65.189 は法定上限内。N/A=146.48 N/mm² に対し長期 fc=122.04 N/mm²。
    assert!(
        result.positions.iter().any(|position| {
            matches!(&position.outcome, CheckOutcome::Checked(check)
            if check.components.iter().any(|component| component.kind == CheckKind::Axial
                && (component.ratio - 1.20026).abs() < 1e-4 && component.detail.contains("fc=")))
        }),
        "{result:?}"
    );
    assert!(
        result.positions.iter().any(|position| {
            matches!(&position.outcome, CheckOutcome::Skipped { reason }
            if reason.contains("局部座屈の幅厚比条件は未確認"))
        }),
        "{result:?}"
    );
}

fn assert_designated_results(app: &App) {
    let result = app
        .current_design_results()
        .unwrap()
        .member_checks
        .iter()
        .find(|row| row.elem == app.core.model.elements[0].id)
        .unwrap();
    assert_eq!(
        result
            .positions
            .iter()
            .map(|row| row.xi)
            .collect::<Vec<_>>(),
        vec![0.0, 0.5, 1.0]
    );
    for (row, mz_knm) in result.positions.iter().zip([210.0, 172.5, 0.0]) {
        let CheckOutcome::Checked(result) = &row.outcome else {
            panic!("{row:?}");
        };
        assert!(result.ok(), "{result:?}");
        assert!(result.detail.contains("C=1.0000"), "{result:?}");
        let bending = result
            .components
            .iter()
            .find(|c| c.kind == CheckKind::AxialBending)
            .unwrap();
        let ratio = mz_knm / 250.0 * 1.131_669_271_696_073_7;
        assert!((bending.ratio - ratio).abs() < 1e-8, "{bending:?}");
    }
}

#[test]
fn steel_column_span_short_combination_rechecks_old_saved_design_without_reanalysis() {
    let mut model = input::column(115_000.0, -135_000.0);
    let member_loads = std::mem::take(&mut model.load_cases[0].member);
    let snow = LoadCaseId(11);
    let live = LoadCaseId(12);
    model.load_cases.extend([
        LoadCase {
            id: snow,
            name: "積雪試験荷重".into(),
            kind: LoadCaseKind::Snow,
            origin: Default::default(),
            nodal: vec![],
            member: member_loads,
        },
        LoadCase {
            id: live,
            name: LL_FRAME_CASE_NAME.into(),
            kind: LoadCaseKind::Live,
            origin: Default::default(),
            nodal: vec![],
            member: vec![],
        },
    ]);
    model.combinations = vec![LoadCombination {
        id: sepika_core::ids::LoadCombinationId(0),
        display_only: false,
        name: "G+P+S".into(),
        terms: vec![(input::CASE, 1.0), (live, 1.0), (snow, 1.0)],
    }];

    let mut app = App::default();
    assert!(app.load_model(model));
    let combo_index = app
        .core
        .model
        .combinations
        .iter()
        .position(|combo| combo.name == "G+P+S")
        .unwrap();
    app.run_combination(combo_index);
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    assert_designated_results(&app);

    for version in [134, DESIGN_CONTRACT_VERSION - 1, DESIGN_CONTRACT_VERSION] {
        let (mut restored, path) = super::result_contract_tests::restore(
            &app,
            Some(ANALYSIS_CONTRACT_VERSION),
            Some(version),
            &format!("steel-column-span-{version}"),
        );
        std::fs::remove_file(path).unwrap();
        let expected_analysis = &app
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .combo_response(0)
            .unwrap()
            .member_forces;
        assert_eq!(
            &restored
                .core
                .scoped
                .results
                .as_ref()
                .unwrap()
                .combo_response(0)
                .unwrap()
                .member_forces,
            expected_analysis
        );
        if version != DESIGN_CONTRACT_VERSION {
            assert!(restored.current_design_results().is_none());
            restored.run_design_check();
            assert!(
                restored.core.scoped.last_error.is_none(),
                "{:?}",
                restored.core.scoped.last_error
            );
        }
        assert_designated_results(&restored);
        let bundle = restored.core.scoped.results.as_ref().unwrap();
        assert_eq!(
            &bundle.combo_response(0).unwrap().member_forces,
            expected_analysis
        );
        assert_eq!(
            bundle.design_contract_version,
            Some(DESIGN_CONTRACT_VERSION)
        );
    }
}
