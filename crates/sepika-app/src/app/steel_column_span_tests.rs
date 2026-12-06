use super::shear_area_acceptance_tests::h_column_input as combined_column;
use super::*;
use sepika_core::ids::LoadCaseId;
use sepika_core::model::{
    GirderTorsionMode, LoadCase, LoadCaseKind, LoadCombination, MemberLoad, MemberLoadKind,
    NodalLoad, LL_FRAME_CASE_NAME,
};
use sepika_core::result_contract::{ANALYSIS_CONTRACT_VERSION, DESIGN_CONTRACT_VERSION};
use sepika_design_jp::{CheckKind, CheckOutcome};

#[path = "../../../sepika-design-jp/tests/fixtures/steel_column_span_model.rs"]
mod input;
#[path = "../../../sepika-design-jp/tests/fixtures/steel_column_lateral_buckling_model.rs"]
#[allow(dead_code)]
pub(crate) mod support_column;

#[test]
fn named_h_column_without_plate_geometry_is_unverified_in_results() {
    let mut model = combined_column::cantilever(-20_000.0, 10_000_000.0, 0.0);
    let section = &mut model.sections[0];
    section.thickness = Some(13.0);
    section.shape = None;
    section.property_basis = Default::default();

    let mut app = App::default();
    assert!(app.load_model(model));
    app.run_linear_static(input::CASE);
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );

    const REASON: &str = "局部座屈の幅厚比条件は未確認";
    let result = &app.current_design_results().unwrap().member_checks[0];
    assert!(
        result.positions.iter().any(|position| {
            matches!(&position.outcome, CheckOutcome::Skipped { reason }
            if reason.contains(REASON) && reason.contains("強軸曲げ・横座屈は未算定"))
        }),
        "{result:?}"
    );
    assert!(
        result.positions.iter().all(|position| {
            !matches!(&position.outcome, CheckOutcome::Checked(check) if check.ok())
        }),
        "{result:?}"
    );

    let csv = crate::summary::build_report_csv(&app);
    assert!(csv
        .lines()
        .any(|row| row.contains("検定不能") && row.contains(REASON)));
    #[cfg(feature = "gui")]
    {
        let rendered = egui::Context::default().run_ui(Default::default(), |ui| {
            crate::design_view::design_table(ui, &mut app)
        });
        assert!(rendered.shapes.iter().any(|shape| {
            super::shear_area_acceptance_tests::design_table_contains(&shape.shape, REASON)
        }));
    }
}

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

#[test]
fn circular_tube_diameter_failure_is_reported_with_the_gross_section_scope() {
    use sepika_core::section_shape::SectionShape;

    let mut model = combined_column::cantilever(0.0, 0.0, 0.0);
    let old_section = &model.sections[0];
    let mut section = SectionShape::SteelPipe {
        outer_dia: 500.0,
        thick: 2.0,
    }
    .to_section(old_section.id, "円形鋼管 D500×2".into());
    section.frame_use = old_section.frame_use;
    section.material = old_section.material;
    model.sections[0] = section;

    let mut app = App::default();
    assert!(app.load_model(model));
    app.run_linear_static(input::CASE);
    let results = app.current_design_results().unwrap();
    let diameter = results.member_checks[0]
        .positions
        .iter()
        .find_map(|position| match &position.outcome {
            CheckOutcome::Checked(check) if check.basis.contains("9.6") => Some(check),
            _ => None,
        })
        .unwrap();
    assert!(!diameter.ok());
    assert_eq!(diameter.components[0].kind, CheckKind::Provision);

    const SCOPE: &str = "ボルト孔のある断面は別途照査";
    let csv = crate::summary::build_report_csv(&app);
    assert!(
        csv.lines().any(|row| {
            row.contains("NG") && row.contains("D/t=250.0000") && row.contains(SCOPE)
        }),
        "{csv}"
    );
    #[cfg(feature = "gui")]
    {
        let rendered = egui::Context::default().run_ui(Default::default(), |ui| {
            crate::design_view::design_table(ui, &mut app)
        });
        for needle in ["径厚比", "2.5139", "NG"] {
            assert!(
                rendered.shapes.iter().any(|shape| {
                    super::shear_area_acceptance_tests::design_table_contains(&shape.shape, needle)
                }),
                "{needle}"
            );
        }
    }
}

#[test]
fn steel_column_span_assumed_factor_is_reported_on_the_numeric_result() {
    let mut model = input::column(100_000.0, 0.0);
    model.load_cases[0].member.push(MemberLoad::manual(
        model.elements[0].id,
        [1.0, 0.0, 0.0],
        MemberLoadKind::Distributed {
            a: 0.0,
            b: 3000.0,
            w1: -40.0,
            w2: -115.0,
        },
    ));
    let mut app = App::default();
    assert!(app.load_model(model));
    app.run_linear_static(input::CASE);
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );

    const NOTE: &str = "C=1.0（仮定）";
    let (restored, path) = super::result_contract_tests::restore(
        &app,
        Some(ANALYSIS_CONTRACT_VERSION),
        Some(DESIGN_CONTRACT_VERSION),
        "steel-column-span-assumed-c",
    );
    std::fs::remove_file(path).unwrap();
    let results = restored.current_design_results().unwrap();
    let first = &results.member_checks[0].positions[0].outcome;
    let CheckOutcome::Checked(first) = first else {
        panic!("{first:?}")
    };
    assert!(first.basis.contains(NOTE));
    assert!(first.detail.contains("Cを算定できないため"));

    let csv = crate::summary::build_report_csv(&restored);
    let rows = csv.split_once("[部材検定]\n").unwrap().1;
    assert!(
        rows.lines()
            .skip(1)
            .take_while(|line| !line.is_empty())
            .any(|line| { line.contains(NOTE) && !line.contains("検定不能") }),
        "{csv}"
    );

    #[cfg(feature = "gui")]
    {
        let mut restored = restored;
        let rendered = egui::Context::default().run_ui(Default::default(), |ui| {
            crate::design_view::design_table(ui, &mut restored)
        });
        assert!(rendered.shapes.iter().any(|shape| {
            super::shear_area_acceptance_tests::design_table_contains(&shape.shape, NOTE)
        }));
    }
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
        let expected_analysis = &app.core.scoped.results.as_ref().unwrap().member_forces;
        assert_eq!(
            &restored.core.scoped.results.as_ref().unwrap().member_forces,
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
        assert_eq!(&bundle.member_forces, expected_analysis);
        assert_eq!(
            bundle.design_contract_version,
            Some(DESIGN_CONTRACT_VERSION)
        );
    }
}

#[test]
fn pure_torsion_remains_in_saved_analysis_but_not_in_member_check_results() {
    let mut model = combined_column::cantilever(0.0, 0.0, 0.0);
    model.girder_torsion = GirderTorsionMode::Keep;
    model.load_cases[0].nodal = vec![NodalLoad::manual(
        NodeId(1),
        [0.0, 0.0, 0.0, 0.0, 0.0, 100e6],
    )];
    let mut app = App::default();
    assert!(app.load_model(model));
    app.run_linear_static(LoadCaseId(0));
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let original = app.current_design_results().unwrap();
    let forces = &original.member_forces;
    assert_eq!(forces.len(), 1);
    assert_eq!(forces[0].1.at.len(), 3);
    for (_, section) in &forces[0].1.at {
        assert!((section[3].abs() - 100e6).abs() < 1e-6, "{section:?}");
    }

    const SCOPE: &str = "材軸ねじりとそれを含む組合せは検定対象外";
    let (mut reopened, path) = super::result_contract_tests::restore(
        &app,
        Some(ANALYSIS_CONTRACT_VERSION),
        Some(DESIGN_CONTRACT_VERSION - 1),
        "steel-column-torsion",
    );
    std::fs::remove_file(path).unwrap();
    assert!(reopened.current_design_results().is_none());
    reopened.run_design_check();
    let results = reopened.current_design_results().unwrap();
    assert_eq!(&results.member_forces, forces);
    let [checks] = results.member_checks.as_slice() else {
        panic!("{:?}", results.member_checks);
    };
    assert_eq!(checks.positions.len(), 3);
    for position in &checks.positions {
        assert!(
            matches!(&position.outcome, CheckOutcome::Skipped { reason }
            if reason.contains("Mx") && reason.contains(SCOPE)),
            "{position:?}"
        );
    }

    let csv = crate::summary::build_report_csv(&reopened);
    let rows: Vec<_> = csv
        .split_once("[部材検定]\n")
        .unwrap()
        .1
        .lines()
        .skip(1)
        .take_while(|line| !line.is_empty())
        .collect();
    assert_eq!(rows.len(), 3, "{rows:?}");
    assert!(
        rows.iter()
            .all(|row| row.contains(",-,検定不能,") && row.ends_with(SCOPE)),
        "{rows:?}"
    );

    #[cfg(feature = "gui")]
    {
        let rendered = egui::Context::default().run_ui(Default::default(), |ui| {
            crate::design_view::design_table(ui, &mut reopened)
        });
        assert!(rendered.shapes.iter().any(|shape| {
            super::shear_area_acceptance_tests::design_table_contains(&shape.shape, SCOPE)
        }));
    }
}
