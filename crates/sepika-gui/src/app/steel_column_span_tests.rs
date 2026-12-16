use super::shear_area_acceptance_tests::h_column_input as combined_column;
use super::*;
use sepika_core::ids::LoadCaseId;
use sepika_core::model::{GirderTorsionMode, MemberLoad, MemberLoadKind, NodalLoad};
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
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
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
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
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
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    let original = app.current_design_results().unwrap();
    let forces = &original.statics[0].1.member_forces;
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
    assert_eq!(&results.statics[0].1.member_forces, forces);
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

    {
        let rendered = egui::Context::default().run_ui(Default::default(), |ui| {
            crate::design_view::design_table(ui, &mut reopened)
        });
        assert!(rendered.shapes.iter().any(|shape| {
            super::shear_area_acceptance_tests::design_table_contains(&shape.shape, SCOPE)
        }));
    }
}
