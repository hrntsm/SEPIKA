use super::*;
use sepika_core::model::{FrameSectionUse, NodalLoad, PropertyBasis, Section};
use sepika_core::section_shape::SectionShape;
use sepika_design_jp::CheckOutcome;

#[path = "../../../sepika-design-jp/tests/fixtures/steel_h_column_combined_model.rs"]
pub(crate) mod h_column_input;

include!("../../tests/support/shear_area_acceptance_fixtures.rs");

#[test]
fn constructed_cantilever_matches_independent_bending_plus_shear_in_both_directions() {
    let cases = [
        (
            SectionShape::SteelH {
                height: 400.0,
                width: 200.0,
                web_thick: 8.0,
                flange_thick: 13.0,
                root_r: Some(0.0),
            },
            [229648682.66666666, 17349290.666666668],
            [3200.0, 5200.0],
        ),
        (
            SectionShape::SteelBox {
                height: 400.0,
                width: 300.0,
                thick: 12.0,
                horizontal_thick: 12.0,
                corner_r: Some(0.0),
            },
            [377380352.0, 241229952.0],
            [9024.0, 6624.0],
        ),
        (
            SectionShape::SteelBox {
                height: 300.0,
                width: 400.0,
                thick: 12.0,
                horizontal_thick: 12.0,
                corner_r: Some(0.0),
            },
            [241229952.0, 377380352.0],
            [6624.0, 9024.0],
        ),
    ];
    for (shape, inertia_mm4, area_mm2) in cases {
        for (global_direction, i_mm4, as_mm2) in [
            (2, inertia_mm4[0], area_mm2[0]),
            (1, inertia_mm4[1], area_mm2[1]),
        ] {
            let section = shape.to_section(SectionId(0), "独立片持ち".into());
            let mut load_n = [0.0; 6];
            load_n[global_direction] = 100_000.0;
            let app = cantilever(section, load_n);
            let delta_mm = app.current_static().unwrap().disp[1][global_direction];
            let expected_mm = 100_000.0 * 1000.0_f64.powi(3) / (3.0 * 205_000.0 * i_mm4)
                + 100_000.0 * 1000.0 / (79_000.0 * as_mm2);
            assert!(
                (delta_mm / expected_mm - 1.0).abs() < 1e-8,
                "{delta_mm} / {expected_mm}"
            );
            let forces = &app.current_static().unwrap().member_forces[0].1.at[0].1;
            let (active, inactive) = if global_direction == 2 {
                (1, 2)
            } else {
                (2, 1)
            };
            assert!((forces[active].abs() / 100_000.0 - 1.0).abs() < 1e-10);
            assert!(forces[inactive].abs() < 1e-8);
        }
    }
}

#[test]
fn constructed_cantilever_keeps_supplied_stiffness_area() {
    let mut section = SectionShape::SteelH {
        height: 400.0,
        width: 200.0,
        web_thick: 8.0,
        flange_thick: 13.0,
        root_r: Some(0.0),
    }
    .to_section(SectionId(0), "供給剛性".into());
    section.as_z = 1600.0;
    section.property_basis.as_z = PropertyBasis::Supplied;
    let app = cantilever(section, [0.0, 0.0, 100_000.0, 0.0, 0.0, 0.0]);
    let delta_mm = app.current_static().unwrap().disp[1][2];
    let expected_mm = 100_000.0 * 1000.0_f64.powi(3) / (3.0 * 205_000.0 * 229648682.66666666)
        + 100_000.0 * 1000.0 / (79_000.0 * 1600.0);
    assert!((delta_mm / expected_mm - 1.0).abs() < 1e-8);
    assert_eq!(app.core.model.sections[0].as_z, 1600.0);
}

fn assert_box_shear_incomplete(app: &App) {
    let checks = &app.current_design_results().unwrap().member_checks;
    assert!(!checks.is_empty());
    assert!(checks.iter().flat_map(|m| &m.positions).all(|p| {
        matches!(&p.outcome, CheckOutcome::Skipped { reason } if reason.contains("せん断力の断面形状・方向"))
    }));
    let csv = crate::summary::build_report_csv(app);
    assert!(csv.contains(",-,検定不能,"), "{csv}");
}

#[test]
fn rounded_box_shear_stays_incomplete_through_recheck_save_and_report() {
    let mut app = rounded_box_girder();
    assert_box_shear_incomplete(&app);
    let input = rmp_serde::to_vec_named(&app.core.model).unwrap();
    app.run_design_check();
    assert_box_shear_incomplete(&app);
    assert_eq!(rmp_serde::to_vec_named(&app.core.model).unwrap(), input);
    let path = std::env::temp_dir().join(format!("sepika-417-box-{}.ovika", std::process::id()));
    app.save_project_to(path.clone());
    assert!(app.core.scoped.last_error.is_none());
    let mut reopened = App::default();
    reopened.open_project_from(path.clone());
    assert!(reopened.core.scoped.last_error.is_none());
    assert_eq!(
        rmp_serde::to_vec_named(&reopened.core.model).unwrap(),
        input
    );
    assert_box_shear_incomplete(&reopened);
    reopened.run_design_check();
    assert_box_shear_incomplete(&reopened);
    assert_eq!(
        rmp_serde::to_vec_named(&reopened.core.model).unwrap(),
        input
    );
    std::fs::remove_file(path).unwrap();
}
