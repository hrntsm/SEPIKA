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
            [3017.1, 4363.2],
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
            [8296.1, 5442.1],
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
            [5442.1, 8296.1],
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
                (delta_mm / expected_mm - 1.0).abs() < 0.0002,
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

#[test]
fn steel_shear_area_edits_track_result_validity_and_current_warnings_after_reopen() {
    use sepika_edit::{ResetSectionShearArea, SectionField, SetSectionField};
    let warnings = |app: &App| {
        let input = &app.diagnostic_report()[0];
        let mut rows = input
            .rows
            .iter()
            .filter(|row| row.diagnostic.code == "D06067");
        let Some(row) = rows.next() else {
            return (false, false);
        };
        assert!(rows.next().is_none());
        let message = &row.diagnostic.message;
        (message.contains("Qy"), message.contains("Qz"))
    };
    let mut app = rounded_box_girder();
    let id = SectionId(0);
    assert_eq!(warnings(&app), (true, true));
    assert!(app.apply_model_edit(Box::new(SetSectionField {
        id,
        field: SectionField::AsZ,
        value: 4512.0
    })));
    assert!(app.require_selected_static_input().is_err());
    assert!(app.current_design_results().is_none());
    assert_eq!(warnings(&app), (false, true));
    app.run_linear_static(LoadCaseId(0));
    assert!(app.require_selected_static_input().is_ok());
    let path = super::tests::test_tmp().join("steel-shear-area.ovika");
    app.save_project_to(path.clone());
    assert!(app.core.scoped.last_error.is_none());
    let mut reopened = App::default();
    reopened.open_project_from(path.clone());
    std::fs::remove_file(path).unwrap();
    assert!(reopened.require_selected_static_input().is_ok());
    let section = &reopened.core.model.sections[0];
    assert_eq!((section.as_y, section.as_z), (6624.0, 4512.0));
    assert_eq!(section.property_basis.as_y, PropertyBasis::Shape);
    assert_eq!(section.property_basis.as_z, PropertyBasis::Supplied);
    assert_eq!(warnings(&reopened), (false, true));
    assert!(reopened.apply_model_edit(Box::new(SetSectionField {
        id,
        field: SectionField::AsY,
        value: 6624.0
    })));
    assert!(reopened.require_selected_static_input().is_err());
    assert_eq!(warnings(&reopened), (false, false));
    reopened.undo_action();
    assert!(reopened.require_selected_static_input().is_ok());
    assert_eq!(warnings(&reopened), (false, true));
    assert!(reopened.apply_model_edit(Box::new(ResetSectionShearArea {
        id,
        field: SectionField::AsZ
    })));
    assert!(reopened.require_selected_static_input().is_err());
    assert_eq!(reopened.core.model.sections[0].as_z, 9024.0);
    assert_eq!(warnings(&reopened), (true, true));
}

fn assert_box_shear_checked(app: &App) {
    let checks = &app.current_design_results().unwrap().member_checks;
    assert!(!checks.is_empty());
    assert!(checks.iter().flat_map(|m|&m.positions).all(|p|matches!(&p.outcome,CheckOutcome::Checked(r) if r.components.iter().any(|c| c.detail.contains("直線部2面")))),"{checks:?}");
    let csv = crate::summary::build_report_csv(app);
    assert!(!csv.contains(",-,検定不能,"), "{csv}");
}

#[test]
fn rounded_box_shear_stays_checked_through_recheck_save_and_report() {
    let mut app = rounded_box_girder();
    assert_box_shear_checked(&app);
    let input = rmp_serde::to_vec_named(&app.core.model).unwrap();
    app.run_design_check();
    assert_box_shear_checked(&app);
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
    assert_box_shear_checked(&reopened);
    reopened.run_design_check();
    assert_box_shear_checked(&reopened);
    assert_eq!(
        rmp_serde::to_vec_named(&reopened.core.model).unwrap(),
        input
    );
    std::fs::remove_file(path).unwrap();
}
