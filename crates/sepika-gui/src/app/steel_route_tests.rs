use crate::app::App;
use sepika_core::ids::{ElemId, LoadCaseId, MaterialId, NodeId, SectionId};
use sepika_core::model::{ElementKind, Model};
use sepika_core::model::{EndCondition, FrameSectionUse, LoadCase, LoadCaseKind, LoadCombination};
use sepika_core::section_shape::SectionShape;
use sepika_design_jp::steel_route_two::{SeismicScope, ORDINARY_NOTE};
use sepika_design_jp::CheckOutcome;

include!("../../../sepika-app/tests/support/steel_route_two_fixtures.rs");

#[test]
fn steel_route_two_scope_is_visible_in_seismic_design_and_csv() {
    let mut model = portal_with_brace();
    model.combinations.push(LoadCombination {
        id: sepika_core::ids::LoadCombinationId(0),
        display_only: false,
        name: "G+P+地震X".into(),
        terms: vec![
            (LoadCaseId(0), 1.0),
            (LoadCaseId(2), 1.0),
            (LoadCaseId(1), 1.0),
        ],
    });
    let mut app = App::default();
    assert!(app.load_model(model));
    app.run_combination(0);
    let results = app.current_design_results().unwrap();
    let brace = results
        .member_checks
        .iter()
        .find(|check| check.elem == ElemId(3))
        .unwrap();
    assert!(brace.positions.iter().any(|row| {
        matches!(&row.outcome, CheckOutcome::Checked(result) if result.ratio() > 0.0)
            && row.seismic_scope == Some(SeismicScope::Ordinary)
    }));
    assert!(crate::summary::build_report_csv(&app).contains(ORDINARY_NOTE));
    assert_visible_route_two_scope(&mut app, true);

    app.run_linear_static(LoadCaseId(0));
    assert!(app.current_design_results().is_some());
    assert!(!crate::summary::build_report_csv(&app).contains(ORDINARY_NOTE));
    assert_visible_route_two_scope(&mut app, false);
}

fn assert_visible_route_two_scope(app: &mut App, expected: bool) {
    app.select_member(ElemId(3));
    let input = egui::RawInput {
        screen_rect: Some(egui::Rect::from_min_size(
            egui::Pos2::ZERO,
            egui::vec2(1600.0, 1600.0),
        )),
        ..Default::default()
    };
    let design = egui::Context::default().run_ui(input.clone(), |ui| {
        crate::design_view::design_table(ui, app)
    });
    let inspector = egui::Context::default().run_ui(input, |ui| app.inspector_panel(ui));
    for output in [design, inspector] {
        assert_eq!(
            output.shapes.iter().any(|shape| {
                crate::app::shear_area_acceptance_tests::design_table_contains(
                    &shape.shape,
                    ORDINARY_NOTE,
                )
            }),
            expected
        );
    }
}
