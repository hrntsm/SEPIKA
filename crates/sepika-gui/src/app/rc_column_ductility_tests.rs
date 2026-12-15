use super::*;
use sepika_core::model::{LoadCaseKind, LoadCombination};

include!("../../../sepika-app/tests/support/rc_column_ductility_fixtures.rs");

#[test]
fn normal_design_table_surfaces_the_reference_excess_and_missing_comparison() {
    let mut app = short_column_app();
    different_governing_positions(&mut app);
    let ctx = egui::Context::default();
    let output = ctx.run_ui(egui::RawInput::default(), |ui| {
        crate::design_view::design_table(ui, &mut app)
    });
    let labels: Vec<_> = output
        .shapes
        .iter()
        .filter_map(|shape| match &shape.shape {
            egui::Shape::Text(text) => Some(text.galley.text()),
            _ => None,
        })
        .collect();
    assert!(
        labels
            .iter()
            .any(|label| label.contains("標準値の数値超過 1 本")),
        "{labels:?}"
    );
    let result = &app
        .current_design_results()
        .unwrap()
        .rc_column_ductility_advisories[0];
    let text = crate::design_view::rc_column_ductility_summary(result);
    assert!(
        text.contains("適用判別不能") && text.contains("標準値との参考比較"),
        "{text}"
    );
    assert!(
        text.contains("12.500 N/mm²（位置 1.000000）") && text.contains("標準値超過"),
        "{text}"
    );
    assert!(text.contains("比較できない位置 1 箇所"), "{text}");
    assert!(!text.contains("OK") && !text.contains("NG"), "{text}");
}
