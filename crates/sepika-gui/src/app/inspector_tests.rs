use super::*;

include!("../../../sepika-app/tests/support/summary_fixtures.rs");

#[test]
fn incomplete_checks_inspector_renders_unrated_reasons_and_known_ng() {
    for (ratios, expected) in [
        (vec![], "未評価:"),
        (vec![f64::NAN], "未評価:"),
        (vec![f64::INFINITY], "未評価:"),
        (vec![f64::NEG_INFINITY], "未評価:"),
        (vec![-0.5], "未評価:"),
        (vec![0.4, f64::NAN], "未評価:"),
        (vec![1.25, f64::NAN], "中央 検定比=1.250 NG（未評価あり）"),
        (vec![0.0], "中央 検定比=0.000"),
        (vec![0.5], "中央 検定比=0.500"),
        (vec![1.0], "中央 検定比=1.000"),
        (vec![1.25], "中央 検定比=1.250 超過"),
    ] {
        let mut app = incomplete_check_app(&ratios);
        app.select_member(sepika_core::ids::ElemId(0));
        let output = egui::Context::default().run_ui(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(2000.0, 10000.0),
                )),
                ..Default::default()
            },
            |ui| app.inspector_panel(ui),
        );
        let text = output
            .shapes
            .iter()
            .filter_map(|shape| match &shape.shape {
                egui::Shape::Text(text) => Some(text.galley.job.text.as_str()),
                _ => None,
            })
            .collect::<Vec<_>>()
            .join("\n");
        assert!(text.contains(expected), "{ratios:?}: {text}");
        if ratios.is_empty() || ratios.iter().any(|r| !r.is_finite() || *r < 0.0) {
            assert!(
                text.contains(crate::app::INVALID_CHECK_COMPONENTS),
                "{text}"
            );
            assert!(!text.contains("中央 検定比=0."), "{text}");
        } else {
            assert!(
                !text.contains(crate::app::INVALID_CHECK_COMPONENTS),
                "{text}"
            );
        }
    }
}
