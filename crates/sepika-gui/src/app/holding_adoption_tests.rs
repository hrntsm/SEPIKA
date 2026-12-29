use super::*;
use sepika_solver::statics::analysis::SeismicDir;

include!("../../../sepika-app/tests/support/holding_adoption_fixtures.rs");

#[test]
fn public_entry_and_csv_report_all_missing_adoption_conditions_for_both_rank_modes() {
    let mut app = ready();
    for auto in [false, true] {
        app.session.core.design_rank_auto = auto;
        app.session
            .compute_unconfirmed_holding_capacity()
            .expect("既存数値候補は評価可能");
        assert!(app.session.core.scoped.holding_capacity_source.is_some());
        let reason = app
            .session
            .compute_holding_capacity()
            .err()
            .expect("採用条件不足");
        let csv = crate::summary::build_report_csv(&app);
        let gui = {
            let ctx = egui::Context::default();
            let output = ctx.run_ui(
                egui::RawInput {
                    screen_rect: Some(egui::Rect::from_min_size(
                        egui::Pos2::ZERO,
                        egui::vec2(4000.0, 10000.0),
                    )),
                    ..Default::default()
                },
                |ui| crate::design_view::design_table(ui, &mut app),
            );
            output
                .shapes
                .iter()
                .filter_map(|s| match &s.shape {
                    egui::Shape::Text(t) => Some(t.galley.job.text.as_str()),
                    _ => None,
                })
                .collect::<Vec<_>>()
                .join("\n")
        };
        for output in [&reason, &csv, &gui] {
            assert!(!output.contains("Ai/Qun外力分布"), "{output}");
            assert!(!output.contains("Qun分布への変更"), "{output}");
        }
        for condition in [
            "全体・部分・局部崩壊形",
            "非崩壊階の別途Ds応力",
            "壁せん断破壊時のβu",
            "Ds/Quの脆性部材除外整合",
            "局部崩壊時の鉛直支持",
            "未崩壊の確認済耐力Qu",
            "連層壁脚拘束のDs/Qu対応",
            "直交梁押さえ効果",
            "ピロティ設計方針・単独柱変動軸力",
            "ピロティの性能確認",
        ] {
            let expected = format!("{condition}は採用保留。");
            assert!(reason.contains(&expected), "{reason}");
            assert!(csv.contains(&expected), "{csv}");
            assert!(gui.contains(&expected), "{gui}");
        }
        assert!(!reason.contains("柱脚の有無・形式"));
        for expected in ["Ds判定保留", "接合部 節点 ID"] {
            assert!(reason.contains(expected), "{reason}");
            assert!(csv.contains(expected), "{csv}");
            assert!(gui.contains(expected), "{gui}");
        }
        assert!(app.session.core.scoped.holding_capacity_source.is_none());
        assert!(app.session.core.scoped.ds_wall_details.is_empty());
    }
}
