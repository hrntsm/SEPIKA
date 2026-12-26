use sepika_app::app::App;
use sepika_core::ids::ElemId;

#[path = "../../sepika-app/tests/support/holding_clear_span.rs"]
mod holding_clear_span;
use holding_clear_span::rc_rank_portal;
#[path = "../../sepika-solver/tests/support/rc_wall_side_column_model.rs"]
mod rc_fixture;

#[test]
fn nonpositive_rc_clear_span_stops_preparation_and_shows_the_reason_in_the_member_table() {
    for (circular, height_mm) in [(false, 600.0), (true, 400.0)] {
        let mut app = sepika_gui::app::App {
            session: holding_clear_span::rc_rank_portal_input(
                rc_fixture::expanded_model(),
                circular,
                height_mm,
                |_| {},
            ),
            ..Default::default()
        };
        app.run_preparation();
        let error = app
            .session
            .prepared_frame_analysis()
            .err()
            .expect("内法高さが正でない柱は準備計算で停止")
            .to_owned();
        for expected in [
            "RC柱の内法高さを確認できません",
            "部材 ID 0",
            &format!("材軸長 {height_mm} mm"),
            "正の内法長さが成立しません",
        ] {
            assert!(error.contains(expected), "{error}");
        }

        {
            let output = egui::Context::default().run_ui(
                egui::RawInput {
                    screen_rect: Some(egui::Rect::from_min_size(
                        egui::Pos2::ZERO,
                        egui::vec2(4000.0, 10000.0),
                    )),
                    ..Default::default()
                },
                |ui| sepika_gui::tables::members::members_table(ui, &mut app),
            );
            let visible = output.shapes.iter().any(
                |shape| matches!(&shape.shape, egui::Shape::Text(t) if t.galley.text() == error),
            );
            assert!(visible, "{error}");
        }

        for auto in [true, false] {
            app.session.core.design_rank_auto = auto;
            app.session.run_pushover();
            let reason = app
                .session
                .core
                .scoped
                .last_error
                .as_deref()
                .expect("増分解析を開始できない");
            assert!(reason.contains("正の内法長さが成立しません"), "{reason}");
            assert!(app.session.core.scoped.results.is_none());
            assert!(app.session.compute_holding_capacity().is_err());
            assert!(app.session.core.scoped.holding_capacity_source.is_none());
        }
    }
}

#[test]
fn eccentricity_requires_matching_parallel_cuts_and_keeps_holding_capacity_adoption_separate() {
    use sepika_app::summary::{build_report_csv, seismic_story_metrics};
    use sepika_solver::statics::analysis::SeismicDir;

    let mut app = sepika_gui::app::App {
        session: rc_rank_portal(rc_fixture::expanded_model(), false, 3000.0),
        ..Default::default()
    };
    let metric = seismic_story_metrics(&app).remove(0);
    assert!(metric.re.as_ref().copied().unwrap().is_finite());
    assert!(metric.fes().unwrap().is_finite());
    app.session.core.design_rank_auto = false;
    let holding_reason = app.session.compute_holding_capacity().err().unwrap();
    assert!(
        holding_reason.contains("全体・部分・局部崩壊形は採用保留"),
        "{holding_reason}"
    );

    let (_, y) = app
        .session
        .core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .statics_mut()
        .iter_mut()
        .find(|(key, _)| *key == sepika_app::app::StaticCaseKey::Seismic(SeismicDir::Y))
        .unwrap();
    let parallel = y.parallel_seismic.as_mut().unwrap().as_mut().unwrap();
    let forces = parallel.story_element_forces[0].1.as_mut().unwrap();
    forces.retain(|(id, _)| *id != ElemId(0));
    let metric = seismic_story_metrics(&app).remove(0);
    let reason = metric.re.clone().unwrap_err();
    assert!(
        reason.contains("部材0") && reason.contains("層切断面"),
        "{reason}"
    );
    assert_eq!(metric.fes().unwrap_err(), reason);
    assert!(metric.drift.unwrap().is_some());
    assert!(build_report_csv(&app).contains(&reason));
    let holding_reason = app.session.compute_holding_capacity().err().unwrap();
    assert!(holding_reason.contains(&reason), "{holding_reason}");
}
