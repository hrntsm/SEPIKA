use sepika_app::app::App;
use sepika_core::ids::ElemId;

#[path = "support/holding_clear_span.rs"]
mod holding_clear_span;
use holding_clear_span::rc_rank_portal;
#[path = "../../sepika-solver/tests/support/rc_wall_side_column_model.rs"]
mod rc_fixture;
#[path = "../../sepika-core/tests/support/rc_rebar_model.rs"]
mod rc_rebar_model;

#[test]
fn nonpositive_rc_clear_span_stops_preparation() {
    for (circular, height_mm) in [(false, 600.0), (true, 400.0)] {
        let mut app = holding_clear_span::rc_rank_portal_input(
            rc_fixture::expanded_model(),
            circular,
            height_mm,
            |_| {},
        );
        app.run_preparation();
        let error = app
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

        for auto in [true, false] {
            app.core.design_rank_auto = auto;
            app.run_pushover();
            let reason = app
                .core
                .scoped
                .last_error
                .as_deref()
                .expect("増分解析を開始できない");
            assert!(reason.contains("正の内法長さが成立しません"), "{reason}");
            assert!(app.core.scoped.results.is_none());
            assert!(app.compute_holding_capacity().is_err());
            assert!(app.core.scoped.holding_capacity_source.is_none());
        }
    }
}

#[test]
fn eccentricity_requires_matching_parallel_cuts_and_keeps_holding_capacity_adoption_separate() {
    use sepika_app::summary::{build_report_csv, seismic_story_metrics};
    use sepika_solver::statics::analysis::SeismicDir;

    let mut app = rc_rank_portal(rc_fixture::expanded_model(), false, 3000.0);
    let metric = seismic_story_metrics(&app).remove(0);
    assert!(metric.re.as_ref().copied().unwrap().is_finite());
    assert!(metric.fes().unwrap().is_finite());
    app.core.design_rank_auto = false;
    let holding_reason = app.compute_holding_capacity().err().unwrap();
    assert!(
        holding_reason.contains("全体・部分・局部崩壊形は採用保留"),
        "{holding_reason}"
    );

    let (_, y) = app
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
    let holding_reason = app.compute_holding_capacity().err().unwrap();
    assert!(holding_reason.contains(&reason), "{holding_reason}");
}
