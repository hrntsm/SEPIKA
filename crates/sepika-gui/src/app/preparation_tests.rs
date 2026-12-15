use super::*;
use sepika_job::settings::AnalysisSettings;

#[test]
fn failed_common_preparation_reports_its_reason_instead_of_a_method() {
    let mut app = App::default();
    assert!(app.load_model(crate::sample::portal_frame()));
    app.run_preparation();
    assert!(app.prepared_frame_analysis().is_ok());
    app.session.core.model.elements[0].nodes[1] = app.session.core.model.elements[0].nodes[0];
    app.session.core.scoped.staleness.mark_edited();
    app.run_preparation();
    assert_eq!(
        app.prepared_frame_analysis().err(),
        app.session.core.scoped.last_error.as_deref()
    );
    let reason = app.prepared_frame_analysis().err().unwrap().to_owned();
    for analysis in [
        crate::viewer::ModelingAnalysis::Static,
        crate::viewer::ModelingAnalysis::Incremental,
        crate::viewer::ModelingAnalysis::TimeHistory,
    ] {
        app.ui.scoped.modeling_analysis = analysis;
        assert_eq!(app.prepared_frame_analysis().err(), Some(reason.as_str()));
        assert!(app.session.core.scoped.preparation.is_none());
        assert!(app.session.core.scoped.results.is_none());
    }
    app.session.core.scoped.staleness.mark_edited();
    let retry = Some("現在の入力で準備計算を実行してください。");
    assert_eq!(app.prepared_frame_analysis().err(), retry);
    app.run_preparation();
    assert_eq!(app.prepared_frame_analysis().err(), Some(reason.as_str()));
    assert!(app.commit_analysis_settings(AnalysisSettings {
        mass_method: sepika_core::model::MassMethod::LumpedOnly,
        ..app.core.analysis_cfg
    }));
    assert_eq!(app.prepared_frame_analysis().err(), retry);
}
