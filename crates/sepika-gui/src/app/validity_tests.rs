use super::*;

pub(super) fn ready() -> App {
    let mut app = App::default();
    app.load_model(crate::app::tests::with_explicit_pushover_gravity(
        crate::app::tests::fiber_portal_frame(),
    ));
    app.session.core.analysis_cfg.threads = 1;
    app.session.core.analysis_cfg.push_steps = 3;
    app.generate_stories_action();
    app.run_seismic(SeismicDir::X);
    app.run_seismic(SeismicDir::Y);
    app.run_pushover();
    crate::app::tests::select_holding_points(&mut app);
    assert!(app.session.compute_unconfirmed_holding_capacity().is_ok());
    app
}

#[test]
fn 表示ステップと表示選択と表示専用通り芯の変更は利用を維持する() {
    let mut app = ready();
    let initial = app
        .session
        .compute_unconfirmed_holding_capacity()
        .unwrap()
        .0
        .stories[0]
        .qun;
    {
        app.ui.view.hinge_step = Some(1);
        app.ui.view.camera.yaw += 0.1;
    }
    app.ui.scoped.nav.focus_result = Some(StaticKey::Case(StaticCaseKey::User(LoadCaseId(0))));
    app.session
        .core
        .model
        .axes
        .push(sepika_core::model::AxisGroup {
            name: "表示".into(),
            kind: sepika_core::model::AxisGroupKind::Other,
            axes: Vec::new(),
        });
    app.session.core.scoped.staleness.mark_non_calc_edited();
    app.session.core.analysis_cfg.th_record_every = 17;
    app.session.core.analysis_cfg.seismic_dir = SeismicDir::Y;
    assert_eq!(
        app.session
            .compute_unconfirmed_holding_capacity()
            .unwrap()
            .0
            .stories[0]
            .qun,
        initial
    );
}
