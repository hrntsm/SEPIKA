fn ready() -> App {
    let mut app = App::default();
    app.load_model(crate::app::tests::with_explicit_pushover_gravity(
        crate::app::tests::fiber_portal_frame(),
    ));
    app.session_mut().core.analysis_cfg.threads = 1;
    app.session_mut().core.analysis_cfg.push_steps = 3;
    app.session_mut().core.analysis_cfg.push_use_max_disp = true;
    app.session_mut().core.analysis_cfg.push_max_disp = 1.0;
    app.session_mut().core.analysis_cfg.push_use_drift_angle = false;
    app.generate_stories_action();
    app.run_seismic(SeismicDir::X);
    app.run_seismic(SeismicDir::Y);
    app.run_pushover();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    app
}
