fn portal_app() -> App {
    let mut app = App::default();
    app.load_model(crate::app::tests::with_explicit_pushover_gravity(
        crate::app::tests::fiber_portal_frame(),
    ));
    app.session_mut().core.analysis_cfg.threads = 1;
    app.session_mut().core.analysis_cfg.ai_mode = AiMode::Approx;
    app.session_mut().core.analysis_cfg.push_steps = 10;
    app.session_mut().core.analysis_cfg.push_use_drift_angle = false;
    app.generate_stories_action();
    for dir in [SeismicDir::X, SeismicDir::Y] {
        app.run_seismic(dir);
        app.session_mut().core.analysis_cfg.push_dir = dir;
        app.run_pushover();
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
    }
    app
}

fn remove_slot(bundle: &mut ResultsBundle, key: &ResultInputKey) {
    match key {
        ResultInputKey::Static(key) => bundle.statics_mut().retain(|(k, _)| k != key),
        ResultInputKey::Pushover(SeismicDir::X) => bundle.pushover_x = None,
        ResultInputKey::Pushover(SeismicDir::Y) => bundle.pushover_y = None,
        _ => unreachable!(),
    }
}
