fn fixture() -> App {
    let mut app = App::default();
    app.load_model(with_explicit_pushover_gravity(crate::sample::portal_frame()));
    app.session_mut().core.analysis_cfg.threads = 1;
    app.session_mut().core.analysis_cfg.th_record_every = 3;
    app.generate_stories_action();
    app.session_mut().ensure_preparation();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    app
}

fn wave() -> GroundMotion {
    GroundMotion {
        dt: 0.02,
        accel_x: vec![0.0, 1000.0, -500.0, 100.0, 0.0, 0.0],
        accel_y: Some(vec![0.0, 0.0, 0.0, 0.0, 2000.0, -2000.0]),
        accel_theta: None,
    }
}
