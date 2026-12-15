fn ownership_wave(value: f64, dt: f64) -> sepika_solver::dynamic::timehistory::GroundMotion {
    sepika_solver::dynamic::timehistory::GroundMotion {
        dt,
        accel_x: vec![0.0, value, -value],
        accel_y: None,
        accel_theta: None,
    }
}

fn ownership_portal() -> App {
    let mut app = App::default();
    app.load_model(crate::app::tests::with_explicit_pushover_gravity(
        crate::sample::portal_frame(),
    ));
    app.session_mut().core.analysis_cfg.threads = 1;
    app.session_mut().core.analysis_cfg.th_duration = 0.06;
    app.session_mut().core.analysis_cfg.th_dt = 0.02;
    app.session_mut().core.analysis_cfg.lumped_th_duration = 0.06;
    app.session_mut().core.analysis_cfg.lumped_th_dt = 0.02;
    app.generate_stories_action();
    app
}
