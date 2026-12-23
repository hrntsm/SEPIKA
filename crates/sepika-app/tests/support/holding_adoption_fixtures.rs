fn ready() -> App {
    let mut app = App::default();
    app.load_model(crate::app::tests::with_explicit_pushover_gravity(
        crate::app::tests::fiber_portal_frame(),
    ));
    app.session_mut().core.analysis_cfg.threads = 1;
    app.session_mut().core.analysis_cfg.push_steps = 3;
    app.generate_stories_action();
    app.run_seismic(SeismicDir::X);
    app.run_seismic(SeismicDir::Y);
    app.run_pushover();
    crate::app::tests::select_holding_points(&mut app);
    app.session_mut()
        .compute_unconfirmed_holding_capacity()
        .expect("既存数値候補は評価可能");
    app
}
