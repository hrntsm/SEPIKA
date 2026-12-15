fn crack_ready() -> App {
    let mut app = App::default();
    app.load_model(crack_fixture::input_model(
        super::rc_wall_side_column_tests::fixture::input_model(),
    ));
    app.run_preparation();
    app.run_linear_static(LoadCaseId(0));
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    app
}
