fn short_column_app() -> App {
    let mut model = super::rc_column_boundary_tests::input::column_model(false, 700_000.0);
    let mut wind = model.load_cases[0].clone();
    wind.id = LoadCaseId(1);
    wind.name = "風".into();
    wind.kind = LoadCaseKind::Wind;
    wind.nodal[0].values = [500.0, 0.0, 0.0, 0.0, 0.0, 0.0];
    let mut live = wind.clone();
    live.id = LoadCaseId(2);
    live.name = "架構用積載".into();
    live.kind = LoadCaseKind::Live;
    live.nodal.clear();
    model.load_cases.extend([wind, live]);
    model.combinations.push(LoadCombination {
        id: sepika_core::ids::LoadCombinationId(0),
        display_only: false,
        name: "G+P+W".into(),
        terms: vec![
            (LoadCaseId(0), 1.0),
            (LoadCaseId(2), 1.0),
            (LoadCaseId(1), 1.0),
        ],
    });
    let mut app = App::default();
    assert!(app.load_model(model));
    app.run_combination(0);
    assert_eq!(
        app.selected_design_load_state().unwrap().duration,
        sepika_design_jp::design_load::LoadDuration::Short
    );
    assert!(
        app.current_design_results().is_some(),
        "{:?}",
        app.core.scoped.last_error
    );
    app
}

fn different_governing_positions(app: &mut App) {
    let bundle = app.session_mut().core.scoped.results.as_mut().unwrap();
    for (key, case) in bundle.statics_mut() {
        let forces = &mut case.member_forces;
        for (xi, station) in &mut forces[0].1.at {
            *station = if *key != StaticCaseKey::User(LoadCaseId(0)) {
                [0.0; 6]
            } else if *xi == 0.0 {
                [-500_000.0, 0.0, 0.0, 0.0, 0.0, 600_000_000.0]
            } else if *xi == 1.0 {
                [-3_000_000.0, 0.0, 0.0, 0.0, 0.0, 0.0]
            } else {
                [f64::NAN, 0.0, 0.0, 0.0, 0.0, 0.0]
            };
        }
    }
    app.run_design_check();
    assert!(
        app.current_design_results().is_some(),
        "{:?}",
        app.core.scoped.last_error
    );
}
