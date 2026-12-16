fn lifecycle_app() -> App {
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.session_mut().core.model.load_cases[1].kind = sepika_core::model::LoadCaseKind::Other;
    for (name, id) in [("依存", LoadCaseId(0)), ("保持", LoadCaseId(1))] {
        app.session_mut()
            .core
            .model
            .combinations
            .push(sepika_core::model::LoadCombination {
                id: sepika_core::ids::LoadCombinationId(id.0),
                display_only: false,
                name: name.into(),
                terms: vec![(id, 1.0)],
            });
    }
    app.run_static_all();
    assert!(app.core.scoped.last_error.is_none());
    let bundle = app.session_mut().core.scoped.results.as_mut().unwrap();
    let unrelated = bundle.statics[0].1.clone();
    bundle
        .statics_mut()
        .push((StaticCaseKey::User(LoadCaseId(99)), unrelated));
    bundle.combos.push(("対象外".into(), StoredCombination::new(sepika_core::ids::LoadCombinationId(99),vec![(StaticCaseKey::User(LoadCaseId(99)),1.0)])));
    app
}
