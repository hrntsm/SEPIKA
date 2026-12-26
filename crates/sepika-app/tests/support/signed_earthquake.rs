include!("steel_route_two_fixtures.rs");

fn route_two_input() -> App {
    use sepika_core::ids::StoryId;
    use sepika_core::model::NodalLoad;
    let mut model = portal_with_brace();
    model.stress_cfg.no_long_axial_brace = true;
    model.load_cases[1].name = "EX".into();
    model.load_cases[1].nodal = [NodeId(2), NodeId(3)]
        .into_iter()
        .map(|node| NodalLoad::seismic_ai(StoryId(1), node, [20_000.0, 0.0, 0.0, 0.0, 0.0, 0.0]))
        .collect();
    let name = "G+P-EX 検証";
    model.combinations.push(LoadCombination {
        id: sepika_core::ids::LoadCombinationId(0),
        display_only: false,
        name: name.into(),
        terms: vec![
            (LoadCaseId(0), 1.0),
            (LoadCaseId(2), 1.0),
            (LoadCaseId(1), -1.0),
        ],
    });
    let mut app = App::default();
    assert!(app.load_model(model));
    app
}
