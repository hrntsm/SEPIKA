fn calculated() -> App {
    let mut app = App::default();
    let mut model = fixture::steel_post_model();
    let dead = model.post_design_inputs[0].lateral_loads[0].case;
    model.combinations[0].terms = vec![(dead, f64::MAX), (dead, 1.0), (dead, -f64::MAX)];
    app.load_model(model);
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    app.run_design_check();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let post = app
        .current_design_results()
        .expect("直接間柱検定")
        .beam_checks[0]
        .2
        .post
        .as_ref()
        .unwrap();
    assert!(post.complete(),"{post:?}");
    assert!(post.combinations[0].reasons.is_empty());
    app
}

fn calculate_post_with_deflection_ratio_overflow(app: &mut App) {
    let model = &mut app.session_mut().core.model;
    model.combinations[0].name = "たわみ限界超過の組合せ".into();
    model.materials[0].young = 205_000.0;
    let input = &mut model.post_design_inputs[0];
    input.lateral_support = BeamSupport::Pinned;
    input.deflection_limit_denom = Some(f64::MAX);
    input.lateral_loads[0].direction = [1.0, 0.0];
    input.lateral_loads[0].load = sepika_core::model::MemberLoadKind::Distributed {
        a: 0.0,
        b: 3000.0,
        w1: 2e5,
        w2: 2e5,
    };
    app.session_mut().core.scoped.staleness.mark_edited();
    app.run_design_check();
}

fn calculate_post_with_gravity_overflow(app: &mut App) {
    let model = &mut app.session_mut().core.model;
    model.post_design_inputs = fixture::steel_post_model().post_design_inputs;
    let load = &mut model.post_design_inputs[0].lateral_loads[0];
    let dead = load.case;
    load.case = model
        .load_cases
        .iter()
        .find(|case| case.kind == sepika_core::model::LoadCaseKind::Seismic)
        .unwrap()
        .id;
    model.combinations[0].terms = vec![(dead, 1e307), (load.case, 1.)];
    app.session_mut().core.scoped.staleness.mark_edited();
    app.run_design_check();
}
