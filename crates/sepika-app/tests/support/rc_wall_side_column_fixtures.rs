pub(crate) fn add_parallel_columns(model: &mut sepika_core::model::Model) {
    use sepika_core::ids::NodeId;
    use sepika_core::model::Constraint;

    // 面内曲げを解放した壁側柱だけでは、X方向の偏心率に使う柱の水平剛性を確保できない。
    for (source, id) in [
        (0, NodeId(4)),
        (1, NodeId(5)),
        (2, NodeId(6)),
        (3, NodeId(7)),
    ] {
        let mut node = model.nodes[source].clone();
        node.id = id;
        node.coord[1] = 3000.0;
        model.stories[node.story.unwrap().index()].node_ids.push(id);
        model.nodes.push(node);
    }
    for (source, id, nodes) in [(0, ElemId(4), [4, 6]), (1, ElemId(5), [5, 7])] {
        let mut column = model.elements[source].clone();
        column.id = id;
        column.nodes = nodes.map(NodeId).into_iter().collect();
        model.elements.push(column);
    }
    model.constraints.push(Constraint::rigid_diaphragm(
        model.stories[1].id,
        NodeId(2),
        vec![NodeId(3), NodeId(6), NodeId(7)],
    ));
}

pub(crate) fn wall_app(model: sepika_core::model::Model) -> App {
    let mut app = App::default();
    app.load_model(crate::app::tests::with_explicit_pushover_gravity(model));
    app.session_mut().core.analysis_cfg.push_steps = 5;
    app.session_mut().core.analysis_cfg.push_use_max_disp = true;
    app.session_mut().core.analysis_cfg.push_use_drift_angle = false;
    app.session_mut().core.analysis_cfg.push_max_disp = 0.2;
    app.session_mut().core.analysis_cfg.th_nonlinear = true;
    app.session_mut().core.analysis_cfg.th_duration = 0.04;
    app
}

fn reject_wall_time_history_without_mutating_recorded_runs(app: &mut App) {
    let before = bincode::serialize(&app.core.scoped.results).unwrap();
    let cases = bincode::serialize(&app.core.model.vibration_cases).unwrap();
    let view = app.core.scoped.view_vibration_case;
    app.session_mut().run_time_history_sample();
    let reason = app.core.scoped.last_error.as_deref().unwrap();
    for expected in [
        "非線形時刻歴解析",
        "部材 ID 0",
        "壁 ID [4]",
        "従属回転の慣性の連成は未定式化",
    ] {
        assert!(reason.contains(expected), "{reason}");
    }
    assert_eq!(
        bincode::serialize(&app.core.scoped.results).unwrap(),
        before
    );
    assert_eq!(
        bincode::serialize(&app.core.model.vibration_cases).unwrap(),
        cases
    );
    assert_eq!(app.core.scoped.view_vibration_case, view);
}
