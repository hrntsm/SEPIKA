use super::*;
#[path = "../../../sepika-solver/tests/support/rc_wall_side_column_model.rs"]
pub(crate) mod fixture;

fn ready() -> App {
    let mut app = wall_app(fixture::input_model());
    app.run_preparation();
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    app
}

fn ledger(app: &App) -> Vec<u8> {
    let r = app.session.core.scoped.results.as_ref().unwrap();
    serde_json::to_vec(&(&r.statics, &r.combos)).unwrap()
}

#[test]
fn rejected_wall_time_history_keeps_adopted_pushover_capacity_and_input_across_save_and_model_changes(
) {
    use super::result_validity::ResultInputKey;
    use crate::viewer::ModelingAnalysis;
    let mut app = ready();
    app.run_linear_static(LoadCaseId(0));
    assert!(app.session.core.scoped.last_error.is_none());
    let static_ledger = ledger(&app);
    let (expanded, _, _) = sepika_core::wall_expand::expand_wall_elements(&app.session.core.model);
    let wall = expanded
        .elements
        .iter()
        .find(|e| e.kind == sepika_core::model::ElementKind::Wall)
        .unwrap();
    assert!(app
        .adopted_wall_capacity(wall, ModelingAnalysis::TimeHistory)
        .is_err());
    let key = ResultInputKey::Pushover(SeismicDir::X);
    let mut capacities = vec![];
    for (name, fy) in [("caseA", 295.0), ("caseB", 345.0)] {
        app.session.core.model.materials[2].fy = Some(fy);
        app.session.core.scoped.wave_library_selection = Some(name.into());
        assert!(app.require_result_input(key.clone()).is_err());
        app.run_pushover();
        assert!(
            app.session.core.scoped.last_error.is_none(),
            "{:?}",
            app.session.core.scoped.last_error
        );
        capacities.push(
            app.adopted_wall_capacity(wall, ModelingAnalysis::Incremental)
                .unwrap(),
        );
        reject_wall_time_history_without_mutating_recorded_runs(&mut app);
        assert!(app
            .adopted_wall_capacity(wall, ModelingAnalysis::TimeHistory)
            .is_err());
        assert!(app.require_result_input(key.clone()).is_ok());
        assert_eq!(ledger(&app), static_ledger);
    }
    assert!(capacities[1][0] > capacities[0][0]);
    let path = std::env::temp_dir().join(format!(
        "sepika617-wall-th-gate-{}.ovika",
        std::process::id()
    ));
    app.save_project_to(path.clone());
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    let mut loaded = App::default();
    loaded.open_project_from(path.clone());
    std::fs::remove_file(path).unwrap();
    assert!(
        loaded.session.core.scoped.last_error.is_none(),
        "{:?}",
        loaded.session.core.scoped.last_error
    );
    assert_eq!(
        loaded
            .adopted_wall_capacity(wall, ModelingAnalysis::Incremental)
            .unwrap(),
        capacities[1]
    );
    assert!(loaded
        .adopted_wall_capacity(wall, ModelingAnalysis::TimeHistory)
        .is_err());
    assert!(loaded
        .session
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .statics
        .is_empty());
    loaded.session.core.model.materials[2].fy = Some(390.0);
    assert!(loaded.require_result_input(key).is_err());
    assert!(loaded
        .adopted_wall_capacity(wall, ModelingAnalysis::Incremental)
        .is_err());
    assert_eq!(
        loaded.displayed_pushover().unwrap().wall_capacities[0].1,
        capacities[1]
    );
}

#[test]
fn incremental_modeling_reads_adopted_run_numbers_and_rejects_missing_invalid_or_old_capacity() {
    use crate::viewer::ModelingAnalysis;
    let mut app = ready();
    let (expanded, _, _) = sepika_core::wall_expand::expand_wall_elements(&app.session.core.model);
    let wall = expanded
        .elements
        .iter()
        .find(|e| e.kind == sepika_core::model::ElementKind::Wall)
        .unwrap();
    assert!(app
        .adopted_wall_capacity(wall, ModelingAnalysis::Incremental)
        .is_err());
    app.run_pushover();
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    let before = ledger(&app);
    let expected = app.displayed_pushover().unwrap().wall_capacities[0].1;
    assert_eq!(
        app.adopted_wall_capacity(wall, ModelingAnalysis::Incremental)
            .unwrap(),
        expected
    );
    assert_eq!(ledger(&app), before);
    let bundle = app.session.core.scoped.results.as_mut().unwrap();
    let po = bundle.pushover_x.as_mut().unwrap();
    po.wall_capacities.clear();
    assert!(app
        .adopted_wall_capacity(wall, ModelingAnalysis::Incremental)
        .unwrap_err()
        .contains("未解決"));
    let bundle = app.session.core.scoped.results.as_mut().unwrap();
    let po = bundle.pushover_x.as_mut().unwrap();
    po.wall_capacities.push((wall.id, [f64::NAN, expected[1]]));
    assert!(app
        .adopted_wall_capacity(wall, ModelingAnalysis::Incremental)
        .unwrap_err()
        .contains("不正"));
    app.session.core.model.materials[2].fy = Some(345.0);
    assert!(app
        .adopted_wall_capacity(wall, ModelingAnalysis::Incremental)
        .is_err());
}

#[test]
fn wall_method_modeling_uses_selected_run_and_no_display_recalculation() {
    use crate::viewer::ModelingAnalysis;
    use sepika_core::model::RcWallShearMethod::{ArakawaMean, ArakawaMin};
    let mut app = ready();
    let (expanded, _, _) = sepika_core::wall_expand::expand_wall_elements(&app.session.core.model);
    let wall = expanded
        .elements
        .iter()
        .find(|e| e.kind == sepika_core::model::ElementKind::Wall)
        .unwrap();
    for method in [ArakawaMean, ArakawaMin] {
        app.session.set_rc_wall_shear_method(method);
        assert!(app
            .adopted_wall_capacity(wall, ModelingAnalysis::Incremental)
            .is_err());
        app.run_pushover();
        assert!(
            app.session.core.scoped.last_error.is_none(),
            "{:?}",
            app.session.core.scoped.last_error
        );
        let before = ledger(&app);
        let qu = app.displayed_pushover().unwrap().wall_capacities[0].1;
        assert_eq!(
            app.adopted_wall_capacity(wall, ModelingAnalysis::Incremental)
                .unwrap(),
            qu
        );
        assert_eq!(ledger(&app), before);
    }
}

include!("../../../sepika-app/tests/support/rc_wall_side_column_fixtures.rs");
