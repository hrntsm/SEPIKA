use sepika_app::app::StoredCombination;
use sepika_job::static_analysis::{StaticAllComputed, StaticFailure};

use super::*;

#[test]
fn removing_only_the_navigation_target_preserves_the_selected_design() {
    let mut app = App::default();
    let mut model = crate::sample::portal_frame();
    model.panel_zone = sepika_core::model::PanelZoneMode::None;
    app.load_model(model);
    app.run_linear_static(LoadCaseId(1));
    app.run_linear_static(LoadCaseId(0));
    app.run_design_check();
    let selected = app.current_static().unwrap().disp.clone();
    let checks = bincode::serialize(&app.current_design_results().unwrap().member_checks).unwrap();
    let other = StaticCaseKey::User(LoadCaseId(1));
    assert!(app.static_result(StaticKey::Case(other)).is_some());
    app.ui.scoped.nav.focus_result = Some(StaticKey::Case(other));
    assert_eq!(
        app.selected_design_source(),
        Some(ResultInputKey::Static(StaticCaseKey::User(LoadCaseId(0))))
    );
    app.update_session(|app| app.exclude_test_results(&(vec![other], Vec::new())));
    assert_eq!(app.ui.scoped.nav.focus_result, None);
    assert_eq!(app.current_static().unwrap().disp, selected);
    assert_eq!(
        bincode::serialize(&app.current_design_results().unwrap().member_checks).unwrap(),
        checks
    );
}

include!("../../../sepika-app/tests/support/linear_static_fixtures.rs");

#[test]
fn combo_failure_only_removes_that_combo_and_remaps_retained_selection() {
    let mut app = lifecycle_app();
    app.select_displayed_result(StaticKey::Combo(1));
    let before = app.current_static().unwrap().disp.clone();
    let forces = app.current_static().unwrap().member_forces.clone();
    app.update_session(|app| {
        app.apply_test_result(JobResult::Combo {
            id: sepika_core::ids::LoadCombinationId(0),
            res: Err("組合せ求解失敗".into()),
        })
    });
    assert_eq!(
        app.session.core.scoped.last_static,
        Some(StaticKey::Combo(0))
    );
    assert_eq!(app.ui.scoped.nav.focus_result, Some(StaticKey::Combo(0)));
    assert_eq!(app.current_static().unwrap().disp, before);
    let bundle = app.session.core.scoped.results.as_ref().unwrap();
    assert_eq!(bundle.combo_response(0).unwrap().member_forces, forces);
    assert!(bundle
        .statics
        .iter()
        .any(|(key, _)| *key == StaticCaseKey::User(LoadCaseId(0))));
}

#[test]
fn excluded_tip_results_clear_selected_cache_even_without_new_success() {
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    for (i, name) in ["除外対象", "保持対象"].into_iter().enumerate() {
        app.session
            .core
            .model
            .combinations
            .push(sepika_core::model::LoadCombination {
                id: sepika_core::ids::LoadCombinationId(i as u32),
                display_only: false,
                name: name.into(),
                terms: vec![(LoadCaseId(0), 1.0)],
            });
    }
    app.run_static_all();
    app.select_displayed_result(StaticKey::Combo(0));
    assert!(!app
        .session
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .combo_response(0)
        .unwrap()
        .member_forces
        .is_empty());
    app.update_session(|app| {
        app.apply_test_result(JobResult::StaticAll(Ok(StaticAllComputed {
            failures: vec![StaticFailure::Combination(
                sepika_core::ids::LoadCombinationId(0),
                "水平力がありません".into(),
            )],
            ..Default::default()
        })))
    });
    let bundle = app.session.core.scoped.results.as_ref().unwrap();
    assert_eq!(bundle.combos.len(), 1);
    assert_eq!(bundle.combos[0].0, "保持対象");
    assert!(app.current_static().is_none());
    assert!(bundle.member_checks.is_empty());
    assert!(app.session.core.scoped.last_static.is_none());
    assert!(app.ui.scoped.nav.focus_result.is_none());
}

#[cfg(test)]
mod workspace_result_tests {
    use super::*;

    #[test]
    fn issue975_combination_removal_preserves_each_view_and_never_substitutes_the_next_result() {
        let mut app = App::default();
        app.load_model(crate::sample::portal_frame());
        let make = |value| sepika_solver::statics::linear::StaticOnce {
            story_shears: None,
            story_rigidity: Vec::new(),
            wall_shares: Vec::new(),
            parallel_seismic: None,
            seismic_forces: None,
            disp: vec![[value; 6]; 4],
            member_forces: Vec::new(),
            panel_moments: Vec::new(),
            girder_column_face_forces: Vec::new(),
            rc_column_face_forces: Vec::new(),
            support_reactions: None,
            steel_panel_column_face_forces: Vec::new(),
            steel_panel_girder_face_forces: Vec::new(),
            column_end_axial_forces: Vec::new(),
            column_end_horizontal_forces: Vec::new(),
        };
        app.session.core.scoped.results = Some(ResultsBundle {
            statics: vec![(
                sepika_app::app::StaticCaseKey::User(sepika_core::ids::LoadCaseId(0)),
                make(1.0),
            )]
            .into(),
            combos: vec![
                (
                    "A".into(),
                    sepika_app::app::StoredCombination::new(
                        sepika_core::ids::LoadCombinationId(0),
                        vec![(
                            sepika_app::app::StaticCaseKey::User(sepika_core::ids::LoadCaseId(0)),
                            1.0,
                        )],
                    ),
                ),
                (
                    "B".into(),
                    sepika_app::app::StoredCombination::new(
                        sepika_core::ids::LoadCombinationId(1),
                        vec![(
                            sepika_app::app::StaticCaseKey::User(sepika_core::ids::LoadCaseId(0)),
                            2.0,
                        )],
                    ),
                ),
                (
                    "C".into(),
                    sepika_app::app::StoredCombination::new(
                        sepika_core::ids::LoadCombinationId(2),
                        vec![(
                            sepika_app::app::StaticCaseKey::User(sepika_core::ids::LoadCaseId(0)),
                            3.0,
                        )],
                    ),
                ),
            ],
            ..Default::default()
        });
        app.ui.view.viewport.static_key = Some(StaticKey::Combo(1));
        app.ui.view.workspace.secondary.static_key = Some(StaticKey::Combo(2));
        app.session.core.scoped.last_static = Some(StaticKey::Combo(2));
        app.update_session(|app| {
            app.exclude_test_results(&(Vec::new(), vec![sepika_core::ids::LoadCombinationId(0)]))
        });
        assert_eq!(
            app.ui.view.viewport.current_static(&app).unwrap().disp[0][0],
            2.0
        );
        assert_eq!(
            app.ui
                .view
                .workspace
                .secondary
                .current_static(&app)
                .unwrap()
                .disp[0][0],
            3.0
        );
        app.update_session(|app| {
            app.exclude_test_results(&(Vec::new(), vec![sepika_core::ids::LoadCombinationId(1)]))
        });
        assert!(app.ui.view.viewport.current_static(&app).is_none());
        assert!(app.ui.view.viewport.static_unavailable);
        assert_eq!(
            app.ui
                .view
                .workspace
                .secondary
                .current_static(&app)
                .unwrap()
                .disp[0][0],
            3.0
        );
    }
}
