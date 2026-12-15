use super::tests::{test_tmp, with_explicit_pushover_gravity};
use super::App;
use sepika_solver::dynamic::timehistory::GroundMotion;

include!("../../tests/support/time_history_fixtures.rs");

#[test]
fn 旧途中状態は拡張子を変えても読込エラーになり完了結果を置き換えない() {
    let mut app = fixture();
    app.run_time_history(wave());
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let saved_result = |app: &App| {
        bincode::serialize(
            app.core
                .scoped
                .results
                .as_ref()
                .unwrap()
                .time_history
                .as_ref()
                .unwrap(),
        )
        .unwrap()
    };
    let expected = saved_result(&app);
    let dir = test_tmp();
    for name in ["issue2077-legacy.sepika-th", "issue2077-legacy.ovika"] {
        let path = dir.join(name);
        std::fs::write(
            &path,
            include_bytes!("../../tests/fixtures/issue2077-legacy.sepika-th"),
        )
        .unwrap();
        app.open_project_from(path.clone());
        assert!(
            app.core
                .scoped
                .last_error
                .as_deref()
                .is_some_and(|e| e.starts_with("読込エラー: zip: ")),
            "{:?}",
            app.core.scoped.last_error
        );
        assert_eq!(saved_result(&app), expected);
        std::fs::remove_file(path).unwrap();
    }
}
