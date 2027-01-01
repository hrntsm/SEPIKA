use super::App;

pub(super) fn reopen(mut app: App) -> App {
    let path = std::env::temp_dir().join(format!("{}.ovika", uuid::Uuid::new_v4()));
    app.save_project_to(path.clone());
    assert_eq!(app.core.scoped.last_error, None);

    let mut loaded = App::default();
    loaded.open_project_from(path.clone());
    std::fs::remove_file(path).unwrap();
    assert_eq!(loaded.core.scoped.last_error, None);
    loaded
}
