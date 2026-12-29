use sepika_app::{
    app::{App, PendingAnalysis, StaticTarget},
    sample::portal_frame,
};
use sepika_core::ids::LoadCaseId;
use std::time::{Duration, Instant};

fn frame() -> App {
    let mut app = App::default();
    let mut model = portal_frame();
    model.panel_zone = sepika_core::model::PanelZoneMode::None;
    assert!(app.load_model(model));
    app.core.analysis_cfg.threads = 1;
    app
}

fn reopen(app: &mut App) -> App {
    let path = std::env::temp_dir().join(format!("{}.ovika", uuid::Uuid::new_v4()));
    app.save_project_to(path.clone());
    assert_eq!(app.core.scoped.last_error, None);
    let mut restored = App::default();
    restored.open_project_from(path.clone());
    std::fs::remove_file(path).unwrap();
    assert_eq!(restored.core.scoped.last_error, None);
    restored
}

fn wait(mut done: impl FnMut() -> bool) {
    let deadline = Instant::now() + Duration::from_secs(30);
    while !done() {
        assert!(Instant::now() < deadline);
        std::thread::sleep(Duration::from_millis(5));
    }
}

#[test]
fn analysis_design_and_saved_result_validity_use_only_the_public_api() {
    let mut app = frame();
    app.request_analysis(PendingAnalysis::StaticTarget(StaticTarget::Case(
        LoadCaseId(0),
    )));
    assert_eq!(app.core.scoped.last_error, None);
    assert!(app.core.scoped.job.is_some());
    wait(|| app.poll_job());
    app.require_selected_static_input().unwrap();
    app.run_design_check();
    let checks = &app.current_design_results().unwrap().member_checks;
    assert!(!checks.is_empty());
    let expected = bincode::serialize(checks).unwrap();
    let mut restored = reopen(&mut app);
    restored.require_selected_static_input().unwrap();
    assert_eq!(
        bincode::serialize(&restored.current_design_results().unwrap().member_checks).unwrap(),
        expected
    );
    restored.core.model.materials[0].density *= 0.9;
    assert!(restored.require_selected_static_input().is_err());
    assert!(restored.current_design_results().is_none());
}

#[test]
fn project_persists_one_model_and_one_set_of_analysis_settings() {
    let mut app = frame();
    app.core.ultimate_upper_factor = 1.37;
    let mut info = app.calculation_report_info().clone();
    info.outline.insert("usage".into(), "事務所".into());
    app.set_calculation_report_info(info.clone()).unwrap();
    app.run_static_all();
    let path = std::env::temp_dir().join(format!("{}.ovika", uuid::Uuid::new_v4()));
    app.save_project_to(path.clone());
    assert_eq!(app.core.scoped.last_error, None);
    {
        let archive = zip::ZipArchive::new(std::fs::File::open(&path).unwrap()).unwrap();
        let mut names: Vec<_> = archive.file_names().collect::<Result<_, _>>().unwrap();
        names.sort_unstable();
        assert_eq!(
            names,
            [
                "analysis_settings.msgpack",
                "diagnostics.msgpack",
                "manifest.json",
                "model.msgpack",
                "preparation.msgpack",
                "report_info.msgpack",
                "results.msgpack"
            ]
        );
    }
    let saved = sepika_io::ovika::load_ovika(&path).unwrap();
    assert!(saved.diagnostics.is_some());
    let settings: serde_json::Value =
        rmp_serde::from_slice(&saved.analysis_settings.unwrap()).unwrap();
    assert!(settings["cfg"].is_object());
    assert!(settings["design_settings"].get("analysis_cfg").is_none());
    assert!(settings["references"].get("proposal").is_none());
    let mut restored = App::default();
    restored.open_project_from(path.clone());
    std::fs::remove_file(path).unwrap();
    assert_eq!(restored.core.ultimate_upper_factor, 1.37);
    assert_eq!(restored.calculation_report_info(), &info);
    assert_eq!(restored.diagnostic_csv(), app.diagnostic_csv());
    assert!(restored.current_design_results().is_some());
}

#[test]
fn batch_reports_its_own_changes_and_undo_restores_all_nodes() {
    use sepika_edit::{AddNode, Noop};
    let mut app = App::default();
    app.report_error("以前の操作のエラー");
    assert_eq!(app.try_apply_model_edit(Box::new(Noop)), Ok(false));
    assert!(!app.core.scoped.undo.can_undo());
    let add = |x| {
        Box::new(AddNode {
            coord: [x, 0., 0.],
            restraint: sepika_core::dof::Dof6Mask::FREE,
        })
    };
    let count = app.core.model.nodes.len();
    assert_eq!(
        app.apply_edits_preserving_assignments(vec![add(0.), add(1.)], "節点追加"),
        Ok(true)
    );
    assert_eq!(app.core.model.nodes.len(), count + 2);
    assert!(app.core.scoped.staleness.unsaved_changes);
    app.undo_action();
    assert_eq!(app.core.model.nodes.len(), count);
    assert!(!app.core.scoped.undo.can_undo());
}

#[test]
fn csv_io_preserves_report_bytes_and_reports_failed_operations_without_starting_a_job() {
    let mut app = frame();
    let path = std::env::temp_dir().join(format!("{}.csv", uuid::Uuid::new_v4()));
    let csv = "名称,結果\r\n梁,未評価\r\n";
    app.save_report_csv(&path, csv);
    assert_eq!(std::fs::read(&path).unwrap(), csv.as_bytes());
    app.run_time_history_from_csv_path(&path);
    assert!(app.core.scoped.last_error.is_some());
    assert!(app.core.scoped.job.is_none());
    std::fs::remove_file(&path).unwrap();
    app.run_time_history_from_csv_path(&path);
    assert!(app
        .core
        .scoped
        .last_error
        .as_deref()
        .unwrap()
        .starts_with("波形読込エラー"));
    assert!(app.core.scoped.job.is_none());
    app.save_report_csv(&path.join("report.csv"), csv);
    assert!(app
        .core
        .scoped
        .last_error
        .as_deref()
        .unwrap()
        .starts_with("レポート保存エラー"));
}

#[test]
fn 材料表の標準保護と物性検査は画面を通さず適用される() {
    use sepika_app::edit::{MaterialField, SetMaterialField, SetMaterialName};
    let mut m = portal_frame();
    let id = m.materials[0].id;
    m.materials[0].name = "SN400".into();
    let mut app = App::default();
    assert!(app.load_model(m.clone()));
    let rename = |app: &App, name: &str| {
        app.preview_table_edits(
            vec![Box::new(SetMaterialName {
                id,
                name: name.into(),
            })],
            false,
        )
    };
    assert!(rename(&app, "別名").is_err());
    m.materials[0].name = "試験用鋼材".into();
    assert!(app.load_model(m));
    assert!(rename(&app, "SN490").is_err());
    assert!(rename(&app, "変更後").is_ok());
    assert!(app
        .preview_table_edits(
            vec![Box::new(SetMaterialField {
                id,
                field: MaterialField::Poisson,
                value: Some(0.5)
            })],
            false
        )
        .is_err());
    assert_eq!(app.core.model.materials[0].name, "試験用鋼材");
}
