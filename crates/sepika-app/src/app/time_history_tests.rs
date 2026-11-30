#[cfg(feature = "gui")]
use super::tests::wait_for_job;
use super::tests::{test_tmp, with_explicit_pushover_gravity};
use super::App;
use sepika_solver::dynamic::timehistory::GroundMotion;

fn fixture() -> App {
    let mut app = App::default();
    app.load_model(with_explicit_pushover_gravity(crate::sample::portal_frame()));
    app.core.analysis_cfg.threads = 1;
    app.core.analysis_cfg.th_record_every = 3;
    app.generate_stories_action();
    app.ensure_preparation();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    app
}

fn wave() -> GroundMotion {
    GroundMotion {
        dt: 0.02,
        accel_x: vec![0.0, 1000.0, -500.0, 100.0, 0.0, 0.0],
        accel_y: Some(vec![0.0, 0.0, 0.0, 0.0, 2000.0, -2000.0]),
        accel_theta: None,
    }
}

#[cfg(feature = "gui")]
#[test]
fn 全区間の立体線形時刻歴を保存して開くと同じ応答と履歴を表示する() {
    let mut app = fixture();
    app.start_time_history_job(wave());
    wait_for_job(&mut app);
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let response = app
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .time_history
        .as_ref()
        .unwrap();
    assert!(!response.nonlinear);
    assert_eq!(response.time, [0.0, 0.02, 0.04, 0.06, 0.08, 0.1]);
    assert!(response.history.record_dir_y);
    assert_eq!(response.history.node_disp.len(), response.time.len());
    assert!(response.peak_disp.iter().flatten().any(|&u| u > 0.0));
    let recording = response.recording.as_ref().unwrap();
    assert_eq!(recording.frame_time, [0.0, 0.06, 0.1]);
    assert!(recording
        .axial_force_peaks
        .iter()
        .any(|peak| !peak.snapshots.is_empty()));
    let expected = bincode::serialize(response).unwrap();
    let dir = test_tmp();
    let path = dir.join("response.ovika");
    app.save_project_to_opts(path.clone(), Some(true));
    assert!(app.core.scoped.last_error.is_none());

    let mut restored = App::default();
    restored.open_project_from(path);
    assert!(restored.core.scoped.last_error.is_none());
    let mut view = crate::viewer::ViewportState::default();
    view.capture_result_sources(&restored);
    let result = view.spatial_result(&restored).unwrap();
    assert_eq!(bincode::serialize(result).unwrap(), expected);

    restored.ui.scoped.th_detail_elem = Some(restored.core.model.elements[0].id);
    let ctx = egui::Context::default();
    let draw = || egui::RawInput {
        screen_rect: Some(egui::Rect::from_min_size(
            egui::Pos2::ZERO,
            egui::vec2(1200.0, 1200.0),
        )),
        ..Default::default()
    };
    let mut show = |ui: &mut egui::Ui| {
        crate::viewer::th_detail::show_th_detail_window_at(ui, &mut restored, &view);
    };
    let _ = ctx.run_ui(draw(), &mut show);
    let output = ctx.run_ui(draw(), &mut show);
    let labels = output
        .shapes
        .iter()
        .filter_map(|shape| match &shape.shape {
            egui::Shape::Text(text) => Some(text.galley.job.text.as_str()),
            _ => None,
        })
        .collect::<Vec<_>>()
        .join("\n");
    assert!(labels.contains("荷重変形関係の履歴ループ"), "{labels}");
    assert!(labels.contains("現在フレーム"), "{labels}");
    assert!(!labels.contains("検定"), "{labels}");
    std::fs::remove_file(dir.join("response.ovika")).unwrap();
}

#[cfg(feature = "gui")]
#[test]
fn 立体線形時刻歴パネルには通常実行だけがある() {
    let mut app = fixture();
    app.core.analysis_cfg.th_nonlinear = false;
    let ctx = egui::Context::default();
    let output = ctx.run_ui(
        egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                egui::vec2(1800.0, 2400.0),
            )),
            ..Default::default()
        },
        |ui| app.time_history_panel(ui),
    );
    let labels = output
        .shapes
        .iter()
        .filter_map(|shape| match &shape.shape {
            egui::Shape::Text(text) => Some(text.galley.job.text.as_str()),
            _ => None,
        })
        .collect::<Vec<_>>()
        .join("\n");
    assert!(labels.contains("サンプル波で実行"), "{labels}");
    for removed in ["途中保存", "途中状態", "照合・再開"] {
        assert!(!labels.contains(removed), "{labels}");
    }
}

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
