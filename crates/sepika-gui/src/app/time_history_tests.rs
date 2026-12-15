use super::tests::wait_for_job;
use super::tests::{test_tmp, with_explicit_pushover_gravity};
use super::App;
use sepika_solver::dynamic::timehistory::GroundMotion;

include!("../../../sepika-app/tests/support/time_history_fixtures.rs");

#[test]
fn 全区間の立体線形時刻歴を保存して開くと同じ応答と履歴を表示する() {
    let mut app = fixture();
    app.session.start_time_history_job(wave());
    wait_for_job(&mut app);
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    let response = app
        .session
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
    assert!(app.session.core.scoped.last_error.is_none());

    let mut restored = App::default();
    restored.open_project_from(path);
    assert!(restored.session.core.scoped.last_error.is_none());
    let mut view = crate::viewer::ViewportState::default();
    view.capture_result_sources(&restored);
    let result = view.spatial_result(&restored).unwrap();
    assert_eq!(bincode::serialize(result).unwrap(), expected);

    restored.ui.scoped.th_detail_elem = Some(restored.session.core.model.elements[0].id);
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

#[test]
fn 立体線形時刻歴パネルには通常実行だけがある() {
    let mut app = fixture();
    app.session.core.analysis_cfg.th_nonlinear = false;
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
