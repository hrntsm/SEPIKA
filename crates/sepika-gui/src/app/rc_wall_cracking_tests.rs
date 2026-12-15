use super::*;
#[path = "../../../sepika-design-jp/tests/fixtures/rc_wall_cracking_model.rs"]
mod crack_fixture;

include!("../../../sepika-app/tests/support/rc_wall_cracking_fixtures.rs");

fn wall_checks_text(checks: &[sepika_design_jp::wall_check::WallCheck]) -> String {
    let context = egui::Context::default();
    let mut text = String::new();
    for _ in 0..3 {
        let output = context.run_ui(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(3000.0, 3000.0),
                )),
                ..Default::default()
            },
            |ui| crate::design_view::wall_checks_ui(ui, checks),
        );
        text.push_str(
            &output
                .shapes
                .iter()
                .filter_map(|s| match &s.shape {
                    egui::Shape::Text(t) => Some(t.galley.job.text.as_str()),
                    _ => None,
                })
                .collect::<Vec<_>>()
                .join("\n"),
        );
    }
    text
}

#[test]
fn gui_wall_check_draws_crack_force_displacement_and_both_reference_axes() {
    let app = crack_ready();
    let text = wall_checks_text(&app.current_design_results().unwrap().wall_checks);
    for expected in [
        "Qc=920.2 kN",
        "δc=0.9202 mm",
        "Qc用Aw=840000.0 mm²",
        "120700.627 N/mm",
        "純せん断変位 δ [mm]",
        "純せん断角 γ [rad]",
        "せん断力 Q [kN]",
    ] {
        assert!(text.contains(expected), "missing={expected}, text={text}");
    }
}

#[test]
fn opening_edit_crack_invalidates_saved_reference_and_recalculation_keeps_reasoned_skip() {
    use sepika_design_jp::{
        wall_check::{WallCheckKind, WallSkipKind},
        CheckOutcome,
    };
    let mut app = crack_ready();
    let plate = &app.session.core.model.wall_plates[0];
    let edit = sepika_edit::SetWallPlateAttrs {
        opening_height_uses_beam_tops: false,
        id: plate.id,
        dl_support: plate.dl_support,
        self_weight_shares: plate.self_weight_shares.clone(),
        opening_weight: 0.0,
        openings: vec![sepika_core::model::WallOpening {
            reinforcement: None,
            width: 200.0,
            height: 200.0,
            offset: Some([800.0, 500.0]),
        }],
        loads: plate.loads.clone(),
        slit: plate.slit,
    };
    assert!(app
        .session
        .core
        .scoped
        .undo
        .run(&mut app.session.core.model, Box::new(edit)));
    app.session.core.scoped.staleness.mark_edited();
    assert!(app.current_design_results().is_none());
    app.session
        .core
        .scoped
        .undo
        .undo(&mut app.session.core.model);
    assert!(app.session.core.model.wall_plates[0].openings.is_empty());
    app.session
        .core
        .scoped
        .undo
        .redo(&mut app.session.core.model);
    assert_eq!(app.session.core.model.wall_plates[0].openings.len(), 1);
    assert!(app.current_design_results().is_none());
    app.run_linear_static(LoadCaseId(0));
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    let reference = app
        .current_design_results()
        .unwrap()
        .wall_checks
        .iter()
        .find(|w| w.kind == WallCheckKind::ReferenceSkeleton)
        .unwrap();
    assert!(
        matches!(&reference.outcome, CheckOutcome::Skipped { reason } if reason.contains("Qc用開口低減率が未確定")),
        "{:?}",
        reference
    );
    assert_eq!(reference.skip_kind, Some(WallSkipKind::NotImplemented));
    assert!(reference.reference_skeleton.is_none());
    {
        let text = wall_checks_text(std::slice::from_ref(reference));
        assert!(
            text.lines().any(|line| {
                line.contains("せん断参考骨格")
                    && line.contains("未検定")
                    && line.contains("Qc用開口低減率が未確定")
            }),
            "{text}"
        );
        assert!(!text.contains("Q–δ・Q–γ参考骨格"), "{text}");
    }
    let path = std::env::temp_dir().join(format!("sepika534-opening-{}.ovika", std::process::id()));
    app.save_project_to(path.clone());
    let mut loaded = App::default();
    loaded.open_project_from(path.clone());
    std::fs::remove_file(path).unwrap();
    let saved = loaded
        .current_design_results()
        .unwrap()
        .wall_checks
        .iter()
        .find(|w| w.kind == WallCheckKind::ReferenceSkeleton)
        .unwrap();
    assert!(
        matches!(&saved.outcome, CheckOutcome::Skipped { reason } if reason.contains("Qc用開口低減率が未確定"))
    );
    assert!(saved.reference_skeleton.is_none());
}
