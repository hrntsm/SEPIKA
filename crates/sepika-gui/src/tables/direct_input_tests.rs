use super::{materials::materials_table, nodes::nodes_table};
use crate::app::App;

fn frame(
    ctx: &egui::Context,
    app: &mut App,
    materials: bool,
    events: Vec<egui::Event>,
) -> egui::FullOutput {
    ctx.run_ui(
        egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                egui::vec2(1800.0, 900.0),
            )),
            events,
            ..Default::default()
        },
        |ui| {
            if materials {
                materials_table(ui, app);
            } else {
                nodes_table(ui, app);
            }
        },
    )
}
fn click_text(ctx: &egui::Context, app: &mut App, materials: bool, text: &str, last: bool) {
    frame(ctx, app, materials, vec![]);
    let out = frame(ctx, app, materials, vec![]);
    let positions: Vec<_> = out
        .shapes
        .iter()
        .filter_map(|s| match &s.shape {
            egui::epaint::Shape::Text(t) if t.galley.job.text == text => {
                Some(t.visual_bounding_rect().center())
            }
            _ => None,
        })
        .collect();
    let pos = if last {
        *positions.last().unwrap()
    } else {
        positions[0]
    };
    for pressed in [true, false] {
        frame(
            ctx,
            app,
            materials,
            vec![
                egui::Event::PointerMoved(pos),
                egui::Event::PointerButton {
                    pos,
                    button: egui::PointerButton::Primary,
                    pressed,
                    modifiers: egui::Modifiers::NONE,
                },
            ],
        );
    }
}

const INVALID: [&str; 12] = [
    "NaN", "nan", "inf", "-inf", "Infinity", "∞", "1e309", "-1e309", "abc", "=1+2", "1,234",
    "10 mm",
];
fn material_draft(ctx: &egui::Context, app: &mut App, values: [&str; 6]) {
    frame(ctx, app, true, vec![]);
    let mut draft: [String; 7] = Default::default();
    draft[0] = "direct".into();
    for (i, v) in values.iter().enumerate() {
        draft[i + 1] = (*v).into();
    }
    ctx.data_mut(|d| d.insert_temp(egui::Id::new("material_custom_draft"), draft));
}

fn select_rebar_for_direct_add(ctx: &egui::Context) {
    let _ = ctx.run_ui(egui::RawInput::default(), |ui| {
        let id = ui.id().with("custom_material_category");
        ui.data_mut(|d| d.insert_temp(id, sepika_core::model::MaterialCategory::Rebar));
    });
}
fn snapshot(
    app: &App,
) -> (
    Vec<u8>,
    u64,
    Option<String>,
    Option<String>,
    String,
    String,
    String,
) {
    (
        rmp_serde::to_vec_named(&app.session.core.model).unwrap(),
        app.session.core.scoped.undo.revision(),
        app.session.core.scoped.undo.undo_label().map(str::to_owned),
        app.session.core.scoped.undo.redo_label().map(str::to_owned),
        format!("{:?}", app.session.core.scoped.staleness),
        format!("{:?}", app.session.core.scoped.preparation),
        format!("{:?}", app.session.core.scoped.results),
    )
}
fn ready_app() -> App {
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.run_preparation();
    assert!(app.session.core.scoped.preparation.is_some());
    let lc = app.session.core.model.load_cases[0].id;
    app.run_linear_static(lc);
    assert!(!app
        .session
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .input_records
        .is_empty());
    app
}
fn material_value(app: &App, field: sepika_edit::MaterialField) -> Option<f64> {
    use sepika_edit::MaterialField::*;
    let m = &app.session.core.model.materials[0];
    match field {
        Young => Some(m.young),
        Poisson => Some(m.poisson),
        Density => Some(m.density),
        Fc => m.fc,
        Fy => m.fy,
        StrengthFactor => m.strength_factor,
        LongTermF => m.approved_rebar.long_term_n_mm2,
        ShortTermF => m.approved_rebar.short_term_n_mm2,
    }
}
fn assert_edited(app: &App) {
    let s = &app.session.core.scoped.staleness;
    assert!(
        s.results_stale
            && s.design_stale
            && s.preparation_stale
            && s.diagnostics_stale
            && s.unsaved_changes
    );
}
fn fresh(app: &mut App) {
    let s = &mut app.session.core.scoped.staleness;
    s.results_stale = false;
    s.design_stale = false;
    s.preparation_stale = false;
    s.diagnostics_stale = false;
    s.unsaved_changes = false;
}
fn lose_focus(ctx: &egui::Context, app: &mut App) {
    let pos = egui::pos2(1700.0, 850.0);
    for pressed in [true, false] {
        frame(
            ctx,
            app,
            true,
            vec![
                egui::Event::PointerMoved(pos),
                egui::Event::PointerButton {
                    pos,
                    button: egui::PointerButton::Primary,
                    pressed,
                    modifiers: egui::Modifiers::NONE,
                },
            ],
        );
    }
}
fn begin_cell_edit(
    ctx: &egui::Context,
    app: &mut App,
    field: sepika_edit::MaterialField,
    text: &str,
) {
    begin_material_cell_edit(ctx, app, sepika_core::ids::MaterialId(0), field, text);
}
fn begin_material_cell_edit(
    ctx: &egui::Context,
    app: &mut App,
    material_id: sepika_core::ids::MaterialId,
    field: sepika_edit::MaterialField,
    text: &str,
) {
    let id =
        super::materials::material_cell_id(material_id, field, app.ui.scoped.material_id_revision);
    begin_material_text_edit(ctx, app, id, text);
}
fn begin_material_text_edit(ctx: &egui::Context, app: &mut App, id: egui::Id, text: &str) {
    frame(ctx, app, true, vec![]);
    let resp = ctx.read_response(id).expect("実材料TextEdit");
    let pos = resp.rect.center();
    for pressed in [true, false] {
        frame(
            ctx,
            app,
            true,
            vec![
                egui::Event::PointerMoved(pos),
                egui::Event::PointerButton {
                    pos,
                    button: egui::PointerButton::Primary,
                    pressed,
                    modifiers: egui::Modifiers::NONE,
                },
            ],
        );
    }
    frame(
        ctx,
        app,
        true,
        vec![
            egui::Event::Key {
                key: egui::Key::A,
                physical_key: None,
                pressed: true,
                repeat: false,
                modifiers: egui::Modifiers {
                    ctrl: true,
                    command: true,
                    ..Default::default()
                },
            },
            egui::Event::Text(text.to_string()),
        ],
    );
    if text.is_empty() {
        frame(
            ctx,
            app,
            true,
            vec![egui::Event::Key {
                key: egui::Key::Backspace,
                physical_key: None,
                pressed: true,
                repeat: false,
                modifiers: egui::Modifiers::NONE,
            }],
        );
    }
}
fn edit_cell(ctx: &egui::Context, app: &mut App, field: sepika_edit::MaterialField, text: &str) {
    begin_cell_edit(ctx, app, field, text);
    lose_focus(ctx, app);
}

#[test]
fn 認定主筋の基準強度を個別に確定し名称変更で両欄を消去する() {
    use sepika_core::model::MaterialCategory;
    use sepika_edit::MaterialField::*;
    let ctx = egui::Context::default();
    let mut app = ready_app();
    let material = &mut app.session.core.model.materials[0];
    material.category = MaterialCategory::Rebar;
    material.name = "USD685A".into();
    material.fy = Some(685.0);
    material.strength_factor = Some(1.0);
    for text in ["-1", "0", "NaN"] {
        let before = snapshot(&app);
        edit_cell(&ctx, &mut app, LongTermF, text);
        assert_eq!(snapshot(&app), before);
    }
    edit_cell(&ctx, &mut app, LongTermF, "345");
    assert_edited(&app);
    assert_eq!(material_value(&app, LongTermF), Some(345.0));
    assert_eq!(material_value(&app, ShortTermF), None);
    edit_cell(&ctx, &mut app, ShortTermF, "590");
    let output = frame(&ctx, &mut app, true, vec![]);
    for expected in [
        "長期 230 N/mm²",
        "短期 590 N/mm²",
        "警告　設計者は大臣認定書",
    ] {
        assert!(
            output.shapes.iter().any(
                |s| matches!(&s.shape, egui::Shape::Text(t) if t.galley.text().contains(expected))
            ),
            "{expected}"
        );
    }
    edit_cell(&ctx, &mut app, LongTermF, "");
    assert_eq!(material_value(&app, LongTermF), None);
    assert_eq!(material_value(&app, ShortTermF), Some(590.0));
    app.session
        .core
        .scoped
        .undo
        .undo(&mut app.session.core.model);
    let id = material_name_id(&app, 0);
    begin_material_text_edit(&ctx, &mut app, id, "USD685B");
    lose_focus(&ctx, &mut app);
    assert_eq!(material_value(&app, LongTermF), None);
    assert_eq!(material_value(&app, ShortTermF), None);
    app.session
        .core
        .scoped
        .undo
        .undo(&mut app.session.core.model);
    assert_eq!(app.session.core.model.materials[0].name, "USD685A");
    assert_eq!(material_value(&app, LongTermF), Some(345.0));
    assert_eq!(material_value(&app, ShortTermF), Some(590.0));
    app.session
        .core
        .scoped
        .undo
        .redo(&mut app.session.core.model);
    assert_eq!(app.session.core.model.materials[0].name, "USD685B");
    assert_eq!(material_value(&app, LongTermF), None);
    assert_eq!(material_value(&app, ShortTermF), None);
    assert_eq!(material_value(&app, Fy), Some(685.0));
    assert_eq!(material_value(&app, StrengthFactor), Some(1.0));
}

fn material_name_id(app: &App, id: u32) -> egui::Id {
    super::materials::material_name_id(app, sepika_core::ids::MaterialId(id))
}

fn assert_material_name_display(ctx: &egui::Context, app: &mut App, expected: &str) {
    let out = frame(ctx, app, true, vec![]);
    let rect = ctx.read_response(material_name_id(app, 0)).unwrap().rect;
    assert!(out.shapes.iter().any(|shape| match &shape.shape {
        egui::epaint::Shape::Text(text) => {
            text.galley.job.text == expected && rect.intersects(text.visual_bounding_rect())
        }
        _ => false,
    }));
}

#[test]
fn issue998_name_draft_survives_frames_and_commits_with_history_and_save() {
    use sepika_core::model::MaterialCategory;
    for (category, key) in [
        (MaterialCategory::Steel, Some(egui::Key::Enter)),
        (MaterialCategory::Concrete, Some(egui::Key::Tab)),
        (MaterialCategory::Rebar, None),
    ] {
        let ctx = egui::Context::default();
        let mut app = App::default();
        let mut model = crate::sample::portal_frame();
        model.materials[0].category = category;
        assert!(app.load_model(model));
        frame(&ctx, &mut app, true, vec![]);
        let before = snapshot(&app);
        let original = app.session.core.model.materials[0].name.clone();
        let id = material_name_id(&app, 0);
        begin_material_text_edit(&ctx, &mut app, id, "材料");
        for _ in 0..3 {
            assert_material_name_display(&ctx, &mut app, "材料");
            assert_eq!(snapshot(&app), before);
        }
        frame(
            &ctx,
            &mut app,
            true,
            vec![egui::Event::Text("-改名".into())],
        );
        for _ in 0..3 {
            assert_material_name_display(&ctx, &mut app, "材料-改名");
            assert_eq!(snapshot(&app), before);
        }
        let path = std::env::temp_dir().join(format!(
            "sepika-998-{}-{category:?}.ovika",
            std::process::id()
        ));
        app.save_project_to(path.clone());
        assert_eq!(
            sepika_io::ovika::load_ovika(&path).unwrap().model.materials[0].name,
            original
        );
        if let Some(key) = key {
            frame(
                &ctx,
                &mut app,
                true,
                vec![egui::Event::Key {
                    key,
                    physical_key: None,
                    pressed: true,
                    repeat: false,
                    modifiers: egui::Modifiers::NONE,
                }],
            );
        } else {
            lose_focus(&ctx, &mut app);
        }
        assert_eq!(app.session.core.model.materials[0].name, "材料-改名");
        assert_eq!(app.session.core.scoped.undo.revision(), before.1 + 1);
        assert!(app.session.core.scoped.staleness.unsaved_changes);
        assert!(ctx.data(|d| d.get_temp::<String>(id)).is_none());
        app.undo_action();
        assert_eq!(app.session.core.model.materials[0].name, original);
        assert_material_name_display(&ctx, &mut app, &original);
        app.redo_action();
        assert_material_name_display(&ctx, &mut app, "材料-改名");
        app.save_project_to(path.clone());
        let saved = sepika_io::ovika::load_ovika(&path).unwrap().model;
        assert_eq!(saved.materials[0].name, "材料-改名");
        assert!(app.load_model(saved));
        assert_material_name_display(&ctx, &mut app, "材料-改名");
        std::fs::remove_file(path).unwrap();
    }
}

#[test]
fn issue998_name_draft_does_not_cross_model_load_or_material_id_reassignment() {
    use sepika_core::ids::MaterialId;
    use sepika_edit::DeleteMaterial;
    for delete in [None, Some(0), Some(1)] {
        let ctx = egui::Context::default();
        let mut app = App::default();
        let mut model = sepika_core::Model::with_default_load_cases();
        model.materials = crate::sample::portal_frame().materials;
        model.materials.truncate(1);
        let mut second = model.materials[0].clone();
        second.id = MaterialId(1);
        second.name = "別材料".into();
        model.materials.push(second);
        assert!(app.load_model(model.clone()));
        let id = material_name_id(&app, 1);
        begin_material_text_edit(&ctx, &mut app, id, "未確定");
        if let Some(deleted) = delete {
            assert!(app.apply_model_edit(Box::new(DeleteMaterial {
                id: MaterialId(deleted)
            })));
        } else {
            model.materials[1].name = "読込後".into();
            assert!(app.load_model(model));
        }
        let before = snapshot(&app);
        lose_focus(&ctx, &mut app);
        frame(&ctx, &mut app, true, vec![]);
        assert_eq!(snapshot(&app), before);
        assert!(app
            .session
            .core
            .model
            .materials
            .iter()
            .all(|m| m.name != "未確定"));
        if delete.is_some() {
            app.undo_action();
            frame(&ctx, &mut app, true, vec![]);
            let before = snapshot(&app);
            lose_focus(&ctx, &mut app);
            assert_eq!(snapshot(&app), before);
            assert_eq!(app.session.core.model.materials[1].name, "別材料");
            app.redo_action();
            frame(&ctx, &mut app, true, vec![]);
            assert!(app
                .session
                .core
                .model
                .materials
                .iter()
                .all(|m| m.name != "未確定"));
        } else {
            assert!(ctx.data(|d| d.get_temp::<String>(id)).is_none());
            assert_eq!(app.session.core.model.materials[1].name, "読込後");
            let id = material_name_id(&app, 0);
            begin_material_text_edit(&ctx, &mut app, id, "新規前");
            assert!(app.load_model(sepika_core::Model::with_default_load_cases()));
            frame(&ctx, &mut app, true, vec![]);
            assert!(ctx.data(|d| d.get_temp::<String>(id)).is_none());
            assert!(app.session.core.model.materials.is_empty());
        }
    }
}

#[test]
fn issue998_name_and_numeric_drafts_commit_independently() {
    use sepika_edit::MaterialField::Fy;
    let ctx = egui::Context::default();
    let mut app = App::default();
    assert!(app.load_model(crate::sample::portal_frame()));
    let original_fy = app.session.core.model.materials[0].fy;
    begin_cell_edit(&ctx, &mut app, Fy, "NaN");
    lose_focus(&ctx, &mut app);
    let id = material_name_id(&app, 0);
    begin_material_text_edit(&ctx, &mut app, id, "SN400B-改名");
    lose_focus(&ctx, &mut app);
    assert_eq!(app.session.core.model.materials[0].name, "SN400B-改名");
    assert_eq!(app.session.core.model.materials[0].fy, original_fy);
    let fy_id = super::materials::material_cell_id(
        sepika_core::ids::MaterialId(0),
        Fy,
        app.ui.scoped.material_id_revision,
    );
    assert_eq!(
        ctx.data(|d| d.get_temp::<String>(fy_id)).as_deref(),
        Some("NaN")
    );
    edit_cell(&ctx, &mut app, Fy, "236");
    assert_eq!(app.session.core.model.materials[0].fy, Some(236.0));
    assert_eq!(app.session.core.model.materials[0].name, "SN400B-改名");
}

#[test]
fn issue998_name_draft_survives_scrolling_out_of_visible_rows() {
    use sepika_core::ids::MaterialId;
    let ctx = egui::Context::default();
    let mut app = App::default();
    let mut model = sepika_core::Model::with_default_load_cases();
    let material = crate::sample::portal_frame().materials[0].clone();
    for index in 0..100 {
        let mut material = material.clone();
        material.id = MaterialId(index);
        material.name = format!("材料{index}");
        model.materials.push(material);
    }
    assert!(app.load_model(model));
    let id = material_name_id(&app, 0);
    begin_material_text_edit(&ctx, &mut app, id, "スクロール途中");
    let before = snapshot(&app);
    let pos = ctx.read_response(id).unwrap().rect.center();
    let scroll = |delta| {
        vec![
            egui::Event::PointerMoved(pos),
            egui::Event::MouseWheel {
                unit: egui::MouseWheelUnit::Point,
                delta: egui::vec2(0.0, delta),
                modifiers: egui::Modifiers::NONE,
                phase: egui::TouchPhase::Move,
            },
        ]
    };
    frame(&ctx, &mut app, true, scroll(-2000.0));
    for _ in 0..30 {
        frame(&ctx, &mut app, true, vec![]);
    }
    assert!(ctx.read_response(id).is_none());
    assert_eq!(snapshot(&app), before);
    frame(&ctx, &mut app, true, scroll(2000.0));
    for _ in 0..30 {
        frame(&ctx, &mut app, true, vec![]);
    }
    assert_material_name_display(&ctx, &mut app, "スクロール途中");
    assert_eq!(snapshot(&app), before);
    begin_material_text_edit(&ctx, &mut app, id, "スクロール後に確定");
    lose_focus(&ctx, &mut app);
    assert_eq!(
        app.session.core.model.materials[0].name,
        "スクロール後に確定"
    );
}
#[test]
fn issue546_real_node_add_matrix_preserves_redo_results_and_draft() {
    let ctx = egui::Context::default();
    let mut app = ready_app();
    app.ui.scoped.node_draft = [" 1e3 ".into(), "-2.5e2".into(), "".into()];
    click_text(&ctx, &mut app, false, "+ 追加", false);
    assert_eq!(
        app.session.core.model.nodes.last().unwrap().coord,
        [1000.0, -250.0, 0.0]
    );
    assert_edited(&app);
    let accepted = rmp_serde::to_vec_named(&app.session.core.model).unwrap();
    app.session
        .core
        .scoped
        .undo
        .undo(&mut app.session.core.model);
    fresh(&mut app);
    assert!(app.session.core.scoped.undo.can_redo());
    let before = snapshot(&app);
    for k in 0..3 {
        for invalid in INVALID {
            let mut values = ["1".to_string(), "2".to_string(), "3".to_string()];
            values[k] = invalid.into();
            app.ui.scoped.node_draft = values.clone();
            click_text(&ctx, &mut app, false, "+ 追加", false);
            assert_eq!(snapshot(&app), before, "{k}: {invalid}");
            assert_eq!(app.ui.scoped.node_draft, values);
            assert!(app.ui.scoped.pending_duplicate_node_coord.is_none());
        }
    }
    app.session
        .core
        .scoped
        .undo
        .redo(&mut app.session.core.model);
    assert_eq!(
        rmp_serde::to_vec_named(&app.session.core.model).unwrap(),
        accepted
    );
}
#[test]
fn issue546_real_material_add_matrix_is_atomic_and_preserves_redo() {
    let ctx = egui::Context::default();
    let mut app = ready_app();
    select_rebar_for_direct_add(&ctx);
    material_draft(
        &ctx,
        &mut app,
        [" 2.05e5 ", "0.3", "7.85e-9", "24", "235", "1.1"],
    );
    click_text(&ctx, &mut app, true, "+ 追加", true);
    let m = app.session.core.model.materials.last().unwrap();
    assert_eq!(
        (m.young, m.poisson, m.density, m.fc, m.fy, m.strength_factor),
        (205000.0, 0.3, 7.85e-9, Some(24.0), Some(235.0), Some(1.1))
    );
    assert_edited(&app);
    let accepted = rmp_serde::to_vec_named(&app.session.core.model).unwrap();
    app.session
        .core
        .scoped
        .undo
        .undo(&mut app.session.core.model);
    fresh(&mut app);
    let before = snapshot(&app);
    for k in 0..6 {
        for invalid in INVALID {
            let mut values = ["205000", "0.3", "7.85e-9", "24", "235", "1.1"];
            values[k] = invalid;
            material_draft(&ctx, &mut app, values);
            click_text(&ctx, &mut app, true, "+ 追加", true);
            assert_eq!(snapshot(&app), before, "{k}: {invalid}");
            assert_eq!(
                ctx.data(|d| d.get_temp::<[String; 7]>(egui::Id::new("material_custom_draft")))
                    .unwrap()[k + 1],
                invalid
            );
        }
    }
    for k in 0..3 {
        let mut values = ["205000", "0.3", "7.85e-9", "", "", ""];
        values[k] = "  ";
        material_draft(&ctx, &mut app, values);
        click_text(&ctx, &mut app, true, "+ 追加", true);
        assert_eq!(snapshot(&app), before);
    }
    app.session
        .core
        .scoped
        .undo
        .redo(&mut app.session.core.model);
    assert_eq!(
        rmp_serde::to_vec_named(&app.session.core.model).unwrap(),
        accepted
    );
}
#[test]
fn issue546_real_single_text_edit_matrix_retains_draft_and_redo() {
    use sepika_edit::MaterialField::*;
    let ctx = egui::Context::default();
    let mut app = ready_app();
    app.session.core.model.materials[0].category = sepika_core::model::MaterialCategory::Rebar;
    edit_cell(&ctx, &mut app, Young, "2.04e5");
    assert_eq!(app.session.core.model.materials[0].young, 204000.0);
    assert_edited(&app);
    let accepted = rmp_serde::to_vec_named(&app.session.core.model).unwrap();
    app.session
        .core
        .scoped
        .undo
        .undo(&mut app.session.core.model);
    fresh(&mut app);
    let before = snapshot(&app);
    for field in [Young, Poisson, Density, Fc, Fy, StrengthFactor] {
        for invalid in INVALID {
            edit_cell(&ctx, &mut app, field, invalid);
            assert_eq!(snapshot(&app), before, "{field:?}: {invalid}");
            assert_eq!(
                ctx.data(|d| d.get_temp::<String>(super::materials::material_cell_id(
                    sepika_core::ids::MaterialId(0),
                    field,
                    app.ui.scoped.material_id_revision
                )))
                .as_deref(),
                Some(invalid)
            );
            assert!(app
                .session
                .core
                .scoped
                .last_error
                .as_ref()
                .unwrap()
                .contains("材料 0"));
        }
    }
    for field in [Young, Poisson, Density] {
        edit_cell(&ctx, &mut app, field, "");
        assert_eq!(snapshot(&app), before);
        assert!(app
            .session
            .core
            .scoped
            .last_error
            .as_ref()
            .unwrap()
            .contains("必須空欄"));
    }
    app.session
        .core
        .scoped
        .undo
        .redo(&mut app.session.core.model);
    assert_eq!(
        rmp_serde::to_vec_named(&app.session.core.model).unwrap(),
        accepted
    );
}
#[test]
fn issue546_real_duplicate_confirmation_rechecks_finite_pending_coordinate() {
    let ctx = egui::Context::default();
    let mut app = App::default();
    app.ui.scoped.node_draft = ["0".into(), "0".into(), "0".into()];
    click_text(&ctx, &mut app, false, "+ 追加", false);
    click_text(&ctx, &mut app, false, "+ 追加", false);
    assert_eq!(app.ui.scoped.pending_duplicate_node_coord, Some([0.0; 3]));
    click_text(&ctx, &mut app, false, "追加する", false);
    assert_eq!(app.session.core.model.nodes.len(), 2);
    app.session
        .core
        .scoped
        .undo
        .undo(&mut app.session.core.model);
    fresh(&mut app);
    let before = snapshot(&app);
    for k in 0..3 {
        let mut coord = [0.0; 3];
        coord[k] = f64::NAN;
        app.ui.scoped.pending_duplicate_node_coord = Some(coord);
        click_text(&ctx, &mut app, false, "追加する", false);
        assert_eq!(snapshot(&app), before);
        assert!(app.ui.scoped.pending_duplicate_node_coord.unwrap()[k].is_nan());
    }
    app.ui.scoped.pending_duplicate_node_coord = None;
    app.session
        .core
        .scoped
        .undo
        .redo(&mut app.session.core.model);
    assert_eq!(app.session.core.model.nodes.len(), 2);
}
#[test]
fn issue546_finite_controls_through_real_add_and_single_edit() {
    use sepika_edit::MaterialField::*;
    for text in [" 1e3 ", "0", "-0", "-2.5", "5e-324"] {
        let ctx = egui::Context::default();
        let mut app = App::default();
        select_rebar_for_direct_add(&ctx);
        material_draft(&ctx, &mut app, [text, text, text, text, text, text]);
        click_text(&ctx, &mut app, true, "+ 追加", true);
        let value = text.trim().parse::<f64>().unwrap();
        let m = &app.session.core.model.materials[0];
        assert_eq!(
            (m.young, m.poisson, m.density, m.fc, m.fy, m.strength_factor),
            (value, value, value, Some(value), Some(value), Some(value))
        );
        assert_eq!(m.young.to_bits(), value.to_bits());
        assert_eq!(m.fc.unwrap().to_bits(), value.to_bits());
        app.session
            .core
            .scoped
            .undo
            .undo(&mut app.session.core.model);
        assert!(app.session.core.model.materials.is_empty());
        app.session
            .core
            .scoped
            .undo
            .redo(&mut app.session.core.model);
        assert_eq!(app.session.core.model.materials.len(), 1);
        for field in [Young, Poisson, Density, Fc, Fy, StrengthFactor] {
            edit_cell(&ctx, &mut app, field, "2");
            assert_eq!(material_value(&app, field), Some(2.0));
            edit_cell(&ctx, &mut app, field, text);
            assert_eq!(
                material_value(&app, field).unwrap().to_bits(),
                value.to_bits()
            );
        }
        app.ui.scoped.node_draft = [text.into(), text.into(), text.into()];
        click_text(&ctx, &mut app, false, "+ 追加", false);
        assert_eq!(app.session.core.model.nodes[0].coord, [value; 3]);
        assert_eq!(
            app.session.core.model.nodes[0].coord[0].to_bits(),
            value.to_bits()
        );
    }
    let ctx = egui::Context::default();
    let mut app = App::default();
    select_rebar_for_direct_add(&ctx);
    material_draft(&ctx, &mut app, ["205000", "0.3", "7.85e-9", "  ", "", ""]);
    click_text(&ctx, &mut app, true, "+ 追加", true);
    assert_eq!(app.session.core.model.materials[0].fc, None);
    for field in [Fc, Fy, StrengthFactor] {
        edit_cell(&ctx, &mut app, field, "24");
        edit_cell(&ctx, &mut app, field, "");
    }
    let m = &app.session.core.model.materials[0];
    assert_eq!((m.fc, m.fy, m.strength_factor), (None, None, None));
    fresh(&mut app);
    let before = snapshot(&app);
    edit_cell(&ctx, &mut app, Young, " 2.05e5 ");
    assert_eq!(snapshot(&app), before);
    app.ui.scoped.node_draft = ["".into(), "  ".into(), "".into()];
    click_text(&ctx, &mut app, false, "+ 追加", false);
    assert_eq!(app.session.core.model.nodes[0].coord, [0.0; 3]);
}

#[test]
fn issue546_real_strength_loss_focus_and_standard_e_contract() {
    use sepika_edit::MaterialField::*;
    let ctx = egui::Context::default();
    let mut app = App::default();
    app.session
        .core
        .model
        .materials
        .push(sepika_core::model::Material {
            id: sepika_core::ids::MaterialId(0),
            name: "Fc24".into(),
            category: sepika_core::model::MaterialCategory::Concrete,
            concrete_class: sepika_core::units::ConcreteClass::Normal,
            young: 23000.0,
            poisson: 0.2,
            density: 2.4e-9,
            shear: None,
            fc: Some(24.0),
            fy: None,
            approved_rebar: Default::default(),
            strength_factor: None,
        });
    fresh(&mut app);
    let original = snapshot(&app);
    for text in ["NaN", "abc"] {
        edit_cell(&ctx, &mut app, Fc, text);
        assert_eq!(snapshot(&app), original);
    }
    edit_cell(&ctx, &mut app, Young, "20000");
    assert_eq!(snapshot(&app), original);
    edit_cell(&ctx, &mut app, Fc, "");
    assert_eq!(app.session.core.model.materials[0].fc, None);
    let clear = rmp_serde::to_vec_named(&app.session.core.model).unwrap();
    app.session
        .core
        .scoped
        .undo
        .undo(&mut app.session.core.model);
    assert_eq!(
        rmp_serde::to_vec_named(&app.session.core.model).unwrap(),
        original.0
    );
    app.session
        .core
        .scoped
        .undo
        .redo(&mut app.session.core.model);
    assert_eq!(
        rmp_serde::to_vec_named(&app.session.core.model).unwrap(),
        clear
    );
    app.session.core.model.materials[0].concrete_class =
        sepika_core::units::ConcreteClass::UserDefined;
    edit_cell(&ctx, &mut app, Young, "20000");
    assert_eq!(app.session.core.model.materials[0].young, 20000.0);
}

#[test]
fn issue546_real_pending_text_edit_rechecks_deletion_and_category_change() {
    use sepika_edit::MaterialField::Young;
    let ctx = egui::Context::default();
    let mut app = App::default();
    material_draft(&ctx, &mut app, ["205000", "0.3", "7.85e-9", "", "", ""]);
    click_text(&ctx, &mut app, true, "+ 追加", true);
    begin_cell_edit(&ctx, &mut app, Young, "203000");
    app.session.core.model.materials[0].category = sepika_core::model::MaterialCategory::Concrete;
    app.session.core.model.materials[0].concrete_class = sepika_core::units::ConcreteClass::Normal;
    fresh(&mut app);
    let before = snapshot(&app);
    lose_focus(&ctx, &mut app);
    frame(&ctx, &mut app, true, vec![]);
    assert_eq!(snapshot(&app), before);
    assert!(app
        .session
        .core
        .scoped
        .last_error
        .as_ref()
        .unwrap()
        .contains("編集不可"));
    assert_eq!(
        ctx.data(|d| d.get_temp::<String>(super::materials::material_cell_id(
            sepika_core::ids::MaterialId(0),
            Young,
            app.ui.scoped.material_id_revision
        )))
        .as_deref(),
        Some("203000")
    );
    app.session.core.model.materials[0].category = sepika_core::model::MaterialCategory::Steel;
    begin_cell_edit(&ctx, &mut app, Young, "202000");
    app.session.core.model.materials.clear();
    fresh(&mut app);
    let before = snapshot(&app);
    lose_focus(&ctx, &mut app);
    assert_eq!(snapshot(&app), before);
    assert!(app
        .session
        .core
        .scoped
        .last_error
        .as_ref()
        .unwrap()
        .contains("参照不明"));
    assert_eq!(
        ctx.data(|d| d.get_temp::<String>(super::materials::material_cell_id(
            sepika_core::ids::MaterialId(0),
            Young,
            app.ui.scoped.material_id_revision
        )))
        .as_deref(),
        Some("202000")
    );
}

#[test]
fn issue546_real_signed_zero_changes_all_fields_with_undo_redo() {
    use sepika_edit::MaterialField::*;
    let ctx = egui::Context::default();
    let mut app = App::default();
    select_rebar_for_direct_add(&ctx);
    material_draft(&ctx, &mut app, ["0", "0", "0", "0", "0", "0"]);
    click_text(&ctx, &mut app, true, "+ 追加", true);
    for field in [Young, Poisson, Density, Fc, Fy, StrengthFactor] {
        for text in ["-0", "+0"] {
            let before = rmp_serde::to_vec_named(&app.session.core.model).unwrap();
            let revision = app.session.core.scoped.undo.revision();
            edit_cell(&ctx, &mut app, field, text);
            let expected = if text == "-0" { -0.0f64 } else { 0.0 };
            assert_eq!(
                material_value(&app, field).unwrap().to_bits(),
                expected.to_bits()
            );
            assert_eq!(app.session.core.scoped.undo.revision(), revision + 1);
            let after = rmp_serde::to_vec_named(&app.session.core.model).unwrap();
            assert_ne!(after, before);
            app.undo_action();
            assert_eq!(
                rmp_serde::to_vec_named(&app.session.core.model).unwrap(),
                before
            );
            app.redo_action();
            assert_eq!(
                rmp_serde::to_vec_named(&app.session.core.model).unwrap(),
                after
            );
        }
        fresh(&mut app);
        let before = snapshot(&app);
        edit_cell(&ctx, &mut app, field, " 0.0e0 ");
        assert_eq!(snapshot(&app), before);
    }
}

#[test]
fn issue546_real_id_reassignment_never_applies_an_old_draft_to_another_material() {
    use sepika_core::ids::MaterialId;
    use sepika_edit::{DeleteMaterial, MaterialField::Young};
    for (target, deleted) in [(0u32, 0u32), (1, 0)] {
        let ctx = egui::Context::default();
        let mut app = App::default();
        for (name, young) in [("A", "100"), ("B", "200"), ("C", "300")] {
            material_draft(&ctx, &mut app, [young, "0.3", "7.85e-9", "", "", ""]);
            ctx.data_mut(|d| {
                let id = egui::Id::new("material_custom_draft");
                let mut draft = d.get_temp::<[String; 7]>(id).unwrap();
                draft[0] = name.into();
                d.insert_temp(id, draft);
            });
            click_text(&ctx, &mut app, true, "+ 追加", true);
        }
        let old_cell = super::materials::material_cell_id(
            MaterialId(target),
            Young,
            app.ui.scoped.material_id_revision,
        );
        begin_material_cell_edit(&ctx, &mut app, MaterialId(target), Young, "150");
        assert!(app.apply_model_edit(Box::new(DeleteMaterial {
            id: MaterialId(deleted)
        })));
        fresh(&mut app);
        let before = snapshot(&app);
        lose_focus(&ctx, &mut app);
        frame(&ctx, &mut app, true, vec![]);
        assert_eq!(snapshot(&app), before);
        assert!(app
            .session
            .core
            .scoped
            .last_error
            .as_ref()
            .unwrap()
            .contains("参照不明"));
        assert_eq!(
            ctx.data(|d| d.get_temp::<String>(old_cell)).as_deref(),
            Some("150")
        );
        assert_eq!(
            ctx.data(|d| d.get_temp::<bool>(old_cell.with("changed"))),
            Some(true)
        );
        assert_eq!(app.session.core.model.materials[0].young, 200.0);
        assert_eq!(app.session.core.model.materials[1].young, 300.0);
        app.undo_action();
        frame(&ctx, &mut app, true, vec![]);
        fresh(&mut app);
        let before = snapshot(&app);
        lose_focus(&ctx, &mut app);
        assert_eq!(snapshot(&app), before);
        assert!(app.session.core.scoped.undo.can_redo());
        app.redo_action();
        frame(&ctx, &mut app, true, vec![]);
        assert_eq!(app.session.core.model.materials[0].young, 200.0);
        assert_eq!(app.session.core.model.materials[1].young, 300.0);
        begin_material_cell_edit(&ctx, &mut app, MaterialId(0), Young, "250");
        lose_focus(&ctx, &mut app);
        assert_eq!(app.session.core.model.materials[0].young, 250.0);
        assert_eq!(app.session.core.model.materials[1].young, 300.0);
    }
}

#[test]
fn issue546_real_model_switch_discards_material_inputs_only() {
    use sepika_core::ids::MaterialId;
    use sepika_edit::{DeleteMaterial, MaterialField::Young};
    for (new_model, id_change) in [(false, false), (false, true), (true, false), (true, true)] {
        for draft in ["abc", "150"] {
            let ctx = egui::Context::default();
            let mut app = App::default();
            let mut old = crate::sample::portal_frame();
            old.materials[0].young = 100.0;
            old.materials.push(old.materials[0].clone());
            old.materials.last_mut().unwrap().id = MaterialId(old.materials.len() as u32 - 1);
            assert!(app.load_model(old));
            begin_cell_edit(&ctx, &mut app, Young, "abc");
            lose_focus(&ctx, &mut app);
            let original = super::materials::material_cell_id(MaterialId(0), Young, 0);
            if id_change {
                let last = MaterialId(app.session.core.model.materials.len() as u32 - 1);
                assert!(app.apply_model_edit(Box::new(DeleteMaterial { id: last })));
            }
            begin_cell_edit(&ctx, &mut app, Young, draft);
            if draft == "abc" {
                lose_focus(&ctx, &mut app);
            }
            let current = super::materials::material_cell_id(
                MaterialId(0),
                Young,
                app.ui.scoped.material_id_revision,
            );
            material_draft(&ctx, &mut app, ["123", "0.3", "1", "", "", ""]);
            let unrelated = egui::Id::new("unrelated_table_draft");
            ctx.data_mut(|d| d.insert_temp(unrelated, String::from("keep")));
            if new_model {
                assert!(app.load_model(sepika_core::Model::with_default_load_cases()));
                frame(&ctx, &mut app, true, vec![]);
                material_draft(&ctx, &mut app, ["200", "0.3", "1", "", "", ""]);
                click_text(&ctx, &mut app, true, "+ 追加", true);
            } else {
                let mut replacement = crate::sample::portal_frame();
                replacement.materials[0].young = 200.0;
                assert!(app.load_model(replacement));
            }
            let before = snapshot(&app);
            lose_focus(&ctx, &mut app);
            frame(&ctx, &mut app, true, vec![]);
            assert_eq!(snapshot(&app), before);
            assert_eq!(app.session.core.model.materials[0].young, 200.0);
            for cell in [original, current] {
                assert!(ctx.data(|d| d.get_temp::<String>(cell)).is_none());
                assert!(ctx
                    .data(|d| d.get_temp::<bool>(cell.with("changed")))
                    .is_none());
            }
            assert_eq!(
                ctx.data(|d| d.get_temp::<String>(unrelated)).as_deref(),
                Some("keep")
            );
            begin_cell_edit(&ctx, &mut app, Young, "250");
            lose_focus(&ctx, &mut app);
            assert_eq!(app.session.core.model.materials[0].young, 250.0);
        }
    }
}

#[test]
fn issue546_real_unchanged_blur_tracks_undo_redo_and_other_edits() {
    use sepika_core::ids::MaterialId;
    use sepika_edit::{MaterialField::Young, SetMaterialField};
    let ctx = egui::Context::default();
    let mut app = App::default();
    material_draft(&ctx, &mut app, ["205000", "0.3", "1", "", "", ""]);
    click_text(&ctx, &mut app, true, "+ 追加", true);
    edit_cell(&ctx, &mut app, Young, "204000");
    for expected in [205000.0, 204000.0, 203000.0] {
        let id = super::materials::material_cell_id(
            MaterialId(0),
            Young,
            app.ui.scoped.material_id_revision,
        );
        frame(&ctx, &mut app, true, vec![]);
        let pos = ctx.read_response(id).unwrap().rect.center();
        for pressed in [true, false] {
            frame(
                &ctx,
                &mut app,
                true,
                vec![
                    egui::Event::PointerMoved(pos),
                    egui::Event::PointerButton {
                        pos,
                        button: egui::PointerButton::Primary,
                        pressed,
                        modifiers: egui::Modifiers::NONE,
                    },
                ],
            );
        }
        let before = snapshot(&app);
        lose_focus(&ctx, &mut app);
        assert_eq!(snapshot(&app), before);
        assert!(ctx.data(|d| d.get_temp::<String>(id)).is_none());
        match expected as u32 {
            205000 => app.undo_action(),
            204000 => app.redo_action(),
            _ => assert!(app.apply_model_edit(Box::new(SetMaterialField {
                id: MaterialId(0),
                field: Young,
                value: Some(expected),
            }))),
        }
        assert_eq!(app.session.core.model.materials[0].young, expected);
        let out = frame(&ctx, &mut app, true, vec![]);
        let rect = ctx.read_response(id).unwrap().rect;
        assert!(
            out.shapes.iter().any(|shape| match &shape.shape {
                egui::epaint::Shape::Text(text) =>
                    text.galley.job.text == expected.to_string()
                        && rect.intersects(text.visual_bounding_rect()),
                _ => false,
            }),
            "current model value must be displayed"
        );
    }
    edit_cell(&ctx, &mut app, Young, "abc");
    let id = super::materials::material_cell_id(
        MaterialId(0),
        Young,
        app.ui.scoped.material_id_revision,
    );
    let before = snapshot(&app);
    frame(&ctx, &mut app, true, vec![]);
    let pos = ctx.read_response(id).unwrap().rect.center();
    for pressed in [true, false] {
        frame(
            &ctx,
            &mut app,
            true,
            vec![egui::Event::PointerButton {
                pos,
                button: egui::PointerButton::Primary,
                pressed,
                modifiers: egui::Modifiers::NONE,
            }],
        );
    }
    lose_focus(&ctx, &mut app);
    assert_eq!(snapshot(&app), before);
    assert_eq!(
        ctx.data(|d| d.get_temp::<String>(id)).as_deref(),
        Some("abc")
    );
}

#[test]
fn issue546_real_nonfinite_repair_undo_redo_restores_original_model() {
    use sepika_edit::MaterialField::*;
    for field in [Young, Poisson, Density, Fc, Fy, StrengthFactor] {
        for old in [
            f64::from_bits(0x7ff8_0000_0000_0123),
            f64::INFINITY,
            f64::NEG_INFINITY,
        ] {
            let ctx = egui::Context::default();
            let mut app = App::default();
            app.session
                .core
                .model
                .materials
                .push(sepika_core::model::Material {
                    id: sepika_core::ids::MaterialId(0),
                    name: "Fc24".into(),
                    category: sepika_core::model::MaterialCategory::Concrete,
                    concrete_class: sepika_core::units::ConcreteClass::Normal,
                    young: 23000.0,
                    poisson: 0.2,
                    density: 2.4e-9,
                    shear: None,
                    fc: Some(24.0),
                    fy: None,
                    approved_rebar: Default::default(),
                    strength_factor: None,
                });
            app.session.core.model.materials[0].concrete_class =
                sepika_core::units::ConcreteClass::UserDefined;
            let m = &mut app.session.core.model.materials[0];
            match field {
                Young => m.young = old,
                Poisson => m.poisson = old,
                Density => m.density = old,
                Fc => m.fc = Some(old),
                Fy => m.fy = Some(old),
                StrengthFactor => m.strength_factor = Some(old),
                LongTermF => m.approved_rebar.long_term_n_mm2 = Some(old),
                ShortTermF => m.approved_rebar.short_term_n_mm2 = Some(old),
            }
            let before = rmp_serde::to_vec_named(&app.session.core.model).unwrap();
            edit_cell(&ctx, &mut app, field, "204000");
            assert_eq!(material_value(&app, field), Some(204000.0));
            let after = rmp_serde::to_vec_named(&app.session.core.model).unwrap();
            app.undo_action();
            assert_eq!(
                rmp_serde::to_vec_named(&app.session.core.model).unwrap(),
                before
            );
            assert_eq!(
                material_value(&app, field).unwrap().to_bits(),
                old.to_bits()
            );
            app.redo_action();
            assert_eq!(
                rmp_serde::to_vec_named(&app.session.core.model).unwrap(),
                after
            );
            if field == Density {
                app.session.core.model.materials[0].young = f64::NAN;
            } else {
                app.session.core.model.materials[0].density = f64::NAN;
            }
            fresh(&mut app);
            let unchanged = snapshot(&app);
            edit_cell(&ctx, &mut app, field, " 2.04e5 ");
            assert_eq!(snapshot(&app), unchanged);
        }
    }
}
