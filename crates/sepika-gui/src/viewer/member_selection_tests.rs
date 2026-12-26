use super::*;
use sepika_core::ids::{ElemId, StoryId};

fn frame(ctx: &egui::Context, app: &mut App, events: Vec<egui::Event>) -> egui::FullOutput {
    ctx.run_ui(
        egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                egui::vec2(1280.0, 800.0),
            )),
            events,
            ..Default::default()
        },
        |ui| viewer_panel(ui, app),
    )
}

fn click(ctx: &egui::Context, app: &mut App, pos: egui::Pos2) {
    for pressed in [true, false] {
        frame(
            ctx,
            app,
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

fn highlighted(output: &egui::FullOutput) -> bool {
    output.shapes.iter().any(|shape| match &shape.shape {
        egui::Shape::LineSegment { stroke, .. } => {
            [theme::VIEW_HOVER_STROKE, theme::VIEW_SELECTED_STROKE].contains(stroke)
        }
        egui::Shape::Path(path) => [theme::VIEW_HOVER_STROKE, theme::VIEW_SELECTED_STROKE]
            .iter()
            .any(|stroke| {
                path.stroke.color == egui::epaint::ColorMode::Solid(stroke.color)
                    && path.stroke.width == stroke.width
            }),
        _ => false,
    })
}

#[test]
fn hover_and_click_share_visible_solid_face_and_leave_model_history_unchanged() {
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.ui.view.show_sections = true;
    app.ui.view.camera.zoom = 12.0;
    let ctx = egui::Context::default();
    frame(&ctx, &mut app, vec![]);
    let output = frame(&ctx, &mut app, vec![]);
    let face = output
        .shapes
        .iter()
        .find_map(|shape| match &shape.shape {
            egui::Shape::Path(path)
                if path.points.len() == 4 && path.fill != egui::Color32::TRANSPARENT =>
            {
                let center = path
                    .points
                    .iter()
                    .map(|p| p.to_vec2())
                    .fold(egui::Vec2::ZERO, |a, b| a + b)
                    / 4.0;
                (shape.clip_rect.contains(center.to_pos2()) && center.x > 400.0 && center.x < 850.0)
                    .then_some(center.to_pos2())
            }
            _ => None,
        })
        .expect("描画された梁の面");
    let hover = frame(&ctx, &mut app, vec![egui::Event::PointerMoved(face)]);
    assert!(highlighted(&hover));
    assert!(app.ui.scoped.selection.members().is_empty());
    let model = serde_json::to_value(&app.session.core.model).unwrap();
    let undo = (
        app.session.core.scoped.undo.can_undo(),
        app.session.core.scoped.undo.revision(),
    );
    let staleness = format!("{:?}", app.session.core.scoped.staleness);
    click(&ctx, &mut app, face);
    assert_eq!(app.ui.scoped.selection.active_member(), Some(ElemId(2)));
    assert_eq!(
        serde_json::to_value(&app.session.core.model).unwrap(),
        model
    );
    assert_eq!(
        (
            app.session.core.scoped.undo.can_undo(),
            app.session.core.scoped.undo.revision()
        ),
        undo
    );
    assert_eq!(
        format!("{:?}", app.session.core.scoped.staleness),
        staleness
    );
    click(&ctx, &mut app, egui::pos2(1200.0, 740.0));
    assert!(app.ui.scoped.selection.members().is_empty());
}

#[test]
fn hidden_selected_members_keep_shared_selection_and_regain_highlight_when_shown() {
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.select_members(vec![ElemId(0), ElemId(2)], Some(ElemId(2)));
    let ctx = egui::Context::default();
    frame(&ctx, &mut app, vec![]);
    assert!(highlighted(&frame(&ctx, &mut app, vec![])));
    app.ui.view.frame_target = Some(sepika_core::frame::FrameTarget::Story(StoryId(0)));
    assert!(!highlighted(&frame(&ctx, &mut app, vec![])));
    assert_eq!(app.ui.scoped.selection.members(), &[ElemId(0), ElemId(2)]);
    app.ui.view.frame_target = None;
    assert!(highlighted(&frame(&ctx, &mut app, vec![])));
    app.ui.view.view_mode = ViewMode::LumpedMode;
    app.ui.view.lumped_show_frame = false;
    assert!(!highlighted(&frame(&ctx, &mut app, vec![])));
    assert_eq!(app.ui.scoped.selection.members(), &[ElemId(0), ElemId(2)]);
}

fn beam_point(output: &egui::FullOutput) -> egui::Pos2 {
    output
        .shapes
        .iter()
        .filter_map(|shape| match &shape.shape {
            egui::Shape::LineSegment { points, stroke }
                if stroke.color == theme::GRAY_700 && stroke.width == 2.0 =>
            {
                Some(*points)
            }
            _ => None,
        })
        .max_by(|a, b| a[0].distance(a[1]).total_cmp(&b[0].distance(b[1])))
        .map(|ends| ends[0].lerp(ends[1], 0.5))
        .expect("通常の梁本体線")
}

#[test]
fn dedicated_creation_does_not_receive_normal_member_hover_or_click() {
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    let ctx = egui::Context::default();
    frame(&ctx, &mut app, vec![]);
    let point = beam_point(&frame(&ctx, &mut app, vec![]));
    assert!(highlighted(&frame(
        &ctx,
        &mut app,
        vec![egui::Event::PointerMoved(point)]
    )));
    app.ui.scoped.beam_draw_mode = true;
    assert!(!highlighted(&frame(
        &ctx,
        &mut app,
        vec![egui::Event::PointerMoved(point)]
    )));
    click(&ctx, &mut app, point);
    assert!(app.ui.scoped.selection.members().is_empty());
    assert!(app.ui.scoped.beam_draw_first.is_none());
}

#[test]
fn viewcube_has_input_priority_over_a_member_behind_it() {
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    let ctx = egui::Context::default();
    frame(&ctx, &mut app, vec![]);
    let output = frame(&ctx, &mut app, vec![]);
    let point = beam_point(&output);
    let rect = output
        .shapes
        .iter()
        .find_map(|shape| match &shape.shape {
            egui::Shape::Rect(r) if r.fill == theme::VIEW_3D_BG => Some(r.rect),
            _ => None,
        })
        .unwrap();
    let cube_point = egui::pos2(rect.max.x - 55.0, rect.min.y + 40.0);
    app.ui.view.camera.pan = [(cube_point - point).x, (cube_point - point).y];
    let out = frame(&ctx, &mut app, vec![egui::Event::PointerMoved(cube_point)]);
    assert!(!highlighted(&out));
    let before = app.ui.view.camera.rot;
    click(&ctx, &mut app, cube_point);
    assert!(app.ui.scoped.selection.members().is_empty());
    assert_ne!(app.ui.view.camera.rot, before);
}

#[test]
fn foreground_window_and_popup_block_member_hover_and_click_behind_them() {
    for order in [egui::Order::Middle, egui::Order::Foreground] {
        let mut app = App::default();
        app.load_model(crate::sample::portal_frame());
        let ctx = egui::Context::default();
        frame(&ctx, &mut app, vec![]);
        let point = beam_point(&frame(&ctx, &mut app, vec![]));
        let mut front_clicked = false;
        for pressed in [None, None, None, Some(true), Some(false)] {
            let mut events = vec![egui::Event::PointerMoved(point)];
            if let Some(pressed) = pressed {
                events.push(egui::Event::PointerButton {
                    pos: point,
                    button: egui::PointerButton::Primary,
                    pressed,
                    modifiers: egui::Modifiers::NONE,
                });
            }
            let output = ctx.run_ui(
                egui::RawInput {
                    screen_rect: Some(egui::Rect::from_min_size(
                        egui::Pos2::ZERO,
                        egui::vec2(1280.0, 800.0),
                    )),
                    events,
                    ..Default::default()
                },
                |ui| {
                    viewer_panel(ui, &mut app);
                    egui::Area::new(egui::Id::new("front"))
                        .order(order)
                        .fixed_pos(point - egui::vec2(60.0, 60.0))
                        .show(ui.ctx(), |ui| {
                            let (_, response) = ui.allocate_exact_size(
                                egui::vec2(200.0, 150.0),
                                egui::Sense::click(),
                            );
                            front_clicked |= response.clicked();
                        });
                },
            );
            if pressed.is_some() {
                assert!(!highlighted(&output));
            }
        }
        assert!(front_clicked);
        assert!(app.ui.scoped.selection.members().is_empty());
    }
}

#[test]
fn hinge_and_time_history_clicks_update_detail_targets_without_editing_the_model() {
    for mode in [ViewMode::Hinge, ViewMode::TimeHistory] {
        let mut app = App::default();
        app.load_model(crate::sample::portal_frame());
        app.ui.view.view_mode = mode;
        let ctx = egui::Context::default();
        frame(&ctx, &mut app, vec![]);
        let point = beam_point(&frame(&ctx, &mut app, vec![]));
        let revision = app.session.core.scoped.undo.revision();
        click(&ctx, &mut app, point);
        assert_eq!(app.ui.scoped.selection.active_member(), Some(ElemId(2)));
        assert_eq!(app.session.core.scoped.undo.revision(), revision);
        assert_eq!(app.ui.view.view_mode, mode);
        if mode == ViewMode::Hinge {
            assert_eq!(app.ui.scoped.hinge_detail_elem, Some(ElemId(2)));
        } else {
            assert_eq!(app.ui.scoped.th_detail_elem, Some(ElemId(2)));
        }
    }
}

#[test]
fn deformed_result_selection_keeps_results_and_only_editing_switches_to_rest_shape() {
    use crate::app::{ResultsBundle, StaticCaseKey, StaticKey};
    use sepika_core::ids::LoadCaseId;
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    let mut disp = vec![[0.0; 6]; 4];
    disp[2][0] = 50.0;
    disp[3][0] = 50.0;
    app.session.core.scoped.results = Some(ResultsBundle {
        statics: vec![(
            StaticCaseKey::User(LoadCaseId(0)),
            sepika_solver::statics::linear::StaticOnce {
                story_shears: None,
                story_rigidity: Vec::new(),
                wall_shares: Vec::new(),
                parallel_seismic: None,
                seismic_forces: None,
                disp,
                member_forces: vec![],
                panel_moments: vec![],
                girder_column_face_forces: Vec::new(),
                rc_column_face_forces: Vec::new(),
                support_reactions: None,
                steel_panel_column_face_forces: Vec::new(),
                steel_panel_girder_face_forces: Vec::new(),
                column_end_axial_forces: Vec::new(),
                column_end_horizontal_forces: Vec::new(),
            },
        )]
        .into(),
        ..Default::default()
    });
    app.session.core.scoped.last_static = Some(StaticKey::Case(StaticCaseKey::User(LoadCaseId(0))));
    app.ui.view.view_mode = ViewMode::Deformed;
    app.ui.view.show_beam_interpolation = false;
    let saved = bincode::serialize(&app.session.core.scoped.results).unwrap();
    let revision = app.session.core.scoped.undo.revision();
    let ctx = egui::Context::default();
    frame(&ctx, &mut app, vec![]);
    let output = frame(&ctx, &mut app, vec![]);
    let point = output
        .shapes
        .iter()
        .filter_map(|shape| match &shape.shape {
            egui::Shape::LineSegment { points, stroke }
                if stroke.color == theme::HILITE_PURPLE && stroke.width == 2.0 =>
            {
                Some(*points)
            }
            _ => None,
        })
        .max_by(|a, b| a[0].distance(a[1]).total_cmp(&b[0].distance(b[1])))
        .map(|ends| ends[0].lerp(ends[1], 0.5))
        .unwrap();
    click(&ctx, &mut app, point);
    assert_eq!(app.ui.scoped.selection.active_member(), Some(ElemId(2)));
    assert_eq!(app.ui.view.view_mode, ViewMode::Deformed);
    assert_eq!(
        bincode::serialize(&app.session.core.scoped.results).unwrap(),
        saved
    );
    assert_eq!(app.session.core.scoped.undo.revision(), revision);
    app.ui.scoped.beam_draw_mode = true;
    frame(&ctx, &mut app, vec![]);
    assert_eq!(app.ui.view.view_mode, ViewMode::Shape);
    assert_eq!(
        bincode::serialize(&app.session.core.scoped.results).unwrap(),
        saved
    );
}

fn state_lines(output: &egui::FullOutput) -> Vec<([egui::Pos2; 2], egui::Stroke)> {
    output
        .shapes
        .iter()
        .filter_map(|shape| match shape.shape {
            egui::Shape::LineSegment { points, stroke }
                if stroke.width >= 6.0
                    && [theme::BLUE_500, theme::HILITE_PURPLE].contains(&stroke.color) =>
            {
                Some((points, stroke))
            }
            _ => None,
        })
        .collect()
}

#[test]
fn hover_is_temporary_and_selection_has_priority_for_each_visible_member() {
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    let ctx = egui::Context::default();
    frame(&ctx, &mut app, vec![]);
    let normal = frame(&ctx, &mut app, vec![]);
    let point = beam_point(&normal);
    assert!(state_lines(&normal).is_empty());
    let hover = frame(&ctx, &mut app, vec![egui::Event::PointerMoved(point)]);
    assert_eq!(state_lines(&hover).len(), 1);
    assert_eq!(state_lines(&hover)[0].1, theme::VIEW_HOVER_STROKE);
    assert!(state_lines(&frame(&ctx, &mut app, vec![egui::Event::PointerGone])).is_empty());
    app.select_members(vec![ElemId(0), ElemId(2)], Some(ElemId(2)));
    let selected = state_lines(&frame(&ctx, &mut app, vec![]));
    assert_eq!(selected.len(), 2);
    assert!(selected
        .iter()
        .all(|(_, stroke)| *stroke == theme::VIEW_SELECTED_STROKE));
    assert_eq!(
        state_lines(&frame(
            &ctx,
            &mut app,
            vec![egui::Event::PointerMoved(point)]
        )),
        selected
    );
    assert_eq!(
        state_lines(&frame(&ctx, &mut app, vec![egui::Event::PointerGone])),
        selected
    );
}

#[test]
fn check_ratio_colors_are_painted_over_hover_and_selection_without_changing_results() {
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.run_linear_static(sepika_core::ids::LoadCaseId(0));
    assert!(app.current_design_results().is_some());
    app.ui.view.view_mode = ViewMode::CheckRatio;
    let saved = bincode::serialize(&app.session.core.scoped.results).unwrap();
    let ctx = egui::Context::default();
    frame(&ctx, &mut app, vec![]);
    let normal = frame(&ctx, &mut app, vec![]);
    let point = beam_point(&normal);
    let colors = |output: &egui::FullOutput| {
        output
            .shapes
            .iter()
            .filter_map(|shape| match shape.shape {
                egui::Shape::LineSegment { points, stroke }
                    if stroke.width == 4.0 || stroke.width == 5.0 =>
                {
                    Some((points, stroke))
                }
                _ => None,
            })
            .collect::<Vec<_>>()
    };
    let expected = colors(&normal);
    assert_eq!(expected.len(), 3);
    for selected in [false, true] {
        if selected {
            app.select_member(ElemId(2));
        }
        let output = frame(&ctx, &mut app, vec![egui::Event::PointerMoved(point)]);
        assert_eq!(colors(&output), expected);
        let state_index = output.shapes.iter().position(|shape| matches!(shape.shape, egui::Shape::LineSegment { stroke, .. } if stroke.width >= 8.0)).unwrap();
        let result_index = output.shapes.iter().position(|shape| matches!(shape.shape, egui::Shape::LineSegment { stroke, .. } if stroke.width == 4.0 || stroke.width == 5.0)).unwrap();
        assert!(state_index < result_index);
    }
    assert_eq!(
        bincode::serialize(&app.session.core.scoped.results).unwrap(),
        saved
    );
}

#[test]
fn secondary_member_click_follows_display_offsets_and_shows_its_properties() {
    use sepika_core::{ids::*, model::*};
    for kind in [SecondaryMemberKind::Beam, SecondaryMemberKind::Post] {
        let mut app = App::default();
        let mut model = crate::sample::portal_frame();
        let mut section = model.sections[usize::from(kind == SecondaryMemberKind::Beam)].clone();
        section.id = SectionId(2);
        section.name = kind.section_use().label().into();
        section.frame_use = Some(kind.section_use());
        model.sections.push(section);
        let member = SecondaryMember {
            id: SecondaryMemberId(0),
            kind,
            ends: SecondaryMemberEnds::Supported([0.25, 0.75].map(|position| {
                SecondaryMemberAnchor {
                    support: SupportMemberId::Primary(if kind == SecondaryMemberKind::Beam {
                        ElemId(2)
                    } else {
                        ElemId(0)
                    }),
                    position,
                }
            })),
            section: Some(SectionId(2)),
            name: "選択小梁".into(),
            ..Default::default()
        };
        if kind == SecondaryMemberKind::Beam {
            model.unassigned_beams.push(member);
        } else {
            model.unassigned_posts.push(member);
        }
        assert!(app.load_model(model));
        let ctx = egui::Context::default();
        let secondary_line = |output: &egui::FullOutput| {
            output
                .shapes
                .iter()
                .find_map(|shape| match &shape.shape {
                    egui::Shape::LineSegment { points, stroke }
                        if stroke.color == theme::SECONDARY_AMBER && stroke.width == 1.5 =>
                    {
                        Some(*points)
                    }
                    _ => None,
                })
                .expect("小梁の表示材軸")
        };
        frame(&ctx, &mut app, vec![]);
        let before = secondary_line(&frame(&ctx, &mut app, vec![]));
        click(&ctx, &mut app, before[0].lerp(before[1], 0.5));
        assert_eq!(
            app.ui.scoped.selection.active_secondary_member(),
            Some(SecondaryMemberId(0))
        );
        assert!(
            app.apply_model_edit(Box::new(sepika_edit::SetMemberEndOffsets {
                member: SupportMemberId::Secondary(SecondaryMemberId(0)),
                value: [[0.0, 1000.0, 600.0]; 2]
            }))
        );
        let after = secondary_line(&frame(&ctx, &mut app, vec![]));
        assert_ne!(before, after);
        let connection_count = |output: &egui::FullOutput| {
            output.shapes.iter().filter(|shape| matches!(&shape.shape,egui::Shape::LineSegment { stroke,.. } if stroke.color == theme::SECONDARY_AMBER && stroke.width == 1.5)).count()
        };
        app.ui.view.show_offset_connections = true;
        let shown = frame(&ctx, &mut app, vec![]);
        app.ui.view.show_offset_connections = false;
        let hidden = frame(&ctx, &mut app, vec![]);
        assert!(connection_count(&shown) > connection_count(&hidden));
        assert_eq!(secondary_line(&shown), secondary_line(&hidden));
        app.ui.view.show_offset_connections = true;
        let model = bincode::serialize(&app.session.core.model).unwrap();
        let revision = app.session.core.scoped.undo.revision();
        click(&ctx, &mut app, before[0].lerp(before[1], 0.5));
        assert_ne!(
            app.ui.scoped.selection.active_secondary_member(),
            Some(SecondaryMemberId(0))
        );
        click(&ctx, &mut app, after[0].lerp(after[1], 0.5));
        assert_eq!(
            app.ui.scoped.selection.active_secondary_member(),
            Some(SecondaryMemberId(0))
        );
        let selected = frame(&ctx, &mut app, vec![]);
        assert!(selected.shapes.iter().any(|shape| matches!(&shape.shape, egui::Shape::LineSegment { points, stroke } if points == &after && *stroke == theme::VIEW_SELECTED_STROKE)));
        let properties = ctx.run_ui(Default::default(), |ui| app.inspector_panel(ui));
        let labels = properties
            .shapes
            .iter()
            .filter_map(|shape| match &shape.shape {
                egui::Shape::Text(text) => Some(text.galley.job.text.as_str()),
                _ => None,
            })
            .collect::<Vec<_>>();
        assert!(labels.iter().any(
            |label| label.contains(if kind == SecondaryMemberKind::Beam {
                "小梁 ID: 0"
            } else {
                "間柱 ID: 0"
            })
        ));
        assert!(labels.iter().any(|label| label.contains("選択小梁")));
        assert!(labels.iter().any(|label| label.contains("XYZ偏心")));
        assert_eq!(bincode::serialize(&app.session.core.model).unwrap(), model);
        assert_eq!(app.session.core.scoped.undo.revision(), revision);
    }
}

#[test]
fn eccentric_deformed_curve_selection_reuses_the_rendered_physical_curve() {
    use crate::app::{ResultsBundle, StaticCaseKey, StaticKey};
    use sepika_core::ids::LoadCaseId;
    let mut app = App::default();
    let mut model = crate::sample::portal_frame();
    model.elements[2].end_offsets_mm = [[0.0, 1000.0, 0.0]; 2];
    app.load_model(model);
    let mut disp = vec![[0.0; 6]; 4];
    disp[2][5] = 0.001;
    disp[3][5] = -0.002;
    app.session.core.scoped.results = Some(ResultsBundle {
        statics: vec![(
            StaticCaseKey::User(LoadCaseId(0)),
            sepika_solver::statics::linear::StaticOnce {
                story_shears: None,
                story_rigidity: Vec::new(),
                wall_shares: Vec::new(),
                parallel_seismic: None,
                seismic_forces: None,
                disp,
                member_forces: vec![],
                panel_moments: vec![],
                girder_column_face_forces: Vec::new(),
                rc_column_face_forces: Vec::new(),
                support_reactions: None,
                steel_panel_column_face_forces: Vec::new(),
                steel_panel_girder_face_forces: Vec::new(),
                column_end_axial_forces: Vec::new(),
                column_end_horizontal_forces: Vec::new(),
            },
        )]
        .into(),
        ..Default::default()
    });
    app.session.core.scoped.last_static = Some(StaticKey::Case(StaticCaseKey::User(LoadCaseId(0))));
    app.ui.view.view_mode = ViewMode::Deformed;
    app.ui.view.show_beam_interpolation = true;
    app.ui.view.fixed_deform_scale = Some(10.0);
    let ctx = egui::Context::default();
    frame(&ctx, &mut app, vec![]);
    let output = frame(&ctx, &mut app, vec![]);
    let curve = output
        .shapes
        .iter()
        .filter_map(|shape| match &shape.shape {
            egui::Shape::Path(path)
                if path.points.len() == 13
                    && path.stroke.color
                        == egui::epaint::ColorMode::Solid(theme::HILITE_PURPLE) =>
            {
                Some(path.points.clone())
            }
            _ => None,
        })
        .max_by(|a, b| a[0].distance(a[12]).total_cmp(&b[0].distance(b[12])))
        .unwrap();
    let results = bincode::serialize(&app.session.core.scoped.results).unwrap();
    click(&ctx, &mut app, curve[6]);
    assert_eq!(app.ui.scoped.selection.active_member(), Some(ElemId(2)));
    let selected = frame(&ctx, &mut app, vec![]);
    assert!(selected.shapes.iter().any(|shape| matches!(&shape.shape, egui::Shape::Path(path) if path.points == curve && path.stroke.width == theme::VIEW_SELECTED_STROKE.width)));
    assert_eq!(
        bincode::serialize(&app.session.core.scoped.results).unwrap(),
        results
    );
}

#[test]
fn xyz_brace_visible_axis_is_selectable_and_rigid_arm_toggle_preserves_body() {
    let mut app = App::default();
    let mut model = crate::sample::portal_frame();
    model.elements[2].kind = sepika_core::model::ElementKind::Brace;
    model.sections[1].frame_use = Some(sepika_core::model::FrameSectionUse::Brace);
    model.elements[2].end_offsets_mm = [[0.0, 0.0, 500.0]; 2];
    app.load_model(model);
    app.ui.view.show_sections = false;
    let ctx = egui::Context::default();
    frame(&ctx, &mut app, vec![]);
    let shown = frame(&ctx, &mut app, vec![]);
    let point = beam_point(&shown);
    let count = |output: &egui::FullOutput| {
        output.shapes.iter().filter(|shape| matches!(shape.shape,
        egui::Shape::LineSegment { stroke,.. } if stroke.color==theme::SECONDARY_AMBER && stroke.width==1.5)).count()
    };
    app.ui.view.show_offset_connections = false;
    let hidden = frame(&ctx, &mut app, vec![]);
    assert!(count(&shown) > count(&hidden));
    assert_eq!(point, beam_point(&hidden));
    click(&ctx, &mut app, point);
    assert_eq!(app.ui.scoped.selection.active_member(), Some(ElemId(2)));
    assert!(highlighted(&frame(&ctx, &mut app, vec![])));
}
