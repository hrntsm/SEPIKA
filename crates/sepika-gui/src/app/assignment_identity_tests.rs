use super::*;
use sepika_core as core_fixture_api;
#[path = "../../../sepika-core/tests/support/assignment_identity_model.rs"]
mod fixture;

#[test]
fn guiは除去確認キャンセルで未更新とし確認後に一undoで全入力へ戻す() {
    use sepika_core::ids::{FloorRegionId, WallRegionId};
    use sepika_core::model::SecondaryParent;
    use sepika_edit::PlaceSecondaryMember;
    for wall in [false, true] {
        let mut app = App::default();
        app.session.core.model = fixture::with_plate(wall);
        let before = app.session.core.model.clone();
        let command = || {
            let sm = fixture::divider(wall);
            Box::new(PlaceSecondaryMember {
                post_distances: None,
                parent: if wall {
                    SecondaryParent::Wall(WallRegionId(0))
                } else {
                    SecondaryParent::Floor(FloorRegionId(0))
                },
                kind: sm.kind,
                ends: sm.ends,
                section: None,
                name: String::new(),
            })
        };
        assert!(!app.apply_model_edit(command()));
        assert!(app
            .session
            .core
            .scoped
            .pending_plate_loss_edit
            .as_ref()
            .unwrap()
            .1
            .contains("0.0025"));
        fixture::assert_inputs_eq(&app.session.core.model, &before);
        assert!(app
            .session
            .apply_edits_preserving_assignments(
                vec![Box::new(sepika_edit::Noop)],
                "確認中の一括編集"
            )
            .is_err());
        assert_eq!(app.session.core.scoped.undo.revision(), 0);
        app.resolve_plate_loss_edit(false);
        fixture::assert_inputs_eq(&app.session.core.model, &before);
        assert!(!app.session.core.scoped.undo.can_undo());
        assert!(!app.apply_model_edit(command()));
        app.resolve_plate_loss_edit(true);
        assert_eq!(app.session.core.scoped.undo.revision(), 1);
        app.session
            .core
            .scoped
            .undo
            .undo(&mut app.session.core.model);
        fixture::assert_inputs_eq(&app.session.core.model, &before);
        app.session
            .core
            .scoped
            .undo
            .redo(&mut app.session.core.model);
        assert_eq!(app.session.core.model.next_secondary_member_id, 1);
    }
}

#[test]
fn guiは境界衝突の拒否理由と未更新を表示し確認待ちにも履歴にも積まない() {
    use sepika_core::ids::{FloorPlateAssignmentRegionId, FloorRegionId};
    use sepika_core::model::SecondaryParent;
    use sepika_edit::PlaceSecondaryMember;
    let mut app = App::default();
    app.session.core.model = fixture::with_plate(false);
    let mut duplicate = app.session.core.model.floor_assignment_regions.regions[0].clone();
    duplicate.id = FloorPlateAssignmentRegionId(90);
    app.session
        .core
        .model
        .floor_assignment_regions
        .regions
        .push(duplicate);
    let before = app.session.core.model.clone();
    let sm = fixture::divider(false);
    assert!(!app.apply_model_edit(Box::new(PlaceSecondaryMember {
        post_distances: None,
        parent: SecondaryParent::Floor(FloorRegionId(0)),
        kind: sm.kind,
        ends: sm.ends,
        section: None,
        name: String::new()
    })));
    let reason = app.session.core.scoped.last_error.as_ref().unwrap();
    assert!(reason.contains("境界キー"));
    assert!(reason.contains("未更新"));
    assert!(app.session.core.scoped.pending_plate_loss_edit.is_none());
    assert_eq!(app.session.core.scoped.undo.revision(), 0);
    assert!(!app.session.core.scoped.undo.can_undo());
    fixture::assert_inputs_eq(&app.session.core.model, &before);
}

#[test]
fn 主架構一覧削除と節点移動は確認前とキャンセルで未更新とし確認後の一undoで荷重を戻す() {
    use sepika_core::ids::{ElemId, NodeId};
    for wall in [false, true] {
        for move_node in [false, true]
            .into_iter()
            .filter(|move_node| wall || !move_node)
        {
            let mut app = App::default();
            app.session.core.model = fixture::with_plate(wall);
            let before = app.session.core.model.clone();
            let edit = |app: &mut App| {
                if move_node {
                    app.apply_model_edit(Box::new(sepika_edit::SetNodeCoord {
                        node: NodeId(1),
                        coord: if wall {
                            [4000., 1000., 0.]
                        } else {
                            [4000., 0., 1000.]
                        },
                    }))
                } else {
                    crate::tables::members::delete_frame_member(app, ElemId(0))
                }
            };
            assert!(!edit(&mut app));
            let message = &app
                .session
                .core
                .scoped
                .pending_plate_loss_edit
                .as_ref()
                .unwrap()
                .1;
            assert!(message.contains("0.0025"));
            assert!(message.contains(if wall { "WallPlateId(0)" } else { "SlabId(0)" }));
            fixture::assert_inputs_eq(&app.session.core.model, &before);
            assert_eq!(app.session.core.scoped.undo.revision(), 0);
            app.resolve_plate_loss_edit(false);
            fixture::assert_inputs_eq(&app.session.core.model, &before);
            assert!(!app.session.core.scoped.undo.can_undo());
            assert!(!edit(&mut app));
            app.resolve_plate_loss_edit(true);
            assert_eq!(app.session.core.scoped.undo.revision(), 1);
            assert!(
                app.session.core.model.slabs.is_empty()
                    && app.session.core.model.wall_plates.is_empty()
            );
            let after = app.session.core.model.clone();
            app.session
                .core
                .scoped
                .undo
                .undo(&mut app.session.core.model);
            fixture::assert_inputs_eq(&app.session.core.model, &before);
            app.session
                .core
                .scoped
                .undo
                .redo(&mut app.session.core.model);
            fixture::assert_inputs_eq(&app.session.core.model, &after);
        }
    }
}

#[test]
fn 節点グリッドの非平面貼付は旧版荷重を診断して未更新としguiにも理由を表示する() {
    use crate::grid::GridAdapter;
    let wall = true;
    let mut app = App::default();
    app.session.core.model = fixture::with_plate(wall);
    let before = app.session.core.model.clone();
    let mut adapter = node_grid::NodeGridAdapter {
        session: &mut app.session,
        edited: false,
    };
    let rejected = adapter
        .apply_block(&[(1, if wall { 1 } else { 2 }, "1000".into())], 0)
        .unwrap_err();
    assert!(rejected.contains("未更新"));
    assert!(!adapter.edited);
    let reason = app.session.core.scoped.undo.last_error().unwrap();
    assert!(reason.contains("0.0025"));
    assert!(reason.contains("未更新"));
    assert!(reason.contains("1 Undo"));
    fixture::assert_inputs_eq(&app.session.core.model, &before);
    assert_eq!(app.session.core.scoped.undo.revision(), 0);
    assert!(!app.session.core.scoped.undo.can_undo());
    let _ = egui::Context::default().run_ui(Default::default(), |ui| {
        crate::tables::nodes::nodes_table(ui, &mut app);
    });
    assert!(app
        .session
        .core
        .scoped
        .last_error
        .as_ref()
        .unwrap()
        .contains("0.0025"));
    fixture::assert_inputs_eq(&app.session.core.model, &before);
}

#[test]
fn gui_redo拒否は理由を表示しモデル履歴と選択を維持し正常再試行できる() {
    use sepika_core::ids::*;
    use sepika_core::model::SecondaryParent;
    use sepika_edit::PlaceSecondaryMember;
    for wall in [false, true] {
        for duplicate_plate in [false, true] {
            let mut app = App::default();
            app.session.core.model = fixture::with_plate_metadata(wall);
            super::tests::assign_zero_density_test_frame_sections(&mut app.session.core.model);
            let valid = app.session.core.model.clone();
            let sm = fixture::divider(wall);
            assert!(!app.apply_model_edit(Box::new(PlaceSecondaryMember {
                post_distances: None,
                parent: if wall {
                    SecondaryParent::Wall(WallRegionId(0))
                } else {
                    SecondaryParent::Floor(FloorRegionId(0))
                },
                kind: sm.kind,
                ends: sm.ends,
                section: None,
                name: "分割".into(),
            })));
            app.resolve_plate_loss_edit(true);
            let divided = app.session.core.model.clone();
            app.undo_action();
            fixture::assert_inputs_eq(&app.session.core.model, &valid);
            if wall {
                let mut r = app.session.core.model.wall_assignment_regions.regions[0].clone();
                r.id = WallPlateAssignmentRegionId(90);
                if duplicate_plate {
                    r.boundary[0].span[1] = 0.5;
                }
                app.session
                    .core
                    .model
                    .wall_assignment_regions
                    .regions
                    .push(r);
            } else {
                let mut r = app.session.core.model.floor_assignment_regions.regions[0].clone();
                r.id = FloorPlateAssignmentRegionId(90);
                if duplicate_plate {
                    r.boundary[0].span[1] = 0.5;
                }
                app.session
                    .core
                    .model
                    .floor_assignment_regions
                    .regions
                    .push(r);
            }
            app.select_node(NodeId(0));
            let before = app.session.core.model.clone();
            let label = app
                .session
                .core
                .scoped
                .undo
                .redo_label()
                .unwrap()
                .to_owned();
            app.redo_action();
            fixture::assert_inputs_eq(&app.session.core.model, &before);
            assert_eq!(app.session.core.scoped.undo.revision(), 2);
            assert!(!app.session.core.scoped.undo.can_undo());
            assert!(app.session.core.scoped.undo.can_redo());
            assert_eq!(
                app.session.core.scoped.undo.redo_label(),
                Some(label.as_str())
            );
            assert_eq!(app.ui.scoped.selection.nodes(), &[NodeId(0)]);
            let reason = app.session.core.scoped.last_error.as_ref().unwrap();
            assert!(reason.contains("未更新"));
            assert!(reason.contains(if duplicate_plate {
                "重複割当"
            } else {
                "境界キー"
            }));
            assert_eq!(
                Some(reason.as_str()),
                app.session.core.scoped.undo.last_error()
            );
            app.session.core.model = valid;
            app.redo_action();
            fixture::assert_inputs_eq(&app.session.core.model, &divided);
            assert_eq!(app.session.core.scoped.undo.revision(), 3);
            assert!(app.session.core.scoped.undo.last_error().is_none());
            assert!(app.session.core.scoped.last_error.is_none());
            app.undo_action();
            assert_eq!(app.session.core.scoped.undo.revision(), 4);
        }
    }
}

#[test]
fn gui_noop_redoはモデル履歴と選択を更新しない() {
    use sepika_core::ids::NodeId;
    use sepika_edit::SetNodeRestraint;
    let mut app = App::default();
    app.session.core.model = fixture::rectangle(false);
    assert!(app.session.core.scoped.undo.run(
        &mut app.session.core.model,
        Box::new(SetNodeRestraint {
            node: NodeId(0),
            restraint: sepika_core::dof::Dof6Mask::FIXED,
        })
    ));
    app.undo_action();
    app.session.core.model.nodes.clear();
    app.select_node(NodeId(1));
    let before = app.session.core.model.clone();
    let label = app
        .session
        .core
        .scoped
        .undo
        .redo_label()
        .unwrap()
        .to_owned();
    app.redo_action();
    fixture::assert_inputs_eq(&app.session.core.model, &before);
    assert_eq!(app.session.core.scoped.undo.revision(), 2);
    assert!(!app.session.core.scoped.undo.can_undo() && app.session.core.scoped.undo.can_redo());
    assert_eq!(
        app.session.core.scoped.undo.redo_label(),
        Some(label.as_str())
    );
    assert_eq!(app.ui.scoped.selection.nodes(), &[NodeId(1)]);
    assert!(app.session.core.scoped.undo.last_error().is_none());
    assert!(app.session.core.scoped.last_error.is_none());
}

#[test]
fn 床支持節点zのグリッド編集は版入力と支持idを維持し確認なしでundoできる() {
    use crate::grid::GridAdapter;
    let mut app = App::default();
    app.session.core.model = fixture::with_plate(false);
    let before = app.session.core.model.clone();
    let mut adapter = node_grid::NodeGridAdapter {
        session: &mut app.session,
        edited: false,
    };
    assert!(adapter.apply_block(&[(1, 2, "1000".into())], 0).unwrap());
    assert!(adapter.edited);
    assert_eq!(app.session.core.model.slabs, before.slabs);
    assert_eq!(
        app.session.core.model.floor_assignment_regions,
        before.floor_assignment_regions
    );
    assert!(app.session.core.scoped.pending_plate_loss_edit.is_none());
    app.undo_action();
    fixture::assert_inputs_eq(&app.session.core.model, &before);
}
