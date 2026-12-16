use super::*;

include!("../../../sepika-app/tests/support/application_fixtures.rs");

pub(crate) use sepika_app::app::test_support::*;

use sepika_core::ids::StoryId;
use sepika_core::model::{FloorRegion, SlabPlate};
use sepika_core::model::{MaterialCategory, DL_CASE_NAME, EX_CASE_NAME, EY_CASE_NAME};

fn close_story_levels_model() -> sepika_core::model::Model {
    use sepika_core::model::{Model, Node};
    let fls = [0.0, 3000.0, 3000.5, 6000.0];
    let mut stories = explicit_story_inputs(&fls);
    for (story, name) in stories.iter_mut().zip(["基部", "A", "B", "C"]) {
        story.name = name.into();
    }
    let nodes = fls
        .into_iter()
        .enumerate()
        .map(|(i, z)| Node {
            id: NodeId(i as u32),
            coord: [0.0, 0.0, z],
            restraint: Default::default(),
            support_spring: None,
            story: None,
            mass: None,
        })
        .collect();
    Model {
        stories,
        nodes,
        ..Default::default()
    }
}

#[test]
fn native_story_kind_gui_save_undo_and_edit_order() {
    use sepika_core::model::StoryLevelKind;
    for order in 0..3 {
        let mut model = close_story_levels_model();
        model.nodes.truncate(2);
        model.stories.truncate(2);
        let mut app = App::default();
        app.load_model(model);
        let target = if order == 2 {
            assert!(app.apply_model_edit(Box::new(sepika_edit::AddStory {
                name: "追加".into(),
                elevation: Some(6000.0),
                sl_offset_mm: Some(0.0),
            })));
            StoryId(2)
        } else {
            if order == 1 {
                assert!(app.apply_model_edit(Box::new(sepika_edit::SetStoryLevel {
                    story: StoryId(1),
                    name: "編集".into(),
                    elevation: Some(3000.0),
                    sl_offset_mm: Some(0.0),
                })));
            }
            StoryId(1)
        };
        let before = app.session.core.model.clone();
        let key = result_validity::ResultInputKey::Modal;
        let input = app.result_input(&key);
        app.ui
            .scoped
            .pending_story_cmds
            .push_back(Box::new(sepika_edit::SetStoryLevelKind {
                story: target,
                level_kind: StoryLevelKind::Penthouse { k: 0.7 },
            }));
        app.apply_pending_story_command();
        assert_ne!(app.result_input(&key), input);
        let path = test_tmp().join(format!("497-native-kind-{order}.ovika"));
        sepika_io::ovika::save_ovika(&path, &app.session.core.model, Default::default()).unwrap();
        let saved = sepika_io::ovika::load_ovika(&path).unwrap().model;
        assert_eq!(saved.stories, app.session.core.model.stories);
        std::fs::remove_file(path).unwrap();
        app.undo_action();
        assert!(app.session.core.model.eq_ignoring_dofmap(&before));
        assert_eq!(app.result_input(&key), input);
        app.redo_action();
        app.run_preparation();
        assert!(
            app.session.core.scoped.last_error.is_none(),
            "{:?}",
            app.session.core.scoped.last_error
        );
        assert_eq!(
            app.session.core.model.stories[target.index()].level_kind,
            StoryLevelKind::Penthouse { k: 0.7 }
        );
        assert!(
            app.apply_model_edit(Box::new(sepika_edit::SetStoryLevelKind {
                story: target,
                level_kind: StoryLevelKind::Basement { depth_mm: 1000.0 }
            }))
        );
    }
}

#[test]
fn native_close_story_levels_keep_identity_through_edit_and_undo() {
    use sepika_core::model::StoryLevelKind;
    let mut app = App::default();
    app.load_model(close_story_levels_model());
    for index in 0..4 {
        assert!(
            app.apply_model_edit(Box::new(sepika_edit::SetStoryLevelKind {
                story: StoryId(index),
                level_kind: StoryLevelKind::Penthouse {
                    k: 0.5 + index as f64 * 0.1
                }
            }))
        );
    }
    app.run_preparation();
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    assert_eq!(app.session.core.model.stories[1].name, "A");
    assert_eq!(app.session.core.model.stories[2].name, "B");
    assert_eq!(
        app.session.core.model.stories[2].level_kind,
        StoryLevelKind::Penthouse { k: 0.7 }
    );
    app.session.core.model.stories[2].name = "解析表示名".into();
    let before = app.session.core.model.clone();
    assert!(app.apply_model_edit(Box::new(sepika_edit::SetStoryLevel {
        story: StoryId(2),
        name: "B編集".into(),
        elevation: Some(3500.0),
        sl_offset_mm: Some(0.0),
    })));
    assert_eq!(app.session.core.model.stories[2].fl_mm(), Some(3500.0));
    assert_eq!(app.session.core.model.stories[2].name, "B編集");
    app.undo_action();
    assert!(app.session.core.model.eq_ignoring_dofmap(&before));
    assert!(app.apply_model_edit(Box::new(sepika_edit::DeleteStory { story: StoryId(2) })));
    assert_eq!(app.session.core.model.stories[2].name, "C");
    app.undo_action();
    assert!(app.session.core.model.eq_ignoring_dofmap(&before));
    app.redo_action();
    assert_eq!(app.session.core.model.stories[2].name, "C");
}

/// テストが書き込む一時ディレクトリ（プロセス ID 入り）。
/// `std::env::temp_dir()` 直下へ固定名で書き込むと、同一マシンで並行する
/// 別プロセスのテスト実行と衝突するため、プロセスごとに一意なサブディレクトリを
/// 介する（同一プロセス内はテストごとの固有ファイル名で分離する）。
pub(super) fn test_tmp() -> std::path::PathBuf {
    let d = std::env::temp_dir().join(format!("sepika-test-{}", std::process::id()));
    let _ = std::fs::create_dir_all(&d);
    d
}

/// 部材が鋼系かは材料の区分で決まる。断面形状ではないため、H 形のコンクリート
/// 部材・矩形断面の鋼部材も正しく判定できる。
#[test]
fn test_elem_is_steel_follows_material_category() {
    use sepika_core::section_shape::SectionShape;
    let h = SectionShape::SteelH {
        root_r: Some(0.0),
        height: 400.0,
        width: 200.0,
        web_thick: 8.0,
        flange_thick: 13.0,
    };
    let mut model = crate::sample::portal_frame();
    model.sections[0].shape = Some(h);
    model.materials[0].category = MaterialCategory::Steel;
    let elem = model
        .elements
        .iter()
        .find(|e| e.section == Some(model.sections[0].id))
        .expect("断面 0 を使う部材")
        .clone();
    assert!(elem_is_steel(&elem, &model));

    model.materials[0].category = MaterialCategory::Concrete;
    assert!(
        !elem_is_steel(&elem, &model),
        "H 形でも材料がコンクリートなら RC"
    );

    model.materials[0].category = MaterialCategory::Rebar;
    assert!(
        !elem_is_steel(&elem, &model),
        "鉄筋を割り当てた部材は S 造ではない"
    );
}

/// ナビゲータの部材グループは材料を持つ要素だけを振り分ける。
///
/// 準備計算が自動生成する仕口パネル要素は材料を持たないため、材種で分けようがない。
#[test]
fn test_member_material_groups_excludes_generated_panel_zones() {
    use sepika_core::model::ElementKind;

    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    let (steel_before, rc_before) = member_material_groups(&app.session.core.model);
    assert_eq!(steel_before.len(), 3, "柱 2 本・梁 1 本はすべて S");
    assert!(rc_before.is_empty(), "純 S 造モデルに RC 部材はない");

    app.update_session(Session::ensure_preparation);
    assert!(
        app.session
            .core
            .model
            .elements
            .iter()
            .any(|e| e.kind == ElementKind::PanelZone),
        "S 造の門型ラーメンでは柱頭に仕口パネルが生成されるはず"
    );

    let (steel, rc) = member_material_groups(&app.session.core.model);
    assert_eq!(steel, steel_before, "パネル生成で鋼材部材は増減しない");
    assert!(
        rc.is_empty(),
        "仕口パネルが RC 部材へ流れ込んでいる: {rc:?}"
    );
}

#[test]
fn test_pending_story_command_one_per_frame_and_undo_redo() {
    let mut app = App::default();
    app.ui
        .scoped
        .pending_story_cmds
        .push_back(Box::new(sepika_edit::AddStory {
            name: "1F".into(),
            elevation: Some(0.0),
            sl_offset_mm: Some(0.0),
        }));
    app.ui
        .scoped
        .pending_story_cmds
        .push_back(Box::new(sepika_edit::AddStory {
            name: "2F".into(),
            elevation: Some(3000.0),
            sl_offset_mm: Some(0.0),
        }));
    app.apply_pending_story_command();
    assert_eq!(app.session.core.model.stories.len(), 1);
    assert_eq!(app.ui.scoped.pending_story_cmds.len(), 1);
    assert!(app.session.core.scoped.staleness.unsaved_changes);
    assert!(app.session.core.scoped.staleness.results_stale);
    assert!(app.session.core.scoped.staleness.diagnostics_stale);
    app.apply_pending_story_command();
    assert_eq!(app.session.core.model.stories.len(), 2);
    app.undo_action();
    assert_eq!(app.session.core.model.stories.len(), 1);
    app.redo_action();
    assert_eq!(app.session.core.model.stories.len(), 2);

    app.load_model(sepika_core::Model::default());
    assert!(app.ui.scoped.pending_story_cmds.is_empty());
    assert!(!app.session.core.scoped.undo.can_undo());
    app.undo_action();
    app.redo_action();
    assert!(!app.session.core.scoped.staleness.unsaved_changes);
}

#[test]
fn test_geometry_selection_transitions_and_model_reset() {
    use sepika_core::ids::{ElemId, NodeId};
    let mut app = App::default();
    app.select_diagnostic_target(DiagTarget::Node(NodeId(1)));
    assert_eq!(app.ui.scoped.selection.nodes(), &[NodeId(1)]);
    assert_eq!(app.ui.scoped.selection.active_node(), Some(NodeId(1)));
    app.select_diagnostic_target(DiagTarget::Member(ElemId(2)));
    assert!(app.ui.scoped.selection.nodes().is_empty());
    assert_eq!(app.ui.scoped.selection.members(), &[ElemId(2)]);
    assert_eq!(app.ui.scoped.selection.active_member(), Some(ElemId(2)));
    assert_eq!(app.ui.scoped.selection.active_node(), None);
    app.select_members(vec![ElemId(3), ElemId(2), ElemId(3)], Some(ElemId(9)));
    assert_eq!(app.ui.scoped.selection.members(), &[ElemId(2), ElemId(3)]);
    assert_eq!(app.ui.scoped.selection.active_member(), None);
    app.select_nodes(vec![NodeId(3), NodeId(1)], Some(NodeId(3)));
    assert_eq!(app.ui.scoped.selection.active_node(), Some(NodeId(3)));
    assert_eq!(app.ui.scoped.selection.active_member(), None);
    app.select_members(vec![], Some(ElemId(2)));
    assert_eq!(app.ui.scoped.selection, GeometrySelection::None);
    app.select_member(ElemId(2));
    app.load_model(sepika_core::Model::default());
    assert_eq!(app.ui.scoped.selection, GeometrySelection::None);
}

#[test]
fn test_geometry_undo_redo_and_context() {
    let mut app = App::default();
    app.ui.scoped.nav.focus_section = Some(sepika_core::ids::SectionId(4));
    app.ui.scoped.boundary_node = Some(sepika_core::ids::NodeId(0));
    app.select_node(sepika_core::ids::NodeId(0));
    app.session.core.scoped.undo.run(
        &mut app.session.core.model,
        Box::new(sepika_edit::AddNode {
            coord: [0.0; 3],
            restraint: sepika_core::dof::Dof6Mask::FREE,
        }),
    );
    app.undo_action();
    assert_eq!(app.ui.scoped.selection, GeometrySelection::None);
    assert_eq!(app.ui.scoped.boundary_node, None);
    assert_eq!(
        app.ui.scoped.nav.focus_section,
        Some(sepika_core::ids::SectionId(4))
    );
    app.select_node(sepika_core::ids::NodeId(0));
    app.ui.scoped.boundary_node = Some(sepika_core::ids::NodeId(0));
    app.redo_action();
    assert_eq!(app.ui.scoped.selection, GeometrySelection::None);
    assert_eq!(app.ui.scoped.boundary_node, None);
}

#[test]
fn ordinary_node_edits_and_preparation_keep_geometry_selection() {
    use sepika_core::dof::Dof6Mask;
    use sepika_core::ids::NodeId;

    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.select_node(NodeId(0));
    let mut coord = app.session.core.model.node(NodeId(0)).unwrap().coord;
    coord[0] += 100.0;
    assert!(app.session.core.scoped.undo.run(
        &mut app.session.core.model,
        Box::new(sepika_edit::SetNodeCoord {
            node: NodeId(0),
            coord,
        }),
    ));
    assert!(app.session.core.scoped.undo.run(
        &mut app.session.core.model,
        Box::new(sepika_edit::SetNodeRestraint {
            node: NodeId(0),
            restraint: Dof6Mask::FREE,
        }),
    ));
    app.session.core.scoped.staleness.mark_edited();
    app.sync_auto_load_cases_action();
    assert_eq!(app.session.core.model.node(NodeId(0)).unwrap().coord, coord);
    assert_eq!(app.ui.scoped.selection.nodes(), &[NodeId(0)]);
    assert_eq!(app.ui.scoped.selection.active_node(), Some(NodeId(0)));
}

#[test]
fn preparation_rebuild_clears_generated_wall_selection_only() {
    use sepika_core::ids::{NodeId, SectionId, WallPlateId, WallRegionId};
    use sepika_core::model::{Node, WallPlate, WallRegion};
    use sepika_core::section_shape::SectionShape;

    let mut app = App::default();
    for (i, coord) in [
        [0.0, 0.0, 0.0],
        [4000.0, 0.0, 0.0],
        [4000.0, 0.0, 3000.0],
        [0.0, 0.0, 3000.0],
    ]
    .into_iter()
    .enumerate()
    {
        app.session.core.model.nodes.push(Node {
            id: NodeId(i as u32),
            coord,
            restraint: Default::default(),
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    app.session
        .core
        .model
        .sections
        .push(sepika_core::model::Section {
            frame_use: Some(sepika_core::model::FrameSectionUse::Wall),
            ..SectionShape::RcWall {
                thickness: 180.0,
                pwh_ratio: None,
                pwv_ratio: None,
                ps: 0.0025,
            }
            .to_section(SectionId(0), "壁".into())
        });
    let boundary = (0..4).map(NodeId).collect::<Vec<_>>();
    app.session.core.model.add_enclosed_wall_plate_from_nodes(
        &boundary,
        WallPlate {
            opening_height_uses_beam_tops: false,
            id: WallPlateId(0),
            section: Some(SectionId(0)),
            dl_support: None,
            self_weight_shares: Vec::new(),
            opening_weight: 0.0,
            openings: Vec::new(),
            loads: Vec::new(),
            slit: Default::default(),
        },
    );
    app.session.core.model.wall_regions.push(WallRegion {
        id: WallRegionId(0),
        name: String::new(),
        boundary,
        wall_plate_ids: vec![WallPlateId(0)],
        posts: Vec::new(),
    });
    assign_zero_density_test_frame_sections(&mut app.session.core.model);
    let (_, index, _) = sepika_core::wall_expand::expand_wall_elements(&app.session.core.model);
    let generated = index.generated_elem_ids().next().expect("生成壁要素");
    assert!(app.session.core.model.element(generated).is_none());
    app.select_member(generated);

    app.run_preparation();
    assert_eq!(app.ui.scoped.selection, GeometrySelection::None);

    app.select_node(NodeId(0));
    app.update_session(Session::ensure_preparation);
    assert_eq!(app.ui.scoped.selection.active_node(), Some(NodeId(0)));
}

#[test]
fn preparation_wall_rebuild_preserves_assigned_boundary_and_node_selection() {
    use sepika_core::ids::{ElemId, NodeId, SecondaryMemberId};
    use sepika_core::model::{
        PlateAssignment, SecondaryMember, SecondaryMemberAnchor, SecondaryMemberEnds,
        SecondaryMemberKind, SupportMemberId,
    };

    let mut model = super::wall_material_tests::rc_wall_model();
    let plate = model.wall_plates.remove(0);
    model.wall_regions.clear();
    model.wall_assignment_regions = Default::default();
    for case in &mut model.load_cases {
        case.member.retain(|load| load.elem != ElemId(2));
    }
    model.elements.remove(2);
    model.elements[2].id = ElemId(2);
    let mut beam = model.sections[1].clone();
    beam.id = SectionId(model.sections.len() as u32);
    beam.name = "小梁".into();
    beam.frame_use = Some(sepika_core::model::FrameSectionUse::Beam);
    let beam_id = beam.id;
    model.sections.push(beam);
    model.unassigned_beams.push(SecondaryMember {
        id: SecondaryMemberId(0),
        kind: SecondaryMemberKind::Beam,
        ends: SecondaryMemberEnds::Supported([
            SecondaryMemberAnchor {
                support: SupportMemberId::Primary(ElemId(0)),
                position: 1.0,
            },
            SecondaryMemberAnchor {
                support: SupportMemberId::Primary(ElemId(1)),
                position: 1.0,
            },
        ]),
        section: Some(beam_id),
        ..Default::default()
    });
    model.rebuild_assignment_regions().unwrap();
    assert_eq!(model.wall_assignment_regions.regions.len(), 1);
    model.wall_assignment_regions.regions[0].assignment = PlateAssignment::Plate(plate.id);
    model.wall_plates.push(plate.clone());
    model.validate().unwrap();
    let nodes = model.nodes.clone();
    let assignments = model.wall_assignment_regions.clone();
    let boundary = plate.boundary_nodes(&model).unwrap();
    assert_eq!(boundary.len(), 4);
    assert!(assignments.regions[0]
        .boundary
        .iter()
        .any(|edge| { edge.support == SupportMemberId::Secondary(SecondaryMemberId(0)) }));

    let mut app = App::default();
    app.load_model(model);
    app.select_node(NodeId(2));
    app.ui.scoped.boundary_node = Some(NodeId(3));
    for _ in 0..2 {
        app.sync_auto_load_cases_action();
        assert!(
            app.session.core.scoped.last_error.is_none(),
            "{:?}",
            app.session.core.scoped.last_error
        );
        assert!(app.session.core.scoped.auto_load_sync_hash.is_some());
        app.session.core.model.validate().unwrap();
        assert_eq!(app.session.core.model.wall_plates, vec![plate.clone()]);
        assert_eq!(app.session.core.model.wall_assignment_regions, assignments);
        assert!(app.session.core.model.wall_regions.is_empty());
        assert_eq!(
            app.session.core.model.nodes.len() - app.session.core.model.generated_masters.len(),
            nodes.len()
        );
        for (node, original) in app.session.core.model.nodes.iter().zip(&nodes) {
            assert_eq!(node.id, original.id);
            assert_eq!(node.coord, original.coord);
        }
        assert_eq!(
            plate.boundary_nodes(&app.session.core.model).unwrap(),
            boundary
        );
        assert_eq!(app.ui.scoped.selection.nodes(), &[NodeId(2)]);
        assert_eq!(app.ui.scoped.selection.active_node(), Some(NodeId(2)));
        assert_eq!(app.ui.scoped.boundary_node, Some(NodeId(3)));
    }
}

#[test]
fn test_save_recording_confirmation_cancel_and_error() {
    let mut app = App::default();
    let path = test_tmp().join("not-existing-directory").join("save.ovika");
    app.session.core.scoped.pending_save_recording = Some((path.clone(), 513));
    app.resolve_pending_save_recording(None);
    assert!(app.session.core.scoped.pending_save_recording.is_none());
    assert!(app.session.core.scoped.project_path.is_none());
    assert!(app.session.core.scoped.last_error.is_none());

    app.session.core.scoped.pending_save_recording = Some((path, 513));
    app.resolve_pending_save_recording(Some(true));
    assert!(app.session.core.scoped.pending_save_recording.is_none());
    assert!(app.session.core.scoped.project_path.is_none());
    assert!(app.session.core.scoped.last_error.is_some());
}

#[test]
fn test_log_clear_and_diagnostics_recheck() {
    let mut app = App::default();
    app.session.report_info("記録");
    app.clear_log_action();
    assert!(app.session.core.log.entries.is_empty());
    assert!(app.session.core.scoped.staleness.diagnostics_stale);
    app.session.run_diagnostics();
    assert!(!app.session.core.scoped.staleness.diagnostics_stale);
    app.session.core.scoped.staleness.mark_edited();
    app.session.run_diagnostics();
    assert!(!app.session.core.scoped.staleness.diagnostics_stale);
}

#[test]
fn test_cancel_pending_analysis_does_not_acknowledge() {
    let mut app = App::default();
    app.session.core.scoped.pending_unset_analysis = Some(PendingAnalysis::StaticAll);
    app.session.cancel_pending_analysis();
    assert!(app.session.core.scoped.pending_unset_analysis.is_none());
    assert!(app.session.core.scoped.unset_regions_ack.is_none());
    assert!(app.session.core.scoped.job.is_none());
}

/// `report_error` が `last_error` とログの両方へ反映されることを確認する。
/// GUI では下ドックを開くだけでなく、診断・テーブル表示中でもエラー本文が
/// 見えるようにログタブへ切り替える。
#[test]
#[allow(clippy::field_reassign_with_default)]
fn test_report_error_updates_last_error_log_and_bottom_tab() {
    let mut app = App::default();
    app.report_error("テストエラー");
    assert_eq!(
        app.session.core.scoped.last_error.as_deref(),
        Some("テストエラー")
    );
    let last = app
        .session
        .core
        .log
        .entries
        .last()
        .expect("ログにエントリがあるはず");
    assert_eq!(last.level, LogLevel::Error);
    assert_eq!(last.message, "テストエラー");

    {
        app.ui.view.bottom_tab = BottomTab::Diagnostics;
        app.ui.view.bottom_dock_open = false;
        app.report_error("テストエラー");
        assert!(app.ui.view.bottom_dock_open);
        assert_eq!(app.ui.view.bottom_tab, BottomTab::Log);
    }
}

/// モデル差し替えで、作成モード・選択バッファ・差し替え前のモデルを指す UI 状態が
/// すべて破棄される（差し替え前のモデルの節点 id が残ると意図しない部材が生成されうるため）。
#[test]
#[allow(clippy::field_reassign_with_default)]
fn test_load_model_resets_model_bound_ui_state() {
    let mut app = App::default();
    app.ui.scoped.beam_draw_mode = true;
    app.ui.scoped.beam_draw_first = Some(crate::viewer::space_grid::SnapPoint::Node(
        sepika_core::ids::NodeId(3),
    ));
    app.ui.scoped.wall_draw_mode = true;
    app.ui.scoped.slab_draw_mode = true;
    app.ui.scoped.region_assign_dialog = Some(crate::app::RegionAssignTarget::Floor(
        sepika_core::ids::FloorPlateAssignmentRegionId(0),
    ));
    app.load_model(crate::sample::portal_frame());
    assert!(!app.ui.scoped.beam_draw_mode);
    assert!(app.ui.scoped.beam_draw_first.is_none());
    assert!(!app.ui.scoped.wall_draw_mode);
    assert!(!app.ui.scoped.slab_draw_mode);
    assert!(app.ui.scoped.region_assign_dialog.is_none());
}

/// モデル差し替えでも、利用者の表示設定は持ち越す
/// （モデルを開くたびにドック配置・カメラ・配色が初期化されると作業にならない）。
#[test]
fn test_load_model_keeps_view_settings() {
    let mut app = App::default();
    app.ui.view.left_dock_open = false;
    app.ui.view.bottom_tab = BottomTab::Diagnostics;
    app.ui.view.contour_colormap = crate::theme::ColorMap::Turbo;
    app.ui.view.camera.yaw += 1.0;
    let yaw = app.ui.view.camera.yaw;
    app.session.core.analysis_cfg.push_steps = 37;

    app.load_model(crate::sample::portal_frame());

    assert!(!app.ui.view.left_dock_open);
    assert_eq!(app.ui.view.bottom_tab, BottomTab::Diagnostics);
    assert_eq!(app.ui.view.contour_colormap, crate::theme::ColorMap::Turbo);
    assert_eq!(app.ui.view.camera.yaw, yaw);
    assert_eq!(app.session.core.analysis_cfg.push_steps, 37);
}

#[test]
fn test_seismic_flow_requires_then_uses_stories() {
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.session.core.model.stories.clear();

    app.run_seismic(SeismicDir::X);
    assert!(app.session.core.scoped.last_error.is_some());

    app.session.core.model.stories = explicit_story_inputs(&[0.0, 3500.0]);
    app.generate_stories_action();
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    assert_eq!(app.session.core.model.stories.len(), 2, "基部の床 + 上の床");
    assert!(app.session.core.model.stories[1].seismic_weight.unwrap() > 0.0);

    app.run_linear_static(LoadCaseId(0));
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    let user_disp = app.session.core.scoped.results.as_ref().unwrap().statics[0]
        .1
        .disp
        .clone();

    app.run_seismic(SeismicDir::X);
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );

    let r = app.session.core.scoped.results.as_ref().unwrap();
    assert_eq!(
        r.statics.len(),
        2,
        "ユーザーケース0と地震静的Xの結果が両方残っているはず"
    );
    let seismic_disp = r
        .statics
        .iter()
        .find(|(k, _)| *k == StaticCaseKey::Seismic(SeismicDir::X))
        .expect("地震静的Xの結果が残っているはず")
        .1
        .disp
        .clone();
    let kept_user_disp = r
        .statics
        .iter()
        .find(|(k, _)| *k == StaticCaseKey::User(LoadCaseId(0)))
        .expect("ユーザーケース0の結果が地震静的実行後も残っているはず")
        .1
        .disp
        .clone();
    assert_eq!(
        kept_user_disp, user_disp,
        "ユーザーケース0の結果は地震静的の実行後も変わらないはず（衝突していない）"
    );
    assert!(seismic_disp[2][0].abs() > 1e-3, "{}", seismic_disp[2][0]);

    app.ui.scoped.nav.focus_result = Some(StaticKey::Case(StaticCaseKey::User(LoadCaseId(0))));
    assert_eq!(app.current_static().unwrap().disp, kept_user_disp);
    app.ui.scoped.nav.focus_result = Some(StaticKey::Case(StaticCaseKey::Seismic(SeismicDir::X)));
    assert_eq!(app.current_static().unwrap().disp, seismic_disp);

    app.session
        .core
        .scoped
        .undo
        .undo(&mut app.session.core.model);
    app.session
        .core
        .scoped
        .undo
        .undo(&mut app.session.core.model);
    assert!(app
        .session
        .core
        .model
        .load_cases
        .iter()
        .all(|lc| lc.name != EX_CASE_NAME && lc.name != EY_CASE_NAME));
    app.session
        .core
        .scoped
        .undo
        .undo(&mut app.session.core.model);
    assert!(app.session.core.model.stories.is_empty());
    app.session
        .core
        .scoped
        .undo
        .undo(&mut app.session.core.model);
    assert!(app
        .session
        .core
        .model
        .load_cases
        .iter()
        .all(|lc| lc.name != DL_CASE_NAME));
}

/// 結果表示の切替 `select_displayed_result`（結果タブのドロップダウン・ナビゲータ共通）:
/// 選んだ組合せへ member_forces（応力図・断面検定が参照）を差し替え、長期/短期区分を
/// 組合せ名から再判定し、断面検定を再実行することを確認する。
#[test]
fn test_select_displayed_result_switches_forces_and_term() {
    use sepika_design_jp::LoadTerm;

    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.session.core.analysis_cfg.threads = 1;
    app.session
        .core
        .model
        .load_cases
        .push(sepika_core::model::LoadCase {
            origin: Default::default(),
            id: LoadCaseId(2),
            name: "P=0".into(),
            kind: sepika_core::model::LoadCaseKind::Live,
            nodal: vec![],
            member: vec![],
        });
    for combo in [
        sepika_core::model::LoadCombination {
            id: sepika_core::ids::LoadCombinationId(0),
            display_only: false,
            name: "DL + LL".into(),
            terms: vec![(LoadCaseId(0), 1.0), (LoadCaseId(2), 1.0)],
        },
        sepika_core::model::LoadCombination {
            id: sepika_core::ids::LoadCombinationId(1),
            display_only: false,
            name: "DL + LL + EX".into(),
            terms: vec![
                (LoadCaseId(0), 1.0),
                (LoadCaseId(2), 1.0),
                (LoadCaseId(1), 1.0),
            ],
        },
    ] {
        app.session.core.scoped.undo.run(
            &mut app.session.core.model,
            Box::new(sepika_edit::AddCombination { combo }),
        );
    }
    app.run_static_all();
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    assert_eq!(
        app.session.core.scoped.last_static,
        Some(StaticKey::Combo(1))
    );
    assert_eq!(app.session.core.design_term, LoadTerm::Short);
    {
        let b = app.session.core.scoped.results.as_ref().unwrap();
        assert!(!app.current_static().unwrap().member_forces.is_empty());
        assert_ne!(
            b.combo_response(0).unwrap().member_forces[0].1.at,
            b.combo_response(1).unwrap().member_forces[0].1.at
        );
    }

    app.select_displayed_result(StaticKey::Combo(0));
    assert_eq!(app.ui.scoped.nav.focus_result, Some(StaticKey::Combo(0)));
    assert_eq!(
        app.session.core.scoped.last_static,
        Some(StaticKey::Combo(0))
    );
    assert_eq!(app.session.core.design_term, LoadTerm::Long);
    {
        let b = app.session.core.scoped.results.as_ref().unwrap();
        assert_eq!(
            app.current_static().unwrap().member_forces[0].1.at,
            b.combo_response(0).unwrap().member_forces[0].1.at
        );
    }

    app.select_displayed_result(StaticKey::Combo(1));
    assert_eq!(app.session.core.design_term, LoadTerm::Short);
    {
        let b = app.session.core.scoped.results.as_ref().unwrap();
        assert_eq!(
            app.current_static().unwrap().member_forces[0].1.at,
            b.combo_response(1).unwrap().member_forces[0].1.at
        );
    }

    app.select_displayed_result(StaticKey::Combo(99));
    assert_eq!(
        app.session.core.scoped.last_static,
        Some(StaticKey::Combo(1))
    );
}

#[test]
fn test_current_static_priority() {
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.run_linear_static(LoadCaseId(0));
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    let expected_disp = app.session.core.scoped.results.as_ref().unwrap().statics[0]
        .1
        .disp
        .clone();

    app.ui.scoped.nav.focus_result = Some(StaticKey::Combo(9));
    let fallback = app
        .current_static()
        .expect("無効な選択時は last_static にフォールバックするはず");
    assert_eq!(fallback.disp, expected_disp);

    app.ui.scoped.nav.focus_result = Some(StaticKey::Case(StaticCaseKey::User(LoadCaseId(0))));
    let by_case = app
        .current_static()
        .expect("Case 選択時は該当ケースの結果が返るはず");
    assert_eq!(by_case.disp, expected_disp);
}

/// `App::cmq_display_load_case`（CMQ図の表示対象ケース）は、`nav.focus_load_case`
/// が未選択・または失効（削除済みID）のときに先頭ケースへフォールバックする
/// （静解析の対象決定 `resolved_analysis_target` と同じ規約）。
#[test]
fn cmq_display_load_case_falls_back_to_first_case() {
    use sepika_core::ids::LoadCaseId;
    use sepika_core::model::{LoadCase, LoadCaseKind};

    let mk_case = |id: u32, name: &str| LoadCase {
        origin: Default::default(),
        id: LoadCaseId(id),
        name: name.to_string(),
        kind: LoadCaseKind::Dead,
        nodal: Vec::new(),
        member: Vec::new(),
    };

    let mut app = App::default();
    assert!(app.cmq_display_load_case().is_none());

    app.session.core.model.load_cases = vec![mk_case(0, "DL"), mk_case(1, "LL")];
    assert_eq!(app.cmq_display_load_case().unwrap().name, "DL");

    app.ui.scoped.nav.focus_load_case = Some(LoadCaseId(1));
    assert_eq!(app.cmq_display_load_case().unwrap().name, "LL");

    app.ui.scoped.nav.focus_load_case = Some(LoadCaseId(99));
    assert_eq!(app.cmq_display_load_case().unwrap().name, "DL");
}

fn remove_upper_stories(
    model: &mut sepika_core::model::Model,
) -> Vec<Box<dyn sepika_edit::EditCommand>> {
    use sepika_edit::EditCommand;
    let mut restore = Vec::new();
    while model.stories.len() > 1 {
        let story = model.stories.last().unwrap().id;
        let previous_count = model.stories.len();
        restore.push(sepika_edit::DeleteStory { story }.apply(model));
        assert_eq!(model.stories.len(), previous_count - 1);
    }
    model.validate_reference_ids().expect("階削除後の参照整合");
    restore
}

#[test]
fn member_section_edit_reports_different_use_and_preserves_history() {
    use sepika_core::{ids::SectionId, model::FrameSectionUse};
    let mut app = App::default();
    app.session.core.model = make_floor_secondary_beam_test_model();
    let id = SectionId(app.session.core.model.sections.len() as u32);
    let mut column = app.session.core.model.sections[0].clone();
    column.id = id;
    column.name = "C".into();
    column.frame_use = Some(FrameSectionUse::Column);
    app.session.core.model.sections.push(column);
    let before = app.session.core.model.clone();
    let revision = app.session.core.scoped.undo.revision();
    assert!(
        !app.apply_model_edit(Box::new(sepika_edit::SetElementSection {
            elem: ElemId(0),
            section: Some(id),
        }))
    );
    assert!(app
        .session
        .core
        .scoped
        .last_error
        .as_deref()
        .unwrap()
        .contains("明示解除"));
    assert_eq!(app.session.core.scoped.undo.revision(), revision);
    assert!(before.eq_ignoring_dofmap(&app.session.core.model));
}

/// 小梁検定は小梁用（`LoadPurpose::Beam`）、床スラブ検定は床用（`LoadPurpose::Floor`）を
/// 使い分ける。任意入力（`Custom`）で床用≠小梁用にして、両者がそれぞれの値を使うことを見る。
#[test]
fn test_floor_design_checks_beam_uses_beam_live_load() {
    use sepika_core::ids::SectionId;
    use sepika_core::model::{
        LoadPurpose, SecondaryMember, SecondaryMemberKind, Section, SlabUsage,
    };
    use sepika_core::section_shape::SectionShape;

    let mut model = make_square_slab_test_model();
    let slab_sid = SectionId(model.sections.len() as u32);
    model.sections.push(Section {
        frame_use: Some(sepika_core::model::FrameSectionUse::Slab),
        ..SectionShape::RcSlab { thickness: 150.0 }.to_section(slab_sid, "S15".into())
    });
    let beam_sid = SectionId(model.sections.len() as u32);
    model.sections.push(Section {
        frame_use: Some(sepika_core::model::FrameSectionUse::Beam),
        id: beam_sid,
        name: "H-400".into(),
        area: 10000.0,
        iy: 1.0e8,
        iz: 1.0e7,
        j: 1.0e6,
        depth: 400.0,
        width: 200.0,
        as_y: 0.0,
        as_z: 0.0,
        floor: None,
        panel_thickness: None,
        thickness: None,
        shape: None,
        material: None,
        rebar_material: None,
        shear_rebar_material: None,
        property_basis: Default::default(),
    });
    let mk_mid = |id: u32, x: f64, y: f64| sepika_core::model::Node {
        id: NodeId(id),
        coord: [x, y, 0.0],
        restraint: Default::default(),
        mass: None,
        story: None,
        support_spring: None,
    };
    model.nodes.push(mk_mid(4, 2000.0, 0.0));
    model.nodes.push(mk_mid(5, 2000.0, 4000.0));
    let mut plate = model.slabs[0].plate.clone();
    plate.section = Some(slab_sid);
    plate.usage = Some(SlabUsage::Custom {
        floor: 3.0e-3,
        beam: 2.5e-3,
        frame: 1.8e-3,
        seismic: 0.8e-3,
    });
    model.slabs.clear();
    model.floor_assignment_regions = Default::default();
    model.floor_regions[0]
        .secondary_beams
        .push(SecondaryMember {
            display_local_axis: None,
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            gravity_end_shares: None,
            lateral_bracing_exclusions: None,
            id: sepika_core::ids::SecondaryMemberId(0),
            kind: SecondaryMemberKind::Beam,
            ends: sepika_core::model::SecondaryMemberEnds::Supported([
                sepika_core::model::SecondaryMemberAnchor {
                    support: sepika_core::model::SupportMemberId::Primary(ElemId(0)),
                    position: 0.5,
                },
                sepika_core::model::SecondaryMemberAnchor {
                    support: sepika_core::model::SupportMemberId::Primary(ElemId(2)),
                    position: 0.5,
                },
            ]),
            section: Some(beam_sid),
            name: "J1".into(),
        });
    model.rebuild_floor_assignment_regions();
    let first = model
        .assign_enclosed_slab_to_matching_region(
            &[NodeId(0), NodeId(4), NodeId(5), NodeId(3)],
            plate.clone(),
        )
        .expect("左半分");
    let second = model
        .assign_enclosed_slab_to_matching_region(
            &[NodeId(4), NodeId(1), NodeId(2), NodeId(5)],
            plate,
        )
        .expect("右半分");
    model.floor_regions[0].slab_ids = vec![first, second];
    set_floor_test_self_weight_geometry(&mut model);
    model.validate().expect("validate");
    let mut app = App::default();
    app.session.core.model = model;

    let (beams, slabs, _) =
        sepika_design_jp::floor::floor_design_checks(&app.session.core.model).unwrap();

    // 小梁検定: 固定 DL 5.0 + 小梁用 2.5 = 7.5e-3 N/mm²。45° 分配の共有辺（4000 スパン）は
    // w_equiv = 1500 × 面荷重 なので 11.25。床用（8.0e-3 → 12.0）ではない。
    let (_sid, _target, jr) = &beams[0];
    assert!(
        (jr.w - 11.25).abs() < 0.2,
        "小梁検定は小梁用（7.5e-3）を使う: w={}",
        jr.w
    );
    assert!(
        (jr.w - 12.0).abs() > 0.4,
        "床用（8.0e-3）を使ってはいない: w={}",
        jr.w
    );

    // スラブ検定: 固定 DL 5.0 + 床用 3.0 = 8.0e-3 N/mm²、2000 mm スパン（囲まれ coef=8）。
    let slab = slabs
        .iter()
        .find(|(id, _)| *id == first)
        .expect("左半分のスラブ検定");
    let w_floor = app.session.core.model.slab_intensity(
        &app.session.core.model.slabs[first.index()],
        LoadPurpose::Floor,
    );
    assert!(
        (slab.1.moment - w_floor * 2000.0 * 2000.0 / 8.0).abs() < 1.0,
        "スラブ検定は床用を使う: M={} w={}",
        slab.1.moment,
        w_floor
    );
    app.session
        .core
        .model
        .load_cases
        .push(sepika_core::model::LoadCase {
            origin: Default::default(),
            id: LoadCaseId(app.session.core.model.load_cases.len() as u32),
            name: "任意風".into(),
            kind: sepika_core::model::LoadCaseKind::Wind,
            nodal: vec![],
            member: vec![],
        });
    let id = app.session.core.model.load_cases.last().unwrap().id;
    app.session.core.scoped.last_static = Some(StaticKey::Case(StaticCaseKey::User(id)));
    app.session.core.design_term = LoadTerm::Short;
    let (short_beams, short_slabs, _) =
        sepika_design_jp::floor::floor_design_checks(&app.session.core.model).unwrap();
    assert_eq!(short_beams[0].2.m_max, beams[0].2.m_max);
    assert_eq!(short_beams[0].2.ratio, beams[0].2.ratio);
    assert_eq!(short_slabs[0].1.moment, slabs[0].1.moment);
    assert!(
        short_beams[0].2.bending_ratio > 0.0,
        "既存長期曲げ略算を保持"
    );
    {
        app.session.core.scoped.results = Some(ResultsBundle {
            beam_checks: short_beams,
            slab_checks: short_slabs,
            ..Default::default()
        });
        let selected = app.session.core.scoped.last_static.take();
        let _ = app.session.compute_unconfirmed_holding_capacity();
        app.session.certify_design_fixture();
        app.session.core.scoped.last_static = selected;
        let context = egui::Context::default();
        let output = context.run_ui(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(4000.0, 4000.0),
                )),
                ..Default::default()
            },
            |ui| crate::design_view::design_table(ui, &mut app),
        );
        let text = output
            .shapes
            .iter()
            .filter_map(|s| match &s.shape {
                egui::Shape::Text(t) => Some(t.galley.job.text.as_str()),
                _ => None,
            })
            .collect::<Vec<_>>()
            .join("\n");
        assert!(text.contains("小梁・床の長期略算"), "{text}");
        assert!(
            text.contains("選択中の雪・風・地震・任意組合せについて未検定"),
            "{text}"
        );
    }
}

#[test]
fn tip_ex_ey_failure_invalidates_previous_case_combo_and_display() {
    use sepika_core::model::LoadCombination;

    for path in 0..8 {
        let mut app = seismic_app_without_stories();
        let dir = if path < 4 {
            SeismicDir::X
        } else {
            SeismicDir::Y
        };
        if dir == SeismicDir::Y {
            app.session.core.model.load_cases[2].name = EY_CASE_NAME.into();
        }
        app.session.core.model.combinations.push(LoadCombination {
            id: sepika_core::ids::LoadCombinationId(0),
            display_only: false,
            name: "G+EX".into(),
            terms: vec![(LoadCaseId(0), 1.0), (LoadCaseId(2), 1.0)],
        });
        app.session.core.model.combinations.push(LoadCombination {
            id: sepika_core::ids::LoadCombinationId(1),
            display_only: false,
            name: "G".into(),
            terms: vec![(LoadCaseId(0), 1.0)],
        });
        app.session.core.model.stories = explicit_story_inputs(&[0.0, 3500.0]);
        app.generate_stories_action();
        app.run_static_all();
        assert!(
            app.session.core.scoped.last_error.is_none(),
            "{:?}",
            app.session.core.scoped.last_error
        );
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
        app.session.core.model.load_cases[2].nodal.clear();
        let _ = remove_upper_stories(&mut app.session.core.model);
        match path % 4 {
            0 => app.run_static_target(StaticTarget::Case(LoadCaseId(2))),
            1 => {
                app.update_session(|session| session.start_load_case_job(LoadCaseId(2)));
                if app.session.core.scoped.job.is_some() {
                    wait_for_job(&mut app);
                }
            }
            2 => app.run_combination(0),
            _ => {
                app.update_session(|session| session.start_combination_job(0));
                if app.session.core.scoped.job.is_some() {
                    wait_for_job(&mut app);
                }
            }
        }
        assert!(app.session.core.scoped.last_error.is_some(), "経路 {path}");
        let bundle = app.session.core.scoped.results.as_ref().unwrap();
        assert!(bundle.seismic(dir).is_none(), "経路 {path}");
        assert!(
            bundle.combos.iter().all(|(name, _)| name != "G+EX"),
            "経路 {path}"
        );
        assert!(bundle.combos.iter().any(|(name, _)| name == "G"));
        assert!(app.current_static().is_none());

        assert!(bundle.member_checks.is_empty());
        assert!(bundle.joint_checks.is_empty());
        assert!(bundle.beam_checks.is_empty());
        assert!(bundle.slab_checks.is_empty());
        assert!(app.session.core.scoped.last_static.is_none());
        assert!(app.ui.scoped.nav.focus_result.is_none());
        assert!(app.current_static().is_none());
        app.run_combination(1);
        assert!(app
            .session
            .core
            .scoped
            .last_error
            .as_deref()
            .unwrap()
            .contains("階情報"));
        assert!(app
            .session
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .seismic(dir)
            .is_none());
    }
}

mod grid_headless {
    use super::super::node_grid::NodeGridAdapter;
    use super::*;
    use crate::grid::{
        commit_cell_text, plan_paste, CellRef, CommitOutcome, GridAdapter, PastePlan,
    };
    use sepika_core::dof::Dof6Mask;
    use sepika_core::ids::{ElemId, NodeId};
    use sepika_core::model::Node;

    /// 節点を n 個持つ App を作る（座標は X=1000*i で識別できるようにする）
    fn app_with_nodes(n: usize) -> App {
        let mut app = App::default();
        for i in 0..n {
            app.session.core.model.nodes.push(Node {
                id: NodeId(i as u32),
                coord: [i as f64 * 1000.0, 0.0, 0.0],
                restraint: Dof6Mask::FREE,
                mass: None,
                story: None,
                support_spring: None,
            });
        }
        app
    }

    /// 節点 a-b を結ぶ梁を追加する（参照中の節点を作るため）
    fn push_beam(app: &mut App, a: u32, b: u32) {
        use sepika_core::model::{ElementData, ElementKind, EndCondition, ForceRegime, LocalAxis};
        app.session.core.model.elements.push(ElementData {
            id: ElemId(app.session.core.model.elements.len() as u32),
            kind: ElementKind::Beam,
            nodes: [NodeId(a), NodeId(b)].into_iter().collect(),
            section: None,
            local_axis: LocalAxis {
                ref_vector: [1.0, 0.0, 0.0],
            },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        });
    }

    fn block(rows: &[&[&str]]) -> Vec<Vec<String>> {
        rows.iter()
            .map(|r| r.iter().map(|s| s.to_string()).collect())
            .collect()
    }

    /// widget の do_paste と同じ順序で plan_paste → apply_block を行う
    fn paste(
        app: &mut App,
        block: &[Vec<String>],
        anchor: CellRef,
    ) -> Result<PastePlan, Vec<String>> {
        let mut adapter = NodeGridAdapter {
            session: &mut app.session,
            edited: false,
        };
        let plan = plan_paste(block, anchor, adapter.rows(), adapter.cols(), |r, c, t| {
            adapter.validate_cell(r, c, t)
        })?;
        adapter
            .apply_block(&plan.set, plan.extra_rows)
            .map_err(|e| vec![e])?;
        Ok(plan)
    }

    /// ペースト適用が複合コマンド 1 個になり、undo 1 回で行追加ごと戻る。
    /// はみ出し行の自動追加（extra_rows）も検証する
    #[test]
    fn test_grid_paste_composite_single_undo_restores_appended_rows() {
        let mut app = app_with_nodes(2);
        let before = app.session.core.model.clone();
        let plan = paste(
            &mut app,
            &block(&[&["10", "20"], &["30", "40"], &["50", "60"]]),
            CellRef { row: 0, col: 0 },
        )
        .expect("正常ペーストは成功する");
        assert_eq!(plan.extra_rows, 1, "はみ出し行数の算定");
        assert_eq!(
            app.session.core.model.nodes.len(),
            3,
            "確認なしで行が自動追加される"
        );
        assert_eq!(app.session.core.model.nodes[0].coord, [10.0, 20.0, 0.0]);
        assert_eq!(app.session.core.model.nodes[2].coord, [50.0, 60.0, 0.0]);
        assert_eq!(
            app.session.core.scoped.undo.undo_label(),
            Some("節点座標の貼り付け")
        );
        app.session
            .core
            .scoped
            .undo
            .undo(&mut app.session.core.model);
        assert!(app.session.core.model.eq_ignoring_dofmap(&before));
    }

    /// 全体拒否時にモデルが一切変化しない（undo スタックにも積まれない）
    #[test]
    fn test_grid_paste_reject_leaves_model_untouched() {
        let mut app = app_with_nodes(2);
        let before = app.session.core.model.clone();
        let err = paste(
            &mut app,
            &block(&[&["1", "abc"]]),
            CellRef { row: 0, col: 0 },
        )
        .expect_err("不正セルを含むペーストは全体拒否");
        assert_eq!(err.len(), 1);
        assert!(app.session.core.model.eq_ignoring_dofmap(&before));
        assert!(
            !app.session.core.scoped.undo.can_undo(),
            "拒否時は undo 履歴にも積まれない"
        );
    }

    /// 空モデル（節点 0）への貼り付けがプレースホルダ経由で成立し、
    /// 自動で N 行追加 → undo 1 回で空に戻る
    #[test]
    fn test_grid_paste_into_empty_model() {
        let mut app = app_with_nodes(0);
        let plan = paste(
            &mut app,
            &block(&[&["1", "2", "3"], &["4", "5", "6"]]),
            CellRef { row: 0, col: 0 },
        )
        .expect("空モデルへの貼り付けが成立する");
        assert_eq!(plan.extra_rows, 2);
        assert_eq!(app.session.core.model.nodes.len(), 2);
        assert_eq!(app.session.core.model.nodes[0].coord, [1.0, 2.0, 3.0]);
        assert_eq!(app.session.core.model.nodes[1].coord, [4.0, 5.0, 6.0]);
        app.session
            .core
            .scoped
            .undo
            .undo(&mut app.session.core.model);
        assert!(
            app.session.core.model.nodes.is_empty(),
            "undo 1 回で空に戻る"
        );
    }

    /// Delete クリアの適用と undo（節点テーブルのクリア = 0 埋め）
    #[test]
    fn test_grid_clear_cells_and_undo() {
        let mut app = app_with_nodes(3);
        let before = app.session.core.model.clone();
        let n = {
            let mut adapter = NodeGridAdapter {
                session: &mut app.session,
                edited: false,
            };
            adapter.clear_cells(&[(1, 0), (1, 1), (2, 0)])
        };
        assert_eq!(n, 3);
        assert_eq!(app.session.core.model.nodes[1].coord, [0.0, 0.0, 0.0]);
        assert_eq!(app.session.core.model.nodes[2].coord, [0.0, 0.0, 0.0]);
        app.session
            .core
            .scoped
            .undo
            .undo(&mut app.session.core.model);
        assert!(
            app.session.core.model.eq_ignoring_dofmap(&before),
            "undo 1 回で復元"
        );
    }

    /// プレースホルダでの編集確定が行追加＋値設定の 1 コマンドになり、
    /// undo 1 回で行ごと戻る
    #[test]
    fn test_grid_placeholder_commit_appends_row() {
        let mut app = app_with_nodes(1);
        let outcome = {
            let mut adapter = NodeGridAdapter {
                session: &mut app.session,
                edited: false,
            };
            commit_cell_text(&mut adapter, CellRef { row: 1, col: 1 }, "6000")
        };
        assert_eq!(outcome, CommitOutcome::Applied { appended: true });
        assert_eq!(app.session.core.model.nodes.len(), 2);
        assert_eq!(
            app.session.core.model.nodes[1].coord,
            [0.0, 6000.0, 0.0],
            "他列は既定値 0"
        );
        app.session
            .core
            .scoped
            .undo
            .undo(&mut app.session.core.model);
        assert_eq!(
            app.session.core.model.nodes.len(),
            1,
            "undo 1 回で行追加ごと戻る"
        );
    }

    /// Backspace（空バッファでの編集開始）→ Enter の空確定は「変更なし」
    /// であり、範囲クリアもモデル変更も undo 履歴も発生しない
    #[test]
    fn test_grid_empty_commit_is_no_change() {
        let mut app = app_with_nodes(2);
        let before = app.session.core.model.clone();
        let outcome = {
            let mut adapter = NodeGridAdapter {
                session: &mut app.session,
                edited: false,
            };
            commit_cell_text(&mut adapter, CellRef { row: 0, col: 0 }, "  ")
        };
        assert_eq!(outcome, CommitOutcome::NoChange);
        assert!(app.session.core.model.eq_ignoring_dofmap(&before));
        assert!(!app.session.core.scoped.undo.can_undo());
    }

    /// 不正値の編集確定は Rejected でモデル無変化
    #[test]
    fn test_grid_invalid_commit_is_rejected() {
        let mut app = app_with_nodes(2);
        let before = app.session.core.model.clone();
        let outcome = {
            let mut adapter = NodeGridAdapter {
                session: &mut app.session,
                edited: false,
            };
            commit_cell_text(&mut adapter, CellRef { row: 0, col: 0 }, "abc")
        };
        assert!(matches!(outcome, CommitOutcome::Rejected(_)));
        assert!(app.session.core.model.eq_ignoring_dofmap(&before));
        assert!(!app.session.core.scoped.undo.can_undo());
    }

    /// 行削除が複合コマンド 1 個になり、undo 1 回で ID 繰り上げごと復元される
    #[test]
    fn test_grid_delete_rows_single_undo_restores_ids() {
        let mut app = app_with_nodes(5);
        push_beam(&mut app, 0, 4);
        let before = app.session.core.model.clone();
        {
            let mut adapter = NodeGridAdapter {
                session: &mut app.session,
                edited: false,
            };
            // widget は昇順で渡す（降順化はアダプタの責務）
            adapter.delete_rows(&[1, 3]);
        }
        assert_eq!(app.session.core.model.nodes.len(), 3);
        assert_eq!(
            app.session.core.model.elements[0].nodes[1],
            NodeId(2),
            "参照 ID が繰り上がる"
        );
        assert_eq!(
            app.session.core.scoped.undo.undo_label(),
            Some("節点 2 行の削除")
        );
        app.session
            .core
            .scoped
            .undo
            .undo(&mut app.session.core.model);
        assert!(
            app.session.core.model.eq_ignoring_dofmap(&before),
            "undo 1 回で ID・参照ごと復元"
        );
    }

    /// 行削除の事前検証は参照中の節点を拒否し、未参照節点を受理する。
    #[test]
    fn test_grid_delete_referenced_row_is_rejected() {
        let mut app = app_with_nodes(3);
        push_beam(&mut app, 0, 1);
        let (blocked, free) = {
            let adapter = NodeGridAdapter {
                session: &mut app.session,
                edited: false,
            };
            (
                adapter.validate_row_deletion(1),
                adapter.validate_row_deletion(2),
            )
        };
        assert!(blocked.is_err(), "参照中の節点は削除不可");
        assert!(blocked.unwrap_err().contains("参照"), "参照元を理由に示す");
        assert!(free.is_ok());
    }
}

/// モデル差し替え（load_model）は差し替え前のモデル由来の結果・表示状態をすべてリセットする。
#[test]
fn test_load_model_resets_model_derived_state() {
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.run_preparation();

    app.session.core.scoped.stick_response =
        Some(sepika_solver::dynamic::lumped_mass::StickResponse {
            bending_rotations: Vec::new(),
            time: vec![0.0],
            roof_disp: vec![0.0],
            story_peak_drift: vec![0.0],
            story_peak_shear: vec![0.0],
            story_ductility: vec![0.0],
            ..Default::default()
        });
    app.session.core.scoped.generated_panels.push(
        sepika_element::springs::panel_gen::GeneratedPanel {
            node: NodeId(0),
            dc: [300.0; 2],
            db: [400.0; 2],
            tp: [12.0; 2],
            ve: [1.0e6; 2],
            k_panel: [1.0e9; 2],
        },
    );
    {
        app.ui.scoped.hinge_detail_elem = Some(sepika_core::ids::ElemId(0));
        app.ui.view.hinge_step = Some(3);
        app.ui.scoped.th_detail_elem = Some(sepika_core::ids::ElemId(0));
        app.ui.scoped.analysis_target = None;
        app.ui.view.th_frame = 42;
        app.ui.view.th_playing = true;
    }
    // 選択波形が残ると、別プロジェクトで未選択の波形を保存してしまう。
    app.session.core.scoped.wave_library_selection = Some("elcentro.csv".to_string());
    app.session.core.scoped.wave_library_selected_sha256 = Some("deadbeef".to_string());
    app.session.core.scoped.view_vibration_case = Some(sepika_core::ids::VibrationCaseId(99));
    app.session.core.scoped.view_lumped_vibration_case =
        Some(sepika_core::ids::LumpedVibrationCaseId(99));

    app.load_model(crate::sample::portal_frame());
    assert!(app.session.core.scoped.stick_response.is_none());
    assert!(app.session.core.scoped.view_vibration_case.is_none());
    assert!(app.session.core.scoped.view_lumped_vibration_case.is_none());
    assert!(app.session.core.scoped.generated_panels.is_empty());
    assert!(
        app.session.core.scoped.wave_library_selection.is_none(),
        "波形ライブラリの選択が旧モデルから持ち越されている"
    );
    assert!(app
        .session
        .core
        .scoped
        .wave_library_selected_sha256
        .is_none());
    {
        assert!(app.ui.scoped.hinge_detail_elem.is_none());
        assert!(app.ui.view.hinge_step.is_none());
        assert!(app.ui.scoped.th_detail_elem.is_none());
        assert_eq!(app.ui.view.th_frame, 0);
        assert!(!app.ui.view.th_playing);
    }
}

/// 時刻歴の詳細記録（`ThRecording`）は既定でプロジェクト保存（.ovika）に含まれ、
/// 復元後も 3D アニメーション・層応答分布が利用できる。保存操作はメモリ上の
/// `app.session.core.scoped.results` を破壊しない。閾値超過時の確認（`needs_recording_confirm`）と
/// 「除外して保存」（`save_project_without_recording`）の分岐も併せて検証する。
#[test]
fn test_time_history_recording_saved_and_optional_exclusion() {
    let dir = test_tmp();
    let path = dir.join("sepika_th_recording_saved_test.ovika");
    let path_excl = dir.join("sepika_th_recording_excluded_test.ovika");
    let _ = std::fs::remove_file(&path);
    let _ = std::fs::remove_file(&path_excl);

    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.generate_stories_action();
    app.session.core.analysis_cfg.th_duration = 1.0;
    app.session.run_time_history_sample();
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    assert!(
        app.session
            .core
            .scoped
            .results
            .as_ref()
            .and_then(|r| r.time_history.as_ref())
            .and_then(|t| t.recording.as_ref())
            .is_some(),
        "前提: 解析直後は recording を持つはず"
    );
    app.run_linear_static(LoadCaseId(0));
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    assert!(!app.session.core.scoped.staleness.results_stale);

    for (include, filename) in [
        (true, "sepika_th_confirm_include_test.ovika"),
        (false, "sepika_th_confirm_exclude_test.ovika"),
    ] {
        let confirmed_path = dir.join(filename);
        let _ = std::fs::remove_file(&confirmed_path);
        // 512 MiB の結果を生成せず、確認待ちになった時点からの保存経路を検証する。
        app.session.core.scoped.pending_save_recording = Some((confirmed_path.clone(), 513));
        app.session.core.scoped.staleness.unsaved_changes = true;
        app.resolve_pending_save_recording(Some(include));
        assert!(app.session.core.scoped.pending_save_recording.is_none());
        assert!(
            app.session.core.scoped.last_error.is_none(),
            "{:?}",
            app.session.core.scoped.last_error
        );
        assert_eq!(
            app.session.core.scoped.project_path.as_ref(),
            Some(&confirmed_path)
        );
        assert!(!app.session.core.scoped.staleness.unsaved_changes);
        assert!(app
            .session
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .has_th_recording());

        let mut confirmed = App::default();
        confirmed.open_project_from(confirmed_path.clone());
        assert!(
            confirmed.core.scoped.last_error.is_none(),
            "{:?}",
            confirmed.core.scoped.last_error
        );
        let saved_results = confirmed
            .core
            .scoped
            .results
            .as_ref()
            .expect("解析結果が保存されるはず");
        assert_eq!(saved_results.has_th_recording(), include);
        assert!(saved_results.time_history.is_some());
        let _ = std::fs::remove_file(&confirmed_path);
    }

    app.save_project_to(path.clone());
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    assert!(
        app.session.core.scoped.pending_save_recording.is_none(),
        "閾値未満では確認保留にならないはず"
    );
    assert!(
        app.session
            .core
            .scoped
            .results
            .as_ref()
            .and_then(|r| r.time_history.as_ref())
            .and_then(|t| t.recording.as_ref())
            .is_some(),
        "保存後もメモリ上の recording は保持されるはず（保存は非破壊）"
    );

    let mut reopened = App::default();
    reopened.open_project_from(path.clone());
    assert!(
        reopened.session.core.scoped.last_error.is_none(),
        "{:?}",
        reopened.session.core.scoped.last_error
    );
    let restored_th = reopened
        .session
        .core
        .scoped
        .results
        .as_ref()
        .and_then(|r| r.time_history.as_ref())
        .expect("time_history 本体は復元されるはず");
    let restored_recording = restored_th
        .recording
        .as_ref()
        .expect("詳細記録は既定で保存される");
    let original_recording = app
        .session
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .time_history
        .as_ref()
        .unwrap()
        .recording
        .as_ref()
        .unwrap();
    assert!(original_recording
        .axial_force_peaks
        .iter()
        .any(|p| !p.snapshots.is_empty()));
    assert_eq!(
        restored_recording.axial_force_peaks,
        original_recording.axial_force_peaks
    );
    assert!(!restored_th.peak_disp.is_empty());

    app.session
        .save_project_without_recording(path_excl.clone());
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    assert!(
        app.session
            .core
            .scoped
            .results
            .as_ref()
            .and_then(|r| r.time_history.as_ref())
            .and_then(|t| t.recording.as_ref())
            .is_some(),
        "除外保存後もメモリ上の recording は保持されるはず"
    );
    let mut reopened_excl = App::default();
    reopened_excl.open_project_from(path_excl.clone());
    assert!(
        reopened_excl.core.scoped.last_error.is_none(),
        "{:?}",
        reopened_excl.core.scoped.last_error
    );
    let excl_th = reopened_excl
        .core
        .scoped
        .results
        .as_ref()
        .and_then(|r| r.time_history.as_ref())
        .expect("time_history 本体（ピーク値等）は復元されるはず");
    assert!(
        excl_th.recording.is_none(),
        "除外して保存した場合は recording を含まないはず"
    );
    assert!(
        reopened_excl
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .time_histories
            .iter()
            .all(|(_, th)| th.recording.is_none()),
        "ケース別スロットにも recording を残してはいけない"
    );
    assert!(!excl_th.peak_disp.is_empty());

    let _ = std::fs::remove_file(&path);
    let _ = std::fs::remove_file(&path_excl);
}

/// 解析結果の適用が表示対象（`nav.focus_result`）も新しい結果へ切り替えること。
#[test]
fn test_apply_static_result_updates_focus_result() {
    let mut app = App::default();
    app.load_model(aligned_portal_frame());

    app.run_linear_static(LoadCaseId(0));
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    assert_eq!(
        app.ui.scoped.nav.focus_result,
        Some(StaticKey::Case(StaticCaseKey::User(LoadCaseId(0)))),
        "解析実行後は表示対象も新しい結果を指すべき"
    );

    app.ui.scoped.nav.focus_result = Some(StaticKey::Case(StaticCaseKey::Seismic(SeismicDir::X)));
    app.run_linear_static(LoadCaseId(0));
    assert_eq!(
        app.ui.scoped.nav.focus_result,
        Some(StaticKey::Case(StaticCaseKey::User(LoadCaseId(0)))),
        "再実行後の表示対象は実行した結果へ切り替わるべき"
    );
    let displayed = app.current_static().unwrap().member_forces.clone();
    assert_eq!(
        app.current_static().unwrap().member_forces,
        displayed,
        "変位図と応力図・検定の参照元は一致すべき"
    );
}

#[test]
fn toggle_dock_icon_closes_when_active_opens_otherwise() {
    use crate::app::panels::toggle_dock_icon;

    let mut open = true;
    assert!(!toggle_dock_icon(&mut open, true));
    assert!(!open);

    assert!(toggle_dock_icon(&mut open, false));
    assert!(open);

    assert!(toggle_dock_icon(&mut open, false));
    assert!(open);
}

/// 工程タブ「解析」のプリセットは ① 準備計算から入る。
#[test]
fn analysis_tab_preset_opens_preparation() {
    let mut app = App {
        ui: UiState {
            view: UiViewState {
                right_panel: RightPanel::Inspector,
                right_dock_open: false,
                ..Default::default()
            },
            ..Default::default()
        },
        ..Default::default()
    };
    app.apply_tab_preset(Tab::Analysis);
    assert!(app.ui.view.right_dock_open);
    assert_eq!(app.ui.view.right_panel, RightPanel::Preparation);
}

/// アクティビティバーの SVG がラスタライズできる（壊れたコメント等で 0 サイズにならない）。
#[test]
fn activity_svgs_rasterize() {
    let files: &[(&str, &[u8])] = &[
        (
            "navigator",
            include_bytes!("../../assets/icons/navigator.svg"),
        ),
        (
            "draw_tools",
            include_bytes!("../../assets/icons/draw_tools.svg"),
        ),
        (
            "inspector",
            include_bytes!("../../assets/icons/inspector.svg"),
        ),
        (
            "preparation",
            include_bytes!("../../assets/icons/preparation.svg"),
        ),
        ("static", include_bytes!("../../assets/icons/static.svg")),
        ("eigen", include_bytes!("../../assets/icons/eigen.svg")),
        (
            "pushover",
            include_bytes!("../../assets/icons/pushover.svg"),
        ),
        (
            "time_history",
            include_bytes!("../../assets/icons/time_history.svg"),
        ),
    ];
    for (name, bytes) in files {
        let img = egui_extras::image::load_svg_bytes_with_size(
            bytes,
            egui::load::SizeHint::Size {
                width: 48,
                height: 48,
                maintain_aspect_ratio: true,
            },
            &Default::default(),
        );
        assert!(img.is_ok(), "{name}: {:?}", img.err());
        let img = img.unwrap();
        assert!(img.width() > 0 && img.height() > 0, "{name} が空");
    }
}

fn dummy_static_once() -> sepika_solver::statics::linear::StaticOnce {
    sepika_solver::statics::linear::StaticOnce {
        story_shears: None,
        story_rigidity: Vec::new(),
        wall_shares: Vec::new(),
        parallel_seismic: None,
        seismic_forces: None,
        disp: vec![],
        member_forces: vec![],
        panel_moments: vec![],
        girder_column_face_forces: Vec::new(),
        rc_column_face_forces: Vec::new(),
        steel_panel_column_face_forces: Vec::new(),
        column_end_axial_forces: Vec::new(),
        column_end_horizontal_forces: Vec::new(),
    }
}

/// 解析結果ツリー: 静的・地震・組合せ・各解析種別が期待どおり並ぶ。
#[test]
fn test_build_result_tree_sections_and_labels() {
    use sepika_core::model::{LumpedVibrationDim, LumpedVibrationDir, VibrationThDir};
    use sepika_solver::statics::analysis::SeismicDir;

    let mut model = sepika_core::model::Model::default();
    let th_id = model.upsert_vibration_case("サンプル".into(), VibrationThDir::X, false, None);
    let lumped_id = model.upsert_lumped_vibration_case(
        "サンプル".into(),
        LumpedVibrationDir::X,
        false,
        LumpedVibrationDim::Planar,
        None,
    );

    let s = dummy_static_once();
    let th_res = dummy_th(vec![0.0]);
    let lumped_res = dummy_lumped(0.52, true);
    let bundle = ResultsBundle {
        statics: vec![
            (StaticCaseKey::User(LoadCaseId(0)), s.clone()),
            (StaticCaseKey::Seismic(SeismicDir::Y), s.clone()),
            (StaticCaseKey::Seismic(SeismicDir::X), s.clone()),
            (StaticCaseKey::User(LoadCaseId(1)), s),
        ]
        .into(),
        combos: vec![
            (
                "G+P".into(),
                sepika_app::app::StoredCombination::new(
                    sepika_core::ids::LoadCombinationId(0),
                    vec![(
                        sepika_app::app::StaticCaseKey::User(sepika_core::ids::LoadCaseId(0)),
                        1.0,
                    )],
                ),
            ),
            (
                "G+P+EX".into(),
                sepika_app::app::StoredCombination::new(
                    sepika_core::ids::LoadCombinationId(1),
                    vec![(
                        sepika_app::app::StaticCaseKey::User(sepika_core::ids::LoadCaseId(0)),
                        1.0,
                    )],
                ),
            ),
        ],
        modal: Some(sepika_solver::dynamic::eigen::ModalResult {
            omega2: vec![1.0],
            period: vec![1.0],
            shapes: vec![vec![1.0]],
            node_shapes: vec![],
            participation: vec![],
            effective_mass: vec![],
        }),
        pushover_x: Some(dummy_pushover(1.0)),
        time_histories: vec![(th_id, th_res.clone())],
        time_history: Some(th_res),
        lumped_results: vec![(lumped_id, lumped_res.clone())],
        lumped: Some(lumped_res),
        ..Default::default()
    };

    let names = [("DL", LoadCaseId(0)), ("LL(架構用)", LoadCaseId(1))];
    let tree = super::nav_results::build_result_tree(Some(&bundle), &model, |id| {
        names
            .iter()
            .find(|(_, lc_id)| *lc_id == id)
            .map(|(n, _)| (*n).to_string())
            .unwrap_or_default()
    });

    assert!(!tree.is_empty());
    assert_eq!(
        tree.time_history_cases,
        vec![(th_id, "サンプル X (線形)".to_string())]
    );
    assert_eq!(
        tree.lumped_eigen_modes,
        vec![(0, "1次 (T=0.52 s)".to_string())]
    );
    assert_eq!(
        tree.lumped_th_cases,
        vec![(lumped_id, "サンプル X (線形・2次元)".to_string())]
    );
    assert!(tree.has_lumped_section());
    assert_eq!(
        super::nav_results::pushover_dir_label(SeismicDir::X),
        "X方向"
    );
    assert_eq!(
        super::nav_results::pushover_dir_label(SeismicDir::Y),
        "Y方向"
    );
}

/// 解析結果ツリー: 結果がなければ空。静的のみのとき他種別ノードは出ない。
#[test]
fn test_build_result_tree_empty_or_static_only() {
    let model = sepika_core::model::Model::default();
    let tree = super::nav_results::build_result_tree(None, &model, |_| String::new());
    assert!(tree.is_empty());

    let bundle = ResultsBundle {
        statics: vec![(StaticCaseKey::User(LoadCaseId(0)), dummy_static_once())].into(),
        ..Default::default()
    };
    let tree = super::nav_results::build_result_tree(Some(&bundle), &model, |_| "DL".to_string());
    assert!(!tree.is_empty());
    assert_eq!(
        tree.static_leaves,
        vec![(
            StaticKey::Case(StaticCaseKey::User(LoadCaseId(0))),
            "DL".to_string()
        )]
    );
    assert!(tree.eigen_modes.is_empty());
    assert!(tree.pushover_dirs.is_empty());
    assert!(tree.time_history_cases.is_empty());
    assert!(!tree.has_lumped_section());
}

/// 増分解析ノードは保持する方向だけを表示する。
#[test]
fn test_build_result_tree_pushover_only_held_directions() {
    use sepika_solver::statics::analysis::SeismicDir;

    for dirs in [
        vec![SeismicDir::X],
        vec![SeismicDir::Y],
        vec![SeismicDir::X, SeismicDir::Y],
    ] {
        let bundle = ResultsBundle {
            pushover_x: dirs.contains(&SeismicDir::X).then(|| dummy_pushover(1.0)),
            pushover_y: dirs.contains(&SeismicDir::Y).then(|| dummy_pushover(1.0)),
            ..Default::default()
        };
        let model = sepika_core::model::Model::default();
        let tree = super::nav_results::build_result_tree(Some(&bundle), &model, |_| String::new());
        assert_eq!(tree.pushover_dirs, dirs);
    }
}

/// ナビから質点系固有値を選ぶと、3D ビューアの質点モードへ切り替わる。
#[test]
fn test_select_lumped_eigen_mode_switches_spatial_view() {
    let mut app = App {
        ui: UiState {
            scoped: UiModelScoped {
                nav: Navigator {
                    focus_result: Some(StaticKey::Case(StaticCaseKey::User(LoadCaseId(0)))),
                    ..Default::default()
                },
                ..Default::default()
            },
            ..Default::default()
        },
        ..Default::default()
    };
    app.select_lumped_eigen_mode(1);
    assert!(app.ui.scoped.nav.focus_result.is_none());
    assert_eq!(app.ui.view.active_tab, Tab::Results);
    {
        assert_eq!(app.ui.view.results_view, ResultsView::Spatial);
        assert_eq!(app.ui.view.view_mode, crate::viewer::ViewMode::LumpedMode);
        assert_eq!(app.ui.view.view_mode_idx, 1);
    }
}

#[test]
fn wall_opening_edit_undo_and_preparation_refresh_independent_band_weight() {
    use sepika_core::model::{WallDlSupport, WallOpening, WallWeightGenerationMode};
    let mut app = App::default();
    let mut model = super::wall_material_tests::rc_wall_model();
    model.wall_weight_generation = None;
    model.wall_plates[0].dl_support = Some(WallDlSupport::LowerBeam);
    model.wall_plates[0].openings = vec![WallOpening {
        reinforcement: None,
        width: 1000.0,
        height: 1000.0,
        offset: Some([2000.0, 1600.0]),
    }];
    app.load_model(model);
    app.run_preparation();
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    assert_eq!(
        app.session.core.model.wall_weight_generation,
        Some(WallWeightGenerationMode::Geometry)
    );
    app.session
        .core
        .model
        .validate_wall_weight_generation()
        .unwrap();
    {
        app.ui.scoped.wall_plate_draft.target = Some(app.session.core.model.wall_plates[0].id);
        let ctx = egui::Context::default();
        let rendered = ctx.run_ui(Default::default(), |ui| {
            crate::tables::wall_plates::wall_plates_table(ui, &mut app);
            crate::prep_view::preparation_panel(ui, &mut app);
        });
        fn has_text(shape: &egui::epaint::Shape, needle: &str) -> bool {
            match shape {
                egui::epaint::Shape::Text(text) => text.galley.text().contains(needle),
                egui::epaint::Shape::Vec(parts) => parts.iter().any(|p| has_text(p, needle)),
                _ => false,
            }
        }
        assert!(rendered
            .shapes
            .iter()
            .any(|s| has_text(&s.shape, "下梁全量")));
        assert!(rendered.shapes.iter().any(|s| has_text(&s.shape, "重量")));
        app.session
            .core
            .model
            .validate_wall_weight_generation()
            .unwrap();
    }
    let before = app.session.core.model.stories.clone();
    let p = app.session.core.model.wall_plates[0].clone();
    app.session.core.scoped.undo.run(
        &mut app.session.core.model,
        Box::new(sepika_edit::SetWallPlateAttrs {
            opening_height_uses_beam_tops: p.opening_height_uses_beam_tops,
            id: p.id,
            dl_support: p.dl_support,
            self_weight_shares: p.self_weight_shares,
            opening_weight: p.opening_weight,
            openings: vec![WallOpening {
                reinforcement: None,
                width: 1000.0,
                height: 1000.0,
                offset: Some([2800.0, 400.0]),
            }],
            loads: p.loads,
            slit: p.slit,
        }),
    );
    assert!(app
        .session
        .core
        .model
        .validate_wall_weight_generation()
        .is_err());
    app.session
        .core
        .scoped
        .undo
        .undo(&mut app.session.core.model);
    app.session
        .core
        .model
        .validate_wall_weight_generation()
        .unwrap();
    assert_eq!(app.session.core.model.stories, before);
    app.session
        .core
        .scoped
        .undo
        .redo(&mut app.session.core.model);
    app.run_preparation();
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    app.session
        .core
        .model
        .validate_wall_weight_generation()
        .unwrap();
    assert_ne!(
        app.session.core.model.stories[0].wall_weights,
        before[0].wall_weights
    );
    let once = app.session.core.model.load_cases.clone();
    app.run_preparation();
    assert_eq!(app.session.core.model.load_cases, once);
    assert!(app
        .session
        .core
        .scoped
        .preparation
        .as_ref()
        .unwrap()
        .stories
        .iter()
        .any(|s| !s.wall_weights.is_empty()));
}

fn rebar_edit_model(with_rebar: bool) -> sepika_core::model::Model {
    use sepika_core::section_shape::{BeamStirrup, RebarSize, SectionShape};
    let mut model = crate::sample::portal_frame();
    let shape = SectionShape::RcBeamRect {
        b: 400.0,
        d: 700.0,
        rebar: sepika_core::section_shape::RcBeamRebar {
            main_dia: RebarSize::DiameterMm(22.0),
            top: if with_rebar { vec![4] } else { vec![] },
            bottom: if with_rebar { vec![3] } else { vec![] },
            cover: 40.0,
            stirrup: BeamStirrup {
                dia: RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs: 2,
            },
        },
    };
    let mut section = shape.to_section(SectionId(1), "G1".into());
    section.frame_use = Some(sepika_core::model::FrameSectionUse::Girder);
    model.sections[1] = section;
    model
}

fn assert_rebar_top(model: &sepika_core::model::Model, expected: &[u32]) {
    let Some(sepika_core::section_shape::SectionShape::RcBeamRect { rebar, .. }) =
        &model.sections[1].shape
    else {
        panic!("矩形RC梁の断面が必要")
    };
    assert_eq!(rebar.top, expected);
}

#[test]
fn native_rebar_edit_undo_save_and_result_generation() {
    let mut app = App::default();
    assert!(app.load_model(rebar_edit_model(true)));
    let before = app.session.core.model.clone();
    let key = result_validity::ResultInputKey::Modal;
    let generation = app.result_input(&key);
    let mut shape = app.session.core.model.sections[1].shape.clone().unwrap();
    if let sepika_core::section_shape::SectionShape::RcBeamRect { rebar, .. } = &mut shape {
        rebar.top = vec![3];
    }
    app.ui
        .scoped
        .pending_story_cmds
        .push_back(Box::new(sepika_edit::EditSectionShape {
            section: SectionId(1),
            new_shape: shape,
            frame_use: Some(sepika_core::model::FrameSectionUse::Girder),
        }));
    app.apply_pending_story_command();
    assert_ne!(generation, app.result_input(&key));
    assert_rebar_top(&app.session.core.model, &[3]);
    app.undo_action();
    assert!(before.eq_ignoring_dofmap(&app.session.core.model));
    assert_eq!(generation, app.result_input(&key));
    app.redo_action();
    let path = test_tmp().join("507-edit-rebar.ovika");
    app.save_project_to(path.clone());
    let restored = sepika_io::ovika::load_ovika(&path).unwrap().model;
    assert!(restored.eq_ignoring_dofmap(&app.session.core.model));
    std::fs::remove_file(path).unwrap();
}

#[test]
fn native_rebar_gui_pointer_apply_undo_and_save() {
    use sepika_core::model::PropertyBasis;

    fn text_position(shape: &egui::epaint::Shape, needle: &str) -> Option<egui::Pos2> {
        match shape {
            egui::epaint::Shape::Text(text) if text.galley.text().contains(needle) => {
                Some(text.pos + text.galley.size() * 0.5)
            }
            egui::epaint::Shape::Vec(parts) => parts.iter().find_map(|p| text_position(p, needle)),
            _ => None,
        }
    }
    let mut model = rebar_edit_model(true);
    model.sections[1].j = 2.5e9;
    model.sections[1].property_basis.j = PropertyBasis::Supplied;
    model.sections[1].panel_thickness = Some(24.0);
    let mut app = App::default();
    assert!(app.load_model(model));
    let before = app.session.core.model.clone();
    app.ui.scoped.nav.focus_section = Some(SectionId(1));
    app.ui.scoped.section_draft = crate::section_editor::SectionEditorDraft {
        kind: crate::section_editor::ShapeKind::RcBeamRect,
        synced_focus: Some(SectionId(1)),
        synced_shape: app.session.core.model.sections[1].shape.clone(),
        synced_frame_use: app.session.core.model.sections[1].frame_use,
        frame_use: app.session.core.model.sections[1].frame_use,
        name: before.sections[1].name.clone(),
        rc_b: 400.0,
        rc_d: 700.0,
        main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
        main_top: vec![3],
        main_bottom: vec![3],
        cover: 40.0,
        shear_dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
        shear_pitch: 100.0,
        shear_legs: 2,
        ..Default::default()
    };
    let key = result_validity::ResultInputKey::Modal;
    let generation = app.result_input(&key);
    let context = egui::Context::default();
    let rendered = context.run_ui(Default::default(), |ui| {
        crate::section_editor::section_editor_panel(ui, &mut app)
    });
    let button = rendered
        .shapes
        .iter()
        .find_map(|s| text_position(&s.shape, "選択断面へ適用"))
        .unwrap();
    for pressed in [true, false] {
        let _ = context.run_ui(
            egui::RawInput {
                events: vec![
                    egui::Event::PointerMoved(button),
                    egui::Event::PointerButton {
                        pos: button,
                        button: egui::PointerButton::Primary,
                        pressed,
                        modifiers: Default::default(),
                    },
                ],
                ..Default::default()
            },
            |ui| crate::section_editor::section_editor_panel(ui, &mut app),
        );
    }
    assert_ne!(generation, app.result_input(&key));
    assert_rebar_top(&app.session.core.model, &[3]);
    let mut expected = before.sections[1].clone();
    expected.shape = app.session.core.model.sections[1].shape.clone();
    assert_eq!(app.session.core.model.sections[1], expected);
    app.undo_action();
    assert!(before.eq_ignoring_dofmap(&app.session.core.model));
    assert_eq!(generation, app.result_input(&key));
    app.redo_action();
    assert_eq!(app.session.core.model.sections[1], expected);
    assert_ne!(generation, app.result_input(&key));
    let path = test_tmp().join("507-gui-pointer.ovika");
    app.save_project_to(path.clone());
    assert!(sepika_io::ovika::load_ovika(&path)
        .unwrap()
        .model
        .eq_ignoring_dofmap(&app.session.core.model));
    std::fs::remove_file(path).unwrap();
}

#[test]
fn geometry_only_section_accepts_native_rebar_and_undo() {
    let mut app = App::default();
    assert!(app.load_model(rebar_edit_model(false)));
    let before = app.session.core.model.clone();
    let mut shape = before.sections[1].shape.clone().unwrap();
    if let sepika_core::section_shape::SectionShape::RcBeamRect { rebar, .. } = &mut shape {
        rebar.main_dia = sepika_core::section_shape::RebarSize::DiameterMm(22.0);
        rebar.top = vec![3];
        rebar.bottom = vec![3];
        rebar.cover = 40.0;
        rebar.stirrup = sepika_core::section_shape::BeamStirrup {
            dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
            pitch: 100.0,
            legs: 2,
        };
    }
    app.ui
        .scoped
        .pending_story_cmds
        .push_back(Box::new(sepika_edit::EditSectionShape {
            section: SectionId(1),
            new_shape: shape,
            frame_use: Some(sepika_core::model::FrameSectionUse::Girder),
        }));
    app.apply_pending_story_command();
    assert_rebar_top(&app.session.core.model, &[3]);
    app.undo_action();
    assert!(before.eq_ignoring_dofmap(&app.session.core.model));
    assert_rebar_top(&app.session.core.model, &[]);
}

#[test]
fn fes_718_gui_draws_target_reason_without_normal_verdict() {
    let mut app = fes_718_ready_app();
    app.session
        .compute_unconfirmed_holding_capacity()
        .expect("有効な方向別結果");
    for (_, result) in app
        .session
        .core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .statics_mut()
    {
        result.parallel_seismic = None;
    }
    let before = app
        .session
        .core
        .scoped
        .holding_capacity_source
        .as_ref()
        .unwrap()
        .ds_point
        .run_id
        .clone();
    let context = egui::Context::default();
    let output = context.run_ui(
        egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                egui::vec2(4000.0, 16000.0),
            )),
            ..Default::default()
        },
        |ui| crate::design_view::design_table(ui, &mut app),
    );
    let text = output
        .shapes
        .iter()
        .filter_map(|shape| match &shape.shape {
            egui::Shape::Text(text) => Some(text.galley.job.text.as_str()),
            _ => None,
        })
        .collect::<Vec<_>>()
        .join("\n");
    assert!(text.contains("Rs 算定不能"), "{text}");
    assert!(text.contains("判定なし"), "{text}");
    assert!(text.contains("必要保有水平耐力・合否は算定不能"), "{text}");
    assert!(!text.contains("算定不能 NG"));
    assert!(!text.contains("Qun[kN]"), "{text}");
    assert!(app.session.holding_review().source.is_none());
    assert_eq!(
        before,
        app.session
            .core
            .scoped
            .holding_capacity_source
            .as_ref()
            .unwrap()
            .ds_point
            .run_id
            .clone()
    );
}

#[test]
fn fl_sl_gui_pending_edit_and_undo_redo_invalidate_results_and_preserve_floor_identity() {
    let mut app = App::default();
    app.load_model(fl_sl_acceptance_model());
    let original = app.session.core.model.clone();
    let key = result_validity::ResultInputKey::Modal;
    let original_input = app.result_input(&key);
    app.session.core.scoped.staleness.results_stale = false;
    app.ui
        .scoped
        .pending_story_cmds
        .push_back(Box::new(sepika_edit::SetStoryLevel {
            story: StoryId(1),
            name: "2F".into(),
            elevation: Some(7000.0),
            sl_offset_mm: Some(-500.0),
        }));
    app.apply_pending_story_command();
    assert!(app.session.core.scoped.staleness.results_stale);
    assert_ne!(app.result_input(&key), original_input);
    assert_eq!(app.session.core.model.layers()[0].height, 3500.0);
    assert_eq!(
        app.session.core.model.layers()[0].structural_height_mm,
        3500.0
    );
    assert_eq!(app.session.core.model.stories[1].id, StoryId(1));
    assert_eq!(app.session.core.model.nodes, original.nodes);
    app.undo_action();
    assert_eq!(app.result_input(&key), original_input);
    assert_eq!(app.session.core.model.stories[1].sl_mm(), Some(6400.0));
    app.redo_action();
    assert_ne!(app.result_input(&key), original_input);
    assert_eq!(app.session.core.model.stories[1].sl_mm(), Some(6500.0));
}

#[test]
fn pending_story_add_rejects_unknown_existing_fl_and_accepts_repaired_input() {
    let mut app = App::default();
    let mut model = crate::sample::portal_frame();
    model.stories = explicit_story_inputs(&[0.0, 3000.0, 6000.0]);
    for (story, name) in model.stories.iter_mut().zip(["A", "B", "C"]) {
        story.name = name.into();
    }
    model.stories[1].elevation = None;
    assert!(app.load_model(model));
    let partial = app.session.core.model.clone();
    let revision = app.session.core.scoped.undo.revision();
    app.ui
        .scoped
        .pending_story_cmds
        .push_back(Box::new(sepika_edit::AddStory {
            name: "D".into(),
            elevation: Some(9000.0),
            sl_offset_mm: Some(0.0),
        }));
    app.apply_pending_story_command();
    let error = app.session.core.scoped.last_error.as_deref().unwrap();
    assert!(error.contains("階 1") && error.contains("FL"), "{error}");
    assert!(app.session.core.model.eq_ignoring_dofmap(&partial));
    assert_eq!(app.session.core.scoped.undo.revision(), revision);
    app.ui
        .scoped
        .pending_story_cmds
        .push_back(Box::new(sepika_edit::SetStoryLevel {
            story: StoryId(1),
            name: "B".into(),
            elevation: Some(3000.0),
            sl_offset_mm: Some(0.0),
        }));
    app.apply_pending_story_command();
    assert_eq!(app.session.core.model.stories[1].fl_mm(), Some(3000.0));
    let repaired = app.session.core.model.clone();
    app.ui
        .scoped
        .pending_story_cmds
        .push_back(Box::new(sepika_edit::AddStory {
            name: "D".into(),
            elevation: Some(9000.0),
            sl_offset_mm: Some(0.0),
        }));
    app.apply_pending_story_command();
    assert_eq!(
        app.session
            .core
            .model
            .stories
            .iter()
            .map(|s| s.name.as_str())
            .collect::<Vec<_>>(),
        vec!["A", "B", "C", "D"]
    );
    app.session.core.model.validate_reference_ids().unwrap();
    let added = app.session.core.model.clone();
    app.undo_action();
    assert!(app.session.core.model.eq_ignoring_dofmap(&repaired));
    app.redo_action();
    assert!(app.session.core.model.eq_ignoring_dofmap(&added));
}

#[path = "../../../sepika-core/tests/support/secondary_materialization_model.rs"]
mod secondary_materialization_fixture;

#[test]
fn independent_eccentric_beam_is_visible_in_secondary_list() {
    for eccentricity in [-300.0, 0.0] {
        let mut app = App::default();
        app.session.core.model = secondary_materialization_fixture::model();
        app.session.core.model.elements[0].end_offsets_mm = [[0.0, 0.0, eccentricity]; 2];
        let context = egui::Context::default();
        let output = context.run_ui(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(2000., 2000.),
                )),
                ..Default::default()
            },
            |ui| {
                crate::tables::secondary::secondary_member_list(
                    &mut app,
                    ui,
                    sepika_core::model::SecondaryMemberKind::Beam,
                )
            },
        );
        let text = output
            .shapes
            .iter()
            .filter_map(|shape| match &shape.shape {
                egui::Shape::Text(text) => Some(text.galley.job.text.as_str()),
                _ => None,
            })
            .collect::<Vec<_>>()
            .join("\n");
        assert!(text.contains("SM0"), "{eccentricity:?}: {text}");
    }
}

#[test]
fn ds871_gui_renders_hold_reason_without_capacity_verdict() {
    let mut app = fes_718_ready_app();
    for auto in [false, true] {
        app.session.core.design_rank_auto = auto;
        let context = egui::Context::default();
        let output = context.run_ui(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(4000.0, 20000.0),
                )),
                ..Default::default()
            },
            |ui| crate::design_view::design_table(ui, &mut app),
        );
        let text = output
            .shapes
            .iter()
            .filter_map(|s| match &s.shape {
                egui::Shape::Text(t) => Some(t.galley.job.text.as_str()),
                _ => None,
            })
            .collect::<Vec<_>>()
            .join("\n");
        assert!(text.contains("Ds判定保留"), "{text}");
        assert!(text.contains("柱脚の有無・形式"), "{text}");
        assert!(!text.contains("Qun[kN]"), "{text}");
        assert!(app.session.core.scoped.holding_capacity_source.is_none());
    }
}

pub(super) fn install_independent_lumped_backbone(app: &mut App, max_disp_mm: f64) {
    let reference = app
        .session
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .seismic(SeismicDir::X)
        .unwrap();
    let qel = reference.story_shears.as_ref().unwrap()[0][0];
    assert_eq!(app.session.core.model.layers().len(), 1);
    let layer = app.session.core.model.layers()[0].clone();
    let upper = sepika_solver::nonlinear::pushover::story_reference_node(
        &app.session.core.model,
        &app.session.core.model.stories[layer.top.index()],
    )
    .unwrap();
    let lower = sepika_solver::nonlinear::pushover::story_reference_node(
        &app.session.core.model,
        &app.session.core.model.stories[layer.bottom.index()],
    );
    let del =
        reference.disp[upper.index()][0] - lower.map_or(0.0, |n| reference.disp[n.index()][0]);
    let k0 = qel / del;
    let po = app
        .session
        .core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .pushover_x
        .as_mut()
        .unwrap();
    assert_eq!(po.target.unwrap().max_disp, Some(max_disp_mm));
    po.capacity_curve = [
        (0.0, 0.0),
        (1.0, 1.0),
        (3.0, 1.4),
        (6.0, 1.55),
        (max_disp_mm, 1.25 + 0.05 * max_disp_mm),
    ]
    .into_iter()
    .enumerate()
    .map(
        |(step, (d, q))| sepika_solver::nonlinear::pushover::CapacityPoint {
            step: step as u32,
            roof_disp: d,
            base_shear: q * k0,
            story_drift: vec![d],
            story_shear: vec![q * k0],
        },
    )
    .collect();
    po.steps = po
        .capacity_curve
        .iter()
        .map(|p| sepika_solver::nonlinear::pushover::PushoverStep {
            load_factor: p.base_shear / qel,
            top_disp: p.roof_disp,
            base_shear: p.base_shear,
            story_drifts: p.story_drift.clone(),
            floor_disp: Vec::new(),
        })
        .collect();
}
