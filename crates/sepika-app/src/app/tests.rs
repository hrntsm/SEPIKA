use super::*;
use sepika_core::model::{DL_CASE_NAME, LL_FRAME_CASE_NAME};
use sepika_job::settings::ThDampingModel;

#[path = "../../tests/support/holding_clear_span.rs"]
pub(super) mod holding_clear_span;

include!("../../tests/support/application_fixtures.rs");

pub(crate) use crate::app::test_support::*;

pub(super) fn use_standard_two_axis_panel_columns(
    model: &mut sepika_core::model::Model,
    joint_nodes: &[NodeId],
) {
    use sepika_core::model::FrameSectionUse;
    use sepika_core::section_shape::SectionShape;

    let mut section = SectionShape::SteelBox {
        height: 300.0,
        width: 300.0,
        thick: 15.0,
        horizontal_thick: 15.0,
        corner_r: Some(0.0),
    }
    .to_section(SectionId(0), "正方形等厚鋼管柱".into());
    section.frame_use = Some(FrameSectionUse::Column);
    section.material = model.sections[0].material;
    model.sections[0] = section;
    for &joint_node in joint_nodes {
        let mut far = model.node(joint_node).unwrap().clone();
        far.id = NodeId(model.nodes.len() as u32);
        far.coord[2] += 3_000.0;
        far.restraint = sepika_core::dof::Dof6Mask::FREE;
        far.support_spring = Some([1.0e8; 6]);
        let story = model
            .stories
            .iter()
            .find(|story| story.sl_mm() == Some(far.coord[2]))
            .map(|story| story.id)
            .unwrap_or_else(|| {
                let id = StoryId(
                    model
                        .stories
                        .iter()
                        .map(|story| story.id.0 + 1)
                        .max()
                        .unwrap_or(0),
                );
                model.stories.push(sepika_core::model::Story::new(
                    id,
                    format!("{}F", id.0 + 1),
                    Some(far.coord[2]),
                    Some(0.0),
                ));
                id
            });
        far.story = Some(story);
        let mut upper = model.elements[0].clone();
        upper.id = ElemId(model.elements.len() as u32);
        upper.nodes = [joint_node, far.id].into_iter().collect();
        model.nodes.push(far);
        model.elements.push(upper);
    }
}

fn analyze_frame_gravity(app: &mut App) {
    let index = app.core.model.ultimate_gravity_combination.unwrap();
    let terms = app.core.model.combinations[index].terms.clone();
    for (id, factor) in terms.into_iter().rev() {
        if factor != 0.0 {
            app.run_linear_static(id);
            assert!(
                app.core.scoped.last_error.is_none(),
                "{:?}",
                app.core.scoped.last_error
            );
        }
    }
}

use sepika_core::ids::StoryId;
use sepika_core::model::MaterialCategory;
use sepika_core::model::{FloorRegion, SlabPlate};

/// テストが書き込む一時ディレクトリ（プロセス ID 入り）。
/// `std::env::temp_dir()` 直下へ固定名で書き込むと、同一マシンで並行する
/// 別プロセスのテスト実行と衝突するため、プロセスごとに一意なサブディレクトリを
/// 介する（同一プロセス内はテストごとの固有ファイル名で分離する）。
pub(super) fn test_tmp() -> std::path::PathBuf {
    let d = std::env::temp_dir().join(format!("sepika-test-{}", std::process::id()));
    let _ = std::fs::create_dir_all(&d);
    d
}

#[test]
fn test_run_design_check_empty_model() {
    let mut app = App::default();
    app.run_design_check();
    assert!(
        app.core.scoped.results.is_none()
            || app
                .core
                .scoped
                .results
                .as_ref()
                .unwrap()
                .member_checks
                .is_empty()
    );
}

#[test]
fn test_event_log_caps_entries() {
    let mut log = EventLog::default();
    for i in 0..1001 {
        log.push(LogLevel::Info, format!("msg{i}"));
    }
    assert_eq!(log.entries.len(), 1000);
    assert_eq!(log.entries.first().unwrap().message, "msg1");
    assert_eq!(log.entries.last().unwrap().message, "msg1000");
}

#[test]
fn test_request_analysis_waits_for_unset_region_confirmation() {
    use sepika_core::ids::{ElemId, NodeId};
    use sepika_core::model::{
        ElementData, ElementKind, EndCondition, ForceRegime, LocalAxis, Node,
    };
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.run_linear_static(LoadCaseId(0));
    let before = app.current_static().unwrap().disp.clone();
    let mut model = sepika_core::Model::default();
    for (i, (x, y)) in [(0.0, 0.0), (4000.0, 0.0), (4000.0, 4000.0), (0.0, 4000.0)]
        .into_iter()
        .enumerate()
    {
        model.nodes.push(Node {
            id: NodeId(i as u32),
            coord: [x, 0.0, y],
            restraint: Default::default(),
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    for (i, (a, b)) in [(0u32, 1u32), (1, 2), (2, 3), (3, 0)]
        .into_iter()
        .enumerate()
    {
        model.elements.push(ElementData {
            id: ElemId(i as u32),
            kind: ElementKind::Beam,
            nodes: [NodeId(a), NodeId(b)].into_iter().collect(),
            section: None,
            local_axis: LocalAxis {
                ref_vector: [0.0, 0.0, 1.0],
            },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        });
    }
    app.core.model = model;
    for element in &mut app.core.model.elements {
        element.local_axis.ref_vector = [0.0, 1.0, 0.0];
    }
    app.core.model.stories = [0.0, 4000.0]
        .into_iter()
        .enumerate()
        .map(|(i, fl)| {
            sepika_core::model::Story::new(
                sepika_core::ids::StoryId(i as u32),
                format!("{i}F"),
                Some(fl),
                Some(0.0),
            )
        })
        .collect();
    set_floor_test_self_weight_geometry(&mut app.core.model);
    app.core.model.rebuild_assignment_regions().unwrap();
    let unset = app.core.model.unset_plate_assignment_regions();
    assert!(unset.0.is_empty());
    assert!(!unset.1.is_empty());
    app.request_analysis(crate::app::PendingAnalysis::StaticAll);
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    assert!(
        app.core.scoped.pending_unset_analysis.is_some(),
        "未設定があるので確認待ち"
    );
    assert!(app.core.scoped.job.is_none(), "確認前に計算を開始しない");

    app.cancel_pending_analysis();
    assert!(app.core.scoped.pending_unset_analysis.is_none());
    assert_eq!(app.current_static().unwrap().disp, before);
    app.request_analysis(crate::app::PendingAnalysis::StaticAll);

    app.resume_pending_analysis();
    assert!(app.core.scoped.pending_unset_analysis.is_none());
    assert!(
        app.core.scoped.unset_regions_ack.is_some(),
        "続行時に確認済みの対象集合を記録する"
    );
}

#[test]
fn request_analysis_rejects_unset_floor_before_confirmation() {
    let mut model = make_square_slab_test_model();
    model.slabs.clear();
    model.floor_regions[0].slab_ids.clear();
    model.floor_assignment_regions = Default::default();
    set_floor_test_self_weight_geometry(&mut model);
    model.rebuild_assignment_regions().unwrap();
    assert!(!model.unset_plate_assignment_regions().0.is_empty());
    let mut app = App {
        core: AppCore {
            model,
            ..Default::default()
        },
        ..Default::default()
    };
    app.request_analysis(crate::app::PendingAnalysis::StaticAll);
    let error = app.core.scoped.last_error.as_ref().unwrap();
    assert!(
        error.contains("床板割当領域") && error.contains("未設定"),
        "{error}"
    );
    assert!(app.core.scoped.pending_unset_analysis.is_none());
    assert!(app.core.scoped.job.is_none());
}

#[test]
fn test_load_model_resets_model_bound_core_state() {
    let mut app = App::default();
    app.core.scoped.lumped_wave_library_selection = Some("旧波形.csv".into());
    app.core.scoped.lumped_wave_library_selected_sha256 = Some("dummy".into());
    app.core.scoped.project_path = Some(std::path::PathBuf::from("/tmp/旧.ovika"));
    app.core.scoped.ds_wall_details.push("旧モデルの壁".into());

    app.load_model(crate::sample::portal_frame());

    assert!(app.core.scoped.lumped_wave_library_selection.is_none());
    assert!(app
        .core
        .scoped
        .lumped_wave_library_selected_sha256
        .is_none());
    assert!(app.core.scoped.project_path.is_none());
    assert!(app.core.scoped.ds_wall_details.is_empty());
}

#[test]
fn 準備後の部材から主従両側の拘束を重複なく参照する() {
    use frame_review::{PreparedTarget, RelatedConstraint};
    use sepika_core::{
        dof::{Dof, Dof6Mask},
        model::Constraint,
    };
    let mut app = App::default();
    let mut model = aligned_portal_frame();
    model.constraints.extend([
        Constraint::RigidLink {
            master: NodeId(1),
            slaves: vec![NodeId(2)],
            dofs: Dof6Mask::PINNED,
        },
        Constraint::Mpc {
            master: NodeId(2),
            terms: vec![(NodeId(1), Dof::Uz, 2.)],
        },
    ]);
    assert!(app.load_model(model));
    let review = app.frame_review_task(None, 1., true)();
    let frame = review.prepared.as_ref().unwrap().as_ref().unwrap();
    assert_eq!(frame.mpcs[0].source, frame_review::MpcSource::RigidLink);
    for id in [ElemId(0), ElemId(1), ElemId(2)] {
        let rows = review.related_constraints(PreparedTarget::Member(id));
        assert_eq!(
            rows.iter()
                .filter(|r| **r == RelatedConstraint::Mpc(0))
                .count(),
            1
        );
        let links = rows.iter().filter(|r| {
            matches!(
                r,
                RelatedConstraint::Link {
                    master: NodeId(1),
                    node: NodeId(2),
                    ..
                }
            )
        });
        assert_eq!(links.count(), 1);
    }
    assert!(review
        .related_constraints(PreparedTarget::Segment(ElemId(1), 1))
        .is_empty());
}

#[test]
fn test_run_linear_static_applies_auto_rigid_zones() {
    let mut app = App::default();
    app.load_model(aligned_portal_frame());

    assert_eq!(app.core.model.elements[1].rigid_zone.length_i, 0.0);
    assert_eq!(app.core.model.elements[1].rigid_zone.face_i_or_zero(), 0.0);

    app.run_linear_static(LoadCaseId(0));
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );

    // 柱せい300 mm、梁せい400 mmの直交接合部。
    let beam = &app.core.model.elements[1];
    assert!(
        (beam.rigid_zone.length_i - 50.0).abs() < 1e-9,
        "length_i={}",
        beam.rigid_zone.length_i
    );
    assert!(
        (beam.rigid_zone.face_i_or_zero() - 150.0).abs() < 1e-9,
        "face_i={}",
        beam.rigid_zone.face_i_or_zero()
    );

    let col = &app.core.model.elements[0];
    assert!(
        (col.rigid_zone.length_j - 125.0).abs() < 1e-9,
        "length_j={}",
        col.rigid_zone.length_j
    );
    assert!(
        (col.rigid_zone.face_j_or_zero() - 200.0).abs() < 1e-9,
        "face_j={}",
        col.rigid_zone.face_j_or_zero()
    );
    assert_eq!(col.rigid_zone.face_i_or_zero(), 0.0);
}

#[test]
fn test_run_design_check_filters_to_design_positions() {
    let mut app = App::default();
    app.load_model(aligned_portal_frame());
    app.run_linear_static(LoadCaseId(0));
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );

    let member_checks = &app.core.scoped.results.as_ref().unwrap().member_checks;
    assert!(!member_checks.is_empty());
    let positions_of = |elem: ElemId| -> Vec<f64> {
        member_checks
            .iter()
            .find(|m| m.elem == elem)
            .map(|m| m.positions.iter().map(|p| p.xi).collect())
            .unwrap_or_default()
    };

    let beam_positions: Vec<f64> = positions_of(ElemId(1));
    assert!(
        !beam_positions.iter().any(|p| *p < 1e-6),
        "梁の節点芯(i端)が検定対象に残っている: {:?}",
        beam_positions
    );
    assert!(
        !beam_positions.iter().any(|p| (*p - 1.0).abs() < 1e-6),
        "梁の節点芯(j端)が検定対象に残っている: {:?}",
        beam_positions
    );
    assert!(
        beam_positions.iter().any(|p| (*p - 0.5).abs() < 1e-6),
        "梁の中央が検定対象から抜けている: {:?}",
        beam_positions
    );

    let col_positions: Vec<f64> = positions_of(ElemId(0));
    assert!(
        col_positions.iter().any(|p| *p < 1e-6),
        "剛域のない柱脚(節点芯)が検定対象から抜けている: {:?}",
        col_positions
    );
    assert!(
        !col_positions.iter().any(|p| (*p - 1.0).abs() < 1e-6),
        "柱頭の節点芯が検定対象に残っている: {:?}",
        col_positions
    );
}

#[test]
fn test_analysis_runs_with_non_structural_nodes_on_base_floor() {
    use sepika_core::dof::Dof6Mask;
    use sepika_core::ids::StoryId;

    let mut model = crate::sample::portal_frame();
    let free_id = NodeId(model.nodes.len() as u32);
    model.nodes.push(sepika_core::model::Node {
        id: free_id,
        coord: [3000.0, 0.0, 0.0],
        restraint: Dof6Mask::FREE,
        mass: None,
        story: None,
        support_spring: None,
    });
    // この架構に小梁を置くと、閉じた床領域がないため未所属エラーで解析前チェックが止まる。

    let mut app = App::default();
    app.load_model(model);
    app.run_preparation();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );

    // 基部の剛床代表節点は面内 3 成分とも拘束される（剛性が写らないため）。
    let base_master = app
        .core
        .model
        .constraints
        .iter()
        .find_map(|c| match c {
            sepika_core::model::Constraint::RigidDiaphragm { story, master, .. }
                if *story == StoryId(0) =>
            {
                Some(*master)
            }
            _ => None,
        })
        .expect("基部の床にも剛床がある");
    let r = app.core.model.nodes[base_master.index()].restraint;
    assert!(r.is_fixed(sepika_core::dof::Dof::Ux));
    assert!(r.is_fixed(sepika_core::dof::Dof::Uy));
    assert!(r.is_fixed(sepika_core::dof::Dof::Rz));

    app.run_linear_static(LoadCaseId(0));
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    app.run_seismic(SeismicDir::X);
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
}

#[test]
fn test_sync_seismic_approx_mode_syncs_ex_ey_without_eigen() {
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    assert_eq!(
        app.core.analysis_cfg.ai_mode,
        AiMode::Approx,
        "既定は略算のはず"
    );
    app.generate_stories_action();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    assert!(
        app.core.scoped.last_notice.is_none(),
        "略算モードでは注意メッセージは出ないはず: {:?}",
        app.core.scoped.last_notice
    );
    assert!(
        app.core.scoped.results.is_none(),
        "固有値解析は実行されていないはず"
    );

    let ex = app
        .core
        .model
        .load_cases
        .iter()
        .find(|lc| lc.name == EX_CASE_NAME)
        .expect("EXケースが同期されるはず");
    assert!(!ex.nodal.is_empty(), "EXには水平力が入っているはず");
    let ey = app
        .core
        .model
        .load_cases
        .iter()
        .find(|lc| lc.name == EY_CASE_NAME)
        .expect("EYケースが同期されるはず");
    assert!(!ey.nodal.is_empty(), "EYには水平力が入っているはず");
}

#[test]
fn test_sync_seismic_semiprecise_without_eigen_sets_notice_and_skips() {
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.generate_stories_action();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let ex_before = app
        .core
        .model
        .load_cases
        .iter()
        .find(|lc| lc.name == EX_CASE_NAME)
        .cloned()
        .expect("EXケースが同期されているはず");

    app.core.analysis_cfg.ai_mode = AiMode::SemiPrecise;
    app.core.scoped.last_notice = None;
    app.sync_seismic_load_cases_action();

    assert!(
        app.core.scoped.last_notice.is_some(),
        "固有値解析未実行時は注意メッセージが設定されるはず"
    );
    let ex_after = app
        .core
        .model
        .load_cases
        .iter()
        .find(|lc| lc.name == EX_CASE_NAME)
        .cloned()
        .expect("EXケースは残っているはず（削除されない）");
    assert!(!ex_before.nodal.is_empty());
    assert!(ex_after.nodal.is_empty());

    app.core.scoped.last_error = None;
    app.run_seismic(SeismicDir::X);
    assert!(
        app.core.scoped.last_error.is_some(),
        "SemiPreciseで固有値解析未実行ならrun_seismicはエラーを返すはず"
    );
}

#[test]
fn standard_seismic_cases_reject_manual_nodal_and_member_loads() {
    use sepika_core::model::{MemberLoad, MemberLoadKind};
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.generate_stories_action();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );

    let ex = app
        .core
        .model
        .load_cases
        .iter()
        .find(|lc| lc.name == EX_CASE_NAME)
        .expect("EXケースが生成されているはず");
    let ex_id = ex.id;
    let auto_before = ex.nodal.len();
    assert!(auto_before > 0, "Ai 分布の水平力が入っているはず");

    let manual = sepika_core::model::NodalLoad::manual(
        sepika_core::ids::NodeId(0),
        [1234.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    );
    assert!(!app.core.scoped.undo.run(
        &mut app.core.model,
        Box::new(sepika_edit::AddNodalLoad {
            lc: ex_id,
            load: manual,
        }),
    ));
    let member = MemberLoad::manual(
        app.core.model.elements[0].id,
        [1.0, 0.0, 0.0],
        MemberLoadKind::Point { a: 0.0, p: 100.0 },
    );
    assert!(!app.core.scoped.undo.run(
        &mut app.core.model,
        Box::new(sepika_edit::AddMemberLoad {
            lc: ex_id,
            load: member
        }),
    ));

    app.sync_auto_load_cases_action();

    let ex = app
        .core
        .model
        .load_cases
        .iter()
        .find(|lc| lc.id == ex_id)
        .unwrap();
    assert!(ex.manual_nodal().next().is_none());
    assert!(ex.member.is_empty());
    assert_eq!(
        ex.nodal.iter().filter(|nl| nl.source.is_auto()).count(),
        auto_before,
        "自動生成分は増減せず作り直されるだけ"
    );
}

#[test]
fn standard_wall_share_report_requires_current_case_input() {
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.generate_stories_action();
    let ex = app
        .core
        .model
        .load_cases
        .iter()
        .find(|case| case.name == EX_CASE_NAME)
        .unwrap()
        .id;
    app.run_linear_static(ex);
    let rows = crate::summary::seismic_wall_shares(&app, SeismicDir::X).unwrap();
    let [row] = rows else {
        panic!("1 層の結果を取得できません: {rows:?}");
    };
    let expected = row.result.as_ref().unwrap();
    assert_eq!(expected.ratio, 0.0);
    let csv = crate::summary::build_report_csv(&app);
    assert!(csv.contains("[耐力壁負担割合（一次設計）]"));
    assert!(csv.contains("EY,,,,,,\"標準地震ケースの解析結果がありません\""));

    let expected = (expected.total_n, expected.wall_n, expected.ratio);
    let path = test_tmp().join("standard-wall-share-report.ovika");
    app.save_project_to(path.clone());
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let mut loaded = App::default();
    loaded.open_project_from(path);
    let rows = crate::summary::seismic_wall_shares(&loaded, SeismicDir::X).unwrap();
    let [row] = rows else {
        panic!("保存した1層の結果を取得できません: {rows:?}");
    };
    let actual = row.result.as_ref().unwrap();
    assert_eq!((actual.total_n, actual.wall_n, actual.ratio), expected);

    loaded.core.model.nodes[0].coord[0] += 10.0;
    assert!(crate::summary::seismic_wall_shares(&loaded, SeismicDir::X).is_err());
}

#[test]
fn standard_seismic_preparation_explains_an_explicit_diaphragm_ci() {
    use sepika_core::model::Constraint;
    let mut app = App::default();
    app.load_model(seismic_freshness_fixture::two_storeys_with_manual_floor_weight());
    app.run_preparation();
    let ci_override = app
        .core
        .model
        .constraints
        .iter_mut()
        .find_map(|constraint| match constraint {
            Constraint::RigidDiaphragm {
                story, ci_override, ..
            } if story.0 > 0 => Some(ci_override),
            _ => None,
        })
        .unwrap();
    *ci_override = Some(0.3);
    app.run_preparation();
    let summary = app.core.scoped.preparation.as_ref().unwrap();
    assert!(summary.seismic.is_none());
    assert!(summary
        .seismic_note
        .as_deref()
        .is_some_and(|reason| reason.contains("Ci 直接指定")));
}

#[test]
fn test_generate_stories_action_reuses_rep_node_on_regenerate() {
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    let n0 = app.core.model.nodes.len();
    assert!(app.core.model.generated_masters.is_empty());

    app.generate_stories_action();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let n1 = app.core.model.nodes.len();
    assert_eq!(n1, n0 + 2, "剛床代表節点が階の数だけ新規生成される");
    assert_eq!(app.core.model.generated_masters.len(), 2);
    let masters_after_first = app.core.model.generated_masters.clone();
    assert!(app.core.model.validate().is_ok());

    app.generate_stories_action();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    assert_eq!(
        app.core.model.nodes.len(),
        n1,
        "再生成でノード数が増えてはいけない（代表節点の再利用）"
    );
    assert_eq!(app.core.model.generated_masters, masters_after_first);
    assert!(app.core.model.validate().is_ok());

    app.run_eigen(1);
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    app.run_seismic(SeismicDir::X);
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
}

#[test]
fn test_time_history_y_direction_flow() {
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.core.analysis_cfg.th_duration = 2.0;
    app.core.analysis_cfg.th_dir = ThDir::Y;
    app.run_time_history_sample();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let th = app
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .time_history
        .as_ref()
        .unwrap();
    assert!(
        th.history.record_dir_y,
        "th_dir=Y なのに代表応答の記録方向が X のままです"
    );
    assert!(
        th.history.node_disp.iter().any(|v| v.abs() > 1e-6),
        "応答がゼロのままです"
    );
    assert!(
        th.history.node.is_some(),
        "代表応答の記録節点が設定されていません"
    );

    app.core.analysis_cfg.th_dir = ThDir::Xy;
    app.run_time_history_sample();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let th = app
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .time_history
        .as_ref()
        .unwrap();
    let peak_x = th.peak_disp.iter().map(|d| d[0].abs()).fold(0.0, f64::max);
    let peak_y = th.peak_disp.iter().map(|d| d[1].abs()).fold(0.0, f64::max);
    assert!(
        peak_x > 1e-6 && peak_y > 1e-6,
        "X+Y の 2 成分が応答に現れるべき: x={peak_x}, y={peak_y}"
    );
}

#[test]
fn time_history_sample_and_csv_entries_preserve_instantaneous_sample_times() {
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.core.analysis_cfg.th_dt = 0.02;
    app.core.analysis_cfg.th_duration = 0.05;
    app.run_time_history_sample();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let th = app
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .time_history
        .as_ref()
        .unwrap();
    assert_eq!(th.time, vec![0.0, 0.02, 0.04, 0.06]);
    assert_eq!(th.recording.as_ref().unwrap().frame_time, th.time);
    app.core.analysis_cfg.th_substeps = 4_u16.try_into().unwrap();
    let cfg = app.core.analysis_cfg;
    let wave = app.ground_motion_or_report(&cfg, "10\n0\n").unwrap();
    assert_eq!(wave.dt, 0.02);
    assert_eq!(wave.accel_x.len(), 2);
    app.run_time_history(wave);
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let th = app
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .time_history
        .as_ref()
        .unwrap();
    assert_eq!(th.time, vec![0.0, 0.005, 0.01, 0.015, 0.02]);
    assert!(th.recording.as_ref().unwrap().node_disp[0]
        .iter()
        .all(|d| *d == [0.0; 6]));
}

#[test]
fn time_history_sample_entries_report_invalid_time_settings_before_starting_a_job() {
    for invalid in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        let mut app = App::default();
        app.core.analysis_cfg.th_duration = invalid;
        app.run_time_history_sample();
        assert!(app.core.scoped.last_error.is_some());
        assert!(app.core.scoped.job.is_none());
        app.core.scoped.last_error = None;
        app.core.analysis_cfg.lumped_th_dt = invalid;
        app.start_lumped_mass_sample_th_job();
        assert!(app.core.scoped.last_error.is_some());
        assert!(app.core.scoped.job.is_none());
    }
}

/// 等質量等剛性のせん断モデル（軸ばねの直列、Ux 方向のみ自由、`n` 層）。
/// portal_frame は平面骨組で弱軸・面外方向の縮約後自由度が多く、
/// 固有値解析(部分空間反復)が n_modes=2 で不安定になりやすいため、
/// Rayleigh 減衰(1次・2次固有値が必要)のテストには本モデルを用いる。
fn shear_model(n: usize) -> sepika_core::model::Model {
    use sepika_core::dof::Dof6Mask;
    use sepika_core::ids::MaterialId;
    use sepika_core::model::{
        ElementData, ElementKind, EndCondition, ForceRegime, LocalAxis, Material, Model, Node,
        Section,
    };
    const FREE_UX: Dof6Mask = Dof6Mask(0b111110);
    let k = 1000.0_f64;
    let m = 1.0_f64;
    let young = k * 1000.0; // EA/L = young*1/1000 = k
    let node = |id: u32, x: f64, restraint: Dof6Mask, mass: Option<[f64; 6]>| Node {
        id: NodeId(id),
        coord: [x, 0.0, 0.0],
        restraint,
        mass,
        story: None,
        support_spring: None,
    };
    let beam = |id: u32, a: u32, b: u32| ElementData {
        id: ElemId(id),
        kind: ElementKind::Beam,
        nodes: smallvec::smallvec![NodeId(a), NodeId(b)],
        section: Some(SectionId(0)),
        local_axis: LocalAxis {
            ref_vector: [0.0, 0.0, 1.0],
        },
        end_cond: [EndCondition::Fixed, EndCondition::Fixed],
        force_regime: ForceRegime::default(),
        rigid_zone: Default::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    };
    let mut nodes = vec![node(0, 0.0, Dof6Mask::FIXED, None)];
    for i in 1..=n {
        nodes.push(node(
            i as u32,
            i as f64 * 1000.0,
            FREE_UX,
            Some([m, 0.0, 0.0, 0.0, 0.0, 0.0]),
        ));
    }
    let elements: Vec<ElementData> = (0..n)
        .map(|i| beam(i as u32, i as u32, i as u32 + 1))
        .collect();
    Model {
        nodes,
        elements,
        sections: vec![Section {
            frame_use: Some(sepika_core::model::FrameSectionUse::Girder),
            id: SectionId(0),
            name: "spring".into(),
            area: 1.0,
            iy: 1.0,
            iz: 1.0,
            j: 1.0,
            depth: 1.0,
            width: 1.0,
            as_y: 1.0,
            as_z: 1.0,
            floor: None,
            panel_thickness: None,
            thickness: None,
            shape: None,
            material: Some(MaterialId(0)),
            rebar_material: None,
            shear_rebar_material: None,
            property_basis: Default::default(),
        }],
        materials: vec![Material {
            approved_rebar: Default::default(),
            strength_factor: None,
            concrete_class: Default::default(),
            id: MaterialId(0),
            name: "mat".into(),
            category: MaterialCategory::Steel,
            young,
            poisson: 0.0,
            density: 0.0,
            shear: None,
            fc: None,
            fy: None,
        }],
        ..Default::default()
    }
}

#[test]
fn test_time_history_rayleigh() {
    let mut app = App::default();
    app.load_model(shear_model(2));
    app.core.analysis_cfg.th_duration = 2.0;
    app.core.analysis_cfg.th_damping_model = ThDampingModel::Rayleigh;
    app.run_time_history_sample();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let th = app
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .time_history
        .as_ref()
        .unwrap();
    assert!(!th.history.node_disp.is_empty());
    assert!(
        th.history.node_disp.iter().any(|v| v.abs() > 1e-6),
        "応答がゼロのままです"
    );
}

#[test]
fn test_time_history_rayleigh_requires_two_modes() {
    let mut app = App::default();
    app.load_model(shear_model(1));
    app.core.analysis_cfg.th_damping_model = ThDampingModel::Rayleigh;
    app.run_time_history_sample();
    let err = app
        .core
        .scoped
        .last_error
        .as_deref()
        .expect("モード数不足のエラーが設定されるはず");
    assert!(
        err.contains("Rayleigh 減衰には 2 次までの固有値が必要です"),
        "{err}"
    );
    assert!(app
        .core
        .scoped
        .results
        .as_ref()
        .is_none_or(|r| r.time_history.is_none()));
}

#[test]
fn test_nonlinear_time_history_flow_records_story_response() {
    let mut app = App::default();
    app.load_model(without_panel_zones(crate::sample::portal_frame()));
    app.generate_stories_action();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    app.core.analysis_cfg.th_nonlinear = true;
    app.core.analysis_cfg.th_duration = 1.0;
    app.run_time_history_sample();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let th = app
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .time_history
        .as_ref()
        .unwrap();
    let recording = th
        .recording
        .as_ref()
        .expect("非線形時刻歴でも recording が入るはず");
    assert_eq!(
        recording.story_x.stories.len(),
        app.core.model.layer_count()
    );
    assert_eq!(
        recording.story_y.stories.len(),
        app.core.model.layer_count()
    );
    assert_eq!(
        recording.story_x.story_shear.len(),
        recording.frame_time.len()
    );
}

#[test]
fn test_story_shear_layer0_matches_history_base_shear() {
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.generate_stories_action();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    app.core.analysis_cfg.th_duration = 2.0;
    app.run_time_history_sample();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let th = app
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .time_history
        .as_ref()
        .unwrap();
    let recording = th.recording.as_ref().expect("recording should be present");
    let story = if th.history.record_dir_y {
        &recording.story_y
    } else {
        &recording.story_x
    };
    assert!(!story.story_shear.is_empty());
    let mut checked = 0;
    for (k, &t) in recording.frame_time.iter().enumerate() {
        let Some(step) = th.time.iter().position(|&tt| tt == t) else {
            continue;
        };
        let from_recording = story.story_shear[k][0];
        let from_history = th.history.base_shear[step];
        assert!(
            (from_recording - from_history).abs() < 1e-6 * from_history.abs().max(1.0),
            "t={t}: recording 1層目せん断力={from_recording} / history ベースシア={from_history}"
        );
        checked += 1;
    }
    assert!(checked > 0, "比較できたフレームが1件もありません");
}

#[test]
fn test_nonlinear_time_history_with_long_term_flow() {
    let mut app = App::default();
    app.load_model(without_panel_zones(crate::sample::portal_frame()));
    app.generate_stories_action();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    app.core.analysis_cfg.th_nonlinear = true;
    app.core.analysis_cfg.th_apply_long_term = true;
    app.core.analysis_cfg.th_duration = 1.0;
    app.run_time_history_sample();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let th = app
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .time_history
        .as_ref()
        .unwrap();
    assert!(th.applied_long_term, "ON 設定が計算まで届いていない");
    let recording = th.recording.as_ref().expect("recording が入るはず");
    let peak_uz = th
        .peak_disp
        .iter()
        .map(|d| d[2].abs())
        .fold(0.0_f64, f64::max);
    assert!(
        peak_uz > 1e-6,
        "長期載荷による鉛直変位が結果に反映されていません: {peak_uz}"
    );
    let frame0_axial = recording
        .member_forces
        .first()
        .into_iter()
        .flatten()
        .flatten()
        .flat_map(|mf| mf.at.iter())
        .map(|(_, f)| f[0].abs())
        .fold(0.0_f64, f64::max);
    assert!(
        frame0_axial > 1.0,
        "長期載荷フェーズの軸力が初期フレームに反映されていません: {frame0_axial}"
    );
}

#[test]
fn test_pushover_x_y_slots_and_view_dir() {
    use sepika_solver::statics::analysis::SeismicDir;

    let mut app = App::default();
    app.load_model(with_explicit_pushover_gravity(crate::sample::portal_frame()));
    app.generate_stories_action();
    let selected =
        &app.core.model.combinations[app.core.model.ultimate_gravity_combination.unwrap()];
    let mut selected_cases: Vec<_> = selected
        .terms
        .iter()
        .map(|(id, factor)| {
            assert_eq!(*factor, 1.0);
            *id
        })
        .collect();
    let mut original_long_term_cases: Vec<_> = app
        .core
        .model
        .load_cases
        .iter()
        .filter(|case| case.kind.is_long_term())
        .map(|case| case.id)
        .collect();
    selected_cases.sort();
    original_long_term_cases.sort();
    assert_eq!(selected_cases, original_long_term_cases);
    let dl = app
        .core
        .model
        .load_cases
        .iter()
        .find(|case| case.name == sepika_core::model::DL_CASE_NAME)
        .unwrap();
    assert!(!dl.nodal.is_empty() || !dl.member.is_empty());
    app.core.analysis_cfg.push_steps = 5;

    app.core.analysis_cfg.push_dir = SeismicDir::X;
    app.run_pushover();
    let qu_x = app.displayed_pushover().unwrap().qu;

    app.core.analysis_cfg.push_dir = SeismicDir::Y;
    app.run_pushover();
    let qu_y = app.displayed_pushover().unwrap().qu;

    assert!(app
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .pushover_x
        .is_some());
    assert!(app
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .pushover_y
        .is_some());
    assert_eq!(app.core.scoped.pushover_view_dir, SeismicDir::Y);

    app.set_pushover_view_dir(SeismicDir::X);
    assert_eq!(app.core.scoped.pushover_view_dir, SeismicDir::X);
    assert!((app.displayed_pushover().unwrap().qu - qu_x).abs() < 1e-6);
    app.set_pushover_view_dir(SeismicDir::Y);
    assert!((app.displayed_pushover().unwrap().qu - qu_y).abs() < 1e-6);
}

#[test]
fn async_eigen_job_invalidates_frame_preparation_only_when_ai_period_changes() {
    for mode in [AiMode::Approx, AiMode::SemiPrecise] {
        let mut app = App::default();
        assert!(app.load_model(crate::sample::portal_frame()));
        app.commit_analysis_settings(AnalysisSettings {
            ai_mode: mode,
            threads: 1,
            ..app.core.analysis_cfg
        });
        for first_run in [true, false] {
            app.start_eigen_job(1);
            assert!(app.core.scoped.job.is_some());
            assert!(app.prepared_frame_analysis().is_ok());
            let period_before = app.design_seismic_period().ok();
            let prepared_at = app.core.scoped.preparation.as_ref().unwrap().computed_at;
            wait_for_job(&mut app);
            assert_eq!(app.core.scoped.last_error, None);
            let period_after = app.design_seismic_period().unwrap();
            assert!(app.core.scoped.results.as_ref().unwrap().modal.is_some());
            assert_eq!(
                app.core.scoped.preparation.as_ref().unwrap().computed_at,
                prepared_at
            );
            if mode == AiMode::SemiPrecise && first_run {
                assert_eq!(period_before, None);
                assert_eq!(
                    app.prepared_frame_analysis().err(),
                    Some("現在の入力で準備計算を実行してください。")
                );
                app.run_preparation();
            } else {
                assert_eq!(period_before, Some(period_after));
            }
            assert!(app.prepared_frame_analysis().is_ok());
        }
    }
}

#[test]
fn test_async_pushover_job_flow() {
    let mut app = App::default();
    app.load_model(with_explicit_pushover_gravity(crate::sample::portal_frame()));
    app.generate_stories_action();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    app.core.analysis_cfg.push_steps = 10;

    app.start_pushover_job();
    assert!(app.core.scoped.job.is_some());

    wait_for_job(&mut app);

    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    assert!(app.core.scoped.job.is_none());
    let po = app
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .pushover_x
        .as_ref()
        .unwrap();
    assert!(!po.capacity_curve.is_empty());
}

#[test]
fn test_async_time_history_job_flow() {
    let mut app = App::default();
    app.load_model(without_panel_zones(crate::sample::portal_frame()));
    app.core.analysis_cfg.th_duration = 2.0;
    let wave = App::sample_wave(&app.core.analysis_cfg).unwrap();

    app.start_time_history_job(wave);
    assert!(app.core.scoped.job.is_some());
    assert_eq!(
        app.core.scoped.job.as_ref().unwrap().kind,
        AnalysisJobKind::TimeHistory { nonlinear: false }
    );

    wait_for_job(&mut app);

    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    assert!(app.core.scoped.job.is_none());
    let th = app
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .time_history
        .as_ref()
        .unwrap();
    assert!(th.history.node_disp.len() > 100);
    assert!(
        th.history.node_disp.iter().any(|v| v.abs() > 1e-6),
        "応答がゼロのままです"
    );

    app.generate_stories_action();
    app.core.analysis_cfg.th_nonlinear = true;
    app.core.analysis_cfg.th_duration = 1.0;
    app.start_time_history_job(App::sample_wave(&app.core.analysis_cfg).unwrap());
    assert_eq!(
        app.core.scoped.job.as_ref().unwrap().kind,
        AnalysisJobKind::TimeHistory { nonlinear: true }
    );
    wait_for_job(&mut app);
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
}

#[test]
fn test_start_job_while_running_is_rejected() {
    let mut app = App::default();
    app.load_model(with_explicit_pushover_gravity(crate::sample::portal_frame()));
    app.generate_stories_action();
    app.core.analysis_cfg.push_steps = 10;

    app.start_pushover_job();
    assert!(app.core.scoped.job.is_some());

    app.start_time_history_job(App::sample_wave(&app.core.analysis_cfg).unwrap());
    assert!(app.core.scoped.job.is_some());
    assert_eq!(
        app.core.scoped.job.as_ref().unwrap().kind,
        AnalysisJobKind::Pushover
    );

    wait_for_job(&mut app);

    assert!(app.core.scoped.job.is_none());
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    assert!(app
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .pushover_x
        .is_some());
    assert!(app
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .time_history
        .is_none());
}

#[test]
fn test_async_linear_static_job_flow() {
    let mut app_sync = App::default();
    app_sync.load_model(crate::sample::portal_frame());
    app_sync.run_linear_static(LoadCaseId(0));
    assert!(
        app_sync.core.scoped.last_error.is_none(),
        "{:?}",
        app_sync.core.scoped.last_error
    );
    let expected_disp = app_sync.core.scoped.results.as_ref().unwrap().statics[0]
        .1
        .disp
        .clone();

    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.start_linear_static_job(LoadCaseId(0));
    assert!(app.core.scoped.job.is_some());
    assert_eq!(
        app.core.scoped.job.as_ref().unwrap().kind.label(),
        "線形静的解析"
    );

    wait_for_job(&mut app);

    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    assert!(app.core.scoped.job.is_none());
    let bundle = app.core.scoped.results.as_ref().unwrap();
    let (_, static_once) = bundle
        .statics
        .iter()
        .find(|(k, _)| *k == StaticCaseKey::User(LoadCaseId(0)))
        .expect("線形静的解析結果が格納されるはず");
    assert_eq!(static_once.disp, expected_disp);
    assert_eq!(
        app.core.scoped.last_static,
        Some(StaticKey::Case(StaticCaseKey::User(LoadCaseId(0))))
    );
    assert!(!bundle.member_checks.is_empty());
}

#[test]
fn test_async_combination_job_flow() {
    let combo = sepika_core::model::LoadCombination {
        id: sepika_core::ids::LoadCombinationId(0),
        display_only: false,
        name: "G+Kx".into(),
        terms: vec![(LoadCaseId(0), 1.0), (LoadCaseId(1), 1.0)],
    };

    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.core.scoped.undo.run(
        &mut app.core.model,
        Box::new(sepika_edit::AddCombination {
            combo: combo.clone(),
        }),
    );

    app.start_combination_job(0);
    assert!(app.core.scoped.job.is_some());
    assert_eq!(
        app.core.scoped.job.as_ref().unwrap().kind.label(),
        "荷重組合せ解析"
    );

    wait_for_job(&mut app);

    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    assert!(app.core.scoped.job.is_none());
    let bundle = app.core.scoped.results.as_ref().unwrap();
    assert_eq!(bundle.combos.len(), 1);
    assert_eq!(bundle.combos[0].0, combo.name);
    assert!(!bundle.member_checks.is_empty());
    assert_eq!(app.core.scoped.last_static, Some(StaticKey::Combo(0)));
}

#[test]
fn test_async_static_all_job_flow() {
    let combos = vec![
        sepika_core::model::LoadCombination {
            id: sepika_core::ids::LoadCombinationId(0),
            display_only: false,
            name: "G+Kx".into(),
            terms: vec![(LoadCaseId(0), 1.0), (LoadCaseId(1), 1.0)],
        },
        sepika_core::model::LoadCombination {
            id: sepika_core::ids::LoadCombinationId(1),
            display_only: false,
            name: "G-Kx".into(),
            terms: vec![(LoadCaseId(0), 1.0), (LoadCaseId(1), -1.0)],
        },
    ];

    let mut app_sync = App::default();
    app_sync.load_model(crate::sample::portal_frame());
    app_sync.core.analysis_cfg.threads = 1;
    for combo in &combos {
        app_sync.core.scoped.undo.run(
            &mut app_sync.core.model,
            Box::new(sepika_edit::AddCombination {
                combo: combo.clone(),
            }),
        );
    }
    app_sync.run_static_all();
    assert!(
        app_sync.core.scoped.last_error.is_none(),
        "{:?}",
        app_sync.core.scoped.last_error
    );

    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.core.analysis_cfg.threads = 1;
    for combo in &combos {
        app.core.scoped.undo.run(
            &mut app.core.model,
            Box::new(sepika_edit::AddCombination {
                combo: combo.clone(),
            }),
        );
    }
    app.start_static_all_job();
    assert!(app.core.scoped.job.is_some());
    assert_eq!(
        app.core.scoped.job.as_ref().unwrap().kind.label(),
        "一括解析"
    );

    wait_for_job(&mut app);

    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    assert!(app.core.scoped.job.is_none());
    let bundle_sync = app_sync.core.scoped.results.as_ref().unwrap();
    let bundle = app.core.scoped.results.as_ref().unwrap();
    assert_eq!(bundle.combos.len(), bundle_sync.combos.len());
    for (i, ((name, _), (name_sync, _))) in bundle
        .combos
        .iter()
        .zip(bundle_sync.combos.iter())
        .enumerate()
    {
        let res = bundle.combo_response(i).unwrap();
        let res_sync = bundle_sync.combo_response(i).unwrap();
        assert_eq!(name, name_sync);
        assert_eq!(res.disp, res_sync.disp);
    }
    assert_eq!(
        app.core.scoped.last_static,
        app_sync.core.scoped.last_static
    );
}

#[test]
fn test_async_seismic_job_flow() {
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.generate_stories_action();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );

    app.start_seismic_job(SeismicDir::X);
    assert!(app.core.scoped.job.is_some());
    assert_eq!(
        app.core.scoped.job.as_ref().unwrap().kind.label(),
        "地震静的解析"
    );

    wait_for_job(&mut app);

    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    assert!(app.core.scoped.job.is_none());
    let bundle = app.core.scoped.results.as_ref().unwrap();
    assert!(bundle
        .statics
        .iter()
        .any(|(k, _)| *k == StaticCaseKey::Seismic(SeismicDir::X)));
    assert_eq!(
        app.core.scoped.last_static,
        Some(StaticKey::Case(StaticCaseKey::Seismic(SeismicDir::X)))
    );
    assert!(!bundle.member_checks.is_empty());
}

#[test]
fn test_save_and_open_project_roundtrip() {
    let dir = test_tmp().join("sepika_app_test_ovika");
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join("roundtrip.ovika");

    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.core.model.stress_cfg.consider_rigid_zones = false;
    app.core.model.stress_cfg.full_span_girder_loads = true;
    app.core.model.stress_cfg.rc_column_shear_method =
        sepika_core::model::RcColumnShearMethod::PrimaryYield;
    app.core.model.stress_cfg.rc_wing_shear_method =
        sepika_core::model::RcWingShearMethod::Amplified;
    app.core.model.stress_cfg.rc_column_rank_method =
        sepika_core::model::RcColumnRankMethod::OpeningEnvelope;
    app.core.analysis_cfg.rc_attached_shear = true;
    app.core.analysis_cfg.rc_beam_checks = sepika_design_jp::RcBeamChecks {
        average_only: true,
        centroid_bending: true,
        three_point_shear: true,
    };
    app.core.analysis_cfg.rc_shear_amplification[1] = sepika_design_jp::RcShearAmplification {
        route_two: true,
        factor: Some(2.3),
    };
    app.core.model.stress_cfg.wall_shear_area_method =
        sepika_core::model::WallShearAreaMethod::RectangularPlate;
    app.core.scoped.staleness.mark_edited();
    app.save_project_to(path.clone());
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    assert!(!app.core.scoped.staleness.unsaved_changes);
    assert_eq!(app.core.scoped.project_path.as_ref(), Some(&path));
    // ショートカット保存ではダイアログが開かず、通知がなければ成功を判別できない。
    assert!(
        app.core
            .scoped
            .last_notice
            .as_deref()
            .is_some_and(|n| n.contains("保存しました") && n.contains("roundtrip.ovika")),
        "{:?}",
        app.core.scoped.last_notice
    );

    let saved_model = app.core.model.clone();
    let mut app2 = App::default();
    app2.open_project_from(path.clone());
    assert!(
        app2.core.scoped.last_error.is_none(),
        "{:?}",
        app2.core.scoped.last_error
    );
    assert!(app2.core.model.eq_ignoring_dofmap(&saved_model));
    assert!(!app2.core.model.stress_cfg.consider_rigid_zones);
    assert!(app2.core.model.stress_cfg.full_span_girder_loads);
    assert_eq!(
        app2.core.model.stress_cfg.rc_column_rank_method,
        sepika_core::model::RcColumnRankMethod::OpeningEnvelope
    );
    assert_eq!(
        app2.core.model.stress_cfg.rc_column_shear_method,
        sepika_core::model::RcColumnShearMethod::PrimaryYield
    );
    assert_eq!(
        app2.core.model.stress_cfg.rc_wing_shear_method,
        sepika_core::model::RcWingShearMethod::Amplified
    );
    assert!(app2.core.analysis_cfg.rc_attached_shear);
    assert_eq!(
        app2.core.analysis_cfg.rc_beam_checks,
        app.core.analysis_cfg.rc_beam_checks
    );
    assert_eq!(
        app2.core.analysis_cfg.rc_shear_amplification,
        app.core.analysis_cfg.rc_shear_amplification
    );
    assert_eq!(app2.core.scoped.project_path.as_ref(), Some(&path));

    std::fs::remove_file(&path).ok();
}

#[test]
fn test_open_missing_files_set_error() {
    let mut app = App::default();
    app.open_project_from(std::path::PathBuf::from(
        "/nonexistent/dir/does_not_exist.ovika",
    ));
    assert!(app.core.scoped.last_error.is_some());
}

#[test]
fn test_combination_flow() {
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());

    let combo = sepika_core::model::LoadCombination {
        id: sepika_core::ids::LoadCombinationId(0),
        display_only: false,
        name: "G+Kx".into(),
        terms: vec![(LoadCaseId(0), 1.0), (LoadCaseId(1), 1.0)],
    };
    app.core.scoped.undo.run(
        &mut app.core.model,
        Box::new(sepika_edit::AddCombination { combo }),
    );

    app.run_combination(0);
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let bundle = app.core.scoped.results.as_ref().unwrap();
    assert_eq!(bundle.combos.len(), 1);
    assert!(!bundle.member_checks.is_empty());
    assert_eq!(app.core.scoped.last_static, Some(StaticKey::Combo(0)));
}

#[test]
fn test_run_static_all_without_combos_solves_load_cases_or_errors() {
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.core.analysis_cfg.threads = 1;
    assert!(app.core.model.combinations.is_empty());
    assert!(!app.core.model.load_cases.is_empty());

    app.run_static_all();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let bundle = app.core.scoped.results.as_ref().unwrap();
    assert_eq!(
        bundle.statics.len(),
        app.core.model.load_cases.len(),
        "全荷重ケースが単体で解かれるはず"
    );
    assert!(bundle.combos.is_empty());
    assert!(matches!(
        app.core.scoped.last_static,
        Some(StaticKey::Case(_))
    ));

    let mut empty = App::default();
    empty.load_model(sepika_core::model::Model::default());
    assert!(empty.core.model.load_cases.is_empty());

    empty.run_static_all();
    assert!(empty.core.scoped.last_error.is_some());
    assert!(empty.core.scoped.results.is_none());
}

#[test]
fn test_run_static_all_combo_is_linear_sum_of_cases() {
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.core.analysis_cfg.threads = 1;
    app.core.scoped.undo.run(
        &mut app.core.model,
        Box::new(sepika_edit::AddCombination {
            combo: sepika_core::model::LoadCombination {
                id: sepika_core::ids::LoadCombinationId(0),
                display_only: false,
                name: "G+Kx".into(),
                terms: vec![(LoadCaseId(0), 1.0), (LoadCaseId(1), -0.5)],
            },
        }),
    );

    app.run_static_all();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let bundle = app.core.scoped.results.as_ref().unwrap();
    let case = |id: LoadCaseId| {
        bundle
            .statics
            .iter()
            .find(|(k, _)| *k == StaticCaseKey::User(id))
            .map(|(_, s)| s)
            .expect("荷重ケース単体の結果があるはず")
    };
    let (c0, c1) = (case(LoadCaseId(0)), case(LoadCaseId(1)));
    let combo = &bundle.combo_response(0).unwrap();
    for (i, d) in combo.disp.iter().enumerate() {
        for (j, v) in d.iter().enumerate() {
            let expected = c0.disp[i][j] - 0.5 * c1.disp[i][j];
            assert!(
                (v - expected).abs() <= 1e-9 * expected.abs().max(1.0),
                "節点 {} 成分 {}: 組合せ {} ≠ 線形和 {}",
                i,
                j,
                v,
                expected
            );
        }
    }
}

#[test]
fn test_holding_capacity_flow() {
    let mut app = App::default();
    app.load_model(with_explicit_pushover_gravity(crate::sample::portal_frame()));

    assert!(app.compute_holding_capacity().is_err());

    app.generate_stories_action();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );

    app.run_seismic(SeismicDir::X);
    app.run_seismic(SeismicDir::Y);
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );

    assert!(app.compute_holding_capacity().is_err());

    app.core.analysis_cfg.push_steps = 10;
    app.run_pushover();
    select_holding_points(&mut app);
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );

    let (result, story_ranks) = app
        .compute_unconfirmed_holding_capacity()
        .expect("前提が揃えば Ok のはず");
    assert_eq!(result.stories.len(), 1);
    assert!(result.stories[0].qun > 0.0);
    assert!(result.stories[0].qu > 0.0, "{}", result.stories[0].qu);
    assert_eq!(story_ranks, vec![app.core.design_rank]);
    assert!(result.member_ranks.is_empty());
}

#[test]
fn coupled_story_uses_parallel_re_fes_and_warns_after_reopening() {
    let mut model = with_explicit_pushover_gravity(crate::sample::portal_frame());
    model.panel_zone = sepika_core::model::PanelZoneMode::None;
    model.elements[0].local_axis.ref_vector = [1.0, 1.0, 0.0];

    let mut app = App::default();
    assert!(app.load_model(model));
    app.generate_stories_action();
    app.run_seismic(SeismicDir::X);
    app.run_seismic(SeismicDir::Y);
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let rigidity_of = |app: &App, dir| {
        let result = app
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .seismic(dir)
            .unwrap();
        let [(layer, Ok(Some(rigidity)))] = result.story_rigidity.as_slice() else {
            panic!(
                "単層の剛床応答が地震静的結果に記録されていません: {:?}",
                result.story_rigidity
            );
        };
        assert_eq!(*layer, StoryId(1));
        *rigidity
    };
    let x = rigidity_of(&app, SeismicDir::X);
    assert_eq!(x, rigidity_of(&app, SeismicDir::Y));
    app.run_static_all();
    assert_eq!(x, rigidity_of(&app, SeismicDir::X));
    assert_eq!(x, rigidity_of(&app, SeismicDir::Y));

    let metric = crate::summary::seismic_story_metrics(&app).remove(0);
    assert_eq!(metric.rs, Ok(1.0));
    // X方向は全ての抵抗位置と荷重位置が同一の構面。
    assert_eq!(metric.re, Ok(0.));
    assert_eq!(metric.re_ok, Some(true));
    assert_eq!(metric.fes(), Ok(1.));
    assert!(metric
        .rigidity_cases
        .as_ref()
        .unwrap()
        .coupling_warning
        .is_some());

    let path =
        std::env::temp_dir().join(format!("sepika-coupled-story-{}.ovika", std::process::id()));
    app.save_project_to(path.clone());
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let mut loaded = App::default();
    loaded.open_project_from(path.clone());
    let _ = std::fs::remove_file(path);
    assert!(
        loaded.core.scoped.last_error.is_none(),
        "{:?}",
        loaded.core.scoped.last_error
    );
    assert_eq!(x, rigidity_of(&loaded, SeismicDir::X));
    assert_eq!(x, rigidity_of(&loaded, SeismicDir::Y));
    let restored = crate::summary::seismic_story_metrics(&loaded).remove(0);
    assert_eq!(restored.re, metric.re);
    assert_eq!(restored.rigidity_cases, metric.rigidity_cases);
    assert_eq!(restored.fes(), metric.fes());
    loaded.core.analysis_cfg.c0 += 0.01;
    let stale = crate::summary::seismic_story_metrics(&loaded).remove(0);
    assert_eq!(stale.re_reference, None);
    assert!(stale.re.unwrap_err().contains("一致しません"));

    app.core.analysis_cfg.push_steps = 10;
    app.run_pushover();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    select_holding_points(&mut app);
    let result = app.compute_unconfirmed_holding_capacity().unwrap().0;
    assert_eq!(result.stories[0].fes, 1.);
    assert!(result.stories[0].qun > 0.);
    let csv = crate::summary::build_report_csv(&app);
    assert!(csv.contains("Warn　偏心率 Re"));
    assert!(csv.contains("方向別断面剛性"));
}

#[test]
fn holding_capacity_uses_parallel_results_when_ordinary_drift_end_is_ambiguous() {
    let mut model = with_explicit_pushover_gravity(crate::sample::portal_frame());
    let mut middle = model.nodes[2].clone();
    middle.id = NodeId(4);
    middle.coord[2] -= 0.5;
    model.nodes.push(middle);
    let mut upper = model.elements[0].clone();
    upper.id = ElemId(3);
    upper.nodes[0] = NodeId(4);
    model.elements[0].nodes[1] = NodeId(4);
    model.elements.push(upper);

    let mut app = App::default();
    assert!(app.load_model(model));
    app.generate_stories_action();
    app.run_seismic(SeismicDir::X);
    app.run_seismic(SeismicDir::Y);
    app.core.analysis_cfg.push_steps = 10;
    app.core.analysis_cfg.seismic_dir = SeismicDir::X;
    app.run_pushover();
    select_holding_points(&mut app);
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let metric = crate::summary::seismic_story_metrics(&app).remove(0);
    let reason = metric.drift.as_ref().unwrap_err();
    assert!(reason.contains("上階SLの柱3"), "{reason}");
    assert!(crate::summary::build_report_csv(&app).contains(reason));
    let result = app.compute_unconfirmed_holding_capacity().unwrap().0;
    assert_eq!(result.stories[0].fes, metric.fes().unwrap());
    assert!(result.stories[0].qun > 0.0);
}

#[test]
fn test_holding_capacity_rejects_declared_brace_when_undetected() {
    use sepika_design_jp::secondary::holding_capacity::{FrameType, MemberRank};

    let mut app = App::default();
    app.load_model(with_explicit_pushover_gravity(crate::sample::portal_frame()));
    app.generate_stories_action();
    app.run_seismic(SeismicDir::X);
    app.run_seismic(SeismicDir::Y);
    app.core.analysis_cfg.push_steps = 10;
    app.run_pushover();
    select_holding_points(&mut app);
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );

    app.core.design_rank_auto = false;
    app.core.design_rank = MemberRank::FA;
    app.core.design_frame = FrameType::SteelBrace;
    let reason = app.compute_holding_capacity().err().expect("拒否される");
    assert!(
        reason.contains("宣言した壁・筋かい架構の負担力がありません"),
        "{reason}"
    );
    assert!(app.core.scoped.holding_capacity_source.is_none());
}

#[test]
fn test_holding_capacity_rank_auto_from_width_thickness() {
    use sepika_design_jp::secondary::holding_capacity::MemberRank;
    use sepika_design_jp::secondary::member_rank::worst_rank;
    use sepika_design_jp::secondary::width_thickness::{s_member_rank_by_kihon, SteelMemberUse};

    let mut app = App::default();
    app.load_model(with_explicit_pushover_gravity(crate::sample::portal_frame()));
    app.generate_stories_action();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );

    app.run_seismic(SeismicDir::X);
    app.run_seismic(SeismicDir::Y);
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );

    app.core.analysis_cfg.push_steps = 10;
    app.run_pushover();
    select_holding_points(&mut app);
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );

    app.core.design_rank_auto = true;
    let (result, story_ranks) = app
        .compute_unconfirmed_holding_capacity()
        .expect("shape 付き鋼断面があれば Ok のはず");

    assert!(
        !result.member_ranks.is_empty(),
        "鋼部材の幅厚比からランクが算定されているはず"
    );

    // 柱 H-300x300x10x15（SN400B）: フランジ 10.0 → FB が支配。
    let col_rank = s_member_rank_by_kihon(
        app.core.model.sections[0].shape.as_ref().unwrap(),
        SteelMemberUse::Column,
        "SN400B",
    )
    .unwrap();
    assert_eq!(col_rank, MemberRank::FB);
    // 梁 H-400x200x8x13（SN400B）: フランジ・ウェブとも FA。
    let beam_rank = s_member_rank_by_kihon(
        app.core.model.sections[1].shape.as_ref().unwrap(),
        SteelMemberUse::Beam,
        "SN400B",
    )
    .unwrap();
    assert_eq!(beam_rank, MemberRank::FA);

    for (elem_id, rank) in &result.member_ranks {
        let expected = if elem_id.0 == 2 { beam_rank } else { col_rank };
        assert_eq!(
            *rank, expected,
            "ElemId({}) のランクが手計算値と一致しません",
            elem_id.0
        );
    }
    assert_eq!(story_ranks.len(), 1);
    assert_eq!(story_ranks[0], worst_rank(&[col_rank, beam_rank]).unwrap());
}

#[test]
fn steel_ds_門形架構は柱だけの耐力で判定し保存点の確認を反映する() {
    use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;
    let mut app = App::default();
    app.load_model(with_explicit_pushover_gravity(crate::sample::portal_frame()));
    app.generate_stories_action();
    app.run_seismic(SeismicDir::X);
    app.run_seismic(SeismicDir::Y);
    app.core.analysis_cfg.push_steps = 10;
    app.run_pushover();
    select_holding_points(&mut app);
    app.core.design_rank_auto = true;
    assert_eq!(
        App::holding_rank_member_ids(&app.core.model),
        [ElemId(0), ElemId(1)].into_iter().collect()
    );
    let po = app
        .core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .pushover_x
        .as_mut()
        .unwrap();
    po.ds_evaluation
        .as_mut()
        .unwrap()
        .member_capacities_n
        .retain(|(id, _)| *id != ElemId(2));
    app.set_holding_review_conditions(false, true);
    app.adopt_holding_evaluation(EvaluationPurpose::Ds).unwrap();
    assert!(app.holding_report_rows().group_warnings.iter().any(|d| {
        d.code == "D08015"
            && d.severity == sepika_core::diagnostic::DiagSeverity::Warning
            && d.message.contains("柱梁仕口・継手")
            && d.message.contains("筋かいの端部・接合部")
            && d.message.contains("保有耐力接合の条件を満たすと仮定")
    }));
    app.set_holding_review_conditions(false, false);
    app.adopt_holding_evaluation(EvaluationPurpose::Ds).unwrap();
    let ds = |app: &mut App| {
        app.compute_unconfirmed_holding_capacity()
            .unwrap()
            .0
            .stories[0]
            .ds
    };
    assert_eq!(ds(&mut app), 0.30);
    assert!(app
        .holding_reasons(&[], &[])
        .join("")
        .contains("S非ヒンジ柱"));
    app.edit_steel_ds_checks(|layer, scope, check| {
        assert_eq!(layer, 0);
        assert_eq!(scope.members.len(), 3);
        assert!(!scope.braced);
        check.mechanism_clear = Some(true);
        check.hinges = [
            (ElemId(0), [false, false]),
            (ElemId(1), [false, false]),
            (ElemId(2), [true, true]),
        ]
        .into_iter()
        .collect();
        check.frame_connections = Some(true);
        check.lateral_bracing = Some(true);
        check.basis = "梁両端ヒンジの検証用仮定".into();
        check.bounds.story_min_n = 1_900_000;
        check.bounds.basis = "別途確認した値を保存".into();
    });
    assert_eq!(ds(&mut app), 0.25);
    let csv = crate::summary::build_report_csv(&app);
    assert!(csv.contains("柱梁群候補 A"));
    assert!(csv.contains("梁両端ヒンジの検証用仮定"));
    assert!(csv.contains("γA=1.000000、γC=0.000000"));
    let mut reopened = App::default();
    for name in ["steel-ds.ovika", "steel-ds-resaved.ovika"] {
        let path = test_tmp().join(name);
        app.save_project_to(path.clone());
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
        reopened.open_project_from(path);
        assert!(
            reopened.core.scoped.last_error.is_none(),
            "{:?}",
            reopened.core.scoped.last_error
        );
        assert_eq!(
            reopened
                .selected_holding_ds_adoption()
                .unwrap()
                .steel_checks,
            app.selected_holding_ds_adoption().unwrap().steel_checks
        );
        assert_eq!(ds(&mut reopened), 0.25);
        std::mem::swap(&mut app, &mut reopened);
    }
    let reasons = app.holding_reasons(&[], &[]).join("");
    assert!(!reasons.contains("S非ヒンジ柱"));
    assert!(!reasons.contains("柱脚の有無"));
    assert!(app.holding_report_rows().group_warnings.iter().any(|d| {
        d.code == "D08014"
            && d.severity == sepika_core::diagnostic::DiagSeverity::Warning
            && d.message.contains("柱脚・アンカーボルト")
    }));
    app.edit_steel_ds_checks(|_, _, check| check.frame_connections = Some(false));
    assert_eq!(ds(&mut app), 0.40);
    assert!(app.compute_holding_capacity().is_err());
    app.adopt_holding_evaluation(EvaluationPurpose::Ds).unwrap();
    assert_eq!(ds(&mut app), 0.40);
    let po = app
        .core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .pushover_x
        .as_mut()
        .unwrap();
    po.ds_evaluation = Some(
        po.evaluation_point(EvaluationPurpose::Ds, SeismicDir::X, 1, "別の評価点".into())
            .unwrap(),
    );
    app.adopt_holding_evaluation(EvaluationPurpose::Ds).unwrap();
    assert!(app
        .selected_holding_ds_adoption()
        .unwrap()
        .steel_checks
        .is_empty());
}

#[test]
fn 鋼柱ウェブと鋼梁フランジの境界を準備計算から必要保有水平耐力まで照合する() {
    use sepika_core::section_shape::SectionShape;
    use sepika_design_jp::secondary::holding_capacity::MemberRank::FC;

    let mut model = with_explicit_pushover_gravity(crate::sample::portal_frame());
    model.materials[0].name = "SM490A".into();
    model.materials[0].fy = Some(325.0);
    // 柱ウェブ38.6と梁フランジ9.4は、どちらもFB上限を超える。
    for (sec, (height, width, web_thick, flange_thick)) in model
        .sections
        .iter_mut()
        .zip([(418.0, 200.0, 10.0, 16.0), (600.0, 376.0, 20.0, 20.0)])
    {
        let mut section = SectionShape::SteelH {
            height,
            width,
            web_thick,
            flange_thick,
            root_r: Some(13.0),
        }
        .to_section(
            sec.id,
            format!("H-{height}×{width}×{web_thick}×{flange_thick}"),
        );
        section.material = sec.material;
        section.frame_use = sec.frame_use;
        *sec = section;
    }
    let mut app = App::default();
    app.load_model(model);
    app.generate_stories_action();
    app.run_preparation();
    let rows = &app
        .core
        .scoped
        .preparation
        .as_ref()
        .unwrap()
        .width_thickness;
    assert_eq!(rows.len(), 2);
    assert!(rows
        .iter()
        .all(|r| r.rank == Some(FC) && r.reason.is_none()));
    app.run_seismic(SeismicDir::X);
    app.run_seismic(SeismicDir::Y);
    app.core.analysis_cfg.push_steps = 10;
    app.run_pushover();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    select_holding_points(&mut app);
    app.core.design_rank_auto = true;
    let (result, story_ranks) = app.compute_unconfirmed_holding_capacity().unwrap();
    assert_eq!(story_ranks, [FC]);
    assert_eq!(result.member_ranks.len(), 3);
    assert!(result.member_ranks.iter().all(|(_, rank)| *rank == FC));
    let story = &result.stories[0];
    assert_eq!(story.ds, 0.35);
    assert_eq!(story.fes, 1.0);
    assert!((story.qud - 75_286.16).abs() < 0.01);
    assert!((story.qun - 26_350.16).abs() < 0.01);
}

pub(crate) fn steel_width_record(
    step: u32,
    id: u32,
    at_i: bool,
    ratio: f64,
) -> sepika_solver::nonlinear::pushover::SteelLimitRecord {
    use sepika_solver::nonlinear::pushover::{SteelLimitCheck, SteelLimitKind, SteelLimitRecord};
    SteelLimitRecord {
        step,
        check: SteelLimitCheck {
            member: ElemId(id),
            at_i: Some(at_i),
            interval_mm: None,
            kind: SteelLimitKind::BeamWidthThickness,
            ratio: Some(ratio),
            detail: format!("照査 {step}"),
            stop_at_capacity: false,
            ends: [false; 2],
        },
    }
}

#[test]
fn restored_steel_records_keep_adoption_limits_independent_of_serialized_flags() {
    use sepika_design_jp::steel::limits::SteelLimitCriteria;
    use sepika_solver::nonlinear::pushover::PushoverResult;
    let mut record = steel_width_record(2, 2, true, 1.2);
    assert!(!record.check.prevents_design_adoption());
    record.check.ratio = None;
    assert!(record.check.prevents_design_adoption());
    let mut unavailable = steel_width_record(0, 2, true, 0.9);
    unavailable.check.kind = sepika_solver::nonlinear::pushover::SteelLimitKind::ShearWithBending;
    assert!(unavailable.check.prevents_design_adoption());

    let mut app = App::default();
    let mut model = with_explicit_pushover_gravity(crate::sample::portal_frame());
    model.panel_zone = sepika_core::model::PanelZoneMode::None;
    app.load_model(model);
    app.generate_stories_action();
    app.run_seismic(SeismicDir::X);
    app.core.analysis_cfg.push_steps = 2;
    app.run_pushover();
    let mut run = app.displayed_pushover().unwrap().clone();
    assert!(
        run.steel_limit_checks
            .iter()
            .all(|r| !r.check.prevents_design_adoption()),
        "{:?}",
        run.steel_limit_checks
    );
    run.steel_limit_checks = vec![record, unavailable];
    let text = rmp_serde::to_vec_named(&run).unwrap();
    let restored: PushoverResult = rmp_serde::from_slice(&text).unwrap();
    assert!(
        sepika_design_jp::secondary::holding_capacity::design_unavailable_at(&restored, 0)
            .is_some()
    );
    assert!(restored
        .steel_limit_checks
        .iter()
        .all(|record| record.check.prevents_design_adoption()));
}

#[test]
fn steel_end_section_ranks_count_each_member_once() {
    use sepika_core::section_shape::SectionShape;
    use sepika_design_jp::secondary::holding_capacity::MemberRank::{FA, FB, FC};
    use sepika_design_jp::steel::limits::SteelLimitCriteria;

    let mut model = with_explicit_pushover_gravity(crate::sample::portal_frame());
    // SN400B、柱フランジ 13.0 は FC、梁フランジ 10.0 は FB。
    for (base, width) in [(0, 260.0), (1, 200.0)] {
        let mut section = SectionShape::SteelH {
            root_r: Some(13.0),
            height: 300.0,
            width,
            web_thick: 10.0,
            flange_thick: 10.0,
        }
        .to_section(
            SectionId(model.sections.len() as u32),
            format!("端部 {base}"),
        );
        section.frame_use = model.sections[base].frame_use;
        section.material = model.sections[base].material;
        model.sections.push(section);
    }
    model.set_member_end_sections(ElemId(0), [Some(SectionId(2)); 2]);
    model.set_member_end_sections(ElemId(2), [None, Some(SectionId(3))]);
    let mut app = App::default();
    app.load_model(model.clone());
    app.generate_stories_action();
    app.run_preparation();
    let prep = app.core.scoped.preparation.as_ref().unwrap();
    assert_eq!(prep.width_thickness.len(), 4);
    for (sid, n, rank) in [(0, 2, FB), (1, 1, FA), (2, 1, FC), (3, 1, FB)] {
        let row = prep
            .width_thickness
            .iter()
            .find(|r| r.section == SectionId(sid))
            .unwrap();
        assert_eq!((row.n_elements, row.rank), (n, Some(rank)));
        assert_eq!(prep.sections[sid as usize].n_elements, n);
    }
    app.run_seismic(SeismicDir::X);
    app.core.analysis_cfg.push_steps = 10;
    app.run_pushover();
    let run = app
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .pushover_x
        .as_ref()
        .unwrap();
    assert!(run
        .steel_limit_checks
        .iter()
        .any(|record| record.check.member == ElemId(2)
            && record.check.detail.contains("変断面")
            && record.check.prevents_design_adoption()));
    let records = &mut app
        .core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .pushover_x
        .as_mut()
        .unwrap()
        .steel_limit_checks;
    records.clear();
    app.validate_restored_results();
    let restored = app
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .pushover_x
        .as_ref()
        .unwrap();
    assert!(restored.steel_limit_checks.is_empty());
    // 梁は変断面のままでは均等配置式で設計に採用できない。柱端は変断面のまま残す。
    let mut uniform = model;
    uniform.elements[2].section = Some(SectionId(3));
    uniform.set_member_end_sections(ElemId(2), [None, None]);
    app.load_model(uniform);
    app.generate_stories_action();
    app.run_preparation();
    app.run_seismic(SeismicDir::X);
    app.run_seismic(SeismicDir::Y);
    app.core.analysis_cfg.push_steps = 10;
    app.run_pushover();
    let run = app
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .pushover_x
        .as_ref()
        .unwrap();
    let warnings = crate::summary::width_thickness_warnings(run);
    assert!(
        warnings
            .iter()
            .any(|row| row.contains("部材ID 2 ") && row.contains("1.0761")),
        "{warnings:?}"
    );
    assert!(crate::summary::steel_member_limit_rows(run, None)
        .iter()
        .any(|(label, detail)| label.starts_with("部材ID 2 ")
            && detail.contains("局部座屈による急激な耐力低下")));
    select_holding_points(&mut app);
    app.core.design_rank_auto = true;
    let (result, story_ranks) = app.compute_unconfirmed_holding_capacity().unwrap();
    assert_eq!(result.member_ranks.len(), 3);
    for pair in [(ElemId(0), FC), (ElemId(1), FB), (ElemId(2), FB)] {
        assert!(
            result.member_ranks.contains(&pair),
            "{:?}",
            result.member_ranks
        );
    }
    assert_eq!(story_ranks, [FC]);
}

#[test]
fn test_holding_capacity_rank_auto_rejects_missing_rank() {
    use sepika_design_jp::secondary::holding_capacity::MemberRank;

    let mut app = App::default();
    let mut model = with_explicit_pushover_gravity(crate::sample::portal_frame());
    model.panel_zone = sepika_core::model::PanelZoneMode::None;
    app.load_model(model);
    app.generate_stories_action();
    app.run_seismic(SeismicDir::X);
    app.run_seismic(SeismicDir::Y);
    app.core.analysis_cfg.push_steps = 10;
    app.run_pushover();
    select_holding_points(&mut app);
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );

    for sec in &mut app.core.model.sections {
        sec.thickness = sec.shape.as_ref().and_then(|shape| match shape {
            sepika_core::section_shape::SectionShape::SteelH {
                web_thick,
                flange_thick,
                ..
            } => Some(web_thick.max(*flange_thick)),
            _ => None,
        });
        sec.shape = None;
        sec.property_basis.area = sepika_core::model::PropertyBasis::Supplied;
        sec.property_basis.j = sepika_core::model::PropertyBasis::Supplied;
    }
    app.run_seismic(SeismicDir::X);
    app.run_seismic(SeismicDir::Y);
    app.run_pushover();
    select_holding_points(&mut app);
    app.core.design_rank_auto = true;
    app.core.design_rank = MemberRank::FB;
    let reason = app.compute_holding_capacity().err().unwrap();
    assert!(reason.contains("確定評価データが不足"), "{reason}");

    app.core.design_rank_auto = false;
    let _ = app
        .compute_unconfirmed_holding_capacity()
        .expect("Ok のはず");
    assert!(app.core.scoped.holding_capacity_source.is_some());
}

#[test]
fn test_holding_capacity_rank_auto_rc_rect_from_shape() {
    use sepika_core::dof::Dof6Mask;
    use sepika_core::ids::MaterialId;
    use sepika_core::model::{
        Constraint, ElementData, ElementKind, EndCondition, ForceRegime, LoadCase, LocalAxis,
        Material, MemberLoad, MemberLoadKind, Model, NodalLoad, Node,
    };
    use sepika_core::section_shape::{
        RcBeamRebar, RcRectColumnRebar, RectColumnHoop, SectionShape,
    };
    use sepika_design_jp::secondary::ds_group::rc_beam_type;
    use sepika_design_jp::secondary::holding_capacity::MemberRank;

    let rebar = RcRectColumnRebar {
        main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
        x: vec![3],
        y: vec![2],
        cover: 40.0,
        hoop: RectColumnHoop {
            dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
            pitch: 150.0,
            legs_x: 2,
            legs_y: 2,
        },
    };
    let rc_shape = SectionShape::RcColumnRect {
        b: 400.0,
        d: 600.0,
        rebar,
    };
    let beam_shape = SectionShape::RcBeamRect {
        b: 400.0,
        d: 600.0,
        rebar: RcBeamRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
            top: vec![3],
            bottom: vec![3],
            cover: 40.0,
            stirrup: sepika_core::section_shape::BeamStirrup {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 150.0,
                legs: 2,
            },
        },
    };

    let mut model = Model {
        stories: explicit_story_inputs(&[0.0, 3000.0]),
        constraints: vec![Constraint::rigid_diaphragm(
            StoryId(1),
            NodeId(4),
            vec![NodeId(2), NodeId(3)],
        )],
        nodes: vec![
            Node {
                id: NodeId(0),
                coord: [0.0, 0.0, 0.0],
                restraint: Dof6Mask::FIXED,
                mass: None,
                story: None,
                support_spring: None,
            },
            Node {
                id: NodeId(1),
                coord: [4000.0, 0.0, 0.0],
                restraint: Dof6Mask::FIXED,
                mass: None,
                story: None,
                support_spring: None,
            },
            Node {
                id: NodeId(2),
                coord: [0.0, 0.0, 3000.0],
                restraint: Dof6Mask::FREE,
                mass: None,
                story: None,
                support_spring: None,
            },
            Node {
                id: NodeId(3),
                coord: [4000.0, 0.0, 3000.0],
                restraint: Dof6Mask::FREE,
                mass: None,
                story: None,
                support_spring: None,
            },
            Node {
                id: NodeId(4),
                coord: [2000.0, 0.0, 3000.0],
                restraint: Dof6Mask(0b011100),
                mass: None,
                story: Some(StoryId(1)),
                support_spring: None,
            },
        ],
        sections: vec![
            sepika_core::model::Section {
                frame_use: Some(sepika_core::model::FrameSectionUse::Column),
                material: Some(MaterialId(0)),
                rebar_material: Some(MaterialId(1)),
                shear_rebar_material: Some(MaterialId(1)),
                ..rc_shape.to_section(SectionId(0), "RC-400x600".into())
            },
            sepika_core::model::Section {
                frame_use: Some(sepika_core::model::FrameSectionUse::Girder),
                material: Some(MaterialId(0)),
                rebar_material: Some(MaterialId(1)),
                shear_rebar_material: Some(MaterialId(1)),
                ..beam_shape.to_section(SectionId(1), "RC-400x600梁".into())
            },
        ],
        materials: vec![
            Material {
                approved_rebar: Default::default(),
                strength_factor: None,
                concrete_class: Default::default(),
                id: MaterialId(0),
                name: "FC24".into(),
                category: MaterialCategory::Concrete,
                young: 23000.0,
                poisson: 0.2,
                density: 2.4e-9,
                shear: None,
                fc: Some(24.0),
                fy: None,
            },
            Material {
                approved_rebar: Default::default(),
                strength_factor: None,
                concrete_class: Default::default(),
                id: MaterialId(1),
                name: "SD345".into(),
                category: MaterialCategory::Rebar,
                young: 205000.0,
                poisson: 0.3,
                density: 7.85e-9,
                shear: None,
                fc: None,
                fy: Some(345.0),
            },
        ],
        ..Default::default()
    };
    let members = [
        (0u32, 0u32, 2u32, [1.0, 0.0, 0.0], 0u32),
        (1, 1, 3, [1.0, 0.0, 0.0], 0),
        (2, 2, 3, [0.0, 0.0, 1.0], 1),
    ];
    for (id, i, j, ref_vector, sec) in members {
        model.elements.push(ElementData {
            id: ElemId(id),
            kind: ElementKind::Beam,
            nodes: [NodeId(i), NodeId(j)].into_iter().collect(),
            section: Some(SectionId(sec)),
            local_axis: LocalAxis { ref_vector },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        });
    }
    model.load_cases.push(LoadCase {
        origin: Default::default(),
        kind: Default::default(),
        id: LoadCaseId(0),
        name: "長期".into(),
        nodal: Vec::new(),
        member: vec![MemberLoad::manual(
            ElemId(2),
            [0.0, 0.0, -1.0],
            MemberLoadKind::Distributed {
                a: 0.0,
                b: 4000.0,
                w1: 10.0,
                w2: 10.0,
            },
        )],
    });
    model.load_cases.push(LoadCase {
        origin: Default::default(),
        kind: Default::default(),
        id: LoadCaseId(1),
        name: "地震X".into(),
        nodal: vec![
            NodalLoad::manual(NodeId(2), [20000.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
            NodalLoad::manual(NodeId(3), [20000.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
        ],
        member: Vec::new(),
    });

    model.elements[ElemId(2).index()].force_regime = ForceRegime::ConcentratedSpring;
    model.set_member_hysteresis(ElemId(2), sepika_core::model::HysteresisModel::Standard);

    let mut app = App::default();
    app.load_model(with_explicit_pushover_gravity(model));
    app.generate_stories_action();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );

    app.run_seismic(SeismicDir::X);
    app.run_seismic(SeismicDir::Y);
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );

    // 既定の押込み量では機構形成後に特異となり得るため、ランクの接続検証には微小変位を使う。
    app.core.analysis_cfg.push_steps = 3;
    app.core.analysis_cfg.push_use_max_disp = true;
    app.core.analysis_cfg.push_max_disp = 0.1;
    app.core.analysis_cfg.push_use_drift_angle = false;
    app.run_pushover();
    select_holding_points(&mut app);
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );

    app.core.design_rank_auto = true;
    app.confirm_test_rc_bonds();
    let (result, _story_ranks) = app
        .compute_unconfirmed_holding_capacity()
        .expect("RC矩形断面・Fc・付着確認済み");

    assert!(
        !result.member_ranks.is_empty(),
        "RC矩形部材の種別表から候補が算定されているはず"
    );

    let mat = &app.core.model.materials[0];
    let fc = mat.fc.expect("fc 設定済み");
    let run = app
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .pushover_x
        .as_ref()
        .unwrap();
    let point = run.ds_evaluation.as_ref().unwrap();
    let accepted = sepika_design_jp::secondary::holding_capacity::confirmed_response(
        run,
        point,
        point.purpose,
    )
    .unwrap();
    let gross = 400.0 * 600.0;

    let response = accepted
        .members
        .iter()
        .find(|response| response.elem == ElemId(2))
        .unwrap();
    let tau_over_fc = (response.shear_strong / gross) / fc;
    let beam_rank = rc_beam_type(tau_over_fc, false);
    assert_eq!(beam_rank, MemberRank::FA);

    assert!(result.member_ranks.contains(&(ElemId(2), beam_rank)));
    for member_id in [ElemId(0), ElemId(1)] {
        let response = accepted
            .members
            .iter()
            .find(|response| response.elem == member_id)
            .unwrap();
        let actions = response.rc_column_actions.unwrap();
        let clear_height_mm = actions.face_positions_mm[1] - actions.face_positions_mm[0];
        let compression_ratio = response.rc_column_table_compression_n.unwrap() / (gross * fc);
        let main_area_mm2 = std::f64::consts::PI * 11.0_f64.powi(2);
        for (axis, [width_mm, depth_mm, tension_bars]) in [[400.0, 600.0, 3.0], [600.0, 400.0, 2.0]]
            .into_iter()
            .enumerate()
        {
            let lever_arm_mm = (depth_mm - 40.0 - 10.0 - 11.0) * (7.0 / 8.0);
            let tension_ratio_percent = 100.0 * tension_bars * main_area_mm2 / gross;
            let shear_ratio = response.rc_column_table_shear_n.unwrap()[axis]
                .unwrap()
                .abs()
                / (width_mm * lever_arm_mm * fc);
            assert!(clear_height_mm / depth_mm >= 2.5);
            assert!(compression_ratio <= 0.35);
            assert!(tension_ratio_percent <= 0.8);
            assert!(shear_ratio <= 0.10);
        }
        assert!(
            app.core
                .scoped
                .ds_column_details
                .iter()
                .any(|line| line.contains(&format!("柱 ID {}", member_id.0))
                    && line.contains("破壊形式反映前の表候補 FA")),
            "{:?}",
            app.core.scoped.ds_column_details
        );
        assert!(result.member_ranks.contains(&(member_id, MemberRank::FD)));
    }
    assert!(app.compute_holding_capacity().is_err());
    let Some(SectionShape::RcColumnRect { rebar, .. }) = &mut app.core.model.sections[0].shape
    else {
        panic!("RC柱断面");
    };
    rebar.hoop.pitch += 50.0;
    assert!(app.compute_holding_capacity().is_err());
    app.run_seismic(SeismicDir::X);
    app.run_seismic(SeismicDir::Y);
    assert!(app.compute_holding_capacity().is_err());
    app.run_pushover();
    select_holding_points(&mut app);
    assert!(app
        .compute_unconfirmed_holding_capacity()
        .err()
        .unwrap()
        .contains("再確認"));
    app.confirm_test_rc_bonds();
    assert!(app.compute_unconfirmed_holding_capacity().is_ok());
}

#[test]
fn ダンパー総重量はgui共通同期経路の再実行でも増殖しない() {
    use sepika_core::model::{DamperSpec, ElementKind, LoadCaseKind, LoadCfg, MassMethod};
    for kind in [ElementKind::Damper, ElementKind::Beam, ElementKind::Brace] {
        for method in [MassMethod::CorrectedLumped, MassMethod::LumpedOnly] {
            let mut app = App::default();
            app.core.model = make_square_slab_test_model();
            app.core.model.slabs.clear();
            app.core.model.floor_regions.clear();
            app.core.model.floor_assignment_regions.regions.clear();
            app.core.model.constraints.clear();
            app.core.model.elements.truncate(1);
            app.core.model.elements[0].kind = kind;
            app.core.model.nodes[2].coord[2] = -3000.0;
            app.core.model.stories = explicit_story_inputs(&[-3000.0, 0.0]);
            app.core.model.load_cfg = Some(LoadCfg {
                dampers: vec![DamperSpec {
                    elem: ElemId(0),
                    total_weight: 19613.3,
                }],
                extra_line_weight: vec![(ElemId(0), 999.0)],
                ..Default::default()
            });
            app.core.model.mass_method = method;
            assign_zero_density_test_frame_sections(&mut app.core.model);
            app.sync_gravity_load_cases_action();
            let dl = app
                .core
                .model
                .load_cases
                .iter()
                .find(|lc| lc.kind == LoadCaseKind::Dead)
                .unwrap();
            assert_eq!(dl.nodal.iter().map(|n| -n.values[2]).sum::<f64>(), 19613.3);
            assert!(dl.member.is_empty());
            let cases = app.core.model.load_cases.clone();
            app.sync_gravity_load_cases_action();
            assert_eq!(app.core.model.load_cases, cases);
            app.generate_stories_action();
            let stories = app.core.model.stories.clone();
            let nodes = app.core.model.nodes.clone();
            let cases = app.core.model.load_cases.clone();
            assert_eq!(stories[1].seismic_weight, Some(19613.3));
            let mass: f64 = nodes.iter().filter_map(|n| n.mass).map(|m| m[0]).sum();
            assert!((mass - 2.0).abs() < 1e-10);
            app.generate_stories_action();
            assert_eq!(app.core.model.stories, stories);
            assert_eq!(app.core.model.nodes, nodes);
            assert_eq!(app.core.model.load_cases, cases);
        }
    }
}

#[test]
fn ゼロ重量指定追加で重量が同じでも階生成記録を更新する() {
    use sepika_core::model::{DamperSpec, LoadCfg};
    let mut app = App::default();
    app.core.model = make_square_slab_test_model();
    app.core.model.slabs.clear();
    app.core.model.floor_regions.clear();
    app.core.model.floor_assignment_regions.regions.clear();
    app.core.model.constraints.clear();
    app.core.model.elements.truncate(1);
    app.core.model.nodes[2].coord[2] = -3000.0;
    app.core.model.stories = explicit_story_inputs(&[-3000.0, 0.0]);
    set_floor_test_self_weight_geometry(&mut app.core.model);
    app.generate_stories_action();
    assert!(app
        .core
        .model
        .damper_mass_generation
        .as_ref()
        .unwrap()
        .inputs
        .is_empty());
    app.core.model.load_cfg = Some(LoadCfg {
        dampers: vec![DamperSpec {
            elem: ElemId(0),
            total_weight: 0.0,
        }],
        ..Default::default()
    });
    assert!(app.core.model.validate_damper_mass_placement().is_err());
    app.generate_stories_action();
    assert!(app.core.model.validate_damper_mass_placement().is_ok());
    assert_eq!(
        app.core
            .model
            .damper_mass_generation
            .as_ref()
            .unwrap()
            .inputs
            .len(),
        1
    );
    let record = app.core.model.damper_mass_generation.clone();
    app.generate_stories_action();
    assert_eq!(app.core.model.damper_mass_generation, record);
}

#[test]
fn test_sync_gravity_load_cases_action_square_slab_triangle_distribution() {
    use sepika_core::model::{LoadCaseKind, MemberLoadKind};

    let mut model = make_square_slab_test_model();
    set_floor_test_self_weight_geometry(&mut model);
    assign_massless_slab_sections(&mut model);
    model
        .validate()
        .expect("テストモデルは validate を通るはず");
    let mut app = App {
        core: AppCore {
            model,
            ..Default::default()
        },
        ..App::default()
    };

    app.sync_gravity_load_cases_action();

    let case = app
        .core
        .model
        .load_cases
        .iter()
        .find(|lc| lc.name == DL_CASE_NAME)
        .expect("DLケースが作られるはず");
    assert_eq!(case.kind, LoadCaseKind::Dead);
    assert_eq!(case.member.len(), 8, "4辺 × 2区間（三角形分布）= 8件");
    assert!(case.nodal.is_empty(), "小梁がないので節点荷重は空のはず");

    for elem_id in 0..4u32 {
        let n_segs = case
            .member
            .iter()
            .filter(|m| m.elem == ElemId(elem_id))
            .count();
        assert_eq!(n_segs, 2, "梁#{elem_id} には三角形分布の2区間が入るはず");
        for m in case.member.iter().filter(|m| m.elem == ElemId(elem_id)) {
            assert_eq!(m.dir, [0.0, 0.0, -1.0], "作用方向は鉛直下向き固定のはず");
        }
    }

    let total: f64 = case
        .member
        .iter()
        .map(|m| match m.kind {
            MemberLoadKind::Distributed { a, b, w1, w2 } => (w1 + w2) / 2.0 * (b - a),
            MemberLoadKind::Point { p, .. } => p,
        })
        .sum();
    let expected = 0.005 * 4000.0 * 4000.0;
    assert!(
        (total - expected).abs() < 1e-6,
        "total={total} expected={expected}"
    );

    app.sync_gravity_load_cases_action();
    let cases: Vec<_> = app
        .core
        .model
        .load_cases
        .iter()
        .filter(|lc| lc.name == DL_CASE_NAME)
        .collect();
    assert_eq!(cases.len(), 1, "再同期でケースが重複してはいけない");
    assert_eq!(cases[0].member.len(), 8, "再同期で荷重が重複してはいけない");

    app.core.scoped.undo.undo(&mut app.core.model);
    assert!(
        !app.core
            .model
            .load_cases
            .iter()
            .any(|lc| lc.name == DL_CASE_NAME),
        "undo で「DL」ケースが消えるはず"
    );
}

#[test]
fn test_sync_gravity_load_cases_action_separates_dead_and_live() {
    use sepika_core::model::{LoadCaseKind, MemberLoadKind, SlabUsage};

    let mut model = make_square_slab_test_model();
    set_floor_test_self_weight_geometry(&mut model);
    assign_massless_slab_sections(&mut model);
    model.slabs[0].plate.usage = Some(SlabUsage::Office);
    model
        .validate()
        .expect("テストモデルは validate を通るはず");
    let mut app = App {
        core: AppCore {
            model,
            ..Default::default()
        },
        ..App::default()
    };

    app.sync_gravity_load_cases_action();

    fn sum_vertical(model: &sepika_core::model::Model, name: &str) -> f64 {
        model
            .load_cases
            .iter()
            .find(|lc| lc.name == name)
            .map(|c| {
                c.member
                    .iter()
                    .map(|m| match m.kind {
                        MemberLoadKind::Distributed { a, b, w1, w2 } => (w1 + w2) / 2.0 * (b - a),
                        MemberLoadKind::Point { p, .. } => p,
                    })
                    .sum()
            })
            .unwrap_or(0.0)
    }

    let dl = app
        .core
        .model
        .load_cases
        .iter()
        .find(|lc| lc.name == DL_CASE_NAME)
        .expect("DLケースが作られるはず");
    assert_eq!(dl.kind, LoadCaseKind::Dead);
    let area = 4000.0 * 4000.0;
    assert!((sum_vertical(&app.core.model, DL_CASE_NAME) - 0.005 * area).abs() < 1e-6);

    let ll = app
        .core
        .model
        .load_cases
        .iter()
        .find(|lc| lc.name == LL_FRAME_CASE_NAME)
        .expect("LL(架構用)ケースが作られるはず");
    assert_eq!(ll.kind, LoadCaseKind::Live);
    assert!((sum_vertical(&app.core.model, LL_FRAME_CASE_NAME) - 1.8e-3 * area).abs() < 1e-6);

    app.core.model.slabs[0].plate.usage = None;
    app.sync_gravity_load_cases_action();
    assert!(
        (sum_vertical(&app.core.model, LL_FRAME_CASE_NAME)).abs() < 1e-12,
        "用途を外したら積載寄与は 0 になるはず"
    );
}

#[test]
fn test_floor_design_checks_slab() {
    use sepika_core::ids::SectionId;
    use sepika_core::model::SlabUsage;

    let mut model = make_square_slab_test_model();
    model.slabs[0].plate.usage = Some(SlabUsage::Office);
    let slab_sec_id = SectionId(model.sections.len() as u32);
    model.sections.push(sepika_core::model::Section {
        frame_use: Some(sepika_core::model::FrameSectionUse::Slab),
        ..sepika_core::section_shape::SectionShape::RcSlab { thickness: 150.0 }
            .to_section(slab_sec_id, "S15".into())
    });
    model.slabs[0].plate.section = Some(slab_sec_id);
    model.validate().expect("validate");
    let app = App {
        core: AppCore {
            model,
            ..Default::default()
        },
        ..App::default()
    };

    let (_, slabs, _) = sepika_design_jp::floor::floor_design_checks(&app.core.model).unwrap();
    assert_eq!(slabs.len(), 1, "矩形スラブが1件設計される");
    let (_sid, sr) = &slabs[0];
    assert!((sr.span - 4000.0).abs() < 1e-6, "短辺スパン");
    assert!(sr.moment > 0.0 && sr.as_req_per_m > 0.0);
    assert!((sr.effective_depth - 120.0).abs() < 1e-6, "d=t-かぶり");
}

#[test]
fn slab_only_design_does_not_require_unused_primary_local_axis() {
    let mut model = make_square_slab_test_model();
    set_floor_test_self_weight_geometry(&mut model);
    let concrete = sepika_core::ids::MaterialId(model.materials.len() as u32);
    model.materials.push(sepika_core::model::Material {
        id: concrete,
        name: "床板検定用コンクリート".into(),
        category: sepika_core::model::MaterialCategory::Concrete,
        young: 22000.0,
        poisson: 0.2,
        density: 2.4e-9,
        shear: None,
        fc: Some(24.0),
        fy: None,
        concrete_class: Default::default(),
        approved_rebar: Default::default(),
        strength_factor: None,
    });
    let slab_section = sepika_core::ids::SectionId(model.sections.len() as u32);
    let mut slab_shape = sepika_core::section_shape::SectionShape::RcSlab { thickness: 150.0 }
        .to_section(slab_section, "S15".into());
    slab_shape.frame_use = Some(sepika_core::model::FrameSectionUse::Slab);
    slab_shape.material = Some(concrete);
    model.sections.push(slab_shape);
    model.slabs[0].plate.section = Some(slab_section);
    let mut app = App {
        core: AppCore {
            model,
            ..Default::default()
        },
        ..App::default()
    };
    app.run_design_check();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let original = app.current_design_results().unwrap();
    assert_eq!(original.slab_checks.len(), 1);
    let initial_moment = original.slab_checks[0].1.moment;

    app.core.model.elements[0].local_axis.ref_vector = [f64::NAN, 0.0, 0.0];
    app.core.model.slabs[0].plate.loads[0].value *= 2.0;
    app.run_design_check();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let direct = app.current_design_results().unwrap();
    assert!(direct.beam_checks.is_empty());
    assert_eq!(direct.slab_checks.len(), 1);
    assert!(direct.slab_checks[0].1.moment > initial_moment);
}

#[test]
fn issue561_floor_design_checks_skip_skew_and_preserve_rotated_rectangle() {
    let mut model = make_square_slab_test_model();
    let section_id = sepika_core::ids::SectionId(model.sections.len() as u32);
    model.sections.push(sepika_core::model::Section {
        frame_use: Some(sepika_core::model::FrameSectionUse::Slab),
        ..sepika_core::section_shape::SectionShape::RcSlab { thickness: 150. }
            .to_section(section_id, "S15".into())
    });
    model.slabs[0].plate.section = Some(section_id);
    let mut app = App {
        core: AppCore {
            model,
            ..Default::default()
        },
        ..App::default()
    };
    let boundary = app.core.model.slabs[0]
        .boundary_nodes(&app.core.model)
        .unwrap();
    for (polygon, points) in [
        (true, [[0., 0.], [1000., 0.], [1500., 1000.], [500., 1000.]]),
        (false, [[0., 0.], [4000., 0.], [4000., 3000.], [0., 3000.]]),
    ] {
        for angle in [0_f64, std::f64::consts::PI / 6.] {
            for (id, [x, y]) in boundary.iter().zip(points) {
                app.core.model.nodes[id.index()].coord = [
                    angle.cos() * x - angle.sin() * y,
                    angle.sin() * x + angle.cos() * y,
                    0.,
                ];
            }
            let (_, checks, _) =
                sepika_design_jp::floor::floor_design_checks(&app.core.model).unwrap();
            if polygon {
                assert!(checks.is_empty());
            } else {
                assert_eq!(checks.len(), 1);
                assert_eq!(checks[0].0, app.core.model.slabs[0].id);
                assert!((checks[0].1.span - 3000.).abs() < 1e-9);
                assert!(checks[0].1.moment > 0.);
            }
        }
    }
}

#[test]
fn test_floor_design_reports_complete_overlap_instead_of_silent_aggregation() {
    use sepika_core::ids::SectionId;
    use sepika_core::model::{
        ElementData, ElementKind, EndCondition, ForceRegime, LocalAxis, SecondaryMember,
        SecondaryMemberKind, Section,
    };

    let mut model = make_square_slab_test_model();
    model.sections.push(Section {
        frame_use: Some(sepika_core::model::FrameSectionUse::Beam),
        id: SectionId(0),
        name: "H".into(),
        area: 1.0,
        iy: 1.0e8,
        iz: 1.0,
        j: 1.0,
        depth: 400.0,
        width: 1.0,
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
    let mut girder = model.sections[0].clone();
    girder.id = SectionId(1);
    girder.name = "G".into();
    girder.frame_use = Some(sepika_core::model::FrameSectionUse::Girder);
    model.sections.push(girder);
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
    model.floor_regions[0]
        .secondary_beams
        .push(SecondaryMember {
            display_local_axis: None,
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            gravity_end_shares: None,
            post_distances: None,
            lateral_bracing_exclusions: None,
            id: sepika_core::ids::SecondaryMemberId(0),
            kind: SecondaryMemberKind::Beam,
            ends: sepika_core::model::SecondaryMemberEnds::Detached([
                [2000.0, 0.0, 0.0],
                [2000.0, 4000.0, 0.0],
            ]),
            section: Some(SectionId(0)),
            name: "SB1".to_string(),
        });
    let next = model.elements.len() as u32;
    model.elements.push(ElementData {
        id: ElemId(next),
        kind: ElementKind::Beam,
        nodes: [NodeId(4), NodeId(5)].into_iter().collect(),
        section: Some(SectionId(1)),
        local_axis: LocalAxis {
            ref_vector: [0.0, 0.0, 1.0],
        },
        end_cond: [EndCondition::Pinned, EndCondition::Pinned],
        force_regime: ForceRegime::default(),
        rigid_zone: Default::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    });
    set_floor_test_self_weight_geometry(&mut model);
    let material = model.sections[0].material.unwrap();
    model.materials[material.index()].density = 7.85e-9;
    model.validate().expect("validate");
    let mut app = App {
        core: AppCore {
            model,
            ..Default::default()
        },
        ..App::default()
    };

    let (beams, slabs, reasons) =
        sepika_design_jp::floor::floor_design_checks(&app.core.model).unwrap();
    assert!(reasons.iter().any(|reason| reason.contains("重複")));
    assert_eq!(beams.len(), 1);
    assert!(beams.iter().all(|(_, _, result)| result.unchecked));

    app.core.model.floor_regions[0].secondary_beams[0].section = None;
    let (beams, after_release, reasons) =
        sepika_design_jp::floor::floor_design_checks(&app.core.model).unwrap();
    assert!(reasons.is_empty(), "{reasons:?}");
    assert!(beams[0].2.unchecked);
    assert_eq!(after_release[0].1.moment, slabs[0].1.moment);
}

#[test]
fn released_primary_use_stays_unset_after_project_reload() {
    use sepika_core::model::FrameSectionUse;
    let mut app = App::default();
    assert!(app.load_model(crate::sample::portal_frame()));
    let manual = app.core.model.load_cases[0].member.clone();
    assert!(!manual.is_empty());
    let elem = app
        .core
        .model
        .elements
        .iter()
        .find(|e| {
            app.core
                .model
                .element_section(e)
                .is_some_and(|s| s.frame_use == Some(FrameSectionUse::Girder))
        })
        .unwrap()
        .id;
    let column = app
        .core
        .model
        .sections
        .iter()
        .find(|s| s.frame_use == Some(FrameSectionUse::Column))
        .unwrap()
        .id;
    assert!(app.core.scoped.undo.run(
        &mut app.core.model,
        Box::new(sepika_edit::SetElementSection {
            elem,
            section: None,
        })
    ));
    let path = std::env::temp_dir().join(format!(
        "sepika-released-member-{}.ovika",
        std::process::id()
    ));
    app.save_project_to(path.clone());
    assert!(app.core.scoped.last_error.is_none());
    let mut reopened = App::default();
    reopened.open_project_from(path.clone());
    std::fs::remove_file(path).unwrap();
    assert!(reopened.core.scoped.last_error.is_none());
    assert_eq!(reopened.core.model.load_cases[0].member, manual);
    assert_eq!(reopened.core.model.element(elem).unwrap().section, None);
    assert!(reopened.core.scoped.undo.run(
        &mut reopened.core.model,
        Box::new(sepika_edit::SetElementSection {
            elem,
            section: Some(column),
        })
    ));
    assert_eq!(
        reopened.core.model.element(elem).unwrap().section,
        Some(column)
    );
}

#[test]
fn opening_a_project_with_mismatched_use_preserves_installed_model_and_history() {
    use sepika_core::model::FrameSectionUse;
    let mut app = App::default();
    assert!(app.load_model(crate::sample::portal_frame()));
    assert!(app.core.scoped.undo.run(
        &mut app.core.model,
        Box::new(sepika_edit::AddNode {
            coord: [123.0, 456.0, 789.0],
            restraint: Default::default(),
        }),
    ));
    let revision = app.core.scoped.undo.revision();
    let before = app.core.model.clone();
    let mut invalid = before.clone();
    invalid.sections[0].frame_use = Some(FrameSectionUse::Brace);
    let path = std::env::temp_dir().join(format!(
        "sepika-mismatched-use-{}.ovika",
        std::process::id()
    ));
    super::ovika_test_helpers::write_invalid_container(&path, &invalid);
    app.open_project_from(path.clone());
    std::fs::remove_file(path).unwrap();
    assert!(app
        .core
        .scoped
        .last_error
        .as_deref()
        .unwrap()
        .contains("用途"));
    assert!(before.eq_ignoring_dofmap(&app.core.model));
    assert_eq!(app.core.scoped.undo.revision(), revision);
    assert!(app.core.scoped.undo.can_undo());
}

#[test]
fn 丸め差を含む支持参照でも直接小梁検定は直交断面と同じ需要になる() {
    let mut model = super::result_contract_tests::direct_secondary_beam_app()
        .core
        .model;
    let ex = [0.25, 2.25];
    let ey = [-9.0 / 82.0_f64.sqrt(), 1.0 / 82.0_f64.sqrt()];
    for node in &mut model.nodes {
        let [x, y, z] = node.coord;
        node.coord = [x * ex[0] + y * ey[0], x * ex[1] + y * ey[1], z];
    }
    for element in &mut model.elements {
        element.local_axis.ref_vector = [0.0, 0.0, 1.0];
    }
    let run = |model: sepika_core::model::Model| {
        let mut app = App {
            core: AppCore {
                model,
                ..Default::default()
            },
            ..App::default()
        };
        app.run_design_check();
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
        let result = app.current_design_results().unwrap();
        assert_eq!((result.beam_checks.len(), result.slab_checks.len()), (1, 2));
        let beam = &result.beam_checks[0].2;
        assert!(beam.bending_ratio > 0.0);
        assert!(beam.m_max > 0.0 && beam.q_max > 0.0);
        beam.clone()
    };
    let expected = run(model.clone());
    for support in &mut model.elements {
        support.local_axis.ref_vector = [11043152.607484655, 99388373.4673619, 1e-5];
    }
    let actual = run(model.clone());
    assert_eq!(actual, expected);
    let mut app = App {
        core: AppCore {
            model,
            ..Default::default()
        },
        ..App::default()
    };
    app.run_design_check();
    assert!(app.core.scoped.last_error.is_none());
    let (mut loaded, path) =
        super::result_contract_tests::restore(&app, None, Some(25), "772-direct25");
    assert!(loaded.current_design_results().is_none());
    assert!(loaded
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .beam_checks
        .is_empty());
    loaded.run_design_check();
    assert!(loaded.core.scoped.last_error.is_none());
    assert_eq!(
        loaded.current_design_results().unwrap().beam_checks.len(),
        1
    );
    assert_eq!(
        loaded
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .design_contract_version,
        Some(sepika_core::result_contract::DESIGN_CONTRACT_VERSION)
    );
    std::fs::remove_file(path).unwrap();
}

#[test]
fn test_floor_design_checks_secondary_member_beam_high_density_steel() {
    use sepika_core::ids::SectionId;

    let model = make_floor_secondary_beam_test_model();
    let mut app = App {
        core: AppCore {
            model,
            ..Default::default()
        },
        ..App::default()
    };

    let (beams, _, _) = sepika_design_jp::floor::floor_design_checks(&app.core.model).unwrap();
    assert_eq!(beams.len(), 1, "二次部材小梁が1件設計される");
    let (_sid, target, jr) = &beams[0];
    assert!(matches!(
        target,
        sepika_design_jp::floor::BeamCheckTarget::SecondaryBeam {
            member: sepika_core::ids::SecondaryMemberId(0)
        }
    ));
    assert!(
        (jr.w - 11.85).abs() < 0.2,
        "Office 面荷重の分配等価 w: w={}",
        jr.w
    );
    assert!(jr.m_max > 0.0);

    for (name, thickness_mm, fy, expected_f) in [
        ("SS400", 40.0, Some(235.0), Some(235.0)),
        ("SS400", 40.001, Some(235.0), Some(215.0)),
        ("SS400", 50.0, Some(235.0), Some(215.0)),
        ("SS400", 50.0, None, Some(215.0)),
        ("直接入力鋼材", 50.0, Some(310.0), None),
    ] {
        let mut check_app = App::default();
        check_app.core.model = app.core.model.clone();
        let section_id = SectionId(check_app.core.model.sections.len() as u32);
        let mut secondary_section = check_app.core.model.sections[0].clone();
        secondary_section.id = section_id;
        let material_id = sepika_core::ids::MaterialId(check_app.core.model.materials.len() as u32);
        let mut secondary_material =
            check_app.core.model.materials[secondary_section.material.unwrap().index()].clone();
        secondary_material.id = material_id;
        secondary_section.material = Some(material_id);
        check_app.core.model.materials.push(secondary_material);
        check_app.core.model.sections.push(secondary_section);
        check_app.core.model.floor_regions[0].secondary_beams[0].section = Some(section_id);
        let slab_section_id = SectionId(check_app.core.model.sections.len() as u32);
        let mut slab_section =
            sepika_core::section_shape::SectionShape::RcSlab { thickness: 100.0 }
                .to_section(slab_section_id, "床検定用スラブ".into());
        slab_section.frame_use = Some(sepika_core::model::FrameSectionUse::Slab);
        slab_section.material = Some(material_id);
        check_app.core.model.sections.push(slab_section);
        for slab in &mut check_app.core.model.slabs {
            slab.plate.section = Some(slab_section_id);
        }
        let section = &mut check_app.core.model.sections[section_id.index()];
        section.shape = Some(sepika_core::section_shape::SectionShape::SteelH {
            height: 400.0,
            width: 200.0,
            web_thick: 8.0,
            flange_thick: thickness_mm,
            root_r: Some(0.0),
        });
        let steel = &mut check_app.core.model.materials[material_id.index()];
        steel.name = name.into();
        steel.fy = fy;
        check_app.run_design_check();
        let checked = &check_app.current_design_results().unwrap().beam_checks[0].2;
        assert_eq!(checked.unchecked, expected_f.is_none());
        if let Some(expected_f) = expected_f {
            assert!(check_app.core.scoped.last_error.is_none());
            assert!((checked.sigma_allow - expected_f / 1.5).abs() < 1e-10);
            assert!((checked.bending_ratio - checked.sigma / (expected_f / 1.5)).abs() < 1e-10);
        } else {
            let error = check_app
                .core
                .scoped
                .last_error
                .as_deref()
                .unwrap_or_default();
            assert!(
                error.contains(name) && error.contains("検定未算定"),
                "{error}"
            );
            assert!(checked.sigma_allow <= 0.0);
        }
    }

    let material = sepika_core::ids::MaterialId(app.core.model.materials.len() as u32);
    let mut steel = app.core.model.materials.last().unwrap().clone();
    steel.id = material;
    steel.density = 7.85e-9;
    app.core.model.materials.push(steel);
    let section = SectionId(app.core.model.sections.len() as u32);
    let mut plate = sepika_core::section_shape::SectionShape::RcSlab { thickness: 100.0 }
        .to_section(section, "鋼床板".into());
    plate.frame_use = Some(sepika_core::model::FrameSectionUse::Slab);
    plate.material = Some(material);
    app.core.model.sections.push(plate);
    for slab in &mut app.core.model.slabs {
        slab.plate.section = Some(section);
    }
    app.core.scoped.results = Some(ResultsBundle::default());
    app.run_design_check();
    let bundle = app.core.scoped.results.as_ref().unwrap();
    assert_eq!(bundle.beam_checks.len(), 1);
    assert_eq!(bundle.slab_checks.len(), 2);
    let original_ref = app.core.model.elements[0].local_axis.ref_vector;
    app.core.model.elements[0].local_axis.ref_vector = [f64::NAN, 0.0, 0.0];
    app.run_design_check();
    let error = app
        .core
        .scoped
        .last_error
        .as_deref()
        .expect("小梁支持材の局所軸エラー");
    assert!(
        error.contains("二次部材 0")
            && error.contains("支持材 Primary(ElemId(0))")
            && error.contains("非有限"),
        "{error}"
    );
    assert!(app.current_design_results().is_none());
    let failed = app.core.scoped.results.as_ref().unwrap();
    assert!(failed.beam_checks.is_empty() && failed.slab_checks.is_empty());
    app.core.model.elements[0].local_axis.ref_vector = original_ref;
    app.core.scoped.last_error = None;
    app.run_design_check();
    assert!(app.core.scoped.last_error.is_none());
    let direct = app.current_design_results().unwrap();
    assert_eq!((direct.beam_checks.len(), direct.slab_checks.len()), (1, 2));
    for stale in [true, false] {
        app.core.scoped.staleness.results_stale = stale;
        app.core.design_term = LoadTerm::Short;
        app.run_design_check();
        let direct = app.core.scoped.results.as_ref().unwrap();
        assert_eq!(direct.analysis_contract_version, None);
        assert_eq!(
            direct.design_contract_version,
            Some(sepika_core::result_contract::DESIGN_CONTRACT_VERSION)
        );
        assert_eq!((direct.beam_checks.len(), direct.slab_checks.len()), (1, 2));
    }
    assert!(app.require_design_input().is_ok());
    let mut history = App::default();
    history.load_model(crate::sample::portal_frame());
    history.core.analysis_cfg.th_duration = 0.02;
    history.run_time_history_sample();
    let old_th = history
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .time_history
        .clone();
    app.core.scoped.results.as_mut().unwrap().time_history = old_th;
    app.core.scoped.staleness.results_stale = true;
    let direct_path = test_tmp().join("602-direct-floor-stale-analysis.ovika");
    app.save_project_to(direct_path.clone());
    assert!(app.core.scoped.last_error.is_none());
    let mut direct_loaded = App::default();
    direct_loaded.open_project_from(direct_path.clone());
    let direct = direct_loaded
        .current_design_results()
        .expect("直接検定は入力一致で復元");
    assert_eq!((direct.beam_checks.len(), direct.slab_checks.len()), (1, 2));
    assert!(direct.time_history.is_none());
    assert!(direct_loaded.core.scoped.last_error.is_none());
    std::fs::remove_file(direct_path).unwrap();
    app.core.scoped.results.as_mut().unwrap().time_history = None;
    let (mut old_floor, path) =
        super::result_contract_tests::restore(&app, None, Some(0), "old-floor-and-beam");
    let invalid = old_floor.core.scoped.results.as_ref().unwrap();
    assert!(invalid.beam_checks.is_empty() && invalid.slab_checks.is_empty());
    old_floor.run_design_check();
    let recovered = old_floor.core.scoped.results.as_ref().unwrap();
    assert_eq!(
        (recovered.beam_checks.len(), recovered.slab_checks.len()),
        (1, 2)
    );
    std::fs::remove_file(path).unwrap();
    app.core.model.materials[material.index()].density = 85e-6 / 9806.65;
    app.core.scoped.staleness.mark_edited();
    app.run_time_history_sample();
    assert!(app.core.scoped.last_error.is_some());
    assert!(app.require_design_input().is_err());
    app.run_design_check();
    assert!(app
        .core
        .scoped
        .last_error
        .as_ref()
        .unwrap()
        .contains("過小評価"));
    let bundle = app.core.scoped.results.as_ref().unwrap();
    assert!(bundle.beam_checks.is_empty());
    assert!(bundle.slab_checks.is_empty());
    app.core.model.materials[material.index()].density = 7.85e-9;
    app.run_design_check();
    let bundle = app.core.scoped.results.as_ref().unwrap();
    assert_eq!(bundle.beam_checks.len(), 1);
    assert_eq!(bundle.slab_checks.len(), 2);
}

#[test]
fn test_floor_design_checks_cantilever_beam() {
    use sepika_core::ids::SectionId;
    use sepika_core::model::{SecondaryMember, SecondaryMemberKind, Section, SlabUsage};

    let mut model = make_square_slab_test_model();
    model.slabs[0].plate.usage = Some(SlabUsage::Office);
    model.sections.push(Section {
        frame_use: Some(sepika_core::model::FrameSectionUse::Beam),
        id: SectionId(0),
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
    model.nodes.push(mk_mid(6, 2000.0, 2000.0));
    let plate = model.slabs[0].plate.clone();
    model.slabs.clear();
    model.floor_assignment_regions = Default::default();
    // 片持ち小梁は両端支持の境界を作れないため、床板の分割には中央の大梁を使う。
    let first = model.add_enclosed_slab_from_nodes(
        &[NodeId(0), NodeId(4), NodeId(6), NodeId(5), NodeId(3)],
        plate.clone(),
    );
    let second = model.add_enclosed_slab_from_nodes(
        &[NodeId(4), NodeId(1), NodeId(2), NodeId(5), NodeId(6)],
        plate,
    );
    model.floor_regions[0].slab_ids = vec![first, second];
    model.unassigned_beams.push(SecondaryMember {
        display_local_axis: None,
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        gravity_end_shares: None,
        post_distances: None,
        lateral_bracing_exclusions: None,
        id: sepika_core::ids::SecondaryMemberId(0),
        kind: SecondaryMemberKind::Beam,
        ends: sepika_core::model::SecondaryMemberEnds::Cantilever {
            support: sepika_core::model::SecondaryMemberAnchor {
                support: sepika_core::model::SupportMemberId::Primary(ElemId(0)),
                position: 0.5,
            },
            free_end_vector: [0.0, 4000.0],
        },
        section: Some(SectionId(0)),
        name: "J1".into(),
    });
    set_floor_test_self_weight_geometry(&mut model);
    model.validate().expect("validate");
    model.secondary_beam_bolts.insert(
        "H-400".into(),
        sepika_core::model::SecondaryBeamBoltConnection {
            count: 4,
            ..Default::default()
        },
    );
    let app = App {
        core: AppCore {
            model,
            ..Default::default()
        },
        ..App::default()
    };

    let (beams, _, _) = sepika_design_jp::floor::floor_design_checks(&app.core.model).unwrap();
    assert_eq!(beams.len(), 1, "片持ち小梁が1件設計される");
    let (_sid, _target, jr) = &beams[0];
    assert_eq!(jr.deflection_ratio, jr.deflection / (jr.span / 250.0));
    let bolts = jr.bolts.as_ref().unwrap();
    assert_eq!(bolts.supported, [true, false]);
    assert!(bolts.ratios[0].is_some());
    assert!(bolts.ratios[1].is_none());
    assert!(bolts.q_n[0] > 0.0);
    assert_eq!(bolts.q_n[1], 0.0);
    assert!(jr.unchecked && !jr.ok);
    assert!(bolts.reasons.iter().any(|r| r.contains("曲げ伝達")));
    let simple = 11.85 * 4000.0_f64.powi(2) / 8.0;
    assert!(
        jr.m_max > simple * 3.0,
        "片持ちの曲げが単純梁の 3 倍超: m={} simple={simple}",
        jr.m_max
    );

    let mut model2 = app.core.model;
    model2.unassigned_beams[0].ends = sepika_core::model::SecondaryMemberEnds::Detached([
        [2000.0, 0.0, 0.0],
        [2000.0, 4000.0, 0.0],
    ]);
    let app2 = App {
        core: AppCore {
            model: model2,
            ..Default::default()
        },
        ..App::default()
    };
    let (beams2, _, _) = sepika_design_jp::floor::floor_design_checks(&app2.core.model).unwrap();
    assert_eq!(beams2.len(), 1);
    assert!(beams2[0].2.unchecked, "未割当の非片持ち小梁は検定しない");
}

#[test]
fn test_floor_design_checks_loaded_secondary_beam_without_section_is_unchecked() {
    use sepika_core::model::{SecondaryMember, SecondaryMemberKind};

    let mut model = make_square_slab_test_model();
    let plate = model.slabs[0].plate.clone();
    model.nodes.push(sepika_core::model::Node {
        id: NodeId(4),
        coord: [2000.0, 0.0, 0.0],
        restraint: Default::default(),
        mass: None,
        story: None,
        support_spring: None,
    });
    model.nodes.push(sepika_core::model::Node {
        id: NodeId(5),
        coord: [2000.0, 4000.0, 0.0],
        restraint: Default::default(),
        mass: None,
        story: None,
        support_spring: None,
    });
    model.slabs.clear();
    model.floor_assignment_regions = Default::default();
    model.floor_regions[0]
        .secondary_beams
        .push(SecondaryMember {
            display_local_axis: None,
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            gravity_end_shares: None,
            post_distances: None,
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
            section: None,
            name: "J-no-sec".into(),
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
    let app = App {
        core: AppCore {
            model,
            ..Default::default()
        },
        ..App::default()
    };
    let (checks, _, errors) =
        sepika_design_jp::floor::floor_design_checks(&app.core.model).unwrap();
    assert_eq!(checks.len(), 1);
    assert!(checks[0].2.unchecked);
    assert!(
        errors.iter().any(|error| error.contains("床板")
            && error.contains("支持部材 0")
            && error.contains("小梁用途")),
        "{errors:?}"
    );
}

#[test]
fn test_floor_design_checks_secondary_beam_uses_same_level_slab() {
    use sepika_core::ids::{FloorRegionId, SectionId, SlabId};
    use sepika_core::model::{
        ElementData, ElementKind, EndCondition, FloorRegion, ForceRegime, LocalAxis, Node,
        SecondaryMember, SecondaryMemberKind, Section, SlabUsage,
    };

    const Z_UPPER: f64 = 4000.0;

    let mut model = make_square_slab_test_model();
    model.sections.push(Section {
        frame_use: Some(sepika_core::model::FrameSectionUse::Beam),
        id: SectionId(0),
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
    let mk_node = |id: u32, x: f64, y: f64, z: f64| Node {
        id: NodeId(id),
        coord: [x, y, z],
        restraint: Default::default(),
        mass: None,
        story: None,
        support_spring: None,
    };
    for (i, (x, y)) in [(0.0, 0.0), (4000.0, 0.0), (4000.0, 4000.0), (0.0, 4000.0)]
        .into_iter()
        .enumerate()
    {
        model.nodes.push(mk_node(4 + i as u32, x, y, Z_UPPER));
    }
    let mut plate = model.slabs[0].plate.clone();
    plate.usage = Some(SlabUsage::Office);
    model.nodes.push(mk_node(8, 2000.0, 0.0, Z_UPPER));
    model.nodes.push(mk_node(9, 2000.0, 4000.0, Z_UPPER));
    model.slabs = vec![model.slabs[0].clone()];
    for (a, b) in [(4u32, 5u32), (5, 6), (6, 7), (7, 4)] {
        model.elements.push(ElementData {
            id: ElemId(model.elements.len() as u32),
            kind: ElementKind::Beam,
            nodes: [NodeId(a), NodeId(b)].into_iter().collect(),
            section: None,
            local_axis: LocalAxis {
                ref_vector: [0.0, 0.0, 1.0],
            },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        });
    }
    let beam = SecondaryMember {
        display_local_axis: None,
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        gravity_end_shares: None,
        post_distances: None,
        lateral_bracing_exclusions: None,
        id: sepika_core::ids::SecondaryMemberId(0),
        kind: SecondaryMemberKind::Beam,
        ends: sepika_core::model::SecondaryMemberEnds::Supported([
            sepika_core::model::SecondaryMemberAnchor {
                support: sepika_core::model::SupportMemberId::Primary(ElemId(4)),
                position: 0.5,
            },
            sepika_core::model::SecondaryMemberAnchor {
                support: sepika_core::model::SupportMemberId::Primary(ElemId(6)),
                position: 0.5,
            },
        ]),
        section: Some(SectionId(0)),
        name: "J1".into(),
    };
    model.unassigned_beams.push(beam.clone());
    model.rebuild_floor_assignment_regions();
    let first = model
        .assign_enclosed_slab_to_matching_region(
            &[NodeId(4), NodeId(8), NodeId(9), NodeId(7)],
            plate.clone(),
        )
        .expect("上階左半分");
    let second = model
        .assign_enclosed_slab_to_matching_region(
            &[NodeId(8), NodeId(5), NodeId(6), NodeId(9)],
            plate,
        )
        .expect("上階右半分");
    model.unassigned_beams.clear();
    model.floor_regions.push({
        let mut r = FloorRegion::new(
            FloorRegionId(1),
            vec![NodeId(4), NodeId(5), NodeId(6), NodeId(7)],
        );
        r.slab_ids = vec![first, second];
        r.secondary_beams.push(beam);
        r
    });
    model.stories.truncate(1);
    model.stories.push(
        serde_json::from_value(serde_json::json!({
            "id": 1, "name": "2F", "elevation": Z_UPPER, "sl_offset_mm": 0.0,
            "node_ids": [4, 5, 6, 7, 8, 9], "seismic_weight": null
        }))
        .unwrap(),
    );
    // 小梁の分配による検定には、上階でも床領域を覆う剛床が必要になる。
    model
        .constraints
        .push(sepika_core::model::Constraint::RigidDiaphragm {
            story: sepika_core::ids::StoryId(1),
            master: NodeId(4),
            slaves: vec![NodeId(4), NodeId(5), NodeId(6), NodeId(7)],
            weight: None,
            ci_override: None,
        });
    set_floor_test_self_weight_geometry(&mut model);
    model.validate().expect("validate");
    let app = App {
        core: AppCore {
            model,
            ..Default::default()
        },
        ..App::default()
    };

    let (beams, _, _) = sepika_design_jp::floor::floor_design_checks(&app.core.model).unwrap();
    assert_eq!(beams.len(), 1, "二次部材小梁が1件設計される");
    let (sid, _target, jr) = &beams[0];
    assert_eq!(*sid, Some(SlabId(1)), "上階床領域の代表床板で検定される");
    assert!(
        (jr.w - 11.85).abs() < 0.2,
        "上階床板の分配荷重で検定されていない: w={}",
        jr.w
    );
}

#[test]
fn test_floor_design_checks_secondary_beam_on_shared_edge_averages_width() {
    use sepika_core::ids::{FloorRegionId, SectionId};
    use sepika_core::model::{
        ElementData, ElementKind, EndCondition, FloorRegion, ForceRegime, LocalAxis, Node,
        SecondaryMember, SecondaryMemberKind, Section,
    };

    let mut model = make_square_slab_test_model();
    model.sections.push(Section {
        frame_use: Some(sepika_core::model::FrameSectionUse::Beam),
        id: SectionId(0),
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
    let mk = |id: u32, x: f64, y: f64| Node {
        id: NodeId(id),
        coord: [x, y, 0.0],
        restraint: Default::default(),
        mass: None,
        story: None,
        support_spring: None,
    };
    model.nodes.push(mk(4, 2000.0, 0.0));
    model.nodes.push(mk(5, 2000.0, 4000.0));
    model.nodes.push(mk(6, 6000.0, 0.0));
    model.nodes.push(mk(7, 6000.0, 4000.0));
    let plate = model.slabs[0].plate.clone();
    model.slabs.clear();
    model.elements.clear();
    for (a, b) in [(0u32, 6u32), (6, 7), (7, 3), (3, 0)] {
        model.elements.push(ElementData {
            id: ElemId(model.elements.len() as u32),
            kind: ElementKind::Beam,
            nodes: [NodeId(a), NodeId(b)].into_iter().collect(),
            section: None,
            local_axis: LocalAxis {
                ref_vector: [0.0, 0.0, 1.0],
            },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        });
    }
    let beam = SecondaryMember {
        display_local_axis: None,
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        gravity_end_shares: None,
        post_distances: None,
        lateral_bracing_exclusions: None,
        id: sepika_core::ids::SecondaryMemberId(0),
        kind: SecondaryMemberKind::Beam,
        ends: sepika_core::model::SecondaryMemberEnds::Supported([
            sepika_core::model::SecondaryMemberAnchor {
                support: sepika_core::model::SupportMemberId::Primary(ElemId(0)),
                position: 1.0 / 3.0,
            },
            sepika_core::model::SecondaryMemberAnchor {
                support: sepika_core::model::SupportMemberId::Primary(ElemId(2)),
                position: 2.0 / 3.0,
            },
        ]),
        section: Some(SectionId(0)),
        name: "J1".into(),
    };
    model.unassigned_beams.push(beam.clone());
    model.rebuild_floor_assignment_regions();
    let first = model
        .assign_enclosed_slab_to_matching_region(
            &[NodeId(0), NodeId(4), NodeId(5), NodeId(3)],
            plate.clone(),
        )
        .expect("左帯");
    let second = model
        .assign_enclosed_slab_to_matching_region(
            &[NodeId(4), NodeId(6), NodeId(7), NodeId(5)],
            plate,
        )
        .expect("右帯");
    model.unassigned_beams.clear();
    model.floor_regions = vec![{
        let mut r = FloorRegion::new(
            FloorRegionId(0),
            vec![NodeId(0), NodeId(6), NodeId(7), NodeId(3)],
        );
        r.slab_ids = vec![first, second];
        r.secondary_beams.push(beam);
        r
    }];
    model.constraints = vec![sepika_core::model::Constraint::RigidDiaphragm {
        story: sepika_core::ids::StoryId(0),
        master: NodeId(0),
        slaves: vec![NodeId(0), NodeId(6), NodeId(7), NodeId(3)],
        weight: None,
        ci_override: None,
    }];
    set_floor_test_self_weight_geometry(&mut model);
    model.validate().expect("validate");
    let app = App {
        core: AppCore {
            model,
            ..Default::default()
        },
        ..App::default()
    };

    let (beams, _, _) = sepika_design_jp::floor::floor_design_checks(&app.core.model).unwrap();
    assert_eq!(beams.len(), 1, "境界辺の小梁が1件設計される");
    // 2000 幅 + 4000 幅の 2 枚。三角/台形分配の重ね合わせ（8.75 N/mm）。
    assert!(
        (beams[0].2.w - 8.75).abs() < 0.1,
        "分配結果からの等価 w が想定外: w={}",
        beams[0].2.w
    );
}

#[test]
fn test_floor_design_checks_secondary_beam_on_slab_edge() {
    let mut model = make_floor_secondary_beam_test_model();
    model.floor_regions[0].secondary_beams[0].name = "J-edge".into();
    let app = App {
        core: AppCore {
            model,
            ..Default::default()
        },
        ..App::default()
    };

    let (beams, _, _) = sepika_design_jp::floor::floor_design_checks(&app.core.model).unwrap();
    assert_eq!(beams.len(), 1, "床板境界上の二次部材小梁が1件設計される");
}

#[test]
fn test_slab_design_span_respects_one_way() {
    use sepika_core::model::{AreaLoad, DistributionMethod, OneWayDir};

    let mk_node = |id: u32, x: f64, y: f64| sepika_core::model::Node {
        id: NodeId(id),
        coord: [x, y, 0.0],
        restraint: Default::default(),
        mass: None,
        story: None,
        support_spring: None,
    };
    let mk_model = |lx: f64, ly: f64, one_way: Option<OneWayDir>| -> sepika_core::model::Model {
        let mut m = sepika_core::model::Model {
            nodes: vec![
                mk_node(0, 0.0, 0.0),
                mk_node(1, lx, 0.0),
                mk_node(2, lx, ly),
                mk_node(3, 0.0, ly),
            ],
            sections: vec![sepika_core::model::Section {
                frame_use: Some(sepika_core::model::FrameSectionUse::Slab),
                ..sepika_core::section_shape::SectionShape::RcSlab { thickness: 150.0 }
                    .to_section(sepika_core::ids::SectionId(0), "S15".into())
            }],
            ..Default::default()
        };
        m.add_enclosed_slab_from_nodes(
            &[NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
            SlabPlate {
                datum: Default::default(),
                fixed_reinforcement: None,
                top_reinforcement: None,
                section: Some(sepika_core::ids::SectionId(0)),
                loads: vec![AreaLoad {
                    kind: "DL".into(),
                    value: 0.005,
                }],
                usage: None,
                method: DistributionMethod::OneWay,
                one_way,
            },
        );
        set_floor_test_self_weight_geometry(&mut m);
        m
    };

    let app_x = App {
        core: AppCore {
            model: mk_model(6000.0, 3000.0, Some(OneWayDir::X)),
            ..Default::default()
        },
        ..App::default()
    };
    let (_, slabs_x, _) = sepika_design_jp::floor::floor_design_checks(&app_x.core.model).unwrap();
    assert!(
        (slabs_x[0].1.span - 6000.0).abs() < 1e-6,
        "X一方向は長辺6000で設計"
    );

    let app_y = App {
        core: AppCore {
            model: mk_model(6000.0, 3000.0, Some(OneWayDir::Y)),
            ..Default::default()
        },
        ..App::default()
    };
    let (_, slabs_y, _) = sepika_design_jp::floor::floor_design_checks(&app_y.core.model).unwrap();
    assert!(
        (slabs_y[0].1.span - 3000.0).abs() < 1e-6,
        "Y一方向は短辺3000で設計"
    );

    let app_n = App {
        core: AppCore {
            model: mk_model(6000.0, 3000.0, None),
            ..Default::default()
        },
        ..App::default()
    };
    let (_, slabs_n, _) = sepika_design_jp::floor::floor_design_checks(&app_n.core.model).unwrap();
    assert!(
        (slabs_n[0].1.span - 3000.0).abs() < 1e-6,
        "両方向は短辺3000で設計"
    );

    let mut short_model = mk_model(6000.0, 4000.0, Some(OneWayDir::Short));
    let app = App {
        core: AppCore {
            model: short_model.clone(),
            ..Default::default()
        },
        ..App::default()
    };
    let (_, slabs, _) = sepika_design_jp::floor::floor_design_checks(&app.core.model).unwrap();
    assert!((slabs[0].1.span - 4000.0).abs() < 1e-6);
    assert_eq!(short_model.slabs[0].one_way(), Some(OneWayDir::Short));

    short_model.nodes[1].coord = [3500.0, 0.0, 0.0];
    short_model.nodes[2].coord = [3500.0, 5000.0, 0.0];
    short_model.nodes[3].coord = [0.0, 5000.0, 0.0];
    let app = App {
        core: AppCore {
            model: short_model.clone(),
            ..Default::default()
        },
        ..App::default()
    };
    let (_, slabs, _) = sepika_design_jp::floor::floor_design_checks(&app.core.model).unwrap();
    assert!((slabs[0].1.span - 3500.0).abs() < 1e-6);
    assert_eq!(short_model.slabs[0].one_way(), Some(OneWayDir::Short));

    let w = short_model.slabs[0].plate.loads[0].value;
    let loads = sepika_load::floor::distribute_slab_w(&short_model, &short_model.slabs[0], w)
        .expect("寸法変更後の短辺方向分配");
    assert!(!loads.is_empty());
    assert!(loads
        .iter()
        .all(|load| matches!(load.target, sepika_load::floor::LoadTarget::Edge(1 | 3))));
    let total_load: f64 = loads.iter().map(|load| load.cmq.q_i + load.cmq.q_j).sum();
    let expected_load = w * 3500.0 * 5000.0;
    assert!((total_load - expected_load).abs() / expected_load < 1e-9);
}

/// テスト用の荷重ケース（種別付き）を作る。
fn kind_lc(
    i: u32,
    name: &str,
    kind: sepika_core::model::LoadCaseKind,
) -> sepika_core::model::LoadCase {
    sepika_core::model::LoadCase {
        origin: Default::default(),
        id: LoadCaseId(i),
        name: name.to_string(),
        nodal: Vec::new(),
        member: Vec::new(),
        kind,
    }
}

#[test]
fn test_auto_generate_combinations_from_kinds() {
    use sepika_core::model::LoadCaseKind;

    let mut app = App::default();
    app.core.model.load_cases = vec![
        kind_lc(0, "固定", LoadCaseKind::Dead),
        kind_lc(1, "積載", LoadCaseKind::Live),
        kind_lc(2, "積雪", LoadCaseKind::Snow),
        kind_lc(3, "風", LoadCaseKind::Wind),
    ];

    app.auto_generate_combinations_action();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );

    // 地震ケースはkindだけではEX・EYの方向を判別できないため、自動組合せの対象にできない。
    let names: Vec<&str> = app
        .core
        .model
        .combinations
        .iter()
        .map(|c| c.name.as_str())
        .collect();
    assert_eq!(names, vec!["DL + LL", "DL + LL + SL"]);

    assert_eq!(
        app.core.model.combinations[0].terms,
        vec![(LoadCaseId(0), 1.0), (LoadCaseId(1), 1.0)]
    );

    for _ in 0..app.core.model.combinations.len() {
        app.core.scoped.undo.undo(&mut app.core.model);
    }
    assert!(app.core.model.combinations.is_empty());
}

#[test]
fn test_auto_generate_combinations_heavy_snow() {
    use sepika_core::model::LoadCaseKind;

    let mut app = App::default();
    app.core.analysis_cfg.heavy_snow_zone = true;
    app.core.model.load_cases = vec![
        kind_lc(0, "固定", LoadCaseKind::Dead),
        kind_lc(1, "積載", LoadCaseKind::Live),
        kind_lc(2, "積雪", LoadCaseKind::Snow),
        kind_lc(3, "風", LoadCaseKind::Wind),
    ];

    app.auto_generate_combinations_action();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );

    let names: Vec<&str> = app
        .core
        .model
        .combinations
        .iter()
        .map(|c| c.name.as_str())
        .collect();
    assert!(names.contains(&"DL + LL + 0.7SL"), "{names:?}");
    assert!(!names.iter().any(|n| n.contains('W')), "{names:?}");
}

#[test]
fn test_auto_generate_combinations_missing_dead_or_live_is_error() {
    use sepika_core::model::LoadCaseKind;

    let mut app = App::default();
    app.core.model.load_cases = vec![kind_lc(0, "積載", LoadCaseKind::Live)];
    app.auto_generate_combinations_action();
    assert!(app
        .core
        .scoped
        .last_error
        .as_deref()
        .unwrap()
        .contains("固定荷重"));
    assert_eq!(app.core.scoped.combo_error, app.core.scoped.last_error);
    assert!(app.core.model.combinations.is_empty());

    let mut app = App::default();
    app.core.model.load_cases = vec![kind_lc(0, "固定", LoadCaseKind::Dead)];
    app.auto_generate_combinations_action();
    assert!(app
        .core
        .scoped
        .last_error
        .as_deref()
        .unwrap()
        .contains("積載荷重"));
    assert_eq!(app.core.scoped.combo_error, app.core.scoped.last_error);
    assert!(app.core.model.combinations.is_empty());

    app.core
        .model
        .load_cases
        .push(kind_lc(1, "積載", LoadCaseKind::Live));
    app.auto_generate_combinations_action();
    assert!(app.core.scoped.combo_error.is_none());
    assert!(!app.core.model.combinations.is_empty());
}

#[test]
fn test_column_live_load_factors_three_story() {
    use sepika_core::ids::StoryId;
    use sepika_core::model::{
        ElementData, ElementKind, EndCondition, ForceRegime, FrameSectionUse, LocalAxis, Node,
        Section,
    };

    let mut model = sepika_core::model::Model::default();
    for (id, role) in [FrameSectionUse::Column, FrameSectionUse::Girder]
        .into_iter()
        .enumerate()
    {
        model.sections.push(Section {
            frame_use: Some(role),
            ..Section::zero(SectionId(id as u32), role.label().into())
        });
    }
    for (i, z) in [0.0, 3000.0, 6000.0, 9000.0].iter().enumerate() {
        model.nodes.push(Node {
            id: NodeId(i as u32),
            coord: [0.0, 0.0, *z],
            restraint: if i == 0 {
                sepika_core::dof::Dof6Mask::FIXED
            } else {
                sepika_core::dof::Dof6Mask::FREE
            },
            mass: None,
            story: if i == 0 {
                None
            } else {
                Some(StoryId(i as u32 - 1))
            },
            support_spring: None,
        });
    }
    let mut push_elem = |id: u32, a: u32, b: u32, section| {
        model.elements.push(ElementData {
            id: ElemId(id),
            kind: ElementKind::Beam,
            nodes: [NodeId(a), NodeId(b)].into_iter().collect(),
            section,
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
    };
    push_elem(0, 0, 1, Some(SectionId(0)));
    push_elem(1, 1, 2, Some(SectionId(0)));
    push_elem(2, 2, 3, Some(SectionId(0)));
    push_elem(3, 0, 1, None);
    push_elem(4, 1, 2, Some(SectionId(1)));
    model.nodes.push(Node {
        id: NodeId(4),
        coord: [4000.0, 0.0, 9000.0],
        restraint: sepika_core::dof::Dof6Mask::FREE,
        mass: None,
        story: Some(StoryId(2)),
        support_spring: None,
    });
    model.elements.push(ElementData {
        id: ElemId(5),
        kind: ElementKind::Beam,
        nodes: [NodeId(3), NodeId(4)].into_iter().collect(),
        section: Some(SectionId(0)),
        local_axis: LocalAxis {
            ref_vector: [0.0, 0.0, 1.0],
        },
        end_cond: [EndCondition::Fixed, EndCondition::Fixed],
        force_regime: ForceRegime::default(),
        rigid_zone: Default::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    });

    let factors = sepika_job::preparation_result::column_live_load_factors(&model);
    assert_eq!(
        factors,
        vec![
            (ElemId(0), 3, 0.90),
            (ElemId(1), 2, 0.95),
            (ElemId(2), 1, 1.00),
        ]
    );
}

#[test]
fn test_run_preparation_is_idempotent() {
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.run_preparation();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );

    app.run_linear_static(LoadCaseId(0));
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    assert!(!app.core.scoped.staleness.results_stale);
    let undo_label = app.core.scoped.undo.undo_label().map(|s| s.to_string());
    let stories_before = app.core.model.stories.clone();
    let nodes_before = app.core.model.nodes.len();

    app.run_preparation();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    assert_eq!(app.core.model.stories, stories_before);
    assert_eq!(app.core.model.nodes.len(), nodes_before);
    assert_eq!(
        app.core.scoped.undo.undo_label().map(|s| s.to_string()),
        undo_label,
        "差分がなければ undo 履歴を積まないはず"
    );
    assert!(
        !app.core.scoped.staleness.results_stale,
        "差分がなければ解析結果を stale にしないはず"
    );
}

#[test]
fn invalid_local_reference_rejects_preparation_without_adopting_partial_model() {
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    let elem_id = app.core.model.elements[0].id;
    app.core.model.elements[0].local_axis.ref_vector = [f64::NAN, 0.0, 0.0];
    let nodes = app.core.model.nodes.clone();
    let stories = app.core.model.stories.clone();
    let cases = app.core.model.load_cases.clone();
    let undo_label = app.core.scoped.undo.undo_label().map(str::to_owned);

    app.run_preparation();

    let error = app
        .core
        .scoped
        .last_error
        .as_deref()
        .expect("部材と理由付きの準備失敗");
    assert!(error.contains(&elem_id.0.to_string()), "{error}");
    assert!(error.contains("非有限"), "{error}");
    assert!(app.core.scoped.preparation.is_none());
    assert!(app.core.scoped.auto_load_sync_hash.is_none());
    assert_eq!(app.core.model.nodes, nodes);
    assert_eq!(app.core.model.stories, stories);
    assert_eq!(app.core.model.load_cases, cases);
    assert_eq!(app.core.scoped.undo.undo_label(), undo_label.as_deref());
}

#[test]
fn invalid_local_reference_invalidates_previous_static_result() {
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.run_linear_static(LoadCaseId(0));
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    assert!(app.core.scoped.results.as_ref().is_some_and(|bundle| {
        bundle
            .statics
            .iter()
            .any(|(key, _)| *key == StaticCaseKey::User(LoadCaseId(0)))
    }));

    let elem_id = app.core.model.elements[0].id;
    app.core.model.elements[0].local_axis.ref_vector = [f64::INFINITY, 0.0, 0.0];
    app.run_linear_static(LoadCaseId(0));

    let error = app
        .core
        .scoped
        .last_error
        .as_deref()
        .expect("部材と理由付きの解析失敗");
    assert!(error.contains(&elem_id.0.to_string()), "{error}");
    assert!(error.contains("非有限"), "{error}");
    assert!(app.core.scoped.results.as_ref().is_none_or(|bundle| {
        bundle
            .statics
            .iter()
            .all(|(key, _)| *key != StaticCaseKey::User(LoadCaseId(0)))
    }));
}

#[test]
fn test_run_preparation_continues_when_story_generation_fails() {
    let mut app = App::default();
    app.load_model(sepika_core::model::Model::default());
    app.run_preparation();
    assert!(app
        .core
        .scoped
        .last_error
        .as_deref()
        .unwrap()
        .contains("階情報"));
    assert!(app
        .core
        .scoped
        .preparation
        .as_ref()
        .is_none_or(|prep| prep.stories.is_empty()));
    assert!(app.core.model.stories.is_empty());
}

#[test]
fn test_run_preparation_regenerates_stories_keeping_manual_input() {
    use sepika_core::model::StoryLevelKind;
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.run_preparation();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let auto_weight = app.core.model.stories[0].seismic_weight.unwrap();
    assert!(auto_weight > 0.0);

    let story = app.core.model.stories[0].id;
    app.core.scoped.undo.run(
        &mut app.core.model,
        Box::new(sepika_edit::SetStoryWeight {
            story,
            weight: Some(auto_weight * 2.0),
        }),
    );
    app.core.scoped.undo.run(
        &mut app.core.model,
        Box::new(sepika_edit::SetStoryLevelKind {
            story,
            level_kind: StoryLevelKind::Penthouse { k: 0.6 },
        }),
    );

    app.run_preparation();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    assert_eq!(
        app.core.model.stories[0].weight_override,
        Some(auto_weight * 2.0)
    );
    assert_eq!(
        app.core.model.stories[0].seismic_weight,
        Some(auto_weight * 2.0)
    );
    assert_eq!(
        app.core.model.stories[0].level_kind,
        StoryLevelKind::Penthouse { k: 0.6 }
    );

    let story = app.core.model.stories[0].id;
    app.core.scoped.undo.run(
        &mut app.core.model,
        Box::new(sepika_edit::SetStoryWeight {
            story,
            weight: None,
        }),
    );
    app.run_preparation();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    assert_eq!(app.core.model.stories[0].weight_override, None);
    assert!((app.core.model.stories[0].seismic_weight.unwrap() - auto_weight).abs() < 1e-6);
}

#[test]
fn test_load_case_job_routes_standard_lateral_cases() {
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.run_preparation();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );

    let id_of = |app: &App, name: &str| {
        app.core
            .model
            .load_cases
            .iter()
            .find(|lc| lc.name == name)
            .map(|lc| lc.id)
            .unwrap()
    };
    let ex = id_of(&app, EX_CASE_NAME);
    let dl = id_of(&app, DL_CASE_NAME);
    assert_eq!(
        app.standard_lateral_case(ex),
        Some(StaticCaseKey::Seismic(SeismicDir::X))
    );
    assert_eq!(app.standard_lateral_case(dl), None, "DL は通常の線形静的");

    app.start_load_case_job(ex);
    assert_eq!(
        app.core.scoped.job.as_ref().unwrap().kind.label(),
        "地震静的解析"
    );
    wait_for_job(&mut app);
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    assert_eq!(
        app.core.scoped.last_static,
        Some(StaticKey::Case(StaticCaseKey::Seismic(SeismicDir::X)))
    );

    app.start_load_case_job(dl);
    assert_eq!(
        app.core.scoped.job.as_ref().unwrap().kind.label(),
        "線形静的解析"
    );
    wait_for_job(&mut app);
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    assert_eq!(
        app.core.scoped.last_static,
        Some(StaticKey::Case(StaticCaseKey::User(dl)))
    );
}

#[test]
fn ai_failure_clears_old_auto_results_but_keeps_manual_in_independent_case() {
    use sepika_core::model::{LoadCombination, NodalLoad};
    for preparation_only in [false, true] {
        let mut app = App::default();
        app.load_model(crate::sample::portal_frame());
        app.generate_stories_action();
        let ex = app
            .core
            .model
            .load_cases
            .iter()
            .find(|lc| lc.name == EX_CASE_NAME)
            .unwrap()
            .id;
        let ey = app
            .core
            .model
            .load_cases
            .iter()
            .find(|lc| lc.name == EY_CASE_NAME)
            .unwrap()
            .id;
        let manual = NodalLoad::manual(
            sepika_core::ids::NodeId(2),
            [100.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        );
        app.core.model.load_cases[0].nodal.push(manual.clone());
        app.core.model.combinations = vec![
            LoadCombination {
                id: sepika_core::ids::LoadCombinationId(0),
                display_only: false,
                name: "EX依存".into(),
                terms: vec![(ex, 1.0)],
            },
            LoadCombination {
                id: sepika_core::ids::LoadCombinationId(1),
                display_only: false,
                name: "EY依存".into(),
                terms: vec![(ey, 1.0)],
            },
            LoadCombination {
                id: sepika_core::ids::LoadCombinationId(2),
                display_only: false,
                name: "無関係".into(),
                terms: vec![(LoadCaseId(0), 1.0)],
            },
        ];
        app.run_static_all();
        assert!(app.core.scoped.last_error.is_none());
        app.select_displayed_result(StaticKey::Combo(0));
        app.core.analysis_cfg.ai_mode = AiMode::SemiPrecise;
        if preparation_only {
            app.run_preparation();
        } else {
            app.sync_auto_load_cases_action();
        }
        let bundle = app.core.scoped.results.as_ref().unwrap();
        assert!(bundle.seismic(SeismicDir::X).is_none());
        assert!(bundle.seismic(SeismicDir::Y).is_none());
        assert_eq!(bundle.combos.len(), 1);
        assert_eq!(bundle.combos[0].0, "無関係");
        assert!(app.current_static().is_none());
        assert!(app.current_static().is_none());
        assert!(app.core.model.load_cases[0].nodal.contains(&manual));
        assert!(app.core.model.load_cases[ex.index()].nodal.is_empty());
        app.run_linear_static(ex);
        assert!(app.core.scoped.last_error.is_some());
        app.start_combination_job(0);
        assert!(app.core.scoped.job.is_none());
        app.core.analysis_cfg.ai_mode = AiMode::Approx;
        app.run_static_all();
        assert!(app.core.scoped.last_error.is_none());
        assert!(app
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .seismic(SeismicDir::X)
            .is_some());
    }
}

#[test]
fn test_tip_seismic_sync_and_job_use_same_load_case() {
    let mut app = seismic_app_without_stories();
    app.core.model.stories = explicit_story_inputs(&[0.0, 3500.0]);
    app.generate_stories_action();
    app.run_static_target(StaticTarget::Case(LoadCaseId(2)));
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let sync = app.current_static().unwrap().disp.clone();
    let expected =
        sepika_job::compute::compute_linear_static(app.core.model.clone(), LoadCaseId(2))
            .unwrap()
            .disp;
    assert_eq!(sync, expected);
    app.start_load_case_job(LoadCaseId(2));
    wait_for_job(&mut app);
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    assert_eq!(app.current_static().unwrap().disp, expected);
    assert_eq!(
        app.core.scoped.last_static,
        Some(StaticKey::Case(StaticCaseKey::Seismic(SeismicDir::X)))
    );
}

#[test]
fn test_auto_generate_combinations_uses_standard_case_names() {
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.run_preparation();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    app.core.model.combinations.clear();
    // 門型ラーメンのサンプルはスラブを持たず積載荷重ケースが自動生成されない
    // （組合せ生成には固定・積載の両方が要る）ため、空の積載ケースを足す。
    let next_id = LoadCaseId(app.core.model.load_cases.len() as u32);
    app.core
        .model
        .load_cases
        .push(sepika_core::model::LoadCase {
            origin: Default::default(),
            id: next_id,
            name: LL_FRAME_CASE_NAME.into(),
            kind: sepika_core::model::LoadCaseKind::Live,
            nodal: Vec::new(),
            member: Vec::new(),
        });

    app.auto_generate_combinations_action();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let names: Vec<&str> = app
        .core
        .model
        .combinations
        .iter()
        .map(|c| c.name.as_str())
        .collect();
    assert!(names.contains(&"DL + LL + EX"), "{names:?}");
    assert!(names.contains(&"DL + LL - EY"), "{names:?}");
    assert!(!names.iter().any(|n| n.contains('W')), "{names:?}");
}

fn rc_cantilever_frame() -> sepika_core::model::Model {
    use sepika_core::dof::Dof6Mask;
    use sepika_core::ids::MaterialId;
    use sepika_core::model::{
        ElementData, ElementKind, EndCondition, ForceRegime, LocalAxis, Material, Model, Node,
        Section,
    };
    use sepika_core::section_shape::{
        RcBeamRebar, RcRectColumnRebar, RectColumnHoop, SectionShape,
    };

    let rebar = RcRectColumnRebar {
        main_dia: sepika_core::section_shape::RebarSize::DiameterMm(25.0),
        x: vec![8],
        y: vec![8],
        cover: 40.0,
        hoop: RectColumnHoop {
            dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
            pitch: 100.0,
            legs_x: 2,
            legs_y: 2,
        },
    };
    let col_shape = SectionShape::RcColumnRect {
        b: 600.0,
        d: 600.0,
        rebar,
    };
    let beam_shape = SectionShape::RcBeamRect {
        b: 400.0,
        d: 700.0,
        rebar: RcBeamRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(25.0),
            top: vec![4],
            bottom: vec![4],
            cover: 40.0,
            stirrup: sepika_core::section_shape::BeamStirrup {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs: 2,
            },
        },
    };

    let mut model = Model {
        nodes: vec![
            Node {
                id: NodeId(0),
                coord: [0.0, 0.0, 0.0],
                restraint: Dof6Mask::FIXED,
                mass: None,
                story: None,
                support_spring: None,
            },
            Node {
                id: NodeId(1),
                coord: [0.0, 0.0, 3000.0],
                restraint: Dof6Mask::FREE,
                mass: None,
                story: None,
                support_spring: None,
            },
            Node {
                id: NodeId(2),
                coord: [6000.0, 0.0, 3000.0],
                restraint: Dof6Mask::FREE,
                mass: None,
                story: None,
                support_spring: None,
            },
        ],
        sections: vec![
            Section {
                frame_use: Some(sepika_core::model::FrameSectionUse::Column),
                material: Some(MaterialId(0)),
                rebar_material: Some(MaterialId(1)),
                shear_rebar_material: Some(MaterialId(1)),
                ..col_shape.to_section(SectionId(0), "C600".into())
            },
            Section {
                frame_use: Some(sepika_core::model::FrameSectionUse::Girder),
                material: Some(MaterialId(0)),
                rebar_material: Some(MaterialId(1)),
                shear_rebar_material: Some(MaterialId(1)),
                ..beam_shape.to_section(SectionId(1), "B400x700".into())
            },
        ],
        materials: vec![
            Material {
                approved_rebar: Default::default(),
                strength_factor: None,
                concrete_class: Default::default(),
                id: MaterialId(0),
                name: "FC24".into(),
                category: MaterialCategory::Concrete,
                young: 23000.0,
                poisson: 0.2,
                density: 2.4e-9,
                shear: None,
                fc: Some(24.0),
                fy: None,
            },
            Material {
                approved_rebar: Default::default(),
                strength_factor: None,
                concrete_class: Default::default(),
                id: MaterialId(1),
                name: "SD345".into(),
                category: MaterialCategory::Rebar,
                young: 205000.0,
                poisson: 0.3,
                density: 7.85e-9,
                shear: None,
                fc: None,
                fy: Some(345.0),
            },
        ],
        ..Default::default()
    };
    let members = [
        (0u32, 0u32, 1u32, 0u32, [1.0, 0.0, 0.0]),
        (1, 1, 2, 1, [0.0, 0.0, 1.0]),
    ];
    for (id, i, j, sec, ref_vector) in members {
        model.elements.push(ElementData {
            id: ElemId(id),
            kind: ElementKind::Beam,
            nodes: [NodeId(i), NodeId(j)].into_iter().collect(),
            section: Some(SectionId(sec)),
            local_axis: LocalAxis { ref_vector },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        });
    }

    model
}

#[test]
fn test_compute_ultimate_checks_rc_frame() {
    use sepika_design_jp::MemberKind;
    let mut model = rc_cantilever_frame();
    for node in &mut model.nodes[1..] {
        node.restraint.set_fixed(sepika_core::dof::Dof::Rx);
        node.restraint.set_fixed(sepika_core::dof::Dof::Rz);
    }
    model.stories = explicit_story_inputs(&[0.0, 3000.0]);
    let mut app = App::default();
    app.load_model(model.clone());
    assert!(app
        .compute_ultimate_checks()
        .unwrap_err()
        .contains("gravity_combination_missing"));
    app.load_model(with_explicit_frame_gravity(model));
    analyze_frame_gravity(&mut app);
    let checks = app
        .compute_ultimate_checks()
        .expect("RC 矩形部材があれば Ok のはず");
    assert_eq!(checks.len(), 2, "柱・梁の 2 部材が検定される");

    let col = checks.iter().find(|c| c.elem == ElemId(0)).unwrap();
    let beam = checks.iter().find(|c| c.elem == ElemId(1)).unwrap();
    assert_eq!(col.kind, MemberKind::Column);
    assert_eq!(beam.kind, MemberKind::Girder);
    assert!(col.qsu.is_nan() && col.qmu > 0.0 && col.shear_margin.is_nan());
    assert!(col.axial.is_some(), "柱は軸終局耐力を持つ");
    assert!(beam.axial.is_none(), "梁は軸終局耐力なし");
    assert!(col.bond_stress.is_none() && col.bond_margin.is_nan());
}

#[test]
fn test_sync_gravity_dl_includes_self_weight_and_slab() {
    use sepika_core::ids::{MaterialId, SectionId};
    use sepika_core::model::{Material, MemberLoadKind, Section};

    let mut model = make_square_slab_test_model();
    model.sections.push(Section {
        frame_use: Some(sepika_core::model::FrameSectionUse::Girder),
        id: SectionId(0),
        name: "RC400x600".into(),
        area: 400.0 * 600.0,
        iy: 1.0e8,
        iz: 1.0e8,
        j: 1.0e8,
        depth: 600.0,
        width: 400.0,
        as_y: 0.0,
        as_z: 0.0,
        floor: None,
        panel_thickness: None,
        thickness: None,
        shape: None,
        material: Some(MaterialId(0)),
        rebar_material: None,
        shear_rebar_material: None,
        property_basis: Default::default(),
    });
    model.materials.push(Material {
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
        id: MaterialId(0),
        name: "Fc24".into(),
        category: MaterialCategory::Concrete,
        young: 22000.0,
        poisson: 0.2,
        density: 2.4e-9,
        shear: None,
        fc: Some(24.0),
        fy: None,
    });
    for e in &mut model.elements {
        e.section = Some(SectionId(0));
    }
    model.sections[0].material = Some(MaterialId(0));
    model.sections[0].shape = Some(sepika_core::section_shape::SectionShape::RcBeamRect {
        b: 400.0,
        d: 600.0,
        rebar: sepika_core::section_shape::RcBeamRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(25.0),
            top: vec![3],
            bottom: vec![3],
            cover: 50.0,
            stirrup: sepika_core::section_shape::BeamStirrup {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 150.0,
                legs: 2,
            },
        },
    });
    assign_massless_slab_sections(&mut model);
    set_floor_test_self_weight_geometry(&mut model);
    model
        .validate()
        .expect("テストモデルは validate を通るはず");
    let mut app = App {
        core: AppCore {
            model,
            ..Default::default()
        },
        ..App::default()
    };
    app.sync_gravity_load_cases_action();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );

    let dl = app
        .core
        .model
        .load_cases
        .iter()
        .find(|lc| lc.name == DL_CASE_NAME)
        .expect("DLケースが作られるはず");
    let total: f64 = dl
        .member
        .iter()
        .map(|m| match m.kind {
            MemberLoadKind::Distributed { a, b, w1, w2 } => (w1 + w2) / 2.0 * (b - a),
            MemberLoadKind::Point { p, .. } => p,
        })
        .sum::<f64>()
        + dl.nodal.iter().map(|nl| -nl.values[2]).sum::<f64>();
    let slab_dl = 0.005 * 4000.0 * 4000.0;
    let (sw_nodal, sw_member) = sepika_load::self_weight::self_weight_case_content(
        &app.core.model,
        &sepika_core::model::LoadCfg::default(),
    )
    .unwrap();
    let self_weight: f64 = sw_member
        .iter()
        .map(|m| match m.kind {
            MemberLoadKind::Distributed { a, b, w1, w2 } => (w1 + w2) / 2.0 * (b - a),
            MemberLoadKind::Point { p, .. } => p,
        })
        .sum::<f64>()
        + sw_nodal.iter().map(|nl| -nl.values[2]).sum::<f64>();
    assert!(self_weight > 0.0, "自重が発生しているはず");
    assert!(
        (total - (slab_dl + self_weight)).abs() < 1e-6,
        "DL 合計 {total} = スラブ {slab_dl} + 自重 {self_weight} のはず"
    );
    assert!(app
        .core
        .model
        .load_cases
        .iter()
        .all(|lc| lc.name != "自重(自動)"));
}

#[test]
fn test_generate_stories_seismic_weight_no_double_count() {
    use sepika_core::model::MemberLoadKind;

    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.generate_stories_action();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );

    // 柱自重のうち、階レベルの節点に配分されるのは上端側の半分。
    let (sw_nodal, sw_member) = sepika_load::self_weight::self_weight_case_content(
        &app.core.model,
        &sepika_core::model::LoadCfg::default(),
    )
    .unwrap();
    let mut node_share = vec![0.0_f64; app.core.model.nodes.len()];
    for nl in &sw_nodal {
        node_share[nl.node.index()] += -nl.values[2];
    }
    for ml in &sw_member {
        let elem = app
            .core
            .model
            .elements
            .iter()
            .find(|e| e.id == ml.elem)
            .unwrap();
        let total = match ml.kind {
            MemberLoadKind::Distributed { a, b, w1, w2 } => (w1 + w2) / 2.0 * (b - a),
            MemberLoadKind::Point { p, .. } => p,
        };
        node_share[elem.nodes[0].index()] += total / 2.0;
        node_share[elem.nodes[1].index()] += total / 2.0;
    }
    let self_weight_at_story: f64 = app
        .core
        .model
        .nodes
        .iter()
        .filter(|n| n.coord[2] > 0.0)
        .map(|n| node_share[n.id.index()])
        .sum();
    assert!(self_weight_at_story > 0.0, "自重が発生しているはず");
    // サンプル LC0「長期」（kind=Dead）: 梁等分布 10 N/mm × 6000 mm = 60 kN。
    let case_loads = 10.0 * 6000.0;
    let w = app.core.model.stories[1].seismic_weight.unwrap();
    assert!(
        (w - (self_weight_at_story + case_loads)).abs() < 1e-6,
        "階重量 {w} = 自重(階配分) {self_weight_at_story} + ケース荷重 {case_loads} のはず（二重計上なし）"
    );

    app.generate_stories_action();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let w2 = app.core.model.stories[1].seismic_weight.unwrap();
    assert!((w2 - w).abs() < 1e-6, "再生成で階重量が変わってはいけない");
}

#[test]
fn test_generate_stories_syncs_ex_ey_cases() {
    use sepika_core::model::LoadCaseKind;

    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.generate_stories_action();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );

    let ex = app
        .core
        .model
        .load_cases
        .iter()
        .find(|lc| lc.name == EX_CASE_NAME)
        .expect("EXケースが作られるはず");
    assert_eq!(ex.kind, LoadCaseKind::Seismic);
    let fx: f64 = ex.nodal.iter().map(|nl| nl.values[0]).sum();
    assert!(fx > 0.0, "EX は +X 方向の水平力を持つはず: {fx}");
    assert!(
        ex.nodal.iter().all(|nl| nl.values[1] == 0.0),
        "EX に Y 成分はないはず"
    );

    let ey = app
        .core
        .model
        .load_cases
        .iter()
        .find(|lc| lc.name == EY_CASE_NAME)
        .expect("EYケースが作られるはず");
    let fy: f64 = ey.nodal.iter().map(|nl| nl.values[1]).sum();
    assert!(fy > 0.0, "EY は +Y 方向の水平力を持つはず: {fy}");
    assert!((fx - fy).abs() < 1e-9, "fx={fx} fy={fy}");
}

#[test]
fn test_run_combination_errors_on_empty_seismic_case() {
    use sepika_core::model::{LoadCase, LoadCaseKind, LoadCombination};

    let mut model = crate::sample::portal_frame();
    model.stories.clear();
    let ex_id = LoadCaseId(model.load_cases.len() as u32);
    model.load_cases.push(LoadCase {
        origin: Default::default(),
        id: ex_id,
        name: EX_CASE_NAME.into(),
        nodal: Vec::new(),
        member: Vec::new(),
        kind: LoadCaseKind::Seismic,
    });
    model.combinations.push(LoadCombination {
        id: sepika_core::ids::LoadCombinationId(0),
        display_only: false,
        name: "G + P + Kx".into(),
        terms: vec![(LoadCaseId(0), 1.0), (ex_id, 1.0)],
    });

    let mut app = App::default();
    app.load_model(model);
    app.run_combination(0);
    let err = app.core.scoped.last_error.as_deref().unwrap_or("");
    assert!(
        err.contains("EX") && err.contains("Ai 地震力の再生成"),
        "空の EX 参照はエラーで案内するはず: {err}"
    );
}

#[test]
fn native_project_reopen_runs_dl_with_saved_supports_and_automatic_self_weight() {
    use sepika_core::ids::{MaterialId, SectionId};
    use sepika_core::model::{
        ElementData, ElementKind, EndCondition, ForceRegime, LocalAxis, Material, Node,
    };
    use sepika_core::section_shape::SectionShape;

    let dir = test_tmp().join("sepika_app_test_project_run_dl");
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join("run_dl.ovika");

    let mut model = sepika_core::model::Model::with_default_load_cases();
    let plan = [(0.0, 0.0), (6000.0, 0.0), (6000.0, 4000.0), (0.0, 4000.0)];
    for (k, z) in [0.0, 3000.0].into_iter().enumerate() {
        for (i, (x, y)) in plan.iter().enumerate() {
            model.nodes.push(Node {
                id: NodeId((i + 4 * k) as u32),
                coord: [*x, *y, z],
                restraint: if k == 0 {
                    sepika_core::dof::Dof6Mask::PINNED
                } else {
                    sepika_core::dof::Dof6Mask::FREE
                },
                mass: None,
                story: None,
                support_spring: None,
            });
        }
    }
    let beam_shape = SectionShape::SteelH {
        root_r: Some(13.0),
        height: 300.0,
        width: 300.0,
        web_thick: 10.0,
        flange_thick: 15.0,
    };
    let col_shape = SectionShape::SteelBox {
        height: 300.0,
        width: 300.0,
        thick: 10.0,
        horizontal_thick: 10.0,
        corner_r: Some(13.0),
    };
    model.sections.push(sepika_core::model::Section {
        frame_use: Some(sepika_core::model::FrameSectionUse::Column),
        material: Some(MaterialId(0)),
        ..col_shape.to_section(SectionId(0), "柱".into())
    });
    model.sections.push(sepika_core::model::Section {
        frame_use: Some(sepika_core::model::FrameSectionUse::Girder),
        material: Some(MaterialId(0)),
        ..beam_shape.to_section(SectionId(1), "梁".into())
    });
    model.materials.push(Material {
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
        id: MaterialId(0),
        name: "SN400B".into(),
        category: MaterialCategory::Steel,
        young: 205000.0,
        poisson: 0.3,
        density: 7.85e-9,
        shear: None,
        fc: None,
        fy: Some(235.0),
    });
    let conn: [(u32, u32); 8] = [
        (0, 4),
        (1, 5),
        (2, 6),
        (3, 7),
        (4, 5),
        (5, 6),
        (6, 7),
        (7, 4),
    ];
    for (i, (a, b)) in conn.iter().enumerate() {
        let vertical = *b == *a + 4;
        model.elements.push(ElementData {
            id: ElemId(i as u32),
            kind: ElementKind::Beam,
            nodes: [NodeId(*a), NodeId(*b)].into_iter().collect(),
            section: Some(SectionId(if vertical { 0 } else { 1 })),
            local_axis: LocalAxis {
                ref_vector: if vertical {
                    [1.0, 0.0, 0.0]
                } else {
                    [0.0, 0.0, 1.0]
                },
            },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        });
    }
    model
        .validate()
        .expect("テストモデルは validate を通るはず");

    let mut app = App::default();
    app.load_model(model);
    app.save_project_to(path.clone());
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );

    let mut app2 = App::default();
    app2.open_project_from(path.clone());
    assert!(app2.core.scoped.last_error.is_none());
    let dl_id = app2
        .core
        .model
        .load_cases
        .iter()
        .find(|lc| lc.name == DL_CASE_NAME)
        .expect("保存した標準荷重ケース DL")
        .id;

    let imported_beams = app2
        .core
        .model
        .elements
        .iter()
        .filter(|element| {
            element.kind.is_primary_frame_support()
                && app2
                    .core
                    .model
                    .element_section(element)
                    .and_then(|section| section.frame_use)
                    == Some(sepika_core::model::FrameSectionUse::Girder)
        })
        .map(|element| element.id)
        .collect::<Vec<_>>();
    for id in imported_beams {
        assert_eq!(
            app2.core.model.element(id).unwrap().end_offsets_mm,
            [[0.0, 0.0, 0.0]; 2]
        );
    }
    app2.core.model.rebuild_assignment_regions().unwrap();
    assert!(!app2.core.model.floor_assignment_regions.regions.is_empty());
    for region in &mut app2.core.model.floor_assignment_regions.regions {
        region.assignment = sepika_core::model::PlateAssignment::NoPlate;
    }
    app2.run_linear_static(dl_id);
    assert!(
        app2.core.scoped.last_error.is_none(),
        "保存された支点で DL 解析が成功するはず: {:?}",
        app2.core.scoped.last_error
    );
    let results = app2
        .core
        .scoped
        .results
        .as_ref()
        .expect("解析結果が格納されるはず");
    assert!(results
        .statics
        .iter()
        .any(|(k, _)| *k == StaticCaseKey::User(dl_id)));
    let dl = app2
        .core
        .model
        .load_cases
        .iter()
        .find(|lc| lc.id == dl_id)
        .unwrap();
    assert!(
        !(dl.nodal.is_empty() && dl.member.is_empty()),
        "DL に自重が同期されているはず"
    );

    std::fs::remove_file(&path).ok();
}

#[test]
fn test_secondary_beam_subdivided_slab_dl_cmq_and_solve() {
    use sepika_core::ids::{FloorRegionId, MaterialId, SectionId};
    use sepika_core::model::{
        AreaLoad, DistributionMethod, ElementData, ElementKind, EndCondition, ForceRegime,
        LocalAxis, Material, MemberLoadKind, Model, Node, SecondaryMember, SecondaryMemberKind,
        Section,
    };

    let mk_node = |id: u32, x: f64, y: f64, z: f64, fixed: bool| Node {
        id: NodeId(id),
        coord: [x, y, z],
        restraint: if fixed {
            sepika_core::dof::Dof6Mask::FIXED
        } else {
            sepika_core::dof::Dof6Mask::FREE
        },
        mass: None,
        story: None,
        support_spring: None,
    };
    let plan = [(0.0, 0.0), (8000.0, 0.0), (8000.0, 6000.0), (0.0, 6000.0)];
    let mut nodes = Vec::new();
    for (i, (x, y)) in plan.iter().enumerate() {
        nodes.push(mk_node(i as u32, *x, *y, 0.0, true));
    }
    for (i, (x, y)) in plan.iter().enumerate() {
        nodes.push(mk_node(4 + i as u32, *x, *y, 3500.0, false));
    }
    nodes.push(mk_node(8, 4000.0, 0.0, 3500.0, false));
    nodes.push(mk_node(9, 4000.0, 6000.0, 3500.0, false));

    let mk_beam = |id: u32, i: u32, j: u32| ElementData {
        id: ElemId(id),
        kind: ElementKind::Beam,
        nodes: [NodeId(i), NodeId(j)].into_iter().collect(),
        section: Some(SectionId(if i + 4 == j { 0 } else { 2 })),
        local_axis: LocalAxis {
            ref_vector: if i + 4 == j {
                [1.0, 0.0, 0.0]
            } else {
                [0.0, 0.0, 1.0]
            },
        },
        end_cond: [EndCondition::Fixed, EndCondition::Fixed],
        force_regime: ForceRegime::default(),
        rigid_zone: Default::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    };
    let elements = vec![
        mk_beam(0, 0, 4),
        mk_beam(1, 1, 5),
        mk_beam(2, 2, 6),
        mk_beam(3, 3, 7),
        mk_beam(4, 4, 5),
        mk_beam(5, 5, 6),
        mk_beam(6, 6, 7),
        mk_beam(7, 7, 4),
    ];
    let plate = SlabPlate {
        datum: Default::default(),
        fixed_reinforcement: None,
        top_reinforcement: None,
        section: Some(SectionId(1)),
        loads: vec![AreaLoad {
            kind: "DL".into(),
            value: 0.005,
        }],
        usage: None,
        method: DistributionMethod::TriTrapezoid,
        one_way: None,
    };
    let mut model = Model {
        stories: explicit_story_inputs(&[0.0, 3500.0]),
        nodes,
        elements,
        sections: vec![
            Section {
                frame_use: Some(sepika_core::model::FrameSectionUse::Column),
                id: SectionId(0),
                name: "RC400x600".into(),
                area: 400.0 * 600.0,
                iy: 1.0e9,
                iz: 1.0e9,
                j: 1.0e9,
                depth: 600.0,
                width: 400.0,
                // RC の有効せん断断面積 As = A/κ（κ=1.2）。解析前チェックが As=0 を
                // 入力不足として弾くため、直接入力断面でも実値を与える。
                as_y: 400.0 * 600.0 / 1.2,
                as_z: 400.0 * 600.0 / 1.2,
                floor: None,
                panel_thickness: None,
                thickness: None,
                shape: None,
                material: Some(MaterialId(0)),
                rebar_material: None,
                shear_rebar_material: None,
                property_basis: Default::default(),
            },
            {
                let mut sec = sepika_core::section_shape::SectionShape::RcSlab { thickness: 150.0 }
                    .to_section(SectionId(1), "S15".into());
                sec.frame_use = Some(sepika_core::model::FrameSectionUse::Slab);
                sec.material = Some(MaterialId(0));
                sec
            },
            {
                let mut sec = Section::zero(SectionId(2), "RC400x600梁".into());
                sec.area = 400.0 * 600.0;
                sec.iy = 1.0e9;
                sec.iz = 1.0e9;
                sec.j = 1.0e9;
                sec.depth = 600.0;
                sec.width = 400.0;
                sec.as_y = 400.0 * 600.0 / 1.2;
                sec.as_z = 400.0 * 600.0 / 1.2;
                sec.frame_use = Some(sepika_core::model::FrameSectionUse::Girder);
                sec.material = Some(MaterialId(0));
                sec
            },
        ],
        materials: vec![Material {
            approved_rebar: Default::default(),
            strength_factor: None,
            concrete_class: Default::default(),
            id: MaterialId(0),
            name: "Fc24".into(),
            category: MaterialCategory::Concrete,
            young: 22000.0,
            poisson: 0.2,
            density: 2.4e-9,
            shear: None,
            fc: Some(24.0),
            fy: None,
        }],
        unassigned_beams: vec![SecondaryMember {
            display_local_axis: None,
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            gravity_end_shares: None,
            post_distances: None,
            lateral_bracing_exclusions: None,
            id: sepika_core::ids::SecondaryMemberId(0),
            kind: SecondaryMemberKind::Beam,
            ends: sepika_core::model::SecondaryMemberEnds::Supported([
                sepika_core::model::SecondaryMemberAnchor {
                    support: sepika_core::model::SupportMemberId::Primary(ElemId(4)),
                    position: 0.5,
                },
                sepika_core::model::SecondaryMemberAnchor {
                    support: sepika_core::model::SupportMemberId::Primary(ElemId(6)),
                    position: 0.5,
                },
            ]),
            section: Some(SectionId(2)),
            name: "B1".into(),
        }],
        floor_regions: vec![{
            let mut region = FloorRegion::new(
                FloorRegionId(0),
                vec![NodeId(4), NodeId(5), NodeId(6), NodeId(7)],
            );
            region.slab_ids.clear();
            region
        }],
        slabs: vec![],
        ..Default::default()
    };
    let mut rebar = model.materials[0].clone();
    rebar.id = MaterialId(1);
    rebar.category = MaterialCategory::Rebar;
    rebar.name = "SD345".into();
    rebar.young = 205000.0;
    rebar.density = 7.85e-9;
    rebar.fc = None;
    rebar.fy = Some(345.0);
    model.materials.push(rebar);
    for index in [0, 2] {
        model.sections[index].rebar_material = Some(MaterialId(1));
        model.sections[index].shear_rebar_material = Some(MaterialId(1));
        model.sections[index].shape = if index == 0 {
            Some(sepika_core::section_shape::SectionShape::RcColumnRect {
                b: 400.0,
                d: 600.0,
                rebar: sepika_core::section_shape::RcRectColumnRebar {
                    main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
                    x: vec![],
                    y: vec![],
                    cover: 40.0,
                    hoop: sepika_core::section_shape::RectColumnHoop {
                        dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                        pitch: 100.0,
                        legs_x: 2,
                        legs_y: 2,
                    },
                },
            })
        } else {
            Some(sepika_core::section_shape::SectionShape::RcBeamRect {
                b: 400.0,
                d: 600.0,
                rebar: sepika_core::section_shape::RcBeamRebar {
                    main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
                    top: vec![],
                    bottom: vec![],
                    cover: 40.0,
                    stirrup: sepika_core::section_shape::BeamStirrup {
                        dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                        pitch: 100.0,
                        legs: 2,
                    },
                },
            })
        };
    }
    for element in &mut model.elements {
        if element.section == Some(SectionId(2)) {
            element.end_offsets_mm = [[0.0, 0.0, -300.0]; 2];
        }
    }
    let mut secondary_section = model.sections[2].clone();
    secondary_section.id = SectionId(3);
    secondary_section.name = "RC400x600小梁".into();
    secondary_section.frame_use = Some(sepika_core::model::FrameSectionUse::Beam);
    model.sections.push(secondary_section);
    model.unassigned_beams[0].section = Some(SectionId(3));
    model.rebuild_floor_assignment_regions();
    let first = model
        .assign_enclosed_slab_to_matching_region(
            &[NodeId(4), NodeId(8), NodeId(9), NodeId(7)],
            plate.clone(),
        )
        .expect("左半分");
    let second = model
        .assign_enclosed_slab_to_matching_region(
            &[NodeId(8), NodeId(5), NodeId(6), NodeId(9)],
            plate,
        )
        .expect("右半分");
    model.floor_regions[0].slab_ids = vec![first, second];
    model.stories =
        sepika_load::story_gen::generate_stories_with_opts(&model, &[], false, model.mass_method)
            .unwrap()
            .stories;
    init_test_slab_placements(&mut model);
    model
        .validate()
        .expect("テストモデルは validate を通るはず");

    let mut app = App::default();
    app.load_model(model);
    app.sync_gravity_load_cases_action();

    let dl = app
        .core
        .model
        .load_cases
        .iter()
        .find(|lc| lc.name == DL_CASE_NAME)
        .expect("DLケースが作られるはず");

    let dl_total: f64 = dl
        .member
        .iter()
        .map(|m| match m.kind {
            MemberLoadKind::Distributed { a, b, w1, w2 } => (w1 + w2) / 2.0 * (b - a),
            MemberLoadKind::Point { p, .. } => p,
        })
        .sum::<f64>()
        + dl.nodal.iter().map(|nl| -nl.values[2]).sum::<f64>();
    let (sw_nodal, sw_member) = sepika_load::self_weight::self_weight_case_content(
        &app.core.model,
        &sepika_core::model::LoadCfg::default(),
    )
    .unwrap();
    let sw_total: f64 = sw_member
        .iter()
        .map(|m| match m.kind {
            MemberLoadKind::Distributed { a, b, w1, w2 } => (w1 + w2) / 2.0 * (b - a),
            MemberLoadKind::Point { p, .. } => p,
        })
        .sum::<f64>()
        + sw_nodal.iter().map(|nl| -nl.values[2]).sum::<f64>();
    // 内法 5.6 m の小梁。床板と重なる 150 mm を除くと 400×450 mm。
    let sw_total = sw_total + 400. * 450. * 5600. * 2.4e-9 * 9806.65;
    let slab_area = 8000.0 * 6000.0;
    let slab_w: f64 = app
        .core
        .model
        .slabs
        .iter()
        .map(|sl| app.core.model.slab_dead_intensity(sl))
        .next()
        .expect("スラブがある");
    let slab_dl = slab_w * slab_area;
    assert!(
        (dl_total - (slab_dl + sw_total)).abs() < 1e-6 * (slab_dl + sw_total),
        "DL 合計 {dl_total} = スラブ {slab_dl} + 自重 {sw_total} のはず（荷重を捨てない）"
    );

    let point_on_girder = dl
        .member
        .iter()
        .filter(|m| m.elem == ElemId(4))
        .find_map(|m| match m.kind {
            MemberLoadKind::Point { a, p } => Some((a, p)),
            _ => None,
        })
        .expect("大梁 y=0 に小梁反力の中間集中荷重（CMQ）が載るはず");
    assert!(
        (point_on_girder.0 - 4000.0).abs() < 1.0,
        "集中荷重位置はスパン中央 4000mm のはず: {}",
        point_on_girder.0
    );
    assert!(point_on_girder.1 > 0.0);

    assert!(
        dl.nodal
            .iter()
            .all(|nl| nl.node != NodeId(8) && nl.node != NodeId(9)),
        "小梁支持節点への節点荷重は大梁の集中荷重へ変換されるはず"
    );

    let dl_id = dl.id;
    app.run_linear_static(dl_id);
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    assert!(app
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .statics
        .iter()
        .any(|(key, _)| *key == StaticCaseKey::User(dl_id)));
}

#[test]
fn test_run_diagnostics_flags_missing_support() {
    let mut app = App::default();
    app.run_diagnostics();
    assert!(app
        .core
        .scoped
        .diagnostics
        .iter()
        .any(|d| d.severity == DiagSeverity::Error && d.message.contains("支点")));
}

#[test]
fn test_run_diagnostics_flags_unassigned_section_and_material() {
    /// Error 本文に含まれる語と、健全なモデルへその不備を仕込む手続き。
    type BreakCase = (&'static str, fn(&mut sepika_core::model::Model));

    let cases: [BreakCase; 2] = [
        ("断面", |m| m.elements[0].section = None),
        ("材料", |m| {
            let sid = m.elements[0].section.expect("断面は割り当て済み");
            m.sections[sid.index()].material = None;
        }),
    ];

    for (needle, break_it) in cases {
        let mut model = crate::sample::portal_frame();
        let target_id = model.elements[0].id;
        break_it(&mut model);

        let mut app = App::default();
        app.load_model(model);
        app.run_diagnostics();

        let diag = app
            .core
            .scoped
            .diagnostics
            .iter()
            .find(|d| matches!(d.target, Some(DiagTarget::Member(id)) if id == target_id))
            .unwrap_or_else(|| panic!("{needle}未割当の Error が出るはず"));
        assert_eq!(diag.severity, DiagSeverity::Error);
        assert!(diag.message.contains(needle), "{needle}: {}", diag.message);
    }
}

#[test]
fn test_diagnostics_errors_agree_with_analysis_precheck() {
    /// 不備の名前と、健全なモデルへそれを仕込む手続き。
    type BreakCase = (&'static str, fn(&mut sepika_core::model::Model));

    let broken: [BreakCase; 6] = [
        ("断面未割当", |m| m.elements[0].section = None),
        ("材料未割当", |m| {
            let sid = m.elements[0].section.expect("断面は割り当て済み");
            m.sections[sid.index()].material = None;
        }),
        ("As=0", |m| {
            m.sections[0].as_y = 0.0;
            m.sections[0].as_z = 0.0;
        }),
        ("支点なし", |m| {
            for n in &mut m.nodes {
                n.restraint = sepika_core::dof::Dof6Mask::FREE;
            }
        }),
        ("ID と配列添字の不一致", |m| {
            m.elements[0].id = sepika_core::ids::ElemId(99)
        }),
        ("存在しない節点への参照", |m| {
            m.elements[0].nodes[0] = sepika_core::ids::NodeId(99)
        }),
    ];

    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.run_diagnostics();
    assert_eq!(
        app.diagnostics_counts().0,
        0,
        "健全なモデルで Error: {:?}",
        app.core.scoped.diagnostics
    );
    assert!(sepika_solver::statics::analysis::Analysis::prepare(&app.core.model).is_ok());

    for (name, break_it) in broken {
        let mut model = crate::sample::portal_frame();
        break_it(&mut model);
        let mut app = App::default();
        app.load_model(model);
        app.run_diagnostics();
        assert!(
            app.diagnostics_counts().0 > 0,
            "{name}: 解析が止まるのに診断が Error を出していない"
        );
        assert!(
            sepika_solver::statics::analysis::Analysis::prepare(&app.core.model).is_err(),
            "{name}: 診断が Error を出したのに解析前チェックが通った"
        );
    }
}

#[test]
fn test_run_preparation_refreshes_diagnostics_even_if_not_stale() {
    let mut model = crate::sample::portal_frame();
    model.elements[0].section = None;
    let mut app = App::default();
    app.load_model(model);
    app.run_diagnostics();
    assert!(app.diagnostics_counts().0 > 0);
    app.core.scoped.diagnostics.clear();
    app.core.scoped.staleness.diagnostics_stale = false;
    app.run_preparation();
    assert!(
        app.diagnostics_counts().0 > 0,
        "準備計算後も診断件数が空のまま: {:?}",
        app.core.scoped.diagnostics
    );
}

#[test]
fn test_run_diagnostics_ignores_generated_panel_zones() {
    use sepika_core::model::ElementKind;

    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.ensure_preparation();

    let panels: Vec<_> = app
        .core
        .model
        .elements
        .iter()
        .filter(|e| e.kind == ElementKind::PanelZone)
        .map(|e| e.id)
        .collect();
    assert!(
        !panels.is_empty(),
        "S 造の門型ラーメンでは柱頭に仕口パネルが生成されるはず"
    );

    for id in panels {
        assert!(
            !app.core
                .scoped
                .diagnostics
                .iter()
                .any(|d| d.target == Some(DiagTarget::Member(id))),
            "仕口パネル #{} が診断に上がっている",
            id.0
        );
    }
    assert!(
        !app.core
            .scoped
            .diagnostics
            .iter()
            .any(|d| d.message.contains("未割当")),
        "断面がすべて割り当たったモデルで未割当警告が出ている: {:?}",
        app.core.scoped.diagnostics
    );
}

#[test]
fn test_mark_edited_marks_preparation_and_diagnostics_stale() {
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.run_diagnostics();
    assert!(!app.core.scoped.staleness.diagnostics_stale);
    app.run_preparation();
    assert!(!app.core.scoped.staleness.preparation_stale);

    app.core.scoped.staleness.mark_edited();
    assert!(app.core.scoped.staleness.diagnostics_stale);
    assert!(app.core.scoped.staleness.preparation_stale);

    app.run_preparation();
    assert!(!app.core.scoped.staleness.preparation_stale);
}

#[test]
fn test_rigid_floor_beam_has_forces_and_checks() {
    use sepika_core::model::Constraint;

    let mut model = aligned_portal_frame();
    model.elements[ElemId(1).index()].force_regime =
        sepika_core::model::ForceRegime::ConcentratedSpring;
    model.constraints.push(Constraint::rigid_diaphragm(
        sepika_core::ids::StoryId(1),
        NodeId(1),
        vec![NodeId(2)],
    ));
    model.stories[1].node_ids = vec![NodeId(1), NodeId(2)];

    let mut app = App::default();
    app.load_model(model);
    app.run_linear_static(LoadCaseId(0));
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );

    let results = app.core.scoped.results.as_ref().expect("解析結果");
    let beam_forces = results.statics[0]
        .1
        .member_forces
        .iter()
        .find(|(id, _)| *id == ElemId(1))
        .map(|(_, mf)| mf)
        .expect("剛床に載る梁の部材内力が回収されていない");
    let m_max = beam_forces
        .at
        .iter()
        .map(|(_, f)| f[5].abs())
        .fold(0.0_f64, f64::max);
    assert!(m_max > 1.0, "梁の曲げが 0 のまま: {m_max}");

    let beam_checks = results
        .member_checks
        .iter()
        .find(|m| m.elem == ElemId(1))
        .expect("剛床に載る梁の検定結果が生成されていない");
    assert!(
        !beam_checks.positions.is_empty(),
        "梁の検定位置が空（検定比図で無着色になる）"
    );
}

#[test]
fn test_run_preparation_populates_result() {
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    assert!(app.core.scoped.preparation.is_none(), "読込直後は未実行");
    assert!(app.core.scoped.staleness.preparation_stale);

    app.run_preparation();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    assert!(
        !app.core.scoped.staleness.preparation_stale,
        "実行後は最新化される"
    );

    let prep = app
        .core
        .scoped
        .preparation
        .as_ref()
        .expect("準備計算の結果があるはず");
    use sepika_core::model::StoryStructure;

    assert_eq!(app.core.model.stories.len(), 2);
    assert_eq!(app.core.model.stories[1].structure, StoryStructure::S);
    assert_eq!(prep.stories.len(), 1, "分布表の単位は層");
    let story = &prep.stories[0];
    assert!(story.weight > 0.0, "地震用重量が算定される");
    assert_eq!(story.cumulative_weight, story.weight, "最上層の ΣWj = Wi");
    assert!((story.height - 3500.0).abs() < 1e-6, "{}", story.height);

    assert_eq!(prep.summary.n_nodes, app.core.model.nodes.len());
    assert_eq!(prep.summary.n_supports, 2, "柱脚 2 点が固定");
    assert!((prep.summary.height_mm - 3500.0).abs() < 1e-6);
    assert!(prep.summary.total_seismic_weight > 0.0);

    let sm = prep
        .seismic
        .as_ref()
        .unwrap_or_else(|| panic!("Ai 分布: {:?}", prep.seismic_note));
    assert_eq!(sm.rows.len(), 1);
    assert!((sm.rows[0].alpha - 1.0).abs() < 1e-9);
    assert!((sm.rows[0].ai - 1.0).abs() < 1e-9);
    assert!(sm.rows[0].ci > 0.0 && sm.rows[0].qi > 0.0);
    assert!((sm.rows[0].pi - sm.rows[0].qi).abs() < 1e-9);
    assert!((sm.base_shear - sm.rows[0].qi).abs() < 1e-9);
    assert!(!sm.clamped_negative_pi);
    let mut snapshot = prep.clone();
    snapshot.summary.total_seismic_weight = 100_000.0;
    snapshot.seismic.as_mut().unwrap().base_shear = 25_000.0;
    assert_eq!(snapshot.base_shear_coefficient(), Some(0.25));
    snapshot.summary.total_seismic_weight = 0.0;
    assert_eq!(snapshot.base_shear_coefficient(), None);
    snapshot.summary.total_seismic_weight = 100_000.0;
    snapshot.seismic = None;
    assert_eq!(snapshot.base_shear_coefficient(), None);

    let dl = prep
        .load_cases
        .iter()
        .find(|r| r.name == sepika_core::model::DL_CASE_NAME)
        .expect("DL ケースが同期されるはず");
    assert!(dl.sum_force[2] < 0.0, "{:?}", dl.sum_force);
}

#[test]
fn test_preparation_ai_matches_synced_seismic_case() {
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.run_preparation();

    let sm = app
        .core
        .scoped
        .preparation
        .as_ref()
        .unwrap()
        .seismic
        .as_ref()
        .expect("Ai 分布");
    let sum_pi: f64 = sm.rows.iter().map(|r| r.pi).sum();

    let ex = app
        .core
        .model
        .load_cases
        .iter()
        .find(|lc| lc.name == sepika_core::model::EX_CASE_NAME)
        .expect("EX ケースが同期されるはず");
    let sum_fx: f64 = ex.nodal.iter().map(|n| n.values[0]).sum();
    assert!(
        (sum_pi - sum_fx).abs() < 1e-6 * sum_pi.abs().max(1.0),
        "ΣPi={} vs ΣFx={}",
        sum_pi,
        sum_fx
    );
}

#[test]
fn test_preparation_generates_panel_zones() {
    use sepika_core::model::{ElementKind, PanelZoneMode};

    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    assert!(
        app.core.model.panel_zone.is_enabled(),
        "仕口パネルのモデル化は既定でオン"
    );
    app.run_preparation();

    let n_panels = app
        .core
        .model
        .elements
        .iter()
        .filter(|e| e.kind == ElementKind::PanelZone)
        .count();
    assert!(n_panels > 0, "S 造の柱梁接合部にパネルが生成される");

    let prep = app.core.scoped.preparation.as_ref().unwrap();
    assert!(prep.panel_modeling_enabled);
    assert_eq!(prep.panels.len(), n_panels, "一覧と生成数が一致する");
    for p in &prep.panels {
        for direction in 0..2 {
            assert!(
                p.dc[direction] > 0.0 && p.db[direction] > 0.0 && p.tp[direction] > 0.0,
                "両方向の諸元が解決されている"
            );
            assert!(p.k_panel[direction] > 0.0, "各方向の初期せん断剛性が正");
        }
    }
    let dofmap = sepika_core::dof::DofMap::build(&app.core.model);
    let panel_nodes: Vec<usize> = app
        .core
        .model
        .elements
        .iter()
        .filter(|e| e.kind == ElementKind::PanelZone)
        .map(|e| e.nodes[0].index())
        .collect();
    for ni in &panel_nodes {
        assert!(dofmap.has_panel_dof(*ni), "節点 {ni} にパネル自由度");
    }

    app.core.model.panel_zone = PanelZoneMode::None;
    app.run_preparation();
    assert!(!app
        .core
        .model
        .elements
        .iter()
        .any(|e| e.kind == ElementKind::PanelZone));
    assert!(app
        .core
        .scoped
        .preparation
        .as_ref()
        .unwrap()
        .panels
        .is_empty());
    app.core
        .model
        .validate()
        .expect("配列添字 == ElemId が保たれる");
}

#[test]
fn test_preparation_lists_rigid_zones() {
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.run_preparation();

    let prep = app.core.scoped.preparation.as_ref().unwrap();
    let n_beams = app
        .core
        .model
        .elements
        .iter()
        .filter(|e| e.kind == sepika_core::model::ElementKind::Beam)
        .count();
    assert_eq!(
        prep.rigid_zone_candidates, n_beams,
        "剛域の候補は梁要素（線材）"
    );
    assert!(
        !prep.rigid_zones.is_empty(),
        "柱梁が直交接続するのでフェース距離が付く"
    );
    assert!(
        prep.rigid_zones
            .iter()
            .any(|r| r.face_i > 0.0 || r.face_j > 0.0),
        "フェース距離が算定されるはず"
    );
    for r in &prep.rigid_zones {
        assert!(r.length > 0.0);
        let arm_i = r.zone_i.max(r.panel_offset_i);
        let arm_j = r.zone_j.max(r.panel_offset_j);
        assert!((r.clear_length - (r.length - arm_i - arm_j)).abs() < 1e-9);
        assert!((r.ratio - (arm_i + arm_j) / r.length).abs() < 1e-12);
        let elem = app
            .core
            .model
            .elements
            .iter()
            .find(|e| e.id == r.elem)
            .expect("部材");
        assert_eq!(elem.rigid_zone.length_i, r.zone_i);
        assert_eq!(elem.rigid_zone.length_j, r.zone_j);
        assert_eq!(elem.rigid_zone.panel_offset_i, r.panel_offset_i);
        assert_eq!(elem.rigid_zone.panel_offset_j, r.panel_offset_j);
    }
}

#[test]
fn test_preparation_without_stories_reports_notes() {
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.core.model.stories.clear();
    app.run_linear_static(LoadCaseId(0));

    let prep = app
        .core
        .scoped
        .preparation
        .as_ref()
        .expect("解析前に準備計算が走る");
    assert!(prep.stories.is_empty());
    assert!(prep.seismic.is_none());
    assert!(prep.seismic_note.as_ref().unwrap().contains("階"));
    assert!(!prep.rigid_zones.is_empty());
    assert!(!prep.load_cases.is_empty());
}

#[test]
fn test_analysis_ensures_preparation_without_generating_stories() {
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.core.model.stories.clear();
    assert!(app.core.scoped.staleness.preparation_stale);

    app.run_linear_static(LoadCaseId(0));
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    assert!(
        !app.core.scoped.staleness.preparation_stale,
        "解析前に準備計算が走る"
    );
    assert!(app.core.scoped.preparation.is_some());
    assert!(app.core.model.stories.is_empty(), "階は自動生成しない");
}

#[test]
fn test_preparation_semiprecise_without_eigen_reports_note() {
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.generate_stories_action();
    app.core.analysis_cfg.ai_mode = AiMode::SemiPrecise;
    app.core.scoped.staleness.mark_edited();
    app.run_preparation();

    let prep = app.core.scoped.preparation.as_ref().unwrap();
    assert!(prep.seismic.is_none());
    assert!(
        prep.seismic_note.as_ref().unwrap().contains("固有値解析"),
        "{:?}",
        prep.seismic_note
    );

    app.run_eigen(3);
    assert!(app.design_seismic_period().unwrap() > 0.0);
    app.run_preparation();
    let prep = app.core.scoped.preparation.as_ref().unwrap();
    assert!(prep.seismic.is_none());
    assert!(prep.seismic_note.as_ref().unwrap().contains("未対応"));
}

#[test]
fn test_load_model_resets_preparation() {
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.run_preparation();
    assert!(app.core.scoped.preparation.is_some());

    app.load_model(crate::sample::portal_frame());
    assert!(app.core.scoped.preparation.is_none());
    assert!(app.core.scoped.diagnostics.is_empty());
    assert!(app.core.scoped.staleness.preparation_stale);
}

#[test]
#[allow(clippy::field_reassign_with_default)]
fn test_set_wave_library_selection_clears_hash_only_on_change() {
    let mut app = App::default();
    app.core.scoped.wave_library_selection = Some("a.csv".to_string());
    app.core.scoped.wave_library_selected_sha256 = Some("hash_a".to_string());

    app.set_wave_library_selection(Some("a.csv".to_string()));
    assert_eq!(
        app.core.scoped.wave_library_selected_sha256.as_deref(),
        Some("hash_a")
    );

    app.set_wave_library_selection(Some("b.csv".to_string()));
    assert_eq!(
        app.core.scoped.wave_library_selection.as_deref(),
        Some("b.csv")
    );
    assert!(app.core.scoped.wave_library_selected_sha256.is_none());
}

#[test]
fn test_open_legacy_project_without_analysis_settings_syncs_mass_method() {
    use sepika_core::model::MassMethod;

    let dir = test_tmp();
    let path = dir.join("sepika_legacy_mass_method_test.ovika");
    let _ = std::fs::remove_file(&path);

    let mut model = crate::sample::portal_frame();
    model.mass_method = MassMethod::LumpedOnly;
    sepika_io::ovika::save_ovika(&path, &model, sepika_io::ovika::OvikaExtras::default())
        .expect(".ovika の保存");

    let mut reopened = App::default();
    assert_eq!(
        reopened.core.analysis_cfg.mass_method,
        MassMethod::CorrectedLumped,
        "既定値（前提の確認）"
    );
    reopened.open_project_from(path.clone());
    assert!(
        reopened.core.scoped.last_error.is_none(),
        "{:?}",
        reopened.core.scoped.last_error
    );
    assert_eq!(
        reopened.core.analysis_cfg.mass_method,
        MassMethod::LumpedOnly,
        "analysis_settings を持たない形式でも mass_method はモデル側に同期されるはず"
    );

    let _ = std::fs::remove_file(&path);
}

#[test]
fn test_preparation_csv_includes_story_ai_load_and_section_tables() {
    let mut app = App::default();
    assert!(
        crate::summary::build_preparation_csv(&app).is_empty(),
        "未実行なら空"
    );

    app.load_model(crate::sample::portal_frame());
    app.run_preparation();
    let csv = crate::summary::build_preparation_csv(&app);
    for section in [
        "[建物概要]",
        "[階の分布]",
        "[地震力 (Ai分布)]",
        "[剛域]",
        "[荷重集計]",
    ] {
        assert!(csv.contains(section), "{section} がない:\n{csv}");
    }
    assert!(csv.contains("階,Wi[kN],ΣWj[kN],αi,Ai,Ci,Qi[kN],Pi[kN],種別"));
    assert!(csv.contains("[断面性能]"), "{csv}");
    assert!(csv.contains("[幅厚比・部材ランク]"), "{csv}");
    assert!(csv.contains("H 形鋼"), "{csv}");
}

#[test]
fn test_prep_sections_count_slab_reference() {
    use sepika_core::ids::SectionId;
    use sepika_core::model::DistributionMethod;

    let mut model = make_square_slab_test_model();
    set_floor_test_self_weight_geometry(&mut model);
    let slab_sec = SectionId(model.sections.len() as u32);
    model.sections.push(sepika_core::model::Section {
        frame_use: Some(sepika_core::model::FrameSectionUse::Slab),
        ..sepika_core::section_shape::SectionShape::RcSlab { thickness: 150.0 }
            .to_section(slab_sec, "S15".into())
    });
    model.slabs[0].plate = SlabPlate {
        datum: Default::default(),
        fixed_reinforcement: None,
        top_reinforcement: None,
        section: Some(slab_sec),
        loads: Vec::new(),
        usage: None,
        method: DistributionMethod::TriTrapezoid,
        one_way: None,
    };
    assign_massless_slab_sections(&mut model);
    assert!(model.validate().is_ok(), "{:?}", model.validate());

    model.stories.clear();
    init_test_slab_placements(&mut model);
    model.constraints.clear();
    let mut app = App {
        core: AppCore {
            model,
            ..Default::default()
        },
        ..App::default()
    };
    app.ensure_preparation();
    let row = app
        .core
        .scoped
        .preparation
        .as_ref()
        .expect("準備計算")
        .sections
        .iter()
        .find(|r| r.name == "S15")
        .expect("スラブ断面の行");
    assert_eq!(row.n_elements, 1, "床 1 枚が使用として数えられる");
}

#[test]
fn test_preparation_lists_section_properties() {
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.run_preparation();

    let prep = app.core.scoped.preparation.as_ref().unwrap();
    assert_eq!(prep.sections.len(), app.core.model.sections.len());
    for (row, sec) in prep.sections.iter().zip(app.core.model.sections.iter()) {
        assert_eq!(row.section, sec.id);
        assert_eq!(row.area, Some(sec.area));
        assert_eq!(row.iy, Some(sec.iy));
        assert_eq!(row.iz, Some(sec.iz));
        assert_eq!(row.j, sec.resolved_j().ok());
        assert!(row.shape_label.is_some(), "形状定義を持つ断面");
        assert!(row.n_elements > 0, "サンプルは全断面が使われている");
        assert!((row.ry.unwrap() - (sec.iy / sec.area).sqrt()).abs() < 1e-9);
        assert!((row.rz.unwrap() - (sec.iz / sec.area).sqrt()).abs() < 1e-9);
        assert_eq!(row.material.as_deref(), Some("SN400B"));
    }
    assert_eq!(prep.sections[0].n_elements, 2);
    assert_eq!(prep.sections[1].n_elements, 1);
}

#[test]
fn test_preparation_lists_width_thickness() {
    use sepika_design_jp::secondary::width_thickness::{s_member_rank_by_kihon, SteelMemberUse};

    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.run_preparation();

    let prep = app.core.scoped.preparation.as_ref().unwrap();
    assert_eq!(prep.width_thickness.len(), 2, "{:?}", prep.width_thickness);

    let col = prep
        .width_thickness
        .iter()
        .find(|r| r.member_use == SteelMemberUse::Column)
        .expect("柱の行");
    assert_eq!(col.n_elements, 2);
    assert_eq!(col.material, "SN400B");
    assert!(col.max_ratio.is_some());
    assert!(col.rank.is_some());

    let beam = prep
        .width_thickness
        .iter()
        .find(|r| r.member_use == SteelMemberUse::Beam)
        .expect("梁の行");
    assert_eq!(beam.n_elements, 1);
    let shape = app.core.model.sections[1].shape.as_ref().unwrap();
    assert_eq!(
        beam.rank,
        s_member_rank_by_kihon(shape, SteelMemberUse::Beam, "SN400B").ok()
    );
}

#[test]
fn test_preparation_persisted_in_project_file() {
    let dir = test_tmp();
    let path = dir.join("sepika_prep_persist_test.ovika");
    let _ = std::fs::remove_file(&path);

    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.run_preparation();
    let saved = app.core.scoped.preparation.as_ref().unwrap();
    let saved_base_shear = saved.seismic.as_ref().unwrap().base_shear;
    let saved_stories = saved.stories.len();
    let saved_sections = saved.sections.len();
    app.save_project_to(path.clone());
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );

    let mut reopened = App::default();
    reopened.open_project_from(path.clone());
    assert!(
        reopened.core.scoped.last_error.is_none(),
        "{:?}",
        reopened.core.scoped.last_error
    );

    let restored = reopened
        .core
        .scoped
        .preparation
        .as_ref()
        .expect("準備計算の結果が復元されるはず");
    assert_eq!(restored.stories.len(), saved_stories);
    assert_eq!(restored.sections.len(), saved_sections);
    assert!(
        (restored.seismic.as_ref().unwrap().base_shear - saved_base_shear).abs() < 1e-9,
        "基部せん断力が一致しない"
    );
    assert!(
        !reopened.core.scoped.staleness.preparation_stale,
        "復元できたら実行済み扱いにする"
    );

    app.core
        .scoped
        .preparation
        .as_mut()
        .unwrap()
        .analysis_contract_version = sepika_core::result_contract::ANALYSIS_CONTRACT_VERSION - 1;
    app.save_project_to(path.clone());
    assert!(app.core.scoped.last_error.is_none());
    let mut old = App::default();
    old.open_project_from(path.clone());
    assert!(old.core.scoped.last_error.is_none());
    assert!(old.core.scoped.preparation.is_none());
    assert!(old.core.scoped.staleness.preparation_stale);
    assert!(old
        .core
        .scoped
        .last_notice
        .as_deref()
        .is_some_and(|message| {
            message.contains("保存された準備計算の計算契約版が異なります")
        }));
    let _ = std::fs::remove_file(&path);
}

#[test]
fn test_stale_preparation_not_persisted() {
    let dir = test_tmp();
    let path = dir.join("sepika_prep_stale_test.ovika");
    let _ = std::fs::remove_file(&path);

    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.run_preparation();
    app.core.scoped.staleness.mark_edited();
    app.save_project_to(path.clone());
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );

    let mut reopened = App::default();
    reopened.open_project_from(path.clone());
    assert!(
        reopened.core.scoped.last_error.is_none(),
        "{:?}",
        reopened.core.scoped.last_error
    );
    assert!(reopened.core.scoped.preparation.is_none());
    assert!(reopened.core.scoped.staleness.preparation_stale);

    let _ = std::fs::remove_file(&path);
}

#[test]
fn test_results_persisted_in_project_file() {
    let dir = test_tmp();
    let path = dir.join("sepika_results_persist_test.ovika");
    let _ = std::fs::remove_file(&path);

    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.generate_stories_action();
    app.run_linear_static(LoadCaseId(0));
    app.run_eigen(3);
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );

    let saved = app.core.scoped.results.as_ref().unwrap();
    let saved_disp = saved.statics[0].1.disp.clone();
    let saved_period = saved.modal.as_ref().unwrap().period.clone();
    let saved_checks = saved.member_checks.len();
    let saved_key = app.core.scoped.last_static;
    assert!(!app.core.scoped.staleness.results_stale);

    app.save_project_to(path.clone());
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );

    let mut reopened = App::default();
    reopened.open_project_from(path.clone());
    assert!(
        reopened.core.scoped.last_error.is_none(),
        "{:?}",
        reopened.core.scoped.last_error
    );

    let restored = reopened
        .core
        .scoped
        .results
        .as_ref()
        .expect("解析結果が復元されるはず");
    assert_eq!(restored.statics[0].1.disp, saved_disp);
    assert_eq!(restored.modal.as_ref().unwrap().period, saved_period);
    assert_eq!(restored.member_checks.len(), saved_checks);
    assert_eq!(reopened.core.scoped.last_static, saved_key);
    assert!(!reopened.core.scoped.staleness.results_stale);
    assert!(!reopened.core.scoped.staleness.design_stale);
    assert!(reopened.core.scoped.staleness.last_run.is_some());

    let _ = std::fs::remove_file(&path);
}

#[test]
fn test_stale_results_not_persisted() {
    let dir = test_tmp();
    let path = dir.join("sepika_results_stale_test.ovika");
    let _ = std::fs::remove_file(&path);

    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.run_linear_static(LoadCaseId(0));
    app.core.scoped.staleness.mark_edited();
    app.save_project_to(path.clone());
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );

    let mut reopened = App::default();
    reopened.open_project_from(path.clone());
    assert!(
        reopened.core.scoped.last_error.is_none(),
        "{:?}",
        reopened.core.scoped.last_error
    );
    assert!(reopened.core.scoped.results.is_none());
    assert_eq!(reopened.core.scoped.last_static, None);

    let _ = std::fs::remove_file(&path);
}

#[test]
fn test_needs_recording_confirm_threshold() {
    use super::actions::{needs_recording_confirm, SAVE_RECORDING_CONFIRM_BYTES};
    let th = SAVE_RECORDING_CONFIRM_BYTES;
    assert!(!needs_recording_confirm(th, true), "閾値ちょうどは確認不要");
    assert!(
        needs_recording_confirm(th + 1, true),
        "閾値超過+記録ありは確認"
    );
    assert!(
        !needs_recording_confirm(th + 1, false),
        "記録なしはサイズ超過でも確認不要(そのまま保存)"
    );
    assert!(!needs_recording_confirm(0, true));
}

#[test]
fn test_preparation_lists_no_torsion_skip_for_portal_frame() {
    use sepika_core::model::GirderTorsionMode;
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    assert_eq!(
        app.core.model.girder_torsion,
        GirderTorsionMode::ReleaseIEnd,
        "既定は i 端ねじれ解放"
    );
    app.run_preparation();
    let prep = app
        .core
        .scoped
        .preparation
        .as_ref()
        .expect("準備計算の結果");
    assert!(prep.torsion_release_enabled);
    assert!(
        prep.torsion_skipped.is_empty(),
        "柱脚固定・柱頭に梁が付く門型ラーメンは全部材が解放されるはず: {:?}",
        prep.torsion_skipped
            .iter()
            .map(|r| r.elem.0)
            .collect::<Vec<_>>()
    );
}

#[test]
fn test_preparation_lists_torsion_skip_for_unrestrained_column_base() {
    let mut app = App::default();
    let mut model = crate::sample::portal_frame();
    for n in model.nodes.iter_mut().take(2) {
        n.restraint = sepika_core::dof::Dof6Mask::PINNED;
    }
    app.load_model(model);
    app.run_preparation();
    let prep = app
        .core
        .scoped
        .preparation
        .as_ref()
        .expect("準備計算の結果");
    let ids: Vec<u32> = prep.torsion_skipped.iter().map(|r| r.elem.0).collect();
    assert_eq!(ids, vec![0, 1], "柱 2 本が対象外になるはず: {ids:?}");
}

#[test]
fn test_preparation_torsion_disabled_reports_no_rows() {
    use sepika_core::model::GirderTorsionMode;
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.core.scoped.undo.run(
        &mut app.core.model,
        Box::new(sepika_edit::SetGirderTorsion {
            mode: GirderTorsionMode::Keep,
        }),
    );
    assert_eq!(app.core.model.girder_torsion, GirderTorsionMode::Keep);
    // 準備計算を先に実行すると、取り消し対象が別のコマンドに変わる。
    app.core.scoped.undo.undo(&mut app.core.model);
    assert_eq!(
        app.core.model.girder_torsion,
        GirderTorsionMode::ReleaseIEnd
    );
    app.core.scoped.undo.redo(&mut app.core.model);
    assert_eq!(app.core.model.girder_torsion, GirderTorsionMode::Keep);

    app.run_preparation();
    let prep = app
        .core
        .scoped
        .preparation
        .as_ref()
        .expect("準備計算の結果");
    assert!(!prep.torsion_release_enabled);
    assert!(prep.torsion_skipped.is_empty());
}

#[test]
fn test_generate_axes_action_does_not_stale_results() {
    use sepika_core::dof::Dof6Mask;
    use sepika_core::ids::NodeId;
    use sepika_core::model::{
        ElementData, ElementKind, EndCondition, ForceRegime, LocalAxis, Node,
    };
    use smallvec::SmallVec;

    let mut app = App::default();
    for (i, x) in [0.0f64, 6000.0].iter().enumerate() {
        let base = (i * 2) as u32;
        for (k, z) in [0.0f64, 3000.0].iter().enumerate() {
            app.core.model.nodes.push(Node {
                id: NodeId(base + k as u32),
                coord: [*x, 0.0, *z],
                restraint: Dof6Mask::FREE,
                mass: None,
                story: None,
                support_spring: None,
            });
        }
        let mut nodes: SmallVec<[NodeId; 8]> = SmallVec::new();
        nodes.push(NodeId(base));
        nodes.push(NodeId(base + 1));
        app.core.model.elements.push(ElementData {
            id: ElemId(i as u32),
            kind: ElementKind::Beam,
            nodes,
            section: None,
            local_axis: LocalAxis {
                ref_vector: [1.0, 0.0, 0.0],
            },
            end_cond: [EndCondition::Fixed; 2],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        });
    }

    app.core.scoped.staleness.mark_fresh();
    app.core.scoped.staleness.preparation_stale = false;
    app.core.scoped.staleness.diagnostics_stale = false;
    app.core.scoped.staleness.unsaved_changes = false;

    app.generate_axes_action();

    let x = app.core.model.axes.iter().find(|g| g.name == "X").unwrap();
    assert_eq!(
        x.axes.iter().map(|a| a.name.as_str()).collect::<Vec<_>>(),
        vec!["X1", "X2"]
    );
    assert_eq!(x.axes[0].distance, Some(0.0));
    assert_eq!(x.axes[1].distance, Some(6000.0));
    let y = app.core.model.axes.iter().find(|g| g.name == "Y").unwrap();
    assert_eq!(y.axes.len(), 1);

    assert!(
        !app.core.scoped.staleness.results_stale,
        "解析結果は有効なまま"
    );
    assert!(
        !app.core.scoped.staleness.design_stale,
        "設計結果は有効なまま"
    );
    assert!(
        !app.core.scoped.staleness.preparation_stale,
        "準備計算は有効なまま"
    );
    assert!(
        !app.core.scoped.staleness.diagnostics_stale,
        "診断は有効なまま"
    );
    assert!(
        app.core.scoped.staleness.unsaved_changes,
        "保存は必要になる"
    );

    let before = app.core.model.axes.clone();
    app.generate_axes_action();
    assert_eq!(app.core.model.axes, before);

    assert!(app.apply_model_edit(Box::new(sepika_edit::RenameAxis {
        group: 0,
        axis: 0,
        name: "変更".to_string(),
    })));
    assert!(!app.core.scoped.staleness.results_stale);
    app.undo_action();
    assert_eq!(app.core.model.axes, before);
    assert!(!app.core.scoped.staleness.design_stale);
    app.undo_action();
    assert!(!app.core.scoped.staleness.results_stale);
    assert!(app.core.model.axes.is_empty());
    assert!(
        app.core.model.validate().is_ok(),
        "{:?}",
        app.core.model.validate()
    );
}

#[test]
fn rigid_zone_edit_and_undo_invalidate_preparation_and_results() {
    let mut app = App::default();
    let enabled = app.core.model.stress_cfg.consider_rigid_zones;
    let walls = app.core.model.stress_cfg.rigid_zone_consider_walls;
    app.core.scoped.staleness.mark_fresh();
    app.core.scoped.staleness.preparation_stale = false;
    assert!(app.apply_model_edit(Box::new(sepika_edit::SetRigidZones {
        enabled: !enabled,
        consider_walls: !walls,
        full_span_girder_loads: true,
    })));
    assert!(app.core.scoped.staleness.preparation_stale);
    assert!(app.core.scoped.staleness.results_stale);
    app.core.scoped.staleness.mark_fresh();
    app.undo_action();
    assert!(app.core.scoped.staleness.results_stale);
    assert_eq!(app.core.model.stress_cfg.consider_rigid_zones, enabled);
    assert_eq!(app.core.model.stress_cfg.rigid_zone_consider_walls, walls);
    assert!(!app.core.model.stress_cfg.full_span_girder_loads);
}

#[test]
fn test_time_history_apply_clears_stale() {
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.core.analysis_cfg.th_duration = 1.0;
    app.core.scoped.staleness.mark_edited();
    assert!(app.core.scoped.staleness.results_stale);
    assert!(
        app.core.scoped.staleness.design_stale,
        "モデル編集では設計結果も stale になるべき"
    );
    app.run_time_history_sample();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    assert!(
        !app.core.scoped.staleness.results_stale,
        "時刻歴の完了後は stale が解消されるべき"
    );
    assert!(
        app.core.scoped.staleness.design_stale,
        "時刻歴の完了は未再計算の検定を認定しない"
    );
    assert!(
        app.core.scoped.staleness.last_run.is_some(),
        "時刻歴の完了で最終実行時刻が記録されるべき"
    );
}

#[test]
fn test_time_history_and_pushover_run_preparation() {
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.core.analysis_cfg.th_duration = 0.5;
    assert!(
        app.core.scoped.staleness.preparation_stale,
        "読込直後は準備計算が未実行のはず"
    );
    app.run_time_history_sample();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    assert!(
        !app.core.scoped.staleness.preparation_stale,
        "時刻歴の実行で準備計算が走るべき"
    );

    app.core.scoped.staleness.mark_edited();
    assert!(app.core.scoped.staleness.preparation_stale);
    app.run_pushover();
    select_holding_points(&mut app);
    assert!(
        !app.core.scoped.staleness.preparation_stale,
        "増分解析の実行で準備計算が走るべき"
    );
}

#[test]
fn 初降伏基準の層塑性率は同じ建物の表示ケースと増分解析から出力する() {
    let mut app = App::default();
    app.load_model(with_explicit_pushover_gravity(crate::sample::portal_frame()));
    app.generate_stories_action();
    app.core.analysis_cfg.th_duration = 0.5;
    app.core.analysis_cfg.push_steps = 5;
    app.run_pushover();
    app.run_time_history_sample();
    let csv = crate::summary::build_report_csv(&app);
    let section = csv.split("[初降伏基準の層塑性率]").nth(1).unwrap();
    assert!(section.contains("立体,X,"), "{section}");
    assert!(!section.contains("直前"));
    app.core.model.materials[0].young *= 0.5;
    let changed = crate::summary::build_report_csv(&app);
    assert!(!changed.contains("立体,X,"));
}

#[test]
fn test_time_history_upsert_replaces_result_by_case_id() {
    use sepika_core::model::VibrationThDir;

    let mut model = sepika_core::model::Model::default();
    let id1 = model.upsert_vibration_case("サンプル".into(), VibrationThDir::X, false, None);
    let mut bundle = ResultsBundle::default();
    bundle.upsert_time_history(id1, dummy_th(vec![0.0]));
    bundle.upsert_time_history(id1, dummy_th(vec![0.0, 1.0]));
    assert_eq!(bundle.time_histories.len(), 1, "同じ ID は 1 スロット");
    assert_eq!(bundle.time_histories[0].1.time.len(), 2, "結果は置き換わる");

    let id_y = model.upsert_vibration_case("サンプル".into(), VibrationThDir::Y, false, None);
    bundle.upsert_time_history(id_y, dummy_th(vec![0.0]));
    assert_eq!(bundle.time_histories.len(), 2);
}

#[test]
fn test_time_history_does_not_stale_static_results() {
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.core.analysis_cfg.th_duration = 0.5;
    app.run_linear_static(LoadCaseId(0));
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    assert!(!app.core.scoped.staleness.results_stale);
    let static_count = app.core.scoped.results.as_ref().unwrap().statics.len();
    app.run_time_history_sample();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    assert!(!app.core.scoped.staleness.results_stale);
    assert_eq!(
        app.core.scoped.results.as_ref().unwrap().statics.len(),
        static_count
    );
    assert_eq!(app.core.model.vibration_cases.len(), 1);
    assert_eq!(
        app.core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .time_histories
            .len(),
        1
    );
}

#[test]
fn test_set_pushover_view_dir_hides_missing_slot() {
    use sepika_solver::statics::analysis::SeismicDir;

    let po = dummy_pushover(12.0);
    let mut app = App {
        core: AppCore {
            scoped: ModelScoped {
                results: Some(ResultsBundle {
                    pushover_x: Some(po),
                    ..Default::default()
                }),
                pushover_view_dir: SeismicDir::X,
                ..Default::default()
            },
            ..Default::default()
        },
        ..Default::default()
    };
    app.set_pushover_view_dir(SeismicDir::Y);
    assert_eq!(app.core.scoped.pushover_view_dir, SeismicDir::Y);
    assert!(app.displayed_pushover().is_none());
    app.set_pushover_view_dir(SeismicDir::X);
    assert_eq!(app.displayed_pushover().unwrap().qu, 12.0);
}

#[test]
fn test_lumped_eigen_only_clears_stick_response() {
    let mut app = App {
        core: AppCore {
            scoped: ModelScoped {
                stick_response: Some(sepika_solver::dynamic::lumped_mass::StickResponse::default()),
                results: Some(ResultsBundle {
                    lumped: Some(dummy_lumped(0.5, true)),
                    ..Default::default()
                }),
                ..Default::default()
            },
            ..Default::default()
        },
        ..Default::default()
    };
    app.apply_lumped_mass_result(Ok(dummy_lumped(0.4, false)), None);
    assert!(app.core.scoped.stick_response.is_none());
    assert!(app
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .lumped
        .as_ref()
        .unwrap()
        .response
        .is_none());
}

#[test]
fn test_prune_orphan_vibration_cases() {
    use sepika_core::model::VibrationThDir;

    let mut app = App::default();
    app.core
        .model
        .upsert_vibration_case("サンプル".into(), VibrationThDir::X, false, None);
    assert_eq!(app.core.model.vibration_cases.len(), 1);
    app.prune_orphan_vibration_cases();
    assert!(app.core.model.vibration_cases.is_empty());

    let mut model = sepika_core::model::Model::default();
    let id = model.upsert_vibration_case("サンプル".into(), VibrationThDir::X, false, None);
    let mut app = App {
        core: AppCore {
            model,
            scoped: ModelScoped {
                results: Some(ResultsBundle {
                    time_histories: vec![(id, dummy_th(vec![0.0]))],
                    ..Default::default()
                }),
                ..Default::default()
            },
            ..Default::default()
        },
        ..Default::default()
    };
    app.prune_orphan_vibration_cases();
    assert_eq!(app.core.model.vibration_cases.len(), 1);
}

#[test]
fn rounded_partial_supplied_story_action_does_not_apply_dl_mass_or_success() {
    use sepika_core::model::PropertyBasis;
    use sepika_core::section_shape::SectionShape;
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    let original_girder_section = app.core.model.elements.last().unwrap().section;
    let id = SectionId(app.core.model.sections.len() as u32);
    let mut sec = SectionShape::SteelBox {
        height: 400.0,
        width: 200.0,
        thick: 12.0,
        horizontal_thick: 12.0,
        corner_r: None,
    }
    .input_section(id, "角R未入力".into())
    .unwrap();
    sec.material = app.core.model.sections[0].material;
    sec.frame_use = Some(sepika_core::model::FrameSectionUse::Girder);
    sec.area = 8184.0;
    sec.property_basis.area = PropertyBasis::Supplied;
    app.core.model.sections.push(sec);
    app.core.model.elements.last_mut().unwrap().section = Some(id);
    let before = app.core.model.clone();
    app.generate_stories_action();
    let error = app.core.scoped.last_error.as_ref().expect("理由付き失敗");
    assert!(error.contains("角R") || error.contains("外角"), "{error}");
    assert_eq!(app.core.model.load_cases, before.load_cases);
    assert_eq!(app.core.model.stories, before.stories);
    assert_eq!(app.core.model.nodes, before.nodes);
    assert!(app.core.scoped.results.is_none());
    assert!(app.core.scoped.auto_load_sync_hash.is_none());
    assert!(sepika_solver::statics::analysis::Analysis::prepare(&app.core.model).is_err());
    app.core.model.elements.last_mut().unwrap().section = original_girder_section;
    for original in [2, 3] {
        let mut node = app.core.model.nodes[original].clone();
        node.id = NodeId(app.core.model.nodes.len() as u32);
        node.coord[1] = 4000.0;
        app.core.model.nodes.push(node);
    }
    let mut support = app.core.model.elements.last().unwrap().clone();
    assert_eq!(
        app.core.model.element_section(&support).unwrap().frame_use,
        Some(sepika_core::model::FrameSectionUse::Girder)
    );
    support.id = ElemId(3);
    support.nodes = [NodeId(4), NodeId(5)].into_iter().collect();
    app.core.model.elements.push(support);
    let mut beam = app.core.model.sections[id.index()].clone();
    beam.id = SectionId(app.core.model.sections.len() as u32);
    app.core
        .model
        .secondary_beam_bolts
        .insert("未知小梁".into(), super::beam_bolt_tests::connection(2));
    beam.name = "未知小梁".into();
    beam.frame_use = Some(sepika_core::model::FrameSectionUse::Beam);
    let beam_id = beam.id;
    app.core.model.sections.push(beam);
    app.core
        .model
        .unassigned_beams
        .push(sepika_core::model::SecondaryMember {
            id: sepika_core::ids::SecondaryMemberId(0),
            section: Some(beam_id),
            ends: sepika_core::model::SecondaryMemberEnds::Supported([
                sepika_core::model::SecondaryMemberAnchor {
                    support: sepika_core::model::SupportMemberId::Primary(ElemId(2)),
                    position: 0.5,
                },
                sepika_core::model::SecondaryMemberAnchor {
                    support: sepika_core::model::SupportMemberId::Primary(ElemId(3)),
                    position: 0.5,
                },
            ]),
            ..Default::default()
        });
    let before = app.core.model.clone();
    app.generate_stories_action();
    let error = app
        .core
        .scoped
        .last_error
        .as_ref()
        .expect("二次質量の理由付き失敗");
    assert!(error.contains("角R") || error.contains("外角"), "{error}");
    assert_eq!(app.core.model.load_cases, before.load_cases);
    assert_eq!(app.core.model.stories, before.stories);
    assert_eq!(app.core.model.nodes, before.nodes);
    assert!(app.core.scoped.results.is_none());
}

#[test]
fn test_stale_save_omits_vibration_cases() {
    let dir = test_tmp();
    let path = dir.join("sepika_stale_vibration_cases.ovika");
    let _ = std::fs::remove_file(&path);

    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.generate_stories_action();
    app.core.analysis_cfg.th_duration = 0.5;
    app.run_time_history_sample();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    assert_eq!(app.core.model.vibration_cases.len(), 1);

    app.core.scoped.staleness.mark_edited();
    app.save_project_to(path.clone());
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    assert_eq!(
        app.core.model.vibration_cases.len(),
        1,
        "保存後もメモリ上のケースは残る"
    );

    let contents = sepika_io::ovika::load_ovika(&path).expect("保存した .ovika を読める");
    assert!(contents.results.is_none());
    assert!(contents.model.vibration_cases.is_empty());
    assert!(contents.model.lumped_vibration_cases.is_empty());

    let mut reopened = App::default();
    reopened.open_project_from(path.clone());
    assert!(
        reopened.core.scoped.last_error.is_none(),
        "{:?}",
        reopened.core.scoped.last_error
    );
    assert!(reopened.core.scoped.results.is_none());
    assert!(reopened.core.model.vibration_cases.is_empty());

    let _ = std::fs::remove_file(&path);
}

#[test]
fn test_hydrate_saved_vibration_views_fills_graph_data() {
    use sepika_core::model::VibrationThDir;

    let mut model = sepika_core::model::Model::default();
    let id = model.upsert_vibration_case("サンプル".into(), VibrationThDir::X, false, None);
    let mut th = dummy_th(vec![0.0, 0.1, 0.2]);
    th.history.node_disp = vec![0.25, -0.5, 0.75];
    th.history.base_shear = vec![100.0, -200.0, 300.0];
    th.history.top_drift_angle = vec![0.001, -0.002, 0.003];
    th.history.node = Some(NodeId(2));
    let mut app = App {
        core: AppCore {
            model,
            scoped: ModelScoped {
                results: Some(ResultsBundle {
                    time_histories: vec![(id, th)],
                    time_history: None,
                    lumped: Some(dummy_lumped(0.4, true)),
                    ..Default::default()
                }),
                ..Default::default()
            },
            ..Default::default()
        },
        ..Default::default()
    };
    app.hydrate_saved_vibration_views(Some(id), None);
    assert_eq!(app.core.scoped.view_vibration_case, Some(id));
    assert!(app.core.scoped.stick_response.is_some());
    app.hydrate_saved_vibration_views(None, None);
    let data = app
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .time_history
        .as_ref()
        .unwrap();
    assert_eq!(data.time, vec![0.0, 0.1, 0.2]);
    assert_eq!(data.history.node_disp, vec![0.25, -0.5, 0.75]);
    assert_eq!(data.history.base_shear, vec![100.0, -200.0, 300.0]);
    assert_eq!(data.history.top_drift_angle, vec![0.001, -0.002, 0.003]);
    assert_eq!(data.history.node, Some(NodeId(2)));
    app.core.scoped.results.as_mut().unwrap().time_history = None;
    app.hydrate_saved_vibration_views(None, None);
    assert!(app
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .time_history
        .is_none());
}

#[test]
fn preparation_seismic_invalid_coefficient_is_not_a_zero_result() {
    use sepika_core::model::{LoadCombination, NodalLoad};

    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    app.generate_stories_action();
    let ex = app.seismic_case_id(SeismicDir::X).unwrap();
    let ey = app.seismic_case_id(SeismicDir::Y).unwrap();
    let manual = NodalLoad::manual(NodeId(2), [100.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
    app.core.model.load_cases[0].nodal.push(manual.clone());
    app.core.model.combinations = vec![LoadCombination {
        id: sepika_core::ids::LoadCombinationId(0),
        display_only: false,
        name: "EX依存".into(),
        terms: vec![(ex, 1.0)],
    }];
    app.run_static_all();
    assert!(app.core.scoped.last_error.is_none());
    let results = app.core.scoped.results.as_ref().unwrap();
    assert!(results.seismic(SeismicDir::X).is_some() && results.seismic(SeismicDir::Y).is_some());
    assert!(!results.combos.is_empty());
    app.core.analysis_cfg.c0 = 0.1;
    app.run_preparation();
    let prep = app.core.scoped.preparation.as_ref().unwrap();
    assert!(prep.seismic.is_none());
    assert!(prep.seismic_note.as_ref().unwrap().contains("C0"));
    for (id, dir) in [(ex, SeismicDir::X), (ey, SeismicDir::Y)] {
        assert!(app.core.model.load_cases[id.index()].nodal.is_empty());
        assert!(app
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .seismic(dir)
            .is_none());
    }
    assert!(app.core.model.load_cases[0].nodal.contains(&manual));
    assert!(app.core.scoped.results.as_ref().unwrap().combos.is_empty());
    app.run_combination(0);
    assert!(app
        .core
        .scoped
        .last_error
        .as_deref()
        .unwrap()
        .contains("水平力"));
}

mod seismic_freshness_fixture {
    include!(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../sepika-job/tests/fixtures/seismic_freshness_model.rs"
    ));
}

#[test]
fn edited_density_finish_and_seismic_live_refresh_real_ex_without_preparation_button() {
    use sepika_core::model::{AreaLoad, SlabUsage};
    let mut app = App::default();
    app.load_model(seismic_freshness_fixture::two_storeys_with_weightless_steel_girders());
    app.run_preparation();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let baseline: Vec<_> = app
        .core
        .model
        .layers()
        .iter()
        .map(|layer| layer.weight.unwrap())
        .collect();
    for (density, finish, seismic_live) in [
        (2.6e-9, 0.0, 0.0),
        (2.6e-9, 0.001, 0.0),
        (2.6e-9, 0.001, 0.0005),
    ] {
        app.core.model.materials[0].density = density;
        for slab in &mut app.core.model.slabs {
            slab.plate.loads = vec![AreaLoad {
                kind: "DL".into(),
                value: finish,
            }];
            slab.plate.usage = Some(SlabUsage::Custom {
                floor: 0.005,
                beam: 0.004,
                frame: 0.003,
                seismic: seismic_live,
            });
        }
        app.run_seismic(SeismicDir::X);
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
        let edited = seismic_freshness_fixture::expected_weights(density, finish, seismic_live);
        let expected = std::array::from_fn::<_, 2, _>(|i| baseline[i] + edited[i] - 100000.0);
        for (layer, weight) in app.core.model.layers().iter().zip(expected) {
            assert!(
                (layer.weight.unwrap() - weight).abs() < 1e-7,
                "{layer:?} / {weight}"
            );
        }
        let upper_alpha = expected[1] / expected.iter().sum::<f64>();
        let upper_ai = 1.0 + (1.0 / upper_alpha.sqrt() - upper_alpha) * 0.4;
        for (name, axis) in [(EX_CASE_NAME, 0), (EY_CASE_NAME, 1)] {
            let loads = &app
                .core
                .model
                .load_cases
                .iter()
                .find(|case| case.name == name)
                .unwrap()
                .nodal;
            assert!(
                (loads.iter().map(|load| load.values[axis]).sum::<f64>()
                    - 0.2 * expected.iter().sum::<f64>())
                .abs()
                    < 1e-7
            );
            let upper_force = loads
                .iter()
                .filter(|load| app.core.model.nodes[load.node.index()].coord[2] == 25000.0)
                .map(|load| load.values[axis])
                .sum::<f64>();
            assert!((upper_force - 0.2 * upper_ai * expected[1]).abs() < 1e-7);
        }
        assert!(app
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .seismic(SeismicDir::X)
            .is_some());
        let revision = app.core.scoped.undo.revision();
        let record = app.core.model.seismic_weight_generation.clone();
        app.run_seismic(SeismicDir::Y);
        app.run_preparation();
        assert_eq!(app.core.scoped.undo.revision(), revision);
        assert_eq!(app.core.model.seismic_weight_generation, record);
        app.core.model.stories[1].name = "表示名".into();
        app.sync_auto_load_cases_action();
        assert_eq!(app.core.scoped.undo.revision(), revision);
        assert_eq!(app.core.model.seismic_weight_generation, record);
    }
}

#[test]
fn freshness_preparation_undo_and_saved_output_tampering_are_detected() {
    let mut app = App::default();
    app.load_model(seismic_freshness_fixture::two_storeys_with_weightless_steel_girders());
    app.run_preparation();
    let before = app.core.model.clone();
    app.core.model.materials[0].density = 2.6e-9;
    app.sync_auto_load_cases_action();
    let fresh = app.core.model.clone();
    app.core.scoped.undo.undo(&mut app.core.model);
    assert_eq!(app.core.model.stories, before.stories);
    assert_eq!(app.core.model.load_cases, before.load_cases);
    app.core.scoped.undo.redo(&mut app.core.model);
    assert!(app.core.model.eq_ignoring_dofmap(&fresh));
    let bytes = rmp_serde::to_vec_named(&app.core.model).unwrap();
    app.core.model = rmp_serde::from_slice(&bytes).unwrap();
    app.core.model.stories[1].seismic_weight = Some(1.0);
    app.sync_auto_load_cases_action();
    assert_eq!(app.core.model.stories, fresh.stories);
    assert_eq!(app.core.model.load_cases, fresh.load_cases);
    app.core.model.seismic_weight_generation = None;
    app.sync_auto_load_cases_action();
    assert!(sepika_job::weight_preparation::weights_are_current(
        &app.core.model,
        app.core.analysis_cfg.mass_method
    ));
    let revision = app.core.scoped.undo.revision();
    app.sync_auto_load_cases_action();
    assert_eq!(app.core.scoped.undo.revision(), revision);
}

fn load_state_gui_contract_model() -> sepika_core::model::Model {
    use sepika_core::model::{LoadCase, LoadCaseKind as K, LoadCombination, NodalLoad};
    let mut model = crate::sample::portal_frame();
    let mut top = model.nodes[2].clone();
    top.id = NodeId(1);
    top.coord = [0.0, 0.0, 3000.0];
    model.nodes = vec![model.nodes[0].clone(), top];
    model.elements.truncate(1);
    model.elements[0].nodes = [NodeId(0), NodeId(1)].into_iter().collect();
    model
        .steel_design_attrs
        .push(sepika_core::model::SteelDesignAttr {
            elem: ElemId(0),
            lk_y_direct: Some(6000.0),
            lk_z_direct: Some(6000.0),
            shear_areas_mm2: [None; 2],
            lb_direct: None,
            lateral_brace_count: None,
            column_lateral_buckling_end_supports: None,
        });
    model.load_cases = [
        (K::Dead, 100.0),
        (K::Live, 20.0),
        (K::Snow, 40.0),
        (K::Seismic, 30.0),
        (K::Seismic, 30.0),
        (K::Wind, 30.0),
        (K::LiveSeismic, 8.0),
    ]
    .into_iter()
    .enumerate()
    .map(|(i, (kind, kn))| LoadCase {
        origin: Default::default(),
        id: LoadCaseId(i as u32),
        name: format!("手入力{i}"),
        kind,
        nodal: vec![NodalLoad::manual(
            NodeId(1),
            [kn * 1000.0, 0.0, -kn * 1000.0, 0.0, 0.0, 0.0],
        )],
        member: vec![],
    })
    .collect();
    for extra in [
        vec![],
        vec![(2, 0.7)],
        vec![(2, 1.0)],
        vec![(2, 0.35), (3, 1.0)],
        vec![(2, 0.35), (3, -1.0)],
        vec![(2, 0.35), (4, 1.0)],
        vec![(2, 0.35), (4, -1.0)],
        vec![(5, 1.0)],
        vec![(2, 0.35), (5, 1.0)],
    ] {
        let mut terms = vec![(LoadCaseId(0), 1.0), (LoadCaseId(1), 1.0)];
        terms.extend(extra.into_iter().map(|(id, f)| (LoadCaseId(id), f)));
        model.combinations.push(LoadCombination {
            id: sepika_core::ids::LoadCombinationId(model.combinations.len() as u32),
            display_only: false,
            name: format!("任意名称{}", model.combinations.len()),
            terms,
        });
    }
    model
}

#[test]
fn load_state_gui_actual_checks_selection_and_saved_terms_keep_n_q_m_and_duration() {
    let path = test_tmp().join("load-state-contract.ovika");
    let model = load_state_gui_contract_model();
    sepika_io::ovika::save_ovika(&path, &model, Default::default()).unwrap();
    let mut app = App::default();
    app.load_model(sepika_io::ovika::load_ovika(&path).unwrap().model);
    std::fs::remove_file(path).unwrap();
    for (index, kn, term) in [
        (0, 120.0, LoadTerm::Long),
        (1, 148.0, LoadTerm::Long),
        (2, 160.0, LoadTerm::Short),
        (3, 164.0, LoadTerm::Short),
        (4, 104.0, LoadTerm::Short),
        (5, 164.0, LoadTerm::Short),
        (6, 104.0, LoadTerm::Short),
        (7, 150.0, LoadTerm::Short),
        (8, 164.0, LoadTerm::Short),
    ] {
        app.run_combination(index);
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
        app.select_displayed_result(StaticKey::Combo(index));
        assert_eq!(app.core.design_term, term);
        assert!(app.selected_design_load_state().unwrap().combination);
        let bundle = app.core.scoped.results.as_ref().unwrap();
        let (_, f) = bundle.combo_response(index).unwrap().member_forces[0]
            .1
            .at
            .iter()
            .find(|(p, _)| *p == 0.0)
            .unwrap();
        assert!((f[0].abs() / 1000.0 - kn).abs() < 1e-8);
        assert!((f[1].hypot(f[2]) / 1000.0 - kn).abs() < 1e-8);
        assert!((f[4].hypot(f[5]) / 1_000_000.0 - 3.0 * kn).abs() < 1e-8);
        assert!(bundle
            .member_checks
            .iter()
            .flat_map(|m| &m.positions)
            .any(|p| matches!(p.outcome, sepika_design_jp::CheckOutcome::Checked(_))));
    }
    app.run_linear_static(LoadCaseId(2));
    assert_eq!(app.core.design_term, LoadTerm::Short);
    assert!(!app.selected_design_load_state().unwrap().combination);
    assert!(app
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .member_checks
        .iter()
        .flat_map(|m| &m.positions)
        .all(|p| matches!(p.outcome, sepika_design_jp::CheckOutcome::Skipped { .. })));
    app.run_linear_static(LoadCaseId(0));
    assert_eq!(app.core.design_term, LoadTerm::Long);
    app.core.model.load_cases[0].kind = sepika_core::model::LoadCaseKind::Other;
    app.run_design_check();
    assert!(app.selected_design_load_state().is_err());
    assert!(app
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .member_checks
        .iter()
        .flat_map(|m| &m.positions)
        .all(|p| matches!(p.outcome, sepika_design_jp::CheckOutcome::Skipped { .. })));
}

#[test]
fn public_story_insertion_keeps_automatic_weight_origin_and_manual_edits_through_undo() {
    use sepika_core::ids::{ElemId, NodeId, StoryId};
    use sepika_core::model::Constraint;
    use sepika_edit::UndoStack;
    for manual_weight in [None, Some(100100.0)] {
        let mut model = seismic_freshness_fixture::two_storeys_with_manual_floor_weight();
        let settings = sepika_job::AnalysisSettings::default();
        sepika_job::prepare::prepare_model(&mut model, &settings, None, true).unwrap();
        let upper = model.generated_masters[2];
        if let Some(value) = manual_weight {
            for constraint in &mut model.constraints {
                if let Constraint::RigidDiaphragm { master, weight, .. } = constraint {
                    if *master == upper {
                        *weight = Some(value);
                    }
                }
            }
        }
        let first = model.nodes.len() as u32;
        for (offset, template) in [4usize, 5].into_iter().enumerate() {
            let mut node = model.nodes[template].clone();
            node.id = NodeId(first + offset as u32);
            node.coord[2] = 18750.0;
            node.story = None;
            model.nodes.push(node);
        }
        let mut steel = model.materials[3].clone();
        steel.id = sepika_core::ids::MaterialId(model.materials.len() as u32);
        steel.name = "追加階のS大梁".into();
        steel.density = 7.85e-9;
        let mut section = model.sections[1].clone();
        section.id = sepika_core::ids::SectionId(model.sections.len() as u32);
        section.material = Some(steel.id);
        model.materials.push(steel);
        let mut beam = model.elements[5].clone();
        beam.section = Some(section.id);
        model.sections.push(section);
        beam.id = ElemId(model.elements.len() as u32);
        beam.nodes = [NodeId(first), NodeId(first + 1)].into_iter().collect();
        model.elements.push(beam);
        let record_before = model.seismic_weight_generation.clone();
        let mut undo = UndoStack::default();
        assert!(undo.run(
            &mut model,
            Box::new(sepika_edit::AddStory {
                name: "途中階".into(),
                elevation: Some(18750.0),
                sl_offset_mm: Some(0.0),
            })
        ));
        let is_auto = |model: &sepika_core::model::Model| {
            model.constraints.iter().any(|constraint| {
                matches!(constraint, Constraint::RigidDiaphragm { story, master, .. } if *story == StoryId(3) && *master == upper)
                    && model.is_automatic_seismic_diaphragm(constraint)
            })
        };
        assert_eq!(is_auto(&model), manual_weight.is_none());
        let shifted = model.seismic_weight_generation.clone();
        assert_eq!(
            shifted.as_ref().unwrap().calculated_weights[2].0,
            StoryId(3)
        );
        undo.undo(&mut model);
        assert_eq!(model.seismic_weight_generation, record_before);
        undo.redo(&mut model);
        assert_eq!(model.seismic_weight_generation, shifted);
        model.materials[0].density = 2.6e-9;
        let result =
            sepika_job::prepare::prepare_model(&mut model, &settings, None, false).unwrap();
        assert!(
            sepika_job::weight_preparation::weights_are_current(&model, settings.mass_method),
            "{:?}",
            result.notices
        );
        for name in [
            sepika_core::model::EX_CASE_NAME,
            sepika_core::model::EY_CASE_NAME,
        ] {
            assert!(
                model
                    .load_cases
                    .iter()
                    .any(|case| case.name == name && !case.nodal.is_empty()),
                "{:?}",
                result.notices
            );
        }
        let expected_upper_n = 102206.49625;
        assert!((model.stories[3].seismic_weight.unwrap() - expected_upper_n).abs() < 1e-8);
        let diaphragm = model.diaphragms_of(StoryId(3)).next().unwrap();
        assert_eq!(diaphragm.master, upper);
        assert!(
            (diaphragm.weight.unwrap() - manual_weight.unwrap_or(expected_upper_n)).abs() < 1e-8
        );
        assert_eq!(is_auto(&model), manual_weight.is_none());
        let record = model.seismic_weight_generation.clone();
        sepika_job::prepare::prepare_model(&mut model, &settings, None, false).unwrap();
        assert_eq!(model.seismic_weight_generation, record);
        let path = std::env::temp_dir().join(format!(
            "439-inserted-generation-{}-{}.ovika",
            std::process::id(),
            manual_weight.is_some(),
        ));
        sepika_io::ovika::save_ovika(&path, &model, Default::default()).unwrap();
        let restored = sepika_io::ovika::load_ovika(&path).unwrap().model;
        std::fs::remove_file(path).unwrap();
        assert!(restored.eq_ignoring_dofmap(&model));
        assert!(sepika_job::weight_preparation::weights_are_current(
            &restored,
            settings.mass_method
        ));
        model = restored;
        let inserted_master = model.diaphragms_of(StoryId(2)).next().unwrap().master;
        let mut deletion_undo = UndoStack::default();
        assert!(deletion_undo.run(
            &mut model,
            Box::new(sepika_edit::DeleteStory { story: StoryId(2) })
        ));
        let deleted_record = model.seismic_weight_generation.clone();
        assert_eq!(deleted_record.as_ref().unwrap().calculated_weights.len(), 3);
        assert!(deleted_record.as_ref().unwrap().automatic_diaphragms.iter().all(|constraint| {
            !matches!(constraint, Constraint::RigidDiaphragm { master, .. } if *master == inserted_master)
        }));
        assert!(!deleted_record
            .as_ref()
            .unwrap()
            .automatic_master_restraints
            .iter()
            .any(|(master, _)| *master == inserted_master));
        let upper_constraint = model.constraints.iter().find(|constraint| matches!(constraint, Constraint::RigidDiaphragm { master, .. } if *master == upper)).unwrap();
        assert_eq!(
            model.is_automatic_seismic_diaphragm(upper_constraint),
            manual_weight.is_none()
        );
        deletion_undo.undo(&mut model);
        assert_eq!(model.seismic_weight_generation, record);
        deletion_undo.redo(&mut model);
        assert_eq!(model.seismic_weight_generation, deleted_record);
    }
}

#[test]
fn public_node_deletion_and_undo_remap_automatic_master_and_slave_snapshots() {
    use sepika_core::dof::Dof6Mask;
    use sepika_core::ids::NodeId;
    use sepika_core::model::{Constraint, Node};
    let mut model = seismic_freshness_fixture::two_storeys_with_manual_floor_weight();
    let settings = sepika_job::AnalysisSettings::default();
    sepika_job::prepare::prepare_model(&mut model, &settings, None, true).unwrap();
    model.visit_node_ids(|node| node.0 += 1);
    model.nodes.insert(
        0,
        Node {
            id: NodeId(0),
            coord: [-1000.0, 0.0, -1000.0],
            restraint: Dof6Mask::FIXED,
            mass: None,
            story: None,
            support_spring: None,
        },
    );
    let record = model.seismic_weight_generation.as_mut().unwrap();
    record
        .automatic_diaphragms
        .push(Constraint::rigid_diaphragm(
            sepika_core::ids::StoryId(1),
            NodeId(0),
            vec![NodeId(1)],
        ));
    record
        .automatic_master_restraints
        .push((NodeId(0), Dof6Mask::FIXED));
    let before = model.seismic_weight_generation.clone();
    let mut undo = sepika_edit::UndoStack::default();
    assert!(undo.run(
        &mut model,
        Box::new(sepika_edit::DeleteNode { id: NodeId(0) })
    ));
    for constraint in &model.constraints {
        if let Constraint::RigidDiaphragm { master, .. } = constraint {
            assert!(model.is_automatic_seismic_diaphragm(constraint));
            assert!(model.is_automatic_seismic_master_restraint(*master));
        }
    }
    let deleted = model.seismic_weight_generation.clone();
    assert_eq!(
        deleted.as_ref().unwrap().automatic_diaphragms.len() + 1,
        before.as_ref().unwrap().automatic_diaphragms.len()
    );
    assert_eq!(
        deleted.as_ref().unwrap().automatic_master_restraints.len() + 1,
        before.as_ref().unwrap().automatic_master_restraints.len()
    );
    assert_eq!(
        deleted.as_ref().unwrap().input_key,
        before.as_ref().unwrap().input_key
    );
    assert_eq!(
        deleted.as_ref().unwrap().output_key,
        before.as_ref().unwrap().output_key
    );

    undo.undo(&mut model);
    assert_eq!(model.seismic_weight_generation, before);
    undo.redo(&mut model);
    assert_eq!(model.seismic_weight_generation, deleted);
    model.materials[0].density = 2.6e-9;
    sepika_job::prepare::prepare_model(&mut model, &settings, None, false).unwrap();
    for (story, expected_n) in
        model
            .layers()
            .iter()
            .zip(seismic_freshness_fixture::expected_weights(
                2.6e-9, 0.0, 0.0,
            ))
    {
        assert!((story.weight.unwrap() - expected_n).abs() < 1e-8);
    }
    for constraint in &model.constraints {
        if let Constraint::RigidDiaphragm { story, weight, .. } = constraint {
            assert_eq!(*weight, model.stories[story.index()].seismic_weight);
        }
    }
}

mod high_density_steel_fixture {
    include!(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../sepika-job/tests/fixtures/high_density_steel_model.rs"
    ));
}

mod steel_slab_density_fixture {
    include!(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../sepika-job/tests/fixtures/steel_slab_model.rs"
    ));
}

#[test]
fn high_density_steel_gui_preparation_sync_rejects_and_undo_recovers() {
    for (mut model, material) in [
        (high_density_steel_fixture::steel_frame(), 0),
        (steel_slab_density_fixture::one_cubic_metre(), 1),
    ] {
        if material == 1 {
            for section in &mut model.sections[..2] {
                section.thickness = Some(15.0);
            }
        }
        let mut app = App::default();
        app.load_model(model);
        app.run_preparation();
        assert!(app.core.scoped.last_error.is_none());
        app.core
            .model
            .load_cases
            .iter_mut()
            .find(|case| case.name == DL_CASE_NAME)
            .unwrap()
            .nodal
            .push(sepika_core::model::NodalLoad::manual(NodeId(2), [1.0; 6]));
        let manual_before: Vec<_> = app
            .core
            .model
            .load_cases
            .iter()
            .map(|case| {
                (
                    case.name.clone(),
                    case.nodal
                        .iter()
                        .filter(|load| load.source == sepika_core::model::LoadSource::Manual)
                        .cloned()
                        .collect::<Vec<_>>(),
                )
            })
            .collect();
        let prior_design = if material == 1 {
            app.core.scoped.results = Some(ResultsBundle::default());
            app.run_design_check();
            let bundle = app.core.scoped.results.as_ref().unwrap();
            assert_eq!(bundle.slab_checks.len(), 1);
            let expected_moment = 3925.0;
            assert!((bundle.slab_checks[0].1.moment - expected_moment).abs() < 1e-8);
            Some(bundle.clone())
        } else {
            None
        };
        assert!(app.core.scoped.undo.run(
            &mut app.core.model,
            Box::new(sepika_edit::SetMaterialField {
                id: sepika_core::ids::MaterialId(material),
                field: sepika_edit::MaterialField::Density,
                value: Some(85e-6 / 9806.65),
            })
        ));
        app.sync_auto_load_cases_action();
        let error = app.core.scoped.last_error.as_ref().unwrap();
        assert!(
            error.contains(&format!("材料 {material}")) && error.contains("過小評価"),
            "{error}"
        );
        assert!(!sepika_job::weight_preparation::weights_are_current(
            &app.core.model,
            app.core.analysis_cfg.mass_method
        ));
        for name in [DL_CASE_NAME, EX_CASE_NAME, EY_CASE_NAME] {
            let case = app
                .core
                .model
                .load_cases
                .iter()
                .find(|c| c.name == name)
                .unwrap();
            let expected = &manual_before
                .iter()
                .find(|(case_name, _)| case_name == name)
                .unwrap()
                .1;
            assert_eq!(&case.nodal, expected);
            assert!(case
                .member
                .iter()
                .all(|l| l.source != sepika_core::model::LoadSource::Auto));
        }
        if let Some(bundle) = &prior_design {
            app.core.scoped.results = Some(bundle.clone());
            app.run_design_check();
            let error = app.core.scoped.last_error.as_ref().unwrap();
            for token in ["床板・小梁検定", "材料 1", "床板 0", "過小評価", "78.5"] {
                assert!(error.contains(token), "{error}");
            }
            let bundle = app.core.scoped.results.as_ref().unwrap();
            assert!(bundle.member_checks.is_empty());
            assert!(bundle.joint_checks.is_empty());
            assert!(bundle.wall_checks.is_empty());
            assert!(bundle.beam_checks.is_empty());
            assert!(bundle.slab_checks.is_empty());
        }
        app.core.scoped.undo.undo(&mut app.core.model);
        app.core.scoped.undo.undo(&mut app.core.model);
        assert_eq!(app.core.model.materials[material as usize].density, 7.85e-9);
        app.sync_auto_load_cases_action();
        assert!(sepika_job::weight_preparation::weights_are_current(
            &app.core.model,
            app.core.analysis_cfg.mass_method
        ));
        if material == 1 {
            app.core.scoped.results = Some(ResultsBundle::default());
            app.run_design_check();
            assert_eq!(
                app.core.scoped.results.as_ref().unwrap().slab_checks.len(),
                1
            );
        }
        app.core.model.materials[material as usize].density = 85e-6 / 9806.65;
        app.sync_gravity_load_cases_action();
        assert!(app
            .core
            .scoped
            .last_error
            .as_ref()
            .unwrap()
            .contains("過小評価"));
        assert!(app
            .core
            .model
            .load_cases
            .iter()
            .filter(|c| [DL_CASE_NAME, EX_CASE_NAME, EY_CASE_NAME].contains(&c.name.as_str()))
            .all(|c| c.nodal.iter().all(|l| !l.source.is_auto())
                && c.member.iter().all(|l| !l.source.is_auto())));
        if material == 1 {
            app.core.model.materials[material as usize].density = 7.85e-9;
            app.run_preparation();
            app.core.scoped.results = Some(ResultsBundle::default());
            app.run_design_check();
            assert_eq!(
                app.core.scoped.results.as_ref().unwrap().slab_checks.len(),
                1
            );
        }
    }
}

#[test]
fn panel_505_ovika_old_checked_is_unavailable_but_current_gated_results_are_retained() {
    use sepika_core::section_shape::SectionShape;
    use sepika_core::{
        dof::Dof6Mask,
        model::{ElementKind, PanelZoneMode},
    };
    use sepika_design_jp::{CheckComponent, CheckKind, CheckOutcome, CheckResult};
    let mut model = crate::sample::portal_frame();
    model.panel_zone = PanelZoneMode::None;
    let h = |height| SectionShape::SteelH {
        height,
        width: 200.0,
        web_thick: 10.0,
        flange_thick: 20.0,
        root_r: Some(0.0),
    };
    let mut large = h(600.0).to_section(SectionId(1), "H600".into());
    large.frame_use = Some(sepika_core::model::FrameSectionUse::Girder);
    large.material = model.sections[1].material;
    model.sections[1] = large.clone();
    large.id = SectionId(2);
    model.sections.push(large);
    let mut far = model.nodes[2].clone();
    far.id = NodeId(4);
    far.coord = [-6000.0, 0.0, 3500.0];
    far.restraint = Dof6Mask::FIXED;
    model.nodes.push(far);
    let mut opposite = model.elements[2].clone();
    opposite.id = ElemId(3);
    opposite.nodes = smallvec::smallvec![NodeId(4), NodeId(2)];
    opposite.section = Some(SectionId(2));
    model.elements.push(opposite);
    let mut orthogonal_far = model.nodes[4].clone();
    orthogonal_far.id = NodeId(5);
    orthogonal_far.coord = [0.0, 6000.0, 3500.0];
    model.nodes.push(orthogonal_far);
    let mut orthogonal = model.elements[2].clone();
    orthogonal.id = ElemId(4);
    orthogonal.nodes = smallvec::smallvec![NodeId(2), NodeId(5)];
    model.elements.push(orthogonal);
    use_standard_two_axis_panel_columns(&mut model, &[NodeId(2)]);
    let mut original = App::default();
    original.load_model(model);
    original.run_linear_static(LoadCaseId(0));
    assert!(
        original.core.scoped.last_error.is_none(),
        "{:?}",
        original.core.scoped.last_error
    );
    let mut old = original.core.scoped.results.as_ref().unwrap().clone();
    old.joint_checks = vec![JointCheck {
        node: NodeId(2),
        label: "パネルゾーン(S)".into(),
        kind: sepika_design_jp::joint_wiring::JointKind::Panel {
            axis: None,
            issue: None,
        },
        seismic_scope: None,
        outcome: CheckOutcome::Checked(CheckResult {
            basis: "旧標準形式成功".into(),
            detail: String::new(),
            components: vec![CheckComponent {
                section: None,
                kind: CheckKind::Shear,
                ratio: 0.5,
                detail: String::new(),
            }],
        }),
    }];
    let static_key = original.core.scoped.last_static;
    let save =
        |path: &std::path::Path, model: &sepika_core::model::Model, bundle: ResultsBundle| {
            let bytes = rmp_serde::to_vec_named(&SavedResults {
                bundle,
                last_static: static_key,
                pushover_view_dir: None,
                view_vibration_case: None,
                view_lumped_vibration_case: None,
                last_run: Some(SystemTime::now()),
            })
            .unwrap();
            sepika_io::ovika::save_ovika(
                path,
                model,
                sepika_io::ovika::OvikaExtras {
                    results: Some(&bytes),
                    ..Default::default()
                },
            )
            .unwrap();
        };
    let path = test_tmp().join("panel_505_saved_gate.ovika");
    save(&path, &original.core.model, old.clone());
    let mut reopened = App::default();
    reopened.open_project_from(path.clone());
    assert!(!reopened.core.scoped.staleness.results_stale);
    assert_eq!(
        reopened.core.scoped.results.as_ref().unwrap().statics.len(),
        old.statics.len()
    );
    assert!(crate::summary::build_report_csv(&reopened).contains("旧標準形式成功"));

    let mut staggered = original.core.model.clone();
    let shape = h(500.0);
    staggered.sections[2].area = shape.calc_area();
    staggered.sections[2].shape = Some(shape);
    assert!(staggered.validate().is_ok());
    assert!(!staggered
        .elements
        .iter()
        .any(|e| matches!(e.kind, ElementKind::PanelZone)));
    save(&path, &staggered, old.clone());
    reopened.open_project_from(path.clone());
    let results = reopened.core.scoped.results.as_ref().unwrap();
    assert!(results.statics.is_empty() && results.modal.is_none());
    assert!(results.member_checks.is_empty());
    assert!(results.joint_checks.iter().all(|check| matches!(&check.outcome,
        CheckOutcome::Skipped { reason } if reason.contains("db=580") && reason.contains("db=480") && reason.contains("上位置差=50") && reason.contains("下位置差=-50"))));
    assert!(reopened.core.scoped.last_static.is_none());
    assert!(
        reopened.core.scoped.staleness.results_stale && reopened.core.scoped.staleness.design_stale
    );
    assert!(reopened
        .core
        .scoped
        .last_notice
        .as_deref()
        .unwrap()
        .contains("利用不可"));
    let csv = crate::summary::build_report_csv(&reopened);
    assert!(!csv.contains("旧標準形式成功"));
    assert!(csv.contains("検定不能") && csv.contains("上位置差=50"));
    assert!(!old.statics[0].1.member_forces.is_empty());
    let mut old_contract_checked = old.clone();
    old_contract_checked.design_contract_version = Some(1);
    save(&path, &staggered, old_contract_checked);
    reopened.open_project_from(path.clone());
    let rejected = reopened.core.scoped.results.as_ref().unwrap();
    assert!(rejected.statics.is_empty() && rejected.member_checks.is_empty());
    assert!(rejected.joint_checks.iter().any(|check| matches!(&check.outcome, CheckOutcome::Skipped { reason } if reason.contains("上位置差=50"))));
    let csv = crate::summary::build_report_csv(&reopened);
    assert!(csv.contains("旧契約") && csv.contains("上位置差=50"));
    assert!(!csv.contains("旧標準形式成功"));
    for artifact in [
        ResultsBundle {
            unassigned: crate::app::FrameChecks {
                joint_checks: old.joint_checks.clone(),
                ..Default::default()
            },
            ..Default::default()
        },
        ResultsBundle {
            statics: old.statics.clone(),
            ..Default::default()
        },
    ] {
        save(&path, &staggered, artifact);
        reopened.open_project_from(path.clone());
        let rejected = reopened.core.scoped.results.as_ref().unwrap();
        assert!(rejected.statics.is_empty());
        assert!(rejected
            .joint_checks
            .iter()
            .all(|check| matches!(check.outcome, CheckOutcome::Skipped { .. })));
        assert!(reopened.core.scoped.staleness.results_stale);
        assert!(reopened
            .core
            .scoped
            .last_notice
            .as_deref()
            .unwrap()
            .contains("利用不可"));
    }
    reopened.run_design_check();
    assert!(reopened
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .statics
        .is_empty());
    assert!(crate::summary::build_report_csv(&reopened).contains("検定不能"));

    original.core.model = staggered.clone();
    original.core.scoped.results = Some(old);
    original.core.scoped.staleness.mark_edited();
    original.run_design_check();
    assert!(original
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .statics
        .is_empty());
    assert!(original
        .core
        .scoped
        .last_notice
        .as_deref()
        .unwrap()
        .contains("利用不可"));

    let mut current = App::default();
    current.load_model(staggered);
    current.run_linear_static(LoadCaseId(0));
    assert!(
        current.core.scoped.last_error.is_none(),
        "{:?}",
        current.core.scoped.last_error
    );
    let gated = current.core.scoped.results.as_ref().unwrap();
    assert!(gated.joint_checks.iter().any(|c| c.node == NodeId(2)
        && c.label == "パネルゾーン(S) 強軸"
        && matches!(&c.outcome, CheckOutcome::Skipped { reason } if reason.contains("段違い"))));
    assert!(gated.joint_checks.iter().any(|c| c.node == NodeId(2)
        && c.label == "パネルゾーン(S) 弱軸"
        && matches!(c.outcome, CheckOutcome::Checked(_))));
    let mut renamed = gated.clone();
    for check in &mut renamed.joint_checks {
        check.label = "同名の検定".into();
        if check.skipped_panel_issue().is_some() {
            check.outcome = CheckOutcome::Skipped {
                reason: "新しい説明".into(),
            };
        }
    }
    save(&path, &current.core.model, renamed);
    reopened.open_project_from(path.clone());
    assert!(!reopened.core.scoped.staleness.results_stale);
    assert_eq!(
        reopened.core.scoped.results.as_ref().unwrap().statics.len(),
        gated.statics.len()
    );
    assert_eq!(
        reopened
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .joint_checks
            .len(),
        gated.joint_checks.len()
    );
    let mut changed = current.core.model.clone();
    let shape = h(400.0);
    changed.sections[2].area = shape.calc_area();
    changed.sections[2].shape = Some(shape);
    save(&path, &changed, gated.clone());
    reopened.open_project_from(path.clone());
    let rejected = reopened.core.scoped.results.as_ref().unwrap();
    assert!(rejected.statics.is_empty());
    assert!(rejected.joint_checks.iter().any(|check| matches!(
        &check.outcome, CheckOutcome::Skipped { reason } if reason.contains("db=380")
    )));
    let mut old_gated = gated.clone();
    old_gated.analysis_contract_version = Some(1);
    save(&path, &current.core.model, old_gated);
    reopened.open_project_from(path.clone());
    assert!(reopened.core.scoped.staleness.results_stale);
    assert!(reopened
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .statics
        .is_empty());
    assert!(reopened
        .core
        .scoped
        .result_contract_notice
        .as_ref()
        .unwrap()
        .contains("旧契約"));
    assert!(crate::summary::build_report_csv(&reopened).contains("段違い"));
    std::fs::remove_file(path).unwrap();
}

#[path = "../../../sepika-design-jp/tests/fixtures/lateral_bracing_model.rs"]
mod lateral_bracing_model;

pub(super) fn frame_with_independent_section_bracing() -> sepika_core::model::Model {
    use sepika_core::dof::Dof6Mask;
    use sepika_core::model::{LoadCase, LoadCaseKind, NodalLoad, PanelZoneMode, SteelDesignAttr};
    let mut model = lateral_bracing_model::model();
    model.steel_design_attrs.push(SteelDesignAttr {
        elem: ElemId(0),
        lb_direct: Some((0.0, 0.0, 0.0)),
        lateral_brace_count: None,
        lk_y_direct: Some(20_000.0),
        lk_z_direct: Some(20_000.0),
        shear_areas_mm2: [None; 2],
        column_lateral_buckling_end_supports: None,
    });
    for id in [1, 2] {
        model.elements[id].local_axis.ref_vector = [1.0, 0.0, 0.0];
    }
    for id in [2, 3] {
        model.nodes[id].restraint = Dof6Mask::FIXED;
    }
    for sec in &mut model.sections {
        sec.property_basis = Default::default();
    }
    model.panel_zone = PanelZoneMode::None;
    model.load_cases.push(LoadCase {
        origin: Default::default(),
        id: LoadCaseId(0),
        name: "reference-load".into(),
        kind: LoadCaseKind::Dead,
        nodal: vec![NodalLoad::manual(
            NodeId(1),
            [0.0, 0.0, -1000.0, 0.0, 0.0, 0.0],
        )],
        member: vec![],
    });
    model
}

#[test]
fn lateral_bracing_gui_entry_uses_column_span_for_panel_on_off_and_keeps_existing_checks() {
    use sepika_core::model::{EndCondition, PanelZoneMode};
    use sepika_design_jp::steel::lateral_bracing::{
        resolve_lateral_bracing_reference, LateralBracingReference,
    };
    for panel in [PanelZoneMode::None, PanelZoneMode::Model] {
        let mut model = frame_with_independent_section_bracing();
        model.panel_zone = panel;
        let mut app = App::default();
        app.load_model(model);
        app.run_linear_static(LoadCaseId(0));
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
        app.run_design_check();
        let reference = resolve_lateral_bracing_reference(&app.core.model, ElemId(0));
        let LateralBracingReference::Available {
            required_count,
            length_mm,
            lambda_y,
            ..
        } = reference
        else {
            panic!("{reference:?}")
        };
        assert_eq!((required_count, length_mm, lambda_y), (2, 20000.0, 200.0));
        let rows = &app.core.scoped.results.as_ref().unwrap().member_checks;
        let beam = rows.iter().find(|r| r.elem == ElemId(0)).unwrap();
        for row in &beam.positions {
            let sepika_design_jp::CheckOutcome::Checked(result) = &row.outcome else {
                panic!("{:?}", row.outcome)
            };
            assert!(result.detail.contains("（参考）n=2"));
            assert!(result.detail.contains("L=20000.000"));
            assert!(result.detail.contains("実配置・補剛性能は未検定"));
            assert!(!result.detail.contains("端条件未確認"));
            assert_eq!(result.components.len(), 2);
        }
        let last = 0;
        app.core.model.elements[last].end_cond[1] = EndCondition::Pinned;
        app.run_design_check();
        assert!(app
            .core
            .scoped
            .last_error
            .as_ref()
            .unwrap()
            .contains("一致しません"));
        assert!(app
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .member_checks
            .is_empty());
        app.core.model.elements[last].end_cond[1] = EndCondition::SemiRigid { k_theta: 1.0e10 };
        app.run_linear_static(LoadCaseId(0));
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
        let rows = &app.core.scoped.results.as_ref().unwrap().member_checks;
        let beam = rows.iter().find(|r| r.elem == ElemId(0)).unwrap();
        for row in &beam.positions {
            let sepika_design_jp::CheckOutcome::Checked(result) = &row.outcome else {
                panic!("{:?}", row.outcome)
            };
            assert!(result.detail.contains("算定不能（柱間両外端Fixed/Fixed"));
            assert_eq!(result.components.len(), 2);
        }
    }
}

mod wall_connection_entry_fixture {
    include!(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../sepika-solver/tests/support/wall_side_column.rs"
    ));
}

#[test]
fn wall_connection_gui_diagnostic_preserves_shared_stop_reason() {
    use sepika_core::model::ElementKind;
    let mut model = wall_connection_entry_fixture::wall_connection_fixture();
    for node in &mut model.nodes[..2] {
        node.restraint = sepika_core::dof::Dof6Mask::FIXED;
    }
    model
        .elements
        .retain(|element| element.kind != ElementKind::Wall);
    model.generated_wall_origins.clear();
    let mut app = App::default();
    app.load_model(model);
    assert_eq!(app.core.model.nodes.len(), 4);
    assert_eq!(app.core.model.elements.len(), 4);
    let mut duplicate = app.core.model.elements[0].clone();
    duplicate.id = ElemId(4);
    app.core.model.elements.push(duplicate);
    let expanded = sepika_core::wall_expand::expand_wall_elements(&app.core.model).0;
    let expected = sepika_element::factory::ensure_wall_side_column_analysis(
        &expanded,
        None,
        "線形解析",
        None,
    )
    .unwrap_err();
    assert!(expected.contains("同一側縁に側柱候補が重複"));
    app.run_diagnostics();
    assert!(
        app.core
            .scoped
            .diagnostics
            .iter()
            .any(|issue| issue.message.contains(&expected)),
        "{expected}: {:?}",
        app.core.scoped.diagnostics
    );
    let error = sepika_solver::statics::analysis::Analysis::prepare(&expanded)
        .err()
        .expect("同じ構造判定で停止")
        .to_string();
    assert!(error.contains(&expected), "{error}");
}

#[test]
fn fes_718_success_then_unavailable_never_keeps_capacity_source_or_verdict() {
    let mut app = fes_718_ready_app();
    let normal = app
        .compute_unconfirmed_holding_capacity()
        .expect("有効な方向別結果");
    assert_eq!(normal.0.stories[0].rs, 1.0);
    assert_eq!(normal.0.stories[0].re, 0.0);
    assert_eq!(normal.0.stories[0].fes, 1.0);
    assert!(normal.0.stories[0].qun > 0.0);
    assert!(app.core.scoped.holding_capacity_source.is_some());

    for (_, result) in app.core.scoped.results.as_mut().unwrap().statics_mut() {
        if let Some(Ok(parallel)) = &mut result.parallel_seismic {
            for (_, drift) in &mut parallel.story_drifts {
                *drift = 0.0;
            }
        }
    }
    let reason = app.compute_holding_capacity().err().expect("全層ゼロ変位");
    assert!(reason.contains("Rs 算定不能"), "{reason}");
    assert!(reason.contains("X"), "{reason}");
    assert!(app.core.scoped.holding_capacity_source.is_none());
    let csv = crate::summary::build_report_csv(&app);
    assert!(csv.contains("Rs 算定不能"));
    assert!(csv.contains("判定なし"));
    assert!(csv.contains("必要保有水平耐力・合否,算定不能"));
    assert!(app.compute_holding_capacity().is_err());
    assert!(app.core.scoped.holding_capacity_source.is_none());
}

#[test]
fn fes_718_missing_direction_and_zero_radius_stop_required_capacity() {
    let mut app = fes_718_ready_app();
    app.compute_unconfirmed_holding_capacity()
        .expect("有効な方向別結果");
    let y = app
        .core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .statics_mut()
        .iter_mut()
        .find(|(key, _)| *key == StaticCaseKey::Seismic(SeismicDir::Y))
        .unwrap();
    for (_, forces) in &mut y
        .1
        .parallel_seismic
        .as_mut()
        .unwrap()
        .as_mut()
        .unwrap()
        .story_element_forces
    {
        for (_, force) in forces.as_mut().unwrap() {
            *force = [0.0; 2];
        }
    }
    let reason = app.compute_holding_capacity().err().unwrap();
    assert!(reason.contains("Re 算定不能"), "{reason}");
    assert!(app.core.scoped.holding_capacity_source.is_none());
    app.core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .statics_mut()
        .retain(|(key, _)| *key != StaticCaseKey::Seismic(SeismicDir::Y));
    let reason = app.compute_holding_capacity().err().unwrap();
    assert!(
        reason.contains("地震静的 Y の解析結果がありません"),
        "{reason}"
    );
    assert!(crate::summary::build_report_csv(&app).contains("地震静的 Y の解析結果がありません"));
}

#[test]
fn fes_718_ovika_preserves_current_versions_and_rejects_legacy_analysis_or_design() {
    use sepika_core::result_contract::{ANALYSIS_CONTRACT_VERSION, DESIGN_CONTRACT_VERSION};
    let mut app = fes_718_ready_app();
    let normal_count = app.core.scoped.results.as_ref().unwrap().statics.len();
    for (_, result) in app.core.scoped.results.as_mut().unwrap().statics_mut() {
        result.parallel_seismic = None;
    }
    let path = test_tmp().join("fes_718_unavailable.ovika");
    app.save_project_to(path.clone());
    assert!(app.core.scoped.last_error.is_none());
    let mut reopened = App::default();
    reopened.open_project_from(path.clone());
    let results = reopened.core.scoped.results.as_ref().unwrap();
    assert_eq!(
        results.analysis_contract_version,
        Some(ANALYSIS_CONTRACT_VERSION)
    );
    assert_eq!(results.statics.len(), normal_count);
    assert!(crate::summary::build_report_csv(&reopened).contains("Rs 算定不能"));
    assert!(reopened.compute_holding_capacity().is_err());

    let mut original = fes_718_ready_app();
    original.run_design_check();
    assert!(original.core.scoped.last_error.is_none());
    assert!(!original
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .member_checks
        .is_empty());
    original.save_project_to(path.clone());
    reopened.open_project_from(path.clone());
    let current = reopened.core.scoped.results.as_ref().unwrap();
    assert_eq!(
        current.analysis_contract_version,
        Some(ANALYSIS_CONTRACT_VERSION)
    );
    assert_eq!(
        current.design_contract_version,
        Some(DESIGN_CONTRACT_VERSION)
    );
    assert_eq!(current.statics.len(), normal_count);
    assert!(!reopened
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .member_checks
        .is_empty());
    original
        .core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .design_contract_version = Some(20);
    let save_legacy = |source: &App| {
        let bytes = rmp_serde::to_vec_named(&SavedResults {
            bundle: source.core.scoped.results.as_ref().unwrap().clone(),
            last_static: source.core.scoped.last_static,
            pushover_view_dir: None,
            view_vibration_case: None,
            view_lumped_vibration_case: None,
            last_run: None,
        })
        .unwrap();
        sepika_io::ovika::save_ovika(
            &path,
            &source.core.model,
            sepika_io::ovika::OvikaExtras {
                results: Some(&bytes),
                ..Default::default()
            },
        )
        .unwrap();
    };
    save_legacy(&original);
    reopened.open_project_from(path.clone());
    let results = reopened.core.scoped.results.as_ref().unwrap();
    assert_eq!(results.statics.len(), normal_count);
    assert!(results.member_checks.is_empty());
    assert_eq!(
        results.analysis_contract_version,
        Some(ANALYSIS_CONTRACT_VERSION)
    );
    assert!(reopened
        .core
        .scoped
        .result_contract_notice
        .as_deref()
        .unwrap()
        .contains("旧契約"));
    let legacy = original.core.scoped.results.as_mut().unwrap();
    legacy.analysis_contract_version = Some(ANALYSIS_CONTRACT_VERSION - 1);
    legacy.design_contract_version = Some(DESIGN_CONTRACT_VERSION);
    save_legacy(&original);
    reopened.open_project_from(path.clone());
    let results = reopened.core.scoped.results.as_ref().unwrap();
    assert!(results.statics.is_empty());
    assert!(results.member_checks.is_empty());
    let reason = reopened
        .core
        .scoped
        .result_contract_notice
        .as_deref()
        .unwrap();
    assert!(
        reason.contains("解析")
            && reason.contains("旧契約")
            && reason.contains(&format!("保存版={}", ANALYSIS_CONTRACT_VERSION - 1))
    );
    let metrics = crate::summary::seismic_story_metrics(&reopened);
    assert!(!metrics.is_empty());
    assert!(metrics
        .iter()
        .all(|m| m.drift.is_err() && m.drift_ok.is_none()));
    assert!(crate::summary::build_report_csv(&reopened).contains("未計算: 地震静的"));
    assert!(reopened.compute_holding_capacity().is_err());
}

#[test]
fn steel601_secondary_input_failure_clears_design_results() {
    use sepika_core::ids::{MaterialId, SecondaryMemberId};
    use sepika_core::model::{
        SecondaryMember, SecondaryMemberAnchor, SecondaryMemberEnds, SupportMemberId,
    };
    let mut model = make_square_slab_test_model();
    model.slabs.clear();
    model.floor_assignment_regions = Default::default();
    model.floor_regions[0].slab_ids.clear();
    set_floor_test_self_weight_geometry(&mut model);
    let sid = SectionId(model.sections.len() as u32);
    let mut section = model.sections[0].clone();
    section.id = sid;
    section.frame_use = Some(sepika_core::model::FrameSectionUse::Beam);
    model
        .secondary_beam_bolts
        .insert(section.name.clone(), super::beam_bolt_tests::connection(2));
    model.sections.push(section);
    model.unassigned_beams.push(SecondaryMember {
        id: SecondaryMemberId(601),
        name: "入力検査用小梁".into(),
        section: Some(sid),
        ends: SecondaryMemberEnds::Cantilever {
            support: SecondaryMemberAnchor {
                support: SupportMemberId::Primary(ElemId(0)),
                position: 0.5,
            },
            free_end_vector: [0.0, 1000.0],
        },
        ..Default::default()
    });
    let material = MaterialId(model.materials.len() as u32);
    let mut steel = model.materials[0].clone();
    steel.id = material;
    model.materials.push(steel);
    model.sections[sid.index()].material = Some(material);
    let mut app = App::default();
    for case in [
        "unassigned",
        "missing-reference",
        "non-steel",
        "known-missing-thickness",
        "known-invalid-thickness",
        "known-out-of-range",
    ] {
        app.core.model = model.clone();
        app.core.scoped.last_error = None;
        app.run_design_check();
        assert!(
            app.core.scoped.last_error.is_none(),
            "{case}: {:?}",
            app.core.scoped.last_error
        );
        assert_eq!(
            app.core
                .scoped
                .results
                .as_ref()
                .unwrap()
                .design_contract_version,
            Some(sepika_core::result_contract::DESIGN_CONTRACT_VERSION)
        );
        let section = &mut app.core.model.sections[sid.index()];
        let steel = &mut app.core.model.materials[material.index()];
        match case {
            "unassigned" => section.material = None,
            "missing-reference" => section.material = Some(MaterialId(999)),
            "non-steel" => steel.category = sepika_core::model::MaterialCategory::Concrete,
            "known-missing-thickness" => {
                steel.name = "SS400".into();
                section.shape = None;
                section.thickness = None;
            }
            "known-invalid-thickness" => {
                steel.name = "SS400".into();
                section.shape = None;
                section.thickness = Some(-1.0);
            }
            "known-out-of-range" => {
                steel.name = "SS400".into();
                section.shape = None;
                section.thickness = Some(101.0);
            }
            _ => unreachable!(),
        }
        app.run_design_check();
        let error = app.core.scoped.last_error.as_deref().unwrap();
        assert!(error.contains("601"), "{case}: {error}");
        let reason = match case {
            "known-missing-thickness" | "known-invalid-thickness" => "板厚",
            "known-out-of-range" => "適用範囲",
            _ => "鋼材",
        };
        assert!(error.contains(reason), "{case}: {error}");
        let bundle = app.core.scoped.results.as_ref().unwrap();
        assert!(
            bundle.member_checks.is_empty()
                && bundle.beam_checks.is_empty()
                && bundle.slab_checks.is_empty(),
            "{case}"
        );
        assert_eq!(bundle.design_contract_version, None, "{case}");
        assert!(app.core.scoped.staleness.design_stale, "{case}");
        assert!(app.current_design_results().is_none(), "{case}");
        app.core.scoped.staleness.mark_fresh();
        assert!(app.current_design_results().is_none(), "{case}");
        assert!(
            !crate::summary::build_report_csv(&app).contains("全適合"),
            "{case}"
        );
    }
}

#[test]
fn steel601_holding_brace_rank_uses_listed_f_and_rejects_unlisted_grade_or_missing_thickness() {
    use sepika_core::ids::MaterialId;
    use sepika_core::model::{ElementKind, FrameSectionUse};
    use sepika_core::section_shape::SectionShape;
    use sepika_design_jp::secondary::holding_capacity::MemberRank;
    let mut model = with_explicit_pushover_gravity(crate::sample::portal_frame());
    model.panel_zone = sepika_core::model::PanelZoneMode::None;
    let mid = MaterialId(model.materials.len() as u32);
    let mut material = model.materials[0].clone();
    material.id = mid;
    material.name = "STKR490".into();
    material.fy = Some(100.0);
    model.materials.push(material);
    let sid = SectionId(model.sections.len() as u32);
    let mut section = SectionShape::SteelBox {
        height: 310.0,
        width: 310.0,
        thick: 10.0,
        horizontal_thick: 10.0,
        corner_r: Some(0.0),
    }
    .to_section(sid, "筋かい".into());
    section.material = Some(mid);
    section.frame_use = Some(FrameSectionUse::Brace);
    model.sections.push(section);
    let mut brace = model.elements[0].clone();
    brace.id = ElemId(model.elements.len() as u32);
    brace.kind = ElementKind::Brace;
    brace.nodes = smallvec::smallvec![NodeId(0), NodeId(3)];
    brace.section = Some(sid);
    let brace_id = brace.id;
    model.elements.push(brace);
    let mut app = App::default();
    app.load_model(model);
    app.generate_stories_action();
    app.run_preparation();
    let rows = &app
        .core
        .scoped
        .preparation
        .as_ref()
        .unwrap()
        .width_thickness;
    assert!(rows.iter().all(|row| row.section != sid));
    app.run_seismic(SeismicDir::X);
    app.run_seismic(SeismicDir::Y);
    app.core.analysis_cfg.push_steps = 10;
    app.run_pushover();
    select_holding_points(&mut app);
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    app.core.design_rank_auto = true;
    let (result, _) = app.compute_unconfirmed_holding_capacity().unwrap();
    // 細長比は約57で、F=325の境界890/√325≒49.4を超える。公称Fy=100ならFB。
    assert_eq!(
        result
            .member_ranks
            .iter()
            .find(|(id, _)| *id == brace_id)
            .unwrap()
            .1,
        MemberRank::FC
    );
    app.core.model.materials[mid.index()].name = "直接指定筋かい".into();
    let unlisted = app
        .compute_holding_capacity()
        .err()
        .expect("対応外の鋼材では保有水平耐力を判定できない");
    assert!(unlisted.contains("直接指定筋かい") && unlisted.contains("対応リスト"));
    app.core.model.materials[mid.index()].name = "SS400".into();
    app.core.model.sections[sid.index()].shape = None;
    app.core.model.sections[sid.index()].thickness = None;
    let error = app.compute_holding_capacity().err().expect("拒否される");
    assert!(
        error.contains(&format!("ElemId({})", brace_id.0)) && error.contains("板厚"),
        "{error}"
    );
}

#[test]
fn fl_sl_preparation_uses_sl_and_never_infers_missing_input_or_moves_nodes() {
    let mut app = App::default();
    app.load_model(fl_sl_acceptance_model());
    let coordinates: Vec<_> = app.core.model.nodes.iter().map(|n| n.coord).collect();
    app.generate_stories_action();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    assert_eq!(app.core.model.layers()[0].height, 3500.0);
    assert_eq!(app.core.model.layers()[0].structural_height_mm, 3400.0);
    assert!(app.core.model.diaphragms_of(StoryId(1)).all(|d| {
        d.slaves
            .iter()
            .all(|id| app.core.model.nodes[id.index()].coord[2] == 6400.0)
    }));
    assert_eq!(
        app.core.model.nodes[..coordinates.len()]
            .iter()
            .map(|n| n.coord)
            .collect::<Vec<_>>(),
        coordinates
    );
    assert!(app.core.model.explicit_story_of_node(NodeId(2)).is_none());
    app.core.model.stories[1].sl_offset_mm = None;
    app.generate_stories_action();
    assert!(app.core.scoped.last_error.as_ref().unwrap().contains("ΔSL"));
    assert!(app.core.model.stories[1].sl_offset_mm.is_none());
    assert!(!sepika_job::weight_preparation::weights_are_current(
        &app.core.model,
        app.core.analysis_cfg.mass_method
    ));
    assert!(
        sepika_solver::statics::analysis::precheck::model_issues(&app.core.model)
            .iter()
            .any(|issue| issue.message.contains("ΔSL"))
    );
}

#[test]
fn fl_sl_missing_offset_save_reopen_then_explicit_input_preserves_coordinates() {
    use sepika_core::model::Model;
    use sepika_edit::{SetStoryLevel, UndoStack};
    let mut model = fl_sl_acceptance_model();
    for story in &mut model.stories {
        story.sl_offset_mm = None;
    }
    let coordinates: Vec<_> = model.nodes.iter().map(|n| n.coord).collect();
    assert_eq!(
        model
            .stories
            .iter()
            .map(|s| s.elevation)
            .collect::<Vec<_>>(),
        [Some(3500.0), Some(7000.0)]
    );
    assert!(model.stories.iter().all(|s| s.sl_offset_mm.is_none()));
    assert!(sepika_load::story_gen::generate_stories(&model, None)
        .unwrap_err()
        .contains("ΔSL"));
    let path = std::env::temp_dir().join(format!(
        "sepika729-story-levels-{}.ovika",
        std::process::id()
    ));
    let roundtrip = |model: &Model| {
        sepika_io::ovika::save_ovika(&path, model, Default::default()).unwrap();
        sepika_io::ovika::load_ovika(&path).unwrap().model
    };
    model = roundtrip(&model);
    assert!(model.stories.iter().all(|s| s.sl_offset_mm.is_none()));
    let mut app = App::default();
    assert!(app.load_model(model.clone()));
    app.core.model.stories[0].elevation = None;
    app.save_project_to(path.clone());
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    app.open_project_from(path.clone());
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    assert!(app.core.model.stories[0].elevation.is_none());
    assert!(app.core.model.stories[1].sl_offset_mm.is_none());
    let mut undo = UndoStack::new();
    for (story, offset) in [(StoryId(0), -500.0), (StoryId(1), -600.0)] {
        assert!(undo.run(
            &mut model,
            Box::new(SetStoryLevel {
                story,
                name: format!("編集{}F", story.0 + 1),
                elevation: Some(if story.0 == 0 { 3500.0 } else { 7000.0 }),
                sl_offset_mm: Some(offset)
            })
        ));
    }
    assert_eq!(model.layers()[0].height, 3500.0);
    assert_eq!(model.layers()[0].structural_height_mm, 3400.0);
    assert_eq!(
        model.nodes.iter().map(|n| n.coord).collect::<Vec<_>>(),
        coordinates
    );
    let restored = roundtrip(&model);
    assert_eq!(restored.stories, model.stories);
    undo.undo(&mut model);
    assert!(model.stories[1].sl_mm().is_none());
    undo.redo(&mut model);
    assert_eq!(model.layers()[0].height, 3500.0);
    assert_eq!(model.stories[1].sl_mm(), Some(6400.0));
    std::fs::remove_file(path).unwrap();
}

#[test]
fn fl_sl_native_membership_removal_recomputes_automatic_owner_and_undo_redo() {
    use sepika_core::model::{Node, Story};
    use sepika_edit::{ApplyPreparedModel, SetStoryLevel, UndoStack};
    let mut model = sepika_core::model::Model::default();
    for (i, (fl, delta, z)) in [
        (500.0, -500.0, 0.0),
        (3500.0, -500.0, 3000.0),
        (7000.0, -600.0, 6400.0),
    ]
    .into_iter()
    .enumerate()
    {
        let id = StoryId(i as u32);
        let node = NodeId(i as u32);
        model.nodes.push(Node {
            id: node,
            coord: [0.0, 0.0, z],
            restraint: Default::default(),
            mass: None,
            story: Some(id),
            support_spring: None,
        });
        let mut story = Story::new(id, format!("{}F", i + 1), Some(fl), Some(delta));
        story.node_ids = vec![node];
        model.stories.push(story);
    }
    model.load_cases.push(sepika_core::model::LoadCase {
        origin: Default::default(),
        id: LoadCaseId(0),
        name: "DL".into(),
        kind: sepika_core::model::LoadCaseKind::Dead,
        nodal: vec![sepika_core::model::NodalLoad::manual(
            NodeId(1),
            [0.0, 0.0, -100.0, 0.0, 0.0, 0.0],
        )],
        member: vec![],
    });
    let initial = sepika_load::story_gen::generate_stories(&model, Some(LoadCaseId(0))).unwrap();
    let method = model.mass_method;
    sepika_job::weight_preparation::apply_generated_weights(&mut model, initial, method);
    assert_eq!(model.stories[1].seismic_weight, Some(100.0));
    let mut undo = UndoStack::new();
    let original = model.clone();
    let mut without_membership = model.clone();
    without_membership.nodes[1].story = None;
    without_membership.stories[1].node_ids.clear();
    assert!(undo.run(
        &mut model,
        Box::new(ApplyPreparedModel {
            prepared: without_membership
        })
    ));
    assert!(model.explicit_story_of_node(NodeId(1)).is_none());
    assert!(undo.run(
        &mut model,
        Box::new(SetStoryLevel {
            story: StoryId(1),
            name: "2F".into(),
            elevation: Some(3500.0),
            sl_offset_mm: Some(-1000.0)
        })
    ));
    let generated = sepika_load::story_gen::generate_stories(&model, Some(LoadCaseId(0))).unwrap();
    assert_eq!(generated.node_story[1], Some(StoryId(2)));
    assert_eq!(generated.stories[1].seismic_weight, Some(0.0));
    assert_eq!(generated.stories[2].seismic_weight, Some(100.0));
    assert!(generated.constraints.iter().all(|constraint| !matches!(constraint, sepika_core::model::Constraint::RigidDiaphragm { story, .. } if *story == StoryId(1))));
    let mut prepared = model.clone();
    let method = prepared.mass_method;
    sepika_job::weight_preparation::apply_generated_weights(&mut prepared, generated, method);
    assert!(undo.run(&mut model, Box::new(ApplyPreparedModel { prepared })));
    assert_eq!(model.nodes[1].story, Some(StoryId(2)));
    for _ in 0..3 {
        undo.undo(&mut model);
    }
    assert!(model.eq_ignoring_dofmap(&original));
    assert_eq!(model.explicit_story_of_node(NodeId(1)), Some(StoryId(1)));
    for _ in 0..3 {
        undo.redo(&mut model);
    }
    assert_eq!(model.nodes[1].story, Some(StoryId(2)));
}

#[path = "../../../sepika-core/tests/support/secondary_materialization_model.rs"]
mod secondary_materialization_fixture;

#[test]
fn independent_eccentric_beam_remains_in_floor_design_targets() {
    let mut app = App::default();
    app.core.model = secondary_materialization_fixture::model();
    app.core
        .model
        .secondary_beam_bolts
        .insert("H400小梁".into(), super::beam_bolt_tests::connection(2));
    app.core.model.elements[0].end_offsets_mm = [[0.0, 0.0, -300.0]; 2];
    let (beams, _, _) = sepika_design_jp::floor::floor_design_checks(&app.core.model).unwrap();
    assert_eq!(beams.len(), 1);
    assert!(beams[0].2.unchecked);
    app.core.model.elements[0].end_offsets_mm = [[0.0; 3]; 2];
    let (beams, _, reasons) =
        sepika_design_jp::floor::floor_design_checks(&app.core.model).unwrap();
    assert!(reasons.iter().any(|reason| reason.contains("重複")));
    assert_eq!(beams.len(), 1);
    assert!(beams[0].2.unchecked);
}

#[test]
fn rc_cantilever_released_torsion_mechanism_is_rejected_with_diaphragms() {
    use sepika_core::model::Constraint;
    use sepika_element::factory::build_behavior;
    use sepika_element::frame::beam::{i_end_torsion_release, RigidZoneRule};

    let mut bare = rc_cantilever_frame();
    sepika_element::frame::beam::apply_auto_rigid_zones(&mut bare, &RigidZoneRule::default());
    assert!(i_end_torsion_release(&bare.elements[0], &bare));
    assert!(!i_end_torsion_release(&bare.elements[1], &bare));
    let mechanism = [
        [0.0; 6],
        [0.0, 0.0, 0.0, 0.0, 0.0, 0.001],
        [0.0, 6.0, 0.0, 0.0, 0.0, 0.001],
    ];
    for element in &bare.elements {
        let data = element
            .nodes
            .iter()
            .flat_map(|n| mechanism[n.index()])
            .collect();
        let mut behavior = build_behavior(element, &bare);
        let ctx = sepika_element::behavior::Ctx { model: &bare };
        behavior
            .update_state(&sepika_element::behavior::LocalVec { data }, false, &ctx)
            .unwrap();
        let response = behavior.internal_force(&ctx);
        assert!(response.data.iter().all(|f| f.abs() < 1e-5));
    }
    let mut no_stories = App::default();
    no_stories.load_model(with_explicit_frame_gravity(rc_cantilever_frame()));
    no_stories.run_linear_static(LoadCaseId(0));
    assert!(no_stories
        .core
        .scoped
        .last_error
        .as_ref()
        .unwrap()
        .contains("FL・ΔSL"));
    assert!(no_stories.current_static().is_none());

    for explicit in [false, true] {
        let mut model = rc_cantilever_frame();
        model.stories = explicit_story_inputs(&[0.0, 3000.0]);
        if explicit {
            model.constraints.push(Constraint::rigid_diaphragm(
                StoryId(1),
                NodeId(1),
                vec![NodeId(2)],
            ));
        }
        let mut app = App::default();
        app.load_model(with_explicit_frame_gravity(model));
        app.run_linear_static(LoadCaseId(0));
        let error = app.core.scoped.last_error.as_ref().unwrap();
        assert!(error.contains("特異"), "{error}");
        assert!(app.current_static().is_none());
        assert_eq!(app.core.model.elements.len(), 2);
        assert_eq!(app.core.model.generated_masters.len(), 2);
    }
}

#[test]
fn rc_cantilever_keep_torsion_matches_independent_displacements_and_support_balance() {
    use sepika_core::model::{Constraint, GirderTorsionMode, LoadCase, LoadCaseKind, NodalLoad};
    use sepika_element::factory::build_behavior;
    use sepika_element::frame::beam::RigidZoneRule;
    use sepika_solver::statics::analysis::Analysis;

    let assert_close = |actual: f64, expected: f64| {
        let tolerance = 1e-10_f64.max(expected.abs() * 1e-8);
        assert!(
            (actual - expected).abs() <= tolerance,
            "actual={actual}, expected={expected}, tolerance={tolerance}"
        );
    };
    let mut model = rc_cantilever_frame();
    model.girder_torsion = GirderTorsionMode::Keep;
    model.load_cases.push(LoadCase {
        origin: Default::default(),
        id: LoadCaseId(0),
        name: "独立釣合い確認".into(),
        kind: LoadCaseKind::Wind,
        nodal: vec![NodalLoad::manual(
            NodeId(2),
            [0.0, 500.0, -1000.0, 0.0, 0.0, 0.0],
        )],
        member: vec![],
    });
    let mut bare = model.clone();
    sepika_element::frame::beam::apply_auto_rigid_zones(&mut bare, &RigidZoneRule::default());
    let bare_result = Analysis::prepare(&bare)
        .unwrap()
        .linear_static(LoadCaseId(0))
        .unwrap();
    let mut reference: Option<Vec<f64>> = None;
    for explicit in [false, true] {
        let mut input = model.clone();
        input.stories = explicit_story_inputs(&[0.0, 3000.0]);
        if explicit {
            input.constraints.push(Constraint::rigid_diaphragm(
                StoryId(1),
                NodeId(1),
                vec![NodeId(2)],
            ));
        }
        let mut app = App::default();
        app.load_model(with_explicit_frame_gravity(input));
        app.run_linear_static(LoadCaseId(0));
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
        let result = app.current_static().unwrap();
        assert_eq!(app.core.model.elements.len(), 2);
        assert_eq!(
            app.core.model.nodes[1].restraint,
            sepika_core::dof::Dof6Mask::FREE
        );
        assert_eq!(
            app.core.model.nodes[2].restraint,
            sepika_core::dof::Dof6Mask::FREE
        );
        let col = &app.core.model.elements[0];
        let beam = &app.core.model.elements[1];
        assert_eq!(col.rigid_zone.bending_arms_mm(), [[0.0, 200.0], [0.0, 0.0]]);
        assert_eq!(
            beam.rigid_zone.bending_arms_mm(),
            [[125.0, 0.0], [0.0, 0.0]]
        );
        let e = 23000.0;
        let g = e / 2.4;
        let col_i_mm4 = 10_800_000_000.0;
        let col_j_mm4 = 18_252_000_000.0;
        let beam_i_mm4 = 11_433_333_333.333_334;
        // X方向の片持ち梁しか接続しない柱のY方向曲げは柱全長で変形する。
        let uy_col_mm =
            500.0 * 3000_f64.powi(3) / (3.0 * e * col_i_mm4) + 500.0 * 3000.0 / (g * 300_000.0);
        let ry_col_rad = 1000.0 * 6000.0 * 2800.0 / (e * col_i_mm4);
        let rz_col_rad = 500.0 * 6000.0 * 3000.0 / (g * col_j_mm4);
        let expected_top = [
            1000.0 * 6000.0 * (3000_f64.powi(2) - 200_f64.powi(2)) / (2.0 * e * col_i_mm4),
            uy_col_mm,
            -1000.0 * 3000.0 / (e * 360_000.0),
            -500.0 * 3000_f64.powi(2) / (2.0 * e * col_i_mm4),
            ry_col_rad,
            rz_col_rad,
        ];
        let expected_tip = [
            expected_top[0],
            uy_col_mm + 6000.0 * rz_col_rad,
            expected_top[2]
                - 6000.0 * ry_col_rad
                - 1000.0 * 5875_f64.powi(3) / (3.0 * e * beam_i_mm4)
                - 1000.0 * 5875.0 / (g * (280_000.0 / 1.2)),
            expected_top[3],
            ry_col_rad + 1000.0 * 5875_f64.powi(2) / (2.0 * e * beam_i_mm4),
            rz_col_rad,
        ];
        for (actual, expected) in result.disp[1..3]
            .iter()
            .flatten()
            .zip(expected_top.into_iter().chain(expected_tip))
        {
            assert_close(*actual, expected);
        }
        for node in 1..3 {
            for dof in [0, 2, 4] {
                assert_close(result.disp[node][dof], bare_result.disp[node][dof]);
            }
        }
        let data = col
            .nodes
            .iter()
            .flat_map(|n| result.disp[n.index()])
            .collect();
        let mut behavior = build_behavior(col, &app.core.model);
        let ctx = sepika_element::behavior::Ctx {
            model: &app.core.model,
        };
        behavior
            .update_state(&sepika_element::behavior::LocalVec { data }, false, &ctx)
            .unwrap();
        let support = behavior.internal_force(&ctx);
        for (actual, expected) in support.data[..6].iter().zip([
            0.0,
            -500.0,
            1000.0,
            1_500_000.0,
            -6_000_000.0,
            -3_000_000.0,
        ]) {
            assert!(
                (*actual - expected).abs() < 1e-6,
                "actual={actual}, expected={expected}"
            );
        }
        if let Some(previous) = &reference {
            for (actual, expected) in result.disp[..3].iter().flatten().zip(previous) {
                assert_close(*actual, *expected);
            }
        }
        reference = Some(
            result.disp[..3]
                .iter()
                .flatten()
                .copied()
                .collect::<Vec<_>>(),
        );
    }
}

#[test]
fn multi_opening_mode_is_preserved_by_model_loading_and_preparation() {
    use sepika_core::model::MultiOpeningMode;
    for mode in [
        MultiOpeningMode::DefaultEnvelope,
        MultiOpeningMode::Equivalent,
        MultiOpeningMode::Envelope,
        MultiOpeningMode::Auto,
    ] {
        let mut model = seismic_freshness_fixture::two_storeys_with_weightless_steel_girders();
        model.multi_opening_mode = mode;
        let cases = model.load_cases.clone();
        let mut app = App::default();
        assert!(app.load_model(model));
        assert_eq!(app.core.model.multi_opening_mode, mode);
        assert_eq!(app.core.model.load_cases, cases);
        app.run_preparation();
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
        assert_eq!(app.core.model.multi_opening_mode, mode);
        let prepared = app.core.model.clone();
        let revision = app.core.scoped.undo.revision();
        app.run_preparation();
        assert!(app.core.model.eq_ignoring_dofmap(&prepared));
        assert_eq!(app.core.scoped.undo.revision(), revision);
    }
}

#[test]
fn ds871_public_entry_holds_both_rank_modes_and_clears_candidate_source() {
    use sepika_design_jp::secondary::holding_capacity::MemberRank;
    let mut app = fes_718_ready_app();
    for auto in [false, true] {
        for rank in [MemberRank::FA, MemberRank::FD] {
            app.core.design_rank_auto = auto;
            app.core.design_rank = rank;
            let candidate = app.compute_unconfirmed_holding_capacity().unwrap();
            assert!(candidate.0.stories[0].ds.is_finite());
            assert!(app.core.scoped.holding_capacity_source.is_some());
            let reason = app.compute_holding_capacity().err().unwrap();
            for text in ["Ds判定保留", "S非ヒンジ柱種別", "接合部 節点 ID"] {
                assert!(reason.contains(text), "auto={auto} rank={rank:?}: {reason}");
            }
            assert!(app.core.scoped.holding_capacity_source.is_none());
            assert!(app.core.scoped.holding_capacity_source.is_none());
            let csv = crate::summary::build_report_csv(&app);
            assert!(csv.contains("必要保有水平耐力・合否,算定不能"));
            assert!(csv.contains(&reason));
            assert!(!csv.contains("必要保有水平耐力を満足"));
        }
    }
}

#[test]
fn ds871_rc_conditions_exclude_orthogonal_beams_and_identify_joint_targets() {
    use sepika_core::model::{FrameSectionUse, MaterialCategory};
    let mut app = App::default();
    let mut model = crate::sample::portal_frame();
    model.materials[0].category = MaterialCategory::Concrete;
    model.materials[0].fc = Some(24.0);
    for section in &mut model.sections {
        section.shape = None;
    }
    let mut orthogonal = model.elements[2].clone();
    orthogonal.id = ElemId(model.elements.len() as u32);
    let mut end = model.nodes[2].clone();
    end.id = NodeId(model.nodes.len() as u32);
    end.coord = [
        model.nodes[2].coord[0],
        model.nodes[2].coord[1] + 3000.0,
        model.nodes[2].coord[2],
    ];
    orthogonal.nodes = smallvec::smallvec![NodeId(2), end.id];
    let mut beam_section = model.sections[orthogonal.section.unwrap().index()].clone();
    beam_section.id = SectionId(model.sections.len() as u32);
    beam_section.frame_use = Some(FrameSectionUse::Girder);
    orthogonal.section = Some(beam_section.id);
    let beam_id = orthogonal.id.0;
    model.sections.push(beam_section);
    model.nodes.push(end);
    model.elements.push(orthogonal);
    app.load_model(model);
    for direction in [SeismicDir::X, SeismicDir::Y] {
        app.core.scoped.pushover_view_dir = direction;
        let reason = app.holding_reasons(&[], &[]).join("\n");
        assert!(reason.contains("Ds算定階の崩壊時応力・破壊形式"));
        assert!(reason.contains("RC非ヒンジ柱種別"));
        assert!(reason.contains("対象だけの最低種別"));
        assert!(!reason.contains("露出柱脚"));
        let column = reason
            .lines()
            .find(|line| line.contains("RC非ヒンジ柱種別: 柱 ID 0、"))
            .unwrap();
        let expected = if direction == SeismicDir::X {
            "[2]".to_string()
        } else {
            format!("[{beam_id}]")
        };
        assert!(
            column.contains(&format!("接続梁 ID {expected}（直交梁を除く）")),
            "{column}"
        );
    }
}

#[test]
fn ds871_s_frame_detects_rc_foundation_beam_outside_layers_without_conversion() {
    use sepika_core::model::{FrameSectionUse, MaterialCategory};
    let mut app = App::default();
    let mut model = crate::sample::portal_frame();
    let mut concrete = model.materials[0].clone();
    concrete.id = MaterialId(model.materials.len() as u32);
    concrete.category = MaterialCategory::Concrete;
    concrete.fc = Some(24.0);
    let mut section = model.sections[0].clone();
    section.id = SectionId(model.sections.len() as u32);
    section.shape = None;
    section.material = Some(concrete.id);
    section.frame_use = Some(FrameSectionUse::Girder);
    let mut beam = model.elements[2].clone();
    beam.id = ElemId(model.elements.len() as u32);
    beam.section = Some(section.id);
    beam.nodes = smallvec::smallvec![NodeId(0), NodeId(1)];
    let beam_id = beam.id.0;
    model.materials.push(concrete);
    model.sections.push(section);
    model.elements.push(beam);
    for node in &mut model.nodes {
        node.story = Some(model.stories[usize::from(node.coord[2] > 0.)].id);
    }
    app.load_model(model);
    let reason = app.holding_reasons(&[], &[]).join("\n");
    assert!(
        reason.contains(&format!("RC梁 ID {beam_id}（層外を含む）")),
        "{reason}"
    );
    assert!(reason.contains("基礎梁用途・塑性ヒンジ・限定換算の適用条件・RCのFD回避"));
    assert!(reason.contains("一般適用しません"));
}

#[test]
fn ds871_old_design_is_invalidated_but_analysis_remains_and_ds_stays_on_hold() {
    use sepika_core::result_contract::{ANALYSIS_CONTRACT_VERSION, DESIGN_CONTRACT_VERSION};
    let mut app = fes_718_ready_app();
    app.run_design_check();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let original = app.core.scoped.results.as_ref().unwrap().clone();
    assert!(original.has_design_results());
    let (mut current, current_path) = super::result_contract_tests::restore(
        &app,
        Some(ANALYSIS_CONTRACT_VERSION),
        Some(DESIGN_CONTRACT_VERSION),
        "ds871-current-design",
    );
    assert!(current.current_design_results().is_some());
    assert!(current
        .compute_holding_capacity()
        .err()
        .unwrap()
        .contains("Ds判定保留"));
    std::fs::remove_file(current_path).unwrap();
    for saved_version in [39, 40, 41, 42, DESIGN_CONTRACT_VERSION + 1] {
        let (mut loaded, path) = super::result_contract_tests::restore(
            &app,
            Some(ANALYSIS_CONTRACT_VERSION),
            Some(saved_version),
            &format!("ds871-saved-design-{saved_version}"),
        );
        let stale = loaded.core.scoped.results.as_ref().unwrap();
        assert!(stale.has_analysis_results());
        assert!(stale.member_checks.is_empty());
        assert!(stale.wall_checks.is_empty());
        assert!(stale.beam_checks.is_empty());
        assert!(stale.slab_checks.is_empty());
        assert!(stale
            .joint_checks
            .iter()
            .all(|c| matches!(c.outcome, sepika_design_jp::CheckOutcome::Skipped { .. })));
        assert!(loaded.current_design_results().is_none());
        assert_eq!(
            stale.statics[0].1.member_forces,
            original.statics[0].1.member_forces
        );
        assert_eq!(stale.design_contract_version, None);
        assert!(loaded
            .core
            .scoped
            .result_contract_notice
            .as_ref()
            .unwrap()
            .contains(if saved_version < DESIGN_CONTRACT_VERSION {
                "旧契約"
            } else {
                "未来版"
            }));
        loaded.save_project_to(path.clone());
        let mut reopened = App::default();
        reopened.open_project_from(path.clone());
        assert!(reopened.core.scoped.last_error.is_none());
        assert!(reopened.current_design_results().is_none());
        assert!(reopened
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .has_analysis_results());
        let reason = reopened.compute_holding_capacity().err().unwrap();
        assert!(reason.contains("Ds判定保留"), "{reason}");
        assert!(
            reason.contains("未崩壊の確認済耐力Quは採用保留"),
            "{reason}"
        );
        assert!(reopened.core.scoped.holding_capacity_source.is_none());
        let csv = crate::summary::build_report_csv(&reopened);
        assert!(!csv.contains("柱脚の有無・形式"));
        assert!(!csv.contains("連層壁脚拘束のDs/Qu対応は採用保留"));
        reopened.run_design_check();
        assert!(reopened.core.scoped.last_error.is_none());
        assert_eq!(
            reopened
                .current_design_results()
                .unwrap()
                .design_contract_version,
            Some(DESIGN_CONTRACT_VERSION)
        );
        assert!(reopened.compute_holding_capacity().is_err());
        std::fs::remove_file(path).unwrap();
    }
}

#[test]
fn secondary_xy_display_offsets_preserve_floor_design_demand_results_and_physical_mass_transfer() {
    let mut app = App::default();
    app.core.model = make_floor_secondary_beam_test_model();
    let baseline = sepika_design_jp::floor::floor_design_checks(&app.core.model).unwrap();
    assert_eq!(baseline.0.len(), 1);
    assert!(baseline.0[0].2.m_max > 0.0);
    let baseline_design = baseline
        .0
        .iter()
        .map(|(_, _, r)| r.clone())
        .collect::<Vec<_>>();
    let baseline_mass = sepika_load::cascade::solve_with_basis(
        &app.core.model,
        |_| 0.003,
        true,
        sepika_load::cascade::SelfWeightBasis::MassEquiv,
    )
    .unwrap();
    let baseline_weight = sepika_load::cascade::solve(&app.core.model, |_| 0.003, true).unwrap();
    for member in app
        .core
        .model
        .floor_regions
        .iter_mut()
        .flat_map(|r| &mut r.secondary_beams)
    {
        member.end_offsets_mm = [[100.0, 200.0, 0.0], [-400.0, 500.0, 0.0]];
    }
    let actual = sepika_design_jp::floor::floor_design_checks(&app.core.model).unwrap();
    assert_eq!(
        baseline_design,
        actual
            .0
            .iter()
            .map(|(_, _, r)| r.clone())
            .collect::<Vec<_>>()
    );
    assert_eq!(baseline.1, actual.1);
    for (before, after) in [
        (
            baseline_mass,
            sepika_load::cascade::solve_with_basis(
                &app.core.model,
                |_| 0.003,
                true,
                sepika_load::cascade::SelfWeightBasis::MassEquiv,
            )
            .unwrap(),
        ),
        (
            baseline_weight,
            sepika_load::cascade::solve(&app.core.model, |_| 0.003, true).unwrap(),
        ),
    ] {
        assert!(!before.members.is_empty());
        for (id, expected) in before.members {
            let found = &after.members[&id];
            assert_eq!(found.end_points, expected.end_points);
            assert_eq!(found.reactions, expected.reactions);
            assert_eq!(found.member_loads, expected.member_loads);
        }
    }
}

#[test]
fn 上限強度倍率の入力範囲外は既存値を維持する() {
    let mut app = App::default();
    app.set_ultimate_upper_factor(0.1);
    assert_eq!(app.state().ultimate_upper_factor, 0.1);
    app.set_ultimate_upper_factor(2.0);
    app.core.scoped.staleness.unsaved_changes = false;
    for value in [0., 2.5, f64::NAN] {
        app.set_ultimate_upper_factor(value);
        assert_eq!(app.state().ultimate_upper_factor, 2.);
        assert!(!app.core.scoped.staleness.unsaved_changes);
    }
}

#[test]
fn 設計条件の変更だけでも未保存になり再読込できる() {
    let mut app = App::default();
    app.load_model(crate::sample::portal_frame());
    let path = test_tmp().join("changed-design-settings.ovika");
    app.save_project_to(path.clone());
    assert!(app.core.scoped.last_error.is_none());
    assert!(!app.core.scoped.staleness.unsaved_changes);
    std::fs::remove_file(&path).unwrap();
    app.set_design_rank_auto(app.state().design_rank_auto);
    assert!(!app.core.scoped.staleness.unsaved_changes);
    app.set_design_rank_auto(!app.state().design_rank_auto);
    assert!(app.core.scoped.staleness.unsaved_changes);
    app.save_project_to(path.clone());
    assert!(!app.core.scoped.staleness.unsaved_changes);
    app.set_ultimate_upper_factor(1.35);
    assert!(app.core.scoped.staleness.unsaved_changes);
    app.save_project_to(path.clone());
    let mut reopened = App::default();
    reopened.open_project_from(path.clone());
    std::fs::remove_file(path).unwrap();
    assert_eq!(
        reopened.state().design_rank_auto,
        app.state().design_rank_auto
    );
    assert_eq!(reopened.state().ultimate_upper_factor, 1.35);
}
