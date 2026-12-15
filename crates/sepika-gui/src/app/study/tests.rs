use serde::Serialize;

use super::*;
fn bytes(value: &impl Serialize) -> Vec<u8> {
    rmp_serde::to_vec_named(value).unwrap()
}

pub(crate) fn app() -> App {
    let mut app = App::default();
    let mut model = crate::sample::portal_frame();
    model.panel_zone = sepika_core::model::PanelZoneMode::None;
    let mut section = sepika_core::section_shape::SectionShape::SteelH {
        root_r: Some(13.0),
        height: 500.0,
        width: 250.0,
        web_thick: 10.0,
        flange_thick: 16.0,
    }
    .to_section(SectionId(2), "比較用大梁".into());
    section.frame_use = Some(sepika_core::model::FrameSectionUse::Girder);
    section.material = model.sections[1].material;
    model.sections.push(section);
    assert!(app.load_model(model));
    app.session.core.analysis_cfg.threads = 1;
    app
}

pub(super) fn assign(app: &mut App, section: u32) -> bool {
    let result = app.session.core.scoped.undo.run(
        &mut app.session.core.model,
        Box::new(sepika_edit::SetElementSection {
            elem: ElemId(2),
            section: Some(SectionId(section)),
        }),
    );
    if result {
        app.session.core.scoped.staleness.mark_edited();
    }
    result
}

pub(super) fn wait(app: &mut App) {
    let deadline = std::time::Instant::now() + std::time::Duration::from_secs(30);
    while app.session.studies.running.is_some() {
        assert!(app.pending_study_confirmation().is_none());
        app.poll_study_calculation();
        assert!(std::time::Instant::now() < deadline, "計算が完了しない");
        std::thread::sleep(std::time::Duration::from_millis(5));
    }
}

#[test]
fn workspace_search_and_study_headers_name_the_same_active_input_without_editing_it() {
    fn text(app: &mut App, surface: usize) -> String {
        let ctx = egui::Context::default();
        let mut rendered = String::new();
        for _ in 0..3 {
            let output = ctx.run_ui(
                egui::RawInput {
                    screen_rect: Some(egui::Rect::from_min_size(
                        egui::Pos2::ZERO,
                        egui::vec2(2600.0, 1800.0),
                    )),
                    ..Default::default()
                },
                |ui| match surface {
                    0 => app.workspace_panel(ui),
                    1 => app.study_window(ui.ctx()),
                    2 => {
                        app.open_search(ui);
                        app.search_ui(ui);
                    }
                    _ => unreachable!(),
                },
            );
            rendered = output
                .shapes
                .iter()
                .filter_map(|s| match &s.shape {
                    egui::Shape::Text(t) => Some(t.galley.text()),
                    _ => None,
                })
                .collect::<Vec<_>>()
                .join("\n");
        }
        rendered
    }
    let mut app = app();
    let s = app.create_study("案表示".into(), vec![ElemId(2)]).unwrap();
    let p = app
        .session
        .create_comparison(s, "断面比較A".into())
        .unwrap();
    app.session.start_study_calculation(s, 0).unwrap();
    wait(&mut app);
    for (location, expected) in [
        (Location::Main, "本案"),
        (Location::Proposal(s, 0), "基準案（読取専用）"),
        (Location::Proposal(s, p), "比較案「断面比較A」"),
        (
            Location::History(s, 0),
            "基準案 の準備後入力・結果（読取専用）",
        ),
        (
            Location::StartedInput(s, 0),
            "基準案 の計算開始時入力（読取専用）",
        ),
    ] {
        app.switch_study(location).unwrap();
        app.ui.scoped.reference_snapshot = None;
        let model = bytes(&app.session.core.model);
        let results = bytes(&app.session.core.scoped.results);
        let generation = app.input_reference();
        let revision = app.session.core.scoped.undo.revision();
        let workspace = text(&mut app, 0);
        assert!(
            workspace.contains(&format!("{expected} · 編集世代")),
            "{workspace}"
        );
        assert!(
            workspace.contains(&format!("領域1 · {expected}")),
            "{workspace}"
        );
        assert_eq!(
            workspace.contains("属性・検索・Undo / Redo の対象: 本案"),
            location == Location::Main
        );
        app.ui.study.window_open = true;
        let study = text(&mut app, 1);
        assert!(
            study.contains(&format!("表示・編集先: {expected}")),
            "{study}"
        );
        let search = text(&mut app, 2);
        assert!(
            search.contains(&format!("検索元: {expected} / 領域1")),
            "{search}"
        );
        assert_eq!(bytes(&app.session.core.model), model);
        assert_eq!(bytes(&app.session.core.scoped.results), results);
        assert_eq!(app.input_reference(), generation);
        assert_eq!(app.session.core.scoped.undo.revision(), revision);
    }
}

#[test]
fn retained_result_views_apply_contract_input_and_panel_gates_without_changing_saved_evidence() {
    use sepika_core::result_contract::{ANALYSIS_CONTRACT_VERSION, DESIGN_CONTRACT_VERSION};
    let mut app = app();
    let s = app
        .create_study("結果有効性".into(), vec![ElemId(2)])
        .unwrap();
    app.session.start_study_calculation(s, 0).unwrap();
    wait(&mut app);
    app.switch_study(Location::History(s, 0)).unwrap();
    let check = app
        .session
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .member_checks[0]
        .clone();
    let display = references::DisplayConditions {
        position: Some(check.positions[0].xi),
        ..Default::default()
    };
    let original = app
        .recorded_target_result_reference(
            ResultInputKey::Design,
            references::ReferenceTarget::Member(check.elem),
            display.clone(),
        )
        .unwrap();
    app.select_displayed_result(StaticKey::Case(StaticCaseKey::User(LoadCaseId(0))));
    let extra = app
        .recorded_target_result_reference(
            ResultInputKey::Design,
            references::ReferenceTarget::Member(check.elem),
            display,
        )
        .unwrap();
    app.session
        .core
        .scoped
        .references
        .fixed_results
        .push(extra.clone());
    app.session.retain_study_view_references();
    assert_eq!(
        app.session.studies.items[s].runs[0]
            .result_view_references
            .evidence
            .len(),
        1
    );
    app.switch_study(Location::Main).unwrap();
    let valid = bytes(&app.saved_studies());
    let path = std::env::temp_dir().join(format!(
        "sepika-study-validity-{}.ovika",
        uuid::Uuid::new_v4()
    ));
    for additional in [false, true] {
        for scenario in [
            "exact",
            "analysis-missing",
            "analysis-old",
            "analysis-future",
            "design-missing",
            "design-old",
            "design-future",
            "static-input-missing",
            "static-input-mismatch",
            "design-input-missing",
            "design-input-mismatch",
            "unsupported-panel",
        ] {
            app.session
                .restore_studies(rmp_serde::from_slice(&valid).unwrap())
                .unwrap();
            let run = &mut app.session.studies.items[s].runs[0];
            let (input, bundle, last) = if additional {
                let evidence = &mut run.result_view_references.evidence[0];
                (
                    &mut evidence.input,
                    &mut evidence.bundle,
                    evidence.last_static,
                )
            } else {
                (
                    &mut run.prepared,
                    run.results.as_mut().unwrap(),
                    run.last_static,
                )
            };
            let static_key = match last.unwrap() {
                StaticKey::Case(key) => ResultInputKey::Static(key),
                StaticKey::Combo(index) => ResultInputKey::Combo(bundle.combos[index].0.clone()),
            };
            match scenario {
                "analysis-missing" => bundle.analysis_contract_version = None,
                "analysis-old" => {
                    bundle.analysis_contract_version = Some(ANALYSIS_CONTRACT_VERSION - 1)
                }
                "analysis-future" => {
                    bundle.analysis_contract_version = Some(ANALYSIS_CONTRACT_VERSION + 1)
                }
                "design-missing" => bundle.design_contract_version = None,
                "design-old" => bundle.design_contract_version = Some(DESIGN_CONTRACT_VERSION - 1),
                "design-future" => {
                    bundle.design_contract_version = Some(DESIGN_CONTRACT_VERSION + 1)
                }
                "static-input-missing" => {
                    bundle.input_records.retain(|(key, _)| *key != static_key)
                }
                "design-input-missing" => bundle
                    .input_records
                    .retain(|(key, _)| *key != ResultInputKey::Design),
                "static-input-mismatch" => {
                    let mut other = Session::default();
                    other.core = input.core();
                    other.core.model.materials[0].young *= 0.9;
                    let different = other.result_input(&static_key);
                    bundle
                        .input_records
                        .iter_mut()
                        .find(|(key, _)| *key == static_key)
                        .unwrap()
                        .1 = different;
                }
                "design-input-mismatch" => {
                    let mut other = Session::default();
                    other.core = input.core();
                    other.core.scoped.results = Some(bundle.clone());
                    other.core.scoped.last_static = last;
                    other.core.analysis_cfg.rc_damage_control =
                        !other.core.analysis_cfg.rc_damage_control;
                    other.run_design_check();
                    let different = other
                        .core
                        .scoped
                        .results
                        .as_ref()
                        .unwrap()
                        .input_records
                        .iter()
                        .find(|(key, _)| *key == ResultInputKey::Design)
                        .unwrap()
                        .1
                        .clone();
                    let record = bundle
                        .input_records
                        .iter_mut()
                        .find(|(key, _)| *key == ResultInputKey::Design)
                        .unwrap();
                    assert!(record.1 != different, "異なる検定条件の生成入力");
                    record.1 = different;
                }
                "unsupported-panel" => {
                    let mut pipe = sepika_core::section_shape::SectionShape::SteelPipe {
                        outer_dia: 400.0,
                        thick: 12.0,
                    }
                    .to_section(SectionId(1), "未対応パネルの鋼管大梁".into());
                    pipe.frame_use = Some(sepika_core::model::FrameSectionUse::Girder);
                    pipe.material = input.model.sections[1].material;
                    input.model.sections[1] = pipe;
                }
                "exact" => {}
                _ => unreachable!(),
            }
            let stored = bytes(&app.session.studies.items[s].runs[0]);
            app.save_project_to(path.clone());
            assert!(app.session.core.scoped.last_error.is_none());
            let mut loaded = App::default();
            loaded.open_project_from(path.clone());
            assert!(loaded.session.core.scoped.last_error.is_none());
            loaded.switch_study(Location::History(s, 0)).unwrap();
            let reference = if additional { &extra } else { &original };
            let visible = if additional {
                {
                    loaded.activate_study_result_reference(reference);
                    &loaded
                }
            } else {
                &loaded
            };
            if scenario == "exact" {
                assert!(!visible.core.scoped.staleness.results_stale);
                assert!(!visible.core.scoped.staleness.design_stale);
                assert!(visible.require_selected_static_input().is_ok());
                assert!(visible.current_design_results().is_some());
                assert!(loaded.resolve_result_reference(reference).is_ok());
            } else {
                assert!(
                    visible.current_design_results().is_none(),
                    "{additional}/{scenario}"
                );
                assert!(
                    visible.core.scoped.staleness.design_stale,
                    "{additional}/{scenario}"
                );
                if scenario.starts_with("design-") {
                    assert!(
                        visible.require_selected_static_input().is_ok(),
                        "{additional}/{scenario}"
                    );
                    assert!(!visible.core.scoped.staleness.results_stale);
                } else {
                    assert!(
                        visible.core.scoped.staleness.results_stale,
                        "{additional}/{scenario}"
                    );
                    assert!(
                        visible.core.scoped.last_static.is_none(),
                        "{additional}/{scenario}"
                    );
                    assert!(visible
                        .core
                        .scoped
                        .results
                        .as_ref()
                        .unwrap()
                        .member_forces
                        .is_empty());
                    if !additional || std::ptr::eq(visible, &loaded) {
                        assert!(visible.ui.scoped.nav.focus_result.is_none());
                        assert!(visible.active_viewport().static_key.is_none());
                        assert!(visible.active_viewport().static_unavailable);
                    }
                    if scenario == "unsupported-panel" {
                        assert!(visible
                            .core
                            .scoped
                            .last_notice
                            .as_ref()
                            .is_some_and(|n| n.contains("標準パネル")));
                    } else {
                        assert!(visible.core.scoped.result_contract_notice.is_some());
                    }
                }
                assert!(
                    loaded.resolve_result_reference(reference).is_err(),
                    "{additional}/{scenario}"
                );
            }
            assert_eq!(
                bytes(&loaded.session.studies.items[s].runs[0]),
                stored,
                "{additional}/{scenario}"
            );
            loaded.save_project_to(path.clone());
            assert!(loaded.session.core.scoped.last_error.is_none());
            let mut restored = App::default();
            restored.open_project_from(path.clone());
            assert_eq!(
                bytes(&restored.session.studies.items[s].runs[0]),
                stored,
                "{additional}/{scenario}"
            );
        }
    }
    std::fs::remove_file(path).unwrap();
}

#[test]
fn proposals_isolate_input_undo_and_incomplete_drafts() {
    let mut app = app();
    let main = bytes(&app.session.core.model);
    let s = app
        .create_study("梁断面の検討".into(), vec![ElemId(2)])
        .unwrap();
    let fixed = app.session.studies.items[s].fixed[0].clone();
    assert_eq!(
        app.resolve_study_fixed_target(s, &fixed).unwrap(),
        references::ReferenceTarget::Member(ElemId(2))
    );
    let a = app.session.create_comparison(s, "案A".into()).unwrap();
    let b = app.session.create_comparison(s, "案B".into()).unwrap();
    app.switch_study(Location::Proposal(s, a)).unwrap();
    app.ui.scoped.node_edit = vec![["-".into(), "".into(), "".into()]];
    assert!(assign(&mut app, 2));
    assert!(app.session.core.scoped.undo.can_undo());
    assert!(!app.session.core.scoped.undo.run(
        &mut app.session.core.model,
        Box::new(sepika_edit::SetNodeCoord {
            node: NodeId(0),
            coord: [20., 0., 0.]
        })
    ));
    assert!(!app.session.core.scoped.undo.run(
        &mut app.session.core.model,
        Box::new(sepika_edit::SetElementSection {
            elem: ElemId(0),
            section: Some(SectionId(2))
        })
    ));
    assert!(!assign(&mut app, 0));
    app.switch_study(Location::Proposal(s, b)).unwrap();
    assert_eq!(bytes(&app.session.core.model), main);
    assert!(!app.session.core.scoped.undo.can_undo());
    app.switch_study(Location::Proposal(s, 0)).unwrap();
    assert!(!assign(&mut app, 2));
    assert_eq!(bytes(&app.session.core.model), main);
    app.switch_study(Location::Proposal(s, a)).unwrap();
    assert_eq!(app.ui.scoped.node_edit[0][0], "-");
    app.session
        .core
        .scoped
        .undo
        .undo(&mut app.session.core.model);
    assert_eq!(bytes(&app.session.core.model), main);
    app.session
        .core
        .scoped
        .undo
        .redo(&mut app.session.core.model);
    assert_eq!(
        app.session.core.model.elements[2].section,
        Some(SectionId(2))
    );
    app.switch_study(Location::Main).unwrap();
    assert_eq!(bytes(&app.session.core.model), main);
    assert!(!app.session.core.scoped.undo.can_undo());
}

#[test]
fn historical_design_shows_checks_without_quantity_or_input_changes() {
    fn frame(ctx: &egui::Context, app: &mut App) -> egui::FullOutput {
        ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(2200.0, 2000.0),
                )),
                ..Default::default()
            },
            |ui| app.design_tab_panel(ui),
        )
    }
    let mut app = app();
    let s = app.create_study("閲覧".into(), vec![ElemId(2)]).unwrap();
    app.session.start_study_calculation(s, 0).unwrap();
    wait(&mut app);
    app.switch_study(Location::History(s, 0)).unwrap();
    let before = bytes(&app.session.core.model);
    let cfg = bytes(&app.session.core.analysis_cfg);
    let log = app.session.core.log.entries.len();
    let generation = app.input_reference();
    let ctx = egui::Context::default();
    for _ in 0..3 {
        let output = frame(&ctx, &mut app);
        let labels: Vec<_> = output
            .shapes
            .iter()
            .filter_map(|shape| match &shape.shape {
                egui::Shape::Text(text) => Some(text.galley.text()),
                _ => None,
            })
            .collect();
        assert!(labels.contains(&"検定表"));
        assert!(labels.contains(&"終局検定"));
        assert!(!labels.contains(&"数量積算"));
    }
    assert_eq!(app.session.core.log.entries.len(), log);
    assert!(app.session.core.scoped.last_error.is_none());
    assert_eq!(app.input_reference(), generation);
    assert_eq!(bytes(&app.session.core.model), before);
    assert_eq!(bytes(&app.session.core.analysis_cfg), cfg);
    assert_eq!(app.session.core.log.entries.len(), log);
    assert_eq!(app.input_reference(), generation);
    let mut changed = app.session.core.analysis_cfg;
    changed.threads += 1;
    assert!(!app.commit_analysis_settings(changed));
    assert_eq!(bytes(&app.session.core.analysis_cfg), cfg);
}

#[test]
fn annotations_on_both_retained_input_views_survive_switch_save_and_reload_without_mutating_evidence(
) {
    let mut app = app();
    let s = app
        .create_study("参照の保持".into(), vec![ElemId(2)])
        .unwrap();
    app.session.start_study_calculation(s, 0).unwrap();
    wait(&mut app);
    let input = bytes(&app.session.studies.items[s].runs[0].input);
    let prepared = bytes(&app.session.studies.items[s].runs[0].prepared);
    let results = bytes(&app.session.studies.items[s].runs[0].results);
    app.switch_study(Location::History(s, 0)).unwrap();
    app.select_member(ElemId(2));
    app.freeze_selected_references().unwrap();
    let target = app.session.core.scoped.references.fixed[0].clone();
    let result = app
        .result_reference(
            target.clone(),
            ResultInputKey::Static(StaticCaseKey::User(LoadCaseId(0))),
            app.current_display_conditions().unwrap(),
        )
        .unwrap();
    app.session
        .core
        .scoped
        .references
        .fixed_results
        .push(result.clone());
    app.session.core.scoped.staleness.mark_non_calc_edited();
    app.switch_study(Location::Main).unwrap();
    assert!(app.project_unsaved());
    app.switch_study(Location::History(s, 0)).unwrap();
    assert_eq!(
        app.session.core.scoped.references.fixed,
        vec![target.clone()]
    );
    assert_eq!(
        app.session.core.scoped.references.fixed_results,
        vec![result.clone()]
    );
    let path = std::env::temp_dir().join(format!(
        "sepika-study-annotations-{}.ovika",
        uuid::Uuid::new_v4()
    ));
    app.save_project_to(path.clone());
    assert!(app.session.core.scoped.last_error.is_none());
    assert!(!app.project_unsaved());
    assert_eq!(
        app.session.core.scoped.references.fixed_results,
        vec![result.clone()]
    );
    let mut first = App::default();
    first.open_project_from(path.clone());
    first
        .show_reference(&target, references::ReferenceView::Table, true)
        .unwrap();
    assert_eq!(first.studies.active, Location::History(s, 0));
    assert!(first.resolve_result_reference(&result).is_ok());
    app.switch_study(Location::StartedInput(s, 0)).unwrap();
    app.select_member(ElemId(2));
    app.freeze_selected_references().unwrap();
    let raw = app.session.core.scoped.references.fixed[0].clone();
    app.switch_study(Location::Main).unwrap();
    assert!(app.project_unsaved());
    app.switch_study(Location::StartedInput(s, 0)).unwrap();
    assert_eq!(app.session.core.scoped.references.fixed, vec![raw.clone()]);
    app.save_project_to(path.clone());
    assert!(app.session.core.scoped.last_error.is_none());
    assert!(!app.project_unsaved());
    assert_eq!(app.session.core.scoped.references.fixed, vec![raw.clone()]);
    let run = &app.session.studies.items[s].runs[0];
    assert_eq!(bytes(&run.input), input);
    assert_eq!(bytes(&run.prepared), prepared);
    assert_eq!(bytes(&run.results), results);
    let mut loaded = App::default();
    loaded.open_project_from(path.clone());
    assert!(loaded.session.core.scoped.last_error.is_none());
    loaded.switch_study(Location::StartedInput(s, 0)).unwrap();
    loaded
        .show_reference(&raw, references::ReferenceView::Table, true)
        .unwrap();
    assert_eq!(loaded.session.studies.active, Location::StartedInput(s, 0));
    assert!(loaded.resolve_target_reference(&raw).is_ok());
    loaded
        .show_result_reference(&result, references::ReferenceView::Table, true)
        .unwrap();
    assert_eq!(loaded.session.studies.active, Location::History(s, 0));
    assert_eq!(
        loaded.session.core.scoped.references.fixed_results,
        vec![result.clone()]
    );
    assert!(loaded.resolve_result_reference(&result).is_ok());
    let run = &loaded.session.studies.items[s].runs[0];
    assert_eq!(bytes(&run.input), input);
    assert_eq!(bytes(&run.prepared), prepared);
    assert_eq!(bytes(&run.results), results);
    std::fs::remove_file(path).unwrap();
}

#[test]
fn all_preparation_warnings_and_diagnostics_survive_completion_roundtrip_and_history_display() {
    let mut app = app();
    let mut pipe = sepika_core::section_shape::SectionShape::SteelPipe {
        outer_dia: 400.0,
        thick: 12.0,
    }
    .to_section(SectionId(1), "鋼管大梁".into());
    pipe.frame_use = Some(sepika_core::model::FrameSectionUse::Girder);
    pipe.material = app.session.core.model.sections[1].material;
    app.session.core.model.sections[1] = pipe;
    app.session.core.model.panel_zone = sepika_core::model::PanelZoneMode::Model;
    app.session
        .core
        .model
        .load_cases
        .push(sepika_core::model::LoadCase {
            id: LoadCaseId(2),
            name: "未設定の風荷重".into(),
            kind: sepika_core::model::LoadCaseKind::Wind,
            origin: Default::default(),
            nodal: Vec::new(),
            member: Vec::new(),
        });
    app.session
        .core
        .model
        .combinations
        .push(sepika_core::model::LoadCombination {
            name: "空水平力の診断".into(),
            terms: vec![(LoadCaseId(2), 1.0)],
        });
    let s = app
        .create_study("複数警告の確認".into(), vec![ElemId(2)])
        .unwrap();
    app.session.start_study_calculation(s, 0).unwrap();
    wait(&mut app);
    let run = &app.session.studies.items[s].runs[0];
    let warnings = run
        .log
        .iter()
        .filter(|e| {
            e.level == LogLevel::Notice
                && e.message.contains("パネルせん断変形をモデル化できません")
        })
        .map(|e| e.message.clone())
        .collect::<Vec<_>>();
    assert!(
        warnings.len() >= 2,
        "保持したログ: {:?}",
        run.log.iter().map(|e| &e.message).collect::<Vec<_>>()
    );
    assert!(warnings.iter().any(|m| m.contains("接合部 ID 2")));
    assert!(warnings.iter().any(|m| m.contains("接合部 ID 3")));
    let log = bytes(&run.log);
    let diagnostics = bytes(&run.diagnostics);
    assert!(run
        .diagnostics
        .iter()
        .any(|d| d.severity == DiagSeverity::Warning && d.message.contains("未設定の風荷重")));
    let path = std::env::temp_dir().join(format!(
        "sepika-study-warnings-{}.ovika",
        uuid::Uuid::new_v4()
    ));
    app.switch_study(Location::History(s, 0)).unwrap();
    app.save_project_to(path.clone());
    assert!(app.session.core.scoped.last_error.is_none());
    let mut loaded = App::default();
    loaded.open_project_from(path.clone());
    assert!(loaded.session.core.scoped.last_error.is_none());
    assert_eq!(bytes(&loaded.session.studies.items[s].runs[0].log), log);
    assert_eq!(
        bytes(&loaded.session.studies.items[s].runs[0].diagnostics),
        diagnostics
    );
    loaded.switch_study(Location::History(s, 0)).unwrap();
    assert_eq!(bytes(&loaded.session.core.log.entries), log);
    assert_eq!(bytes(&loaded.session.core.scoped.diagnostics), diagnostics);
    assert!(!loaded.session.core.scoped.staleness.diagnostics_stale);
    let ctx = egui::Context::default();
    let output = ctx.run_ui(
        egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                egui::vec2(4000.0, 4000.0),
            )),
            ..Default::default()
        },
        |ui| show_log(&loaded.session.core.log, ui),
    );
    let rendered = output
        .shapes
        .iter()
        .filter_map(|s| match &s.shape {
            egui::Shape::Text(t) => Some(t.galley.text()),
            _ => None,
        })
        .collect::<Vec<_>>()
        .join("\n");
    for warning in warnings {
        assert!(rendered.contains(&warning), "表示されない警告: {warning}");
    }
    std::fs::remove_file(path).unwrap();
}

#[test]
fn saved_design_references_retain_only_their_recomputed_evidence_across_selection_save_and_reload()
{
    fn assert_popup(app: &App, reference: &references::ResultReference) {
        let Some(Location::History(s, r)) = app.study_result_location(reference) else {
            panic!("参照根拠がない")
        };
        let (input, bundle, _) = app.session.studies.items[s].runs[r]
            .referenced_result(reference)
            .unwrap();
        let before = bytes(&app.session.core.scoped.results);
        let generation = app.input_reference();
        let evidence = bytes(&app.session.studies.items[s].runs[r]);
        let popup = app.recorded_result_input(reference).unwrap();
        assert_eq!(bytes(&popup.model), bytes(&input.model));
        assert_eq!(
            bytes(&app.result_input_snapshot(reference).unwrap()),
            bytes(&input.model)
        );
        match popup.settings {
            references::RecordedSettings::Design {
                short_term,
                rc_damage_control,
                qd_method,
                steel_compression_method,
                steel_route_two,
                wall_safety,
                source,
            } => {
                assert_eq!(short_term, input.settings.design_term == LoadTerm::Short);
                assert_eq!(
                    rc_damage_control,
                    input.settings.analysis_cfg.rc_damage_control
                );
                assert_eq!(qd_method, input.settings.analysis_cfg.qd_method);
                assert_eq!(
                    steel_compression_method,
                    input.settings.analysis_cfg.steel_compression_method
                );
                assert_eq!(steel_route_two, input.settings.analysis_cfg.steel_route_two);
                assert_eq!(wall_safety, input.settings.analysis_cfg.rc_wall_safety);
                assert_eq!(source.map(|(key, _)| key), bundle.design_source);
            }
            _ => panic!("検定条件ではない"),
        }
        assert_eq!(bytes(&app.session.core.scoped.results), before);
        assert_eq!(app.input_reference(), generation);
        assert_eq!(bytes(&app.session.studies.items[s].runs[r]), evidence);
    }
    let mut app = app();
    let s = app
        .create_study("検定参照".into(), vec![ElemId(2)])
        .unwrap();
    app.session.start_study_calculation(s, 0).unwrap();
    wait(&mut app);
    let original = bytes(&app.session.studies.items[s].runs[0].results);
    app.switch_study(Location::History(s, 0)).unwrap();
    let key = StaticKey::Case(StaticCaseKey::User(LoadCaseId(0)));
    app.select_member(ElemId(2));
    app.freeze_selected_references().unwrap();
    let original_reference = app
        .result_reference(
            app.session.core.scoped.references.fixed[0].clone(),
            ResultInputKey::Design,
            app.current_display_conditions().unwrap(),
        )
        .unwrap();
    app.session
        .core
        .scoped
        .references
        .fixed_results
        .push(original_reference.clone());
    app.session.core.scoped.staleness.mark_non_calc_edited();
    app.session.retain_study_view_references();
    let mut saved = vec![original_reference];
    for _ in 0..2 {
        app.select_displayed_result(key);
        app.select_member(ElemId(2));
        app.freeze_selected_references().unwrap();
        let target = app.session.core.scoped.references.fixed[0].clone();
        let reference = app
            .result_reference(
                target,
                ResultInputKey::Design,
                app.current_display_conditions().unwrap(),
            )
            .unwrap();
        app.session
            .core
            .scoped
            .references
            .fixed_results
            .push(reference.clone());
        app.session.core.scoped.staleness.mark_non_calc_edited();
        app.session.retain_study_view_references();
        saved.push(reference);
    }
    let static_reference = app
        .result_reference(
            app.session.core.scoped.references.fixed[0].clone(),
            ResultInputKey::Static(StaticCaseKey::User(LoadCaseId(0))),
            app.current_display_conditions().unwrap(),
        )
        .unwrap();
    app.session
        .core
        .scoped
        .references
        .fixed_results
        .push(static_reference.clone());
    app.session.core.scoped.staleness.mark_non_calc_edited();
    app.session.retain_study_view_references();
    assert_ne!(saved[0].run, saved[1].run);
    assert_eq!(
        app.session.studies.items[s].runs[0]
            .result_view_references
            .evidence
            .len(),
        2
    );
    assert!(app.resolve_result_reference(&saved[0]).is_ok());
    app.switch_study(Location::Main).unwrap();
    for reference in &saved {
        assert_popup(&app, reference);
    }
    app.switch_study(Location::History(s, 0)).unwrap();
    for reference in [&saved[0], &saved[1], &saved[0], &saved[2]] {
        assert_popup(&app, reference);
        assert!(app.resolve_result_reference(reference).is_ok());
        app.show_result_reference(reference, references::ReferenceView::Table, true)
            .unwrap();
        assert_eq!(
            app.selected_design_source(),
            app.session
                .core
                .scoped
                .results
                .as_ref()
                .unwrap()
                .design_source
        );
        assert_eq!(
            app.ui.scoped.nav.focus_result,
            app.session.core.scoped.last_static
        );
        assert_eq!(
            app.active_viewport().static_key,
            app.session.core.scoped.last_static
        );
        assert!(app
            .session
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .reference_runs
            .iter()
            .any(|(key, id)| *key == ResultInputKey::Design && *id == reference.run));
    }
    app.show_result_reference(&static_reference, references::ReferenceView::Table, true)
        .unwrap();
    assert_eq!(app.session.core.scoped.last_static, Some(key));
    assert_eq!(app.ui.scoped.nav.focus_result, Some(key));
    assert_eq!(app.active_viewport().static_key, Some(key));
    app.show_result_reference(&saved[0], references::ReferenceView::Table, true)
        .unwrap();
    assert!(app
        .session
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .reference_runs
        .iter()
        .any(|(key, id)| *key == ResultInputKey::Design && *id == saved[0].run));
    app.select_displayed_result(key);
    let path = std::env::temp_dir().join(format!(
        "sepika-study-design-reference-{}.ovika",
        uuid::Uuid::new_v4()
    ));
    app.save_project_to(path.clone());
    assert!(app.session.core.scoped.last_error.is_none());
    assert!(!app.project_unsaved());
    assert_eq!(
        app.session.studies.items[s].runs[0]
            .result_view_references
            .evidence
            .len(),
        2
    );
    assert_eq!(
        bytes(&app.session.studies.items[s].runs[0].results),
        original
    );
    let mut loaded = App::default();
    loaded.open_project_from(path.clone());
    assert!(loaded.session.core.scoped.last_error.is_none());
    assert_eq!(
        loaded.session.studies.items[s].runs[0]
            .result_view_references
            .evidence
            .len(),
        2
    );
    for reference in [&saved[0], &saved[1], &saved[0], &saved[2]] {
        assert_popup(&loaded, reference);
        assert!(loaded.resolve_result_reference(reference).is_ok());
        loaded
            .show_result_reference(reference, references::ReferenceView::Table, true)
            .unwrap();
        assert_eq!(
            loaded.selected_design_source(),
            loaded
                .session
                .core
                .scoped
                .results
                .as_ref()
                .unwrap()
                .design_source
        );
        assert_eq!(
            loaded.ui.scoped.nav.focus_result,
            loaded.session.core.scoped.last_static
        );
        assert_eq!(
            loaded.active_viewport().static_key,
            loaded.session.core.scoped.last_static
        );
        assert!(loaded
            .session
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .reference_runs
            .iter()
            .any(|(key, id)| *key == ResultInputKey::Design && *id == reference.run));
        let (source, input) = loaded
            .calculation_snapshot(&ResultInputKey::Design)
            .unwrap();
        assert_eq!(source, reference.source);
        assert_eq!(bytes(&input), bytes(&loaded.session.core.model));
    }
    loaded
        .show_result_reference(&static_reference, references::ReferenceView::Table, true)
        .unwrap();
    assert_eq!(loaded.session.core.scoped.last_static, Some(key));
    assert_eq!(loaded.ui.scoped.nav.focus_result, Some(key));
    assert_eq!(loaded.active_viewport().static_key, Some(key));
    loaded
        .show_result_reference(&saved[0], references::ReferenceView::Table, true)
        .unwrap();
    assert!(loaded
        .session
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .reference_runs
        .iter()
        .any(|(key, id)| *key == ResultInputKey::Design && *id == saved[0].run));
    assert_eq!(
        bytes(&loaded.session.studies.items[s].runs[0].results),
        original
    );
    std::fs::remove_file(path).unwrap();
}

#[test]
fn deleting_a_proposal_keeps_drafts_with_their_original_proposals() {
    let mut app = app();
    let study = app
        .create_study("断面比較".into(), vec![ElemId(2)])
        .unwrap();
    let a = app.session.create_comparison(study, "A".into()).unwrap();
    let b = app.session.create_comparison(study, "B".into()).unwrap();
    app.ui.scoped.node_edit[0][0] = "本案".into();
    app.switch_study(Location::Proposal(study, a)).unwrap();
    app.ui.scoped.node_edit = vec![["A".into(), String::new(), String::new()]];
    app.switch_study(Location::Proposal(study, b)).unwrap();
    app.ui.scoped.node_edit = vec![["B".into(), String::new(), String::new()]];
    assert!(app.switch_study(Location::History(study, 0)).is_err());
    assert_eq!(app.ui.scoped.node_edit[0][0], "B");
    app.delete_comparison(study, a).unwrap();
    assert_eq!(app.ui.scoped.node_edit[0][0], "本案");
    app.switch_study(Location::Proposal(study, a)).unwrap();
    assert_eq!(app.ui.scoped.node_edit[0][0], "B");
    let c = app.session.create_comparison(study, "C".into()).unwrap();
    app.switch_study(Location::Proposal(study, c)).unwrap();
    assert!(app.ui.scoped.node_edit.is_empty());
    assert!(app.load_model(crate::sample::portal_frame()));
    assert!(app.ui.study.inactive.is_empty());
    assert!(!app.ui.study.window_open);
}
