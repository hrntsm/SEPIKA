use super::*;
use sepika_app::app::study::Location;
use sepika_core::ids::{ElemId, SectionId};

fn fixture() -> App {
    let mut app = imported();
    let supports: Vec<_> = app
        .core
        .model
        .nodes
        .iter()
        .filter(|node| node.restraint != Dof6Mask::FREE)
        .collect();
    assert_eq!(supports.len(), 12);
    assert!(supports
        .iter()
        .all(|node| node.restraint == Dof6Mask::PINNED));
    assert_eq!(app.core.model.wall_assignment_regions.regions.len(), 62);
    for (index, region) in app
        .core
        .model
        .wall_assignment_regions
        .regions
        .iter_mut()
        .enumerate()
    {
        assert_eq!(region.id.0, index as u32);
        assert!(region.assignment.is_unset());
        region.assignment = sepika_core::model::PlateAssignment::NoPlate;
    }
    assert_eq!(
        app.core.model.unset_plate_assignment_regions(),
        (vec![], vec![])
    );
    select_frame_gravity(&mut app.core.model);
    let index = app.core.model.ultimate_gravity_combination.unwrap();
    app.core.model.combinations[index].name = "保存長期架構G+P".into();
    app
}

fn target(app: &App) -> ElemId {
    let ids = [sepika_core::ids::NodeId(12), sepika_core::ids::NodeId(13)];
    let matches: Vec<_> = app
        .core
        .model
        .elements
        .iter()
        .filter(|e| e.nodes.as_slice() == ids)
        .collect();
    assert_eq!(matches.len(), 1);
    matches[0].id
}

fn section(app: &App, name: &str, floor: Option<&str>) -> SectionId {
    let matches: Vec<_> = app
        .core
        .model
        .sections
        .iter()
        .filter(|s| s.name == name && s.floor.as_deref() == floor)
        .collect();
    assert_eq!(matches.len(), 1);
    assert!(sepika_edit::valid_study_section(
        &app.core.model,
        matches[0]
    ));
    matches[0].id
}

fn wait(app: &mut App) {
    let deadline = std::time::Instant::now() + std::time::Duration::from_secs(180);
    while app.studies.running.is_some() {
        app.poll_study_calculation();
        assert!(
            std::time::Instant::now() < deadline,
            "代表モデルの計算未完了"
        );
        std::thread::sleep(std::time::Duration::from_millis(5));
    }
}

#[test]
fn representative_manual_study_retains_three_completed_runs() {
    let mut app = fixture();
    let target = target(&app);
    let mut girder = app
        .core
        .model
        .sections
        .iter()
        .find(|s| s.name == "b6" && s.floor.is_none())
        .unwrap()
        .clone();
    girder.id = SectionId(app.core.model.sections.len() as u32);
    girder.name = "G-b6".into();
    girder.frame_use = Some(sepika_core::model::FrameSectionUse::Girder);
    assert!(app.core.scoped.undo.run(
        &mut app.core.model,
        Box::new(sepika_edit::AddCatalogSection { section: girder })
    ));
    let candidates = [section(&app, "GY2", Some("2")), section(&app, "G-b6", None)];
    let model = app.core.model.clone();
    let path = std::env::var_os("SEPIKA_ISSUE985_OUTPUT")
        .map(std::path::PathBuf::from)
        .unwrap_or_else(|| test_tmp().join("issue985-manual.ovika"));
    app.save_project_to(path.with_file_name("issue985-input.ovika"));
    assert_no_error(&app, "計算前の専用入力保存");
    let s = app
        .create_study("Issue985 G43の既存断面比較".into(), vec![target])
        .unwrap();
    for (name, section) in [("A GY2", candidates[0]), ("B G-b6", candidates[1])] {
        let p = app.create_comparison(s, name.into()).unwrap();
        app.switch_study(Location::Proposal(s, p)).unwrap();
        assert!(app.core.scoped.undo.run(
            &mut app.core.model,
            Box::new(sepika_edit::SetElementSection {
                elem: target,
                section: Some(section)
            })
        ));
        app.core.scoped.staleness.mark_edited();
        app.switch_study(Location::Main).unwrap();
    }
    assert!(app.core.model.eq_ignoring_dofmap(&model));
    let mut observations = Vec::new();
    for p in 0..3 {
        app.start_study_calculation(s, p).unwrap();
        wait(&mut app);
        let run = app.studies.items[s].runs.last().unwrap();
        assert!(
            run.error.is_none(),
            "{}: {:?}",
            run.proposal_name,
            run.error
        );
        assert!(run.preparation.is_some());
        assert!(!run.comparison_checks.is_empty());
        let results = run.results.as_ref().unwrap();
        let combo = results
            .combos
            .iter()
            .find(|(name, _)| name == "保存長期架構G+P")
            .unwrap();
        let z = combo.1.disp[13][2];
        assert!(z.is_finite() && z < 0.0);
        let checks = run
            .comparison_checks
            .iter()
            .find(|e| {
                serde_json::to_value(&e.bundle).unwrap()["design_source"]
                    == serde_json::json!({"Combo":"保存長期架構G+P"})
            })
            .unwrap();
        let whole_member_max_check_ratio = checks
            .bundle
            .member_checks
            .iter()
            .flat_map(|member| &member.positions)
            .filter_map(|position| match &position.outcome {
                sepika_design_jp::CheckOutcome::Checked(check) => {
                    let ratio = check.ratio();
                    assert!(ratio.is_finite() && ratio >= 0.0);
                    Some(ratio)
                }
                sepika_design_jp::CheckOutcome::Skipped { .. } => None,
            })
            .max_by(f64::total_cmp)
            .expect("比較案の全部材に算定済みの検定比がない");
        let target_checks = checks
            .bundle
            .member_checks
            .iter()
            .find(|m| m.elem == target)
            .unwrap();
        let mut positions: Vec<_> = target_checks
            .positions
            .iter()
            .map(|check| check.xi)
            .collect();
        positions.dedup();
        assert_eq!(positions.len(), 3);
        let target_forces = &checks
            .bundle
            .member_forces
            .iter()
            .find(|(elem, _)| *elem == target)
            .unwrap()
            .1;
        let section = run
            .prepared
            .model
            .section(run.prepared.model.elements[target.index()].section.unwrap())
            .unwrap();
        for position in &target_checks.positions {
            match &position.outcome {
                sepika_design_jp::CheckOutcome::Checked(check) => {
                    assert!(check.ratio().is_finite() && check.ratio() >= 0.0);
                }
                sepika_design_jp::CheckOutcome::Skipped { reason } => {
                    let (_, forces) = target_forces
                        .at
                        .iter()
                        .find(|(xi, _)| (*xi - position.xi).abs() < 1e-9)
                        .unwrap();
                    let slender_web = slender_web_shear_skip(section, forces, reason);
                    if slender_web {
                        assert!(target_checks.positions.iter().all(|other| {
                            other.xi != position.xi
                                || !matches!(&other.outcome, sepika_design_jp::CheckOutcome::Checked(check)
                                    if check.components.iter().any(|component| component.kind == sepika_design_jp::CheckKind::Shear))
                        }));
                    }
                    assert!(
                        slender_web
                            || (forces[3] != 0.0 && reason.contains("ねじりモーメントMx"))
                            || (forces[2] != 0.0 && reason.contains("弱軸せん断力Qz"))
                            || (position.xi == 0.5
                                && reason
                                    .starts_with("単一補剛区間の強軸曲げ・横座屈は未算定です")
                                && reason
                                    .contains("単調性または区間内部の絶対値最大を確認できません")),
                        "{}: ξ={} {forces:?}: {reason}",
                        run.proposal_name,
                        position.xi
                    );
                }
            }
        }
        observations.push(serde_json::json!({"proposal":run.proposal_name,"input":run.input.references,"prepared":run.prepared.references,"target":target,"node14_z_mm":z,"section":section,"target_checks":target_checks,"whole_member_checks":checks.bundle.member_checks.len(),"whole_member_max_check_ratio":whole_member_max_check_ratio,"notice":run.notice,"error":run.error}));
        eprintln!(
            "Issue985 {} node14 Z={z:.12} mm, target={} section={:?}, checks={}",
            run.proposal_name,
            target.0,
            run.input.model.elements[target.index()].section,
            checks.bundle.member_checks.len()
        );
    }
    assert!(app.core.model.eq_ignoring_dofmap(&model));
    std::fs::write(
        path.with_extension("observed.json"),
        serde_json::to_vec_pretty(&observations).unwrap(),
    )
    .unwrap();
    let confirmation = app
        .confirm_study_run(s, 1, &app.studies.items[s].runs[1])
        .unwrap();
    let retained = rmp_serde::to_vec_named(&confirmation.run).unwrap();
    app.decide_study(
        s,
        confirmation,
        true,
        "既存検定の未評価範囲を残してGY2への変更内容を確認".into(),
    )
    .unwrap();
    assert_eq!(
        app.core.model.elements[target.index()].section,
        Some(candidates[0])
    );
    assert!(app.core.scoped.results.is_none());
    app.core.scoped.undo.undo(&mut app.core.model);
    assert!(app.core.model.eq_ignoring_dofmap(&model));
    assert!(!app.studies.items[s].decisions[0].is_applied());
    app.core.scoped.undo.redo(&mut app.core.model);
    assert!(app.studies.items[s].decisions[0].is_applied());
    assert!(app.core.scoped.undo.run(
        &mut app.core.model,
        Box::new(sepika_edit::SetElementSection {
            elem: target,
            section: Some(candidates[1])
        })
    ));
    app.core.scoped.undo.undo(&mut app.core.model);
    assert_eq!(
        app.core.model.elements[target.index()].section,
        Some(candidates[0])
    );
    app.core.scoped.undo.undo(&mut app.core.model);
    assert!(app.core.model.eq_ignoring_dofmap(&model));
    app.core.scoped.undo.redo(&mut app.core.model);
    app.core.scoped.undo.redo(&mut app.core.model);
    assert_eq!(
        app.core.model.elements[target.index()].section,
        Some(candidates[1])
    );
    app.switch_study(Location::Proposal(s, 1)).unwrap();
    assert!(app.core.scoped.undo.run(
        &mut app.core.model,
        Box::new(sepika_edit::SetElementSection {
            elem: target,
            section: Some(candidates[1])
        })
    ));
    app.switch_study(Location::Main).unwrap();
    assert_eq!(
        rmp_serde::to_vec_named(&app.studies.items[s].decisions[0].confirmation.run).unwrap(),
        retained
    );
    app.save_project_to(path.clone());
    assert_no_error(&app, "代表モデル検討の保存");
    let mut loaded = App::default();
    loaded.open_project_from(path.clone());
    assert_no_error(&loaded, "代表モデル検討の再読込");
    assert_eq!(loaded.studies.items[s].runs.len(), 3);
    assert_eq!(
        rmp_serde::to_vec_named(&loaded.studies.items[s].decisions[0].confirmation.run).unwrap(),
        retained
    );
    eprintln!("Issue985 保存先={}", path.display());
}

#[test]
fn issue985_representative_candidates_resolve_without_replacement() {
    let mut app = imported();
    assert_eq!(app.core.model.elements.len(), 115);
    let target = app
        .core
        .model
        .elements
        .iter()
        .find(|e| {
            e.nodes.len() == 2
                && app.core.model.nodes[e.nodes[0].index()].coord == [1000.0, 1000.0, 4700.0]
                && app.core.model.nodes[e.nodes[1].index()].coord == [5000.0, 1000.0, 4700.0]
        })
        .unwrap()
        .id;
    let element = &app.core.model.elements[target.index()];
    let endpoints: Vec<_> = element
        .nodes
        .iter()
        .map(|id| app.core.model.nodes[id.index()].coord)
        .collect();
    assert_eq!(
        endpoints,
        [[1000.0, 1000.0, 4700.0], [5000.0, 1000.0, 4700.0]]
    );
    let original = element.section.unwrap();
    assert_eq!(app.core.model.sections[original.index()].name, "GY1");
    for (name, floor, depth) in [("GY2", Some("2"), 700.0), ("b6", None, 450.0)] {
        let candidates: Vec<_> = app
            .core
            .model
            .sections
            .iter()
            .filter(|s| s.name == name && s.floor.as_deref() == floor)
            .collect();
        assert_eq!(
            candidates.len(),
            1,
            "候補断面 {name}/{floor:?} を一意に参照する"
        );
        let section = candidates[0];
        assert_eq!(section.depth, depth);
        if name == "b6" {
            assert!(!sepika_edit::valid_study_section(&app.core.model, section));
            continue;
        }
        assert!(
            sepika_edit::valid_study_section(&app.core.model, section),
            "候補{name}が検討に割当可能な鉄骨大梁断面である: {section:?}"
        );
        let id = section.id;
        assert!(
            app.core.scoped.undo.run(
                &mut app.core.model,
                Box::new(sepika_edit::SetElementSection {
                    elem: target,
                    section: Some(id)
                })
            ),
            "候補{name}が既存の有効断面として割当可能である"
        );
        assert_eq!(app.core.model.elements[target.index()].section, Some(id));
    }
}
