use sepika_app::app::StaticKey;
use sepika_core::ids::{LoadCaseId, MaterialId, NodeId, SectionId, WallPlateId, WallRegionId};
use sepika_core::model::{MaterialCategory, WallPlate, WallRegion};
use sepika_core::section_shape::SectionShape;
use sepika_design_jp::wall_check::{WallCheckKind, WallCheckSummary, WallSkipKind};
use sepika_gui::app::App;

fn fixture() -> App {
    wall_pair(false)
}

fn wall_pair(continuous: bool) -> App {
    let mut app = App::default();
    let model = &mut app.session.core.model;
    *model = sepika_app::sample::portal_frame();
    model.panel_zone = sepika_core::model::PanelZoneMode::None;
    let mut concrete = model.materials[0].clone();
    concrete.id = MaterialId(1);
    concrete.name = "Fc24".into();
    concrete.category = MaterialCategory::Concrete;
    concrete.fc = Some(24.0);
    concrete.fy = None;
    model.materials.push(concrete);
    let mut rebar = model.materials[0].clone();
    rebar.id = MaterialId(2);
    rebar.name = "SD345".into();
    rebar.category = MaterialCategory::Rebar;
    rebar.fy = Some(345.0);
    model.materials.push(rebar);
    let mut rc = SectionShape::RcWall {
        thickness: 180.0,
        bars: {
            use sepika_core::section_shape::{StandardRebar, WallBar, WallBars};
            WallBars::both(WallBar::single(StandardRebar::D10, 66.04629629629629))
        },
    }
    .to_section(SectionId(2), "RC壁".into());
    rc.frame_use = Some(sepika_core::model::FrameSectionUse::Wall);
    rc.material = Some(MaterialId(1));
    rc.rebar_material = Some(MaterialId(2));
    rc.shear_rebar_material = Some(MaterialId(2));
    model.sections.push(rc.clone());
    rc.id = SectionId(3);
    let mut missing_strength = model.materials[2].clone();
    missing_strength.id = MaterialId(3);
    missing_strength.fy = None;
    rc.shear_rebar_material = Some(missing_strength.id);
    // Q2を算定できず、縦筋比が0.25%未満でQ1だけによる適合も採れない。
    if let Some(SectionShape::RcWall { bars, .. }) = &mut rc.shape {
        bars.vertical.pitch_mm = 200.;
    }
    model.materials.push(missing_strength);
    model.sections.push(rc);
    let mut steel_column = model.sections[0].clone();
    steel_column.id = SectionId(4);
    model.sections.push(steel_column);
    for (id, shape) in [
        (
            0,
            SectionShape::RcColumnRect {
                b: 300.0,
                d: 300.0,
                rebar: sepika_core::section_shape::RcRectColumnRebar {
                    main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
                    x: vec![4],
                    y: vec![4],
                    cover: 40.0,
                    hoop: sepika_core::section_shape::RectColumnHoop {
                        dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                        pitch: 100.0,
                        legs_x: 2,
                        legs_y: 2,
                    },
                },
            },
        ),
        (
            1,
            SectionShape::RcBeamRect {
                b: 300.0,
                d: 400.0,
                rebar: sepika_core::section_shape::RcBeamRebar {
                    main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
                    top: vec![2],
                    bottom: vec![2],
                    cover: 40.0,
                    stirrup: sepika_core::section_shape::BeamStirrup {
                        dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                        pitch: 100.0,
                        legs: 2,
                    },
                },
            },
        ),
    ] {
        let mut section = shape.to_section(SectionId(id as u32), format!("RC支持材{id}"));
        section.material = Some(MaterialId(1));
        section.rebar_material = Some(MaterialId(2));
        section.shear_rebar_material = Some(MaterialId(2));
        section.frame_use = model.sections[id].frame_use;
        model.sections[id] = section;
    }
    let column_axis = model.elements[0].local_axis;
    let girder_axis = model.elements[2].local_axis;
    for (index, section) in [2, if continuous { 2 } else { 3 }].into_iter().enumerate() {
        let boundary = if index == 0 {
            [NodeId(0), NodeId(1), NodeId(3), NodeId(2)]
        } else if continuous {
            let first = model.nodes.len() as u32;
            for source in [1, 3] {
                let mut node = model.nodes[source].clone();
                node.id = NodeId(model.nodes.len() as u32);
                node.coord[0] += 6000.0;
                model.nodes.push(node);
            }
            [NodeId(1), NodeId(first), NodeId(first + 1), NodeId(3)]
        } else {
            let first = model.nodes.len() as u32;
            for (offset, coord) in [
                [0.0, -6000.0, 0.0],
                [6000.0, -6000.0, 0.0],
                [6000.0, -6000.0, 3500.0],
                [0.0, -6000.0, 3500.0],
            ]
            .into_iter()
            .enumerate()
            {
                let mut node = model.nodes[if offset < 2 { 0 } else { 2 }].clone();
                node.id = NodeId(first + offset as u32);
                node.coord = coord;
                model.nodes.push(node);
            }
            let first_id = model.elements.iter().map(|e| e.id.0).max().unwrap() + 1;
            for (offset, source, nodes) in [
                (0, 0, [NodeId(first), NodeId(first + 3)]),
                (1, 1, [NodeId(first + 1), NodeId(first + 2)]),
                (2, 2, [NodeId(first + 3), NodeId(first + 2)]),
            ] {
                let mut member = model.elements[source].clone();
                member.id = sepika_core::ids::ElemId(first_id + offset);
                member.nodes = nodes.into_iter().collect();
                model.elements.push(member);
            }
            [
                NodeId(first),
                NodeId(first + 1),
                NodeId(first + 2),
                NodeId(first + 3),
            ]
        };
        model.add_enclosed_wall_plate_from_nodes(
            &boundary,
            WallPlate {
                opening_height_uses_beam_tops: false,
                id: WallPlateId(0),
                dl_support: Some(sepika_core::model::WallDlSupport::LowerBeam),
                self_weight_shares: vec![],
                section: Some(SectionId(section)),
                opening_weight: 0.0,
                openings: vec![],
                loads: vec![],
                slit: Default::default(),
            },
        );
        for element in &mut model.elements {
            if element.section.is_none() {
                let vertical = model.nodes[element.nodes[0].index()].coord[2]
                    != model.nodes[element.nodes[1].index()].coord[2];
                element.section = Some(SectionId(if vertical { 0 } else { 1 }));
                element.local_axis = if vertical { column_axis } else { girder_axis };
            }
        }
        model.wall_regions.push(WallRegion {
            id: WallRegionId(index as u32),
            name: format!("共通側柱壁{index}"),
            boundary: boundary.to_vec(),
            wall_plate_ids: vec![WallPlateId(index as u32)],
            posts: vec![],
        });
    }
    let mut live = model.load_cases[0].clone();
    live.id = LoadCaseId(2);
    live.kind = sepika_core::model::LoadCaseKind::Live;
    live.nodal.clear();
    live.member.clear();
    model.load_cases.push(live);
    model.load_cases[1].kind = sepika_core::model::LoadCaseKind::Wind;
    model
        .combinations
        .push(sepika_core::model::LoadCombination {
            id: sepika_core::ids::LoadCombinationId(0),
            display_only: false,
            name: "保存G+P+W".into(),
            terms: vec![
                (LoadCaseId(0), 1.0),
                (LoadCaseId(2), 1.0),
                (LoadCaseId(1), 1.0),
            ],
        });
    for case in &mut model.load_cases {
        case.nodal.clear();
        case.member.clear();
    }
    model.load_cases[1].name = "固定支点への水平力W".into();
    model.load_cases[1]
        .nodal
        .push(sepika_core::model::NodalLoad::manual(
            NodeId(0),
            [1000.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        ));
    app.run_combination(0);
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    let results = app.session.core.scoped.results.as_ref().unwrap();
    assert_eq!(
        results.analysis_contract_version,
        Some(sepika_core::result_contract::ANALYSIS_CONTRACT_VERSION)
    );
    assert_eq!(
        app.session.core.scoped.last_static,
        Some(StaticKey::Combo(0))
    );
    assert!(!app.current_static().unwrap().member_forces.is_empty());
    assert!(app
        .current_static()
        .unwrap()
        .member_forces
        .iter()
        .all(|(_, forces)| forces
            .at
            .iter()
            .all(|(_, values)| values.iter().all(|value| *value == 0.0))));
    assert!(!results.combo_response(0).unwrap().disp.is_empty());
    assert!(results
        .combo_response(0)
        .unwrap()
        .disp
        .iter()
        .flatten()
        .all(|value| *value == 0.0));
    app
}

#[test]
fn continuous_wall_reports_one_ratio_and_both_span_forces_in_csv() {
    let mut app = wall_pair(true);
    app.session.core.model.load_cases[1].nodal[0] =
        sepika_core::model::NodalLoad::manual(NodeId(3), [100_000.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
    app.run_combination(0);
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    let checks = &app
        .session
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .wall_checks;
    let results: Vec<_> = checks
        .iter()
        .filter(|row| row.kind == WallCheckKind::AllowableShear)
        .map(|row| match &row.outcome {
            sepika_design_jp::CheckOutcome::Checked(result) => result,
            other => panic!("{other:?}"),
        })
        .collect();
    assert_eq!(results.len(), 2);
    assert!(results[0].ratio() > 0.0);
    assert_eq!(results[0].ratio(), results[1].ratio());
    assert_eq!(results[0].detail.matches(" Q=").count(), 2);
    let csv = sepika_app::summary::build_report_csv(&app);
    assert_eq!(csv.matches("連続2スパン全体の一体検定").count(), 2, "{csv}");
}

#[test]
fn wall_status_app_csv_save_and_recalculation_keep_keys_and_none() {
    let mut app = fixture();
    let checks = &app
        .session
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .wall_checks;
    assert_eq!(checks.len(), 4);
    assert!(checks.iter().all(|w| w.case == "combo:0:保存G+P+W"));
    let s = WallCheckSummary::for_kind(checks, WallCheckKind::AllowableShear);
    assert_eq!((s.n_walls, s.n_ok, s.n_skipped), (2, 1, 1), "{checks:?}");
    assert_eq!(s.max_ratio, Some(0.0));
    let csv = sepika_app::summary::build_report_csv(&app);
    assert!(
        csv.contains("[耐震壁種別集計]\n種別,壁枚数,合格,NG,未検定,対象外\n許容せん断,2,1,0,1,0"),
        "{csv}"
    );
    assert!(csv.contains(",\"combo:0:保存G+P+W\",許容せん断,,未検定,MissingInput"));
    let expected_checks = format!("{checks:?}");
    let path = std::env::temp_dir().join(format!(
        "sepika495-wall-status-{}.ovika",
        std::process::id()
    ));
    app.save_project_to(path.clone());
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    let saved = sepika_io::ovika::load_ovika(&path).unwrap();
    let restored: sepika_app::app::SavedResults =
        rmp_serde::from_slice(saved.results.as_ref().unwrap()).unwrap();
    assert_eq!(restored.bundle.wall_checks.len(), 4);
    assert_eq!(
        format!("{:?}", restored.bundle.wall_checks),
        expected_checks
    );
    let mut reopened = App::default();
    reopened.open_project_from(path.clone());
    assert!(
        reopened.core.scoped.last_error.is_none(),
        "{:?}",
        reopened.core.scoped.last_error
    );
    assert_eq!(
        format!(
            "{:?}",
            reopened.core.scoped.results.as_ref().unwrap().wall_checks
        ),
        expected_checks
    );
    app.session
        .core
        .model
        .combinations
        .push(sepika_core::model::LoadCombination {
            id: sepika_core::ids::LoadCombinationId(1),
            display_only: false,
            name: "DL+E,独立".into(),
            terms: vec![
                (LoadCaseId(0), 1.0),
                (LoadCaseId(2), 1.0),
                (LoadCaseId(1), 1.0),
            ],
        });
    app.run_combination(1);
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    app.select_displayed_result(StaticKey::Combo(1));
    assert!(app
        .session
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .wall_checks
        .iter()
        .all(|w| w.case == "combo:1:DL+E,独立"));
    let csv = sepika_app::summary::build_report_csv(&app);
    assert!(csv.contains("\"combo:1:DL+E,独立\""));
    let identity: Vec<_> = app
        .session
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .wall_checks
        .iter()
        .map(|w| (w.plate, w.elem, w.kind))
        .collect();
    app.session
        .core
        .model
        .combinations
        .push(sepika_core::model::LoadCombination {
            id: sepika_core::ids::LoadCombinationId(2),
            display_only: false,
            name: "DL-E".into(),
            terms: vec![
                (LoadCaseId(0), 1.0),
                (LoadCaseId(2), 1.0),
                (LoadCaseId(1), -1.0),
            ],
        });
    app.run_combination(2);
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    app.select_displayed_result(StaticKey::Combo(2));
    let checks = &app
        .session
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .wall_checks;
    assert!(checks.iter().all(|w| w.case == "combo:2:DL-E"));
    assert_eq!(
        checks
            .iter()
            .map(|w| (w.plate, w.elem, w.kind))
            .collect::<Vec<_>>(),
        identity
    );
    app.session.core.model.sections[0].area *= 1.1;
    app.session.core.model.sections[0].property_basis.area =
        sepika_core::model::PropertyBasis::Supplied;
    app.run_design_check();
    assert!(app
        .session
        .core
        .scoped
        .last_error
        .as_ref()
        .unwrap()
        .contains("一致しません"));
    assert!(app
        .session
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .wall_checks
        .is_empty());
    assert!(!sepika_app::summary::build_report_csv(&app).contains("許容せん断,2,1,0,1,0"));
    app.run_combination(2);
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    let checks = &app
        .session
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .wall_checks;
    assert_eq!(checks.len(), 4);
    assert_eq!(
        checks
            .iter()
            .map(|w| (w.plate, w.elem, w.kind))
            .collect::<Vec<_>>(),
        identity
    );
    assert_eq!(
        WallCheckSummary::for_kind(checks, WallCheckKind::AllowableShear).max_ratio,
        Some(0.0)
    );
    let bundle = app.session.core.scoped.results.as_mut().unwrap();
    for (_, case) in bundle.statics_mut() {
        case.member_forces.clear();
    }
    app.run_design_check();
    let checks = &app
        .session
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .wall_checks;
    assert_eq!(WallCheckSummary::from_checks(checks).max_ratio, None);
    assert!(checks
        .iter()
        .filter(|w| w.plate == Some(WallPlateId(0)))
        .all(|w| w.skip_kind == Some(WallSkipKind::MissingResponse)));
    let csv = sepika_app::summary::build_report_csv(&app);
    assert!(csv.contains("2,4,0,0,4,0,\n"));
    app.session.core.model.nodes[0].coord[0] += 1.0;
    app.session.core.scoped.staleness.mark_edited();
    assert!(app.session.core.scoped.staleness.design_stale);
    let csv = sepika_app::summary::build_report_csv(&app);
    assert!(csv.contains("[検定結果状態]\n利用不可"));
    assert!(!csv.contains("[耐震壁検定集計]"));
    app.session.core.model.nodes[0].coord[0] -= 1.0;
    app.session.core.model.elements[0].section = Some(SectionId(4));
    app.run_combination(2);
    let error = app.session.core.scoped.last_error.as_ref().unwrap();
    assert!(
        error.contains("壁 ID [8]")
            && error.contains("部材 ID [0]")
            && error.contains("構造種別が不適合"),
        "{error}"
    );
    assert!(app
        .session
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .wall_checks
        .is_empty());
    app.session.core.model.elements[0].section = Some(SectionId(0));
    app.session.core.model.materials[1].fc = None;
    app.run_combination(2);
    assert!(app
        .session
        .core
        .scoped
        .last_error
        .as_ref()
        .unwrap()
        .contains("Fcが未設定"));
    assert!(app
        .session
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .wall_checks
        .is_empty());
    app.session.core.model.materials[1].fc = Some(24.0);
    app.session.core.model.sections[3].material = None;
    app.run_combination(2);
    assert!(app
        .session
        .core
        .scoped
        .last_error
        .as_ref()
        .unwrap()
        .contains("主材料が未設定"));
    assert!(app
        .session
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .wall_checks
        .is_empty());
    app.session.core.model.load_cases.clear();
    app.run_static_all();
    assert!(app
        .session
        .core
        .scoped
        .results
        .as_ref()
        .is_none_or(|r| r.wall_checks.is_empty()));
}

#[test]
fn seismic_combination_reports_wall_damage_control_and_safety_with_recorded_route() {
    use sepika_design_jp::wall_check::{WallSafetyRoute, WallSafetySettings};
    use sepika_design_jp::CheckOutcome;

    let mut app = fixture();
    app.session.core.model.load_cases[1].kind = sepika_core::model::LoadCaseKind::Seismic;
    app.session.core.model.combinations[0].name = "G+P+E".into();
    app.session.core.analysis_cfg.rc_wall_safety = WallSafetySettings {
        route: Some(WallSafetyRoute::Route1),
        factor: Some(2.25),
    };
    app.run_combination(0);
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    let checks = &app
        .session
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .wall_checks;
    assert!(checks.iter().any(|row| row.kind == WallCheckKind::SafetyShear
        && matches!(&row.outcome, CheckOutcome::Skipped {reason} if reason.contains("自動生成した Ai 地震力"))));
    assert!(checks
        .iter()
        .any(|row| row.kind == WallCheckKind::AllowableShear
            && matches!(&row.outcome, CheckOutcome::Checked(_))));

    app.run_preparation();
    let ex = app
        .session
        .core
        .model
        .load_cases
        .iter()
        .find(|case| case.name == sepika_core::model::EX_CASE_NAME)
        .expect("準備計算で生成したEXケース")
        .id;
    app.session.core.model.combinations[0].terms[2].0 = ex;
    app.run_combination(0);
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    let results = app.session.core.scoped.results.as_ref().unwrap();
    let valid_wall: Vec<_> = results
        .wall_checks
        .iter()
        .filter(|row| row.plate == Some(WallPlateId(0)))
        .collect();
    assert!(valid_wall.iter().any(|row| row.kind == WallCheckKind::AllowableShear
        && matches!(&row.outcome, CheckOutcome::Checked(result) if result.basis.contains("損傷制御"))));
    assert!(valid_wall.iter().any(|row| row.kind == WallCheckKind::SafetyShear
        && matches!(&row.outcome, CheckOutcome::Checked(result) if result.detail.contains("n=2.250"))), "{valid_wall:?}");
    let csv = sepika_app::summary::build_report_csv(&app);
    assert!(csv.contains("QL=") && csv.contains("n=2.250"), "{csv}");
}

#[test]
fn wall_status_real_egui_design_table_shows_counts_and_reasons() {
    let mut app = fixture();
    let context = egui::Context::default();
    let output = context.run_ui(
        egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                egui::vec2(4000.0, 4000.0),
            )),
            ..Default::default()
        },
        |ui| sepika_gui::design_view::design_table(ui, &mut app),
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
    for expected in [
        "許容せん断：合格 1・NG 0・未検定 1",
        "壁版 1",
        "combo:0:保存G+P+W",
        "横筋材料 ID 3",
        "降伏強度 fy が未設定",
    ] {
        assert!(text.contains(expected), "{expected}: {text}");
    }
}
