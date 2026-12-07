use super::*;
use sepika_core::model::{FrameSectionUse, NodalLoad, PropertyBasis, Section};
use sepika_core::section_shape::SectionShape;
use sepika_design_jp::CheckOutcome;

#[path = "../../../sepika-design-jp/tests/fixtures/steel_h_column_combined_model.rs"]
pub(crate) mod h_column_input;

#[cfg(feature = "gui")]
pub(super) fn design_table_contains(shape: &egui::epaint::Shape, needle: &str) -> bool {
    match shape {
        egui::epaint::Shape::Text(text) => text.galley.text().contains(needle),
        egui::epaint::Shape::Vec(parts) => {
            parts.iter().any(|part| design_table_contains(part, needle))
        }
        _ => false,
    }
}

fn cantilever(section: Section, load_n: [f64; 6]) -> App {
    let mut model = crate::sample::portal_frame();
    model.panel_zone = sepika_core::model::PanelZoneMode::None;
    model.stories.clear();
    model.nodes.truncate(2);
    model.nodes[0].coord = [0.0, 0.0, 0.0];
    model.nodes[1].coord = [1000.0, 0.0, 0.0];
    model.nodes[1].restraint = sepika_core::dof::Dof6Mask::FREE;
    let mut beam = model.elements[2].clone();
    beam.id = ElemId(0);
    beam.nodes = [NodeId(0), NodeId(1)].into_iter().collect();
    beam.section = Some(SectionId(0));
    model.elements = vec![beam];
    model.sections = vec![section];
    model.sections[0].frame_use = Some(FrameSectionUse::Girder);
    model.sections[0].material = Some(MaterialId(0));
    model.materials[0].density = 0.0;
    model.load_cases.truncate(1);
    model.load_cases[0].member.clear();
    model.load_cases[0].nodal = vec![NodalLoad::manual(NodeId(1), load_n)];
    let mut app = App::default();
    assert!(app.load_model(model));
    app.core.analysis_cfg.threads = 1;
    app.run_linear_static(LoadCaseId(0));
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    assert!(app.require_selected_static_input().is_ok());
    app
}

pub(crate) fn rounded_box_girder() -> App {
    const SUPPLIED_J_MM4: f64 = 400_000_000.0;
    let mut section = SectionShape::SteelBox {
        height: 400.0,
        width: 300.0,
        thick: 12.0,
        horizontal_thick: 12.0,
        corner_r: Some(5.0),
    }
    .input_section(SectionId(0), "丸角BOX".into())
    .unwrap();
    section.j = SUPPLIED_J_MM4;
    section.property_basis.j = PropertyBasis::Supplied;
    cantilever(section, [0.0, 0.0, -100_000.0, 0.0, 0.0, 0.0])
}

#[test]
fn constructed_cantilever_matches_independent_bending_plus_shear_in_both_directions() {
    let cases = [
        (
            SectionShape::SteelH {
                height: 400.0,
                width: 200.0,
                web_thick: 8.0,
                flange_thick: 13.0,
                root_r: Some(0.0),
            },
            [229648682.66666666, 17349290.666666668],
            [3200.0, 5200.0],
        ),
        (
            SectionShape::SteelBox {
                height: 400.0,
                width: 300.0,
                thick: 12.0,
                horizontal_thick: 12.0,
                corner_r: Some(0.0),
            },
            [377380352.0, 241229952.0],
            [9024.0, 6624.0],
        ),
        (
            SectionShape::SteelBox {
                height: 300.0,
                width: 400.0,
                thick: 12.0,
                horizontal_thick: 12.0,
                corner_r: Some(0.0),
            },
            [241229952.0, 377380352.0],
            [6624.0, 9024.0],
        ),
    ];
    for (shape, inertia_mm4, area_mm2) in cases {
        for (global_direction, i_mm4, as_mm2) in [
            (2, inertia_mm4[0], area_mm2[0]),
            (1, inertia_mm4[1], area_mm2[1]),
        ] {
            let section = shape.to_section(SectionId(0), "独立片持ち".into());
            let mut load_n = [0.0; 6];
            load_n[global_direction] = 100_000.0;
            let app = cantilever(section, load_n);
            let delta_mm = app.current_static().unwrap().disp[1][global_direction];
            let expected_mm = 100_000.0 * 1000.0_f64.powi(3) / (3.0 * 205_000.0 * i_mm4)
                + 100_000.0 * 1000.0 / (79_000.0 * as_mm2);
            assert!(
                (delta_mm / expected_mm - 1.0).abs() < 1e-8,
                "{delta_mm} / {expected_mm}"
            );
            let forces = &app.current_static().unwrap().member_forces[0].1.at[0].1;
            let (active, inactive) = if global_direction == 2 {
                (1, 2)
            } else {
                (2, 1)
            };
            assert!((forces[active].abs() / 100_000.0 - 1.0).abs() < 1e-10);
            assert!(forces[inactive].abs() < 1e-8);
        }
    }
}

#[test]
fn constructed_cantilever_keeps_supplied_stiffness_area() {
    let mut section = SectionShape::SteelH {
        height: 400.0,
        width: 200.0,
        web_thick: 8.0,
        flange_thick: 13.0,
        root_r: Some(0.0),
    }
    .to_section(SectionId(0), "供給剛性".into());
    section.as_z = 1600.0;
    section.property_basis.as_z = PropertyBasis::Supplied;
    let app = cantilever(section, [0.0, 0.0, 100_000.0, 0.0, 0.0, 0.0]);
    let delta_mm = app.current_static().unwrap().disp[1][2];
    let expected_mm = 100_000.0 * 1000.0_f64.powi(3) / (3.0 * 205_000.0 * 229648682.66666666)
        + 100_000.0 * 1000.0 / (79_000.0 * 1600.0);
    assert!((delta_mm / expected_mm - 1.0).abs() < 1e-8);
    assert_eq!(app.core.model.sections[0].as_z, 1600.0);
}

fn assert_box_shear_incomplete(app: &App) {
    let checks = &app.current_design_results().unwrap().member_checks;
    assert!(!checks.is_empty());
    assert!(checks.iter().flat_map(|m| &m.positions).all(|p| {
        matches!(&p.outcome, CheckOutcome::Skipped { reason } if reason.contains("せん断力の断面形状・方向"))
    }));
    let csv = crate::summary::build_report_csv(app);
    assert!(csv.contains(",-,検定不能,"), "{csv}");
}

#[test]
fn rounded_box_shear_stays_incomplete_through_recheck_save_and_report() {
    let mut app = rounded_box_girder();
    assert_box_shear_incomplete(&app);
    let input = rmp_serde::to_vec_named(&app.core.model).unwrap();
    app.run_design_check();
    assert_box_shear_incomplete(&app);
    assert_eq!(rmp_serde::to_vec_named(&app.core.model).unwrap(), input);
    let path = std::env::temp_dir().join(format!("sepika-417-box-{}.ovika", std::process::id()));
    app.save_project_to(path.clone());
    assert!(app.core.scoped.last_error.is_none());
    let mut reopened = App::default();
    reopened.open_project_from(path.clone());
    assert!(reopened.core.scoped.last_error.is_none());
    assert_eq!(
        rmp_serde::to_vec_named(&reopened.core.model).unwrap(),
        input
    );
    assert_box_shear_incomplete(&reopened);
    reopened.run_design_check();
    assert_box_shear_incomplete(&reopened);
    assert_eq!(
        rmp_serde::to_vec_named(&reopened.core.model).unwrap(),
        input
    );
    std::fs::remove_file(path).unwrap();
}

#[test]
fn h_girder_web_failure_and_incomplete_weak_shear_survive_report_and_save() {
    let section = SectionShape::SteelH {
        height: 400.0,
        width: 200.0,
        flange_thick: 13.0,
        web_thick: 8.0,
        root_r: Some(0.0),
    }
    .to_section(SectionId(0), "H形鋼大梁".into());
    let app = cantilever(section, [0.0, -20_000.0, -500_000.0, 0.0, 0.0, 0.0]);
    let version = sepika_core::result_contract::DESIGN_CONTRACT_VERSION;
    let analysis = sepika_core::result_contract::ANALYSIS_CONTRACT_VERSION;
    let (reopened, path) = super::result_contract_tests::restore(
        &app,
        Some(analysis),
        Some(version),
        "h-web-ng-and-incomplete",
    );
    std::fs::remove_file(path).unwrap();
    for run in [&app, &reopened] {
        let rows = &run.current_design_results().unwrap().member_checks[0].positions;
        let free_tip = |row: &&crate::app::PositionCheck| {
            matches!(&row.outcome, CheckOutcome::Skipped { reason }
                if reason.contains("j端に柱・梁との接合または横移動・ねじれの拘束を確認できません"))
        };
        let (end_support_diagnostics, section_checks): (Vec<_>, Vec<_>) =
            rows.iter().partition(free_tip);
        assert_eq!(end_support_diagnostics.len(), 1, "{rows:?}");
        let (pairs, remainder) = section_checks.as_chunks::<2>();
        assert_eq!(pairs.len(), 3, "{rows:?}");
        assert!(remainder.is_empty(), "{rows:?}");
        for (xi, [failure, incomplete]) in [0.0, 0.5, 1.0].into_iter().zip(pairs) {
            assert_eq!(failure.xi, xi);
            assert_eq!(incomplete.xi, xi);
            assert!(
                matches!(&failure.outcome, CheckOutcome::Checked(r) if r.components.iter().any(|c| c.kind == sepika_design_jp::CheckKind::Shear && c.ratio > 1.0))
            );
            assert!(
                matches!(&incomplete.outcome, CheckOutcome::Skipped { reason } if reason.contains("弱軸せん断力Qz"))
            );
        }
        let csv = crate::summary::build_report_csv(run);
        assert!(
            csv.lines()
                .any(|line| line.starts_with("0,") && line.contains(",NG,")),
            "{csv}"
        );
        assert!(
            csv.lines()
                .any(|line| line.contains(",検定不能,") && line.contains("弱軸せん断力Qz")),
            "{csv}"
        );
    }
    #[cfg(feature = "gui")]
    {
        let mut reopened = reopened;
        let rendered = egui::Context::default().run_ui(Default::default(), |ui| {
            crate::design_view::design_table(ui, &mut reopened)
        });
        assert!(rendered
            .shapes
            .iter()
            .any(|shape| design_table_contains(&shape.shape, "弱軸せん断力Qz")));
    }
}

#[test]
fn flat_bar_shear_reason_reaches_report_gui_and_saved_project() {
    use sepika_core::result_contract::{ANALYSIS_CONTRACT_VERSION, DESIGN_CONTRACT_VERSION};
    use sepika_design_jp::{CheckComponent, CheckKind, CheckResult};

    let section = SectionShape::SteelFlatBar {
        width: 100.0,
        thick: 10.0,
    }
    .to_section(SectionId(0), "平鋼100×10".into());
    let mut app = cantilever(section, [0.0, 0.0, 100_000.0, 0.0, 0.0, 0.0]);
    let assert_unchecked = |app: &App| {
        let results = app.current_design_results().unwrap();
        assert_eq!(
            results.design_contract_version,
            Some(DESIGN_CONTRACT_VERSION)
        );
        assert_eq!(results.member_checks.len(), 1);
        let member = &results.member_checks[0];
        assert_eq!(member.elem, ElemId(0));
        assert_eq!(member.positions.len(), 3);
        let csv = crate::summary::build_report_csv(app);
        for (position, name) in member.positions.iter().zip(["i端", "中央", "j端"]) {
            let CheckOutcome::Skipped { reason } = &position.outcome else {
                panic!("{:?}", position.outcome);
            };
            assert!(reason.contains("平鋼のせん断応力度"), "{reason}");
            assert!(reason.contains("許容値の組合せが未確定"), "{reason}");
            let row = format!(
                "0,{:.3},-,検定不能,{reason},{name},材軸ねじりとそれを含む組合せは検定対象外",
                position.xi
            );
            assert!(csv.lines().any(|line| line == row), "{csv}");
        }
        assert!(!csv.contains(",OK,"), "{csv}");
        rmp_serde::to_vec_named(&results.member_checks).unwrap()
    };
    let expected = assert_unchecked(&app);
    let path =
        std::env::temp_dir().join(format!("sepika-1396-flat-bar-{}.ovika", std::process::id()));
    app.save_project_to(path.clone());
    assert!(app.core.scoped.last_error.is_none());
    let mut reopened = App::default();
    reopened.open_project_from(path.clone());
    assert!(reopened.core.scoped.last_error.is_none());
    std::fs::remove_file(path).unwrap();
    assert_eq!(assert_unchecked(&reopened), expected);
    reopened.run_design_check();
    assert_eq!(assert_unchecked(&reopened), expected);
    #[cfg(feature = "gui")]
    {
        let context = egui::Context::default();
        let rendered = context.run_ui(Default::default(), |ui| {
            crate::design_view::design_table(ui, &mut reopened)
        });
        for needle in ["検定済み 0 件、検定不能 3 件", "平鋼のせん断応力度"] {
            assert!(
                rendered
                    .shapes
                    .iter()
                    .any(|shape| design_table_contains(&shape.shape, needle)),
                "{needle}"
            );
        }
    }
    let legacy_basis = "旧版の平鋼せん断検定";
    app.core.scoped.results.as_mut().unwrap().member_checks[0].positions[0].outcome =
        CheckOutcome::Checked(CheckResult {
            basis: legacy_basis.into(),
            detail: String::new(),
            components: vec![CheckComponent {
                kind: CheckKind::Shear,
                ratio: 0.884_451_476_205_384,
                detail: String::new(),
            }],
        });
    assert!(crate::summary::build_report_csv(&app).contains(&format!(",OK,{legacy_basis}")));
    for version in [57, 58] {
        let (mut old, path) = super::result_contract_tests::restore(
            &app,
            Some(ANALYSIS_CONTRACT_VERSION),
            Some(version),
            &format!("flat-bar-shear-1396-design{version}"),
        );
        std::fs::remove_file(path).unwrap();
        assert!(old.current_static().is_some());
        assert!(old.current_design_results().is_none());
        assert!(!crate::summary::build_report_csv(&old).contains(legacy_basis));
        old.run_design_check();
        assert_eq!(assert_unchecked(&old), expected);
    }
}

#[test]
fn h_column_combination_reason_reaches_design_table_report_and_saved_project() {
    check_h_column_combination_report(77_000.0, 60e6, 2_000.0, "1454");
    check_h_column_combination_report(-77_000.0, 50e6, 2_000.0, "1483");
}

fn member_check_csv_rows(csv: &str) -> Vec<[&str; 5]> {
    let mut lines = csv.lines().skip_while(|line| *line != "[部材検定]").skip(1);
    assert_eq!(
        lines.next(),
        Some("部材,位置,検定比,判定,根拠,検定断面,照査範囲")
    );
    lines
        .take_while(|line| !line.is_empty())
        .map(|line| {
            let fields = line.split(',').collect::<Vec<_>>();
            let [elem, xi, ratio, status, basis, _name, scope] = fields.as_slice() else {
                panic!("{line}");
            };
            assert_eq!(*scope, "材軸ねじりとそれを含む組合せは検定対象外");
            [*elem, *xi, *ratio, *status, *basis]
        })
        .collect()
}

fn check_h_column_combination_report(
    axial_n: f64,
    strong_moment_nmm: f64,
    weak_shear_n: f64,
    issue: &str,
) {
    use sepika_core::result_contract::{ANALYSIS_CONTRACT_VERSION, DESIGN_CONTRACT_VERSION};
    use sepika_design_jp::{CheckComponent, CheckKind, CheckResult};

    let model = h_column_input::cantilever(axial_n, strong_moment_nmm, weak_shear_n);
    let mut app = App::default();
    assert!(app.load_model(model));
    app.run_linear_static(LoadCaseId(0));
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );

    let assert_unchecked = |app: &App| {
        let results = app.current_design_results().unwrap();
        assert_eq!(
            results.design_contract_version,
            Some(DESIGN_CONTRACT_VERSION)
        );
        let [member] = results.member_checks.as_slice() else {
            panic!("{:?}", results.member_checks);
        };
        assert_eq!(member.elem, ElemId(0));
        assert_eq!(member.positions.len(), 3);
        let csv = crate::summary::build_report_csv(app);
        let rows = member_check_csv_rows(&csv);
        assert_eq!(rows.len(), 3, "{rows:?}");
        for ((xi, x_mm), position) in [(0.0, 0.0), (0.5, 1500.0), (1.0, 3000.0)]
            .into_iter()
            .zip(&member.positions)
        {
            assert_eq!(position.xi, xi);
            let CheckOutcome::Skipped { reason } = &position.outcome else {
                panic!("{:?}", position.outcome);
            };
            assert!(
                reason.contains("フランジ内の設計用公称応力度の分布を規準から確定できず"),
                "{reason}"
            );
            assert!(reason.contains(&format!("x={x_mm:.6} mm")), "{reason}");
            assert!(reason.contains("補剛区間 [0, 3000.000] mm"), "{reason}");
            assert!(
                rows.contains(&[
                    "0",
                    &format!("{xi:.3}"),
                    "-",
                    "検定不能",
                    &reason.replace(',', ";"),
                ]),
                "{rows:?}"
            );
        }
        rmp_serde::to_vec_named(&results.member_checks).unwrap()
    };
    let expected = assert_unchecked(&app);
    let path = std::env::temp_dir().join(format!(
        "sepika-{issue}-h-column-{}.ovika",
        std::process::id()
    ));
    app.save_project_to(path.clone());
    assert!(app.core.scoped.last_error.is_none());
    let mut reopened = App::default();
    reopened.open_project_from(path.clone());
    assert!(reopened.core.scoped.last_error.is_none());
    std::fs::remove_file(path).unwrap();
    assert_eq!(assert_unchecked(&reopened), expected);

    #[cfg(feature = "gui")]
    {
        let context = egui::Context::default();
        let rendered = context.run_ui(Default::default(), |ui| {
            crate::design_view::design_table(ui, &mut reopened)
        });
        for needle in [
            "検定済み 0 件、検定不能 3 件",
            "フランジ内の設計用公称応力度",
        ] {
            assert!(
                rendered
                    .shapes
                    .iter()
                    .any(|shape| design_table_contains(&shape.shape, needle)),
                "{needle}"
            );
        }
    }

    let legacy_basis = "旧版のH形鋼柱の合成応力検定";
    app.core.scoped.results.as_mut().unwrap().member_checks[0].positions[0].outcome =
        CheckOutcome::Checked(CheckResult {
            basis: legacy_basis.into(),
            detail: String::new(),
            components: vec![CheckComponent {
                kind: CheckKind::Shear,
                ratio: 0.992_447,
                detail: String::new(),
            }],
        });
    assert!(crate::summary::build_report_csv(&app).contains(&format!(",OK,{legacy_basis}")));
    let (mut old, path) = super::result_contract_tests::restore(
        &app,
        Some(ANALYSIS_CONTRACT_VERSION),
        Some(DESIGN_CONTRACT_VERSION - 1),
        &format!("h-column-combination-{issue}-old"),
    );
    std::fs::remove_file(path).unwrap();
    assert_eq!(
        old.current_static().unwrap().member_forces,
        app.current_static().unwrap().member_forces
    );
    assert!(old.current_design_results().is_none());
    assert!(!crate::summary::build_report_csv(&old).contains(legacy_basis));
    old.run_design_check();
    assert_eq!(assert_unchecked(&old), expected);
}

#[test]
fn h_column_combination_report_keeps_confirmed_axial_bending_ng_and_reason() {
    use sepika_core::result_contract::{ANALYSIS_CONTRACT_VERSION, DESIGN_CONTRACT_VERSION};
    use sepika_design_jp::CheckKind;

    let mut app = App::default();
    let mut model = h_column_input::cantilever(-77_000.0, 500e6, 365_000.0);
    model
        .steel_design_attrs
        .push(sepika_core::model::SteelDesignAttr {
            elem: ElemId(0),
            lb_direct: None,
            lateral_brace_count: None,
            lk_y_direct: Some(3600.0),
            lk_z_direct: Some(3000.0),
            column_lateral_buckling_end_supports: None,
        });
    assert!(app.load_model(model));
    app.run_linear_static(LoadCaseId(0));
    const UNAVAILABLE: &str = "同一点の組合せ応力度は未算定";
    let assert_ng_and_unavailable = |app: &App| {
        let results = app.current_design_results().unwrap();
        assert_eq!(
            results.design_contract_version,
            Some(DESIGN_CONTRACT_VERSION)
        );
        let [member] = results.member_checks.as_slice() else {
            panic!("{:?}", results.member_checks);
        };
        assert_eq!(member.elem, ElemId(0));
        let csv = crate::summary::build_report_csv(app);
        let rows = member_check_csv_rows(&csv);
        assert_eq!(member.positions.len(), 6, "{:?}", member.positions);
        assert_eq!(rows.len(), 6, "{rows:?}");
        for (xi, x_mm, expected_ratio) in [
            (0.0, 0.0, 43.758_177_024_842_86),
            (0.5, 1500.0, 23.615_100_756_150_28),
            (1.0, 3000.0, 3.472_024_487_457_701_5),
        ] {
            let at: Vec<_> = member
                .positions
                .iter()
                .filter(|position| position.xi == xi)
                .map(|position| &position.outcome)
                .collect();
            let (result, reason) = match at.as_slice() {
                [CheckOutcome::Checked(result), CheckOutcome::Skipped { reason }]
                | [CheckOutcome::Skipped { reason }, CheckOutcome::Checked(result)] => {
                    (result, reason)
                }
                _ => panic!("x={x_mm}: {at:?}"),
            };
            let [axial_bending] = result.components.as_slice() else {
                panic!("{result:?}");
            };
            assert_eq!(axial_bending.kind, CheckKind::AxialBending);
            assert!(!result.ok(), "{result:?}");
            assert!(
                (axial_bending.ratio - expected_ratio).abs() < 0.0001,
                "{result:?}"
            );
            let location = format!("x={x_mm:.6} mm。N=-77.000000 kN, Mz=500.000000 kN·m");
            assert!(result.detail.contains(&location), "{result:?}");
            assert!(reason.contains(UNAVAILABLE), "{reason}");
            assert!(reason.contains(&location), "{reason}");
            assert!(reason.contains("補剛区間 [0, 3000.000] mm"), "{reason}");
            let xi = format!("{xi:.3}");
            assert!(
                rows.contains(&[
                    "0",
                    &xi,
                    &format!("{expected_ratio:.4}"),
                    "NG",
                    &result.basis.replace(',', ";"),
                ]),
                "{rows:?}"
            );
            assert!(
                rows.contains(&["0", &xi, "-", "検定不能", &reason.replace(',', ";")]),
                "{rows:?}"
            );
        }
        rmp_serde::to_vec_named(&results.member_checks).unwrap()
    };
    let expected = assert_ng_and_unavailable(&app);
    let path = std::env::temp_dir().join(format!(
        "sepika-h-column-combination-axial-bending-ng-{}.ovika",
        std::process::id()
    ));
    app.save_project_to(path.clone());
    assert!(app.core.scoped.last_error.is_none());
    let mut reopened = App::default();
    reopened.open_project_from(path.clone());
    assert!(reopened.core.scoped.last_error.is_none());
    std::fs::remove_file(path).unwrap();
    assert_eq!(assert_ng_and_unavailable(&reopened), expected);

    #[cfg(feature = "gui")]
    {
        let context = egui::Context::default();
        let rendered = context.run_ui(Default::default(), |ui| {
            crate::design_view::design_table(ui, &mut reopened)
        });
        for needle in ["検定済み 3 件、検定不能 3 件、NG 3 件", UNAVAILABLE] {
            assert!(
                rendered
                    .shapes
                    .iter()
                    .any(|shape| design_table_contains(&shape.shape, needle)),
                "{needle}"
            );
        }
    }

    let (mut old, path) = super::result_contract_tests::restore(
        &app,
        Some(ANALYSIS_CONTRACT_VERSION),
        Some(131),
        "h-column-combination-axial-bending-ng-old",
    );
    std::fs::remove_file(path).unwrap();
    assert!(old.current_design_results().is_none());
    assert_eq!(
        old.current_static().unwrap().member_forces,
        app.current_static().unwrap().member_forces
    );
    assert!(!crate::summary::build_report_csv(&old).contains("[部材検定]"));
    old.run_design_check();
    assert_eq!(assert_ng_and_unavailable(&old), expected);
}
