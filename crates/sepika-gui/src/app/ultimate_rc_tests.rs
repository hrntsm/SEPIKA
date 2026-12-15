use super::*;
use sepika_core::ids::MaterialId;
use sepika_core::model::{
    FrameSectionUse, LoadCase, LoadCaseKind, LoadCombination, MaterialCategory, NodalLoad,
};
use sepika_core::section_shape::{RcRectColumnRebar, RectColumnHoop, SectionShape};
use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;

include!("../../../sepika-app/tests/support/ultimate565_rc_fixtures.rs");

#[test]
fn rc_column_axial_check_reads_the_selected_step_and_reports_independent_failure() {
    use sepika_core::model::{MemberLoad, MemberLoadKind, PanelZoneMode, ZoneSource};

    let mut app = column();
    app.session.core.model.panel_zone = PanelZoneMode::None;
    let zone = &mut app.session.core.model.elements[0].rigid_zone;
    zone.source_i = ZoneSource::Manual;
    zone.source_j = ZoneSource::Manual;
    zone.face_i = Some(0.0);
    zone.face_j = Some(0.0);
    app.session.core.model.load_cases[0]
        .member
        .push(MemberLoad::manual(
            ElemId(0),
            [0.0, 0.0, -1.0],
            MemberLoadKind::Point {
                a: 1_500.0,
                p: 100_000.0,
            },
        ));
    app.generate_stories_action();
    app.run_seismic(SeismicDir::X);
    app.session.core.analysis_cfg.push_steps = 4;
    app.session.core.analysis_cfg.push_use_drift_angle = false;
    app.run_pushover();
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    app.session.core.ultimate_use_pushover = true;
    app.session.core.ultimate_include_bond = false;
    let run = app
        .session
        .core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .pushover_x
        .as_mut()
        .unwrap();
    let history = run.confirmed_history.as_ref().unwrap();
    let response = &history[1];
    let step = response.step;
    assert_ne!(step, history.last().unwrap().step);
    let [min_n, max_n] = response.members[0].rc_column_actions.unwrap().axial_range_n;
    close(max_n - min_n, 100_000.0);
    run.capacity_evaluation = Some(
        run.evaluation_point(
            EvaluationPurpose::HoldingCapacity,
            SeismicDir::X,
            step,
            "柱の軸力照査の非最終採用点".into(),
        )
        .unwrap(),
    );
    run.member_response.clear();

    let result = app.session.compute_ultimate_checks().unwrap().remove(0);
    let axial = result.axial_check.unwrap().unwrap();
    assert!(axial.is_ok());
    close(axial.compression_n, max_n);
    assert_eq!(axial.tension_n, 0.0);

    let response = &mut app
        .session
        .core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .pushover_x
        .as_mut()
        .unwrap()
        .confirmed_history
        .as_mut()
        .unwrap()[1]
        .members[0];
    response.rc_column_actions.as_mut().unwrap().axial_range_n = [-2_000_000.0, max_n];
    let result = app.session.compute_ultimate_checks().unwrap().remove(0);
    assert!(
        !result.ok && result.unchecked_reason.is_none(),
        "{result:?}"
    );
    assert_eq!(result.axial_check.unwrap().unwrap().tension_n, -2_000_000.0);
    assert!(ultimate_table_labels(&mut app)
        .iter()
        .any(|label| label == "NG"));

    let response = &mut app
        .session
        .core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .pushover_x
        .as_mut()
        .unwrap()
        .confirmed_history
        .as_mut()
        .unwrap()[1]
        .members[0];
    response.rc_column_actions = None;
    let result = app.session.compute_ultimate_checks().unwrap().remove(0);
    assert!(result
        .axial_check
        .unwrap()
        .unwrap_err()
        .contains("実フェース間"));
}

fn ultimate_table_frame(
    ctx: &egui::Context,
    app: &mut App,
    events: Vec<egui::Event>,
) -> egui::FullOutput {
    ctx.run_ui(
        egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                egui::vec2(1800.0, 1200.0),
            )),
            events,
            ..Default::default()
        },
        |ui| crate::ultimate_view::ultimate_table(ui, app),
    )
}

fn ultimate_table_labels(app: &mut App) -> Vec<String> {
    ultimate_table_frame(&egui::Context::default(), app, vec![])
        .shapes
        .iter()
        .filter_map(|shape| match &shape.shape {
            egui::Shape::Text(text) => Some(text.galley.text().to_owned()),
            _ => None,
        })
        .collect()
}

fn ultimate_table_hover(
    app: &mut App,
    label: &str,
    occurrence: usize,
    detail_fragment: &str,
) -> String {
    let ctx = egui::Context::default();
    ctx.global_style_mut(|style| {
        style.interaction.tooltip_delay = 0.0;
        style.interaction.show_tooltips_only_when_still = false;
    });
    ultimate_table_frame(&ctx, app, vec![]);
    let position = ultimate_table_frame(&ctx, app, vec![])
        .shapes
        .iter()
        .filter_map(|shape| match &shape.shape {
            egui::Shape::Text(text) if text.galley.text() == label => {
                Some(text.galley.rect.translate(text.pos.to_vec2()).center())
            }
            _ => None,
        })
        .nth(occurrence)
        .unwrap_or_else(|| panic!("一覧に{}個目の「{label}」がありません", occurrence + 1));
    ultimate_table_frame(&ctx, app, vec![egui::Event::PointerMoved(position)]);
    for _ in 0..3 {
        let output = ultimate_table_frame(&ctx, app, vec![]);
        if let Some(detail) = output.shapes.iter().find_map(|shape| match &shape.shape {
            egui::Shape::Text(text) if text.galley.text().contains(detail_fragment) => {
                Some(text.galley.text().to_owned())
            }
            _ => None,
        }) {
            return detail;
        }
    }
    panic!("「{label}」のホバー詳細に「{detail_fragment}」がありません");
}

#[test]
fn rc_ultimate_table_and_bond_hover_distinguish_disabled_and_unavailable_bond() {
    let mut app = column();
    let mut round_bars = app.session.core.model.materials[1].clone();
    round_bars.id = MaterialId(2);
    round_bars.name = "SR235".into();
    round_bars.fy = Some(235.0);
    app.session.core.model.materials.push(round_bars);
    app.session.core.model.sections[0].rebar_material = Some(MaterialId(2));
    solve_statics(&mut app);

    for (include_bond, status, verdict) in [(false, "無効", "未検定"), (true, "未算定", "未検定")]
    {
        app.session.core.ultimate_include_bond = include_bond;
        let labels = ultimate_table_labels(&mut app);
        assert_eq!(
            labels.iter().filter(|&label| label == status).count(),
            4,
            "{labels:?}"
        );
        assert!(labels.iter().any(|label| label == "必要延長"), "{labels:?}");
        assert!(labels.iter().any(|label| label == verdict), "{labels:?}");
        let scope = "材軸ねじりとそれを含む組合せは検定対象外";
        assert!(labels.iter().any(|label| label == scope), "{labels:?}");
        assert!(
            labels.iter().any(|label| label == "照査項目の判定"),
            "{labels:?}"
        );
        let check = &app.session.compute_ultimate_checks().unwrap()[0];
        assert!(check.detail.contains(scope), "{check:?}");
        if include_bond {
            assert!(check.bond_stress.is_none() && check.bond_margin.is_nan());
        } else {
            assert!(check.bond_stress.is_none());
            assert_eq!(check.bond_margin, f64::INFINITY);
        }

        let detail = ultimate_table_hover(&mut app, "0", 0, "τD=");
        for expected in [
            format!("τD={status}, Kfb={status}"),
            format!("付着余裕度={status}"),
        ] {
            assert!(detail.contains(&expected), "{expected}: {detail}");
        }
        assert_eq!(
            detail.contains("ultimate_bond_round_bar_unsupported:") && detail.contains("SR235"),
            include_bond,
            "{detail}"
        );
        if include_bond {
            let reason =
                ultimate_table_hover(&mut app, status, 3, "ultimate_bond_round_bar_unsupported:");
            assert!(reason.contains("SR235"), "{reason}");
        }
    }
}

#[test]
fn rc_column_with_no_clear_span_keeps_its_unchecked_reason_in_the_ultimate_table() {
    use sepika_core::model::{GirderTorsionMode, PanelZoneMode, ZoneSource};

    let mut model = beam_model(&[3], &[3]);
    model.girder_torsion = GirderTorsionMode::Keep;
    model.panel_zone = PanelZoneMode::None;
    model.nodes[1].coord = [0.0, 0.0, 200.0];
    model.nodes.swap_remove(2);
    model.nodes[2].id = NodeId(2);
    model.nodes[2].coord = [6000.0, 0.0, 200.0];
    model.elements[1].nodes = [NodeId(1), NodeId(2)].into_iter().collect();
    for element in &mut model.elements {
        element.rigid_zone.source_i = ZoneSource::Manual;
        element.rigid_zone.source_j = ZoneSource::Manual;
    }
    model.load_cases[0].nodal.push(NodalLoad::manual(
        NodeId(2),
        [0.0, 0.0, 0.0, 0.0, 10e6, 0.0],
    ));
    let mut app = solve_beam_model(model);
    let checks = app.session.compute_ultimate_checks().unwrap();
    let column = checks.iter().find(|check| check.elem == ElemId(0)).unwrap();
    let beam = checks.iter().find(|check| check.elem == ElemId(1)).unwrap();
    assert!(beam
        .unchecked_reason
        .as_deref()
        .is_some_and(|reason| reason.contains("ultimate_beam_hinge_free_end:")));
    assert!(beam.qsu.is_nan());
    assert!(!column.ok);
    assert!(column.qsu.is_nan() && column.bond_margin.is_nan());
    let reason = column.unchecked_reason.as_deref().unwrap();
    let cause = [
        "ultimate_clear_span_invalid:",
        "材軸長 200 mm",
        "j端フェース距離 300 mm",
    ];
    for expected in cause.into_iter().chain(["member=0"]) {
        assert!(reason.contains(expected), "{reason}");
    }
    {
        ultimate_table_hover(&mut app, "未検定", 0, reason);
        for (include_bond, status, count) in [(false, "無効", 8), (true, "未算定", 8)] {
            app.session.core.ultimate_include_bond = include_bond;
            let labels = ultimate_table_labels(&mut app);
            assert_eq!(
                labels.iter().filter(|&label| label == status).count(),
                count,
                "{labels:?}"
            );
            let detail = if include_bond {
                ultimate_table_hover(&mut app, status, 3, "ultimate_clear_span_invalid:")
            } else {
                ultimate_table_hover(&mut app, "0", 0, "τD=")
            };
            for expected in cause {
                assert!(detail.contains(expected), "{expected}: {detail}");
            }
            assert!(
                detail.contains(&format!("τD={status}, Kfb={status}, 付着余裕度={status}")),
                "{detail}"
            );
        }
    }
}

#[test]
fn actual_rc_beam_mixed_static_bending_withholds_reference_mu() {
    use sepika_core::dof::Dof6Mask;
    use sepika_core::model::{MemberLoad, MemberLoadKind};

    let mut model = beam_model(&[4], &[2]);
    model.nodes[3].restraint = Dof6Mask::FIXED;
    model.load_cases[0].member.push(MemberLoad::manual(
        ElemId(1),
        [0.0, 0.0, -1.0],
        MemberLoadKind::Distributed {
            a: 0.0,
            b: 6000.0,
            w1: 10.0,
            w2: 10.0,
        },
    ));
    let mut app = solve_beam_model(model);
    let forces = &beam_forces(&app, 0).at;
    close(forces.first().unwrap().1[5], -30_000_000.0);
    close(forces.last().unwrap().1[5], -30_000_000.0);
    assert!(forces.iter().any(|(_, f)| f[5] > 0.0));

    let checks = app.session.compute_ultimate_checks().unwrap();
    let beam = checks.iter().find(|check| check.elem == ElemId(1)).unwrap();
    assert!(!beam.ok);
    assert!(beam.mu.is_nan() && beam.bond_stress.is_none());
    let reason = beam.unchecked_reason.as_deref().unwrap();
    for evidence in [
        "ultimate_beam_mz_mixed_signs:",
        "member=1",
        "case=0 coefficient=1",
    ] {
        assert!(reason.contains(evidence), "{reason}");
    }
    let column = checks.iter().find(|check| check.elem == ElemId(0)).unwrap();
    assert!(column.unchecked_reason.is_some());
    assert!(column.mu > 0.0 && column.bond_stress.is_none());
    {
        let labels = ultimate_table_labels(&mut app);
        assert!(
            labels.iter().any(|label| label == "未検定 2 本"),
            "{labels:?}"
        );
        assert!(labels.iter().any(|label| label == "未検定"), "{labels:?}");
        assert!(labels.iter().any(|label| label.contains("両端ヒンジ略算")));
        assert_eq!(
            labels.iter().filter(|&label| label == "-").count(),
            6,
            "{labels:?}"
        );
        assert_eq!(
            labels.iter().filter(|&label| label == "未算定").count(),
            8,
            "{labels:?}"
        );
        assert!(
            !labels.iter().any(|label| label.contains("NaN")),
            "{labels:?}"
        );
    }
}

#[test]
fn actual_rc_free_end_never_shows_an_ok_or_ng_from_an_inapplicable_hinge_demand() {
    // 内法3m、上2-D22・下4-D22、2-D10@250、Rp=.05。かつての比較需要は72.532 kNで、
    // QL=10 kNではQsu=117.756 kN以下、QL=50 kNでは比較を満たさない。
    for ql_n in [10_000.0, 50_000.0] {
        let mut model = beam_model(&[2], &[4]);
        model.nodes[3].coord[0] = 3000.0;
        let Some(SectionShape::RcBeamRect { rebar, .. }) = model.sections[1].shape.as_mut() else {
            unreachable!();
        };
        rebar.stirrup.pitch = 250.0;
        model.load_cases[0].nodal.push(NodalLoad::manual(
            NodeId(3),
            [0.0, 0.0, -ql_n, 0.0, 0.0, 0.0],
        ));
        model.load_cases[0].nodal.push(NodalLoad::manual(
            NodeId(1),
            [3_000_000.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        ));
        let mut app = solve_beam_model(model);
        close(beam_forces(&app, 0).at[0].1[5], -3_000.0 * ql_n);
        close(beam_forces(&app, 0).at.last().unwrap().1[5], 0.0);
        let checks = app.session.compute_ultimate_checks().unwrap();
        let beam = checks.iter().find(|check| check.elem == ElemId(1)).unwrap();
        let column = checks.iter().find(|check| check.elem == ElemId(0)).unwrap();
        close(beam.mu, 108_797_403.107);
        assert!(beam.qsu.is_nan());
        assert!(beam.bond_stress.is_none());
        assert!(!beam.ok);
        assert!(column.unchecked_reason.is_some());
        assert!(!column.ok && column.shear_margin.is_nan());
        let reason = beam.unchecked_reason.as_deref().unwrap();
        let cause = "ultimate_beam_hinge_free_end: j端";
        assert!(reason.contains(cause), "{reason}");
        assert!(beam.qmu.is_nan() && beam.shear_margin.is_nan() && beam.bond_margin.is_nan());
        {
            let labels = ultimate_table_labels(&mut app);
            for text in ["108.8（参考）", "未算定", "未検定", "未検定 2 本"] {
                assert!(labels.iter().any(|label| label == text), "{labels:?}");
            }
            assert_eq!(
                labels.iter().filter(|&label| label == "-").count(),
                5,
                "{labels:?}"
            );
            let detail = ultimate_table_hover(&mut app, "1", 0, "τD=");
            for expected in ["τD=未算定", "付着余裕度=未算定", cause] {
                assert!(detail.contains(expected), "{expected}: {detail}");
            }
        }
    }
}

#[test]
fn actual_rc_beam_with_verified_zero_axial_force_displays_arakawa_mean_capacity() {
    use sepika_core::model::{ForceRegime, RcBeamReference};

    let mut model = beam_model(&[4], &[4]);
    let Some(SectionShape::RcBeamRect { rebar, .. }) = &mut model.sections[1].shape else {
        unreachable!()
    };
    rebar.main_dia = sepika_core::section_shape::RebarSize::Standard(
        sepika_core::section_shape::StandardRebar::D22,
    );
    model.nodes[3]
        .restraint
        .set_fixed(sepika_core::dof::Dof::Ux);
    model.nodes[3]
        .restraint
        .set_fixed(sepika_core::dof::Dof::Uy);
    model.elements[1].force_regime = ForceRegime::ConcentratedSpring;
    model.set_member_rc_beam_reference(
        ElemId(1),
        Some(RcBeamReference::AntisymmetricHalfMemberWithoutAxialForce),
    );
    model.load_cases[0].nodal.push(NodalLoad::manual(
        NodeId(3),
        [0.0, 0.0, -10_000.0, 0.0, 0.0, 0.0],
    ));
    let mut app = solve_beam_model(model);
    app.generate_stories_action();
    app.run_seismic(SeismicDir::Y);
    app.session.core.analysis_cfg.push_dir = SeismicDir::Y;
    app.session.core.analysis_cfg.push_steps = 3;
    app.session.core.analysis_cfg.push_use_drift_angle = false;
    app.run_pushover();
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    app.session.core.ultimate_use_pushover = true;
    let po = app
        .session
        .core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .pushover_y
        .as_mut()
        .unwrap();
    let response = &po.confirmed_history.as_ref().unwrap()[1];
    let member = response
        .members
        .iter()
        .find(|member| member.elem == ElemId(1))
        .unwrap();
    let actions = member.rc_beam_ultimate_shear.unwrap().unwrap();
    assert_eq!(actions.axial_range_n, [0.0; 2]);
    po.capacity_evaluation = Some(
        po.evaluation_point(
            EvaluationPurpose::HoldingCapacity,
            SeismicDir::Y,
            response.step,
            "RC梁の軸力なしを確認したstep".into(),
        )
        .unwrap(),
    );

    let demands = app.ultimate_demand_by_elem().unwrap();
    let demand = &demands.iter().find(|(id, _)| *id == ElemId(1)).unwrap().1;
    assert_eq!(demand.rc_beam_ultimate_shear, Some(Ok(actions)));
    let checks = app.session.compute_ultimate_checks().unwrap();
    let beam = checks.iter().find(|check| check.elem == ElemId(1)).unwrap();
    // Fc24・400×600、主筋4-D22相当、補強筋2-D10相当@100、N=0、M/(Qd)の上限3。
    close(beam.qmu, 10_000.0);
    close(beam.qsu, 332_617.813_860_871_25);
    close(beam.shear_margin, 33.261_781_386_087_13);
    {
        let labels = ultimate_table_labels(&mut app);
        for text in ["332.6", "33.26"] {
            assert!(labels.iter().any(|label| label == text), "{labels:?}");
        }
    }

    for has_shear_evidence in [true, false] {
        if !has_shear_evidence {
            let po = app
                .session
                .core
                .scoped
                .results
                .as_mut()
                .unwrap()
                .pushover_y
                .as_mut()
                .unwrap();
            for response in po.confirmed_history.as_mut().unwrap() {
                for member in &mut response.members {
                    member.rc_beam_ultimate_shear = None;
                }
            }
        }
        let path = std::env::temp_dir().join(format!(
            "sepika1873-face-{has_shear_evidence}-{}.ovika",
            std::process::id()
        ));
        app.save_project_to(path.clone());
        assert!(
            app.session.core.scoped.last_error.is_none(),
            "{:?}",
            app.session.core.scoped.last_error
        );
        let mut loaded = App::default();
        loaded.open_project_from(path.clone());
        std::fs::remove_file(path).unwrap();
        assert!(
            loaded.session.core.scoped.last_error.is_none(),
            "{:?}",
            loaded.session.core.scoped.last_error
        );
        loaded.session.core.ultimate_use_pushover = true;
        let checks = loaded.session.compute_ultimate_checks().unwrap();
        let beam = checks.iter().find(|check| check.elem == ElemId(1)).unwrap();
        close(beam.qmu, 10_000.0);
        if has_shear_evidence {
            close(beam.qsu, 332_617.813_860_871_25);
            close(beam.shear_margin, 33.261_781_386_087_13);
        } else {
            assert!(beam.qsu.is_nan() && beam.shear_margin.is_nan());
            assert!(
                beam.mu.is_finite() && beam.detail.contains("増分解析を再実行してください"),
                "{beam:?}"
            );
        }
    }
}

#[test]
fn rc_ultimate_ovika_rejects_nonfinite_rp_retired_settings_and_old_response_contract() {
    use sepika_core::result_contract::ANALYSIS_CONTRACT_VERSION;
    use sepika_io::ovika::{load_ovika, save_ovika, OvikaExtras};

    let path = std::env::temp_dir().join(format!("sepika1871-{}.ovika", std::process::id()));
    let mut app = column();
    app.session.core.model.load_cases[0].nodal[0].values[1] = 6000.0;
    solve_statics(&mut app);
    app.generate_stories_action();
    app.run_seismic(SeismicDir::X);
    app.session.core.analysis_cfg.push_steps = 3;
    app.session.core.analysis_cfg.push_use_drift_angle = false;
    app.run_pushover();
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    let static_labels = ultimate_table_labels(&mut app).join("\n");
    assert!(
        static_labels.contains("静的・両端ヒンジ略算では終局せん断は未算定"),
        "{static_labels}"
    );

    app.session.core.ultimate_use_pushover = true;
    let run = app
        .session
        .core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .pushover_x
        .as_mut()
        .unwrap();
    let step = run.confirmed_history.as_ref().unwrap()[1].step;
    run.capacity_evaluation = Some(
        run.evaluation_point(
            EvaluationPurpose::HoldingCapacity,
            SeismicDir::X,
            step,
            "RC柱の終局せん断の採用ステップ".into(),
        )
        .unwrap(),
    );
    let before_save = app.session.compute_ultimate_checks().unwrap();
    assert_eq!(before_save.len(), 1);
    assert!(before_save[0].shear_margin.is_finite());
    let expected = [
        "301.9".to_owned(),
        format!("{:.2}", before_save[0].shear_margin),
    ];
    app.save_project_to(path.clone());
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    let saved = load_ovika(&path).unwrap();
    let mut loaded = App::default();
    loaded.open_project_from(path.clone());
    assert!(
        loaded.session.core.scoped.last_error.is_none(),
        "{:?}",
        loaded.session.core.scoped.last_error
    );
    assert!(loaded.session.core.ultimate_use_pushover);
    let labels = ultimate_table_labels(&mut loaded);
    for number in &expected {
        assert!(labels.contains(number), "{labels:?}");
    }

    let mut saved_results: SavedResults = rmp_serde::from_slice(&saved.results.unwrap()).unwrap();
    assert_eq!(
        saved_results.bundle.analysis_contract_version,
        Some(ANALYSIS_CONTRACT_VERSION)
    );
    let mut invalid_results = saved_results.clone();
    let run = invalid_results.bundle.pushover_x.as_mut().unwrap();
    run.confirmed_history.as_mut().unwrap()[1].members[0].rp = f64::NAN;
    let invalid_results = rmp_serde::to_vec_named(&invalid_results).unwrap();
    save_ovika(
        &path,
        &saved.model,
        OvikaExtras {
            results: Some(&invalid_results),
            analysis_settings: saved.analysis_settings.as_deref(),
            ..Default::default()
        },
    )
    .unwrap();
    let mut invalid = App::default();
    invalid.open_project_from(path.clone());
    assert!(invalid.core.ultimate_use_pushover);
    let error = invalid.session.compute_ultimate_checks().unwrap_err();
    assert!(error.contains("confirmed_member_nonfinite"), "{error}");

    // 廃止直前の版の境界を検証するため、入力照合に必要な現行の記録をそろえたまま版を戻す。
    saved_results.bundle.analysis_contract_version = Some(108);
    saved_results.bundle.design_contract_version = Some(109);
    let old_results = rmp_serde::to_vec_named(&saved_results).unwrap();

    let mut settings: serde_json::Value =
        rmp_serde::from_slice(&saved.analysis_settings.unwrap()).unwrap();
    let retired = [
        ("ultimate_shear_ductility", serde_json::json!(true)),
        ("ultimate_rp", serde_json::json!(0.05)),
        ("ultimate_lightweight", serde_json::json!(true)),
    ];
    for (field, value) in &retired {
        assert!(settings["design_settings"].get(field).is_none());
        settings["design_settings"][field] = value.clone();
    }
    let old_settings = rmp_serde::to_vec_named(&settings).unwrap();
    save_ovika(
        &path,
        &saved.model,
        OvikaExtras {
            results: Some(&old_results),
            analysis_settings: Some(&old_settings),
            ..Default::default()
        },
    )
    .unwrap();
    let mut reopened = App::default();
    reopened.open_project_from(path.clone());
    assert!(
        reopened.session.core.scoped.last_error.is_none(),
        "{:?}",
        reopened.session.core.scoped.last_error
    );
    assert_eq!(reopened.session.core.model.elements.len(), 1);
    assert!(!reopened.session.core.ultimate_use_pushover);
    assert!(reopened.session.core.log.entries.iter().any(|entry| {
        entry
            .message
            .contains("保存された解析タブの設定値を読み込めませんでした")
            && entry.message.contains("ultimate_")
    }));
    assert!(reopened.pushover_for(SeismicDir::X).is_none());
    let notice = reopened
        .session
        .core
        .scoped
        .result_contract_notice
        .as_deref()
        .unwrap();
    assert!(
        notice.contains("保存版=108") && notice.contains("再実行"),
        "{notice}"
    );
    reopened.session.core.ultimate_use_pushover = true;
    let error = reopened.session.compute_ultimate_checks().unwrap_err();
    assert!(error.contains("ultimate_input_stale"), "{error}");
    let labels = ultimate_table_labels(&mut reopened);
    let text = labels.join("\n");
    for expected in [
        "終局せん断は適用条件を満たす普通コンクリートの無孔矩形断面が対象",
        "梁は荒川mean式、柱は修正荒川mean式",
        "確定総応答による軸終局照査は矩形柱・充実円形柱が対象",
        "RC規準16条",
        "確定総応答が不足・未検定",
        "増分解析を再実行",
    ] {
        assert!(text.contains(expected), "{text}");
    }
    for number in &expected {
        assert!(!labels.contains(number), "{labels:?}");
    }
    for retired_label in ["靭性指針式(Vu)", "塑性理論式(Qsu)", "ヒンジ回転角 Rp:"] {
        assert!(!text.contains(retired_label), "{text}");
    }
    reopened.save_project_to(path.clone());
    assert!(
        reopened.session.core.scoped.last_error.is_none(),
        "{:?}",
        reopened.session.core.scoped.last_error
    );
    let resaved = load_ovika(&path).unwrap();
    std::fs::remove_file(path).unwrap();
    assert!(resaved.results.is_none());
    let settings: serde_json::Value =
        rmp_serde::from_slice(&resaved.analysis_settings.unwrap()).unwrap();
    assert_eq!(settings["design_settings"]["ultimate_use_pushover"], true);
    for (field, _) in retired {
        assert!(
            settings["design_settings"].get(field).is_none(),
            "{settings}"
        );
    }
}

#[test]
fn actual_rc_cantilever_with_member_load_displays_capacity_and_reference_mu() {
    use sepika_core::dof::Dof;
    use sepika_core::model::{ForceRegime, MemberLoad, MemberLoadKind};

    let mut model = beam_model(&[4], &[4]);
    let Some(SectionShape::RcBeamRect { rebar, .. }) = &mut model.sections[1].shape else {
        unreachable!()
    };
    rebar.main_dia = sepika_core::section_shape::RebarSize::Standard(
        sepika_core::section_shape::StandardRebar::D22,
    );
    for dof in [Dof::Uy, Dof::Rx, Dof::Rz] {
        model.nodes[3].restraint.set_fixed(dof);
    }
    model.elements[1].force_regime = ForceRegime::Fiber;
    model.load_cases[0].nodal.push(NodalLoad::manual(
        NodeId(3),
        [0.0, 0.0, -10_000.0, 0.0, 0.0, 0.0],
    ));
    model.load_cases[0].member.push(MemberLoad::manual(
        ElemId(1),
        [0.0, 0.0, -1.0],
        MemberLoadKind::Distributed {
            a: 0.0,
            b: 6000.0,
            w1: 0.5,
            w2: 0.5,
        },
    ));
    let mut app = solve_beam_model(model);
    app.generate_stories_action();
    app.run_seismic(SeismicDir::Y);
    app.session.core.analysis_cfg.push_dir = SeismicDir::Y;
    app.session.core.analysis_cfg.push_steps = 3;
    app.session.core.analysis_cfg.push_use_drift_angle = false;
    app.run_pushover();
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    app.session.core.ultimate_use_pushover = true;
    let po = app
        .session
        .core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .pushover_y
        .as_mut()
        .unwrap();
    let response = &po.confirmed_history.as_ref().unwrap()[1];
    let member = response
        .members
        .iter()
        .find(|member| member.elem == ElemId(1))
        .unwrap();
    let actions = member.rc_beam_ultimate_shear.unwrap().unwrap();
    close(actions.max_mq[0].0, 69e6);
    close(actions.max_mq[0].1, 13e3);
    po.capacity_evaluation = Some(
        po.evaluation_point(
            EvaluationPurpose::HoldingCapacity,
            SeismicDir::Y,
            response.step,
            "RC梁の総せん断力を照合するstep".into(),
        )
        .unwrap(),
    );
    let checks = app.session.compute_ultimate_checks().unwrap();
    let beam = checks.iter().find(|check| check.elem == ElemId(1)).unwrap();
    close(beam.qmu, 13e3);
    close(beam.qsu, 332_617.813_860_871_25);
    close(beam.shear_margin, 25.585_985_681_605_48);
    assert!(
        beam.detail.contains("参考曲げ略算 Mu")
            && beam
                .detail
                .contains("ultimate_beam_mu_applicability_unverified:")
    );
    {
        let labels = ultimate_table_labels(&mut app);
        assert!(
            labels.iter().any(|label| label.ends_with("（参考）")),
            "{labels:?}"
        );
        assert!(labels.iter().any(|label| label == "未検定"), "{labels:?}");
        assert!(labels.iter().any(|label| label == "未算定"), "{labels:?}");
    }
}
