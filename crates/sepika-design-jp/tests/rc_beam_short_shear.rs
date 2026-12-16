use std::collections::HashMap;

use sepika_core::ids::{ElemId, LoadCaseId, NodeId};
use sepika_core::model::{
    LoadCase, LoadCaseKind, LoadCombination, MemberLoad, MemberLoadKind, NodalLoad,
};
use sepika_core::section_shape::SectionShape;
use sepika_design_jp::{
    run_confirmed_static_member_design_checks, run_member_design_checks,
    run_member_design_checks_from_saved_response, CheckComponent, CheckKind, CheckOutcome,
    LoadTerm, MemberDesignCheckOptions, QdMethod,
};
use sepika_element::frame::beam::MemberForces;
use sepika_solver::statics::analysis::Analysis;

#[allow(dead_code)]
#[path = "fixtures/rc_beam_asymmetric_model.rs"]
mod asymmetric;
#[allow(dead_code)]
#[path = "fixtures/rc_beam_qd1_model.rs"]
mod input;

const BEAM: ElemId = ElemId(0);
const DEAD: LoadCaseId = LoadCaseId(0);
const EX: LoadCaseId = LoadCaseId(2);

fn shear(outcome: &CheckOutcome) -> Option<&CheckComponent> {
    let CheckOutcome::Checked(result) = outcome else {
        return None;
    };
    result
        .components
        .iter()
        .find(|component| component.kind == CheckKind::Shear)
}

#[test]
fn average_bond_matches_vertical_casting_class_on_a_rolled_horizontal_beam() {
    let mut model = input::model();
    model.sections[0] = asymmetric::section(400.0, 600.0, 20.0, &[4], &[4]);
    let forces = [(
        BEAM,
        MemberForces {
            at: vec![(0.5, [0.0, 0.0, 0.0, 0.0, 0.0, 30e6])],
        },
    )];
    let mut ratios = Vec::new();
    for (rotation, category) in [
        ([0.0, 0.0, 1.0], "その他の鉄筋"),
        ([0.0, 1.0, 0.0], "上端筋"),
    ] {
        model.elements[0].local_axis.ref_vector = rotation;
        let report =
            run_member_design_checks(&model, &forces, &[], &MemberDesignCheckOptions::default())
                .unwrap();
        let checked = report
            .member_checks
            .iter()
            .find_map(|(_, xi, outcome)| match outcome {
                CheckOutcome::Checked(result) if *xi == 0.5 => {
                    result.components.iter().find(|c| c.kind == CheckKind::Bond)
                }
                _ => None,
            })
            .unwrap_or_else(|| panic!("{report:?}"));
        assert!(checked.detail.contains(category), "{checked:?}");
        ratios.push(checked.ratio);
    }
    assert!((ratios[1] - 1.5 * ratios[0]).abs() < 1e-12, "{ratios:?}");
}

#[test]
fn average_bond_uses_same_load_shear_to_select_effective_length_and_reports_off_station_peak() {
    let mut model = input::model();
    model.nodes[1].coord[0] = 6000.0;
    model.elements[0].rigid_zone.face_i = Some(0.0);
    model.elements[0].rigid_zone.face_j = Some(0.0);
    model.sections[0] = asymmetric::section(400.0, 600.0, 20.0, &[4], &[4]);
    model.load_cases[0].nodal.clear();
    let terms = [(DEAD, 1.0)];
    let options = MemberDesignCheckOptions {
        term: LoadTerm::Long,
        steel_beam_span_load_terms: Some(&terms),
        ..Default::default()
    };
    // FC24の対称断面で中立軸162.807 mm、換算断面二次モーメント3.44314 × 10^9 mm⁴。
    for (point_load_n, reaction_n, qz_n, ratio, length) in [
        (
            90_000.0,
            60_000.0,
            0.0,
            0.066_689_756_651,
            "ld（式(15.1)以下）=6000.0 mm",
        ),
        (
            90_000.0,
            60_000.0,
            2_000.0,
            0.073_285_446_869,
            "ld−d=5460.0 mm",
        ),
        (
            300_000.0,
            200_000.0,
            0.0,
            0.244_284_822_898,
            "ld−d=5460.0 mm",
        ),
    ] {
        model.load_cases[0].member = vec![MemberLoad::manual(
            BEAM,
            [0.0, 0.0, -1.0],
            MemberLoadKind::Point {
                a: 2000.0,
                p: point_load_n,
            },
        )];
        let response = [(
            BEAM,
            MemberForces {
                at: [0.0_f64, 3000.0, 6000.0]
                    .map(|x| {
                        let qy_n = if x <= 2000.0 {
                            reaction_n
                        } else {
                            reaction_n - point_load_n
                        };
                        let mz_nmm = reaction_n * x - point_load_n * (x - 2000.0).max(0.0);
                        (x / 6000.0, [0.0, qy_n, qz_n, 0.0, -qz_n * x, mz_nmm])
                    })
                    .to_vec(),
            },
        )];
        let report =
            run_member_design_checks_from_saved_response(&model, &response, &[], &options).unwrap();
        let rows = &report.member_checks;
        assert!(rows.iter().all(|(_, xi, _)| [0.0, 0.5, 1.0].contains(xi)));
        let center = rows
            .iter()
            .find_map(|(_, xi, outcome)| match outcome {
                CheckOutcome::Checked(result) if *xi == 0.5 => result
                    .components
                    .iter()
                    .find(|component| component.kind == CheckKind::Bond),
                _ => None,
            })
            .unwrap_or_else(|| panic!("{rows:?}"));
        assert!((center.ratio - ratio).abs() < 1e-9, "{center:?}");
        assert!(center.detail.contains(length), "{center:?}");
        assert!(center.detail.contains("33.333%"), "{center:?}");
        assert!(center.detail.contains("別途照査"), "{center:?}");
        let mut unknown_material = model.clone();
        unknown_material.materials[0].fc = Some(60.1);
        let incomplete = run_member_design_checks_from_saved_response(
            &unknown_material,
            &response,
            &[],
            &options,
        )
        .unwrap();
        assert!(incomplete.member_checks.iter().any(|(_, xi, outcome)| {
            *xi == 0.5
                && matches!(outcome, CheckOutcome::Skipped { reason }
                if reason.contains("付着検定未算定") && reason.contains("33.333%"))
        }));
        let mut partial_model = model.clone();
        let Some(SectionShape::RcBeamRect { rebar, .. }) = partial_model.sections[0].shape.as_mut()
        else {
            unreachable!();
        };
        rebar.stirrup.pitch = f64::NAN;
        let partial =
            run_member_design_checks_from_saved_response(&partial_model, &response, &[], &options)
                .unwrap();
        assert!(partial.member_checks.iter().any(|(_, xi, outcome)| {
            *xi == 0.5
                && matches!(outcome, CheckOutcome::Skipped { reason }
                if reason.contains("あばら筋間隔が非有限") && reason.contains("33.333%"))
        }));
        let mut torsion = response.clone();
        for (_, forces) in &mut torsion[0].1.at {
            forces[3] = 1000.0;
        }
        let partial =
            run_member_design_checks_from_saved_response(&model, &torsion, &[], &options).unwrap();
        assert!(partial.member_checks.iter().any(|(_, xi, outcome)| {
            *xi == 0.5
                && matches!(outcome, CheckOutcome::Skipped { reason }
                if reason.contains("ねじり") && reason.contains("33.333%"))
        }));
    }
}

#[test]
fn damage_control_recovers_the_peak_between_saved_stations_and_both_face_cuts() {
    for (load_mm, right_face_known, expected_alpha, expected_q_n) in [
        (900.0, true, "α=1.517", 155_000.0),
        (600.0, true, "α=1.913", 170_000.0),
        (900.0, false, "α=1.517", 155_000.0),
    ] {
        let mut model = input::model();
        model.nodes[1].coord[0] = 4_000.0;
        model.elements[0].rigid_zone.face_i = Some(600.0);
        model.elements[0].rigid_zone.face_j = right_face_known.then_some(600.0);
        let Some(SectionShape::RcBeamRect { b, rebar, .. }) = model.sections[0].shape.as_mut()
        else {
            unreachable!()
        };
        *b = 250.0;
        rebar.stirrup.pitch = 250.0;
        let section = &mut model.sections[0];
        let mut rebuilt = section
            .shape
            .as_ref()
            .unwrap()
            .to_section(section.id, section.name.clone());
        rebuilt.material = section.material;
        rebuilt.rebar_material = section.rebar_material;
        rebuilt.shear_rebar_material = section.shear_rebar_material;
        rebuilt.frame_use = section.frame_use;
        *section = rebuilt;
        model.load_cases[0].nodal.clear();
        model.load_cases[0].member = vec![MemberLoad::manual(
            BEAM,
            [0.0, 0.0, -1.0],
            MemberLoadKind::Point {
                a: load_mm,
                p: 200_000.0,
            },
        )];
        let terms = [(DEAD, 1.0)];
        let rows = [0.0, 600.0, 2_000.0, 3_400.0, 4_000.0];
        let response = [(
            BEAM,
            MemberForces {
                at: rows
                    .into_iter()
                    .map(|x| {
                        let load_passed = x > load_mm;
                        let qy = expected_q_n - if load_passed { 200_000.0 } else { 0.0 };
                        let mz = expected_q_n * x - 200_000.0 * (x - load_mm).max(0.0);
                        (x / 4_000.0, [0.0, qy, 0.0, 0.0, 0.0, mz])
                    })
                    .collect(),
            },
        )];
        let options = MemberDesignCheckOptions {
            term: LoadTerm::Short,
            rc_damage_control: true,
            steel_beam_span_load_terms: Some(&terms),
            ..Default::default()
        };
        let report =
            run_member_design_checks_from_saved_response(&model, &response, &[], &options).unwrap();
        let face: Vec<_> = report
            .member_checks
            .iter()
            .filter(|(_, x, _)| *x == 0.15)
            .filter_map(|(_, _, outcome)| shear(outcome))
            .collect();
        assert_eq!(face.len(), 1, "{:?}", report.member_checks);
        for shear in &face {
            assert!(shear.detail.contains(expected_alpha), "{shear:?}");
            let span = if right_face_known {
                "材端フェース間"
            } else {
                "実材軸のi端・j端間"
            };
            assert!(shear.detail.contains(span), "{shear:?}");
        }
        if load_mm == 900.0 {
            assert!((face[0].ratio - 1.077).abs() < 0.002, "{:?}", face[0]);
        } else {
            assert!(face[0].detail.contains("|Q|=170000.0 N"));
        }
        let long_options = MemberDesignCheckOptions {
            term: LoadTerm::Long,
            ..options
        };
        let long_check = |model: &sepika_core::model::Model| {
            let report =
                run_member_design_checks_from_saved_response(model, &response, &[], &long_options)
                    .unwrap();
            let face = report
                .member_checks
                .iter()
                .find(|(_, x, outcome)| *x == 0.15 && shear(outcome).is_some())
                .expect("長期の指定断面");
            let component = shear(&face.2).unwrap();
            assert!(component.detail.contains(expected_alpha), "{component:?}");
            assert!(component
                .detail
                .contains(&format!("|Q|={expected_q_n:.1} N")));
            component.clone()
        };
        let uncracked = long_check(&model);
        assert!(uncracked.detail.contains("式(15.1)"));
        model
            .rc_beam_long_shear_cracking
            .push(sepika_core::model::RcBeamLongShearCracking { elem: BEAM });
        let cracked = long_check(&model);
        assert!(cracked.detail.contains("式(15.2)"));
        assert!(cracked.ratio < uncracked.ratio);
    }
}

#[test]
fn equal_absolute_moment_uses_the_critical_tension_depth_at_every_design_section() {
    let mut model = asymmetric::model(true);
    let Some(SectionShape::RcBeamRect { rebar, .. }) = model.sections[0].shape.as_mut() else {
        unreachable!();
    };
    rebar.stirrup.pitch = 250.0;
    model.nodes[1].coord[0] = 1_200.0;
    model.elements[0].rigid_zone.face_i = Some(0.0);
    model.elements[0].rigid_zone.face_j = Some(0.0);
    let terms = [(DEAD, 1.0)];
    let qy_n = 100_000.0;
    let rows = [0.0, 0.5, 1.0];
    let response = [(
        BEAM,
        MemberForces {
            at: rows
                .into_iter()
                .zip([-60e6, 0.0, 60e6])
                .map(|(x, mz)| (x, [0.0, qy_n, 0.0, 0.0, 0.0, mz]))
                .collect(),
        },
    )];
    let options = MemberDesignCheckOptions {
        term: LoadTerm::Short,
        rc_damage_control: true,
        steel_beam_span_load_terms: Some(&terms),
        ..Default::default()
    };
    let checks = run_member_design_checks_from_saved_response(&model, &response, &[], &options)
        .unwrap()
        .member_checks;
    let evaluated: Vec<_> = checks
        .iter()
        .filter_map(|(_, x, outcome)| shear(outcome).map(|result| (*x, result)))
        .collect();
    assert_eq!(evaluated.len(), rows.len(), "{checks:?}");
    for ((position, result), expected_x) in evaluated.into_iter().zip(rows) {
        assert_eq!(position, expected_x, "{checks:?}");
        assert!(result.detail.contains("α=1.231"), "{result:?}");
        assert!(
            result.detail.contains("Mz=-60000000.0 N·mm, d=266.8 mm"),
            "{result:?}"
        );
    }
    let mut inconsistent = response;
    inconsistent[0].1.at[2].1[5] += 5e6;
    let report =
        run_member_design_checks_from_saved_response(&model, &inconsistent, &[], &options).unwrap();
    assert!(report
        .member_checks
        .iter()
        .all(|(_, _, outcome)| shear(outcome).is_none()));
    assert!(report.member_checks.iter().any(|(_, _, outcome)| matches!(outcome, CheckOutcome::Skipped { reason } if reason.contains("釣合い"))));
}

#[test]
fn each_seismic_state_keeps_its_direction_and_adopts_qd_at_the_design_section() {
    use sepika_core::ids::StoryId;
    use sepika_core::model::Story;

    let mut model = input::model();
    input::add_columns_at_outer_nodes(&mut model, [0.0, 1.0, 0.0]);
    model.stories = vec![
        Story::new(StoryId(0), "基礎階".into(), Some(-3_000.0), Some(0.0)),
        Story::new(StoryId(1), "梁階".into(), Some(0.0), Some(0.0)),
    ];
    for node in &mut model.nodes {
        node.story = Some(if node.coord[2] == 0.0 {
            StoryId(1)
        } else {
            StoryId(0)
        });
    }
    model.sections[1].rebar_material = model.sections[0].rebar_material;
    model.sections[1].shear_rebar_material = model.sections[0].shear_rebar_material;
    model.load_cases[0].nodal.clear();
    model.load_cases.push(LoadCase {
        origin: Default::default(),
        id: EX,
        name: "地震試験".into(),
        kind: LoadCaseKind::Seismic,
        nodal: [NodeId(0), NodeId(1)]
            .map(|node| NodalLoad::manual(node, [120_000.0, 0.0, 0.0, 0.0, 0.0, 0.0]))
            .to_vec(),
        member: vec![],
    });
    for loaded in [true, false] {
        model.load_cases[0].member = if loaded {
            model.materials[0].density = 2.4e-9;
            let (_, generated) =
                sepika_load::self_weight::self_weight_case_content(&model, &Default::default())
                    .unwrap();
            let beam_weight = generated
                .into_iter()
                .find(|load| load.elem == BEAM)
                .expect("RC大梁の全長に配分する自動自重");
            assert!(matches!(beam_weight.kind,
                MemberLoadKind::Distributed { a: 0.0, b: 4500.0, w1, w2 }
                if w1 > 0.0 && w1 == w2));
            vec![beam_weight]
        } else {
            Vec::new()
        };
        let analysis = Analysis::prepare(&model).unwrap();
        let gravity = analysis.confirmed_linear_static(DEAD).unwrap();
        let gravity_terms = [(DEAD, 1.0)];
        let q0 = HashMap::from([(BEAM, if loaded { 112_500.0 } else { 0.0 })]);
        for sign in [1.0, -1.0] {
            let response = analysis
                .confirmed_linear_combination(&LoadCombination {
                    id: sepika_core::ids::LoadCombinationId(0),
                    display_only: false,
                    name: format!("G {sign:+} EX"),
                    terms: vec![(DEAD, 1.0), (EX, sign)],
                })
                .unwrap();
            let options = MemberDesignCheckOptions {
                term: LoadTerm::Short,
                rc_damage_control: false,
                qd_method: QdMethod::Min,
                long_member_forces: Some(&gravity.result().member_forces),
                gravity_load_terms: Some(&gravity_terms),
                q_simple_by_elem: Some(&q0),
                steel_beam_span_load_terms: Some(response.effective_terms()),
                ..Default::default()
            };
            let report = run_confirmed_static_member_design_checks(&response, &options).unwrap();
            let saved = run_member_design_checks_from_saved_response(
                response.model(),
                &response.result().member_forces,
                &response.result().panel_moments,
                &options,
            )
            .unwrap();
            let beam = |report: sepika_design_jp::MemberDesignCheckReport| {
                report
                    .member_checks
                    .into_iter()
                    .filter(|(id, _, _)| *id == BEAM)
                    .filter(|(_, _, outcome)| {
                        !matches!(outcome, CheckOutcome::Skipped { reason }
                            if reason.starts_with("RC梁の構造規定は一部未判定です"))
                    })
                    .collect::<Vec<_>>()
            };
            let checks = beam(report);
            assert_eq!(beam(saved), checks);
            let small_end = if sign > 0.0 {
                250.0 / 4500.0
            } else {
                1.0 - 250.0 / 4500.0
            };
            for (_, _, outcome) in &checks {
                if loaded {
                    let result = shear(outcome).expect("同じ地震方向のQD2だけで検定できる");
                    assert!(result.detail.contains("QD2・材端フェース間"), "{result:?}");
                    assert!(result.detail.contains("QD2単独を採用"), "{result:?}");
                    assert!(result.detail.contains("内法外の荷重伝達"), "{result:?}");
                } else {
                    let result = shear(outcome)
                        .expect("長期重力せん断・曲げがゼロならQD1の分布を確認できる");
                    assert_demand(result, 73_390.6, "QD1・");
                }
            }
            if loaded {
                let qd2_options = MemberDesignCheckOptions {
                    qd_method: QdMethod::Qd2,
                    ..options.clone()
                };
                let qd2 = beam(
                    run_confirmed_static_member_design_checks(&response, &qd2_options).unwrap(),
                );
                for (_, position, outcome) in &checks {
                    let explicit = qd2
                        .iter()
                        .find(|(_, qd2_position, _)| position == qd2_position)
                        .and_then(|(_, _, outcome)| shear(outcome))
                        .expect("明示QD2の同断面の結果");
                    assert_eq!(shear(outcome).unwrap().ratio, explicit.ratio);
                }
                let qd1_options = MemberDesignCheckOptions {
                    qd_method: QdMethod::Qd1,
                    ..options
                };
                let qd1 = beam(
                    run_confirmed_static_member_design_checks(&response, &qd1_options).unwrap(),
                );
                assert!(qd1.iter().all(|(_, _, outcome)| shear(outcome).is_none()));
                assert!(qd1.iter().any(|(_, _, outcome)| matches!(
                    outcome,
                    CheckOutcome::Skipped { reason } if reason.contains("内法外の部材荷重")
                )));
            }
            assert!(checks.iter().any(|(_, x, _)| *x == small_end));
            assert!(checks.iter().any(|(_, x, _)| *x == 0.5));
        }
    }
}

#[test]
fn qd1_uses_the_clear_span_supports_for_a_point_load() {
    let mut model = input::model();
    model.nodes[1].coord[0] = 6_000.0;
    input::add_columns_at_outer_nodes(&mut model, [0.0, 1.0, 0.0]);
    let old_column = &model.sections[1];
    let mut shape = old_column.shape.clone().unwrap();
    let SectionShape::RcColumnRect { b, d, .. } = &mut shape else {
        unreachable!();
    };
    *b = 1_200.0;
    *d = 1_200.0;
    let mut column = shape.to_section(old_column.id, old_column.name.clone());
    column.material = old_column.material;
    column.rebar_material = model.sections[0].rebar_material;
    column.shear_rebar_material = model.sections[0].shear_rebar_material;
    column.frame_use = old_column.frame_use;
    model.sections[1] = column;
    model.load_cases[0].nodal.clear();
    model.load_cases[0].member = vec![MemberLoad::manual(
        BEAM,
        [0.0, 0.0, -1.0],
        MemberLoadKind::Point {
            a: 1_200.0,
            p: 300_000.0,
        },
    )];
    model.load_cases.push(LoadCase {
        origin: Default::default(),
        id: EX,
        name: "地震試験".into(),
        kind: LoadCaseKind::Seismic,
        nodal: vec![],
        member: vec![],
    });
    let analysis = Analysis::prepare(&model).unwrap();
    let gravity = analysis.confirmed_linear_static(DEAD).unwrap();
    let response = analysis
        .confirmed_linear_combination(&LoadCombination {
            id: sepika_core::ids::LoadCombinationId(0),
            display_only: false,
            name: "G + E".into(),
            terms: vec![(DEAD, 1.0), (EX, 1.0)],
        })
        .unwrap();
    let options = MemberDesignCheckOptions {
        term: LoadTerm::Short,
        rc_damage_control: false,
        qd_method: QdMethod::Qd1,
        long_member_forces: Some(&gravity.result().member_forces),
        gravity_load_terms: Some(&[(DEAD, 1.0)]),
        ..Default::default()
    };
    let report = run_confirmed_static_member_design_checks(&response, &options).unwrap();
    let component = report
        .member_checks
        .iter()
        .filter(|(id, _, _)| *id == BEAM)
        .find_map(|(_, _, outcome)| shear(outcome))
        .unwrap_or_else(|| panic!("{:?}", report.member_checks));
    assert!(component.detail.contains("Q0=262500.0 N"), "{component:?}");
    assert_demand(component, 323_658.8, "QD1・");

    let missing_reference = run_confirmed_static_member_design_checks(
        &response,
        &MemberDesignCheckOptions {
            long_member_forces: None,
            gravity_load_terms: None,
            ..options
        },
    )
    .unwrap();
    let mut checks = missing_reference
        .member_checks
        .iter()
        .filter(|(id, _, _)| *id == BEAM);
    assert!(checks
        .clone()
        .all(|(_, _, outcome)| shear(outcome).is_none()));
    assert!(checks.any(|(_, _, outcome)| matches!(
        outcome,
        CheckOutcome::Skipped { reason } if reason.contains("安全確保に必要な同じ荷重状態の重力参照")
    )));
}

#[test]
fn an_unverified_slab_holds_qd1_dependent_bond_and_preserves_independent_checks() {
    let mut model = input::beam_with_recorded_continuous_slab_rebar();
    for slab in &mut model.slabs {
        slab.plate.top_reinforcement = None;
    }
    model.load_cases[0].nodal.clear();
    model.load_cases[0].member = vec![MemberLoad::manual(
        BEAM,
        [0.0, 0.0, -1.0],
        MemberLoadKind::Point {
            a: 3250.0,
            p: 1_000_000.0,
        },
    )];
    model.load_cases.push(LoadCase {
        origin: Default::default(),
        id: EX,
        name: "地震試験".into(),
        kind: LoadCaseKind::Seismic,
        nodal: vec![],
        member: vec![],
    });
    let i_face = 250.0_f64 / 6500.0;
    let j_face = 1.0 - i_face;
    let rows = |qe_n: f64, me_i_nmm: f64| {
        [(
            BEAM,
            MemberForces {
                at: [0.0, i_face, 0.5, j_face, 1.0]
                    .into_iter()
                    .map(|xi| {
                        let x_mm = xi * 6500.0;
                        // 全長中央の荷重に対し、両実材端の反力は500 kNずつ。
                        let ql_n = if x_mm > 3250.0 { -500_000.0 } else { 500_000.0 };
                        let ml_nmm = 500_000.0 * x_mm.min(6500.0 - x_mm);
                        (
                            xi,
                            [
                                0.0,
                                ql_n + qe_n,
                                0.0,
                                0.0,
                                0.0,
                                ml_nmm + me_i_nmm + qe_n * x_mm,
                            ],
                        )
                    })
                    .collect(),
            },
        )]
    };
    let gravity = rows(0.0, 0.0);
    let selected = rows(200_000.0, 1e9);
    let selected_terms = [(DEAD, 1.0), (EX, 1.0)];
    let check = |qd_method| {
        run_member_design_checks_from_saved_response(
            &model,
            &selected,
            &[],
            &MemberDesignCheckOptions {
                term: LoadTerm::Short,
                rc_damage_control: false,
                qd_method,
                long_member_forces: Some(&gravity),
                gravity_load_terms: Some(&[(DEAD, 1.0)]),
                load_terms: Some(&selected_terms),
                steel_beam_span_load_terms: Some(&selected_terms),
                saved_steel_beam_load_terms: Some(&selected_terms),
                ..Default::default()
            },
        )
        .unwrap()
        .member_checks
    };
    for method in [QdMethod::Qd1, QdMethod::Min] {
        let checks = check(method);
        let mut i_checks = checks
            .iter()
            .filter(|(id, xi, _)| *id == BEAM && *xi == i_face);
        assert!(i_checks.clone().all(|(_, _, outcome)| match outcome {
            CheckOutcome::Checked(result) => result
                .components
                .iter()
                .all(|c| !matches!(c.kind, CheckKind::Bond | CheckKind::Shear)),
            CheckOutcome::Skipped { .. } => true,
        }));
        assert!(i_checks.any(|(_, _, outcome)| matches!(
            outcome,
            CheckOutcome::Skipped { reason } if reason.contains("QD1の下限=548927.0 N")
        )));
        if method == QdMethod::Min {
            let result = checks
                .iter()
                .filter(|(id, xi, _)| *id == BEAM && *xi == j_face)
                .find_map(|(_, _, outcome)| shear(outcome))
                .unwrap_or_else(|| panic!("{checks:?}"));
            assert_demand(result, 200_000.0, "QD2・");
        }
    }
}

#[test]
fn equal_design_shear_uses_the_lower_allowable_capacity() {
    let mut model = input::model();
    model.nodes[1].coord[0] = 2_000.0;
    model.elements[0].rigid_zone.face_i = Some(0.0);
    model.elements[0].rigid_zone.face_j = Some(0.0);
    model.load_cases[0].nodal.clear();
    model.load_cases.push(LoadCase {
        origin: Default::default(),
        id: EX,
        name: "地震試験".into(),
        kind: LoadCaseKind::Seismic,
        nodal: vec![],
        member: vec![],
    });
    let gravity_terms = [(DEAD, 1.0)];
    let terms = [(DEAD, 1.0), (EX, 1.0)];
    let q0 = HashMap::from([(BEAM, 0.0)]);
    let stations = [0.0, 0.5, 1.0];
    let gravity = [(
        BEAM,
        MemberForces {
            at: stations.map(|x| (x, [0.0; 6])).to_vec(),
        },
    )];
    // QD1は内法2 mで146.7811125 kN。隣接する表現値でQD2の倍数と同値になる。
    let qy_n = 97_854.075_f64.next_up();
    let response = [(
        BEAM,
        MemberForces {
            at: stations
                .map(|x| (x, [0.0, qy_n, 0.0, 0.0, 0.0, (x - 0.5) * 2_000.0 * qy_n]))
                .to_vec(),
        },
    )];
    for (method, alpha, governing) in [
        (QdMethod::Qd1, "α=1.168", "QD1・"),
        (QdMethod::Qd2, "α=1.419", "QD2・"),
        (QdMethod::Min, "α=1.168", "QD1・"),
    ] {
        let report = run_member_design_checks_from_saved_response(
            &model,
            &response,
            &[],
            &MemberDesignCheckOptions {
                term: LoadTerm::Short,
                rc_damage_control: false,
                qd_method: method,
                long_member_forces: Some(&gravity),
                gravity_load_terms: Some(&gravity_terms),
                q_simple_by_elem: Some(&q0),
                steel_beam_span_load_terms: Some(&terms),
                ..Default::default()
            },
        )
        .unwrap();
        let (_, _, outcome) = report
            .member_checks
            .iter()
            .find(|(_, x, _)| *x == 0.5)
            .expect("材中央の指定断面");
        let result = shear(outcome).unwrap_or_else(|| panic!("{method:?}: {outcome:?}"));
        assert_demand(result, 146_781.112_5, governing);
        assert!(result.detail.contains(alpha), "{method:?}: {result:?}");
    }
}

fn value_after(detail: &str, label: &str) -> f64 {
    detail
        .split_once(label)
        .unwrap()
        .1
        .split_whitespace()
        .next()
        .unwrap()
        .parse()
        .unwrap()
}

fn assert_demand(shear: &CheckComponent, expected_n: f64, method: &str) {
    assert!(
        (value_after(&shear.detail, "QD=") - expected_n).abs() < 1.0,
        "{shear:?}"
    );
    assert!(shear.detail.contains(method), "{shear:?}");
}
