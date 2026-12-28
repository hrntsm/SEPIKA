use sepika_core::ids::ElemId;
use sepika_core::model::Model;
use sepika_core::section_shape::{RebarSize, SectionShape};
use sepika_design_jp::design_load::MemberLoadSource;
use sepika_design_jp::{
    run_member_design_checks_from_saved_response, CheckKind, CheckOutcome, DesignCheck, DesignCtx,
    LoadTerm, MemberDesignCheckOptions, MemberForcesAt, MemberKind, QdMethod, RcDesign, SeismicQd,
};
use sepika_element::frame::beam::MemberForces;

#[path = "fixtures/rc_column_axial_boundary_model.rs"]
mod input;
#[path = "fixtures/rc_column_strength.rs"]
mod rc_column_strength;

fn check_column(
    model: &Model,
    at: Vec<(f64, [f64; 6])>,
    options: MemberDesignCheckOptions<'_>,
) -> Vec<(ElemId, f64, CheckOutcome)> {
    let mut model = model.clone();
    for direction in [sepika_core::dof::Dof::Ux, sepika_core::dof::Dof::Uy] {
        model.nodes[1].restraint.set_fixed(direction);
    }
    let mut rows = run_member_design_checks_from_saved_response(
        &model,
        &[(ElemId(0), MemberForces { at })],
        &[],
        &options,
    )
    .unwrap()
    .member_checks;
    rc_column_strength::strength_rows(&mut rows);
    rows
}

#[test]
fn rejects_nonfinite_numbers_at_both_direct_input_boundaries() {
    let model = input::column_model(false, 0.0);
    for (i, name) in ["N", "Qy", "Qz", "Mx", "My", "Mz"].into_iter().enumerate() {
        for invalid in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let mut values = [0.0; 6];
            values[i] = invalid;
            for reason in [
                MemberForcesAt::from_local(0.5, values).unwrap_err(),
                MemberForcesAt::from_components(0.5, values.map(Some)).unwrap_err(),
                sepika_design_jp::run_member_design_checks(
                    &model,
                    &[(
                        ElemId(0),
                        MemberForces {
                            at: vec![(0.5, values)],
                        },
                    )],
                    &[],
                    &MemberDesignCheckOptions::default(),
                )
                .unwrap_err(),
            ] {
                assert!(
                    reason.contains(&format!("断面力{name}に非有限値は指定できません")),
                    "{reason}"
                );
            }
        }
    }
}

#[test]
fn missing_axial_force_keeps_only_an_independent_shear_exceedance() {
    for circle in [false, true] {
        let model = input::column_model(circle, 0.0);
        for term in [LoadTerm::Long, LoadTerm::Short] {
            let ctx = DesignCtx {
                kind: MemberKind::Column,
                term,
                length: 3000.0,
                rebar_material: Some(model.materials[1].clone()),
                shear_rebar_material: Some(model.materials[1].clone()),
                rc_damage_control: false,
                ..Default::default()
            };
            for (missing, label) in [(0, "軸力N"), (4, "曲げMy"), (5, "曲げMz")] {
                let mut components = [Some(0.0); 6];
                components[missing] = None;
                let forces = MemberForcesAt::from_components(0.5, components).unwrap();
                let checks: Vec<_> = RcDesign
                    .check_outcomes(&forces, &model.sections[0], &model.materials[0], &ctx)
                    .collect();
                assert!(
                    matches!(checks.as_slice(), [CheckOutcome::Skipped { reason }]
                    if reason.contains(label)),
                    "{circle} {term:?} {checks:?}"
                );
            }
            let forces = MemberForcesAt::from_components(
                0.5,
                [None, Some(1e6), Some(0.0), Some(0.0), Some(0.0), Some(0.0)],
            )
            .unwrap();
            let checks: Vec<_> = RcDesign
                .check_outcomes(&forces, &model.sections[0], &model.materials[0], &ctx)
                .collect();
            let [CheckOutcome::Checked(result), CheckOutcome::Skipped { reason }] =
                checks.as_slice()
            else {
                panic!("{circle} {term:?} {checks:?}");
            };
            assert!(reason.contains("軸力N"));
            let [shear] = result.components.as_slice() else {
                panic!("{result:?}")
            };
            assert_eq!(shear.kind, CheckKind::Shear);
            assert!(shear.ratio.is_finite() && shear.ratio > 1.0, "{shear:?}");
        }
    }
}

#[test]
fn long_term_center_with_axial_point_load_keeps_the_governing_axial_bending_side() {
    use sepika_core::ids::LoadCaseId;
    use sepika_core::model::{MemberLoad, MemberLoadKind, NodalLoad};
    use sepika_solver::statics::analysis::Analysis;

    for circle in [false, true] {
        for (tip_n, point_n, governing_side) in [
            (500_000.0, -400_000.0, "集中荷重の右側"),
            (100_000.0, 400_000.0, "集中荷重の左側"),
        ] {
            let mut model = input::column_model(circle, 0.0);
            for direction in [sepika_core::dof::Dof::Ux, sepika_core::dof::Dof::Uy] {
                model.nodes[1].restraint.set_fixed(direction);
            }
            model.load_cases[0].nodal = vec![NodalLoad::manual(
                model.nodes[1].id,
                [0.0, 0.0, tip_n, 0.0, 0.0, 0.0],
            )];
            model.load_cases[0].member = vec![MemberLoad::manual(
                ElemId(0),
                [0.0, 0.0, 1.0],
                MemberLoadKind::Point {
                    a: 1500.0,
                    p: point_n,
                },
            )];
            let solved = Analysis::prepare(&model)
                .unwrap()
                .confirmed_linear_static(LoadCaseId(0))
                .unwrap();
            let mut report = sepika_design_jp::run_confirmed_static_member_design_checks(
                &solved,
                &MemberDesignCheckOptions::default(),
            )
            .unwrap();
            rc_column_strength::strength_rows(&mut report.member_checks);
            let center: Vec<_> = report
                .member_checks
                .iter()
                .filter(|(_, xi, _)| *xi == 0.5)
                .collect();
            let parts: Vec<_> = center
                .iter()
                .flat_map(|(_, _, outcome)| {
                    let CheckOutcome::Checked(result) = outcome else {
                        panic!("{center:?}")
                    };
                    result.components.iter().map(move |c| (result, c))
                })
                .collect();
            assert_eq!(parts.len(), 2);
            assert!(parts
                .iter()
                .any(|(_, c)| c.kind == CheckKind::Shear && c.ratio == 0.));
            let (result, part) = parts
                .iter()
                .find(|(_, c)| c.kind == CheckKind::AxialBending)
                .unwrap();
            assert!(result.detail.contains(governing_side), "{result:?}");
            // 8-D19の一様引張。左右の引張力は100 kNと500 kN、長期の主筋許容応力度は215 N/mm²。
            assert!(
                (part.ratio - 500_000.0 / 487_669.428).abs() < 1e-7,
                "{result:?}"
            );
        }
    }
}

#[test]
fn qd2_combines_signed_shear_before_taking_the_case_envelope() {
    for circle in [false, true] {
        let model = input::column_model(circle, 0.0);
        for (index, capacity_prefix) in [(1, "QAy="), (2, "QAz=")] {
            let mut gravity_forces = [0.0; 6];
            gravity_forces[index] = 50_000.0;
            let gravity = [(
                ElemId(0),
                MemberForces {
                    at: vec![(0.5, gravity_forces)],
                },
            )];
            let case_demand = |seismic_n| {
                let mut combined = gravity_forces;
                combined[index] += seismic_n;
                let rows = check_column(
                    &model,
                    vec![(0.5, combined)],
                    MemberDesignCheckOptions {
                        term: LoadTerm::Short,
                        qd_method: QdMethod::Qd2,
                        long_member_forces: Some(&gravity),
                        ..Default::default()
                    },
                );
                let [(_, 0.5, CheckOutcome::Checked(result))] = rows.as_slice() else {
                    panic!("{rows:?}");
                };
                let shear = result
                    .components
                    .iter()
                    .find(|part| part.kind == CheckKind::Shear)
                    .unwrap();
                let capacity_n: f64 = shear
                    .detail
                    .split_once(capacity_prefix)
                    .unwrap()
                    .1
                    .split_whitespace()
                    .next()
                    .unwrap()
                    .parse()
                    .unwrap();
                shear.ratio * capacity_n
            };
            let negative = case_demand(-150_000.0);
            let positive = case_demand(150_000.0);
            assert!((negative - 175_000.0).abs() < 0.2, "{negative}");
            assert!((positive - 275_000.0).abs() < 0.2, "{positive}");
            let asymmetric_envelope = negative.max(case_demand(100_000.0));
            assert!(
                (asymmetric_envelope - 200_000.0).abs() < 0.2,
                "{asymmetric_envelope}"
            );
        }
    }
}

#[test]
fn qd2_requires_one_gravity_response_at_the_same_section() {
    let model = input::column_model(false, 0.0);
    let selected = [0.0, 1_000_000.0, 0.0, 0.0, 0.0, 0.0];
    let gravity = |positions: &[f64]| {
        positions
            .iter()
            .map(|&pos| (pos, [0.0; 6]))
            .collect::<Vec<_>>()
    };
    let reason_is_missing_gravity = |outcome: &CheckOutcome| {
        matches!(outcome, CheckOutcome::Skipped { reason }
            if reason.contains("重力参照内力") && reason.contains("同位置"))
    };
    for at in [gravity(&[]), gravity(&[0.500_000_1]), gravity(&[0.5, 0.5])] {
        for method in [QdMethod::Min, QdMethod::Qd2] {
            let ctx = DesignCtx {
                kind: MemberKind::Column,
                term: LoadTerm::Short,
                length: 3000.0,
                rebar_material: Some(model.materials[1].clone()),
                shear_rebar_material: Some(model.materials[1].clone()),
                rc_damage_control: false,
                seismic_qd: Some(SeismicQd {
                    method,
                    long_at: at
                        .iter()
                        .map(|&(pos, values)| (pos, values.map(Some)))
                        .collect(),
                    n_factor: 1.5,
                    n_mechanism: 1.0,
                    q_simple: None,
                    clear_length: 3000.0,
                }),
                ..Default::default()
            };
            let forces = MemberForcesAt::from_local(0.5, selected).unwrap();
            let outcome = RcDesign.check(&forces, &model.sections[0], &model.materials[0], &ctx);
            assert!(reason_is_missing_gravity(&outcome), "{outcome:?}");
        }
        let records = [(ElemId(0), MemberForces { at })];
        let rows = check_column(
            &model,
            vec![(0.5, selected)],
            MemberDesignCheckOptions {
                term: LoadTerm::Short,
                qd_method: QdMethod::Qd2,
                long_member_forces: Some(&records),
                ..Default::default()
            },
        );
        assert!(
            matches!(rows.as_slice(), [(_, 0.5, outcome)] if reason_is_missing_gravity(outcome)),
            "{rows:?}"
        );
    }

    let duplicate_records = [(); 2].map(|()| {
        (
            ElemId(0),
            MemberForces {
                at: gravity(&[0.5]),
            },
        )
    });
    let duplicate = check_column(
        &model,
        vec![(0.5, selected)],
        MemberDesignCheckOptions {
            term: LoadTerm::Short,
            qd_method: QdMethod::Qd2,
            long_member_forces: Some(&duplicate_records),
            ..Default::default()
        },
    );
    assert!(
        matches!(duplicate.as_slice(), [(_, 0.5, outcome)] if reason_is_missing_gravity(outcome)),
        "{duplicate:?}"
    );

    let failed = check_column(
        &model,
        vec![(0.5, selected)],
        MemberDesignCheckOptions {
            term: LoadTerm::Short,
            qd_method: QdMethod::Qd2,
            rc_column_gravity_error: Some("重力参照解析の失敗"),
            ..Default::default()
        },
    );
    assert!(
        matches!(failed.as_slice(), [(_, 0.5, CheckOutcome::Skipped { reason })]
        if reason.contains("重力参照解析の失敗")),
        "{failed:?}"
    );

    let reference = [(
        ElemId(0),
        MemberForces {
            at: gravity(&[0.5]),
        },
    )];
    let duplicated_selected = [(); 2].map(|()| {
        (
            ElemId(0),
            MemberForces {
                at: vec![(0.5, selected)],
            },
        )
    });
    let rows = run_member_design_checks_from_saved_response(
        &model,
        &duplicated_selected,
        &[],
        &MemberDesignCheckOptions {
            term: LoadTerm::Short,
            qd_method: QdMethod::Qd2,
            long_member_forces: Some(&reference),
            ..Default::default()
        },
    )
    .unwrap()
    .member_checks;
    let center: Vec<_> = rows.iter().filter(|(_, pos, row)| *pos == 0.5 && !matches!(row, CheckOutcome::Skipped {reason} if reason.contains("細長さは別途照査"))).collect();
    assert!(
        matches!(center.as_slice(), [(_, _, CheckOutcome::Skipped { reason })]
        if reason.contains("重複") && reason.contains("一意")),
        "{center:?}"
    );
}

#[test]
fn confirmed_seismic_column_qd2_holds_without_gravity_reference() {
    use sepika_core::ids::{LoadCaseId, NodeId};
    use sepika_core::model::{LoadCase, LoadCaseKind, LoadCombination, NodalLoad};
    use sepika_solver::statics::analysis::Analysis;

    let mut model = input::column_model(false, 0.0);
    model.load_cases.push(LoadCase {
        id: LoadCaseId(1),
        kind: LoadCaseKind::Seismic,
        name: "X方向地震".into(),
        origin: Default::default(),
        nodal: vec![NodalLoad::manual(
            NodeId(1),
            [20_000.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        )],
        member: Vec::new(),
    });
    let analysis = Analysis::prepare(&model).unwrap();
    let solved = analysis
        .confirmed_linear_combination(&LoadCombination {
            id: sepika_core::ids::LoadCombinationId(0),
            display_only: false,
            name: "固定荷重とX方向地震".into(),
            terms: vec![(LoadCaseId(0), 1.0), (LoadCaseId(1), 1.0)],
        })
        .unwrap();
    let gravity = analysis.confirmed_linear_static(LoadCaseId(0)).unwrap();
    let options = MemberDesignCheckOptions {
        term: LoadTerm::Short,
        qd_method: QdMethod::Qd2,
        ..Default::default()
    };
    let with_gravity = MemberDesignCheckOptions {
        long_member_forces: Some(&gravity.result().member_forces),
        ..options.clone()
    };
    let check = |opts, expected| {
        let rows = sepika_design_jp::run_confirmed_static_member_design_checks(&solved, &opts)
            .unwrap()
            .member_checks;
        assert!(
            rows.iter().any(|(_, pos, outcome)| *pos == 0.5
                && matches!(outcome,
            CheckOutcome::Skipped { reason } if reason.contains(expected))),
            "{rows:?}"
        );
        assert!(!rows.iter().any(|(_, _, outcome)| matches!(outcome,
            CheckOutcome::Checked(result) if result.components.iter().any(|part| part.kind == CheckKind::Shear))), "{rows:?}");
    };
    check(options.clone(), "同位置の重力参照内力");
    check(with_gravity.clone(), "重力参照の荷重項が未確認");

    for load in [
        MemberLoadSource::Selected(solved.effective_terms()),
        MemberLoadSource::RecordedSteelBeam(solved.effective_terms()),
    ] {
        for (input, expected) in [
            (&options, "同位置の重力参照内力"),
            (&with_gravity, "地震組合せの解析に用いた荷重項が未確認"),
        ] {
            let rows = check_column(
                &model,
                solved.result().member_forces[0].1.at.clone(),
                MemberDesignCheckOptions {
                    load,
                    gravity_load_terms: Some(&[(LoadCaseId(0), 1.0)]),
                    ..input.clone()
                },
            );
            assert!(
                rows.iter().any(|(_, pos, outcome)| *pos == 0.5
                    && matches!(outcome,
                CheckOutcome::Skipped { reason } if reason.contains(expected))),
                "{rows:?}"
            );
            assert!(!rows.iter().any(|(_, _, outcome)| matches!(outcome,
                CheckOutcome::Checked(result) if result.components.iter().any(|part| part.kind == CheckKind::Shear))), "{rows:?}");
        }
    }
}

#[test]
fn qd2_holds_when_rounding_changes_the_gravity_cut_side() {
    use sepika_core::ids::LoadCaseId;
    use sepika_core::model::{LoadCaseKind, MemberLoad, MemberLoadKind};

    let mut model = input::column_model(false, 0.0);
    let length_mm = 8231.0;
    let cut_mm = 2799.7;
    let pos = cut_mm / length_mm;
    assert!(pos * length_mm > cut_mm);
    model.nodes[1].coord[2] = length_mm;
    model.elements[0].rigid_zone.face_i = Some(cut_mm);
    model.load_cases[0].member.push(MemberLoad::manual(
        ElemId(0),
        [1.0, 0.0, 0.0],
        MemberLoadKind::Point {
            a: cut_mm,
            p: -50_000.0,
        },
    ));
    let mut opposite = model.load_cases[0].clone();
    opposite.id = LoadCaseId(1);
    opposite.kind = LoadCaseKind::Seismic;
    opposite.name = "X方向地震".into();
    opposite.member[0].kind = MemberLoadKind::Point {
        a: cut_mm,
        p: 50_000.0,
    };
    model.load_cases.push(opposite);
    let force = [0.0, 50_000.0, 0.0, 0.0, 0.0, 0.0];
    let gravity = [(
        ElemId(0),
        MemberForces {
            at: vec![(pos, force)],
        },
    )];
    let checks = check_column(
        &model,
        vec![(pos, force)],
        MemberDesignCheckOptions {
            term: LoadTerm::Short,
            qd_method: QdMethod::Qd2,
            long_member_forces: Some(&gravity),
            gravity_load_terms: Some(&[(LoadCaseId(0), 1.0)]),
            load: MemberLoadSource::Response(&[(LoadCaseId(0), 1.0), (LoadCaseId(1), 1.0)]),
            ..Default::default()
        },
    );
    let at_cut: Vec<_> = checks.iter().filter(|(_, xi, _)| *xi == pos).collect();
    assert!(
        matches!(at_cut.as_slice(), [(_, _, CheckOutcome::Skipped { reason })]
        if reason.contains("重力参照の切断側を確定できません")),
        "{at_cut:?}"
    );
}

#[test]
fn qd2_checks_both_gravity_sides_even_when_the_combined_jump_cancels() {
    use sepika_core::ids::LoadCaseId;
    use sepika_core::model::{MemberLoad, MemberLoadKind};

    let mut model = input::column_model(false, 0.0);
    model.load_cases[0].member.push(MemberLoad::manual(
        ElemId(0),
        [1.0, 0.0, 0.0],
        MemberLoadKind::Point {
            a: 1500.0,
            p: -50_000.0,
        },
    ));
    let mut opposite = model.load_cases[0].clone();
    opposite.id = LoadCaseId(1);
    opposite.member[0].kind = MemberLoadKind::Point {
        a: 1500.0,
        p: 50_000.0,
    };
    model.load_cases.push(opposite);
    let gravity = [(
        ElemId(0),
        MemberForces {
            at: vec![(0.5, [0.0, 50_000.0, 0.0, 0.0, 0.0, 0.0])],
        },
    )];
    let check = |terms: Option<&[(LoadCaseId, f64)]>| {
        check_column(
            &model,
            vec![(0.5, [0.0, 50_000.0, 0.0, 0.0, 0.0, 0.0])],
            MemberDesignCheckOptions {
                term: LoadTerm::Short,
                qd_method: QdMethod::Qd2,
                long_member_forces: Some(&gravity),
                gravity_load_terms: Some(&[(LoadCaseId(0), 1.0)]),
                load: terms.map_or(MemberLoadSource::Unknown, MemberLoadSource::Response),
                ..Default::default()
            },
        )
    };
    let checks = check(Some(&[(LoadCaseId(0), 1.0), (LoadCaseId(1), 1.0)]));
    let center: Vec<_> = checks.iter().filter(|(_, xi, _)| *xi == 0.5).collect();
    let [(_, _, CheckOutcome::Checked(left)), (_, _, CheckOutcome::Checked(right))] =
        center.as_slice()
    else {
        panic!("{checks:?}");
    };
    assert!(
        matches!(left.components.as_slice(),[part] if part.kind==CheckKind::AxialBending && part.ratio==0.)
    );
    assert!(right.detail.contains("集中荷重の右側"), "{right:?}");
    let [shear] = right.components.as_slice() else {
        panic!("{right:?}")
    };
    assert_eq!(shear.kind, CheckKind::Shear);
    let qa_n = shear
        .detail
        .split("QAy=")
        .nth(1)
        .unwrap()
        .split(" N")
        .next()
        .unwrap()
        .parse::<f64>()
        .unwrap();
    // 左側のQD2は重力50 kNだけ、右側は水平50 kNを1.5倍した75 kN。
    assert!((shear.ratio * qa_n - 75_000.0).abs() < 1.0, "{shear:?}");

    let unconfirmed = check(None);
    let center: Vec<_> = unconfirmed.iter().filter(|(_, xi, _)| *xi == 0.5).collect();
    assert!(
        matches!(center.as_slice(), [(_, _, CheckOutcome::Skipped { reason })]
        if reason.contains("集中荷重の右側のQD2に必要な地震組合せの断面力")),
        "{center:?}"
    );
}

#[test]
fn ordinary_short_term_distinguishes_finite_zero_from_nonfinite_demands() {
    for circle in [false, true] {
        let model = input::column_model(circle, 0.0);
        for (component, label) in [(0, "軸力N"), (4, "曲げMy"), (5, "曲げMz")] {
            for value in [0.0, f64::NAN, f64::NEG_INFINITY, f64::INFINITY] {
                let mut demand = [0.0; 6];
                demand[component] = value;
                let checks = check_column(
                    &model,
                    vec![(0.0, demand), (0.5, demand), (1.0, demand)],
                    MemberDesignCheckOptions {
                        term: LoadTerm::Short,
                        ..Default::default()
                    },
                );
                assert_eq!(checks.len(), 3, "{checks:?}");
                for ((_, pos, outcome), expected_pos) in checks.iter().zip([0.0, 0.5, 1.0]) {
                    assert_eq!(*pos, expected_pos);
                    if value.is_finite() {
                        let CheckOutcome::Checked(result) = outcome else {
                            panic!("{outcome:?}");
                        };
                        assert_eq!(result.ratio(), 0.0);
                        assert!(result
                            .components
                            .iter()
                            .any(|c| c.kind == CheckKind::AxialBending && c.ratio == 0.0));
                    } else {
                        assert!(
                            matches!(outcome, CheckOutcome::Skipped { reason }
                            if reason.contains(label) && reason.contains("欠落")),
                            "{outcome:?}"
                        );
                    }
                }
            }
        }
    }
}

#[test]
fn ordinary_short_term_keeps_independent_bending_axial_and_safety_shear_failures() {
    for circle in [false, true] {
        let model = input::column_model(circle, 0.0);
        for (demand, expected, label) in [
            (
                [0.0, 0.0, 0.0, 0.0, f64::NAN, 1.0e9],
                vec![CheckKind::AxialBending],
                "曲げMy",
            ),
            (
                [0.0, 0.0, 0.0, 0.0, 1.0e9, f64::NAN],
                vec![CheckKind::AxialBending],
                "曲げMz",
            ),
            (
                [1.0e6, 1.0e6, 0.0, 0.0, 0.0, f64::NAN],
                vec![CheckKind::Axial, CheckKind::Shear],
                "曲げMz",
            ),
            (
                [f64::NAN, 1.0e6, 0.0, 0.0, 0.0, 0.0],
                vec![CheckKind::Shear],
                "軸力N",
            ),
        ] {
            let checks = check_column(
                &model,
                vec![(0.5, demand)],
                MemberDesignCheckOptions {
                    term: LoadTerm::Short,
                    rc_damage_control: false,
                    ..Default::default()
                },
            );
            let [(_, 0.5, CheckOutcome::Checked(result)), (_, 0.5, CheckOutcome::Skipped { reason })] =
                checks.as_slice()
            else {
                panic!("{checks:?}");
            };
            assert!(
                reason.contains(label) && reason.contains("欠落"),
                "{reason}"
            );
            assert_eq!(
                result.components.iter().map(|c| c.kind).collect::<Vec<_>>(),
                expected
            );
            assert!(
                result
                    .components
                    .iter()
                    .all(|c| c.ratio.is_finite() && c.ratio > 1.0),
                "{result:?}"
            );
        }
    }
}

#[test]
fn damage_control_uses_all_member_span_samples_and_keeps_the_other_direction_failure() {
    for circle in [false, true] {
        let model = input::column_model(circle, 0.0);
        for (moment, dependent_shear, other_shear, axis) in [(5, 1, 2, "Qy"), (4, 2, 1, "Qz")] {
            for position in [0.0, 0.25, 1.0] {
                let mut incomplete_station = [0.0; 6];
                incomplete_station[moment] = f64::NAN;
                for (shear, expected_ng) in [(dependent_shear, false), (other_shear, true)] {
                    let mut center = [0.0; 6];
                    center[moment] = 1.0e6;
                    center[shear] = 1.0e6;
                    let mut at = vec![(0.5, center), (position, incomplete_station)];
                    at.sort_by(|a, b| f64::total_cmp(&a.0, &b.0));
                    let checks = check_column(
                        &model,
                        at,
                        MemberDesignCheckOptions {
                            term: LoadTerm::Short,
                            rc_damage_control: true,
                            ..Default::default()
                        },
                    );
                    let center: Vec<_> = checks.iter().filter(|(_, pos, _)| *pos == 0.5).collect();
                    assert_eq!(center.len(), if expected_ng { 2 } else { 1 }, "{center:?}");
                    assert!(
                        matches!(&center.last().unwrap().2, CheckOutcome::Skipped { reason }
                        if reason.contains(axis) && reason.contains("損傷制御用せん断スパン")),
                        "{center:?}"
                    );
                    if expected_ng {
                        assert!(
                            matches!(&center[0].2, CheckOutcome::Checked(result)
                            if matches!(result.components.as_slice(), [c] if c.kind == CheckKind::Shear && c.ratio.is_finite() && c.ratio > 1.0)),
                            "{center:?}"
                        );
                    }
                }
            }
        }
    }
}

#[test]
fn ordinary_qd2_does_not_require_axial_force_but_qd1_and_min_require_end_axial_force() {
    for circle in [false, true] {
        let mut model = input::column_model(circle, 0.0);
        model.nodes[1].coord[2] = 500.0;
        model.elements[0].rigid_zone.face_i = Some(0.0);
        model.elements[0].rigid_zone.face_j = Some(0.0);
        let gravity = [(
            ElemId(0),
            MemberForces {
                at: vec![(0.0, [0.0; 6]), (0.5, [0.0; 6]), (1.0, [0.0; 6])],
            },
        )];
        for (end_n, center_n) in [(f64::NAN, 0.0), (0.0, f64::NAN)] {
            for qd_method in [QdMethod::Qd2, QdMethod::Qd1, QdMethod::Min] {
                let checks = check_column(
                    &model,
                    vec![
                        (0.0, [end_n, 1.0e6, 0.0, 0.0, 0.0, 0.0]),
                        (0.5, [center_n, 1.0e6, 0.0, 0.0, 0.0, 0.0]),
                        (1.0, [0.0; 6]),
                    ],
                    MemberDesignCheckOptions {
                        term: LoadTerm::Short,
                        qd_method,
                        long_member_forces: Some(&gravity),
                        ..Default::default()
                    },
                );
                let center: Vec<_> = checks.iter().filter(|(_, pos, _)| *pos == 0.5).collect();
                if end_n.is_nan() && qd_method != QdMethod::Qd2 {
                    assert!(
                        matches!(center.as_slice(), [(_, _, CheckOutcome::Skipped { reason })]
                        if reason.contains("柱端の応答軸力") && reason.contains("非有限")),
                        "{center:?}"
                    );
                } else {
                    assert!(
                        matches!(&center[0].2, CheckOutcome::Checked(result)
                        if result.components.iter().any(|c| c.kind == CheckKind::Shear && c.ratio > 1.0)),
                        "{circle} {qd_method:?} {center:?}"
                    );
                    assert_eq!(
                        center.len(),
                        if center_n.is_nan() { 2 } else { 1 },
                        "{center:?}"
                    );
                    if center_n.is_nan() {
                        assert!(
                            matches!(&center[1].2, CheckOutcome::Skipped { reason } if reason.contains("軸力Nが欠落")),
                            "{center:?}"
                        );
                    }
                }
            }
        }
    }
}

#[test]
fn short_term_keeps_bending_failure_at_the_numeric_limit_during_a_partial_check() {
    for circle in [false, true] {
        let mut model = input::column_model(circle, 0.0);
        model.elements[0].rigid_zone.face_i = Some(0.0);
        model.elements[0].rigid_zone.face_j = Some(0.0);
        let gravity = [(
            ElemId(0),
            MemberForces {
                at: vec![(0.0, [0.0; 6]), (0.5, [0.0; 6]), (1.0, [0.0; 6])],
            },
        )];
        for (local_my, damage_control, end_n, missing_reason) in [
            (f64::NAN, false, 0.0, "曲げMyが欠落"),
            (0.0, true, 0.0, "損傷制御用せん断スパン"),
            (0.0, false, f64::NAN, "柱端の応答軸力"),
        ] {
            let checks = check_column(
                &model,
                vec![
                    (0.0, [end_n, 0.0, 0.0, 0.0, 0.0, 0.0]),
                    (0.25, [0.0, 0.0, 0.0, 0.0, f64::NAN, 0.0]),
                    (0.5, [0.0, 0.0, 0.0, 0.0, local_my, f64::MAX]),
                    (1.0, [0.0; 6]),
                ],
                MemberDesignCheckOptions {
                    term: LoadTerm::Short,
                    rc_damage_control: damage_control,
                    qd_method: QdMethod::Min,
                    long_member_forces: end_n.is_nan().then_some(&gravity),
                    ..Default::default()
                },
            );
            let center: Vec<_> = checks.iter().filter(|(_, pos, _)| *pos == 0.5).collect();
            let [(_, 0.5, CheckOutcome::Checked(result)), (_, 0.5, CheckOutcome::Skipped { reason })] =
                center.as_slice()
            else {
                panic!("{center:?}");
            };
            assert!(reason.contains(missing_reason), "{reason}");
            let [component] = result.components.as_slice() else {
                panic!("{result:?}");
            };
            assert_eq!(component.kind, CheckKind::AxialBending);
            assert!(
                component.ratio.is_finite() && component.ratio > 1.0,
                "{component:?}"
            );
            assert!(component.ratio < f64::MAX, "{component:?}");
            assert_eq!(component.detail.contains("検定比の下限"), local_my.is_nan());
        }
    }
}

#[test]
fn short_term_keeps_axial_failure_at_the_numeric_limit_when_only_damage_control_span_is_missing() {
    for circle in [false, true] {
        let mut model = input::column_model(circle, 0.0);
        let main_dia = RebarSize::DiameterMm(0.01);
        match model.sections[0].shape.as_mut().unwrap() {
            SectionShape::RcColumnRect { rebar, .. } => rebar.main_dia = main_dia,
            SectionShape::RcColumnCircle { rebar, .. } => rebar.main_dia = main_dia,
            shape => panic!("{shape:?}"),
        }
        let checks = check_column(
            &model,
            vec![
                (0.25, [0.0, 0.0, 0.0, 0.0, f64::NAN, 0.0]),
                (0.5, [f64::MAX, 0.0, 0.0, 0.0, 0.0, 0.0]),
            ],
            MemberDesignCheckOptions {
                term: LoadTerm::Short,
                rc_damage_control: true,
                ..Default::default()
            },
        );
        let [(_, 0.5, CheckOutcome::Checked(result)), (_, 0.5, CheckOutcome::Skipped { reason })] =
            checks.as_slice()
        else {
            panic!("{checks:?}");
        };
        assert!(reason.contains("損傷制御用せん断スパン"), "{reason}");
        let [component] = result.components.as_slice() else {
            panic!("{result:?}");
        };
        assert_eq!(component.kind, CheckKind::AxialBending);
        assert_eq!(component.ratio, f64::MAX);
        assert!(component.detail.contains("検定比の下限"), "{component:?}");
    }
}

fn column_base(model: &Model, term: LoadTerm, forces: [f64; 6]) -> Vec<CheckOutcome> {
    model.validate().unwrap();
    check_column(
        model,
        vec![(0.0, forces), (0.5, forces), (1.0, forces)],
        MemberDesignCheckOptions {
            term,
            rc_damage_control: false,
            ..Default::default()
        },
    )
    .into_iter()
    .filter_map(|(_, xi, outcome)| (xi == 0.0).then_some(outcome))
    .collect()
}

#[test]
fn 純引張は有限な比と表現範囲を超えた比の下限を区別して許容値超過を残す() {
    for circle in [false, true] {
        let mut model = input::column_model(circle, 0.0);
        let dia = RebarSize::DiameterMm(0.01);
        match model.sections[0].shape.as_mut().unwrap() {
            SectionShape::RcColumnRect { rebar, .. } => rebar.main_dia = dia,
            SectionShape::RcColumnCircle { rebar, .. } => rebar.main_dia = dia,
            shape => panic!("{shape:?}"),
        }
        for (n, expected) in [(1.0, 7.402555492646293), (f64::MAX, f64::MAX)] {
            let rows = column_base(&model, LoadTerm::Long, [n, 0., 0., 0., 0., 0.]);
            let [CheckOutcome::Checked(result)] = rows.as_slice() else {
                panic!("{rows:?}")
            };
            let axial = result
                .components
                .iter()
                .find(|c| c.kind == CheckKind::AxialBending)
                .unwrap();
            assert!((axial.ratio - expected).abs() < 1e-12);
            assert_eq!(axial.detail.contains("検定比の下限"), n == f64::MAX);
            assert_eq!(
                sepika_design_jp::evaluate_check(result).known_ng,
                Some(axial.ratio)
            );
            let sepika_design_jp::SectionComparison::RcAxial {
                compression_n,
                allowable_n,
                ..
            } = axial.section.as_ref().unwrap().comparison
            else {
                panic!("{axial:?}")
            };
            assert_eq!(compression_n, -n);
            assert!((allowable_n - 0.13508848).abs() < 1e-8);
            if n == f64::MAX {
                assert!(axial.detail.contains(&format!("NT={allowable_n:e} N")));
                assert!(axial.detail.contains(&format!("N={compression_n:e} N")));
            }
        }
    }
}

#[test]
fn 通常短期せん断は比だけが表現範囲を超えたときに下限で許容値超過を残す() {
    for (circle, qa_n) in [(false, 207_146.6), (true, 240_590.0)] {
        let mut model = input::column_model(circle, 0.0);
        match model.sections[0].shape.as_mut().unwrap() {
            SectionShape::RcColumnRect { rebar, .. } => rebar.hoop.pitch = 250.0,
            SectionShape::RcColumnCircle { rebar, .. } => rebar.hoop.pitch = 250.0,
            shape => panic!("{shape:?}"),
        }
        for fc in [24.0, 1e-5, f64::from_bits(1), f64::MAX] {
            model.materials[0].fc = Some(fc);
            let rows = column_base(&model, LoadTerm::Short, [0., f64::MAX, 0., 0., 0., 0.]);
            if fc == f64::from_bits(1) || fc == f64::MAX {
                assert!(
                    matches!(rows.as_slice(), [CheckOutcome::Skipped { reason }]
                    if reason.contains("Qy方向") && reason.contains("Qz方向")
                        && reason.contains("正で有限な許容せん断力")),
                    "{rows:?}"
                );
                continue;
            }
            let [CheckOutcome::Checked(result)] = rows.as_slice() else {
                panic!("{rows:?}")
            };
            let shear = result
                .components
                .iter()
                .find(|c| c.kind == CheckKind::Shear)
                .unwrap();
            let sepika_design_jp::SectionComparison::RcShear {
                demand_n,
                allowable_n,
                ..
            } = shear.section.as_ref().unwrap().comparison
            else {
                panic!("{shear:?}")
            };
            assert_eq!(demand_n[0], Some(f64::MAX));
            assert_eq!(
                sepika_design_jp::evaluate_check(result).known_ng,
                Some(shear.ratio)
            );
            assert_eq!(shear.detail.contains("検定比の下限"), fc == 1e-5);
            let qa = allowable_n[0].unwrap();
            if fc == 24.0 {
                assert!((qa - qa_n).abs() < 0.05);
                assert!(shear.ratio > 1.0 && shear.ratio < f64::MAX);
            } else {
                assert!(qa > 0.0 && qa < 1.0);
                assert!(shear.detail.contains(&format!("QAy={qa:e} N")));
                assert_eq!(shear.ratio, f64::MAX);
            }
        }
    }
}

#[test]
fn 一方向の許容せん断力がゼロでも他方向の超過を保持する() {
    let mut model = input::column_model(false, 0.0);
    model.materials[0].fc = Some(f64::from_bits(1));
    let Some(SectionShape::RcColumnRect { rebar, .. }) = &mut model.sections[0].shape else {
        unreachable!()
    };
    rebar.hoop.legs_y = 0;
    let rows = column_base(&model, LoadTerm::Short, [0., 1e6, 1., 0., 0., 0.]);
    let [CheckOutcome::Checked(result), CheckOutcome::Skipped { reason }] = rows.as_slice() else {
        panic!("{rows:?}")
    };
    assert!(reason.contains("Qz方向"), "{reason}");
    let [shear] = result.components.as_slice() else {
        panic!("{result:?}")
    };
    assert_eq!(shear.kind, CheckKind::Shear);
    assert!(shear.ratio.is_finite() && shear.ratio > 1.0);
    assert!(shear.detail.contains("QAz=未算定"));
    assert!(matches!(
        shear.section.as_ref().unwrap().comparison,
        sepika_design_jp::SectionComparison::RcShear {
            allowable_n: [Some(_), None],
            ..
        }
    ));
}

#[test]
fn short_term_keeps_proven_shear_failure_when_the_ratio_overflows() {
    for circle in [false, true] {
        let mut model = input::column_model(circle, 0.0);
        model.materials[0].fc = Some(1.0e-6);
        let hoop_dia = RebarSize::DiameterMm(1.0);
        match model.sections[0].shape.as_mut().unwrap() {
            SectionShape::RcColumnRect { rebar, .. } => rebar.hoop.dia = hoop_dia,
            SectionShape::RcColumnCircle { rebar, .. } => rebar.hoop.dia = hoop_dia,
            shape => panic!("{shape:?}"),
        }
        for (qy, lower_bound) in [(1.0, false), (f64::MAX, true)] {
            let checks = check_column(
                &model,
                vec![(0.5, [f64::NAN, qy, 0.0, 0.0, 0.0, 0.0])],
                MemberDesignCheckOptions {
                    term: LoadTerm::Short,
                    rc_damage_control: false,
                    ..Default::default()
                },
            );
            let [(_, 0.5, CheckOutcome::Checked(result)), (_, 0.5, CheckOutcome::Skipped { reason })] =
                checks.as_slice()
            else {
                panic!("{checks:?}");
            };
            assert!(reason.contains("軸力Nが欠落"), "{reason}");
            let [component] = result.components.as_slice() else {
                panic!("{result:?}");
            };
            assert_eq!(component.kind, CheckKind::Shear);
            assert!(
                component.ratio.is_finite() && component.ratio > 1.0,
                "{component:?}"
            );
            assert_eq!(component.detail.contains("検定比の下限"), lower_bound);
            if lower_bound {
                assert_eq!(component.ratio, f64::MAX);
            }
        }
    }
}

#[test]
fn direct_rc_entry_reports_missing_axial_force_for_each_qd_method() {
    for circle in [false, true] {
        let model = input::column_model(circle, 0.0);
        for method in [QdMethod::Qd2, QdMethod::Qd1, QdMethod::Min] {
            let ctx = DesignCtx {
                kind: MemberKind::Column,
                term: LoadTerm::Short,
                length: 3000.0,
                rebar_material: Some(model.materials[1].clone()),
                shear_rebar_material: Some(model.materials[1].clone()),
                rc_damage_control: false,
                seismic_qd: Some(SeismicQd {
                    method,
                    long_at: vec![(0.5, [Some(0.0); 6])],
                    n_factor: 1.5,
                    n_mechanism: 1.0,
                    q_simple: None,
                    clear_length: 3000.0,
                }),
                ..Default::default()
            };
            let forces = MemberForcesAt::from_components(
                0.5,
                [
                    None,
                    Some(1.0e6),
                    Some(0.0),
                    Some(0.0),
                    Some(0.0),
                    Some(0.0),
                ],
            )
            .unwrap();
            let section = &model.sections[0];
            let material = &model.materials[0];
            assert!(matches!(RcDesign.check(&forces, section, material, &ctx),
                CheckOutcome::Skipped { reason } if reason.contains("軸力Nが欠落")));
        }
    }
}

#[test]
fn damage_control_columns_use_combined_shear_in_each_direction_without_qd_selection() {
    for circle in [false, true] {
        let model = input::column_model(circle, 0.0);
        for (index, gravity_n, combined_n, expected_n, capacity_prefix) in [
            (1, 50_000.0, 200_000.0, 200_000.0, "QAy="),
            (2, 50_000.0, -100_000.0, 100_000.0, "QAz="),
        ] {
            let mut forces = [-100_000.0, 0.0, 0.0, 0.0, 15e6, 20e6];
            forces[index] = combined_n;
            let mut gravity_forces = [-90_000.0, 0.0, 0.0, 0.0, 0.0, 0.0];
            gravity_forces[index] = gravity_n;
            let gravity = [(
                ElemId(0),
                MemberForces {
                    at: vec![(0.5, gravity_forces)],
                },
            )];
            for method in [QdMethod::Qd1, QdMethod::Qd2, QdMethod::Min] {
                for long_member_forces in [Some(gravity.as_slice()), Some(&[][..]), None] {
                    let rows = check_column(
                        &model,
                        [0.0, 0.5, 1.0].map(|pos| (pos, forces)).to_vec(),
                        MemberDesignCheckOptions {
                            term: LoadTerm::Short,
                            rc_damage_control: true,
                            qd_method: method,
                            long_member_forces,
                            ..Default::default()
                        },
                    );
                    assert_eq!(rows.len(), 3);
                    for (_, _, outcome) in rows {
                        let CheckOutcome::Checked(result) = outcome else {
                            panic!("{outcome:?}")
                        };
                        let shear = result
                            .components
                            .iter()
                            .find(|c| c.kind == CheckKind::Shear)
                            .unwrap();
                        let displayed_qa: f64 = shear
                            .detail
                            .split_once(capacity_prefix)
                            .unwrap()
                            .1
                            .split_whitespace()
                            .next()
                            .unwrap()
                            .parse()
                            .unwrap();
                        let demand_n = displayed_qa * shear.ratio;
                        assert!(
                            (demand_n - expected_n).abs() < 0.2,
                            "{demand_n} != {expected_n}"
                        );
                    }
                }
            }
        }
    }
}

#[test]
fn 曲げ付着は設計用せん断力の参照欠落でも既知の超過を残し適用外を明示する() {
    for (circle, fc_mpa) in [(false, 24.), (true, 24.), (false, 61.)] {
        let mut m = input::column_model(circle, 0.);
        let concrete = m.sections[0].material.unwrap().index();
        m.materials[concrete].fc = Some(fc_mpa);
        let gravity = [(
            ElemId(0),
            MemberForces {
                at: vec![(0., [0.; 6])],
            },
        )];
        let report = run_member_design_checks_from_saved_response(
            &m,
            &[(
                ElemId(0),
                MemberForces {
                    at: vec![(0.5, [0., 20e6, 0., 0., 0., 0.])],
                },
            )],
            &[],
            &MemberDesignCheckOptions {
                term: LoadTerm::Short,
                qd_method: QdMethod::Qd2,
                long_member_forces: Some(&gravity),
                ..Default::default()
            },
        )
        .unwrap();
        let rows = &report.member_checks;
        assert!(rows.iter().any(|(_,_,row)|matches!(row,CheckOutcome::Skipped{reason} if reason.contains("重力参照"))),"{rows:?}");
        let bond_ng=rows.iter().any(|(_,_,row)|matches!(row,CheckOutcome::Checked(r) if r.components.iter().any(|c|c.kind==CheckKind::FlexuralBond&&c.ratio>1.)));
        assert_eq!(bond_ng, !circle && fc_mpa <= 60., "{rows:?}");
        if !bond_ng {
            let expected = if circle {
                "円形柱は引張側"
            } else {
                "曲げ付着は普通コンクリート"
            };
            assert!(rows.iter().any(|(_,_,row)|matches!(row,CheckOutcome::Skipped{reason} if reason.contains(expected))),"{rows:?}");
        }
    }
}
