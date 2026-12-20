use sepika_core::ids::{ElemId, LoadCaseId};
use sepika_core::model::ElementKind;
use sepika_design_jp::{
    run_member_design_checks_from_saved_response, CheckKind, CheckOutcome, LoadTerm,
    MemberDesignCheckOptions, QdMethod,
};
use sepika_element::frame::beam::MemberForces;

#[path = "fixtures/rc_column_axial_boundary_model.rs"]
mod input;
#[path = "fixtures/rc_column_strength.rs"]
mod rc_column_strength;
#[path = "fixtures/rc_column_axial_boundary_reference.rs"]
mod reference;
use input::column_model;

#[test]
fn common_product_entry_retains_only_known_shear_ng_at_the_unchecked_position() {
    for circle in [false, true] {
        let na_n = reference::axial_limit_n(circle);
        let mut model = column_model(circle, na_n);
        model.nodes[1].restraint = sepika_core::dof::Dof6Mask::PINNED;
        for (term, gravity, qz_n, ng_positions, missing_axes) in [
            (LoadTerm::Long, None, 0.0, &[0.0][..], &[][..]),
            (
                LoadTerm::Short,
                Some(&[][..]),
                0.0,
                &[][..],
                &[0.0, 0.5, 1.0][..],
            ),
            (
                LoadTerm::Short,
                Some(&[(0.0, f64::NAN), (0.5, 0.0), (1.0, 0.0)][..]),
                0.0,
                &[][..],
                &[0.0][..],
            ),
            (
                LoadTerm::Short,
                Some(&[(0.0, f64::NAN), (0.5, 0.0), (1.0, 0.0)][..]),
                1_000_000.0,
                &[0.0][..],
                &[0.0][..],
            ),
            (
                LoadTerm::Short,
                Some(&[(0.0, 0.0), (1.0, 0.0)][..]),
                0.0,
                &[0.0][..],
                &[0.5][..],
            ),
        ] {
            let n_n = na_n * if term == LoadTerm::Long { 1.0 } else { 2.0 };
            let forces = vec![(
                ElemId(0),
                MemberForces {
                    at: vec![
                        (0.0, [-n_n, 1_000_000.0, qz_n, 0.0, f64::NAN, 2_000_000.0]),
                        (0.5, [-n_n, 0.0, 0.0, 0.0, f64::NAN, 2_000_000.0]),
                        (1.0, [-n_n, 10_000.0, 0.0, 0.0, f64::NAN, 2_000_000.0]),
                    ],
                },
            )];
            let long = gravity.map(|input| {
                if input.is_empty() {
                    return vec![];
                }
                vec![(
                    ElemId(0),
                    MemberForces {
                        at: input
                            .iter()
                            .map(|&(pos, qy)| (pos, [-na_n, qy, 0.0, 0.0, 0.0, 0.0]))
                            .collect(),
                    },
                )]
            });
            let mut report = run_member_design_checks_from_saved_response(
                &model,
                &forces,
                &[],
                &MemberDesignCheckOptions {
                    term,
                    qd_method: QdMethod::Qd2,
                    long_member_forces: long.as_deref(),

                    ..Default::default()
                },
            )
            .unwrap();
            rc_column_strength::strength_rows(&mut report.member_checks);
            let mut ng = Vec::new();
            let mut skipped = Vec::new();
            for (id, pos, outcome) in report.member_checks {
                assert_eq!(id, ElemId(0));
                match outcome {
                    CheckOutcome::Checked(result) => {
                        assert_eq!(result.components.len(), 1, "{result:?}");
                        assert_eq!(result.components[0].kind, CheckKind::Shear);
                        assert!(result.ratio().is_finite() && result.ratio() > 1.0);
                        ng.push(pos);
                    }
                    CheckOutcome::Skipped { reason } => {
                        assert!(reason.contains("曲げMyが欠落"), "{reason}");
                        assert_eq!(
                            reason.contains("重力参照内力"),
                            missing_axes.contains(&pos),
                            "{reason}"
                        );
                        skipped.push(pos);
                    }
                }
            }
            assert_eq!(ng, ng_positions, "{circle} {term:?} {gravity:?}");
            assert_eq!(skipped, [0.0, 0.5, 1.0]);
        }
    }
}

#[test]
fn common_product_entry_uses_required_force_components_for_qd1_and_minimum() {
    let element_kind = ElementKind::Beam;
    for circle in [false, true] {
        let na_n = reference::axial_limit_n(circle);
        let mut model = column_model(circle, na_n);
        model.elements[0].kind = element_kind;
        model.nodes[1].coord[2] = 500.0;
        model.nodes[1].restraint = sepika_core::dof::Dof6Mask::PINNED;
        model.elements[0].rigid_zone.face_i = Some(0.0);
        model.elements[0].rigid_zone.face_j = Some(0.0);
        for (qd_method, gravity_at_middle, gravity_end_n, response_end_n, missing_reason) in [
            (
                QdMethod::Qd1,
                false,
                Some(-100_000.0),
                Some(-100_000.0),
                None,
            ),
            (
                QdMethod::Min,
                true,
                Some(-100_000.0),
                Some(-100_000.0),
                None,
            ),
            (
                QdMethod::Min,
                false,
                Some(-100_000.0),
                Some(-100_000.0),
                Some("同位置の重力参照内力"),
            ),
            (
                QdMethod::Qd1,
                false,
                None,
                Some(-2.0 * na_n),
                Some("柱端の重力参照軸力"),
            ),
            (
                QdMethod::Qd1,
                false,
                Some(f64::NAN),
                Some(-2.0 * na_n),
                Some("柱端の重力参照軸力"),
            ),
            (
                QdMethod::Qd1,
                false,
                Some(-na_n),
                None,
                Some("柱端の応答軸力"),
            ),
            (
                QdMethod::Min,
                true,
                Some(-na_n),
                Some(f64::INFINITY),
                Some("柱端の応答軸力"),
            ),
            (
                QdMethod::Qd1,
                false,
                Some(-f64::MAX),
                Some(f64::MAX),
                Some("柱端の設計軸力が非有限"),
            ),
            (QdMethod::Qd2, true, None, None, None),
        ] {
            let response = [(
                ElemId(0),
                MemberForces {
                    at: [
                        (0.0, Some(-100_000.0)),
                        (0.5, Some(-2.0 * na_n)),
                        (1.0, response_end_n),
                    ]
                    .into_iter()
                    .filter_map(|(pos, n)| {
                        n.map(|n| (pos, [n, 1_000_000.0, 0.0, 0.0, f64::NAN, 2_000_000.0]))
                    })
                    .collect(),
                },
            )];
            let gravity = [(
                ElemId(0),
                MemberForces {
                    at: [
                        (0.0, Some(-100_000.0)),
                        (0.5, gravity_at_middle.then_some(-na_n)),
                        (1.0, gravity_end_n),
                    ]
                    .into_iter()
                    .filter_map(|(pos, n)| n.map(|n| (pos, [n, 0.0, 0.0, 0.0, 0.0, 0.0])))
                    .collect(),
                },
            )];
            let mut report = run_member_design_checks_from_saved_response(
                &model,
                &response,
                &[],
                &MemberDesignCheckOptions {
                    term: LoadTerm::Short,
                    qd_method,
                    long_member_forces: Some(&gravity),
                    ..Default::default()
                },
            )
            .unwrap();
            rc_column_strength::strength_rows(&mut report.member_checks);
            let middle: Vec<_> = report
                .member_checks
                .iter()
                .filter_map(|(_, pos, outcome)| (*pos == 0.5).then_some(outcome))
                .collect();
            assert_eq!(
                middle.len(),
                if missing_reason.is_none() { 2 } else { 1 },
                "{circle} {element_kind:?} {qd_method:?} {middle:?}"
            );
            let Some(CheckOutcome::Skipped { reason }) = middle.last() else {
                panic!("{middle:?}")
            };
            assert!(reason.contains("曲げMyが欠落"), "{reason}");
            if let Some(missing_reason) = missing_reason {
                assert!(reason.contains(missing_reason), "{reason}");
            } else {
                let CheckOutcome::Checked(result) = middle[0] else {
                    panic!("{middle:?}")
                };
                assert_eq!(result.components.len(), 1);
                assert_eq!(result.components[0].kind, CheckKind::Shear);
                assert!(result.ratio().is_finite() && result.ratio() > 1.0);
            }
        }
    }
}

#[test]
fn common_product_entry_rejects_nonzero_bending_at_zero_capacity() {
    for circle in [false, true] {
        let na_n = reference::axial_limit_n(circle);
        let model = column_model(circle, na_n);
        let mut supported_model = model.clone();
        supported_model.nodes[1].restraint = sepika_core::dof::Dof6Mask::PINNED;
        for term in [LoadTerm::Long, LoadTerm::Short] {
            let limit_n = na_n * if term == LoadTerm::Long { 1.0 } else { 2.0 };
            for (factor, moments, expected_ok) in [
                (0.99, [0.0, 0.0], true),
                (0.99, [1.0, 0.0], true),
                (0.99, [0.0, 1.0], true),
                (0.99, [1.0, 1.0], true),
                (1.0, [0.0, 0.0], true),
                (1.0, [1_000_000.0, 0.0], false),
                (1.0, [0.0, 2_000_000.0], false),
                (1.0, [1_000_000.0, 2_000_000.0], false),
                (1.01, [1_000_000.0, 0.0], false),
                (1.01, [0.0, 2_000_000.0], false),
                (1.01, [1_000_000.0, 2_000_000.0], false),
                (1.01, [0.0, 0.0], false),
            ] {
                let forces = vec![(
                    ElemId(0),
                    MemberForces {
                        at: [0.0, 0.5, 1.0]
                            .into_iter()
                            .map(|pos| {
                                (
                                    pos,
                                    [-factor * limit_n, 0.0, 0.0, 0.0, moments[0], moments[1]],
                                )
                            })
                            .collect(),
                    },
                )];
                let mut report = run_member_design_checks_from_saved_response(
                    &supported_model,
                    &forces,
                    &[],
                    &MemberDesignCheckOptions {
                        term,

                        ..Default::default()
                    },
                )
                .unwrap();
                rc_column_strength::strength_rows(&mut report.member_checks);
                assert_eq!(report.member_checks.len(), 3);
                for (_, _, outcome) in report.member_checks {
                    let CheckOutcome::Checked(result) = outcome else {
                        panic!("{outcome:?}")
                    };
                    let nm = result
                        .components
                        .iter()
                        .find(|c| c.kind == CheckKind::AxialBending)
                        .unwrap();
                    if moments == [0.0, 0.0] {
                        assert!((nm.ratio - factor).abs() < 1e-12, "{nm:?}");
                    } else {
                        assert!(nm.ratio > factor, "{nm:?}");
                    }
                    assert_eq!(result.ok(), expected_ok);
                    assert!(result
                        .components
                        .iter()
                        .filter(|c| c.kind != CheckKind::AxialBending)
                        .all(|c| c.ratio <= 1.0));
                }
            }
        }
        let solved =
            sepika_solver::statics::linear::linear_static_once(&model, LoadCaseId(0)).unwrap();
        assert_eq!(solved.member_forces.len(), 1);
        assert!(solved.member_forces.iter().all(|(_, f)| f
            .at
            .iter()
            .all(|(p, f)| p.is_finite() && f.iter().all(|v| v.is_finite()))));
        for (_, forces) in &solved.member_forces {
            assert!(!forces.at.is_empty());
            for (_, f) in &forces.at {
                assert!((-f[0] - na_n).abs() < 1e-8);
                assert!((f[4].abs() - 1_000_000.0).abs() < 1e-8);
                assert!((f[5].abs() - 2_000_000.0).abs() < 1e-8);
            }
        }
        let mut report = run_member_design_checks_from_saved_response(
            &model,
            &solved.member_forces,
            &solved.panel_moments,
            &MemberDesignCheckOptions {
                term: LoadTerm::Long,

                ..Default::default()
            },
        )
        .unwrap();
        rc_column_strength::strength_rows(&mut report.member_checks);
        assert_eq!(report.member_checks.len(), 4);
        for (_, _, outcome) in report.member_checks {
            match outcome {
                CheckOutcome::Checked(result) => {
                    assert!(!result.ok() && result.ratio().is_finite(), "{result:?}")
                }
                CheckOutcome::Skipped { reason } => {
                    assert!(reason.contains("細長さは別途照査"), "{reason}")
                }
            }
        }
    }
}

#[path = "fixtures/rc_column_tension_model.rs"]
mod tension_input;
#[path = "fixtures/rc_column_tension_reference.rs"]
mod tension_reference;

#[test]
fn common_product_entry_checks_tension_against_all_main_bars_for_both_load_terms() {
    for circle in [false, true] {
        let mut model =
            tension_input::tension_model(input::column_model(circle, 0.0), 0.0, [0.0, 0.0]);
        model.nodes[1].restraint = sepika_core::dof::Dof6Mask::PINNED;
        for term in [LoadTerm::Long, LoadTerm::Short] {
            let nt_n = tension_reference::tension_limit_n(term == LoadTerm::Long);
            for factor in [-0.1, 0.0, 0.25, 0.99, 1.0, 1.01] {
                for moments in [
                    [0.0, 0.0],
                    [1_000_000.0, 0.0],
                    [0.0, 2_000_000.0],
                    [1_000_000.0, 2_000_000.0],
                ] {
                    let forces = vec![(
                        ElemId(0),
                        MemberForces {
                            at: [0.0, 0.5, 1.0]
                                .into_iter()
                                .map(|pos| {
                                    (pos, [factor * nt_n, 0.0, 0.0, 0.0, moments[0], moments[1]])
                                })
                                .collect(),
                        },
                    )];
                    let mut report = run_member_design_checks_from_saved_response(
                        &model,
                        &forces,
                        &[],
                        &MemberDesignCheckOptions {
                            term,

                            ..Default::default()
                        },
                    )
                    .unwrap();
                    rc_column_strength::strength_rows(&mut report.member_checks);
                    assert_eq!(report.member_checks.len(), 3);
                    for (_, _, outcome) in report.member_checks {
                        let CheckOutcome::Checked(result) = outcome else {
                            panic!("{circle} {term:?} {factor} {outcome:?}")
                        };
                        let nm = result
                            .components
                            .iter()
                            .find(|c| c.kind == CheckKind::AxialBending)
                            .unwrap();
                        if moments == [0.0, 0.0] {
                            let expected = if factor >= 0.0 {
                                factor
                            } else {
                                let na_long_n = if circle {
                                    2_515_988.458_924_536
                                } else {
                                    2_254_041.748_339_885
                                };
                                let na_n =
                                    na_long_n * if term == LoadTerm::Long { 1.0 } else { 2.0 };
                                -factor * nt_n / na_n
                            };
                            assert!((nm.ratio - expected).abs() < 1e-12, "{nm:?}");
                        }
                        if factor != 0.99 || moments == [0.0, 0.0] {
                            let expected_ok =
                                factor < 1.0 || (factor == 1.0 && moments == [0.0, 0.0]);
                            assert_eq!(
                                result.ok(),
                                expected_ok,
                                "{circle} {term:?} {factor} {result:?}"
                            );
                        }
                        if moments == [0.0, 0.0] && factor >= 0.0 {
                            assert!(nm.detail.contains("NT="));
                        } else if moments != [0.0, 0.0] {
                            assert!(nm.detail.contains("引張主筋"), "{nm:?}");
                            assert!(nm.ratio > factor, "{nm:?}");
                        }
                    }
                }
            }
            let forces = vec![(
                ElemId(0),
                MemberForces {
                    at: [0.0, 0.5, 1.0]
                        .into_iter()
                        .map(|pos| (pos, [1_000_000.0, 0.0, 0.0, 0.0, 0.0, 0.0]))
                        .collect(),
                },
            )];
            let mut report = run_member_design_checks_from_saved_response(
                &model,
                &forces,
                &[],
                &MemberDesignCheckOptions {
                    term,

                    ..Default::default()
                },
            )
            .unwrap();
            rc_column_strength::strength_rows(&mut report.member_checks);
            assert_eq!(report.member_checks.len(), 3);
            for (_, _, outcome) in report.member_checks {
                let CheckOutcome::Checked(result) = outcome else {
                    panic!("{outcome:?}")
                };
                assert!(!result.ok());
                let expected = if term == LoadTerm::Long {
                    2.0505693885446803
                } else {
                    1.2778910682234963
                };
                assert!((result.ratio() - expected).abs() < 1e-9, "{result:?}");
            }
        }
    }
}

#[test]
fn common_product_entry_retains_axial_ng_if_the_ratio_exceeds_f64_range() {
    use sepika_core::section_shape::{RebarSize, SectionShape};

    let mut model = column_model(false, 0.0);
    let Some(SectionShape::RcColumnRect { rebar, .. }) = &mut model.sections[0].shape else {
        unreachable!()
    };
    rebar.main_dia = RebarSize::DiameterMm(0.01);
    model.nodes[1].restraint = sepika_core::dof::Dof6Mask::PINNED;
    model.validate().unwrap();
    let forces = [(
        ElemId(0),
        MemberForces {
            at: vec![(0.5, [f64::MAX, 0.0, 0.0, 0.0, f64::NAN, 0.0])],
        },
    )];
    let report = run_member_design_checks_from_saved_response(
        &model,
        &forces,
        &[],
        &MemberDesignCheckOptions::default(),
    )
    .unwrap();
    let center: Vec<_> = report
        .member_checks
        .iter()
        .filter(|(_, xi, _)| *xi == 0.5)
        .collect();
    let [(_, 0.5, CheckOutcome::Checked(result)), (_, 0.5, CheckOutcome::Skipped { reason })] =
        center.as_slice()
    else {
        panic!("{:?}", report.member_checks)
    };
    let [axial] = result.components.as_slice() else {
        panic!("{result:?}")
    };
    assert_eq!(axial.kind, CheckKind::Axial);
    assert_eq!(axial.ratio, f64::MAX);
    assert!(axial.detail.contains("検定比の下限"), "{axial:?}");
    assert!(reason.contains("曲げMyが欠落"), "{reason}");
}

#[test]
fn common_product_entry_applies_slenderness_table_to_verified_supports() {
    for (term, allowable_multiplier) in [(LoadTerm::Long, 1.0), (LoadTerm::Short, 2.0)] {
        for (height_mm, expected_factor) in [
            (6000.0, 1.0),
            (7500.0, 1.2),
            (8000.0, 1.25),
            (10000.0, 1.75),
        ] {
            let mut model = column_model(false, 0.0);
            model.nodes[1].coord[2] = height_mm;
            model.nodes[1].restraint = sepika_core::dof::Dof6Mask::PINNED;
            model.elements[0].rigid_zone.face_i = Some(0.0);
            model.elements[0].rigid_zone.face_j = Some(0.0);
            let demand_n = 0.81 * reference::axial_limit_n(false) * allowable_multiplier;
            let forces = [(
                ElemId(0),
                MemberForces {
                    at: [0.0, 0.5, 1.0]
                        .map(|xi| (xi, [-demand_n, 0.0, 0.0, 0.0, 0.0, 0.0]))
                        .to_vec(),
                },
            )];
            let report = run_member_design_checks_from_saved_response(
                &model,
                &forces,
                &[],
                &MemberDesignCheckOptions {
                    term,
                    ..Default::default()
                },
            )
            .unwrap();
            assert_eq!(report.member_checks.len(), 3, "{report:?}");
            for (_, _, outcome) in report.member_checks {
                let CheckOutcome::Checked(result) = outcome else {
                    panic!("{outcome:?}");
                };
                let axial = result
                    .components
                    .iter()
                    .find(|piece| piece.kind == CheckKind::AxialBending)
                    .unwrap();
                assert!(
                    (axial.ratio - 0.81 * expected_factor).abs() < 1.0e-10,
                    "{axial:?}"
                );
                if expected_factor > 1.0 {
                    assert!(
                        axial
                            .detail
                            .contains(&format!("割増係数={expected_factor:.6}")),
                        "{axial:?}"
                    );
                }
                assert_eq!(result.ok(), 0.81 * expected_factor <= 1.0);
            }
        }
    }
}

#[test]
fn long_column_without_verified_supports_or_below_table_retains_known_ng() {
    for (height_mm, continue_column, supported, reason_fragment) in [
        (5000.0, false, false, "主要支点間距離を確認できません"),
        (5000.0, true, false, "主要支点間距離を確認できません"),
        (10500.0, false, true, "1/25未満"),
    ] {
        let mut model = column_model(false, 0.0);
        model.nodes[1].coord[2] = height_mm;
        model.elements[0].rigid_zone.face_i = Some(0.0);
        model.elements[0].rigid_zone.face_j = Some(0.0);
        if supported {
            model.nodes[1].restraint = sepika_core::dof::Dof6Mask::PINNED;
        }
        if continue_column {
            let mut node = model.nodes[1].clone();
            node.id = sepika_core::ids::NodeId(2);
            node.coord[2] += 3000.0;
            model.nodes.push(node);
            let mut column = model.elements[0].clone();
            column.id = ElemId(1);
            column.nodes = [sepika_core::ids::NodeId(1), sepika_core::ids::NodeId(2)]
                .into_iter()
                .collect();
            model.elements.push(column);
        }
        let demand_n = 1.1 * reference::axial_limit_n(false);
        let forces = [(
            ElemId(0),
            MemberForces {
                at: [0.0, 0.5, 1.0]
                    .map(|xi| (xi, [-demand_n, 0.0, 0.0, 0.0, 0.0, 0.0]))
                    .to_vec(),
            },
        )];
        let report = run_member_design_checks_from_saved_response(
            &model,
            &forces,
            &[],
            &MemberDesignCheckOptions::default(),
        )
        .unwrap();
        assert_eq!(report.member_checks.iter().filter(|(id, pos, outcome)| *id == ElemId(0) && *pos == 0.5 && matches!(outcome, CheckOutcome::Skipped {reason} if reason.contains(reason_fragment) && reason.contains("別途照査"))).count(), 1, "{report:?}");
        for xi in [0.0, 0.5, 1.0] {
            assert!(report.member_checks.iter().any(|(_, pos, outcome)| *pos == xi && matches!(outcome, CheckOutcome::Checked(result) if result.ratio() > 1.0)), "{report:?}");
        }
    }
}
