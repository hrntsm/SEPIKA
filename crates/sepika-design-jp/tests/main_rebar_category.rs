#[path = "fixtures/rc_beam_asymmetric_model.rs"]
mod rc_beam;
#[path = "fixtures/rc_column_axial_boundary_model.rs"]
mod rc_column;
#[path = "fixtures/rc_column_strength.rs"]
mod rc_column_strength;
#[path = "fixtures/rc_standard_beam_model.rs"]
mod rc_standard_beam;
#[path = "fixtures/rc_transversely_supported_column_model.rs"]
mod supported_column;

use sepika_core::dof::Dof6Mask;
use sepika_core::ids::{ElemId, MaterialId, SectionId};
use sepika_core::model::{
    default_combinations, default_load_cases, FrameSectionUse, MaterialCategory, Model,
};
use sepika_core::section_shape::{RebarSize, SectionShape, StandardRebar};
use sepika_design_jp::ultimate::{
    collect_rc_ultimate_checks, MemberDemand, StaticBeamHingeMechanism, UltimateShearOptions,
};
use sepika_design_jp::{
    run_member_design_checks, CheckComponent, CheckKind, CheckOutcome, LoadTerm,
    MemberDesignCheckOptions, QdMethod,
};
use sepika_element::frame::beam::MemberForces;
use std::collections::HashMap;

fn assign_main_rebar(model: &mut Model, category: MaterialCategory) {
    let previous = model.sections[0].rebar_material.unwrap();
    let mut material = model.materials[previous.index()].clone();
    material.id = MaterialId(model.materials.len() as u32);
    material.category = category;
    model.sections[0].rebar_material = Some(material.id);
    model.materials.push(material);
}

fn assert_material_diagnostic(reason: &str, category: MaterialCategory) {
    for text in [
        "SD345",
        "主筋",
        category.label(),
        "断面の主筋に「鉄筋」区分の材料を割り当て",
    ] {
        assert!(reason.contains(text), "{reason}");
    }
}

fn rc_members(beam: Model) -> [Model; 3] {
    [
        beam,
        supported_column::model(false),
        supported_column::model(true),
    ]
}

fn allowable_checks(
    model: &Model,
    torsion_nmm: f64,
    options: &MemberDesignCheckOptions<'_>,
) -> Vec<(ElemId, f64, CheckOutcome)> {
    let qy = { 1_000.0 };
    allowable_checks_with_demand(
        model,
        [0.0, qy, 0.0, torsion_nmm, 0.0, 1_000_000.0],
        options,
    )
}

fn allowable_checks_with_demand(
    model: &Model,
    demand: [f64; 6],
    options: &MemberDesignCheckOptions<'_>,
) -> Vec<(ElemId, f64, CheckOutcome)> {
    let mut rows = run_member_design_checks(
        model,
        &[(
            ElemId(0),
            MemberForces {
                at: vec![(0.5, demand)],
            },
        )],
        &[],
        options,
    )
    .unwrap()
    .member_checks;
    if !matches!(
        model.sections[0].shape,
        Some(SectionShape::RcBeamRect { .. })
    ) {
        rc_column_strength::strength_rows(&mut rows);
    }
    rows
}

fn components_with_wrong_material(
    model: &Model,
    demand: [f64; 6],
    options: &MemberDesignCheckOptions<'_>,
) -> Vec<CheckComponent> {
    let mut model = model.clone();
    assign_main_rebar(&mut model, MaterialCategory::Steel);
    let (checked, skipped): (Vec<_>, Vec<_>) =
        allowable_checks_with_demand(&model, demand, options)
            .into_iter()
            .partition(|(_, _, outcome)| matches!(outcome, CheckOutcome::Checked(_)));
    assert_eq!(skipped.len(), 1, "{skipped:?}");
    let CheckOutcome::Skipped { reason } = &skipped[0].2 else {
        unreachable!()
    };
    assert_material_diagnostic(reason, MaterialCategory::Steel);
    let components: Vec<_> = checked
        .into_iter()
        .flat_map(|(_, _, outcome)| checked_components(outcome))
        .collect();
    assert!(components.iter().all(|row| row.ratio > 1.0));
    components
}

fn checked_components(outcome: CheckOutcome) -> Vec<CheckComponent> {
    match outcome {
        CheckOutcome::Checked(result) => result.components,
        CheckOutcome::Skipped { reason } => panic!("検定が未算定です: {reason}"),
    }
}

#[test]
fn rc_allowable_uses_fc60_for_bending_and_retains_independent_shear_above_it() {
    let demand = [0.0, 10_000_000.0, 0.0, 0.0, 0.0, 1_000_000.0];
    let requires_n = |kind| matches!(kind, CheckKind::Bending | CheckKind::AxialBending);
    for mut model in rc_members(rc_standard_beam::model()) {
        let concrete = model.sections[0].material.unwrap().index();
        model.materials[concrete].fc = Some(60.0);
        let boundary = allowable_checks_with_demand(&model, demand, &short_term());
        assert_eq!(boundary.len(), 1, "{boundary:?}");
        let at_boundary = checked_components(boundary.into_iter().next().unwrap().2);
        assert!(
            at_boundary
                .iter()
                .any(|row| requires_n(row.kind) && row.ratio.is_finite()),
            "{at_boundary:?}"
        );

        model.materials[concrete].fc = Some(60.0_f64.next_up());
        let above = allowable_checks_with_demand(&model, demand, &short_term());
        assert!(
            above.iter().any(|(elem, xi, outcome)| *elem == ElemId(0)
                && *xi == 0.5
                && matches!(
                    outcome, CheckOutcome::Skipped { reason }
                        if reason.contains("設計用ヤング係数比") && reason.contains("60 N/mm²以下")
                )),
            "{above:?}"
        );
        let mut components = above
            .iter()
            .filter_map(|(elem, xi, outcome)| match outcome {
                CheckOutcome::Checked(result) if *elem == ElemId(0) && *xi == 0.5 => {
                    Some(&result.components)
                }
                _ => None,
            })
            .flatten();
        assert!(
            components.clone().all(|row| !requires_n(row.kind)),
            "{above:?}"
        );
        assert!(
            components.any(|row| row.kind == CheckKind::Shear && row.ratio > 1.0),
            "{above:?}"
        );
    }
}

#[test]
fn rc_column_pure_tension_uses_steel_above_fc60() {
    for circular in [false, true] {
        let mut model = supported_column::model(circular);
        let concrete = model.sections[0].material.unwrap().index();
        let design = |model: &Model, axial_n: f64, moment_nmm: f64| {
            allowable_checks_with_demand(
                model,
                [axial_n, 0.0, 0.0, 0.0, 0.0, moment_nmm],
                &short_term(),
            )
        };
        for axial_n in [100_000.0, 1_000_000.0] {
            model.materials[concrete].fc = Some(60.0);
            let at_boundary = checked_components(design(&model, axial_n, 0.0).remove(0).2);
            model.materials[concrete].fc = Some(60.0_f64.next_up());
            let above = design(&model, axial_n, 0.0);
            assert_eq!(above.len(), 1, "{above:?}");
            let components = checked_components(above.into_iter().next().unwrap().2);
            let axial_ratio = |components: &[CheckComponent]| {
                components
                    .iter()
                    .find(|row| row.kind == CheckKind::AxialBending)
                    .unwrap()
                    .ratio
            };
            assert_eq!(axial_ratio(&components), axial_ratio(&at_boundary));
            assert_eq!(axial_ratio(&components) < 1.0, axial_n == 100_000.0);
        }
        for (axial, moment) in [(-100_000.0, 0.0), (100_000.0, 1e6)] {
            let above = design(&model, axial, moment);
            assert!(
                above.iter().any(|(_, _, outcome)| matches!(
                    outcome, CheckOutcome::Skipped { reason } if reason.contains("Fcが60")
                )),
                "{above:?}"
            );
        }
    }
}

#[test]
fn approved_main_bar_allowable_uses_only_the_specified_term() {
    for mut model in rc_members(rc_standard_beam::model()) {
        assign_main_rebar(&mut model, MaterialCategory::Rebar);
        let main = model.sections[0].rebar_material.unwrap().index();
        let beam = matches!(
            model.sections[0].shape,
            Some(SectionShape::RcBeamRect { .. })
        );
        match model.sections[0].shape.as_mut().unwrap() {
            SectionShape::RcColumnRect { rebar, .. } => {
                rebar.main_dia = RebarSize::Standard(StandardRebar::D19)
            }
            SectionShape::RcColumnCircle { rebar, .. } => {
                rebar.main_dia = RebarSize::Standard(StandardRebar::D19)
            }
            _ => {}
        }
        let kind = if beam {
            CheckKind::Bending
        } else {
            CheckKind::AxialBending
        };
        let load = if beam {
            [0., 1000., 0., 0., 0., 10e6]
        } else {
            [1e6, 0., 0., 0., 0., 0.]
        };
        let check = |model: &Model, term| {
            let rows = allowable_checks_with_demand(
                model,
                load,
                &MemberDesignCheckOptions {
                    term,
                    ..Default::default()
                },
            );
            rows.iter().find_map(|(_, _, row)| {
                let CheckOutcome::Checked(result) = row else {
                    return None;
                };
                result
                    .components
                    .iter()
                    .find(|c| c.kind == kind)
                    .map(|c| c.ratio)
            })
        };
        for name in [
            "USD590",
            "USD590A",
            " USD590B ",
            "USD685",
            "USD685A",
            "USD685B",
        ] {
            let mat = &mut model.materials[main];
            mat.name = name.into();
            mat.fy = Some(590.);
            mat.approved_rebar.long_term_n_mm2 = Some(292.5);
            mat.approved_rebar.short_term_n_mm2 = None;
            assert_eq!(check(&model, LoadTerm::Short), None);
            let long = check(&model, LoadTerm::Long).expect("長期用Fだけで長期を照査");
            model.materials[main].approved_rebar.long_term_n_mm2 = None;
            model.materials[main].approved_rebar.short_term_n_mm2 = Some(685.);
            assert_eq!(check(&model, LoadTerm::Long), None);
            let short = check(&model, LoadTerm::Short).expect("短期用Fだけで短期を照査");
            if beam {
                assert!(short < long);
            } else {
                assert!((long - 2.237_436_792_411).abs() < 1e-10, "{name} {long}");
                assert!((short - 0.636_934_561_343).abs() < 1e-10, "{name} {short}");
            }
        }
    }
}

#[test]
fn approved_main_bar_warning_identifies_the_specified_strength_and_the_limit() {
    let mut model = rc_standard_beam::model();
    assign_main_rebar(&mut model, MaterialCategory::Rebar);
    let main = model.sections[0].rebar_material.unwrap().index();
    let mat = &mut model.materials[main];
    mat.name = "USD685B".into();
    mat.fy = Some(685.);
    mat.approved_rebar.long_term_n_mm2 = Some(292.5);
    mat.approved_rebar.short_term_n_mm2 = Some(685.);
    for (term, value) in [
        (
            LoadTerm::Long,
            "長期用基準強度 F=292.5 N/mm²、許容引張・圧縮応力度 195 N/mm²",
        ),
        (
            LoadTerm::Short,
            "短期用基準強度 F=685 N/mm²、許容引張・圧縮応力度 685 N/mm²",
        ),
    ] {
        let report = run_member_design_checks(
            &model,
            &[(
                ElemId(0),
                MemberForces {
                    at: vec![(0.5, [0., 1e3, 0., 0., 0., 10e6])],
                },
            )],
            &[],
            &MemberDesignCheckOptions {
                term,
                ..Default::default()
            },
        )
        .unwrap();
        assert!(
            report.diagnostics.iter().any(|d| d.code == "D07048"
                && d.severity == sepika_core::diagnostic::DiagSeverity::Warning
                && d.target == Some(sepika_core::diagnostic::DiagTarget::Member(ElemId(0)))
                && d.message.contains("USD685B")
                && d.message.contains(value)
                && d.message.contains("大臣認定書・指定書")),
            "{:?}",
            report.diagnostics
        );
    }
}

#[test]
fn rc_allowable_usd_grades_withhold_main_bar_checks_and_keep_independent_failures() {
    let demand = [0.0, 10_000_000.0, 0.0, 0.0, 0.0, 1_000_000.0];
    for mut model in rc_members(rc_beam::model(false)) {
        match model.sections[0].shape.as_mut().unwrap() {
            SectionShape::RcBeamRect { rebar, .. } => rebar.cover = 20.0,
            SectionShape::RcColumnRect { rebar, .. } => rebar.cover = 20.0,
            SectionShape::RcColumnCircle { rebar, .. } => rebar.cover = 20.0,
            _ => unreachable!(),
        }
        assign_main_rebar(&mut model, MaterialCategory::Rebar);
        let main = model.sections[0].rebar_material.unwrap().index();
        for (grade, family, fy) in [
            ("USD590", "USD590", 590.0),
            ("USD590A", "USD590", 590.0),
            ("USD590B", "USD590", 590.0),
            ("USD685", "USD685", 685.0),
            ("USD685A", "USD685", 685.0),
            ("USD685B", "USD685", 685.0),
        ] {
            model.materials[main].name = grade.into();
            model.materials[main].fy = Some(fy);
            for term in [LoadTerm::Long, LoadTerm::Short] {
                let options = MemberDesignCheckOptions {
                    term,

                    ..Default::default()
                };
                let outcomes = allowable_checks_with_demand(&model, demand, &options);
                assert!(
                    outcomes.iter().any(|(elem, _, outcome)| *elem == ElemId(0) && matches!(
                        outcome, CheckOutcome::Skipped { reason } if reason.contains(&model.sections[0].name)
                            && reason.contains(&format!("{family}系主筋の認定に基づく許容応力度"))
                    )),
                    "{grade}, {term:?}: {outcomes:?}"
                );
                let components: Vec<_> = outcomes
                    .into_iter()
                    .filter_map(|(_, _, outcome)| match outcome {
                        CheckOutcome::Checked(result) => Some(result.components),
                        CheckOutcome::Skipped { .. } => None,
                    })
                    .flatten()
                    .collect();
                assert!(
                    components.iter().all(|row| !matches!(
                        row.kind,
                        CheckKind::Bending | CheckKind::Axial | CheckKind::AxialBending
                    )),
                    "{grade}, {term:?}: {components:?}"
                );
                for kind in [CheckKind::Shear, CheckKind::Provision] {
                    assert!(
                        components
                            .iter()
                            .any(|row| row.kind == kind && row.ratio > 1.0),
                        "{grade}, {term:?}, {kind:?}: {components:?}"
                    );
                }
            }
        }
    }
}

#[test]
fn rc_allowable_usd590_beam_bond_requires_an_independently_known_bar_shape() {
    let mut model = rc_beam::model(false);
    assign_main_rebar(&mut model, MaterialCategory::Rebar);
    let main = model.sections[0].rebar_material.unwrap().index();
    let demand = [0.0, 10_000_000.0, 0.0, 0.0, 0.0, 1.0e9];

    for (size, deformed) in [
        (RebarSize::Standard(StandardRebar::D19), true),
        (RebarSize::DiameterMm(19.0), false),
    ] {
        let Some(SectionShape::RcBeamRect { rebar, .. }) = &mut model.sections[0].shape else {
            unreachable!()
        };
        rebar.main_dia = size;
        for term in [LoadTerm::Long, LoadTerm::Short] {
            let options = MemberDesignCheckOptions {
                term,
                ..Default::default()
            };
            let bond = |model: &Model, kind| {
                allowable_checks_with_demand(model, demand, &options)
                    .into_iter()
                    .filter_map(|(_, _, outcome)| match outcome {
                        CheckOutcome::Checked(result) => Some(result.components),
                        CheckOutcome::Skipped { .. } => None,
                    })
                    .flatten()
                    .find(|row| row.kind == kind)
            };
            model.materials[main].name = "SD345".into();
            model.materials[main].fy = Some(345.0);
            let kinds = [CheckKind::Bond, CheckKind::FlexuralBond];
            let ordinary = kinds.map(|kind| bond(&model, kind).expect("既知の異形鉄筋の付着"));
            model.materials[main].name = "USD590".into();
            model.materials[main].fy = Some(590.0);
            for (kind, expected) in kinds.into_iter().zip(ordinary) {
                assert!(expected.ratio > 1.0, "{term:?}: {expected:?}");
                assert_eq!(
                    bond(&model, kind),
                    deformed.then_some(expected),
                    "{size:?} {term:?} {kind:?}"
                );
            }
        }
    }
}

#[test]
fn unresolved_qd2_amplification_keeps_column_flexural_bond_and_axial_overloads() {
    let mut model = supported_column::model(false);
    assign_main_rebar(&mut model, MaterialCategory::Rebar);
    let main = model.sections[0].rebar_material.unwrap().index();
    let Some(SectionShape::RcColumnRect { rebar, .. }) = &mut model.sections[0].shape else {
        unreachable!()
    };
    rebar.main_dia = RebarSize::Standard(StandardRebar::D19);
    let forces = |f| {
        [(
            ElemId(0),
            MemberForces {
                at: vec![(0., f), (0.5, f), (1., f)],
            },
        )]
    };
    let gravity = forces([0.; 6]);
    let response = forces([2e6, 10e6, 0., 0., 0., 0.]);
    let options = MemberDesignCheckOptions {
        term: LoadTerm::Short,
        qd_method: QdMethod::Qd2,
        long_member_forces: Some(&gravity),
        rc_shear_amplification: [1.5, 2.].map(|factor| sepika_design_jp::RcShearAmplification {
            factor: Some(factor),
            ..Default::default()
        }),
        ..Default::default()
    };

    for (grade, fy, short, axial_ratio) in [
        ("USD685B", 685., None, None),
        ("USD685B", 685., Some(685.), Some(1.273_869_123)),
        ("SD345", 345., None, Some(2.529_276_374)),
    ] {
        let material = &mut model.materials[main];
        material.name = grade.into();
        material.fy = Some(fy);
        material.approved_rebar.short_term_n_mm2 = short;
        let report = run_member_design_checks(&model, &response, &[], &options).unwrap();
        let rows = &report.member_checks;
        assert!(rows.iter().any(|(_, pos, row)| *pos == 0.5 &&
            matches!(row, CheckOutcome::Skipped { reason } if reason.contains("割増に必要な地震方向"))), "{rows:?}");
        let ratio = |kind| {
            rows.iter().find_map(|(_, pos, row)| match row {
                CheckOutcome::Checked(r) if *pos == 0.5 => r
                    .components
                    .iter()
                    .find(|c| c.kind == kind)
                    .map(|c| c.ratio),
                _ => None,
            })
        };
        // Qy方向は3-D19、周長計180 mm、j=471.625 mm、短期許容付着応力度3.465 N/mm²。
        assert!(
            (ratio(CheckKind::FlexuralBond).unwrap() - 33.995_970_033).abs() < 1e-8,
            "{rows:?}"
        );
        assert_eq!(ratio(CheckKind::Shear), None, "{rows:?}");
        if let Some(expected) = axial_ratio {
            assert!(
                (ratio(CheckKind::AxialBending).unwrap() - expected).abs() < 1e-8,
                "{rows:?}"
            );
        } else {
            assert_eq!(ratio(CheckKind::AxialBending), None, "{rows:?}");
        }
    }
}

#[test]
fn rc_allowable_preserves_elastic_shear_and_cover_failures() {
    for mut model in rc_members(rc_standard_beam::model()) {
        match model.sections[0].shape.as_mut().unwrap() {
            SectionShape::RcBeamRect { rebar, .. } => rebar.cover = 20.0,
            SectionShape::RcColumnRect { rebar, .. } => rebar.cover = 20.0,
            SectionShape::RcColumnCircle { rebar, .. } => rebar.cover = 20.0,
            _ => unreachable!(),
        }
        let demand = [0.0, 10_000_000.0, 0.0, 0.0, 0.0, 1_000_000.0];
        let options = short_term();
        let correct = checked_components(
            allowable_checks_with_demand(&model, demand, &options)
                .remove(0)
                .2,
        );
        let components = components_with_wrong_material(&model, demand, &options);
        let independent: Vec<_> = correct
            .into_iter()
            .filter(|row| matches!(row.kind, CheckKind::Shear | CheckKind::Provision))
            .collect();
        assert_eq!(components, independent);
        assert_eq!(components.len(), 2);
        let missing_gravity = MemberDesignCheckOptions {
            long_member_forces: Some(&[]),
            ..short_term()
        };
        let components = components_with_wrong_material(&model, demand, &missing_gravity);
        assert_eq!(components.len(), 1, "{components:?}");
        assert_eq!(components[0].kind, CheckKind::Provision);
    }
}

#[test]
fn rc_allowable_preserves_explicit_deformed_bar_bond_failure() {
    let model = rc_standard_beam::model();
    let components = components_with_wrong_material(
        &model,
        [0.0, 10_000_000.0, 0.0, 0.0, 0.0, 2_000_000_000.0],
        &short_term(),
    );
    assert!(components.iter().any(|row| row.kind == CheckKind::Bond));
    assert!(components.iter().any(|row| row.kind == CheckKind::Shear));
}

#[test]
fn rc_allowable_keeps_qd2_failure_without_replacing_unknown_qd1() {
    for model in rc_members(rc_standard_beam::model()) {
        let long = [(
            ElemId(0),
            MemberForces {
                at: vec![(0.5, [0.0; 6])],
            },
        )];
        let q0 = HashMap::from([(ElemId(0), 0.0)]);
        for method in [QdMethod::Qd1, QdMethod::Min, QdMethod::Qd2] {
            let components = components_with_wrong_material(
                &model,
                [0.0, 10_000_000.0, 0.0, 0.0, 0.0, 1_000_000.0],
                &MemberDesignCheckOptions {
                    long_member_forces: Some(&long),
                    q_simple_by_elem: Some(&q0),
                    qd_method: method,
                    ..short_term()
                },
            );
            if method == QdMethod::Qd2 {
                assert_eq!(components.len(), 1, "{components:?}");
                assert_eq!(components[0].kind, CheckKind::Shear);
            } else {
                assert!(components.is_empty(), "{method:?} {components:?}");
            }
        }
    }
}

fn short_term() -> MemberDesignCheckOptions<'static> {
    MemberDesignCheckOptions {
        term: LoadTerm::Short,
        ..Default::default()
    }
}

fn assert_allowable_requires_rebar(mut model: Model) {
    let original_assignment = model.sections[0].rebar_material;
    for category in [MaterialCategory::Steel, MaterialCategory::Concrete] {
        assign_main_rebar(&mut model, category);
        let checks = allowable_checks(&model, 0.0, &short_term());
        assert!(!checks.is_empty());
        for (member, _, outcome) in checks {
            assert_eq!(member, ElemId(0));
            let CheckOutcome::Skipped { reason } = outcome else {
                panic!("誤った主筋材料で検定を算定しました: {outcome:?}");
            };
            assert_material_diagnostic(&reason, category);
            assert!(reason.contains(&model.sections[0].name), "{reason}");
        }
    }
    model.sections[0].rebar_material = original_assignment;
    let expected_kind = if model.sections[0].frame_use == Some(FrameSectionUse::Column) {
        CheckKind::AxialBending
    } else {
        CheckKind::Bending
    };
    let checks = allowable_checks(&model, 0.0, &short_term());
    assert!(
        checks.iter().any(|(_, _, outcome)| {
            matches!(outcome, CheckOutcome::Checked(result) if result.components.iter().any(
                |component| component.kind == expected_kind && component.ratio.is_finite()
            ))
        }),
        "{checks:?}"
    );
}

#[test]
fn rc_allowable_checks_require_rebar_for_beam_and_columns() {
    for model in rc_members(rc_standard_beam::model()) {
        assert_allowable_requires_rebar(model);
    }
}

#[test]
fn allowable_checks_keep_both_material_and_torsion_diagnostics() {
    let mut model = rc_standard_beam::model();
    assign_main_rebar(&mut model, MaterialCategory::Steel);
    let checks = allowable_checks(&model, 1_000_000.0, &short_term());
    assert!(!checks.is_empty());
    for (_, _, outcome) in checks {
        let CheckOutcome::Skipped { reason } = outcome else {
            panic!("主筋・ねじりに未算定条件があります: {outcome:?}");
        };
        assert_material_diagnostic(&reason, MaterialCategory::Steel);
        assert!(reason.contains("ねじり"), "{reason}");
    }
}

#[test]
fn allowable_beam_keeps_material_and_missing_gravity_diagnostics() {
    for (mut model, needs_gravity) in [(rc_standard_beam::model(), true)] {
        assign_main_rebar(&mut model, MaterialCategory::Steel);
        let checks = allowable_checks(
            &model,
            0.0,
            &MemberDesignCheckOptions {
                long_member_forces: Some(&[]),
                ..short_term()
            },
        );
        assert!(!checks.is_empty());
        for (_, _, outcome) in checks {
            let CheckOutcome::Skipped { reason } = outcome else {
                panic!("主筋・重力参照に未算定条件があります: {outcome:?}");
            };
            assert_material_diagnostic(&reason, MaterialCategory::Steel);
            assert_eq!(
                reason.contains("重力参照内力が不足"),
                needs_gravity,
                "{reason}"
            );
        }
    }
}

fn set_ultimate_input(model: &mut Model) {
    model.load_cases = default_load_cases();
    model.combinations = default_combinations();
    model.ultimate_gravity_combination = Some(0);
    model.nodes[1].restraint = Dof6Mask::FIXED;
    model.elements[0].rigid_zone.face_i = Some(0.0);
    model.elements[0].rigid_zone.face_j = Some(0.0);
}

#[test]
fn rc_ultimate_checks_require_rebar_for_beam_and_columns() {
    for mut model in rc_members(rc_beam::model(false)) {
        set_ultimate_input(&mut model);
        let original_assignment = model.sections[0].rebar_material;
        let demand = MemberDemand {
            min_axial_for_shear_n: Some(0.0),
            ..MemberDemand::from_pushover(0.0, 1_000_000.0, 0.0, 1_000.0, 0.0, 0.0)
        };
        let run = |model: &Model| {
            collect_rc_ultimate_checks(
                model,
                &[(ElemId(0), demand)],
                &UltimateShearOptions::default(),
            )
            .unwrap()
            .remove(0)
        };
        for category in [MaterialCategory::Steel, MaterialCategory::Concrete] {
            assign_main_rebar(&mut model, category);
            let check = run(&model);
            let reason = check.unchecked_reason.as_deref().unwrap();
            assert_eq!(check.elem, ElemId(0));
            assert_material_diagnostic(reason, category);
            assert!(reason.contains("部材 ID 0"), "{reason}");
            assert!(!check.ok && check.mu.is_nan() && check.qmu.is_nan());
        }
        model.sections[0].rebar_material = original_assignment;
        let check = run(&model);
        assert!(check.mu > 0.0 && check.mu.is_finite(), "{check:?}");
        assert!(
            check.bond_stress.is_none() && check.unchecked_reason.is_some(),
            "{check:?}"
        );
    }
}

#[test]
fn static_rc_beam_reports_wrong_main_rebar_and_unverified_capacities() {
    for main_dia in [
        RebarSize::Standard(StandardRebar::D19),
        RebarSize::DiameterMm(19.0),
    ] {
        let mut model = rc_beam::model(false);
        set_ultimate_input(&mut model);
        assign_main_rebar(&mut model, MaterialCategory::Steel);
        model.materials.last_mut().unwrap().name = "SR235".into();
        let Some(SectionShape::RcBeamRect { rebar, .. }) = &mut model.sections[0].shape else {
            unreachable!()
        };
        rebar.main_dia = main_dia;
        let check = collect_rc_ultimate_checks(
            &model,
            &[(
                ElemId(0),
                MemberDemand {
                    static_beam_hinge_mechanism: Some(StaticBeamHingeMechanism::ITopJBottom),
                    q_long: Some(10_000_000.0),
                    ..MemberDemand::axial(0.0)
                },
            )],
            &UltimateShearOptions::default(),
        )
        .unwrap()
        .remove(0);
        assert!(!check.ok && check.unchecked_reason.is_some(), "{check:?}");
        assert!(check.mu.is_nan() && check.qmu.is_nan(), "{check:?}");
        assert!(check.shear_margin.is_nan());
        assert!(check.bond_stress.is_none() && check.bond_margin.is_nan());
        for text in [
            "SR235",
            "主筋",
            "鋼材",
            "断面の主筋に「鉄筋」区分の材料を割り当て",
        ] {
            assert!(check.detail.contains(text), "{check:?}");
        }
    }
}

#[test]
fn rc_ultimate_keeps_other_members_failure_when_main_rebar_is_unverified() {
    let mut model = rc_column::column_model(false, 0.0);
    set_ultimate_input(&mut model);
    let mut other_section = model.sections[0].clone();
    other_section.id = SectionId(1);
    other_section.name = "別断面のRC柱".into();
    let mut other_element = model.elements[0].clone();
    other_element.id = ElemId(1);
    other_element.section = Some(other_section.id);
    model.sections.push(other_section);
    model.elements.push(other_element);
    assign_main_rebar(&mut model, MaterialCategory::Steel);
    let demand = MemberDemand {
        min_axial_for_shear_n: Some(0.0),
        ..MemberDemand::from_pushover(0.0, 1_000_000.0, 0.0, 10_000_000.0, 0.0, 0.0)
    };
    let checks = collect_rc_ultimate_checks(
        &model,
        &[(ElemId(0), demand), (ElemId(1), demand)],
        &UltimateShearOptions::default(),
    )
    .unwrap();
    assert_eq!(checks.len(), 2);
    assert!(!checks[0].ok && checks[0].unchecked_reason.is_some());
    assert!(checks[0].shear_margin.is_nan());
    assert!(!checks[1].ok && checks[1].unchecked_reason.is_none());
    assert!(checks[1].shear_margin < 1.0);
    assert!(checks[0].mu.is_nan(), "{:?}", checks[0]);
    assert!(
        checks[0].bond_stress.is_none() && checks[0].bond_margin.is_nan(),
        "{:?}",
        checks[0]
    );
    assert!(checks[0].detail.contains("τD=未算定"), "{:?}", checks[0]);
    assert_material_diagnostic(&checks[0].detail, MaterialCategory::Steel);
    assert!(
        checks[1].mu.is_finite() && checks[1].bond_stress.is_none(),
        "{:?}",
        checks[1]
    );
}

#[test]
fn arakawa_mean_withholds_capacity_for_usd685_main_rebar() {
    let mut model = rc_beam::model(false);
    set_ultimate_input(&mut model);
    assign_main_rebar(&mut model, MaterialCategory::Rebar);
    let main = model.sections[0].rebar_material.unwrap().index();
    let demand = MemberDemand {
        min_axial_for_shear_n: Some(0.0),
        ..MemberDemand::from_pushover(0.0, 1e6, 0.0, 1000.0, 0.0, 0.0)
    };
    let check = |model: &Model| {
        collect_rc_ultimate_checks(
            model,
            &[(ElemId(0), demand)],
            &UltimateShearOptions {
                include_bond: false,
                ..Default::default()
            },
        )
        .unwrap()
        .remove(0)
    };
    assert!(check(&model).qsu.is_finite());
    model.materials[main].name = "USD685".into();
    model.materials[main].fy = Some(685.0);
    let result = check(&model);
    assert!(
        result.qsu.is_nan() && result.shear_margin.is_nan(),
        "{result:?}"
    );
    assert!(
        result
            .unchecked_reason
            .as_deref()
            .unwrap()
            .contains("大臣認定材料"),
        "{result:?}"
    );
}
