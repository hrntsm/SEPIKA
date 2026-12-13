use super::*;

fn static_demands(
    model: &sepika_core::model::Model,
) -> Vec<(sepika_core::ids::ElemId, MemberDemand)> {
    model
        .elements
        .iter()
        .map(|e| {
            (
                e.id,
                MemberDemand {
                    q_long: Some(12000.0),
                    ..MemberDemand::axial(150000.0)
                },
            )
        })
        .collect()
}

#[test]
fn direct_rc_collector_rejects_missing_duplicate_nonfinite_and_unidentified_ql() {
    let model = super::tests::column_and_beam_model();
    let opts = UltimateShearOptions::default();
    assert!(collect_rc_ultimate_checks(&model, &[], &opts)
        .unwrap_err()
        .contains("ultimate_demand_missing"));
    let complete = static_demands(&model);
    let checks = collect_rc_ultimate_checks(&model, &complete, &opts).unwrap();
    assert_eq!(checks.len(), 2);
    for check in checks {
        assert!(
            check
                .detail
                .contains("gravity_terms=[(LoadCaseId(0), 1.0), (LoadCaseId(1), 1.0)]"),
            "{}",
            check.detail
        );
    }
    let mut broken = complete.clone();
    broken.pop();
    assert!(collect_rc_ultimate_checks(&model, &broken, &opts)
        .unwrap_err()
        .contains("ID 1"));
    let mut broken = complete.clone();
    broken[0].1.q_long = None;
    assert!(collect_rc_ultimate_checks(&model, &broken, &opts)
        .unwrap_err()
        .contains("ultimate_gravity_missing"));
    let mut broken = complete.clone();
    broken[0].1.n_axial = f64::NAN;
    assert!(collect_rc_ultimate_checks(&model, &broken, &opts)
        .unwrap_err()
        .contains("ultimate_demand_nonfinite"));
    let mut broken = complete.clone();
    broken.push(complete[0]);
    assert!(collect_rc_ultimate_checks(&model, &broken, &opts)
        .unwrap_err()
        .contains("ultimate_demand_duplicate"));
}

#[test]
fn static_biaxial_shear_keeps_independently_failed_bending_check() {
    let mut model = super::tests::column_and_beam_model();
    model.elements.truncate(1);
    let elem = model.elements[0].id;
    let demand = MemberDemand {
        q_long: Some(0.0),
        q_long_weak: Some(4000.0),
        mz: 1.0e9,
        ..MemberDemand::axial(150000.0)
    };
    let opts = UltimateShearOptions {
        include_bond: false,
        biaxial_shear: true,
        biaxial_bending: true,
        ..Default::default()
    };
    let checks = collect_rc_ultimate_checks(&model, &[(elem, demand)], &opts).unwrap();
    let check = &checks[0];
    assert!(!check.ok);
    assert_eq!(check.unchecked_reason, None);
    assert_eq!(check.weak_shear_margin, None);
    assert!(check.shear_margin.is_nan());
    assert!(check.biaxial_bending_margin.unwrap() < 1.0);
}

fn confirmed_demands(model: &Model) -> Vec<(sepika_core::ids::ElemId, MemberDemand)> {
    model
        .elements
        .iter()
        .map(|e| {
            (
                e.id,
                MemberDemand {
                    min_axial_for_shear_n: Some(150000.0),
                    ..MemberDemand::from_pushover(150000.0, 0.0, 0.0, 92000.0, -66000.0, 0.0)
                },
            )
        })
        .collect()
}

#[test]
fn direct_rc_total_preserves_beam_and_column_checks_without_rp() {
    let model = super::tests::column_and_beam_model();
    let opts = UltimateShearOptions {
        biaxial_shear: true,
        ..Default::default()
    };
    let mut demand = confirmed_demands(&model);
    demand[0].1.rc_column_axial_range_n = Some([150000.0; 2]);
    let expected = collect_rc_ultimate_checks(&model, &demand, &opts).unwrap();
    let axial_margins = |column: &UltimateCheck| match &column.axial_check {
        Some(Ok(check)) => check.margins(),
        other => panic!("柱の軸終局照査を算定できません: {other:?}"),
    };
    for rp in [None, Some(0.01)] {
        for (_, member) in &mut demand {
            member.rp = rp;
        }
        let actual = collect_rc_ultimate_checks(&model, &demand, &opts).unwrap();
        assert_eq!(actual.len(), 2);
        assert_eq!(actual[0].qsu, expected[0].qsu);
        assert_eq!(actual[0].shear_margin, expected[0].shear_margin);
        assert_eq!(actual[0].weak_shear_margin, expected[0].weak_shear_margin);
        assert_eq!(axial_margins(&actual[0]), axial_margins(&expected[0]));
        assert!(actual[1].qsu.is_nan());
        for (check, reference) in actual.iter().zip(&expected) {
            assert_eq!(check.mu, reference.mu);
            assert_eq!(check.qmu, reference.qmu);
            assert_eq!(check.ok, reference.ok);
            assert_eq!(check.unchecked_reason, reference.unchecked_reason);
            assert_eq!(check.bond_unchecked_reason, reference.bond_unchecked_reason);
        }
    }
}

#[test]
fn direct_rc_total_uses_total_q_once_and_rejects_nonunit_amplification_and_added_ql() {
    let model = super::tests::column_and_beam_model();
    let mut opts = UltimateShearOptions {
        biaxial_shear: true,
        ..Default::default()
    };
    let mut demand = confirmed_demands(&model);
    let forward = collect_rc_ultimate_checks(&model, &demand, &opts).unwrap();
    let column = &forward[0];
    assert_eq!(column.qmu, 92000.0);
    assert!((column.shear_margin - column.qsu / 92000.0).abs() < 1e-12);
    assert!(column.weak_shear_margin.unwrap() > 0.0);
    assert!(column
        .detail
        .contains("二軸同時作用に対する終局せん断は未算定"));
    assert_eq!(forward[1].qmu, 92000.0);
    assert!(forward[1].qsu.is_nan() && forward[1].unchecked_reason.is_some());
    for (_, d) in &mut demand {
        d.shear = Some(-68000.0);
        d.shear_weak = Some(66000.0);
    }
    let reverse = collect_rc_ultimate_checks(&model, &demand, &opts).unwrap();
    assert_eq!(reverse[0].qmu, 68000.0);
    assert!((reverse[0].shear_margin / column.shear_margin - 92000.0 / 68000.0).abs() < 1e-12);
    for factor in [0.0, 0.5, 1.1, f64::NAN] {
        opts.upper_strength_factor = factor;
        let reason = collect_rc_ultimate_checks(&model, &demand, &opts).unwrap_err();
        assert_resolved_demand_context(
            &reason,
            "ultimate_total_unsupported",
            model.elements[0].id.0,
        );
    }
    opts.upper_strength_factor = 1.0;
    demand[0].1.q_long = Some(0.0);
    assert!(collect_rc_ultimate_checks(&model, &demand, &opts)
        .unwrap_err()
        .contains("ultimate_total_unsupported"));
    demand[0].1.q_long = None;
    for (weak, cause) in [
        (Some(0.0), "ultimate_total_unsupported"),
        (Some(500.0), "ultimate_total_unsupported"),
        (Some(f64::NAN), "ultimate_demand_nonfinite"),
    ] {
        demand[0].1.q_long_weak = weak;
        let reason = collect_rc_ultimate_checks(&model, &demand, &opts).unwrap_err();
        assert_resolved_demand_context(&reason, cause, model.elements[0].id.0);
    }
}

fn assert_resolved_demand_context(reason: &str, cause: &str, member: u32) {
    assert!(reason.contains(cause), "{reason}");
    assert!(reason.contains(&format!("member={member}")), "{reason}");
    assert!(reason.contains("purpose=frame_long"), "{reason}");
    assert!(reason.contains("gravity_terms=["), "{reason}");
    assert!(reason.contains("case=0 coefficient=1"), "{reason}");
    assert!(reason.contains("case=1 coefficient=1"), "{reason}");
    assert!(!reason.contains("gravity_terms=unresolved"), "{reason}");
}

#[test]
fn direct_rc_rejection_identifies_member_frame_purpose_cases_coefficients_and_cause() {
    let model = super::tests::column_and_beam_model();
    let opts = UltimateShearOptions::default();
    let complete = confirmed_demands(&model);
    let mut missing = complete.clone();
    missing.pop();
    let mut duplicate = complete.clone();
    duplicate.push(complete[0]);
    let mut nonfinite = complete.clone();
    nonfinite[0].1.my = f64::INFINITY;
    let mut missing_ql = static_demands(&model);
    missing_ql[0].1.q_long = None;
    let mut missing_strong = complete.clone();
    missing_strong[0].1.shear = None;
    let mut missing_weak = complete.clone();
    missing_weak[0].1.shear_weak = None;
    let mut invalid_axial = complete.clone();
    invalid_axial[0].1.n_axial = f64::NAN;
    let mut invalid_moment = complete.clone();
    invalid_moment[0].1.mz = f64::NAN;
    for (demand, cause, member) in [
        (missing, "ultimate_demand_missing", 1),
        (duplicate, "ultimate_demand_duplicate", 0),
        (nonfinite, "ultimate_demand_nonfinite", 0),
        (missing_ql, "ultimate_gravity_missing", 0),
        (invalid_axial, "ultimate_demand_nonfinite", 0),
        (invalid_moment, "ultimate_demand_nonfinite", 0),
        (missing_strong, "ultimate_total_unsupported", 0),
        (missing_weak, "ultimate_total_unsupported", 0),
    ] {
        let reason = collect_rc_ultimate_checks(&model, &demand, &opts).unwrap_err();
        assert_resolved_demand_context(&reason, cause, member);
        println!("direct RC rejection: {reason}");
    }
    let mut total = complete;
    for rp in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        total[0].1.rp = Some(rp);
        let reason = collect_rc_ultimate_checks(&model, &total, &opts).unwrap_err();
        assert_resolved_demand_context(&reason, "ultimate_demand_nonfinite", 0);
    }
}

#[test]
fn unresolved_gravity_is_reported_as_unresolved_in_direct_collector_errors() {
    for broken_reference in [false, true] {
        let mut model = super::tests::column_and_beam_model();
        if broken_reference {
            model.combinations[0]
                .terms
                .push((sepika_core::ids::LoadCaseId(99), 0.0));
        } else {
            model.ultimate_gravity_combination = None;
        }
        let reason = collect_rc_ultimate_checks(
            &model,
            &static_demands(&model),
            &UltimateShearOptions::default(),
        )
        .unwrap_err();
        for expected in [
            "member=0",
            "purpose=frame_long",
            "gravity_terms=unresolved",
            "gravity_resolution=",
        ] {
            assert!(reason.contains(expected), "{reason}");
        }
        let expected = if broken_reference {
            "case=99 coefficient=0"
        } else {
            "selected_terms=unresolved"
        };
        assert!(reason.contains(expected), "{reason}");
    }
}

#[test]
fn material_diagnostics_precede_demand_context_when_material_input_is_missing() {
    let mut rc = super::tests::column_and_beam_model();
    rc.sections[0].material = None;
    rc.ultimate_gravity_combination = None;
    assert!(
        collect_rc_ultimate_checks(&rc, &[], &UltimateShearOptions::default())
            .unwrap_err()
            .contains("材料が未設定")
    );
}
