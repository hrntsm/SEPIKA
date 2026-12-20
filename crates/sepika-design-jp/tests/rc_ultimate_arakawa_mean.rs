#[path = "fixtures/rc_beam_asymmetric_model.rs"]
mod beam;
#[path = "fixtures/rc_column_axial_boundary_model.rs"]
mod column;

use sepika_core::ids::{ElemId, SectionId};
use sepika_core::model::{default_combinations, default_load_cases, Model};
use sepika_core::section_shape::{RebarSize, SectionShape, StandardRebar};
use sepika_design_jp::ultimate::{
    collect_rc_ultimate_checks, MemberDemand, UltimateCheck, UltimateShearOptions,
};
use sepika_section::rc_capacity::RcUltimateShearActions;

fn model(is_beam: bool) -> Model {
    let mut model = if is_beam {
        beam::model(false)
    } else {
        column::column_model(false, 0.0)
    };
    model.load_cases = default_load_cases();
    model.combinations = default_combinations();
    model.ultimate_gravity_combination = Some(0);
    model.elements[0].rigid_zone.face_i = Some(100.0);
    model.elements[0].rigid_zone.face_j = Some(150.0);
    let main = RebarSize::Standard(StandardRebar::D19);
    let shear = RebarSize::Standard(StandardRebar::D10);
    match model.sections[0].shape.as_mut().unwrap() {
        SectionShape::RcBeamRect { rebar, .. } => {
            rebar.main_dia = main;
            rebar.cover = 37.5;
            rebar.stirrup.dia = shear;
        }
        SectionShape::RcColumnRect { rebar, .. } => {
            rebar.main_dia = main;
            rebar.cover = 37.5;
            rebar.hoop.dia = shear;
        }
        _ => unreachable!(),
    }
    model.materials[1].strength_factor = Some(1.1);
    model
}

fn demand(axial_range_n: [f64; 2], max_mq: [(f64, f64); 2]) -> MemberDemand {
    MemberDemand {
        rc_ultimate_shear: Some(RcUltimateShearActions {
            axial_range_n,
            max_mq,
        }),
        rc_column_axial_range_n: Some(axial_range_n),
        ..MemberDemand::from_pushover(axial_range_n[1], 5.0e8, 0.0, 2.0e5, 0.0, 0.0)
    }
}

fn check(model: &Model, demand: MemberDemand, weak: bool) -> UltimateCheck {
    let options = UltimateShearOptions {
        include_bond: false,
        biaxial_shear: weak,
        ..Default::default()
    };
    collect_rc_ultimate_checks(model, &[(ElemId(0), demand)], &options)
        .unwrap()
        .remove(0)
}

#[test]
fn beam_and_compressed_column_use_the_confirmed_face_actions() {
    for (beam, axial, moment_nmm, expected_capacity_n, expected_margin) in [
        (
            true,
            [0.0, 0.0],
            58_100_000.0,
            164_779.006_020,
            1.647_790_060_20,
        ),
        (
            false,
            [480_000.0, 600_000.0],
            108_100_000.0,
            422_333.711_731,
            4.223_337_117_31,
        ),
    ] {
        let result = check(
            &model(beam),
            demand(axial, [(moment_nmm, 100_000.0), (0.0, 0.0)]),
            false,
        );
        assert!(result.ok, "{result:?}");
        assert!(
            result
                .detail
                .contains("材軸ねじりとそれを含む組合せは検定対象外"),
            "{result:?}"
        );
        assert_eq!(result.qmu, 100_000.0);
        assert!(
            (result.qsu - expected_capacity_n).abs() < 1e-5,
            "{result:?}"
        );
        assert!(
            (result.shear_margin - expected_margin).abs() < 1e-10,
            "{result:?}"
        );
    }
}

#[test]
fn column_caps_both_shear_reinforcement_ratio_and_axial_stress() {
    let mut model = model(false);
    let SectionShape::RcColumnRect { rebar, .. } = model.sections[0].shape.as_mut().unwrap() else {
        unreachable!()
    };
    rebar.hoop.legs_x = 8;
    rebar.hoop.pitch = 40.0;
    let result = check(
        &model,
        demand([5_000_000.0; 2], [(108_100_000.0, 100_000.0), (0.0, 0.0)]),
        false,
    );
    assert!(result.ok, "{result:?}");
    assert!((result.qsu - 714_917.250_471).abs() < 1e-5, "{result:?}");
    assert!(
        (result.shear_margin - 7.149_172_504_71).abs() < 1e-10,
        "{result:?}"
    );
}

#[test]
fn weak_column_axis_has_its_own_capacity_and_does_not_imply_biaxial_safety() {
    let model = model(false);
    let weak = (68_100_000.0, 100_000.0);
    let axial = [480_000.0; 2];
    let uniaxial = check(&model, demand(axial, [(0.0, 0.0), weak]), true);
    assert!(uniaxial.ok && uniaxial.qsu.is_nan(), "{uniaxial:?}");
    let (demand_n, capacity_n) = uniaxial.weak_shear_n.unwrap();
    assert_eq!(demand_n, 100_000.0);
    assert!((capacity_n - 370_711.430_450).abs() < 1e-5);
    assert!(
        (uniaxial.weak_shear_margin.unwrap() - 3.707_114_304_50).abs() < 1e-10,
        "{uniaxial:?}"
    );
    let both = demand(axial, [(108_100_000.0, 100_000.0), weak]);
    for enabled in [false, true] {
        let result = check(&model, both, enabled);
        assert!(!result.ok && result.shear_margin > 1.0, "{result:?}");
        assert_eq!(result.weak_shear_margin.is_some(), enabled);
        assert!(result.unchecked_reason.unwrap().contains("二軸同時作用"));
    }
}

#[test]
fn unverified_actions_and_inapplicable_members_do_not_produce_capacity_or_margin() {
    let column = model(false);
    let mut light = column.clone();
    light.materials[0].concrete_class = sepika_core::units::ConcreteClass::Lightweight1;
    let mut fy_low = column.clone();
    fy_low.materials[1].fy = Some(300.0);
    let mut multilayer = column.clone();
    let SectionShape::RcColumnRect { rebar, .. } = multilayer.sections[0].shape.as_mut().unwrap()
    else {
        unreachable!()
    };
    rebar.x.push(2);
    rebar.y[0] = 4;
    let mq = [(108_100_000.0, 100_000.0), (0.0, 0.0)];
    let verified = demand([0.0; 2], mq);
    let unverified = MemberDemand {
        rc_ultimate_shear: None,
        ..verified
    };
    for (model, demand, reason) in [
        (&column, unverified, "断面力の範囲"),
        (&column, demand([-1.0, 0.0], mq), "柱は非引張"),
        (&light, verified, "普通コンクリート"),
        (&fy_low, verified, "材種の基準強度を下回っています"),
        (&multilayer, verified, "多段配筋"),
    ] {
        let result = check(model, demand, false);
        assert!(
            !result.ok && result.qsu.is_nan() && result.shear_margin.is_nan(),
            "{result:?}"
        );
        assert!(
            result.unchecked_reason.as_deref().unwrap().contains(reason),
            "{result:?}"
        );
    }
}

#[test]
fn direct_confirmed_demand_distinguishes_missing_shear_from_zero_shear() {
    let model = model(true);
    let verified = MemberDemand {
        min_axial_for_shear_n: Some(0.0),
        ..MemberDemand::from_pushover(0.0, 58_100_000.0, 0.0, 100_000.0, 0.0, 0.0)
    };
    assert!(check(&model, verified, false).ok);
    for input in [
        MemberDemand {
            shear: None,
            ..verified
        },
        MemberDemand {
            shear_weak: None,
            ..verified
        },
    ] {
        let error = collect_rc_ultimate_checks(&model, &[(ElemId(0), input)], &Default::default())
            .unwrap_err();
        assert!(error.contains("ultimate_total_unsupported"), "{error}");
    }
}

fn with_sections(is_beam: bool) -> Model {
    let mut model = model(is_beam);
    for (index, count) in [(1, 4), (2, 2)] {
        let mut section = model.sections[0].clone();
        section.name = format!("端断面{index}");
        section.id = SectionId(index);
        match section.shape.as_mut().unwrap() {
            SectionShape::RcBeamRect { rebar, .. } => {
                if index == 1 {
                    rebar.top = vec![3, 2];
                } else {
                    rebar.bottom = vec![count];
                }
            }
            SectionShape::RcColumnRect { rebar, .. } => {
                rebar.x = vec![count];
                rebar.y = vec![count];
            }
            _ => unreachable!(),
        }
        model.sections.push(section);
    }
    model.set_member_end_sections(ElemId(0), [Some(SectionId(1)), Some(SectionId(2))]);
    model
}

#[test]
fn different_beam_end_rebar_uses_signed_local_moments_and_reference_shear() {
    let model = with_sections(true);
    let mut input = demand([0.; 2], [(58_100_000., 100_000.), (0., 0.)]);
    let missing = check(&model, input, false);
    assert!(missing.qsu.is_nan() && missing.unchecked_reason.unwrap().contains("符号付き断面力"));
    input.member_section_forces =
        Some([-58.1e6, 10e6, 54e6].map(|m| [0., 100_000., 0., 0., 0., m]));
    let result = check(&model, input, false);
    let rows = &result.sections;
    assert_eq!(
        rows.iter().map(|r| r.section.0).collect::<Vec<_>>(),
        [1, 0, 2]
    );
    // i端上端は3+2-D19。二段目のため有効せいは268.9 mm。
    assert!((rows[0].mu_nmm - 119604367.125).abs() < 1e-5);
    assert!((rows[2].mu_nmm / rows[1].mu_nmm - 2. / 3.).abs() < 1e-12);
    assert!((rows[1].qsu_n - 164_779.006_020).abs() < 1e-5);
    assert!(rows[2].qsu_n < rows[1].qsu_n, "{result:?}");
    assert!(rows.iter().all(|s| s.shear_reference_only));
    assert!(result.qsu.is_nan() && result.shear_margin.is_nan());
    assert!(
        !result.ok
            && result
                .unchecked_reason
                .as_deref()
                .unwrap()
                .contains("一様な配筋")
    );
    assert!(result.detail.contains("参考Qsu"));
    input.member_section_forces =
        Some([58.1e6, -10e6, -54e6].map(|m| [0., -100_000., 0., 0., 0., m]));
    let reversed = check(&model, input, false);
    assert!(reversed.sections.iter().all(|s| s.mu_nmm == rows[1].mu_nmm));
}

#[test]
fn static_column_hinge_shear_uses_both_ends_and_their_own_axial_forces() {
    let mut model = with_sections(false);
    model.set_member_end_sections(ElemId(0), [Some(SectionId(1)), None]);
    let input = MemberDemand {
        q_long: Some(0.),
        member_section_forces: Some([0., -576_000., -1_152_000.].map(|n| [n, 0., 0., 0., 0., 0.])),
        ..Default::default()
    };
    let result = check(&model, input, false);
    let rows = &result.sections;
    assert_eq!(
        rows.iter().map(|r| r.section.0).collect::<Vec<_>>(),
        [1, 0, 0]
    );
    assert!((rows[0].mu_nmm - 189_777_600.).abs() < 1e-5, "{result:?}");
    assert!((rows[1].mu_nmm - 297_853_200.).abs() < 1e-5);
    assert!((rows[2].mu_nmm - 418_813_200.).abs() < 1e-5);
    assert!((result.qmu - 221_305.745_454_545_45).abs() < 1e-6);
}

#[test]
fn weaker_column_end_governs_axial_check_but_shear_is_reference_only() {
    let model = with_sections(false);
    let mut input = demand([480_000., 600_000.], [(108_100_000., 100_000.), (0., 0.)]);
    input.member_section_forces = Some([[-480_000., 100_000., 0., 0., 0., 108_100_000.]; 3]);
    let result = check(&model, input, false);
    let rows = &result.sections;
    assert!((rows[1].qsu_n - 422_333.711_731).abs() < 1e-5);
    assert!(rows[2].qsu_n < rows[1].qsu_n);
    assert!(rows.iter().all(|s| s.shear_reference_only));
    assert!(result.qsu.is_nan() && result.shear_margin.is_nan());
    assert!(
        !result.ok
            && result
                .unchecked_reason
                .as_deref()
                .unwrap()
                .contains("一様な配筋")
    );
    assert!(result.detail.contains("参考Qsu"));
    assert!(rows[2].axial.unwrap().nuc < rows[1].axial.unwrap().nuc);
    assert_eq!(result.axial.unwrap().nuc, rows[2].axial.unwrap().nuc);
}

#[test]
fn recording_a_cutoff_does_not_change_reference_shear_or_make_it_a_failure() {
    use sepika_design_jp::ultimate::{
        RcUltimateBondAxis, RcUltimateBondBar, RcUltimateBondDemand, RcUltimateBondInput,
        RcUltimateBondPlacement, RcUltimateCutoffBarStress,
    };
    let mut model = with_sections(true);
    let mut input = demand([0.; 2], [(58_100_000., 1_000_000.), (0., 0.)]);
    input.member_section_forces =
        Some([-58.1e6, 10e6, 54e6].map(|m| [0., 1_000_000., 0., 0., 0., m]));
    let without = check(&model, input, false);
    input.bond = Some(RcUltimateBondDemand::Single(RcUltimateBondInput {
        bar: RcUltimateBondBar::Cutoff {
            clear_span_mm: 2750.,
            development_length_mm: 1100.,
            unnecessary_distance_mm: 700.,
            stress: RcUltimateCutoffBarStress::FlexuralYield,
        },
        axis: RcUltimateBondAxis::Strong,
        effective_depth_mm: 290.5,
        bar_designation_mm: 19.,
        design_yield_stress_mpa: Some(380.),
        placement: RcUltimateBondPlacement::Other,
        confinement: None,
    }));
    let with = check(&model, input, false);
    let with_bond_check = collect_rc_ultimate_checks(
        &model,
        &[(ElemId(0), input)],
        &UltimateShearOptions::default(),
    )
    .unwrap()
    .remove(0);
    for result in [&without, &with, &with_bond_check] {
        assert!(
            !result.ok && result.unchecked_reason.is_some(),
            "{result:?}"
        );
        assert!(result.qsu.is_nan() && result.shear_margin.is_nan());
        for (section, original) in result.sections.iter().zip(&without.sections) {
            assert!(section.shear_reference_only && section.qsu_n < result.qmu);
            assert_eq!(section.qsu_n, original.qsu_n);
        }
    }
    input.bond = None;
    model.sections[1].shape = model.sections[0].shape.clone();
    model.set_member_end_sections(ElemId(0), [Some(SectionId(1)), None]);
    let uniform = check(&model, input, false);
    assert!(uniform.sections.iter().all(|s| !s.shear_reference_only));
    assert!(uniform.qsu.is_finite() && uniform.shear_margin < 1.);
    assert!(!uniform.ok && uniform.unchecked_reason.is_none());
    model.set_rc_girder_cutoff_lengths(ElemId(0), [[Some(1100.), None], [None; 2], [None; 2]]);
    let specified = check(&model, input, false);
    assert!(specified.qsu.is_nan() && specified.unchecked_reason.is_some());
    assert_eq!(specified.sections[1].qsu_n, uniform.qsu);
}

#[test]
fn nonuniform_column_rebar_keeps_weak_shear_reference_separate_from_axial_failure() {
    let model = with_sections(false);
    let mut input = demand([480_000., 10_000_000.], [(0., 0.), (68_100_000., 100_000.)]);
    input.member_section_forces = Some([[-480_000., 0., 100_000., 0., 68_100_000., 0.]; 3]);
    let result = check(&model, input, true);
    assert!(result.weak_shear_n.is_none() && result.weak_shear_margin.is_none());
    assert!(result
        .sections
        .iter()
        .all(|s| s.weak_qsu_n.is_some() && s.shear_reference_only));
    assert!(!result.ok && result.unchecked_reason.is_none());
    assert!(!result.axial_check.unwrap().unwrap().is_ok());
}
