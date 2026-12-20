#[path = "fixtures/rc_beam_asymmetric_model.rs"]
mod input;

use sepika_core::{
    dof::Dof6Mask,
    ids::ElemId,
    model::Model,
    section_shape::{
        RebarSize::{DiameterMm, Standard},
        SectionShape,
        StandardRebar::{D10, D19},
    },
};
use sepika_design_jp::{
    ultimate::{
        collect_rc_ultimate_checks, MemberDemand, StaticBeamHingeMechanism, UltimateShearOptions,
    },
    CheckKind, CheckOutcome, CheckResult, DesignCheck, DesignCtx, LoadTerm, MemberForcesAt,
    MemberKind, RcDesign,
};
use std::f64::consts::PI;

fn beam_model() -> Model {
    let mut model = input::model(false);
    model.nodes[1].coord[0] = 4000.0;
    model.nodes[1].restraint = Dof6Mask::FIXED;
    model.elements[0].rigid_zone.face_i = Some(0.0);
    model.elements[0].rigid_zone.face_j = Some(0.0);
    model.ultimate_gravity_combination = Some(0);
    model.sections[0] = input::section(350.0, 609.5, 19.0, &[2], &[2]);
    model
}

fn assert_near(actual: f64, expected: f64) {
    assert!(
        (actual - expected).abs() < 1e-9 * expected.abs().max(1.0),
        "actual={actual} expected={expected}",
    );
}

fn checked(outcome: CheckOutcome) -> CheckResult {
    match outcome {
        CheckOutcome::Checked(result) => result,
        CheckOutcome::Skipped { reason } => panic!("{reason}"),
    }
}

fn ratio(result: &CheckResult, kind: CheckKind) -> f64 {
    result
        .components
        .iter()
        .find(|c| c.kind == kind)
        .unwrap()
        .ratio
}

#[test]
fn beam_ultimate_reference_mu_uses_nominal_main_bar_area() {
    let mut model = beam_model();
    let static_demand = MemberDemand {
        mz: -10e6,
        static_beam_hinge_mechanism: Some(StaticBeamHingeMechanism::ITopJBottom),
        q_long: Some(560_400.0),
        ..Default::default()
    };
    let total_demand = MemberDemand {
        min_axial_for_shear_n: Some(0.0),
        ..MemberDemand::from_pushover(0.0, -10e6, 0.0, 580_000.0, 0.0, 0.0)
    };
    let opts = UltimateShearOptions {
        include_bond: false,
        ..Default::default()
    };
    for (main, shear, mu) in [
        (DiameterMm(19.0), DiameterMm(10.0), 96_839_240.117_732),
        (Standard(D19), DiameterMm(10.0), 97_854_075.0),
        (Standard(D19), Standard(D10), 97_854_075.0),
    ] {
        let Some(SectionShape::RcBeamRect { rebar, .. }) = model.sections[0].shape.as_mut() else {
            unreachable!()
        };
        // 公称面積・周長の影響を分離し、いずれの配筋でもd=550 mm。
        rebar.cover = match (main, shear) {
            (Standard(D19), Standard(D10)) => 37.5,
            (Standard(D19), _) => 38.5,
            _ => 40.,
        };
        rebar.main_dia = main;
        rebar.stirrup.dia = shear;
        for demand in [static_demand, total_demand] {
            let result =
                &collect_rc_ultimate_checks(&model, &[(ElemId(0), demand)], &opts).unwrap()[0];
            assert_near(result.mu, mu);
            assert_eq!(result.qsu.is_finite(), demand.shear.is_some());
            if let Some(shear) = demand.shear {
                assert!(result.unchecked_reason.is_none(), "{result:?}");
                assert_near(result.qmu, shear);
                assert!(!result.ok, "{result:?}");
            } else {
                assert!(!result.ok && result.qmu.is_nan(), "{result:?}");
                assert!(result
                    .unchecked_reason
                    .as_deref()
                    .unwrap()
                    .contains("ultimate_beam_hinge_shear_upper_bound_unverified:"));
            }
        }
    }
}

fn beam_forces() -> MemberForcesAt {
    MemberForcesAt::from_components(
        0.0,
        [
            Some(0.0),
            Some(20_000.0),
            Some(0.0),
            Some(0.0),
            Some(0.0),
            Some(-30e6),
        ],
    )
    .unwrap()
}

fn beam_ctx(model: &Model) -> DesignCtx {
    DesignCtx {
        rebar_material: Some(model.materials[1].clone()),
        shear_rebar_material: Some(model.materials[1].clone()),
        length: 4000.0,
        clear_length: Some(4000.0),
        ..Default::default()
    }
}

#[test]
fn average_bond_uses_the_steel_area_for_tension_stress() {
    let mut model = beam_model();
    let ctx = beam_ctx(&model);
    let short_ctx = DesignCtx {
        term: LoadTerm::Short,
        ..beam_ctx(&model)
    };
    let forces = beam_forces();
    let mut ratios = Vec::new();
    for (main, shear) in [
        (DiameterMm(19.0), DiameterMm(10.0)),
        (Standard(D19), Standard(D10)),
    ] {
        let sec = &mut model.sections[0];
        let Some(SectionShape::RcBeamRect { rebar, .. }) = sec.shape.as_mut() else {
            unreachable!()
        };
        // 公称面積・周長の影響を分離し、いずれの配筋でもd=550 mm。
        rebar.cover = match (main, shear) {
            (Standard(D19), Standard(D10)) => 37.5,
            (Standard(D19), _) => 38.5,
            _ => 40.,
        };
        rebar.main_dia = main;
        rebar.stirrup.dia = shear;
        let long = checked(RcDesign.check(&forces, sec, &model.materials[0], &ctx));
        let short = checked(RcDesign.check(&forces, sec, &model.materials[0], &short_ctx));
        let long_ratio = ratio(&long, CheckKind::Bond);
        let short_ratio = ratio(&short, CheckKind::Bond);
        assert!(long_ratio > 0.0);
        assert_near(short_ratio * 1.5, long_ratio);
        ratios.push(long_ratio);
    }
    assert!(ratios[0] > ratios[1]);
}

#[test]
fn rc_beam_bending_and_shear_use_nominal_areas() {
    let mut model = beam_model();
    let ctx = beam_ctx(&model);
    let cracking_ctx = DesignCtx {
        rc_beam_allows_long_shear_cracking: true,
        ..beam_ctx(&model)
    };
    let forces = beam_forces();

    let j = 481.25;
    let fc_shear = 0.73;
    let alpha = 4.0 / (1.0 + 30e6 / (20_000.0 * 550.0));

    for (main, shear, at, aw) in [
        (
            DiameterMm(19.0),
            DiameterMm(10.0),
            2.0 * PI * 9.5_f64.powi(2),
            2.0 * PI * 25.0,
        ),
        (Standard(D19), Standard(D10), 573.0, 142.66),
    ] {
        let sec = &mut model.sections[0];
        let Some(SectionShape::RcBeamRect { rebar, .. }) = sec.shape.as_mut() else {
            unreachable!()
        };
        // 公称面積・周長の影響を分離し、いずれの配筋でもd=550 mm。
        rebar.cover = match (main, shear) {
            (Standard(D19), Standard(D10)) => 37.5,
            (Standard(D19), _) => 38.5,
            _ => 40.,
        };
        rebar.main_dia = main;
        rebar.stirrup.dia = shear;
        let pw = aw / 35_000.0;
        let rc_ma = at * 215.0 * j;
        let rc = checked(RcDesign.check(&forces, sec, &model.materials[0], &ctx));
        assert_near(ratio(&rc, CheckKind::Bending), 30e6 / rc_ma);
        assert_near(
            ratio(&rc, CheckKind::Shear),
            20_000.0 / (350.0 * j * alpha * fc_shear),
        );
        let cracked = checked(RcDesign.check(&forces, sec, &model.materials[0], &cracking_ctx));
        assert_near(
            ratio(&cracked, CheckKind::Shear),
            20_000.0 / (350.0 * j * (alpha * fc_shear + 97.5 * (pw - 0.002))),
        );
    }
}

#[test]
fn rc_column_axial_checks_use_nominal_area_for_all_main_bars() {
    let mut model = beam_model();
    let Some(SectionShape::RcBeamRect { rebar, .. }) = model.sections[0].shape.as_ref() else {
        unreachable!()
    };
    let section = SectionShape::RcColumnCircle {
        d: 600.0,
        rebar: sepika_core::section_shape::RcCircleColumnRebar {
            main_dia: Standard(D19),
            count: 8,
            cover: 40.0,
            hoop: sepika_core::section_shape::CircleColumnHoop {
                kind: sepika_core::section_shape::CircleColumnHoopKind::Other,
                dia: rebar.stirrup.dia,
                pitch: 100.0,
            },
        },
    };
    let old_section = &model.sections[0];
    let mut column = section.to_section(old_section.id, old_section.name.clone());
    column.frame_use = column.rc_frame_use();
    column.material = old_section.material;
    column.rebar_material = old_section.rebar_material;
    column.shear_rebar_material = old_section.shear_rebar_material;
    model.sections[0] = column;
    let mut ctx = beam_ctx(&model);
    ctx.kind = MemberKind::Column;
    let forces = MemberForcesAt::from_local(
        beam_forces().position(),
        [200_000.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    )
    .unwrap();
    let result = checked(RcDesign.check(&forces, &model.sections[0], &model.materials[0], &ctx));
    assert_near(
        ratio(&result, CheckKind::AxialBending),
        200_000.0 / (8.0 * 286.5 * 215.0),
    );

    let demand = MemberDemand {
        rc_column_axial_range_n: Some([-200_000.0; 2]),
        ..MemberDemand::from_pushover(-200_000.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    };
    let result = &collect_rc_ultimate_checks(
        &model,
        &[(ElemId(0), demand)],
        &UltimateShearOptions::default(),
    )
    .unwrap()[0];
    let axial = result.axial_check.as_ref().unwrap().as_ref().unwrap();
    assert_near(axial.capacity.nut, -8.0 * 286.5 * 379.5);
    assert_eq!(axial.tension_n, -200_000.0);
}

#[test]
fn standard_deformed_size_with_round_bar_grade_is_not_checked() {
    let mut model = beam_model();
    let mut shear = model.materials[1].clone();
    shear.id = sepika_core::ids::MaterialId(model.materials.len() as u32);
    model.sections[0].shear_rebar_material = Some(shear.id);
    model.materials.push(shear);
    model.materials[1].name = "SR235".into();
    model.materials[1].fy = Some(235.0);
    let ctx = beam_ctx(&model);
    let result = RcDesign.check(
        &beam_forces(),
        &model.sections[0],
        &model.materials[0],
        &ctx,
    );
    assert!(
        matches!(&result, CheckOutcome::Skipped { reason } if reason.contains("丸鋼材種") && reason.contains("対象外")),
        "{result:?}"
    );

    let Some(SectionShape::RcBeamRect { rebar, .. }) = model.sections[0].shape.as_mut() else {
        unreachable!()
    };
    rebar.main_dia = Standard(D19);
    let result = RcDesign.check(
        &beam_forces(),
        &model.sections[0],
        &model.materials[0],
        &ctx,
    );
    assert!(
        matches!(result, CheckOutcome::Skipped { reason } if reason.contains("D19") && reason.contains("SR235"))
    );
    let demand = MemberDemand {
        min_axial_for_shear_n: Some(0.0),
        ..MemberDemand::from_pushover(0.0, -10e6, 0.0, 580_000.0, 0.0, 0.0)
    };
    let error = collect_rc_ultimate_checks(
        &model,
        &[(ElemId(0), demand)],
        &UltimateShearOptions::default(),
    )
    .unwrap_err();
    assert!(error.contains("D19") && error.contains("SR235"), "{error}");
}
