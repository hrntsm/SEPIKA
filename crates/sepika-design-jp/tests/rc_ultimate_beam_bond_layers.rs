#[path = "fixtures/rc_beam_asymmetric_model.rs"]
mod beam;

use approx::assert_abs_diff_eq;
use sepika_core::model::Model;
use sepika_core::section_shape::{RebarSize, SectionShape, StandardRebar};
use sepika_design_jp::ultimate::{
    collect_rc_ultimate_checks, MemberDemand, RcBondAdoption, RcUltimateBeamBondLayer,
    RcUltimateBeamBondTensionSide::{Bottom, Top},
    RcUltimateBeamThroughBond, RcUltimateBondAxis, RcUltimateBondBar, RcUltimateBondConfinement,
    RcUltimateBondDemand, RcUltimateBondInput, RcUltimateBondPlacement,
    RcUltimateBondTransverseRebar,
    RcUltimateThroughBarYield::{BothEnds, OneEndWithOtherElastic, Unverified},
    StaticBeamHingeMechanism, UltimateCheck, UltimateShearOptions,
};
use sepika_design_jp::ultimate::{
    collect_rc_ultimate_checks_with_cutoffs, RcBeamCutoffBond, RcBondIntersection,
    RcSecondLayerBar::{Cutoff, Through, Unconfirmed},
    RcSecondLayerCutoff,
};

fn model(depth_mm: f64, counts: &[u32]) -> Model {
    let mut m = beam::model(false);
    m.ultimate_gravity_combination = Some(0);
    m.nodes[1].coord[0] = 2000.;
    m.elements[0].rigid_zone.face_i = Some(100.);
    m.elements[0].rigid_zone.face_j = Some(100.);
    m.elements[0].local_axis.ref_vector = [0., 0., 1.];
    let mut s = beam::section(460., depth_mm, 19., counts, counts);
    let Some(SectionShape::RcBeamRect { rebar, .. }) = s.shape.as_mut() else {
        unreachable!()
    };
    rebar.main_dia = RebarSize::Standard(StandardRebar::D19);
    rebar.cover = 37.5;
    rebar.stirrup.dia = RebarSize::Standard(StandardRebar::D10);
    m.sections[0] = s;
    m.validate().unwrap();
    m
}

fn layer(
    count: u32,
    center_from_edge_mm: f64,
    clear_spacing_mm: f64,
) -> Option<RcUltimateBeamBondLayer> {
    Some(RcUltimateBeamBondLayer {
        bar_count: count,
        center_from_edge_mm,
        confinement: RcUltimateBondConfinement {
            clear_spacing_mm,
            minimum_cover_mm: 49.95,
            splitting_plane_bar_count: count,
            transverse_rebar: None,
        },
    })
}

fn input() -> RcUltimateBeamThroughBond {
    RcUltimateBeamThroughBond {
        distance_from_i_face_mm: 0.,
        mz_nmm: 49.5e6,
        tension_side: Bottom,
        yielding: BothEnds,
        clear_span_mm: 1800.,
        effective_depth_mm: 263.5,
        bar_designation_mm: 19.,
        design_yield_stress_mpa: 380.,
        layers: [layer(2, 59.5, 321.9), layer(2, 113.5, 321.9)],
        represents_all_bond_checks: true,
    }
}

fn check(m: &Model, b: RcUltimateBeamThroughBond) -> UltimateCheck {
    check_demand(
        m,
        MemberDemand {
            bond: Some(RcUltimateBondDemand::BeamThroughLayers(b)),
            min_axial_for_shear_n: Some(0.),
            ..MemberDemand::from_pushover(0., b.mz_nmm, 0., 10000., 0., 0.)
        },
    )
}

fn check_demand(m: &Model, demand: MemberDemand) -> UltimateCheck {
    collect_rc_ultimate_checks(
        m,
        &[(m.elements[0].id, demand)],
        &UltimateShearOptions::default(),
    )
    .unwrap()
    .remove(0)
}

#[test]
fn second_layer_cutoff_uses_the_longer_verified_distance_and_keeps_both_sources() {
    let (m, mut input) = cutoff_case();
    let result = cutoff_check(&m, &input);
    assert_eq!(
        result.bond_adoption(),
        RcBondAdoption::Confirmed,
        "{result:?}"
    );
    assert_abs_diff_eq!(result.bond_margin, 1.159895, epsilon = 5e-7);
    assert!(result.qsu.is_nan() && !result.bond_cutoff_absent);
    assert!(result.detail.contains("外周側"));
    assert!(result.diagnostics().iter().any(|d| d.code == "D07033"
        && d.target == Some(sepika_core::diagnostic::DiagTarget::Member(result.elem))));
    input.second_layer.intersections[1] = Some(RcBondIntersection {
        position_mm: 600.,
        allowable_kn_m: 60.,
        moment_kn_m: 60.,
        reference: "照査表 M-2".into(),
        same_conditions: true,
    });
    let result = cutoff_check(&m, &input);
    assert!(matches!(result.bond_adoption(), RcBondAdoption::Failed(_)));
    assert_abs_diff_eq!(result.bond_margin, 0.970421, epsilon = 5e-7);
    let layers = result.beam_through_bond.unwrap();
    assert_abs_diff_eq!(
        layers.layers[0].stress.unwrap().demand_mpa,
        2.349496,
        epsilon = 5e-7
    );
    let c = layers.cutoff.unwrap();
    assert_eq!(
        (
            c.area_ratio_mm,
            c.distribution_mm,
            c.adopted_mm,
            c.required_mm
        ),
        (300., Some(600.), 600., 863.5)
    );
    assert_abs_diff_eq!(
        c.inner_through.unwrap().unwrap().demand_mpa,
        1.762122,
        epsilon = 5e-7
    );
    assert_abs_diff_eq!(
        c.cutoffs[0].stress.unwrap().demand_mpa,
        1.445542,
        epsilon = 5e-7
    );
    input.section.distance_from_i_face_mm = 2400.;
    input.second_layer.toward_j = Some(false);
    input.second_layer.intersections.swap(0, 1);
    input.second_layer.intersections[0]
        .as_mut()
        .unwrap()
        .position_mm = 2200.;
    let result = cutoff_check(&m, &input);
    let c = result.beam_through_bond.unwrap().cutoff.unwrap();
    assert_eq!((c.distribution_mm, c.adopted_mm), (Some(200.), 300.));
}

fn cutoff_case() -> (Model, RcBeamCutoffBond) {
    let mut m = model(350., &[2, 2]);
    m.nodes[1].coord[0] = 2600.;
    let section = RcUltimateBeamThroughBond {
        clear_span_mm: 2400.,
        mz_nmm: 80e6,
        ..input()
    };
    (
        m,
        RcBeamCutoffBond {
            section,
            second_layer: RcSecondLayerCutoff {
                bars: vec![Cutoff { length_mm: 1200. }, Through],
                single_stage_confirmed: true,
                toward_j: Some(true),
                common_plane_confirmed: true,
                intersections: [None, None],
            },
        },
    )
}

fn cutoff_check(m: &Model, input: &RcBeamCutoffBond) -> UltimateCheck {
    let id = m.elements[0].id;
    let demand = MemberDemand {
        min_axial_for_shear_n: Some(0.),
        ..MemberDemand::from_pushover(0., input.section.mz_nmm, 0., 10000., 0., 0.)
    };
    collect_rc_ultimate_checks_with_cutoffs(
        m,
        &[(id, demand)],
        &UltimateShearOptions::default(),
        &[(id, input.clone())].into(),
    )
    .unwrap()
    .remove(0)
}

#[test]
fn second_layer_cutoff_at_the_center_uses_all_tension_bars_and_the_top_moment_sign() {
    let mut m = model(350., &[2, 3]);
    m.nodes[1].coord[0] = 2600.;
    let (_, mut bond) = cutoff_case();
    bond.section.tension_side = Top;
    bond.section.mz_nmm = -80e6;
    bond.section.effective_depth_mm = 258.1;
    bond.section.layers[1] = layer(3, 113.5, 151.4);
    bond.second_layer.bars = vec![Through, Cutoff { length_mm: 1200. }, Through];
    bond.second_layer.intersections[1] = Some(RcBondIntersection {
        position_mm: 240.,
        allowable_kn_m: 60.,
        moment_kn_m: -60.,
        reference: "上端M-3".into(),
        same_conditions: true,
    });
    let check = cutoff_check(&m, &bond);
    let c = check
        .beam_through_bond
        .as_ref()
        .unwrap_or_else(|| panic!("{check:?}"))
        .cutoff
        .as_ref()
        .unwrap();
    assert_eq!(
        (c.area_ratio_mm, c.distribution_mm, c.adopted_mm),
        (240., Some(240.), 240.)
    );
    assert_eq!(c.cutoffs[0].number, 2);
    assert!(!c.outer_cutoff && !check.detail.contains("外周側"));
    assert!(!check.diagnostics().iter().any(|d| d.code == "D07033"));
    assert_abs_diff_eq!(
        c.cutoffs[0].stress.unwrap().demand_mpa,
        1.43725449,
        epsilon = 5e-9
    );
}

#[test]
fn second_layer_cutoff_distinguishes_strength_failure_from_extension_failure() {
    let (m, mut input) = cutoff_case();
    input.second_layer.bars[1] = Cutoff { length_mm: 1200.01 };
    input.second_layer.common_plane_confirmed = false;
    let check = cutoff_check(&m, &input);
    assert!(matches!(check.bond_adoption(), RcBondAdoption::Failed(_)));
    assert_eq!(check.bond_development_length_ok, Some(true));
    assert_abs_diff_eq!(check.bond_margin, 0.887220, epsilon = 5e-7);
    let c = check.beam_through_bond.unwrap().cutoff.unwrap();
    assert!(c.inner_through.is_none() && !c.outer_cutoff);
    assert_eq!((c.cutoffs[0].alpha2, c.cutoffs[1].alpha2), (0.75, 1.));
    input.section.yielding = OneEndWithOtherElastic;
    input.second_layer.bars.fill(Cutoff { length_mm: 1463.5 });
    assert_eq!(
        cutoff_check(&m, &input).bond_adoption(),
        RcBondAdoption::Confirmed
    );
    input.second_layer.bars[0] = Cutoff { length_mm: 1463.49 };
    let check = cutoff_check(&m, &input);
    assert!(check.bond_margin > 1.);
    assert_eq!(check.bond_development_length_ok, Some(false));
    assert!(matches!(check.bond_adoption(), RcBondAdoption::Failed(_)));
    input.section.layers = [None, None];
    let check = cutoff_check(&m, &input);
    assert!(
        check.bond_stress.is_none() && matches!(check.bond_adoption(), RcBondAdoption::Failed(_))
    );
}

#[test]
fn second_layer_cutoff_does_not_credit_an_unverified_common_plane_or_discard_short_bars() {
    let (m, mut input) = cutoff_case();
    input.section.yielding = OneEndWithOtherElastic;
    input.second_layer.common_plane_confirmed = false;
    let result = cutoff_check(&m, &input);
    assert!(matches!(result.bond_adoption(), RcBondAdoption::Pending(_)));
    let layers = result.beam_through_bond.unwrap();
    assert!(layers.layers[0].stress.is_ok());
    let c = layers.cutoff.unwrap();
    assert!(c.inner_through.unwrap().is_err() && c.cutoffs[0].stress.is_err());
    input.second_layer.bars[0] = Cutoff { length_mm: 863.49 };
    let result = cutoff_check(&m, &input);
    assert!(matches!(result.bond_adoption(), RcBondAdoption::Failed(_)));
    assert_eq!(result.bond_development_length_ok, Some(false));
    input.second_layer.bars[0] = Cutoff { length_mm: 1200. };
    input.second_layer.common_plane_confirmed = true;
    input.section.represents_all_bond_checks = false;
    assert!(matches!(
        cutoff_check(&m, &input).bond_adoption(),
        RcBondAdoption::Pending(_)
    ));
}

#[test]
fn second_layer_cutoff_rejects_mismatched_lengths_or_evidence() {
    let (m, input) = cutoff_case();
    let invalid = |layout: &RcSecondLayerCutoff| {
        assert!(input
            .section
            .check_member_with_layout(&m, m.elements[0].id, Some(layout))
            .is_err())
    };
    let mut layout = input.second_layer.clone();
    layout.single_stage_confirmed = false;
    invalid(&layout);
    layout.single_stage_confirmed = true;
    layout.toward_j = Some(false);
    invalid(&layout);
    layout.toward_j = Some(true);
    for bar in [
        Unconfirmed,
        Through,
        Cutoff { length_mm: 2400.01 },
        Cutoff {
            length_mm: f64::NAN,
        },
    ] {
        layout.bars[0] = bar;
        invalid(&layout);
    }
    layout.bars.pop();
    layout.bars[0] = Cutoff { length_mm: 1200. };
    invalid(&layout);
    layout.bars.push(Through);
    for (same_conditions, reference, moment_kn_m, position_mm) in [
        (false, "M", 60., 600.),
        (true, " ", 60., 600.),
        (true, "M", 59., 600.),
        (true, "M", -60., 600.),
        (true, "M", 60., 2401.),
    ] {
        layout.intersections[1] = Some(RcBondIntersection {
            same_conditions,
            reference: reference.into(),
            moment_kn_m,
            position_mm,
            allowable_kn_m: 60.,
        });
        invalid(&layout);
    }
}

#[test]
fn a_single_row_cannot_certify_a_beam_with_second_layer_cutoffs() {
    use sepika_core::rc_rebar_geom::RectEdge;
    use sepika_design_jp::ultimate::{RcUltimateBondRow, RcUltimateCutoffBarStress};

    let m = model(350., &[2, 2]);
    let through = RcUltimateBondInput {
        bar: RcUltimateBondBar::Through {
            clear_span_mm: 1800.,
            cutoff_unnecessary_distance_mm: Some(225.),
            yielding: BothEnds,
        },
        axis: RcUltimateBondAxis::Strong,
        bar_designation_mm: 19.,
        effective_depth_mm: 263.5,
        design_yield_stress_mpa: Some(380.),
        placement: RcUltimateBondPlacement::Other,
        confinement: Some(input().layers[1].unwrap().confinement),
    };
    let cutoff = RcUltimateBondInput {
        bar: RcUltimateBondBar::Cutoff {
            clear_span_mm: 1800.,
            development_length_mm: 900.,
            unnecessary_distance_mm: 225.,
            stress: RcUltimateCutoffBarStress::FlexuralYield,
        },
        ..through
    };
    for demand in [
        RcUltimateBondDemand::Single(cutoff),
        RcUltimateBondDemand::ThroughAndCutoff {
            through,
            cutoff,
            row: RcUltimateBondRow::from_detail(RectEdge::Bottom, 0., true, &[1], &[2], true),
        },
    ] {
        let result = check_demand(
            &m,
            MemberDemand {
                bond: Some(demand),
                min_axial_for_shear_n: Some(0.),
                ..MemberDemand::from_pushover(0., 49.5e6, 0., 10000., 0., 0.)
            },
        );
        assert!(
            matches!(result.bond_adoption(), RcBondAdoption::Pending(_)),
            "{result:?}"
        );
        assert!(result.bond_stress.is_none() && !result.bond_cutoff_absent);
        assert!(result.bond_unchecked_reason.unwrap().contains("一段配筋"));
    }
}

#[test]
fn same_four_bars_can_fail_only_in_the_inner_layer_with_both_ends_yielding() {
    let one = model(350., &[4]);
    let two = model(350., &[2, 2]);
    for (yielding, single, outer, inner, margin) in [
        (BothEnds, 2.391520, 2.349496, 1.762122, 0.970421),
        (
            OneEndWithOtherElastic,
            1.195760,
            1.174748,
            1.174748,
            1.455632,
        ),
    ] {
        let b = RcUltimateBeamThroughBond {
            yielding,
            ..input()
        };
        let result = check(
            &one,
            RcUltimateBeamThroughBond {
                layers: [layer(4, 59.5, 94.56666666666666), None],
                effective_depth_mm: 290.5,
                ..b
            },
        );
        assert_eq!(result.bond_adoption(), RcBondAdoption::Confirmed);
        let s = result.bond_stress.unwrap();
        assert_abs_diff_eq!(s.demand_mpa, single, epsilon = 5e-7);
        assert_abs_diff_eq!(s.capacity_mpa, 2.839737, epsilon = 5e-7);
        let result = check(&two, b);
        let layers = result.beam_through_bond.as_ref().unwrap();
        assert_eq!(layers.controlling_layer().unwrap().0, 2);
        let a = layers.layers[0].stress.unwrap();
        let i = layers.layers[1].stress.unwrap();
        assert_abs_diff_eq!(a.demand_mpa, outer, epsilon = 5e-7);
        assert_abs_diff_eq!(i.demand_mpa, inner, epsilon = 5e-7);
        assert_abs_diff_eq!(a.capacity_mpa, 2.85, epsilon = 1e-12);
        assert_abs_diff_eq!(i.capacity_mpa, 1.71, epsilon = 1e-12);
        assert_abs_diff_eq!(result.bond_margin, margin, epsilon = 5e-7);
        assert!(result.bond_cutoff_absent && result.bond_development_length_ok.is_none());
        if matches!(yielding, BothEnds) {
            assert!(matches!(result.bond_adoption(), RcBondAdoption::Failed(_)));
            assert!(!result.ok && result.unchecked_reason.is_none());
        } else {
            assert_eq!(result.bond_adoption(), RcBondAdoption::Confirmed);
        }
    }
}

#[test]
fn each_layer_uses_its_own_casting_height_including_exactly_300_mm() {
    for (depth, outer_capacity) in [(359.49, 2.85), (359.5, 2.28)] {
        let result = check(
            &model(depth, &[2, 2]),
            RcUltimateBeamThroughBond {
                tension_side: Top,
                mz_nmm: -49.5e6,
                effective_depth_mm: depth - 86.5,
                ..input()
            },
        );
        let layers = result.beam_through_bond.unwrap().layers;
        assert_abs_diff_eq!(
            layers[0].stress.unwrap().capacity_mpa,
            outer_capacity,
            epsilon = 1e-12
        );
        assert!(matches!(
            layers[1].placement,
            RcUltimateBondPlacement::Other
        ));
        assert_abs_diff_eq!(
            layers[1].stress.unwrap().capacity_mpa,
            1.71,
            epsilon = 1e-12
        );
    }
}

#[test]
fn transverse_rebar_on_the_inner_plane_switches_the_controlling_layer() {
    let m = model(350., &[2, 2]);
    let mut b = input();
    b.layers[1].as_mut().unwrap().confinement.transverse_rebar =
        Some(RcUltimateBondTransverseRebar {
            area_mm2: 142.66,
            spacing_mm: 100.,
        });
    let result = check(&m, b);
    assert_eq!(result.bond_adoption(), RcBondAdoption::Confirmed);
    let checks = result.beam_through_bond.unwrap();
    assert_eq!(checks.controlling_layer().unwrap().0, 1);
    assert_abs_diff_eq!(
        checks.layers[1].stress.unwrap().capacity_mpa,
        2.25,
        epsilon = 1e-12
    );
    assert_abs_diff_eq!(result.bond_margin, 1.213026, epsilon = 5e-7);
}

#[test]
fn incomplete_planes_keep_known_failure_but_cannot_establish_compliance() {
    let m = model(350., &[2, 2]);
    let mut b = input();
    b.layers[0] = None;
    let ng = check(&m, b);
    assert!(ng.bond_unchecked_reason.is_some() && ng.bond_margin < 1.);
    assert!(matches!(ng.bond_adoption(), RcBondAdoption::Failed(_)));
    assert!(!ng.ok && ng.unchecked_reason.is_none());
    let mut b = input();
    b.layers[1] = None;
    let pending = check(&m, b);
    assert!(pending.bond_margin > 1. && !pending.ok);
    assert!(matches!(
        pending.bond_adoption(),
        RcBondAdoption::Pending(_)
    ));
    assert!(pending.beam_through_bond.unwrap().layers[1].stress.is_err());
}

#[test]
fn missing_or_inconsistent_evidence_never_certifies_the_whole_beam() {
    let m = model(350., &[2, 2]);
    let b = RcUltimateBeamThroughBond {
        yielding: OneEndWithOtherElastic,
        ..input()
    };
    let mut inconsistent = b;
    inconsistent.layers.swap(0, 1);
    let result = check(&m, inconsistent);
    assert!(result.bond_stress.is_none());
    assert!(result.bond_unchecked_reason.unwrap().contains("位置"));

    let mut wrong_count = b;
    wrong_count.layers[1].as_mut().unwrap().bar_count = 3;
    let mut nonfinite = b;
    nonfinite.layers[1]
        .as_mut()
        .unwrap()
        .confinement
        .clear_spacing_mm = f64::NAN;
    let mut excessive = b;
    excessive.layers[1]
        .as_mut()
        .unwrap()
        .confinement
        .transverse_rebar = Some(RcUltimateBondTransverseRebar {
        area_mm2: 200.,
        spacing_mm: 100.,
    });
    for example in [wrong_count, nonfinite, excessive] {
        let result = check(&m, example);
        assert!(matches!(result.bond_adoption(), RcBondAdoption::Pending(_)));
        let checks = result.beam_through_bond.unwrap();
        assert_eq!(checks.controlling_layer().unwrap().0, 1);
        assert!(checks.layers[1].stress.is_err());
    }
    let partial = check(
        &m,
        RcUltimateBeamThroughBond {
            represents_all_bond_checks: false,
            ..b
        },
    );
    assert!(partial.bond_margin > 1. && !partial.ok);
    assert!(matches!(
        partial.bond_adoption(),
        RcBondAdoption::Pending(_)
    ));
}

#[test]
fn layer_area_controls_the_common_depth_and_plane_count_controls_confinement() {
    let m = model(350., &[3, 2]);
    let mut b = RcUltimateBeamThroughBond {
        effective_depth_mm: 268.9,
        layers: [layer(3, 59.5, 151.4), layer(2, 113.5, 321.9)],
        ..input()
    };
    let plane = &mut b.layers[1].as_mut().unwrap().confinement;
    plane.splitting_plane_bar_count = 1;
    plane.transverse_rebar = Some(RcUltimateBondTransverseRebar {
        area_mm2: 19.,
        spacing_mm: 100.,
    });
    let result = check(&m, b);
    let checks = result.beam_through_bond.unwrap();
    assert_abs_diff_eq!(
        checks.layers[1].stress.unwrap().capacity_mpa,
        1.926,
        epsilon = 1e-12
    );
    assert_abs_diff_eq!(
        checks.layers[0].stress.unwrap().demand_mpa,
        2.35778199,
        epsilon = 1e-8
    );
}

#[test]
fn the_inner_layer_must_meet_the_limit_without_rounding() {
    let mut m = model(350., &[2, 2]);
    m.nodes[1].coord[0] = 2363.5;
    // L−d = 1900 mm、内側の強度1.71 N/mm²に対応する降伏強度は456 N/mm²。
    for fy in [455.999, 456., 456.001] {
        let result = check(
            &m,
            RcUltimateBeamThroughBond {
                clear_span_mm: 2163.5,
                design_yield_stress_mpa: fy,
                ..input()
            },
        );
        if fy == 456. {
            assert_eq!(result.bond_margin, 1.);
        }
        let inner_detail = result.detail.split_once("2段目 ").unwrap().1;
        assert_eq!(inner_detail.contains("応力度NG"), fy > 456.);
        assert_eq!(
            result.bond_adoption() == RcBondAdoption::Confirmed,
            fy <= 456.
        );
    }
}

#[test]
fn contradictory_demands_and_model_geometry_do_not_produce_a_bond_value() {
    let m = model(350., &[2, 2]);
    for b in [
        RcUltimateBeamThroughBond {
            distance_from_i_face_mm: 1800.1,
            ..input()
        },
        RcUltimateBeamThroughBond {
            tension_side: Top,
            ..input()
        },
        RcUltimateBeamThroughBond {
            yielding: Unverified,
            ..input()
        },
        RcUltimateBeamThroughBond {
            effective_depth_mm: 290.5,
            ..input()
        },
        RcUltimateBeamThroughBond {
            bar_designation_mm: 22.,
            ..input()
        },
        RcUltimateBeamThroughBond {
            clear_span_mm: 2000.,
            ..input()
        },
        RcUltimateBeamThroughBond {
            design_yield_stress_mpa: 344.,
            ..input()
        },
    ] {
        let result = check(&m, b);
        assert!(result.bond_stress.is_none() && result.bond_unchecked_reason.is_some());
    }
    let third = check(&model(450., &[2, 2, 2]), input());
    assert!(third.bond_unchecked_reason.unwrap().contains("二段"));
}

#[test]
fn hinge_evidence_must_agree_with_the_specified_end_and_tension_side() {
    let m = model(350., &[2, 2]);
    let at_end = |distance_from_i_face_mm, yielding| {
        check_demand(
            &m,
            MemberDemand {
                static_beam_hinge_mechanism: Some(StaticBeamHingeMechanism::ITopJBottom),
                bond: Some(RcUltimateBondDemand::BeamThroughLayers(
                    RcUltimateBeamThroughBond {
                        distance_from_i_face_mm,
                        yielding,
                        ..input()
                    },
                )),
                q_long: Some(10000.),
                ..MemberDemand::default()
            },
        )
    };
    for rejected in [at_end(0., BothEnds), at_end(1800., OneEndWithOtherElastic)] {
        assert!(rejected.bond_stress.is_none());
        assert!(rejected.bond_unchecked_reason.unwrap().contains("矛盾"));
    }
    let j = at_end(1800., BothEnds);
    assert!(matches!(j.bond_adoption(), RcBondAdoption::Failed(_)));
}

#[test]
fn slab_assignment_does_not_change_layered_bond_but_inclination_still_blocks_it() {
    use sepika_core::ids::{MaterialId, NodeId, SectionId};
    use sepika_core::model::{FrameSectionUse, SlabPlate};

    let mut m = model(350., &[2, 2]);
    m.nodes[1].coord[2] = 100.;
    let inclined = check(
        &m,
        RcUltimateBeamThroughBond {
            clear_span_mm: 2000_f64.hypot(100.) - 200.,
            ..input()
        },
    );
    assert!(inclined.bond_unchecked_reason.unwrap().contains("傾斜梁"));
    m.nodes[1].coord[2] = 0.;
    let mut slab = SectionShape::RcSlab { thickness: 150. }.to_section(SectionId(1), "S15".into());
    slab.frame_use = Some(FrameSectionUse::Slab);
    slab.material = Some(MaterialId(0));
    m.sections.push(slab);
    for (id, x) in [(2, 2000.), (3, 0.)] {
        let mut node = m.nodes[0].clone();
        node.id = NodeId(id);
        node.coord = [x, 1500., 0.];
        m.nodes.push(node);
    }
    m.add_enclosed_slab_from_nodes(
        &[NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
        SlabPlate {
            section: Some(SectionId(1)),
            ..Default::default()
        },
    );
    m.validate().unwrap();
    use sepika_core::model::PlateAssignment;
    let two = m.sections[0].clone();
    let bare = model(350., &[2, 2]);
    let plain = model(350., &[4]);
    let single = RcUltimateBeamThroughBond {
        effective_depth_mm: 290.5,
        layers: [layer(4, 59.5, 94.56666666666666), None],
        ..input()
    };
    let assigned = m.floor_assignment_regions.regions[0].assignment;
    for assignment in [assigned, PlateAssignment::Unset, PlateAssignment::NoPlate] {
        m.sections[0] = two.clone();
        m.floor_assignment_regions.regions[0].assignment = assignment;
        if assignment.is_unset() {
            m.slabs.clear();
        }
        m.validate().unwrap();
        let through = check(&m, input());
        assert_abs_diff_eq!(through.bond_margin, 0.970421, epsilon = 5e-7);
        assert!(matches!(through.bond_adoption(), RcBondAdoption::Failed(_)));
        let (_, mut cutoff) = cutoff_case();
        cutoff.section = RcUltimateBeamThroughBond {
            yielding: OneEndWithOtherElastic,
            ..input()
        };
        for (second, length, length_ok, confirmed) in [
            (Through, 1400., true, true),
            (Cutoff { length_mm: 1400. }, 1400., true, true),
            (Cutoff { length_mm: 1400. }, 1300., true, false),
            (Cutoff { length_mm: 1400. }, 1163.49, false, false),
        ] {
            cutoff.second_layer.bars = vec![Cutoff { length_mm: length }, second];
            let expected = cutoff_check(&bare, &cutoff);
            let actual = cutoff_check(&m, &cutoff);
            assert_eq!(actual.bond_adoption(), expected.bond_adoption());
            assert_eq!(
                actual.bond_adoption() == RcBondAdoption::Confirmed,
                confirmed
            );
            if length_ok && !confirmed {
                assert_abs_diff_eq!(actual.bond_margin, 0.98194737, epsilon = 5e-8);
            }
            assert_eq!(actual.bond_margin, expected.bond_margin);
            assert_eq!(actual.bond_development_length_ok, Some(length_ok));
            assert_eq!(
                actual.beam_through_bond.unwrap().detail(),
                expected.beam_through_bond.unwrap().detail()
            );
        }
        m.sections[0] = plain.sections[0].clone();
        m.validate().unwrap();
        for (yielding, margin) in [(BothEnds, 1.187419), (OneEndWithOtherElastic, 2.374838)] {
            let bar = RcUltimateBondInput {
                bar: RcUltimateBondBar::Through {
                    clear_span_mm: 1800.,
                    cutoff_unnecessary_distance_mm: None,
                    yielding,
                },
                axis: RcUltimateBondAxis::Strong,
                bar_designation_mm: 19.,
                effective_depth_mm: 290.5,
                design_yield_stress_mpa: Some(380.),
                placement: RcUltimateBondPlacement::Other,
                confinement: Some(single.layers[0].unwrap().confinement),
            };
            let direct = check_demand(
                &m,
                MemberDemand {
                    bond: Some(RcUltimateBondDemand::Single(bar)),
                    min_axial_for_shear_n: Some(0.),
                    ..MemberDemand::from_pushover(0., 49.5e6, 0., 10000., 0., 0.)
                },
            );
            let layered = check(&m, RcUltimateBeamThroughBond { yielding, ..single });
            for result in [direct, layered] {
                assert_abs_diff_eq!(result.bond_margin, margin, epsilon = 5e-7);
                assert_eq!(result.bond_adoption(), RcBondAdoption::Confirmed);
            }
        }
    }
}
