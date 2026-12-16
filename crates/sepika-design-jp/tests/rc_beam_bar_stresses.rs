#[path = "fixtures/rc_beam_asymmetric_model.rs"]
mod asymmetric;
#[allow(dead_code)]
#[path = "fixtures/rc_beam_qd1_model.rs"]
mod input;

use approx::assert_abs_diff_eq;
use sepika_core::ids::{ElemId, LoadCaseId, NodeId};
use sepika_core::model::{
    LoadCase, LoadCaseKind, LoadCombination, MemberLoad, MemberLoadKind, Model, NodalLoad,
};
use sepika_design_jp::rc::rc_beam_bar_stresses;
use sepika_design_jp::ultimate::rc_beam_bond_stresses;
use sepika_design_jp::MemberForcesAt;
use sepika_solver::statics::analysis::Analysis;

fn frame() -> Model {
    let mut m = input::model();
    input::add_columns_at_outer_nodes(&mut m, [0., 1., 0.]);
    m.sections[1].rebar_material = m.sections[0].rebar_material;
    m.sections[1].shear_rebar_material = m.sections[0].shear_rebar_material;
    m.load_cases[0].nodal.clear();
    m.load_cases[0].member.push(MemberLoad::manual(
        ElemId(0),
        [0., 0., -1.],
        MemberLoadKind::Distributed {
            a: 0.,
            b: 4500.,
            w1: 10.,
            w2: 10.,
        },
    ));
    m.load_cases.push(LoadCase {
        origin: Default::default(),
        id: LoadCaseId(2),
        name: "E".into(),
        kind: LoadCaseKind::Seismic,
        nodal: [NodeId(0), NodeId(1)]
            .map(|id| NodalLoad::manual(id, [20000., 0., 0., 0., 0., 0.]))
            .to_vec(),
        member: vec![],
    });
    m.ultimate_gravity_combination = Some(0);
    m.validate().unwrap();
    m
}

fn seismic(factor: f64) -> LoadCombination {
    LoadCombination {
        id: sepika_core::ids::LoadCombinationId(0),
        display_only: false,
        name: "地震".into(),
        terms: vec![(LoadCaseId(2), factor)],
    }
}

#[test]
fn signed_stresses_keep_bar_identity_when_tension_reverses() {
    let m = input::model();
    let shape = m.sections[0].shape.as_ref().unwrap();
    // 幅350、せい600、上端2-D19、下端4-D19。換算断面の独立計算値。
    for (n, mz, top, bottom) in [
        (0., -6_454_602.520523443, 22.229545523, -3.666353787),
        (0., 6e6, -3.5789, 10.6263),
        (
            -5733.335592602364,
            -6_454_602.520523443,
            17.504179808,
            -4.283666278,
        ),
        (
            5733.335592602364,
            -6_454_602.520523443,
            27.125228102,
            -2.881829287,
        ),
        (0., 0., 0., 0.),
    ] {
        let forces = MemberForcesAt::from_local(0.5, [n, 0., 0., 0., 0., mz]).unwrap();
        let bars = rc_beam_bar_stresses(shape, 24., &forces).unwrap();
        assert_eq!(bars.len(), 6);
        for (i, bar) in bars.iter().enumerate() {
            assert_eq!(bar.position_mm.y, if i < 2 { 250. } else { -250. });
            assert_abs_diff_eq!(
                bar.stress_mpa,
                if i < 2 { top } else { bottom },
                epsilon = 5e-5
            );
        }
        assert_eq!(bars[0].position_mm.x, -125.);
        assert_eq!(bars[1].position_mm.x, 125.);
    }
}

#[test]
fn unverified_section_conditions_are_not_treated_as_pure_bending() {
    let m = input::model();
    let shape = m.sections[0].shape.as_ref().unwrap();
    for (n, my, mz, fc) in [
        (None, Some(0.), 1e6, 24.),
        (Some(0.), None, 1e6, 24.),
        (Some(0.), Some(1.), 1e6, 24.),
        (Some(0.), Some(0.), 1e6, 61.),
        (Some(-100000.), Some(0.), 0., 24.),
        (Some(100000.), Some(0.), 0., 24.),
    ] {
        let forces =
            MemberForcesAt::from_components(0.5, [n, None, None, None, my, Some(mz)]).unwrap();
        assert!(rc_beam_bar_stresses(shape, fc, &forces).is_err());
    }
}

#[test]
fn seismic_reversal_mirrors_end_stresses_and_preserves_both_tension_rows() {
    let m = frame();
    let a = Analysis::prepare(&m).unwrap();
    let long = a.confirmed_linear_combination(&m.combinations[0]).unwrap();
    for (factor, top, bottom, other) in [
        (0.1_f64, 15.5507, 1.5165, 28.7832),
        (1., -2.0305, 53.7179, 130.2944),
        (1.1, -3.9839, 59.5181, 141.5734),
    ] {
        for sign in [1., -1.] {
            let e = a
                .confirmed_linear_combination(&seismic(sign * factor))
                .unwrap();
            let results = rc_beam_bond_stresses(&long, &e, ElemId(0), 1.5).unwrap();
            assert_eq!(results.len(), 3);
            for (station, expected) in results.iter().zip([250., 2250., 4250.]) {
                assert_abs_diff_eq!(station.position * 4500., expected, epsilon = 1e-10);
            }
            let end = if sign > 0. { 0 } else { 2 };
            let bars = results[end].bars.as_ref().unwrap();
            assert_eq!(bars.len(), 6);
            for (index, bar) in bars.iter().enumerate() {
                let expected = if index < 2 { top } else { bottom };
                assert_abs_diff_eq!(bar.combined_mpa, expected, epsilon = 5e-5);
                assert_eq!(
                    bar.design_tension_mpa(380.).unwrap().is_some(),
                    expected > 0.
                );
            }
            assert_abs_diff_eq!(bars[0].long_term_mpa, 17.50418, epsilon = 1e-5);
            assert!(bars[0].lateral_mpa < 0.);
            let center = results[1].bars.as_ref().unwrap();
            assert_abs_diff_eq!(center[2].combined_mpa, 21.77159, epsilon = 1e-5);
            let opposite = results[2 - end].bars.as_ref().unwrap()[0];
            assert_abs_diff_eq!(opposite.combined_mpa, other, epsilon = 5e-5);
            if factor == 1. {
                assert_eq!(opposite.design_tension_mpa(110.).unwrap(), Some(110.));
                assert!(opposite.design_tension_mpa(90.).is_err());
            }
        }
    }
}

#[test]
fn loads_from_other_models_or_mixed_combinations_are_rejected() {
    let m = frame();
    let copy = m.clone();
    let a = Analysis::prepare(&m).unwrap();
    let gravity = a.confirmed_linear_combination(&m.combinations[0]).unwrap();
    let horizontal = a.confirmed_linear_combination(&seismic(1.)).unwrap();
    let mut combined = m.combinations[0].clone();
    combined.terms.push((LoadCaseId(2), 1.));
    let total = a.confirmed_linear_combination(&combined).unwrap();
    let other = Analysis::prepare(&copy)
        .unwrap()
        .confirmed_linear_combination(&seismic(1.))
        .unwrap();
    for (g, e, factor) in [
        (&gravity, &other, 1.5),
        (&total, &horizontal, 1.5),
        (&gravity, &total, 1.5),
        (&gravity, &horizontal, 1.49),
        (&gravity, &horizontal, f64::NAN),
    ] {
        assert!(rc_beam_bond_stresses(g, e, ElemId(0), factor).is_err());
    }
}

#[test]
fn axial_jump_at_center_keeps_both_end_results() {
    let mut m = frame();
    m.load_cases[0].member.push(MemberLoad::manual(
        ElemId(0),
        [1., 0., 0.],
        MemberLoadKind::Point { a: 2250., p: 1000. },
    ));
    let a = Analysis::prepare(&m).unwrap();
    let gravity = a.confirmed_linear_combination(&m.combinations[0]).unwrap();
    let e = a.confirmed_linear_combination(&seismic(1.)).unwrap();
    let result = rc_beam_bond_stresses(&gravity, &e, ElemId(0), 1.5).unwrap();
    assert!(result[0].bars.is_ok() && result[2].bars.is_ok());
    assert!(result[1].bars.as_ref().unwrap_err().contains("集中荷重"));
}

#[test]
fn asymmetric_faces_keep_the_member_midpoint_even_with_a_vertical_point_load() {
    let mut m = frame();
    m.elements[0].rigid_zone.face_j = Some(400.);
    m.load_cases[0].member.push(MemberLoad::manual(
        ElemId(0),
        [0., 0., -1.],
        MemberLoadKind::Point { a: 2250., p: 1000. },
    ));
    let a = Analysis::prepare(&m).unwrap();
    let gravity = a.confirmed_linear_combination(&m.combinations[0]).unwrap();
    let e = a.confirmed_linear_combination(&seismic(1.)).unwrap();
    let result = rc_beam_bond_stresses(&gravity, &e, ElemId(0), 1.5).unwrap();
    assert_eq!(result.len(), 3);
    assert_eq!(result[1].position, 0.5);
    assert_abs_diff_eq!(result[2].position * 4500., 4100., epsilon = 1e-10);
    assert!(result.iter().all(|station| station.bars.is_ok()));
}

#[test]
fn missing_face_and_multiple_layers_do_not_create_substitute_stations() {
    use sepika_core::section_shape::SectionShape;
    for missing_face in [true, false] {
        let mut m = frame();
        if missing_face {
            m.elements[0].rigid_zone.face_i = None;
        } else {
            let Some(SectionShape::RcBeamRect { rebar, .. }) = m.sections[0].shape.as_mut() else {
                unreachable!()
            };
            rebar.top.push(2);
        }
        let a = Analysis::prepare(&m).unwrap();
        let gravity = a.confirmed_linear_combination(&m.combinations[0]).unwrap();
        let e = a.confirmed_linear_combination(&seismic(1.)).unwrap();
        let reason = rc_beam_bond_stresses(&gravity, &e, ElemId(0), 1.5).unwrap_err();
        assert!(reason.contains(if missing_face {
            "フェース"
        } else {
            "一段"
        }));
    }
}

use sepika_design_jp::ultimate::{
    check_rc_beam_bond_groups, RcBeamBondConditions, RcBeamBondLayout, RcBondAdoption,
    RcUltimateBondConfinement, RcUltimateBondMomentDistribution,
};

fn through_rows() -> RcBeamBondConditions {
    let plane = |count| {
        Some(RcUltimateBondConfinement {
            clear_spacing_mm: 60.,
            minimum_cover_mm: 40.,
            splitting_plane_bar_count: count,
            transverse_rebar: None,
        })
    };
    RcBeamBondConditions {
        yield_mpa: 380.,
        lateral_factor: 1.5,
        distribution: RcUltimateBondMomentDistribution::NearAntisymmetric,
        representative: true,
        layouts: std::array::from_fn(|_| [RcBeamBondLayout::Through, RcBeamBondLayout::Through]),
        planes: [[plane(2), plane(4)]; 3],
    }
}

#[test]
fn both_tension_rows_and_both_signs_reach_the_minimum_margin() {
    let m = frame();
    let a = Analysis::prepare(&m).unwrap();
    let l = a.confirmed_linear_combination(&m.combinations[0]).unwrap();
    for sign in [-1., 1.] {
        let e = a
            .confirmed_linear_combination(&seismic(sign * 0.1))
            .unwrap();
        let report = check_rc_beam_bond_groups(&l, &e, ElemId(0), &through_rows()).unwrap();
        assert!(
            matches!(report.summary.bond_adoption(), RcBondAdoption::Confirmed),
            "{report:?}"
        );
        let end = if sign > 0. { "i端" } else { "j端" };
        for side in ["上", "下"] {
            assert!(
                report
                    .details
                    .iter()
                    .any(|s| s.starts_with(&format!("{end} {side}端筋 通し筋"))),
                "{report:?}"
            );
        }
        // 他端上端筋の σd=28.7832、内法4000、有効せい550、D19。
        assert_abs_diff_eq!(
            report.summary.controlling_stress().unwrap().demand_mpa,
            0.079258,
            epsilon = 0.000002
        );
        assert_eq!(report.summary.development_length_ok(), None);
    }
}

#[test]
fn cutoff_length_is_independent_of_plane_stress_and_other_rows() {
    let m = frame();
    let a = Analysis::prepare(&m).unwrap();
    let l = a.confirmed_linear_combination(&m.combinations[0]).unwrap();
    let e = a.confirmed_linear_combination(&seismic(0.1)).unwrap();
    let run =
        |input: &RcBeamBondConditions| check_rc_beam_bond_groups(&l, &e, ElemId(0), input).unwrap();
    let mut input = through_rows();
    let mixed = |development_mm| RcBeamBondLayout::Mixed {
        cutoff: vec![1],
        toward_j: true,
        unnecessary_mm: 50.,
        development_mm,
        common_plane: true,
        lengths_confirmed: true,
    };
    input.layouts[0][0] = mixed(600.);
    let report = run(&input);
    assert_eq!(
        report.summary.development_length_ok(),
        Some(true),
        "{report:?}"
    );
    assert!(report.details.iter().any(|s| s.contains("通し筋 [2]")));
    assert_abs_diff_eq!(
        report.summary.controlling_stress().unwrap().demand_mpa,
        1.47732,
        epsilon = 0.00001
    );
    use sepika_design_jp::ultimate::{
        collect_rc_ultimate_checks, MemberDemand, RcUltimateBondDemand, UltimateShearOptions,
    };
    let checks = |summary| {
        let demands = m
            .elements
            .iter()
            .map(|elem| {
                (
                    elem.id,
                    MemberDemand {
                        min_axial_for_shear_n: Some(0.),
                        bond: (elem.id == ElemId(0))
                            .then_some(RcUltimateBondDemand::BeamGroups(summary)),
                        ..MemberDemand::from_pushover(0., 49.5e6, 0., 10_000., 0., 0.)
                    },
                )
            })
            .collect::<Vec<_>>();
        collect_rc_ultimate_checks(&m, &demands, &UltimateShearOptions::default())
            .unwrap()
            .into_iter()
            .find(|c| c.elem == ElemId(0))
            .unwrap()
    };
    let check = checks(report.summary);
    assert_eq!(
        check.bond_margin,
        report.summary.controlling_stress().unwrap().margin()
    );
    assert_eq!(check.bond_development_length_ok, Some(true));
    assert!(check.qsu.is_nan(), "{check:?}");
    assert_eq!(check.bond_adoption(), report.summary.bond_adoption());
    input.planes[0][0] = None;
    input.layouts[1][1] = RcBeamBondLayout::Unconfirmed;
    assert!(matches!(
        run(&input).summary.bond_adoption(),
        RcBondAdoption::Pending(_)
    ));
    input.layouts[0][0] = mixed(599.9);
    input.yield_mpa = 0.;
    let report = run(&input);
    assert_eq!(
        report.summary.development_length_ok(),
        Some(false),
        "{report:?}"
    );
    assert!(matches!(
        report.summary.bond_adoption(),
        RcBondAdoption::Failed(_)
    ));
    let check = checks(report.summary);
    assert_eq!(check.bond_development_length_ok, Some(false));
    assert!(matches!(check.bond_adoption(), RcBondAdoption::Failed(_)));
    input.layouts[0][0] = mixed(4001.);
    assert_eq!(run(&input).summary.development_length_ok(), None);
}
