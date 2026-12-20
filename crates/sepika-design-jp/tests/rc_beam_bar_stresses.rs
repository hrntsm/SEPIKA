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
        unnecessary_mm: [None, Some(50.)],
        development_mm: Some(development_mm),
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

fn end_sections(m: &mut Model, top_i: &[u32], top_j: &[u32]) {
    use sepika_core::{ids::SectionId, section_shape::SectionShape};
    let ids = [top_i, top_j].map(|top| {
        let mut section = m.sections[0].clone();
        section.id = SectionId(m.sections.len() as u32);
        let Some(SectionShape::RcBeamRect { rebar, .. }) = &mut section.shape else {
            unreachable!()
        };
        rebar.top = top.to_vec();
        rebar.bottom = vec![2];
        let id = section.id;
        m.sections.push(section);
        Some(id)
    });
    m.set_member_end_sections(ElemId(0), ids);
}

#[test]
fn asymmetric_rebar_at_quarters_and_center_cutoff_use_actual_column_faces() {
    use sepika_design_jp::ultimate::beam_bond_input::BeamSection;
    let mut m = frame();
    end_sections(&mut m, &[3], &[4]);
    m.elements[0].rigid_zone.face_j = Some(400.);
    let read = |x_mm, top| BeamSection::read(&m, ElemId(0), top, x_mm).unwrap();
    // 柱はともに500角。公称フェースによらず実柱面から内法4000。
    for (x_mm, count) in [
        (0., 3),
        (999., 3),
        (1000., 2),
        (3000., 2),
        (3001., 4),
        (4000., 4),
    ] {
        assert_eq!(read(x_mm, true).rows[0].0, count);
    }
    assert_eq!(read(0., true).cutoff_mm, [None, Some(1285.)]);
    assert_eq!(read(3900., false).cutoff_mm, [Some(1185.), None]);
    assert_eq!(read(2000., false).cutoff_mm, [Some(1380.); 2]);
    assert_eq!(read(1700., false).cutoff_mm, [Some(1080.), Some(1680.)]);
    assert_eq!(read(2000., true).cutoff_mm, [None; 2]);

    let mut cantilever = input::model();
    end_sections(&mut cantilever, &[3], &[4]);
    assert_eq!(
        BeamSection::read(&cantilever, ElemId(0), true, 0.)
            .unwrap()
            .cutoff_mm,
        [None; 2]
    );
}

#[test]
fn unequal_column_widths_select_the_clear_midpoint_for_elastic_bar_stresses() {
    use sepika_core::{ids::SectionId, section_shape::SectionShape};
    let mut m = frame();
    let base = &m.sections[1];
    let mut shape = base.shape.clone().unwrap();
    let SectionShape::RcColumnRect { b, d, .. } = &mut shape else {
        unreachable!()
    };
    *b = 800.;
    *d = 800.;
    let mut column = shape.to_section(SectionId(m.sections.len() as u32), "C2".into());
    column.frame_use = base.frame_use;
    column.material = base.material;
    column.rebar_material = base.rebar_material;
    column.shear_rebar_material = base.shear_rebar_material;
    m.elements[2].section = Some(column.id);
    m.sections.push(column);
    end_sections(&mut m, &[3], &[4]);
    let a = Analysis::prepare(&m).unwrap();
    let l = a.confirmed_linear_combination(&m.combinations[0]).unwrap();
    let e = a.confirmed_linear_combination(&seismic(0.1)).unwrap();
    let stations = rc_beam_bond_stresses(&l, &e, ElemId(0), 1.5).unwrap();
    for (station, mm) in stations.iter().zip([250., 2175., 4100.]) {
        assert_abs_diff_eq!(station.position * 4500., mm, epsilon = 1e-9);
        assert!(station.bars.is_ok(), "{station:?}");
    }
}

#[test]
fn elastic_bond_distinguishes_cutoff_extension_from_rebar_transition_and_explicit_values() {
    let mut m = frame();
    end_sections(&mut m, &[3], &[4]);
    let a = Analysis::prepare(&m).unwrap();
    let l = a.confirmed_linear_combination(&m.combinations[0]).unwrap();
    let e = a.confirmed_linear_combination(&seismic(0.1)).unwrap();
    let stations = rc_beam_bond_stresses(&l, &e, ElemId(0), 1.5).unwrap();
    assert_eq!(
        stations
            .iter()
            .map(|s| s.bars.as_ref().unwrap().len())
            .collect::<Vec<_>>(),
        [5, 6, 6]
    );
    assert_eq!(
        stations[2]
            .bars
            .as_ref()
            .unwrap()
            .iter()
            .filter(|s| s.position_mm.y > 0.)
            .count(),
        4
    );
    let mut conditions = through_rows();
    let mixed = |toward_j, unnecessary_mm, development_mm| RcBeamBondLayout::Mixed {
        cutoff: vec![2, 3],
        toward_j,
        unnecessary_mm: [unnecessary_mm; 2],
        development_mm,
        common_plane: false,
        lengths_confirmed: true,
    };
    let run = |conditions: &RcBeamBondConditions| {
        check_rc_beam_bond_groups(&l, &e, ElemId(0), conditions).unwrap()
    };
    conditions.layouts[0][0] = RcBeamBondLayout::Mixed {
        cutoff: vec![2],
        toward_j: true,
        unnecessary_mm: [None; 2],
        development_mm: None,
        common_plane: false,
        lengths_confirmed: true,
    };
    conditions.layouts[2][0] = mixed(false, None, None);
    conditions.layouts[1][1] = mixed(true, None, None);
    let report = run(&conditions);
    assert_eq!(
        report.summary.development_length_ok(),
        Some(false),
        "{report:?}"
    );
    assert!(
        report
            .details
            .iter()
            .any(|s| s.contains("実長 1285 mm、不要断面まで 1000 mm、必要延長 1550 mm 不足")),
        "{report:?}"
    );
    assert!(
        report.details.iter().any(|s| s.contains("実長 1380 mm")),
        "{report:?}"
    );
    conditions.layouts[2][0] = mixed(false, Some(650.), Some(1200.));
    conditions.layouts[1][1] = mixed(true, Some(830.), None);
    assert_eq!(run(&conditions).summary.development_length_ok(), Some(true));
    for toward_j in [true, false] {
        let mut lengths = [None; 2];
        lengths[usize::from(toward_j)] = Some(600.);
        conditions.layouts[1][1] = RcBeamBondLayout::Mixed {
            cutoff: vec![2, 3],
            toward_j,
            unnecessary_mm: lengths,
            development_mm: None,
            common_plane: false,
            lengths_confirmed: true,
        };
        let report = run(&conditions);
        assert_eq!(
            report.summary.development_length_ok(),
            Some(false),
            "{report:?}"
        );
        let side = if toward_j { "i" } else { "j" };
        assert!(
            report.details.iter().any(|line| line
                .contains(&format!("下端筋 {side}端側 カットオフ筋"))
                && line.contains("実長 1380 mm、不要断面まで 1000 mm、必要延長 1550 mm 不足")),
            "{report:?}"
        );
        assert!(
            report
                .details
                .iter()
                .any(|line| line
                    .contains("実長 1380 mm、不要断面まで 600 mm、必要延長 1150 mm 適合")),
            "{report:?}"
        );
    }
    conditions.layouts[1][1] = mixed(true, Some(831.), None);
    assert_eq!(
        run(&conditions).summary.development_length_ok(),
        Some(false)
    );
}

#[test]
fn yielding_second_layer_uses_real_distance_and_keeps_explicit_cutoff() {
    use sepika_design_jp::ultimate::{
        beam_bond_input::BeamInput,
        RcSecondLayerBar::{Cutoff, MemberCutoff},
        RcSecondLayerCutoff,
    };
    let mut m = frame();
    end_sections(&mut m, &[2, 2], &[3]);
    let mut input = BeamInput {
        cutoff: Some(RcSecondLayerCutoff {
            bars: vec![MemberCutoff, Cutoff { length_mm: 1600. }],
            single_stage_confirmed: true,
            toward_j: Some(true),
            ..Default::default()
        }),
        both_ends: Some(true),
        top: Some(true),
        distance_mm: 100.,
        mz_kn_m: -60.,
        fy_mpa: 380.,
        ..Default::default()
    };
    let check = input.check(&m, ElemId(0)).unwrap().cutoff.unwrap();
    assert_eq!(check.area_ratio_mm, 1000.);
    assert_eq!(check.cutoffs[0].length_mm, 1185.);
    assert!(!check.cutoffs[0].length_ok);
    assert_eq!(check.cutoffs[1].length_mm, 1600.);
    assert!(check.cutoffs[1].length_ok);
    for (end_mm, distance_mm) in [(100., 0.), (90., -10.)] {
        m.set_rc_girder_cutoff_lengths(ElemId(0), [[Some(end_mm), None], [None; 2], [None; 2]]);
        let result = input.check(&m, ElemId(0)).unwrap();
        assert!(matches!(
            result.bond_adoption(),
            sepika_design_jp::ultimate::RcBondAdoption::Failed(reason) if reason.contains("延長不足")
        ));
        let check = result.cutoff.unwrap();
        assert_eq!(check.development_length_ok(), Some(false));
        assert_eq!(check.cutoffs[0].length_mm, distance_mm);
        assert!(check.cutoffs[0].stress.is_err());
        assert!(!check.cutoffs[0].length_ok);
        assert!(check.cutoffs[1].length_ok);
    }
    m.set_rc_girder_cutoff_lengths(ElemId(0), [[Some(4001.), None], [None; 2], [None; 2]]);
    assert!(input.check(&m, ElemId(0)).is_err());
    m.set_rc_girder_cutoff_lengths(ElemId(0), [[None; 2]; 3]);
    input.distance_mm = 2000.;
    assert!(input.check(&m, ElemId(0)).is_err());
}

#[test]
fn average_bond_uses_explicit_shorter_middle_bar_and_end_lengths() {
    use sepika_design_jp::{
        run_member_design_checks, CheckKind, CheckOutcome, MemberDesignCheckOptions,
    };
    use sepika_element::frame::beam::MemberForces;
    let mut m = frame();
    end_sections(&mut m, &[3], &[4]);
    let read = |m: &Model| {
        let forces = [(
            ElemId(0),
            MemberForces {
                at: vec![
                    (250. / 4500., [0., 0., 0., 0., 0., -10e6]),
                    (0.5, [0., 0., 0., 0., 0., 10e6]),
                    (4250. / 4500., [0., 0., 0., 0., 0., -10e6]),
                ],
            },
        )];
        let report = run_member_design_checks(
            m,
            &forces,
            &[],
            &MemberDesignCheckOptions {
                rc_beam_checks: sepika_design_jp::RcBeamChecks {
                    average_only: true,
                    ..Default::default()
                },
                ..Default::default()
            },
        )
        .unwrap();
        let mut details = Vec::new();
        for (id, _, outcome) in &report.member_checks {
            if *id == ElemId(0) {
                if let CheckOutcome::Checked(result) = outcome {
                    details.extend(
                        result
                            .components
                            .iter()
                            .filter(|c| c.kind == CheckKind::Bond)
                            .map(|c| c.detail.clone()),
                    );
                }
            }
        }
        assert!(!details.is_empty(), "{report:?}");
        details
    };
    let defaults = read(&m);
    for mm in [1285, 1380] {
        assert!(
            defaults
                .iter()
                .any(|d| d.contains(&format!("ld={mm}.0 mm"))),
            "{defaults:?}"
        );
    }
    m.set_rc_girder_cutoff_lengths(
        ElemId(0),
        [
            [Some(1200.), Some(1600.)],
            [None; 2],
            [Some(1300.), Some(1450.)],
        ],
    );
    let explicit = read(&m);
    for mm in [1200, 1300, 1600] {
        assert!(
            explicit
                .iter()
                .any(|d| d.contains(&format!("ld={mm}.0 mm"))),
            "{explicit:?}"
        );
    }
}

#[test]
fn central_bottom_checks_both_member_cutoffs_even_if_the_selected_side_is_longer() {
    let mut m = frame();
    end_sections(&mut m, &[3], &[4]);
    for (i_mm, expected) in [(1200., Some(false)), (1380., Some(true)), (2100., None)] {
        m.set_rc_girder_cutoff_lengths(
            ElemId(0),
            [[None; 2], [None; 2], [Some(i_mm), Some(1450.)]],
        );
        let a = Analysis::prepare(&m).unwrap();
        let l = a.confirmed_linear_combination(&m.combinations[0]).unwrap();
        let e = a.confirmed_linear_combination(&seismic(0.1)).unwrap();
        let mut c = through_rows();
        let mixed = |toward_j, cutoff| RcBeamBondLayout::Mixed {
            cutoff,
            toward_j,
            unnecessary_mm: [Some(830.); 2],
            development_mm: None,
            common_plane: false,
            lengths_confirmed: true,
        };
        for (k, bars) in [(0, vec![2]), (2, vec![2, 3])] {
            c.layouts[k][0] = RcBeamBondLayout::Mixed {
                cutoff: bars,
                toward_j: k == 0,
                unnecessary_mm: [Some(600.); 2],
                development_mm: Some(1250.),
                common_plane: false,
                lengths_confirmed: true,
            };
        }
        c.layouts[1][1] = mixed(true, vec![2, 3]);
        let report = check_rc_beam_bond_groups(&l, &e, ElemId(0), &c).unwrap();
        assert_eq!(
            report.summary.development_length_ok(),
            expected,
            "{report:?}"
        );
        assert!(
            report.details.iter().any(|s| s.contains("下端筋 i端側"))
                && report.details.iter().any(|s| s.contains("下端筋 j端側"))
        );
    }
}

#[test]
fn central_second_layer_counts_each_bar_once_and_checks_each_end() {
    use sepika_core::section_shape::SectionShape;
    use sepika_design_jp::ultimate::{
        beam_bond_input::BeamInput, RcSecondLayerBar::MemberCutoff, RcSecondLayerCutoff,
    };
    let mut m = frame();
    end_sections(&mut m, &[3], &[4]);
    let Some(SectionShape::RcBeamRect { rebar, .. }) = &mut m.sections[0].shape else {
        unreachable!()
    };
    rebar.bottom = vec![2, 2];
    let mut input = BeamInput {
        cutoff: Some(RcSecondLayerCutoff {
            bars: vec![MemberCutoff; 2],
            single_stage_confirmed: true,
            toward_j: Some(true),
            ..Default::default()
        }),
        both_ends: Some(true),
        top: Some(false),
        distance_mm: 2000.,
        mz_kn_m: 60.,
        fy_mpa: 380.,
        ..Default::default()
    };
    for (i_mm, expected) in [(1200., Some(false)), (1600., Some(true)), (2100., None)] {
        m.set_rc_girder_cutoff_lengths(
            ElemId(0),
            [[None; 2], [None; 2], [Some(i_mm), Some(1650.)]],
        );
        let check = input.check(&m, ElemId(0)).unwrap().cutoff.unwrap();
        assert_eq!(check.area_ratio_mm, 1000.);
        assert_eq!(check.development_length_ok(), expected, "{check:?}");
        assert_eq!(
            check
                .cutoffs
                .iter()
                .filter(|bar| bar.toward_j && bar.length_ok)
                .count(),
            2
        );
        assert_eq!(
            check.cutoffs.iter().filter(|bar| !bar.toward_j).count(),
            if expected.is_some() { 2 } else { 0 }
        );
    }
    for (x_mm, short_toward_j, lengths) in [
        (1700., false, [Some(290.), Some(1600.)]),
        (2300., true, [Some(1600.), Some(290.)]),
        (1700., false, [Some(290.), Some(2100.)]),
    ] {
        input.distance_mm = x_mm;
        m.set_rc_girder_cutoff_lengths(ElemId(0), [[None; 2], [None; 2], lengths]);
        let result = input.check(&m, ElemId(0)).unwrap();
        assert!(matches!(
            result.bond_adoption(),
            sepika_design_jp::ultimate::RcBondAdoption::Failed(reason) if reason.contains("延長不足")
        ));
        let check = result.cutoff.unwrap();
        assert_eq!(check.development_length_ok(), Some(false));
        assert_eq!(
            check.cutoffs.len(),
            if lengths[1] == Some(2100.) { 2 } else { 4 }
        );
        for bar in check.cutoffs {
            if bar.toward_j == short_toward_j {
                assert_eq!(bar.length_mm, -10.);
                assert!(bar.stress.is_err());
                assert!(!bar.length_ok);
            } else {
                assert_eq!(bar.length_mm, 1900.);
                assert!(bar.length_ok);
            }
        }
    }
}

#[test]
fn central_second_layer_intersections_are_used_only_on_their_own_side() {
    use sepika_core::section_shape::SectionShape;
    use sepika_design_jp::ultimate::{
        beam_bond_input::BeamInput, RcBondIntersection, RcSecondLayerBar::MemberCutoff,
        RcSecondLayerCutoff,
    };
    let mut m = frame();
    end_sections(&mut m, &[3], &[4]);
    let Some(SectionShape::RcBeamRect { rebar, .. }) = &mut m.sections[0].shape else {
        unreachable!()
    };
    rebar.bottom = vec![2, 2];
    m.set_rc_girder_cutoff_lengths(ElemId(0), [[None; 2], [None; 2], [Some(1600.); 2]]);
    let point = |position_mm| {
        Some(RcBondIntersection {
            position_mm,
            allowable_kn_m: 50.,
            moment_kn_m: 50.,
            reference: "検証用の通し筋のみの許容曲げ".into(),
            same_conditions: true,
        })
    };
    for toward_j in [true, false] {
        let mut intersections = [None, None];
        intersections[usize::from(toward_j)] = point(if toward_j { 3300. } else { 700. });
        let mut input = BeamInput {
            cutoff: Some(RcSecondLayerCutoff {
                bars: vec![MemberCutoff; 2],
                single_stage_confirmed: true,
                toward_j: Some(toward_j),
                intersections,
                ..Default::default()
            }),
            both_ends: Some(true),
            top: Some(false),
            distance_mm: 2000.,
            mz_kn_m: 60.,
            fy_mpa: 380.,
            ..Default::default()
        };
        let check = input.check(&m, ElemId(0)).unwrap().cutoff.unwrap();
        assert_eq!(check.area_ratio_mm, 1000.);
        assert_eq!(check.cutoffs.len(), 4);
        for bar in &check.cutoffs {
            assert_eq!(
                bar.unnecessary_mm,
                if bar.toward_j == toward_j {
                    1300.
                } else {
                    1000.
                }
            );
            assert_eq!(bar.length_ok, bar.toward_j != toward_j);
        }
        input.cutoff.as_mut().unwrap().intersections = [point(500.), point(3100.)];
        let check = input.check(&m, ElemId(0)).unwrap().cutoff.unwrap();
        for bar in &check.cutoffs {
            assert_eq!(bar.unnecessary_mm, if bar.toward_j { 1100. } else { 1500. });
        }
    }
}

#[test]
fn compressed_extra_bars_do_not_imply_that_no_cutoff_is_present() {
    let mut m = frame();
    end_sections(&mut m, &[3], &[2]);
    for s in &mut m.sections[2..] {
        let Some(sepika_core::section_shape::SectionShape::RcBeamRect { rebar, .. }) = &mut s.shape
        else {
            unreachable!()
        };
        rebar.bottom = vec![4];
    }
    let a = Analysis::prepare(&m).unwrap();
    let l = a.confirmed_linear_combination(&m.combinations[0]).unwrap();
    let e = a.confirmed_linear_combination(&seismic(1.)).unwrap();
    let report = check_rc_beam_bond_groups(&l, &e, ElemId(0), &through_rows()).unwrap();
    assert!(
        report
            .details
            .iter()
            .any(|s| s.starts_with("i端 上端筋") && s.contains("引張なし")),
        "{report:?}"
    );
    assert!(
        report
            .details
            .iter()
            .any(|s| s.contains("部材全体の付着照査を代表できません")),
        "{report:?}"
    );
    assert!(
        matches!(report.summary.bond_adoption(), RcBondAdoption::Pending(_)),
        "{report:?}"
    );
    check_positioned_pending(
        &m,
        sepika_design_jp::ultimate::RcUltimateBondDemand::BeamGroups(report.summary),
    );
}

fn check_positioned_pending(m: &Model, bond: sepika_design_jp::ultimate::RcUltimateBondDemand) {
    use sepika_design_jp::ultimate::{
        collect_rc_ultimate_checks, MemberDemand, UltimateShearOptions,
    };
    let demands = m
        .elements
        .iter()
        .map(|elem| {
            (
                elem.id,
                MemberDemand {
                    member_section_forces: Some([[0., 10000., 0., 0., 0., -49.5e6]; 3]),
                    min_axial_for_shear_n: Some(0.),
                    bond: (elem.id == ElemId(0)).then_some(bond),
                    ..MemberDemand::from_pushover(0., -49.5e6, 0., 10000., 0., 0.)
                },
            )
        })
        .collect::<Vec<_>>();
    let check = collect_rc_ultimate_checks(m, &demands, &UltimateShearOptions::default())
        .unwrap()
        .into_iter()
        .find(|c| c.elem == ElemId(0))
        .unwrap();
    assert!(
        !check.bond_cutoff_absent && matches!(check.bond_adoption(), RcBondAdoption::Pending(_)),
        "{check:?}"
    );
    assert!(check.bond_stress.is_some(), "{check:?}");
}

#[test]
fn layered_center_only_and_ultimate_require_the_same_cutoff_evidence() {
    use sepika_design_jp::ultimate::{
        beam_bond_input::{BeamInput, Layer, Plane},
        RcUltimateBondDemand,
    };
    let mut m = frame();
    end_sections(&mut m, &[4, 2], &[4]);
    let Some(sepika_core::section_shape::SectionShape::RcBeamRect { rebar, .. }) =
        &mut m.sections[0].shape
    else {
        unreachable!()
    };
    rebar.top = vec![4];
    rebar.bottom = vec![2];
    let input = BeamInput {
        through: true,
        both_ends: Some(false),
        top: Some(true),
        distance_mm: 2000.,
        mz_kn_m: -49.5,
        fy_mpa: 380.,
        representative: true,
        layers: [
            Layer {
                plane: Plane::Unreinforced,
                count: 4,
                clear_mm: 60.,
                cover_mm: 40.,
                ..Default::default()
            },
            Layer::default(),
        ],
        ..Default::default()
    };
    let check = input.check(&m, ElemId(0)).unwrap();
    assert!(check.controlling_layer().is_some(), "{check:?}");
    assert!(
        matches!(check.bond_adoption(), RcBondAdoption::Pending(_)),
        "{check:?}"
    );
    check_positioned_pending(
        &m,
        RcUltimateBondDemand::BeamThroughLayers(input.demand(&m, ElemId(0)).unwrap()),
    );
}
