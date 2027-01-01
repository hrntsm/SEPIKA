use super::*;
use crate::statics::simple_beam::ss_beam;
use sepika_core::dof::Dof6Mask;
use sepika_core::ids::{ElemId, LoadCaseId, MaterialId, NodeId, SectionId, StoryId};
use sepika_core::model::{
    ElementData, ElementKind, EndCondition, ForceRegime, FrameSectionUse, LoadCase, LocalAxis,
    Material, MaterialCategory, MemberLoad, MemberLoadKind, Model, NodalLoad, Node, Section,
};

#[test]
fn superposition_rounds_products_only_after_cancellation() {
    let u = f64::EPSILON;
    let tiny = f64::from_bits(1);
    let half = 0.5 * u;
    for (terms, expected) in [
        ([(1. + u, 1. - u), (-1., 1.), (0., 0.)], -u * u),
        ([(1. + u, 1. - u), (-0.5, 2.), (0., 0.)], -u * u),
        ([(tiny, 0.5), (tiny, 0.5), (0., 0.)], tiny),
        ([(1., 1.), (1., half), (tiny, 1.)], 1. + u),
        ([(1., 1.), (1., half), (-tiny, 1.)], 1.),
        ([(f64::MAX, 1.), (f64::MAX, 1.), (-f64::MAX, 1.)], f64::MAX),
        ([(f64::MAX, 2.), (tiny, 1.), (f64::MAX, -2.)], tiny),
    ] {
        assert_eq!(weighted::sum(terms.into_iter()), expected);
        assert_eq!(weighted::sum(terms.into_iter().rev()), expected);
    }
}

#[test]
fn superposition_keeps_both_cut_sides_column_ends_and_story_and_panel_responses() {
    let id = ElemId(3);
    let row = [-2., 3., -4., 5., -6., 7.];
    let other = [8., 9., 10., 11., 12., 13.];
    let beam = GirderColumnFaceForces {
        face: GirderColumnFace {
            position_mm: 50.,
            length_mm: 3000.,
            columns: vec![id],
        },
        forces: Ok(row),
        opposite: Some(Ok(other)),
    };
    let column = RcColumnFaceForce {
        face: sepika_core::face_distance::RcColumnGirderFace {
            position_mm: 50.,
            length_mm: 3000.,
        },
        forces: Ok(row.map(Ok)),
        opposite: Some(Ok(other.map(Ok))),
    };
    let mut case = StaticOnce {
        disp: vec![row],
        story_shears: Some([vec![-2., 3.], vec![4., -5.]]),
        member_forces: vec![(
            id,
            MemberForces {
                at: vec![(0.5, row)],
            },
        )],
        panel_moments: vec![(NodeId(1), [-3., 4.])],
        girder_column_face_forces: vec![(id, [Ok(beam.clone()), Ok(beam)])],
        rc_column_face_forces: vec![(id, [Some(Ok(column)), None])],
        steel_panel_column_face_forces: vec![SteelPanelColumnFaceForce {
            element: id,
            position_mm: 50.,
            axial_n: Ok(-2.),
            forces: [Ok(row), Ok(other)],
        }],
        column_end_horizontal_forces: vec![(id, Ok([[-2., 4.], [7., 3.]]))],
        column_end_axial_forces: vec![(id, Ok([-2., 3.]))],
        ..StaticOnce::empty()
    };
    case.steel_panel_girder_face_forces
        .clone_from(&case.girder_column_face_forces);
    let mut continuous = case.clone();
    for ends in [
        &mut continuous.girder_column_face_forces,
        &mut continuous.steel_panel_girder_face_forces,
    ] {
        ends[0].1[0].as_mut().unwrap().opposite = None;
    }
    continuous.rc_column_face_forces[0].1[0]
        .as_mut()
        .unwrap()
        .as_mut()
        .unwrap()
        .opposite = None;
    let result = superpose_static(&[
        (&continuous, f64::MAX),
        (&case, 1.),
        (&continuous, -f64::MAX),
    ])
    .unwrap();
    assert_eq!(result.disp, case.disp);
    assert_eq!(result.story_shears, case.story_shears);
    assert_eq!(result.member_forces[0].1.at, [(0.5, row)]);
    assert_eq!(result.panel_moments, case.panel_moments);
    assert_eq!(
        result.girder_column_face_forces,
        case.girder_column_face_forces
    );
    assert_eq!(
        result.steel_panel_girder_face_forces,
        case.steel_panel_girder_face_forces
    );
    assert_eq!(
        result.steel_panel_column_face_forces,
        case.steel_panel_column_face_forces
    );
    assert_eq!(result.rc_column_face_forces, case.rc_column_face_forces);
    assert_eq!(
        result.column_end_horizontal_forces,
        case.column_end_horizontal_forces
    );
    assert_eq!(result.column_end_axial_forces, case.column_end_axial_forces);
}

#[test]
fn reaction_total_keeps_a_contribution_smaller_than_the_rounding_at_one_support() {
    let reaction = |a, b| StaticOnce {
        support_reactions: SupportReactions::from_nodes(vec![
            (NodeId(0), [a; 6]),
            (NodeId(1), [b; 6]),
        ]),
        ..StaticOnce::empty()
    };
    let total = superpose_static(&[(&reaction(1e20, -1e20), 1.), (&reaction(1., 0.), 1.)]).unwrap();
    assert_eq!(total.support_reactions.unwrap().total_n, [1.; 3]);
}

#[test]
fn nonfinite_components_are_identified_and_only_the_affected_column_end_results_are_lost() {
    let mut case = StaticOnce {
        member_forces: vec![(
            ElemId(3),
            MemberForces {
                at: vec![(0.5, [2., 1., 0., 0., 0., 0.])],
            },
        )],
        column_end_axial_forces: vec![(ElemId(3), Ok([2., 3.])), (ElemId(4), Ok([1., 0.]))],
        ..StaticOnce::empty()
    };
    let sum = superpose_recorded_responses(&[(&case, f64::MAX)]).unwrap();
    assert!(sum.column_end_axial_forces[0]
        .1
        .as_ref()
        .unwrap_err()
        .contains("非有限"));
    assert_eq!(sum.column_end_axial_forces[1].1, Ok([f64::MAX, 0.]));
    assert_eq!(sum.member_forces[0].1.at[0].1[1], f64::MAX);
    for expected in ["部材 3", "合成変位", "仕口パネル"] {
        let error = superpose_static(&[(&case, f64::MAX)])
            .unwrap_err()
            .to_string();
        assert!(
            error.contains(expected) && error.contains("非有限"),
            "{error}"
        );
        if case.disp.is_empty() {
            case.disp.push([2.; 6]);
        } else {
            case.panel_moments.push((NodeId(0), [2.; 2]));
        }
    }
}

#[test]
fn combined_displacements_require_the_same_node_count_for_nonzero_terms() {
    let first = StaticOnce {
        disp: vec![[0.0; 6], [3.0; 6]],
        ..StaticOnce::empty()
    };
    let mut second = StaticOnce {
        disp: vec![[0.0; 6], [7.0; 6]],
        ..StaticOnce::empty()
    };
    let sum = superpose_recorded_responses(&[(&first, 1.0), (&second, 1.0)]).unwrap();
    assert_eq!(sum.disp, [[0.0; 6], [10.0; 6]]);

    second.disp.pop();
    for (a, b) in [(&first, &second), (&second, &first)] {
        assert!(matches!(
            superpose_recorded_responses(&[(a, 1.0), (b, -1.0)]),
            Err(SolveError::InvalidInput(reason)) if reason.contains("節点変位")
        ));
    }
    for terms in [
        [(&first, 1.0), (&second, 0.0)],
        [(&second, 0.0), (&first, 1.0)],
    ] {
        assert_eq!(superpose_static(&terms).unwrap().disp, first.disp);
    }
    assert_eq!(
        superpose_static(&[(&first, 0.0)]).unwrap().disp,
        [[0.0; 6]; 2]
    );
}

#[test]
fn combined_story_shears_use_every_case_for_availability_and_only_nonzero_values_for_the_sum() {
    let first = StaticOnce {
        story_shears: Some([vec![8.0, 5.0], vec![-4.0, 10.0]]),
        ..StaticOnce::empty()
    };
    let second = StaticOnce {
        story_shears: Some([vec![2.0, 1.0], vec![-2.0, 1.0]]),
        ..StaticOnce::empty()
    };
    let nonfinite = StaticOnce {
        story_shears: Some([vec![f64::NAN; 2], vec![f64::INFINITY; 2]]),
        ..StaticOnce::empty()
    };
    let sum = superpose_static(&[(&first, 0.5), (&second, -2.0), (&nonfinite, 0.0)]).unwrap();
    assert_eq!(sum.story_shears, Some([vec![0.0, 0.5], vec![2.0, 3.0]]));
    assert!(matches!(
        superpose_static(&[(&nonfinite, 1.0)]),
        Err(SolveError::InvalidInput(reason)) if reason.contains("合成層せん断力が非有限")
    ));

    for unavailable in [
        StaticOnce::empty(),
        StaticOnce {
            story_shears: Some([vec![0.0; 2], vec![0.0; 1]]),
            ..StaticOnce::empty()
        },
    ] {
        let sum = superpose_static(&[(&first, 1.0), (&unavailable, 0.0)]).unwrap();
        assert_eq!(sum.story_shears, None);
    }
}

#[test]
fn 長期の柱軸変形を無視する対象を断面用途で判定する() {
    let mut model = Model::default();
    let mut section = Section::zero(SectionId(0), "C1".into());
    section.frame_use = Some(FrameSectionUse::Column);
    model.sections.push(section);
    model.stress_cfg.no_long_axial_column = true;
    let elem = ElementData {
        id: ElemId(0),
        kind: ElementKind::Beam,
        nodes: smallvec::smallvec![],
        section: Some(SectionId(0)),
        local_axis: LocalAxis {
            ref_vector: [0.0, 1.0, 0.0],
        },
        end_cond: [EndCondition::Fixed, EndCondition::Fixed],
        force_regime: ForceRegime::default(),
        rigid_zone: Default::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    };
    assert!(is_axial_disabled_target(&elem, &model, &model.stress_cfg));
}

#[test]
fn simply_supported_udl_midspan_moment() {
    let l = 1000.0_f64;
    let w = 2.0_f64;
    let mut model = ss_beam(
        l,
        vec![MemberLoad::manual(
            ElemId(0),
            [0.0, 0.0, -1.0],
            MemberLoadKind::Distributed {
                a: 0.0,
                b: l,
                w1: w,
                w2: w,
            },
        )],
    );
    model.load_cases[0].name = "udl".into();

    let res = linear_static_once(&model, LoadCaseId(1)).expect("solve");
    let (_, mf) = res
        .member_forces
        .iter()
        .find(|(id, _)| *id == ElemId(0))
        .expect("member forces for elem 0");

    let expected_mid = w * l * l / 8.0;
    let mut mid_mz = None;
    let mut end_mz_max = 0.0_f64;
    for (xi, vals) in &mf.at {
        let mz = vals[5];
        if (xi - 0.5).abs() < 1e-9 {
            mid_mz = Some(mz);
        }
        if (*xi < 1e-9) || ((xi - 1.0).abs() < 1e-9) {
            end_mz_max = end_mz_max.max(mz.abs());
        }
    }
    let mid = mid_mz.expect("midspan section present");
    assert!(
        (mid.abs() - expected_mid).abs() / expected_mid < 1e-3,
        "midspan Mz={} expected {}",
        mid,
        expected_mid
    );
    assert!(
        end_mz_max < expected_mid * 1e-3,
        "end Mz should be ~0, got {}",
        end_mz_max
    );
}

fn owned_udl_model() -> Model {
    let mut model = ss_beam(
        1000.0,
        vec![MemberLoad::manual(
            ElemId(0),
            [0.0, 1.0, 0.0],
            MemberLoadKind::Distributed {
                a: 0.0,
                b: 1000.0,
                w1: 2.0,
                w2: 2.0,
            },
        )],
    );
    for node in &mut model.nodes {
        node.restraint = Dof6Mask::FIXED;
    }
    model
}

#[test]
fn short_brace_distribution_public_static_paths_preserve_force_and_first_moment() {
    use crate::common::assemble::assemble_global_f;
    use crate::statics::analysis::Analysis;
    for (wi, wj, resultant, first_moment) in [
        (1e16, 3e16, 2000.0, 7.0 / 6.0 * 1e-10),
        (3e16, 1e16, 2000.0, 5.0 / 6.0 * 1e-10),
        (-1e16, -3e16, -2000.0, -7.0 / 6.0 * 1e-10),
        (1e16, -1e16, 0.0, -1.0 / 6.0 * 1e-10),
    ] {
        let mut model = ss_beam(
            1.0,
            vec![MemberLoad::manual(
                ElemId(0),
                [0.0, 1.0, 0.0],
                MemberLoadKind::Distributed {
                    a: 0.0,
                    b: 1e-13,
                    w1: wi,
                    w2: wj,
                },
            )],
        );
        model.elements[0].kind = ElementKind::Brace;
        model.sections[0].frame_use = Some(FrameSectionUse::Brace);
        for node in &mut model.nodes {
            node.restraint = Dof6Mask(0b111101);
            node.support_spring = Some([0.0, 1.0, 0.0, 0.0, 0.0, 0.0]);
        }
        let assert_equilibrium = |ri: f64, rj: f64| {
            assert!(
                (ri + rj - resultant).abs() < 1e-10,
                "{ri:e} + {rj:e} != {resultant:e}"
            );
            assert!(
                (rj / first_moment - 1.0).abs() < 2e-14,
                "{rj:e} != {first_moment:e}"
            );
        };
        let dofmap = DofMap::build(&model);
        let rhs = assemble_global_f(&model, &dofmap, LoadCaseId(1));
        let nodal_loads = dofmap.expand_to_nodes(&rhs, model.nodes.len());
        assert_equilibrium(nodal_loads[0][1], nodal_loads[1][1]);

        let analysis = Analysis::prepare(&model).unwrap();
        for result in [
            linear_static_once(&model, LoadCaseId(1)).unwrap(),
            analysis.linear_static(LoadCaseId(1)).unwrap(),
        ] {
            assert_equilibrium(result.disp[0][1], result.disp[1][1]);
            for (_, forces) in result.member_forces {
                for (_, force) in forces.at {
                    assert_eq!(force, [0.0; 6]);
                }
            }
        }
    }
}

#[test]
fn linear_rhs_rejects_inconsistent_element_entries() {
    let mut model = owned_udl_model();
    let mut second = model.elements[0].clone();
    second.id = ElemId(1);
    model.elements.push(second);
    let map = DofMap::build(&model);
    let reducer = Reducer::build(&model, &map);
    let mut stiffness = StaticStiffness::build(
        &model,
        &map,
        &reducer,
        model.load_cases[0].kind.is_long_term(),
    )
    .unwrap();
    let entries: Vec<_> = stiffness
        .behaviors
        .iter()
        .map(|(id, b, g)| (*id, b.as_ref(), g.as_slice()))
        .collect();
    let ledger = PhysicalLoadLedger::new(&model, &model.load_cases[0]).unwrap();
    assert!(assemble_linear_rhs(&model, &map, &ledger, &entries[..1]).is_err());
    assert!(assemble_linear_rhs(&model, &map, &ledger, &[entries[1], entries[0]]).is_err());
    let (id, behavior, gdofs) = entries[0];
    let mut wrong_dofs = gdofs.to_vec();
    wrong_dofs[0] = 0;
    let wrong_entry = (id, behavior, wrong_dofs.as_slice());
    assert!(matches!(
        assemble_linear_rhs(&model, &map, &ledger, &[wrong_entry, entries[1]]),
        Err(SolveError::InvalidInput(message)) if message.contains("自由度対応")
    ));
    stiffness.behaviors.swap(0, 1);
    assert!(solve_static_case(
        &model,
        &map,
        &reducer,
        &model.load_cases[0],
        Some(&stiffness),
        None,
    )
    .is_err());
}

#[test]
fn wall_normal_release_retains_loaded_support_balance_without_end_moments() {
    let model = owned_udl_model();
    let map = DofMap::build(&model);
    let elem = &model.elements[0];
    let beam = sepika_element::frame::beam::BeamElement::new(elem, &model);
    let behavior = sepika_element::wall::side_column::InPlaneReleasedColumn::new(
        beam,
        sepika_element::wall::side_column::ReleaseAxis::LocalY,
    );
    let gdofs = behavior.global_dofs(&map);
    let ledger = PhysicalLoadLedger::new(&model, &model.load_cases[0]).unwrap();
    let entries = [(elem.id, &behavior as &dyn ElementBehavior, gdofs.as_slice())];
    assert!(assemble_linear_rhs(&model, &map, &ledger, &entries)
        .unwrap()
        .is_empty());
    let (result, reactions) = recover_static(&model, &map, &[], &ledger, &entries, None).unwrap();
    for reaction in &reactions {
        assert!((reaction[1] + 1000.0).abs() < 1e-8);
        assert!(reaction[5].abs() < 1e-7);
    }
    assert!((value_at(&result.member_forces[0].1, 0.5, 4).abs() - 250000.0).abs() < 1e-6);
}

#[test]
fn ordinary_fixed_udl_reactions_balance_original_force_and_moment() {
    let mut model = owned_udl_model();
    model.nodes[1].coord = [6000.0, 0.0, 0.0];
    model.elements[0].local_axis.ref_vector = [0.0, 1.0, 0.0];
    model.load_cases[0].member[0] = sepika_core::model::MemberLoad::manual(
        model.elements[0].id,
        [0.0, 1.0, 0.0],
        sepika_core::model::MemberLoadKind::Distributed {
            a: 0.0,
            b: 6000.0,
            w1: 1.0,
            w2: 1.0,
        },
    );
    let map = DofMap::build(&model);
    let reducer = Reducer::build(&model, &map);
    let stiffness = StaticStiffness::build(
        &model,
        &map,
        &reducer,
        model.load_cases[0].kind.is_long_term(),
    )
    .unwrap();
    let entries: Vec<_> = stiffness
        .behaviors
        .iter()
        .map(|(id, b, g)| (*id, b.as_ref(), g.as_slice()))
        .collect();
    let ledger = PhysicalLoadLedger::new(&model, &model.load_cases[0]).unwrap();
    let (response, reactions) = recover_static(&model, &map, &[], &ledger, &entries, None).unwrap();
    let supports = response.support_reactions.unwrap();
    assert_eq!(supports.nodes.len(), 2);
    assert!((supports.nodes[0].1[5] + 3e6).abs() < 1e-7);
    assert!((supports.nodes[1].1[5] - 3e6).abs() < 1e-7);
    assert!((supports.total_n[1] + 6000.).abs() < 1e-8);
    for reaction in &reactions {
        assert!((reaction[1] + 3000.0).abs() < 1e-8);
    }
    assert!((reactions[0][5] + 3e6).abs() < 1e-7);
    assert!((reactions[1][5] - 3e6).abs() < 1e-7);
    assert!((reactions[0][1] + reactions[1][1] + 6000.0).abs() < 1e-8);
    assert!((reactions[0][5] + reactions[1][5] + 6000.0 * reactions[1][1] + 18e6).abs() < 1e-7);
}

#[test]
fn wall_physical_balance_preserves_normalized_node_order() {
    let mut model = owned_udl_model();
    model.load_cases[0].member.clear();
    let first = model.nodes[0].clone();
    model.nodes = [
        [0.0, 0.0, 0.0],
        [4000.0, 0.0, 0.0],
        [4000.0, 0.0, 3000.0],
        [0.0, 0.0, 3000.0],
    ]
    .into_iter()
    .enumerate()
    .map(|(i, coord)| Node {
        id: NodeId(i as u32),
        coord,
        restraint: Dof6Mask::FREE,
        ..first.clone()
    })
    .collect();
    model.elements[0].kind = ElementKind::Wall;
    model.sections[0].frame_use = None;
    model.sections[0].thickness = Some(200.0);
    model.materials[0].category = MaterialCategory::Concrete;
    model.materials[0].young = 23_000.0;
    model.materials[0].poisson = 0.2;
    model.materials[0].fc = Some(24.0);
    let map = DofMap::build(&Model {
        elements: vec![ElementData {
            nodes: smallvec::smallvec![NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
            ..model.elements[0].clone()
        }],
        ..model.clone()
    });
    let mut u = vec![0.0; map.n_active()];
    u[map.active(2 * 6).unwrap() as usize] = 0.3;
    u[map.active(3 * 6 + 2).unwrap() as usize] = -0.2;
    let mut expected: Option<Vec<f64>> = None;
    for nodes in [[0, 1, 2, 3], [1, 2, 3, 0], [3, 2, 1, 0]] {
        model.elements[0].nodes = nodes.into_iter().map(NodeId).collect();
        let behavior =
            sepika_element::wall::wall_element::WallElement::try_new(&model.elements[0], &model)
                .unwrap();
        let gdofs = behavior.global_dofs(&map);
        let ledger = PhysicalLoadLedger::new(&model, &model.load_cases[0]).unwrap();
        let (_, reactions) = recover_static(
            &model,
            &map,
            &u,
            &ledger,
            &[(ElemId(0), &behavior, gdofs.as_slice())],
            None,
        )
        .unwrap();
        if let Some(expected) = &expected {
            for (actual, expected) in reactions.iter().flatten().zip(expected) {
                assert!((actual - expected).abs() < 1e-6);
            }
        } else {
            expected = Some(reactions.into_iter().flatten().collect::<Vec<_>>());
        }
    }
}

fn value_at(mf: &sepika_element::frame::beam::MemberForces, xi: f64, comp: usize) -> f64 {
    mf.at
        .iter()
        .find(|(x, _)| (x - xi).abs() < 1e-9)
        .map(|(_, v)| v[comp])
        .expect("section present")
}

fn mid_value(mf: &sepika_element::frame::beam::MemberForces, comp: usize) -> f64 {
    value_at(mf, 0.5, comp)
}

// 荷重点より先の x=3L/8 は既定の評価断面に含まれないため、i端フェースに指定する。
#[test]
fn simply_supported_off_center_point_load_internal_force() {
    let l = 1000.0_f64;
    let p = 500.0_f64;
    let a = l / 4.0;
    let b = l - a;
    let r_i = p * b / l;
    let x = 3.0 * l / 8.0;
    let mut model = ss_beam(
        l,
        vec![MemberLoad::manual(
            ElemId(0),
            [0.0, 0.0, -1.0],
            MemberLoadKind::Point { a, p },
        )],
    );
    model.elements[0].rigid_zone.face_i = Some(x);
    let res = linear_static_once(&model, LoadCaseId(1)).expect("solve");
    let (_, mf) = res
        .member_forces
        .iter()
        .find(|(id, _)| *id == ElemId(0))
        .unwrap();
    let xi = x / l;
    let m = value_at(mf, xi, 5);
    let expected_m = r_i * x - p * (x - a);
    assert!(
        (m - expected_m).abs() / expected_m < 1e-3,
        "point Mz={} expected {}",
        m,
        expected_m
    );
    let shear = value_at(mf, xi, 1);
    let expected_shear = r_i - p;
    assert!(
        (shear - expected_shear).abs() / expected_shear.abs() < 1e-3,
        "point Qy={} expected {}",
        shear,
        expected_shear
    );
}

#[test]
fn simply_supported_udl_zplane_moment() {
    let l = 1000.0_f64;
    let w = 1.5_f64;
    let model = ss_beam(
        l,
        vec![MemberLoad::manual(
            ElemId(0),
            [0.0, -1.0, 0.0],
            MemberLoadKind::Distributed {
                a: 0.0,
                b: l,
                w1: w,
                w2: w,
            },
        )],
    );
    let res = linear_static_once(&model, LoadCaseId(1)).expect("solve");
    let (_, mf) = res
        .member_forces
        .iter()
        .find(|(id, _)| *id == ElemId(0))
        .unwrap();
    let expected = w * l * l / 8.0;
    let mid = mid_value(mf, 4).abs();
    assert!(
        (mid - expected).abs() / expected < 1e-3,
        "zplane mid My={} expected {}",
        mid,
        expected
    );
    assert!(mid_value(mf, 5).abs() < expected * 1e-3, "Mz leak");
}

fn make_axial_cantilever() -> Model {
    Model {
        nodes: vec![
            Node {
                id: NodeId(0),
                coord: [0.0, 0.0, 0.0],
                restraint: Dof6Mask::FIXED,
                mass: None,
                story: None,
                support_spring: None,
            },
            Node {
                id: NodeId(1),
                coord: [1000.0, 0.0, 0.0],
                restraint: Dof6Mask::FREE,
                mass: None,
                story: None,
                support_spring: None,
            },
        ],
        elements: vec![ElementData {
            id: ElemId(0),
            kind: ElementKind::Beam,
            nodes: smallvec::smallvec![NodeId(0), NodeId(1)],
            section: Some(SectionId(0)),
            local_axis: LocalAxis {
                ref_vector: [0.0, 0.0, 1.0],
            },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        }],
        sections: vec![Section {
            frame_use: Some(FrameSectionUse::Girder),
            id: SectionId(0),
            name: "sec".to_string(),
            area: 100.0,
            iy: 1000.0,
            iz: 1000.0,
            j: 100.0,
            depth: 100.0,
            width: 100.0,
            as_y: 83.33,
            as_z: 83.33,
            floor: None,
            panel_thickness: None,
            thickness: None,
            shape: None,
            material: Some(MaterialId(0)),
            rebar_material: None,
            shear_rebar_material: None,
            property_basis: Default::default(),
        }],
        materials: vec![Material {
            approved_rebar: Default::default(),
            strength_factor: None,
            concrete_class: Default::default(),
            id: MaterialId(0),
            name: "mat".to_string(),
            category: MaterialCategory::Steel,
            young: 1000.0,
            poisson: 0.3,
            density: 0.0,
            shear: None,
            fc: None,
            fy: None,
        }],
        load_cases: vec![LoadCase {
            origin: Default::default(),
            kind: Default::default(),
            id: LoadCaseId(1),
            name: "axial".to_string(),
            nodal: vec![NodalLoad::manual(
                NodeId(1),
                [1000.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            )],
            member: vec![],
        }],
        ..Default::default()
    }
}

#[test]
fn 偏心基礎の柱芯換算と実支点反力が一致し回転ばねでは柱芯が沈む() {
    use sepika_core::model::{Foundation, FoundationKind, SupportSpec};
    for rigid in [false, true] {
        for spring in [false, true] {
            let mut m = make_axial_cantilever();
            m.load_cases[0].nodal =
                vec![NodalLoad::manual(NodeId(0), [0., 0., -10000., 0., 0., 0.])];
            let spec = SupportSpec {
                restraint: if spring {
                    Dof6Mask::PINNED
                } else {
                    Dof6Mask::FIXED
                },
                spring: spring.then_some([0., 0., 0., 1e9, 1e9, 1e9]),
            };
            let site = Foundation {
                center: NodeId(0),
                support: if rigid { NodeId(2) } else { NodeId(0) },
                offset_mm: [200., -100.],
                mark: "S".into(),
                kind: FoundationKind::Pile,
            };
            if rigid {
                m.nodes[0].restraint = Dof6Mask::FREE;
                m.nodes.push(Node {
                    id: site.support,
                    coord: [200., -100., 0.],
                    restraint: spec.restraint,
                    mass: None,
                    story: None,
                    support_spring: spec.spring,
                });
                m.constraints.push(site.link());
            } else {
                m.nodes[0].restraint = spec.restraint;
                m.nodes[0].support_spring = spec.spring;
            }
            m.foundations.specs.insert("S".into(), spec);
            m.foundations.sites.push(site.clone());
            let frame = segments::SegmentSolver::new(&m)
                .unwrap()
                .into_prepared_frame()
                .unwrap();
            assert_eq!(frame.supports.len(), 1);
            let support = &frame.supports[&site.support];
            assert_eq!(support.fixed, spec.restraint);
            assert_eq!(support.spring, spec.spring.unwrap_or_default());
            assert_eq!(support.foundation.as_ref(), Some(&site));
            let response = linear_static_once(&m, LoadCaseId(1)).unwrap();
            let r = response.support_reactions.unwrap();
            assert_eq!(r.nodes.len(), 1);
            let actual = r.at_foundation(&site).unwrap();
            for (v, x) in actual.into_iter().zip([0., 0., 10000., 1e6, 2e6, 0.]) {
                assert!((v - x).abs() < 1e-4, "{v} != {x}");
            }
            let dz = if rigid && spring { -0.5 } else { 0. };
            assert!(
                (response.disp[0][2] - dz).abs() < 1e-8,
                "{:?}",
                response.disp
            );
            if !rigid {
                assert_eq!(r.nodes[0].1[4], 0.);
            }
            // 支持位置から柱芯へ (-200,100) mm。柱芯への +X 10 kN で支点に +1 kN·m。
            m.load_cases[0].nodal[0].values = [10000., 0., 0., 0., 0., 0.];
            let result = linear_static_once(&m, LoadCaseId(1)).unwrap();
            let reaction = result
                .support_reactions
                .unwrap()
                .at_foundation(&site)
                .unwrap();
            assert!((reaction[5] - 1e6).abs() < 1e-5);
            let ux_mm = if rigid && spring { 0.1 } else { 0. };
            assert!((result.disp[0][0] - ux_mm).abs() < 1e-8);
        }
    }
}

#[test]
fn 準備後の支点ばねは固定成分を除き並進と回転の単位を保つ() {
    let mut m = make_axial_cantilever();
    m.nodes[0].restraint = Dof6Mask::PINNED;
    m.nodes[0].support_spring = Some([50., 0., 0., 0., 2e8, 0.]);
    m.nodes[1].support_spring = Some([0., 12.5, 0., 0., 0., 0.]);
    let frame = segments::SegmentSolver::new(&m)
        .unwrap()
        .into_prepared_frame()
        .unwrap();
    assert_eq!(frame.supports.len(), 2);
    let a = &frame.supports[&NodeId(0)];
    assert_eq!(a.fixed, Dof6Mask::PINNED);
    assert_eq!(a.spring, [0., 0., 0., 0., 2e8, 0.]);
    let b = &frame.supports[&NodeId(1)];
    assert_eq!(b.fixed, Dof6Mask::FREE);
    assert_eq!(b.spring, [0., 12.5, 0., 0., 0., 0.]);
}

#[test]
fn 全方向を支点ばねだけで支持する場合も剛体移動と部材伸びを分けて解く() {
    let mut m = make_axial_cantilever();
    m.nodes[0].restraint = Dof6Mask::FREE;
    m.nodes[0].support_spring = Some([500., 500., 500., 1e8, 1e8, 1e8]);
    let r = segments::solve_segments(&m, LoadCaseId(1)).unwrap();
    assert!((r.disp[0][0] - 2.).abs() < 1e-8);
    assert!((r.disp[1][0] - 12.).abs() < 1e-8);
    assert!((r.support_reactions.unwrap().total_n[0] + 1000.).abs() < 1e-6);
    m.nodes[0].support_spring = Some([0.; 6]);
    assert!(segments::solve_segments(&m, LoadCaseId(1)).is_err());
}

#[test]
fn 準備後の六成分は断面表から局所軸へ対応させ個別倍率を一度だけ反映する() {
    let mut m = make_axial_cantilever();
    m.materials[0].shear = Some(400.);
    let sec = &mut m.sections[0];
    sec.iz = 300.;
    sec.as_y = 60.;
    sec.as_z = 80.;
    let mut custom = sepika_core::model::ElasticMember::new(ElemId(0));
    custom.factors = [2., 3., 4., 5., 6., 7.];
    m.elastic_members.push(custom);
    let frame = segments::SegmentSolver::new(&m)
        .unwrap()
        .into_prepared_frame()
        .unwrap();
    let b = frame.segments(ElemId(0)).unwrap()[0].beam.as_ref().unwrap();
    assert_eq!(b.steps.basis.section, [1000., 300., 80., 60., 100., 100.]);
    assert_eq!(b.steps.before_individual, b.steps.basis.section);
    assert_eq!(b.effective, [2000., 900., 320., 300., 600., 700.]);
    assert_eq!(
        b.rigidities,
        [2e6, 900000., 128000., 120000., 600000., 280000.]
    );
    assert_eq!(b.axial.long_ea_n, 600000.);
    let result = segments::solve_segments(&m, LoadCaseId(1)).unwrap();
    assert!((result.disp[1][0] - 5. / 3.).abs() < 1e-10);

    m.sections[0].as_z = 0.;
    let error = segments::SegmentSolver::new(&m).unwrap_err();
    assert!(error.to_string().contains("有効せん断断面積 As が 0"));
}

#[test]
fn test_linear_static_axial_cantilever() {
    let model = make_axial_cantilever();
    let result = linear_static_once(&model, LoadCaseId(1)).unwrap();
    assert!(
        (result.disp[1][0] - 10.0).abs() < 1e-6,
        "ux={}",
        result.disp[1][0]
    );
    assert!(result.member_forces.len() == 1);
    let forces = &result.member_forces[0].1;
    for (xi, vals) in &forces.at {
        assert!((vals[0] - 1000.0).abs() < 1e-6, "N(ξ={})={}", xi, vals[0]);
    }
}

#[test]
fn test_linear_static_once_unknown_load_case() {
    let model = make_axial_cantilever();
    let err = linear_static_once(&model, LoadCaseId(99)).unwrap_err();
    assert!(
        matches!(err, SolveError::InvalidInput(ref msg) if msg.contains("99")),
        "{err:?}"
    );
}

#[test]
fn test_linear_static_once_zero_independent_dofs_load_case_validation() {
    for all_fixed in [true, false] {
        let mut model = make_axial_cantilever();
        if all_fixed {
            model.nodes[1].restraint = Dof6Mask::FIXED;
        } else {
            model
                .constraints
                .push(sepika_core::model::Constraint::RigidLink {
                    master: NodeId(0),
                    slaves: vec![NodeId(1)],
                    dofs: Dof6Mask::FIXED,
                });
        }
        let dofmap = DofMap::build(&model);
        assert_eq!(dofmap.n_active() == 0, all_fixed);
        assert_eq!(Reducer::build(&model, &dofmap).n_indep, 0);
        let result = linear_static_once(&model, LoadCaseId(1)).unwrap();
        assert_eq!(result.disp, vec![[0.0; 6]; model.nodes.len()]);
        assert_eq!(result.member_forces.len(), 1);
        assert!(result.member_forces[0]
            .1
            .at
            .iter()
            .all(|(_, f)| f.iter().all(|v| *v == 0.0)));
        assert!(result.panel_moments.is_empty());
        let err = linear_static_once(&model, LoadCaseId(99)).unwrap_err();
        assert!(
            matches!(err, SolveError::InvalidInput(ref msg) if msg.contains("99")),
            "{err:?}"
        );
    }
}

#[test]
fn public_linear_and_self_weight_reject_missing_and_mismatched_assigned_uses() {
    use sepika_core::model::{FrameSectionUse, LoadCfg};
    let mut model = braced_portal(1.0e5);
    assert!(linear_static_once(&model, LoadCaseId(1)).is_ok());
    assert!(
        sepika_load::self_weight::self_weight_case_content(&model, &LoadCfg::default()).is_ok()
    );
    for (section, elem, usage) in [
        (1, 3, Some(FrameSectionUse::Girder)),
        (0, 0, Some(FrameSectionUse::Beam)),
        (0, 0, None),
    ] {
        let old = std::mem::replace(&mut model.sections[section].frame_use, usage);
        let static_error = linear_static_once(&model, LoadCaseId(1))
            .unwrap_err()
            .to_string();
        let weight_error =
            sepika_load::self_weight::self_weight_case_content(&model, &LoadCfg::default())
                .unwrap_err();
        for reason in [&static_error, &weight_error] {
            assert!(reason.contains(&format!("ElemId({elem})")), "{reason}");
            match usage {
                Some(usage) => assert!(
                    reason.contains(usage.label()) && reason.contains("一致しません"),
                    "{reason}"
                ),
                None => assert!(reason.contains("用途が未指定"), "{reason}"),
            }
        }
        model.sections[section].frame_use = old;
    }
}

#[test]
fn axial_distributed_gravity_recovers_full_base_compression() {
    let mut model = make_axial_cantilever();
    model.nodes[1].coord = [0.0, 0.0, 1000.0];
    model.elements[0].local_axis.ref_vector = [1.0, 0.0, 0.0];
    model.load_cases[0].nodal.clear();
    model.load_cases[0].member = vec![MemberLoad::manual(
        ElemId(0),
        [0.0, 0.0, -1.0],
        MemberLoadKind::Distributed {
            a: 0.0,
            b: 1000.0,
            w1: 2.0,
            w2: 2.0,
        },
    )];
    let result = linear_static_once(&model, LoadCaseId(1)).unwrap();
    // 上端自由の柱は、各断面より上の全重量を圧縮軸力として負担する。
    for (xi, values) in &result.member_forces[0].1.at {
        let expected = -2000.0 * (1.0 - xi);
        assert!(
            (values[0] - expected).abs() < 1e-6,
            "xi={xi}: N={}, expected={expected}",
            values[0]
        );
    }
}

// 断面二次モーメントが両軸で等しいと、全体Y方向に対応する弱軸の取り違えを検出できない。
#[test]
fn test_beam_to_global_transverse_uses_correct_inertia() {
    let e = 205000.0_f64;
    let l = 1000.0_f64;
    let iy = 2.0e9_f64;
    let iz = 1.0e9_f64;
    let p = 10000.0_f64;
    let mut model = make_axial_cantilever();
    model.materials[0].young = e;
    model.sections[0].iy = iy;
    model.sections[0].iz = iz;
    model.sections[0].as_y = 1.0e9;
    model.sections[0].as_z = 1.0e9;
    model.load_cases[0].nodal[0].values = [0.0, p, 0.0, 0.0, 0.0, 0.0];

    let result = linear_static_once(&model, LoadCaseId(1)).unwrap();
    let uy = result.disp[1][1];
    let expected = p * l.powi(3) / (3.0 * e * iz);
    let buggy = p * l.powi(3) / (3.0 * e * iy);
    assert!(
        (uy - expected).abs() / expected < 1e-3,
        "uy={} expected(iz)={} buggy(iy)={}",
        uy,
        expected,
        buggy
    );
}

#[test]
fn test_rigid_zone_affects_analysis() {
    let mut base = make_axial_cantilever();
    base.sections[0].iy = 1.0e7;
    base.sections[0].iz = 1.0e7;
    base.sections[0].as_y = 1.0e8;
    base.sections[0].as_z = 1.0e8;
    base.load_cases[0].nodal[0].values = [0.0, 0.0, 1000.0, 0.0, 0.0, 0.0];

    let r0 = linear_static_once(&base, LoadCaseId(1)).unwrap();
    let uz0 = r0.disp[1][2];

    let mut rigid = base.clone();
    rigid.elements[0].rigid_zone.length_i = 800.0;
    let r1 = linear_static_once(&rigid, LoadCaseId(1)).unwrap();
    let uz1 = r1.disp[1][2];

    assert!(
        uz0.abs() > 0.0 && uz1.abs() > 0.0,
        "uz0={} uz1={}",
        uz0,
        uz1
    );
    assert!(
        uz1.abs() < 0.5 * uz0.abs(),
        "剛域で剛くなるはず: uz_norigid={} uz_rigid={}",
        uz0,
        uz1
    );
}

#[test]
fn 柱脚の方向別ばねは材の向きと途中節点によらず実下端に一度だけ効く() {
    use sepika_core::model::{
        AttachmentPosition, BaseSpringSource, BaseSprings, ColumnBaseKind, ColumnBaseSpec,
        FrameConnection, MemberBase,
    };
    use sepika_core::section_shape::SectionShape;
    for reversed in [false, true] {
        for split in [false, true] {
            let mut m = make_axial_cantilever();
            m.nodes[1].coord = [0., 0., 1000.];
            m.materials[0].young = 205000.;
            m.sections[0].frame_use = Some(FrameSectionUse::Column);
            m.sections[0].shape = Some(SectionShape::SteelPipe {
                outer_dia: 100.,
                thick: 5.,
            });
            m.elements[0].local_axis.ref_vector = [1., 0., 0.];
            m.load_cases[0].nodal[0].values = [1000., 2000., 0., 0., 0., 3000000.];
            if reversed {
                m.elements[0].nodes.reverse();
            }
            if split {
                let mut n = m.nodes[1].clone();
                n.id = NodeId(2);
                n.coord[2] = 500.;
                m.nodes.push(n);
                m.frame_connections.push(FrameConnection::Attachment {
                    host: ElemId(0),
                    node: NodeId(2),
                    position: AttachmentPosition::Ratio(0.5),
                    generated: false,
                });
            }
            let run = |m: &Model| segments::solve_segments(m, LoadCaseId(1)).unwrap();
            let reference = run(&m);
            m.column_bases.push(ColumnBaseSpec {
                mark: "B".into(),
                kind: ColumnBaseKind::Exposed,
                product: None,
                anchors: None,
                detail_mm: None,
                plate_mm: None,
                springs: Some(BaseSprings {
                    source: BaseSpringSource::Direct,
                    bending_nmm_rad: [1e9, 2e9],
                }),
            });
            m.member_bases.push(MemberBase {
                elem: ElemId(0),
                mark: Some("B".into()),
                apply_springs: false,
            });
            assert_eq!(run(&m).disp, reference.disp);
            m.member_bases[0].apply_springs = true;
            assert!(m.check_frame_analysis().is_err());
            let result = run(&m);
            // 高さ1 m。水平力からの柱脚曲げは X 軸まわり −2 kN·m、Y 軸まわり +1 kN·m。
            for (i, delta) in [(0, 0.5), (1, 2.), (3, -0.002), (4, 0.0005), (5, 0.)] {
                let diff = result.disp[1][i] - reference.disp[1][i];
                assert!(
                    (diff - delta).abs() < 1e-6,
                    "{reversed} {split} {i}: {diff}"
                );
            }
            let r = result.support_reactions.unwrap().nodes[0].1;
            for (v, x) in r.into_iter().zip([-1000., -2000., 0., 2e6, -1e6, -3e6]) {
                assert!((v - x).abs() < 1e-3, "{v} != {x}");
            }
            m.elements[0].end_cond[usize::from(reversed)] =
                EndCondition::SemiRigid { k_theta: 3e9 };
            let semi = run(&m);
            let frame = segments::SegmentSolver::new(&m)
                .unwrap()
                .into_prepared_frame()
                .unwrap();
            for part in frame.segments(ElemId(0)).unwrap() {
                let beam = part.beam.as_ref().unwrap();
                let base = part.segment.nodes.iter().position(|n| *n == NodeId(0));
                assert_eq!(beam.column_base_end, base);
                for (side, rotations) in beam.rotations.iter().enumerate() {
                    let expected = if Some(side) == base {
                        [3e9, 1e9, 2e9].map(|k_theta| Some(EndCondition::SemiRigid { k_theta }))
                    } else {
                        [Some(EndCondition::Fixed); 3]
                    };
                    assert_eq!(*rotations, expected);
                }
            }
            assert!((semi.disp[1][5] - reference.disp[1][5] - 0.001).abs() < 1e-9);
            for i in 0..5 {
                assert!((semi.disp[1][i] - result.disp[1][i]).abs() < 1e-6);
            }

            m.elements[0].end_cond = [EndCondition::Fixed; 2];
            m.load_cases[0].nodal.clear();
            m.load_cases[0].member = vec![MemberLoad::manual(
                ElemId(0),
                [1., 0., 0.],
                MemberLoadKind::Distributed {
                    a: 0.,
                    b: 1000.,
                    w1: 2.,
                    w2: 2.,
                },
            )];
            let distributed = run(&m);
            let r = distributed.support_reactions.unwrap().nodes[0].1;
            assert!((r[0] + 2000.).abs() < 1e-3);
            assert!((r[4] + 1e6).abs() < 1e-3);
            m.member_bases[0].apply_springs = false;
            let fixed = run(&m);
            assert!((distributed.disp[1][0] - fixed.disp[1][0] - 0.5).abs() < 1e-6);
            assert!((distributed.disp[1][4] - fixed.disp[1][4] - 0.0005).abs() < 1e-9);
        }
    }
}

#[test]
fn test_linear_static_vertical_cantilever_bending() {
    // 片持ち梁の曲げたわみ約333,333 mmにせん断たわみ約31 mmが加わる。
    let mut model = make_axial_cantilever();
    model.nodes[1].coord = [0.0, 0.0, 1000.0];
    model.elements[0].local_axis.ref_vector = [1.0, 0.0, 0.0];
    model.load_cases[0].name = "h".into();
    let result = linear_static_once(&model, LoadCaseId(1)).unwrap();
    let ux = result.disp[1][0];
    assert!(
            (333_000.0..=334_000.0).contains(&ux),
            "vertical cantilever tip ux={ux} (expected ~333,364 bending; got axial ~10 means rotation missing)"
        );
}

#[test]
fn test_linear_static_deterministic() {
    let model = make_axial_cantilever();
    let first = linear_static_once(&model, LoadCaseId(1)).unwrap();
    let second = linear_static_once(&model, LoadCaseId(1)).unwrap();
    assert_eq!(first.disp, second.disp);
    assert_eq!(first.member_forces.len(), second.member_forces.len());
    for (a, b) in first.member_forces.iter().zip(second.member_forces.iter()) {
        assert_eq!(a.0, b.0);
        assert_eq!(a.1.at, b.1.at);
    }
}

fn braced_frame(kind: sepika_core::model::LoadCaseKind) -> Model {
    use sepika_core::model::StressAnalysisCfg;

    let l = 4000.0_f64;
    let h = 3000.0_f64;
    let node = |id: u32, coord: [f64; 3]| Node {
        id: NodeId(id),
        coord,
        restraint: Dof6Mask::FREE,
        mass: None,
        story: None,
        support_spring: None,
    };
    let sec = Section {
        frame_use: Some(FrameSectionUse::Column),
        id: SectionId(0),
        name: "steel".into(),
        area: 6000.0,
        iy: 8.0e7,
        iz: 8.0e7,
        j: 1.0e6,
        depth: 300.0,
        width: 300.0,
        as_y: 5000.0,
        as_z: 5000.0,
        floor: None,
        panel_thickness: None,
        thickness: None,
        shape: None,
        material: Some(MaterialId(0)),
        rebar_material: None,
        shear_rebar_material: None,
        property_basis: Default::default(),
    };
    let mat = Material {
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
        id: MaterialId(0),
        name: "steel".into(),
        category: MaterialCategory::Steel,
        young: 205000.0,
        poisson: 0.3,
        density: 0.0,
        shear: None,
        fc: None,
        fy: Some(235.0),
    };
    Model {
        nodes: vec![
            {
                let mut n = node(0, [0.0, 0.0, 0.0]);
                n.restraint = Dof6Mask::FIXED;
                n
            },
            {
                let mut n = node(1, [l, 0.0, 0.0]);
                n.restraint = Dof6Mask::FIXED;
                n
            },
            node(2, [0.0, 0.0, h]),
            node(3, [l, 0.0, h]),
        ],
        elements: vec![
            ElementData {
                id: ElemId(0),
                kind: ElementKind::Beam,
                nodes: smallvec::smallvec![NodeId(0), NodeId(2)],
                section: Some(SectionId(0)),
                local_axis: LocalAxis {
                    ref_vector: [1.0, 0.0, 0.0],
                },
                end_cond: [EndCondition::Fixed, EndCondition::Fixed],
                force_regime: ForceRegime::default(),
                rigid_zone: Default::default(),
                end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
                plastic_zone: None,
                spring: None,
            },
            ElementData {
                id: ElemId(1),
                kind: ElementKind::Beam,
                nodes: smallvec::smallvec![NodeId(1), NodeId(3)],
                section: Some(SectionId(0)),
                local_axis: LocalAxis {
                    ref_vector: [1.0, 0.0, 0.0],
                },
                end_cond: [EndCondition::Fixed, EndCondition::Fixed],
                force_regime: ForceRegime::default(),
                rigid_zone: Default::default(),
                end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
                plastic_zone: None,
                spring: None,
            },
            ElementData {
                id: ElemId(2),
                kind: ElementKind::Beam,
                nodes: smallvec::smallvec![NodeId(2), NodeId(3)],
                section: Some(SectionId(0)),
                local_axis: LocalAxis {
                    ref_vector: [0.0, 0.0, 1.0],
                },
                end_cond: [EndCondition::Fixed, EndCondition::Fixed],
                force_regime: ForceRegime::default(),
                rigid_zone: Default::default(),
                end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
                plastic_zone: None,
                spring: None,
            },
            ElementData {
                id: ElemId(3),
                kind: ElementKind::Brace,
                nodes: smallvec::smallvec![NodeId(0), NodeId(3)],
                section: Some(SectionId(1)),
                local_axis: LocalAxis {
                    ref_vector: [0.0, 0.0, 1.0],
                },
                end_cond: [EndCondition::Pinned, EndCondition::Pinned],
                force_regime: ForceRegime::default(),
                rigid_zone: Default::default(),
                end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
                plastic_zone: None,
                spring: None,
            },
        ],
        sections: vec![
            sec.clone(),
            Section {
                id: SectionId(1),
                name: "ブレース".into(),
                frame_use: Some(sepika_core::model::FrameSectionUse::Brace),
                ..sec
            },
        ],
        materials: vec![mat],
        load_cases: vec![LoadCase {
            origin: Default::default(),
            id: LoadCaseId(1),
            name: "gravity".into(),
            nodal: vec![NodalLoad::manual(
                NodeId(2),
                [0.0, 0.0, -1.0e5, 0.0, 0.0, 0.0],
            )],
            member: vec![],
            kind,
        }],
        stress_cfg: StressAnalysisCfg::default(),
        ..Default::default()
    }
}

// 柱の軸剛性を無効化しても不安定とならないよう、同じ2節点間の鉛直ブレースに軸力を負担させる。
fn column_with_parallel_vertical_brace() -> Model {
    use sepika_core::model::StressAnalysisCfg;

    let h = 3000.0_f64;
    let sec = Section {
        frame_use: Some(FrameSectionUse::Column),
        id: SectionId(0),
        name: "steel".into(),
        area: 6000.0,
        iy: 8.0e7,
        iz: 8.0e7,
        j: 1.0e6,
        depth: 300.0,
        width: 300.0,
        as_y: 5000.0,
        as_z: 5000.0,
        floor: None,
        panel_thickness: None,
        thickness: None,
        shape: None,
        material: Some(MaterialId(0)),
        rebar_material: None,
        shear_rebar_material: None,
        property_basis: Default::default(),
    };
    let mat = Material {
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
        id: MaterialId(0),
        name: "steel".into(),
        category: MaterialCategory::Steel,
        young: 205000.0,
        poisson: 0.3,
        density: 0.0,
        shear: None,
        fc: None,
        fy: Some(235.0),
    };
    Model {
        nodes: vec![
            {
                let mut n = Node {
                    id: NodeId(0),
                    coord: [0.0, 0.0, 0.0],
                    restraint: Dof6Mask::FIXED,
                    mass: None,
                    story: None,
                    support_spring: None,
                };
                n.restraint = Dof6Mask::FIXED;
                n
            },
            Node {
                id: NodeId(1),
                coord: [0.0, 0.0, h],
                restraint: Dof6Mask::FREE,
                mass: None,
                story: None,
                support_spring: None,
            },
        ],
        elements: vec![
            ElementData {
                id: ElemId(0),
                kind: ElementKind::Beam,
                nodes: smallvec::smallvec![NodeId(0), NodeId(1)],
                section: Some(SectionId(0)),
                local_axis: LocalAxis {
                    ref_vector: [1.0, 0.0, 0.0],
                },
                end_cond: [EndCondition::Fixed, EndCondition::Fixed],
                force_regime: ForceRegime::default(),
                rigid_zone: Default::default(),
                end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
                plastic_zone: None,
                spring: None,
            },
            ElementData {
                id: ElemId(1),
                kind: ElementKind::Brace,
                nodes: smallvec::smallvec![NodeId(0), NodeId(1)],
                section: Some(SectionId(1)),
                local_axis: LocalAxis {
                    ref_vector: [1.0, 0.0, 0.0],
                },
                end_cond: [EndCondition::Pinned, EndCondition::Pinned],
                force_regime: ForceRegime::default(),
                rigid_zone: Default::default(),
                end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
                plastic_zone: None,
                spring: None,
            },
        ],
        sections: vec![
            sec.clone(),
            Section {
                id: SectionId(1),
                name: "ブレース".into(),
                frame_use: Some(sepika_core::model::FrameSectionUse::Brace),
                ..sec
            },
        ],
        materials: vec![mat],
        load_cases: vec![LoadCase {
            origin: Default::default(),
            id: LoadCaseId(1),
            name: "gravity".into(),
            nodal: vec![NodalLoad::manual(
                NodeId(1),
                [0.0, 0.0, -1.0e5, 0.0, 0.0, 0.0],
            )],
            member: vec![],
            kind: sepika_core::model::LoadCaseKind::Dead,
        }],
        stress_cfg: StressAnalysisCfg::default(),
        ..Default::default()
    }
}

fn axial_force(res: &StaticOnce, elem: ElemId) -> f64 {
    let (_, mf) = res
        .member_forces
        .iter()
        .find(|(id, _)| *id == elem)
        .unwrap_or_else(|| panic!("member forces for elem {:?} not found", elem));
    mf.at[0].1[0]
}

#[test]
fn 長期の軸力無効化は柱とブレースを分け通常時の軸剛性を保つ() {
    for kind in [ElementKind::Beam, ElementKind::Brace] {
        for enabled in [false, true] {
            let mut m = scalar_axial_model(kind, kind == ElementKind::Beam);
            m.stress_cfg.no_long_axial_column = enabled == (kind == ElementKind::Beam);
            m.stress_cfg.no_long_axial_brace = !m.stress_cfg.no_long_axial_column;
            let frame = segments::SegmentSolver::new(&m)
                .unwrap()
                .into_prepared_frame()
                .unwrap();
            let part = &frame.segments(ElemId(0)).unwrap()[0];
            let axial = if kind == ElementKind::Beam {
                &part.beam.as_ref().unwrap().axial
            } else {
                part.brace.as_deref().unwrap()
            };
            assert_eq!(axial.ea_n, 2e8);
            assert_eq!(axial.long_ea_n, if enabled { 200. } else { 2e8 });
        }
    }
}

#[test]
fn test_no_long_axial_brace_zeros_brace_force_and_increases_column() {
    let mut model = braced_frame(sepika_core::model::LoadCaseKind::Dead);
    let base = linear_static_once(&model, LoadCaseId(1)).unwrap();
    let base_brace = axial_force(&base, ElemId(3)).abs();
    let base_col_a = axial_force(&base, ElemId(0)).abs();
    assert!(
        base_brace > 1.0,
        "baseline brace force should be non-trivial: {base_brace}"
    );

    model.stress_cfg.no_long_axial_brace = true;
    let cut = linear_static_once(&model, LoadCaseId(1)).unwrap();
    let cut_brace = axial_force(&cut, ElemId(3)).abs();
    let cut_col_a = axial_force(&cut, ElemId(0)).abs();

    assert!(
        cut_brace <= base_brace * 1e-3,
        "brace force should collapse to ~0: base={base_brace} cut={cut_brace}"
    );
    assert!(
            cut_col_a > base_col_a,
            "column A axial force should increase when brace unloaded: base={base_col_a} cut={cut_col_a}"
        );
}

#[test]
fn test_no_long_axial_column_zeros_column_force() {
    let mut model = column_with_parallel_vertical_brace();
    let base = linear_static_once(&model, LoadCaseId(1)).unwrap();
    let base_col = axial_force(&base, ElemId(0)).abs();
    let base_brace = axial_force(&base, ElemId(1)).abs();
    assert!(
        base_col > 1.0,
        "baseline column force should be non-trivial: {base_col}"
    );

    model.stress_cfg.no_long_axial_column = true;
    let cut = linear_static_once(&model, LoadCaseId(1)).unwrap();
    let cut_col = axial_force(&cut, ElemId(0)).abs();
    let cut_brace = axial_force(&cut, ElemId(1)).abs();

    assert!(
        cut_col <= base_col * 1e-3,
        "column force should collapse to ~0: base={base_col} cut={cut_col}"
    );
    assert!(
            cut_brace > base_brace,
            "brace should pick up the load the column no longer carries: base={base_brace} cut={cut_brace}"
        );
    assert!(
        (cut_brace - 1.0e5).abs() / 1.0e5 < 1e-3,
        "brace should carry ~all of the applied load once column axial is disabled: {cut_brace}"
    );
}

#[test]
fn test_axial_cut_not_applied_to_short_term_case() {
    let mut model = braced_frame(sepika_core::model::LoadCaseKind::Dead);
    model.load_cases.push(LoadCase {
        origin: Default::default(),
        id: LoadCaseId(2),
        name: "seismic_gravity_dummy".into(),
        nodal: vec![NodalLoad::manual(
            NodeId(2),
            [0.0, 0.0, -1.0e5, 0.0, 0.0, 0.0],
        )],
        member: vec![],
        kind: sepika_core::model::LoadCaseKind::Seismic,
    });
    model.stress_cfg.no_long_axial_brace = true;

    let long_term = linear_static_once(&model, LoadCaseId(1)).unwrap();
    let short_term = linear_static_once(&model, LoadCaseId(2)).unwrap();

    let brace_long = axial_force(&long_term, ElemId(3)).abs();
    let brace_short = axial_force(&short_term, ElemId(3)).abs();

    assert!(
        brace_long < 1.0,
        "長期ケースはブレース軸力が無効化されるはず: {brace_long}"
    );
    assert!(
        brace_short > 1.0,
        "短期ケースは無効化されず通常どおりブレース軸力を負担するはず: {brace_short}"
    );
}

fn braced_portal(fx: f64) -> Model {
    let l = 4000.0_f64;
    let h = 3000.0_f64;
    let node = |id: u32, coord: [f64; 3], fixed: bool| Node {
        id: NodeId(id),
        coord,
        restraint: if fixed {
            Dof6Mask::FIXED
        } else {
            Dof6Mask::FREE
        },
        mass: None,
        story: None,
        support_spring: None,
    };
    let sec = Section {
        frame_use: Some(FrameSectionUse::Girder),
        id: SectionId(0),
        name: "steel".into(),
        area: 6000.0,
        iy: 8.0e7,
        iz: 8.0e7,
        j: 1.0e6,
        depth: 300.0,
        width: 300.0,
        as_y: 5000.0,
        as_z: 5000.0,
        floor: None,
        panel_thickness: None,
        thickness: None,
        shape: None,
        material: Some(MaterialId(0)),
        rebar_material: None,
        shear_rebar_material: None,
        property_basis: Default::default(),
    };
    let mat = Material {
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
        id: MaterialId(0),
        name: "steel".into(),
        category: MaterialCategory::Steel,
        young: 205000.0,
        poisson: 0.3,
        density: 0.0,
        shear: None,
        fc: None,
        fy: Some(235.0),
    };
    let column = |id: u32, n0: u32, n1: u32| ElementData {
        id: ElemId(id),
        kind: ElementKind::Beam,
        nodes: smallvec::smallvec![NodeId(n0), NodeId(n1)],
        section: Some(SectionId(0)),
        local_axis: LocalAxis {
            ref_vector: [1.0, 0.0, 0.0],
        },
        end_cond: [EndCondition::Fixed, EndCondition::Fixed],
        force_regime: ForceRegime::default(),
        rigid_zone: Default::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    };
    Model {
        nodes: vec![
            node(0, [0.0, 0.0, 0.0], true),
            node(1, [l, 0.0, 0.0], true),
            node(2, [0.0, 0.0, h], false),
            node(3, [l, 0.0, h], false),
        ],
        elements: vec![
            column(0, 0, 2),
            column(1, 1, 3),
            ElementData {
                id: ElemId(2),
                kind: ElementKind::Beam,
                nodes: smallvec::smallvec![NodeId(2), NodeId(3)],
                section: Some(SectionId(0)),
                local_axis: LocalAxis {
                    ref_vector: [0.0, 0.0, 1.0],
                },
                end_cond: [EndCondition::Fixed, EndCondition::Fixed],
                force_regime: ForceRegime::default(),
                rigid_zone: Default::default(),
                end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
                plastic_zone: None,
                spring: None,
            },
            ElementData {
                id: ElemId(3),
                kind: ElementKind::Brace,
                nodes: smallvec::smallvec![NodeId(0), NodeId(3)],
                section: Some(SectionId(1)),
                local_axis: LocalAxis {
                    ref_vector: [0.0, 0.0, 1.0],
                },
                end_cond: [EndCondition::Pinned, EndCondition::Pinned],
                force_regime: ForceRegime::default(),
                rigid_zone: Default::default(),
                end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
                plastic_zone: None,
                spring: None,
            },
        ],
        sections: vec![
            sec.clone(),
            Section {
                id: SectionId(1),
                name: "ブレース".into(),
                frame_use: Some(sepika_core::model::FrameSectionUse::Brace),
                ..sec
            },
        ],
        materials: vec![mat],
        load_cases: vec![LoadCase {
            origin: Default::default(),
            id: LoadCaseId(1),
            name: "wind".into(),
            nodal: vec![
                NodalLoad::manual(NodeId(2), [fx, 0.0, 0.0, 0.0, 0.0, 0.0]),
                NodalLoad::manual(NodeId(3), [fx, 0.0, 0.0, 0.0, 0.0, 0.0]),
            ],
            member: vec![],
            kind: sepika_core::model::LoadCaseKind::Seismic,
        }],
        stress_cfg: sepika_core::model::StressAnalysisCfg::default(),
        ..Default::default()
    }
}

#[test]
fn ordinary_brace_carries_tension_and_compression() {
    let axial = |fx| {
        axial_force(
            &linear_static_once(&braced_portal(fx), LoadCaseId(1)).unwrap(),
            ElemId(3),
        )
    };
    let n = axial(1e4);
    assert!(n > 0.0);
    assert!((n + axial(-1e4)).abs() < 1e-6);
}

/// 剛床に載る梁を持つ 1 層門型ラーメン（柱 ElemId 0,1／梁 ElemId 2）。
/// 梁の全長に等分布荷重 w=10 N/mm（鉛直下向き）をかける。
///
/// `with_rigid_floor` が true のとき、階（`Story`）に剛床を定義する。
/// 自由度の拘束（`constraints`）は付けないため解は変わらないはずで、
/// 剛床の有無で応力解析の結果が変わってはいけないことの検証に使う
/// （`ForceRegime::Fiber` の剛床判定が線形解析の要素種別へ漏れない）。
fn rigid_floor_portal(with_rigid_floor: bool) -> Model {
    use sepika_core::model::Story;
    let l = 6000.0_f64;
    let h = 3500.0_f64;
    let mut model = Model {
        nodes: vec![
            Node {
                id: NodeId(0),
                coord: [0.0, 0.0, 0.0],
                restraint: Dof6Mask::FIXED,
                mass: None,
                story: None,
                support_spring: None,
            },
            Node {
                id: NodeId(1),
                coord: [l, 0.0, 0.0],
                restraint: Dof6Mask::FIXED,
                mass: None,
                story: None,
                support_spring: None,
            },
            Node {
                id: NodeId(2),
                coord: [0.0, 0.0, h],
                restraint: Dof6Mask::FREE,
                mass: None,
                story: None,
                support_spring: None,
            },
            Node {
                id: NodeId(3),
                coord: [l, 0.0, h],
                restraint: Dof6Mask::FREE,
                mass: None,
                story: None,
                support_spring: None,
            },
        ],
        elements: vec![],
        sections: vec![Section {
            frame_use: Some(FrameSectionUse::Girder),
            id: SectionId(0),
            name: "s".into(),
            area: 1.0e4,
            iy: 1.0e8,
            iz: 1.0e8,
            j: 1.0e6,
            depth: 400.0,
            width: 200.0,
            as_y: 4.0e3,
            as_z: 4.0e3,
            floor: None,
            panel_thickness: None,
            thickness: None,
            shape: None,
            material: Some(MaterialId(0)),
            rebar_material: None,
            shear_rebar_material: None,
            property_basis: Default::default(),
        }],
        materials: vec![Material {
            approved_rebar: Default::default(),
            strength_factor: None,
            concrete_class: Default::default(),
            id: MaterialId(0),
            name: "SN400B".into(),
            category: MaterialCategory::Steel,
            young: 205000.0,
            poisson: 0.3,
            density: 0.0,
            shear: None,
            fc: None,
            fy: Some(235.0),
        }],
        load_cases: vec![LoadCase {
            origin: Default::default(),
            kind: Default::default(),
            id: LoadCaseId(1),
            name: "udl".into(),
            nodal: vec![],
            member: vec![MemberLoad::manual(
                ElemId(2),
                [0.0, 0.0, -1.0],
                MemberLoadKind::Distributed {
                    a: 0.0,
                    b: l,
                    w1: 10.0,
                    w2: 10.0,
                },
            )],
        }],
        ..Default::default()
    };
    let mut push = |id: u32, i: u32, j: u32, ref_vector: [f64; 3]| {
        model.elements.push(ElementData {
            id: ElemId(id),
            kind: ElementKind::Beam,
            nodes: smallvec::smallvec![NodeId(i), NodeId(j)],
            section: Some(SectionId(0)),
            local_axis: LocalAxis { ref_vector },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        });
    };
    push(0, 0, 2, [1.0, 0.0, 0.0]);
    push(1, 1, 3, [1.0, 0.0, 0.0]);
    push(2, 2, 3, [0.0, 0.0, 1.0]);

    if with_rigid_floor {
        // 剛床による拘束の影響を混ぜないため、材端の所属だけを表すスレーブなしの剛床を使う。
        model
            .constraints
            .push(sepika_core::model::Constraint::rigid_diaphragm(
                StoryId(0),
                NodeId(2),
                Vec::new(),
            ));
        model.stories.push(Story {
            wall_weights: Vec::new(),
            level_kind: Default::default(),
            structure: Default::default(),
            id: StoryId(0),
            name: "2F".into(),
            elevation: Some(h),
            sl_offset_mm: Some(0.0),
            node_ids: vec![NodeId(2), NodeId(3)],
            seismic_weight: None,
            weight_override: None,
            dynamic_mass: None,
            standard_floor_load: None,
            column_finish_area_weight: 0.0,
            fireproof: Default::default(),
        });
    }
    model
}

#[test]
fn test_rigid_floor_linear_results_and_missing_force_diagnostics() {
    let mut model = rigid_floor_portal(true);
    model.elements[ElemId(2).index()].force_regime = ForceRegime::ConcentratedSpring;
    let res = linear_static_once(&model, LoadCaseId(1)).unwrap();

    for id in [ElemId(0), ElemId(1), ElemId(2)] {
        assert!(
            res.member_forces.iter().any(|(e, _)| *e == id),
            "部材 {:?} の内力が回収されていない: 回収済み={:?}",
            id,
            res.member_forces
                .iter()
                .map(|(e, _)| e.0)
                .collect::<Vec<_>>()
        );
    }

    let beam = res
        .member_forces
        .iter()
        .find(|(e, _)| *e == ElemId(2))
        .map(|(_, mf)| mf)
        .expect("梁の内力");
    let m_mid = beam
        .at
        .iter()
        .find(|(xi, _)| (xi - 0.5).abs() < 1e-9)
        .map(|(_, f)| f[5])
        .expect("中央の内力");
    let w = 10.0_f64;
    let l = 6000.0_f64;
    let m_simple = w * l * l / 8.0;
    assert!(
        m_mid.abs() > m_simple * 0.1 && m_mid.abs() < m_simple,
        "梁中央の曲げが妥当な範囲にない: M={m_mid} (wL²/8={m_simple})"
    );
    let without = linear_static_once(&rigid_floor_portal(false), LoadCaseId(1)).unwrap();

    assert_eq!(without.member_forces.len(), res.member_forces.len());
    for ((id_a, mf_a), (id_b, mf_b)) in without.member_forces.iter().zip(&res.member_forces) {
        assert_eq!(id_a, id_b);
        assert_eq!(mf_a.at.len(), mf_b.at.len());
        for ((xi_a, fa), (xi_b, fb)) in mf_a.at.iter().zip(&mf_b.at) {
            assert!((xi_a - xi_b).abs() < 1e-12);
            for k in 0..6 {
                assert!(
                    (fa[k] - fb[k]).abs() <= fa[k].abs() * 1e-12 + 1e-6,
                    "部材 {:?} xi={xi_a} 成分{k} が剛床定義の有無で変化: {} vs {}",
                    id_a,
                    fa[k],
                    fb[k]
                );
            }
        }
    }
    for (ua, ub) in without.disp.iter().zip(&res.disp) {
        for k in 0..6 {
            assert!(
                (ua[k] - ub[k]).abs() <= ua[k].abs() * 1e-12 + 1e-12,
                "節点変位が剛床定義の有無で変化: {} vs {}",
                ua[k],
                ub[k]
            );
        }
    }

    assert!(ensure_line_member_forces(&model, &res.member_forces).is_ok());

    let missing: Vec<_> = res
        .member_forces
        .iter()
        .filter(|(id, _)| *id != ElemId(2))
        .cloned()
        .collect();
    let err = ensure_line_member_forces(&model, &missing)
        .expect_err("欠落を検出できていない")
        .to_string();
    assert!(err.contains('2'), "欠落した部材 ID が示されていない: {err}");
}

fn scalar_axial_model(kind: ElementKind, column: bool) -> Model {
    let mut model = column_with_parallel_vertical_brace();
    model.elements.truncate(1);
    model.elements[0].kind = kind;
    model.nodes[1].coord[2] = 1000.0;
    model.nodes[1].restraint = Dof6Mask(0b111011);
    model.nodes[1].support_spring = Some([0.0, 0.0, 200000.0, 0.0, 0.0, 0.0]);
    model.nodes[1].mass = Some([1.0; 6]);
    model.sections[0].area = 1000.0;
    model.sections[0].frame_use = Some(if column {
        FrameSectionUse::Column
    } else {
        FrameSectionUse::Girder
    });
    model.materials[0].young = 200000.0;
    model.load_cases[0].nodal[0].values[2] = -1000.0;
    if matches!(kind, ElementKind::Brace) {
        model.sections[0].frame_use = Some(FrameSectionUse::Brace);
    } else if !column {
        model.nodes[1].coord = [1000.0, 0.0, 0.0];
        model.nodes[1].restraint = Dof6Mask(0b111110);
        model.nodes[1].support_spring = Some([200000.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
        model.elements[0].local_axis.ref_vector = [0.0, 1.0, 0.0];
        model.load_cases[0].nodal[0].values = [-1000.0, 0.0, 0.0, 0.0, 0.0, 0.0];
    }
    model
}

#[test]
fn 上階の支持ばねと柱脚の反力を記録し未記録ケースをゼロと扱わない() {
    let model = scalar_axial_model(ElementKind::Beam, true);
    let r = linear_static_once(&model, model.load_cases[0].id).unwrap();
    let support = r.support_reactions.as_ref().unwrap();
    assert_eq!(support.nodes.len(), 2);
    // 柱と節点ばねは同じ鉛直剛性。
    assert!((support.nodes[0].1[2] - 500.).abs() < 1e-7);
    assert_eq!(support.nodes[1].0, NodeId(1));
    assert!((support.nodes[1].1[2] - 500.).abs() < 1e-7);
    assert!((support.total_n[2] - 1000.).abs() < 1e-7);
    let combined = superpose_static(&[(&r, 0.5), (&r, -2.)])
        .unwrap()
        .support_reactions
        .unwrap();
    assert!((combined.nodes[1].1[2] + 750.).abs() < 1e-7);
    assert!((combined.total_n[2] + 1500.).abs() < 1e-7);
    let mut old = r.clone();
    old.support_reactions = None;
    assert!(superpose_static(&[(&r, 1.), (&old, 1.)])
        .unwrap()
        .support_reactions
        .is_none());
}

fn assert_scalar_response(result: &StaticOnce, force: f64, factor: f64) {
    let expected_u = force / (200000.0 + factor * 200000.0);
    let expected_n = factor * 200000.0 * expected_u;
    assert!((result.disp[1][..3].iter().sum::<f64>() / expected_u - 1.0).abs() < 1e-10);
    assert!(
        (axial_force(result, ElemId(0)) / expected_n - 1.0).abs() < 1e-10,
        "N={} expected {}",
        axial_force(result, ElemId(0)),
        expected_n
    );
}

#[test]
fn static_public_paths_adopt_all_column_kinds_and_load_classifications() {
    use crate::statics::analysis::Analysis;
    use sepika_core::model::LoadCaseKind::*;
    for column in [true, false] {
        for enabled in [false, true] {
            let mut model = scalar_axial_model(ElementKind::Beam, column);
            model.stress_cfg.no_long_axial_column = enabled;
            for (i, kind) in [Dead, Live, Snow, Other, LiveSeismic, Wind, Seismic]
                .into_iter()
                .enumerate()
            {
                let mut case = model.load_cases[0].clone();
                case.id = LoadCaseId(i as u32 + 1);
                case.kind = kind;
                case.name = format!("{kind:?}");
                if i == 0 {
                    model.load_cases.clear();
                }
                model.load_cases.push(case);
            }
            let analysis = Analysis::prepare(&model).unwrap();
            let order = [
                LoadCaseId(1),
                LoadCaseId(7),
                LoadCaseId(1),
                LoadCaseId(2),
                LoadCaseId(3),
                LoadCaseId(4),
                LoadCaseId(5),
                LoadCaseId(6),
            ];
            let batch = analysis.linear_static_batch(&order);
            for (id, batched) in order.iter().zip(batch) {
                let kind = model
                    .load_cases
                    .iter()
                    .find(|case| case.id == *id)
                    .unwrap()
                    .kind;
                let factor = if enabled && column && matches!(kind, Dead | Live | Snow | Other) {
                    1e-6
                } else {
                    1.0
                };
                for result in [
                    linear_static_once(&model, *id).unwrap(),
                    analysis.linear_static(*id).unwrap(),
                    batched.unwrap(),
                ] {
                    assert_scalar_response(&result, -1000.0, factor);
                }
            }
        }
    }
}

#[test]
fn brace_settings_product_order_and_case_response_superposition() {
    use crate::statics::analysis::Analysis;
    use sepika_core::model::{LoadCaseKind, LoadCombination};
    for long_disabled in [false, true] {
        let mut model = scalar_axial_model(ElementKind::Brace, false);
        model.stress_cfg.no_long_axial_brace = long_disabled;
        for (id, kind, force) in [
            (1, LoadCaseKind::Dead, -1000.0),
            (2, LoadCaseKind::Dead, 1000.0),
            (3, LoadCaseKind::Seismic, -1000.0),
        ] {
            let mut case = model.load_cases[0].clone();
            case.id = LoadCaseId(id);
            case.kind = kind;
            case.nodal[0].values[2] = force;
            if id == 1 {
                model.load_cases.clear();
            }
            model.load_cases.push(case);
        }
        let analysis = Analysis::prepare(&model).unwrap();
        for id in [1, 2, 3, 1, 2, 1] {
            let force = if id == 2 { 1000.0 } else { -1000.0 };
            let beta = if long_disabled && id != 3 { 1e-6 } else { 1.0 };
            for result in [
                linear_static_once(&model, LoadCaseId(id)).unwrap(),
                analysis.linear_static(LoadCaseId(id)).unwrap(),
            ] {
                assert_scalar_response(&result, force, beta);
            }
        }
        let combo = LoadCombination {
            id: sepika_core::ids::LoadCombinationId(0),
            display_only: false,
            name: "compression+tension".into(),
            terms: vec![(LoadCaseId(1), 1.0), (LoadCaseId(2), 1.0)],
        };
        let result = analysis.linear_combination(&combo).unwrap();
        assert_eq!(result.disp[1][2], 0.0);
        assert_eq!(axial_force(&result, ElemId(0)), 0.0);
    }
}

#[test]
fn static_adoption_does_not_change_baseline_eigenvalues() {
    use crate::statics::analysis::Analysis;
    let mut model = scalar_axial_model(ElementKind::Brace, false);
    let expected = Analysis::prepare(&model).unwrap().eigen(1).unwrap().omega2;
    model.stress_cfg.no_long_axial_brace = true;
    let analysis = Analysis::prepare(&model).unwrap();
    analysis.linear_static(LoadCaseId(1)).unwrap();
    assert_eq!(analysis.eigen(1).unwrap().omega2, expected);
}

#[test]
fn invalid_young_modulus_reaches_both_public_static_entries_as_same_reason() {
    let mut model = ss_beam(1000.0, vec![]);
    model.materials[0].young = 0.0;
    let direct = linear_static_once(&model, model.load_cases[0].id)
        .unwrap_err()
        .to_string();
    let cached = match crate::statics::analysis::Analysis::prepare(&model) {
        Ok(_) => panic!("不正剛性は解析前に拒否する"),
        Err(error) => error.to_string(),
    };
    assert!(
        direct.contains("部材 ID 0") && direct.contains("ヤング係数 E は正の有限値が必要"),
        "{direct}"
    );
    assert!(
        cached.contains("ヤング係数 E は正の有限値が必要"),
        "{cached}"
    );
}

#[test]
fn invalid_beam_shear_modulus_is_rejected_by_public_static_entries_and_constructor() {
    use sepika_element::frame::beam::BeamElement;
    for (shear, poisson) in [
        (Some(f64::NAN), 0.3),
        (Some(f64::INFINITY), 0.3),
        (Some(f64::NEG_INFINITY), 0.3),
        (Some(-1.0), 0.3),
        (Some(0.0), 0.3),
        (None, -1.0),
        (None, -2.0),
        (None, f64::NAN),
        (None, f64::INFINITY),
    ] {
        let mut model = ss_beam(1000.0, vec![]);
        model.materials[0].shear = shear;
        model.materials[0].poisson = poisson;
        let error = match BeamElement::try_new(&model.elements[0], &model) {
            Ok(_) => panic!("G={shear:?}, nu={poisson} が受理された"),
            Err(error) => error,
        };
        assert!(
            error.contains("部材 ID 0") && error.contains("せん断弾性係数 G"),
            "{error}"
        );
        let direct = linear_static_once(&model, model.load_cases[0].id)
            .unwrap_err()
            .to_string();
        let prepared = match crate::statics::analysis::Analysis::prepare(&model) {
            Ok(_) => panic!("不正Gは解析前に拒否する"),
            Err(error) => error.to_string(),
        };
        assert!(direct.contains(&error), "{direct}");
        assert!(prepared.contains(&error), "{prepared}");
    }
    for (shear, poisson) in [(None, 0.3), (Some(80000.0), -1.0)] {
        let mut model = ss_beam(1000.0, vec![]);
        model.materials[0].shear = shear;
        model.materials[0].poisson = poisson;
        assert!(BeamElement::try_new(&model.elements[0], &model).is_ok());
        assert!(linear_static_once(&model, model.load_cases[0].id).is_ok());
        assert!(crate::statics::analysis::Analysis::prepare(&model).is_ok());
    }
}

#[test]
fn eccentric_member_load_reactions_keep_transfer_moment_after_end_releases_and_rigid_zones() {
    for brace in [false, true] {
        for e in [-100.0, 0.0, 100.0] {
            for released in [[false, false], [true, false], [true, true]] {
                for rigid in [0.0, 100.0] {
                    for reversed in [false, true] {
                        let mut model = owned_udl_model();
                        if brace {
                            model.elements[0].kind = ElementKind::Brace;
                            model.sections[0].frame_use = Some(FrameSectionUse::Brace);
                        }
                        model.elements[0].end_offsets_mm = [[0.0, 0.0, e]; 2];
                        model.elements[0].end_cond = released.map(|v| {
                            if v {
                                EndCondition::Pinned
                            } else {
                                EndCondition::Fixed
                            }
                        });
                        model.elements[0].rigid_zone.length_i = rigid;
                        model.elements[0].rigid_zone.length_j = rigid;
                        if reversed {
                            model.elements[0].nodes.reverse();
                        }
                        model.load_cases[0].member[0] = MemberLoad::manual(
                            ElemId(0),
                            [1.0, 0.0, 0.0],
                            MemberLoadKind::Distributed {
                                a: 0.0,
                                b: 1000.0,
                                w1: 2.0,
                                w2: 2.0,
                            },
                        );
                        let map = DofMap::build(&model);
                        let reducer = Reducer::build(&model, &map);
                        let stiffness = StaticStiffness::build(
                            &model,
                            &map,
                            &reducer,
                            model.load_cases[0].kind.is_long_term(),
                        )
                        .unwrap();
                        let entries: Vec<_> = stiffness
                            .behaviors
                            .iter()
                            .map(|(id, b, g)| (*id, b.as_ref(), g.as_slice()))
                            .collect();
                        let ledger = PhysicalLoadLedger::new(&model, &model.load_cases[0]).unwrap();
                        let (result, reactions) =
                            recover_static(&model, &map, &[], &ledger, &entries, None).unwrap();
                        for reaction in reactions {
                            assert!((reaction[0] + 1000.0).abs() < 1e-7, "{reaction:?}");
                            assert!((reaction[4] + 1000.0 * e).abs() < 1e-7, "{reaction:?}");
                        }
                        for (_, force) in result.member_forces[0].1.at.iter() {
                            assert!(force[4].abs() < 1e-7 && force[5].abs() < 1e-7);
                        }
                    }
                }
            }
        }
    }
}

#[test]
fn building_rigid_zone_switch_preserves_inputs_and_changes_stiffness_and_cmq() {
    use sepika_element::frame::member_load::cmq_with_rigid_zone;
    let mut model = make_axial_cantilever();
    model.sections[0].iy = 1e7;
    model.sections[0].iz = 1e7;
    model.sections[0].as_y = 1e10;
    model.sections[0].as_z = 1e10;
    model.elements[0].rigid_zone = sepika_core::model::RigidZone {
        length_i: 200.0,
        length_j: 100.0,
        source_i: sepika_core::model::ZoneSource::Manual,
        source_j: sepika_core::model::ZoneSource::Manual,
        face_i: Some(250.0),
        face_j: Some(150.0),
        ..Default::default()
    };
    let saved = model.elements[0].rigid_zone;
    model.load_cases[0].nodal[0].values = [0.0, 0.0, -1000.0, 0.0, 0.0, 0.0];
    let on = linear_static_once(&model, LoadCaseId(1)).unwrap();
    model.stress_cfg.consider_rigid_zones = false;
    let off = linear_static_once(&model, LoadCaseId(1)).unwrap();
    assert!(off.disp[1][2].abs() > on.disp[1][2].abs());
    assert_eq!(model.elements[0].rigid_zone, saved);
    let mut baseline = model.clone();
    baseline.elements[0].rigid_zone.length_i = 0.0;
    baseline.elements[0].rigid_zone.length_j = 0.0;
    baseline.stress_cfg.consider_rigid_zones = true;
    let no_zone = linear_static_once(&baseline, LoadCaseId(1)).unwrap();
    assert_eq!(off.disp, no_zone.disp);
    let loads = [MemberLoad::manual(
        ElemId(0),
        [0.0, 0.0, -1.0],
        MemberLoadKind::Distributed {
            a: 0.0,
            b: 1000.0,
            w1: 2.0,
            w2: 2.0,
        },
    )];
    for (enabled, expected) in [
        (true, [1100.0, 900.0, 785000.0 / 3.0, -485000.0 / 3.0]),
        (false, [1000.0, 1000.0, 500000.0 / 3.0, -500000.0 / 3.0]),
    ] {
        model.stress_cfg.consider_rigid_zones = enabled;
        let response = cmq_with_rigid_zone(&model, &model.elements[0], &loads).unwrap();
        let f = response.physical_frame_end_force_global;
        for (actual, expected) in [f[2], f[8], -f[4], -f[10]].into_iter().zip(expected) {
            assert!((actual - expected).abs() < 1e-6, "{actual} != {expected}");
        }
        let mi = response.section.at(0.0).unwrap()[5];
        let mj = response.section.at(1.0).unwrap()[5];
        assert!((mi + expected[2]).abs() < 1e-6);
        assert!((mj - expected[3]).abs() < 1e-6);
    }
    model.elements[0].rigid_zone.panel_offset_i = 75.0;
    model.stress_cfg.consider_rigid_zones = false;
    let zone = model.analysis_rigid_zone(&model.elements[0]);
    assert_eq!(zone.rigid_length_i(), 75.0);
    assert_eq!(zone.face_i, Some(250.0));
    assert_eq!(model.elements[0].rigid_zone.length_i, 200.0);
}

#[test]
fn building_rigid_zone_cmq_keeps_load_force_and_moment_for_all_shapes_and_releases() {
    use sepika_element::frame::member_load::cmq_with_rigid_zone;
    let mut model = make_axial_cantilever();
    model.elements[0].rigid_zone.length_i = 200.0;
    model.elements[0].rigid_zone.length_j = 100.0;
    let cases = [
        (
            MemberLoadKind::Distributed {
                a: 0.0,
                b: 1000.0,
                w1: 2.0,
                w2: 2.0,
            },
            2000.0,
            1000000.0,
        ),
        (
            MemberLoadKind::Distributed {
                a: 0.0,
                b: 150.0,
                w1: 2.0,
                w2: 2.0,
            },
            300.0,
            22500.0,
        ),
        (
            MemberLoadKind::Distributed {
                a: 100.0,
                b: 800.0,
                w1: 1.0,
                w2: 3.0,
            },
            1400.0,
            2135000.0 / 3.0,
        ),
        (
            MemberLoadKind::Distributed {
                a: 0.0,
                b: 1000.0,
                w1: 0.0,
                w2: 3.0,
            },
            1500.0,
            1000000.0,
        ),
    ];
    for enabled in [true, false] {
        model.stress_cfg.consider_rigid_zones = enabled;
        for (reverse, reference) in [
            (false, [0.0, 0.0, 1.0]),
            (true, [0.0, 0.0, 1.0]),
            (false, [0.0, 1.0, 1.0]),
        ] {
            model.elements[0].nodes = if reverse {
                smallvec::smallvec![NodeId(1), NodeId(0)]
            } else {
                smallvec::smallvec![NodeId(0), NodeId(1)]
            };
            model.elements[0].local_axis.ref_vector = reference;
            model.elements[0].rigid_zone.length_i = if reverse { 100.0 } else { 200.0 };
            model.elements[0].rigid_zone.length_j = if reverse { 200.0 } else { 100.0 };
            for release in [EndCondition::Fixed, EndCondition::Pinned] {
                model.elements[0].end_cond = [release, release];
                for (kind, resultant, moment) in cases.iter().cloned().chain(
                    [0.0, 100.0, 200.0, 500.0, 900.0, 950.0, 1000.0]
                        .map(|a| (MemberLoadKind::Point { a, p: 1000.0 }, 1000.0, a * 1000.0)),
                ) {
                    for sign in [-1.0, 1.0] {
                        let loads = [MemberLoad::manual(
                            ElemId(0),
                            [0.0, 0.0, -sign],
                            kind.clone(),
                        )];
                        let r = cmq_with_rigid_zone(&model, &model.elements[0], &loads).unwrap();
                        let f = r.physical_frame_end_force_global;
                        assert!((f[2] + f[8] - sign * resultant).abs() < 1e-6);
                        assert!(
                            (1000.0 * f[if reverse { 2 } else { 8 }]
                                - f[4]
                                - f[10]
                                - sign
                                    * if reverse {
                                        1000.0 * resultant - moment
                                    } else {
                                        moment
                                    })
                            .abs()
                                < 1e-6,
                            "enabled={enabled}, release={release:?}, load={kind:?}: {f:?}"
                        );
                        for xi in [0.0, 0.25, 0.5, 0.9, 1.0] {
                            assert!(r.section.at(xi).unwrap().iter().all(|v| v.is_finite()));
                        }
                    }
                }
            }
        }
    }
}

#[test]
fn building_rigid_zone_switch_reaches_incremental_and_timehistory_member_load_states() {
    use sepika_core::model::AnalysisKind;
    use sepika_element::behavior::{Ctx, LocalVec};
    use sepika_element::factory::{build_nonlinear_behavior, StrengthBasis};
    let mut input = make_axial_cantilever();
    input.materials[0].fy = Some(1e10);
    input.elements[0].rigid_zone.length_i = 200.0;
    input.elements[0].rigid_zone.length_j = 100.0;
    let loads = [MemberLoad::manual(
        ElemId(0),
        [0.0, 0.0, -1.0],
        MemberLoadKind::Distributed {
            a: 0.0,
            b: 1000.0,
            w1: 2.0,
            w2: 2.0,
        },
    )];
    for kind in [AnalysisKind::Incremental, AnalysisKind::TimeHistory] {
        for regime in [ForceRegime::ConcentratedSpring, ForceRegime::Fiber] {
            let mut observed = vec![];
            for enabled in [true, false] {
                let mut model = input.clone();
                model.stress_cfg.consider_rigid_zones = enabled;
                model.elements[0].force_regime = regime;
                let basis = match kind {
                    AnalysisKind::Incremental => StrengthBasis::MaterialStrength,
                    AnalysisKind::TimeHistory => StrengthBasis::Nominal,
                };
                let mut behavior =
                    build_nonlinear_behavior(&model.elements[0], &model, basis, kind, None);
                let du = LocalVec {
                    data: vec![0.0; behavior.n_dof()].into(),
                };
                behavior
                    .update_state_with_member_loads(&du, &loads, true, &Ctx { model: &model })
                    .unwrap();
                let response = behavior.state_frame_load_response().unwrap().unwrap();
                let f = response.physical_frame_end_force_global;
                assert!((f[2] + f[8] - 2000.0).abs() < 1e-6);
                assert!((1000.0 * f[8] - f[4] - f[10] - 1000000.0).abs() < 1e-5);
                observed.push(response.section.at(0.0).unwrap()[5]);
                if !enabled {
                    let mut baseline = model.clone();
                    baseline.stress_cfg.consider_rigid_zones = true;
                    baseline.elements[0].rigid_zone.length_i = 0.0;
                    baseline.elements[0].rigid_zone.length_j = 0.0;
                    let mut base = build_nonlinear_behavior(
                        &baseline.elements[0],
                        &baseline,
                        basis,
                        kind,
                        None,
                    );
                    base.update_state_with_member_loads(
                        &du,
                        &loads,
                        true,
                        &Ctx { model: &baseline },
                    )
                    .unwrap();
                    let expected = base.state_frame_load_response().unwrap().unwrap();
                    for (actual, expected) in f.iter().zip(expected.physical_frame_end_force_global)
                    {
                        assert!((actual - expected).abs() < 1e-6);
                    }
                }
            }
            assert!(
                (observed[0] - observed[1]).abs() > 1.0,
                "{kind:?} {regime:?}"
            );
        }
    }
}

#[test]
fn xyz_brace_uses_rigid_arm_rotation_and_physical_axis() {
    for moment in [-1000.0, 1000.0] {
        let mut model = scalar_axial_model(ElementKind::Brace, false);
        model.elements[0].end_offsets_mm = [[0.0; 3], [600.0, 0.0, -200.0]];
        model.elements[0].end_cond = [EndCondition::Pinned; 2];
        model.nodes[1].restraint = Dof6Mask(0b101111);
        model.nodes[1].support_spring = Some([0.0, 0.0, 0.0, 0.0, 2e8, 0.0]);
        model.load_cases[0].nodal[0].values = [0.0, 0.0, 0.0, 0.0, moment, 0.0];
        let theta = moment / (2e8 + 200000.0 * 360000.0);
        let expected_n = -200000.0 * 600.0 * theta;
        let result = linear_static_once(&model, model.load_cases[0].id).unwrap();
        approx::assert_relative_eq!(result.disp[1][4], theta, max_relative = 1e-10);
        approx::assert_relative_eq!(
            axial_force(&result, ElemId(0)),
            expected_n,
            max_relative = 1e-10
        );
        let forces = &result
            .member_forces
            .iter()
            .find(|(id, _)| *id == ElemId(0))
            .unwrap()
            .1;
        for (_, force) in &forces.at {
            assert_eq!(&force[1..], &[0.0; 5]);
        }
    }
}

#[test]
fn xyz_brace_unrestrained_rotation_is_rejected_without_artificial_stiffness() {
    let mut model = scalar_axial_model(ElementKind::Brace, false);
    model.elements[0].end_offsets_mm = [[100.0, 200.0, 300.0]; 2];
    model.nodes[1].restraint = Dof6Mask(0b100011);
    model.nodes[1].support_spring = None;
    let error = linear_static_once(&model, model.load_cases[0].id)
        .unwrap_err()
        .to_string();
    assert!(
        error.contains("特異") || error.contains("不安定"),
        "{error}"
    );
}

#[test]
fn xyz_brace_public_static_entries_return_reasons_for_invalid_geometry() {
    for case in 0..7 {
        let mut model = scalar_axial_model(ElementKind::Brace, false);
        match case {
            0 => model.elements[0].end_offsets_mm = [[0.0; 3], [0.0, 0.0, -1000.0]],
            1 => model.elements[0].end_offsets_mm[0][0] = f64::NAN,
            2 => model.elements[0].end_offsets_mm[1][2] = f64::INFINITY,
            3 => model.elements[0].nodes[0] = NodeId(99),
            4 => model.elements[0].nodes.clear(),
            5 => model.elements[0].local_axis.ref_vector = [f64::NAN, 0.0, 0.0],
            _ => model.nodes[1].coord[0] = f64::INFINITY,
        }
        let error = linear_static_once(&model, model.load_cases[0].id)
            .unwrap_err()
            .to_string();
        let item = ["実材軸長", "偏心", "偏心", "節点", "節点", "局所", "座標"][case];
        assert!(error.contains(item), "case={case}: {error}");
        assert!(crate::statics::analysis::Analysis::prepare(&model).is_err());
    }
}

fn timoshenko_member_load_model(kind: MemberLoadKind, axis: usize) -> Model {
    let mut dir = [0.0; 3];
    dir[axis] = 1.0;
    let mut model = ss_beam(4000.0, vec![MemberLoad::manual(ElemId(0), dir, kind)]);
    let section = &mut model.sections[0];
    section.area = 28800.0;
    section.iy = 138240000.0;
    section.iz = 34560000.0;
    section.as_y = 24000.0;
    section.as_z = 24000.0;
    model.materials[0].young = 10000.0;
    model.materials[0].shear = Some(666.67);
    model
}

fn assert_member_load_reference(actual: f64, expected: f64) {
    assert!(
        (actual - expected).abs() <= 1e-6 * expected.abs().max(1.0),
        "{actual} != {expected}"
    );
}

#[test]
fn timoshenko_point_load_matches_split_beam_reactions_and_support_rotations() {
    const A: f64 = 1000.0;
    const P: f64 = 5000.0;
    for (axis, rotation) in [(1, 5), (2, 4)] {
        for fixed in [true, false] {
            for rigid in [false, true] {
                let mut one =
                    timoshenko_member_load_model(MemberLoadKind::Point { a: A, p: P }, axis);
                for node in &mut one.nodes {
                    node.restraint = if fixed {
                        Dof6Mask::FIXED
                    } else {
                        Dof6Mask(63 ^ (1 << rotation))
                    };
                }
                if rigid {
                    one.elements[0].rigid_zone.length_i = 250.0;
                    one.elements[0].rigid_zone.length_j = 400.0;
                }
                let mut split = one.clone();
                split.nodes.push(Node {
                    id: NodeId(2),
                    coord: [A, 0.0, 0.0],
                    restraint: Dof6Mask::FREE,
                    mass: None,
                    story: None,
                    support_spring: None,
                });
                let mut right = split.elements[0].clone();
                right.id = ElemId(1);
                right.nodes[0] = NodeId(2);
                right.rigid_zone.length_i = 0.0;
                split.elements[0].nodes[1] = NodeId(2);
                split.elements[0].rigid_zone.length_j = 0.0;
                split.elements.push(right);
                let mut values = [0.0; 6];
                values[axis] = P;
                split.load_cases[0].member.clear();
                split.load_cases[0]
                    .nodal
                    .push(sepika_core::model::NodalLoad {
                        node: NodeId(2),
                        values,
                        name: String::new(),
                        source: sepika_core::model::LoadSource::Manual,
                    });

                let solve = |m: &Model| linear_static_once(m, m.load_cases[0].id).unwrap();
                let actual = solve(&one);
                let reference = solve(&split);
                if fixed {
                    let reactions = |m: &Model, result: &StaticOnce| {
                        let map = DofMap::build(m);
                        let reducer = Reducer::build(m, &map);
                        let case = &m.load_cases[0];
                        let stiffness =
                            StaticStiffness::build(m, &map, &reducer, case.kind.is_long_term())
                                .unwrap();
                        let entries: Vec<_> = stiffness
                            .behaviors
                            .iter()
                            .map(|(id, b, g)| (*id, b.as_ref(), g.as_slice()))
                            .collect();
                        let ledger = PhysicalLoadLedger::new(m, case).unwrap();
                        let mut u = vec![0.0; map.n_active()];
                        for (n, disp) in result.disp.iter().enumerate() {
                            for (d, &value) in disp.iter().enumerate() {
                                if let Some(i) = map.active(n * 6 + d) {
                                    u[i as usize] = value;
                                }
                            }
                        }
                        recover_static(m, &map, &u, &ledger, &entries, None)
                            .unwrap()
                            .1
                    };
                    let actual_reactions = reactions(&one, &actual);
                    let expected = reactions(&split, &reference);
                    let cmq = sepika_element::frame::member_load::cmq_with_rigid_zone(
                        &one,
                        &one.elements[0],
                        &one.load_cases[0].member,
                    )
                    .unwrap();
                    for node in 0..2 {
                        for dof in [axis, rotation] {
                            assert_member_load_reference(
                                actual_reactions[node][dof],
                                expected[node][dof],
                            );
                            assert_member_load_reference(
                                cmq.physical_frame_end_force_global[node * 6 + dof],
                                expected[node][dof],
                            );
                        }
                    }
                } else {
                    for node in 0..2 {
                        let expected = reference.disp[node][rotation];
                        assert!(expected.abs() > 1e-8);
                        assert!((actual.disp[node][rotation] / expected - 1.0).abs() <= 1e-6);
                    }
                }
            }
        }
    }
}

#[test]
fn timoshenko_point_load_fixed_end_moments_match_euler_limit() {
    let mut model = timoshenko_member_load_model(
        MemberLoadKind::Point {
            a: 1000.0,
            p: 5000.0,
        },
        2,
    );
    for node in &mut model.nodes {
        node.restraint = Dof6Mask::FIXED;
    }
    model.sections[0].as_y = 1e15;
    model.sections[0].as_z = 1e15;
    let result = linear_static_once(&model, model.load_cases[0].id).unwrap();
    let section = &result.member_forces[0].1;
    // 両端固定 Euler–Bernoulli 梁の端断面は Pab²/L² と Pa²b/L²（b は j 端から荷重点まで）。
    assert_member_load_reference(value_at(section, 0.0, 5), 2812500.0);
    assert_member_load_reference(value_at(section, 1.0, 5), 937500.0);
}

#[test]
fn timoshenko_partial_trapezoid_matches_complementary_energy_and_euler_limit() {
    let mut model = timoshenko_member_load_model(
        MemberLoadKind::Distributed {
            a: 350.0,
            b: 2600.0,
            w1: 2.0,
            w2: 5.0,
        },
        2,
    );
    for node in &mut model.nodes {
        node.restraint = Dof6Mask::FIXED;
    }
    // 断面の M・Q から補エネルギーを積分し、両端固定の不静定力に関する停留条件で算定。
    for (as_mm2, expected) in [
        (
            24000.0,
            [
                -4863.367954988264,
                3834372.628726527,
                3011.632045011735,
                2999650.808773473,
            ],
        ),
        (
            1e15,
            [
                -4876.890380859375,
                3861417.48046875,
                2998.109619140625,
                2972605.95703125,
            ],
        ),
    ] {
        model.sections[0].as_z = as_mm2;
        let section = linear_static_once(&model, model.load_cases[0].id)
            .unwrap()
            .member_forces
            .remove(0)
            .1;
        for (actual, expected) in [
            value_at(&section, 0.0, 1),
            value_at(&section, 0.0, 5),
            value_at(&section, 1.0, 1),
            value_at(&section, 1.0, 5),
        ]
        .into_iter()
        .zip(expected)
        {
            assert_member_load_reference(actual, expected);
        }
    }
}
