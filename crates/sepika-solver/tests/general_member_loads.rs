use sepika_core::dof::{Dof6Mask, DofMap};
use sepika_core::ids::*;
use sepika_core::model::*;
use sepika_element::behavior::{Ctx, LocalVec};
use sepika_element::factory::{build_nonlinear_behavior, StrengthBasis};
use sepika_solver::common::constraint::Reducer;
use sepika_solver::dynamic::damping::{Damping, DampingAccumulation, StiffnessKind};
use sepika_solver::dynamic::timehistory::{
    nonlinear_time_history_analysis, GroundMotion, NewmarkCfg, NonlinearThCfg, ResponseResult,
};
use sepika_solver::statics::linear::linear_static_once;

fn model(kind: ElementKind, cantilever: bool) -> Model {
    Model {
        nodes: (0..2)
            .map(|i| Node {
                id: NodeId(i),
                coord: [6000. * i as f64, 0., 0.],
                restraint: if i == 0 || !cantilever {
                    Dof6Mask::FIXED
                } else {
                    Dof6Mask(0b011101)
                },
                mass: Some([1.; 6]),
                story: None,
                support_spring: None,
            })
            .collect(),
        elements: vec![ElementData {
            id: ElemId(0),
            kind,
            nodes: smallvec::smallvec![NodeId(0), NodeId(1)],
            section: Some(SectionId(0)),
            local_axis: LocalAxis {
                ref_vector: [0., 1., 0.],
            },
            end_cond: [EndCondition::Fixed; 2],
            force_regime: ForceRegime::Fiber,
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.]; 2],
            plastic_zone: Some(600.),
            spring: None,
        }],
        sections: vec![Section {
            frame_use: Some(match kind {
                ElementKind::Brace => FrameSectionUse::Brace,
                _ => FrameSectionUse::Girder,
            }),
            area: 80000.,
            width: 200.,
            depth: 400.,
            iy: 80000. * 400. * 400. / 12.,
            iz: 80000. * 200. * 200. / 12.,
            j: 1e8,
            material: Some(MaterialId(0)),
            ..Section::zero(SectionId(0), "部材荷重独立梁".into())
        }],
        materials: vec![Material {
            id: MaterialId(0),
            name: "弾性範囲鋼".into(),
            category: MaterialCategory::Steel,
            young: 205000.,
            poisson: 0.3,
            density: 0.,
            shear: Some(80000.),
            fc: None,
            fy: Some(1e10),
            approved_rebar: Default::default(),
            strength_factor: None,
            concrete_class: Default::default(),
        }],
        load_cases: vec![LoadCase {
            origin: Default::default(),
            id: LoadCaseId(0),
            name: "元長期等分布".into(),
            kind: LoadCaseKind::Dead,
            nodal: vec![],
            member: vec![MemberLoad::manual(
                ElemId(0),
                [0., 1., 0.],
                MemberLoadKind::Distributed {
                    a: 0.,
                    b: 6000.,
                    w1: 1.,
                    w2: 1.,
                },
            )],
        }],
        ..Default::default()
    }
}

fn close(actual: f64, expected: f64) {
    assert!(
        (actual - expected).abs() <= 1e-7 * expected.abs().max(1.),
        "{actual} != {expected}"
    );
}

#[test]
fn eccentric_vertical_girder_self_weight_keeps_its_physical_line_of_action() {
    let kind = ElementKind::Beam;
    let mut model = model(kind, false);
    for node in &mut model.nodes {
        node.restraint = Dof6Mask::FREE;
    }
    model.elements[0].end_offsets_mm = [[1000.0, 0.0, 0.0], [-5000.0, 0.0, 3000.0]];
    let mut section = sepika_core::section_shape::SectionShape::SteelFlatBar {
        width: 200.0,
        thick: 400.0,
    }
    .to_section(SectionId(0), "鉛直実材軸の大梁".into());
    section.frame_use = Some(FrameSectionUse::Girder);
    section.material = Some(MaterialId(0));
    model.sections[0] = section;
    model.materials[0].density = 7.85e-9;
    let (nodal, member) =
        sepika_load::self_weight::self_weight_case_content(&model, &LoadCfg::default()).unwrap();
    assert!(nodal.is_empty());
    assert_eq!(member.len(), 1);
    model.load_cases[0].nodal = nodal;
    model.load_cases[0].member = member;
    model.validate_local_frames().unwrap();
    let map = DofMap::build(&model);
    let loads = sepika_solver::common::assemble::assemble_global_f(&model, &map, LoadCaseId(0));
    let mut total_force = [0.0; 3];
    let mut total_moment = [0.0; 3];
    for node in &model.nodes {
        let force = std::array::from_fn(|axis| {
            loads[map.active(node.id.index() * 6 + axis).unwrap() as usize]
        });
        let arm = sepika_core::geom::vec3::cross(node.coord, force);
        for axis in 0..3 {
            total_force[axis] += force[axis];
            total_moment[axis] +=
                loads[map.active(node.id.index() * 6 + 3 + axis).unwrap() as usize] + arm[axis];
        }
    }
    close(total_force[0], 0.0);
    close(total_force[1], 0.0);
    close(total_force[2], -18840.0);
    close(total_moment[0], 0.0);
    close(total_moment[1], 18840000.0);
    close(total_moment[2], 0.0);
}

fn run(model: &Model) -> ResponseResult {
    run_with_long_term(model, true).unwrap()
}

fn run_with_long_term(
    model: &Model,
    apply_long_term: bool,
) -> Result<ResponseResult, sepika_math::solver::SolveError> {
    run_with_tolerance(model, apply_long_term, 1e-9)
}

fn run_with_tolerance(
    model: &Model,
    apply_long_term: bool,
    tolerance: f64,
) -> Result<ResponseResult, sepika_math::solver::SolveError> {
    let map = DofMap::build(model);
    let reducer = Reducer::build(model, &map);
    nonlinear_time_history_analysis(
        model,
        &map,
        &reducer,
        &GroundMotion {
            dt: 0.001,
            accel_x: vec![0.; 4],
            accel_y: None,
        },
        &NewmarkCfg {
            beta: 0.25,
            gamma: 0.5,
            dt: 0.001,
        },
        &Damping::StiffnessProportional {
            h: 0.,
            omega: 1.,
            basis: StiffnessKind::Initial,
        },
        DampingAccumulation::NonCumulative,
        &[],
        &[],
        NonlinearThCfg {
            apply_long_term,
            record_every: Some(1),
            ..NonlinearThCfg::new(30, tolerance)
        },
    )
}

#[test]
fn all_fixed_static_keeps_udl_end_and_midspan_forces_for_each_input_kind() {
    let kind = ElementKind::Beam;
    let model = model(kind, false);
    let result = linear_static_once(&model, LoadCaseId(0)).unwrap();
    assert_eq!(result.member_forces.len(), 1);
    for &(x, f) in &result.member_forces[0].1.at {
        close(f[1], -3000. + 6000. * x);
        close(f[5], 3e6 - 18e6 * x + 18e6 * x * x);
    }
}

#[test]
fn cantilever_long_term_material_response_and_records_match_independent_elastic_values() {
    let kind = ElementKind::Beam;
    let model = model(kind, true);
    let result = run(&model);
    let record = result.recording.unwrap();
    for frame in &record.member_forces {
        let at = &frame[0].as_ref().unwrap().at;
        close(at[0].1[1], -6000.);
        close(at[0].1[5], 18e6);
        close(at[1].1[1], 0.);
        close(at[1].1[5], 0.);
    }
    for &(x, f) in &record.peak_member_forces[0].as_ref().unwrap().at {
        close(f[5], 18e6 * (1. - x).powi(2));
    }
}

#[test]
fn zero_reduced_gravity_retains_loaded_fixed_beam_at_initial_and_following_records() {
    let kind = ElementKind::Beam;
    let mut model = model(kind, false);
    let mut node = model.nodes[1].clone();
    node.id = NodeId(2);
    node.coord[0] = 7000.;
    node.restraint = Dof6Mask(0b111110);
    model.nodes.push(node);
    let mut extra = model.elements[0].clone();
    extra.id = ElemId(1);
    extra.nodes = smallvec::smallvec![NodeId(1), NodeId(2)];
    extra.plastic_zone = Some(100.);
    model.elements.push(extra);
    let map = DofMap::build(&model);
    let reducer = Reducer::build(&model, &map);
    assert_eq!(reducer.n_indep, 1);
    let result = run(&model);
    assert!(result.applied_long_term);
    let record = result.recording.unwrap();
    for frame in &record.member_forces {
        let at = &frame[0].as_ref().unwrap().at;
        close(at[0].1[1], -3000.);
        close(at[1].1[1], 3000.);
        close(at[0].1[5], 3e6);
        close(at[1].1[5], 3e6);
    }
    for &(x, f) in &record.peak_member_forces[0].as_ref().unwrap().at {
        close(f[5], 3e6 - 18e6 * x + 18e6 * x * x);
    }
}

#[test]
fn load_only_updates_material_end_equilibrium_work_and_checkpoint_without_accumulation() {
    for fy in [235., 1e10] {
        let mut model = model(ElementKind::Beam, false);
        model.materials[0].fy = Some(fy);
        let ctx = Ctx { model: &model };
        let build = || {
            build_nonlinear_behavior(
                &model.elements[0],
                &model,
                StrengthBasis::Nominal,
                AnalysisKind::TimeHistory,
                None,
            )
        };
        let mut member = build();
        let zero = LocalVec {
            data: smallvec::smallvec![0.; 12],
        };
        for factor in [1., 0.5, 1., 0.] {
            let loads = if factor == 0. {
                vec![]
            } else {
                vec![MemberLoad::manual(
                    ElemId(0),
                    [0., 1., 0.],
                    MemberLoadKind::Distributed {
                        a: 0.,
                        b: 6000.,
                        w1: factor,
                        w2: factor,
                    },
                )]
            };
            member
                .update_state_with_member_loads(&zero, &loads, true, &ctx)
                .unwrap();
            let response = member.state_frame_load_response().unwrap().unwrap();
            let f = response.physical_frame_end_force_global;
            close(f[1], -3000. * factor);
            close(f[7], -3000. * factor);
            close(f[5], -3e6 * factor);
            close(f[11], 3e6 * factor);
            close(f[1] + f[7] + 6000. * factor, 0.);
            close(f[5] + f[11] + 6000. * f[7] + 18e6 * factor, 0.);
            let virtual_work = f[1] * 0.1 + f[5] * 0.0001 - f[7] * 0.3 - f[11] * 0.0002;
            close(virtual_work, -300. * factor);
            for section in member.fiber_section_states().unwrap() {
                let material_moment: f64 = section
                    .fibers
                    .iter()
                    .map(|fiber| -205000. * fiber.strain * fiber.area * fiber.y)
                    .sum();
                close(material_moment, 3e6 * factor);
            }
            let checkpoint = member.serialize_checkpoint();
            let mut resumed = build();
            resumed.deserialize_checkpoint(&checkpoint).unwrap();
            assert_eq!(resumed.serialize_checkpoint(), checkpoint);
            assert_eq!(
                resumed.internal_force(&ctx).data,
                member.internal_force(&ctx).data
            );
            assert_eq!(
                resumed.tangent_stiffness(&ctx).data,
                member.tangent_stiffness(&ctx).data
            );
            assert_eq!(
                resumed.state_member_forces(&ctx).unwrap().at,
                member.state_member_forces(&ctx).unwrap().at
            );
            let mut invalid = model.load_cases[0].member[0].clone();
            invalid.elem = ElemId(999);
            assert!(member
                .update_state_with_member_loads(&zero, &[invalid], true, &ctx)
                .is_err());
            assert_eq!(member.serialize_checkpoint(), checkpoint);
        }
    }
}

#[test]
fn plastic_fixed_mp_member_load_clear_retains_history_and_support_moments() {
    let kind = ElementKind::Beam;
    let mut model = model(kind, false);
    model.materials[0].fy = Some(235.);
    let ctx = Ctx { model: &model };
    let mut member = build_nonlinear_behavior(
        &model.elements[0],
        &model,
        StrengthBasis::Nominal,
        AnalysisKind::TimeHistory,
        None,
    );
    let zero = LocalVec {
        data: smallvec::smallvec![0.; 12],
    };
    let loads = [MemberLoad::manual(
        ElemId(0),
        [0., 1., 0.],
        MemberLoadKind::Distributed {
            a: 0.,
            b: 6000.,
            w1: 1000.,
            w2: 1000.,
        },
    )];
    member
        .update_state_with_member_loads(&zero, &loads, true, &ctx)
        .unwrap();
    assert!(member
        .fiber_section_states()
        .unwrap()
        .iter()
        .flat_map(|s| &s.fibers)
        .any(|f| f.yield_ratio > 1.));
    member
        .update_state_with_member_loads(&zero, &[], false, &ctx)
        .unwrap();
    let response = member.state_frame_load_response().unwrap().unwrap();
    assert!(response.physical_frame_end_force_global[5].abs() > 1e6);
    close(response.physical_frame_end_force_global[1], 0.);
    close(response.physical_frame_end_force_global[7], 0.);
    assert!(
        (response.physical_frame_end_force_global[5]
            + response.physical_frame_end_force_global[11])
            .abs()
            < 1e-5
    );
}

#[test]
fn mixed_time_history_member_rhs_keeps_axial_displacement_and_physical_records() {
    let kind = ElementKind::Beam;
    let mut model = model(kind, false);
    let mut node = model.nodes[1].clone();
    node.id = NodeId(2);
    node.coord[0] = 7000.;
    node.restraint = Dof6Mask(0b111110);
    model.nodes.push(node);
    let mut legacy = model.elements[0].clone();
    legacy.id = ElemId(1);
    legacy.kind = ElementKind::Beam;
    legacy.force_regime = ForceRegime::ConcentratedSpring;
    legacy.nodes = smallvec::smallvec![NodeId(1), NodeId(2)];
    legacy.plastic_zone = Some(100.);
    model.elements.push(legacy);
    model.load_cases[0].member.push(MemberLoad::manual(
        ElemId(1),
        [1., 0., 0.],
        MemberLoadKind::Distributed {
            a: 0.,
            b: 1000.,
            w1: 2.,
            w2: 2.,
        },
    ));
    for (i, expected) in [true, true].into_iter().enumerate() {
        let behavior = build_nonlinear_behavior(
            &model.elements[i],
            &model,
            StrengthBasis::Nominal,
            AnalysisKind::TimeHistory,
            None,
        );
        assert_eq!(behavior.owns_frame_member_loads(), expected);
    }
    let record = run(&model).recording.unwrap();
    for (u, frame) in record.node_disp.iter().zip(&record.member_forces) {
        close(u[2][0], 1e6 / (205000. * 80000.));
        let owner = &frame[0].as_ref().unwrap().at;
        close(owner[0].1[1], -3000.);
        close(owner[1].1[1], 3000.);
        close(owner[0].1[5], 3e6);
        close(owner[1].1[5], 3e6);
        let legacy = &frame[1].as_ref().unwrap().at;
        close(legacy[0].1[0], 2000.);
        close(legacy[1].1[0], 0.);
        let support_reaction_n = -legacy[0].1[0];
        close(support_reaction_n, -2000.);
        close(support_reaction_n + 2000., 0.);
        let nodal_virtual_work_nmm = -legacy[0].1[0] * 0.1 + legacy[1].1[0] * -0.3;
        close(nodal_virtual_work_nmm, -200.);
    }
    for &(x, f) in &record.peak_member_forces[0].as_ref().unwrap().at {
        close(f[5], 3e6 - 18e6 * x + 18e6 * x * x);
    }
}

#[test]
fn all_fixed_time_history_retains_loaded_end_forces_at_every_recorded_step() {
    let kind = ElementKind::Beam;
    let model = model(kind, false);
    let map = DofMap::build(&model);
    let reducer = Reducer::build(&model, &map);
    assert_eq!(reducer.n_indep, 0);
    for enabled in [true, false] {
        let result = run_with_long_term(&model, enabled).unwrap();
        assert_eq!(result.time, vec![0.0, 0.001, 0.002, 0.003]);
        let record = result.recording.unwrap();
        assert_eq!(record.member_forces.len(), 4);
        let factor = if enabled { 1.0 } else { 0.0 };
        for frame in &record.member_forces {
            let at = &frame[0].as_ref().unwrap().at;
            close(at[0].1[1], factor * -3000.0);
            close(at[1].1[1], factor * 3000.0);
            close(at[0].1[5], factor * 3e6);
            close(at[1].1[5], factor * 3e6);
        }
        for &(x, f) in &record.peak_member_forces[0].as_ref().unwrap().at {
            close(f[1], factor * (-3000.0 + 6000.0 * x));
            close(f[5], factor * (3e6 - 18e6 * x + 18e6 * x * x));
        }
        assert!(record
            .node_disp
            .iter()
            .flatten()
            .flatten()
            .all(|v| *v == 0.0));
    }
}

#[test]
fn all_fixed_time_history_reports_member_load_failure_and_keeps_empty_model_uncomputed() {
    let mut model = model(ElementKind::Beam, false);
    model.load_cases[0].member[0].kind = MemberLoadKind::Distributed {
        a: 0.0,
        b: 6000.0,
        w1: f64::MAX,
        w2: f64::MAX,
    };
    let error = run_with_long_term(&model, true).unwrap_err().to_string();
    assert!(
        error.contains("0") && (error.contains("要素") || error.contains("部材")),
        "{error}"
    );
    let empty = run(&Model::default());
    assert!(empty.time.is_empty());
    assert!(empty.recording.is_none());
}

#[test]
fn concentrated_axial_cantilever_public_time_history_records_equilibrium_and_reaction() {
    let mut model = model(ElementKind::Beam, false);
    model.elements[0].force_regime = ForceRegime::ConcentratedSpring;
    model.nodes[1].coord[0] = 1000.0;
    model.nodes[1].restraint = Dof6Mask(0b111110);
    model.load_cases[0].member = vec![MemberLoad::manual(
        ElemId(0),
        [1.0, 0.0, 0.0],
        MemberLoadKind::Distributed {
            a: 0.0,
            b: 1000.0,
            w1: 2.0,
            w2: 2.0,
        },
    )];
    let record = run(&model).recording.unwrap();
    for (u, frame) in record.node_disp.iter().zip(&record.member_forces) {
        close(u[1][0], 0.00006097560975609757);
        let at = &frame[0].as_ref().unwrap().at;
        close(at[0].1[0], 2000.0);
        close(at[1].1[0], 0.0);
        let f = concentrated_internal_force_at_record(&model, u);
        close(f[0], -2000.0);
        close(f[6], 0.0);
        close(f[0] + f[6] + 2000.0, 0.0);
    }
    for &(x, f) in &record.peak_member_forces[0].as_ref().unwrap().at {
        close(f[0], 2000.0 * (1.0 - x));
    }
    let midpoint = record.peak_member_forces[0]
        .as_ref()
        .unwrap()
        .at
        .iter()
        .find(|(x, _)| *x == 0.5)
        .expect("中央評価点を保持する");
    close(midpoint.1[0], 1000.0);
}

fn concentrated_internal_force_at_record(model: &Model, u: &[[f64; 6]]) -> Vec<f64> {
    let mut member = build_nonlinear_behavior(
        &model.elements[0],
        model,
        StrengthBasis::Nominal,
        AnalysisKind::TimeHistory,
        None,
    );
    let displacement = LocalVec {
        data: u.iter().flatten().copied().collect(),
    };
    let ctx = Ctx { model };
    member
        .update_state_with_member_loads(&displacement, &model.load_cases[0].member, true, &ctx)
        .unwrap();
    member.internal_force(&ctx).data.to_vec()
}

#[test]
fn concentrated_transverse_public_time_history_records_udl_and_point_equilibrium() {
    for point in [false, true] {
        let mut model = model(ElementKind::Beam, true);
        model.elements[0].force_regime = ForceRegime::ConcentratedSpring;
        if point {
            model.load_cases[0].member[0].kind = MemberLoadKind::Point {
                a: 3000.0,
                p: 6000.0,
            };
        }
        let record = run_with_tolerance(&model, true, 1e-6)
            .unwrap()
            .recording
            .unwrap();
        for (u, frame) in record.node_disp.iter().zip(&record.member_forces) {
            let at = &frame[0].as_ref().unwrap().at;
            close(at[0].1[1], -6000.0);
            close(at[0].1[5], 18e6);
            close(at[1].1[1], 0.0);
            close(at[1].1[5], 0.0);
            let f = concentrated_internal_force_at_record(&model, u);
            close(f[1], -6000.0);
            close(f[5], -18e6);
            close(f[7], 0.0);
            close(f[11], 0.0);
            close(f[1] + f[7] + 6000.0, 0.0);
            close(f[5] + f[11] + 6000.0 * f[7] + 18e6, 0.0);
        }
        for &(x, f) in &record.peak_member_forces[0].as_ref().unwrap().at {
            let expected = if point {
                36e6 * (0.5 - x).max(0.0)
            } else {
                18e6 * (1.0 - x).powi(2)
            };
            close(f[5], expected);
        }
    }
}

#[test]
fn 梁両端の負勾配を保ちその方向の粘性減衰をゼロにする() {
    use sepika_element::behavior::{ElementBehavior, LocalMat};
    use sepika_element::frame::{beam::BeamElement, concentrated::ConcentratedSpringBeam};
    use sepika_material::{HysteresisMaterial, HysteresisRule};
    use sepika_math::sparse::{assemble_csc, sparse_matvec};
    let mut model = model(ElementKind::Beam, false);
    model.nodes[1].coord[0] = 3000.;
    model.sections[0].iy = 1e8;
    model.sections[0].iz = 1e8;
    let ctx = Ctx { model: &model };
    let spring = || {
        Box::new(HysteresisMaterial::new(HysteresisRule::MaxPointOriented {
            crack: (1e6, 1e-6),
            yield_point: (1e7, 1e-4),
            ultimate: (9e6, 0.0011),
        }))
    };
    let mut beam = ConcentratedSpringBeam::new(
        BeamElement::new(&model.elements[0], &model),
        spring(),
        spring(),
    );
    let matrix = |a: LocalMat| assemble_csc(12, a.to_triplets(&(0..12).collect::<Vec<_>>()));
    let initial = matrix(beam.tangent_stiffness(&ctx));
    let step_rad = (0.0005 + 9.6e6 / (2. * 205000. * 1e8 / 3000.)) / 100.;
    for _ in 0..100 {
        let du = LocalVec {
            data: smallvec::smallvec![0., 0., 0., 0., 0., step_rad, 0., 0., 0., 0., 0., -step_rad],
        };
        beam.update_state(&du, false, &ctx).unwrap();
        beam.commit_state();
    }
    let kt = matrix(beam.tangent_stiffness(&ctx));
    let mut v = [0.; 12];
    v[5] = 0.001;
    v[11] = -0.001;
    close(sparse_matvec(&kt, &v)[5], -1_078_947.3684210528);
    let mut rigid = [0.; 12];
    rigid[1] = 1.;
    rigid[7] = 1.;
    for basis in [StiffnessKind::Tangent, StiffnessKind::TangentConstantH] {
        let damping = Damping::StiffnessProportional {
            h: 0.05,
            omega: 10.,
            basis,
        };
        let c = damping
            .assemble_c_tangent(&assemble_csc(12, vec![]), &kt, &initial, &v)
            .unwrap();
        let f = sparse_matvec(&c, &v);
        assert!(f[5].abs() < 1e-7 && f[11].abs() < 1e-7);
        assert!(sparse_matvec(&c, &rigid).iter().all(|f| f.abs() < 1e-8));
    }
    close(beam.internal_force(&ctx).data[5], 9_600_000.);
    close(beam.internal_force(&ctx).data[11], -9_600_000.);
}

#[test]
fn committed_bilinear_end_springs_propagate_into_tangent_damping_matrix() {
    use sepika_element::behavior::ElementBehavior;
    use sepika_element::frame::beam::BeamElement;
    use sepika_element::frame::concentrated::ConcentratedSpringBeam;
    use sepika_material::uniaxial::Bilinear;
    use sepika_math::sparse::{assemble_csc, sparse_matvec, Triplet};

    let mut model = model(ElementKind::Beam, false);
    model.nodes[1].coord[0] = 3000.0;
    model.sections[0].iy = 1e8;
    model.sections[0].iz = 1e8;
    let ctx = Ctx { model: &model };
    let elastic = BeamElement::new(&model.elements[0], &model);
    let mut member = ConcentratedSpringBeam::new(
        elastic,
        Box::new(Bilinear::new(1e12, 1e7, 0.01)),
        Box::new(Bilinear::new(1e12, 1e7, 0.01)),
    );
    let initial = member.tangent_stiffness(&ctx);
    let initial_k = initial.get(5, 5) - initial.get(5, 11);
    let kb = 2.0 * 205000.0 * 1e8 / 3000.0;
    let theta = 0.0011 + 20_900_000.0 / kb;
    let displacement = LocalVec {
        data: smallvec::smallvec![0., 0., 0., 0., 0., theta, 0., 0., 0., 0., 0., -theta],
    };
    member.update_state(&displacement, false, &ctx).unwrap();
    let scalar = |k: f64| {
        assemble_csc(
            1,
            vec![Triplet {
                row: 0,
                col: 0,
                val: k,
            }],
        )
    };
    let damping = Damping::StiffnessProportional {
        h: 0.02,
        omega: 10.0,
        basis: StiffnessKind::Tangent,
    };
    let mass = scalar(1.0);
    let before = member.tangent_stiffness(&ctx);
    let before_k = before.get(5, 5) - before.get(5, 11);
    let before_c = damping
        .assemble_c_tangent(&mass, &scalar(before_k), &scalar(before_k), &[1.0])
        .unwrap();
    let before_force = member.internal_force(&ctx).data[5];
    member.commit_state();
    let after = member.tangent_stiffness(&ctx);
    let after_k = after.get(5, 5) - after.get(5, 11);
    let after_c = damping
        .assemble_c_tangent(&mass, &scalar(after_k), &scalar(before_k), &[1.0])
        .unwrap();
    let before_damping = sparse_matvec(&before_c, &[0.001])[0];
    let after_damping = sparse_matvec(&after_c, &[0.001])[0];
    println!("commit: K {before_k} -> {after_k}; C*v (v=0.001) {before_damping} -> {after_damping}; force {before_force} -> {}", member.internal_force(&ctx).data[5]);
    close(before_force, 20_900_000.0);
    close(member.internal_force(&ctx).data[5], 20_900_000.0);
    close(before_damping, 23_098.591_549_295_776);
    close(after_damping, 0.004 * after_k * 0.001);
    let initial_damping = Damping::StiffnessProportional {
        h: 0.02,
        omega: 10.0,
        basis: StiffnessKind::Initial,
    };
    // kbとばね剛性1e12の直列柔性から、初期モード剛性は13,482,407,102.92668。
    for tangent in [before_k, after_k] {
        let c = initial_damping
            .assemble_c_tangent(&mass, &scalar(tangent), &scalar(initial_k), &[1.0])
            .unwrap();
        close(sparse_matvec(&c, &[0.001])[0], 53_929.628_411_707_07);
    }
    member
        .update_state(
            &LocalVec {
                data: smallvec::smallvec![0.; 12],
            },
            false,
            &ctx,
        )
        .unwrap();
    let same = member.tangent_stiffness(&ctx);
    let c = initial_damping
        .assemble_c_tangent(
            &mass,
            &scalar(same.get(5, 5) - same.get(5, 11)),
            &scalar(initial_k),
            &[1.0],
        )
        .unwrap();
    close(sparse_matvec(&c, &[0.001])[0], 53_929.628_411_707_07);
    let snapshot = member.snapshot_state();
    for (delta, expected_damping) in [
        (1e-7, 23_098.591_549_295_776),
        (-1e-7, 53_929.628_411_707_07),
    ] {
        let increment = LocalVec {
            data: smallvec::smallvec![0., 0., 0., 0., 0., delta, 0., 0., 0., 0., 0., -delta],
        };
        member.update_state(&increment, false, &ctx).unwrap();
        let k = member.tangent_stiffness(&ctx);
        let k_mode = k.get(5, 5) - k.get(5, 11);
        let c = damping
            .assemble_c_tangent(&mass, &scalar(k_mode), &scalar(before_k), &[1.0])
            .unwrap();
        close(sparse_matvec(&c, &[0.001])[0], expected_damping);
        member.restore_state(snapshot.as_ref());
    }
}

#[test]
fn plastic_end_springs_public_time_history_with_tangent_damping_remains_finite() {
    let mut model = model(ElementKind::Beam, false);
    model.nodes[1].coord[0] = 3000.0;
    for node in &mut model.nodes {
        node.restraint = Dof6Mask(0b011111);
    }
    model.sections[0].iy = 1e8;
    model.sections[0].iz = 1e8;
    model.materials[0].fy = Some(20.0);
    model.elements[0].force_regime = ForceRegime::ConcentratedSpring;
    model.load_cases.clear();
    let map = DofMap::build(&model);
    let reducer = Reducer::build(&model, &map);
    let response = nonlinear_time_history_analysis(
        &model,
        &map,
        &reducer,
        &GroundMotion {
            dt: 1e-5,
            accel_x: vec![0.; 6],
            accel_y: None,
        },
        &NewmarkCfg {
            beta: 0.25,
            gamma: 0.5,
            dt: 1e-5,
        },
        &Damping::StiffnessProportional {
            h: 0.02,
            omega: 10.,
            basis: StiffnessKind::Tangent,
        },
        DampingAccumulation::NonCumulative,
        &[0.002, -0.002],
        &[0.001, -0.001],
        NonlinearThCfg {
            apply_long_term: false,
            record_every: Some(1),
            ..NonlinearThCfg::new(50, 1e-6)
        },
    )
    .unwrap();
    let record = response.recording.unwrap();
    println!(
        "public plastic TH: nonconverged={}, rotations={:?}",
        response.non_converged_steps,
        record
            .node_disp
            .iter()
            .map(|frame| [frame[0][5], frame[1][5]])
            .collect::<Vec<_>>()
    );
    assert_eq!(response.non_converged_steps, 0);
    assert_eq!(record.frame_time.len(), 6);
    assert!(record
        .node_disp
        .iter()
        .flatten()
        .flatten()
        .all(|x| x.is_finite()));
    let moment_nmm = record.member_forces[0][0].as_ref().unwrap().at[0].1[5].abs();
    assert!((moment_nmm - 10_000_000.).abs() < 0.01, "{moment_nmm}");
}

#[test]
fn initial_stiffness_damping_public_time_history_keeps_unloaded_basis_after_plasticity() {
    let mut model = model(ElementKind::Beam, false);
    model.nodes[1].coord[0] = 3000.0;
    for node in &mut model.nodes {
        node.restraint = Dof6Mask(0b011111);
    }
    model.sections[0].iy = 1e8;
    model.sections[0].iz = 1e8;
    model.materials[0].fy = Some(20.0);
    model.elements[0].force_regime = ForceRegime::ConcentratedSpring;
    model.load_cases[0].member.clear();
    model.load_cases[0].nodal = vec![
        NodalLoad {
            node: NodeId(0),
            values: [0., 0., 0., 0., 0., 10_900_000.],
            name: String::new(),
            source: LoadSource::Manual,
        },
        NodalLoad {
            node: NodeId(1),
            values: [0., 0., 0., 0., 0., -10_900_000.],
            name: String::new(),
            source: LoadSource::Manual,
        },
    ];
    // 完全塑性の梁だけでは降伏モーメントを超える初期載荷と釣り合わない。
    let support_nmm_per_rad = 1.0e9;
    for node in &mut model.nodes {
        node.support_spring = Some([0., 0., 0., 0., 0., support_nmm_per_rad]);
    }
    let map = DofMap::build(&model);
    let reducer = Reducer::build(&model, &map);
    // 両端逆向きの純曲げモードは 2EI/L。節点回転慣性は各1。
    let k_initial = 44_000_000_000.0 / 3.0;
    let c_initial = 176_000_000.0 / 3.0;
    let dt = 1e-6;
    let v0 = -0.001;
    for apply_long_term in [false, true] {
        for accumulation in [
            DampingAccumulation::NonCumulative,
            DampingAccumulation::Cumulative,
        ] {
            let response = nonlinear_time_history_analysis(
                &model,
                &map,
                &reducer,
                &GroundMotion {
                    dt,
                    accel_x: vec![0.; 6],
                    accel_y: None,
                },
                &NewmarkCfg {
                    beta: 0.25,
                    gamma: 0.5,
                    dt,
                },
                &Damping::StiffnessProportional {
                    h: 0.02,
                    omega: 10.,
                    basis: StiffnessKind::Initial,
                },
                accumulation,
                if apply_long_term {
                    &[]
                } else {
                    &[0.002, -0.002]
                },
                &[v0, -v0],
                NonlinearThCfg {
                    apply_long_term,
                    record_every: Some(1),
                    ..NonlinearThCfg::new(50, 1e-8)
                },
            )
            .unwrap();
            assert_eq!(response.non_converged_steps, 0);
            let record = response.recording.unwrap();
            assert_eq!(record.frame_time.len(), 6);
            let theta0 = record.node_disp[0][0][5];
            let moment0 = record.member_forces[0][0].as_ref().unwrap().at[0].1[5].abs();
            assert!((moment0 - 10_000_000.).abs() < 0.01, "{moment0}");
            assert!(
                (theta0 - if apply_long_term { 0.0009 } else { 0.002 }).abs() < 1e-9,
                "{theta0}"
            );
            let moment0 = moment0 + support_nmm_per_rad * theta0;
            let torque = if apply_long_term { 10_900_000. } else { 0. };
            let mut velocity = v0;
            let mut acceleration = torque - moment0 - c_initial * velocity;
            for pair in record.node_disp.windows(2) {
                let delta = pair[1][0][5] - pair[0][0][5];
                let next_acceleration = 4. * (delta - dt * velocity) / (dt * dt) - acceleration;
                let next_velocity = 2. * delta / dt - velocity;
                let moment = moment0 + k_initial * (pair[1][0][5] - theta0);
                let residual = next_acceleration + c_initial * next_velocity + moment - torque;
                assert!(residual.abs() < 0.1, "long_term={apply_long_term}, accumulation={accumulation:?}, residual={residual}");
                assert!(pair[1][0][5] < theta0);
                velocity = next_velocity;
                acceleration = next_acceleration;
            }
        }
    }
}
