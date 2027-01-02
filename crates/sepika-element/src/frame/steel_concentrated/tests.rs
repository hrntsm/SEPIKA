use crate::behavior::{Ctx, ElementBehavior, LocalVec};
use crate::factory::{build_behavior, build_nonlinear_behavior, AnalysisKind, StrengthBasis};
use sepika_core::dof::Dof6Mask;
use sepika_core::ids::{ElemId, MaterialId, NodeId, SectionId};
use sepika_core::model::{
    ElementData, ElementKind, EndCondition, ForceRegime, FrameSectionUse, LocalAxis, Material,
    MaterialCategory, MemberLoad, MemberLoadKind, Model, Node, RigidZone,
};
use sepika_core::section_shape::SectionShape;
use smallvec::{smallvec, SmallVec};

const LENGTH_MM: f64 = 4000.0;
const YOUNG_MPA: f64 = 205_000.0;
const YIELD_MPA: f64 = 235.0;
const OUTER_MM: f64 = 200.0;
const INNER_MM: f64 = 184.0;

fn pipe_model() -> Model {
    let shape = SectionShape::SteelPipe {
        outer_dia: OUTER_MM,
        thick: (OUTER_MM - INNER_MM) / 2.0,
    };
    let mut section = shape.to_section(SectionId(0), "鋼管".into());
    section.material = Some(MaterialId(0));
    let node = |id: u32, x_mm| Node {
        id: NodeId(id),
        coord: [x_mm, 0.0, 0.0],
        restraint: Dof6Mask::FREE,
        mass: None,
        story: None,
        support_spring: None,
    };
    Model {
        nodes: vec![node(0, 0.0), node(1, LENGTH_MM)],
        sections: vec![section],
        elements: vec![ElementData {
            id: ElemId(0),
            kind: ElementKind::Beam,
            nodes: smallvec![NodeId(0), NodeId(1)],
            section: Some(SectionId(0)),
            local_axis: LocalAxis {
                ref_vector: [0.0, 1.0, 0.0],
            },
            end_cond: [EndCondition::Fixed; 2],
            force_regime: ForceRegime::ConcentratedSpring,
            rigid_zone: RigidZone::default(),
            end_offsets_mm: [[0.0; 3]; 2],
            plastic_zone: None,
            spring: None,
        }],
        materials: vec![Material {
            id: MaterialId(0),
            name: "試験鋼".into(),
            category: MaterialCategory::Steel,
            young: YOUNG_MPA,
            poisson: 0.3,
            density: 0.0,
            shear: None,
            fc: None,
            fy: Some(YIELD_MPA),
            approved_rebar: Default::default(),
            strength_factor: None,
            concrete_class: Default::default(),
        }],
        ..Model::default()
    }
}

fn h_model() -> Model {
    let mut model = pipe_model();
    let shape = SectionShape::SteelH {
        height: 400.0,
        width: 200.0,
        web_thick: 8.0,
        flange_thick: 13.0,
        root_r: None,
    };
    model.sections[0] = shape.to_section(SectionId(0), "H形鋼".into());
    model.sections[0].material = Some(MaterialId(0));
    model
}

fn incremental(model: &Model) -> Box<dyn ElementBehavior> {
    build_nonlinear_behavior(
        &model.elements[0],
        model,
        StrengthBasis::Nominal,
        AnalysisKind::Incremental,
        None,
    )
}

fn displacement(components: &[(usize, f64)]) -> LocalVec {
    let mut data = SmallVec::from_elem(0.0, 12);
    for &(dof, value) in components {
        data[dof] = value;
    }
    LocalVec { data }
}

fn face_forces(beam: &dyn ElementBehavior) -> [f64; 12] {
    beam.state_frame_load_response()
        .unwrap()
        .unwrap()
        .flex_face_force_local
}

fn close(actual: f64, expected: f64, tolerance: f64) {
    assert!(
        (actual - expected).abs() <= tolerance,
        "{actual} != {expected}"
    );
}

#[test]
fn 長期曲げを省略した鋼管ばねは両軸の固定端曲げを保持して増分だけで降伏する() {
    let model = pipe_model();
    let ctx = Ctx { model: &model };
    let loads = [[0., 1., 0.], [0., 0., 1.]].map(|dir| {
        MemberLoad::manual(
            ElemId(0),
            dir,
            MemberLoadKind::Distributed {
                a: 0.,
                b: LENGTH_MM,
                w1: 40.,
                w2: 40.,
            },
        )
    });
    let mut face = [0.; 12];
    // 直交2方向の等分布荷重による固定端曲げは各軸 wL²/12。
    let m = 160e6 / 3.;
    face[4] = m;
    face[5] = -m;
    face[10] = -m;
    face[11] = m;
    let prepared =
        crate::factory::prepare_nonlinear_elements(&model, AnalysisKind::Incremental).unwrap();
    for omit in [false, true] {
        let mut beam = prepared
            .build_with_frame_reference(&[], &Default::default(), &[omit.then_some(face)])
            .remove(0);
        beam.update_state_with_member_loads(&displacement(&[]), &loads, true, &ctx)
            .unwrap();
        let yielded = beam
            .steel_end_plasticity()
            .unwrap()
            .map(|end| end.has_plastic_rotation);
        assert_eq!(yielded, [!omit; 2]);
        if omit {
            let forces = face_forces(beam.as_ref());
            for i in [4, 5, 10, 11] {
                close(forces[i], face[i], 1e-5);
            }
            close(forces[1], -80000., 1e-5);
            beam.update_state_with_member_loads(&displacement(&[(5, 0.1)]), &loads, true, &ctx)
                .unwrap();
            assert!(beam.steel_end_plasticity().unwrap()[0].has_plastic_rotation);
        }
    }
}

#[test]
fn 鋼管の軸降伏は増分と時刻歴で同じ板厚の材料強度を使う() {
    let mut model = pipe_model();
    model.materials[0].name = "STK400".into();
    model.materials[0].fy = Some(400.);
    for kind in [AnalysisKind::Incremental, AnalysisKind::TimeHistory] {
        let mut beam = crate::factory::prepare_nonlinear_elements(&model, kind)
            .unwrap()
            .build(&[])
            .remove(0);
        beam.update_state(&displacement(&[(6, 10.)]), true, &Ctx { model: &model })
            .unwrap();
        // 外径200 mm、板厚8 mm、材料強度258.5 N/mm²。
        close(face_forces(beam.as_ref())[6], 1_247_388.212_664, 1e-4);
    }
}

#[test]
fn axial_yield_is_perfectly_plastic_in_both_analysis_kinds() {
    let model = pipe_model();
    let ctx = Ctx { model: &model };
    let mut beam = incremental(&model);
    let area_mm2 = std::f64::consts::PI * (OUTER_MM.powi(2) - INNER_MM.powi(2)) / 4.0;
    let yield_n = YIELD_MPA * area_mm2;
    let yield_extension_mm = LENGTH_MM * YIELD_MPA / YOUNG_MPA;

    beam.update_state(&displacement(&[(6, 2.0 * yield_extension_mm)]), true, &ctx)
        .unwrap();
    close(face_forces(beam.as_ref())[6], yield_n, 1e-4);
    close(beam.tangent_stiffness(&ctx).get(6, 6), 0.0, 1e-5);
    let [i, j] = beam.steel_end_plasticity().unwrap();
    close(
        i.deformation[0] + j.deformation[0],
        yield_extension_mm,
        1e-9,
    );
    assert!(!i.has_plastic_rotation && !j.has_plastic_rotation);

    beam.update_state(
        &displacement(&[(6, -0.5 * yield_extension_mm)]),
        false,
        &ctx,
    )
    .unwrap();
    close(face_forces(beam.as_ref())[6], yield_n / 2.0, 1e-4);
    close(
        beam.tangent_stiffness(&ctx).get(6, 6),
        YOUNG_MPA * area_mm2 / LENGTH_MM,
        1e-5,
    );
    beam.revert_state();
    close(face_forces(beam.as_ref())[6], yield_n, 1e-4);

    let checkpoint = beam.serialize_checkpoint();
    let mut restored = incremental(&model);
    restored.deserialize_checkpoint(&checkpoint).unwrap();
    close(face_forces(restored.as_ref())[6], yield_n, 1e-4);
    assert_eq!(restored.steel_end_plasticity(), beam.steel_end_plasticity());

    let mut time_history = build_nonlinear_behavior(
        &model.elements[0],
        &model,
        StrengthBasis::Nominal,
        AnalysisKind::TimeHistory,
        None,
    );
    time_history
        .update_state(&displacement(&[(6, 2.0 * yield_extension_mm)]), true, &ctx)
        .unwrap();
    close(face_forces(time_history.as_ref())[6], yield_n, 1e-4);
    assert!(time_history.steel_end_plasticity().is_some());
}

#[test]
fn pipe_combines_both_bending_axes_and_has_zero_radial_plastic_tangent() {
    let model = pipe_model();
    let ctx = Ctx { model: &model };
    let mut beam = incremental(&model);
    let mp = YIELD_MPA * (OUTER_MM.powi(3) - INNER_MM.powi(3)) / 6.0;
    let inertia_mm4 = std::f64::consts::PI * (OUTER_MM.powi(4) - INNER_MM.powi(4)) / 64.0;
    let rotation_rad = mp * LENGTH_MM / (2.0 * YOUNG_MPA * inertia_mm4);
    let dofs = [
        (4, -rotation_rad),
        (5, -rotation_rad),
        (10, rotation_rad),
        (11, rotation_rad),
    ];
    beam.update_state(&displacement(&dofs), false, &ctx)
        .unwrap();
    let force = face_forces(beam.as_ref());
    for dof in [4, 5, 10, 11] {
        close(
            force[dof],
            dofs.iter().find(|(id, _)| *id == dof).unwrap().1.signum() * mp / 2.0_f64.sqrt(),
            5e-3,
        );
    }
    let [i, j] = beam.steel_end_plasticity().unwrap();
    assert!(i.has_plastic_rotation && j.has_plastic_rotation);
    assert!(i.increment[1] < 0.0 && i.increment[2] < 0.0);
    assert!(j.increment[1] > 0.0 && j.increment[2] > 0.0);
    let tangent = beam.tangent_stiffness(&ctx);
    let radial: f64 = dofs
        .iter()
        .map(|&(dof, theta)| tangent.get(11, dof) * theta)
        .sum();
    close(radial, 0.0, 5e-3);
    beam.revert_state();
    assert_eq!(face_forces(beam.as_ref()), [0.0; 12]);
    assert_eq!(beam.end_spring_rotations(), Some([0.0; 2]));
}

#[test]
fn increasing_axial_force_redistributes_bending_and_unloading_is_elastic() {
    let model = pipe_model();
    let ctx = Ctx { model: &model };
    let mut beam = incremental(&model);
    let area_mm2 = std::f64::consts::PI * (OUTER_MM.powi(2) - INNER_MM.powi(2)) / 4.0;
    let ny = area_mm2 * YIELD_MPA;
    let mp = YIELD_MPA * (OUTER_MM.powi(3) - INNER_MM.powi(3)) / 6.0;
    let inertia_mm4 = std::f64::consts::PI * (OUTER_MM.powi(4) - INNER_MM.powi(4)) / 64.0;
    let rotation_rad = 0.8 * mp * LENGTH_MM / (2.0 * YOUNG_MPA * inertia_mm4);
    let extension_mm = LENGTH_MM * YIELD_MPA / YOUNG_MPA;
    beam.update_state(
        &displacement(&[(5, -rotation_rad), (11, rotation_rad)]),
        true,
        &ctx,
    )
    .unwrap();
    close(face_forces(beam.as_ref())[11], 0.8 * mp, 1e-4);

    beam.update_state(&displacement(&[(6, 0.7 * extension_mm)]), true, &ctx)
        .unwrap();
    let active = face_forces(beam.as_ref());
    assert!((0.2 * ny..0.7 * ny).contains(&active[6]));
    assert!(active[11] < 0.8 * mp);
    close(active[11] / mp + 1.25 * active[6] / ny, 1.25, 1e-8);
    let stiffness = beam.tangent_stiffness(&ctx);
    let axial_n_per_mm = stiffness.get(6, 6);
    let moment_nmm_per_mm = stiffness.get(11, 6);
    assert!(moment_nmm_per_mm < 0.0);
    close(
        moment_nmm_per_mm / mp + 1.25 * axial_n_per_mm / ny,
        0.0,
        1e-8,
    );
    let [i, j] = beam.steel_end_plasticity().unwrap();
    assert!(i.increment[0] + j.increment[0] > 0.0);
    assert!(i.increment[1] < 0.0 && j.increment[1] > 0.0);

    beam.update_state(&displacement(&[(6, -0.1 * extension_mm)]), false, &ctx)
        .unwrap();
    let unloaded = face_forces(beam.as_ref());
    close(unloaded[6], active[6] - 0.1 * ny, 1e-4);
    close(unloaded[11], active[11], 1e-4);
    assert!(beam
        .steel_end_plasticity()
        .unwrap()
        .iter()
        .all(|end| end.increment == [0.0; 3]));
}

#[test]
fn loads_on_the_flexible_face_do_not_create_false_axial_yield() {
    let model = pipe_model();
    let ctx = Ctx { model: &model };
    let mut beam = incremental(&model);
    let point = MemberLoad::manual(
        ElemId(0),
        [1.0, 0.0, 0.0],
        MemberLoadKind::Point {
            a: LENGTH_MM,
            p: 6e6,
        },
    );
    beam.update_state_with_member_loads(&displacement(&[]), &[point], false, &ctx)
        .unwrap();
    close(face_forces(beam.as_ref())[6], -6e6, 1e-4);
    assert_eq!(beam.steel_end_plasticity(), Some(Default::default()));
}

#[test]
fn elastic_member_loads_preserve_rigid_arms_and_end_release() {
    let mut model = pipe_model();
    let member = &mut model.elements[0];
    member.rigid_zone.length_i = 280.0;
    member.rigid_zone.length_j = 390.0;
    member.end_cond[1] = EndCondition::Pinned;
    let ctx = Ctx { model: &model };
    let mut beam = incremental(&model);
    let elastic = crate::frame::beam::BeamElement::new(&model.elements[0], &model);
    let loads = [MemberLoad::manual(
        ElemId(0),
        [0.0, -1.0, 0.0],
        MemberLoadKind::Distributed {
            a: 0.0,
            b: LENGTH_MM,
            w1: 8.0,
            w2: 5.0,
        },
    )];
    let du = displacement(&[(5, 0.0002), (8, 0.08), (11, 0.1)]);
    beam.update_state_with_member_loads(&du, &loads, false, &ctx)
        .unwrap();
    let reference = elastic.loaded_response(&du.data, &loads, None).unwrap();
    let actual = beam.state_frame_load_response().unwrap().unwrap();
    for i in 0..12 {
        close(
            actual.nodal_residual.data[i],
            reference.nodal_residual.data[i],
            1e-7,
        );
        close(
            actual.flex_face_force_local[i],
            reference.flex_face_force_local[i],
            1e-7,
        );
    }
    close(actual.flex_face_force_local[11], 0.0, 1e-7);
    assert!(actual.physical_frame_end_force_global[11].abs() > 1e3);
    assert_eq!(beam.steel_end_plasticity(), Some(Default::default()));
}

#[test]
fn the_plastic_hinge_respects_the_opposite_end_release_and_rigid_face() {
    let mut model = pipe_model();
    let member = &mut model.elements[0];
    let i_rigid_mm = 350.0;
    let j_rigid_mm = 420.0;
    member.rigid_zone.length_i = i_rigid_mm;
    member.rigid_zone.length_j = j_rigid_mm;
    member.end_cond[1] = EndCondition::SemiRigid { k_theta: 0.0 };
    let ctx = Ctx { model: &model };
    let mut beam = incremental(&model);
    beam.update_state(&displacement(&[(5, 0.1)]), true, &ctx)
        .unwrap();
    let response = beam.state_frame_load_response().unwrap().unwrap();
    let mp = YIELD_MPA * (OUTER_MM.powi(3) - INNER_MM.powi(3)) / 6.0;
    let shear_n = mp / (LENGTH_MM - i_rigid_mm - j_rigid_mm);
    close(response.flex_face_force_local[5], mp, 1e-2);
    close(response.flex_face_force_local[11], 0.0, 1e-6);
    close(
        response.physical_frame_end_force_global[5],
        mp + i_rigid_mm * shear_n,
        1e-2,
    );
    close(
        response.physical_frame_end_force_global[11],
        j_rigid_mm * shear_n,
        1e-2,
    );
    let [i, j] = beam.steel_end_plasticity().unwrap();
    assert!(i.has_plastic_rotation);
    assert_eq!(j, Default::default());
}

#[test]
fn plasticity_at_one_fixed_end_does_not_record_an_opposite_hinge() {
    let model = pipe_model();
    let ctx = Ctx { model: &model };
    let elastic = build_behavior(&model.elements[0], &model);
    let mut beam = incremental(&model);
    let mp = YIELD_MPA * (OUTER_MM.powi(3) - INNER_MM.powi(3)) / 6.0;
    let rotation_rad = 1.2 * mp / elastic.tangent_stiffness(&ctx).get(5, 5);
    beam.update_state(&displacement(&[(5, rotation_rad)]), true, &ctx)
        .unwrap();
    let force = face_forces(beam.as_ref());
    close(force[5], mp, 1e-2);
    assert!(force[11].abs() < 0.75 * mp);
    let [i, j] = beam.steel_end_plasticity().unwrap();
    assert!(i.has_plastic_rotation && i.has_plastic_rotation_increment());
    assert!(!j.has_plastic_rotation && !j.has_plastic_rotation_increment());
}

#[test]
fn h_section_uses_local_z_for_strong_bending_and_local_y_for_weak_bending() {
    let model = h_model();
    let ctx = Ctx { model: &model };
    let web_h_mm = 400.0_f64 - 2.0 * 13.0;
    let mp_z = YIELD_MPA * (200.0 * 13.0 * (400.0 - 13.0) + 8.0 * web_h_mm.powi(2) / 4.0);
    let mp_y = YIELD_MPA * (2.0 * 13.0 * 200.0_f64.powi(2) + web_h_mm * 8.0_f64.powi(2)) / 4.0;
    for (dof, mp) in [(4, mp_y), (5, mp_z)] {
        let mut beam = incremental(&model);
        beam.update_state(&displacement(&[(dof, -0.1), (dof + 6, 0.1)]), false, &ctx)
            .unwrap();
        let force = face_forces(beam.as_ref());
        close(force[dof], -mp, 1e-2);
        close(force[dof + 6], mp, 1e-2);
        assert!(beam
            .steel_end_plasticity()
            .unwrap()
            .iter()
            .all(|end| end.has_plastic_rotation));
    }
}

#[test]
fn weak_bending_plastic_force_respects_the_same_trial_shear_reduction() {
    let mut model = h_model();
    let width_mm = 200.0;
    let span_mm = 200.0;
    model.nodes[1].coord[0] = span_mm;
    model.elements[0].end_cond[1] = EndCondition::Pinned;
    let ctx = Ctx { model: &model };
    let mut beam = incremental(&model);
    beam.update_state(&displacement(&[(8, 20.0)]), false, &ctx)
        .unwrap();
    let force = face_forces(beam.as_ref());
    let [status, released] = beam.steel_end_shear_bending().unwrap();
    let phase = 3.0_f64.sqrt() * width_mm / (2.0 * span_mm);
    let flange_shear_yield_n = 2.0 * width_mm * 13.0 * YIELD_MPA / 3.0_f64.sqrt();
    let reduced_weak_nmm = flange_shear_yield_n * (1.0 - phase.cos()) / phase * span_mm;
    close(force[4], reduced_weak_nmm, 0.05);
    close(force[2], -reduced_weak_nmm / span_mm, 0.001);
    assert!(status.reduction[1] < 1.0);
    assert_eq!(status.reduction[0], 1.0);
    assert_eq!(status.issue, None);
    assert_eq!(released.reduction, [1.0; 2]);
}

#[test]
fn short_h_web_cantilever_reaches_a_reduced_capacity_below_the_shear_limit() {
    let mut model = h_model();
    let span_mm = 650.0;
    model.nodes[1].coord[0] = span_mm;
    model.elements[0].end_cond[1] = EndCondition::Pinned;
    let ctx = Ctx { model: &model };
    let mut beam = incremental(&model);
    beam.update_state(&displacement(&[(7, 20.0)]), false, &ctx)
        .unwrap();
    let force = face_forces(beam.as_ref());
    let status = beam.steel_end_shear_bending().unwrap()[0];
    // 解説C3.6.4の曲げ・せん断応力度分布を積分した H400×200×8×13 の耐力。
    let shear_n = 386_723.584_45;
    close(force[1].abs(), shear_n, 1e-3);
    close(force[5].abs(), shear_n * span_mm, 1e-3 * span_mm);
    assert!(status.guideline_ratio[0].unwrap() < 1.0);
    assert!(status.reduction[0] < 1.0);
    assert_eq!(status.issue, None);
}

#[test]
fn compressed_h_member_uses_the_shear_reduction_only_for_a_column() {
    for frame_use in [FrameSectionUse::Girder, FrameSectionUse::Column] {
        let mut model = h_model();
        model.nodes[1].coord[0] = 610.0;
        model.elements[0].end_cond[1] = EndCondition::Pinned;
        model.sections[0].frame_use = Some(frame_use);
        let ctx = Ctx { model: &model };
        let mut beam = incremental(&model);
        beam.update_state(&displacement(&[(6, -0.05), (7, 0.05)]), false, &ctx)
            .unwrap();
        let status = beam.steel_end_shear_bending().unwrap()[0];
        assert!(status.guideline_ratio[0].unwrap() < 1.0);
        if frame_use == FrameSectionUse::Column {
            assert!(status.reduction[0] < 1.0);
            assert_eq!(status.issue, None);
        } else {
            assert_eq!(status.reduction[0], 1.0);
            assert!(status.issue.unwrap().contains("柱が対象"));
        }
    }
}

#[test]
fn fixed_ended_beam_forms_three_hinges_at_the_c2_1_4_loads() {
    const SPAN_MM: f64 = 18_000.0;
    let mut model = pipe_model();
    model.nodes[1].coord[0] = SPAN_MM / 3.0;
    let mut right_node = model.nodes[0].clone();
    right_node.id = NodeId(2);
    right_node.coord[0] = SPAN_MM;
    model.nodes.push(right_node);
    let mut right = model.elements[0].clone();
    right.id = ElemId(1);
    right.nodes = smallvec![NodeId(1), NodeId(2)];
    model.elements.push(right);
    let ctx = Ctx { model: &model };
    let mut beams = [
        incremental(&model),
        build_nonlinear_behavior(
            &model.elements[1],
            &model,
            StrengthBasis::Nominal,
            AnalysisKind::Incremental,
            None,
        ),
    ];
    let inertia_mm4 = std::f64::consts::PI * (OUTER_MM.powi(4) - INNER_MM.powi(4)) / 64.0;
    let mp_nmm = YIELD_MPA * (OUTER_MM.powi(3) - INNER_MM.powi(3)) / 6.0;
    let load_unit_n = mp_nmm / SPAN_MM;
    let step_mm = 0.001 * mp_nmm * SPAN_MM.powi(2) / (6.0 * YOUNG_MPA * inertia_mm4);
    let mut hinge_loads = [None; 3];
    for step in 0..520 {
        let mut increment_rad = 0.0;
        let mut equilibrated = false;
        for _ in 0..16 {
            for beam in &mut beams {
                beam.revert_state();
            }
            let left_increment = displacement(&[(7, step_mm), (11, increment_rad)]);
            let right_increment = displacement(&[(1, step_mm), (5, increment_rad)]);
            beams[0].update_state(&left_increment, false, &ctx).unwrap();
            beams[1]
                .update_state(&right_increment, false, &ctx)
                .unwrap();
            let residual_nmm =
                beams[0].internal_force(&ctx).data[11] + beams[1].internal_force(&ctx).data[5];
            if residual_nmm.abs() < 1e-9 * mp_nmm {
                equilibrated = true;
                break;
            }
            let stiffness = beams[0].tangent_stiffness(&ctx).get(11, 11)
                + beams[1].tangent_stiffness(&ctx).get(5, 5);
            assert!(stiffness > 0.0);
            increment_rad -= residual_nmm / stiffness;
        }
        assert!(equilibrated);
        let load_ratio = (beams[0].internal_force(&ctx).data[7]
            + beams[1].internal_force(&ctx).data[1])
            / load_unit_n;
        if step >= 480 {
            close(load_ratio, 9.0, 1e-6);
        }
        let [left, right] = beams
            .each_ref()
            .map(|beam| beam.steel_end_plasticity().unwrap());
        let hinges = [
            left[0].has_plastic_rotation,
            left[1].has_plastic_rotation || right[0].has_plastic_rotation,
            right[1].has_plastic_rotation,
        ];
        for (load, yielded) in hinge_loads.iter_mut().zip(hinges) {
            if yielded {
                load.get_or_insert(load_ratio);
            }
        }
        for beam in &mut beams {
            beam.commit_state();
        }
    }
    // 図C2.1.4の荷重を Mp/L で正規化。有限の弾性せん断変形と刻み幅を許容する。
    for (load, reference) in hinge_loads.into_iter().zip([6.75, 8.68, 9.0]) {
        close(load.unwrap(), reference, 0.035);
    }
}

#[test]
fn 方向別の鋼管可撓端は同じ位置の曲げで降伏する() {
    let mut model = pipe_model();
    model.elements[0].rigid_zone.local_z_mm = Some([400., 400.]);
    let ctx = Ctx { model: &model };
    let mut beam = incremental(&model);
    let mp = YIELD_MPA * (OUTER_MM.powi(3) - INNER_MM.powi(3)) / 6.;
    beam.update_state(&displacement(&[(7, 65.), (8, 55.)]), false, &ctx)
        .unwrap();
    let response = beam.state_frame_load_response().unwrap().unwrap();
    let f = response.flex_face_force_local;
    for end in [0, 1] {
        let [_, _, _, _, my, mz] = response.section.at([0.1, 0.9][end]).unwrap();
        close(my.hypot(mz), mp, 0.1);
        assert!(f[5 + 6 * end].abs() <= mp + 0.1);
        assert!(f[5 + 6 * end].hypot(f[4 + 6 * end]) > mp * 1.01);
    }
}

fn asymmetric_pipe(weak: usize) -> Model {
    let mut model = pipe_model();
    model.sections[0].frame_use = Some(FrameSectionUse::Column);
    let mut steel = model.materials[0].clone();
    steel.id = MaterialId(1);
    steel.fy = Some(325.);
    steel.name = "試験鋼325".into();
    model.materials.push(steel);
    let mut section = SectionShape::SteelPipe {
        outer_dia: 160.,
        thick: 6.,
    }
    .to_section(SectionId(1), "160×6".into());
    section.frame_use = Some(FrameSectionUse::Column);
    section.material = Some(MaterialId(1));
    model.sections.push(section);
    let mut ends = [None; 2];
    ends[weak] = Some(SectionId(1));
    model.set_member_end_sections(ElemId(0), ends);
    model
}

#[test]
fn 鋼管柱の軸剛性は中央断面で降伏と塑性変形は弱い端だけに生じる() {
    for weak in 0..2 {
        let model = asymmetric_pipe(weak);
        let ctx = Ctx { model: &model };
        let mut beam = incremental(&model);
        let area_mm2 = std::f64::consts::PI * 192. * 8.;
        let elastic_n_per_mm = YOUNG_MPA * area_mm2 / LENGTH_MM;
        close(
            beam.tangent_stiffness(&ctx).get(6, 6),
            elastic_n_per_mm,
            1e-5,
        );
        beam.update_state(&displacement(&[(6, 9.)]), true, &ctx)
            .unwrap();
        let yield_n = 943_420.273_873;
        close(face_forces(beam.as_ref())[6], yield_n, 1e-4);
        let ends = beam.steel_end_plasticity().unwrap();
        close(
            ends[weak].deformation[0],
            9. - yield_n / elastic_n_per_mm,
            1e-8,
        );
        assert_eq!(ends[1 - weak], Default::default());
        close(beam.tangent_stiffness(&ctx).get(6, 6), 0., 1e-5);
    }
}

#[test]
fn 鋼管柱の方向別可撓端で左右固有の全塑性モーメントとせん断上限を使う() {
    for weak in 0..2 {
        let mut model = asymmetric_pipe(weak);
        model.elements[0].rigid_zone.local_z_mm = Some([400., 400.]);
        let ctx = Ctx { model: &model };
        let mut beam = incremental(&model);
        beam.update_state(&displacement(&[(7, 80.), (8, 85.)]), false, &ctx)
            .unwrap();
        let response = beam.state_frame_load_response().unwrap().unwrap();
        let shear = beam.steel_end_shear_bending().unwrap();
        for (end, station) in [0.1, 0.9].into_iter().enumerate() {
            let [_, qy, qz, _, my, mz] = response.section.at(station).unwrap();
            let (mp_nmm, q_n) = if end == weak {
                (46_269_600., 192_790.)
            } else {
                (69_344_426.666_667, 231_148.088_889)
            };
            close(mz.hypot(my), mp_nmm, 0.1);
            close(
                shear[end].guideline_ratio[0].unwrap(),
                qy.hypot(qz) / q_n,
                1e-9,
            );
        }
    }
}

#[test]
fn h形大梁は中央の曲げ剛性で左右の断面と鋼種に応じて塑性化する() {
    let mut model = h_model();
    model.sections[0].frame_use = Some(FrameSectionUse::Girder);
    let mut steel = model.materials[0].clone();
    steel.id = MaterialId(1);
    steel.fy = Some(325.);
    steel.name = "試験鋼325".into();
    model.materials.push(steel);
    for (id, height, width, web_thick, flange_thick) in
        [(1, 300., 150., 6.5, 9.), (2, 500., 200., 10., 16.)]
    {
        let mut section = SectionShape::SteelH {
            height,
            width,
            web_thick,
            flange_thick,
            root_r: Some(0.),
        }
        .to_section(SectionId(id), format!("H{height}"));
        section.material = Some(MaterialId(id - 1));
        section.frame_use = Some(FrameSectionUse::Girder);
        model.sections.push(section);
    }
    model.set_member_end_sections(ElemId(0), [Some(SectionId(1)), Some(SectionId(2))]);
    let ctx = Ctx { model: &model };
    let mut beam = incremental(&model);
    let k = beam.tangent_stiffness(&ctx);
    close(
        k.get(5, 5) - k.get(5, 11),
        2. * YOUNG_MPA * model.sections[0].iy / LENGTH_MM,
        1e-4,
    );
    beam.update_state(&displacement(&[(5, -0.1), (11, 0.1)]), true, &ctx)
        .unwrap();
    let f = face_forces(beam.as_ref());
    close(f[5], -122_687_977.5, 0.1);
    close(f[11], 681_317_000., 0.1);
    let kt = beam.tangent_stiffness(&ctx);
    close(kt.get(5, 5), 0., 1e-3);
    close(kt.get(11, 11), 0., 1e-3);
}

#[test]
fn 方向別可撓端の補間で反対端に見かけのヒンジを作らない() {
    let mut model = asymmetric_pipe(0);
    model.elements[0].rigid_zone.local_z_mm = Some([400., 400.]);
    let ctx = Ctx { model: &model };
    let mut beam = incremental(&model);
    let trial = |theta| displacement(&[(4, theta), (5, theta)]);
    beam.update_state(&trial(1e-5), false, &ctx).unwrap();
    let response = beam.state_frame_load_response().unwrap().unwrap();
    let [_, _, _, _, my, mz] = response.section.at(0.1).unwrap();
    let theta = 1e-5 * 1.05 * 46_269_600. / my.hypot(mz);
    beam.revert_state();
    beam.update_state(&trial(theta), true, &ctx).unwrap();
    let [i, j] = beam.steel_end_plasticity().unwrap();
    assert!(i.has_plastic_rotation && i.increment[1].abs() > 1e-8 && i.increment[2].abs() > 1e-8);
    assert_eq!(j, Default::default());
    let response = beam.state_frame_load_response().unwrap().unwrap();
    let [_, _, _, _, my, mz] = response.section.at(0.1).unwrap();
    close(my.hypot(mz), 46_269_600., 0.1);
    let mut restored = incremental(&model);
    restored
        .deserialize_checkpoint(&beam.serialize_checkpoint())
        .unwrap();
    assert_eq!(face_forces(restored.as_ref()), face_forces(beam.as_ref()));
}
