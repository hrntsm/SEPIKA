use super::*;
use crate::factory::{build_behavior, build_nonlinear_behavior, StrengthBasis};
use sepika_core::{
    ids::{ElemId, MaterialId, NodeId, SectionId},
    model::{
        AnalysisKind, ElementKind, EndCondition, ForceRegime, FrameSectionUse, LocalAxis, Material,
        MaterialCategory, MemberLoadKind, Node,
    },
    section_shape::SectionShape,
};
use smallvec::smallvec;

fn member_model(shape: SectionShape, force_regime: ForceRegime) -> Model {
    let nodes = [0.0, 400.0]
        .into_iter()
        .enumerate()
        .map(|(index, x)| Node {
            id: NodeId(index as u32),
            coord: [x, 0.0, 0.0],
            restraint: Default::default(),
            mass: None,
            story: None,
            support_spring: None,
        })
        .collect();
    let mut section = shape.to_section(SectionId(0), "test shear".into());
    section.material = Some(MaterialId(0));
    Model {
        nodes,
        elements: vec![ElementData {
            id: ElemId(0),
            kind: ElementKind::Beam,
            nodes: smallvec![NodeId(0), NodeId(1)],
            section: Some(SectionId(0)),
            local_axis: LocalAxis {
                ref_vector: [0.0, 1.0, 0.0],
            },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime,
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0; 3]; 2],
            plastic_zone: None,
            spring: None,
        }],
        sections: vec![section],
        materials: vec![Material {
            id: MaterialId(0),
            name: "SS400".into(),
            category: MaterialCategory::Steel,
            young: 205000.0,
            poisson: 0.3,
            density: 7.85e-9,
            shear: None,
            fy: Some(235.0),
            fc: None,
            approved_rebar: Default::default(),
            strength_factor: None,
            concrete_class: Default::default(),
        }],
        ..Default::default()
    }
}

fn h_shape() -> SectionShape {
    SectionShape::SteelH {
        height: 300.0,
        width: 200.0,
        web_thick: 8.0,
        flange_thick: 16.0,
        root_r: Some(0.0),
    }
}

fn build(model: &Model, kind: AnalysisKind) -> Box<dyn ElementBehavior> {
    build_nonlinear_behavior(
        &model.elements[0],
        model,
        StrengthBasis::Nominal,
        kind,
        None,
    )
}

fn transverse_mm(y: f64, z: f64) -> LocalVec {
    let mut data = smallvec![0.0; 12];
    data[7] = y;
    data[8] = z;
    LocalVec { data }
}

#[test]
fn elastic_shear_reports_loaded_face_forces_for_each_restoring_law() {
    for method in [ForceRegime::ConcentratedSpring, ForceRegime::Fiber] {
        let mut model = member_model(h_shape(), method);
        model.sections[0].frame_use = Some(FrameSectionUse::Girder);
        model.elements[0].end_offsets_mm = [[0.0, 5.0, 0.0]; 2];
        let ctx = Ctx { model: &model };
        let mut new = build(&model, AnalysisKind::Incremental);
        let mut reference = if method == ForceRegime::Fiber {
            build(&model, AnalysisKind::TimeHistory)
        } else {
            build_behavior(&model.elements[0], &model)
        };
        let loads = [MemberLoad {
            elem: ElemId(0),
            dir: [0.0, 1.0, 0.0],
            kind: MemberLoadKind::Distributed {
                a: 0.0,
                b: 400.0,
                w1: 10.0,
                w2: 20.0,
            },
            wall_arm_mm: [0.; 3],
            extent: Default::default(),
            name: "台形分布荷重".into(),
            source: Default::default(),
        }];
        for element in [&mut new, &mut reference] {
            element
                .update_state_with_member_loads(&transverse_mm(0.0002, 0.0), &loads, false, &ctx)
                .unwrap();
        }
        let a = new.state_frame_load_response().unwrap().unwrap();
        let b = reference.state_frame_load_response().unwrap().unwrap();
        let assert_same = |actual: &[f64], reference: &[f64]| {
            if method == ForceRegime::Fiber {
                assert_eq!(actual, reference);
            } else {
                for (&a, &b) in actual.iter().zip(reference) {
                    assert!((a - b).abs() <= 1e-10 * b.abs().max(1.0), "{a} != {b}");
                }
            }
        };
        assert_same(&a.nodal_residual.data, &b.nodal_residual.data);
        assert_same(&a.flex_face_force_local, &b.flex_face_force_local);
        assert_same(
            &new.tangent_stiffness(&ctx).data,
            &reference.tangent_stiffness(&ctx).data,
        );
        let state = new.member_shear_status().unwrap();
        assert!(state.span_issue.is_none());
        for i in 0..2 {
            let face = state.ends[i].as_ref().unwrap().as_ref().unwrap();
            assert!((face.shear_n[0] - a.section.at(i as f64).unwrap()[1]).abs() < 1e-8);
        }
        assert_eq!(
            reference.member_shear_status().is_some(),
            method == ForceRegime::Fiber
        );
    }
}

#[test]
fn thinner_end_web_yields_alone_at_constant_force() {
    let mut model = member_model(h_shape(), ForceRegime::Fiber);
    model.sections[0].frame_use = Some(FrameSectionUse::Girder);
    for (id, web_mm) in [(1, 4.0), (2, 6.0)] {
        let mut shape = h_shape();
        let SectionShape::SteelH { web_thick, .. } = &mut shape else {
            unreachable!()
        };
        *web_thick = web_mm;
        let mut section = shape.to_section(SectionId(id), format!("H-{web_mm}"));
        section.material = Some(MaterialId(0));
        section.frame_use = Some(FrameSectionUse::Girder);
        model.sections.push(section);
    }
    let initial = build(&model, AnalysisKind::Incremental)
        .tangent_stiffness(&Ctx { model: &model })
        .get(7, 7);
    // ウェブ内法268 mm、板厚4・6・8 mm、F=235 N/mm²。
    let weak_n = 145_446.079_814;
    for (ids, limits_n, reached) in [
        (
            [Some(SectionId(1)), Some(SectionId(2))],
            [weak_n, 218_169.119_721],
            [true, false],
        ),
        (
            [None, Some(SectionId(1))],
            [290_892.159_629, weak_n],
            [false, true],
        ),
    ] {
        model.set_member_end_sections(ElemId(0), ids);
        let ctx = Ctx { model: &model };
        let mut behavior = build(&model, AnalysisKind::Incremental);
        assert!((behavior.tangent_stiffness(&ctx).get(7, 7) / initial - 1.0).abs() < 1e-8);
        behavior
            .update_state(&transverse_mm(1.2 * weak_n / initial, 0.0), false, &ctx)
            .unwrap();
        let status = behavior.member_shear_status().unwrap();
        assert!(status.span_issue.is_none(), "{:?}", status.span_issue);
        for (i, end) in status.ends.iter().enumerate() {
            let end = end.as_ref().unwrap().as_ref().unwrap();
            assert_eq!(end.reached, reached[i]);
            assert!((end.limit_n - limits_n[i]).abs() < 1e-5);
        }
        assert!(behavior.tangent_stiffness(&ctx).get(7, 7).abs() < initial * 1e-6);
        assert!((behavior.internal_force(&ctx).data[7].abs() - weak_n).abs() < 0.01);
    }
}

#[test]
fn stronger_steel_column_ends_do_not_hide_an_unloaded_span_reaching_the_center_limit() {
    let mut model = member_model(h_shape(), ForceRegime::Fiber);
    model.sections[0].frame_use = Some(FrameSectionUse::Column);
    let mut shape = h_shape();
    let SectionShape::SteelH { web_thick, .. } = &mut shape else {
        unreachable!()
    };
    *web_thick = 12.0;
    let mut section = shape.to_section(SectionId(1), "H-12".into());
    section.material = Some(MaterialId(0));
    section.frame_use = Some(FrameSectionUse::Column);
    model.sections.push(section);
    model.set_member_end_sections(ElemId(0), [Some(SectionId(1)); 2]);
    let ctx = Ctx { model: &model };
    let mut behavior = build(&model, AnalysisKind::Incremental);
    let initial = behavior.tangent_stiffness(&ctx).get(7, 7);
    behavior
        .update_state(&transverse_mm(320_000.0 / initial, 0.0), false, &ctx)
        .unwrap();
    let status = behavior.member_shear_status().unwrap();
    for end in &status.ends {
        let end = end.as_ref().unwrap().as_ref().unwrap();
        assert!(!end.reached);
        assert!((end.limit_n - 436_338.239_443).abs() < 1e-5);
    }
    assert!(status
        .span_issue
        .as_ref()
        .is_some_and(|reason| reason.contains("中央断面") && reason.contains("先行到達")));
}

#[test]
fn uniform_web_shear_plateau_has_zero_tangent_and_unloads_elastically() {
    for method in [ForceRegime::ConcentratedSpring, ForceRegime::Fiber] {
        let model = member_model(h_shape(), method);
        let ctx = Ctx { model: &model };
        let mut behavior = build(&model, AnalysisKind::Incremental);
        let initial = behavior.tangent_stiffness(&ctx).get(7, 7);
        let qy = (300.0 - 2.0 * 16.0) * 8.0 * 235.0 / 3.0_f64.sqrt();
        let yield_disp = qy / initial;
        behavior
            .update_state(&transverse_mm(1.8 * yield_disp, 0.0), false, &ctx)
            .unwrap();
        let tangent = behavior.tangent_stiffness(&ctx).get(7, 7);
        assert!(tangent.abs() < 1e-6 * initial, "{tangent}");
        let event = behavior.member_shear_status().unwrap().ends[0]
            .as_ref()
            .unwrap()
            .as_ref()
            .unwrap();
        assert!(event.reached);
        assert_eq!(event.governing_axis, Some(0));
        let force = behavior.internal_force(&ctx).data[7];
        let expected_force = qy;
        assert!((force / expected_force - 1.0).abs() < 1e-6);
        let du = 1e-3 * yield_disp;
        behavior
            .update_state(&transverse_mm(du, 0.0), false, &ctx)
            .unwrap();
        let difference_tangent = (behavior.internal_force(&ctx).data[7] - force) / du;
        assert!(
            difference_tangent.abs() < 1e-6 * initial,
            "{method:?}: {difference_tangent} vs {tangent}"
        );
        let snapshot = behavior.snapshot_state();
        let yielded_force = behavior.internal_force(&ctx).data[7];
        behavior.commit_state();
        let unload = -0.02 * yield_disp;
        behavior
            .update_state(&transverse_mm(unload, 0.0), false, &ctx)
            .unwrap();
        assert!((behavior.tangent_stiffness(&ctx).get(7, 7) / initial - 1.0).abs() < 1e-6);
        assert!(
            (behavior.internal_force(&ctx).data[7] - yielded_force - initial * unload).abs() < 1.0
        );
        behavior.revert_state();
        assert_eq!(behavior.internal_force(&ctx).data[7], yielded_force);
        behavior.restore_state(snapshot.as_ref());
        behavior.revert_state();
        assert_eq!(behavior.internal_force(&ctx).data[7], 0.0);
        assert_eq!(behavior.tangent_stiffness(&ctx).get(7, 7), initial);
        assert_eq!(behavior.member_shear_status().unwrap().ends, [None, None]);
    }
}

#[test]
fn web_yield_and_unsupported_weak_axis_are_recorded_together() {
    let model = member_model(h_shape(), ForceRegime::Fiber);
    let ctx = Ctx { model: &model };
    let mut behavior = build(&model, AnalysisKind::Incremental);
    let initial = behavior.tangent_stiffness(&ctx);
    let qy = (300.0 - 2.0 * 16.0) * 8.0 * 235.0 / 3.0_f64.sqrt();
    let dy = 1.8 * qy / initial.get(7, 7);
    behavior
        .update_state(&transverse_mm(dy, 0.01), false, &ctx)
        .unwrap();
    let status = behavior.member_shear_status().unwrap();
    for (end, issue) in status.ends.iter().zip(&status.end_issues) {
        let evaluated = end.as_ref().unwrap().as_ref().unwrap();
        assert!(evaluated.reached);
        assert_eq!(evaluated.governing_axis, Some(0));
        assert_eq!(evaluated.shear_n[1], 0.0);
        let issue = issue.as_ref().unwrap();
        assert!(issue.contains("弱軸せん断"), "{issue}");
    }
    let tangent = behavior.tangent_stiffness(&ctx);
    assert!(tangent.get(7, 7) < initial.get(7, 7) * 0.1);
    assert!((tangent.get(8, 8) / initial.get(8, 8) - 1.0).abs() < 1e-6);
}

#[test]
fn point_loads_at_flexible_faces_use_the_inward_cut_and_remain_in_global_equilibrium() {
    use sepika_core::model::RigidZone;
    let mut model = member_model(h_shape(), ForceRegime::ConcentratedSpring);
    model.elements[0].rigid_zone = RigidZone {
        length_i: 50.0,
        length_j: 30.0,
        face_i: Some(50.0),
        face_j: Some(30.0),
        ..Default::default()
    };
    let ctx = Ctx { model: &model };
    let mut behavior = build(&model, AnalysisKind::Incremental);
    let loads = [[50.0, 20_000.0], [370.0, -8000.0]].map(|[a, p]| MemberLoad {
        elem: ElemId(0),
        dir: [0.0, 1.0, 0.0],
        kind: MemberLoadKind::Point { a, p },
        wall_arm_mm: [0.; 3],
        extent: Default::default(),
        name: String::new(),
        source: Default::default(),
    });
    behavior
        .update_state_with_member_loads(&transverse_mm(0.005, 0.0), &loads, false, &ctx)
        .unwrap();
    let response = behavior.state_frame_load_response().unwrap().unwrap();
    let status = behavior.member_shear_status().unwrap();
    let [i, j] = status
        .ends
        .each_ref()
        .map(|end| end.as_ref().unwrap().as_ref().unwrap());
    assert!(
        (i.shear_n[0] - (response.section.at(50.0 / 400.0).unwrap()[1] + 20_000.0)).abs() < 1e-8
    );
    assert!((j.shear_n[0] - response.section.at(370.0 / 400.0).unwrap()[1]).abs() < 1e-8);
    assert!((i.shear_n[0] - j.shear_n[0]).abs() < 1e-8);
    let f = response.nodal_residual.data;
    assert!((f[1] + f[7] + 12_000.0).abs() < 1e-8);
    assert!((f[5] + f[11] + 400.0 * f[7] + 50.0 * 20_000.0 - 370.0 * 8000.0).abs() < 1e-6);
}

#[test]
fn distributed_load_can_yield_one_face_at_constant_force() {
    let model = member_model(h_shape(), ForceRegime::Fiber);
    let ctx = Ctx { model: &model };
    let mut behavior = build(&model, AnalysisKind::Incremental);
    let stiffness = behavior.tangent_stiffness(&ctx).get(7, 7);
    let qy = (300.0 - 2.0 * 16.0) * 8.0 * 235.0 / 3.0_f64.sqrt();
    let load = MemberLoad {
        elem: ElemId(0),
        dir: [0.0, 1.0, 0.0],
        kind: MemberLoadKind::Distributed {
            a: 0.0,
            b: 400.0,
            w1: 200.0,
            w2: 200.0,
        },
        wall_arm_mm: [0.; 3],
        extent: Default::default(),
        name: "等分布荷重".into(),
        source: Default::default(),
    };
    let displacement = 1.1 * (qy - 40_000.0) / stiffness;
    behavior
        .update_state_with_member_loads(&transverse_mm(displacement, 0.0), &[load], false, &ctx)
        .unwrap();
    let status = behavior.member_shear_status().unwrap();
    let yielded = status
        .ends
        .each_ref()
        .map(|end| end.as_ref().unwrap().as_ref().unwrap().reached);
    assert_eq!(yielded, [true, false]);
    let tangent = behavior.tangent_stiffness(&ctx).get(7, 7);
    assert!(tangent.abs() < 1e-6 * stiffness);
    assert!(
        (status.ends[0].as_ref().unwrap().as_ref().unwrap().shear_n[0].abs() - qy).abs() < 0.01
    );
}

#[test]
fn concentrated_member_loads_between_flexible_ends_can_govern_with_zero_end_shear() {
    use crate::frame::member_load::{FrameDeadLoadMap, LoadedFrameSection};
    let model = member_model(h_shape(), ForceRegime::Fiber);
    let beam = BeamElement::new(&model.elements[0], &model);
    let capacity = MemberCapacity::new(&model, &model.elements[0], StrengthBasis::Nominal)
        .unwrap()
        .unwrap();
    let mechanics = Mechanics {
        capacity,
        axis: beam.axis,
        length_mm: 400.0,
        rigid_mm: [[0.0; 2]; 2],
        projection_scale_n_mm: [100.0, 100.0],
        zero_axial_for_shear: false,
    };
    let q = (300.0 - 2.0 * 16.0) * 8.0 * 235.0 / 3.0_f64.sqrt();
    let loads = [[100.0, q], [200.0, -2.0 * q], [300.0, q]].map(|[a, p]| MemberLoad {
        elem: ElemId(0),
        dir: [0.0, 1.0, 0.0],
        kind: MemberLoadKind::Point { a, p },
        wall_arm_mm: [0.; 3],
        extent: Default::default(),
        name: String::new(),
        source: Default::default(),
    });
    let map = FrameDeadLoadMap::new(&loads, &beam.axis, 400.0, 0.0, 0.0).unwrap();
    let response = LoadedFrameResponse {
        nodal_residual: transverse_mm(0.0, 0.0),
        physical_frame_end_force_global: [0.0; 12],
        flex_face_force_local: [0.0; 12],
        section: LoadedFrameSection::new(map, [0.0; 12]),
    };
    assert_eq!(response.section.at(0.0).unwrap()[1], 0.0);
    assert_eq!(response.section.at(1.0).unwrap()[1], 0.0);
    assert_eq!(response.section.at(0.4).unwrap()[1], q);
    assert!(mechanics
        .span_issue(&response, &State::new(false).status)
        .is_some());
}

#[test]
fn box_associated_slip_preserves_the_elastic_direction_tangent_to_initial_yield() {
    let mut model = member_model(
        SectionShape::SteelBox {
            height: 210.0,
            width: 210.0,
            thick: 10.0,
            horizontal_thick: 10.0,
            corner_r: Some(0.0),
        },
        ForceRegime::Fiber,
    );
    model.nodes[1].coord[0] = 250.0;
    let ctx = Ctx { model: &model };
    let mut behavior = build(&model, AnalysisKind::Incremental);
    let initial = behavior.tangent_stiffness(&ctx);
    let mut reference = build(&model, AnalysisKind::TimeHistory);
    reference
        .update_state(&transverse_mm(0.001, 0.001), false, &ctx)
        .unwrap();
    let dy = reference.internal_force(&ctx).data[7] / 0.001;
    let dz = reference.internal_force(&ctx).data[8] / 0.001;
    let axis_limit_n = 2.0 * 200.0 * 10.0 * 235.0 / 3.0_f64.sqrt();
    let onset_n = axis_limit_n / 1.5;
    behavior
        .update_state(
            &transverse_mm(1.00001 * onset_n / dy, 1.00001 * onset_n / dz),
            false,
            &ctx,
        )
        .unwrap();
    let actual = behavior.tangent_stiffness(&ctx);
    let event = behavior.member_shear_status().unwrap().ends[0]
        .as_ref()
        .unwrap()
        .as_ref()
        .unwrap();
    assert!(event.reached, "{event:?}");
    let stiff =
        |k: &LocalMat, sign| (k.get(7, 7) + k.get(8, 8) + sign * (k.get(8, 7) + k.get(7, 8))) / 2.0;
    assert!(stiff(&actual, 1.0) < 0.2 * stiff(&initial, 1.0));
    let neutral = stiff(&actual, -1.0) / stiff(&initial, -1.0);
    assert!((neutral - 1.0).abs() < 1e-3, "{neutral}");
}

fn rc_column_model() -> Model {
    use sepika_core::section_shape::{RcRectColumnRebar, RebarSize, RectColumnHoop};
    let shape = SectionShape::RcColumnRect {
        b: 400.0,
        d: 400.0,
        rebar: RcRectColumnRebar {
            main_dia: RebarSize::DiameterMm(25.0),
            x: vec![4],
            y: vec![4],
            cover: 40.0,
            hoop: RectColumnHoop {
                dia: RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs_x: 2,
                legs_y: 2,
            },
        },
    };
    let mut model = member_model(shape, ForceRegime::Fiber);
    model.materials[0].name = "Fc30".into();
    model.materials[0].category = MaterialCategory::Concrete;
    model.materials[0].young = 25000.0;
    model.materials[0].fc = Some(30.0);
    model.materials[0].fy = None;
    for (id, name, fy) in [(1, "SD345", 345.0), (2, "SD295", 295.0)] {
        model.materials.push(Material {
            id: MaterialId(id),
            name: name.into(),
            category: MaterialCategory::Rebar,
            young: 205000.0,
            poisson: 0.3,
            density: 0.0,
            shear: None,
            fy: Some(fy),
            fc: None,
            approved_rebar: Default::default(),
            strength_factor: None,
            concrete_class: Default::default(),
        });
    }
    model.sections[0].rebar_material = Some(MaterialId(1));
    model.sections[0].shear_rebar_material = Some(MaterialId(2));
    model
}

#[test]
fn rc_girder_checks_shear_on_each_side_of_the_clear_span_quarter() {
    use crate::frame::member_load::{FrameDeadLoadMap, LoadedFrameSection};
    use sepika_core::section_shape::{BeamStirrup, RcBeamRebar, RebarSize};
    let mut model = rc_column_model();
    model.sections[0].frame_use = Some(FrameSectionUse::Column);
    for index in [0, 1] {
        let mut base = model.nodes[index].clone();
        base.id = NodeId(index as u32 + 2);
        base.coord = [index as f64 * 2000.0, 0.0, 0.0];
        model.nodes[index].coord = [base.coord[0], 0.0, 3000.0];
        let mut col = model.elements[0].clone();
        col.id = ElemId(index as u32 + 1);
        col.nodes = smallvec![base.id, model.nodes[index].id];
        model.nodes.push(base);
        model.elements.push(col);
    }
    for (id, pitch) in [(1, 200.0), (2, 100.0)] {
        let mut section = SectionShape::RcBeamRect {
            b: 400.0,
            d: 400.0,
            rebar: RcBeamRebar {
                main_dia: RebarSize::DiameterMm(25.0),
                top: vec![4],
                bottom: vec![4],
                cover: 40.0,
                stirrup: BeamStirrup {
                    dia: RebarSize::DiameterMm(10.0),
                    pitch,
                    legs: 2,
                },
            },
        }
        .to_section(SectionId(id), format!("G-{pitch}"));
        section.frame_use = Some(FrameSectionUse::Girder);
        section.material = Some(MaterialId(0));
        section.rebar_material = Some(MaterialId(1));
        section.shear_rebar_material = Some(MaterialId(2));
        model.sections.push(section);
    }
    model.elements[0].section = Some(SectionId(1));
    model.set_member_end_sections(ElemId(0), [Some(SectionId(2)); 2]);
    let elem = &model.elements[0];
    let capacity = MemberCapacity::new(&model, elem, StrengthBasis::Nominal)
        .unwrap()
        .unwrap();
    assert_eq!(capacity.girder_faces_mm, Some([200.0, 1800.0]));
    let beam = BeamElement::new(elem, &model);
    let mechanics = Mechanics {
        capacity,
        axis: beam.axis,
        length_mm: 2000.0,
        rigid_mm: [[0.0; 2]; 2],
        projection_scale_n_mm: [100.0, 100.0],
        zero_axial_for_shear: false,
    };
    // せん断耐力は端部483.3 kN、中央451.6 kN。荷重区間の外は断面力ゼロ。
    for (start_mm, governs) in [
        (400.0, false),
        (600.0, true),
        (1300.0, true),
        (1400.0, false),
    ] {
        let loads =
            [(0.0, 470_000.0), (100.0, -940_000.0), (200.0, 470_000.0)].map(|(offset_mm, p)| {
                MemberLoad {
                    elem: elem.id,
                    dir: [0.0, 1.0, 0.0],
                    kind: MemberLoadKind::Point {
                        a: start_mm + offset_mm,
                        p,
                    },
                    wall_arm_mm: [0.; 3],
                    extent: Default::default(),
                    name: String::new(),
                    source: Default::default(),
                }
            });
        let map = FrameDeadLoadMap::new(&loads, &beam.axis, 2000.0, 0.0, 0.0).unwrap();
        let response = LoadedFrameResponse {
            nodal_residual: transverse_mm(0.0, 0.0),
            physical_frame_end_force_global: [0.0; 12],
            flex_face_force_local: [0.0; 12],
            section: LoadedFrameSection::new(map, [0.0; 12]),
        };
        let issue = mechanics.span_issue(&response, &State::new(true).status);
        assert_eq!(issue.is_some(), governs, "{start_mm}: {issue:?}");
    }
}

#[test]
fn rc_column_end_hoop_spacing_sets_both_directional_shear_limits() {
    let mut model = rc_column_model();
    model.sections[0].frame_use = Some(FrameSectionUse::Column);
    for (id, pitch_mm) in [(1, 200.0), (2, 75.0)] {
        let mut section = model.sections[0].clone();
        section.id = SectionId(id);
        let Some(SectionShape::RcColumnRect { rebar, .. }) = &mut section.shape else {
            unreachable!()
        };
        rebar.hoop.pitch = pitch_mm;
        model.sections.push(section);
    }
    model.set_member_end_sections(ElemId(0), [Some(SectionId(1)), Some(SectionId(2))]);
    let capacities = MemberCapacity::new(&model, &model.elements[0], StrengthBasis::Nominal)
        .unwrap()
        .unwrap();
    // 400角、Fc30、有効せい337.5 mm、4-φ25、2-φ10、せん断スパン比1。
    for (capacity, expected_n) in [
        (capacities.end(0), 451_643.401_260),
        (&capacities.center, 483_296.119_722),
        (capacities.end(1), 500_014.473_964),
    ] {
        for shear_n in [[expected_n, 0.0], [0.0, expected_n]] {
            let result = capacity.limit(shear_n, 0.0, [0.0; 2]).unwrap();
            assert!((result.utilization - 1.0).abs() < 1e-9, "{result:?}");
        }
    }
}

#[test]
fn 矩形柱は両解析で圧縮と引張の反転を中央と端部のせん断耐力に反映する() {
    let mut model = rc_column_model();
    model.sections[0].frame_use = Some(FrameSectionUse::Column);
    let mut end = model.sections[0].clone();
    end.id = SectionId(1);
    model.sections.push(end);
    model.set_member_end_sections(ElemId(0), [Some(SectionId(1)), None]);
    let ctx = Ctx { model: &model };
    for kind in [AnalysisKind::Incremental, AnalysisKind::TimeHistory] {
        let mut beam = crate::factory::prepare_nonlinear_elements(&model, kind)
            .unwrap()
            .build(&[])
            .remove(0);
        let mut previous = 0.;
        let mut compression = [0.; 2];
        for axial_mm in [-0.02, 0.02, -0.02] {
            let mut du = transverse_mm(if previous == 0. { 0.012 } else { 0. }, 0.);
            du.data[6] = axial_mm - previous;
            beam.update_state(&du, false, &ctx).unwrap();
            assert!(beam.internal_force(&ctx).data[7].abs() > 1.);
            for (i, end) in beam.member_shear_status().unwrap().ends.iter().enumerate() {
                let result = end.as_ref().unwrap().as_ref().unwrap();
                assert!(result.limit_n > 0.);
                if previous == 0. {
                    compression[i] = result.limit_n;
                } else if axial_mm > 0. {
                    assert!(result.limit_n < compression[i]);
                } else {
                    assert!((result.limit_n - compression[i]).abs() < 1.);
                }
            }
            beam.commit_state();
            previous = axial_mm;
        }
    }
}

#[test]
fn rc_column_uses_each_trial_compression_at_the_same_face() {
    let model = rc_column_model();
    let ctx = Ctx { model: &model };
    let mut behavior = build(&model, AnalysisKind::TimeHistory);
    let mut first = transverse_mm(0.012, 0.008);
    first.data[6] = -0.02;
    let loads = [MemberLoad {
        elem: ElemId(0),
        dir: [0.0, 1.0, 0.0],
        kind: MemberLoadKind::Distributed {
            a: 0.0,
            b: 400.0,
            w1: 40.0,
            w2: 60.0,
        },
        wall_arm_mm: [0.; 3],
        extent: Default::default(),
        name: "台形分布荷重".into(),
        source: Default::default(),
    }];
    behavior
        .update_state_with_member_loads(&first, &loads, false, &ctx)
        .unwrap();
    assert!(behavior.member_shear_status().unwrap().span_issue.is_none());
    let low = behavior.member_shear_status().unwrap().ends[0]
        .as_ref()
        .unwrap()
        .as_ref()
        .unwrap()
        .limit_n;
    let mut second = transverse_mm(0.0, 0.0);
    second.data[6] = -0.05;
    behavior.update_state(&second, false, &ctx).unwrap();
    assert!(behavior.member_shear_status().unwrap().span_issue.is_none());
    let high = behavior.member_shear_status().unwrap().ends[0]
        .as_ref()
        .unwrap()
        .as_ref()
        .unwrap()
        .limit_n;
    assert!(high > low);
    let observed = behavior.member_shear_status().unwrap().ends[0]
        .as_ref()
        .unwrap()
        .as_ref()
        .unwrap();
    assert!(
        (observed.limit_n * observed.utilization - observed.shear_n[0].hypot(observed.shear_n[1]))
            .abs()
            < 1e-8
    );
    behavior.revert_state();
    assert_eq!(behavior.member_shear_status().unwrap().ends, [None, None]);
    let mut tension = transverse_mm(0.012, 0.008);
    tension.data[6] = 0.02;
    behavior.update_state(&tension, false, &ctx).unwrap();
    let status = behavior.member_shear_status().unwrap();
    assert!(status.span_issue.is_none());
    assert!(status.rc_column_tension);
    assert!(status
        .ends
        .iter()
        .all(|end| end.as_ref().unwrap().as_ref().unwrap().limit_n < low));
}

#[test]
fn remote_trial_projects_onto_the_yield_plane_without_losing_its_offset() {
    assert_eq!(
        nearest_feasible_point([1e25, 2.], &[[1., 0., 3.]]),
        Some([3., 2.])
    );
}

#[test]
fn yielding_web_has_identical_shear_loops_in_both_analyses() {
    for method in [ForceRegime::ConcentratedSpring, ForceRegime::Fiber] {
        let model = member_model(h_shape(), method);
        let ctx = Ctx { model: &model };
        let mut a = build(&model, AnalysisKind::Incremental);
        let mut b = build(&model, AnalysisKind::TimeHistory);
        let qy = 268. * 8. * 235. / 3.0_f64.sqrt();
        let dy = qy / a.tangent_stiffness(&ctx).get(7, 7);
        let mut last = 0.;
        for amplitude in [0.5, 1.5, 0.5, -0.5, -1.5, 0., 1.5] {
            let du = transverse_mm((amplitude - last) * dy, 0.);
            last = amplitude;
            a.update_state(&du, true, &ctx).unwrap();
            b.update_state(&du, true, &ctx).unwrap();
            assert_eq!(a.internal_force(&ctx).data, b.internal_force(&ctx).data);
            assert_eq!(
                a.tangent_stiffness(&ctx).data,
                b.tangent_stiffness(&ctx).data
            );
            if amplitude.abs() == 1.5 {
                let q = a.internal_force(&ctx).data[7] * amplitude.signum();
                assert!((q - qy).abs() < 0.01, "Q={q}, Qy={qy}");
            }
        }
    }
}
#[test]
fn 原点に近い降伏面の内積が相殺しても両端に共通の射影が得られる() {
    let plane = [0.6, 0.8, 1e-10];
    let [x, y] = super::nearest_feasible_point([4., 3.], &[plane, plane]).unwrap();
    assert!((x - 1.12000000006).abs() < 1e-14);
    assert!((y + 0.83999999992).abs() < 1e-14);
    assert!(super::nearest_feasible_point([0.; 2], &[[1., 0., -1e-10], [-1., 0., 0.]]).is_none());
}
