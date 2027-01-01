use super::*;
use sepika_core::dof::Dof6Mask;
use sepika_core::ids::{ElemId, MaterialId, NodeId, SectionId};
use sepika_core::model::AnalysisKind;
use sepika_core::model::{
    EndCondition, FrameSectionUse, LocalAxis, Material, MaterialCategory, Node, Section,
};

fn member_strength_issue(data: &ElementData, model: &Model) -> Option<String> {
    let method =
        regime::frame_analysis_method(data, model, Some(AnalysisKind::Incremental)).unwrap();
    input_check::member_strength_issue(data, model, method, StrengthBasis::Nominal)
}

fn make_diaphragm_model() -> Model {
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
                coord: [5000.0, 0.0, 0.0],
                restraint: Dof6Mask::FREE,
                mass: None,
                story: None,
                support_spring: None,
            },
            Node {
                id: NodeId(2),
                coord: [0.0, 0.0, 3000.0],
                restraint: Dof6Mask::FREE,
                mass: None,
                story: None,
                support_spring: None,
            },
        ],
        constraints: vec![sepika_core::model::Constraint::rigid_diaphragm(
            sepika_core::ids::StoryId(0),
            NodeId(2),
            vec![NodeId(1)],
        )],
        sections: vec![Section {
            frame_use: Some(FrameSectionUse::Girder),
            id: SectionId(0),
            name: "sec".into(),
            area: 100.0,
            iy: 833.33,
            iz: 833.33,
            j: 100.0,
            depth: 10.0,
            width: 10.0,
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
            name: "mat".into(),
            category: MaterialCategory::Steel,
            young: 20000.0,
            poisson: 0.3,
            density: 0.0,
            shear: None,
            fc: None,
            fy: Some(1e20),
        }],
        ..Default::default()
    };
    let mut column_section = model.sections[0].clone();
    column_section.id = SectionId(1);
    column_section.frame_use = Some(FrameSectionUse::Column);
    model.sections.push(column_section);
    model
}

fn elastic_wall_girder_model() -> Model {
    use sepika_core::section_shape::{BeamStirrup, RcBeamRebar, SectionShape};
    let mut model = make_diaphragm_model();
    let mut node = model.nodes[2].clone();
    node.id = NodeId(3);
    node.coord = [5000.0, 0.0, 3000.0];
    model.nodes.push(node);
    model.materials[0].category = MaterialCategory::Concrete;
    model.materials[0].fc = Some(24.0);
    model.materials[0].fy = None;
    model.materials[0].density = 2.4e-9;
    let mut section = SectionShape::RcBeamRect {
        b: 300.0,
        d: 600.0,
        rebar: RcBeamRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
            top: vec![4],
            bottom: vec![4],
            cover: 40.0,
            stirrup: BeamStirrup {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 200.0,
                legs: 2,
            },
        },
    }
    .to_section(SectionId(0), "G1".into());
    section.frame_use = Some(FrameSectionUse::Girder);
    section.material = Some(MaterialId(0));
    model.sections[0] = section;
    let mut wall_section = SectionShape::RcWall {
        thickness: 150.0,
        bars: {
            use sepika_core::section_shape::{StandardRebar, WallBar, WallBars};
            WallBars::both(WallBar::single(StandardRebar::D10, 190.21333333333334))
        },
    }
    .to_section(SectionId(2), "W1".into());
    wall_section.frame_use = Some(sepika_core::model::FrameSectionUse::Wall);
    wall_section.material = Some(MaterialId(0));
    model.sections.push(wall_section);
    let girder = ElementData {
        id: ElemId(0),
        kind: ElementKind::Beam,
        nodes: smallvec::smallvec![NodeId(0), NodeId(1)],
        section: Some(SectionId(0)),
        local_axis: LocalAxis {
            ref_vector: [0.0, 0.0, 1.0],
        },
        end_cond: [EndCondition::Fixed; 2],
        force_regime: ForceRegime::default(),
        rigid_zone: Default::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    };
    let mut top = girder.clone();
    top.id = ElemId(1);
    top.nodes = smallvec::smallvec![NodeId(2), NodeId(3)];
    let mut wall = girder.clone();
    wall.id = ElemId(2);
    wall.kind = ElementKind::Wall;
    wall.nodes = smallvec::smallvec![NodeId(0), NodeId(1), NodeId(3), NodeId(2)];
    wall.section = Some(SectionId(2));
    model.elements = vec![girder, top, wall];
    model
}

#[test]
fn 方向別剛域を持つ梁は非線形解析の入力検証を通る() {
    let mut model = elastic_wall_girder_model();
    model.elements.truncate(1);
    model.elements[0].rigid_zone.local_z_mm = Some([120., 0.]);
    for regime in [ForceRegime::Fiber, ForceRegime::ConcentratedSpring] {
        model.elements[0].force_regime = regime;
        model.stress_cfg.consider_rigid_zones = false;
        let base = nonlinear_input_issues(&model);
        model.stress_cfg.consider_rigid_zones = true;
        assert_eq!(nonlinear_input_issues(&model), base);
    }
}

#[test]
fn wall_girder_role_keeps_elastic_stiffness_force_mass_and_hinge_contract() {
    use crate::behavior::{Ctx, LocalVec, MassOption};
    use crate::frame::beam::{is_elastic_wall_girder, BeamElement};
    let mut model = elastic_wall_girder_model();
    let mut bare_model = model.clone();
    bare_model.elements.retain(|e| e.kind != ElementKind::Wall);
    let bare = BeamElement::new(&model.elements[0], &bare_model);
    let explicit =
        Some(sepika_core::model::RcBeamReference::AntisymmetricHalfMemberWithoutAxialForce);
    for (regime, reference) in [
        (ForceRegime::ByRole, None),
        (ForceRegime::ConcentratedSpring, None),
        (ForceRegime::Fiber, explicit),
        (ForceRegime::ConcentratedSpring, explicit),
    ] {
        model.elements[0].force_regime = regime;
        model.set_member_rc_beam_reference(ElemId(0), reference);
        let data = &model.elements[0];
        assert!(is_elastic_wall_girder(&model, data));
        let (warning, ratios) = beam_reference_diagnostics(data, &model);
        assert_eq!(
            warning.as_ref().map(|w| w.code.as_str()),
            reference.map(|_| "D03011")
        );
        assert!(ratios.is_empty());
        assert!(member_strength_issue(data, &model).is_none());
        assert!(rc_beam_reference_input_issue(
            data,
            &model,
            AnalysisKind::Incremental,
            StrengthBasis::Nominal
        )
        .is_none());
        assert!(!nonlinear_input_issues(&model)
            .iter()
            .any(|issue| issue.contains("部材 ID 0")));
        let beam = BeamElement::new(data, &model);
        assert_eq!(beam.mass_properties, bare.mass_properties);
        let baseline_mass = [
            beam.mass_matrix(MassOption::Lumped),
            beam.mass_matrix(MassOption::Consistent),
        ];
        assert_eq!(beam.a, 100.0 * bare.a);
        assert_eq!(beam.iy, 100.0 * bare.iy);
        assert_eq!(beam.iz, 99_900_000_000.0);
        assert_eq!(beam.j, 100.0 * bare.j);
        assert_eq!(beam.as_y, 100.0 * bare.as_y);
        assert_eq!(beam.as_z, 100.0 * bare.as_z);
        let elastic_ctx = Ctx { model: &model };
        assert_eq!(
            build_behavior(data, &model)
                .tangent_stiffness(&elastic_ctx)
                .data,
            beam.tangent_stiffness(&elastic_ctx).data
        );
        for kind in [AnalysisKind::Incremental, AnalysisKind::TimeHistory] {
            let ctx = Ctx { model: &model };
            let mut behavior =
                build_nonlinear_behavior(data, &model, StrengthBasis::MaterialStrength, kind, None);
            assert_eq!(
                behavior.tangent_stiffness(&ctx).data,
                beam.tangent_stiffness(&ctx).data
            );
            for (option, expected) in [MassOption::Lumped, MassOption::Consistent]
                .into_iter()
                .zip(&baseline_mass)
            {
                assert_eq!(behavior.mass_matrix(option).data, expected.data);
            }
            let mut increment = LocalVec {
                data: smallvec::smallvec![0.0; 12],
            };
            increment.data[6] = 50.0;
            behavior.update_state(&increment, true, &ctx).unwrap();
            let expected_axial_force = 100.0 * 20000.0 * (300.0 * 600.0) / 5000.0 * 50.0;
            assert!((behavior.internal_force(&ctx).data[6] - expected_axial_force).abs() < 1e-6);
            assert_eq!(
                behavior.tangent_stiffness(&ctx).data,
                beam.tangent_stiffness(&ctx).data
            );
            assert!(behavior.fiber_section_states().is_none());
            assert!(behavior.ductility_probe().is_none());
            assert!(behavior.end_spring_rotations().is_none());
            let view = build_hinge_view(
                data,
                &model,
                StrengthBasis::MaterialStrength,
                kind,
                0.0,
                8,
                24,
            )
            .unwrap();
            assert_eq!(view.model, AnalysisHingeModel::Other);
            assert!(view
                .unavailability_reason
                .unwrap()
                .contains("材料降伏は評価しません"));
            assert!(
                view.backbone.is_none() && view.mn_surface.is_none() && view.mn_linear.is_none()
            );
            assert!(!resolves_to_concentrated_spring(data, &model));
        }
    }
}

fn wall_girder_composite_model() -> Model {
    use sepika_core::section_shape::SectionShape;
    let mut model = elastic_wall_girder_model();
    let Some(SectionShape::RcBeamRect { rebar, .. }) = model.sections[0].shape.clone() else {
        panic!("梁のRC矩形断面が必要です");
    };
    let material = model.sections[0].material;
    model.sections[0] = SectionShape::RcBeamRect {
        b: 400.0,
        d: 700.0,
        rebar,
    }
    .to_section(SectionId(0), "G1".into());
    model.sections[0].frame_use = Some(FrameSectionUse::Girder);
    model.sections[0].material = material;
    model.sections[2].shape = Some(SectionShape::RcWall {
        thickness: 200.0,
        bars: {
            use sepika_core::section_shape::{StandardRebar, WallBar, WallBars};
            WallBars::both(WallBar::single(StandardRebar::D10, 142.66))
        },
    });
    model.sections[2].thickness = Some(200.0);
    model.sections[2].width = 200.0;
    model
}

fn add_upper_wall(model: &mut Model, roof_z_mm: f64, wall_section: SectionId) {
    for i in 2..=3 {
        let mut node = model.nodes[i].clone();
        node.id = NodeId(i as u32 + 2);
        node.coord[2] = roof_z_mm;
        model.nodes.push(node);
    }
    let mut roof = model.elements[1].clone();
    roof.id = ElemId(3);
    roof.nodes = smallvec::smallvec![NodeId(4), NodeId(5)];
    model.elements.push(roof);
    let mut wall = model.elements[2].clone();
    wall.id = ElemId(4);
    wall.section = Some(wall_section);
    wall.nodes = smallvec::smallvec![NodeId(4), NodeId(3), NodeId(5), NodeId(2)];
    model.elements.push(wall);
}

#[test]
fn wall_girder_composite_bending_uses_one_or_both_half_height_strips() {
    use crate::frame::beam::{
        BeamElement, StiffnessBreakdown, WallGirderBending, WallGirderMomentAxis,
    };
    let mut model = wall_girder_composite_model();
    let bottom = BeamElement::try_new(&model.elements[0], &model).unwrap();
    let roof = BeamElement::try_new(&model.elements[1], &model).unwrap();
    assert!((bottom.iz - 144_824_877_450.980_4).abs() < 1e-3);
    assert_eq!(bottom.iz, roof.iz);
    add_upper_wall(&mut model, 6000.0, SectionId(2));
    let (intermediate, basis) =
        BeamElement::try_new_with_basis(&model.elements[1], &model).unwrap();
    assert_eq!(basis.factors.wall_girder, 100.);
    assert!((basis.wall_girder[0] - 455_716_666_666.666_7).abs() < 1e-3);
    assert!((intermediate.iz - 455_716_666_666.666_7).abs() < 1e-3);
    let factors: StiffnessBreakdown =
        crate::frame::beam::stiffness_breakdown(&model, &model.elements[1]).unwrap();
    assert_eq!(
        factors.wall_composite,
        Some(WallGirderBending {
            axis: WallGirderMomentAxis::SectionY,
            inertia_mm4: intermediate.iz,
            area_mm2: 740_000.0,
            centroid_mm: 0.0,
        })
    );
    assert_eq!(intermediate.iy, roof.iy);
    assert_eq!(intermediate.a, roof.a);
    assert_eq!(intermediate.j, roof.j);
    assert_eq!(intermediate.as_y, roof.as_y);
    assert_eq!(intermediate.as_z, roof.as_z);
    assert_eq!(intermediate.mass_properties, roof.mass_properties);
}

#[test]
fn wall_girder_composite_bending_weights_each_height_thickness_and_material() {
    let mut model = wall_girder_composite_model();
    let mut material = model.materials[0].clone();
    material.id = MaterialId(1);
    material.young = 26_000.0;
    model.materials.push(material);
    let mut section = model.sections[2].clone();
    section.id = SectionId(3);
    section.material = Some(MaterialId(1));
    section.shape = Some(sepika_core::section_shape::SectionShape::RcWall {
        thickness: 180.0,
        bars: {
            use sepika_core::section_shape::{StandardRebar, WallBar, WallBars};
            WallBars::both(WallBar::single(StandardRebar::D10, 158.5111111111111))
        },
    });
    section.thickness = Some(180.0);
    section.width = 180.0;
    model.sections.push(section);
    add_upper_wall(&mut model, 6700.0, SectionId(3));
    let beam = crate::frame::beam::BeamElement::try_new(&model.elements[1], &model).unwrap();
    assert!((beam.iz - 689_195_963_995.354_2).abs() < 1e-3);
}

#[test]
fn wall_girder_and_misc_wall_strips_share_the_same_neutral_axis() {
    use crate::frame::beam::BeamElement;
    use sepika_core::ids::WallPlateId;
    use sepika_core::model::WallPlate;
    use sepika_core::section_shape::SectionShape;

    let mut model = wall_girder_composite_model();
    let mut wall_material = model.materials[0].clone();
    wall_material.id = MaterialId(1);
    wall_material.young = 26_000.0;
    model.materials.push(wall_material);
    model.sections[2].material = Some(MaterialId(1));
    let mut misc = SectionShape::RcWall {
        thickness: 100.0,
        bars: {
            use sepika_core::section_shape::{StandardRebar, WallBar, WallBars};
            WallBars::both(WallBar::single(StandardRebar::D10, 285.32))
        },
    }
    .to_section(SectionId(3), "W100".into());
    misc.material = Some(MaterialId(0));
    model.sections.push(misc);
    add_upper_wall(&mut model, 6000.0, SectionId(3));
    let bare = BeamElement::try_new(&model.elements[1], &model).unwrap();
    let plate = model.add_enclosed_wall_plate_from_nodes(
        &[NodeId(2), NodeId(3), NodeId(5), NodeId(4)],
        WallPlate {
            id: WallPlateId(0),
            section: Some(SectionId(3)),
            opening_height_uses_beam_tops: false,
            dl_support: None,
            self_weight_shares: Vec::new(),
            opening_weight: 0.0,
            openings: Vec::new(),
            loads: Vec::new(),
            slit: Default::default(),
        },
    );
    assert_eq!(
        crate::wall::misc_wall::misc_stiffness_wall_plates(&model),
        vec![plate]
    );

    for vertical_sign in [1.0, -1.0] {
        model.elements[1].local_axis.ref_vector[2] = vertical_sign;
        let beam = BeamElement::try_new(&model.elements[1], &model).unwrap();
        // 下の耐震壁 200×1150 mm（E比1.3）、上の雑壁 100×1150 mm（E比1.0）。
        assert!((beam.iz - 369_547_641_690.682).abs() < 1e-3);
        assert_eq!(beam.iy, bare.iy);
        assert_eq!(beam.a - bare.a, 115_000.0);
        // 400×700 と 100×1150 の断面で解8.14式を積分した値から矩形単独分を引く。
        assert!((beam.as_y - bare.as_y + 7_812.791_785).abs() < 1e-6);
        assert_eq!(beam.as_z, bare.as_z);
        assert_eq!(beam.mass_properties, bare.mass_properties);
    }
}

#[test]
fn wall_girder_composite_uses_nominal_beam_faces_for_a_trapezoidal_wall() {
    let mut model = wall_girder_composite_model();
    model.nodes[2].coord[0] = 500.0;
    model.elements[1].end_offsets_mm = [[0.0, 0.0, 80.0]; 2];
    let beam = crate::frame::beam::BeamElement::try_new(&model.elements[0], &model).unwrap();
    assert!((beam.iz - 144_824_877_450.980_4).abs() < 1e-3);
}

#[test]
fn wall_girder_composite_bending_and_section_mass_are_independent_of_beam_offsets() {
    use crate::frame::beam::BeamElement;

    let mut model = wall_girder_composite_model();
    let baseline = BeamElement::try_new(&model.elements[0], &model).unwrap();
    for offsets in [
        [[1500.0, 0.0, 0.0]; 2],
        [[0.0, 0.0, 1000.0]; 2],
        [[0.0, 500.0, 0.0]; 2],
        [[0.0, -400.0, 0.0], [0.0, 400.0, 0.0]],
        [[0.0; 3], [0.0, 0.0, 600.0]],
    ] {
        model.elements[1].end_offsets_mm = offsets;
        for data in &model.elements[..2] {
            let beam = BeamElement::try_new(data, &model).unwrap();
            assert_eq!(beam.iz, baseline.iz, "{offsets:?}");
            assert_eq!(beam.mass_properties, baseline.mass_properties);
        }
    }
}

#[test]
fn wall_girder_composite_uses_clear_height_across_five_percent_sloped_beams() {
    let mut model = wall_girder_composite_model();
    model.nodes[1].coord[2] = 250.0;
    model.nodes[3].coord[2] = 3250.0;
    let beam = crate::frame::beam::BeamElement::try_new(&model.elements[0], &model).unwrap();
    assert!((beam.iz - 144_386_430_519.752_2).abs() < 1e-3);
}

#[test]
fn wall_girder_remains_elastic_and_uses_composite_bending_above_legacy_offset_slope() {
    let mut model = wall_girder_composite_model();
    model.elements[0].end_offsets_mm[1][2] = 300.0;
    let data = &model.elements[0];
    assert!(crate::frame::beam::is_elastic_wall_girder(&model, data));
    let beam = crate::frame::beam::BeamElement::try_new(data, &model).unwrap();
    assert!((beam.length - 5000.0_f64.hypot(300.0)).abs() < 1e-9);
    assert_eq!(beam.a, model.sections[0].area);
    assert!((beam.iz - 144_824_877_450.980_4).abs() < 1e-3);
}

#[test]
fn wall_girder_composite_uses_local_weak_axis_when_section_depth_is_horizontal() {
    let mut model = wall_girder_composite_model();
    for beam in &mut model.elements[..2] {
        beam.local_axis.ref_vector = [0.0, 1.0, 0.0];
    }
    let beam = crate::frame::beam::BeamElement::try_new(&model.elements[0], &model).unwrap();
    assert!((beam.iy - 137_753_703_703.703_7).abs() < 1e-3);
    assert_eq!(beam.iz, 100.0 * model.sections[0].iy);
}

#[test]
fn diagonal_wall_edge_does_not_receive_wall_girder_stiffness() {
    let mut model = wall_girder_composite_model();
    model.nodes[2].coord[2] = 100.0;
    model.nodes[3].coord[2] = 100.0;
    let mut diagonal = model.elements[0].clone();
    diagonal.nodes = smallvec::smallvec![NodeId(0), NodeId(3)];
    diagonal.id = ElemId(3);
    model.elements.push(diagonal);
    assert!(!crate::frame::beam::is_elastic_wall_girder(
        &model,
        &model.elements[3]
    ));
}

#[test]
fn wall_girder_diagnoses_oblique_nominal_section_axes() {
    let mut model = wall_girder_composite_model();
    model.elements[0].local_axis.ref_vector = [0.0, 1.0, 1.0];
    let reason = assert_wall_girder_factory_rejection(&model);
    for expected in ["部材 ID 0", "壁 ID 2", "主軸"] {
        assert!(reason.contains(expected), "{reason}");
    }
}

#[test]
fn wall_girder_diagnoses_twisted_nominal_wall_edges() {
    let mut model = wall_girder_composite_model();
    model.nodes[2].coord[1] = -500.0;
    model.nodes[3].coord[1] = 500.0;
    let reason = assert_wall_girder_factory_rejection(&model);
    for expected in ["部材 ID 0", "壁 ID 2", "同一平面"] {
        assert!(reason.contains(expected), "{reason}");
    }
}

#[test]
fn accepted_opening_does_not_change_wall_girder_composite_bending() {
    use sepika_core::ids::StoryId;
    use sepika_core::model::{wall_is_seismic, Story, WallAttr, WallOpening};
    use sepika_core::section_shape::{RcRectColumnRebar, RebarSize, RectColumnHoop, SectionShape};
    let mut model = wall_girder_composite_model();
    model.stories = vec![
        Story::new(StoryId(0), "1F".into(), Some(0.0), Some(0.0)),
        Story::new(StoryId(1), "2F".into(), Some(3000.0), Some(0.0)),
    ];
    let mut column = SectionShape::RcColumnRect {
        b: 600.0,
        d: 600.0,
        rebar: RcRectColumnRebar {
            main_dia: RebarSize::DiameterMm(22.0),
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
    }
    .to_section(SectionId(1), "C1".into());
    column.frame_use = Some(FrameSectionUse::Column);
    column.material = Some(MaterialId(0));
    model.sections[1] = column;
    for (id, i, j) in [(3, 0, 2), (4, 1, 3)] {
        let mut column = model.elements[0].clone();
        column.id = ElemId(id);
        column.nodes = smallvec::smallvec![NodeId(i), NodeId(j)];
        column.section = Some(SectionId(1));
        column.local_axis.ref_vector = [0.0, 1.0, 0.0];
        model.elements.push(column);
    }
    let before = crate::frame::beam::BeamElement::try_new(&model.elements[0], &model).unwrap();
    model.wall_attrs.push(WallAttr {
        elem: ElemId(2),
        opening_area: 0.0,
        opening_weight: 0.0,
        slit: Default::default(),
        openings: vec![WallOpening {
            reinforcement: None,
            width: 600.0,
            height: 600.0,
            offset: Some([1200.0, 400.0]),
        }],
        finish_intensity: 0.0,
    });
    assert!(wall_is_seismic(&model.elements[2], &model));
    let after = crate::frame::beam::BeamElement::try_new(&model.elements[0], &model).unwrap();
    assert_eq!(before.iz, after.iz);
}

#[test]
fn wall_girder_diagnostic_keeps_common_geometry_and_mass_requirements() {
    let mut model = elastic_wall_girder_model();
    assert!(member_strength_issue(&model.elements[0], &model).is_none());
    model.materials[0].fc = None;
    assert!(member_strength_issue(&model.elements[0], &model)
        .unwrap()
        .contains("Fc"));
    model.materials[0].fc = Some(24.0);
    if let Some(sepika_core::section_shape::SectionShape::RcBeamRect { rebar, .. }) =
        &mut model.sections[0].shape
    {
        rebar.cover = 400.0;
    }
    assert!(member_strength_issue(&model.elements[0], &model).is_some());
    let mut model = elastic_wall_girder_model();
    model.elements.retain(|e| e.kind != ElementKind::Wall);
    assert!(member_strength_issue(&model.elements[0], &model)
        .unwrap()
        .contains("主筋"));
}

#[test]
fn wall_girder_does_not_require_a_shear_reinforcement_material_category() {
    let mut model = elastic_wall_girder_model();
    model.materials.push(Material {
        id: MaterialId(1),
        name: "SD345".into(),
        category: MaterialCategory::Steel,
        fy: Some(345.0),
        ..model.materials[0].clone()
    });
    let issues_without_assignment = nonlinear_input_issues(&model);
    model.sections[0].shear_rebar_material = Some(MaterialId(1));
    assert!(crate::frame::beam::is_elastic_wall_girder(
        &model,
        &model.elements[0]
    ));
    assert_eq!(nonlinear_input_issues(&model), issues_without_assignment);
}

fn assert_wall_girder_factory_rejection(model: &Model) -> String {
    let data = &model.elements[0];
    assert!(crate::frame::beam::is_elastic_wall_girder(model, data));
    let expected = member_strength_issue(data, model).expect("共通入力不備を診断する");
    assert!(expected.contains("部材 ID 0"));
    assert!(nonlinear_input_issues(model).contains(&expected));
    for kind in [AnalysisKind::Incremental, AnalysisKind::TimeHistory] {
        let panic = std::panic::catch_unwind(|| {
            build_nonlinear_behavior(data, model, StrengthBasis::Nominal, kind, None);
        })
        .expect_err("直接生成でも同じ入力不備を拒否する");
        let actual = panic
            .downcast_ref::<String>()
            .map(String::as_str)
            .or_else(|| panic.downcast_ref::<&str>().copied())
            .unwrap();
        assert_eq!(actual, expected);
    }
    expected
}

#[test]
fn elastic_wall_girder_requires_rebar_category_without_checking_strength_increase() {
    let mut model = elastic_wall_girder_model();
    model.materials.push(Material {
        id: MaterialId(1),
        name: "SD345".into(),
        category: MaterialCategory::Steel,
        young: 205000.0,
        fc: None,
        fy: Some(345.0),
        approved_rebar: Default::default(),
        strength_factor: Some(1.2),
        ..model.materials[0].clone()
    });
    model.sections[0].rebar_material = Some(MaterialId(1));

    let diagnostic = assert_wall_girder_factory_rejection(&model);
    assert!(
        diagnostic.contains("部材 ID 0 の主筋の材料 ID 1「SD345」"),
        "{diagnostic}"
    );
    assert!(diagnostic.contains("区分は「鋼材」"), "{diagnostic}");

    model.materials[1].category = MaterialCategory::Rebar;
    let diagnostic = ensure_nonlinear_input_with_basis(
        &model,
        AnalysisKind::Incremental,
        StrengthBasis::MaterialStrength,
    )
    .err()
    .unwrap_or_default();
    assert!(!diagnostic.contains("部材 ID 0 "), "{diagnostic}");
    assert!(!diagnostic.contains("部材 ID 1 "), "{diagnostic}");
}

#[test]
fn elastic_wall_girder_requires_positive_finite_actual_young_for_every_section() {
    use sepika_core::section_shape::{RcRectColumnRebar, RectColumnHoop, SectionShape};
    let column_shape = SectionShape::RcColumnRect {
        b: 400.0,
        d: 600.0,
        rebar: RcRectColumnRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
            x: vec![4],
            y: vec![3],
            cover: 40.0,
            hoop: RectColumnHoop {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs_x: 2,
                legs_y: 2,
            },
        },
    };
    for shape in [
        None,
        Some(SectionShape::SteelFlatBar {
            width: 300.0,
            thick: 20.0,
        }),
        Some(column_shape),
    ] {
        let mut model = elastic_wall_girder_model();
        if let Some(shape) = shape {
            model.sections[0] = shape.to_section(SectionId(0), "G1".into());
        } else {
            model.sections[0].shape = None;
            model.sections[0].property_basis.area = sepika_core::model::PropertyBasis::Supplied;
            model.sections[0].property_basis.j = sepika_core::model::PropertyBasis::Supplied;
        }
        let mut material = model.materials[0].clone();
        material.id = MaterialId(1);
        if !model.sections[0]
            .shape
            .as_ref()
            .is_some_and(SectionShape::is_concrete_like)
        {
            material.category = MaterialCategory::Steel;
            material.fc = None;
        }
        model.materials.push(material);
        model.sections[0].material = Some(MaterialId(1));
        model.sections[0].frame_use = Some(FrameSectionUse::Girder);
        model.materials[1].young = 20000.0;
        assert!(
            member_strength_issue(&model.elements[0], &model).is_none(),
            "{:?}",
            member_strength_issue(&model.elements[0], &model)
        );
        build_nonlinear_behavior(
            &model.elements[0],
            &model,
            StrengthBasis::Nominal,
            AnalysisKind::Incremental,
            None,
        );
        for young in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            model.materials[1].young = young;
            assert!(assert_wall_girder_factory_rejection(&model).contains("ヤング係数 E"));
        }
    }
}

#[test]
fn elastic_wall_girders_reject_invalid_adopted_shear_modulus() {
    use crate::frame::beam::BeamElement;
    let mut model = elastic_wall_girder_model();
    for (shear, poisson) in [
        (Some(f64::NAN), 0.3),
        (Some(f64::INFINITY), 0.3),
        (Some(-1.0), 0.3),
        (Some(0.0), 0.3),
        (None, -1.0),
        (None, -2.0),
    ] {
        model.materials[0].shear = shear;
        model.materials[0].poisson = poisson;
        for data in &model.elements[..2] {
            let expected = match BeamElement::try_new(data, &model) {
                Ok(_) => panic!("壁上下梁G={shear:?}/nu={poisson}が受理された"),
                Err(error) => error,
            };
            assert!(expected.contains(&format!("部材 ID {}", data.id.0)));
            assert_eq!(member_strength_issue(data, &model), Some(expected.clone()));
            assert!(nonlinear_input_issues(&model).contains(&expected));
        }
        assert_wall_girder_factory_rejection(&model);
    }
    model.materials[0].shear = Some(80000.0);
    for data in &model.elements[..2] {
        assert!(member_strength_issue(data, &model).is_none());
        assert!(BeamElement::try_new(data, &model).is_ok());
        build_nonlinear_behavior(
            data,
            &model,
            StrengthBasis::Nominal,
            AnalysisKind::Incremental,
            None,
        );
    }
}

#[test]
fn elastic_wall_girder_factory_rejects_common_geometry_category_and_mass_errors() {
    for invalid in 0..3 {
        let mut model = elastic_wall_girder_model();
        match invalid {
            0 => {
                if let Some(sepika_core::section_shape::SectionShape::RcBeamRect {
                    rebar, ..
                }) = &mut model.sections[0].shape
                {
                    rebar.cover = 400.0;
                }
            }
            1 => model.materials[0].category = MaterialCategory::Rebar,
            _ => model.materials[0].density = f64::NAN,
        }
        assert_wall_girder_factory_rejection(&model);
    }
}

#[test]
fn nonlinear_default_uses_fiber_columns_and_end_spring_beams_independently_of_diaphragms() {
    use sepika_core::ids::StoryId;
    use sepika_core::model::{Constraint, Story};

    let mut model = make_diaphragm_model();
    model.nodes[1].coord[2] = 3000.0;
    let base = StoryId(0);
    let top = StoryId(1);
    model.stories = vec![
        Story::new(base, "1F".into(), Some(0.0), Some(0.0)),
        Story::new(top, "2F".into(), Some(3000.0), Some(0.0)),
    ];
    for (node, story) in model.nodes.iter_mut().zip([base, top, top]) {
        node.story = Some(story);
        model.stories[story.index()].node_ids.push(node.id);
    }
    model.constraints = vec![Constraint::rigid_diaphragm(top, NodeId(2), vec![NodeId(1)])];

    let make = |id, nodes: [NodeId; 2], section| ElementData {
        id,
        kind: ElementKind::Beam,
        nodes: nodes.into_iter().collect(),
        section: Some(section),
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

    model.elements = vec![
        make(ElemId(0), [NodeId(2), NodeId(1)], SectionId(0)),
        make(ElemId(1), [NodeId(0), NodeId(2)], SectionId(1)),
    ];
    model.validate().unwrap();
    for on_diaphragm in [true, false] {
        for node in [NodeId(1), NodeId(2)] {
            assert_eq!(model.node_on_rigid_diaphragm(node), on_diaphragm);
        }
        for kind in [AnalysisKind::Incremental, AnalysisKind::TimeHistory] {
            let behaviors = prepare_nonlinear_elements(&model, kind, StrengthBasis::Nominal)
                .unwrap_or_else(|reason| panic!("{kind:?}, 剛床={on_diaphragm}: {reason}"))
                .build(&[]);
            assert_eq!(behaviors.len(), 2);
            for (data, behavior) in model.elements.iter().zip(behaviors) {
                assert_eq!(
                    behavior
                        .fiber_section_states()
                        .is_some_and(|sections| !sections.is_empty()),
                    data.id == ElemId(1),
                    "{kind:?}, 剛床={on_diaphragm}, 部材 ID {}",
                    data.id.0
                );
            }
        }
        model.constraints.clear();
    }
}

#[test]
fn test_build_behavior_linear_is_always_elastic_beam() {
    let model = make_diaphragm_model();
    let make = |nodes: [NodeId; 2]| ElementData {
        id: ElemId(0),
        kind: ElementKind::Beam,
        nodes: smallvec::smallvec![nodes[0], nodes[1]],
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
    let mut beam = make([NodeId(0), NodeId(1)]);
    beam.force_regime = ForceRegime::ConcentratedSpring;
    let col = make([NodeId(0), NodeId(2)]);

    let ctx = crate::behavior::Ctx { model: &model };
    for (label, data) in [("集中ばね判定", &beam), ("ファイバー判定", &col)] {
        let behavior = build_behavior(data, &model);
        assert!(
            behavior.recover_forces(&[0.0; 12]).is_some(),
            "{label}: 線形解析の梁は内力を回収できる弾性 BeamElement であること"
        );
        let elastic = crate::frame::beam::BeamElement::new(data, &model);
        let k_ref = elastic.axis.to_global(&elastic.local_stiffness());
        let k = behavior.tangent_stiffness(&ctx);
        for i in 0..12 {
            for j in 0..12 {
                assert!(
                    (k.get(i, j) - k_ref.get(i, j)).abs() <= k_ref.get(i, j).abs() * 1e-12 + 1e-9,
                    "{label}: K[{i}][{j}] が弾性梁と一致しない: {} vs {}",
                    k.get(i, j),
                    k_ref.get(i, j)
                );
            }
        }
    }
}

#[test]
fn test_build_nonlinear_behavior_concentrated_spring_uses_spring_beam() {
    let model = make_diaphragm_model();
    let beam = ElementData {
        id: ElemId(0),
        kind: ElementKind::Beam,
        nodes: smallvec::smallvec![NodeId(0), NodeId(1)],
        section: Some(SectionId(0)),
        local_axis: LocalAxis {
            ref_vector: [0.0, 1.0, 0.0],
        },
        end_cond: [EndCondition::Fixed, EndCondition::Fixed],
        force_regime: ForceRegime::ConcentratedSpring,
        rigid_zone: Default::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    };
    for kind in [AnalysisKind::Incremental, AnalysisKind::TimeHistory] {
        let behavior = build_nonlinear_behavior(&beam, &model, StrengthBasis::Nominal, kind, None);
        assert_eq!(behavior.end_spring_rotations(), Some([0.0, 0.0]));
        assert!(behavior.fiber_section_states().is_none());
    }
}

fn make_brace_model() -> (Model, ElementData) {
    let (mut model, member) = crate::frame::test_support::brace_model([4000.0, 0.0, 0.0]);
    model.nodes[0].restraint = Dof6Mask::FIXED;
    model.materials[0].density = 0.0;
    (model, member)
}

#[test]
fn 鋼ブレースの材料強度と実材軸を再利用する() {
    let (mut model, elem) = make_brace_model();
    model.nodes[1].coord = [3000., 0., 4000.];
    let b = crate::frame::incremental_brace_limits(&elem, &model).unwrap();
    assert!((b.axis[0] - 0.6).abs() < 1e-10 && (b.axis[2] - 0.8).abs() < 1e-10);
    assert!(b.tension_n > b.compression_n && b.compression_n > 0.);
    model.materials[0].category = MaterialCategory::Concrete;
    assert!(crate::frame::incremental_brace_limits(&elem, &model).is_err());
}

#[test]
fn ダンパーのモデル化の注意を返す() {
    let (mut model, mut member) = make_brace_model();
    model.materials[0].category = MaterialCategory::Concrete;
    member.kind = ElementKind::Damper;
    let notes = super::modeling_diagnostics(&member, &model);
    assert_eq!(notes[0].code, "D03008");
}

#[test]
fn test_build_behavior_brace_uses_full_truss_stiffness() {
    let ea_l = 205000.0 * 2000.0 / 4000.0;
    let (model, elem) = make_brace_model();
    let ctx = crate::behavior::Ctx { model: &model };
    let k = build_behavior(&elem, &model).tangent_stiffness(&ctx);
    assert!(
        (k.get(0, 0) - ea_l).abs() < 1e-6,
        "線形 k00={}",
        k.get(0, 0)
    );
    let k = build_nonlinear_behavior(
        &elem,
        &model,
        StrengthBasis::Nominal,
        AnalysisKind::Incremental,
        None,
    )
    .tangent_stiffness(&ctx);
    assert!(
        (k.get(0, 0) - ea_l).abs() < 1e-6,
        "非線形 k00={}",
        k.get(0, 0)
    );
}

#[test]
fn test_build_behavior_wall_opening_reduces_shear_stiffness() {
    use sepika_core::ids::StoryId;
    use sepika_core::model::{Story, WallAttr};

    let mut model = wall_side_column_factory_model();
    model.stories = vec![
        Story::new(StoryId(0), "基部".into(), Some(0.0), Some(0.0)),
        Story::new(StoryId(1), "上階".into(), Some(3000.0), Some(0.0)),
    ];
    let wall = model.elements[2].clone();

    let shear_pattern = |k: &crate::behavior::LocalMat| -> f64 {
        let mut u = [0.0; 24];
        u[2 * 6] = 1.0;
        u[3 * 6] = 1.0;
        let mut s = 0.0;
        for i in 0..24 {
            for j in 0..24 {
                s += u[i] * k.get(i, j) * u[j];
            }
        }
        s
    };
    let axial_pattern = |k: &crate::behavior::LocalMat| -> f64 {
        let mut u = [0.0; 24];
        u[2 * 6 + 2] = 1.0;
        u[3 * 6 + 2] = 1.0;
        let mut s = 0.0;
        for i in 0..24 {
            for j in 0..24 {
                s += u[i] * k.get(i, j) * u[j];
            }
        }
        s
    };

    let b_no = build_behavior(&wall, &model);
    let ctx = crate::behavior::Ctx { model: &model };
    let k_no = b_no.tangent_stiffness(&ctx);

    model.wall_attrs.push(WallAttr {
        elem: wall.id,
        opening_area: 0.0,
        opening_weight: 0.0,
        slit: Default::default(),
        openings: vec![sepika_core::model::WallOpening {
            reinforcement: None,
            width: 1500.0,
            height: 800.0,
            offset: Some([400.0, 500.0]),
        }],
        finish_intensity: 0.0,
    });
    let b_open = build_behavior(&wall, &model);
    let ctx2 = crate::behavior::Ctx { model: &model };
    let k_open = b_open.tangent_stiffness(&ctx2);

    model.wall_attrs[0] = WallAttr {
        elem: wall.id,
        opening_area: 0.0,
        opening_weight: 0.0,
        slit: Default::default(),
        finish_intensity: 0.0,
        openings: vec![
            sepika_core::model::WallOpening {
                reinforcement: None,
                width: 1000.0,
                height: 800.0,
                offset: Some([400.0, 500.0]),
            },
            sepika_core::model::WallOpening {
                reinforcement: None,
                width: 500.0,
                height: 800.0,
                offset: Some([1800.0, 500.0]),
            },
        ],
    };
    model.multi_opening_mode = sepika_core::model::MultiOpeningMode::Equivalent;
    let b_dims = build_behavior(&wall, &model);
    let ctx3 = crate::behavior::Ctx { model: &model };
    let k_dims = b_dims.tangent_stiffness(&ctx3);
    assert!(
        (shear_pattern(&k_dims) - shear_pattern(&k_open)).abs() < 1e-6,
        "個別開口2つの等価開口と同寸の単一開口の低減が一致しない: {} vs {}",
        shear_pattern(&k_dims),
        shear_pattern(&k_open)
    );

    model.multi_opening_mode = sepika_core::model::MultiOpeningMode::Envelope;
    let b_env = build_behavior(&wall, &model);
    let ctx4 = crate::behavior::Ctx { model: &model };
    let k_env = b_env.tangent_stiffness(&ctx4);
    assert!(
        shear_pattern(&k_env) < shear_pattern(&k_dims) * 0.999,
        "包絡モードで低減が強まらない: env={} eq={}",
        shear_pattern(&k_env),
        shear_pattern(&k_dims)
    );
    model.multi_opening_mode = sepika_core::model::MultiOpeningMode::Equivalent;

    assert!(
        shear_pattern(&k_open) < shear_pattern(&k_no) * 0.999,
        "shear open={} no={}",
        shear_pattern(&k_open),
        shear_pattern(&k_no)
    );
    assert!((axial_pattern(&k_open) - axial_pattern(&k_no)).abs() < 1e-6);
}

#[test]
fn test_resolve_member_hysteresis_and_flexural_springs() {
    use sepika_core::model::HysteresisModel;
    use sepika_core::section_shape::{RcBeamRebar, SectionShape};

    fn rebar() -> RcBeamRebar {
        use sepika_core::section_shape::BeamStirrup;
        RcBeamRebar {
            main_dia: sepika_core::section_shape::RebarSize::Standard(
                sepika_core::section_shape::StandardRebar::D22,
            ),
            top: vec![3],
            bottom: vec![3],
            cover: 50.0,
            stirrup: BeamStirrup {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs: 2,
            },
        }
    }

    let mut model = make_diaphragm_model();
    let mut rebar_material = model.materials[0].clone();
    rebar_material.id = MaterialId(1);
    rebar_material.category = MaterialCategory::Rebar;
    rebar_material.name = "SD345".into();
    rebar_material.young = 205000.0;
    rebar_material.fc = None;
    rebar_material.fy = Some(345.0);
    model.materials.push(rebar_material);
    model.sections[0].rebar_material = Some(MaterialId(1));
    let beam = ElementData {
        id: ElemId(0),
        kind: ElementKind::Beam,
        nodes: smallvec::smallvec![NodeId(0), NodeId(1)],
        section: Some(SectionId(0)),
        local_axis: LocalAxis {
            ref_vector: [0.0, 1.0, 0.0],
        },
        end_cond: [EndCondition::Fixed, EndCondition::Fixed],
        force_regime: ForceRegime::ConcentratedSpring,
        rigid_zone: Default::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    };
    model.elements.push(beam.clone());

    assert!(!is_rc_like_section(&beam, &model));
    assert_eq!(
        resolve_member_hysteresis(&beam, &model, AnalysisKind::Incremental),
        HysteresisModel::Standard
    );
    let [(_i, backbone), (_j, _)] = build_flexural_springs(
        &beam,
        &model,
        HysteresisModel::Standard,
        StrengthBasis::Nominal,
    );
    assert!(backbone.mn.is_some());

    model.sections[0].shape = Some(SectionShape::RcBeamRect {
        b: 400.0,
        d: 700.0,
        rebar: rebar(),
    });
    model.sections[0].depth = 700.0;
    model.sections[0].width = 400.0;
    model.sections[0].iy = 400.0 * 700.0f64.powi(3) / 12.0;
    model.sections[0].iz = 700.0 * 400.0f64.powi(3) / 12.0;
    model.set_member_rc_beam_reference(
        ElemId(0),
        Some(sepika_core::model::RcBeamReference::AntisymmetricHalfMemberWithoutAxialForce),
    );
    model.materials[0].fc = Some(24.0);
    model.materials[0].fy = Some(345.0);
    assert!(is_rc_like_section(&beam, &model));
    assert_eq!(
        resolve_member_hysteresis(&beam, &model, AnalysisKind::Incremental),
        HysteresisModel::Takeda
    );
    let [(_i, backbone), (_j, _)] = build_flexural_springs(
        &beam,
        &model,
        HysteresisModel::Takeda,
        StrengthBasis::Nominal,
    );
    assert!(
        backbone.mn.is_none(),
        "武田型(履歴材料)は N-M 相関(set_yield)対象外"
    );

    model.sections[0].shape = Some(SectionShape::SteelH {
        root_r: Some(0.0),
        height: 400.0,
        width: 200.0,
        web_thick: 8.0,
        flange_thick: 13.0,
    });
    assert!(!is_rc_like_section(&beam, &model));
    assert_eq!(
        resolve_member_hysteresis(&beam, &model, AnalysisKind::Incremental),
        HysteresisModel::Standard
    );

    model.set_member_hysteresis(ElemId(0), HysteresisModel::MaxPointOriented);
    assert_eq!(
        resolve_member_hysteresis(&beam, &model, AnalysisKind::Incremental),
        HysteresisModel::MaxPointOriented
    );
    let [(_i, backbone), (_j, _)] = build_flexural_springs(
        &beam,
        &model,
        HysteresisModel::MaxPointOriented,
        StrengthBasis::Nominal,
    );
    assert!(backbone.mn.is_none());
}

#[test]
fn test_resolve_member_hysteresis_two_slots() {
    use sepika_core::model::HysteresisModel;

    let mut model = make_diaphragm_model();
    let beam = ElementData {
        id: ElemId(0),
        kind: ElementKind::Beam,
        nodes: smallvec::smallvec![NodeId(0), NodeId(1)],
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
    model.elements.push(beam.clone());

    for kind in [AnalysisKind::Incremental, AnalysisKind::TimeHistory] {
        assert_eq!(
            resolve_member_hysteresis(&beam, &model, kind),
            HysteresisModel::Standard
        );
    }

    model.set_member_hysteresis(ElemId(0), HysteresisModel::OriginOriented);
    assert_eq!(
        resolve_member_hysteresis(&beam, &model, AnalysisKind::TimeHistory),
        HysteresisModel::OriginOriented
    );

    model.set_member_hysteresis_th(ElemId(0), Some(HysteresisModel::MaxPointOriented));
    assert_eq!(
        resolve_member_hysteresis(&beam, &model, AnalysisKind::Incremental),
        HysteresisModel::OriginOriented
    );
    assert_eq!(
        resolve_member_hysteresis(&beam, &model, AnalysisKind::TimeHistory),
        HysteresisModel::MaxPointOriented
    );
}

#[test]
fn test_resolve_fiber_concrete_hysteresis_defaults_and_overrides() {
    use sepika_core::model::HysteresisModel;

    let mut model = make_diaphragm_model();
    let col = ElementData {
        id: ElemId(0),
        kind: ElementKind::Beam,
        nodes: smallvec::smallvec![NodeId(0), NodeId(2)],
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
    model.elements.push(col.clone());

    assert_eq!(
        resolve_fiber_concrete_hysteresis(&col, &model, AnalysisKind::Incremental),
        HysteresisModel::Retrograde
    );
    assert_eq!(
        resolve_fiber_concrete_hysteresis(&col, &model, AnalysisKind::TimeHistory),
        HysteresisModel::OriginOriented
    );
    assert_eq!(
        resolve_wall_concrete_hysteresis(&col, &model, AnalysisKind::Incremental),
        HysteresisModel::OriginOriented
    );
    assert_eq!(
        resolve_wall_concrete_hysteresis(&col, &model, AnalysisKind::TimeHistory),
        HysteresisModel::OriginOriented
    );
    for element_kind in [ElementKind::Beam, ElementKind::Wall] {
        let mut data = col.clone();
        data.kind = element_kind;
        for incremental in HysteresisModel::ALL {
            for time_history in
                std::iter::once(None).chain(HysteresisModel::ALL.into_iter().map(Some))
            {
                model.set_member_hysteresis(data.id, incremental);
                model.set_member_hysteresis_th(data.id, time_history);
                for kind in [AnalysisKind::Incremental, AnalysisKind::TimeHistory] {
                    let specified = if kind == AnalysisKind::Incremental {
                        incremental
                    } else {
                        time_history.unwrap_or(incremental)
                    };
                    let default =
                        if kind == AnalysisKind::Incremental && element_kind != ElementKind::Wall {
                            HysteresisModel::Retrograde
                        } else {
                            HysteresisModel::OriginOriented
                        };
                    let expected = match specified {
                        HysteresisModel::Retrograde | HysteresisModel::OriginOriented => specified,
                        _ => default,
                    };
                    let actual = if element_kind == ElementKind::Wall {
                        resolve_wall_concrete_hysteresis(&data, &model, kind)
                    } else {
                        resolve_fiber_concrete_hysteresis(&data, &model, kind)
                    };
                    assert_eq!(
                        actual, expected,
                        "{element_kind:?} {kind:?} {incremental:?} {time_history:?}"
                    );
                }
            }
        }
    }
}

#[test]
fn 耐震壁の指定履歴則を解析種別とばね別に区別して雑壁には通知しない() {
    use sepika_core::model::HysteresisModel;
    let mut model = wall_side_column_factory_model();
    let wall = model.elements[2].clone();
    assert!(super::modeling_diagnostics(&wall, &model).is_empty());
    model.set_member_hysteresis(wall.id, HysteresisModel::Standard);
    model.set_member_hysteresis_th(wall.id, Some(HysteresisModel::Retrograde));
    let rows = super::modeling_diagnostics(&wall, &model);
    assert_eq!(rows.len(), 2);
    assert_eq!(rows[0].code, "D03009");
    assert_eq!(rows[0].position.as_deref(), Some("増分解析"));
    assert_eq!(rows[1].code, "D03010");
    assert_eq!(rows[1].position.as_deref(), Some("非線形時刻歴解析"));
    model.wall_attrs.push(sepika_core::model::WallAttr {
        elem: wall.id,
        opening_area: 0.0,
        opening_weight: 0.0,
        slit: sepika_core::model::WallSlit {
            column_face: [true, false],
            ..Default::default()
        },
        finish_intensity: 0.0,
        openings: vec![],
    });
    assert!(!sepika_core::model::wall_is_seismic(&wall, &model));
    assert!(super::modeling_diagnostics(&wall, &model).is_empty());
}

#[test]
fn test_resolve_wall_shear_hysteresis_defaults_and_overrides() {
    use sepika_core::model::HysteresisModel;

    let mut model = make_diaphragm_model();
    let wall = ElementData {
        id: ElemId(0),
        kind: ElementKind::Wall,
        nodes: smallvec::smallvec![NodeId(0), NodeId(1), NodeId(2)],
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
    model.elements.push(wall.clone());

    for kind in [AnalysisKind::Incremental, AnalysisKind::TimeHistory] {
        assert_eq!(
            resolve_wall_shear_hysteresis(&wall, &model, kind),
            HysteresisModel::MaxPointOriented
        );
    }

    model.set_member_hysteresis(ElemId(0), HysteresisModel::OriginOriented);
    assert_eq!(
        resolve_wall_shear_hysteresis(&wall, &model, AnalysisKind::Incremental),
        HysteresisModel::OriginOriented
    );
    assert_eq!(
        resolve_wall_concrete_hysteresis(&wall, &model, AnalysisKind::Incremental),
        HysteresisModel::OriginOriented
    );

    model.set_member_hysteresis(ElemId(0), HysteresisModel::Standard);
    assert_eq!(
        resolve_wall_shear_hysteresis(&wall, &model, AnalysisKind::Incremental),
        HysteresisModel::Standard
    );
}

#[test]
fn test_flexural_alpha_y_sugano_for_rc_beam() {
    use sepika_core::section_shape::{RcBeamRebar, SectionShape};

    let mut model = make_diaphragm_model();
    model.materials[0].young = 20_000.0;
    let mut rebar_material = model.materials[0].clone();
    rebar_material.id = MaterialId(1);
    rebar_material.category = MaterialCategory::Rebar;
    rebar_material.young = 205000.0;
    rebar_material.fc = None;
    rebar_material.fy = Some(345.0);
    model.materials.push(rebar_material);
    model.sections[0].rebar_material = Some(MaterialId(1));
    let beam = ElementData {
        id: ElemId(0),
        kind: ElementKind::Beam,
        nodes: smallvec::smallvec![NodeId(0), NodeId(1)],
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
    model.elements.push(beam.clone());

    assert!((flexural_alpha_y(&beam, &model) - 0.3).abs() < 1e-12);

    let rebar = RcBeamRebar {
        main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
        top: vec![3],
        bottom: vec![3],
        cover: 50.0,
        stirrup: sepika_core::section_shape::BeamStirrup {
            dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
            pitch: 100.0,
            legs: 2,
        },
    };
    model.sections[0].shape = Some(SectionShape::RcBeamRect {
        b: 400.0,
        d: 700.0,
        rebar,
    });
    let got = flexural_alpha_y(&beam, &model);
    assert!(
        (got - 0.2139982161389453).abs() < 1e-12,
        "菅野式の αy: got={got}"
    );
    assert!(got > 0.0 && got < 1.0);
    assert!(
        (got - 0.3).abs() > 1e-3,
        "菅野式の値が既定 0.3 と区別できること（got={got}）"
    );

    let mut column = beam;
    column.nodes = smallvec::smallvec![NodeId(0), NodeId(2)];
    column.section = Some(SectionId(1));
    assert!((flexural_alpha_y(&column, &model) - 0.3).abs() < 1e-12);
}

#[test]
fn test_rc_beam_flexural_spring_exhibits_takeda_degradation() {
    use sepika_core::model::HysteresisModel;
    use sepika_core::section_shape::{BeamStirrup, RcBeamRebar, SectionShape};

    let mut model = make_diaphragm_model();
    let mut rebar_material = model.materials[0].clone();
    rebar_material.id = MaterialId(1);
    rebar_material.category = MaterialCategory::Rebar;
    rebar_material.name = "SD345".into();
    rebar_material.young = 205000.0;
    rebar_material.fc = None;
    rebar_material.fy = Some(345.0);
    model.materials.push(rebar_material);
    model.sections[0].rebar_material = Some(MaterialId(1));
    let beam = ElementData {
        id: ElemId(0),
        kind: ElementKind::Beam,
        nodes: smallvec::smallvec![NodeId(0), NodeId(1)],
        section: Some(SectionId(0)),
        local_axis: LocalAxis {
            ref_vector: [0.0, 1.0, 0.0],
        },
        end_cond: [EndCondition::Fixed, EndCondition::Fixed],
        force_regime: ForceRegime::ConcentratedSpring,
        rigid_zone: Default::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    };
    model.elements.push(beam.clone());
    model.sections[0].shape = Some(SectionShape::RcBeamRect {
        b: 400.0,
        d: 700.0,
        rebar: RcBeamRebar {
            main_dia: sepika_core::section_shape::RebarSize::Standard(
                sepika_core::section_shape::StandardRebar::D22,
            ),
            top: vec![3],
            bottom: vec![3],
            cover: 50.0,
            stirrup: BeamStirrup {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs: 2,
            },
        },
    });
    model.sections[0].depth = 700.0;
    model.sections[0].width = 400.0;
    model.sections[0].iy = 400.0 * 700.0f64.powi(3) / 12.0;
    model.sections[0].iz = 700.0 * 400.0f64.powi(3) / 12.0;
    model.set_member_rc_beam_reference(
        ElemId(0),
        Some(sepika_core::model::RcBeamReference::AntisymmetricHalfMemberWithoutAxialForce),
    );
    model.materials[0].young = 25_000.0;
    model.materials[0].fc = Some(24.0);
    model.materials[0].fy = Some(345.0);

    let rule = resolve_member_hysteresis(&beam, &model, AnalysisKind::Incremental);
    assert_eq!(rule, HysteresisModel::Takeda);
    let [(mut si, backbone), (_sj, _)] =
        build_flexural_springs(&beam, &model, rule, StrengthBasis::Nominal);
    assert!(backbone.mn.is_none());

    let (_m0, k0) = si.trial(1e-8);
    si.commit();
    assert!(k0 > 0.0);

    let big = 0.02_f64;
    let (m_peak, _) = si.trial(big);
    si.commit();
    assert!(m_peak > 0.0, "should carry positive moment at peak");

    let (m1, _) = si.trial(big * 0.95);
    let (m2, _) = si.trial(big * 0.90);
    let ku = (m1 - m2) / (big * 0.05);
    assert!(
        ku < k0 * 0.999,
        "Takeda unloading stiffness ({ku}) must be below initial ({k0})"
    );
    assert!(ku > 0.0, "unloading stiffness must stay positive");
}

#[test]
fn test_steel_beam_flexural_spring_buckling_degrades() {
    use sepika_core::model::HysteresisModel;
    use sepika_core::section_shape::SectionShape;

    let mut model = make_diaphragm_model();
    let beam = ElementData {
        id: ElemId(0),
        kind: ElementKind::Beam,
        nodes: smallvec::smallvec![NodeId(0), NodeId(1)],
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
    model.elements.push(beam.clone());
    model.sections[0].shape = Some(SectionShape::SteelH {
        root_r: Some(0.0),
        height: 400.0,
        width: 200.0,
        web_thick: 8.0,
        flange_thick: 13.0,
    });
    model.sections[0].depth = 400.0;
    model.sections[0].width = 200.0;
    model.sections[0].iz = 200.0 * 400.0f64.powi(3) / 12.0;
    model.materials[0].fy = Some(325.0);
    model.set_member_hysteresis(ElemId(0), HysteresisModel::SteelBuckling);

    let rule = resolve_member_hysteresis(&beam, &model, AnalysisKind::Incremental);
    assert_eq!(rule, HysteresisModel::SteelBuckling);
    let [(mut si, backbone), (_sj, _)] =
        build_flexural_springs(&beam, &model, rule, StrengthBasis::Nominal);
    assert!(
        backbone.mn.is_some(),
        "座屈考慮型は set_yield 対応で N-M 相関適用可"
    );

    let (_m0, k0) = si.trial(1e-9);
    si.commit();
    assert!(k0 > 0.0);
    let theta_y = { 1e-3 };
    let mut m_max = 0.0_f64;
    let mut m_last = 0.0_f64;
    for i in 1..=200 {
        let th = theta_y * i as f64 * 0.5;
        let (m, _) = si.trial(th);
        si.commit();
        m_max = m_max.max(m);
        m_last = m;
    }
    assert!(m_max > 0.0);
    assert!(
        m_last < m_max * 0.999,
        "buckling degradation: last M ({m_last}) must fall below peak ({m_max})"
    );
}

#[test]
fn axial_factor_preserves_nonaxial_stiffness_and_mass() {
    let mut model = make_diaphragm_model();
    model.materials[0].density = 7.85e-9;
    let ctx = crate::behavior::Ctx { model: &model };
    let data = ElementData {
        id: ElemId(0),
        kind: ElementKind::Beam,
        nodes: smallvec::smallvec![NodeId(0), NodeId(1)],
        section: Some(SectionId(0)),
        local_axis: LocalAxis {
            ref_vector: [0.0, 1.0, 0.0],
        },
        end_cond: [EndCondition::Fixed; 2],
        force_regime: ForceRegime::default(),
        rigid_zone: Default::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    };
    let normal = build_behavior(&data, &model);
    let reduced = build_behavior_with_axial_factor(&data, &model, 1e-6).unwrap();
    let kn = normal.tangent_stiffness(&ctx);
    let kr = reduced.tangent_stiffness(&ctx);
    for i in 0..12 {
        for j in 0..12 {
            let expected = kn.get(i, j)
                * if [0, 6].contains(&i) && [0, 6].contains(&j) {
                    1e-6
                } else {
                    1.0
                };
            assert!((kr.get(i, j) - expected).abs() <= expected.abs() * 1e-12);
        }
    }
    for option in [
        crate::behavior::MassOption::Lumped,
        crate::behavior::MassOption::Consistent,
    ] {
        let mn = normal.mass_matrix(option);
        let mr = reduced.mass_matrix(option);
        for i in 0..12 {
            for j in 0..12 {
                assert_eq!(mn.get(i, j), mr.get(i, j));
            }
        }
    }
}

#[test]
fn zero_increment_concentrated_factory_keeps_equilibrium_tangent_force_and_history() {
    use sepika_material::UniaxialMaterial;
    let mut model = make_diaphragm_model();
    let beam = ElementData {
        id: ElemId(0),
        kind: ElementKind::Beam,
        nodes: smallvec::smallvec![NodeId(0), NodeId(1)],
        section: Some(SectionId(0)),
        local_axis: LocalAxis {
            ref_vector: [0.0, 1.0, 0.0],
        },
        end_cond: [EndCondition::Fixed, EndCondition::Fixed],
        force_regime: ForceRegime::ConcentratedSpring,
        rigid_zone: Default::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    };
    model.set_member_hysteresis(ElemId(0), sepika_core::model::HysteresisModel::Takeda);
    let mut behavior = build_nonlinear_behavior(
        &beam,
        &model,
        StrengthBasis::Nominal,
        AnalysisKind::Incremental,
        None,
    );
    let ctx = crate::behavior::Ctx { model: &model };
    type Snapshot = (
        Vec<Box<dyn sepika_material::UniaxialMaterial>>,
        [f64; 4],
        [f64; 4],
        crate::frame::beam::state::ElasticLoadState,
    );
    let initial = behavior.snapshot_state();
    let initial = crate::frame::shear::axial_bending_snapshot(initial.as_ref())
        .downcast_ref::<Snapshot>()
        .unwrap();
    let k0 = 6.0 * 20000.0 * 833.33 / 5000.0;
    for spring in &initial.0 {
        assert!((spring.probe(0.0).1 - k0).abs() < 1e-9);
        let mut material =
            sepika_material::HysteresisMaterial::new(sepika_material::HysteresisRule::Takeda {
                crack: (10.0, 0.01),
                yield_point: (20.0, 0.02),
                ultimate: (30.0, 0.04),
                alpha: 0.0,
            });
        material
            .deserialize_state(&spring.serialize_state())
            .unwrap();
    }
    let du = crate::behavior::LocalVec {
        data: smallvec::smallvec![0.0, 0.0, 0.0, 0.0, 0.0, -0.001, 0.0, 0.0, 0.0, 0.0, 0.0, 0.001],
    };
    behavior.update_state(&du, true, &ctx).unwrap();
    let before = behavior.snapshot_state();
    let state = crate::frame::shear::axial_bending_snapshot(before.as_ref())
        .downcast_ref::<Snapshot>()
        .unwrap();
    let k = behavior.tangent_stiffness(&ctx);
    let f = behavior.internal_force(&ctx);
    for i in 0..12 {
        let expected: f64 = (0..12).map(|j| k.get(i, j) * du.data[j]).sum();
        assert!((f.data[i] - expected).abs() < 1e-7);
    }
    for end in 0..2 {
        assert!((state.0[end].probe(state.1[end]).0 - f.data[5 + 6 * end]).abs() < 1e-7);
        assert!(
            (behavior.end_spring_rotations().unwrap()[end] + state.2[end] - du.data[5 + 6 * end])
                .abs()
                < 1e-12
        );
    }
    let zero = crate::behavior::LocalVec {
        data: smallvec::smallvec![0.0;12],
    };
    behavior.update_state(&zero, false, &ctx).unwrap();
    behavior.commit_state();
    let after = behavior.snapshot_state();
    let after = crate::frame::shear::axial_bending_snapshot(after.as_ref())
        .downcast_ref::<Snapshot>()
        .unwrap();
    assert_eq!(state.1, after.1);
    assert_eq!(state.2, after.2);
    for end in 0..2 {
        assert_eq!(
            state.0[end].serialize_state(),
            after.0[end].serialize_state()
        );
    }
    assert_eq!(k.data, behavior.tangent_stiffness(&ctx).data);
    assert_eq!(f.data, behavior.internal_force(&ctx).data);
    behavior.update_state(&du, false, &ctx).unwrap();
    behavior.revert_state();
    assert_eq!(f.data, behavior.internal_force(&ctx).data);
}

pub(crate) fn wall_side_column_factory_model() -> Model {
    use sepika_core::section_shape::{RcRectColumnRebar, RectColumnHoop, SectionShape};
    let mut model = elastic_wall_girder_model();
    let mut rebar = model.materials[0].clone();
    rebar.id = MaterialId(1);
    rebar.category = MaterialCategory::Rebar;
    rebar.name = "SD345".into();
    rebar.young = 200_000.0;
    rebar.fy = Some(345.0);
    rebar.fc = None;
    model.materials.push(rebar);
    let mut section = SectionShape::RcColumnRect {
        b: 600.0,
        d: 600.0,
        rebar: RcRectColumnRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
            x: vec![4],
            y: vec![4],
            cover: 40.0,
            hoop: RectColumnHoop {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs_x: 2,
                legs_y: 2,
            },
        },
    }
    .to_section(SectionId(1), "C1".into());
    section.frame_use = Some(FrameSectionUse::Column);
    section.material = Some(MaterialId(0));
    section.rebar_material = Some(MaterialId(1));
    section.shear_rebar_material = Some(MaterialId(1));
    model.sections[1] = section;
    let mut column = model.elements[0].clone();
    column.id = ElemId(3);
    column.section = Some(SectionId(1));
    column.nodes = smallvec::smallvec![NodeId(0), NodeId(2)];
    column.local_axis.ref_vector = [1.0, 0.0, 0.0];
    model.elements.push(column.clone());
    column.id = ElemId(4);
    column.nodes = smallvec::smallvec![NodeId(1), NodeId(3)];
    model.elements.push(column);
    model
}

#[test]
fn direct_side_column_factories_reject_conflicting_endpoint_and_section_ownership() {
    let model = wall_side_column_factory_model();
    for conflict in 0..4 {
        let mut data = model.elements[3].clone();
        match conflict {
            0 => data.nodes = smallvec::smallvec![NodeId(1), NodeId(3)],
            1 => data.section = Some(SectionId(0)),
            2 => data.section = None,
            _ => data.nodes = model.elements[0].nodes.clone(),
        }
        for analysis in [
            None,
            Some(AnalysisKind::Incremental),
            Some(AnalysisKind::TimeHistory),
        ] {
            let reason =
                wall_side_column_input_issue(&data, &model, analysis).expect("物理所有の矛盾");
            assert!(reason.contains("部材 ID 3") && reason.contains("壁 ID [2]"));
            assert!(reason.contains(if conflict == 0 || conflict == 3 {
                "端点"
            } else {
                "断面参照"
            }));
            let panic = std::panic::catch_unwind(|| match analysis {
                None => build_behavior(&data, &model),
                Some(kind) => {
                    build_nonlinear_behavior(&data, &model, StrengthBasis::Nominal, kind, None)
                }
            })
            .err()
            .expect("直接生成も同じ理由で拒否");
            assert_eq!(panic.downcast_ref::<String>(), Some(&reason));
            if let Some(kind) = analysis {
                let view = build_hinge_view(&data, &model, StrengthBasis::Nominal, kind, 0.0, 4, 8)
                    .unwrap();
                assert_eq!(view.model, AnalysisHingeModel::Other);
                assert_eq!(view.unavailability_reason, Some(reason));
            }
        }
    }
}

#[test]
fn steel_wall_is_rejected_by_linear_and_nonlinear_factories() {
    let mut model = wall_side_column_factory_model();
    model.materials[1].category = MaterialCategory::Steel;
    model.sections[2].shape = None;
    model.sections[2].material = Some(MaterialId(1));
    model.sections[2].thickness = Some(9.0);
    let wall = model
        .elements
        .iter()
        .find(|elem| elem.kind == ElementKind::Wall)
        .unwrap();
    let expected = model.validate_wall_primary_materials().unwrap_err();
    for kind in [
        None,
        Some(AnalysisKind::Incremental),
        Some(AnalysisKind::TimeHistory),
    ] {
        assert_eq!(
            wall_side_column_input_issue(wall, &model, kind).as_ref(),
            Some(&expected)
        );
        if let Some(kind) = kind {
            assert!(nonlinear_input_issues_for_kind(&model, kind).contains(&expected));
        }
        let panic = std::panic::catch_unwind(|| match kind {
            None => build_behavior(wall, &model),
            Some(kind) => {
                build_nonlinear_behavior(wall, &model, StrengthBasis::Nominal, kind, None)
            }
        })
        .err()
        .unwrap();
        assert_eq!(panic.downcast_ref::<String>(), Some(&expected));
    }
}

#[test]
fn side_column_construction_clones_allow_representation_reverse_ends_and_original_end_conditions() {
    use crate::behavior::Ctx;
    let model = wall_side_column_factory_model();
    let ctx = Ctx { model: &model };
    for reverse in [false, true] {
        for condition in [
            EndCondition::Fixed,
            EndCondition::Pinned,
            EndCondition::SemiRigid { k_theta: 1e8 },
        ] {
            {
                let mut data = model.elements[3].clone();
                if reverse {
                    data.nodes.reverse();
                }
                data.end_cond[0] = condition;
                data.force_regime = ForceRegime::Fiber;
                for analysis in [None, Some(AnalysisKind::Incremental)] {
                    assert!(wall_side_column_input_issue(&data, &model, analysis).is_none());
                    let member = match analysis {
                        None => build_behavior(&data, &model),
                        Some(kind) => build_nonlinear_behavior(
                            &data,
                            &model,
                            StrengthBasis::Nominal,
                            kind,
                            None,
                        ),
                    };
                    let matrix = member.tangent_stiffness(&ctx);
                    assert_eq!(member.n_dof(), 12);
                    for i in 0..12 {
                        for j in 0..12 {
                            assert!(matrix.get(i, j).is_finite());
                        }
                    }
                    if analysis.is_some() {
                        assert!(member.fiber_section_states().is_some());
                    }
                }
            }
        }
    }
}

#[test]
fn wall_side_column_factories_preserve_initial_stiffness_release_and_axial_history() {
    use crate::behavior::{Ctx, LocalVec};
    let model = wall_side_column_factory_model();
    let data = &model.elements[3];
    let ctx = Ctx { model: &model };
    assert!(wall_side_column_input_issue(data, &model, Some(AnalysisKind::Incremental)).is_none());
    let mut linear = build_behavior(data, &model);
    let mut nonlinear = build_nonlinear_behavior(
        data,
        &model,
        StrengthBasis::Nominal,
        AnalysisKind::Incremental,
        None,
    );
    let k = linear.tangent_stiffness(&ctx);
    let kn = nonlinear.tangent_stiffness(&ctx);
    for i in 0..12 {
        for j in 0..12 {
            approx::assert_relative_eq!(
                k.get(i, j),
                kn.get(i, j),
                epsilon = 1e-4,
                max_relative = 1e-8
            );
        }
    }
    let mut u = vec![0.0; 12];
    u[6] = 1.0;
    linear
        .update_state(
            &LocalVec {
                data: u.clone().into(),
            },
            false,
            &ctx,
        )
        .unwrap();
    nonlinear
        .update_state(&LocalVec { data: u.into() }, false, &ctx)
        .unwrap();
    assert!(linear
        .internal_force(&ctx)
        .data
        .iter()
        .all(|f| f.abs() < 1e-3));
    assert!(nonlinear
        .internal_force(&ctx)
        .data
        .iter()
        .all(|f| f.abs() < 1e-3));
    let view = build_hinge_view(
        data,
        &model,
        StrengthBasis::Nominal,
        AnalysisKind::Incremental,
        0.0,
        4,
        8,
    )
    .unwrap();
    assert_eq!(view.model, AnalysisHingeModel::Fiber);
    for sign in [-1.0, 1.0] {
        let mut member = build_nonlinear_behavior(
            data,
            &model,
            StrengthBasis::Nominal,
            AnalysisKind::Incremental,
            None,
        );
        let mut previous = 0.0;
        let mut peak = 0.0;
        for delta in [sign * 0.05, sign * 2.0, sign * 4.0, sign * 3.0, sign * 4.0] {
            let mut du = vec![0.0; 12];
            du[8] = delta - previous;
            member
                .update_state(&LocalVec { data: du.into() }, true, &ctx)
                .unwrap();
            let force = member.internal_force(&ctx).data[8];
            assert!(force.is_finite());
            if delta.abs() == 4.0 {
                peak = force;
            }
            previous = delta;
        }
        assert!(peak.abs() > 1.0);
        assert!(!member.fiber_section_states().expect("材料履歴").is_empty());
        let elastic = k.get(8, 8) * previous;
        assert!(
            (peak - elastic).abs() > elastic.abs() * 0.01,
            "弾性置換ではない {sign}: {peak} vs {elastic}"
        );
    }
}

#[test]
fn wall_side_column_rejections_agree_on_analysis_ids_and_reasons() {
    let mut model = wall_side_column_factory_model();
    model.elements[3].force_regime = ForceRegime::ConcentratedSpring;
    {
        let analysis = AnalysisKind::TimeHistory;
        let data = &model.elements[3];
        let issue = wall_side_column_input_issue(data, &model, Some(analysis)).expect("未定式化");
        assert!(issue.contains("部材 ID 3") && issue.contains("壁 ID [2]"));
        assert!(nonlinear_input_issues_for_kind(&model, analysis).contains(&issue));
        let view =
            build_hinge_view(data, &model, StrengthBasis::Nominal, analysis, 0.0, 4, 8).unwrap();
        assert_eq!(view.model, AnalysisHingeModel::Other);
        assert_eq!(view.unavailability_reason, Some(issue.clone()));
        let panic = std::panic::catch_unwind(|| {
            build_nonlinear_behavior(data, &model, StrengthBasis::Nominal, analysis, None)
        })
        .err()
        .expect("直接factory拒否");
        assert_eq!(panic.downcast_ref::<String>(), Some(&issue));
    }
    model.elements[3].force_regime = ForceRegime::Fiber;
    model.sections[1].material = None;
    let data = &model.elements[3];
    let issue = wall_side_column_input_issue(data, &model, None).unwrap();
    assert!(issue.contains("材料が設定されていません"));
    let panic = std::panic::catch_unwind(|| build_behavior(data, &model))
        .err()
        .unwrap();
    assert_eq!(panic.downcast_ref::<String>(), Some(&issue));
}

#[test]
fn 側柱は対象外のrcパネルに接続しない() {
    use crate::behavior::Ctx;
    let mut model = wall_side_column_factory_model();
    let mut panel = model.elements[3].clone();
    panel.id = ElemId(5);
    panel.kind = ElementKind::PanelZone;
    panel.nodes = smallvec::smallvec![NodeId(0)];
    model.elements.push(panel);
    let data = &model.elements[3];
    let ctx = Ctx { model: &model };
    let no_panel = {
        let mut bare = model.clone();
        bare.elements.pop();
        build_behavior(data, &bare).tangent_stiffness(&Ctx { model: &bare })
    };
    for nonlinear in [false, true] {
        let member = if nonlinear {
            build_nonlinear_behavior(
                data,
                &model,
                StrengthBasis::Nominal,
                AnalysisKind::Incremental,
                None,
            )
        } else {
            build_behavior(data, &model)
        };
        assert_eq!(member.n_dof(), 12);
        let k = member.tangent_stiffness(&ctx);
        for i in 0..12 {
            for j in 0..12 {
                approx::assert_relative_eq!(
                    k.get(i, j),
                    no_panel.get(i, j),
                    epsilon = 1e-4,
                    max_relative = 1e-8
                );
            }
        }
    }
}

#[test]
fn panel_757_valid_steel_joint_couples_each_factory_representation_once() {
    use crate::behavior::Ctx;
    use sepika_core::section_shape::SectionShape;

    let mut model = make_diaphragm_model();
    model.nodes[1].coord = [3_600.0, 4_800.0, 3_000.0];
    model.materials[0].name = "SN400B".into();
    model.materials[0].young = 205_000.0;
    model.materials[0].fy = Some(235.0);
    for (index, usage, height, width, web_thick, flange_thick) in [
        (0, FrameSectionUse::Girder, 600.0, 200.0, 11.0, 17.0),
        (1, FrameSectionUse::Column, 400.0, 300.0, 13.0, 21.0),
    ] {
        let mut section = SectionShape::SteelH {
            height,
            width,
            web_thick,
            flange_thick,
            root_r: Some(0.0),
        }
        .to_section(SectionId(index), "S".into());
        section.frame_use = Some(usage);
        section.material = Some(MaterialId(0));
        model.sections[index as usize] = section;
    }
    let column = ElementData {
        id: ElemId(0),
        kind: ElementKind::Beam,
        nodes: smallvec::smallvec![NodeId(0), NodeId(2)],
        section: Some(SectionId(1)),
        local_axis: LocalAxis {
            ref_vector: [0.6, 0.8, 0.0],
        },
        end_cond: [EndCondition::Fixed; 2],
        force_regime: ForceRegime::default(),
        rigid_zone: Default::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    };
    let mut girder = column.clone();
    girder.id = ElemId(1);
    girder.nodes = smallvec::smallvec![NodeId(2), NodeId(1)];
    girder.section = Some(SectionId(0));
    girder.local_axis.ref_vector = [0.0, 0.0, 1.0];
    let mut panel = column.clone();
    panel.id = ElemId(2);
    panel.kind = ElementKind::PanelZone;
    panel.nodes = smallvec::smallvec![NodeId(2)];
    panel.section = None;
    model.elements = vec![column, girder, panel];
    assert!(
        crate::frame::member_load::cmq_with_rigid_zone(&model, &model.elements[1], &[]).is_ok()
    );
    let mut invalid = model.clone();
    let mut column_material = invalid.materials[0].clone();
    column_material.id = MaterialId(1);
    column_material.shear = Some(0.0);
    invalid.materials.push(column_material);
    invalid.sections[1].material = Some(MaterialId(1));
    let reason =
        crate::frame::member_load::cmq_with_rigid_zone(&invalid, &invalid.elements[1], &[])
            .err()
            .unwrap();
    assert!(
        reason.contains("接合部") && reason.contains('G'),
        "{reason}"
    );

    let mut bare = model.clone();
    bare.elements.pop();
    for nonlinear in [false, true] {
        let build = |model: &Model| {
            let data = &model.elements[0];
            if nonlinear {
                build_nonlinear_behavior(
                    data,
                    model,
                    StrengthBasis::Nominal,
                    AnalysisKind::Incremental,
                    None,
                )
            } else {
                build_behavior(data, model)
            }
        };
        let inner = build(&bare);
        let wrapped = build(&model);
        assert_eq!(inner.n_dof(), 12);
        assert_eq!(wrapped.n_dof(), 14);
        let expected = inner.tangent_stiffness(&Ctx { model: &bare });
        let actual = wrapped.tangent_stiffness(&Ctx { model: &model });
        for i in 0..12 {
            for j in 0..12 {
                approx::assert_relative_eq!(
                    actual.get(i, j),
                    expected.get(i, j),
                    epsilon = 1e-4,
                    max_relative = 1e-8
                );
            }
            for axis in 0..2 {
                approx::assert_relative_eq!(
                    actual.get(i, 12 + axis),
                    0.5 * expected.get(i, 9 + axis),
                    epsilon = 1e-4,
                    max_relative = 1e-8
                );
                approx::assert_relative_eq!(
                    actual.get(12 + axis, i),
                    0.5 * expected.get(9 + axis, i),
                    epsilon = 1e-4,
                    max_relative = 1e-8
                );
            }
        }
        for i in 0..2 {
            for j in 0..2 {
                approx::assert_relative_eq!(
                    actual.get(12 + i, 12 + j),
                    0.25 * expected.get(9 + i, 9 + j),
                    epsilon = 1e-4,
                    max_relative = 1e-8
                );
            }
        }
    }
}

#[test]
fn eccentric_beam_factory_preserves_work_stiffness_mass_and_committed_member_forces() {
    use crate::behavior::{Ctx, LocalVec, MassOption};
    for regime in [ForceRegime::ConcentratedSpring, ForceRegime::Fiber] {
        for offset in [-100.0, 0.0, 100.0] {
            let mut model = eccentric_member_model(offset);
            model.elements[0].force_regime = regime;
            let data = &model.elements[0];
            let ctx = Ctx { model: &model };
            let mut behavior = build_nonlinear_behavior(
                data,
                &model,
                StrengthBasis::Nominal,
                AnalysisKind::Incremental,
                None,
            );
            let mut displacement = LocalVec {
                data: smallvec::smallvec![0.0; 12],
            };
            displacement.data[4] = 0.001;
            displacement.data[10] = 0.001;
            displacement.data[8] = -1.0;
            behavior.update_state(&displacement, true, &ctx).unwrap();
            assert!(behavior
                .internal_force(&ctx)
                .data
                .iter()
                .all(|v| v.abs() < 1e-6));
            let mut stretch = LocalVec {
                data: smallvec::smallvec![0.0; 12],
            };
            stretch.data[6] = 0.5;
            behavior.update_state(&stretch, true, &ctx).unwrap();
            let response = behavior.state_frame_load_response().unwrap().unwrap();
            let expected = 1000.0;
            for (index, sign) in [(0, -1.0), (6, 1.0)] {
                assert!((response.nodal_residual.data[index] - sign * expected).abs() < 1e-6);
                assert!(
                    (response.nodal_residual.data[index + 4] - sign * expected * offset).abs()
                        < 1e-6
                );
                assert!(response.physical_frame_end_force_global[index + 4].abs() < 1e-6);
            }
            let saved = behavior.serialize_checkpoint();
            let snapshot = behavior.snapshot_state();
            behavior.update_state(&stretch, false, &ctx).unwrap();
            behavior.revert_state();
            assert_eq!(behavior.serialize_checkpoint(), saved);
            behavior.update_state(&stretch, false, &ctx).unwrap();
            behavior.restore_state(snapshot.as_ref());
            assert_eq!(behavior.serialize_checkpoint(), saved);
            behavior.deserialize_checkpoint(&saved).unwrap();
            let tangent = behavior.tangent_stiffness(&ctx);
            let force = behavior.internal_force(&ctx);
            let h = 1e-7;
            let mut increment = LocalVec {
                data: smallvec::smallvec![0.0; 12],
            };
            increment.data[10] = h;
            behavior.update_state(&increment, false, &ctx).unwrap();
            let perturbed = behavior.internal_force(&ctx);
            for row in 0..12 {
                assert!(
                    ((perturbed.data[row] - force.data[row]) / h - tangent.get(row, 10)).abs()
                        < 1e-3 * tangent.get(row, 10).abs().max(1.0)
                );
            }
            behavior.revert_state();
            for option in [MassOption::Lumped, MassOption::Consistent] {
                let mass = behavior.try_mass_matrix(option).unwrap();
                let total_x_mass =
                    mass.get(0, 0) + mass.get(0, 6) + mass.get(6, 0) + mass.get(6, 6);
                assert!((total_x_mass - 0.001).abs() < 1e-12);
                let moment_sum =
                    mass.get(4, 0) + mass.get(4, 6) + mass.get(10, 0) + mass.get(10, 6);
                assert!((moment_sum - offset * total_x_mass).abs() < 1e-12);
            }
        }
    }
}

fn eccentric_member_model(offset: f64) -> Model {
    let mut model = make_diaphragm_model();
    model.nodes.truncate(2);
    model.constraints.clear();
    model.nodes[1].coord = [1000.0, 0.0, 0.0];
    model.materials[0].density = 1e-8;
    model.elements.push(ElementData {
        id: ElemId(0),
        kind: ElementKind::Beam,
        nodes: smallvec::smallvec![NodeId(0), NodeId(1)],
        section: Some(SectionId(0)),
        local_axis: LocalAxis {
            ref_vector: [0.0, 1.0, 0.0],
        },
        end_cond: [EndCondition::Fixed; 2],
        force_regime: ForceRegime::default(),
        rigid_zone: Default::default(),
        end_offsets_mm: [[0.0, 0.0, offset]; 2],
        plastic_zone: Some(100.0),
        spring: None,
    });
    model
}

#[test]
fn eccentric_sloped_and_reversed_members_keep_axial_force_and_released_physical_moment() {
    for direction in [[1.0, 0.0, 0.0], [0.8, 0.0, 0.6]] {
        for reversed in [false, true] {
            for offset in [-100.0, 0.0, 100.0] {
                for released in [[false, false], [true, false], [true, true]] {
                    for rigid in [0.0, 100.0] {
                        let mut model = eccentric_member_model(offset);
                        model.nodes[1].coord = direction.map(|d| d * 1000.0);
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
                        let data = &model.elements[0];
                        let mut behavior = build_behavior(data, &model);
                        let mut displacement = [0.0; 12];
                        let moving = if reversed { 0 } else { 6 };
                        for d in 0..3 {
                            displacement[moving + d] = direction[d] * 0.5;
                        }
                        behavior
                            .update_state(
                                &crate::behavior::LocalVec {
                                    data: smallvec::SmallVec::from_slice(&displacement),
                                },
                                true,
                                &crate::behavior::Ctx { model: &model },
                            )
                            .unwrap();
                        let force =
                            behavior.internal_force(&crate::behavior::Ctx { model: &model });
                        for end in 0..2 {
                            let sign = if (end == 0) == reversed { 1.0 } else { -1.0 };
                            assert!(
                                (force.data[6 * end] - sign * 1000.0 * direction[0]).abs() < 1e-6
                            );
                            assert!(
                                (force.data[6 * end + 2] - sign * 1000.0 * direction[2]).abs()
                                    < 1e-6
                            );
                            assert!(
                                (force.data[6 * end + 4] - sign * 1000.0 * direction[0] * offset)
                                    .abs()
                                    < 1e-6
                            );
                        }
                        let physical = behavior.recover_forces(&displacement).unwrap();
                        assert!(physical
                            .at
                            .iter()
                            .all(|(_, f)| f[4].abs() < 1e-6 && f[5].abs() < 1e-6));
                    }
                }
            }
        }
    }
}

#[test]
fn extreme_offsets_reject_lost_beam_bending_stiffness_but_keep_brace_axial_stiffness() {
    use crate::frame::{beam::BeamElement, truss::TrussElement};
    let mut model = eccentric_member_model(0.0);
    model.nodes[1].coord[0] = 1e155;
    model.elements[0].end_offsets_mm[1][0] = 1e154;
    for usage in [FrameSectionUse::Girder, FrameSectionUse::Column] {
        model.sections[0].frame_use = Some(usage);
        let data = &model.elements[0];
        let error = BeamElement::try_new(data, &model).err().unwrap();
        assert!(
            error.contains("部材 ID 0")
                && error.contains("曲げ剛性 EI")
                && error.contains("演算で0"),
            "{error}"
        );
        assert_eq!(elastic_stiffness_input_issue(data, &model), Some(error));
    }
    model.sections[0].frame_use = Some(FrameSectionUse::Brace);
    model.elements[0].kind = ElementKind::Brace;
    let brace = &model.elements[0];
    assert_eq!(elastic_stiffness_input_issue(brace, &model), None);
    let truss = TrussElement::try_new(brace, &model).unwrap();
    let axial_n_mm = truss.local_stiffness().get(0, 0);
    assert!((axial_n_mm / 1.818_181_818_181_818e-149 - 1.0).abs() < 1e-14);
}

#[test]
fn brace_distinguishes_lost_axial_stiffness_from_a_positive_subnormal_value() {
    use crate::frame::truss::TrussElement;
    let mut model = eccentric_member_model(0.0);
    model.sections[0].frame_use = Some(FrameSectionUse::Brace);
    model.sections[0].area = 1e-174;
    model.materials[0].young = 2e5;
    model.elements[0].kind = ElementKind::Brace;
    model.elements[0].end_offsets_mm[1][0] = 1e154;
    let brace = &model.elements[0];
    model.nodes[1].coord[0] = 1e155;
    let error = TrussElement::try_new(brace, &model).err().unwrap();
    assert!(
        error.contains("ブレース ID 0") && error.contains("軸剛性 EA/L が演算で0"),
        "{error}"
    );
    assert_eq!(elastic_stiffness_input_issue(brace, &model), Some(error));

    model.nodes[1].coord[0] = 1000.0;
    let truss = TrussElement::try_new(brace, &model).unwrap();
    assert_eq!(truss.local_stiffness().get(0, 0), 2e-323);
    assert_eq!(elastic_stiffness_input_issue(brace, &model), None);

    model.sections[0].area = 0.0;
    assert_eq!(elastic_stiffness_input_issue(brace, &model), None);
    model.materials[0].young = 0.0;
    assert!(elastic_stiffness_input_issue(brace, &model)
        .unwrap()
        .contains("ヤング係数"));
}

#[test]
fn elastic_input_and_construction_enforce_member_length_limits_after_offsets() {
    use crate::frame::{beam::BeamElement, truss::TrussElement};
    for (length_mm, beam_ok, brace_ok) in [
        (3e-162, false, false),
        (1e-12_f64.next_down(), false, false),
        (1e-12, false, true),
        (1e-12_f64.next_up(), true, true),
    ] {
        for (usage, accepted) in [
            (FrameSectionUse::Girder, beam_ok),
            (FrameSectionUse::Column, beam_ok),
            (FrameSectionUse::Brace, brace_ok),
        ] {
            let mut model = eccentric_member_model(100.0);
            model.nodes[1].coord[0] = length_mm;
            model.sections[0].frame_use = Some(usage);
            if usage == FrameSectionUse::Brace {
                model.elements[0].kind = ElementKind::Brace;
            }
            let data = &model.elements[0];
            let stiffness = if usage == FrameSectionUse::Brace {
                TrussElement::try_new(data, &model).map(|e| e.local_stiffness())
            } else {
                BeamElement::try_new(data, &model).map(|e| e.local_stiffness())
            };
            let issue = elastic_stiffness_input_issue(data, &model);
            if accepted {
                assert_eq!(issue, None);
                let axial = stiffness.unwrap().get(0, 0);
                assert!(axial.is_finite() && axial > 0.0);
            } else {
                let error = stiffness.err().expect("剛性計算の適用外");
                assert!(
                    error.contains("ID 0")
                        && error.contains("実材軸長")
                        && error.contains("1e-12 mm"),
                    "{error}"
                );
                assert_eq!(issue, Some(error));
            }
        }
    }
}

#[test]
fn eccentric_axis_uses_node_level_and_reports_each_unresolved_input() {
    let mut model = eccentric_member_model(100.0);
    for node in &mut model.nodes {
        node.coord[2] = 3500.0;
    }
    model.stories.push(sepika_core::model::Story::new(
        sepika_core::ids::StoryId(0),
        "1F".into(),
        Some(0.0),
        Some(3000.0),
    ));
    assert_eq!(
        model
            .primary_frame_axis_ends(&model.elements[0])
            .unwrap()
            .unwrap(),
        [[0.0, 0.0, 3600.0], [1000.0, 0.0, 3600.0]]
    );
    assert!(model.validate_local_frames().is_ok());
    for (item, mutate) in [
        (
            "XYZ偏心",
            (|m: &mut Model| m.elements[0].end_offsets_mm = [[0.0, 0.0, f64::INFINITY]; 2])
                as fn(&mut Model),
        ),
        ("i端の接続節点座標", |m: &mut Model| {
            m.nodes[0].coord[0] = f64::NAN
        }),
        ("j端の節点", |m: &mut Model| {
            m.elements[0].nodes[1] = NodeId(99)
        }),
        ("実材軸長", |m: &mut Model| {
            m.nodes[1].coord = m.nodes[0].coord
        }),
        ("局所軸", |m: &mut Model| {
            m.elements[0].local_axis.ref_vector[0] = f64::NAN
        }),
        ("断面", |m: &mut Model| {
            m.elements[0].section = Some(SectionId(99))
        }),
        ("材料", |m: &mut Model| m.sections[0].material = None),
    ] {
        let mut invalid = model.clone();
        mutate(&mut invalid);
        let reason = invalid.validate_local_frames().unwrap_err();
        assert!(
            reason.contains("部材 ID 0") && reason.contains(item),
            "{reason}"
        );
    }
    model.sections[0].frame_use = Some(FrameSectionUse::Column);
    model.elements[0].end_offsets_mm = [[0.0; 3]; 2];
    assert!(model
        .primary_frame_axis_ends(&model.elements[0])
        .unwrap()
        .is_none());
    model.elements[0].kind = ElementKind::Brace;
    model.sections[0].frame_use = Some(FrameSectionUse::Girder);
    assert!(model
        .primary_frame_axis_ends(&model.elements[0])
        .unwrap()
        .is_none());
}

#[test]
fn eccentric_nonlinear_member_loads_keep_section_forces_separate_from_node_transfer() {
    let model = eccentric_member_model(100.0);
    let mut behavior = build_nonlinear_behavior(
        &model.elements[0],
        &model,
        StrengthBasis::Nominal,
        AnalysisKind::Incremental,
        None,
    );
    let loads = [sepika_core::model::MemberLoad::manual(
        ElemId(0),
        [1.0, 0.0, 0.0],
        sepika_core::model::MemberLoadKind::Distributed {
            a: 0.0,
            b: 1000.0,
            w1: 2.0,
            w2: 2.0,
        },
    )];
    let zero = crate::behavior::LocalVec {
        data: smallvec::smallvec![0.0; 12],
    };
    behavior
        .update_state_with_member_loads(
            &zero,
            &loads,
            true,
            &crate::behavior::Ctx { model: &model },
        )
        .unwrap();
    let state = behavior.state_frame_load_response().unwrap().unwrap();
    for end in 0..2 {
        assert!((state.nodal_residual.data[end * 6] + 1000.0).abs() < 1e-7);
        assert!((state.nodal_residual.data[end * 6 + 4] + 100000.0).abs() < 1e-7);
        assert!(state.physical_frame_end_force_global[end * 6 + 4].abs() < 1e-7);
    }
    let forces = state.section.recover(&[0.0, 0.5, 1.0]).unwrap();
    assert!(forces
        .at
        .iter()
        .all(|(_, f)| f[4].abs() < 1e-7 && f[5].abs() < 1e-7));
    let saved = behavior.serialize_checkpoint();
    behavior
        .update_state_with_member_loads(&zero, &[], false, &crate::behavior::Ctx { model: &model })
        .unwrap();
    behavior.revert_state();
    assert_eq!(behavior.serialize_checkpoint(), saved);
}

#[test]
fn xyz_end_offsets_keep_axial_equilibrium_and_physical_end_moments_in_all_formulations() {
    use crate::behavior::MassOption;
    use sepika_core::geom::vec3::{cross, dist, sub};
    for usage in [FrameSectionUse::Girder, FrameSectionUse::Column] {
        for offsets in [
            [[0.0; 3]; 2],
            [[100.0, 0.0, 0.0]; 2],
            [[100.0, 200.0, 300.0], [-50.0, 400.0, 600.0]],
        ] {
            for regime in [ForceRegime::ConcentratedSpring, ForceRegime::Fiber] {
                for nonlinear in [false, true] {
                    for reversed in [false, true] {
                        let mut model = eccentric_member_model(0.0);
                        model.sections[0].frame_use = Some(usage);
                        model.elements[0].force_regime = regime;
                        model.nodes[1].coord = if usage == FrameSectionUse::Column {
                            [1000.0, 0.0, 6000.0]
                        } else {
                            [6000.0, 0.0, 0.0]
                        };
                        model.elements[0].end_offsets_mm = offsets;
                        if reversed {
                            model.elements[0].nodes.reverse();
                            model.elements[0].end_offsets_mm.reverse();
                        }
                        let data = &model.elements[0];
                        let ends =
                            model
                                .primary_frame_axis_ends(data)
                                .unwrap()
                                .unwrap_or_else(|| {
                                    [
                                        model.node(data.nodes[0]).unwrap().coord,
                                        model.node(data.nodes[1]).unwrap().coord,
                                    ]
                                });
                        let length = dist(ends[0], ends[1]);
                        let direction = sub(ends[1], ends[0]).map(|v| v / length);
                        let mut behavior = if nonlinear {
                            build_nonlinear_behavior(
                                data,
                                &model,
                                StrengthBasis::Nominal,
                                AnalysisKind::Incremental,
                                None,
                            )
                        } else {
                            build_behavior(data, &model)
                        };
                        let mut displacement = [0.0; 12];
                        for axis in 0..3 {
                            displacement[6 + axis] = 0.01 * direction[axis];
                        }
                        let ctx = crate::behavior::Ctx { model: &model };
                        behavior
                            .update_state(
                                &crate::behavior::LocalVec {
                                    data: smallvec::SmallVec::from_slice(&displacement),
                                },
                                true,
                                &ctx,
                            )
                            .unwrap();
                        let force = behavior.internal_force(&ctx);
                        let expected_axial =
                            model.materials[0].young * model.sections[0].area * 0.01 / length;
                        let mut global_moment = [0.0; 3];
                        for side in 0..2 {
                            let expected_force = direction.map(|v| {
                                if side == 0 {
                                    -expected_axial * v
                                } else {
                                    expected_axial * v
                                }
                            });
                            let expected_moment = cross(data.end_offsets_mm[side], expected_force);
                            let arm_moment =
                                cross(model.node(data.nodes[side]).unwrap().coord, expected_force);
                            for axis in 0..3 {
                                assert!(
                                    (force.data[6 * side + axis] - expected_force[axis]).abs()
                                        < 1e-6
                                );
                                assert!(
                                    (force.data[6 * side + 3 + axis] - expected_moment[axis]).abs()
                                        < 1e-5
                                );
                                global_moment[axis] +=
                                    force.data[6 * side + 3 + axis] + arm_moment[axis];
                            }
                        }
                        assert!(global_moment.iter().all(|v| v.abs() < 1e-5));
                        let physical = behavior
                            .state_member_forces(&ctx)
                            .or_else(|| behavior.recover_forces(&displacement))
                            .unwrap();
                        assert!(physical
                            .at
                            .iter()
                            .all(|(_, f)| f[3..].iter().all(|v| v.abs() < 1e-5)));
                        for option in [MassOption::Lumped, MassOption::Consistent] {
                            let mass = behavior.try_mass_matrix(option).unwrap();
                            let total_x_mass =
                                mass.get(0, 0) + mass.get(0, 6) + mass.get(6, 0) + mass.get(6, 6);
                            let total_mass =
                                model.materials[0].density * model.sections[0].area * length;
                            assert!((total_x_mass - total_mass).abs() < 1e-10);
                            let mut inertia_moment = [0.0; 3];
                            for side in 0..2 {
                                let force = std::array::from_fn(|axis| {
                                    mass.get(6 * side + axis, 0) + mass.get(6 * side + axis, 6)
                                });
                                let arm = cross(model.node(data.nodes[side]).unwrap().coord, force);
                                for axis in 0..3 {
                                    inertia_moment[axis] += mass.get(6 * side + 3 + axis, 0)
                                        + mass.get(6 * side + 3 + axis, 6)
                                        + arm[axis];
                                }
                            }
                            let centroid =
                                std::array::from_fn(|axis| (ends[0][axis] + ends[1][axis]) / 2.0);
                            let expected_moment = cross(centroid, [total_mass, 0.0, 0.0]);
                            for axis in 0..3 {
                                assert!(
                                    (inertia_moment[axis] - expected_moment[axis]).abs() < 1e-8
                                );
                            }
                        }
                    }
                }
            }
        }
    }
}

#[test]
fn 矩形柱集中ばねの壁面内解放は局所軸を回しても同じで面外と軸力を残す() {
    use crate::behavior::{Ctx, LocalVec};
    let mut model = wall_side_column_factory_model();
    model.materials[0].young = 24000.;
    model.elements[3].force_regime = ForceRegime::ConcentratedSpring;
    let mut previous = None::<f64>;
    for ref_vector in [[1., 0., 0.], [0., 1., 0.], [1., 1., 0.]] {
        model.elements[3].local_axis.ref_vector = ref_vector;
        let data = &model.elements[3];
        let ctx = Ctx { model: &model };
        let kind = AnalysisKind::Incremental;
        let view = build_hinge_view(data, &model, StrengthBasis::Nominal, kind, 0., 4, 8).unwrap();
        assert_eq!(
            view.model,
            AnalysisHingeModel::RcColumnSpring,
            "{:?}",
            view.unavailability_reason
        );
        assert!(view.mn_surface.is_some() && view.mn_linear.is_none());
        let mut member = build_nonlinear_behavior(data, &model, StrengthBasis::Nominal, kind, None);
        let linear = build_behavior(data, &model).tangent_stiffness(&ctx);
        let nonlinear = member.tangent_stiffness(&ctx);
        for i in 0..12 {
            for j in 0..12 {
                approx::assert_relative_eq!(
                    linear.get(i, j),
                    nonlinear.get(i, j),
                    epsilon = 1e-4,
                    max_relative = 1e-8
                );
            }
        }
        let mut du = LocalVec {
            data: vec![0.; 12].into(),
        };
        du.data[6] = 50.;
        du.data[7] = 40.;
        du.data[8] = -0.15;
        member.update_state(&du, true, &ctx).unwrap();
        let f = member.internal_force(&ctx);
        assert!(f.data[6].abs() < 1e-5 && f.data[7].abs() > 1e4 && f.data[8] < -1e5);
        assert!(f.data[3].abs() > 1e8 && f.data[4].abs() < 1e-4 && f.data[10].abs() < 1e-4);
        assert!(member.rc_column_ends().unwrap().iter().all(|e| e.yielded));
        if ref_vector[0] * ref_vector[1] == 0. {
            if let Some(q) = previous {
                assert!((f.data[7] - q).abs() < 1e-5);
            }
            previous = Some(f.data[7]);
        }
    }
}

#[test]
fn 矩形柱の二軸降伏と一定軸力の平坦部を確定し試行の履歴は戻せる() {
    use crate::behavior::{Ctx, LocalVec};
    let mut model = wall_side_column_factory_model();
    model.materials[0].young = 24000.;
    let mut data = model.elements[3].clone();
    data.force_regime = ForceRegime::ConcentratedSpring;
    model.elements.retain(|e| e.kind != ElementKind::Wall);
    let ctx = Ctx { model: &model };
    let mut member = build_nonlinear_behavior(
        &data,
        &model,
        StrengthBasis::Nominal,
        AnalysisKind::Incremental,
        None,
    );
    let mut du = LocalVec {
        data: vec![0.; 12].into(),
    };
    du.data[6] = 40.;
    du.data[7] = 40.;
    du.data[8] = -0.15;
    member.update_state(&du, false, &ctx).unwrap();
    assert!(member.rc_column_ends().unwrap()[0].yielded);
    member.revert_state();
    assert!(!member.rc_column_ends().unwrap()[0].yielded);
    member.update_state(&du, true, &ctx).unwrap();
    let f = member.internal_force(&ctx);
    assert!(f.data[3].abs() > 1e8 && f.data[4].abs() > 1e8);
    let checkpoint = member.serialize_checkpoint();
    du.data[8] = 0.;
    member.update_state(&du, true, &ctx).unwrap();
    let g = member.internal_force(&ctx);
    for i in [3, 4, 8] {
        approx::assert_relative_eq!(f.data[i], g.data[i], max_relative = 1e-8);
    }
    member.deserialize_checkpoint(&checkpoint).unwrap();
    assert_eq!(member.internal_force(&ctx).data, f.data);
    du.data.fill(0.);
    du.data[8] = -0.05;
    member.update_state(&du, false, &ctx).unwrap();
    assert!(member.internal_force(&ctx).data[4].abs() > f.data[4].abs());
    du.data[8] = -5.;
    assert!(member.update_state(&du, false, &ctx).is_err());
}

#[test]
fn 逆対称曲げの柱は弾性角を重ねず軸力別の初降伏耐力と部材角を保つ() {
    use crate::behavior::{Ctx, LocalVec};
    let mut model = wall_side_column_factory_model();
    model.materials[0].young = 24000.;
    let mut data = model.elements[3].clone();
    data.force_regime = ForceRegime::ConcentratedSpring;
    model.elements.retain(|e| e.kind != ElementKind::Wall);
    let ctx = Ctx { model: &model };
    // 独立積分による軸力0、432 kNの初降伏点。圧縮域384帯、曲率240分割。
    for (shortening_mm, moment_knm, rotation_mrad) in
        [(0., 315.747, 2.18064), (0.15, 405.640, 2.14845)]
    {
        for drift_mm in [-30., 30.] {
            let mut member = build_nonlinear_behavior(
                &data,
                &model,
                StrengthBasis::Nominal,
                AnalysisKind::Incremental,
                None,
            );
            let mut du = LocalVec {
                data: vec![0.; 12].into(),
            };
            du.data[6] = drift_mm;
            du.data[8] = -shortening_mm;
            member.update_state(&du, true, &ctx).unwrap();
            let f = member.internal_force(&ctx);
            for (i, end) in member.rc_column_ends().unwrap().iter().enumerate() {
                assert!(end.yielded);
                approx::assert_relative_eq!(
                    end.yield_rotation_rad * 1000.,
                    rotation_mrad,
                    max_relative = 0.004
                );
                approx::assert_relative_eq!(
                    f.data[4 + i * 6].abs() / 1e6,
                    moment_knm,
                    max_relative = 0.004
                );
            }
        }
    }
}

#[test]
fn 柱のひび割れ後の二軸曲げと軸力の接線を変位摂動と照合する() {
    use crate::behavior::{Ctx, LocalVec};
    let mut model = wall_side_column_factory_model();
    model.materials[0].young = 24000.;
    let mut data = model.elements[3].clone();
    data.force_regime = ForceRegime::ConcentratedSpring;
    model.elements.retain(|e| e.kind != ElementKind::Wall);
    let ctx = Ctx { model: &model };
    let mut member = build_nonlinear_behavior(
        &data,
        &model,
        StrengthBasis::Nominal,
        AnalysisKind::Incremental,
        None,
    );
    let mut du = LocalVec {
        data: vec![0.; 12].into(),
    };
    du.data[6] = 3.2;
    du.data[7] = 2.4;
    du.data[8] = -0.15;
    member.update_state(&du, false, &ctx).unwrap();
    let end = member.rc_column_ends().unwrap()[0];
    assert!(end.cracked && !end.yielded, "{end:?}");
    let k = member.tangent_stiffness(&ctx);
    for col in 6..=8 {
        let mut forces = vec![];
        for h in [-1e-5, 1e-5] {
            member.revert_state();
            let mut t = LocalVec {
                data: du.data.clone(),
            };
            t.data[col] += h;
            member.update_state(&t, false, &ctx).unwrap();
            forces.push(member.internal_force(&ctx));
        }
        for row in [3, 4, 6, 7, 8] {
            let diff = (forces[1].data[row] - forces[0].data[row]) / 2e-5;
            approx::assert_relative_eq!(diff, k.get(row, col), epsilon = 0.02, max_relative = 1e-4);
        }
    }
}

#[test]
fn 柱の圧縮限界先行は降伏に読み替えず直前の状態を保つ() {
    use crate::behavior::{Ctx, ElementUpdateError, LocalVec};
    let mut model = wall_side_column_factory_model();
    model.materials[0].young = 24000.;
    model.materials[1].name = "SD490".into();
    model.materials[1].fy = Some(490.);
    model.elements[3].force_regime = ForceRegime::ConcentratedSpring;
    let ctx = Ctx { model: &model };
    let mut member = build_nonlinear_behavior(
        &model.elements[3],
        &model,
        StrengthBasis::Nominal,
        AnalysisKind::Incremental,
        None,
    );
    let mut du = LocalVec {
        data: vec![0.; 12].into(),
    };
    du.data[8] = -1.2;
    member.update_state(&du, true, &ctx).unwrap();
    let initial = member.internal_force(&ctx);
    du.data[8] = 0.;
    du.data[7] = 100.;
    let error = member.update_state(&du, true, &ctx).unwrap_err();
    assert!(
        matches!(error, ElementUpdateError::ConcreteCompressionLimit(_)),
        "{error}"
    );
    assert_eq!(initial.data, member.internal_force(&ctx).data);
    assert!(member
        .rc_column_ends()
        .unwrap()
        .iter()
        .all(|end| !end.yielded));
}
