use super::*;
use crate::transform::LocalFrame;
use sepika_core::ids::{ElemId, NodeId};
use sepika_core::model::{
    ElementData, ElementKind, EndCondition, LocalAxis, Material, MaterialCategory, Model, Node,
    RigidZone, Section, SectionMassProperties,
};

fn make_test_beam() -> BeamElement {
    BeamElement {
        id: ElemId(0),
        e: 205000.0,
        g: 78846.15,
        a: 80000.0,
        iy: 1.0666667e9,
        iz: 1.0666667e9,
        j: 0.0,
        as_y: 66666.67,
        as_z: 66666.67,
        length: 3000.0,
        mass_properties: SectionMassProperties::default(),
        mass_properties_error: None,
        nodes: [NodeId(0), NodeId(1)],
        axis: LocalFrame {
            rot: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        },
        rigid: RigidZone::default(),
        end_cond: [EndCondition::Fixed, EndCondition::Fixed],
        rotations: [[None; 3]; 2],
        column_base: None,
        post_restraints: None,
        torsion_release: [false, false],
        full_span_girder_loads: false,
        eval_sections: vec![0.0, 0.5, 1.0],
        section: None,
        material: None,
        committed_disp: [0.0; 12],
        trial_disp: [0.0; 12],
        committed_member_loads: Vec::new(),
        trial_member_loads: Vec::new(),
        local_stiffness_cache: std::sync::OnceLock::new(),
    }
}

#[test]
fn 間柱の鉛直滑りと両端ピンで軸荷重と直交荷重を別々の端に伝える() {
    use sepika_core::model::{MemberLoad, MemberLoadKind};
    let mut beam = make_test_beam();
    beam.j = 123456789.;
    beam.post_restraints = Some([
        [true, true, true, false, false, false],
        [false, true, true, false, false, false],
    ]);
    beam.validate_stiffness().unwrap();
    let loads = [
        MemberLoad::manual(
            beam.id,
            [-1., 0., 0.],
            MemberLoadKind::Distributed {
                a: 0.,
                b: 3000.,
                w1: 2.,
                w2: 2.,
            },
        ),
        MemberLoad::manual(
            beam.id,
            [0., -1., 0.],
            MemberLoadKind::Point { a: 750., p: 4000. },
        ),
    ];
    let mut u = [0.; 12];
    u[6] = 3.;
    let result = beam.linear_load_response(&u, &loads).unwrap();
    let f = result.physical_frame_end_force_global;
    for (actual, expected) in f
        .into_iter()
        .zip([6000., 3000., 0., 0., 0., 0., 0., 1000., 0., 0., 0., 0.])
    {
        assert!((actual - expected).abs() < 1e-5, "{f:?}");
    }
    let k = beam.local_stiffness();
    for i in 0..12 {
        for j in 0..12 {
            assert!(k.get(i, j).abs() < 1e-5);
        }
    }
}

#[test]
fn 間柱の片側の一方向だけを解放し他方の曲げ拘束を保つ() {
    use sepika_core::model::{MemberLoad, MemberLoadKind};
    let mut beam = make_test_beam();
    let mut mask = [[true; 6]; 2];
    mask[1][1] = false;
    mask[1][5] = false;
    beam.post_restraints = Some(mask);
    let loads = [[0., -1., 0.], [0., 0., -1.]]
        .map(|dir| MemberLoad::manual(beam.id, dir, MemberLoadKind::Point { a: 1500., p: 2000. }));
    let f = beam
        .linear_load_response(&[0.; 12], &loads)
        .unwrap()
        .physical_frame_end_force_global;
    for (i, expected) in [
        (1, 2000.),
        (2, 1000.),
        (4, 750000.),
        (5, 3000000.),
        (7, 0.),
        (8, 1000.),
        (10, 750000.),
        (11, 0.),
    ] {
        assert!((f[i].abs() - expected).abs() < 1e-5, "{f:?}");
    }
}

#[test]
fn mass_shear_factors_keep_the_bending_axes_and_skip_missing_shear_area() {
    let mut beam = BeamElement {
        e: 200_000.0,
        g: 80_000.0,
        iz: 100_000_000.0,
        iy: 20_000_000.0,
        as_y: 10_000.0,
        as_z: 5000.0,
        ..make_test_beam()
    };
    assert_eq!(beam.mass_shear_factors(1000.0), [0.3, 0.12]);
    beam.as_y = 0.0;
    assert_eq!(beam.mass_shear_factors(1000.0), [0.0, 0.12]);
    assert!(beam.bending_shear_factors(1000.0)[0].is_infinite());
}

#[test]
fn update_state_rejects_mismatched_du_length() {
    use crate::behavior::{Ctx, ElementBehavior, LocalVec};
    use sepika_core::model::Model;

    let model = Model::default();
    let ctx = Ctx { model: &model };
    let mut elem = make_test_beam();
    let du = LocalVec {
        data: smallvec::SmallVec::from_elem(0.0, 6),
    };
    assert!(elem
        .update_state(&du, false, &ctx)
        .unwrap_err()
        .to_string()
        .contains("変位増分の長さが自由度数と一致しません"));
}

#[test]
#[should_panic(expected = "質量特性を解決できません: 断面形状が不正です")]
fn consistent_mass_does_not_replace_resolver_errors_with_zero_mass() {
    use crate::behavior::{ElementBehavior, MassOption};

    let mut beam = make_test_beam();
    beam.mass_properties_error = Some("断面形状が不正です".into());
    beam.mass_matrix(MassOption::Consistent);
}

#[test]
fn 分割壁の部材別倍率は指定面の曲げとせん断だけに作用する() {
    let (mut model, data) = rc_beam_for_slab_factor(None);
    model.set_slit_factors(data.id, [Some([2., 1.5]), Some([3., 1.1])]);
    let mut beam = BeamElement::try_new(&data, &model).unwrap();
    let before = beam.clone();
    beam.apply_wall_strips(&model, &data, [true, false], None)
        .unwrap();
    assert_eq!([beam.iz, beam.as_y], [before.iz * 2., before.as_y * 1.5]);
    assert_eq!(
        [beam.iy, beam.as_z, beam.a, beam.j],
        [before.iy, before.as_z, before.a, before.j]
    );
}

fn rc_beam_for_slab_factor(plate: Option<sepika_core::model::SlabPlate>) -> (Model, ElementData) {
    use sepika_core::dof::Dof6Mask;
    use sepika_core::ids::{FloorRegionId, MaterialId, SectionId, SlabId};
    use sepika_core::model::{EndCondition, FloorRegion, ForceRegime, LocalAxis, Slab};
    use sepika_core::section_shape::{RcBeamRebar, SectionShape};
    let make_node = |id: u32, coord: [f64; 3]| Node {
        id: NodeId(id),
        coord,
        restraint: Dof6Mask::FREE,
        mass: None,
        story: None,
        support_spring: None,
    };
    let shape = SectionShape::RcBeamRect {
        b: 300.0,
        d: 600.0,
        rebar: RcBeamRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
            top: vec![4],
            bottom: vec![4],
            cover: 40.0,
            stirrup: sepika_core::section_shape::BeamStirrup {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs: 2,
            },
        },
    };
    let mut beam_sec = shape.to_section(SectionId(0), "RC-300x600".into());
    beam_sec.material = Some(MaterialId(0));
    let mut slab_sec =
        SectionShape::RcSlab { thickness: 150.0 }.to_section(SectionId(1), "S15".into());
    slab_sec.frame_use = Some(sepika_core::model::FrameSectionUse::Slab);
    slab_sec.material = Some(MaterialId(0));
    let boundary = vec![NodeId(0), NodeId(1), NodeId(2), NodeId(3)];
    let slabs = match plate {
        Some(plate) => vec![Slab {
            id: SlabId(0),
            plate,
            reference_story: None,
            vertical_eccentricity_mm: None,
        }],
        None => vec![],
    };
    let model_floor_regions = if slabs.is_empty() {
        vec![FloorRegion::new(FloorRegionId(0), boundary)]
    } else {
        vec![FloorRegion {
            slab_ids: vec![SlabId(0)],
            ..FloorRegion::new(FloorRegionId(0), boundary)
        }]
    };
    let model = Model {
        nodes: vec![
            make_node(0, [0.0, 0.0, 3000.0]),
            make_node(1, [6000.0, 0.0, 3000.0]),
            make_node(2, [6000.0, 2500.0, 3000.0]),
            make_node(3, [0.0, 2500.0, 3000.0]),
        ],
        sections: vec![beam_sec, slab_sec],
        materials: vec![Material {
            approved_rebar: Default::default(),
            strength_factor: None,
            concrete_class: Default::default(),
            id: MaterialId(0),
            name: "FC24".into(),
            category: MaterialCategory::Concrete,
            young: 23000.0,
            poisson: 0.2,
            density: 2.4e-9,
            shear: None,
            fc: Some(24.0),
            fy: None,
        }],
        floor_regions: model_floor_regions,
        slabs,
        slab_thickness: 150.0,
        ..Default::default()
    };
    let elem = ElementData {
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
    (model, elem)
}

fn rc_slab_fixture() -> (Model, ElementData) {
    use sepika_core::ids::{FloorPlateAssignmentRegionId, SectionId, SlabId, StoryId};
    use sepika_core::model::{
        FloorPlateAssignmentRegion, FrameSectionUse, PlateAssignment, SlabPlate, Story,
        SupportBoundary, SupportMemberId,
    };
    let (mut model, mut beam) = rc_beam_for_slab_factor(Some(SlabPlate {
        section: Some(SectionId(1)),
        ..Default::default()
    }));
    beam.local_axis.ref_vector = [0.0, 0.0, 1.0];
    model.sections[0].frame_use = Some(FrameSectionUse::Girder);
    model.nodes[0].coord = [0.0, 0.0, -300.0];
    model.nodes[1].coord = [10000.0, 0.0, -300.0];
    model.nodes[2].coord = [10000.0, 1300.0, -300.0];
    model.nodes[3].coord = [0.0, 1300.0, -300.0];
    for coord in [[10000.0, -2300.0, -300.0], [0.0, -2300.0, -300.0]] {
        let mut node = model.nodes[0].clone();
        node.id = NodeId(model.nodes.len() as u32);
        node.coord = coord;
        model.nodes.push(node);
    }
    model.elements.push(beam.clone());
    for nodes in [[1, 2], [2, 3], [3, 0], [0, 5], [5, 4], [4, 1]] {
        let mut edge = beam.clone();
        edge.id = ElemId(model.elements.len() as u32);
        edge.nodes = nodes.map(NodeId).into_iter().collect();
        model.elements.push(edge);
    }
    model
        .stories
        .push(Story::new(StoryId(0), "1F".into(), Some(0.0), Some(-300.0)));
    model.slabs[0].reference_story = Some(StoryId(0));
    model.slabs[0].vertical_eccentricity_mm = Some(0.0);
    let mut slab = model.slabs[0].clone();
    slab.id = SlabId(1);
    slab.plate.section = Some(SectionId(2));
    model.slabs.push(slab);
    let mut sec = model.sections[1].clone();
    sec.id = SectionId(2);
    sec.thickness = Some(200.0);
    model.sections.push(sec);
    model.floor_assignment_regions.regions = [
        [
            (0, [0.0, 1.0]),
            (1, [0.0, 1.0]),
            (2, [0.0, 1.0]),
            (3, [0.0, 1.0]),
        ],
        [
            (0, [1.0, 0.0]),
            (4, [0.0, 1.0]),
            (5, [0.0, 1.0]),
            (6, [0.0, 1.0]),
        ],
    ]
    .into_iter()
    .enumerate()
    .map(|(i, edges)| FloorPlateAssignmentRegion {
        id: FloorPlateAssignmentRegionId(i as u32),
        boundary: edges
            .into_iter()
            .map(|(id, span)| SupportBoundary {
                support: SupportMemberId::Primary(ElemId(id)),
                span,
            })
            .collect(),
        assignment: PlateAssignment::Plate(SlabId(i as u32)),
    })
    .collect();
    (model, beam)
}

fn split_rc_slab_side(model: &mut Model, side: usize, cuts: &[f64], thicknesses: &[f64]) {
    use sepika_core::ids::{FloorPlateAssignmentRegionId, SectionId, SlabId};
    use sepika_core::model::{
        FloorPlateAssignmentRegion, PlateAssignment, SupportBoundary, SupportMemberId,
    };
    assert_eq!(cuts.len(), thicknesses.len() + 1);
    let original = model.floor_assignment_regions.regions[side].clone();
    let slab = model.slabs[side].clone();
    let far = if side == 0 { 2 } else { 5 };
    let far_y = if side == 0 { 1300.0 } else { -2300.0 };
    let mut caps = Vec::new();
    for &u in cuts {
        let mut ends = Vec::new();
        for y in [0.0, far_y] {
            let mut n = model.nodes[0].clone();
            n.id = NodeId(model.nodes.len() as u32);
            n.coord = [u * 10000.0, y, -300.0];
            ends.push(n.id);
            model.nodes.push(n);
        }
        let mut e = model.elements[0].clone();
        e.id = ElemId(model.elements.len() as u32);
        e.nodes = ends.into_iter().collect();
        caps.push(e.id);
        model.elements.push(e);
    }
    model.floor_assignment_regions.regions.remove(side);
    let mut regions = Vec::new();
    for (j, (&t, pair)) in thicknesses.iter().zip(cuts.windows(2)).enumerate() {
        let mut sec = model.sections[1].clone();
        sec.id = SectionId(model.sections.len() as u32);
        sec.thickness = Some(t);
        let section = sec.id;
        model.sections.push(sec);
        let mut sl = slab.clone();
        sl.id = if j == 0 {
            slab.id
        } else {
            SlabId(model.slabs.len() as u32)
        };
        sl.plate.section = Some(section);
        let id = sl.id;
        if j == 0 {
            model.slabs[side] = sl;
        } else {
            model.slabs.push(sl);
        }
        let edge = |id, span| SupportBoundary {
            support: SupportMemberId::Primary(ElemId(id)),
            span,
        };
        let boundary = if side == 0 {
            vec![
                edge(0, [pair[0], pair[1]]),
                edge(caps[j + 1].0, [0.0, 1.0]),
                edge(far, [1.0 - pair[1], 1.0 - pair[0]]),
                edge(caps[j].0, [1.0, 0.0]),
            ]
        } else {
            vec![
                edge(0, [pair[1], pair[0]]),
                edge(caps[j].0, [0.0, 1.0]),
                edge(far, [pair[0], pair[1]]),
                edge(caps[j + 1].0, [1.0, 0.0]),
            ]
        };
        regions.push(FloorPlateAssignmentRegion {
            id: if j == 0 {
                original.id
            } else {
                FloorPlateAssignmentRegionId(100 + side as u32 * 10 + j as u32)
            },
            boundary,
            assignment: PlateAssignment::Plate(id),
        });
    }
    model
        .floor_assignment_regions
        .regions
        .splice(side..side, regions);
}

#[test]
fn rc大梁の床板候補は連続した両側と片側を区別し部分取付きと段差を除外する() {
    use sepika_core::model::{PlateAssignment, SlabAttachment};
    let (mut m, data) = rc_slab_fixture();
    let candidate = |model: &Model| stiffness_factors::slab_attachment_candidate(model, data.id);
    assert_eq!(candidate(&m), Ok(Some(SlabAttachment::BothSides)));
    m.floor_assignment_regions.regions[1].assignment = PlateAssignment::NoPlate;
    m.slabs.pop();
    m.floor_regions.clear();
    assert_eq!(candidate(&m), Ok(Some(SlabAttachment::OneSide)));
    let mut stepped = m.clone();
    for n in &mut stepped.nodes {
        n.coord[2] += 100.;
    }
    assert!(candidate(&stepped).is_err());
    split_rc_slab_side(&mut m, 0, &[0., 0.5, 1.], &[150., 150.]);
    assert_eq!(candidate(&m), Ok(Some(SlabAttachment::OneSide)));
    m.floor_assignment_regions.regions[1].assignment = PlateAssignment::NoPlate;
    m.slabs.pop();
    assert!(candidate(&m).is_err());
    assert!(m.girder_slabs.is_empty());
}

#[test]
fn rc大梁の取付き倍率は既定値を置換し断面と自重は変えない() {
    use sepika_core::model::SlabAttachment;
    let (mut m, e) = rc_slab_fixture();
    let bare = BeamElement::try_new(&e, &m).unwrap();
    let mut setting = m.girder_slab(e.id);
    setting.sides = Some(SlabAttachment::BothSides);
    assert_eq!(setting.factor(), 2.);
    setting.bending_factor = Some(1.25);
    m.girder_slabs.push(setting);
    let b = BeamElement::try_new(&e, &m).unwrap();
    assert!((b.iz - 6_750_000_000.).abs() < 1e-5);
    assert_eq!(
        [b.iy, b.a, b.j, b.as_y, b.as_z],
        [bare.iy, bare.a, bare.j, bare.as_y, bare.as_z]
    );
    assert_eq!(b.mass_properties, bare.mass_properties);
    for invalid in [0., -1., f64::NAN] {
        m.girder_slabs[0].bending_factor = Some(invalid);
        assert!(m
            .validate_reference_ids()
            .unwrap_err()
            .to_string()
            .contains("スラブ倍率"));
    }
}

#[test]
fn rc_slab_subdivision_does_not_automatically_increase_stiffness() {
    let (mut m, data) = rc_slab_fixture();
    split_rc_slab_side(&mut m, 1, &[0.0, 0.7, 1.0], &[140.0, 340.0]);
    split_rc_slab_side(&mut m, 0, &[0.0, 0.25, 1.0], &[75.0, 175.0]);
    assert!((BeamElement::try_new(&data, &m).unwrap().iz - 5400000000.0).abs() < 1e-5);
    for cuts in [vec![0.0, 0.2, 1.0], vec![0.0, 0.17, 0.51, 0.93, 1.0]] {
        let (mut m, data) = rc_slab_fixture();
        split_rc_slab_side(&mut m, 0, &cuts, &vec![150.0; cuts.len() - 1]);
        assert!((BeamElement::try_new(&data, &m).unwrap().iz - 5400000000.0).abs() < 1e-5);
    }
}

#[test]
fn specified_rc_slab_and_eccentric_connection_keep_independent_stiffness_and_mass_couplings() {
    use crate::behavior::{Ctx, MassOption};

    let (mut baseline, data) = rc_slab_fixture();
    split_rc_slab_side(&mut baseline, 1, &[0.0, 0.7, 1.0], &[140.0, 340.0]);
    split_rc_slab_side(&mut baseline, 0, &[0.0, 0.25, 1.0], &[75.0, 175.0]);
    baseline
        .girder_slabs
        .push(sepika_core::model::GirderSlabSetting {
            bending_factor: None,
            elem: data.id,
            sides: Some(sepika_core::model::SlabAttachment::BothSides),
            perimeter: Default::default(),
        });
    let raw = BeamElement::try_new(&data, &baseline).unwrap();
    assert!((raw.iz - 10800000000.0).abs() < 1e-5);
    let reference = crate::factory::build_behavior(&data, &baseline);
    let reference_k = reference.tangent_stiffness(&Ctx { model: &baseline });
    let reference_m = reference.mass_matrix(MassOption::Consistent);
    let axial_stiffness_n_per_mm = 23000.0 * 300.0 * 600.0 / 10000.0;
    let end_axial_mass = (24.0e-6 / 9806.65) * 300.0 * 600.0 * 10000.0 / 3.0;
    for e_mm in [-300.0, 300.0] {
        let mut model = baseline.clone();
        for node in &mut model.nodes {
            node.coord[2] -= e_mm;
        }
        for element in &mut model.elements {
            element.end_offsets_mm = [[0.0, 0.0, e_mm]; 2];
        }
        let kind = ElementKind::Beam;
        let mut shifted = model.elements[0].clone();
        shifted.kind = kind;
        model.validate_local_frames().unwrap();
        let beam = BeamElement::try_new(&shifted, &model).unwrap();
        assert!((beam.iz - 10800000000.0).abs() < 1e-5);
        let behavior = crate::factory::build_behavior(&shifted, &model);
        let k = behavior.tangent_stiffness(&Ctx { model: &model });
        let m = behavior.mass_matrix(MassOption::Consistent);
        assert!((k.data[4] - e_mm * axial_stiffness_n_per_mm).abs() < 1e-6);
        assert!((k.data[4 * 12] - e_mm * axial_stiffness_n_per_mm).abs() < 1e-6);
        assert!(
            (k.data[4 * 12 + 4]
                - reference_k.data[4 * 12 + 4]
                - e_mm.powi(2) * axial_stiffness_n_per_mm)
                .abs()
                < 1e-4
        );
        assert!((m.data[4] - e_mm * end_axial_mass).abs() < 1e-9);
        assert!(
            (m.data[4 * 12 + 4] - reference_m.data[4 * 12 + 4] - e_mm.powi(2) * end_axial_mass)
                .abs()
                < 1e-8
        );
    }
}

#[test]
fn rc_slab_geometry_is_checked_separately_from_frame_stiffness() {
    let (mut model, data) = rc_slab_fixture();
    model
        .girder_slabs
        .push(sepika_core::model::GirderSlabSetting {
            bending_factor: None,
            elem: data.id,
            sides: Some(sepika_core::model::SlabAttachment::OneSide),
            perimeter: Default::default(),
        });
    split_rc_slab_side(&mut model, 0, &[0., 0.25, 1.], &[75., 175.]);
    let (beam, basis) = BeamElement::try_new_with_basis(&data, &model).unwrap();
    assert_eq!(basis.section[0], 5_400_000_000.);
    assert_eq!(basis.slab_iz_mm4, 8_100_000_000.);
    assert_eq!(beam.iz, 8_100_000_000.);
    model.girder_slabs[0].bending_factor = Some(1.25);
    let (direct, basis) = BeamElement::try_new_with_basis(&data, &model).unwrap();
    assert_eq!(basis.slab_iz_mm4, 6_750_000_000.);
    assert_eq!(direct.iz, 6_750_000_000.);
    model.girder_slabs[0].bending_factor = None;
    assert!(rc_girder_gross_inertia(&model, &data, 300., 600.).is_err());
    let section = model.slabs[0].plate.section.unwrap();
    model.sections[section.index()].thickness = Some(601.);
    assert!(stiffness_factors::rc_beam_slab_strips(&model, &data, 300., 600.).is_err());
    assert_eq!(stiffness_breakdown(&model, &data).unwrap().slab, 1.5);
}

#[test]
fn rc_slab_unequal_thickness_public_geometry_and_unchanged_properties() {
    use sepika_core::model::PlateAssignment;
    let (mut model, beam_data) = rc_slab_fixture();
    model
        .girder_slabs
        .push(sepika_core::model::GirderSlabSetting {
            bending_factor: None,
            elem: beam_data.id,
            sides: Some(sepika_core::model::SlabAttachment::BothSides),
            perimeter: Default::default(),
        });
    let before = model.clone();
    let left = model
        .resolved_slab_placement(sepika_core::ids::SlabId(0))
        .unwrap();
    let right = model
        .resolved_slab_placement(sepika_core::ids::SlabId(1))
        .unwrap();
    assert_eq!(
        (
            left.top_z_mm,
            left.bottom_z_mm,
            right.top_z_mm,
            right.bottom_z_mm
        ),
        (0.0, -150.0, 0.0, -200.0)
    );
    let beam = BeamElement::try_new(&beam_data, &model).unwrap();
    assert!((beam.iz - 10800000000.0).abs() < 1e-5);
    assert!((stiffness_breakdown(&model, &beam_data).unwrap().slab - 2.0).abs() < 1e-12);
    model
        .floor_assignment_regions
        .regions
        .iter_mut()
        .for_each(|r| r.assignment = PlateAssignment::NoPlate);
    model.slabs.clear();
    model.floor_regions[0].slab_ids.clear();
    model.girder_slabs.clear();
    let bare = BeamElement::try_new(&beam_data, &model).unwrap();
    assert_eq!(bare.iz, 5400000000.0);
    assert_eq!(
        (beam.a, beam.iy, beam.j, beam.as_y, beam.as_z, beam.length),
        (bare.a, bare.iy, bare.j, bare.as_y, bare.as_z, bare.length)
    );
    assert_eq!(beam.mass_properties, bare.mass_properties);
    assert_eq!(
        (beam.id, beam.nodes, beam.end_cond),
        (bare.id, bare.nodes, bare.end_cond)
    );
    let mut supplied = before;
    supplied.sections[0].iy = 2.0 * 5400000000.0;
    assert!(
        (BeamElement::try_new(&beam_data, &supplied).unwrap().iz - 2.0 * 10800000000.0).abs()
            < 2e-5
    );
}

#[test]
fn rc_slab_equal_single_absent_and_exchange_match_independent_inertia() {
    use sepika_core::model::PlateAssignment;
    let (model, data) = rc_slab_fixture();
    let mut swapped = model.clone();
    for node in &mut swapped.nodes {
        node.coord[1] = -node.coord[1];
    }
    assert!(
        (rc_girder_gross_inertia(&swapped, &data, 300., 600.).unwrap() - 10307037269.681742).abs()
            < 1e-5
    );
    let mut equal = model.clone();
    equal.sections[2].thickness = Some(150.0);
    assert!(
        (rc_girder_gross_inertia(&equal, &data, 300., 600.).unwrap() - 10293750000.0).abs() < 1e-5
    );
    for (absent, expected) in [(1, 7968567073.170732), (0, 9203052208.83534)] {
        let mut one = model.clone();
        one.floor_assignment_regions.regions[absent].assignment = PlateAssignment::NoPlate;
        one.slabs.retain(|s| s.id.0 != absent as u32);
        one.floor_regions.clear();
        assert!(
            (rc_girder_gross_inertia(&one, &data, 300., 600.).unwrap() - expected).abs() < 1e-5
        );
    }
}

fn steel_h_girder_with_slab() -> (Model, ElementData) {
    use sepika_core::dof::Dof6Mask;
    use sepika_core::ids::{FloorRegionId, MaterialId, SectionId, SlabId};
    use sepika_core::model::{
        DistributionMethod, EndCondition, FloorRegion, ForceRegime, FrameSectionUse, LocalAxis,
        Model, SlabPlate,
    };
    use sepika_core::section_shape::SectionShape;

    let make_node = |id: u32, coord: [f64; 3]| Node {
        id: NodeId(id),
        coord,
        restraint: Dof6Mask::FREE,
        mass: None,
        story: None,
        support_spring: None,
    };
    let shape = SectionShape::SteelH {
        root_r: Some(0.0),
        height: 400.0,
        width: 200.0,
        web_thick: 8.0,
        flange_thick: 13.0,
    };
    let mut model = Model {
        nodes: vec![
            make_node(0, [0.0, 0.0, 3000.0]),
            make_node(1, [6000.0, 0.0, 3000.0]),
            make_node(2, [6000.0, 2500.0, 3000.0]),
            make_node(3, [0.0, 2500.0, 3000.0]),
        ],
        sections: vec![
            Section {
                material: Some(MaterialId(0)),
                frame_use: Some(FrameSectionUse::Girder),
                ..shape.to_section(SectionId(0), "H-400x200".into())
            },
            Section {
                material: Some(MaterialId(1)),
                ..SectionShape::RcSlab { thickness: 150.0 }.to_section(SectionId(1), "S15".into())
            },
        ],
        materials: vec![
            Material {
                approved_rebar: Default::default(),
                strength_factor: None,
                concrete_class: Default::default(),
                id: MaterialId(0),
                name: "SN400B".into(),
                category: MaterialCategory::Steel,
                young: 205000.0,
                poisson: 0.3,
                density: 7.85e-9,
                shear: None,
                fc: None,
                fy: Some(235.0),
            },
            Material {
                approved_rebar: Default::default(),
                strength_factor: None,
                concrete_class: Default::default(),
                id: MaterialId(1),
                name: "Fc21".into(),
                category: MaterialCategory::Concrete,
                young: 21_000.0,
                poisson: 0.2,
                density: 2.4e-9,
                shear: None,
                fc: Some(21.0),
                fy: None,
            },
        ],
        floor_regions: vec![FloorRegion {
            slab_ids: vec![SlabId(0)],
            ..FloorRegion::new(
                FloorRegionId(0),
                vec![NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
            )
        }],
        slab_thickness: 150.0,
        ..Default::default()
    };
    let elem = ElementData {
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

    model.elements.push(elem.clone());
    model.add_enclosed_slab_from_nodes(
        &[NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
        SlabPlate {
            datum: Default::default(),
            fixed_reinforcement: None,
            top_reinforcement: None,
            section: Some(SectionId(1)),
            loads: vec![],
            usage: None,
            method: DistributionMethod::TriTrapezoid,
            one_way: None,
        },
    );
    (model, elem)
}

#[test]
fn steel_girder_uses_its_section_stiffness_with_or_without_an_adjacent_concrete_slab() {
    let (mut model, elem) = steel_h_girder_with_slab();
    let with_slab = BeamElement::try_new(&elem, &model).unwrap();
    model.floor_regions.clear();
    model.floor_assignment_regions.regions.clear();
    model.slabs.clear();
    let without_slab = BeamElement::try_new(&elem, &model).unwrap();

    assert_eq!(with_slab.iz, 229_648_682.666_666_66);
    assert_eq!(with_slab.iz, without_slab.iz);
    assert_eq!(with_slab.iy, without_slab.iy);
}

#[test]
fn test_phi_zero_converges_to_bernoulli() {
    let mut beam = make_test_beam();
    beam.as_y = 1e30;
    beam.as_z = 1e30;
    let k_timo = beam.local_stiffness_raw();

    let e = beam.e;
    let iz = beam.iz;
    let iy = beam.iy;
    let a = beam.a;
    let l = beam.length;
    let g = beam.g;
    let jj = beam.j;

    let az = e * iz / (l * l * l);
    let ay = e * iy / (l * l * l);

    for i in 0..12 {
        for j in 0..12 {
            let norm_pair = if i <= j { (i, j) } else { (j, i) };
            let bernoulli = match norm_pair {
                (0, 0) | (6, 6) => e * a / l,
                (0, 6) => -e * a / l,
                (3, 3) | (9, 9) => g * jj / l,
                (3, 9) => -g * jj / l,
                (1, 1) | (7, 7) => 12.0 * az,
                (1, 7) => -12.0 * az,
                (1, 5) | (1, 11) => 6.0 * az * l,
                (5, 7) | (7, 11) => -6.0 * az * l,
                (5, 5) | (11, 11) => 4.0 * az * l * l,
                (5, 11) => 2.0 * az * l * l,
                (2, 2) | (8, 8) => 12.0 * ay,
                (2, 8) => -12.0 * ay,
                (2, 4) | (2, 10) => -6.0 * ay * l,
                (4, 8) | (8, 10) => 6.0 * ay * l,
                (4, 4) | (10, 10) => 4.0 * ay * l * l,
                (4, 10) => 2.0 * ay * l * l,
                _ => 0.0,
            };
            let timo = k_timo.get(i, j);
            assert!(
                (timo - bernoulli).abs() < 1e-6,
                "K[{i}][{j}]: timo={timo}, bernoulli={bernoulli}"
            );
        }
    }
}

#[test]
fn 解放端の独立ねじりは両端とも零で固定時の微小トルクは残す() {
    use sepika_core::model::{MemberLoad, MemberLoadKind};
    for release in [[true, false], [false, true], [true, true], [false, false]] {
        let mut beam = make_test_beam();
        beam.j = 123456789.;
        beam.torsion_release = release;
        let loads = [MemberLoad::manual(
            beam.id,
            [0., 1., 0.],
            MemberLoadKind::Point { a: 1200., p: 2300. },
        )];
        let mut u = [0.; 12];
        u[3] = if release.contains(&true) {
            0.00237
        } else {
            1e-21
        };
        u[9] = -u[3] * 0.37;
        let result = beam.linear_load_response(&u, &loads).unwrap();
        for k in [3, 9] {
            assert_eq!(
                result.flex_face_force_local[k] == 0.,
                release.contains(&true)
            );
            assert_eq!(
                result.physical_frame_end_force_global[k] == 0.,
                release.contains(&true)
            );
            assert_eq!(result.nodal_residual.data[k] == 0., release.contains(&true));
        }
        for (_, section) in beam.recover_forces(&u).at {
            assert_eq!(section[3] == 0., release.contains(&true));
        }
    }
}

#[test]
fn 全長換算は等分布の固定端力を保ち剛性と非線形用の荷重応答を変えない() {
    use sepika_core::model::{MemberLoad, MemberLoadKind};
    let mut beam = make_test_beam();
    beam.rigid.length_i = 600.;
    beam.rigid.local_z_mm = Some([300., 500.]);
    let loads = [MemberLoad::manual(
        beam.id,
        [0., 1., 0.],
        MemberLoadKind::Distributed {
            a: 0.,
            b: 3000.,
            w1: 4.,
            w2: 4.,
        },
    )];
    let fixed = |b: &BeamElement| {
        b.linear_load_response(&[0.; 12], &loads)
            .unwrap()
            .physical_frame_end_force_global
    };
    let original = fixed(&beam);
    let k = beam.local_stiffness_flex();
    beam.full_span_girder_loads = true;
    assert_eq!(k.data, beam.local_stiffness_flex().data);
    let f = fixed(&beam);
    assert!((original[5] - f[5]).abs() > 1e5);
    assert_eq!(
        original,
        beam.loaded_response(&[0.; 12], &loads, None)
            .unwrap()
            .physical_frame_end_force_global
    );
    for (i, expected) in [(1, -6000.), (7, -6000.), (5, -3e6), (11, 3e6)] {
        assert!((f[i] - expected).abs() < 1e-7, "{f:?}");
    }
    beam.end_cond[0] = EndCondition::Pinned;
    let released = beam.linear_load_response(&[0.; 12], &loads).unwrap();
    assert!(released.flex_face_force_local[5].abs() < 1e-7);
    let f = released.physical_frame_end_force_global;
    assert!((f[1] + f[7] + 12000.).abs() < 1e-7);
    assert!((f[5] + f[11] + 3000. * f[7] + 18e6).abs() < 1e-6);
}

#[test]
fn 方向別の可撓長で二方向の剛性と剛域内の集中荷重を評価する() {
    use sepika_core::model::{MemberLoad, MemberLoadKind};
    let mut beam = make_test_beam();
    beam.e = 200000.;
    beam.g = 80000.;
    beam.iz = 100000000.;
    beam.iy = 100000000.;
    beam.as_y = 10000.;
    beam.as_z = 10000.;
    beam.rigid.length_i = 500.;
    beam.rigid.length_j = 500.;
    beam.rigid.local_z_mm = Some([1500., 500.]);
    let k = beam.local_stiffness();
    assert!((k.get(1, 1) - 27906.97674418605).abs() < 1e-7);
    assert!((k.get(2, 2) - 184615.3846153846).abs() < 1e-7);
    assert!((k.get(0, 0) - 5333333.333333333).abs() < 1e-7);
    let load = MemberLoad::manual(
        beam.id,
        [0., 0., 1.],
        MemberLoadKind::Point { a: 1000., p: 100. },
    );
    let force = beam.loaded_response(&[0.; 12], &[load], None).unwrap();
    assert_eq!(
        force.physical_frame_end_force_global,
        [0., 0., -100., 0., 100000., 0., 0., 0., 0., 0., 0., 0.]
    );
    assert_eq!(force.flex_face_force_local, [0.; 12]);
    beam.rigid.local_z_mm = Some([2500., 500.]);
    assert!(beam.validate_stiffness().unwrap_err().contains("可撓部"));
}

#[test]
fn 方向別剛域の整合質量が並進と剛体回転の運動エネルギーを保存する() {
    use crate::behavior::{ElementBehavior, MassOption};
    let mut beam = make_test_beam();
    beam.rigid.length_i = 500.;
    beam.rigid.local_z_mm = Some([1500., 300.]);
    beam.mass_properties.mass_per_length = 0.001;
    let mass = beam.try_mass_matrix(MassOption::Consistent).unwrap();
    for (translation, rotation, sign) in [(1, 5, 1.), (2, 4, -1.)] {
        let mut u = [0.; 12];
        let quadratic = |u: [f64; 12]| {
            (0..12)
                .map(|i| u[i] * (0..12).map(|j| mass.get(i, j) * u[j]).sum::<f64>())
                .sum::<f64>()
        };
        u[translation] = 1.;
        u[translation + 6] = 1.;
        assert!((quadratic(u) - 3.).abs() < 1e-10);
        u[translation] = 0.;
        u[translation + 6] = 3000. * sign;
        u[rotation] = 1.;
        u[rotation + 6] = 1.;
        assert!((quadratic(u) - 9_000_000.).abs() < 1e-6);
    }
}

#[test]
fn test_rigid_zone_preserves_rigid_body_rotation() {
    let mut beam = make_test_beam();
    beam.j = 5.0e8;
    beam.rigid = RigidZone {
        length_i: 300.0,
        length_j: 300.0,
        ..Default::default()
    };
    let k = beam.local_stiffness();
    let gj_l = beam.g * beam.j / beam.length;
    assert!(
        (k.get(3, 3) - gj_l).abs() / gj_l < 1e-9,
        "ねじりは GJ/L: got {}, want {}",
        k.get(3, 3),
        gj_l
    );
    assert!((k.get(3, 9) + gj_l).abs() / gj_l < 1e-9);

    let theta = 1.0;
    let l = beam.length;
    let u = [
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        theta,
        0.0,
        theta * l,
        0.0,
        0.0,
        0.0,
        theta,
    ];
    let mut fmax = 0.0_f64;
    for i in 0..12 {
        let mut fi = 0.0;
        for j in 0..12 {
            fi += k.get(i, j) * u[j];
        }
        fmax = fmax.max(fi.abs());
    }
    let scale = k.get(1, 1).abs().max(1.0);
    assert!(
        fmax / scale < 1e-9,
        "rigid-body z-rotation must produce ~zero nodal force: fmax={fmax}, scale={scale}"
    );

    let u_y = [
        0.0,
        0.0,
        0.0,
        0.0,
        theta,
        0.0,
        0.0,
        0.0,
        -theta * l,
        0.0,
        theta,
        0.0,
    ];
    let mut fmax_y = 0.0_f64;
    for i in 0..12 {
        let mut fi = 0.0;
        for j in 0..12 {
            fi += k.get(i, j) * u_y[j];
        }
        fmax_y = fmax_y.max(fi.abs());
    }
    assert!(
        fmax_y / scale < 1e-9,
        "rigid-body y-rotation must produce ~zero nodal force: fmax_y={fmax_y}, scale={scale}"
    );
}

#[test]
fn test_fixed_ends_exact_equals_raw() {
    let beam = make_test_beam();
    let k = beam.local_stiffness();
    assert_eq!(k.data, beam.local_stiffness().data);
    let raw = beam.local_stiffness_raw();
    for i in 0..12 {
        for j in 0..12 {
            assert!(
                (k.get(i, j) - raw.get(i, j)).abs() < 1e-9,
                "K[{i},{j}] {} != raw {}",
                k.get(i, j),
                raw.get(i, j)
            );
        }
    }
}

#[test]
fn test_pinned_end_rotation_stiffness_exactly_zero() {
    let mut beam = make_test_beam();
    beam.end_cond = [EndCondition::Pinned, EndCondition::Fixed];
    let k = beam.local_stiffness();
    for r in [3usize, 4, 5] {
        for c in 0..12 {
            assert_eq!(
                k.get(r, c),
                0.0,
                "released rot DOF {r} row must be exactly 0 at col {c}"
            );
            assert_eq!(
                k.get(c, r),
                0.0,
                "released rot DOF {r} col must be exactly 0 at row {c}"
            );
        }
    }
}

#[test]
fn test_apply_auto_rigid_zones_and_manual_protection() {
    use sepika_core::ids::{ElemId, MaterialId, NodeId, SectionId};
    use sepika_core::model::{ElementKind, ZoneSource};

    let mk_sec = |id: u32, depth: f64| Section {
        frame_use: None,
        id: SectionId(id),
        name: String::new(),
        area: 0.0,
        iy: 0.0,
        iz: 0.0,
        j: 0.0,
        depth,
        width: 0.0,
        as_y: 0.0,
        as_z: 0.0,
        floor: None,
        panel_thickness: None,
        thickness: None,
        shape: None,
        material: Some(MaterialId(0)),
        rebar_material: None,
        shear_rebar_material: None,
        property_basis: Default::default(),
    };
    let mk_node = |id: u32, c: [f64; 3]| Node {
        id: NodeId(id),
        coord: c,
        restraint: Default::default(),
        mass: None,
        story: None,
        support_spring: None,
    };
    let mk_beam = |id: u32, a: u32, b: u32, sec: u32| ElementData {
        id: ElemId(id),
        kind: ElementKind::Beam,
        nodes: smallvec::smallvec![NodeId(a), NodeId(b)],
        section: Some(SectionId(sec)),
        local_axis: LocalAxis {
            ref_vector: [0.0, 0.0, 1.0],
        },
        end_cond: [EndCondition::Fixed, EndCondition::Fixed],
        force_regime: sepika_core::model::ForceRegime::default(),
        rigid_zone: Default::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    };

    let mut model = Model {
        nodes: vec![
            mk_node(0, [0.0, 0.0, 0.0]),
            mk_node(1, [0.0, 0.0, 3000.0]),
            mk_node(2, [4000.0, 0.0, 3000.0]),
        ],
        elements: vec![mk_beam(0, 0, 1, 0), mk_beam(1, 1, 2, 1)],
        sections: vec![mk_sec(0, 600.0), mk_sec(1, 700.0)],
        materials: vec![Material {
            approved_rebar: Default::default(),
            strength_factor: None,
            concrete_class: Default::default(),
            id: MaterialId(0),
            name: String::new(),
            category: MaterialCategory::Concrete,
            young: 205000.0,
            poisson: 0.3,
            density: 0.0,
            shear: None,
            fc: None,
            fy: None,
        }],
        ..Default::default()
    };

    assert_eq!(model.elements[1].rigid_zone.length_i, 0.0);

    apply_auto_rigid_zones(&mut model, &RigidZoneRule::default());
    assert!(
        (model.elements[1].rigid_zone.length_i - 125.0).abs() < 1e-9,
        "λ_i={}",
        model.elements[1].rigid_zone.length_i
    );

    model.elements[1].rigid_zone.source_i = ZoneSource::Manual;
    model.elements[1].rigid_zone.length_i = 999.0;
    model.elements[1].rigid_zone.face_i = Some(0.0);
    apply_auto_rigid_zones(&mut model, &RigidZoneRule::default());
    assert_eq!(
        model.elements[1].rigid_zone.length_i, 999.0,
        "Manual 端が上書きされた"
    );
    assert!(
        (model.elements[1].rigid_zone.face_i_or_zero() - 300.0).abs() < 1e-9,
        "Manual 端でも face_i は再算定されるべき: face_i={}",
        model.elements[1].rigid_zone.face_i_or_zero()
    );
}

#[test]
fn test_eval_sections_from_face_distance() {
    use sepika_core::ids::{ElemId, MaterialId, NodeId, SectionId};
    use sepika_core::model::{ElementKind, RigidZone};

    let sec = Section {
        frame_use: None,
        id: SectionId(0),
        name: String::new(),
        area: 100.0,
        iy: 1.0e6,
        iz: 1.0e6,
        j: 1.0e6,
        depth: 300.0,
        width: 300.0,
        as_y: 0.0,
        as_z: 0.0,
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
        name: String::new(),
        category: MaterialCategory::Steel,
        young: 205000.0,
        poisson: 0.3,
        density: 0.0,
        shear: None,
        fc: None,
        fy: None,
    };
    let model = Model {
        nodes: vec![
            Node {
                id: NodeId(0),
                coord: [0.0, 0.0, 0.0],
                restraint: Default::default(),
                mass: None,
                story: None,
                support_spring: None,
            },
            Node {
                id: NodeId(1),
                coord: [4000.0, 0.0, 0.0],
                restraint: Default::default(),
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
            force_regime: sepika_core::model::ForceRegime::default(),
            rigid_zone: RigidZone {
                face_i: Some(300.0),
                face_j: Some(250.0),
                ..Default::default()
            },
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        }],
        sections: vec![sec],
        materials: vec![mat],
        ..Default::default()
    };

    let beam = BeamElement::new(&model.elements[0], &model);
    let expected = [0.0, 0.075, 0.5, 0.9375, 1.0];
    assert_eq!(beam.eval_sections.len(), expected.len());
    for (a, b) in beam.eval_sections.iter().zip(expected.iter()) {
        assert!(
            (a - b).abs() < 1e-9,
            "eval_sections={:?}",
            beam.eval_sections
        );
    }

    let mut model_zero = model.clone();
    model_zero.elements[0].rigid_zone = RigidZone::default();
    let beam_zero = BeamElement::new(&model_zero.elements[0], &model_zero);
    assert_eq!(beam_zero.eval_sections, vec![0.0, 0.5, 1.0]);

    let mut near = model.elements[0].clone();
    near.rigid_zone.face_i = Some(1e-6);
    near.rigid_zone.face_j = Some(1e-6);
    let length = model.member_length(&near);
    let positions = super::eval_sections_of(&near, length);
    assert_eq!(
        positions,
        [0.0, 1e-6 / length, 0.5, 1.0 - 1e-6 / length, 1.0]
    );
}

#[test]
fn test_auto_rigid_zone_wall_does_not_affect_orthogonal_search() {
    use sepika_core::ids::{ElemId, MaterialId, NodeId, SectionId};
    let col_sec = Section {
        frame_use: None,
        id: SectionId(0),
        name: "col".to_string(),
        area: 0.0,
        iy: 0.0,
        iz: 0.0,
        j: 0.0,
        depth: 600.0,
        width: 0.0,
        as_y: 0.0,
        as_z: 0.0,
        floor: None,
        panel_thickness: None,
        thickness: None,
        shape: None,
        material: Some(MaterialId(0)),
        rebar_material: None,
        shear_rebar_material: None,
        property_basis: Default::default(),
    };
    let beam_sec = Section {
        frame_use: None,
        id: SectionId(1),
        name: "beam".to_string(),
        area: 0.0,
        iy: 0.0,
        iz: 0.0,
        j: 0.0,
        depth: 700.0,
        width: 0.0,
        as_y: 0.0,
        as_z: 0.0,
        floor: None,
        panel_thickness: None,
        thickness: None,
        shape: None,
        material: Some(MaterialId(0)),
        rebar_material: None,
        shear_rebar_material: None,
        property_basis: Default::default(),
    };
    let wall_sec = Section {
        frame_use: None,
        id: SectionId(2),
        name: "wall".to_string(),
        area: 0.0,
        iy: 0.0,
        iz: 0.0,
        j: 0.0,
        depth: 1000.0,
        width: 0.0,
        as_y: 0.0,
        as_z: 0.0,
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
        name: "conc".to_string(),
        category: MaterialCategory::Concrete,
        young: 205000.0,
        poisson: 0.3,
        density: 0.0,
        shear: None,
        fc: None,
        fy: None,
    };

    let model = Model {
        nodes: vec![
            Node {
                id: NodeId(0),
                coord: [0.0, 0.0, 0.0],
                restraint: Default::default(),
                mass: None,
                story: None,
                support_spring: None,
            },
            Node {
                id: NodeId(1),
                coord: [0.0, 0.0, 3000.0],
                restraint: Default::default(),
                mass: None,
                story: None,
                support_spring: None,
            },
            Node {
                id: NodeId(2),
                coord: [4000.0, 0.0, 3000.0],
                restraint: Default::default(),
                mass: None,
                story: None,
                support_spring: None,
            },
            Node {
                id: NodeId(3),
                coord: [0.0, 4000.0, 3000.0],
                restraint: Default::default(),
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
                    ref_vector: [0.0, 0.0, 1.0],
                },
                end_cond: [EndCondition::Fixed, EndCondition::Fixed],
                force_regime: sepika_core::model::ForceRegime::default(),
                rigid_zone: Default::default(),
                end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
                plastic_zone: None,
                spring: None,
            },
            ElementData {
                id: ElemId(1),
                kind: ElementKind::Beam,
                nodes: smallvec::smallvec![NodeId(1), NodeId(2)],
                section: Some(SectionId(1)),
                local_axis: LocalAxis {
                    ref_vector: [0.0, 0.0, 1.0],
                },
                end_cond: [EndCondition::Fixed, EndCondition::Fixed],
                force_regime: sepika_core::model::ForceRegime::default(),
                rigid_zone: Default::default(),
                end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
                plastic_zone: None,
                spring: None,
            },
            ElementData {
                id: ElemId(2),
                kind: ElementKind::Wall,
                nodes: smallvec::smallvec![NodeId(1), NodeId(3)],
                section: Some(SectionId(2)),
                local_axis: LocalAxis {
                    ref_vector: [0.0, 0.0, 1.0],
                },
                end_cond: [EndCondition::Fixed, EndCondition::Fixed],
                force_regime: sepika_core::model::ForceRegime::default(),
                rigid_zone: Default::default(),
                end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
                plastic_zone: None,
                spring: None,
            },
        ],
        sections: vec![col_sec, beam_sec, wall_sec],
        materials: vec![mat],
        ..Default::default()
    };

    let zone = auto_rigid_zones(&model, ElemId(1), &RigidZoneRule::default());
    assert!(
        (zone.length_i - 125.0).abs() < 1e-9,
        "壁のせいが紛れ込んでいないはず: λ_i={}",
        zone.length_i
    );
    assert!(
        (zone.face_i_or_zero() - 300.0).abs() < 1e-9,
        "壁のせいが紛れ込んでいないはず: face_i={}",
        zone.face_i_or_zero()
    );
}

#[test]
fn test_beam_new_wall_girder_bottom_edge_scales_stiffness() {
    use sepika_core::ids::{ElemId, MaterialId, NodeId, SectionId};
    use sepika_core::model::{ElementData, ElementKind, ForceRegime, LocalAxis, Model};

    let sec = Section {
        frame_use: None,
        id: SectionId(0),
        name: "beam".to_string(),
        area: 60000.0,
        iy: 1.0e8,
        iz: 1.0e8,
        j: 1.0e7,
        depth: 600.0,
        width: 300.0,
        as_y: 50000.0,
        as_z: 50000.0,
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
        name: "conc".to_string(),
        category: MaterialCategory::Concrete,
        young: 23000.0,
        poisson: 0.2,
        density: 2.4e-9,
        shear: None,
        fc: None,
        fy: None,
    };
    let make_node = |id: u32, coord: [f64; 3]| Node {
        id: NodeId(id),
        coord,
        restraint: Default::default(),
        mass: None,
        story: None,
        support_spring: None,
    };
    let nodes = vec![
        make_node(0, [0.0, 0.0, 0.0]),
        make_node(1, [4000.0, 0.0, 0.0]),
        make_node(2, [4000.0, 0.0, 3000.0]),
        make_node(3, [0.0, 0.0, 3000.0]),
    ];
    let beam_elem = ElementData {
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
    };

    let model_no_wall = Model {
        nodes: nodes.clone(),
        elements: vec![beam_elem.clone()],
        sections: vec![sec.clone()],
        materials: vec![mat.clone()],
        ..Default::default()
    };
    let beam_no_wall = BeamElement::new(&beam_elem, &model_no_wall);

    let wall_elem = ElementData {
        id: ElemId(1),
        kind: ElementKind::Wall,
        nodes: smallvec::smallvec![NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
        section: None,
        local_axis: LocalAxis {
            ref_vector: [0.0, 0.0, 1.0],
        },
        end_cond: [EndCondition::Fixed, EndCondition::Fixed],
        force_regime: ForceRegime::default(),
        rigid_zone: Default::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    };
    let edge = |id: u32, n0: u32, n1: u32| ElementData {
        id: ElemId(id),
        kind: ElementKind::Beam,
        nodes: smallvec::smallvec![NodeId(n0), NodeId(n1)],
        section: None,
        local_axis: LocalAxis {
            ref_vector: [0.0, 0.0, 1.0],
        },
        end_cond: [EndCondition::Fixed, EndCondition::Fixed],
        force_regime: ForceRegime::default(),
        rigid_zone: Default::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    };
    let model_with_wall = Model {
        nodes,
        elements: vec![
            beam_elem.clone(),
            wall_elem,
            edge(2, 3, 2),
            edge(3, 0, 3),
            edge(4, 1, 2),
        ],
        sections: vec![sec],
        materials: vec![mat],
        ..Default::default()
    };
    let beam_with_wall = BeamElement::new(&beam_elem, &model_with_wall);

    assert!(
        (beam_with_wall.iy / beam_no_wall.iy - WALL_GIRDER_STIFF_FACTOR).abs() < 1e-9,
        "iy倍率が既定100倍でない: with={} without={}",
        beam_with_wall.iy,
        beam_no_wall.iy
    );
    assert!(
        (beam_with_wall.a / beam_no_wall.a - WALL_GIRDER_STIFF_FACTOR).abs() < 1e-9,
        "a倍率が既定100倍でない: with={} without={}",
        beam_with_wall.a,
        beam_no_wall.a
    );
    assert!(
        beam_with_wall.mass_properties == beam_no_wall.mass_properties,
        "質量特性は変更されないはず"
    );
}

#[test]
fn test_beam_new_wall_girder_factor_not_applied_to_partial_shared_or_vertical() {
    use sepika_core::ids::{ElemId, MaterialId, NodeId, SectionId};
    use sepika_core::model::{ElementData, ElementKind, ForceRegime, LocalAxis, Model};

    let sec = Section {
        frame_use: None,
        id: SectionId(0),
        name: "beam".to_string(),
        area: 60000.0,
        iy: 1.0e8,
        iz: 1.0e8,
        j: 1.0e7,
        depth: 600.0,
        width: 300.0,
        as_y: 50000.0,
        as_z: 50000.0,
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
        name: "conc".to_string(),
        category: MaterialCategory::Concrete,
        young: 23000.0,
        poisson: 0.2,
        density: 2.4e-9,
        shear: None,
        fc: None,
        fy: None,
    };
    let make_node = |id: u32, coord: [f64; 3]| Node {
        id: NodeId(id),
        coord,
        restraint: Default::default(),
        mass: None,
        story: None,
        support_spring: None,
    };
    let nodes = vec![
        make_node(0, [0.0, 0.0, 0.0]),
        make_node(1, [4000.0, 0.0, 0.0]),
        make_node(2, [4000.0, 0.0, 3000.0]),
        make_node(3, [0.0, 0.0, 3000.0]),
        make_node(4, [8000.0, 0.0, 0.0]),
    ];
    let half_shared_beam = ElementData {
        id: ElemId(0),
        kind: ElementKind::Beam,
        nodes: smallvec::smallvec![NodeId(1), NodeId(4)],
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
    };
    let column_elem = ElementData {
        id: ElemId(1),
        kind: ElementKind::Beam,
        nodes: smallvec::smallvec![NodeId(0), NodeId(3)],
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
    let wall_elem = ElementData {
        id: ElemId(2),
        kind: ElementKind::Wall,
        nodes: smallvec::smallvec![NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
        section: None,
        local_axis: LocalAxis {
            ref_vector: [0.0, 0.0, 1.0],
        },
        end_cond: [EndCondition::Fixed, EndCondition::Fixed],
        force_regime: ForceRegime::default(),
        rigid_zone: Default::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    };
    let model = Model {
        nodes,
        elements: vec![half_shared_beam.clone(), column_elem.clone(), wall_elem],
        sections: vec![sec.clone()],
        materials: vec![mat],
        ..Default::default()
    };

    let beam = BeamElement::new(&half_shared_beam, &model);
    assert!(
        (beam.iy - sec.iy).abs() < 1e-9,
        "壁節点を1つしか共有しない梁には倍率が掛からないはず: iy={}",
        beam.iy
    );

    let column = BeamElement::new(&column_elem, &model);
    assert!(
        (column.iy - sec.iy).abs() < 1e-9,
        "鉛直材は水平材ではないため倍率が掛からないはず: iy={}",
        column.iy
    );
}

#[test]
fn test_beam_new_misc_wall_wing_augments_column_inplane_stiffness() {
    use sepika_core::ids::{ElemId, MaterialId, SectionId};
    use sepika_core::model::{
        ElementData, ElementKind, ForceRegime, LocalAxis, Model, WallAttr, WallOpening,
    };
    use sepika_core::section_shape::SectionShape;

    let make_node = |id: u32, coord: [f64; 3]| Node {
        id: NodeId(id),
        coord,
        restraint: Default::default(),
        mass: None,
        story: None,
        support_spring: None,
    };
    let col_sec = Section {
        frame_use: Some(sepika_core::model::FrameSectionUse::Column),
        id: SectionId(0),
        name: "col".into(),
        area: 90_000.0,
        iy: 3.0e9,
        iz: 2.0e9,
        j: 1.0e7,
        depth: 300.0,
        width: 300.0,
        as_y: 50_000.0,
        as_z: 60_000.0,
        floor: None,
        panel_thickness: None,
        thickness: None,
        shape: None,
        material: Some(MaterialId(0)),
        rebar_material: None,
        shear_rebar_material: None,
        property_basis: Default::default(),
    };
    let wall_shape = SectionShape::RcWall {
        thickness: 150.0,
        bars: {
            use sepika_core::section_shape::{StandardRebar, WallBar, WallBars};
            WallBars::both(WallBar::single(StandardRebar::D10, 190.21333333333334))
        },
    };
    let mat = Material {
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
        id: MaterialId(0),
        name: "FC24".into(),
        category: MaterialCategory::Concrete,
        young: 23000.0,
        poisson: 0.2,
        density: 2.4e-9,
        shear: None,
        fc: Some(24.0),
        fy: None,
    };
    let nodes = vec![
        make_node(0, [0.0, 0.0, 0.0]),
        make_node(1, [4000.0, 0.0, 0.0]),
        make_node(2, [4000.0, 0.0, 3000.0]),
        make_node(3, [0.0, 0.0, 3000.0]),
    ];
    let column_elem = ElementData {
        id: ElemId(0),
        kind: ElementKind::Beam,
        nodes: smallvec::smallvec![NodeId(0), NodeId(3)],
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
    let wall_elem = ElementData {
        id: ElemId(1),
        kind: ElementKind::Wall,
        nodes: smallvec::smallvec![NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
        section: Some(SectionId(1)),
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
    let mut model = Model {
        nodes,
        elements: vec![column_elem.clone(), wall_elem],
        sections: vec![
            col_sec.clone(),
            wall_shape.to_section(SectionId(1), "W150".into()),
        ],
        materials: vec![mat],
        ..Default::default()
    };
    let openings = vec![WallOpening {
        reinforcement: None,
        width: 2400.0,
        height: 1500.0,
        offset: Some([800.0, 750.0]),
    }];
    model.wall_attrs.push(WallAttr {
        elem: ElemId(1),
        opening_area: 0.0,
        opening_weight: 0.0,
        slit: Default::default(),
        openings: openings.clone(),
        finish_intensity: 0.0,
    });
    model.add_enclosed_wall_plate_from_nodes(
        &[NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
        sepika_core::model::WallPlate {
            opening_height_uses_beam_tops: false,
            dl_support: None,
            self_weight_shares: Vec::new(),
            id: sepika_core::ids::WallPlateId(0),
            section: Some(SectionId(1)),
            opening_weight: 0.0,
            openings,
            loads: vec![],
            slit: Default::default(),
        },
    );

    let column = BeamElement::new(&column_elem, &model);

    let d_col: f64 = 300.0;
    let lww = 650.0_f64;
    let aw = 150.0 * lww;
    let ac = col_sec.area;
    let e_i = -(d_col / 2.0 + lww / 2.0);
    let g = (aw * e_i) / (ac + aw);
    let self_i = 150.0 * lww.powi(3) / 12.0;
    let expected_iz = col_sec.iy + ac * g * g + self_i + aw * (e_i - g).powi(2);

    assert!(
        (column.a - (ac + aw)).abs() < 1e-6,
        "a={} expected={}",
        column.a,
        ac + aw
    );
    assert!(
        (column.iz - expected_iz).abs() / expected_iz < 1e-9,
        "iz={} expected={}",
        column.iz,
        expected_iz
    );
    assert!(
        (column.as_y - (col_sec.as_z + aw / 1.2)).abs() < 1e-6,
        "as_y={}",
        column.as_y
    );
    assert!((column.iy - col_sec.iz).abs() < 1e-6, "iy={}", column.iy);
    assert!(
        (column.as_z - col_sec.as_y).abs() < 1e-6,
        "as_z={}",
        column.as_z
    );
    model.sections[0].frame_use = Some(sepika_core::model::FrameSectionUse::Girder);
    let reason = BeamElement::try_new(&column_elem, &model).err().unwrap();
    assert!(reason.contains("壁版 0 の袖壁合成・部材 ID 0"), "{reason}");
    assert!(reason.contains("大梁") && reason.contains("柱"), "{reason}");
}

#[test]
fn test_column_face_slit_drops_wing_wall_but_keeps_girder_strip() {
    use sepika_core::ids::{ElemId, MaterialId, SectionId};
    use sepika_core::model::{
        ElementData, ElementKind, ForceRegime, LocalAxis, Model, WallAttr, WallOpening,
    };
    use sepika_core::section_shape::SectionShape;

    let make_node = |id: u32, coord: [f64; 3]| Node {
        id: NodeId(id),
        coord,
        restraint: Default::default(),
        mass: None,
        story: None,
        support_spring: None,
    };
    let col_sec = Section {
        frame_use: Some(sepika_core::model::FrameSectionUse::Column),
        id: SectionId(0),
        name: "C300x300".into(),
        area: 90000.0,
        iy: 6.75e8,
        iz: 6.75e8,
        j: 1.0e9,
        depth: 300.0,
        width: 300.0,
        as_y: 75000.0,
        as_z: 75000.0,
        floor: None,
        panel_thickness: None,
        thickness: None,
        shape: None,
        material: Some(MaterialId(0)),
        rebar_material: None,
        shear_rebar_material: None,
        property_basis: Default::default(),
    };
    let beam_sec = Section {
        frame_use: Some(sepika_core::model::FrameSectionUse::Girder),
        id: SectionId(2),
        name: "G400x600".into(),
        area: 240000.0,
        iy: 7.2e9,
        iz: 3.2e9,
        j: 1.0e10,
        depth: 600.0,
        width: 400.0,
        as_y: 200000.0,
        as_z: 200000.0,
        floor: None,
        panel_thickness: None,
        thickness: None,
        shape: None,
        material: Some(MaterialId(0)),
        rebar_material: None,
        shear_rebar_material: None,
        property_basis: Default::default(),
    };
    let wall_shape = SectionShape::RcWall {
        thickness: 150.0,
        bars: {
            use sepika_core::section_shape::{StandardRebar, WallBar, WallBars};
            WallBars::both(WallBar::single(StandardRebar::D10, 190.21333333333334))
        },
    };
    let mat = Material {
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
        id: MaterialId(0),
        name: "FC24".into(),
        category: MaterialCategory::Concrete,
        young: 23000.0,
        poisson: 0.2,
        density: 2.4e-9,
        shear: None,
        fc: Some(24.0),
        fy: None,
    };
    let column_elem = ElementData {
        id: ElemId(0),
        kind: ElementKind::Beam,
        nodes: smallvec::smallvec![NodeId(0), NodeId(3)],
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
    let beam_elem = ElementData {
        id: ElemId(2),
        kind: ElementKind::Beam,
        nodes: smallvec::smallvec![NodeId(0), NodeId(1)],
        section: Some(SectionId(2)),
        local_axis: LocalAxis {
            ref_vector: [0.0, 0.0, 1.0],
        },
        end_cond: [EndCondition::Fixed, EndCondition::Fixed],
        force_regime: ForceRegime::default(),
        rigid_zone: Default::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    };
    let wall_elem = ElementData {
        id: ElemId(1),
        kind: ElementKind::Wall,
        nodes: smallvec::smallvec![NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
        section: Some(SectionId(1)),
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

    let build = |slit: sepika_core::model::WallSlit| -> Model {
        let openings = vec![WallOpening {
            reinforcement: None,
            width: 2400.0,
            height: 1500.0,
            offset: Some([800.0, 750.0]),
        }];
        let mut model = Model {
            nodes: vec![
                make_node(0, [0.0, 0.0, 0.0]),
                make_node(1, [4000.0, 0.0, 0.0]),
                make_node(2, [4000.0, 0.0, 3000.0]),
                make_node(3, [0.0, 0.0, 3000.0]),
            ],
            elements: vec![column_elem.clone(), wall_elem.clone(), beam_elem.clone()],
            sections: vec![
                col_sec.clone(),
                wall_shape.to_section(SectionId(1), "W150".into()),
                beam_sec.clone(),
            ],
            materials: vec![mat.clone()],
            ..Default::default()
        };
        model.wall_attrs.push(WallAttr {
            elem: ElemId(1),
            opening_area: 0.0,
            opening_weight: 0.0,
            slit,
            openings: openings.clone(),
            finish_intensity: 0.0,
        });
        model.add_enclosed_wall_plate_from_nodes(
            &[NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
            sepika_core::model::WallPlate {
                opening_height_uses_beam_tops: false,
                dl_support: None,
                self_weight_shares: Vec::new(),
                id: sepika_core::ids::WallPlateId(0),
                section: Some(SectionId(1)),
                opening_weight: 0.0,
                openings,
                loads: vec![],
                slit,
            },
        );
        model
    };

    use sepika_core::model::WallSlit;
    let plain = build(WallSlit::default());
    let slit = build(WallSlit {
        column_face: [true, false],
        beam_face: [false, false],
    });

    let column_plain = BeamElement::new(&column_elem, &plain);
    let column_slit = BeamElement::new(&column_elem, &slit);
    let beam_plain = BeamElement::new(&beam_elem, &plain);
    let beam_slit = BeamElement::new(&beam_elem, &slit);

    assert!(
        column_plain.a > col_sec.area + 1.0,
        "スリット無しでは袖壁が算入される: a={}",
        column_plain.a
    );
    assert!(
        (column_slit.a - col_sec.area).abs() < 1e-6,
        "柱際が切れた側へは袖壁を算入しない: a={}",
        column_slit.a
    );
    assert!(
        (column_slit.iz - column_plain.iz).abs() / column_plain.iz > 1e-6,
        "袖壁の有無で面内剛性が変わる"
    );

    assert!(
        beam_plain.a > beam_sec.area + 1.0,
        "腰壁が算入される: a={}",
        beam_plain.a
    );
    assert!(
        (beam_slit.a - beam_plain.a).abs() < 1e-9,
        "片側の柱際スリットは梁への腰壁算入を変えない: {} != {}",
        beam_slit.a,
        beam_plain.a
    );
    assert!(
        (beam_slit.iz - beam_plain.iz).abs() < 1e-6,
        "片側の柱際スリットは梁の面内剛性を変えない"
    );

    let mut free = build(WallSlit {
        column_face: [true; 2],
        beam_face: [false; 2],
    });
    assert!(BeamElement::try_new(&beam_elem, &free)
        .err()
        .unwrap()
        .contains("倍率"));
    assert!(crate::factory::elastic_stiffness_input_issue(&beam_elem, &free).is_some());
    free.set_slit_factors(beam_elem.id, [Some([1.6, 1.2]), None]);
    let direct = BeamElement::try_new(&beam_elem, &free).unwrap();
    free.stress_cfg.rc_frame_stiffness.slit = sepika_core::model::SlitStiffness::WeightOnly;
    let bare = BeamElement::try_new(&beam_elem, &free).unwrap();
    assert!(crate::wall::misc_wall::misc_stiffness_wall_plates(&free).is_empty());
    assert_eq!(bare.a, beam_sec.area);
    assert_eq!(direct.a, bare.a);
    assert_eq!(direct.iy, bare.iy);
    assert_eq!(direct.as_z, bare.as_z);
    assert!((direct.iz / bare.iz - 1.6).abs() < 1e-12);
    assert!((direct.as_y / bare.as_y - 1.2).abs() < 1e-12);

    let mut wing = build(WallSlit {
        column_face: [false, true],
        beam_face: [true; 2],
    });
    assert!(BeamElement::try_new(&column_elem, &wing).is_err());
    wing.set_slit_factors(column_elem.id, [Some([1.4, 1.1]), None]);
    let c = BeamElement::try_new(&column_elem, &wing).unwrap();
    assert_eq!(c.a, col_sec.area);
    assert!((c.iz / column_slit.iz - 1.4).abs() < 1e-12);
    assert!((c.as_y / column_slit.as_y - 1.1).abs() < 1e-12);

    let bottom_slit = build(WallSlit {
        column_face: [false, false],
        beam_face: [true, false],
    });
    let beam_bottom_slit = BeamElement::new(&beam_elem, &bottom_slit);
    assert!(
        (beam_bottom_slit.a - beam_sec.area).abs() < 1e-6,
        "下辺の梁際を切った側へは腰壁を算入しない: a={}",
        beam_bottom_slit.a
    );
    let column_bottom_slit = BeamElement::new(&column_elem, &bottom_slit);
    assert!(
        (column_bottom_slit.a - column_plain.a).abs() < 1e-9,
        "梁際スリットは柱の袖壁算入を変えない"
    );
}

#[test]
fn test_beam_new_seismic_wall_no_misc_wall_augmentation() {
    use sepika_core::ids::{ElemId, MaterialId, SectionId};
    use sepika_core::model::{ElementData, ElementKind, ForceRegime, LocalAxis, Model};
    use sepika_core::section_shape::SectionShape;

    let make_node = |id: u32, coord: [f64; 3]| Node {
        id: NodeId(id),
        coord,
        restraint: Default::default(),
        mass: None,
        story: None,
        support_spring: None,
    };
    let col_sec = Section {
        frame_use: None,
        id: SectionId(0),
        name: "col".into(),
        area: 90_000.0,
        iy: 3.0e9,
        iz: 2.0e9,
        j: 1.0e7,
        depth: 300.0,
        width: 300.0,
        as_y: 50_000.0,
        as_z: 60_000.0,
        floor: None,
        panel_thickness: None,
        thickness: None,
        shape: None,
        material: Some(MaterialId(0)),
        rebar_material: None,
        shear_rebar_material: None,
        property_basis: Default::default(),
    };
    let beam_sec = Section {
        frame_use: None,
        id: SectionId(1),
        name: "beam".into(),
        area: 200_000.0,
        iy: 5.0e9,
        iz: 1.0e9,
        j: 1.0e7,
        depth: 600.0,
        width: 300.0,
        as_y: 70_000.0,
        as_z: 70_000.0,
        floor: None,
        panel_thickness: None,
        thickness: None,
        shape: None,
        material: Some(MaterialId(0)),
        rebar_material: None,
        shear_rebar_material: None,
        property_basis: Default::default(),
    };
    let wall_shape = SectionShape::RcWall {
        thickness: 150.0,
        bars: {
            use sepika_core::section_shape::{StandardRebar, WallBar, WallBars};
            WallBars::both(WallBar::single(StandardRebar::D10, 190.21333333333334))
        },
    };
    let mat = Material {
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
        id: MaterialId(0),
        name: "FC24".into(),
        category: MaterialCategory::Concrete,
        young: 23000.0,
        poisson: 0.2,
        density: 2.4e-9,
        shear: None,
        fc: Some(24.0),
        fy: None,
    };
    let nodes = vec![
        make_node(0, [0.0, 0.0, 0.0]),
        make_node(1, [4000.0, 0.0, 0.0]),
        make_node(2, [4000.0, 0.0, 3000.0]),
        make_node(3, [0.0, 0.0, 3000.0]),
    ];
    let column_elem = ElementData {
        id: ElemId(0),
        kind: ElementKind::Beam,
        nodes: smallvec::smallvec![NodeId(0), NodeId(3)],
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
    let beam_elem = ElementData {
        id: ElemId(1),
        kind: ElementKind::Beam,
        nodes: smallvec::smallvec![NodeId(0), NodeId(1)],
        section: Some(SectionId(1)),
        local_axis: LocalAxis {
            ref_vector: [0.0, 0.0, 1.0],
        },
        end_cond: [EndCondition::Fixed, EndCondition::Fixed],
        force_regime: ForceRegime::default(),
        rigid_zone: Default::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    };
    let wall_elem = ElementData {
        id: ElemId(2),
        kind: ElementKind::Wall,
        nodes: smallvec::smallvec![NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
        section: Some(SectionId(2)),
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
    let edge = |id: u32, n0: u32, n1: u32| ElementData {
        id: ElemId(id),
        kind: ElementKind::Beam,
        nodes: smallvec::smallvec![NodeId(n0), NodeId(n1)],
        section: None,
        local_axis: LocalAxis {
            ref_vector: [0.0, 0.0, 1.0],
        },
        end_cond: [EndCondition::Fixed, EndCondition::Fixed],
        force_regime: ForceRegime::default(),
        rigid_zone: Default::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    };
    let model = Model {
        nodes,
        elements: vec![
            column_elem.clone(),
            beam_elem.clone(),
            wall_elem,
            ElementData {
                section: Some(SectionId(1)),
                ..edge(3, 3, 2)
            },
            edge(4, 1, 2),
        ],
        sections: vec![
            col_sec.clone(),
            beam_sec.clone(),
            Section {
                material: Some(MaterialId(0)),
                ..wall_shape.to_section(SectionId(2), "W150".into())
            },
        ],
        materials: vec![mat],
        ..Default::default()
    };

    let column = BeamElement::new(&column_elem, &model);
    assert!(
        (column.iz - col_sec.iy).abs() < 1e-6,
        "耐震壁成立時は柱に袖壁算入されないはず: iz={}",
        column.iz
    );
    assert!((column.a - col_sec.area).abs() < 1e-6, "a={}", column.a);
    assert!(
        (column.as_y - col_sec.as_z).abs() < 1e-6,
        "as_y={}",
        column.as_y
    );

    let beam = BeamElement::new(&beam_elem, &model);
    assert!(
        (beam.iz - 103_336_842_105.263_15).abs() < 1e-3,
        "耐震壁と実梁の一体断面の慣性モーメント: iz={} base={}",
        beam.iz,
        beam_sec.iy
    );
    assert!(
        (beam.a / beam_sec.area - WALL_GIRDER_STIFF_FACTOR).abs() < 1e-9,
        "a={} base={}",
        beam.a,
        beam_sec.area
    );
}

#[test]
fn test_vertical_bending_stiffness_uses_section_strong_axis() {
    use sepika_core::ids::{MaterialId, SectionId};
    use sepika_core::model::ForceRegime;

    let make_node = |id: u32, coord: [f64; 3]| Node {
        id: NodeId(id),
        coord,
        restraint: Default::default(),
        mass: None,
        story: None,
        support_spring: None,
    };
    let sec = Section {
        frame_use: None,
        id: SectionId(0),
        name: "H-400x200".into(),
        area: 8_412.0,
        iy: 2.37e8,
        iz: 1.60e7,
        j: 5.0e5,
        depth: 400.0,
        width: 200.0,
        as_y: 5_200.0,
        as_z: 3_200.0,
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
        name: "SN400".into(),
        category: MaterialCategory::Steel,
        young: 205000.0,
        poisson: 0.3,
        density: 7.85e-9,
        shear: None,
        fc: None,
        fy: Some(235.0),
    };
    let elem = ElementData {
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
    };
    let model = Model {
        nodes: vec![
            make_node(0, [0.0, 0.0, 0.0]),
            make_node(1, [6000.0, 0.0, 0.0]),
        ],
        elements: vec![elem.clone()],
        sections: vec![sec.clone()],
        materials: vec![mat],
        ..Default::default()
    };

    let beam = BeamElement::new(&elem, &model);
    assert!((beam.axis.rot[1][2] - 1.0).abs() < 1e-12);

    let k = beam.local_stiffness_raw();
    let (e, g, l) = (beam.e, beam.g, beam.length);

    let phi_v = 12.0 * e * sec.iy / (g * sec.as_z * l * l);
    let expected_v = 12.0 * e * sec.iy / ((1.0 + phi_v) * l.powi(3));
    assert!(
        (k.get(1, 1) - expected_v).abs() / expected_v < 1e-12,
        "鉛直たわみ剛性が強軸値で組まれていない: k11={} expected={}",
        k.get(1, 1),
        expected_v
    );

    let phi_h = 12.0 * e * sec.iz / (g * sec.as_y * l * l);
    let expected_h = 12.0 * e * sec.iz / ((1.0 + phi_h) * l.powi(3));
    assert!(
        (k.get(2, 2) - expected_h).abs() / expected_h < 1e-12,
        "水平たわみ剛性が弱軸値で組まれていない: k22={} expected={}",
        k.get(2, 2),
        expected_h
    );

    assert!(k.get(1, 1) > k.get(2, 2) * 5.0);
}

#[test]
fn test_beam_trial_displacement_tracking() {
    use crate::behavior::{Ctx, ElementBehavior, LocalVec};
    let mut beam = make_test_beam();
    let model = Model::default();
    let ctx = Ctx { model: &model };

    assert!(beam
        .internal_force(&ctx)
        .data
        .iter()
        .all(|v| v.abs() < 1e-12));

    let mut du = LocalVec {
        data: smallvec::SmallVec::from_elem(0.0, 12),
    };
    du.data[6] = 1.0;
    let snap = beam.snapshot_state();
    beam.update_state(&du, false, &ctx).unwrap();

    let f = beam.internal_force(&ctx);
    let ea_over_l = beam.e * beam.a / beam.length;
    assert!(
        (f.data[6] - ea_over_l).abs() / ea_over_l < 1e-12,
        "f6={} expected EA/L={}",
        f.data[6],
        ea_over_l
    );

    beam.commit_state();
    assert!((beam.committed_disp[6] - 1.0).abs() < 1e-15);

    beam.update_state(&du, false, &ctx).unwrap();
    assert!((beam.trial_disp[6] - 2.0).abs() < 1e-15);
    beam.revert_state();
    assert!((beam.trial_disp[6] - 1.0).abs() < 1e-15);

    beam.restore_state(&*snap);
    assert!(beam
        .internal_force(&ctx)
        .data
        .iter()
        .all(|v| v.abs() < 1e-12));
    assert!(beam.committed_disp.iter().all(|v| *v == 0.0));
    assert!(beam.trial_disp.iter().all(|v| *v == 0.0));
}

#[test]
fn test_recover_forces_moment_field_continuous_across_half() {
    let mut beam = make_test_beam();
    beam.j = 1.0e8;
    beam.eval_sections = vec![0.0, 0.25, 0.45, 0.5, 0.55, 0.75, 1.0];
    let u = [
        0.1, 2.0, -1.5, 0.004, 0.002, -0.003, -0.2, -1.0, 0.5, -0.002, 0.004, 0.001,
    ];
    let mf = beam.recover_forces(&u);
    let l = beam.length;
    let f0 = mf.at.first().unwrap().1;
    for &(xi, f) in &mf.at {
        for (k, name) in [(0, "N"), (1, "Qy"), (2, "Qz"), (3, "Mx")] {
            let tol = 1e-6 * f0[k].abs().max(1.0);
            assert!(
                (f[k] - f0[k]).abs() < tol,
                "xi={xi} {name}={} が一定でない (端={})",
                f[k],
                f0[k]
            );
        }
        let mz_expected = f0[5] + f0[1] * xi * l;
        let my_expected = f0[4] - f0[2] * xi * l;
        let tol_mz = 1e-6 * mz_expected.abs().max(1.0);
        let tol_my = 1e-6 * my_expected.abs().max(1.0);
        assert!(
            (f[5] - mz_expected).abs() < tol_mz,
            "xi={xi} Mz={} expected={mz_expected}",
            f[5]
        );
        assert!(
            (f[4] - my_expected).abs() < tol_my,
            "xi={xi} My={} expected={my_expected}",
            f[4]
        );
    }
}

#[test]
fn test_recover_forces_pure_bending_constant_negative_moment() {
    let mut beam = make_test_beam();
    beam.eval_sections = vec![0.0, 0.25, 0.45, 0.5, 0.55, 0.75, 1.0];
    let theta = 1.0e-3;
    let mut u = [0.0; 12];
    u[5] = theta;
    u[11] = -theta;
    let mf = beam.recover_forces(&u);
    let expected = -2.0 * beam.e * beam.iz * theta / beam.length;
    for &(xi, f) in &mf.at {
        assert!(
            (f[5] - expected).abs() < expected.abs() * 1e-6,
            "xi={xi} Mz={} expected={expected}",
            f[5]
        );
        assert!(f[1].abs() < 1e-6, "xi={xi} 純曲げで Qy={} が生じた", f[1]);
    }
}

#[test]
fn test_misc_wall_wing_eccentricity_is_independent_of_wall_node_order() {
    use sepika_core::ids::{ElemId, MaterialId, SectionId};
    use sepika_core::model::{
        ElementData, ElementKind, ForceRegime, LocalAxis, Model, WallAttr, WallOpening,
    };
    use sepika_core::section_shape::SectionShape;

    let make_node = |id: u32, coord: [f64; 3]| Node {
        id: NodeId(id),
        coord,
        restraint: Default::default(),
        mass: None,
        story: None,
        support_spring: None,
    };
    let col_sec = Section {
        frame_use: Some(sepika_core::model::FrameSectionUse::Column),
        id: SectionId(0),
        name: "col".into(),
        area: 90_000.0,
        iy: 3.0e9,
        iz: 2.0e9,
        j: 1.0e7,
        depth: 300.0,
        width: 300.0,
        as_y: 50_000.0,
        as_z: 60_000.0,
        floor: None,
        panel_thickness: None,
        thickness: None,
        shape: None,
        material: Some(MaterialId(0)),
        rebar_material: None,
        shear_rebar_material: None,
        property_basis: Default::default(),
    };
    let wall_shape = SectionShape::RcWall {
        thickness: 150.0,
        bars: {
            use sepika_core::section_shape::{StandardRebar, WallBar, WallBars};
            WallBars::both(WallBar::single(StandardRebar::D10, 190.21333333333334))
        },
    };
    let mat = Material {
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
        id: MaterialId(0),
        name: "FC24".into(),
        category: MaterialCategory::Concrete,
        young: 23000.0,
        poisson: 0.2,
        density: 2.4e-9,
        shear: None,
        fc: Some(24.0),
        fy: None,
    };
    let nodes = vec![
        make_node(0, [0.0, 0.0, 0.0]),
        make_node(1, [4000.0, 0.0, 0.0]),
        make_node(2, [8000.0, 0.0, 0.0]),
        make_node(3, [0.0, 0.0, 3000.0]),
        make_node(4, [4000.0, 0.0, 3000.0]),
        make_node(5, [8000.0, 0.0, 3000.0]),
    ];
    let column_elem = ElementData {
        id: ElemId(0),
        kind: ElementKind::Beam,
        nodes: smallvec::smallvec![NodeId(1), NodeId(4)],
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
    let wall = |id: u32, ns: [u32; 4]| ElementData {
        id: ElemId(id),
        kind: ElementKind::Wall,
        nodes: ns.iter().map(|n| NodeId(*n)).collect(),
        section: Some(SectionId(1)),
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
    let attr = |id: u32| WallAttr {
        elem: ElemId(id),
        opening_area: 0.0,
        opening_weight: 0.0,
        slit: Default::default(),
        finish_intensity: 0.0,
        openings: vec![WallOpening {
            reinforcement: None,
            width: 2400.0,
            height: 1500.0,
            offset: Some([800.0, 750.0]),
        }],
    };

    let build = |wall_b_nodes: [u32; 4]| -> BeamElement {
        let mut model = Model {
            nodes: nodes.clone(),
            elements: vec![
                column_elem.clone(),
                wall(1, [0, 1, 4, 3]),
                wall(2, wall_b_nodes),
            ],
            sections: vec![
                col_sec.clone(),
                wall_shape.to_section(SectionId(1), "W150".into()),
            ],
            materials: vec![mat.clone()],
            ..Default::default()
        };
        model.wall_attrs.push(attr(1));
        model.wall_attrs.push(attr(2));
        BeamElement::new(&column_elem, &model)
    };

    let normal = build([1, 2, 5, 4]);
    let flipped = build([2, 1, 4, 5]);

    assert!(
        (normal.iz - flipped.iz).abs() < normal.iz.abs().max(1.0) * 1e-9,
        "壁の節点入力順で iz が変わってはならない: {} vs {}",
        normal.iz,
        flipped.iz
    );
    assert!(
        (normal.a - flipped.a).abs() < normal.a * 1e-9,
        "断面積も入力順に依存しない: {} vs {}",
        normal.a,
        flipped.a
    );
}

/// ねじれ解放の検証用モデル。2 本の柱（節点 0→1・2→3）の柱頭を X 方向の大梁で
/// つないだ 1 スパン 1 層の骨組み。`split_x` を真にすると大梁を中間節点 4 で
/// 2 分割し、「柱のない・一直線の梁だけが集まる節点」を作る。
fn torsion_test_model(split_x: bool) -> Model {
    use sepika_core::ids::{MaterialId, SectionId};
    use sepika_core::model::ForceRegime;

    let mk_node = |id: u32, c: [f64; 3]| Node {
        id: NodeId(id),
        coord: c,
        restraint: Default::default(),
        mass: None,
        story: None,
        support_spring: None,
    };
    let mk_member = |id: u32, a: u32, b: u32, vertical: bool| ElementData {
        id: ElemId(id),
        kind: ElementKind::Beam,
        nodes: smallvec::smallvec![NodeId(a), NodeId(b)],
        section: Some(SectionId(0)),
        local_axis: LocalAxis {
            ref_vector: if vertical {
                [1.0, 0.0, 0.0]
            } else {
                [0.0, 0.0, 1.0]
            },
        },
        end_cond: [EndCondition::Fixed, EndCondition::Fixed],
        force_regime: ForceRegime::default(),
        rigid_zone: Default::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    };
    let mut nodes = vec![
        mk_node(0, [0.0, 0.0, 0.0]),
        mk_node(1, [0.0, 0.0, 3000.0]),
        mk_node(2, [6000.0, 0.0, 0.0]),
        mk_node(3, [6000.0, 0.0, 3000.0]),
    ];
    nodes[0].restraint = sepika_core::dof::Dof6Mask::FIXED;
    nodes[2].restraint = sepika_core::dof::Dof6Mask::FIXED;
    let mut elements = vec![mk_member(0, 0, 1, true), mk_member(1, 2, 3, true)];
    if split_x {
        nodes.push(mk_node(4, [3000.0, 0.0, 3000.0]));
        elements.push(mk_member(2, 1, 4, false));
        elements.push(mk_member(3, 4, 3, false));
    } else {
        elements.push(mk_member(2, 1, 3, false));
    }
    Model {
        nodes,
        elements,
        sections: vec![Section {
            frame_use: None,
            id: SectionId(0),
            name: "H".into(),
            area: 8000.0,
            iy: 1.0e8,
            iz: 2.0e8,
            j: 1.0e6,
            depth: 400.0,
            width: 200.0,
            as_y: 3000.0,
            as_z: 3000.0,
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
            name: "S".into(),
            category: MaterialCategory::Steel,
            young: 205000.0,
            poisson: 0.3,
            density: 0.0,
            shear: None,
            fc: None,
            fy: Some(235.0),
        }],
        ..Default::default()
    }
}

#[test]
fn test_beam_i_end_torsion_released_by_default() {
    let model = torsion_test_model(false);
    let beam = BeamElement::new(&model.elements[2], &model);
    assert!(beam.torsion_release[0], "梁の i 端ねじれが解放されていない");
    assert!(!beam.torsion_release[1], "j 端は解放しない");
    let k = beam.local_stiffness();
    for i in 0..12 {
        for &r in &[3usize, 9] {
            assert_eq!(
                k.get(r, i),
                0.0,
                "ねじれ解放後の局所剛性 K[{r}][{i}] が 0 でない"
            );
            assert_eq!(k.get(i, r), 0.0, "K[{i}][{r}] が 0 でない");
        }
    }

    let column = BeamElement::new(&model.elements[0], &model);
    assert!(column.torsion_release[0], "柱の i 端ねじれも解放される");
    let kc = column.local_stiffness();
    for i in 0..12 {
        for &r in &[3usize, 9] {
            assert_eq!(kc.get(r, i), 0.0, "柱のねじり行 K[{r}][{i}] が 0 でない");
        }
    }
    let raw = column.local_stiffness_raw();
    approx::assert_relative_eq!(
        raw.get(3, 3),
        column.g * column.j / column.length,
        max_relative = 1e-12
    );
}

#[test]
fn test_column_torsion_release_skipped_at_collinear_column_node() {
    use sepika_core::ids::SectionId;
    use sepika_core::model::ForceRegime;
    let mut model = torsion_test_model(false);
    model.nodes.push(Node {
        id: NodeId(model.nodes.len() as u32),
        coord: [0.0, 0.0, 1500.0],
        restraint: Default::default(),
        mass: None,
        story: None,
        support_spring: None,
    });
    let mid = NodeId(model.nodes.len() as u32 - 1);
    model.elements[0].nodes = smallvec::smallvec![NodeId(0), mid];
    let upper = ElemId(model.elements.len() as u32);
    model.elements.push(ElementData {
        id: upper,
        kind: ElementKind::Beam,
        nodes: smallvec::smallvec![mid, NodeId(1)],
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
    });
    let lower = BeamElement::new(&model.elements[0], &model);
    let upper_el = BeamElement::new(model.elements.last().expect("追加済み"), &model);
    assert!(
        !lower.torsion_release[0] && !upper_el.torsion_release[0],
        "鉛直材だけが集まる中間節点を持つ柱は解放してはならない"
    );
}

#[test]
fn test_i_end_torsion_release_skipped_at_collinear_beam_node() {
    let model = torsion_test_model(true);
    let seg_a = BeamElement::new(&model.elements[2], &model);
    let seg_b = BeamElement::new(&model.elements[3], &model);
    assert!(
        !seg_a.torsion_release[0] && !seg_b.torsion_release[0],
        "ねじれ回転が浮く節点を持つ梁は解放してはならない"
    );
    let k = seg_a.local_stiffness();
    approx::assert_relative_eq!(
        k.get(3, 3),
        seg_a.g * seg_a.j / seg_a.length,
        max_relative = 1e-12
    );
}

#[test]
fn test_girder_torsion_mode_keep_retains_torsion() {
    let mut model = torsion_test_model(false);
    model.girder_torsion = sepika_core::model::GirderTorsionMode::Keep;
    let beam = BeamElement::new(&model.elements[2], &model);
    assert!(!beam.torsion_release[0]);
    let k = beam.local_stiffness();
    approx::assert_relative_eq!(
        k.get(3, 3),
        beam.g * beam.j / beam.length,
        max_relative = 1e-12
    );
}

#[test]
fn test_pinned_ends_without_torsion_keep_finite_stiffness() {
    let mut beam = make_test_beam();
    beam.end_cond = [EndCondition::Pinned, EndCondition::Pinned];
    let k = beam.local_stiffness();
    for i in 0..12 {
        for j in 0..12 {
            assert!(
                k.get(i, j).is_finite(),
                "両端ピン・J=0 の局所剛性 K[{i}][{j}] が有限でない: {}",
                k.get(i, j)
            );
        }
    }
    assert_eq!(k.get(3, 3), 0.0);
}

#[test]
#[should_panic(expected = "端部解放剛性を縮約できません")]
fn beamはkbb特異時に明示失敗する() {
    let mut beam = make_test_beam();
    beam.e = 0.0;
    beam.end_cond = [EndCondition::Pinned, EndCondition::Fixed];
    beam.local_stiffness();
}

/// 剛域の適用条件・重なり処理のテスト用に、柱 2 本＋梁 1 本の門型を作る。
///
/// 節点 0(0,0,0)→1(0,0,3000) と 3(span,0,0)→2(span,0,3000) が柱、1→2 が梁。
/// 梁の両端に柱が付くので、両端の剛域長が算定される。材種は断面ごとに与える
/// 材料の区分で決まる（`sepika_core::structure_kind`）。
fn t_joint_model(
    col_depth: f64,
    beam_depth: f64,
    span: f64,
    col_is_steel: bool,
    beam_is_steel: bool,
) -> Model {
    use sepika_core::ids::{MaterialId, SectionId};

    let mk_mat = |id: u32, steel: bool| Material {
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
        id: MaterialId(id),
        name: String::new(),
        category: if steel {
            MaterialCategory::Steel
        } else {
            MaterialCategory::Concrete
        },
        young: 205000.0,
        poisson: 0.3,
        density: 0.0,
        shear: None,
        fc: None,
        fy: None,
    };
    let mk_sec = |id: u32, depth: f64, mat: u32| Section {
        frame_use: None,
        id: SectionId(id),
        name: String::new(),
        area: 0.0,
        iy: 0.0,
        iz: 0.0,
        j: 0.0,
        depth,
        width: 0.0,
        as_y: 0.0,
        as_z: 0.0,
        floor: None,
        panel_thickness: None,
        thickness: None,
        shape: None,
        material: Some(MaterialId(mat)),
        rebar_material: None,
        shear_rebar_material: None,
        property_basis: Default::default(),
    };
    let mk_node = |id: u32, c: [f64; 3]| Node {
        id: NodeId(id),
        coord: c,
        restraint: Default::default(),
        mass: None,
        story: None,
        support_spring: None,
    };
    let mk_elem = |id: u32, a: u32, b: u32, sec: u32| ElementData {
        id: ElemId(id),
        kind: ElementKind::Beam,
        nodes: smallvec::smallvec![NodeId(a), NodeId(b)],
        section: Some(SectionId(sec)),
        local_axis: LocalAxis {
            ref_vector: [0.0, 0.0, 1.0],
        },
        end_cond: [EndCondition::Fixed, EndCondition::Fixed],
        force_regime: sepika_core::model::ForceRegime::default(),
        rigid_zone: Default::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    };

    Model {
        nodes: vec![
            mk_node(0, [0.0, 0.0, 0.0]),
            mk_node(1, [0.0, 0.0, 3000.0]),
            mk_node(2, [span, 0.0, 3000.0]),
            mk_node(3, [span, 0.0, 0.0]),
        ],
        elements: vec![
            mk_elem(0, 0, 1, 0),
            mk_elem(1, 1, 2, 1),
            mk_elem(2, 3, 2, 0),
        ],
        sections: vec![mk_sec(0, col_depth, 0), mk_sec(1, beam_depth, 1)],
        materials: vec![mk_mat(0, col_is_steel), mk_mat(1, beam_is_steel)],
        ..Default::default()
    }
}

#[test]
fn test_auto_rigid_zone_only_when_all_members_are_rc() {
    use sepika_core::ids::ElemId;

    let all_rc = t_joint_model(600.0, 700.0, 4000.0, false, false);
    let zone = auto_rigid_zones(&all_rc, ElemId(1), &RigidZoneRule::default());
    assert!((zone.length_i - 125.0).abs() < 1e-9, "λ={}", zone.length_i);

    let steel_col = t_joint_model(600.0, 700.0, 4000.0, true, false);
    let zone = auto_rigid_zones(&steel_col, ElemId(1), &RigidZoneRule::default());
    assert_eq!(zone.length_i, 0.0, "S 柱が集まる節点では剛域を設けない");
    assert!(
        (zone.face_i_or_zero() - 300.0).abs() < 1e-9,
        "剛域が 0 でもフェース距離は付く: {}",
        zone.face_i_or_zero()
    );

    let steel_beam = t_joint_model(600.0, 700.0, 4000.0, false, true);
    let zone = auto_rigid_zones(&steel_beam, ElemId(1), &RigidZoneRule::default());
    assert_eq!(zone.length_i, 0.0, "S 梁自身にも剛域を設けない");

    let all_steel = t_joint_model(600.0, 700.0, 4000.0, true, true);
    let zone = auto_rigid_zones(&all_steel, ElemId(1), &RigidZoneRule::default());
    assert_eq!(zone.length_i, 0.0);
}

#[test]
fn test_auto_rigid_zone_clamps_when_zones_overlap() {
    use sepika_core::ids::ElemId;

    let model = t_joint_model(2000.0, 400.0, 1000.0, false, false);
    let zone = auto_rigid_zones(&model, ElemId(1), &RigidZoneRule::default());
    assert!(
        (zone.length_i - 400.0).abs() < 1e-9 && (zone.length_j - 400.0).abs() < 1e-9,
        "λi={} λj={}",
        zone.length_i,
        zone.length_j
    );
    assert!(zone.length_i + zone.length_j < 1000.0);

    let deep = t_joint_model(2000.0, 4000.0, 1000.0, false, false);
    let zone = auto_rigid_zones(&deep, ElemId(1), &RigidZoneRule::default());
    assert_eq!(zone.length_i, 0.0);
    assert_eq!(zone.length_j, 0.0);
}

/// 柱に袖壁が取り付く門型（柱 A の右側だけに壁）。
///
/// 節点 0(0,0,0)–1(0,0,3000) が柱 A、3(4000,0,0)–2(4000,0,3000) が柱 B、
/// 1–2 が梁。壁は柱 A から +X 方向へ 1000 mm 伸びる（節点 4/5 を追加）。
/// 柱・梁・壁ともコンクリート系。
fn portal_with_wing_wall(col_depth: f64, beam_depth: f64, wall_thickness: f64) -> Model {
    use sepika_core::ids::{MaterialId, SectionId};

    let mat = Material {
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
        id: MaterialId(0),
        name: String::new(),
        category: MaterialCategory::Concrete,
        young: 205000.0,
        poisson: 0.3,
        density: 0.0,
        shear: None,
        fc: None,
        fy: None,
    };
    let mk_sec = |id: u32, depth: f64, thickness: Option<f64>| Section {
        frame_use: None,
        id: SectionId(id),
        name: String::new(),
        area: 0.0,
        iy: 0.0,
        iz: 0.0,
        j: 0.0,
        depth,
        width: 0.0,
        as_y: 0.0,
        as_z: 0.0,
        floor: None,
        panel_thickness: None,
        thickness,
        shape: None,
        material: Some(MaterialId(0)),
        rebar_material: None,
        shear_rebar_material: None,
        property_basis: Default::default(),
    };
    let mk_node = |id: u32, c: [f64; 3]| Node {
        id: NodeId(id),
        coord: c,
        restraint: Default::default(),
        mass: None,
        story: None,
        support_spring: None,
    };
    let mk_beam = |id: u32, a: u32, b: u32, sec: u32| ElementData {
        id: ElemId(id),
        kind: ElementKind::Beam,
        nodes: smallvec::smallvec![NodeId(a), NodeId(b)],
        section: Some(SectionId(sec)),
        local_axis: LocalAxis {
            ref_vector: [0.0, 0.0, 1.0],
        },
        end_cond: [EndCondition::Fixed, EndCondition::Fixed],
        force_regime: sepika_core::model::ForceRegime::default(),
        rigid_zone: Default::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    };

    let mut model = Model {
        nodes: vec![
            mk_node(0, [0.0, 0.0, 0.0]),
            mk_node(1, [0.0, 0.0, 3000.0]),
            mk_node(2, [4000.0, 0.0, 3000.0]),
            mk_node(3, [4000.0, 0.0, 0.0]),
            mk_node(4, [1000.0, 0.0, 0.0]),
            mk_node(5, [1000.0, 0.0, 3000.0]),
        ],
        elements: vec![
            mk_beam(0, 0, 1, 0),
            mk_beam(1, 1, 2, 1),
            mk_beam(2, 3, 2, 0),
            ElementData {
                id: ElemId(3),
                kind: ElementKind::Wall,
                nodes: smallvec::smallvec![NodeId(0), NodeId(4), NodeId(5), NodeId(1)],
                section: Some(SectionId(2)),
                local_axis: LocalAxis {
                    ref_vector: [0.0, 0.0, 1.0],
                },
                end_cond: [EndCondition::Fixed, EndCondition::Fixed],
                force_regime: sepika_core::model::ForceRegime::default(),
                rigid_zone: Default::default(),
                end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
                plastic_zone: None,
                spring: None,
            },
        ],
        sections: vec![
            mk_sec(0, col_depth, None),
            mk_sec(1, beam_depth, None),
            mk_sec(2, 0.0, Some(wall_thickness)),
        ],
        materials: vec![mat],
        ..Default::default()
    };
    model.add_enclosed_wall_plate_from_nodes(
        &[NodeId(0), NodeId(4), NodeId(5), NodeId(1)],
        sepika_core::model::WallPlate {
            opening_height_uses_beam_tops: false,
            dl_support: None,
            self_weight_shares: Vec::new(),
            id: sepika_core::ids::WallPlateId(0),
            section: Some(SectionId(2)),
            opening_weight: 0.0,
            openings: vec![],
            loads: vec![],
            slit: Default::default(),
        },
    );
    model
}

#[test]
fn test_auto_rigid_zone_considers_attached_wall() {
    for (thickness, consider_walls, expected_i) in [
        (150.0, true, 325.0),
        (90.0, true, 125.0),
        (150.0, false, 125.0),
    ] {
        let model = portal_with_wing_wall(600.0, 700.0, thickness);
        let zone = auto_rigid_zones(&model, ElemId(1), &RigidZoneRule { consider_walls });
        assert!(
            (zone.length_i - expected_i).abs() < 1e-9,
            "{thickness}/{consider_walls}: {}",
            zone.length_i
        );
        assert!((zone.face_i_or_zero() - 300.0).abs() < 1e-9);
        assert!((zone.length_j - 125.0).abs() < 1e-9);
        assert!((zone.face_j_or_zero() - 300.0).abs() < 1e-9);
    }
}

#[test]
fn euler極限の零ねじりは有限軸曲げ剛性を保つ() {
    let mut beam = make_test_beam();
    beam.g = f64::INFINITY;
    for ends in [[EndCondition::Fixed; 2], [EndCondition::Pinned; 2]] {
        beam.end_cond = ends;
        beam.local_stiffness_cache.take();
        let k = beam.local_stiffness();
        assert!(k.data.iter().all(|x| x.is_finite()));
        assert_eq!(k.get(3, 3), 0.0);
        approx::assert_relative_eq!(k.get(0, 0), beam.e * beam.a / beam.length);
        if ends == [EndCondition::Fixed; 2] {
            approx::assert_relative_eq!(k.get(1, 1), 12.0 * beam.e * beam.iz / beam.length.powi(3));
        } else {
            assert!(k.get(1, 1).abs() < 1e-5);
        }
    }
}

#[test]
fn consistent_mass_reports_singular_end_release_as_a_result_error() {
    use crate::behavior::{ElementBehavior, MassOption};
    let mut beam = make_test_beam();
    beam.e = 0.0;
    beam.end_cond = [EndCondition::Pinned, EndCondition::Fixed];
    let error = beam.try_mass_matrix(MassOption::Consistent).err().unwrap();
    assert!(
        error.contains("部材 ID 0")
            && error.contains("端部解放質量")
            && error.contains("Kbb が特異"),
        "{error}"
    );
}
