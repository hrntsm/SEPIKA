use sepika_core::ids::{ElemId, MaterialId, NodeId, SectionId};
use sepika_core::model::{
    ElementData, ElementKind, EndCondition, ForceRegime, LocalAxis, Material, MaterialCategory,
    Model, Node, RigidZone,
};
use sepika_core::section_shape::{
    BeamStirrup, RcBeamRebar, RcRectColumnRebar, RectColumnHoop, SectionShape,
};
use sepika_core::standard_material::standard_material_properties;
use sepika_design_jp::quantity::{try_compute_quantity_takeoff, MemberCategory};

fn model() -> Model {
    let beam = SectionShape::RcBeamRect {
        b: 300.0,
        d: 600.0,
        rebar: RcBeamRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(25.0),
            top: vec![4],
            bottom: vec![4],
            cover: 40.0,
            stirrup: BeamStirrup {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 200.0,
                legs: 2,
            },
        },
    };
    let column = SectionShape::RcColumnRect {
        b: 700.0,
        d: 700.0,
        rebar: RcRectColumnRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(25.0),
            x: vec![4],
            y: vec![4],
            cover: 40.0,
            hoop: RectColumnHoop {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(13.0),
                pitch: 100.0,
                legs_x: 2,
                legs_y: 2,
            },
        },
    };
    let beam_faces = RigidZone {
        face_i: Some(350.0),
        face_j: Some(350.0),
        ..Default::default()
    };
    Model {
        nodes: [
            [0.0, 0.0, 0.0],
            [6700.0, 0.0, 0.0],
            [0.0, 0.0, 3500.0],
            [6700.0, 0.0, 3500.0],
        ]
        .into_iter()
        .enumerate()
        .map(|(i, coord)| Node {
            id: NodeId(i as u32),
            coord,
            restraint: Default::default(),
            mass: None,
            story: None,
            support_spring: None,
        })
        .collect(),
        elements: [
            ([0, 2], SectionId(1), [1.0, 0.0, 0.0], RigidZone::default()),
            ([1, 3], SectionId(1), [1.0, 0.0, 0.0], RigidZone::default()),
            ([2, 3], SectionId(0), [0.0, 0.0, 1.0], beam_faces),
            ([0, 1], SectionId(0), [0.0, 0.0, 1.0], beam_faces),
        ]
        .into_iter()
        .enumerate()
        .map(
            |(i, (nodes, section, ref_vector, rigid_zone))| ElementData {
                id: ElemId(i as u32),
                kind: ElementKind::Beam,
                nodes: nodes.map(NodeId).into_iter().collect(),
                section: Some(section),
                local_axis: LocalAxis { ref_vector },
                end_cond: [EndCondition::Fixed; 2],
                force_regime: ForceRegime::default(),
                rigid_zone,
                end_offsets_mm: [[0.0; 3]; 2],
                plastic_zone: None,
                spring: None,
            },
        )
        .collect(),
        sections: [(beam, "G"), (column, "C")]
            .into_iter()
            .enumerate()
            .map(|(i, (shape, name))| {
                let mut section = shape.to_section(SectionId(i as u32), name.into());
                section.frame_use = section.rc_frame_use();
                section.material = Some(MaterialId(0));
                section.rebar_material = Some(MaterialId(1));
                section.shear_rebar_material = Some(MaterialId(1));
                section
            })
            .collect(),
        materials: [
            ("Fc24", MaterialCategory::Concrete),
            ("SD345", MaterialCategory::Rebar),
        ]
        .into_iter()
        .enumerate()
        .map(|(i, (name, category))| {
            let properties = standard_material_properties(name).unwrap();
            Material {
                id: MaterialId(i as u32),
                name: name.into(),
                category,
                young: properties.young,
                poisson: properties.poisson,
                density: properties.density,
                shear: None,
                fc: properties.fc,
                fy: properties.fy,
                concrete_class: Default::default(),
                strength_factor: None,
            }
        })
        .collect(),
        ..Default::default()
    }
}

#[test]
fn equal_sections_use_two_sides_for_girders_and_one_for_foundation_girders() {
    let quantities = try_compute_quantity_takeoff(&model(), &Default::default()).unwrap();
    let girder = quantities
        .items
        .iter()
        .find(|item| item.category == MemberCategory::Girder)
        .unwrap();
    let foundation = quantities
        .items
        .iter()
        .find(|item| item.category == MemberCategory::FoundationGirder)
        .unwrap();
    assert!((girder.formwork_m2 - 9.0).abs() < 1e-9, "{girder:?}");
    assert!(
        (foundation.formwork_m2 - 5.4).abs() < 1e-9,
        "{foundation:?}"
    );
}
