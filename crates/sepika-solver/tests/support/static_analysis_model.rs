pub fn scalar_model(kind: sepika_core::model::ElementKind) -> sepika_core::model::Model {
    use sepika_core::dof::Dof6Mask;
    use sepika_core::ids::{ElemId, LoadCaseId, MaterialId, NodeId, SectionId};
    use sepika_core::model::*;
    let mut section = Section::zero(SectionId(0), "scalar".into());
    section.frame_use = Some(if matches!(kind, ElementKind::Brace) {
        FrameSectionUse::Brace
    } else {
        FrameSectionUse::Column
    });
    section.material = Some(MaterialId(0));
    section.area = 1000.0;
    section.iy = 1e7;
    section.iz = 1e7;
    section.j = 1e6;
    section.as_y = 800.0;
    section.as_z = 800.0;
    section.depth = 100.0;
    section.width = 100.0;
    Model {
        nodes: vec![
            Node {
                id: NodeId(0),
                coord: [0.0; 3],
                restraint: Dof6Mask::FIXED,
                mass: None,
                story: None,
                support_spring: None,
            },
            Node {
                id: NodeId(1),
                coord: [0.0, 0.0, 1000.0],
                restraint: Dof6Mask(0b111011),
                mass: Some([1.0; 6]),
                story: None,
                support_spring: Some([0.0, 0.0, 200000.0, 0.0, 0.0, 0.0]),
            },
        ],
        elements: vec![ElementData {
            id: ElemId(0),
            kind,
            nodes: vec![NodeId(0), NodeId(1)].into(),
            section: Some(SectionId(0)),
            local_axis: LocalAxis {
                ref_vector: [1.0, 0.0, 0.0],
            },
            end_cond: [EndCondition::Fixed; 2],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        }],
        sections: vec![section],
        materials: vec![Material {
            id: MaterialId(0),
            name: "steel".into(),
            category: MaterialCategory::Steel,
            young: 200000.0,
            poisson: 0.3,
            density: 0.0,
            shear: None,
            fc: None,
            fy: Some(235.0),
            approved_rebar: Default::default(),
            strength_factor: None,
            concrete_class: Default::default(),
        }],
        load_cases: vec![LoadCase {
 origin: Default::default(),
            id: LoadCaseId(0),
            name: "scalar".into(),
            kind: LoadCaseKind::Dead,
            nodal: vec![NodalLoad::manual(
                NodeId(1),
                [0.0, 0.0, -1000.0, 0.0, 0.0, 0.0],
            )],
            member: vec![],
        }],
        ..Default::default()
    }
}
