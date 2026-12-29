use sepika_core::ids::{ElemId, NodeId};
use sepika_core::model::{
    ElementData, ElementKind, EndCondition, ForceRegime, LoadCase, LoadCaseKind, LocalAxis,
    MemberLoad, MemberLoadKind, Model, Node,
};
fn mk_node(id: u32, x: f64, y: f64, z: f64) -> Node {
    Node {
        id: NodeId(id),
        coord: [x, y, z],
        restraint: Default::default(),
        mass: None,
        story: None,
        support_spring: None,
    }
}

fn mk_beam(id: u32, i: u32, j: u32, ref_vector: [f64; 3]) -> ElementData {
    ElementData {
        id: ElemId(id),
        kind: ElementKind::Beam,
        nodes: [NodeId(i), NodeId(j)].into_iter().collect(),
        section: None,
        local_axis: LocalAxis { ref_vector },
        end_cond: [EndCondition::Fixed, EndCondition::Fixed],
        force_regime: ForceRegime::default(),
        rigid_zone: Default::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    }
}

pub fn cmq_model(loads: Vec<MemberLoadKind>, reverse: bool, ref_vec: [f64; 3]) -> Model {
    let mut model = Model {
        nodes: vec![mk_node(0, 0.0, 0.0, 0.0), mk_node(1, 1000.0, 0.0, 0.0)],
        elements: vec![mk_beam(0, u32::from(reverse), u32::from(!reverse), ref_vec)],
        load_cases: vec![LoadCase {
            origin: Default::default(),
            id: sepika_core::ids::LoadCaseId(0),
            name: "CMQ fixture".into(),
            kind: LoadCaseKind::Dead,
            nodal: Vec::new(),
            member: loads
                .into_iter()
                .map(|load| MemberLoad::manual(ElemId(0), [0.0, -1.0, 0.0], load))
                .collect(),
        }],
        ..Default::default()
    };
    let mut section =
        sepika_core::model::Section::zero(sepika_core::ids::SectionId(0), "CMQ".into());
    section.frame_use = Some(sepika_core::model::FrameSectionUse::Girder);
    section.area = 1000.0;
    section.iy = 1e7;
    section.iz = 1e7;
    section.j = 1e6;
    section.as_y = 800.0;
    section.as_z = 800.0;
    section.material = Some(sepika_core::ids::MaterialId(0));
    model.sections.push(section);
    model.materials.push(sepika_core::model::Material {
        id: sepika_core::ids::MaterialId(0),
        name: "CMQ".into(),
        category: sepika_core::model::MaterialCategory::Steel,
        young: 205000.0,
        poisson: 0.3,
        density: 0.0,
        shear: None,
        fc: None,
        fy: None,
        concrete_class: Default::default(),
        approved_rebar: Default::default(),
        strength_factor: None,
    });
    model.elements[0].section = Some(sepika_core::ids::SectionId(0));
    model
}
