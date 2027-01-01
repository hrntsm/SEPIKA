use sepika_core::ids::ElemId;
use sepika_core::model::{
    ElementData, LoadCase, LoadCaseKind, LocalAxis, MemberLoad, MemberLoadKind, Model,
};

#[path = "../../../sepika-core/tests/support/frame_members.rs"]
mod frame_members;
use frame_members::{beam, node};

pub fn cmq_model(loads: Vec<MemberLoadKind>, reverse: bool, ref_vec: [f64; 3]) -> Model {
    let mut model = Model {
        nodes: vec![node(0, [0.0, 0.0, 0.0]), node(1, [1000.0, 0.0, 0.0])],
        elements: vec![ElementData {
            local_axis: LocalAxis {
                ref_vector: ref_vec,
            },
            ..beam(0, u32::from(reverse), u32::from(!reverse))
        }],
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
