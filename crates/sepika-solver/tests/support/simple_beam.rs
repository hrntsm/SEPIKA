use crate::frame_members::{beam, node};
use sepika_core::dof::Dof6Mask;
use sepika_core::ids::{LoadCaseId, MaterialId, SectionId};
use sepika_core::model::{
    ElementData, FrameSectionUse, LoadCase, Material, MaterialCategory, MemberLoad, Model, Node,
    Section,
};

/// i 端はピンとねじり拘束、j 端はローラーの単純梁。長さは mm。
pub(super) fn ss_beam(length_mm: f64, member: Vec<MemberLoad>) -> Model {
    Model {
        nodes: vec![
            Node {
                restraint: Dof6Mask(0b001111),
                ..node(0, [0.0; 3])
            },
            Node {
                restraint: Dof6Mask(0b000110),
                ..node(1, [length_mm, 0.0, 0.0])
            },
        ],
        elements: vec![ElementData {
            section: Some(SectionId(0)),
            ..beam(0, 0, 1)
        }],
        sections: vec![Section {
            frame_use: Some(FrameSectionUse::Girder),
            id: SectionId(0),
            name: "s".into(),
            area: 1000.0,
            iy: 1.0e7,
            iz: 1.0e7,
            j: 1.0e6,
            depth: 200.0,
            width: 100.0,
            as_y: 800.0,
            as_z: 800.0,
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
            name: "m".into(),
            category: MaterialCategory::Steel,
            young: 205000.0,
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
            name: "lc".into(),
            nodal: vec![],
            member,
        }],
        ..Default::default()
    }
}
