use crate::frame_members::{beam, node};
use sepika_core::dof::Dof6Mask;
use sepika_core::ids::{MaterialId, SectionId};
use sepika_core::model::{ElementData, Material, MaterialCategory, Model, Node, Section};

pub(super) const FREE_UX: Dof6Mask = Dof6Mask(0b111110);

/// 一端固定で Ux のみ自由な質点を、剛性 1000 N/mm の軸ばねで順に結ぶ。
pub(super) fn axial_spring_chain(masses_n_s2_per_mm: &[f64]) -> Model {
    let mut nodes = vec![Node {
        restraint: Dof6Mask::FIXED,
        ..node(0, [0.; 3])
    }];
    let mut elements = Vec::new();
    for (i, &mass) in masses_n_s2_per_mm.iter().enumerate() {
        let id = i as u32 + 1;
        nodes.push(Node {
            restraint: FREE_UX,
            mass: Some([mass, 0., 0., 0., 0., 0.]),
            ..node(id, [1000. * f64::from(id), 0., 0.])
        });
        elements.push(ElementData {
            section: Some(SectionId(0)),
            ..beam(id, id - 1, id)
        });
    }
    Model {
        nodes,
        elements,
        sections: vec![Section {
            frame_use: Some(sepika_core::model::FrameSectionUse::Girder),
            id: SectionId(0),
            name: "spring".into(),
            area: 1.0,
            iy: 1.0,
            iz: 1.0,
            j: 1.0,
            depth: 1.0,
            width: 1.0,
            as_y: 1.0,
            as_z: 1.0,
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
            young: 1_000_000.0,
            poisson: 0.0,
            density: 0.0,
            shear: None,
            fc: None,
            fy: None,
        }],
        ..Default::default()
    }
}
