use super::beam::BeamElement;
use crate::frame_members::{beam, node};
use crate::transform::LocalFrame;
use sepika_core::ids::{ElemId, MaterialId, NodeId, SectionId};
use sepika_core::model::{
    ElementData, ElementKind, EndCondition, Material, MaterialCategory, Model, RigidZone, Section,
    SectionMassProperties,
};

pub(super) fn make_test_beam() -> BeamElement {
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

/// 原点から指定座標 [mm] までの両端ピンの鋼ブレース。断面積 2,000 mm²。
pub(crate) fn brace_model(end_mm: [f64; 3]) -> (Model, ElementData) {
    let model = Model {
        nodes: vec![node(0, [0.0; 3]), node(1, end_mm)],
        sections: vec![Section {
            frame_use: None,
            id: SectionId(0),
            name: "brace".to_string(),
            area: 2000.0,
            iy: 5.0e6,
            iz: 5.0e6,
            j: 0.0,
            depth: 100.0,
            width: 100.0,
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
        }],
        materials: vec![Material {
            approved_rebar: Default::default(),
            strength_factor: None,
            concrete_class: Default::default(),
            id: MaterialId(0),
            name: "steel".to_string(),
            category: MaterialCategory::Steel,
            young: 205000.0,
            poisson: 0.3,
            density: 7.85e-9,
            shear: None,
            fc: None,
            fy: Some(235.0),
        }],
        ..Default::default()
    };
    let member = ElementData {
        kind: ElementKind::Brace,
        section: Some(SectionId(0)),
        end_cond: [EndCondition::Pinned; 2],
        ..beam(0, 0, 1)
    };
    (model, member)
}
