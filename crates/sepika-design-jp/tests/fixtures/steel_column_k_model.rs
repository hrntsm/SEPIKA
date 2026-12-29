use sepika_core::dof::{Dof, Dof6Mask};
use sepika_core::ids::{ElemId, LoadCaseId, MaterialId, NodeId, SectionId};
use sepika_core::model::*;
use sepika_core::section_shape::SectionShape;

pub fn portal(beam_i_ratio: f64) -> Model {
    let mut model = Model::default();
    model.materials.push(Material {
        id: MaterialId(0),
        name: "SS400".into(),
        category: MaterialCategory::Steel,
        young: 205000.0,
        poisson: 0.3,
        density: 7.85e-9,
        shear: None,
        fc: None,
        fy: Some(235.0),
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
    });
    for (id, usage, i_ratio) in [
        (0, FrameSectionUse::Column, 1.0),
        (1, FrameSectionUse::Girder, beam_i_ratio),
    ] {
        // 平面内せん断を検定できる断面とし、釣合い計算の微小なせん断残差が座屈長さの検証を妨げないようにする。
        let mut section = SectionShape::SteelH {
            height: 400.0,
            width: 600.0,
            web_thick: 10.0,
            flange_thick: 20.0,
            root_r: Some(0.0),
        }
        .to_section(SectionId(id), "H-400x600x10x20".into());
        section.material = Some(MaterialId(0));
        section.frame_use = Some(usage);
        section.iy *= i_ratio;
        section.iz *= i_ratio;
        model.sections.push(section);
    }
    for (id, coord) in [
        (0, [0.0, 0.0, 0.0]),
        (1, [3000.0, 0.0, 0.0]),
        (2, [0.0, 0.0, 3000.0]),
        (3, [3000.0, 0.0, 3000.0]),
    ] {
        let mut restraint = if id < 2 {
            Dof6Mask::PINNED
        } else {
            Dof6Mask::FREE
        };
        for dof in [Dof::Uy, Dof::Rx, Dof::Rz] {
            restraint.set_fixed(dof);
        }
        model.nodes.push(Node {
            id: NodeId(id),
            coord,
            restraint,
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    for (id, ends) in [(0, [0, 2]), (1, [1, 3]), (2, [2, 3])] {
        model.elements.push(ElementData {
            id: ElemId(id),
            kind: ElementKind::Beam,
            nodes: ends.into_iter().map(NodeId).collect(),
            section: Some(SectionId(if id == 2 { 1 } else { 0 })),
            local_axis: LocalAxis {
                ref_vector: if id == 2 {
                    [0.0, 0.0, 1.0]
                } else {
                    [1.0, 0.0, 0.0]
                },
            },
            end_cond: [EndCondition::Fixed; 2],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0; 3]; 2],
            plastic_zone: None,
            spring: None,
        });
    }
    model.load_cases.push(LoadCase {
        origin: Default::default(),
        id: LoadCaseId(0),
        name: "柱頭鉛直荷重".into(),
        kind: LoadCaseKind::Dead,
        nodal: [2, 3]
            .into_iter()
            .map(|id| NodalLoad::manual(NodeId(id), [0.0, 0.0, -4_057_200.0, 0.0, 0.0, 0.0]))
            .collect(),
        member: vec![],
    });
    for id in 0..2 {
        model.steel_design_attrs.push(SteelDesignAttr {
            elem: ElemId(id),
            lb_direct: None,
            lateral_brace_count: None,
            column_lateral_buckling_end_supports: None,
            lk_y_direct: None,
            lk_z_direct: Some(3000.0),
            shear_areas_mm2: [None; 2],
        });
    }
    model
}
