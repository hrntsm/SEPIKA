use crate::frame_members::{beam, node};
use sepika_core::ids::{MaterialId, SectionId};
use sepika_core::model::*;
use sepika_core::section_shape::SectionShape;

pub(crate) fn material(name: &str) -> Material {
    Material {
        id: MaterialId(0),
        name: name.into(),
        category: MaterialCategory::Steel,
        young: 205000.0,
        poisson: 0.3,
        density: 7.85e-9,
        shear: None,
        fc: None,
        fy: Some(235.0),
        concrete_class: Default::default(),
        approved_rebar: Default::default(),
        strength_factor: None,
    }
}

pub(crate) fn section() -> Section {
    let mut sec = SectionShape::SteelH {
        height: 400.0,
        width: 200.0,
        web_thick: 10.0,
        flange_thick: 15.0,
        root_r: Some(0.0),
    }
    .to_section(SectionId(0), "H-reference".into());
    sec.frame_use = Some(FrameSectionUse::Girder);
    sec.material = Some(MaterialId(0));
    sec.area = 10000.0;
    sec.property_basis.area = PropertyBasis::Supplied;
    sec.iz = 100_000_000.0;
    sec.iy = 300_000_000.0;
    sec
}

pub(crate) fn model() -> Model {
    let mut column = section();
    column.id = SectionId(1);
    column.frame_use = Some(FrameSectionUse::Column);
    let element = |id, i, j, section| ElementData {
        section: Some(SectionId(section)),
        ..beam(id, i, j)
    };
    Model {
        nodes: vec![
            node(0, [0.0, 0.0, 0.0]),
            node(1, [20000.0, 0.0, 0.0]),
            node(2, [0.0, 0.0, -3000.0]),
            node(3, [20000.0, 0.0, -3000.0]),
        ],
        sections: vec![section(), column],
        materials: vec![material("SS400")],
        elements: vec![
            element(0, 0, 1, 0),
            element(1, 2, 0, 1),
            element(2, 3, 1, 1),
        ],
        ..Default::default()
    }
}
