use super::*;
use sepika_core::ids::{WallPlateId, WallRegionId};
use sepika_core::model::{MaterialCategory, Model, PropertyBasis, WallPlate, WallRegion};
use sepika_core::section_shape::{
    BeamStirrup, RcBeamRebar, RcRectColumnRebar, RectColumnHoop, SectionShape,
};

include!("../../../sepika-app/tests/support/wall_material_fixtures.rs");

#[test]
fn 壁版の断面候補は鋼材主材料を除外する() {
    use crate::tables::wall_plates::wall_section_selectable;

    let steel = portal_with_wall_plate();
    assert!(!wall_section_selectable(&steel, &steel.sections[2]));
    let mut rc = rc_wall_model();
    assert!(wall_section_selectable(&rc, &rc.sections[2]));
    let embedded = steel.materials[0].clone();
    let id = MaterialId(rc.materials.len() as u32);
    rc.materials
        .push(sepika_core::model::Material { id, ..embedded });
    assert!(wall_section_selectable(&rc, &rc.sections[2]));
}
