use super::*;
use sepika_core::ids::{WallPlateId, WallRegionId};
use sepika_core::model::{MaterialCategory, Model, PropertyBasis, WallPlate, WallRegion};
use sepika_core::section_shape::{
    BeamStirrup, RcBeamRebar, RcRectColumnRebar, RectColumnHoop, SectionShape,
};

include!("../../../sepika-app/tests/support/wall_material_fixtures.rs");

pub(super) fn rc_wall_model() -> Model {
    let mut model = portal_with_wall_plate();
    model.panel_zone = sepika_core::model::PanelZoneMode::None;
    model.materials.truncate(1);
    let concrete = &mut model.materials[0];
    concrete.name = "Fc24".into();
    concrete.category = MaterialCategory::Concrete;
    concrete.fc = Some(24.0);
    concrete.fy = None;
    concrete.young = 23000.0;
    concrete.poisson = 0.2;
    concrete.density = 2.4e-9;
    concrete.shear = None;
    let mut vertical = concrete.clone();
    vertical.id = MaterialId(1);
    vertical.name = "SD345".into();
    vertical.category = MaterialCategory::Rebar;
    vertical.fc = None;
    vertical.fy = Some(345.0);
    vertical.young = 205000.0;
    vertical.strength_factor = Some(1.0);
    let mut horizontal = vertical.clone();
    horizontal.id = MaterialId(2);
    horizontal.name = "SD295A".into();
    horizontal.fy = Some(295.0);
    model.materials.extend([vertical, horizontal]);
    let column = SectionShape::RcColumnRect {
        b: 600.0,
        d: 600.0,
        rebar: RcRectColumnRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
            x: vec![8],
            y: vec![8],
            cover: 50.0,
            hoop: RectColumnHoop {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs_x: 2,
                legs_y: 2,
            },
        },
    };
    let beam = SectionShape::RcBeamRect {
        b: 600.0,
        d: 600.0,
        rebar: RcBeamRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
            top: vec![8],
            bottom: vec![8],
            cover: 50.0,
            stirrup: BeamStirrup {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs: 2,
            },
        },
    };
    for (index, old) in model.sections.iter_mut().enumerate().take(3) {
        let shape = match index {
            0 => column.clone(),
            1 => beam.clone(),
            _ => SectionShape::RcWall {
                thickness: 200.0,
                ps: 0.0025,
                pwh_ratio: Some(0.006),
                pwv_ratio: Some(0.002),
            },
        };
        let mut section = shape.to_section(old.id, old.name.clone());
        section.frame_use = old.frame_use;
        section.material = Some(MaterialId(0));
        section.rebar_material = Some(MaterialId(1));
        section.shear_rebar_material = Some(MaterialId(2));
        *old = section;
    }
    for element in &mut model.elements {
        element.force_regime = sepika_core::model::ForceRegime::Fiber;
    }
    model
}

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
