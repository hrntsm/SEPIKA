#[allow(dead_code)]
mod seismic {
    include!("seismic_freshness_model.rs");
}

pub fn steel_frame() -> sepika_core::model::Model {
    use sepika_core::model::{MaterialCategory, PropertyBasis};
    let mut model = seismic::two_storeys_with_weightless_steel_girders();
    let mut border = model.sections[1].clone();
    border.id = model.sections[3].id;
    border.name = model.sections[3].name.clone();
    model.sections[3] = border;
    model.sections[1].material = Some(sepika_core::ids::MaterialId(0));
    model.sections[1].area = 120000.0;
    model.panel_zone = sepika_core::model::PanelZoneMode::None;
    model.materials[0].category = MaterialCategory::Steel;
    model.materials[0].name = "SN400B".into();
    model.materials[0].density = 7.85e-9;
    model.materials[0].young = 205000.0;
    model.materials[0].fc = None;
    model.materials[0].fy = Some(235.0);
    for section in &mut model.sections[..2] {
        if section.frame_use != Some(sepika_core::model::FrameSectionUse::Girder) {
            section.shape = None;
        }
        section.property_basis.area = PropertyBasis::Supplied;
        section.property_basis.j = PropertyBasis::Supplied;
        section.rebar_material = None;
        section.shear_rebar_material = None;
    }
    model
}
