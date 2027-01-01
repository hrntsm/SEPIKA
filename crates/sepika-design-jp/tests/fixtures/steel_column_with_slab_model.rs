use sepika_core::ids::{ElemId, MaterialId, NodeId, SectionId};
use sepika_core::model::{GirderSlabSetting, Model, SlabAttachment};

#[path = "rc_joint_model.rs"]
mod rc_joint;

pub fn connect_girder(model: &mut Model) {
    let mut rc = rc_joint::model();
    for mut material in rc.materials {
        material.id.0 += 1;
        model.materials.push(material);
    }
    let mut section = rc.sections.pop().unwrap();
    section.id = SectionId(1);
    section.material = Some(MaterialId(1));
    section.rebar_material = Some(MaterialId(2));
    section.shear_rebar_material = Some(MaterialId(2));
    model.sections.push(section);
    let mut node = rc.nodes.pop().unwrap();
    node.id = NodeId(2);
    model.nodes.push(node);
    let mut beam = rc.elements.pop().unwrap();
    beam.id = ElemId(1);
    beam.section = Some(SectionId(1));
    beam.nodes = [NodeId(1), NodeId(2)].into_iter().collect();
    model.elements.push(beam);
    model.girder_slabs.push(GirderSlabSetting {
        elem: ElemId(1),
        sides: Some(SlabAttachment::OneSide),
        bending_factor: Some(1.7),
        perimeter: Default::default(),
    });
    model.steel_design_attrs[0].column_lateral_buckling_end_supports =
        model.column_end_supports(&model.elements[0]);
}
