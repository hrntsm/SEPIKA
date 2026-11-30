#[allow(dead_code)]
mod frame {
    include!("high_density_steel_model.rs");
}

pub fn one_cubic_metre() -> sepika_core::model::Model {
    use sepika_core::{ids::*, model::*};
    let mut model = frame::steel_frame();
    model.stories.truncate(2);
    let keep = [
        ElemId(0),
        ElemId(1),
        ElemId(4),
        ElemId(6),
        ElemId(7),
        ElemId(8),
    ];
    let mut remap = std::collections::HashMap::new();
    model.elements.retain(|e| keep.contains(&e.id));
    for (index, elem) in model.elements.iter().enumerate() {
        remap.insert(elem.id, ElemId(index as u32));
    }
    model.floor_assignment_regions.regions.truncate(1);
    for edge in &mut model.floor_assignment_regions.regions[0].boundary {
        if let SupportMemberId::Primary(id) = &mut edge.support {
            *id = remap[id];
        }
    }
    model.nodes.truncate(8);
    model.nodes[4] = model.nodes[6].clone();
    model.nodes[5] = model.nodes[7].clone();
    model.nodes.truncate(6);
    for (index, node) in model.nodes.iter_mut().enumerate() {
        node.id = NodeId(index as u32);
    }
    for elem in &mut model.elements {
        for node in &mut elem.nodes {
            if node.0 >= 6 {
                *node = NodeId(node.0 - 2);
            }
        }
    }
    for (index, element) in model.elements.iter_mut().enumerate() {
        element.id = ElemId(index as u32);
    }
    model.materials[0].density = 0.0;
    model.materials[1].category = MaterialCategory::Steel;
    model.materials[1].density = 7.85e-9;
    model.materials[1].fc = None;
    model.sections[2].shape = None;
    model.sections[2].property_basis.area = PropertyBasis::Supplied;
    for node in &mut model.nodes {
        if node.coord[0] != 0.0 {
            node.coord[0] = 5000.0;
        }
    }
    model.load_cases.clear();
    model.slabs.truncate(1);
    model
}
