use crate::ids::{ElemId, NodeId};
use crate::{frame_members, Model};

pub(crate) fn push_node(model: &mut Model, x_mm: f64, y_mm: f64, z_mm: f64) -> NodeId {
    let id = NodeId(model.nodes.len() as u32);
    model
        .nodes
        .push(frame_members::node(id.0, [x_mm, y_mm, z_mm]));
    id
}

pub(crate) fn push_line(model: &mut Model, a: NodeId, b: NodeId) -> ElemId {
    let id = ElemId(model.elements.len() as u32);
    model.elements.push(frame_members::beam(id.0, a.0, b.0));
    id
}
