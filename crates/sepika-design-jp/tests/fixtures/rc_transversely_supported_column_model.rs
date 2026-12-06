use sepika_core::dof::Dof;
use sepika_core::model::Model;

pub fn model(circle: bool) -> Model {
    let mut model = super::rc_column::column_model(circle, 0.0);
    for node in &mut model.nodes {
        node.restraint.set_fixed(Dof::Ux);
        node.restraint.set_fixed(Dof::Uy);
    }
    model
}
