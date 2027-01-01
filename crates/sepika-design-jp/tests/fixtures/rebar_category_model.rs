#[path = "rc_beam_asymmetric_model.rs"]
pub(super) mod rc_beam;
#[path = "rc_column_axial_boundary_model.rs"]
pub(super) mod rc_column;
#[path = "rc_column_strength.rs"]
pub(super) mod rc_column_strength;
#[path = "rc_standard_beam_model.rs"]
pub(super) mod rc_standard_beam;
#[path = "rc_transversely_supported_column_model.rs"]
pub(super) mod supported_column;

use sepika_core::dof::Dof6Mask;
use sepika_core::model::{default_combinations, default_load_cases, Model};

pub(super) fn rectangular_members(beam: Model) -> [(Model, &'static str); 2] {
    [(beam, "RC梁"), (supported_column::model(false), "RC柱")]
}

pub(super) fn rc_members(beam: Model) -> [(Model, &'static str); 3] {
    let [beam, column] = rectangular_members(beam);
    [beam, column, (supported_column::model(true), "RC柱")]
}

pub(super) fn set_ultimate_input(model: &mut Model) {
    model.load_cases = default_load_cases();
    model.combinations = default_combinations();
    model.ultimate_gravity_combination = Some(0);
    model.nodes[1].restraint = Dof6Mask::FIXED;
    model.elements[0].rigid_zone.face_i = Some(0.0);
    model.elements[0].rigid_zone.face_j = Some(0.0);
}
