//! 線材（梁・柱・ブレース）要素。
pub mod beam;
pub mod concentrated;
pub mod deflection;
pub mod eccentric;
pub mod fiber;
pub mod member_load;
pub mod moment_curve;
pub mod panel_offset;
pub(crate) mod prismatic;
pub mod rigid_arm;
pub(crate) mod section_lookup;
pub(crate) mod shear;
pub(crate) mod shear_capacity;
pub(crate) mod steel_concentrated;
pub(crate) mod steel_shear;
pub mod steel_yield;
pub mod truss;

/// ねじれ解放は曲げ用の半剛接ばねと独立。None は節点と回転を共有する。
pub(crate) fn rotation_spring(
    condition: sepika_core::model::EndCondition,
    release: bool,
) -> Option<f64> {
    use sepika_core::model::EndCondition;
    match condition {
        _ if release => Some(0.0),
        EndCondition::Fixed => None,
        EndCondition::Pinned => Some(0.0),
        EndCondition::SemiRigid { k_theta } => Some(k_theta),
    }
}
