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
pub(crate) mod rc_column;
pub mod rigid_arm;
pub(crate) mod section_lookup;
pub(crate) mod shear;
pub(crate) mod shear_capacity;
pub(crate) mod steel_brace;
pub use steel_brace::{incremental_brace_limits, BraceLimits};
pub(crate) mod steel_concentrated;
pub mod steel_shear;
pub mod steel_yield;
#[cfg(test)]
pub(crate) mod test_support;
pub mod truss;

const STIFFNESS_LENGTH_LIMIT_MM: f64 = 1e-12;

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

/// 内部反復で履歴を更新する要素用。失敗時には反復開始前の試行状態まで戻す。
fn update_with_rollback<T: crate::behavior::ElementBehavior>(
    member: &mut T,
    commit: bool,
    update: impl FnOnce(&mut T) -> Result<(), crate::behavior::ElementUpdateError>,
) -> Result<(), crate::behavior::ElementUpdateError> {
    let before = member.snapshot_state();
    if let Err(reason) = update(member) {
        member.restore_state(before.as_ref());
        return Err(reason);
    }
    if commit {
        member.commit_state();
    }
    Ok(())
}
