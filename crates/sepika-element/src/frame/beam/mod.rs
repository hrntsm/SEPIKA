//! 弾性梁要素。

mod attached;
mod behavior;
mod construct;
pub use attached::{rc_attachments, RcAttachedStrip, RcAttachments};
pub(crate) use construct::BeamPropertyError;
mod element;
mod forces;
mod loaded_response;
mod rigid_zone;
mod slit;
pub(crate) mod state;
mod stiffness;
mod stiffness_factors;
pub(crate) use stiffness_factors::end_geometry;
mod torsion;
mod wall_girder;

pub use element::{BeamElement, MemberForces};
pub use rigid_zone::{
    apply_auto_rigid_zones, auto_rigid_zones, recompute_auto_zones, try_apply_auto_rigid_zones,
    RigidZoneRule,
};
pub use stiffness_factors::rc_girder_gross_inertia;
pub use stiffness_factors::{
    continuous_slab_width_mm, rc_beam_slab_strips_at, slab_attachment_candidate, RcBeamSlabStrip,
};
pub use stiffness_factors::{
    is_elastic_wall_girder, stiffness_breakdown, StiffnessBreakdown, WALL_GIRDER_STIFF_FACTOR,
};
pub use wall_girder::{WallGirderBending, WallGirderMomentAxis};

pub use torsion::{i_end_torsion_release, i_end_torsion_release_skip, TorsionReleaseSkip};

pub use construct::{attached_strips, eval_sections_of, AttachedStrip, BeamStiffnessBasis};
pub(crate) use forces::member_forces_from_end_forces;

#[cfg(test)]
mod tests;

#[cfg(test)]
mod torsion_contract_tests;
