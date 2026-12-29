//! 二次設計（保有水平耐力計算）。
mod additional_walls;
pub mod adoption;
pub mod ds_group;
pub mod eccentricity;
pub mod eccentricity_analysis;
pub mod holding_capacity;
pub mod holding_ds;
pub mod holding_members;
pub mod member_rank;
mod opening_piers;
pub mod principal_axis;
pub mod rc_column_confirmation;
pub mod rc_column_cutoff;
pub mod rc_column_ds;
pub mod rc_column_ds_bond;
pub mod rc_column_evaluation;
pub mod rc_column_shape;
pub mod steel_ds;
pub mod steel_range;
pub mod stiffness_ratio;
pub mod story_columns;
mod story_eccentricity;
pub mod story_metrics;
pub mod story_rigidity;
pub mod width_thickness;

pub use story_eccentricity::{
    evaluate_story_eccentricity, ReferenceEccentricity, StoryEccentricityEvaluation,
};
