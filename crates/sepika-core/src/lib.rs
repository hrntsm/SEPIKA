#[cfg(test)]
extern crate self as sepika_core;
#[cfg(test)]
#[path = "../tests/support/frame_members.rs"]
mod frame_members;
#[cfg(test)]
#[path = "../tests/support/grid_model.rs"]
mod grid_model;
#[cfg(test)]
#[path = "../tests/support/panel_joint_model.rs"]
mod panel_joint_model;
#[cfg(test)]
#[path = "../tests/support/rc_rebar_model.rs"]
mod rc_rebar_model;

pub mod adjacency;
pub mod axis_gen;
pub mod dof;
pub mod error;
pub mod face_distance;
pub mod frame;
pub mod frame_gen;
pub mod geom;
pub mod ids;
/// 標準荷重組合せの生成と長短期の判別。
pub mod load_combo;
pub mod material_grade;
pub mod model;
pub mod panel_zone;
pub mod rc_rebar_geom;
pub mod region_gen;
pub mod region_rebuild;
pub mod result_contract;
pub mod section_shape;
pub mod steel_beam_bracing;
pub mod structure_kind;
pub mod units;
pub mod wall_region_rebuild;

pub use dof::*;
pub use error::*;
pub use ids::*;
pub use model::*;

pub mod standard_material;

pub mod wall_expand;

pub mod diagnostic;
