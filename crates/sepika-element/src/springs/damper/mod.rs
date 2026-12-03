//! 制振ダンパー要素（制振部材の力学モデル。マクスウェル要素・弾塑性バイリニア）。
//!
//! - [`MaxwellDamperElement`] —     マクスウェル型ダンパー要素（`maxwell`）
//! - [`HystereticDamperElement`] — 履歴型（弾塑性バイリニア）ダンパー要素（`hysteretic`）

use crate::behavior::{LocalMat, LocalVec};
use crate::transform::LocalFrame;
use smallvec::SmallVec;

mod hysteretic;
mod maxwell;

pub use hysteretic::HystereticDamperElement;
pub use maxwell::MaxwellDamperElement;

fn global_axial_stiffness(axis: &LocalFrame, axial_stiffness: f64) -> LocalMat {
    let mut local = LocalMat::zeros(12);
    local.set(0, 0, axial_stiffness);
    local.set(6, 6, axial_stiffness);
    local.set(0, 6, -axial_stiffness);
    local.set(6, 0, -axial_stiffness);
    axis.to_global(&local)
}

fn global_axial_force(axis: &LocalFrame, axial_force: f64) -> LocalVec {
    let mut force = LocalVec {
        data: SmallVec::from_elem(0.0, 12),
    };
    for (i, component) in axis.rot[0].into_iter().enumerate() {
        force.data[i] = -axial_force * component;
        force.data[6 + i] = axial_force * component;
    }
    force
}

fn axial_increment(axis: &LocalFrame, du: &LocalVec) -> f64 {
    let global = std::array::from_fn(|i| du.data[i]);
    let local = axis.rotate_to_local(&global);
    local[6] - local[0]
}
