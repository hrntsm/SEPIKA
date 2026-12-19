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

/// 入力諸元に対応するダンパーの特性。ばね剛性が正でないときは 0。
pub enum DamperCharacteristic {
    Maxwell { relaxation_s: f64 },
    HystereticBilinear { yield_mm: f64 },
}

impl DamperCharacteristic {
    pub fn from_props(props: &sepika_core::model::DamperProps) -> Self {
        use sepika_core::model::DamperKind;
        let by_stiffness = |value| {
            if props.kd > 0.0 {
                value / props.kd
            } else {
                0.0
            }
        };
        match props.kind {
            DamperKind::Maxwell => Self::Maxwell {
                relaxation_s: by_stiffness(props.c0),
            },
            DamperKind::HystereticBilinear => Self::HystereticBilinear {
                yield_mm: by_stiffness(props.qy),
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::DamperCharacteristic;
    use super::DamperCharacteristic::*;
    use sepika_core::model::{DamperKind, DamperProps};

    #[test]
    fn characteristics_use_input_stiffness_and_fall_back_to_zero() {
        for (kd, tau_s, dy_mm) in [(2000.0, 0.125, 3.0), (0.0, 0.0, 0.0), (-1.0, 0.0, 0.0)] {
            let mut props = DamperProps {
                kind: DamperKind::Maxwell,
                kd,
                c0: 250.0,
                qy: 6000.0,
                ..Default::default()
            };
            assert!(
                matches!(DamperCharacteristic::from_props(&props), Maxwell { relaxation_s } if relaxation_s == tau_s)
            );
            props.kind = DamperKind::HystereticBilinear;
            assert!(
                matches!(DamperCharacteristic::from_props(&props), HystereticBilinear { yield_mm } if yield_mm == dy_mm)
            );
        }
    }
}
