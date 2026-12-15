//! 壁要素のせん断剛性に乗じる開口低減率。

use sepika_core::model::{rc_wall_opening_geometry, ElementData, Model};
use sepika_section::rc_wall_capacity::wall_opening_reduction_stiffness;

pub(crate) fn wall_opening_reduction(data: &ElementData, model: &Model) -> f64 {
    rc_wall_opening_geometry(data, model).map_or(1.0, |opening| {
        wall_opening_reduction_stiffness(opening.r0())
    })
}
