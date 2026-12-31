//! パラメトリック断面形状 [`SectionShape`] と派生断面性能。
//!
//! 責務ごとにサブモジュールへ分割している。
//!
//! - `types` — 型定義（RcBeamRebar, RcRectColumnRebar, RcCircleColumnRebar, RebarPoint, SectionShape, one_bar_area）
//! - `constants` — 材料・換算定数
//! - `material` — 材料換算関数（Ec, 壁せん断形状係数）
//! - `geometry` — 断面幾何量のヘルパ
//! - `properties` — 基本断面性能（A, Iy, Iz, J, ...）
//! - `builder` — Section 生成
//! - `label` — 形状と寸法の表記（`H-500x250x9x16` 等）

mod builder;
mod constants;
pub mod face_geometry;
mod geometry;
mod label;
mod material;
mod properties;
pub use properties::rectangle_inertia_mm4;
mod rebar_size;
mod rounded;
mod shear;
mod steel_shear;
pub use steel_shear::STEEL_SHEAR_POISSON;
mod surface;
mod types;

#[cfg(test)]
mod tests;

pub use constants::{E_STEEL, KAPPA_RC};
pub use material::{
    concrete_young_modulus, concrete_young_modulus_gamma, wall_shear_shape_factor_isection,
};
pub use rebar_size::{RebarSize, StandardRebar};
pub use rounded::{RoundedRectangle, RoundedSectionProperties};
pub use shear::{
    material_strip_section_properties, strip_section_properties,
    wall_rectangular_section_properties, MaterialSectionStrip, MaterialStripSectionProperties,
    StripSectionProperties,
};
pub use types::{
    one_bar_area, BeamStirrup, CircleColumnHoop, CircleColumnHoopKind, RcBeamRebar,
    RcCircleColumnRebar, RcRectColumnRebar, RebarPoint, RectColumnHoop, SectionShape, WallBar,
    WallBars,
};
