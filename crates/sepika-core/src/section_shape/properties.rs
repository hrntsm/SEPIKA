//! [`SectionShape`] の基本断面性能（A, Zp, Iy, Iz, J, 軸剛性用断面積）。

use super::geometry::{plastic_modulus_strips, rect_torsion_j, tee_centroid};
use super::types::SectionShape;

/// 矩形断面の図心軸まわりの断面二次モーメント \[mm⁴\]。depth は軸に直交する寸法 \[mm\]。
pub fn rectangle_inertia_mm4(width_mm: f64, depth_mm: f64) -> f64 {
    width_mm * depth_mm.powi(3) / 12.0
}

fn channel_inertia_z_mm4(
    hw_mm: f64,
    width_mm: f64,
    web_thick_mm: f64,
    flange_thick_mm: f64,
) -> f64 {
    let a_f_mm2 = width_mm * flange_thick_mm;
    let a_w_mm2 = hw_mm * web_thick_mm;
    let a_total_mm2 = 2.0 * a_f_mm2 + a_w_mm2;
    let z_bar_mm = if a_total_mm2 > 0.0 {
        (2.0 * a_f_mm2 * width_mm / 2.0 + a_w_mm2 * web_thick_mm / 2.0) / a_total_mm2
    } else {
        0.0
    };
    let i_f_mm4 =
        flange_thick_mm * width_mm.powi(3) / 12.0 + a_f_mm2 * (width_mm / 2.0 - z_bar_mm).powi(2);
    let i_w_mm4 =
        hw_mm * web_thick_mm.powi(3) / 12.0 + a_w_mm2 * (web_thick_mm / 2.0 - z_bar_mm).powi(2);
    2.0 * i_f_mm4 + i_w_mm4
}

impl SectionShape {
    /// 断面積 `[mm²]`。算定不能なら panic。入力値の検証には `try_calc_area` を用いる。
    pub fn calc_area(&self) -> f64 {
        self.try_calc_area()
            .unwrap_or_else(|error| panic!("{error}"))
    }

    /// 断面積 `[mm²]`。寸法が不正、または必要な角Rが未知ならエラー。
    pub fn try_calc_area(&self) -> Result<f64, String> {
        self.try_area_and_inertias()
            .map(|(area_mm2, _, _)| area_mm2)
    }

    /// 断面積 `[mm²]` と y・z 軸まわりの断面二次モーメント `[mm⁴]`。角Rの不足・不正はエラー。
    pub(crate) fn try_area_and_inertias(&self) -> Result<(f64, f64, f64), String> {
        use std::f64::consts::PI;

        Ok(match *self {
            Self::SteelH { .. } | Self::SteelBox { .. } => {
                let p = self
                    .rounded_steel_properties()?
                    .ok_or("鋼材の材料領域を解決できません")?;
                (p.area, p.iy, p.iz)
            }
            Self::SteelChannel {
                height,
                width,
                web_thick,
                flange_thick,
            } => {
                let hw_mm = height - 2.0 * flange_thick;
                let area_mm2 = 2.0 * width * flange_thick + hw_mm * web_thick;
                let iy_mm4 = (width * height.powi(3) - (width - web_thick) * hw_mm.powi(3)) / 12.0;
                let iz_mm4 = channel_inertia_z_mm4(hw_mm, width, web_thick, flange_thick);
                (area_mm2, iy_mm4, iz_mm4)
            }
            Self::SteelTee {
                height,
                width,
                web_thick,
                flange_thick,
            } => {
                let y_bar_mm = tee_centroid(height, width, web_thick, flange_thick);
                let a_f_mm2 = width * flange_thick;
                let a_w_mm2 = (height - flange_thick) * web_thick;
                let i_f_mm4 = width * flange_thick.powi(3) / 12.0
                    + a_f_mm2 * (height - flange_thick / 2.0 - y_bar_mm).powi(2);
                let i_w_mm4 = web_thick * (height - flange_thick).powi(3) / 12.0
                    + a_w_mm2 * ((height - flange_thick) / 2.0 - y_bar_mm).powi(2);
                let iz_f_mm4 = flange_thick * width.powi(3) / 12.0;
                let iz_w_mm4 = (height - flange_thick) * web_thick.powi(3) / 12.0;
                (a_f_mm2 + a_w_mm2, i_f_mm4 + i_w_mm4, iz_f_mm4 + iz_w_mm4)
            }
            Self::SteelPipe { outer_dia, thick } => {
                let r_mm = outer_dia / 2.0;
                let ri_mm = r_mm - thick;
                let area_mm2 = PI * (r_mm * r_mm - ri_mm * ri_mm);
                let i_mm4 = PI / 4.0 * (r_mm.powi(4) - ri_mm.powi(4));
                (area_mm2, i_mm4, i_mm4)
            }
            Self::SteelRoundBar { dia } | Self::RcColumnCircle { d: dia, .. } => {
                let i_mm4 = PI * dia.powi(4) / 64.0;
                (PI * dia * dia / 4.0, i_mm4, i_mm4)
            }
            Self::SteelFlatBar { width: b, thick: d }
            | Self::RcBeamRect { b, d, .. }
            | Self::RcColumnRect { b, d, .. } => (
                b * d,
                rectangle_inertia_mm4(b, d),
                rectangle_inertia_mm4(d, b),
            ),
            Self::RcWall { thickness, .. } | Self::RcSlab { thickness } => {
                let i_mm4 = rectangle_inertia_mm4(1000.0, thickness);
                (thickness * 1000.0, i_mm4, i_mm4)
            }
        })
    }

    /// 鉄骨断面の塑性断面係数 Zp `[mm³]`。軸の向きは [`calc_iy`](Self::calc_iy) と同じ。
    /// 対象外の形状は `None`、算定不能なら panic。
    pub fn plastic_modulus_strong(&self) -> Option<f64> {
        self.try_plastic_modulus_strong()
            .unwrap_or_else(|error| panic!("{error}"))
    }

    /// 強軸の塑性断面係数 `[mm³]`。寸法が不正、または必要な角Rが未知ならエラー。
    pub fn try_plastic_modulus_strong(&self) -> Result<Option<f64>, String> {
        Ok(match *self {
            Self::SteelH { .. } | Self::SteelBox { .. } => self
                .rounded_steel_properties()?
                .map(|p| p.plastic_modulus_strong),
            Self::SteelPipe { outer_dia, thick } => {
                Some((outer_dia.powi(3) - (outer_dia - 2.0 * thick).powi(3)) / 6.0)
            }
            Self::SteelRoundBar { dia } => Some(dia.powi(3) / 6.0),
            Self::SteelFlatBar { width, thick } => Some(width * thick * thick / 4.0),
            Self::SteelChannel {
                height,
                width,
                web_thick,
                flange_thick,
            } => Some(plastic_modulus_strips(&[
                (0.0, flange_thick, width),
                (flange_thick, height - flange_thick, web_thick),
                (height - flange_thick, height, width),
            ])),
            Self::SteelTee {
                height,
                width,
                web_thick,
                flange_thick,
            } => Some(plastic_modulus_strips(&[
                (0.0, height - flange_thick, web_thick),
                (height - flange_thick, height, width),
            ])),
            _ => None,
        })
    }

    /// 局所 y 軸まわりの断面二次モーメント `[mm⁴]`。
    /// 算定不能なら panic。入力値の検証には `try_calc_iy` を用いる。
    pub fn calc_iy(&self) -> f64 {
        self.try_calc_iy().unwrap_or_else(|error| panic!("{error}"))
    }

    /// y 軸まわりの断面二次モーメント `[mm⁴]`。寸法が不正、または必要な角Rが未知ならエラー。
    pub fn try_calc_iy(&self) -> Result<f64, String> {
        self.try_area_and_inertias().map(|(_, iy_mm4, _)| iy_mm4)
    }

    /// 局所 z 軸まわりの断面二次モーメント `[mm⁴]`。
    /// 算定不能なら panic。入力値の検証には `try_calc_iz` を用いる。
    pub fn calc_iz(&self) -> f64 {
        self.try_calc_iz().unwrap_or_else(|error| panic!("{error}"))
    }

    /// z 軸まわりの断面二次モーメント `[mm⁴]`。寸法が不正、または必要な角Rが未知ならエラー。
    pub fn try_calc_iz(&self) -> Result<f64, String> {
        self.try_area_and_inertias().map(|(_, _, iz_mm4)| iz_mm4)
    }

    /// ねじり定数 J `[mm⁴]`。算定不能なら panic。入力検証には `try_calc_j` を用いる。
    pub fn calc_j(&self) -> f64 {
        self.try_calc_j().unwrap_or_else(|error| panic!("{error}"))
    }

    /// ねじり定数 J `[mm⁴]`。H は慣用薄肉式、Box は明示角Rの適用域内で算定する。
    /// 不正寸法・Box の未知角R・適用域外・非有限算定値は理由付きエラー。
    pub fn try_calc_j(&self) -> Result<f64, String> {
        self.validate_surface_radius()?;
        if self.has_unequal_box_thickness() {
            return Err("異厚BOXのねじり定数 J は採用式・適用条件が未確認のため未算定です".into());
        }
        let j = match *self {
            Self::SteelBox {
                height,
                width,
                thick,
                horizontal_thick: _,
                corner_r,
            } => {
                let ro = corner_r.ok_or("ねじり定数 J の算定に必要な外角Rが未知です")?;
                if ro == 0.0 {
                    self.rectangular_j()
                } else {
                    if ro < thick {
                        return Err("ねじり定数 J は 0 < 外角R < 板厚では適用外です".into());
                    }
                    if height.min(width) / thick < 10.0 {
                        return Err(
                            "ねじり定数 J の丸角中心線式は min(H, B)/t >= 10 が必要です".into()
                        );
                    }
                    let rm = ro - thick / 2.0;
                    let am = (width - thick) * (height - thick)
                        - (4.0 - std::f64::consts::PI) * rm.powi(2);
                    let pm = 2.0 * (width + height - 2.0 * thick)
                        + (2.0 * std::f64::consts::PI - 8.0) * rm;
                    4.0 * thick * am.powi(2) / pm
                }
            }
            _ => self.rectangular_j(),
        };
        if !j.is_finite() || j <= 0.0 {
            return Err("ねじり定数 J の算定値は有限な正値が必要です".into());
        }
        Ok(j)
    }

    fn rectangular_j(&self) -> f64 {
        match *self {
            SectionShape::SteelH {
                height,
                width,
                web_thick,
                flange_thick,
                ..
            } => {
                (2.0 * width * flange_thick.powi(3) + (height - flange_thick) * web_thick.powi(3))
                    / 3.0
            }
            SectionShape::SteelChannel {
                height,
                width,
                web_thick,
                flange_thick,
            } => {
                (2.0 * width * flange_thick.powi(3)
                    + (height - 2.0 * flange_thick) * web_thick.powi(3))
                    / 3.0
            }
            SectionShape::SteelBox {
                height,
                width,
                thick,
                ..
            } => {
                let a0 = (height - thick) * (width - thick);
                let perim = 2.0 * (height + width - 2.0 * thick);
                4.0 * a0 * a0 * thick / perim
            }
            SectionShape::SteelTee {
                height,
                width,
                web_thick,
                flange_thick,
            } => (width * flange_thick.powi(3) + (height - flange_thick) * web_thick.powi(3)) / 3.0,
            SectionShape::SteelPipe { outer_dia, thick } => {
                let r = outer_dia / 2.0;
                let ri = r - thick;
                std::f64::consts::PI / 2.0 * (r.powi(4) - ri.powi(4))
            }
            SectionShape::SteelFlatBar { width, thick } => rect_torsion_j(width, thick),
            SectionShape::SteelRoundBar { dia } | SectionShape::RcColumnCircle { d: dia, .. } => {
                std::f64::consts::PI * dia.powi(4) / 32.0
            }
            SectionShape::RcBeamRect { b, d, .. } | SectionShape::RcColumnRect { b, d, .. } => {
                rect_torsion_j(b, d)
            }
            SectionShape::RcWall { thickness, .. } | SectionShape::RcSlab { thickness } => {
                1000.0 * thickness.powi(3) / 3.0
            }
        }
    }
}
