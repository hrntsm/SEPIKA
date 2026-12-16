//! [`SectionShape`] の基本断面性能（A, Zp, Iy, Iz, J, 軸剛性用断面積）。

use super::geometry::{angle_centroid, plastic_modulus_strips, rect_torsion_j, tee_centroid};
use super::types::SectionShape;

/// 矩形断面の図心軸まわりの断面二次モーメント [mm⁴]。depth は軸に直交する寸法 [mm]。
pub fn rectangle_inertia_mm4(width_mm: f64, depth_mm: f64) -> f64 {
    width_mm * depth_mm.powi(3) / 12.0
}

impl SectionShape {
    /// 断面積 `[mm²]`。算定不能なら panic。入力値の検証には `try_calc_area` を用いる。
    pub fn calc_area(&self) -> f64 {
        self.try_calc_area()
            .unwrap_or_else(|error| panic!("{error}"))
    }

    /// 断面積 `[mm²]`。寸法が不正、または必要な角Rが未知ならエラー。
    pub fn try_calc_area(&self) -> Result<f64, String> {
        Ok(match self.rounded_steel_properties()? {
            Some(p) => p.area,
            None => self.rectangular_area(),
        })
    }

    fn rectangular_area(&self) -> f64 {
        match *self {
            SectionShape::SteelH {
                height,
                width,
                web_thick,
                flange_thick,
                ..
            }
            | SectionShape::SteelChannel {
                height,
                width,
                web_thick,
                flange_thick,
            } => 2.0 * width * flange_thick + (height - 2.0 * flange_thick) * web_thick,
            SectionShape::SteelBox {
                height,
                width,
                thick,
                ..
            } => width * height - (width - 2.0 * thick) * (height - 2.0 * thick),
            SectionShape::SteelAngle {
                leg_a,
                leg_b,
                thick,
            } => thick * (leg_a + leg_b - thick),
            SectionShape::SteelTee {
                height,
                width,
                web_thick,
                flange_thick,
            } => width * flange_thick + (height - flange_thick) * web_thick,
            SectionShape::SteelPipe { outer_dia, thick } => {
                let r = outer_dia / 2.0;
                let ri = r - thick;
                std::f64::consts::PI * (r * r - ri * ri)
            }
            SectionShape::SteelFlatBar { width, thick } => width * thick,
            SectionShape::SteelRoundBar { dia } | SectionShape::RcColumnCircle { d: dia, .. } => {
                std::f64::consts::PI * dia * dia / 4.0
            }
            SectionShape::RcBeamRect { b, d, .. } | SectionShape::RcColumnRect { b, d, .. } => {
                b * d
            }
            SectionShape::RcWall { thickness, .. } | SectionShape::RcSlab { thickness } => {
                thickness * 1000.0
            }
        }
    }

    /// 鉄骨断面の塑性断面係数 Zp `[mm³]`（強軸）。RC・不明形状は `None`
    /// を返す（鉄骨梁の全塑性モーメント Mp=Zp·σy の算定に用いる。材料力学）。
    ///
    /// H・箱・パイプ・中実丸鋼は閉形式、それ以外は矩形分解から等面積軸まわりで
    /// 積分する（`plastic_modulus_strips`）。軸は [`calc_iy`](Self::calc_iy) と
    /// **同一**（山形鋼は図心を通る幾何軸で、主軸ではない。Ze と軸を揃えるため
    /// 意図的にこの定義を採る。主軸まわりで扱うには断面相乗モーメント Iyz を
    /// 断面データに持たせて二軸連成を解く必要がある）。
    pub fn plastic_modulus_strong(&self) -> Option<f64> {
        self.try_plastic_modulus_strong()
            .unwrap_or_else(|error| panic!("{error}"))
    }

    /// 強軸の塑性断面係数 `[mm³]`。寸法が不正、または必要な角Rが未知ならエラー。
    pub fn try_plastic_modulus_strong(&self) -> Result<Option<f64>, String> {
        Ok(match self.rounded_steel_properties()? {
            Some(p) if matches!(self, Self::SteelH { .. } | Self::SteelBox { .. }) => {
                Some(p.plastic_modulus_strong)
            }
            _ => self.rectangular_plastic_modulus_strong(),
        })
    }

    fn rectangular_plastic_modulus_strong(&self) -> Option<f64> {
        match *self {
            SectionShape::SteelH {
                height,
                width,
                web_thick,
                flange_thick,
                ..
            } => Some(
                width * flange_thick * (height - flange_thick)
                    + web_thick * (height - 2.0 * flange_thick).powi(2) / 4.0,
            ),
            SectionShape::SteelBox {
                height,
                width,
                thick,
                ..
            } => Some(
                width * height * height / 4.0
                    - (width - 2.0 * thick) * (height - 2.0 * thick).powi(2) / 4.0,
            ),
            SectionShape::SteelPipe { outer_dia, thick } => {
                Some((outer_dia.powi(3) - (outer_dia - 2.0 * thick).powi(3)) / 6.0)
            }
            SectionShape::SteelRoundBar { dia } => Some(dia.powi(3) / 6.0),
            SectionShape::SteelFlatBar { width, thick } => Some(width * thick * thick / 4.0),
            SectionShape::SteelChannel {
                height,
                width,
                web_thick,
                flange_thick,
            } => Some(plastic_modulus_strips(&[
                (0.0, flange_thick, width),
                (flange_thick, height - flange_thick, web_thick),
                (height - flange_thick, height, width),
            ])),
            SectionShape::SteelTee {
                height,
                width,
                web_thick,
                flange_thick,
            } => Some(plastic_modulus_strips(&[
                (0.0, height - flange_thick, web_thick),
                (height - flange_thick, height, width),
            ])),
            SectionShape::SteelAngle {
                leg_a,
                leg_b,
                thick,
            } => Some(plastic_modulus_strips(&[
                (0.0, leg_a, thick),
                (0.0, thick, leg_b - thick),
            ])),
            _ => None,
        }
    }

    /// 局所 y 軸まわりの断面二次モーメント `[mm⁴]`。
    /// 算定不能なら panic。入力値の検証には `try_calc_iy` を用いる。
    pub fn calc_iy(&self) -> f64 {
        self.try_calc_iy().unwrap_or_else(|error| panic!("{error}"))
    }

    /// y 軸まわりの断面二次モーメント `[mm⁴]`。寸法が不正、または必要な角Rが未知ならエラー。
    pub fn try_calc_iy(&self) -> Result<f64, String> {
        Ok(match self.rounded_steel_properties()? {
            Some(p) => p.iy,
            None => self.rectangular_iy(),
        })
    }

    fn rectangular_iy(&self) -> f64 {
        match *self {
            SectionShape::SteelH {
                height,
                width,
                web_thick,
                flange_thick,
                ..
            }
            | SectionShape::SteelChannel {
                height,
                width,
                web_thick,
                flange_thick,
            } => {
                let hw = height - 2.0 * flange_thick;
                (width * height.powi(3) - (width - web_thick) * hw.powi(3)) / 12.0
            }
            SectionShape::SteelBox {
                height,
                width,
                thick,
                ..
            } => {
                let hi = height - 2.0 * thick;
                (width * height.powi(3) - (width - 2.0 * thick) * hi.powi(3)) / 12.0
            }
            SectionShape::SteelAngle {
                leg_a,
                leg_b,
                thick,
            } => {
                let (_, cy, _) = angle_centroid(leg_a, leg_b, thick);
                let a1 = leg_a * thick;
                let y1 = leg_a / 2.0;
                let a2 = (leg_b - thick) * thick;
                let y2 = thick / 2.0;
                let i1 = thick * leg_a.powi(3) / 12.0;
                let i2 = (leg_b - thick) * thick.powi(3) / 12.0;
                (i1 + a1 * (y1 - cy).powi(2)) + (i2 + a2 * (y2 - cy).powi(2))
            }
            SectionShape::SteelTee {
                height,
                width,
                web_thick,
                flange_thick,
            } => {
                let y_bar = tee_centroid(height, width, web_thick, flange_thick);
                let a_f = width * flange_thick;
                let a_w = (height - flange_thick) * web_thick;
                let i_f = width * flange_thick.powi(3) / 12.0
                    + a_f * (height - flange_thick / 2.0 - y_bar).powi(2);
                let i_w = web_thick * (height - flange_thick).powi(3) / 12.0
                    + a_w * ((height - flange_thick) / 2.0 - y_bar).powi(2);
                i_f + i_w
            }
            SectionShape::SteelPipe { outer_dia, thick } => {
                let r = outer_dia / 2.0;
                let ri = r - thick;
                std::f64::consts::PI / 4.0 * (r.powi(4) - ri.powi(4))
            }
            SectionShape::SteelFlatBar { width, thick } => rectangle_inertia_mm4(width, thick),
            SectionShape::SteelRoundBar { dia } | SectionShape::RcColumnCircle { d: dia, .. } => {
                std::f64::consts::PI * dia.powi(4) / 64.0
            }
            SectionShape::RcBeamRect { b, d, .. } | SectionShape::RcColumnRect { b, d, .. } => {
                rectangle_inertia_mm4(b, d)
            }
            SectionShape::RcWall { thickness, .. } | SectionShape::RcSlab { thickness } => {
                rectangle_inertia_mm4(1000.0, thickness)
            }
        }
    }

    /// 局所 z 軸まわりの断面二次モーメント `[mm⁴]`。
    /// 算定不能なら panic。入力値の検証には `try_calc_iz` を用いる。
    pub fn calc_iz(&self) -> f64 {
        self.try_calc_iz().unwrap_or_else(|error| panic!("{error}"))
    }

    /// z 軸まわりの断面二次モーメント `[mm⁴]`。寸法が不正、または必要な角Rが未知ならエラー。
    pub fn try_calc_iz(&self) -> Result<f64, String> {
        Ok(match self.rounded_steel_properties()? {
            Some(p) => p.iz,
            None => self.rectangular_iz(),
        })
    }

    fn rectangular_iz(&self) -> f64 {
        match *self {
            SectionShape::SteelH {
                height,
                width,
                web_thick,
                flange_thick,
                ..
            } => {
                let hw = height - 2.0 * flange_thick;
                (2.0 * flange_thick * width.powi(3) + hw * web_thick.powi(3)) / 12.0
            }
            SectionShape::SteelBox {
                height,
                width,
                thick,
                ..
            } => {
                let wi = width - 2.0 * thick;
                (height * width.powi(3) - (height - 2.0 * thick) * wi.powi(3)) / 12.0
            }
            SectionShape::SteelAngle {
                leg_a,
                leg_b,
                thick,
            } => {
                let (cx, _, _) = angle_centroid(leg_a, leg_b, thick);
                let a1 = leg_a * thick;
                let z1 = thick / 2.0;
                let a2 = (leg_b - thick) * thick;
                let z2 = thick + (leg_b - thick) / 2.0;
                let i1 = leg_a * thick.powi(3) / 12.0;
                let i2 = thick * (leg_b - thick).powi(3) / 12.0;
                (i1 + a1 * (z1 - cx).powi(2)) + (i2 + a2 * (z2 - cx).powi(2))
            }
            SectionShape::SteelChannel {
                height,
                width,
                web_thick,
                flange_thick,
            } => {
                let hw = height - 2.0 * flange_thick;
                let a_f = width * flange_thick;
                let a_w = hw * web_thick;
                let a_total = 2.0 * a_f + a_w;
                let z_bar = if a_total > 0.0 {
                    (2.0 * a_f * width / 2.0 + a_w * web_thick / 2.0) / a_total
                } else {
                    0.0
                };
                let i_f = flange_thick * width.powi(3) / 12.0 + a_f * (width / 2.0 - z_bar).powi(2);
                let i_w = hw * web_thick.powi(3) / 12.0 + a_w * (web_thick / 2.0 - z_bar).powi(2);
                2.0 * i_f + i_w
            }
            SectionShape::SteelTee {
                height,
                width,
                web_thick,
                flange_thick,
            } => {
                let iz = flange_thick * width.powi(3) / 12.0;
                let iz_w = (height - flange_thick) * web_thick.powi(3) / 12.0;
                iz + iz_w
            }
            SectionShape::SteelPipe { .. }
            | SectionShape::SteelRoundBar { .. }
            | SectionShape::RcColumnCircle { .. }
            | SectionShape::RcWall { .. }
            | SectionShape::RcSlab { .. } => self.calc_iy(),
            SectionShape::SteelFlatBar { width, thick } => rectangle_inertia_mm4(thick, width),
            SectionShape::RcBeamRect { b, d, .. } | SectionShape::RcColumnRect { b, d, .. } => {
                rectangle_inertia_mm4(d, b)
            }
        }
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
            SectionShape::SteelAngle {
                leg_a,
                leg_b,
                thick,
            } => ((leg_a + leg_b - thick) * thick.powi(3)) / 3.0,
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
