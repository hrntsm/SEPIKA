//! [`SectionShape`] から [`Section`] を生成するビルダ（[`SectionShape::to_section`]）。

use super::constants::KAPPA_RC;
use super::geometry::h_web_shear_area;
use super::types::SectionShape;
use crate::ids::SectionId;
use crate::model::Section;

impl SectionShape {
    /// 形状算定の断面を生成する。材料・用途・階は未設定。
    /// 算定不能なら panic。入力値の検証には `try_to_section` を用いる。
    pub fn to_section(&self, id: SectionId, name: String) -> Section {
        self.try_to_section(id, name)
            .unwrap_or_else(|error| panic!("断面性能を算定できません: {error}"))
    }

    /// 形状から断面を生成する。不正な寸法または必要な角Rが未知ならエラー。
    pub fn try_to_section(&self, id: SectionId, name: String) -> Result<Section, String> {
        let result = (|| {
            Ok(self.build_section(
                id,
                name.clone(),
                self.try_calc_area()?,
                self.try_calc_iy()?,
                self.try_calc_iz()?,
                self.try_calc_j()?,
            ))
        })();
        result.map_err(|error: String| format!("断面 {}「{}」: {error}", id.0, name))
    }

    /// 形状を入力し、算定不能な A・Iy・Iz・J・As は項目ごとに未算定として保持する。
    /// 不正な寸法はエラー。未算定値を用いる計算は `Section` の解決検証で拒否する。
    pub fn input_section(&self, id: SectionId, name: String) -> Result<Section, String> {
        self.validate_surface_radius()?;
        let unknown_radius = matches!(self, Self::SteelBox { corner_r: None, .. });
        let j = self.try_calc_j();
        let pending_j = j.is_err();
        let (area, iy, iz) = if unknown_radius {
            (0.0, 0.0, 0.0)
        } else {
            (
                self.try_calc_area()?,
                self.try_calc_iy()?,
                self.try_calc_iz()?,
            )
        };
        let mut section = self.build_section(id, name, area, iy, iz, j.unwrap_or(0.0));
        if unknown_radius {
            section.property_basis.area = crate::model::PropertyBasis::PendingShape;
            section.property_basis.iy = crate::model::PropertyBasis::PendingShape;
            section.property_basis.iz = crate::model::PropertyBasis::PendingShape;
        }
        if pending_j {
            section.property_basis.j = crate::model::PropertyBasis::PendingShape;
        }
        if self.has_unequal_box_thickness() {
            section.as_y = 0.0;
            section.as_z = 0.0;
            section.property_basis.as_y = crate::model::PropertyBasis::PendingShape;
            section.property_basis.as_z = crate::model::PropertyBasis::PendingShape;
        }
        Ok(section)
    }

    /// 初期剛性用 As の方向別入力に対応する H形・等厚の箱形断面・中実丸鋼。
    pub fn supports_steel_shear_area_input(&self) -> bool {
        matches!(
            self,
            Self::SteelH { .. } | Self::SteelBox { .. } | Self::SteelRoundBar { .. }
        ) && !self.has_unequal_box_thickness()
    }

    /// 方向別入力対象の形状算定値 (Asy, Asz) [mm²]。順に局所 Qz, Qy に対応する。
    pub fn steel_shear_areas_mm2(&self) -> Option<(f64, f64)> {
        if !self.supports_steel_shear_area_input() {
            return None;
        }
        let (_, _, as_y, as_z) = self.dimensions_and_shear_areas(|| self.calc_area());
        Some((as_y, as_z))
    }

    fn dimensions_and_shear_areas(&self, area_mm2: impl FnOnce() -> f64) -> (f64, f64, f64, f64) {
        if let Some([asy, asz]) = self.elastic_shear_areas_mm2() {
            let (height, width) = match *self {
                Self::SteelH { height, width, .. } | Self::SteelBox { height, width, .. } => {
                    (height, width)
                }
                Self::SteelRoundBar { dia } => (dia, dia),
                _ => unreachable!(),
            };
            return (height, width, asy, asz);
        }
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
            } => (
                height,
                width,
                2.0 * width * flange_thick,
                h_web_shear_area(height, web_thick),
            ),
            SectionShape::SteelBox {
                height,
                width,
                thick,
                ..
            } => (
                height,
                width,
                2.0 * thick * (width - 2.0 * thick).max(0.0),
                2.0 * thick * (height - 2.0 * thick).max(0.0),
            ),
            SectionShape::SteelTee {
                height,
                width,
                web_thick,
                flange_thick,
            } => (
                height,
                width,
                width * flange_thick,
                h_web_shear_area(height, web_thick),
            ),
            SectionShape::SteelPipe { outer_dia, .. } => {
                let as_mm2 = area_mm2() / 2.0;
                (outer_dia, outer_dia, as_mm2, as_mm2)
            }
            SectionShape::SteelFlatBar { width, thick } => (
                thick,
                width,
                width * thick / KAPPA_RC,
                width * thick / KAPPA_RC,
            ),
            SectionShape::SteelRoundBar { dia } => (dia, dia, 0., 0.),
            SectionShape::RcBeamRect { b, d, .. } | SectionShape::RcColumnRect { b, d, .. } => {
                (d, b, b * d / KAPPA_RC, b * d / KAPPA_RC)
            }
            SectionShape::RcColumnCircle { d, .. } => {
                let as_mm2 = area_mm2() / KAPPA_RC;
                (d, d, as_mm2, as_mm2)
            }
            SectionShape::RcWall { thickness, .. } | SectionShape::RcSlab { thickness } => (
                1000.0,
                thickness,
                1000.0 * thickness / KAPPA_RC,
                1000.0 * thickness / KAPPA_RC,
            ),
        }
    }

    fn build_section(
        &self,
        id: SectionId,
        name: String,
        area: f64,
        iy: f64,
        iz: f64,
        j: f64,
    ) -> Section {
        let (depth, width, as_y, as_z) = self.dimensions_and_shear_areas(|| area);
        let thickness = match *self {
            SectionShape::RcWall { thickness, .. } | SectionShape::RcSlab { thickness } => {
                Some(thickness)
            }
            _ => None,
        };
        Section {
            id,
            name,
            frame_use: None,
            floor: None,
            area,
            iy,
            iz,
            j,
            depth,
            width,
            as_y,
            as_z,
            panel_thickness: None,
            thickness,
            shape: Some(self.clone()),
            material: None,
            rebar_material: None,
            shear_rebar_material: None,
            property_basis: crate::model::SectionPropertyBasis::SHAPE,
        }
    }
}
