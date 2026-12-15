use crate::{MemberForcesAt, MemberKind};
use sepika_core::material_grade::resolve_steel_f;
use sepika_core::model::{Material, PropertyBasis, Section};
use sepika_core::section_shape::SectionShape;

const INVALID_SECTION: &str =
    "局部座屈の幅厚比照査に必要なH形断面の寸法・全断面性能を確定できません";

pub(in crate::steel) fn resolved_lateral_buckling_j(
    sec: &Section,
    require_shape_agreement: bool,
) -> Result<f64, String> {
    let j_mm4 = sec.resolved_j()?;
    if require_shape_agreement && sec.property_basis.j == PropertyBasis::Supplied {
        let calculated_mm4 = sec
            .shape
            .as_ref()
            .ok_or("横座屈用のねじり定数 J を照合する断面形状が未設定です")?
            .try_calc_j()?;
        let tolerance_mm4 = 8.0 * f64::EPSILON * j_mm4.max(calculated_mm4);
        if (j_mm4 - calculated_mm4).abs() > tolerance_mm4 {
            return Err("有効断面の横座屈照査に用いる全断面のねじり定数 J の供給値が現在の断面形状と一致しません".into());
        }
    }
    Ok(j_mm4)
}

struct HPlateDimensions {
    depth_mm: f64,
    width_mm: f64,
    flange_thick_mm: f64,
    web_thick_mm: f64,
    web_flat_mm: f64,
    root_radius_mm: f64,
}

impl HPlateDimensions {
    fn from_section(sec: &Section) -> Result<Option<Self>, String> {
        let Some(SectionShape::SteelH {
            height,
            width,
            flange_thick,
            web_thick,
            root_r,
        }) = sec.shape
        else {
            return Ok(None);
        };
        let root_radius_mm = root_r.unwrap_or(0.0);
        let web_flat_mm = height - 2.0 * (flange_thick + root_radius_mm);
        if [height, width, flange_thick, web_thick, web_flat_mm]
            .iter()
            .any(|v| !v.is_finite() || *v <= 0.0)
            || !root_radius_mm.is_finite()
            || root_radius_mm < 0.0
            || web_thick / 2.0 + root_radius_mm >= width / 2.0
        {
            return Err(INVALID_SECTION.into());
        }
        Ok(Some(Self {
            depth_mm: height,
            width_mm: width,
            flange_thick_mm: flange_thick,
            web_thick_mm: web_thick,
            web_flat_mm,
            root_radius_mm,
        }))
    }

    fn web_limit(
        &self,
        forces: &MemberForcesAt,
        mat: &Material,
        kind: MemberKind,
        check: WebCheck,
    ) -> Result<f64, String> {
        let f_mpa = resolve_steel_f(Some(mat), Some(self.web_thick_mm))?;
        web_width_limit(
            forces,
            kind,
            check,
            self.web_flat_mm * self.web_thick_mm,
            mat.young,
            f_mpa,
        )
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub(in crate::steel) enum WebCheck {
    AxialBending,
    Shear,
}

pub(in crate::steel) fn web_width_limit(
    forces: &MemberForcesAt,
    kind: MemberKind,
    check: WebCheck,
    web_area_mm2: f64,
    e_mpa: f64,
    f_mpa: f64,
) -> Result<f64, String> {
    let combined = match check {
        WebCheck::AxialBending => forces.mz.is_some_and(|m| m != 0.0),
        WebCheck::Shear => {
            matches!(kind, MemberKind::Girder | MemberKind::Column)
                && [forces.mz, forces.qy]
                    .into_iter()
                    .flatten()
                    .any(|v| v != 0.0)
        }
    };
    let coefficient = match (forces.n, forces.my) {
        (Some(n), Some(0.0))
            if n == 0.0 || n > 0.0 && (kind == MemberKind::Girder || check == WebCheck::Shear) =>
        {
            2.4
        }
        (Some(n), Some(0.0)) if n < 0.0 && combined => {
            if !web_area_mm2.is_finite() || web_area_mm2 <= 0.0 {
                return Err(
                    "局部座屈の幅厚比照査に必要なウェブ平板部の面積を確定できません".into(),
                );
            }
            (2.4 - 0.8 * (-n / web_area_mm2 / f_mpa)).max(1.6)
        }
        _ => 1.6,
    };
    width_limit(coefficient, e_mpa, f_mpa, "ウェブ d/t")
}

pub(in crate::steel) fn flange_width_limit(
    e_mpa: f64,
    f_mpa: f64,
    label: &str,
) -> Result<f64, String> {
    width_limit(0.53, e_mpa, f_mpa, label)
}

fn width_limit(coefficient: f64, e_mpa: f64, f_mpa: f64, plate: &str) -> Result<f64, String> {
    let limit = coefficient * (e_mpa / f_mpa).sqrt();
    if limit.is_finite() && limit > 0.0 {
        Ok(limit)
    } else {
        Err(format!(
            "{plate} の幅厚比または限界値を有限値で算定できません"
        ))
    }
}

pub(in crate::steel) fn web_shear_issue(
    forces: &MemberForcesAt,
    sec: &Section,
    mat: &Material,
    kind: MemberKind,
) -> Result<(), String> {
    let Some(plate) = HPlateDimensions::from_section(sec)? else {
        return Ok(());
    };
    let limit = plate.web_limit(forces, mat, kind, WebCheck::Shear)?;
    let ratio = plate.web_flat_mm / plate.web_thick_mm;
    if ratio <= limit {
        Ok(())
    } else {
        Err(format!("ウェブ d/t={ratio:.4}（上限 {limit:.4}）"))
    }
}

pub(in crate::steel) struct EffectiveHSection {
    area_mm2: f64,
    centroid_mm: f64,
    inertia_mm4: f64,
    half_depth_mm: f64,
}

impl EffectiveHSection {
    pub(in crate::steel) fn axial_compression_mpa(&self, axial_n: f64) -> f64 {
        -axial_n / self.area_mm2
    }

    pub(in crate::steel) fn bending_stresses_mpa(&self, axial_n: f64, moment_nmm: f64) -> [f64; 2] {
        let moment = self.moment_at_centroid(axial_n, moment_nmm);
        let compression_sign = if moment < 0.0 { -1.0 } else { 1.0 };
        let offset = self.centroid_mm * compression_sign;
        let compression_distance = self.half_depth_mm - offset;
        let tension_distance = self.half_depth_mm + offset;
        [compression_distance, tension_distance]
            .map(|distance| moment.abs() * distance / self.inertia_mm4)
    }

    pub(in crate::steel) fn normal_web_stress_mpa(
        &self,
        axial_n: f64,
        moment_nmm: f64,
        web_depth_mm: f64,
    ) -> f64 {
        let axial = self.axial_compression_mpa(axial_n);
        let gradient = self.moment_at_centroid(axial_n, moment_nmm) / self.inertia_mm4;
        [-web_depth_mm / 2.0, web_depth_mm / 2.0]
            .map(|y| (axial + gradient * (y - self.centroid_mm)).abs())
            .into_iter()
            .fold(0.0, f64::max)
    }

    fn moment_at_centroid(&self, axial_n: f64, moment_nmm: f64) -> f64 {
        moment_nmm + self.centroid_mm * axial_n
    }

    pub(in crate::steel) fn detail(&self, axial_n: f64, moment_nmm: f64) -> String {
        let moment = self.moment_at_centroid(axial_n, moment_nmm);
        let offset = self.centroid_mm * if moment < 0.0 { -1.0 } else { 1.0 };
        let zc = self.inertia_mm4 / (self.half_depth_mm - offset);
        let zt = self.inertia_mm4 / (self.half_depth_mm + offset);
        format!(
            "有効断面 A={:.4} mm², 図心 y={:.4} mm, I={:.4} mm⁴, Zc={zc:.4} mm³, Zt={zt:.4} mm³, 換算強軸曲げ M={moment:.4} N·mm",
            self.area_mm2, self.centroid_mm, self.inertia_mm4,
        )
    }
}

pub(in crate::steel) fn resolve_effective_h_section(
    forces: &MemberForcesAt,
    sec: &Section,
    mat: &Material,
    kind: MemberKind,
) -> Result<Option<EffectiveHSection>, String> {
    let (Some(n), Some(0.0), Some(mz)) = (forces.n, forces.my, forces.mz) else {
        return Ok(None);
    };
    if mz == 0.0
        || forces.mx != Some(0.0)
        || !((kind == MemberKind::Girder && n == 0.0) || (kind == MemberKind::Column && n < 0.0))
    {
        return Ok(None);
    }
    let Some(plate) = HPlateDimensions::from_section(sec)? else {
        return Ok(None);
    };
    if sec.depth != plate.depth_mm || sec.width != plate.width_mm {
        return Err(INVALID_SECTION.into());
    }
    let flange_f_mpa = resolve_steel_f(Some(mat), Some(plate.flange_thick_mm))?;
    let flange_limit = flange_width_limit(mat.young, flange_f_mpa, "フランジ b/t")?;
    let web_limit = plate.web_limit(forces, mat, kind, WebCheck::AxialBending)?;
    let ineffective_flange_width_mm =
        (plate.width_mm - 2.0 * flange_limit * plate.flange_thick_mm).max(0.0);
    let ineffective_web_depth_mm = (plate.web_flat_mm - web_limit * plate.web_thick_mm).max(0.0);
    if ineffective_flange_width_mm == 0.0 && ineffective_web_depth_mm == 0.0 {
        return Ok(None);
    }
    let shape = sec.shape.as_ref().expect("H形断面の寸法を確認済み");
    let gross_area_mm2 = shape.try_calc_area()?;
    let gross_inertia_mm4 = shape.try_calc_iy()?;
    let unresolved = "局部座屈を考慮した有効断面の照査に必要な全断面性能を確定できません";
    let section_area_mm2 = super::super::column::full_section_area(sec, true)
        .map_err(|reason| format!("{unresolved}。{reason}"))?;
    if section_area_mm2 <= 0.0 {
        return Err(format!("{unresolved}。全断面積が正値でありません"));
    }
    super::super::column::plate_inertia(
        sec.property_basis.iy,
        sec.iy,
        "強軸",
        || Ok(gross_inertia_mm4),
        unresolved,
        true,
    )?;
    super::super::column::plate_inertia(
        sec.property_basis.iz,
        sec.iz,
        "弱軸",
        || shape.try_calc_iz(),
        unresolved,
        true,
    )?;
    let half_depth_mm = plate.depth_mm / 2.0;
    if [gross_area_mm2, gross_inertia_mm4]
        .into_iter()
        .any(|v| !v.is_finite() || v <= 0.0)
        || plate.width_mm - ineffective_flange_width_mm
            < plate.web_thick_mm + 2.0 * plate.root_radius_mm
    {
        return Err(INVALID_SECTION.into());
    }
    let flange_center_mm = half_depth_mm - plate.flange_thick_mm / 2.0;
    let gross = EffectiveHSection {
        area_mm2: gross_area_mm2,
        centroid_mm: 0.0,
        inertia_mm4: gross_inertia_mm4,
        half_depth_mm,
    };
    let compressed_flanges = |section: &EffectiveHSection| {
        let axial = section.axial_compression_mpa(n);
        let gradient = section.moment_at_centroid(n, mz) / section.inertia_mm4;
        [1.0, -1.0].map(|side| {
            let outer = (side * half_depth_mm - section.centroid_mm) * gradient;
            let inner =
                (side * (half_depth_mm - plate.flange_thick_mm) - section.centroid_mm) * gradient;
            axial + outer.max(inner) > 0.0
        })
    };
    let effective_with = |compressed: [bool; 2]| {
        let flange_widths = compressed.map(|cuts| {
            if cuts {
                ineffective_flange_width_mm
            } else {
                0.0
            }
        });
        let removed = [
            (flange_widths[0], plate.flange_thick_mm, flange_center_mm),
            (flange_widths[1], plate.flange_thick_mm, -flange_center_mm),
            (plate.web_thick_mm, ineffective_web_depth_mm, 0.0),
        ];
        gross.without_strips(removed)
    };
    let initially_compressed = compressed_flanges(&gross);
    let effective = effective_with(initially_compressed)?;
    if ineffective_flange_width_mm > 0.0 {
        let compressed = compressed_flanges(&effective);
        if compressed != initially_compressed {
            // 片側控除と両側控除で反対側フランジの応力度の符号が往復すると、両側控除の検定比が小さくなり得る。
            let recalculated = effective_with(compressed)?;
            if compressed_flanges(&recalculated) != compressed {
                return Err("局部座屈を考慮した有効断面の圧縮フランジを確定できません。無効幅の控除後に圧縮を受ける側が再び変わります".into());
            }
            return Ok(Some(recalculated));
        }
    }
    Ok(Some(effective))
}

impl EffectiveHSection {
    fn without_strips(&self, removed: [(f64, f64, f64); 3]) -> Result<Self, String> {
        let removed_area_mm2 = removed
            .iter()
            .map(|(width, depth, _)| width * depth)
            .sum::<f64>();
        let area_mm2 = self.area_mm2 - removed_area_mm2;
        let centroid_mm = -removed
            .iter()
            .map(|(width, depth, y)| width * depth * y)
            .sum::<f64>()
            / area_mm2;
        let inertia_at_origin_mm4 = self.inertia_mm4
            - removed
                .iter()
                .map(|(width, depth, y)| width * depth * (depth * depth / 12.0 + y * y))
                .sum::<f64>();
        let inertia_mm4 = inertia_at_origin_mm4 - area_mm2 * centroid_mm.powi(2);
        if [area_mm2, inertia_mm4]
            .into_iter()
            .any(|v| !v.is_finite() || v <= 0.0)
            || !centroid_mm.is_finite()
            || centroid_mm.abs() >= self.half_depth_mm
        {
            return Err(INVALID_SECTION.into());
        }
        Ok(Self {
            area_mm2,
            centroid_mm,
            inertia_mm4,
            half_depth_mm: self.half_depth_mm,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn column_web_limits_distinguish_axial_bending_from_shear() {
        let limits = |n, qy, my, mz| {
            let forces = MemberForcesAt::from_local(0.0, [n, qy, 0.0, 0.0, my, mz]).unwrap();
            [WebCheck::AxialBending, WebCheck::Shear].map(|check| {
                web_width_limit(&forces, MemberKind::Column, check, 100.0, 200_000.0, 500.0)
                    .unwrap()
            })
        };
        assert_eq!(limits(100.0, 0.0, 0.0, 100.0), [32.0, 48.0]);
        assert_eq!(limits(-25_000.0, 100.0, 0.0, 0.0), [32.0, 40.0]);
        assert_eq!(limits(-25_000.0, 0.0, 0.0, 100.0), [40.0, 40.0]);
        assert_eq!(limits(-25_000.0, 0.0, 100.0, 100.0), [32.0, 32.0]);
    }
}
