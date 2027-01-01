use super::steel_yield::SteelYieldSurface;
use crate::factory::StrengthBasis;
use sepika_core::material_grade::{
    resolve_nominal_steel_f, resolve_steel_material_strength, steel_grade_base,
    steel_product_shape_issue,
};
use sepika_core::model::{ElementData, FrameSectionUse, Model};
use sepika_core::section_shape::SectionShape;
use std::f64::consts::FRAC_PI_2;

#[cfg(test)]
mod tests;

const ROUNDING: f64 = 256.0 * f64::EPSILON;

#[derive(Clone, Debug)]
pub(crate) struct SteelShear(Section);

#[derive(Clone, Debug)]
enum Section {
    H(HSection),
    Box {
        shear_limit_n: [f64; 2],
        pure_bending_nmm: [f64; 2],
    },
    Pipe(f64),
}

#[derive(Clone, Debug)]
struct HSection {
    bending: [Cantilever; 2],
    pure_bending_nmm: [f64; 2],
    axial_yield_n: f64,
    height_mm: f64,
    flange_web_area_ratio: f64,
    frame_use: Option<FrameSectionUse>,
}

#[derive(Clone, Copy, Debug)]
struct Cantilever {
    depth_mm: f64,
    shear_yield_n: f64,
    flange_web_force_ratio: f64,
}

/// 可撓面の断面力。配列の外側は i/j、成分は軸力が圧縮正、曲げが [Mz, My]、せん断が [Qy, Qz]。
/// 曲げは同じ断面符号をとる。力は [N]、曲げは [N·mm]、長さは [mm]。
pub(crate) struct SteelShearDemand {
    pub axial_compression_n: [f64; 2],
    pub moments_nmm: [[f64; 2]; 2],
    pub shear_n: [[f64; 2]; 2],
    pub flexible_length_mm: [f64; 2],
    pub interior_load: [bool; 3],
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct SteelShearAssessment {
    /// 指針3.6節本文の作用／上限。H形の弱軸は値なし、円形の合力は第1成分。
    pub guideline_ratio: [Option<f64>; 2],
    pub bending: SteelShearBending,
    /// せん断降伏上限を超えた試行を再計算するときの [強軸, 弱軸] の初期係数。
    /// 再計算した断面力は改めて照査する。
    pub restart_reduction: Option<[f64; 2]>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum SteelShearBending {
    Negligible,
    ShortSpanWarning,
    /// 対象曲げ軸の軸力を考慮した全塑性モーメントに掛ける係数。
    Reduced {
        axis: usize,
        factor: f64,
    },
    Unsupported(&'static str),
}

impl SteelShear {
    pub(crate) fn from_model(
        model: &Model,
        data: &ElementData,
        basis: StrengthBasis,
    ) -> Result<Option<Self>, String> {
        let section = model.element_section(data).ok_or("断面が未割当です")?;
        let shape = section
            .shape
            .as_ref()
            .ok_or("鋼材端のせん断力の影響を確認する断面形状がありません")?;
        let material = model.element_material(data).ok_or("材料が未割当です")?;
        if basis == StrengthBasis::MaterialStrength {
            if let Some(reason) = steel_product_shape_issue(&material.name, Some(shape)) {
                return Err(reason);
            }
        }
        let yield_mpa = basis
            .steel_yield_mpa(data, model)?
            .ok_or("鋼材の降伏強度が未指定です")?;
        Self::new(shape, section.frame_use, yield_mpa, |thickness_mm| {
            match (basis, steel_grade_base(&material.name)) {
                (StrengthBasis::MaterialStrength, Some(_)) => {
                    resolve_steel_material_strength(material, thickness_mm)
                }
                _ => resolve_nominal_steel_f(Some(material), thickness_mm),
            }
        })
    }

    fn new(
        shape: &SectionShape,
        frame_use: Option<FrameSectionUse>,
        yield_mpa: f64,
        strength: impl Fn(f64) -> Result<f64, String>,
    ) -> Result<Option<Self>, String> {
        let sqrt3 = 3.0_f64.sqrt();
        let section = match *shape {
            SectionShape::SteelH {
                height,
                width,
                web_thick,
                flange_thick,
                ..
            } => {
                let depth_mm = height - 2.0 * flange_thick;
                positive([depth_mm, width - web_thick, web_thick, flange_thick])?;
                let web_area_mm2 = web_thick * depth_mm;
                let flange_area_mm2 = width * flange_thick;
                let web_force_n = strength(web_thick)? * web_area_mm2;
                let flange_force_n = strength(flange_thick)? * flange_area_mm2;
                let flange_web_force_ratio = flange_force_n / web_force_n;
                let flange_web_area_ratio = flange_area_mm2 / web_area_mm2;
                positive([
                    web_force_n,
                    flange_force_n,
                    flange_web_force_ratio,
                    flange_web_area_ratio,
                ])?;
                let [axial_yield_n, mz_nmm, my_nmm] =
                    SteelYieldSurface::section_capacities(shape, yield_mpa)?;
                Section::H(HSection {
                    bending: [
                        Cantilever {
                            depth_mm,
                            shear_yield_n: web_force_n / sqrt3,
                            flange_web_force_ratio,
                        },
                        Cantilever {
                            depth_mm: width,
                            shear_yield_n: 2.0 * flange_force_n / sqrt3,
                            flange_web_force_ratio: 0.0,
                        },
                    ],
                    pure_bending_nmm: [mz_nmm, my_nmm],
                    axial_yield_n,
                    height_mm: height,
                    flange_web_area_ratio,
                    frame_use,
                })
            }
            SectionShape::SteelBox {
                height,
                width,
                thick,
                horizontal_thick,
                corner_r,
            } => {
                let radius_mm = corner_r.ok_or("角形鋼管の外角Rが未確定です")?;
                if !radius_mm.is_finite() || radius_mm < 0.0 {
                    return Err("角形鋼管の外角Rが不正です".into());
                }
                let depth_mm = height - 2.0 * horizontal_thick.max(radius_mm);
                let breadth_mm = width - 2.0 * thick.max(radius_mm);
                positive([depth_mm, breadth_mm, thick, horizontal_thick])?;
                // 角部は二方向に共通するため、各方向の抵抗面積には直線部だけを数える。
                let limit_n = [
                    2.0 * depth_mm * thick * strength(thick)? / sqrt3,
                    2.0 * breadth_mm * horizontal_thick * strength(horizontal_thick)? / sqrt3,
                ];
                positive(limit_n)?;
                let [_, mz_nmm, my_nmm] = SteelYieldSurface::section_capacities(shape, yield_mpa)?;
                Section::Box {
                    shear_limit_n: limit_n,
                    pure_bending_nmm: [mz_nmm, my_nmm],
                }
            }
            SectionShape::SteelPipe { outer_dia, thick } => {
                let inner_dia = outer_dia - 2.0 * thick;
                positive([thick, inner_dia])?;
                let plastic_modulus_mm3 = thick
                    * (outer_dia * outer_dia + outer_dia * inner_dia + inner_dia * inner_dia)
                    / 3.0;
                let limit_n = plastic_modulus_mm3 * strength(thick)? / (1.5 * outer_dia);
                positive([limit_n])?;
                Section::Pipe(limit_n)
            }
            _ => return Ok(None),
        };
        Ok(Some(Self(section)))
    }

    /// H形のウェブ面・フランジ面のせん断降伏耐力 [N]。
    pub(crate) fn h_shape_yield_n(&self) -> Option<[f64; 2]> {
        let Section::H(h) = &self.0 else {
            return None;
        };
        Some(h.bending.map(|cantilever| cantilever.shear_yield_n))
    }

    #[cfg(test)]
    fn assess(&self, demand: SteelShearDemand) -> Result<[SteelShearAssessment; 2], String> {
        Self::assess_ends([self; 2], demand)
    }

    /// 両可撓面で同じ試行状態のせん断力の影響を評価する。
    pub(crate) fn assess_ends(
        ends: [&Self; 2],
        demand: SteelShearDemand,
    ) -> Result<[SteelShearAssessment; 2], String> {
        positive(demand.flexible_length_mm)?;
        if demand
            .axial_compression_n
            .into_iter()
            .chain(demand.moments_nmm.into_iter().flatten())
            .chain(demand.shear_n.into_iter().flatten())
            .any(|force| !force.is_finite())
        {
            return Err("鋼材端の断面力は有限値が必要です".into());
        }
        let result = [0, 1].map(|end| {
            let [qy, qz] = demand.shear_n[end];
            match &ends[end].0 {
                Section::H(h) => h.assess_end(&demand, end),
                Section::Box {
                    shear_limit_n,
                    pure_bending_nmm,
                } => {
                    let q_ratio = [qy.abs() / shear_limit_n[0], qz.abs() / shear_limit_n[1]];
                    let [qy_active, qz_active] = q_ratio.map(|ratio| ratio > ROUNDING);
                    let [mz_active, my_active] = std::array::from_fn(|axis| {
                        demand.moments_nmm[end][axis].abs() > ROUNDING * pure_bending_nmm[axis]
                    });
                    let multiple_planes =
                        (qy_active && (qz_active || my_active)) || (qz_active && mz_active);
                    assess_unmodelled(
                        q_ratio.map(Some),
                        "矩形中空断面のせん断力が式(3.6.1)の適用範囲を超えています",
                        multiple_planes.then_some(
                            "矩形中空断面のせん断と曲げが同一の主軸曲げ面に揃わず、式(3.6.1)の適用を確認できません",
                        ),
                    )
                }
                Section::Pipe(limit_n) => assess_unmodelled(
                    [Some(qy.hypot(qz) / limit_n), None],
                    "円形中空断面のせん断力が式(3.6.2)の適用範囲を超えています",
                    None,
                ),
            }
        });
        if result
            .iter()
            .flat_map(|end| end.guideline_ratio.into_iter().flatten())
            .any(|ratio| !ratio.is_finite())
        {
            return Err("せん断力の影響を有限の照査比として算定できません".into());
        }
        Ok(result)
    }
}

fn positive<const N: usize>(values: [f64; N]) -> Result<(), String> {
    if values.into_iter().all(|v| v.is_finite() && v > 0.0) {
        Ok(())
    } else {
        Err("鋼材端のせん断力の影響を確認する断面寸法・耐力・長さは正の有限値が必要です".into())
    }
}

fn assess_unmodelled(
    guideline_ratio: [Option<f64>; 2],
    limit_reason: &'static str,
    applicability_issue: Option<&'static str>,
) -> SteelShearAssessment {
    let exceeds_limit = guideline_ratio
        .into_iter()
        .flatten()
        .any(|ratio| ratio > 1.0);
    SteelShearAssessment {
        guideline_ratio,
        bending: exceeds_limit
            .then_some(limit_reason)
            .or(applicability_issue)
            .map_or(
                SteelShearBending::Negligible,
                SteelShearBending::Unsupported,
            ),
        restart_reduction: None,
    }
}

/// H形断面の強軸曲げで、ウェブ内法せいと片側フランジ・ウェブ面積比から求める式(C3.6.7)の下限 \[mm\]。
pub fn minimum_shear_span_mm(web_depth_mm: f64, flange_web_area_ratio: f64) -> f64 {
    web_depth_mm * (2.0 * flange_web_area_ratio + 1.2) / 1.5
}

impl HSection {
    fn assess_end(&self, demand: &SteelShearDemand, end: usize) -> SteelShearAssessment {
        let q_ratio =
            std::array::from_fn(|i| demand.shear_n[end][i].abs() / self.bending[i].shear_yield_n);
        let guideline_ratio = [Some(q_ratio[0]), None];
        let exceeds_shear = q_ratio.into_iter().any(|ratio| ratio > 1.0 + ROUNDING);
        let candidate = self.bending_reduction(demand, end, q_ratio, exceeds_shear);
        if exceeds_shear {
            let restart_reduction = if let SteelShearBending::Reduced { axis, factor } = candidate {
                let mut factors = [1.0; 2];
                factors[axis] = factor;
                Some(factors)
            } else {
                None
            };
            SteelShearAssessment {
                guideline_ratio,
                bending: SteelShearBending::Unsupported(
                    "H形断面のせん断力が塑性耐力の算定に用いる抵抗板のせん断降伏耐力を超えています",
                ),
                restart_reduction,
            }
        } else {
            SteelShearAssessment {
                guideline_ratio,
                bending: candidate,
                restart_reduction: None,
            }
        }
    }

    fn bending_reduction(
        &self,
        demand: &SteelShearDemand,
        end: usize,
        q_ratio: [f64; 2],
        exceeds_shear: bool,
    ) -> SteelShearBending {
        use SteelShearBending::{Negligible, Reduced, Unsupported};
        let shear = demand.shear_n[end].map(f64::abs);
        let moment = demand.moments_nmm[end].map(f64::abs);
        let [web, flange] = self.bending;
        let other = 1 - end;
        let axial_tolerance_n = ROUNDING * self.axial_yield_n;
        let active_shear = q_ratio.map(|ratio| ratio > ROUNDING);
        let span_mm = std::array::from_fn::<_, 2, _>(|axis| {
            if active_shear[axis] {
                moment[axis] / shear[axis]
            } else {
                f64::INFINITY
            }
        });
        let active_bending = std::array::from_fn::<_, 2, _>(|axis| {
            moment[axis].max(demand.moments_nmm[other][axis].abs())
                > ROUNDING * self.pure_bending_nmm[axis]
        });
        let relevant = [
            active_shear[0]
                && span_mm[0] < minimum_shear_span_mm(web.depth_mm, self.flange_web_area_ratio),
            active_shear[1],
        ];
        if relevant == [false; 2] {
            return Negligible;
        }
        if active_shear == [true; 2]
            || active_bending == [true; 2]
            || (active_shear[0] && active_bending[1])
            || (active_shear[1] && active_bending[0])
        {
            return Unsupported(
                "二軸曲げまたは二方向せん断を伴うH形断面の曲げ耐力低減は適用範囲外です",
            );
        }
        let axis = usize::from(relevant[1]);
        let tolerance_nmm = ROUNDING * self.pure_bending_nmm[axis];
        if moment[axis] <= tolerance_nmm {
            return Negligible;
        }
        let end_moment = demand.moments_nmm[end][axis];
        let other_moment = demand.moments_nmm[other][axis];
        // 中間荷重でせん断力が変わると、材端の |M/Q| は反曲点までの距離を表さない。
        if self.frame_use == Some(FrameSectionUse::Girder)
            && axis == 0
            && demand.interior_load == [false, true, false]
            && q_ratio[0] <= 1.0
        {
            return SteelShearBending::ShortSpanWarning;
        }
        if demand.interior_load != [false; 3]
            || (demand.axial_compression_n[end] - demand.axial_compression_n[other]).abs()
                > axial_tolerance_n
            || (other_moment.abs() > tolerance_nmm
                && end_moment.is_sign_positive() == other_moment.is_sign_positive())
            || span_mm[axis] > demand.flexible_length_mm[axis] + tolerance_nmm / shear[axis]
        {
            return Unsupported("可撓区間で片持梁型の一軸曲げ分布を確認できません");
        }
        let axial_n = demand.axial_compression_n[end];
        if axial_n < -axial_tolerance_n {
            return Unsupported(
                "引張軸力とせん断力が同時に作用するH形断面の曲げ耐力低減は適用範囲外です",
            );
        }
        let cantilever = self.bending[axis];
        let factor = if axial_n > axial_tolerance_n {
            if self.frame_use != Some(FrameSectionUse::Column) {
                return Unsupported("圧縮軸力を受けるH形断面のせん断低減の近似式は柱が対象です");
            }
            let section_depth_mm = [self.height_mm, flange.depth_mm][axis];
            if span_mm[axis] <= (1.5 + ROUNDING) * section_depth_mm {
                return Unsupported(
                    "圧縮軸力を受けるH形断面のシアスパンが曲げ面内せいの1.5倍以下です",
                );
            }
            cantilever.ratio_at_span(span_mm[axis])
        } else {
            let phase = if exceeds_shear {
                cantilever.phase(span_mm[axis])
            } else {
                cantilever.phase_at_shear(q_ratio[axis])
            };
            cantilever.bending_ratio(phase) * cantilever.pure_bending_nmm()
                / self.pure_bending_nmm[axis]
        };
        if factor < 1.0 {
            Reduced { axis, factor }
        } else {
            Negligible
        }
    }
}

impl Cantilever {
    fn pure_bending_nmm(self) -> f64 {
        self.shear_yield_n * 3.0_f64.sqrt() * self.depth_mm * (self.flange_web_force_ratio + 0.25)
    }

    fn phase(self, span_mm: f64) -> f64 {
        (3.0_f64.sqrt() / 2.0) * (self.depth_mm / span_mm)
    }

    fn ratio_at_span(self, span_mm: f64) -> f64 {
        self.bending_ratio(self.phase(span_mm))
    }

    fn bending_ratio(self, phase: f64) -> f64 {
        if phase == 0.0 {
            return 1.0;
        }
        if phase.is_infinite() {
            return 0.0;
        }
        self.shear_ratio(phase) / phase / (2.0 * self.flange_web_force_ratio + 0.5)
    }

    fn shear_ratio(self, phase: f64) -> f64 {
        if phase == 0.0 {
            return 0.0;
        }
        let edge_shear = (2.0 * self.flange_web_force_ratio * phase).min(1.0);
        let edge_angle = edge_shear.asin();
        let to_yield = FRAC_PI_2 - edge_angle;
        if phase <= to_yield {
            let half = phase / 2.0;
            (edge_angle + half).sin() * (half.sin() / half)
        } else {
            1.0 - (to_yield - edge_angle.cos()) / phase
        }
    }

    fn phase_at_shear(self, ratio: f64) -> f64 {
        if ratio >= 1.0 {
            return 0.5 / self.flange_web_force_ratio;
        }
        if self.flange_web_force_ratio == 0.0 && ratio > 1.0 / FRAC_PI_2 {
            return (FRAC_PI_2 - 1.0) / (1.0 - ratio);
        }
        let mut low: f64 = 0.0;
        let mut high = if self.flange_web_force_ratio == 0.0 {
            FRAC_PI_2
        } else {
            (0.5 / self.flange_web_force_ratio).min((FRAC_PI_2 - 1.0) / (1.0 - ratio))
        };
        for _ in 0..60 {
            let mid = low.midpoint(high);
            if self.shear_ratio(mid) < ratio {
                low = mid;
            } else {
                high = mid;
            }
        }
        low.midpoint(high)
    }
}
