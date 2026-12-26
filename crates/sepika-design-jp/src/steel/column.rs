//! 鉄骨造柱の許容応力度検定。

use crate::material_strength::{steel_fs, steel_ft, SteelCompressionCurve};
use crate::{
    CheckComponent, CheckKind, CheckOutcome, CheckResult, DesignCtx, LoadTerm, MemberForcesAt,
};
use sepika_core::material_grade::resolve_steel_f;
use sepika_core::model::{Material, PropertyBasis, Section};
use sepika_core::section_shape::SectionShape;

use super::section::{
    effective_h::{
        flange_width_limit, resolved_lateral_buckling_j, web_width_limit, EffectiveHSection,
        WebCheck,
    },
    end_and_mid_parameters, steel_fb_h_asd2019, steel_warping_constant,
};
use super::{
    nonzero, safe_denom, section_modulus, shape_of, shear_component, strong_axis_h_tension,
    strong_axis_tension_bending_ratios, ShapeCategory,
};

fn confirmed_strong_modulus(sec: &Section) -> Option<f64> {
    let shape = sec.shape.as_ref()?;
    let (height_mm, _, _) = super::symmetric_h_web(sec)?;
    if sec.property_basis.depth != PropertyBasis::Shape || sec.depth != height_mm {
        return None;
    }
    if sec.property_basis.iy != PropertyBasis::Shape
        || !sec.iy.is_finite()
        || sec.iy <= 0.0
        || shape.try_calc_iy().ok()? != sec.iy
    {
        return None;
    }
    Some(section_modulus(sec.iy, height_mm / 2.0))
}

pub(super) fn strong_bending_material_failure(
    forces: &MemberForcesAt,
    sec: &Section,
    mat: &Material,
    ctx: &DesignCtx,
    f_cap_mpa: f64,
) -> Option<CheckOutcome> {
    let (sigma_b_mpa, ft_mpa, ratio) =
        strong_bending_material_excess_at_f(forces.mz?, sec, mat, ctx, f_cap_mpa)?;
    Some(CheckOutcome::Checked(CheckResult {
        basis: "強軸曲げ応力度だけで材料の許容上限を超えるため不適合".into(),
        detail: String::new(),
        components: vec![CheckComponent {
            section: crate::SectionCheck::at(
                forces,
                crate::SectionComparison::SteelStress {
                    demand_mpa: sigma_b_mpa,
                    allowable_mpa: ft_mpa,
                },
            ),
            kind: CheckKind::Bending,
            ratio,
            detail: format!("σbX={sigma_b_mpa:.4} N/mm², 材料許容上限={ft_mpa:.4} N/mm²"),
        }],
    }))
}

fn strong_bending_material_excess_at_f(
    mz_nmm: f64,
    sec: &Section,
    mat: &Material,
    ctx: &DesignCtx,
    f_mpa: f64,
) -> Option<(f64, f64, f64)> {
    let z_mm3 = confirmed_strong_modulus(sec)?;
    let m_only = MemberForcesAt::from_local(0.0, [0.0, 0.0, 0.0, 0.0, 0.0, mz_nmm]).ok()?;
    check_symmetric_h_plate_slenderness(&m_only, sec, mat).ok()?;
    let sigma_b_mpa = mz_nmm.abs() / z_mm3;
    let ft_mpa = steel_ft(f_mpa, ctx.term);
    let ratio = sigma_b_mpa / ft_mpa;
    (ratio.is_finite() && ratio > 1.0).then_some((sigma_b_mpa, ft_mpa, ratio))
}

pub(super) enum ColumnLateralBuckling {
    OutsideScope,
    NoStrongAxisBending,
    Confirmed(f64),
    Unconfirmed(&'static str),
}

impl ColumnLateralBuckling {
    pub(super) fn resolve(ctx: &DesignCtx, sec: &Section, forces: &MemberForcesAt) -> Self {
        if ctx.kind != crate::MemberKind::Column || !super::requires_h_section_verification(sec) {
            return Self::OutsideScope;
        }
        if forces.mz == Some(0.0) {
            return Self::NoStrongAxisBending;
        }
        match ctx.column_lateral_buckling_length {
            Some(Ok(length_mm)) if length_mm.is_finite() && length_mm > 0.0 => {
                Self::Confirmed(length_mm)
            }
            Some(Ok(_)) => {
                Self::Unconfirmed("実材軸長を有限な正値で取得できないため、横座屈長さは未算定です")
            }
            Some(Err(reason)) => Self::Unconfirmed(reason),
            None => {
                let span_mm = ctx.node_span_mm.unwrap_or(ctx.length);
                if span_mm.is_finite() && span_mm > 0.0 {
                    Self::Confirmed(span_mm)
                } else {
                    Self::Unconfirmed(super::INVALID_NODE_SPAN_FOR_LATERAL_BUCKLING)
                }
            }
        }
    }

    pub(super) fn length_mm(&self, physical_length_mm: f64) -> Option<f64> {
        match *self {
            Self::OutsideScope => Some(physical_length_mm),
            Self::Confirmed(length_mm) => Some(length_mm),
            Self::NoStrongAxisBending | Self::Unconfirmed(_) => None,
        }
    }
}

/// 上下対称H形鋼柱で全断面が引張となる応力度。
///
/// 最大引張応力度は σt+σby+σbz、最小応力度は σt-(σby+σbz)。
/// 最小応力度が0以上なら全断面が引張となる。
/// 二軸曲げを含むため、この判定は柱の通常検定と単一補剛区間の検定で共有する。
#[derive(Clone, Copy)]
pub(crate) struct SymmetricHFullTension {
    pub(crate) sigma_t_mpa: f64,
    pub(crate) strong_bending_mpa: f64,
    pub(crate) weak_bending_mpa: f64,
}

impl SymmetricHFullTension {
    pub(crate) fn resolve(forces: &MemberForcesAt, sec: &Section) -> Option<Self> {
        super::symmetric_h_web(sec)?;
        let positive = |value: f64| value.is_finite() && value > 0.0;
        if !positive(sec.area) {
            return None;
        }
        let (n, my, mz) = (forces.n?, forces.my?, forces.mz?);
        if !n.is_finite() || n <= 0.0 {
            return None;
        }
        let sigma_t_mpa = n / nonzero(sec.area);
        let strong_bending_mpa = if mz == 0.0 {
            0.0
        } else {
            if !positive(sec.iy) || !positive(sec.depth) {
                return None;
            }
            mz.abs() / nonzero(section_modulus(sec.iy, sec.depth / 2.0))
        };
        let weak_bending_mpa = if my == 0.0 {
            0.0
        } else {
            if !positive(sec.iz) || !positive(sec.width) {
                return None;
            }
            my.abs() / nonzero(section_modulus(sec.iz, sec.width / 2.0))
        };
        if ![sigma_t_mpa, strong_bending_mpa, weak_bending_mpa]
            .into_iter()
            .all(f64::is_finite)
        {
            return None;
        }
        (sigma_t_mpa >= strong_bending_mpa + weak_bending_mpa).then_some(Self {
            sigma_t_mpa,
            strong_bending_mpa,
            weak_bending_mpa,
        })
    }

    pub(crate) fn ratio(self, ft_mpa: f64) -> f64 {
        (self.sigma_t_mpa + self.strong_bending_mpa + self.weak_bending_mpa) / safe_denom(ft_mpa)
    }

    pub(crate) fn minimum_mpa(self) -> f64 {
        self.sigma_t_mpa - (self.strong_bending_mpa + self.weak_bending_mpa)
    }
}

pub(crate) fn check_symmetric_h_plate_slenderness(
    forces: &MemberForcesAt,
    sec: &Section,
    mat: &Material,
) -> Result<(), String> {
    check_h_plate_slenderness(forces, sec, mat, crate::MemberKind::Column)
}

pub(super) fn check_h_plate_slenderness(
    forces: &MemberForcesAt,
    sec: &Section,
    mat: &Material,
    kind: crate::MemberKind,
) -> Result<(), String> {
    let n = forces.n.ok_or("断面力Nが欠落しています")?;
    let my = forces.my.ok_or("断面力MYが欠落しています")?;
    let mz = forces.mz.ok_or("断面力MZが欠落しています")?;
    let shape = sec
        .shape
        .as_ref()
        .filter(|_| super::symmetric_h_web(sec).is_some())
        .ok_or("局部座屈の幅厚比照査に必要な上下対称H形鋼の断面形状を確認できません")?;
    let (height_mm, flange_width_mm, flange_thick_mm, web_thick_mm, root_r_mm) = match *shape {
        SectionShape::SteelH {
            height,
            width,
            flange_thick,
            web_thick,
            root_r,
        } => (height, width, flange_thick, web_thick, root_r),
        _ => unreachable!("上下対称H形鋼だけを検定する"),
    };
    let web_flat_mm = height_mm - 2.0 * flange_thick_mm - 2.0 * root_r_mm.unwrap_or(0.0);
    if sec.depth != height_mm
        || flange_width_mm < web_thick_mm
        || [web_flat_mm, flange_width_mm, flange_thick_mm, web_thick_mm]
            .iter()
            .any(|&v| !v.is_finite() || v <= 0.0)
        || root_r_mm.is_some_and(|r| r < 0.0)
    {
        return Err("局部座屈の幅厚比照査に必要なH形断面の寸法・全断面性能を確定できません".into());
    }

    let (compressed_flanges, compressed_web) = if my != 0.0 {
        weak_axis_compressed_plates(
            forces,
            sec,
            shape,
            flange_width_mm,
            flange_thick_mm,
            web_flat_mm,
        )?
    } else {
        let (compressed_flange, compressed_web) = if n > 0.0 {
            tension_compressed_plates(forces, sec, shape, height_mm, web_flat_mm)?
        } else {
            (true, true)
        };
        let flange_label = if n < 0.0 {
            "上下フランジ b/t"
        } else if mz > 0.0 {
            "上フランジ b/t"
        } else {
            "下フランジ b/t"
        };
        (
            compressed_flange
                .then_some(flange_label)
                .into_iter()
                .collect(),
            compressed_web,
        )
    };
    let mut reasons = Vec::new();
    let compressed_plates = compressed_flanges
        .into_iter()
        .map(|label| (label, flange_width_mm / 2.0, flange_thick_mm, true))
        .chain(compressed_web.then_some(("ウェブ d/t", web_flat_mm, web_thick_mm, false)));
    for (label, width_mm, thick_mm, is_flange) in compressed_plates {
        let f_mpa = resolve_steel_f(Some(mat), Some(thick_mm))
            .map_err(|reason| format!("{label} の幅厚比の限界値を算定できません。{reason}"))?;
        let limit = if is_flange {
            flange_width_limit(mat.young, f_mpa, label)?
        } else {
            web_width_limit(
                forces,
                kind,
                WebCheck::AxialBending,
                web_flat_mm * web_thick_mm,
                mat.young,
                f_mpa,
            )?
        };
        let ratio = width_mm / thick_mm;
        if !ratio.is_finite() {
            return Err(format!(
                "{label} の幅厚比または限界値を有限値で算定できません"
            ));
        }
        if ratio > limit {
            reasons.push(format!("{label}={ratio:.4}（上限 {limit:.4}）"));
        }
    }
    if reasons.is_empty() {
        Ok(())
    } else {
        Err(format!(
            "局部座屈の影響を省ける幅厚比の条件を満たさないため、軸曲げ検定は未算定です。{}",
            reasons.join("、"),
        ))
    }
}

fn weak_axis_compressed_plates(
    forces: &MemberForcesAt,
    sec: &Section,
    shape: &SectionShape,
    flange_width_mm: f64,
    flange_thick_mm: f64,
    web_flat_mm: f64,
) -> Result<(Vec<&'static str>, bool), String> {
    let n = forces.n.ok_or("断面力Nが欠落しています")?;
    let my = forces.my.ok_or("断面力MYが欠落しています")?;
    let mz = forces.mz.ok_or("断面力MZが欠落しています")?;
    let unresolved = "局部座屈の幅厚比照査に必要なH形断面の全断面性能を確定できません";
    if sec.width != flange_width_mm
        || [sec.property_basis.depth, sec.property_basis.width]
            .contains(&PropertyBasis::PendingShape)
    {
        return Err(unresolved.into());
    }
    let area_mm2 = sec
        .resolved_area()
        .map_err(|reason| format!("{unresolved}。{reason}"))?;
    if area_mm2 <= 0.0 {
        return Err(unresolved.into());
    }
    let iz_mm4 = plate_inertia(
        sec.property_basis.iz,
        sec.iz,
        "弱軸",
        || shape.try_calc_iz(),
        unresolved,
        false,
    )?;
    let strong_gradient_mpa_per_mm = if mz == 0.0 {
        0.0
    } else {
        let iy_mm4 = plate_inertia(
            sec.property_basis.iy,
            sec.iy,
            "強軸",
            || shape.try_calc_iy(),
            unresolved,
            false,
        )?;
        mz / iy_mm4
    };
    let weak_gradient_mpa_per_mm = my / iz_mm4;
    let axial_mpa = n / area_mm2;
    let flange_y_mm = (sec.depth - flange_thick_mm) / 2.0;
    let flange_z_mm = flange_width_mm / 2.0;
    let mut flanges = Vec::new();
    for (label, y_mm, z_mm) in [
        ("上フランジ（局所z−側） b/t", flange_y_mm, -flange_z_mm),
        ("上フランジ（局所z＋側） b/t", flange_y_mm, flange_z_mm),
        ("下フランジ（局所z−側） b/t", -flange_y_mm, -flange_z_mm),
        ("下フランジ（局所z＋側） b/t", -flange_y_mm, flange_z_mm),
    ] {
        let supported_edge_mpa = axial_mpa - strong_gradient_mpa_per_mm * y_mm;
        let free_edge_mpa = supported_edge_mpa + weak_gradient_mpa_per_mm * z_mm;
        if !supported_edge_mpa.is_finite() || !free_edge_mpa.is_finite() {
            return Err(
                "局部座屈の幅厚比照査に必要なフランジの合成面内応力度を有限値で算定できません"
                    .into(),
            );
        }
        if supported_edge_mpa.min(free_edge_mpa) < 0.0 {
            flanges.push(label);
        }
    }
    // ウェブ表面のMyによる応力度は、板厚方向で相殺するため面内圧縮の判定には用いない。
    let min_web_mpa = axial_mpa - strong_gradient_mpa_per_mm.abs() * (web_flat_mm / 2.0);
    if !min_web_mpa.is_finite() {
        return Err(
            "局部座屈の幅厚比照査に必要なウェブの合成面内応力度を有限値で算定できません".into(),
        );
    }
    Ok((flanges, min_web_mpa < 0.0))
}

pub(super) fn plate_inertia(
    basis: PropertyBasis,
    stored_mm4: f64,
    axis: &str,
    calculate: impl FnOnce() -> Result<f64, String>,
    unresolved: &str,
    require_shape_agreement: bool,
) -> Result<f64, String> {
    if basis == PropertyBasis::PendingShape || !stored_mm4.is_finite() || stored_mm4 <= 0.0 {
        return Err(format!(
            "{unresolved}。{axis}断面二次モーメントが未算定または不正です"
        ));
    }
    if basis == PropertyBasis::Shape || require_shape_agreement {
        let calculated_mm4 = calculate().map_err(|reason| format!("{unresolved}。{reason}"))?;
        let tolerance_mm4 = 8.0 * f64::EPSILON * stored_mm4.max(calculated_mm4);
        if !calculated_mm4.is_finite()
            || calculated_mm4 <= 0.0
            || (stored_mm4 - calculated_mm4).abs() > tolerance_mm4
        {
            return Err(format!(
                "{unresolved}。{axis}断面二次モーメントの記録値が現在の断面形状と一致しません"
            ));
        }
    }
    Ok(stored_mm4)
}

pub(super) fn full_section_area(
    sec: &Section,
    require_shape_agreement: bool,
) -> Result<f64, String> {
    let area_mm2 = sec.resolved_area()?;
    if require_shape_agreement && sec.property_basis.area == PropertyBasis::Supplied {
        let calculated_mm2 = sec
            .shape
            .as_ref()
            .ok_or("全断面積を照合する断面形状が未設定です")?
            .try_calc_area()?;
        let tolerance_mm2 = 8.0 * f64::EPSILON * area_mm2.max(calculated_mm2);
        if !calculated_mm2.is_finite()
            || calculated_mm2 <= 0.0
            || (area_mm2 - calculated_mm2).abs() > tolerance_mm2
        {
            return Err("全断面積の供給値が現在の断面形状と一致しません".into());
        }
    }
    Ok(area_mm2)
}

pub(super) enum HColumnCompressionSlenderness {
    Confirmed(f64),
    Partial {
        lower_bound: Option<f64>,
        reason: String,
    },
}

impl HColumnCompressionSlenderness {
    pub(super) fn resolve(sec: &Section, ctx: &DesignCtx, require_shape_agreement: bool) -> Self {
        let unresolved = "有効細長比と許容圧縮応力度に必要なH形断面性能を確定できません";
        let shape = || {
            sec.shape
                .as_ref()
                .ok_or_else(|| "形状算定に必要なH形断面の形状を確認できません".to_owned())
        };
        let area_mm2 = match full_section_area(sec, require_shape_agreement) {
            Ok(area_mm2) if area_mm2 > 0.0 => area_mm2,
            result => {
                let reason = result
                    .err()
                    .unwrap_or_else(|| "有限な正値が必要です".into());
                return Self::Partial {
                    lower_bound: None,
                    reason: format!("{unresolved}。全断面積を確認してください。{reason}"),
                };
            }
        };
        let lengths_mm = super::compression_buckling_lengths_mm(ctx, false);
        let axes = [
            (
                "強軸",
                plate_inertia(
                    sec.property_basis.iy,
                    sec.iy,
                    "強軸",
                    || shape()?.try_calc_iy(),
                    unresolved,
                    require_shape_agreement,
                ),
            ),
            (
                "弱軸",
                plate_inertia(
                    sec.property_basis.iz,
                    sec.iz,
                    "弱軸",
                    || shape()?.try_calc_iz(),
                    unresolved,
                    require_shape_agreement,
                ),
            ),
        ];
        let mut lower_bound = None::<f64>;
        let mut reasons = Vec::new();
        for ((axis, inertia), length_mm) in axes.into_iter().zip(lengths_mm) {
            let lambda = inertia.and_then(|inertia_mm4| {
                if !length_mm.is_finite()
                    || length_mm < 0.0
                    || (length_mm == 0.0 && ctx.length != 0.0)
                {
                    return Err(format!(
                        "有効細長比と許容圧縮応力度に必要な{axis}の座屈長さを確定できません"
                    ));
                }
                let radius_mm = (inertia_mm4 / area_mm2).sqrt();
                let lambda = length_mm / radius_mm;
                if !radius_mm.is_finite() || radius_mm <= 0.0 || !lambda.is_finite() {
                    return Err(format!("{axis}の有効細長比を有限値で算定できません"));
                }
                Ok(lambda)
            });
            match lambda {
                Ok(lambda) => {
                    lower_bound = Some(lower_bound.map_or(lambda, |bound| bound.max(lambda)))
                }
                Err(reason) => reasons.push(reason),
            }
        }
        if reasons.is_empty() {
            Self::Confirmed(lower_bound.expect("両軸の有効細長比を確認済み"))
        } else {
            Self::Partial {
                lower_bound,
                reason: reasons.join("。"),
            }
        }
    }

    pub(super) fn lower_bound(&self) -> Option<f64> {
        match self {
            Self::Confirmed(lambda) => Some(*lambda),
            Self::Partial { lower_bound, .. } => *lower_bound,
        }
    }

    pub(super) fn reason(&self) -> Option<&str> {
        match self {
            Self::Confirmed(_) => None,
            Self::Partial { reason, .. } => Some(reason),
        }
    }

    pub(super) fn allowable_compression_limit(
        &self,
        curve: &SteelCompressionCurve,
        term: LoadTerm,
    ) -> Option<(f64, &'static str)> {
        let lambda = self.lower_bound()?;
        let mut fc_mpa = curve.allowable(lambda, term);
        let label = if self.reason().is_some() {
            if lambda <= curve.transition {
                // 境界直後の許容値は丸められた係数により境界値より大きくなり得る。
                fc_mpa = fc_mpa.max(curve.elastic_upper_bound(term));
            }
            "fc上限"
        } else {
            "fc"
        };
        (fc_mpa.is_finite() && fc_mpa > 0.0).then_some((fc_mpa, label))
    }
}

fn tension_compressed_plates(
    forces: &MemberForcesAt,
    sec: &Section,
    shape: &SectionShape,
    height_mm: f64,
    web_flat_mm: f64,
) -> Result<(bool, bool), String> {
    let n = forces.n.ok_or("断面力Nが欠落しています")?;
    let mz = forces.mz.ok_or("断面力MZが欠落しています")?;
    let unresolved = "局部座屈の幅厚比照査に必要なH形断面の全断面性能を確定できません";
    let area_mm2 = sec
        .resolved_area()
        .map_err(|reason| format!("{unresolved}。{reason}"))?;
    if sec.property_basis.depth == PropertyBasis::PendingShape || area_mm2 <= 0.0 {
        return Err(unresolved.into());
    }
    let iy_mm4 = plate_inertia(
        sec.property_basis.iy,
        sec.iy,
        "強軸",
        || shape.try_calc_iy(),
        unresolved,
        false,
    )?;

    let tension_mpa = n / area_mm2;
    let gradient_mpa_per_mm = mz.abs() / iy_mm4;
    let flange_bending_mpa = gradient_mpa_per_mm * (height_mm / 2.0);
    let web_bending_mpa = gradient_mpa_per_mm * (web_flat_mm / 2.0);
    if [tension_mpa, flange_bending_mpa, web_bending_mpa]
        .iter()
        .any(|v| !v.is_finite())
    {
        return Err("局部座屈の幅厚比照査に必要な合成応力度を有限値で算定できません".into());
    }
    Ok((
        flange_bending_mpa > tension_mpa,
        web_bending_mpa > tension_mpa,
    ))
}

pub(super) fn check_column(
    forces: &MemberForcesAt,
    sec: &Section,
    ctx: &DesignCtx,
    a: ColumnAllowables,
    lambda: f64,
    lateral_buckling: &ColumnLateralBuckling,
    effective: Option<&EffectiveHSection>,
) -> CheckOutcome {
    let (Some(n), Some(my), Some(mz)) = (forces.n, forces.my, forces.mz) else {
        return CheckOutcome::Skipped {
            reason: "軸力Nまたは曲げMy・Mzが欠落しています".into(),
        };
    };
    let (shape, _, _) = shape_of(sec);
    let ColumnAllowables {
        area,
        z_strong,
        z_weak,
        ft: ft_val,
        fc: fc_val,
        fb_strong,
        fb_weak,
        fs: fs_val,
    } = a;
    let bending = super::BendingStresses::new(mz, my, z_strong, z_weak);
    let (sigma_bx, sigma_by) = (bending.strong, bending.weak);
    let full_tension = (!matches!(lateral_buckling, ColumnLateralBuckling::OutsideScope))
        .then(|| SymmetricHFullTension::resolve(forces, sec))
        .flatten();
    let buckling_note =
        if ctx.lk_y.unwrap_or(ctx.length) == 0.0 && ctx.lk_z.unwrap_or(ctx.length) == 0.0 {
            "（座屈長さ0のため座屈無視 λ=0）"
        } else {
            ""
        };

    let sigma_t = n / area;
    let tension_bending = strong_axis_h_tension(forces, sec)
        .then(|| strong_axis_tension_bending_ratios(sigma_t, sigma_bx, ft_val, fb_strong));
    let (strong_ratio, weak_ratio) = bending.ratios(shape, fb_strong, fb_weak);
    let combined_ratio = |axial_ratio: f64| axial_ratio + strong_ratio + weak_ratio;

    let effective_ratios = effective.map(|effective| {
        let axial_mpa = effective.axial_compression_mpa(n);
        let [compressive_bending_mpa, tensile_bending_mpa] = effective.bending_stresses_mpa(n, mz);
        let compression =
            axial_mpa / safe_denom(fc_val) + compressive_bending_mpa / safe_denom(fb_strong);
        let tension = (tensile_bending_mpa - axial_mpa).max(0.0) / safe_denom(ft_val);
        (
            axial_mpa,
            compressive_bending_mpa,
            tensile_bending_mpa,
            compression,
            tension,
        )
    });
    let (axial_stress, ratio_axial_bend, axial_basis) = if let Some((
        axial_mpa,
        _,
        _,
        compression,
        tension,
    )) = effective_ratios
    {
        (
            axial_mpa,
            compression.max(tension),
            "9.1(3)の有効断面による圧縮+強軸曲げ: 式(6.1)・(6.2)",
        )
    } else if n < 0.0 {
        let sigma_c = n.abs() / area;
        let ratio = combined_ratio(sigma_c / safe_denom(fc_val));
        (sigma_c, ratio, "圧縮+曲げ: σc/fc(座屈考慮)+ΣσB/fb")
    } else if let Some(full) = full_tension {
        let basis = if full.strong_bending_mpa == 0.0 && full.weak_bending_mpa == 0.0 {
            "引張: σt/ft"
        } else if full.weak_bending_mpa == 0.0 {
            "引張+強軸曲げ: 式(6.3) Rt=(σt+σby)/ft（全断面引張のため横座屈を考慮しない）"
        } else if full.strong_bending_mpa == 0.0 {
            "引張+弱軸曲げ: Rt=(σt+σbz)/ft（全断面引張）"
        } else {
            "引張+二軸曲げ（全断面引張）: Rt=(σt+σby+σbz)/ft（二軸への準用、横座屈を考慮しない）"
        };
        (full.sigma_t_mpa, full.ratio(ft_val), basis)
    } else if let Some(ratios) = &tension_bending {
        (
            sigma_t,
            ratios.governing(),
            if mz == 0.0 {
                "引張: σt/ft"
            } else {
                "引張+強軸曲げ: 式(6.3)・(6.4)"
            },
        )
    } else {
        let ratio = combined_ratio(sigma_t / safe_denom(ft_val));
        (sigma_t, ratio, "引張+曲げ: σt/ft+ΣσB/fb")
    };

    let term_label = match ctx.term {
        LoadTerm::Long => "長期",
        LoadTerm::Short => "短期",
    };
    let mut basis =
        format!("鋼構造許容応力度設計規準 {term_label} 柱: {axial_basis}{buckling_note}");
    if n < 0.0 {
        basis.push_str("。許容圧縮応力度は");
        basis.push_str(ctx.steel_compression_method.label());
    }
    let (fb_strong_detail, ratio_label) = if full_tension.is_some() {
        ("fbX=対象外（全断面引張）".into(), "軸曲げ比")
    } else {
        match lateral_buckling {
            ColumnLateralBuckling::Unconfirmed(_) => {
                (format!("fbX上限={fb_strong:.4} N/mm²"), "軸曲げ比の下限")
            }
            ColumnLateralBuckling::NoStrongAxisBending => {
                ("fbX=対象外（強軸曲げなし）".into(), "軸曲げ比")
            }
            _ => (format!("fbX={fb_strong:.4} N/mm²"), "軸曲げ比"),
        }
    };
    let lateral_detail = if full_tension.is_some() {
        String::new()
    } else {
        match *lateral_buckling {
            ColumnLateralBuckling::Confirmed(length_mm) => {
                let mut detail = format!("採用横座屈長さ lb={length_mm} mm");
                if ctx
                    .steel_attr
                    .as_ref()
                    .is_some_and(|a| a.column_lateral_buckling_end_supports.is_some())
                {
                    detail.push_str("（両実材端で横移動・ねじれを拘束し、中間横補剛なしを確認）");
                } else if ctx.node_span_mm == Some(length_mm) {
                    detail.push_str("（節点間距離の既定値）");
                }
                if ctx
                    .steel_attr
                    .as_ref()
                    .is_some_and(|a| a.lb_direct.is_some())
                {
                    detail.push_str("。梁用のlb直接入力は不使用");
                }
                detail
            }
            _ => String::new(),
        }
    };
    let axial_bending = CheckComponent {
        section: crate::SectionCheck::at(
            forces,
            crate::SectionComparison::SteelInteraction {
                axial_mpa: axial_stress,
                strong_mpa: sigma_bx,
                weak_mpa: sigma_by,
                compression_limit_mpa: (n < 0.0).then_some(fc_val),
                tension_limit_mpa: ft_val,
                strong_limit_mpa: if let Some(full) = full_tension {
                    (full.strong_bending_mpa != 0.0).then_some(ft_val)
                } else {
                    (!matches!(lateral_buckling, ColumnLateralBuckling::NoStrongAxisBending))
                        .then_some(fb_strong)
                },
                weak_limit_mpa: fb_weak,
                effective_edges_mpa: effective_ratios
                    .map(|(_, compression, tension, _, _)| [compression, tension]),
            },
        ),
        kind: CheckKind::AxialBending,
        ratio: ratio_axial_bend,
        detail: if let Some((
            effective,
            (axial_mpa, compressive_bending_mpa, tensile_bending_mpa, compression, tension),
        )) = effective.zip(effective_ratios)
        {
            format!(
                "{}。σc={axial_mpa:.4} N/mm², 圧縮側曲げ={compressive_bending_mpa:.4} N/mm², 引張側曲げ={tensile_bending_mpa:.4} N/mm², fc={fc_val:.4} N/mm², {fb_strong_detail}, ft={ft_val:.4} N/mm², 式(6.1) 圧縮側={compression:.4}, 式(6.2) 引張側={tension:.4}, {ratio_label}={ratio_axial_bend:.4}",
                effective.detail(n, mz),
            )
        } else if let Some(full) = full_tension {
            format!(
                "全断面引張: A_N={area:.4} mm², σt={sigma_t:.4} N/mm², \
                 σby(強軸)={:.4} N/mm², σbz(弱軸)={:.4} N/mm², ft={ft_val:.4} N/mm², \
                 最小応力度 σt-(σby+σbz)={:.4} N/mm², Rt=(σt+σby+σbz)/ft={ratio_axial_bend:.4}, \
                 {fb_strong_detail}, {ratio_label}={ratio_axial_bend:.4}",
                full.strong_bending_mpa,
                full.weak_bending_mpa,
                full.minimum_mpa(),
            )
        } else if let Some(ratios) = tension_bending {
            if mz == 0.0 {
                format!(
                    "A_N={area:.4} mm², σt={sigma_t:.4} N/mm², ft={ft_val:.4} N/mm², \
                     {ratio_label}={ratio_axial_bend:.4}"
                )
            } else {
                let compression_detail = match lateral_buckling {
                    ColumnLateralBuckling::Unconfirmed(_) => "未算定".to_owned(),
                    _ => format!("{:.4}", ratios.compression),
                };
                format!(
                    "A_N={area:.4} mm², Zt=Zc={z_strong:.4} mm³, σt={sigma_t:.4} N/mm², \
                     σbt=σbc={sigma_bx:.4} N/mm², ft={ft_val:.4} N/mm², {fb_strong_detail}, \
                     式(6.3) 引張側={:.4}, 式(6.4) 曲げ圧縮側={compression_detail}, \
                     {ratio_label}={ratio_axial_bend:.4}",
                    ratios.tension,
                )
            }
        } else {
            let axial_limit = if n < 0.0 {
                format!("fc={fc_val:.4} N/mm²")
            } else {
                format!("ft={ft_val:.4} N/mm²")
            };
            format!(
                "σax={:.4} N/mm², σbX={:.4} N/mm², σbY={:.4} N/mm², {axial_limit}, {fb_strong_detail}, \
fbY={:.4} N/mm², λ={:.3}, {ratio_label}={:.4}",
                axial_stress, sigma_bx, sigma_by, fb_weak, lambda, ratio_axial_bend,
            )
        },
    };
    let mut components = vec![axial_bending];
    components.extend(shear_component(forces, sec, ctx, fs_val));
    CheckOutcome::Checked(CheckResult {
        basis,
        detail: lateral_detail,
        components,
    })
}

#[derive(Clone, Copy)]
pub(crate) struct ColumnAllowables {
    pub area: f64,
    pub z_strong: f64,
    pub z_weak: f64,
    pub ft: f64,
    pub fc: f64,
    pub fb_strong: f64,
    pub fb_weak: f64,
    pub fs: f64,
}

pub(crate) fn column_allowables(
    sec: &Section,
    mat: &Material,
    ctx: &DesignCtx,
    f: f64,
    fc_val: f64,
    lateral: Option<(f64, Option<(f64, f64)>)>,
    require_shape_agreement: bool,
) -> Result<ColumnAllowables, String> {
    let term = ctx.term;
    let h = sec.depth;
    let b = sec.width;
    let area = nonzero(sec.area);
    let z_strong = nonzero(section_modulus(sec.iy, h / 2.0));
    let z_weak = nonzero(section_modulus(sec.iz, b / 2.0));

    let (shape, _, _) = shape_of(super::buckling_section(ctx, sec));

    let ft_val = steel_ft(f, term);
    let fs_val = steel_fs(f, term);

    let fb_strong = match (shape, lateral) {
        (ShapeCategory::H, Some((lb_mm, span_parameters))) if lb_mm > 1e-9 => {
            let (sec, mat, f) = super::buckling_inputs(ctx, sec, mat, f)?;
            let (_, tf, _) = shape_of(sec);
            let z_strong = nonzero(section_modulus(sec.iy, sec.depth / 2.0));
            let iz = sec.iz;
            let iw = steel_warping_constant(sec, tf);
            let j = resolved_lateral_buckling_j(sec, require_shape_agreement)?;
            let e = mat.young;
            let g = mat.shear_modulus();
            let (c, p_lambda_b) = span_parameters.unwrap_or_else(|| end_and_mid_parameters(ctx));
            if span_parameters.is_some()
                && [lb_mm, iz, iw, j, e, g, z_strong, f]
                    .into_iter()
                    .any(|value| !value.is_finite() || value <= 0.0)
            {
                return Err("横座屈に必要な断面性能・材料定数・補剛区間長を確定できません".into());
            }
            steel_fb_h_asd2019(f, term, lb_mm, iz, iw, j, e, g, z_strong, c, p_lambda_b).min(ft_val)
        }
        _ => ft_val,
    };
    let fb_weak = ft_val;

    Ok(ColumnAllowables {
        area,
        z_strong,
        z_weak,
        ft: ft_val,
        fc: fc_val,
        fb_strong,
        fb_weak,
        fs: fs_val,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::steel::test_support::{h_section, mat, rect_section};
    use crate::steel::SteelDesign;
    use crate::{DesignCheck, MemberKind};

    #[test]
    fn test_column_check_detail_fragments_assigned_to_intended_components() {
        let sec = h_section(300.0, 300.0, 10.0, 15.0);
        let mat_v = mat("SN400");
        let forces = MemberForcesAt {
            pos: 0.0,
            n: Some(-500_000.0),
            qy: Some(20_000.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(20e6),
            mz: Some(50e6),
        };
        let ctx = DesignCtx {
            term: LoadTerm::Long,
            kind: MemberKind::Column,
            length: 3500.0,
            lk_y: Some(3500.0),
            lk_z: Some(3500.0),
            column_lateral_buckling_length: Some(Ok(3500.0)),
            ..Default::default()
        };
        let result = SteelDesign
            .check(&forces, &sec, &mat_v, &ctx)
            .unwrap_checked();
        let axial_bending = result
            .components
            .iter()
            .find(|c| c.kind == crate::CheckKind::AxialBending)
            .expect("AxialBending component が存在するはず");
        let shear = result
            .components
            .iter()
            .find(|c| c.kind == crate::CheckKind::Shear)
            .expect("Shear component が存在するはず");
        assert!(axial_bending.detail.contains("軸曲げ比"));
        assert!(!shear.detail.contains("軸曲げ比"));
        assert!(shear.detail.contains("せん断比"));
        assert!(!axial_bending.detail.contains("せん断比"));
    }

    #[test]
    fn test_column_check_pipe_combines_biaxial_sigma_b() {
        let mut sec = rect_section(300.0, 300.0, "PIPE-300x12");
        sec.iz = sec.iy;
        sec.thickness = Some(12.0);
        let mat_v = mat("SN400");
        let forces_x_only = MemberForcesAt {
            pos: 0.0,
            n: Some(-100_000.0),
            qy: Some(0.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(30e6),
        };
        let forces_biaxial = MemberForcesAt {
            pos: 0.0,
            n: Some(-100_000.0),
            qy: Some(0.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(30e6 / std::f64::consts::SQRT_2),
            mz: Some(30e6 / std::f64::consts::SQRT_2),
        };
        let ctx = DesignCtx {
            term: LoadTerm::Long,
            kind: MemberKind::Column,
            length: 3000.0,
            lk_y: Some(3000.0),
            lk_z: Some(3000.0),
            ..Default::default()
        };
        let r1 = SteelDesign
            .check(&forces_x_only, &sec, &mat_v, &ctx)
            .unwrap_checked();
        let r2 = SteelDesign
            .check(&forces_biaxial, &sec, &mat_v, &ctx)
            .unwrap_checked();
        assert!(
            (r1.ratio() - r2.ratio()).abs() < 1e-6,
            "pipe combined sigma_b mismatch: {} vs {}",
            r1.ratio(),
            r2.ratio()
        );
    }

    #[test]
    fn test_column_length_zero_ignores_buckling() {
        let mut sec = rect_section(300.0, 300.0, "一般断面");
        sec.thickness = Some(20.0);
        let mat_v = mat("SN400");
        let forces = MemberForcesAt {
            pos: 0.0,
            n: Some(-100_000.0),
            qy: Some(0.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(0.0),
        };
        let ctx = DesignCtx {
            term: LoadTerm::Long,
            kind: MemberKind::Column,
            length: 0.0,
            lk_y: Some(0.0),
            lk_z: Some(0.0),
            ..Default::default()
        };
        let result = SteelDesign
            .check(&forces, &sec, &mat_v, &ctx)
            .unwrap_checked();
        assert!(result.basis.contains("座屈無視"));
        let expected = 0.007_092_198_581_560_284;
        assert!((result.ratio() - expected).abs() < 1e-6);
    }

    #[test]
    fn test_column_equal_buckling_lengths_use_the_smaller_radius() {
        let mut sec = rect_section(300.0, 200.0, "一般断面");
        sec.thickness = Some(12.0);
        let mat_v = mat("SN400");
        let forces = MemberForcesAt {
            pos: 0.0,
            n: Some(-100_000.0),
            qy: Some(0.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(0.0),
        };
        let ctx = DesignCtx {
            term: LoadTerm::Long,
            kind: MemberKind::Column,
            length: 4000.0,
            lk_y: Some(4000.0),
            lk_z: Some(4000.0),
            ..Default::default()
        };
        let result = SteelDesign
            .check(&forces, &sec, &mat_v, &ctx)
            .unwrap_checked();

        // 弱軸細長比69.2820に対する長期許容圧縮応力度は118.1402 N/mm²。
        let expected = 0.014_107_530_595_197_284;
        assert!(
            (result.ratio() - expected).abs() < 1e-9,
            "ratio={} expected(i_min)={}",
            result.ratio(),
            expected
        );
    }

    #[test]
    fn test_column_lk_z_only_governs_weak_axis_slenderness() {
        let mut sec = rect_section(100.0, 300.0, "一般断面");
        sec.thickness = Some(12.0);
        let mat_v = mat("SN400");
        let forces = MemberForcesAt {
            pos: 0.0,
            n: Some(-50_000.0),
            qy: Some(0.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(0.0),
        };
        let ctx_base = DesignCtx {
            term: LoadTerm::Long,
            kind: MemberKind::Column,
            length: 3000.0,
            lk_y: Some(3000.0),
            lk_z: Some(3000.0),
            ..Default::default()
        };
        let base = SteelDesign
            .check(&forces, &sec, &mat_v, &ctx_base)
            .unwrap_checked();

        let ctx_long_z = DesignCtx {
            term: LoadTerm::Long,
            kind: MemberKind::Column,
            length: 3000.0,
            lk_y: Some(3000.0),
            lk_z: Some(9000.0),
            ..Default::default()
        };
        let long_z = SteelDesign
            .check(&forces, &sec, &mat_v, &ctx_long_z)
            .unwrap_checked();

        assert!(
            long_z.ratio() > base.ratio(),
            "lk_z を伸ばすと検定比が上がるはず: base={} long_z={}",
            base.ratio(),
            long_z.ratio()
        );
    }

    #[test]
    fn test_column_check_fb_basis_asd2019_matches_hand_calc() {
        let sec = h_section(400.0, 200.0, 8.0, 13.0);
        let mat_v = mat("SN400B");
        let forces = MemberForcesAt {
            pos: 0.0,
            n: Some(-50_000.0),
            qy: Some(0.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(5e7),
        };
        let ctx = DesignCtx {
            term: LoadTerm::Long,
            kind: MemberKind::Column,
            length: 3500.0,
            lk_y: Some(3500.0),
            lk_z: Some(3500.0),
            column_lateral_buckling_length: Some(Ok(3500.0)),
            ..Default::default()
        };
        let result = SteelDesign
            .check(&forces, &sec, &mat_v, &ctx)
            .unwrap_checked();

        let f = 235.0;
        let z_strong = sec.iy / (sec.depth / 2.0);
        let iw = steel_warping_constant(&sec, 13.0);
        let e = mat_v.young;
        let g = 79_000.0;
        let (c, p_lambda_b) = end_and_mid_parameters(&ctx);
        let fb_expected = steel_fb_h_asd2019(
            f,
            LoadTerm::Long,
            3500.0,
            sec.iz,
            iw,
            sec.j,
            e,
            g,
            z_strong,
            c,
            p_lambda_b,
        );
        assert!(
            crate::full_detail(&result).contains(&format!("fbX={:.4}", fb_expected)),
            "detail={}",
            crate::full_detail(&result)
        );
    }
}
