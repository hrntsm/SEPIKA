//! RC 造の許容応力度と断面検定（RC 規準13〜18条・令82条による許容応力度計算）。

use crate::member_design_check::combine_incomplete_reasons;
use crate::{CheckOutcome, DesignCheck, DesignCtx, MemberForcesAt, MemberKind};
use sepika_core::model::{Material, Section};
use sepika_core::section_shape::SectionShape;

mod beam;
pub(crate) mod beam_bending_slab;
pub(crate) mod beam_flexure;
pub mod beam_reference;
mod beam_slab_qd1;
pub(crate) mod bond;
mod clear_span;
mod column;
/// RC 柱の短期設計せん断力用 ΣMy（崩壊メカニズム判定）。
pub mod column_mechanism;
pub mod joint;
mod provisions;
pub(crate) use column::{column_slenderness_issue, ColumnSupportSpan};
pub(crate) use provisions::{
    beam_minimum_tension_area, beam_provisions, column_member_provisions,
    column_provisions_at_length, ProvisionCheck,
};
pub mod wall;
/// 鉄筋コンクリート造耐震壁のせん断非線形特性（トリリニア Qc/βu/Qu）。
pub mod wall_nonlinear;

mod allowable;
pub(crate) mod attached;
pub use attached::AttachedSection;
mod design_shear;
pub(crate) mod section_props;
mod section_stress;
mod shear_capacity;

pub use beam::{beam_qd1_clear_span, beam_qd1_geometry, BeamQd1Geometry};
pub use beam_short_shear::RcBeamShortShear;
pub use beam_short_shear::ShearExtrema as RcBeamShearExtrema;
pub(crate) mod beam_short_shear;
pub(crate) use beam::{
    beam_column_bending_connections, beam_end_yield_nmm, beam_slab_unassigned, beam_supports_slab,
    column_transmits_bending, frame_end_positions, restrains_direction, transmits_bending,
};
pub use beam_bending_slab::RcBeamBending;
pub use beam_flexure::{rc_beam_bar_stresses, RcBeamBarStress};
pub(crate) use beam_slab_qd1::beam_qd1_slab_contribution;
pub use beam_slab_qd1::beam_qd1_slab_end_moments;
pub(crate) use bond::column_bond_scope;
pub use bond::RcBeamBondSpan;
pub use clear_span::{check_rc_column_clear_heights, rc_member_clear_span, RcClearSpanError};
pub(crate) use clear_span::{is_rc_column_target, rc_column_end_faces, rc_column_height_from_ends};
pub(crate) use column_mechanism::compute_column_mechanism;
pub use column_mechanism::{
    compute_column_mechanism_sum_my, design_axial_for_mechanism, ColumnMechanism,
    ColumnMechanismTopology,
};
pub use wall_nonlinear::{
    wall_shear_beta_s, wall_shear_crack, wall_shear_trilinear, WallShearTrilinear,
    WallShearTrilinearInput,
};

pub use crate::material_strength::{
    concrete_allowable_bond, concrete_allowable_compression, concrete_allowable_shear,
    concrete_allowable_shear_class, concrete_young_modulus, main_rebar_grade,
    rebar_allowable_shear, rebar_allowable_tension, rebar_sigma_y_of, shear_rebar_grade,
    young_ratio_n,
};

pub(crate) use allowable::*;
pub(crate) use design_shear::*;
pub(crate) use section_props::*;
pub(crate) use shear_capacity::*;

/// 単独の柱検定は断面応力度の照査に限る。告示第433号の照査は、主要支点を確認する通常の部材検定で扱う。
pub struct RcDesign;

#[derive(Clone, Copy)]
pub(crate) enum ColumnGravityMode<'a> {
    SingleOutcome,
    Ordinary {
        boundary_shear_issue: Option<&'static str>,
        qd1_hold: Option<&'a str>,
        qd2_alternative_holds: [Option<&'a str>; 2],
        long_shear_ends: Option<&'a [Option<[Option<f64>; 6]>; 2]>,
        require_same_position_gravity: bool,
        shear_response_error: Option<&'a str>,
        separate_provisions: bool,
        support_span: ColumnSupportSpan,
    },
}

impl ColumnGravityMode<'_> {
    fn requires_exact_gravity(self) -> bool {
        matches!(
            self,
            Self::Ordinary {
                require_same_position_gravity: true,
                ..
            }
        )
    }
}

impl DesignCheck for RcDesign {
    fn check(
        &self,
        forces: &MemberForcesAt,
        sec: &Section,
        mat: &Material,
        ctx: &DesignCtx,
    ) -> CheckOutcome {
        let (outcome, incomplete) = self.check_direct(forces, sec, mat, ctx);
        let torsion = crate::member_design_check::member_torsion_exclusion_reason(forces);
        if let Some(reason) = incomplete {
            return CheckOutcome::Skipped {
                reason: combine_incomplete_reasons(Some(reason), torsion)
                    .expect("未算定理由がある"),
            };
        }
        let mut first = crate::member_design_check::strength_outcomes(outcome, torsion)
            .next()
            .expect("強度検定結果は少なくとも1件");
        if let (CheckOutcome::Checked(result), Some(reason)) = (&mut first, torsion) {
            result.basis.push('。');
            result.basis.push_str(reason);
        }
        first
    }
}

impl RcDesign {
    /// 必要な断面力が欠落した場合、未算定理由と独立に確定した許容値超過を別の結果として返す。
    pub fn check_outcomes(
        &self,
        forces: &MemberForcesAt,
        sec: &Section,
        mat: &Material,
        ctx: &DesignCtx,
    ) -> impl Iterator<Item = CheckOutcome> {
        let (outcome, incomplete) = self.check_direct(forces, sec, mat, ctx);
        let incomplete = combine_incomplete_reasons(
            incomplete,
            crate::member_design_check::member_torsion_exclusion_reason(forces),
        );
        crate::member_design_check::strength_outcomes(outcome, incomplete.as_deref())
    }

    fn check_direct(
        &self,
        forces: &MemberForcesAt,
        sec: &Section,
        mat: &Material,
        ctx: &DesignCtx,
    ) -> (CheckOutcome, Option<String>) {
        if let Some(reason) = ctx.seismic_qd.as_ref().and_then(|qd| {
            qd.long_at.iter().find_map(|&(pos, components)| {
                MemberForcesAt::from_components(pos, components).err()
            })
        }) {
            return (
                CheckOutcome::Skipped {
                    reason: format!("重力参照の入力エラー。{reason}"),
                },
                None,
            );
        }
        let (outcome, incomplete, _) = self.check_with_gravity_mode(
            forces,
            sec,
            mat,
            ctx,
            None,
            ColumnGravityMode::SingleOutcome,
        );
        (outcome, incomplete)
    }

    pub(crate) fn check_with_gravity_mode(
        &self,
        forces: &MemberForcesAt,
        sec: &Section,
        mat: &Material,
        ctx: &DesignCtx,
        missing_shear_reference: Option<&str>,
        column_gravity: ColumnGravityMode,
    ) -> (
        CheckOutcome,
        Option<String>,
        Vec<sepika_core::diagnostic::Diagnostic>,
    ) {
        let mut warnings = Vec::new();
        let material_issue =
            crate::material_strength::main_rebar_category_issue(ctx.rebar_material.as_ref())
                .or_else(|| {
                    crate::material_strength::main_rebar_grade_requiring_approval(main_rebar_grade(
                        ctx.rebar_material.as_ref(),
                    ))
                    .map(|family| format!("{family}系主筋の認定に基づく許容応力度を確認できません"))
                })
                .map(|reason| format!("RC 検定: 断面「{}」の{reason}", sec.name));
        let shear_material_issue = crate::material_strength::shear_rebar_category_issue(
            sec,
            ctx.shear_rebar_material.as_ref(),
        );
        let main_rebar_valid = material_issue.is_none();
        let shear_rebar_valid = shear_material_issue.is_none();
        let beam = matches!(sec.shape, Some(SectionShape::RcBeamRect { .. }));
        let mut section_issue = None;
        let outcome = if let (false, true, true, Some(reason)) = (
            beam,
            main_rebar_valid,
            shear_rebar_valid,
            missing_shear_reference,
        ) {
            CheckOutcome::Skipped {
                reason: reason.into(),
            }
        } else {
            Self::check_section(
                forces,
                sec,
                mat,
                ctx,
                main_rebar_valid,
                shear_rebar_valid,
                missing_shear_reference,
                column_gravity,
                &mut section_issue,
                &mut warnings,
            )
        };
        let incomplete =
            combine_incomplete_reasons(material_issue, shear_material_issue.as_deref());
        let incomplete = if beam || incomplete.is_some() {
            combine_incomplete_reasons(incomplete, missing_shear_reference)
        } else {
            incomplete
        };
        let incomplete = combine_incomplete_reasons(incomplete, section_issue.as_deref());
        let strict_column_gravity = column_gravity.requires_exact_gravity();
        let incomplete = if let Some(qd) = ctx.seismic_qd.as_ref().filter(|qd| {
            strict_column_gravity && (shear_rebar_valid || qd.method != crate::QdMethod::Qd1)
        }) {
            [1, 2].into_iter().fold(incomplete, |reason, index| {
                combine_incomplete_reasons(
                    reason,
                    column_qd2_reference_issue(qd, forces.pos, index),
                )
            })
        } else {
            match sec.shape.as_ref() {
                Some(shape) if !shear_rebar_valid && missing_shear_reference.is_none() => {
                    column::gravity_shear_reference_issues(ctx, forces.pos, shape).fold(
                        incomplete,
                        |reason, reference_issue| {
                            combine_incomplete_reasons(reason, Some(reference_issue))
                        },
                    )
                }
                _ => incomplete,
            }
        };
        let incomplete = if let Some(mechanism) = column::qd1_mechanism(ctx) {
            let incomplete = [&mechanism.qy, &mechanism.qz]
                .into_iter()
                .filter_map(|direction| direction.as_ref().err())
                .fold(incomplete, |reason, axis_reason| {
                    combine_incomplete_reasons(reason, Some(axis_reason))
                });
            if mechanism.girder_yield_holds.iter().all(Option::is_none) {
                return (outcome, incomplete, warnings);
            }
            let torsion = crate::member_design_check::member_torsion_exclusion_reason(forces);
            let shear_detail = match &outcome {
                CheckOutcome::Checked(result) if incomplete.is_none() && torsion.is_none() => {
                    result
                        .components
                        .iter()
                        .find(|c| c.kind == crate::CheckKind::Shear)
                        .map(|c| c.detail.as_str())
                }
                _ => None,
            };
            mechanism
                .girder_yield_holds
                .iter()
                .flatten()
                .fold(incomplete, |reason, hold| {
                    if shear_detail.is_some_and(|detail| detail.contains(hold))
                        || reason
                            .as_deref()
                            .is_some_and(|reason| reason.contains(hold))
                    {
                        reason
                    } else {
                        combine_incomplete_reasons(reason, Some(hold))
                    }
                })
        } else {
            incomplete
        };
        (outcome, incomplete, warnings)
    }

    #[allow(clippy::too_many_arguments)]
    fn check_section(
        forces: &MemberForcesAt,
        sec: &Section,
        mat: &Material,
        ctx: &DesignCtx,
        main_rebar_valid: bool,
        shear_rebar_valid: bool,
        shear_issue: Option<&str>,
        column_gravity: ColumnGravityMode,
        section_issue: &mut Option<String>,
        warnings: &mut Vec<sepika_core::diagnostic::Diagnostic>,
    ) -> CheckOutcome {
        let (shape, fc_raw) =
            match Self::validate_section(sec, mat, ctx, main_rebar_valid, shear_rebar_valid) {
                Ok(input) => input,
                Err(reason) => return CheckOutcome::Skipped { reason },
            };
        match shape {
            SectionShape::RcBeamRect { rebar, .. } => beam::beam_check(
                forces,
                mat,
                ctx,
                shape,
                rebar,
                fc_raw,
                main_rebar_valid,
                shear_rebar_valid,
                shear_issue.is_none(),
                section_issue,
                warnings,
            ),
            _ => column::column_check(
                forces,
                mat,
                ctx,
                shape,
                fc_raw,
                main_rebar_valid,
                shear_rebar_valid,
                shear_issue.is_none(),
                column_gravity,
                section_issue,
                warnings,
            ),
        }
    }

    fn validate_section<'a>(
        sec: &'a Section,
        mat: &Material,
        ctx: &DesignCtx,
        main_rebar_valid: bool,
        shear_rebar_valid: bool,
    ) -> Result<(&'a SectionShape, f64), String> {
        let fc_raw = mat.fc.unwrap_or(0.0);
        if fc_raw <= 0.0 {
            return Err("RC 検定: Fc 未設定（Material.fc が None/0 です。コンクリート強度を設定してください）".into());
        }

        let (shape, rebar_unset) = match &sec.shape {
            Some(shape @ SectionShape::RcBeamRect { rebar, .. }) => (shape, rebar.is_unset()),
            Some(shape @ SectionShape::RcColumnRect { rebar, .. }) => (shape, rebar.is_unset()),
            Some(shape @ SectionShape::RcColumnCircle { rebar, .. }) => (shape, rebar.is_unset()),
            _ => {
                return Err("RC 検定: 配筋情報なし\
                             （Section.shape が RcBeamRect/\
                             RcColumnRect/RcColumnCircle ではありません）"
                    .into());
            }
        };
        if rebar_unset {
            return Err("RC 検定: 配筋が未入力です".into());
        }

        if ctx.rebar_material.is_none() {
            return Err(
                "RC 検定: 主筋の材料が未割当（断面に主筋の材料を割り当ててください）".into(),
            );
        }
        if ctx.shear_rebar_material.is_none() {
            return Err("RC 検定: せん断補強筋の材料が未割当\
                         （断面にせん断補強筋の材料を割り当ててください）"
                .into());
        }
        if let Err(reason) = shape.validate_rebar_size_materials(
            ctx.rebar_material.as_ref().filter(|_| main_rebar_valid),
            ctx.shear_rebar_material
                .as_ref()
                .filter(|_| shear_rebar_valid),
        ) {
            return Err(format!("RC 検定: {reason}"));
        }
        if let Some(msg) = sepika_core::material_grade::shear_rebar_material_issue(
            ctx.shear_rebar_material
                .as_ref()
                .filter(|_| shear_rebar_valid),
        ) {
            return Err(format!("RC 検定: {msg}"));
        }

        if matches!(shape, SectionShape::RcBeamRect { .. }) && ctx.kind == MemberKind::Column {
            return Err("RC 検定: 梁用断面を柱部材に割り当てています（用途不一致）".into());
        }
        if matches!(
            shape,
            SectionShape::RcColumnRect { .. } | SectionShape::RcColumnCircle { .. }
        ) && matches!(ctx.kind, MemberKind::Girder | MemberKind::Brace)
        {
            return Err("RC 検定: 柱用断面を梁部材に割り当てています（用途不一致）".into());
        }

        let rebar_issue = match shape {
            SectionShape::RcBeamRect { b, d, rebar } => rebar.validate(*b, *d).err(),
            SectionShape::RcColumnRect { b, d, rebar } => rebar.validate(*b, *d).err(),
            SectionShape::RcColumnCircle { d, rebar } => rebar.validate(*d).err(),
            _ => None,
        };
        if let Some(e) = rebar_issue {
            return Err(format!("RC 検定: 配筋が不整合です（{e}）"));
        }
        Ok((shape, fc_raw))
    }
}

#[cfg(test)]
mod tests;
