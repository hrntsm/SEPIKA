//! 鉄筋コンクリート造柱の断面検定（RC 規準14条: 軸力・軸力+曲げ・せん断）。

use super::{
    axis_props_from_shape, legacy_column_design_shear, rc_allow, rebar_info_from_shape,
    rebar_sigma_y_of, shear_alpha, shear_rebar_grade, AxisProps, ColumnGravityMode,
    ColumnMechanism,
};
use crate::member_design_check::combine_incomplete_reasons;
use crate::ultimate::rc_props::RcDirection;
use crate::{
    CheckComponent, CheckKind, CheckOutcome, CheckResult, DesignCtx, LoadTerm, MemberForcesAt,
    MemberKind, QdMethod,
};
use sepika_core::model::Material;
use sepika_core::section_shape::SectionShape;

use super::section_stress;

const MAX_SHEAR_ALPHA: f64 = 1.5;

pub(super) fn qd1_mechanism(ctx: &DesignCtx) -> Option<&ColumnMechanism> {
    ctx.column_sum_my.as_ref().filter(|mechanism| {
        ctx.kind == MemberKind::Column
            && ctx.term == LoadTerm::Short
            && !ctx.rc_damage_control
            && ctx.seismic_qd.as_ref().map_or_else(
                || mechanism.excluded_girder_axes.contains(&true),
                |qd| qd.method != QdMethod::Qd2,
            )
    })
}

fn response_shear_without_qd(
    ctx: &DesignCtx,
    forces: &MemberForcesAt,
) -> (Option<f64>, Option<f64>) {
    let [excluded_y, excluded_z] =
        qd1_mechanism(ctx).map_or([false; 2], |m| m.excluded_girder_axes);
    (
        forces.qy.filter(|_| !excluded_y).map(f64::abs),
        forces.qz.filter(|_| !excluded_z).map(f64::abs),
    )
}

fn girder_yield_note(ctx: &DesignCtx, demand_n: [Option<f64>; 2]) -> String {
    let mut detail = String::new();
    if let Some(mechanism) = qd1_mechanism(ctx) {
        for (reason, demand_n) in mechanism.girder_yield_holds.iter().zip(demand_n) {
            if let (Some(reason), Some(demand_n)) = (reason, demand_n.filter(|q| q.is_finite())) {
                use std::fmt::Write;
                write!(
                    detail,
                    "。{reason}（採用した設計用せん断力 {demand_n:.1} N）"
                )
                .unwrap();
            }
        }
    }
    detail
}

fn gravity_shear_reference_issue(
    ctx: &DesignCtx,
    pos: f64,
    q_index: usize,
) -> Option<&'static str> {
    let qd = ctx.seismic_qd.as_ref().filter(|_| !ctx.rc_damage_control)?;
    super::design_shear::column_qd2_reference_issue(qd, pos, q_index)
}

pub(super) fn gravity_shear_reference_issues<'a>(
    ctx: &'a DesignCtx,
    pos: f64,
    shape: &'a SectionShape,
) -> impl Iterator<Item = &'static str> + 'a {
    let column = matches!(
        shape,
        SectionShape::RcColumnRect { .. } | SectionShape::RcColumnCircle { .. }
    );
    [(RcDirection::Strong, 1), (RcDirection::Weak, 2)]
        .into_iter()
        .filter(move |(direction, _)| {
            column
                && axis_props_from_shape(shape, *direction, true)
                    .is_some_and(|props| ctx.term == LoadTerm::Long || props.pw <= 0.002)
        })
        .filter_map(move |(_, index)| gravity_shear_reference_issue(ctx, pos, index))
}

#[allow(clippy::too_many_arguments)]
fn seismic_column_design_shear(
    ctx: &DesignCtx,
    forces: &MemberForcesAt,
    methods: &mut [Option<QdMethod>; 2],
    fallback_qy: Option<f64>,
    fallback_qz: Option<f64>,
    shear_rebar_valid: bool,
    strict_gravity: bool,
    boundary_shear_only: bool,
    qd2_alternative_holds: [Option<&str>; 2],
    incomplete: &mut Option<String>,
) -> (Option<f64>, Option<f64>) {
    let qd = ctx.seismic_qd.as_ref().expect("設計用せん断力を使う条件");
    if qd.method != QdMethod::Qd2 && !(qd.clear_length.is_finite() && qd.clear_length > 0.0) {
        *incomplete = combine_incomplete_reasons(
            incomplete.take(),
            Some("QD1用の内法高さは有限な正値でなければなりません"),
        );
        return (None, None);
    }
    let mechanism = qd1_mechanism(ctx);
    let mut demand = |q_signed: Option<f64>,
                      q_index: usize,
                      sum_my: Option<&Result<Option<f64>, String>>,
                      fallback| {
        if let Some(reason) = qd2_alternative_holds[q_index - 1] {
            *incomplete = combine_incomplete_reasons(incomplete.take(), Some(reason));
            return None;
        }
        if ctx.rc_attached.in_plane(q_index - 1) {
            let moment = sum_my.and_then(|s| s.as_ref().ok()).copied().flatten();
            return match super::design_shear::attached_column_demand(
                ctx, forces.pos, q_signed, q_index, moment,
            ) {
                Ok((value, method)) => {
                    methods[q_index - 1] = Some(method);
                    Some(value)
                }
                Err(reason) => {
                    *incomplete = combine_incomplete_reasons(incomplete.take(), Some(reason));
                    None
                }
            };
        }
        let mut adjusted;
        let qd = if ctx.rc_attached.active() && qd.method != QdMethod::Qd2 {
            adjusted = qd.clone();
            match ctx.rc_attached.span(q_index - 1, qd.clear_length) {
                Ok(span) => adjusted.clear_length = span,
                Err(reason) => {
                    *incomplete = combine_incomplete_reasons(incomplete.take(), Some(reason));
                    return None;
                }
            }
            &adjusted
        } else {
            qd
        };
        if let Some(hold) = mechanism.and_then(|m| m.girder_yield_holds[q_index - 1].as_deref()) {
            let Some(Ok(Some(sum_my))) = sum_my else {
                return None;
            };
            return match super::design_shear::column_design_shear_with_confirmed_mechanism(
                qd, forces.pos, q_signed, q_index, *sum_my,
            ) {
                Ok((value, method)) => {
                    methods[q_index - 1] = Some(method);
                    Some(value)
                }
                Err(reason) => {
                    *incomplete = combine_incomplete_reasons(
                        incomplete.take(),
                        Some(&format!("{hold}。{reason}")),
                    );
                    None
                }
            };
        }
        if !strict_gravity
            && !boundary_shear_only
            && !shear_rebar_valid
            && gravity_shear_reference_issue(ctx, forces.pos, q_index).is_some()
        {
            return None;
        }
        let sum_my = match (qd.method, sum_my) {
            (QdMethod::Qd2, _) => 0.0,
            (_, Some(Err(_))) => return None,
            (_, Some(Ok(Some(sum_my)))) => *sum_my,
            _ if ctx
                .rebar_material
                .as_ref()
                .is_some_and(crate::material_strength::approved_main_rebar_fy_missing) =>
            {
                let axis = ["Qy", "Qz"][q_index - 1];
                *incomplete = combine_incomplete_reasons(
                    incomplete.take(),
                    Some(&format!("RC柱の{axis}方向のQD1は未算定です。検定位置の主筋の降伏強度 Fy を正の有限値として確認できません")),
                );
                return None;
            }
            _ => match fallback {
                Some(value) => value,
                None => {
                    let reason = if q_index == 1 {
                        "RC柱: Qy方向のQD1の代替算定に必要な検定位置の軸力Nが欠落しています"
                    } else {
                        "RC柱: Qz方向のQD1の代替算定に必要な検定位置の軸力Nが欠落しています"
                    };
                    *incomplete = combine_incomplete_reasons(incomplete.take(), Some(reason));
                    return None;
                }
            },
        };
        if strict_gravity || boundary_shear_only {
            if qd.method != QdMethod::Qd1 && q_signed.is_none() {
                *incomplete =
                    combine_incomplete_reasons(incomplete.take(), Some(shear_input_issue(q_index)));
                return None;
            }
            match super::column_design_shear(qd, forces.pos, q_signed, q_index, sum_my) {
                Ok((value, method)) => {
                    methods[q_index - 1] = Some(method);
                    Some(value)
                }
                Err(reason) => {
                    *incomplete = combine_incomplete_reasons(incomplete.take(), Some(reason));
                    None
                }
            }
        } else {
            let demand = legacy_column_design_shear(ctx, forces.pos, q_signed, q_index, sum_my);
            if demand.is_none() {
                *incomplete = combine_incomplete_reasons(
                    incomplete.take(),
                    gravity_shear_reference_issue(ctx, forces.pos, q_index)
                        .or(Some(shear_input_issue(q_index))),
                );
            }
            demand
        }
    };
    (
        demand(forces.qy, 1, mechanism.map(|m| &m.qy), fallback_qy),
        demand(forces.qz, 2, mechanism.map(|m| &m.qz), fallback_qz),
    )
}

fn shear_input_issue(q_index: usize) -> &'static str {
    if q_index == 1 {
        "RC柱: Qy方向の有限な設計用せん断力または正で有限な許容せん断力を確認できません"
    } else {
        "RC柱: Qz方向の有限な設計用せん断力または正で有限な許容せん断力を確認できません"
    }
}

fn column_axial_overload(
    forces: &MemberForcesAt,
    n_design_n: f64,
    na_n: Option<f64>,
    nt_n: f64,
) -> Option<CheckComponent> {
    let (label, limit_n) = if n_design_n < 0.0 {
        ("NT", nt_n)
    } else {
        ("NA", na_n?)
    };
    let demand_n = n_design_n.abs();
    if !(demand_n.is_finite() && limit_n.is_finite() && limit_n > 0.0 && demand_n > limit_n) {
        return None;
    }
    let ratio = demand_n / limit_n;
    let detail = if ratio.is_finite() {
        format!("{label}={limit_n:.1} N, N={n_design_n:.1} N（圧縮正）")
    } else {
        format!("{label}={limit_n:e} N, N={n_design_n:e} N（圧縮正、検定比の下限）")
    };
    Some(CheckComponent {
        section: crate::SectionCheck::at(
            forces,
            crate::SectionComparison::RcAxial {
                compression_n: n_design_n,
                allowable_n: limit_n,
                factor: 1.0,
            },
        ),
        kind: CheckKind::Axial,
        ratio: ratio.min(f64::MAX),
        detail,
    })
}

#[derive(Clone, Copy)]
pub(crate) enum ColumnSupportSpan {
    Confirmed(f64),
    Unknown,
}

struct StressAmplification {
    factor: f64,
    detail: String,
}

fn stress_amplification(
    shape: &SectionShape,
    concrete_class: sepika_core::units::ConcreteClass,
    support: Option<ColumnSupportSpan>,
) -> Result<StressAmplification, String> {
    let standard = StressAmplification {
        factor: 1.0,
        detail: String::new(),
    };
    if concrete_class != sepika_core::units::ConcreteClass::Normal {
        return Ok(standard);
    }
    let diameter_mm = match shape {
        SectionShape::RcColumnRect { b, d, .. } => b.min(*d),
        SectionShape::RcColumnCircle { d, .. } => *d,
        _ => unreachable!(),
    };
    let Some(support) = support else {
        return Ok(standard);
    };
    let span_mm = match support {
        ColumnSupportSpan::Confirmed(span) if span.is_finite() && span > 0.0 => span,
        _ => {
            return Err(format!(
                "RC柱の主要支点間距離を確認できません（{}）",
                crate::RC_COLUMN_SLENDERNESS_REVIEW
            ))
        }
    };
    let ratio = diameter_mm / span_mm;
    if ratio >= 1.0 / 15.0 {
        return Ok(standard);
    }
    if ratio < 1.0 / 25.0 {
        return Err(format!("RC柱の小径／主要支点間距離={ratio:.6}（D={diameter_mm:.1} mm、H0={span_mm:.1} mm）が1/25未満のため{}", crate::RC_COLUMN_SLENDERNESS_REVIEW));
    }
    let factor = if ratio >= 1.0 / 20.0 {
        2.0 - 15.0 * ratio
    } else {
        3.75 - 50.0 * ratio
    };
    Ok(StressAmplification {
        factor,
        detail: format!("。告示第433号 D={diameter_mm:.1} mm、H0={span_mm:.1} mm、D/H0={ratio:.6}、割増係数={factor:.6}"),
    })
}

pub(crate) fn column_slenderness_issue(
    shape: &SectionShape,
    mat: &Material,
    support_span: ColumnSupportSpan,
) -> Option<String> {
    stress_amplification(shape, mat.concrete_class, Some(support_span)).err()
}

#[allow(clippy::too_many_arguments)]
fn axial_bending(
    forces: &MemberForcesAt,
    shape: &SectionShape,
    ctx: &DesignCtx,
    mat: &Material,
    mode: ColumnGravityMode,
    allow: &super::RcAllow,
    gross_area_mm2: f64,
    info: &super::RcRebarInfo,
    main_rebar_valid: bool,
) -> (Vec<CheckComponent>, Option<String>, String) {
    let ft = main_rebar_valid
        .then(|| {
            crate::material_strength::main_rebar_allowable_tension(
                ctx.rebar_material.as_ref(),
                info.main_dia.designation_or_diameter_mm(),
                ctx.term == LoadTerm::Long,
            )
        })
        .flatten();
    let Some(ft) = ft else {
        return (Vec::new(), None, String::new());
    };
    let nt = info.main_area * ft;
    let na = allow.n_ratio.map(|n| {
        let ae = gross_area_mm2 + (n - 1.0) * info.main_area;
        allow.fc.min(ft / n) * ae
    });
    let compression_n = forces.n.map(|n| -n);
    let independent_axial = || compression_n.and_then(|n| column_axial_overload(forces, n, na, nt));
    let full = compression_n.zip(forces.my.zip(forces.mz));
    let Some((compression_n, (my, mz))) = full else {
        if ctx.rc_attached.active() {
            return (
                Vec::new(),
                Some("袖壁付き柱の軸力・二軸曲げが不足しています".into()),
                String::new(),
            );
        }
        let mut results: Vec<_> = independent_axial().into_iter().collect();
        let moments = [forces.my, forces.mz];
        if let Some(limits) = allow
            .n_ratio
            .and_then(|n| section_stress::unconditional_moment_limits(shape, n, allow.fc, ft))
        {
            let bound = moments
                .into_iter()
                .zip(limits)
                .filter_map(|(moment, limit)| {
                    let moment = moment?;
                    (limit.is_finite() && limit > 0.0 && moment.abs() > limit)
                        .then(|| moment.abs() / limit)
                })
                .fold(0.0, f64::max);
            if bound > 1.0 {
                results.push(CheckComponent {
                    section: crate::SectionCheck::at(
                        forces,
                        crate::SectionComparison::RcMomentBounds { limits_nmm: limits },
                    ),
                    kind: CheckKind::AxialBending,
                    ratio: bound.min(f64::MAX),
                    detail: "許容応力度から得られる曲げモーメントの上限を超過（検定比の下限）"
                        .into(),
                });
            }
        }
        return (results, None, String::new());
    };
    let assessment = (|| {
        if !ctx.rc_attached.active() && my == 0.0 && mz == 0.0 {
            let (label, limit) = if compression_n <= 0.0 {
                ("NT", nt)
            } else {
                ("NA", na.ok_or(super::allowable::UNSUPPORTED_YOUNG_RATIO)?)
            };
            if !limit.is_finite() || limit <= 0.0 {
                return Err("RC柱の許容軸力を確認できません".into());
            }
            let ratio = compression_n.abs() / limit;
            let detail = if ratio.is_infinite() {
                format!("{label}={limit:e} N、N={compression_n:e} N（圧縮正）")
            } else {
                format!("{label}={limit:.1} N、N={compression_n:.1} N（圧縮正）")
            };
            return Ok((
                ratio,
                crate::SectionComparison::RcAxial {
                    compression_n,
                    allowable_n: limit,
                    factor: 1.0,
                },
                detail,
            ));
        }
        let n = allow
            .n_ratio
            .ok_or(super::allowable::UNSUPPORTED_YOUNG_RATIO)?;
        let bare = section_stress::solve(shape, n, compression_n, my, mz);
        let (stress, note) = if ctx.rc_attached.active() {
            let stress = section_stress::attached_stress(shape, n, ctx, compression_n, my, mz)?;
            let note = stress.detail(1., allow.fc, ft);
            let reference = bare.map_or_else(
                |_| "未算定".into(),
                |v| format!("{:.4}", v.utilization(allow.fc, ft)),
            );
            (
                stress,
                format!("。第19条 袖壁付き {note}。参考・素柱検定比（細長さ補正前）{reference}"),
            )
        } else {
            (bare?, String::new())
        };
        let concrete = stress.concrete_compression_mpa;
        let steel_compression = stress.steel_compression_mpa;
        let steel_tension = stress.steel_tension_mpa;
        let ratio = stress.utilization(allow.fc, ft);
        let comparison = crate::SectionComparison::RcBiaxial {
            concrete_mpa: concrete,
            concrete_limit_mpa: allow.fc,
            steel_compression_mpa: steel_compression,
            steel_tension_mpa: steel_tension,
            steel_limit_mpa: ft,
            wall_ratio: stress.wall_ratio,
            factor: 1.0,
        };
        let detail = format!(
            "N={compression_n:.1} N（圧縮正）、My={my:.1} N·mm、Mz={mz:.1} N·mm、\\
             応力度／許容応力度 [N/mm²] 圧縮縁コンクリート {concrete:.3}/{:.3}、\\
             圧縮主筋 {steel_compression:.3}/{ft:.3}、引張主筋 {steel_tension:.3}/{ft:.3}{note}",
            allow.fc
        );
        Ok((ratio, comparison, detail))
    })();
    let (mut ratio, mut comparison, mut detail) = match assessment {
        Ok(checked) => checked,
        Err(reason) => {
            return (
                if ctx.rc_attached.active() {
                    vec![]
                } else {
                    independent_axial().into_iter().collect()
                },
                Some(reason),
                String::new(),
            )
        }
    };
    let ordinary = matches!(mode, ColumnGravityMode::Ordinary { .. });
    let support = match mode {
        ColumnGravityMode::Ordinary { support_span, .. } => Some(support_span),
        ColumnGravityMode::SingleOutcome => None,
    };
    let issue = match stress_amplification(shape, mat.concrete_class, support) {
        Ok(amplification) => {
            ratio *= amplification.factor;
            match &mut comparison {
                crate::SectionComparison::RcAxial { factor, .. }
                | crate::SectionComparison::RcBiaxial { factor, .. } => {
                    *factor = amplification.factor
                }
                _ => unreachable!(),
            }
            detail.push_str(&amplification.detail);
            None
        }
        Err(reason) => {
            detail.push_str(&format!(
                "。細長さ照査前の検定比の下限 {:.3}",
                ratio.min(f64::MAX)
            ));
            Some(reason)
        }
    };
    if ratio.is_infinite() {
        ratio = f64::MAX;
        if issue.is_some() {
            detail.push_str("（表現可能な最大値）");
        } else {
            detail.push_str("。検定比の下限（表現可能な最大値）");
        }
    }
    if ordinary && issue.is_some() && ratio <= 1.0 {
        return (Vec::new(), None, detail);
    }
    (
        vec![CheckComponent {
            section: crate::SectionCheck::at(forces, comparison),
            kind: CheckKind::AxialBending,
            ratio,
            detail,
        }],
        if ordinary { None } else { issue },
        String::new(),
    )
}

#[allow(clippy::too_many_arguments)]
pub(super) fn column_check(
    forces: &MemberForcesAt,
    mat: &Material,
    ctx: &DesignCtx,
    shape: &SectionShape,
    fc_raw: f64,
    main_rebar_valid: bool,
    shear_rebar_valid: bool,
    shear_reference_valid: bool,
    column_gravity: ColumnGravityMode,
    incomplete: &mut Option<String>,
    warnings: &mut Vec<sepika_core::diagnostic::Diagnostic>,
) -> CheckOutcome {
    let long_term = ctx.term == LoadTerm::Long;
    let strict_gravity = column_gravity.requires_exact_gravity();
    let qd2_alternative_holds = match column_gravity {
        ColumnGravityMode::Ordinary {
            qd2_alternative_holds,
            ..
        } => qd2_alternative_holds,
        ColumnGravityMode::SingleOutcome => [None; 2],
    };
    let ordinary = matches!(column_gravity, ColumnGravityMode::Ordinary { .. });
    let checks_provisions_here = !matches!(
        column_gravity,
        ColumnGravityMode::Ordinary {
            separate_provisions: true,
            ..
        }
    ) && (ctx.has_member_end_sections
        || crate::rc::provisions::is_member_level_station(forces.pos));
    let long_shear_ends = match column_gravity {
        ColumnGravityMode::Ordinary {
            long_shear_ends, ..
        } => long_shear_ends,
        ColumnGravityMode::SingleOutcome => None,
    };
    let allow = rc_allow(
        fc_raw,
        mat.concrete_class,
        shear_rebar_valid.then(|| shear_rebar_grade(ctx.shear_rebar_material.as_ref())),
        long_term,
    );
    let n_design = forces.n.map(|n| -n);
    let bending_partial = forces.my.is_none() || forces.mz.is_none();
    let force_issue = n_design.is_none() || bending_partial;
    for (value, reason) in [
        (
            forces.n,
            "RC柱: 軸力Nが欠落しているため、軸力・曲げを検定できません",
        ),
        (
            forces.my,
            "RC柱: 曲げMyが欠落しているため、当該方向の曲げを検定できません",
        ),
        (
            forces.mz,
            "RC柱: 曲げMzが欠落しているため、当該方向の曲げを検定できません",
        ),
    ] {
        if value.is_none() {
            *incomplete = combine_incomplete_reasons(incomplete.take(), Some(reason));
        }
    }
    if ctx
        .seismic_qd
        .as_ref()
        .is_none_or(|qd| qd.method != QdMethod::Qd1)
        || ctx.rc_damage_control
    {
        for (q, index) in [(forces.qy, 1), (forces.qz, 2)] {
            if q.is_none() {
                *incomplete =
                    combine_incomplete_reasons(incomplete.take(), Some(shear_input_issue(index)));
            }
        }
    }
    let spans = [
        ctx.shear_span
            .or_else(|| Some((forces.mz?.abs(), forces.qy?.abs()))),
        ctx.shear_span_y
            .or_else(|| Some((forces.my?.abs(), forces.qz?.abs()))),
    ]
    .map(|span| span.filter(|(m, q)| m.is_finite() && q.is_finite()));
    let alpha_available = [
        forces.mz.zip(spans[0]).is_some(),
        forces.my.zip(spans[1]).is_some(),
    ];
    let short_damage_control = !long_term && ctx.rc_damage_control;
    let mut span_issue = false;
    if short_damage_control {
        for (available, reason) in alpha_available.iter().zip([
            "RC柱: Qy方向の損傷制御用せん断スパンに必要な曲げMzまたはせん断力が欠落しています",
            "RC柱: Qz方向の損傷制御用せん断スパンに必要な曲げMyまたはせん断力が欠落しています",
        ]) {
            if !available {
                *incomplete = combine_incomplete_reasons(incomplete.take(), Some(reason));
                span_issue = true;
            }
        }
    }
    let valid_capacity = |qa_n: &f64| qa_n.is_finite() && *qa_n > 0.0;
    let shear_capacity = |props: &AxisProps,
                          axis: usize,
                          design_shear_n: Option<f64>,
                          incomplete: &mut Option<String>| {
        if let Some(ends) = long_shear_ends {
            let allowable = |alpha| {
                super::shear_capacity(props, &allow, Some(alpha), LoadTerm::Long, false, true)
                    .filter(valid_capacity)
            };
            let unavailable = (None, "未算定".into(), false);
            let Some(q) = design_shear_n else {
                return unavailable;
            };
            let Some(base) = allowable(1.0).filter(|_| q.is_finite()) else {
                return unavailable;
            };
            if q <= base {
                return (Some(base), "1.000".into(), false);
            }
            let [a, b] = ends.map(|end| {
                let f = end?;
                let m = f[5 - axis]?;
                let q = f[1 + axis]?;
                (q.abs() * props.d)
                    .is_finite()
                    .then(|| shear_alpha(m, q, props.d, MAX_SHEAR_ALPHA))
            });
            if let Some(alpha) = a.zip(b).map(|(a, b)| a.min(b)) {
                if let Some(qa) = allowable(alpha) {
                    return (Some(qa), format!("{alpha:.3}"), false);
                }
            }
            let reason = ["局所Qy", "局所Qz"][axis];
            *incomplete = combine_incomplete_reasons(
                incomplete.take(),
                Some(&format!(
                    "RC柱の長期せん断（{reason}）は未算定です（両材端の割増係数を確認できません）"
                )),
            );
            return match allowable(MAX_SHEAR_ALPHA).filter(|qa| q > *qa) {
                Some(qa) => (Some(qa), "未算定（上限1.500で比較）".into(), true),
                None => unavailable,
            };
        }
        let alpha = spans[axis]
            .filter(|_| long_term || alpha_available[axis])
            .map(|(m, q)| shear_alpha(m, q, props.d, MAX_SHEAR_ALPHA));
        let capacity =
            super::shear_capacity(props, &allow, alpha, ctx.term, ctx.rc_damage_control, true);
        (
            capacity,
            alpha.map_or_else(|| "未算定".into(), |value| format!("{value:.3}")),
            false,
        )
    };
    let short_partial = force_issue
        || span_issue
        || matches!(
            column_gravity,
            ColumnGravityMode::Ordinary {
                qd1_hold: Some(_),
                ..
            }
        );
    let shear_reference_valid = |boundary_shear_only: bool, incomplete: &mut Option<String>| {
        if let ColumnGravityMode::Ordinary {
            boundary_shear_issue,
            qd1_hold,
            shear_response_error,
            ..
        } = column_gravity
        {
            let reason = combine_incomplete_reasons(
                qd1_hold.map(str::to_owned),
                shear_response_error.or(boundary_shear_issue.filter(|_| boundary_shear_only)),
            );
            if let Some(reason) = reason {
                *incomplete = combine_incomplete_reasons(incomplete.take(), Some(&reason));
                return false;
            }
        }
        shear_reference_valid
    };
    let has_rebar = ctx
        .rebar_material
        .as_ref()
        .is_some_and(|material| material.category == sepika_core::model::MaterialCategory::Rebar);
    let demand_without_main_rebar = |q, index| {
        if strict_gravity {
            let qd = ctx.seismic_qd.as_ref().expect("設計用せん断力を使う条件");
            if qd.method == QdMethod::Qd2 {
                if ctx.rc_attached.in_plane(index - 1) {
                    return super::design_shear::attached_column_demand(
                        ctx, forces.pos, q, index, None,
                    )
                    .ok()
                    .map(|v| v.0);
                }
                return super::column_design_shear(qd, forces.pos, q, index, 0.0)
                    .ok()
                    .map(|(demand, _)| demand)
                    .filter(|q| q.is_finite());
            }
            return None;
        }
        super::shear_demand_without_main_rebar(ctx, forces.pos, q, index)
    };
    let shear_ratio = |demands_n: [Option<f64>; 2],
                       capacities_n: [Option<f64>; 2],
                       capacity_bounds: [bool; 2],
                       boundary_shear_only,
                       incomplete: &mut Option<String>| {
        let capacities_n = capacities_n.map(|qa| qa.filter(valid_capacity));
        demands_n
            .into_iter()
            .zip(capacities_n)
            .enumerate()
            .filter_map(|(axis, (demand_n, capacity_n))| {
                let q_n = demand_n?;
                let missing_span = (boundary_shear_only || short_partial)
                    && (long_term && long_shear_ends.is_none() || short_damage_control)
                    && spans[axis].is_none();
                let Some(qa_n) = capacity_n.filter(|_| q_n.is_finite() && !missing_span) else {
                    *incomplete = combine_incomplete_reasons(
                        incomplete.take(),
                        Some(shear_input_issue(axis + 1)),
                    );
                    return None;
                };
                let exceeded = q_n > qa_n;
                let ratio = q_n / qa_n;
                if exceeded && ratio.is_infinite() {
                    Some((f64::MAX, true))
                } else {
                    Some((ratio, capacity_bounds[axis]))
                }
            })
            .reduce(|(a, a_bound), (b, b_bound)| (a.max(b), a_bound || b_bound))
            .map(|(ratio, bound)| (ratio, bound, capacities_n))
    };
    let shear_ratio_note = |lower_bound| {
        if lower_bound {
            "、検定比の下限"
        } else {
            ""
        }
    };
    let capacity = |qa_n: Option<f64>| match qa_n {
        Some(qa_n) if qa_n < 1.0 => format!("{qa_n:e} N"),
        Some(qa_n) => format!("{qa_n:.1} N"),
        None => "未算定".into(),
    };
    let mut finish_section = |basis,
                              mut detail: String,
                              mut components: Vec<CheckComponent>,
                              boundary_shear_only: bool,
                              incomplete: &mut Option<String>| {
        if ordinary && super::bond::column_bond_scope(shape, mat).is_ok() {
            for axis in 0..2 {
                match super::bond::column_flexural(
                    forces,
                    ctx,
                    shape,
                    fc_raw,
                    main_rebar_valid,
                    axis,
                ) {
                    Ok(component) => components.push(component),
                    Err(reason) => {
                        *incomplete = combine_incomplete_reasons(incomplete.take(), Some(&reason))
                    }
                }
            }
        }

        if (!boundary_shear_only || force_issue) && checks_provisions_here {
            let prov = crate::rc::column_member_provisions(shape, mat, ctx)
                .expect("柱の断面諸元と配筋は確認済み");
            components.extend(prov.provision_component());
            detail.push_str(&prov.warning_suffix());
            warnings.extend(prov.warnings);
        }
        CheckOutcome::Checked(CheckResult {
            basis,
            detail,
            components,
        })
    };

    if let SectionShape::RcColumnCircle { d, .. } = shape {
        let d_full = *d;
        let props = axis_props_from_shape(shape, RcDirection::Strong, true)
            .expect("円形柱の断面諸元を算定できる形状のみ来る");
        let info =
            rebar_info_from_shape(shape, true).expect("円形柱の鉄筋情報を算定できる形状のみ来る");
        let gross_area = std::f64::consts::PI * d_full * d_full / 4.0;
        let as_total = info.main_area;
        let (mut components, bending_issue, reference_detail) = axial_bending(
            forces,
            shape,
            ctx,
            mat,
            column_gravity,
            &allow,
            gross_area,
            &info,
            main_rebar_valid,
        );

        let boundary_shear_only = ordinary && bending_issue.is_some();
        let confirmed_shear_only = boundary_shear_only || ordinary && (force_issue || span_issue);
        let mut methods = [ctx
            .seismic_qd
            .as_ref()
            .filter(|_| !short_damage_control)
            .map(|qd| qd.method); 2];
        let (q_design_y, q_design_z) = if !shear_reference_valid(confirmed_shear_only, incomplete) {
            (None, None)
        } else if short_damage_control {
            (forces.qy.map(f64::abs), forces.qz.map(f64::abs))
        } else if !has_rebar {
            (
                demand_without_main_rebar(forces.qy, 1),
                demand_without_main_rebar(forces.qz, 2),
            )
        } else if ctx.seismic_qd.is_some() {
            let mu_inp = sepika_section::rc_capacity::RcCapacityInput {
                b: gross_area / d_full,
                d: d_full,
                at: props.at,
                d_eff: props.d,
                sigma_y: rebar_sigma_y_of(ctx.rebar_material.as_ref()),
                fc: fc_raw,
                pw: props.pw,
                sigma_wy: 0.0,
                clear_span: 0.0,
                sigma_0: 0.0,
            };
            let sum_mu_fallback = n_design.map(|n_design| {
                2.0 * sepika_section::rc_capacity::rc_column_mu_simple(&mu_inp, as_total, n_design)
            });
            seismic_column_design_shear(
                ctx,
                forces,
                &mut methods,
                sum_mu_fallback,
                sum_mu_fallback,
                shear_rebar_valid,
                strict_gravity,
                confirmed_shear_only,
                qd2_alternative_holds,
                incomplete,
            )
        } else {
            response_shear_without_qd(ctx, forces)
        };

        let (qay, alpha_y, bound_y) = shear_capacity(&props, 0, q_design_y, incomplete);
        let (qaz, alpha_z, bound_z) = shear_capacity(&props, 1, q_design_z, incomplete);

        *incomplete = combine_incomplete_reasons(incomplete.take(), bending_issue.as_deref());
        let basis =
            "RC 規準14条（円形柱、軸力＋二軸曲げ）・15条（せん断、等価矩形近似）".to_string();
        let mut detail = format!("at={:.1} mm², d={:.1} mm", props.at, props.d);
        if !reference_detail.is_empty() {
            detail.push('。');
            detail.push_str(&reference_detail);
        }

        if let Some((ratio, lower_bound, [qay, qaz])) = shear_ratio(
            [q_design_y, q_design_z],
            [qay, qaz],
            [bound_y, bound_z],
            confirmed_shear_only,
            incomplete,
        ) {
            components.push(CheckComponent {
                section: crate::SectionCheck::rc_shear(
                    forces,
                    ctx.seismic_qd.as_ref().filter(|_| !short_damage_control),
                    [q_design_y, q_design_z].map(|q| q.filter(|v| v.is_finite())),
                    [qay, qaz],
                    methods,
                ),
                kind: CheckKind::Shear,
                ratio,
                detail: format!(
                    "QAy={}, QAz={}, αy={}, αz={}, pw={:.5}{}{}{}",
                    capacity(qay),
                    capacity(qaz),
                    alpha_y,
                    alpha_z,
                    props.pw,
                    super::design_shear::qd2_note(ctx.seismic_qd.as_ref(), methods),
                    shear_ratio_note(lower_bound),
                    girder_yield_note(ctx, [q_design_y, q_design_z]),
                ),
            });
        }

        return finish_section(basis, detail, components, boundary_shear_only, incomplete);
    }

    if let SectionShape::RcColumnRect { b, d, .. } = shape {
        let props_z = axis_props_from_shape(shape, RcDirection::Strong, true)
            .expect("矩形柱の強軸断面諸元を算定できる形状のみ来る");
        let props_y = axis_props_from_shape(shape, RcDirection::Weak, true)
            .expect("矩形柱の弱軸断面諸元を算定できる形状のみ来る");
        let info =
            rebar_info_from_shape(shape, true).expect("矩形柱の鉄筋情報を算定できる形状のみ来る");
        let gross_area = b * d;
        let as_total = info.main_area;
        let (mut components, bending_issue, reference_detail) = axial_bending(
            forces,
            shape,
            ctx,
            mat,
            column_gravity,
            &allow,
            gross_area,
            &info,
            main_rebar_valid,
        );

        let boundary_shear_only = ordinary && bending_issue.is_some();
        let confirmed_shear_only = boundary_shear_only || ordinary && (force_issue || span_issue);
        let mut methods = [ctx
            .seismic_qd
            .as_ref()
            .filter(|_| !short_damage_control)
            .map(|qd| qd.method); 2];
        let (q_design_y, q_design_z) = if !shear_reference_valid(confirmed_shear_only, incomplete) {
            (None, None)
        } else if short_damage_control {
            (forces.qy.map(f64::abs), forces.qz.map(f64::abs))
        } else if !has_rebar {
            (
                demand_without_main_rebar(forces.qy, 1),
                demand_without_main_rebar(forces.qz, 2),
            )
        } else if ctx.seismic_qd.is_some() {
            let sigma_y = rebar_sigma_y_of(ctx.rebar_material.as_ref());
            let mu_of = |b_dir: f64, d_dir: f64, props: &AxisProps, n_design| {
                let mu_inp = sepika_section::rc_capacity::RcCapacityInput {
                    b: b_dir,
                    d: d_dir,
                    at: props.at,
                    d_eff: props.d,
                    sigma_y,
                    fc: fc_raw,
                    pw: props.pw,
                    sigma_wy: 0.0,
                    clear_span: 0.0,
                    sigma_0: 0.0,
                };
                sepika_section::rc_capacity::rc_column_mu_simple(&mu_inp, as_total, n_design)
            };
            let fallback_z = n_design.map(|n| 2.0 * mu_of(*b, *d, &props_z, n));
            let fallback_y = n_design.map(|n| 2.0 * mu_of(*d, *b, &props_y, n));
            seismic_column_design_shear(
                ctx,
                forces,
                &mut methods,
                fallback_z,
                fallback_y,
                shear_rebar_valid,
                strict_gravity,
                confirmed_shear_only,
                qd2_alternative_holds,
                incomplete,
            )
        } else {
            response_shear_without_qd(ctx, forces)
        };

        let (qay, alpha_y, bound_y) = shear_capacity(&props_z, 0, q_design_y, incomplete);
        let (qaz, alpha_z, bound_z) = shear_capacity(&props_y, 1, q_design_z, incomplete);
        let (qay, wall_y) =
            super::attached::select_shear(ctx, 0, &props_z, &allow, mat, qay, incomplete);
        let (qaz, wall_z) =
            super::attached::select_shear(ctx, 1, &props_y, &allow, mat, qaz, incomplete);
        let bound_y = bound_y && !(ctx.rc_attached_shear && ctx.rc_attached.in_plane(0));
        let bound_z = bound_z && !(ctx.rc_attached_shear && ctx.rc_attached.in_plane(1));

        *incomplete = combine_incomplete_reasons(incomplete.take(), bending_issue.as_deref());
        let basis = if ctx.rc_attached.active() {
            "RC規準19条・14条・15条（袖壁付き柱）"
        } else {
            "RC 規準14条（柱、軸力+二軸曲げ+せん断）"
        }
        .to_string();

        if let Some((ratio, lower_bound, [qay, qaz])) = shear_ratio(
            [q_design_y, q_design_z],
            [qay, qaz],
            [bound_y, bound_z],
            confirmed_shear_only,
            incomplete,
        ) {
            components.push(CheckComponent {
                section: crate::SectionCheck::rc_shear(
                    forces,
                    ctx.seismic_qd.as_ref().filter(|_| !short_damage_control),
                    [q_design_y, q_design_z].map(|q| q.filter(|v| v.is_finite())),
                    [qay, qaz],
                    methods,
                ),
                kind: CheckKind::Shear,
                ratio,
                detail: format!(
                    "QAy={}, QAz={}, αy={}, αz={}, pw_z={:.5}, pw_y={:.5}{}{}{}{wall_y}{wall_z}",
                    capacity(qay),
                    capacity(qaz),
                    alpha_y,
                    alpha_z,
                    props_z.pw,
                    props_y.pw,
                    super::design_shear::qd2_note(ctx.seismic_qd.as_ref(), methods),
                    shear_ratio_note(lower_bound),
                    girder_yield_note(ctx, [q_design_y, q_design_z]),
                ),
            });
        }

        return finish_section(
            basis,
            reference_detail,
            components,
            boundary_shear_only,
            incomplete,
        );
    }

    unreachable!()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rc::tests::{ctx_column, make_material, make_section, rc_rect_shape};
    use crate::DesignCheck;

    #[test]
    fn public_column_check_uses_195_for_nominal_d29_diameter_mm() {
        use sepika_core::section_shape::{RcRectColumnRebar, RectColumnHoop};

        let shape = SectionShape::RcColumnRect {
            b: 800.0,
            d: 800.0,
            rebar: RcRectColumnRebar {
                main_dia: sepika_core::section_shape::RebarSize::DiameterMm(28.6),
                x: vec![6],
                y: vec![4],
                cover: 65.0 - 6.35 - 28.6 / 2.0,
                hoop: RectColumnHoop {
                    dia: sepika_core::section_shape::RebarSize::DiameterMm(6.35),
                    pitch: 100.0,
                    legs_x: 2,
                    legs_y: 2,
                },
            },
        };
        let sec = make_section(shape);
        let mat = make_material(24.0, "Fc24");
        let forces = MemberForcesAt {
            n: Some(-100_000.0),
            mz: Some(1_000_000.0),
            pos: 0.5,
            qy: Some(0.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
        };
        let mut ctx = ctx_column(LoadTerm::Long);
        ctx.shear_rebar_material = Some(crate::rc::tests::make_rebar_material("SD345", 345.0));
        let sd345 = super::super::RcDesign
            .check(&forces, &sec, &mat, &ctx)
            .unwrap_checked();
        ctx.rebar_material = Some(crate::rc::tests::make_rebar_material("SD295A", 295.0));
        let sd295 = super::super::RcDesign
            .check(&forces, &sec, &mat, &ctx)
            .unwrap_checked();

        // 両材種の長期許容応力度はともに195 N/mm²。
        assert_eq!(sd345.components, sd295.components);
        assert_eq!(sd345.detail, sd295.detail);
    }

    #[test]
    fn axial_force_and_bending_stresses_scale_with_load() {
        let b = 400.0;
        let d_full = 400.0;
        let shape = rc_rect_shape(b, d_full, 8, 22.0, 2, 40.0, 10.0, 100.0, 2);
        let sec = make_section(shape);
        let mat = make_material(24.0, "SD345");
        let ctx = ctx_column(LoadTerm::Long);

        let forces_z_only = MemberForcesAt {
            pos: 0.0,
            n: Some(0.0),
            qy: Some(0.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(1.0),
        };
        let design = crate::rc::RcDesign;
        let r0 = design
            .check(&forces_z_only, &sec, &mat, &ctx)
            .unwrap_checked();
        let ma_z_approx = 1.0 / r0.ratio().max(1e-30);

        let mz_test = ma_z_approx * 0.3;
        let forces = MemberForcesAt {
            pos: 0.0,
            n: Some(0.0),
            qy: Some(0.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(mz_test),
        };
        let r = design.check(&forces, &sec, &mat, &ctx).unwrap_checked();
        assert!(
            (r.ratio() - 0.3).abs() < 0.05,
            "mz 単独 0.3 割合のとき ratio ≒ 0.3 のはず: ratio={}",
            r.ratio()
        );
    }

    #[test]
    fn test_column_check_components_axial_bending_and_shear() {
        let b = 400.0;
        let d_full = 400.0;
        let shape = rc_rect_shape(b, d_full, 8, 22.0, 2, 40.0, 10.0, 100.0, 2);
        let sec = make_section(shape);
        let mat = make_material(24.0, "SD345");
        let ctx = ctx_column(LoadTerm::Long);
        let forces = MemberForcesAt {
            pos: 0.0,
            n: Some(-200_000.0),
            qy: Some(50_000.0),
            qz: Some(30_000.0),
            mx: Some(0.0),
            my: Some(10.0e6),
            mz: Some(20.0e6),
        };
        let design = crate::rc::RcDesign;
        let result = design.check(&forces, &sec, &mat, &ctx).unwrap_checked();
        assert_eq!(result.components.len(), 2);
        assert!(result
            .components
            .iter()
            .any(|c| c.kind == crate::CheckKind::AxialBending));
        assert!(result
            .components
            .iter()
            .any(|c| c.kind == crate::CheckKind::Shear));
    }

    #[test]
    fn test_column_sum_my_missing_direction_uses_2mu_fallback() {
        use crate::{QdMethod, SeismicQd};
        let shape = rc_rect_shape(400.0, 400.0, 8, 22.0, 2, 40.0, 10.0, 100.0, 2);
        let sec = make_section(shape);
        let mat = make_material(24.0, "SD345");
        let forces = MemberForcesAt {
            pos: 0.0,
            n: Some(-500_000.0),
            qy: Some(150_000.0),
            qz: Some(80_000.0),
            mx: Some(0.0),
            my: Some(40.0e6),
            mz: Some(60.0e6),
        };
        let mut ctx_outer_none = ctx_column(LoadTerm::Short);
        ctx_outer_none.rc_damage_control = false;
        ctx_outer_none.seismic_qd = Some(SeismicQd {
            long_at: vec![(
                0.0,
                [
                    forces.n,
                    Some(40_000.0),
                    Some(20_000.0),
                    Some(0.0),
                    Some(0.0),
                    Some(0.0),
                ],
            )],
            n_factor: 1.5,
            n_mechanism: 1.0,
            q_simple: None,
            clear_length: 3500.0,
            method: QdMethod::Qd1,
        });
        ctx_outer_none.column_sum_my = None;
        let mut ctx_dirs_missing = ctx_column(LoadTerm::Short);
        ctx_dirs_missing.rc_damage_control = false;
        ctx_dirs_missing.seismic_qd = Some(SeismicQd {
            long_at: vec![(
                0.0,
                [
                    forces.n,
                    Some(40_000.0),
                    Some(20_000.0),
                    Some(0.0),
                    Some(0.0),
                    Some(0.0),
                ],
            )],
            n_factor: 1.5,
            n_mechanism: 1.0,
            q_simple: None,
            clear_length: 3500.0,
            method: QdMethod::Qd1,
        });
        ctx_dirs_missing.column_sum_my = Some(ColumnMechanism {
            qy: Ok(None),
            qz: Ok(None),
            girder_yield_holds: [None, None],
            excluded_girder_axes: [false; 2],
        });

        let design = crate::rc::RcDesign;
        let r0 = design
            .check(&forces, &sec, &mat, &ctx_outer_none)
            .unwrap_checked();
        let r1 = design
            .check(&forces, &sec, &mat, &ctx_dirs_missing)
            .unwrap_checked();
        let shear = |r: &crate::CheckResult| {
            r.components
                .iter()
                .find(|c| c.kind == crate::CheckKind::Shear)
                .map(|c| c.ratio)
                .unwrap()
        };
        assert!(
            (shear(&r0) - shear(&r1)).abs() < 1e-9,
            "外側 None と内側 (None,None) は同じ 2·Mu: {} vs {}",
            shear(&r0),
            shear(&r1)
        );
    }
}
