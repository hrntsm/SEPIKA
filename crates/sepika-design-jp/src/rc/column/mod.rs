//! 鉄筋コンクリート造柱の断面検定（RC 規準14条: 軸力・軸力+曲げ・せん断）。

use super::{
    axis_props_from_shape, legacy_column_design_shear, main_rebar_grade, rc_allow,
    rebar_allowable_tension, rebar_info_from_shape, rebar_sigma_y_of, shear_alpha,
    shear_rebar_grade, AxisProps, ColumnGravityMode, ColumnMechanism,
};
use crate::member_design_check::combine_incomplete_reasons;
use crate::ultimate::rc_props::RcDirection;
use crate::{
    CheckComponent, CheckKind, CheckOutcome, CheckResult, DesignCtx, LoadTerm, MemberForcesAt,
    MemberKind, QdMethod,
};
use sepika_core::model::Material;
use sepika_core::section_shape::SectionShape;

mod nm_interaction;

pub(crate) use nm_interaction::interp_ma;
use nm_interaction::*;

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
    if pos.is_finite()
        && qd
            .long_at
            .iter()
            .find(|(p, _)| (p - pos).abs() < 1e-6)
            .is_some_and(|(_, values)| values[q_index].is_some())
    {
        return None;
    }
    Some(if q_index == 1 {
        "RC柱: Qy方向の設計用せん断力に必要な同位置の重力参照内力が不足または非有限です"
    } else {
        "RC柱: Qz方向の設計用せん断力に必要な同位置の重力参照内力が不足または非有限です"
    })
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
        if let Some(hold) = mechanism.and_then(|m| m.girder_yield_holds[q_index - 1].as_deref()) {
            let Some(Ok(Some(sum_my))) = sum_my else {
                return None;
            };
            return match super::design_shear::column_design_shear_with_confirmed_mechanism(
                qd, forces.pos, q_signed, q_index, *sum_my,
            ) {
                Ok(value) => Some(value),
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
                Ok(value) => Some(value),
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
        "RC柱: Qy方向のせん断検定に必要な需要または許容せん断力を有限な値で算定できません"
    } else {
        "RC柱: Qz方向のせん断検定に必要な需要または許容せん断力を有限な値で算定できません"
    }
}

fn column_allowable_moment(curve: &[(f64, f64)], n_design: f64) -> f64 {
    if n_design < 0.0 && curve.first().is_some_and(|point| n_design < point.0) {
        // 引張側の算定範囲外では、端点の曲げ耐力を外挿できない。
        0.0
    } else {
        interp_ma(curve, n_design)
    }
}

fn column_moment_ratio(
    forces: &MemberForcesAt,
    n_design: f64,
    na_n: f64,
    ma_z_nmm: f64,
    ma_y_nmm: f64,
    circle: bool,
) -> Result<f64, String> {
    let nonzero = |m: Option<f64>| m.is_some_and(|m| m != 0.0);
    if (ma_z_nmm <= 0.0 && nonzero(forces.mz)) || (ma_y_nmm <= 0.0 && nonzero(forces.my)) {
        return Err(format!(
            "RC柱: 許容曲げが非正で非零の曲げ需要があるため検定不能: NA={na_n} N, N={} N, MA_z={ma_z_nmm} N·mm, MA_y={ma_y_nmm} N·mm, mz={} N·mm, my={} N·mm{}",
            n_design, moment_label(forces.mz), moment_label(forces.my),
            if circle { "（円形柱、等価矩形近似）" } else { "" },
        ));
    }
    Ok(available_column_moment_ratio(
        forces, ma_z_nmm, ma_y_nmm, circle,
    ))
}

fn available_column_moment_ratio(
    forces: &MemberForcesAt,
    ma_z_nmm: f64,
    ma_y_nmm: f64,
    circle: bool,
) -> f64 {
    [(forces.mz, ma_z_nmm), (forces.my, ma_y_nmm)]
        .into_iter()
        .filter_map(|(m, ma)| (ma > 0.0).then_some((m?, ma)))
        .map(|(m, ma)| {
            let ratio = m.abs() / ma;
            if circle {
                ratio.powi(2)
            } else {
                ratio
            }
        })
        .sum()
}

fn moment_label(moment: Option<f64>) -> String {
    moment.map_or_else(|| "未算定".into(), |moment| format!("{moment}"))
}

fn column_axial_overload(n_design_n: f64, na_n: Option<f64>, nt_n: f64) -> Option<CheckComponent> {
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
        kind: CheckKind::Axial,
        ratio: ratio.min(f64::MAX),
        detail,
    })
}

/// 矩形柱の直交方向主筋総断面積 at_perp [mm²]。
///
/// 全主筋 ag から検討方向の引張側・圧縮側最外段 at・ac を除いた残り（負にならない）。
fn rect_column_at_perp(ag_mm2: f64, at_mm2: f64, ac_mm2: f64) -> f64 {
    (ag_mm2 - at_mm2 - ac_mm2).max(0.0)
}

/// 柱の断面検定（RC 規準 14条）。
/// 許容曲げが非正の方向に非零需要があれば、理由付き未検定を返す。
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
    ) && crate::rc::provisions::is_member_level_station(forces.pos);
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
    let partial_detail = if bending_partial {
        "、得られた成分による検定比の下限"
    } else {
        ""
    };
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
    let shear_capacity = |props: &AxisProps,
                          axis: usize,
                          demand: Option<f64>,
                          incomplete: &mut Option<String>| {
        if let Some(ends) = long_shear_ends {
            let allowable = |alpha| {
                super::shear_capacity(props, &allow, Some(alpha), LoadTerm::Long, false, true)
                    .filter(|qa| qa.is_finite() && *qa > 0.0)
            };
            let unavailable = (None, "未算定".into(), false);
            let Some(q) = demand else { return unavailable };
            let Some(base) = allowable(1.0).filter(|_| q.is_finite()) else {
                *incomplete = combine_incomplete_reasons(
                    incomplete.take(),
                    Some(shear_input_issue(axis + 1)),
                );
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
        if long_term && alpha.is_none() && demand.is_some() {
            *incomplete =
                combine_incomplete_reasons(incomplete.take(), Some(shear_input_issue(axis + 1)));
            return (None, "未算定".into(), false);
        }
        let capacity =
            super::shear_capacity(props, &allow, alpha, ctx.term, ctx.rc_damage_control, true);
        (
            capacity,
            alpha.map_or_else(|| "未算定".into(), |value| format!("{value:.3}")),
            false,
        )
    };
    let mut bending_issue = None;
    let girder_yield_held =
        qd1_mechanism(ctx).is_some_and(|m| m.girder_yield_holds.iter().any(Option::is_some));
    let finish_bending = |bending_issue: Option<String>, incomplete: &mut Option<String>| {
        if let Some(reason) = bending_issue {
            if !(ordinary || force_issue) {
                return Err(CheckOutcome::Skipped { reason });
            }
            *incomplete = combine_incomplete_reasons(incomplete.take(), Some(&reason));
        }
        Ok(())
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
    let push_axial_bending = |components: &mut Vec<CheckComponent>,
                              bending_unchecked,
                              n_design: f64,
                              na: Option<f64>,
                              nt,
                              ratio_moment: f64,
                              mut detail: String| {
        let mut ratio_axial = if n_design < 0.0 {
            -n_design / nt
        } else {
            na.filter(|&na| na > 0.0).map_or(0.0, |na| n_design / na)
        };
        if (ordinary || force_issue || girder_yield_held) && bending_unchecked {
            if let Some(axial_ng) = column_axial_overload(n_design, na, nt) {
                components.push(axial_ng);
                // 有限曲げ成分の下限に、単独で記録した軸力比を重ねない。
                ratio_axial = 0.0;
            }
            if !bending_partial {
                return;
            }
        }
        let ratio = if short_partial
            && (ratio_moment == f64::INFINITY
                || ratio_axial == f64::INFINITY
                    && column_axial_overload(n_design, na, nt).is_some())
        {
            if !bending_partial {
                detail.push_str("、検定比の下限");
            }
            detail.push_str("（表現可能な最大値）");
            f64::MAX
        } else {
            ratio_axial.max(ratio_moment)
        };
        components.push(CheckComponent {
            kind: CheckKind::AxialBending,
            ratio,
            detail,
        });
    };
    let shear_reference_valid = |boundary_shear_only: bool, incomplete: &mut Option<String>| {
        if !shear_reference_valid {
            return false;
        }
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
        true
    };
    let demand_without_main_rebar = |q, index| {
        if strict_gravity {
            let qd = ctx.seismic_qd.as_ref().expect("設計用せん断力を使う条件");
            if qd.method == QdMethod::Qd2 {
                return super::column_design_shear(qd, forces.pos, q, index, 0.0)
                    .ok()
                    .filter(|q| q.is_finite());
            }
            return None;
        }
        super::shear_demand_without_main_rebar(ctx, forces.pos, q, index)
    };
    let shear_ratio = |demands: [Option<f64>; 2],
                       capacities: [(Option<f64>, bool); 2],
                       boundary_shear_only,
                       incomplete: &mut Option<String>| {
        demands
            .into_iter()
            .zip(capacities)
            .enumerate()
            .filter_map(|(axis, (demand, (capacity, capacity_bound)))| {
                let q = demand?;
                let qa = capacity?;
                let ratio = if qa > 0.0 { q / qa } else { 0.0 };
                let overflow_bound = (short_partial || long_shear_ends.is_some())
                    && ratio == f64::INFINITY
                    && q > qa;
                if (boundary_shear_only || short_partial)
                    && (!q.is_finite()
                        || !qa.is_finite()
                        || qa <= 0.0
                        || !ratio.is_finite() && !overflow_bound
                        || (long_term && long_shear_ends.is_none()
                            || ctx.rc_damage_control && !long_term)
                            && spans[axis].is_none())
                {
                    *incomplete = combine_incomplete_reasons(
                        incomplete.take(),
                        Some(shear_input_issue(axis + 1)),
                    );
                    return None;
                }
                Some((
                    if overflow_bound { f64::MAX } else { ratio },
                    capacity_bound || overflow_bound,
                ))
            })
            .reduce(|(a, a_bound), (b, b_bound)| (a.max(b), a_bound || b_bound))
    };
    let shear_ratio_note = |lower_bound| {
        if lower_bound {
            "、検定比の下限"
        } else {
            ""
        }
    };
    let capacity = |qa: Option<f64>| qa.map_or_else(|| "未算定".into(), |qa| format!("{qa:.1} N"));
    let push_without_young_ratio =
        |components: &mut Vec<CheckComponent>, n_design, nt, incomplete: &mut Option<String>| {
            if n_design <= 0.0 && forces.my == Some(0.0) && forces.mz == Some(0.0) {
                push_axial_bending(
                    components,
                    false,
                    n_design,
                    None,
                    nt,
                    0.0,
                    format!("NT={nt:.1} N, N={n_design:.1} N（圧縮正）{partial_detail}"),
                );
            } else {
                *incomplete = combine_incomplete_reasons(
                    incomplete.take(),
                    Some(super::allowable::UNSUPPORTED_YOUNG_RATIO),
                );
                components.extend(column_axial_overload(n_design, None, nt));
            }
        };

    if let SectionShape::RcColumnCircle { d, .. } = shape {
        let d_full = *d;
        let props = axis_props_from_shape(shape, RcDirection::Strong, true)
            .expect("円形柱の断面諸元を算定できる形状のみ来る");
        let info =
            rebar_info_from_shape(shape, true).expect("円形柱の鉄筋情報を算定できる形状のみ来る");
        let gross_area = std::f64::consts::PI * d_full * d_full / 4.0;
        let as_total = info.main_area;
        let mut components = Vec::new();
        let grade = main_rebar_grade(ctx.rebar_material.as_ref());
        if let Some((ft, n_design)) =
            rebar_allowable_tension(grade, info.main_dia.designation_or_diameter_mm(), long_term)
                .filter(|_| main_rebar_valid)
                .zip(n_design)
        {
            let nt = as_total * ft;
            if let Some(n_ratio) = allow.n_ratio {
                let na = column_axial_capacity(gross_area, as_total, allow.fc, ft, n_ratio);

                let axis = ColumnAxis {
                    props,
                    at_perp: 0.0,
                    ft,
                };
                let curve = column_nm_curve(&axis, &allow, na);
                let ma = column_allowable_moment(&curve, n_design);
                let ratio_moment = match column_moment_ratio(forces, n_design, na, ma, ma, true) {
                    Ok(ratio) => ratio,
                    Err(reason) => {
                        bending_issue = Some(reason);
                        available_column_moment_ratio(forces, ma, ma, true)
                    }
                };
                let axial_bending_detail = format!(
                "NA={:.1} N, NT={:.1} N, N={:.1} N, MA={:.1} N·mm（等価矩形近似）, mz={} N·mm, my={} N·mm{partial_detail}",
                na, nt, n_design, ma, moment_label(forces.mz), moment_label(forces.my),
            );
                push_axial_bending(
                    &mut components,
                    bending_issue.is_some() || bending_partial,
                    n_design,
                    Some(na),
                    nt,
                    ratio_moment,
                    axial_bending_detail,
                );
            } else {
                push_without_young_ratio(&mut components, n_design, nt, incomplete);
            }
        }

        let boundary_shear_only = ordinary && bending_issue.is_some();
        let confirmed_shear_only = boundary_shear_only || ordinary && (force_issue || span_issue);
        let (q_design_y, q_design_z) = if !shear_reference_valid(confirmed_shear_only, incomplete) {
            (None, None)
        } else if short_damage_control {
            (forces.qy.map(f64::abs), forces.qz.map(f64::abs))
        } else if !main_rebar_valid {
            (
                demand_without_main_rebar(forces.qy, 1),
                demand_without_main_rebar(forces.qz, 2),
            )
        } else if ctx.seismic_qd.is_some() {
            let mu_inp = sepika_core::rc_capacity::RcCapacityInput {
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
                2.0 * sepika_core::rc_capacity::rc_column_mu_simple(&mu_inp, as_total, n_design)
            });
            seismic_column_design_shear(
                ctx,
                forces,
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

        if let Err(outcome) = finish_bending(bending_issue, incomplete) {
            return outcome;
        }
        let basis = "RC 規準14条（円形柱、等価矩形近似）".to_string();
        let mut detail = format!("at={:.1} mm², d={:.1} mm", props.at, props.d);

        if let Some((ratio, lower_bound)) = shear_ratio(
            [q_design_y, q_design_z],
            [(qay, bound_y), (qaz, bound_z)],
            confirmed_shear_only,
            incomplete,
        ) {
            components.push(CheckComponent {
                kind: CheckKind::Shear,
                ratio,
                detail: format!(
                    "QAy={}, QAz={}, αy={}, αz={}, pw={:.5}{}{}",
                    capacity(qay),
                    capacity(qaz),
                    alpha_y,
                    alpha_z,
                    props.pw,
                    shear_ratio_note(lower_bound),
                    girder_yield_note(ctx, [q_design_y, q_design_z]),
                ),
            });
        }

        if (!boundary_shear_only || force_issue) && checks_provisions_here {
            let prov = crate::rc::column_member_provisions(shape, mat, ctx)
                .expect("円形柱の断面諸元と配筋は確認済み");
            if let Some(c) = prov.provision_component() {
                components.push(c);
            }
            detail.push_str(&prov.warning_suffix());
        }

        return CheckOutcome::Checked(CheckResult {
            basis,
            detail,
            components,
        });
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
        let mut components = Vec::new();
        let grade = main_rebar_grade(ctx.rebar_material.as_ref());
        if let Some((ft_z, n_design)) =
            rebar_allowable_tension(grade, info.main_dia.designation_or_diameter_mm(), long_term)
                .filter(|_| main_rebar_valid)
                .zip(n_design)
        {
            let ft_y = ft_z;
            let nt = as_total * ft_z;
            if let Some(n_ratio) = allow.n_ratio {
                let na = column_axial_capacity(gross_area, as_total, allow.fc, ft_z, n_ratio);

                let at_perp_for_z = rect_column_at_perp(as_total, props_z.at, props_z.ac);
                let at_perp_for_y = rect_column_at_perp(as_total, props_y.at, props_y.ac);

                let axis_z = ColumnAxis {
                    props: props_z,
                    at_perp: at_perp_for_z,
                    ft: ft_z,
                };
                let axis_y = ColumnAxis {
                    props: props_y,
                    at_perp: at_perp_for_y,
                    ft: ft_y,
                };

                let curve_z = column_nm_curve(&axis_z, &allow, na);
                let curve_y = column_nm_curve(&axis_y, &allow, na);
                let ma_z = column_allowable_moment(&curve_z, n_design);
                let ma_y = column_allowable_moment(&curve_y, n_design);
                let ratio_moment =
                    match column_moment_ratio(forces, n_design, na, ma_z, ma_y, false) {
                        Ok(ratio) => ratio,
                        Err(reason) => {
                            bending_issue = Some(reason);
                            available_column_moment_ratio(forces, ma_z, ma_y, false)
                        }
                    };
                let axial_bending_detail = format!(
                "NA={:.1} N, NT={:.1} N, N={:.1} N, MA_z={:.1} N·mm, MA_y={:.1} N·mm, mz={} N·mm, my={} N·mm{partial_detail}",
                na, nt, n_design, ma_z, ma_y, moment_label(forces.mz), moment_label(forces.my),
            );
                push_axial_bending(
                    &mut components,
                    bending_issue.is_some() || bending_partial,
                    n_design,
                    Some(na),
                    nt,
                    ratio_moment,
                    axial_bending_detail,
                );
            } else {
                push_without_young_ratio(&mut components, n_design, nt, incomplete);
            }
        }

        let boundary_shear_only = ordinary && bending_issue.is_some();
        let confirmed_shear_only = boundary_shear_only || ordinary && (force_issue || span_issue);
        let (q_design_y, q_design_z) = if !shear_reference_valid(confirmed_shear_only, incomplete) {
            (None, None)
        } else if short_damage_control {
            (forces.qy.map(f64::abs), forces.qz.map(f64::abs))
        } else if !main_rebar_valid {
            (
                demand_without_main_rebar(forces.qy, 1),
                demand_without_main_rebar(forces.qz, 2),
            )
        } else if ctx.seismic_qd.is_some() {
            let sigma_y = rebar_sigma_y_of(ctx.rebar_material.as_ref());
            let mu_of = |b_dir: f64, d_dir: f64, props: &AxisProps, n_design| {
                let mu_inp = sepika_core::rc_capacity::RcCapacityInput {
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
                sepika_core::rc_capacity::rc_column_mu_simple(&mu_inp, as_total, n_design)
            };
            let fallback_z = n_design.map(|n| 2.0 * mu_of(*b, *d, &props_z, n));
            let fallback_y = n_design.map(|n| 2.0 * mu_of(*d, *b, &props_y, n));
            seismic_column_design_shear(
                ctx,
                forces,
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

        if let Err(outcome) = finish_bending(bending_issue, incomplete) {
            return outcome;
        }
        let basis = "RC 規準14条（柱、軸力+二軸曲げ+せん断）".to_string();
        let mut detail = String::new();

        if let Some((ratio, lower_bound)) = shear_ratio(
            [q_design_y, q_design_z],
            [(qay, bound_y), (qaz, bound_z)],
            confirmed_shear_only,
            incomplete,
        ) {
            components.push(CheckComponent {
                kind: CheckKind::Shear,
                ratio,
                detail: format!(
                    "QAy={}, QAz={}, αy={}, αz={}, pw_z={:.5}, pw_y={:.5}{}{}",
                    capacity(qay),
                    capacity(qaz),
                    alpha_y,
                    alpha_z,
                    props_z.pw,
                    props_y.pw,
                    shear_ratio_note(lower_bound),
                    girder_yield_note(ctx, [q_design_y, q_design_z]),
                ),
            });
        }

        if (!boundary_shear_only || force_issue) && checks_provisions_here {
            let prov = crate::rc::column_member_provisions(shape, mat, ctx)
                .expect("矩形柱の断面諸元と配筋は確認済み");
            if let Some(c) = prov.provision_component() {
                components.push(c);
            }
            detail.push_str(&prov.warning_suffix());
        }

        return CheckOutcome::Checked(CheckResult {
            basis,
            detail,
            components,
        });
    }

    unreachable!()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rc::beam::beam_moment_capacity;
    use crate::rc::tests::{
        ctx_column, make_material, make_section, rc_column_rect_shape, rc_rect_shape,
    };
    use crate::DesignCheck;

    #[test]
    fn outside_curve_restriction_applies_only_to_tension() {
        let curve = [(10.0, 20.0), (100.0, 0.0)];
        assert_eq!(column_allowable_moment(&curve, -1.0), 0.0);
        assert_eq!(column_allowable_moment(&curve, 0.0), 20.0);
        assert_eq!(column_allowable_moment(&curve, 5.0), 20.0);
        assert_eq!(column_allowable_moment(&curve, 110.0), 0.0);
    }

    #[test]
    fn one_zero_capacity_axis_preserves_the_other_axis_demand() {
        for zero_z in [true, false] {
            let (ma_z, ma_y) = if zero_z { (0.0, 20.0) } else { (20.0, 0.0) };
            let mut forces = MemberForcesAt {
                pos: 0.5,
                n: Some(-100.0),
                qy: Some(0.0),
                qz: Some(0.0),
                mz: Some(if zero_z { 0.0 } else { 30.0 }),
                mx: Some(0.0),
                my: Some(if zero_z { 30.0 } else { 0.0 }),
            };
            assert_eq!(
                column_moment_ratio(&forces, 100.0, 100.0, ma_z, ma_y, false),
                Ok(1.5)
            );
            if zero_z {
                forces.mz = Some(-1.0);
            } else {
                forces.my = Some(-1.0);
            }
            let reason = column_moment_ratio(&forces, 100.0, 100.0, ma_z, ma_y, false).unwrap_err();
            for field in [
                "NA=100 N", "N=100 N", "MA_z=", "MA_y=", "20 N·mm", "30 N·mm", "-1 N·mm",
            ] {
                assert!(reason.contains(field), "{reason}");
            }
        }
    }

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

        // 令90条表2で両材種とも長期195 N/mm²。同じ幾何・需要なら耐力と検定比も一致する。
        assert_eq!(sd345.components, sd295.components);
        assert_eq!(sd345.detail, sd295.detail);
    }

    #[test]
    fn test_column_axial_capacity_handcalc() {
        let fc = 8.0; // 長期許容圧縮（Fc=24 なら 8.0）
        let ft = 215.0;
        let n_ratio = 15.0;
        let gross = 400.0 * 400.0;
        let as_total = 8.0 * std::f64::consts::PI * (22.0 / 2.0f64).powi(2);
        let na = column_axial_capacity(gross, as_total, fc, ft, n_ratio);

        let ae = gross + (n_ratio - 1.0) * as_total;
        let expected = (fc * ae).min(ft * ae / n_ratio);
        assert!((na - expected).abs() < 1e-6);
    }

    #[test]
    fn test_column_n0_moment_close_to_beam_ma_t() {
        // 梁側のj≒7d/8による近似差を含む比較なので、柱と梁の曲げ耐力には20%の差を許容する。
        let b = 400.0;
        let d_full = 400.0;
        let shape = rc_rect_shape(b, d_full, 8, 22.0, 2, 40.0, 10.0, 100.0, 2);
        let rebar = match &shape {
            SectionShape::RcColumnRect { rebar, .. } => rebar.clone(),
            _ => unreachable!(),
        };
        let sec = make_section(shape.clone());

        let allow = rc_allow(
            24.0,
            sepika_core::units::ConcreteClass::Normal,
            Some("SD345"),
            true,
        );
        let ft = rebar_allowable_tension("SD345", 22.0, true).unwrap();

        let props_z = axis_props_from_shape(&shape, RcDirection::Strong, true).unwrap();
        let bm = beam_moment_capacity(&props_z, ft, allow.fc, allow.n_ratio.unwrap()).unwrap();

        let gross_area = sec.width * sec.depth;
        let as_total = rebar.total_main_area();
        let na = column_axial_capacity(gross_area, as_total, allow.fc, ft, allow.n_ratio.unwrap());

        let axis_z = ColumnAxis {
            props: props_z,
            at_perp: rebar.y_direction_area_mm2(),
            ft,
        };
        let curve = column_nm_curve(&axis_z, &allow, na);
        let ma_at_n0 = interp_ma(&curve, 0.0);

        let rel_diff = (ma_at_n0 - bm.ma).abs() / bm.ma;
        assert!(
            rel_diff < 0.2,
            "N=0 の柱 MA={ma_at_n0} が梁 MA={} と 20% 以上乖離",
            bm.ma
        );
    }

    #[test]
    fn test_column_moment_increases_then_decreases_with_compression() {
        // 過大配筋では耐力のピークが引張側へずれ得るため、圧縮側の山形を確認する入力は軽配筋とする。
        let b = 400.0;
        let d_full = 400.0;
        let shape = rc_rect_shape(b, d_full, 4, 19.0, 1, 40.0, 10.0, 100.0, 2);
        let rebar = match &shape {
            SectionShape::RcColumnRect { rebar, .. } => rebar.clone(),
            _ => unreachable!(),
        };
        let sec = make_section(shape.clone());

        let allow = rc_allow(
            24.0,
            sepika_core::units::ConcreteClass::Normal,
            Some("SD345"),
            true,
        );
        let ft = rebar_allowable_tension("SD345", 19.0, true).unwrap();
        let props_z = axis_props_from_shape(&shape, RcDirection::Strong, true).unwrap();
        let gross_area = sec.width * sec.depth;
        let as_total = rebar.total_main_area();
        let na = column_axial_capacity(gross_area, as_total, allow.fc, ft, allow.n_ratio.unwrap());

        let axis_z = ColumnAxis {
            props: props_z,
            at_perp: rebar.y_direction_area_mm2(),
            ft,
        };
        let curve = column_nm_curve(&axis_z, &allow, na);

        let m_at_0 = interp_ma(&curve, 0.0);
        let m_at_mid = interp_ma(&curve, na * 0.3);
        let m_at_near_na = interp_ma(&curve, na * 0.98);

        assert!(
            m_at_mid > m_at_0,
            "圧縮軸力の増加で MA は一旦増加するはず: m0={m_at_0}, mid={m_at_mid}"
        );
        assert!(
            m_at_near_na < m_at_mid,
            "軸力が NA に近づくと MA は減少するはず: mid={m_at_mid}, near_na={m_at_near_na}"
        );
    }

    #[test]
    fn test_column_biaxial_linear_sum() {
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

    /// 矩形柱: components に AxialBending・Shear が含まれ、その最大値が
    /// ratio と一致することを確認する。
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

    /// メカニズム方向欠落（内側 None）は外側未算定と同じく 2·Mu フォールバック。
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

    /// `RcColumnRect` 柱の検定値が、`axis_props_from_shape` 経由の諸元と一致する。
    #[test]
    fn test_old_rect_column_check_matches_axis_props_from_shape() {
        let shape = rc_rect_shape(400.0, 400.0, 8, 22.0, 1, 40.0, 10.0, 100.0, 2);
        let sec = make_section(shape.clone());
        let mat = make_material(24.0, "SD345");
        let ctx = ctx_column(LoadTerm::Short);
        let forces = MemberForcesAt {
            pos: 0.0,
            n: Some(-300_000.0),
            qy: Some(0.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(40_000_000.0),
        };
        let r = crate::rc::RcDesign
            .check(&forces, &sec, &mat, &ctx)
            .unwrap_checked();

        let rebar = match &shape {
            SectionShape::RcColumnRect { rebar, .. } => rebar,
            _ => unreachable!(),
        };
        let allow = rc_allow(
            24.0,
            sepika_core::units::ConcreteClass::Normal,
            Some("SD345"),
            false,
        );
        let props_z = axis_props_from_shape(&shape, RcDirection::Strong, true).unwrap();
        let ft =
            rebar_allowable_tension("SD345", rebar.main_dia.designation_or_diameter_mm(), false)
                .unwrap();
        let ft_axial =
            rebar_allowable_tension("SD345", rebar.main_dia.designation_or_diameter_mm(), false)
                .unwrap();
        let gross_area = sec.width * sec.depth;
        let as_total = rebar.total_main_area();
        let na = column_axial_capacity(
            gross_area,
            as_total,
            allow.fc,
            ft_axial,
            allow.n_ratio.unwrap(),
        );
        let axis_z = ColumnAxis {
            props: props_z,
            at_perp: rect_column_at_perp(as_total, props_z.at, props_z.ac),
            ft,
        };
        let ma_z = interp_ma(&column_nm_curve(&axis_z, &allow, na), -forces.n.unwrap());
        let expected = ((-forces.n.unwrap()) / na).max(forces.mz.unwrap().abs() / ma_z);

        assert!(
            (r.ratio() - expected).abs() < 1e-9,
            "RcColumnRect 柱の検定比が axis_props_from_shape 経由と一致しない: {} vs {}",
            r.ratio(),
            expected
        );
    }

    /// 新 `RcColumnRect` の許容 N-M 用 at_perp は、全主筋 ag から検討方向の
    /// 引張側・圧縮側最外段 at・ac を除いた残りであり、交点筋を二重計上しない。
    #[test]
    fn test_rc_column_rect_at_perp_excludes_intersection_bars() {
        let shape = rc_column_rect_shape();
        let rebar = match &shape {
            SectionShape::RcColumnRect { rebar, .. } => rebar,
            _ => unreachable!(),
        };
        let ag = rebar.total_main_area();
        let props_z = axis_props_from_shape(&shape, RcDirection::Strong, true).unwrap();
        let props_y = axis_props_from_shape(&shape, RcDirection::Weak, true).unwrap();

        let at_perp_z = rect_column_at_perp(ag, props_z.at, props_z.ac);
        let at_perp_y = rect_column_at_perp(ag, props_y.at, props_y.ac);

        assert!(
            (props_z.at + props_z.ac + at_perp_z - ag).abs() < 1e-9,
            "強軸: at+ac+at_perp が全主筋 ag に一致しない: {} + {} + {} != {}",
            props_z.at,
            props_z.ac,
            at_perp_z,
            ag
        );
        assert!(
            (props_y.at + props_y.ac + at_perp_y - ag).abs() < 1e-9,
            "弱軸: at+ac+at_perp が全主筋 ag に一致しない: {} + {} + {} != {}",
            props_y.at,
            props_y.ac,
            at_perp_y,
            ag
        );
        assert!(
            (at_perp_z - rebar.y_direction_area_mm2()).abs() > 1e-9,
            "強軸 at_perp が Y 方向全筋（交点筋を二重計上）になっている: {}",
            at_perp_z
        );
        assert!(
            (at_perp_y - rebar.x_direction_area_mm2()).abs() > 1e-9,
            "弱軸 at_perp が X 方向全筋（交点筋を二重計上）になっている: {}",
            at_perp_y
        );
    }
}
