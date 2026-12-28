use sepika_core::geom::vec3::dist;
use sepika_core::ids::ElemId;
use sepika_core::model::{ElementData, Material, MemberLoadKind, Model, Section};
use sepika_element::frame::beam::MemberForces;
use sepika_element::frame::member_load::{
    frame_static_strong_bending, FrameStaticBendingError, FrameStaticStrongBending,
};

use super::{combine_incomplete_reasons, retain_governing_section_checks, strength_outcomes};
use crate::steel::{
    check_h_column_local_buckling_applicability, column_span_parameters, StaticColumnSectionCheck,
    SymmetricHFullTension, SAME_POINT_SHEAR_FORMULA,
};
use crate::{
    CheckComponent, CheckKind, CheckOutcome, CheckResult, DesignCtx, MemberForcesAt, SteelDesign,
};
use sepika_solver::common::member_response::StaticMemberLoads;
use FrameStaticBendingError::{Distribution, Stations};

pub(super) fn check(
    model: &Model,
    elem: &ElementData,
    forces: &MemberForces,
    ctx: &DesignCtx,
    loads: Result<&StaticMemberLoads<'_>, &&str>,
    section_issue: Option<&str>,
    outcomes: &mut Vec<(ElemId, f64, CheckOutcome)>,
) -> bool {
    let (mut positions, position_issue) =
        crate::design_position::nominal_design_positions(elem, ctx.length, false);
    if positions.is_empty() {
        outcomes.push((
            elem.id,
            0.5,
            CheckOutcome::Skipped {
                reason: position_issue.expect("検定断面がない場合の理由").into(),
            },
        ));
        return true;
    }
    if let Ok(loads) = loads {
        positions.extend_from_slice(loads.attachment_positions(elem.id));
        positions.sort_by(f64::total_cmp);
        positions.dedup();
    }
    let duplicate = forces.at.windows(2).any(|pair| pair[0].0 == pair[1].0);
    if !duplicate
        && !forces.at.is_empty()
        && forces.at.iter().all(|(_, f)| f[1] == 0.0 && f[5] == 0.0)
        && loads.as_ref().map_or_else(
            |_| {
                !model
                    .load_cases
                    .iter()
                    .flat_map(|case| &case.member)
                    .any(|load| load.elem == elem.id)
            },
            |loads| loads.for_member(elem.id).is_empty(),
        )
    {
        return false;
    }
    let check_positions = crate::design_position::CheckPositions::new(model);
    let properties = |xi| {
        let sec = check_positions.section_at(elem.id, xi)?;
        Some((sec, model.materials.get(sec.material?.index())?))
    };
    let recovered = recover(model, elem, loads, forces);
    let partial_recovery = recovered.is_ok()
        && forces
            .at
            .iter()
            .any(|(_, cut)| cut.iter().any(|value| !value.is_finite()));
    let no_strong_bending = !partial_recovery
        && recovered
            .as_ref()
            .is_ok_and(|(span, _)| !span.has_strong_bending)
        && forces.at.iter().all(|(_, force)| force[5] == 0.0);
    let i_end_has_jump = recovered.as_ref().is_ok_and(|(span, _)| {
        span.sections.first().is_some_and(|cut| {
            cut.recovered.is_i_face && cut.recovered.right.as_ref().is_ok_and(Option::is_some)
        })
    });
    // 強軸曲げがなくても、i端集中荷重で断面力が跳ぶ場合は保存左側を区間内の照査に使えない。
    if no_strong_bending && !i_end_has_jump && !duplicate {
        return false;
    }
    let mut span_reason = None;
    let mut span_reason_is_lateral_support = false;
    let mut span_description = None;
    let mut saved_parameters = None;
    let mut assumed_c = false;
    let unclassified = "補剛区間の強軸曲げの単調変化または区間内部の絶対値最大を確認できません";
    let parameters = match &recovered {
        Ok((span, _)) if no_strong_bending || duplicate => {
            span_reason = span.combination_issue.map(str::to_owned);
            None
        }
        Ok((span, axes)) => {
            let length_mm = dist(axes[0], axes[1]);
            let interval = format!("実材軸の補剛区間 [0, {length_mm:.3}] mm");
            let support = support_interval(model, elem, ctx, *axes, length_mm);
            let lateral_support_unconfirmed = support.is_err();
            let verified = support.and_then(|()| {
                if let Some(parameters) = column_span_parameters(
                    span.interior_maximum,
                    span.monotonic,
                    span.end_moments_nmm,
                ) {
                    Ok(parameters)
                } else if !partial_recovery {
                    assumed_c = true;
                    Ok((1.0, 0.3))
                } else {
                    Err(unclassified)
                }
            });
            span_description = Some(match verified {
                Ok(_) if assumed_c => interval,
                Ok((c, p_lambda_b)) => {
                    saved_parameters = saved_monotonic_parameters(span)
                        .filter(|alternative| *alternative != (c, p_lambda_b));
                    let [i, j] = span.end_moments_nmm.map(|moment| moment / 1e6);
                    let distribution = if span.interior_maximum {
                        match span.interior_witness {
                            Some((x, Some([lo, hi]))) => format!("区間内部に絶対値最大（根拠 x≈{x:.6} mm、荷重区間 ({lo}, {hi}) mm の内部）"),
                            Some((x, None)) => format!("区間内部に絶対値最大（根拠 x≈{x:.6} mm）"),
                            None => "区間内部に絶対値最大".into(),
                        }
                    } else if saved_parameters.is_some() {
                        "符号付き曲げが単調、回復端部比の係数".into()
                    } else {
                        "符号付き曲げが単調".into()
                    };
                    format!("{interval}。{distribution}（i端 {i:.6}、j端 {j:.6} kN·m）。C={c:.4}, pλb={p_lambda_b:.4}")
                }
                Err(reason) => {
                    span_reason = Some(reason.to_owned());
                    span_reason_is_lateral_support = lateral_support_unconfirmed;
                    format!("実材軸 [0, {length_mm:.3}] mm")
                }
            });
            if partial_recovery {
                if span.combination_issue.is_some() {
                    span_reason_is_lateral_support = false;
                }
                span_reason = combine_incomplete_reasons(span_reason, span.combination_issue);
            }
            verified.ok()
        }
        Err(Stations(reason) | Distribution(reason)) => {
            span_reason = Some(reason.clone());
            if let Some(Err(reason)) = ctx.column_lateral_buckling_length {
                span_reason = combine_incomplete_reasons(span_reason, Some(reason));
            }
            None
        }
    };

    let section_scope = StaticColumnSectionCheck {
        parameters,
        assumed_c,
        zero_shear_limit: false,
        weak_shear_disagreement: false,
        independent_stress_available: recovered.is_ok(),
        other_cut_on_disagreement: None,
    };
    let first = outcomes.len();
    let check_section = |xi,
                         x_mm: f64,
                         force: [Option<f64>; 6],
                         cut_side: Option<crate::CutSide>,
                         scope: StaticColumnSectionCheck,
                         local_issue: Option<&str>|
     -> Vec<CheckOutcome> {
        let Some((sec, mat)) = properties(xi) else {
            return vec![CheckOutcome::Skipped {
                reason: "検定位置の断面または材料を確認できません".into(),
            }];
        };
        let section_issue=section_issue.or_else(||crate::steel::symmetric_h_web(sec).is_none().then_some("局部座屈の幅厚比条件は未確認です。上下対称H形鋼の実断面形状を確認できないため、強軸曲げ・横座屈は未算定です"));
        let section_issue =
            combine_incomplete_reasons(section_issue.map(str::to_owned), local_issue);
        let f = MemberForcesAt::from_available(xi, force);
        let full_tension = SymmetricHFullTension::resolve(&f, sec).is_some();
        let parameters = if f.n.is_some_and(|n| n > 0.0) && f.my.is_some_and(|my| my != 0.0) {
            None
        } else {
            scope.parameters
        };
        let evaluate = |parameters| {
            SteelDesign.check_static_column_section(
                &f,
                sec,
                mat,
                ctx,
                StaticColumnSectionCheck {
                    parameters,
                    ..scope
                },
                section_issue.as_deref(),
            )
        };
        let (mut outcome, mut section_reason) = evaluate(parameters);
        if let Some((recovered, saved)) = parameters
            .zip(saved_parameters)
            .filter(|_| f.mz.is_some_and(|mz| mz != 0.0) && section_issue.is_none())
        {
            let (saved_outcome, _) = evaluate(Some(saved));
            let recovered_ratio = axial_bending_ratio(&outcome);
            let saved_ratio = axial_bending_ratio(&saved_outcome);
            if recovered_ratio.map(|ratio| ratio > 1.0) != saved_ratio.map(|ratio| ratio > 1.0) {
                let describe = |(c, p): (f64, f64), ratio: Option<f64>| {
                    let ratio = ratio.map_or_else(|| "未算定".into(), |ratio| ratio.to_string());
                    format!("C={c:.10}, pλb={p:.10}, 軸曲げ比={ratio}")
                };
                let reason = format!(
                    "保存端部比と回復端部比で同じ切断面の軸曲げの適否が一致しないため未算定です（保存端部比: {}、回復端部比: {}）",
                    describe(saved, saved_ratio),
                    describe(recovered, recovered_ratio),
                );
                let (independent, incomplete) = evaluate(None);
                outcome = independent;
                section_reason = combine_incomplete_reasons(incomplete, Some(&reason));
            }
        }
        let label = match cut_side {
            Some(crate::CutSide::I) => "（集中荷重の左側）",
            Some(crate::CutSide::J) => "（集中荷重の右側）",
            _ => "",
        };
        let location = format!(
            "実材軸i端から x={x_mm:.6} mm{label}。N={}, Mz={}",
            f.n.map_or_else(|| "未算定".into(), |n| format!("{:.6} kN", n / 1e3)),
            f.mz.map_or_else(|| "未算定".into(), |mz| format!("{:.6} kN·m", mz / 1e6)),
        );
        let mut detail = match &span_description {
            Some(description) => format!("{location}。{description}"),
            None => location,
        };
        match &mut outcome {
            CheckOutcome::Checked(result) => {
                if let Some(side) = cut_side {
                    result.set_cut_side(side);
                }
                if result
                    .components
                    .iter()
                    .any(|c| c.steel_column_assumed_c().is_some())
                {
                    detail.push_str(&format!(
                        "。{unclassified}。Cを算定できないためC=1.0、pλb=0.3を仮定"
                    ));
                }
                if !result.detail.is_empty() {
                    result.detail.push('。');
                }
                result.detail.push_str(&detail);
                if let Some((strong, weak)) = ctx.lk_y.zip(ctx.lk_z).filter(|(strong, weak)| {
                    [*strong, *weak]
                        .into_iter()
                        .all(|length| length.is_finite() && length > 0.0)
                }) {
                    result.detail.push_str(&format!(
                        "。採用座屈長さ [mm]　強軸 {strong} ／ 弱軸 {weak}"
                    ));
                }
            }
            CheckOutcome::Skipped { reason } => {
                reason.push_str(&format!("。{detail}"));
            }
        }
        let span_reason = span_reason
            .as_ref()
            .map(|reason| format!("{reason}。{detail}"));
        let section_reason = section_reason.map(|reason| {
            if span_reason.is_some() {
                reason
            } else {
                format!("{reason}。{detail}")
            }
        });
        let lateral_support_only = full_tension && span_reason_is_lateral_support;
        let incomplete = combine_incomplete_reasons(
            section_reason,
            if lateral_support_only {
                None
            } else {
                span_reason.as_deref()
            },
        );
        strength_outcomes(outcome, incomplete.as_deref()).collect()
    };
    let check_same_cut =
        |xi, x_mm, recovered: [f64; 6], saved: Option<[f64; 6]>, side, zero_shear_limit| {
            let mut recovered = crate::available_components(recovered);
            let saved = saved.map(crate::available_components);
            if let Some(saved) = saved.filter(|_| partial_recovery) {
                // 同じ断面で保存値が欠けていれば、回復値だけでその成分の適用を確定しない。
                for (value, observed) in recovered.iter_mut().zip(saved) {
                    if observed.is_none() {
                        *value = None;
                    }
                }
            }
            let disagreement = saved.and_then(|saved| {
                let (sec, mat) = properties(xi)?;
                section_applicability_difference(sec, mat, saved, recovered)
            });
            let issue = disagreement.as_deref().or_else(|| {
                (saved.is_none() && recovered[3].is_none())
                    .then_some("未保存の切断側で材軸ねじりがないことを確認できません")
            });
            let weak_shear_disagreement = saved.is_some_and(|saved| {
                saved[2]
                    .zip(recovered[2])
                    .is_some_and(|(saved, recovered)| (saved == 0.0) != (recovered == 0.0))
            });
            let scope = StaticColumnSectionCheck {
                zero_shear_limit,
                weak_shear_disagreement,
                ..section_scope
            };
            let mut checked = check_section(
                xi,
                x_mm,
                recovered,
                side,
                StaticColumnSectionCheck {
                    other_cut_on_disagreement: saved.filter(|_| issue.is_some()),
                    ..scope
                },
                issue,
            );
            if let Some(saved) = saved.filter(|saved| *saved != recovered) {
                for outcome in check_section(
                    xi,
                    x_mm,
                    saved,
                    side,
                    StaticColumnSectionCheck {
                        other_cut_on_disagreement: issue.map(|_| recovered),
                        ..scope
                    },
                    issue,
                ) {
                    add_saved_check(&mut checked, outcome, recovered[1], saved[1]);
                }
            }
            checked
        };

    let sections = recovered
        .as_ref()
        .ok()
        .map_or(&[][..], |(span, _)| span.sections.as_slice());
    let [i_bound, j_bound] = crate::design_position::prepared_end_positions(elem, ctx.length);
    let mut paired_positions = Vec::new();
    let at_i_end =
        |kind: &MemberLoadKind| matches!(kind, MemberLoadKind::Point { a: 0.0, p } if *p != 0.0);
    let load_at_i_end = loads.map_or_else(
        |_| {
            model
                .load_cases
                .iter()
                .flat_map(|case| &case.member)
                .any(|load| load.elem == elem.id && at_i_end(&load.kind))
        },
        |loads| {
            loads
                .for_member(elem.id)
                .iter()
                .any(|(_, load)| at_i_end(&load.kind))
        },
    );
    let mut recorded_positions = Vec::with_capacity(positions.len());
    for xi in positions {
        let mut hits = forces.at.iter().filter(|(pos, _)| *pos == xi);
        let force = hits.next().map(|&(_, force)| force);
        let missing = if hits.next().is_some() {
            Some("鋼柱の検定位置の解析断面力が重複しています")
        } else if force.is_none() {
            Some("鋼柱の検定位置の解析断面力がありません")
        } else if matches!(recovered, Err(Stations(_))) {
            Some("鋼柱の検定位置の解析断面力を照合できません")
        } else {
            loads
                .ok()
                .and_then(|loads| loads.confirm_recorded_section_cut(elem, xi).err())
        };
        if let Some(reason) = missing {
            let reason = combine_incomplete_reasons(Some(reason.into()), span_reason.as_deref())
                .expect("未算定理由あり");
            outcomes.push((elem.id, xi, CheckOutcome::Skipped { reason }));
            continue;
        }
        let force = force.expect("一意な検定断面力");
        recorded_positions.push(xi);
        if sections.iter().any(|section| {
            section.recovered.x_mm == xi * ctx.length && section.saved_left.is_some()
        }) {
            continue;
        }
        if xi == 0.0 && load_at_i_end {
            outcomes.push((
                elem.id,
                xi,
                CheckOutcome::Skipped {
                    reason: "鋼柱i端の集中荷重の部材内側の断面力を確認できません".into(),
                },
            ));
            continue;
        }
        outcomes.extend(
            check_section(
                xi,
                xi * ctx.length,
                crate::available_components(force),
                None,
                section_scope,
                None,
            )
            .into_iter()
            .map(|outcome| (elem.id, xi, outcome)),
        );
    }
    for section in sections {
        let cut = &section.recovered;
        let Some(&xi) = recorded_positions
            .iter()
            .find(|&&xi| xi * ctx.length == cut.x_mm && section.saved_left.is_some())
        else {
            continue;
        };
        let [left_zero_limit, right_zero_limit] = section.zero_shear_limits;
        let right = cut.right.as_ref().ok().and_then(Option::as_ref);
        let i_boundary = xi == i_bound;
        let j_boundary = xi == j_bound;
        if !i_boundary && !j_boundary && right.is_some() && !paired_positions.contains(&xi) {
            paired_positions.push(xi);
        }
        if !i_boundary || matches!(cut.right, Ok(None)) {
            let side = right.is_some().then_some(crate::CutSide::I);
            outcomes.extend(
                check_same_cut(
                    xi,
                    cut.x_mm,
                    cut.left,
                    section.saved_left,
                    side,
                    left_zero_limit,
                )
                .into_iter()
                .map(|outcome| (elem.id, xi, outcome)),
            );
        }
        if j_boundary {
            continue;
        }
        if let Some(&force) = right {
            let side = Some(crate::CutSide::J);
            let mut checked = check_same_cut(
                xi,
                cut.x_mm,
                force,
                section.saved_right.as_ref().ok().copied().flatten(),
                side,
                right_zero_limit,
            );
            if let Err(reason) = &section.saved_right {
                let reason = format!(
                    "実材軸i端から x={:.6} mm（集中荷重の右側）。{reason}",
                    cut.x_mm
                );
                if let Some(CheckOutcome::Skipped { reason: prior }) = checked
                    .iter_mut()
                    .find(|row| matches!(row, CheckOutcome::Skipped { .. }))
                {
                    prior.push('。');
                    prior.push_str(&reason);
                } else {
                    checked = checked
                        .into_iter()
                        .flat_map(|outcome| strength_outcomes(outcome, Some(&reason)))
                        .collect();
                }
            }
            outcomes.extend(checked.into_iter().map(|outcome| (elem.id, xi, outcome)));
        } else if let Err(reason) = &cut.right {
            if !i_boundary && !paired_positions.contains(&xi) {
                paired_positions.push(xi);
            }
            outcomes.push((
                elem.id,
                xi,
                CheckOutcome::Skipped {
                    reason: reason.clone(),
                },
            ));
        }
    }
    retain_governing_section_checks(outcomes, first, &paired_positions);
    if outcomes.len() == first {
        let reason = combine_incomplete_reasons(span_reason, section_issue);
        outcomes.push((
            elem.id,
            0.5,
            CheckOutcome::Skipped {
                reason: format!(
                    "単一補剛区間の強軸曲げ・横座屈は未算定です。{}",
                    reason
                        .as_deref()
                        .unwrap_or("同じ断面で有限な解析断面力を確認できません"),
                ),
            },
        ));
    }
    if let Some(reason) = position_issue {
        outcomes.push((
            elem.id,
            0.5,
            CheckOutcome::Skipped {
                reason: reason.into(),
            },
        ));
    }
    outcomes[first..].sort_by(|(_, a, _), (_, b, _)| a.total_cmp(b));
    true
}

fn saved_monotonic_parameters(span: &FrameStaticStrongBending) -> Option<(f64, f64)> {
    if span.interior_maximum || !span.monotonic {
        return None;
    }
    let i = span
        .sections
        .first()
        .filter(|cut| cut.recovered.is_i_face)?;
    let j = span.sections.last().filter(|cut| cut.recovered.is_j_face)?;
    // i端の集中力は曲げを不連続にしないが、区間外側の断面力では照査しない。
    let i_mz = (*i.recovered.right.as_ref().ok()?).or(i.saved_left)?[5];
    column_span_parameters(false, true, [i_mz, j.saved_left?[5]])
}

fn axial_bending_ratio(outcome: &CheckOutcome) -> Option<f64> {
    let CheckOutcome::Checked(result) = outcome else {
        return None;
    };
    result
        .components
        .iter()
        .find(|component| component.kind == CheckKind::AxialBending && component.ratio.is_finite())
        .map(|component| component.ratio)
}

fn includes_formula(other: &CheckComponent, component: &CheckComponent) -> bool {
    other.kind == component.kind
        && (component.kind != CheckKind::Shear
            || !component.detail.contains(SAME_POINT_SHEAR_FORMULA)
            || other.detail.contains(SAME_POINT_SHEAR_FORMULA))
}

fn covers_check(
    other: &CheckResult,
    other_qy_n: Option<f64>,
    check: &CheckResult,
    qy_n: Option<f64>,
) -> bool {
    !check.components.is_empty()
        && check.components.iter().all(|component| {
            other.components.iter().any(|other| {
                includes_formula(other, component)
                    && other.ratio.is_finite()
                    && component.ratio >= 0.0
                    && other.ratio >= component.ratio
                    && (component.kind != CheckKind::Shear
                        || other_qy_n
                            .zip(qy_n)
                            .is_some_and(|(other, qy)| other.abs() >= qy.abs()))
            })
        })
}

fn add_saved_check(
    recovered: &mut Vec<CheckOutcome>,
    mut outcome: CheckOutcome,
    recovered_qy_n: Option<f64>,
    saved_qy_n: Option<f64>,
) {
    const SAVED_CUT: &str = "。同じ切断面の保存断面力による照査";
    let mut replacement = None;
    match &mut outcome {
        CheckOutcome::Skipped { reason } => {
            if recovered.iter().any(
                |row| matches!(row, CheckOutcome::Skipped { reason: prior } if prior == reason),
            ) {
                return;
            }
            reason.push_str(SAVED_CUT);
        }
        CheckOutcome::Checked(saved) => {
            if saved.components.is_empty() {
                return;
            }
            if let Some((index, prior)) =
                recovered
                    .iter()
                    .enumerate()
                    .find_map(|(index, row)| match row {
                        CheckOutcome::Checked(prior) if prior.basis == saved.basis => {
                            Some((index, prior))
                        }
                        _ => None,
                    })
            {
                if covers_check(prior, recovered_qy_n, saved, saved_qy_n) {
                    return;
                }
                if covers_check(saved, saved_qy_n, prior, recovered_qy_n) {
                    replacement = Some(index);
                } else if saved.components.iter().all(|component| {
                    (0.0..=1.0).contains(&component.ratio)
                        && prior.components.iter().any(|prior| {
                            prior.ratio.is_finite()
                                && prior.ratio >= 0.0
                                && includes_formula(prior, component)
                        })
                }) {
                    return;
                }
            }
            saved.detail.push_str(SAVED_CUT);
        }
    }
    if let Some(index) = replacement {
        recovered[index] = outcome;
    } else {
        recovered.push(outcome);
    }
}

fn section_applicability_difference(
    sec: &Section,
    mat: &Material,
    saved: [Option<f64>; 6],
    recovered: [Option<f64>; 6],
) -> Option<String> {
    let biaxial_tension = |f: [Option<f64>; 6]| {
        f[0].is_some_and(|n| n > 0.0)
            && f[4].is_some_and(|my| my != 0.0)
            && f[5].is_some_and(|mz| mz != 0.0)
    };
    let known = |indices: &[usize]| {
        indices
            .iter()
            .all(|&i| saved[i].is_some() && recovered[i].is_some())
    };
    for (differs, condition) in [
        (
            known(&[3]) && (saved[3] == Some(0.0)) != (recovered[3] == Some(0.0)),
            "材軸ねじりの有無",
        ),
        (
            saved[0]
                .zip(recovered[0])
                .is_some_and(|(saved, recovered)| (saved < 0.0) != (recovered < 0.0)),
            "圧縮軸力の有無",
        ),
        (
            known(&[0, 4, 5]) && biaxial_tension(saved) != biaxial_tension(recovered),
            "引張軸力と二軸曲げの併存条件",
        ),
    ] {
        if differs {
            return Some(format!("保存断面力と回復断面力で{condition}が一致しません"));
        }
    }
    if !known(&[0, 3, 4, 5]) || [0, 3, 4, 5].into_iter().all(|i| saved[i] == recovered[i]) {
        return None;
    }
    let limitation = |force| {
        let f = MemberForcesAt::from_available(0.0, force);
        (f.mx == Some(0.0)
            && (f.n.is_some_and(|n| n < 0.0)
                || f.my.is_some_and(|my| my != 0.0)
                || f.mz.is_some_and(|mz| mz != 0.0)))
        .then(|| check_h_column_local_buckling_applicability(&f, sec, mat).err())
        .flatten()
    };
    let reason = match (limitation(saved), limitation(recovered)) {
        (Some(reason), None) => format!("保存値: {reason}"),
        (None, Some(reason)) => format!("回復値: {reason}"),
        _ => return None,
    };
    Some(format!(
        "保存断面力と回復断面力で局部座屈の適用条件が一致しません。{reason}"
    ))
}

fn node_ends(model: &Model, elem: &ElementData) -> Option<[[f64; 3]; 2]> {
    let &[i, j] = elem.nodes.as_slice() else {
        return None;
    };
    Some([model.node(i)?.coord, model.node(j)?.coord])
}

fn recover(
    model: &Model,
    elem: &ElementData,
    loads: Result<&StaticMemberLoads<'_>, &&str>,
    forces: &MemberForces,
) -> Result<(FrameStaticStrongBending, [[f64; 3]; 2]), FrameStaticBendingError> {
    let loads = loads
        .map_err(|reason| Distribution((*reason).to_owned()))?
        .for_member(elem.id);
    let axes = model
        .primary_frame_axis_ends(elem)
        .map_err(Stations)?
        .or_else(|| node_ends(model, elem))
        .ok_or_else(|| Stations("柱の実材軸両端を確認できません".into()))?;
    let span = frame_static_strong_bending(axes, elem.local_axis.ref_vector, loads, forces)?;
    Ok((span, axes))
}

fn support_interval(
    model: &Model,
    elem: &ElementData,
    ctx: &DesignCtx,
    axes: [[f64; 3]; 2],
    length_mm: f64,
) -> Result<(), &'static str> {
    let lb_mm = ctx
        .column_lateral_buckling_length
        .ok_or("柱の横座屈長さを確認できません")??;
    let has_support_confirmation = ctx
        .steel_attr
        .as_ref()
        .is_some_and(|attr| attr.column_lateral_buckling_end_supports.is_some());
    if lb_mm <= 1e-9
        || (!has_support_confirmation && node_ends(model, elem) != Some(axes))
        || (lb_mm - length_mm).abs() > 32.0 * f64::EPSILON * length_mm
    {
        return Err(
            "採用横座屈長さを定める両端と実材軸の両端が一致せず、単一補剛区間を確認できません",
        );
    }
    Ok(())
}
