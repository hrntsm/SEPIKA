use std::collections::HashMap;

use super::{ElemId, MemberForces, SteelRouteTwoDemand};
use sepika_core::model::{ElementKind, Model};
use sepika_design_jp::{CheckOutcome, MemberDesignCheckOptions, MemberDesignCheckReport};

pub const SCOPE: &str =
    "S造ルート2の応力割増し。部材の許容応力度を照査。計算ルートの適用資格と接合部等は別途照査";
pub const ORDINARY_NOTE: &str =
    "通常の地震時応力による検定。S造ルート2の応力割増しと周辺部材・下階への伝達は未確認";
const EXCLUDED: &str =
    "未割増しの地震時応力による検定。S造ルート2の割増し応力による接合部・柱脚と壁は別途照査";

pub fn document_ordinary_seismic_scope(report: &mut MemberDesignCheckReport, model: &Model) {
    if !model.elements.iter().any(|elem| {
        matches!(elem.kind, ElementKind::Brace { .. })
            && model.element_material(elem).is_some_and(|material| {
                material.category == sepika_core::model::MaterialCategory::Steel
            })
    }) {
        return;
    }
    for (_, _, outcome) in &mut report.member_checks {
        label_scope(outcome, ORDINARY_NOTE);
    }
    for (_, _, outcome) in &mut report.joint_checks {
        label_scope(outcome, ORDINARY_NOTE);
    }
    for wall in &mut report.wall_checks {
        label_scope(&mut wall.outcome, ORDINARY_NOTE);
    }
}

/// 層別割増しと軸力伝達を部材検定へ反映する。算定不能時も独立に確定した不適合を残す。
pub fn apply_steel_route_two(
    report: &mut MemberDesignCheckReport,
    model: &Model,
    options: &MemberDesignCheckOptions<'_>,
    response: Result<SteelRouteTwoDemand, String>,
) {
    let mut ordinary = std::mem::take(&mut report.member_checks);
    for (_, _, result) in &mut report.joint_checks {
        label_scope(result, EXCLUDED);
    }
    for wall in &mut report.wall_checks {
        label_scope(&mut wall.outcome, EXCLUDED);
    }
    let mut independent = MemberDesignCheckReport {
        member_checks: ordinary.clone(),
        ..Default::default()
    };
    independent.skip_for_load_state("S造ルート2の応力未算定");
    independent
        .member_checks
        .retain(|(_, _, outcome)| matches!(outcome, CheckOutcome::Checked(_)));
    let demand = match response {
        Ok(response) => response,
        Err(reason) => {
            for (_, _, outcome) in &mut ordinary {
                *outcome = CheckOutcome::Skipped {
                    reason: format!("S造ルート2 未算定（{reason}）"),
                };
            }
            ordinary.extend(independent.member_checks);
            report.member_checks = ordinary;
            return;
        }
    };
    if let Some(direction_issue) = &demand.direction_issue {
        for (elem, _, outcome) in &mut ordinary {
            let reason = demand.unconfirmed.get(elem).unwrap_or(direction_issue);
            *outcome = CheckOutcome::Skipped {
                reason: format!("S造ルート2 未算定（{reason}）"),
            };
        }
        ordinary.extend(independent.member_checks);
        report.member_checks = ordinary;
        return;
    }

    let checked = (|| {
        let beam_errors = HashMap::new();
        let route_options = MemberDesignCheckOptions {
            steel_beam_span_load_terms: options.load_terms,
            saved_steel_beam_load_terms: options.load_terms,
            steel_beam_span_source_error: Some(Ok(&beam_errors)),
            // 補強・接合部の別目的で回収した未割増し断面力を混用しない。
            steel_panel_column_face_forces: &[],
            rc_column_face_forces: &[],
            rc_beam_qd1_face_forces: &[],
            ..options.clone()
        };
        let evaluate = |response: &[(ElemId, MemberForces)]| {
            sepika_design_jp::run_member_design_checks_from_saved_response(
                model,
                response,
                &[],
                &route_options,
            )
            .map(|report| report.member_checks)
        };
        let base = evaluate(&demand.member_forces)?;
        let mut transferred = demand.member_forces;
        for (id, forces) in &demand.column_transfer {
            if let Some((_, row)) = transferred.iter_mut().find(|(elem, _)| *elem == *id) {
                row.clone_from(forces);
            }
        }
        let mut transferred = evaluate(&transferred)?;
        transferred.retain(|(id, _, _)| {
            demand
                .column_transfer
                .iter()
                .any(|(column, _)| column == id)
        });
        let mut accepted = Vec::new();
        for (rows, branch) in [(base, "階の倍率"), (transferred, "軸力伝達")] {
            for (id, pos, mut outcome) in rows {
                let Some(factor) = demand.factor_by_member.get(&id) else {
                    continue;
                };
                if demand.unconfirmed.contains_key(&id)
                    && !matches!(&outcome, CheckOutcome::Checked(result) if !result.ok())
                {
                    continue;
                }
                label_scope(
                    &mut outcome,
                    &format!("{SCOPE}。{branch}、地震成分の倍率 {factor:.4}"),
                );
                accepted.push((id, pos, outcome));
            }
        }
        Ok::<_, String>(accepted)
    })();
    report.member_checks = match checked {
        Ok(mut accepted) => {
            for (id, pos, _) in ordinary {
                let reason = demand.unconfirmed.get(&id).map(String::as_str).or_else(|| {
                    (!accepted
                        .iter()
                        .any(|(elem, xi, _)| *elem == id && *xi == pos))
                    .then_some("適用範囲内の部材と断面力を確認できません")
                });
                if let Some(reason) = reason {
                    accepted.push((
                        id,
                        pos,
                        CheckOutcome::Skipped {
                            reason: format!("S造ルート2 未算定（{reason}）"),
                        },
                    ));
                }
            }
            accepted
        }
        Err(reason) => ordinary
            .into_iter()
            .map(|(id, pos, _)| {
                (
                    id,
                    pos,
                    CheckOutcome::Skipped {
                        reason: format!("S造ルート2 未算定（{reason}）"),
                    },
                )
            })
            .collect(),
    };
    for (id, pos, outcome) in independent.member_checks {
        if !report.member_checks.iter().any(|(elem, xi, candidate)| {
            *elem == id
                && *xi == pos
                && matches!(candidate, CheckOutcome::Checked(result) if !result.ok())
        }) {
            report.member_checks.push((id, pos, outcome));
        }
    }
}

pub fn member_scope(outcome: &CheckOutcome) -> Option<&str> {
    let detail = match outcome {
        CheckOutcome::Checked(result) => &result.detail,
        CheckOutcome::Skipped { reason } => reason,
    };
    let first = detail.lines().next()?;
    (first.starts_with(SCOPE)
        || first == ORDINARY_NOTE
        || first == EXCLUDED
        || first.starts_with("S造ルート2 未算定"))
    .then_some(first)
}

pub fn overview_scope(outcome: &CheckOutcome) -> Option<&str> {
    member_scope(outcome).map(|scope| {
        if scope.starts_with(SCOPE) {
            SCOPE
        } else if scope.starts_with("S造ルート2 未算定") {
            "S造ルート2の未算定箇所は検定詳細を確認してください"
        } else {
            scope
        }
    })
}

fn label_scope(outcome: &mut CheckOutcome, label: &str) {
    match outcome {
        CheckOutcome::Checked(result) => {
            result.detail = format!("{label}\n{}", result.detail);
        }
        CheckOutcome::Skipped { reason } => {
            *reason = format!("{label}\n{reason}");
        }
    }
}
