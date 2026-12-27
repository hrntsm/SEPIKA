use std::collections::HashMap;

use super::{ElemId, MemberForces, SteelRouteTwoDemand};
use crate::{CheckOutcome, MemberDesignCheckOptions, MemberDesignCheckReport};
use sepika_core::model::{ElementKind, Model};

pub const SCOPE: &str =
    "S造ルート2の応力割増し。部材の許容応力度を照査。計算ルートの適用資格と接合部等は別途照査";
pub const ORDINARY_NOTE: &str =
    "通常の地震時応力による検定。S造ルート2の応力割増しと周辺部材・下階への伝達は未確認";
const EXCLUDED: &str =
    "未割増しの地震時応力による検定。S造ルート2の割増し応力による接合部・柱脚と壁は別途照査";

/// 地震時の照査範囲。説明文を変えても通常検定・割増し・未算定・対象外を区別する。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum SeismicScope {
    Ordinary,
    Amplified(String),
    Unavailable,
    Excluded,
}

impl SeismicScope {
    pub fn description(&self) -> &str {
        match self {
            Self::Ordinary => ORDINARY_NOTE,
            Self::Amplified(detail) => detail,
            Self::Unavailable => "S造ルート2 未算定",
            Self::Excluded => EXCLUDED,
        }
    }

    pub fn overview(&self) -> &'static str {
        match self {
            Self::Ordinary => ORDINARY_NOTE,
            Self::Amplified(_) => SCOPE,
            Self::Unavailable => "S造ルート2の未算定箇所は検定詳細を確認してください",
            Self::Excluded => EXCLUDED,
        }
    }
}

/// 1 検定位置の結果と、地震組合せに該当する場合の照査範囲。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize, PartialEq)]
pub struct PositionCheck {
    /// 部材軸方向の無次元位置 (0.0=始端, 1.0=終端)。
    pub xi: f64,
    pub outcome: CheckOutcome,
    pub seismic_scope: Option<SeismicScope>,
}

impl PositionCheck {
    /// 未算定の場合は不足理由を含む照査範囲を返す。
    pub fn scope_description(&self) -> Option<&str> {
        match (self.seismic_scope.as_ref()?, &self.outcome) {
            (SeismicScope::Unavailable, CheckOutcome::Skipped { reason }) => Some(reason),
            (scope, _) => Some(scope.description()),
        }
    }

    fn unavailable(xi: f64, reason: &str) -> Self {
        let reason = format!("S造ルート2 未算定（{reason}）");
        Self {
            xi,
            outcome: CheckOutcome::Skipped { reason },
            seismic_scope: Some(SeismicScope::Unavailable),
        }
    }
}

pub type ScopedReport = MemberDesignCheckReport<Vec<(ElemId, PositionCheck)>>;

impl From<MemberDesignCheckReport> for ScopedReport {
    fn from(report: MemberDesignCheckReport) -> Self {
        Self {
            member_checks: report
                .member_checks
                .into_iter()
                .map(|(id, xi, outcome)| {
                    (
                        id,
                        PositionCheck {
                            xi,
                            outcome,
                            seismic_scope: None,
                        },
                    )
                })
                .collect(),
            route_two_stories: report.route_two_stories,
            column_beam_ratios: report.column_beam_ratios,
            joint_checks: report.joint_checks,
            wall_checks: report.wall_checks,
            diagnostics: report.diagnostics,
            rc_column_ductility_advisories: report.rc_column_ductility_advisories,
            rc_section_references: report.rc_section_references,
            lateral_bracing_references: report.lateral_bracing_references,
            steel_deflection_references: report.steel_deflection_references,
        }
    }
}

fn label_joints_and_walls(report: &mut ScopedReport, scope: SeismicScope) {
    for joint in &mut report.joint_checks {
        joint.seismic_scope = Some(scope.clone());
    }
    for wall in &mut report.wall_checks {
        wall.seismic_scope = Some(scope.clone());
    }
}

pub fn document_ordinary_seismic_scope(report: &mut ScopedReport, model: &Model) {
    if !model.elements.iter().any(|elem| {
        matches!(elem.kind, ElementKind::Brace)
            && model.element_material(elem).is_some_and(|material| {
                material.category == sepika_core::model::MaterialCategory::Steel
            })
    }) {
        return;
    }
    for (_, position) in &mut report.member_checks {
        position.seismic_scope = Some(SeismicScope::Ordinary);
    }
    label_joints_and_walls(report, SeismicScope::Ordinary);
}

/// 層別割増しと軸力伝達を部材検定へ反映する。算定不能時も独立に確定した不適合を残す。
pub fn apply_steel_route_two(
    mut report: MemberDesignCheckReport,
    prepared: &crate::member_design_check::PreparedMemberDesign<'_>,
    options: &MemberDesignCheckOptions<'_>,
    unamplified: &[(ElemId, MemberForces)],
    response: Result<SteelRouteTwoDemand, String>,
) -> ScopedReport {
    let model = prepared.model;
    let checks = std::mem::take(&mut report.member_checks);
    let ordinary: Vec<_> = checks.iter().map(|(id, xi, _)| (*id, *xi)).collect();
    let mut report = ScopedReport::from(report);
    label_joints_and_walls(&mut report, SeismicScope::Excluded);
    let mut independent = MemberDesignCheckReport {
        member_checks: checks,
        ..Default::default()
    };
    independent.skip_for_load_state("S造ルート2の応力未算定");
    independent
        .member_checks
        .retain(|(_, _, outcome)| matches!(outcome, CheckOutcome::Checked(_)));
    let independent = ScopedReport::from(independent).member_checks;
    let demand = match response {
        Ok(response) => response,
        Err(reason) => {
            report.member_checks = ordinary
                .into_iter()
                .map(|(id, xi)| (id, PositionCheck::unavailable(xi, &reason)))
                .chain(independent)
                .collect();
            return report;
        }
    };
    report.route_two_stories.clone_from(&demand.stories);
    if let Some(direction_issue) = &demand.direction_issue {
        report.member_checks = ordinary
            .into_iter()
            .map(|(id, xi)| {
                let reason = demand.unconfirmed.get(&id).unwrap_or(direction_issue);
                (id, PositionCheck::unavailable(xi, reason))
            })
            .chain(independent)
            .collect();
        return report;
    }

    let checked = (|| {
        let beam_errors = HashMap::new();
        let route_options = MemberDesignCheckOptions {
            steel_beam_span_source_error: Some(Ok(&beam_errors)),
            steel_panel_column_face_forces: &[],
            steel_panel_girder_face_forces: &[],
            rc_column_face_forces: &[],
            rc_beam_qd1_face_forces: &[],
            ..options.clone()
        };
        let evaluate = |forces: &[(ElemId, MemberForces)], targets| {
            crate::member_design_check::check_route_two_members(
                prepared,
                forces,
                &route_options,
                targets,
            )
            .map(|report| report.member_checks)
        };
        let members = demand.factor_by_member.keys().copied().collect();
        let base = evaluate(&demand.member_forces, &members)?;
        let transferred = if demand.column_transfer.is_empty() {
            Vec::new()
        } else {
            let columns = demand.column_transfer.iter().map(|(id, _)| *id).collect();
            evaluate(&demand.column_transfer, &columns)?
        };
        let loads = sepika_solver::common::member_response::StaticMemberLoads::from_terms(
            model,
            options.load.response_terms(),
        );
        let original: HashMap<_, _> = unamplified.iter().map(|(id, row)| (*id, row)).collect();
        let before_amplification = |id, pos, side| {
            let loads = loads.as_ref().ok()?;
            let elem = model.element(id)?;
            let left = loads
                .recorded_section_components(elem, original.get(&id)?, pos)
                .ok()?;
            if side == crate::CutSide::J {
                return Some(
                    loads
                        .point_load_right_forces(elem, pos, left)
                        .ok()?
                        .unwrap_or(left),
                );
            }
            Some(left)
        };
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
                let scope = SeismicScope::Amplified(format!(
                    "{SCOPE}。{branch}、地震成分の倍率 {factor:.4}"
                ));

                if let CheckOutcome::Checked(result) = &mut outcome {
                    for section in result
                        .components
                        .iter_mut()
                        .filter_map(|part| part.section.as_mut())
                    {
                        section.amplified_forces = Some(section.forces);
                        section.forces =
                            before_amplification(id, pos, section.side).unwrap_or([None; 6]);
                    }
                }
                accepted.push((
                    id,
                    PositionCheck {
                        xi: pos,
                        outcome,
                        seismic_scope: Some(scope),
                    },
                ));
            }
        }
        Ok::<_, String>(accepted)
    })();
    report.member_checks = match checked {
        Ok(mut accepted) => {
            for (id, pos) in ordinary {
                let reason = demand.unconfirmed.get(&id).map(String::as_str).or_else(|| {
                    (!accepted
                        .iter()
                        .any(|(elem, row)| *elem == id && row.xi == pos))
                    .then_some("適用範囲内の部材と断面力を確認できません")
                });
                if let Some(reason) = reason {
                    accepted.push((id, PositionCheck::unavailable(pos, reason)));
                }
            }
            accepted
        }
        Err(reason) => ordinary
            .into_iter()
            .map(|(id, xi)| (id, PositionCheck::unavailable(xi, &reason)))
            .collect(),
    };
    for (id, row) in independent {
        if !report.member_checks.iter().any(|(elem, candidate)| {
            *elem == id
                && candidate.xi == row.xi
                && matches!(&candidate.outcome, CheckOutcome::Checked(result) if !result.ok())
        }) {
            report.member_checks.push((id, row));
        }
    }
    report
}
