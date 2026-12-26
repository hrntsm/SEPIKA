//! 検定成分の有効性と検定比による判定。
use super::{CheckComponent, CheckKind, CheckOutcome, CheckResult};

/// 有限かつ非負の検定比を 1 以下で適合とする。不正な値は未評価。
pub fn ratio_verdict(ratio: f64) -> Option<bool> {
    (ratio.is_finite() && ratio >= 0.0).then_some(ratio <= 1.0)
}

#[derive(Clone, Copy, Debug)]
pub struct CheckEvaluation {
    pub complete: bool,
    pub valid_max: Option<f64>,
    pub known_ng: Option<f64>,
}

impl CheckEvaluation {
    fn ratio(self) -> Option<f64> {
        if self.complete {
            self.valid_max
        } else {
            self.known_ng
        }
    }
}

/// 1 位置または接合部 1 項目の判定。未評価が残る場合でも確認できた超過を区別する。
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum CheckAssessment {
    Checked(f64),
    KnownNg(f64),
    Unchecked,
    Reference(f64),
    Recommendation,
}

impl CheckAssessment {
    /// 別途照査が必要なら、確認できた超過を残して未検定とする。
    pub(crate) fn from_outcome(outcome: &CheckOutcome, separate_review: bool) -> Self {
        let CheckOutcome::Checked(check) = outcome else {
            return Self::Unchecked;
        };
        let evaluation = evaluate_check(check);
        if evaluation.complete && !separate_review {
            if let Some(ratio) = evaluation.valid_max {
                return Self::Checked(ratio);
            }
        }
        evaluation.known_ng.map_or(Self::Unchecked, Self::KnownNg)
    }

    pub fn ratio(self) -> Option<f64> {
        match self {
            Self::Checked(ratio) | Self::KnownNg(ratio) | Self::Reference(ratio) => Some(ratio),
            Self::Unchecked | Self::Recommendation => None,
        }
    }

    pub fn verdict(self) -> Option<bool> {
        match self {
            Self::Checked(ratio) => ratio_verdict(ratio),
            Self::KnownNg(_) => Some(false),
            _ => None,
        }
    }
}

impl crate::joint_wiring::JointCheck {
    /// 参考値は全成分を評価できた場合に限り、合否の判定から除く。
    pub fn assessment(&self) -> CheckAssessment {
        match CheckAssessment::from_outcome(&self.outcome, false) {
            CheckAssessment::Checked(r) if self.is_reference() => CheckAssessment::Reference(r),
            CheckAssessment::Unchecked if self.is_hoop_recommendation() => {
                CheckAssessment::Recommendation
            }
            status => status,
        }
    }
}

use crate::steel_route_two::PositionCheck;

impl PositionCheck {
    pub fn member_review_reason(positions: &[Self]) -> Option<&str> {
        positions
            .iter()
            .find_map(|p| p.outcome.rc_column_slenderness_reason())
    }
}

/// 1 部材の検定位置ごとの判定と、全位置に適用する細長さの別途照査理由。
pub fn assess_positions(
    positions: &[PositionCheck],
) -> impl Iterator<Item = (&PositionCheck, CheckAssessment, Option<&str>)> {
    let reason = PositionCheck::member_review_reason(positions);
    positions.iter().map(move |p| {
        (
            p,
            CheckAssessment::from_outcome(&p.outcome, reason.is_some()),
            reason,
        )
    })
}

/// 未評価を残して超過が判明した場合は未検定と NG の両方に数える。
#[derive(Default, Debug, PartialEq, Eq)]
pub struct CheckCounts {
    pub checked: usize,
    pub unchecked: usize,
    pub ng: usize,
    pub references: usize,
    pub recommendations: usize,
}

impl FromIterator<CheckAssessment> for CheckCounts {
    fn from_iter<T: IntoIterator<Item = CheckAssessment>>(rows: T) -> Self {
        let mut counts = Self::default();
        for row in rows {
            match row {
                CheckAssessment::Checked(_) => counts.checked += 1,
                CheckAssessment::KnownNg(_) | CheckAssessment::Unchecked => counts.unchecked += 1,
                CheckAssessment::Reference(_) => counts.references += 1,
                CheckAssessment::Recommendation => counts.recommendations += 1,
            }
            if row.verdict() == Some(false) {
                counts.ng += 1;
            }
        }
        counts
    }
}

impl CheckRatioFilter {
    pub fn includes(self, component: &CheckComponent) -> bool {
        ratio_verdict(component.ratio).is_some_and(|ok| match self {
            Self::Max => true,
            Self::Kind(kind) => {
                component.kind == kind || (component.kind == CheckKind::Provision && !ok)
            }
        })
    }
}

pub(crate) fn governing_component(
    check: &CheckResult,
    filter: CheckRatioFilter,
) -> (Option<&CheckComponent>, bool) {
    let mut complete = !check.components.is_empty();
    let mut best: Option<&CheckComponent> = None;
    for component in &check.components {
        let Some(_) = ratio_verdict(component.ratio) else {
            complete = false;
            continue;
        };
        if !filter.includes(component) {
            continue;
        }
        if best.is_none_or(|prev| component.ratio > prev.ratio) {
            best = Some(component);
        }
    }
    (best, complete)
}

fn evaluate(check: &CheckResult, filter: CheckRatioFilter) -> CheckEvaluation {
    let (best, complete) = governing_component(check, filter);
    let valid_max = best.map(|component| component.ratio);
    CheckEvaluation {
        complete,
        valid_max,
        known_ng: valid_max.filter(|r| ratio_verdict(*r) == Some(false)),
    }
}

/// 一部の成分が未評価でも、有効な成分の最大値と確認できた超過を返す。
pub fn evaluate_check(check: &CheckResult) -> CheckEvaluation {
    evaluate(check, CheckRatioFilter::Max)
}

/// 未評価の成分を含む場合は、確認できた超過だけを返す。
pub fn checked_ratio(check: &CheckResult) -> Option<f64> {
    evaluate_check(check).ratio()
}

pub fn check_is_unrated(outcome: &CheckOutcome) -> bool {
    match outcome {
        CheckOutcome::Checked(check) => !evaluate_check(check).complete,
        CheckOutcome::Skipped { .. } => true,
    }
}

/// 検定比の集計範囲。
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub enum CheckRatioFilter {
    /// 全検定式中の最大検定比（既定）
    #[default]
    Max,
    /// 特定の検定式のみ
    Kind(CheckKind),
}

/// 有効な検定比の最大と合否。未評価を含むときは判明した不適合だけを返す。
/// 構造規定の不適合は選択した式にかかわらず集計する。
pub fn ratio_for_filter(outcome: &CheckOutcome, filter: CheckRatioFilter) -> Option<(f64, bool)> {
    let CheckOutcome::Checked(cr) = outcome else {
        return None;
    };
    let evaluation = evaluate(cr, filter);
    Some((evaluation.ratio()?, evaluation.known_ng.is_none()))
}

impl CheckResult {
    /// 有限かつ非負の検定比を持つ成分を元の順で返す。
    pub fn valid_components(&self) -> impl Iterator<Item = &CheckComponent> {
        self.components
            .iter()
            .filter(|c| ratio_verdict(c.ratio).is_some())
    }

    /// 指定した式だけの内訳。別の式の不適合は含めない。
    pub fn max_ratio_for_kind(&self, kind: CheckKind) -> Option<f64> {
        self.valid_components()
            .filter(|c| c.kind == kind)
            .map(|c| c.ratio)
            .reduce(f64::max)
    }
}

/// 有効な検定比の最大値に対応する検定式を返す。
pub fn dominant_kind(cr: &CheckResult) -> Option<CheckKind> {
    cr.valid_components()
        .max_by(|a, b| {
            a.ratio
                .partial_cmp(&b.ratio)
                .unwrap_or(std::cmp::Ordering::Equal)
        })
        .map(|c| c.kind)
}

#[cfg(test)]
mod tests {
    use super::*;

    use CheckKind::{Axial, Bending, Provision, Shear};
    use CheckRatioFilter::{Kind, Max};

    fn check(ratios: &[(CheckKind, f64)]) -> CheckResult {
        CheckResult {
            basis: String::new(),
            detail: String::new(),
            components: ratios
                .iter()
                .map(|&(kind, ratio)| CheckComponent {
                    section: None,
                    kind,
                    ratio,
                    detail: String::new(),
                })
                .collect(),
        }
    }

    #[test]
    fn slenderness_review_withholds_passes_and_keeps_exceedances() {
        use CheckAssessment::*;
        let positions = [
            CheckOutcome::Checked(check(&[(Bending, 1.0)])),
            CheckOutcome::Checked(check(&[(Shear, 1.01)])),
            CheckOutcome::Skipped {
                reason: "細長さは別途照査".into(),
            },
        ]
        .map(|outcome| PositionCheck {
            xi: 0.5,
            outcome,
            seismic_scope: None,
        });
        let assessments = |positions: &[PositionCheck]| {
            assess_positions(positions)
                .map(|(_, status, _)| status)
                .collect::<Vec<_>>()
        };
        assert_eq!(assessments(&positions[..2]), [Checked(1.0), Checked(1.01)]);
        let rows = assessments(&positions);
        assert_eq!(rows, [Unchecked, KnownNg(1.01), Unchecked]);
        assert_eq!(
            rows.into_iter().collect::<CheckCounts>(),
            CheckCounts {
                unchecked: 3,
                ng: 1,
                ..Default::default()
            }
        );
    }

    #[test]
    fn 断面検定の診断は参考と対象外を除き未検定と判明した超過を区別する() {
        use crate::design_batch::FrameChecks;
        use crate::joint_wiring::{JointCheck, JointKind, RcJointRole};
        use crate::wall_check::{WallCheck, WallCheckKind, WallSkipKind};
        use sepika_core::ids::NodeId;
        let joint = |role| {
            JointCheck::new(
                NodeId(12),
                JointKind::RcShear {
                    axis: 0,
                    positive_side: None,
                    role,
                },
                "接合部",
                CheckOutcome::Checked(check(&[(Shear, 1.1)])),
            )
        };
        let wall = |kind, outcome| WallCheck {
            plate: None,
            elem: None,
            node: None,
            case: "EX".into(),
            kind: WallCheckKind::AllowableShear,
            shear_method: None,
            seismic_target: true,
            seismic_scope: None,
            skip_kind: kind,
            outcome,
            reference_skeleton: None,
        };
        let missing = CheckOutcome::Skipped {
            reason: "未入力".into(),
        };
        let frame = FrameChecks {
            joint_checks: vec![
                joint(RcJointRole::Reference),
                joint(RcJointRole::Assessment),
            ],
            wall_checks: vec![
                wall(Some(WallSkipKind::NotApplicable), missing.clone()),
                wall(None, CheckOutcome::Checked(check(&[(Shear, 1.0)]))),
                wall(Some(WallSkipKind::MissingInput), missing),
                wall(
                    None,
                    CheckOutcome::Checked(check(&[(Shear, 1.1), (Bending, f64::NAN)])),
                ),
            ],
            ..Default::default()
        };
        let rows = frame.calculation_diagnostics();
        assert_eq!(
            rows.iter().map(|d| d.code.as_str()).collect::<Vec<_>>(),
            ["D07028", "D07029", "D07029", "D07030"]
        );
        assert_eq!(
            rows[0].target,
            Some(sepika_core::diagnostic::DiagTarget::Node(NodeId(12)))
        );
    }

    #[test]
    fn joint_references_require_all_components_and_do_not_count_as_assessments() {
        use crate::joint_wiring::{JointCheck, JointKind, RcJointRole};
        use sepika_core::ids::NodeId;
        let reference = |outcome| {
            JointCheck::new(
                NodeId(0),
                JointKind::RcShear {
                    axis: 0,
                    positive_side: None,
                    role: RcJointRole::Reference,
                },
                "",
                outcome,
            )
        };
        let complete = reference(CheckOutcome::Checked(check(&[(Shear, 1.2)])));
        let partial = reference(CheckOutcome::Checked(check(&[
            (Shear, 1.2),
            (Bending, f64::NAN),
        ])));
        let recommendation = JointCheck::new(
            NodeId(0),
            JointKind::RcHoopRecommendation,
            "",
            CheckOutcome::Skipped {
                reason: String::new(),
            },
        );
        assert_eq!(complete.assessment().verdict(), None);
        assert_eq!(partial.assessment().verdict(), Some(false));
        let rows = [complete, partial, recommendation];
        assert_eq!(
            rows.iter()
                .map(JointCheck::assessment)
                .collect::<CheckCounts>(),
            CheckCounts {
                checked: 0,
                unchecked: 1,
                references: 1,
                recommendations: 1,
                ng: 1
            }
        );
    }

    #[test]
    fn maximum_and_selected_kind_use_their_own_governing_component() {
        let result = check(&[(Bending, 0.82), (Shear, 1.13), (Bending, 1.0)]);
        assert_eq!(dominant_kind(&result), Some(Shear));
        assert_eq!(result.max_ratio_for_kind(Bending), Some(1.0));
        let outcome = CheckOutcome::Checked(result);
        assert_eq!(ratio_for_filter(&outcome, Max), Some((1.13, false)));
        assert_eq!(ratio_for_filter(&outcome, Kind(Bending)), Some((1.0, true)));
        assert_eq!(ratio_for_filter(&outcome, Kind(Shear)), Some((1.13, false)));
        assert_eq!(ratio_for_filter(&outcome, Kind(Axial)), None);
    }

    #[test]
    fn incomplete_checks_only_report_known_failures_including_provisions() {
        for invalid in [f64::NAN, f64::INFINITY, -0.1] {
            let result = check(&[(Shear, invalid), (Bending, 0.82)]);
            assert_eq!(dominant_kind(&result), Some(Bending));
            let outcome = CheckOutcome::Checked(result);
            assert_eq!(ratio_for_filter(&outcome, Kind(Bending)), None);
            let result = check(&[(Shear, invalid), (Provision, 1.2)]);
            assert_eq!(result.max_ratio_for_kind(Shear), None);
            assert_eq!(result.max_ratio_for_kind(Bending), None);
            let failed = CheckOutcome::Checked(result);
            assert_eq!(ratio_for_filter(&failed, Kind(Bending)), Some((1.2, false)));
        }
    }

    #[test]
    fn skipped_and_empty_checks_have_no_ratio() {
        for outcome in [
            CheckOutcome::Skipped {
                reason: "Fc 未設定".into(),
            },
            CheckOutcome::Checked(check(&[])),
        ] {
            assert_eq!(ratio_for_filter(&outcome, Max), None);
            assert_eq!(ratio_for_filter(&outcome, Kind(Bending)), None);
        }
    }
}
