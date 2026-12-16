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
