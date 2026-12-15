//! 検定比と未評価範囲の集計。
use super::{MemberChecks, PositionCheck};
use sepika_core::ids::{ElemId, NodeId};
use sepika_design_jp::{CheckComponent, CheckKind, CheckOutcome, CheckResult};
use std::collections::{BTreeMap, HashMap};

/// 検定比の集計範囲。
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub enum CheckRatioFilter {
    /// 全検定式中の最大検定比（既定）
    #[default]
    Max,
    /// 特定の検定式のみ
    Kind(sepika_design_jp::CheckKind),
}

/// 有効な検定比の最大と合否。未評価を含むときは判明した不適合だけを返す。
/// 構造規定の不適合は選択した式にかかわらず集計する。
pub fn ratio_for_filter(outcome: &CheckOutcome, filter: CheckRatioFilter) -> Option<(f64, bool)> {
    let CheckOutcome::Checked(cr) = outcome else {
        return None;
    };
    match filter {
        CheckRatioFilter::Max => crate::app::checked_ratio(cr).map(|r| (r, r <= 1.0)),
        CheckRatioFilter::Kind(k) => {
            let max_ratio = cr
                .components
                .iter()
                .filter(|c| c.ratio.is_finite() && c.ratio >= 0.0)
                .filter(|c| c.kind == k || c.kind == CheckKind::Provision && c.ratio > 1.0)
                .map(|c| c.ratio)
                .reduce(f64::max);
            max_ratio
                .filter(|r| crate::app::evaluate_check(cr).complete || *r > 1.0)
                .map(|r| (r, r <= 1.0))
        }
    }
}

/// `components` 中の最大検定比を与える `kind`（空なら `None`）。
fn dominant_kind_of(components: &[CheckComponent]) -> Option<CheckKind> {
    components
        .iter()
        .filter(|c| c.ratio.is_finite() && c.ratio >= 0.0)
        .max_by(|a, b| {
            a.ratio
                .partial_cmp(&b.ratio)
                .unwrap_or(std::cmp::Ordering::Equal)
        })
        .map(|c| c.kind)
}

/// `cr.components` 中の最大検定比を与える支配式（空なら `None`）。
pub fn dominant_kind(cr: &CheckResult) -> Option<CheckKind> {
    dominant_kind_of(&cr.components)
}

/// 部材（または節点）ごとに、フィルタ適用後の検定比・OK フラグを集計する
/// （純粋関数）。`items` は `(キー, フィルタ適用後の (検定比, OK) または None)`。
/// `None`（フィルタ対象外の位置。検定不能を含む）は無視され、対象位置が一つも
/// ない部材・節点は集計結果に含まれない（＝未検定として扱われ、着色されない）。
fn max_ratio_by_key<K, I>(items: I) -> HashMap<K, (f64, bool)>
where
    K: Eq + std::hash::Hash,
    I: IntoIterator<Item = (K, Option<(f64, bool)>)>,
{
    let mut map: HashMap<K, (f64, bool)> = HashMap::new();
    for (key, val) in items {
        let Some((ratio, ok)) = val else {
            continue;
        };
        let entry = map.entry(key).or_insert((0.0_f64, true));
        if ratio > entry.0 {
            entry.0 = ratio;
        }
        entry.1 &= ok;
    }
    map
}

/// 部材ごとの（フィルタ適用後の）最大検定比・OK フラグを集計する。
pub(crate) fn max_ratio_by_elem<I: IntoIterator<Item = (ElemId, Option<(f64, bool)>)>>(
    items: I,
) -> HashMap<ElemId, (f64, bool)> {
    max_ratio_by_key(items)
}

pub fn position_marker_ratios(
    positions: &[PositionCheck],
    filter: CheckRatioFilter,
) -> impl Iterator<Item = (f64, f64)> {
    let slenderness_unchecked = positions
        .iter()
        .any(|p| p.outcome.rc_column_slenderness_reason().is_some());
    let mut by_position = BTreeMap::<u64, f64>::new();
    for p in positions {
        if !(0.0..=1.0).contains(&p.xi) {
            continue;
        }
        let Some((ratio, _)) = ratio_for_filter(&p.outcome, filter) else {
            continue;
        };
        if slenderness_unchecked && ratio <= 1.0 {
            continue;
        }
        let key = if p.xi == 0.0 { 0 } else { p.xi.to_bits() };
        by_position
            .entry(key)
            .and_modify(|max| *max = f64::max(*max, ratio))
            .or_insert(ratio);
    }
    by_position
        .into_iter()
        .map(|(xi, ratio)| (f64::from_bits(xi), ratio))
}

pub fn has_unrated_positions(positions: &[PositionCheck]) -> bool {
    positions
        .iter()
        .any(|p| crate::app::check_is_unrated(&p.outcome))
}

pub fn governing_column_assumption(positions: &[PositionCheck]) -> Option<&'static str> {
    let ratio = positions
        .iter()
        .filter_map(|position| ratio_for_filter(&position.outcome, CheckRatioFilter::Max))
        .map(|(ratio, _)| ratio)
        .reduce(f64::max)?;
    if ratio <= 1.0 && has_unrated_positions(positions) {
        return None;
    }
    positions
        .iter()
        .find_map(|position| match &position.outcome {
            CheckOutcome::Checked(result) => result
                .components
                .iter()
                .filter(|component| component.ratio == ratio)
                .find_map(CheckComponent::steel_column_assumed_c),
            CheckOutcome::Skipped { .. } => None,
        })
}

/// 未検定位置を含む部材は適合値へ集約せず、確認済みのNGだけを残す。
pub fn member_ratios_for_filter(
    checks: &[MemberChecks],
    filter: CheckRatioFilter,
) -> HashMap<ElemId, (f64, bool)> {
    let mut ratios = max_ratio_by_elem(checks.iter().flat_map(|m| {
        m.positions
            .iter()
            .map(|p| (m.elem, ratio_for_filter(&p.outcome, filter)))
    }));
    for member in checks {
        if has_unrated_positions(&member.positions)
            && ratios.get(&member.elem).is_some_and(|(_, ok)| *ok)
        {
            ratios.remove(&member.elem);
        }
    }
    ratios
}

/// 節点ごとの（フィルタ適用後の）最大検定比・OK フラグを集計する。
pub(crate) fn max_ratio_by_node<I: IntoIterator<Item = (NodeId, Option<(f64, bool)>)>>(
    items: I,
) -> HashMap<NodeId, (f64, bool)> {
    max_ratio_by_key(items)
}

/// 面別に検定不能を含む節点。適合色の最大値へ集約しない。
pub(crate) fn incomplete_joint_nodes<'a>(
    items: impl IntoIterator<Item = (NodeId, &'a CheckOutcome)>,
) -> std::collections::HashSet<NodeId> {
    items
        .into_iter()
        .filter_map(|(node, outcome)| crate::app::check_is_unrated(outcome).then_some(node))
        .collect()
}

pub fn joint_ratios_for_filter(
    checks: &[crate::app::JointCheck],
    filter: CheckRatioFilter,
) -> (
    HashMap<NodeId, (f64, bool)>,
    std::collections::HashSet<NodeId>,
) {
    let assessments = || checks.iter().filter(|check| check.is_assessment());
    let mut incomplete = incomplete_joint_nodes(assessments().map(|c| (c.node, &c.outcome)));
    incomplete.extend(checks.iter().filter(|c| c.is_reference()).map(|c| c.node));
    let mut ratios =
        max_ratio_by_node(assessments().map(|c| (c.node, ratio_for_filter(&c.outcome, filter))));
    ratios.retain(|node, (_, ok)| !*ok || !incomplete.contains(node));
    (ratios, incomplete)
}
