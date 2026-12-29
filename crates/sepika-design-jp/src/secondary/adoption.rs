//! 保有水平耐力と設計用 Ds の採用に必要な確認事項。

mod member_review;
pub use member_review::{MemberReview, ReviewKind};

use super::steel_ds::{reviewed, SteelDsChecks};
use crate::MemberKind;
use sepika_core::model::ElementKind;
use sepika_core::model::Model;
use sepika_core::structure_kind::{member_structure_kind, StructureKind};
use sepika_solver::nonlinear::pushover::{PushoverResult, PushoverSign};
use sepika_solver::statics::analysis::SeismicDir;

/// X・Y正負それぞれの設計採用判定が1件ずつ成立したときだけ全方向で採用できる。
pub fn all_directions_adopted(
    rows: impl Iterator<Item = (SeismicDir, PushoverSign, bool)>,
) -> bool {
    let mut passed = [[false; 2]; 2];
    for (dir, sign, adopted) in rows {
        let slot = &mut passed[usize::from(dir == SeismicDir::Y)]
            [usize::from(sign == PushoverSign::Negative)];
        if !adopted || *slot {
            return false;
        }
        *slot = true;
    }
    passed == [[true; 2]; 2]
}

/// 解析入力を照合した壁せん断破壊時の run と、初回崩壊時の Ds 採用状況に対応する保留理由。
pub fn adoption_reasons(
    model: &Model,
    expanded: &Model,
    direction: SeismicDir,
    wall_failure_run: Option<&PushoverResult>,
    first_collapse_ds: bool,
    steel_checks: Option<&SteelDsChecks>,
    noncollapsed: &[super::holding_ds::NoncollapsedStoryDs],
) -> Vec<String> {
    evaluated_reasons(
        model,
        expanded,
        direction,
        wall_failure_run,
        first_collapse_ds,
        steel_checks,
        noncollapsed,
        None,
    )
}

pub struct AdoptionStatus {
    automatic: bool,
    checked_capacity: bool,
    collapse_checked: bool,
}

impl AdoptionStatus {
    /// 同じ加力・符号の確認耐力と、別途確認した崩壊点に先行する終局履歴を照合する。
    pub fn evaluate(
        automatic: bool,
        review: Option<&super::holding_ds::CapacityReview>,
        run: &PushoverResult,
        other_collapse_step: Option<u32>,
    ) -> Self {
        let checked_capacity = review.is_some_and(|r| r.verdict() == Some(true));
        let collapse_checked = checked_capacity
            || other_collapse_step.is_some_and(|step| {
                !run.hinges.iter().any(|h| {
                    h.step < step
                        && h.level == sepika_solver::nonlinear::pushover::HingeLevel::Ultimate
                })
            });
        Self {
            automatic,
            checked_capacity,
            collapse_checked,
        }
    }
}

/// 最下層のS柱脚に基礎梁の剛性を含めていない箇所があれば、剛とみなす仮定を警告する。
pub fn foundation_assumption(model: &Model) -> Option<&'static str> {
    let layers = model.layers();
    let first = layers
        .iter()
        .find(|l| super::story_metrics::is_above_ground(l))?;
    let story = |id| model.node(id).and_then(|n| n.story);
    let adjacency = sepika_core::adjacency::NodeAdjacency::primary_frame(model);
    let missing = model.elements.iter().any(|column| {
        member_structure_kind(model, column).is_steel_like()
            && MemberKind::try_of_element(column, model) == Ok(MemberKind::Column)
            && column.nodes.iter().any(|&n| story(n) == Some(first.top))
            && column.nodes.iter().any(|&n| {
                story(n) == Some(first.bottom)
                    && !adjacency.elements_at(model, n).any(|e| {
                        e.nodes.iter().all(|&id| story(id) == Some(first.bottom))
                            && MemberKind::try_of_element(e, model) == Ok(MemberKind::Girder)
                    })
            })
    });
    missing.then_some("最下層のS柱に基礎梁がない箇所は基礎を剛と仮定します。基礎梁が塑性化すると変形・必要耐力を過小評価するため、この仮定は使えません。")
}

fn rotating_wall_base(model: &Model) -> bool {
    let mut ends = Vec::new();
    for wall in model
        .elements
        .iter()
        .filter(|e| e.kind == ElementKind::Wall)
    {
        let mut nodes = wall.nodes.clone();
        if nodes.len() != 4 || nodes.iter().any(|&id| model.node(id).is_none()) {
            return true;
        }
        nodes.sort_by(|&a, &b| {
            model.node(a).unwrap().coord[2].total_cmp(&model.node(b).unwrap().coord[2])
        });
        ends.push(([nodes[0], nodes[1]], [nodes[2], nodes[3]]));
    }
    let same = |a: &[_; 2], b: &[_; 2]| a.iter().all(|n| b.contains(n));
    ends.iter().any(|(base, top)| {
        ends.iter().any(|(above, _)| same(above, top))
            && !ends.iter().any(|(_, below)| same(below, base))
            && base.iter().any(|&n| {
                model
                    .node(n)
                    .is_none_or(|n| !n.restraint.is_fixed(sepika_core::dof::Dof::Uz))
            })
    })
}

#[allow(clippy::too_many_arguments)]
pub fn evaluated_reasons(
    model: &Model,
    expanded: &Model,
    direction: SeismicDir,
    wall_failure_run: Option<&PushoverResult>,
    first_collapse_ds: bool,
    steel_checks: Option<&SteelDsChecks>,
    noncollapsed: &[super::holding_ds::NoncollapsedStoryDs],
    status: Option<&AdoptionStatus>,
) -> Vec<String> {
    let wall_failure_run = wall_failure_run.filter(|run| run.rc_wall_shear_break().is_some());
    let mut reasons = Vec::new();
    let mut hold = |condition: &str, evidence: &str| {
        reasons.push(format!("{condition}は採用保留。{evidence}"))
    };
    if !status.is_some_and(|s| s.collapse_checked) {
        hold(
            "全体・部分・局部崩壊形",
            "評価点までの抵抗喪失の有無と崩壊範囲を確認してください",
        );
    }
    if !first_collapse_ds {
        hold(
                "非崩壊階の別途Ds応力",
                "非崩壊階の識別と別途評価応力の証拠がありません。目的ごとの単一run/stepでは階別の別途評価を保持できません",
            );
    }
    if wall_failure_run.is_none()
        && expanded
            .elements
            .iter()
            .any(|e| e.kind == ElementKind::Wall)
    {
        hold(
                "壁せん断破壊時のβu",
                "対象壁と破壊状態の対応が未確認です。確定点の負担力・βuやせん断降伏履歴だけでは、必要な壁破壊時の応力状態を証明できません",
            );
    }
    if !status.is_some_and(|s| s.checked_capacity)
        && (status.is_some() || !noncollapsed.is_empty() || !first_collapse_ds)
    {
        hold(
            "未崩壊の確認済耐力Qu",
            "全地上階のQu＞Qunと抵抗維持・付着の判定を確認してください",
        );
    }
    if rotating_wall_base(expanded) {
        hold("連層壁脚拘束のDs/Qu対応","最下部の鉛直拘束が不明です。回転系破壊のおそれと両評価点の浮上り・沈み込みの条件を確認してください");
    }
    if let Some(reason) = ds_conditions(
        model,
        expanded,
        direction,
        wall_failure_run,
        first_collapse_ds,
        steel_checks,
        noncollapsed,
        status.is_some_and(|s| s.automatic),
    ) {
        reasons.push(reason);
    }
    reasons
}

#[allow(clippy::too_many_arguments)]
fn ds_conditions(
    model: &Model,
    expanded: &Model,
    direction: SeismicDir,
    wall_failure_run: Option<&PushoverResult>,
    first_collapse_ds: bool,
    steel_checks: Option<&SteelDsChecks>,
    noncollapsed: &[super::holding_ds::NoncollapsedStoryDs],
    automatic: bool,
) -> Option<String> {
    let members: Vec<_> = model
        .elements
        .iter()
        .filter(|e| {
            matches!(e.kind, ElementKind::Beam)
                && e.nodes.len() == 2
                && !crate::secondary::holding_members::is_rc_wall_girder(expanded, e)
                && matches!(
                    MemberKind::try_of_element(e, model),
                    Ok(MemberKind::Column | MemberKind::Girder)
                )
        })
        .collect();
    let mut by_node = std::collections::BTreeMap::<_, Vec<_>>::new();
    for &member in &members {
        for &node in &member.nodes {
            by_node.entry(node).or_default().push(member);
        }
    }
    let mut reasons = Vec::new();
    let wall_failure = wall_failure_run.and_then(|run| run.rc_wall_shear_break());
    if !automatic {
        for wall in model
            .elements
            .iter()
            .filter(|e| e.kind == ElementKind::Wall)
        {
            if member_structure_kind(model, wall) == StructureKind::Rc
                && !wall_failure.is_some_and(|failure| failure.walls.contains(&wall.id))
            {
                reasons.push(format!(
                    "RC壁 ID {}: Ds算定階の崩壊時応力・破壊形式の確認情報がありません。",
                    wall.id.0
                ));
            }
        }
        for plate in model
            .wall_plates
            .iter()
            .filter(|p| model.wall_plate_becomes_element(p))
        {
            let failure_confirmed =
                wall_failure_run
                    .zip(wall_failure)
                    .is_some_and(|(run, failure)| {
                        run.wall_history.as_ref().is_some_and(|history| {
                            history.iter().any(|record| {
                                record.step == failure.step
                                    && record.plate == Some(plate.id)
                                    && failure.walls.contains(&record.elem)
                            })
                        })
                    });
            if model
                .wall_plate_material(plate)
                .is_some_and(|m| m.category == sepika_core::model::MaterialCategory::Concrete)
                && !failure_confirmed
            {
                reasons.push(format!(
                    "RC壁版 ID {}: Ds算定階の崩壊時応力・破壊形式の確認情報がありません。",
                    plate.id.0
                ));
            }
        }
    }
    let axis = match direction {
        SeismicDir::X => 0,
        SeismicDir::Y => 1,
    };
    let steel_columns: Vec<_> = members
        .iter()
        .filter(|e| {
            MemberKind::of_element(e, model) == MemberKind::Column
                && member_structure_kind(model, e) == StructureKind::S
        })
        .collect();
    let steel_reviewed = reviewed(model, steel_checks, noncollapsed);
    if !steel_reviewed && !steel_columns.is_empty() {
        reasons.push("S造の柱梁群は崩壊形・非ヒンジ柱・接合部・横補剛と根拠が未確認です。FD柱・梁がある場合は除去時の局部崩壊も確認してください。".into());
    }
    for member in &members {
        let structure = member_structure_kind(model, member);
        let concrete = structure == StructureKind::Rc;
        let steel = structure == StructureKind::S;
        if !concrete && !steel {
            continue;
        }
        let kind = MemberKind::of_element(member, model);
        if concrete && automatic {
            continue;
        }
        let column_checked_separately = kind == MemberKind::Column
            && model.element_section(member).is_some_and(|section| {
                matches!(
                    section.shape,
                    Some(
                        sepika_core::section_shape::SectionShape::RcColumnRect { .. }
                            | sepika_core::section_shape::SectionShape::RcColumnCircle { .. }
                    )
                )
            });
        if concrete && !column_checked_separately {
            reasons.push(format!("RC部材 ID {}: Ds算定階の崩壊時応力・破壊形式の確認情報がありません。選択step・解析ヒンジ履歴だけでは確定できません。", member.id.0));
        }
        if kind == MemberKind::Column && (concrete || !steel_reviewed) {
            let beams: std::collections::BTreeSet<_> = member
                .nodes
                .iter()
                .flat_map(|n| by_node.get(n).into_iter().flatten())
                .filter(|beam| {
                    MemberKind::of_element(beam, model) == MemberKind::Girder
                        && (steel
                            || model
                                .node(beam.nodes[0])
                                .zip(model.node(beam.nodes[1]))
                                .is_some_and(|(i, j)| j.coord[axis] != i.coord[axis]))
                })
                .map(|e| e.id.0.to_string())
                .collect();
            reasons.push(format!("{}非ヒンジ柱種別: 柱 ID {}、計算方向 {:?} の接続梁 ID [{}]（{}）。非ヒンジ柱に該当するか、該当時の接続梁・接合部材の採用種別が未確認です。", if concrete { "RC" } else { "S" }, member.id.0, direction, beams.into_iter().collect::<Vec<_>>().join("、"), if concrete {"直交梁を除く"} else {"直交梁を含む"}));
        }
        if concrete
            && kind == MemberKind::Girder
            && steel_columns
                .iter()
                .any(|column| super::holding_ds::foundation_beam(model, column, member))
        {
            reasons.push(format!("S柱を含む架構のRC基礎梁候補: RC梁 ID {}（層外を含む）。基礎梁用途・塑性ヒンジ・限定換算の適用条件・RCのFD回避が未確認です。地域限定のRC→S種別換算を一般適用しません。", member.id.0));
        }
    }
    for column in steel_columns {
        if let Some(base) = model.column_base(column) {
            reasons.push(format!("S柱 ID {}: 柱脚 {} は入力済みですが、耐力・接合部の性能・認定条件等は未確認です。柱脚条件によるDsの採否は別途確認してください。", column.id.0, base.mark));
        }
    }
    for (node, connected_members) in by_node {
        if connected_members
            .iter()
            .all(|e| member_structure_kind(model, e).is_steel_like())
        {
            if !steel_reviewed && connected_members.len() >= 2 {
                reasons.push(format!(
                    "S接合部 節点 ID {} の異種別判定の対象が未確認です。",
                    node.0
                ));
            }
            continue;
        }
        if automatic {
            continue;
        }
        let connected: Vec<_> = connected_members
            .iter()
            .filter(|e| {
                matches!(
                    member_structure_kind(model, e),
                    StructureKind::Rc | StructureKind::S
                )
            })
            .map(|e| e.id.0.to_string())
            .collect();
        if connected.len() >= 2 {
            reasons.push(format!("接合部 節点 ID {}・部材 ID [{}]: 崩壊時に塑性ヒンジ又は脆性破壊を生じる対象部材の識別と、その対象だけの最低種別が未確認です。", node.0, connected.join("、")));
        }
    }
    (!reasons.is_empty()).then(|| {
        let status = if first_collapse_ds {
            "建物全体の合否は判定保留"
        } else {
            "Ds判定保留（必要保有水平耐力・合否は算定不能）"
        };
        format!(
            "{status}: 自動・手動ランクのいずれも次の確認不足を補えません。\n{}",
            reasons.join("\n")
        )
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn 同一方向の重複と一方向の保留は採用不可() {
        use PushoverSign::{Negative, Positive};
        use SeismicDir::{X, Y};
        let mut rows = [
            (X, Positive, true),
            (X, Negative, true),
            (Y, Positive, true),
            (Y, Negative, true),
        ];
        assert!(all_directions_adopted(rows.into_iter()));
        assert!(!all_directions_adopted(rows.into_iter().take(3)));
        rows[3].2 = false;
        assert!(!all_directions_adopted(rows.into_iter()));
        rows[3] = rows[0];
        assert!(!all_directions_adopted(rows.into_iter()));
    }
}
