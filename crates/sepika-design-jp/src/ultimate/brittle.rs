//! 解析で指定したRC梁・柱のせん断耐力比。
use super::{collect_rc_ultimate_checks, member_demand_from_pushover, UltimateShearOptions};
use crate::MemberKind;
use sepika_core::model::{Model, RcBrittleSelection, StoryLevelKind};
use sepika_solver::nonlinear::pushover::PushoverMemberResponse;

/// 同じ確定ステップの部材応答から、指定順にせん断耐力比を返す。
/// 対象外の部材や必要な検定値の欠落があれば全体をエラーとする。
pub fn brittle_shear_ratios(
    model: &Model,
    members: &[PushoverMemberResponse],
    selection: &RcBrittleSelection,
) -> Result<Vec<f64>, String> {
    let demands =
        member_demand_from_pushover(members, None).ok_or("指定部材の確定総応答が不正です")?;
    let checks = collect_rc_ultimate_checks(
        model,
        &demands,
        &UltimateShearOptions {
            biaxial_shear: true,
            include_bond: false,
            ..Default::default()
        },
    )?;
    let layers = model.layers();
    let mut seen = std::collections::HashSet::new();
    selection
        .members
        .iter()
        .map(|item| {
            let id = item.elem;
            let fail = |why: &str| format!("脆性部材 ID {}: {why}", id.0);
            if item.basis.trim().is_empty() || !seen.insert(id) {
                return Err(fail("指定根拠が空欄または部材が重複しています"));
            }
            let elem = model
                .element(id)
                .ok_or_else(|| fail("指定部材がありません"))?;
            let layer = layers
                .get(item.layer)
                .ok_or_else(|| fail("指定層がありません"))?;
            if matches!(layer.level_kind, StoryLevelKind::Basement { .. })
                || elem.nodes.len() != 2
                || !elem.nodes.iter().all(|n| {
                    model.nodes.get(n.index()).is_some_and(|n| {
                        (layer.bottom_elevation..=layer.top_elevation).contains(&n.coord[2])
                    })
                })
                || sepika_element::frame::beam::is_elastic_wall_girder(model, elem)
            {
                return Err(fail("指定した地上層の独立した梁・柱と対応しません"));
            }
            let m = members
                .iter()
                .find(|m| m.elem == id)
                .ok_or_else(|| fail("確定応答がありません"))?;
            let check = checks
                .iter()
                .find(|c| c.elem == id)
                .ok_or_else(|| fail("RC部材の終局検定がありません"))?;
            let actions = match check.kind {
                MemberKind::Girder => {
                    let actions = m
                        .rc_beam_ultimate_shear
                        .ok_or_else(|| fail("矩形梁の実柱面間の内力がありません"))?
                        .map_err(|issue| fail(issue.reason()))?;
                    if actions.max_mq[1] != (0., 0.) {
                        return Err(fail("弱軸作用がある梁は対象外です"));
                    }
                    actions
                }
                MemberKind::Column => m
                    .rc_ultimate_shear
                    .ok_or_else(|| fail("部材荷重のない矩形柱の実梁面間の内力がありません"))?,
                _ => return Err(fail("RC梁・柱に限ります")),
            };
            let [(_, strong), (_, weak)] = actions.max_mq;
            if strong > 0.
                && weak > 0.
                && !m.rc_column_table_shear_n.is_some_and(|q| {
                    q.iter()
                        .zip([strong, weak])
                        .all(|(v, max)| v.is_some_and(|v| (v.abs() - max).abs() <= 1e-9 * max))
                })
            {
                return Err(fail("両方向のせん断力の一定性を確認できません"));
            }
            let r = biaxial_shear_ratio(
                [strong, weak],
                [check.qsu, check.weak_shear_n.map_or(f64::NAN, |(_, q)| q)],
            )
            .ok_or_else(|| fail(check.unchecked_reason.as_deref().unwrap_or(&check.detail)))?;
            if !r.is_finite() {
                return Err(fail("せん断耐力比が不正です"));
            }
            Ok(r)
        })
        .collect()
}

fn biaxial_shear_ratio([strong, weak]: [f64; 2], [qsu, weak_qsu]: [f64; 2]) -> Option<f64> {
    let ratio = |q: f64, capacity: f64| {
        if q == 0.0 {
            Some(0.0)
        } else if q.is_finite() && q > 0.0 && capacity.is_finite() && capacity > 0.0 {
            Some(q / capacity)
        } else {
            None
        }
    };
    Some(ratio(strong, qsu)?.hypot(ratio(weak, weak_qsu)?))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn せん断がない軸だけ耐力未確定を許し両方向を合成する() {
        assert_eq!(biaxial_shear_ratio([3.0, 8.0], [5.0, 10.0]), Some(1.0));
        assert_eq!(biaxial_shear_ratio([3.0, 0.0], [5.0, f64::NAN]), Some(0.6));
        assert_eq!(biaxial_shear_ratio([3.0, 1.0], [5.0, f64::NAN]), None);
        assert_eq!(biaxial_shear_ratio([f64::INFINITY, 0.0], [5.0, 0.0]), None);
        assert_eq!(biaxial_shear_ratio([-3.0, 0.0], [5.0, 0.0]), None);
    }
}
