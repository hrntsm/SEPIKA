//! 指定RC梁・柱の初到達と対象層の保有水平耐力。
use sepika_core::model::{Model, RcBrittleSelection, StoryLevelKind};
use sepika_design_jp::ultimate::{collect_rc_ultimate_checks, UltimateShearOptions};
use sepika_design_jp::MemberKind;
use sepika_solver::nonlinear::pushover::{PushoverMemberResponse, PushoverResult};
use sepika_solver::statics::analysis::SeismicDir;

pub(crate) fn ratios(
    model: &Model,
    members: &[PushoverMemberResponse],
    selection: &RcBrittleSelection,
) -> Result<Vec<f64>, String> {
    let demands = crate::member_demand_from_pushover(members, None)
        .ok_or("指定部材の確定総応答が不正です")?;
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
            let ratio = |q: f64, capacity: f64| {
                if q == 0. {
                    return Ok(0.);
                }
                if !capacity.is_finite() || capacity <= 0. || !q.is_finite() || q < 0. {
                    return Err(fail(
                        check.unchecked_reason.as_deref().unwrap_or(&check.detail),
                    ));
                }
                Ok(q / capacity)
            };
            let r = ratio(strong, check.qsu)?.hypot(ratio(
                weak,
                check.weak_shear_n.map_or(f64::NAN, |(_, q)| q),
            )?);
            if !r.is_finite() {
                return Err(fail("せん断耐力比が不正です"));
            }
            Ok(r)
        })
        .collect()
}

/// 同じ解析の指定部材の初到達と層せん断力 [N]。採用保留理由があれば参考値に限る。
pub fn brittle_qu(
    model: &Model,
    run: &PushoverResult,
    dir: SeismicDir,
) -> Result<Option<sepika_solver::nonlinear::pushover::BrittleQu>, String> {
    run.brittle_qu(model, dir, ratios)
}
