mod checks;
pub use checks::{
    apply_steel_route_two, document_ordinary_seismic_scope, PositionCheck, ScopedReport,
    SeismicScope, ORDINARY_NOTE, SCOPE,
};

use std::collections::{HashMap, HashSet};

use sepika_core::dof::Dof;
use sepika_core::ids::{ElemId, LoadCaseId, NodeId, StoryId};
use sepika_core::load_combo::{combination_design_state, effective_combination_terms, LoadAction};
use sepika_core::model::{
    standard_seismic_case_axis, ElementData, ElementKind, FrameSectionUse, Layer, LoadCase,
    LoadCaseKind, LoadCombination, Model, StoryLevelKind,
};
use sepika_element::frame::beam::MemberForces;
use sepika_solver::statics::analysis::seismic_layer_resultants;
use sepika_solver::statics::linear::{
    ShortTermComponentSolution, SignedAiStorySolution, StaticOnce, StoryElementForces,
};

/// 指定した標準地震組合せの層別割増しと、柱軸力伝達を考慮した検定用断面力。
pub struct SteelRouteTwoDemand {
    pub member_forces: Vec<(ElemId, MemberForces)>,
    pub column_transfer: Vec<(ElemId, MemberForces)>,
    /// 一次地震の層せん断力、筋かいの水平力の符号付き総和 [N] と割増率。
    pub stories: Vec<SteelRouteTwoStory>,
    pub factor_by_member: HashMap<ElemId, f64>,
    pub unconfirmed: HashMap<ElemId, String>,
    pub direction_issue: Option<String>,
}

pub struct SteelRouteTwoStory {
    pub top: StoryId,
    pub total_n: f64,
    pub brace_n: f64,
    pub factor: f64,
}

pub struct RouteTwoCases<'a> {
    pub terms: Vec<(LoadCaseId, f64)>,
    pub earthquake: &'a LoadCase,
    pub sign: f64,
    axis: usize,
}

pub fn route_two_cases<'a>(
    model: &'a Model,
    combination: &LoadCombination,
) -> Result<RouteTwoCases<'a>, String> {
    model.validate_load_case_ids()?;
    let state = combination_design_state(combination, &model.load_cases)?;
    if state.action != LoadAction::Seismic {
        return Err("S造ルート2の応力検定には長期を含む標準 EX・EY の地震組合せが必要です".into());
    }
    let terms = effective_combination_terms(combination, &model.load_cases)?;
    let (case, sign) = terms
        .iter()
        .filter_map(|&(id, factor)| {
            model
                .load_cases
                .iter()
                .find(|case| case.id == id && case.kind == LoadCaseKind::Seismic && factor != 0.0)
                .map(|case| (case, factor))
        })
        .next()
        .ok_or("組合せの地震荷重を確認できません")?;
    let axis = standard_seismic_case_axis(&case.name)
        .ok_or("S造ルート2には自動生成した Ai 地震力 EX・EY が必要です")?;
    case.validate_standard_seismic_loads()?;
    Ok(RouteTwoCases {
        terms,
        earthquake: case,
        sign,
        axis,
    })
}

/// 選択した組合せが、S造ルート2用の標準地震力と重力荷重の組合せであるか。
pub fn is_standard_route_two_combination(model: &Model, combination: &LoadCombination) -> bool {
    route_two_cases(model, combination).is_ok()
}

impl RouteTwoCases<'_> {
    pub fn validate_analysis(&self, model: &Model, layers: &[Layer]) -> Result<(), String> {
        if layers.is_empty() {
            return Err("S造ルート2の層を確認できません".into());
        }
        if !model.stress_cfg.tension_only_iteration && model.elements.iter().any(is_tension_only) {
            return Err(
                "S造ルート2で引張専用筋かいを照査するには、引張専用反復を有効にしてください".into(),
            );
        }
        Ok(())
    }

    pub fn story_factors(
        &self,
        model: &Model,
        layers: &[Layer],
        response: SignedAiStorySolution,
    ) -> Result<Vec<SteelRouteTwoStory>, String> {
        story_factors(
            model,
            self.earthquake,
            self.axis,
            self.sign,
            layers,
            &response.inactive_braces,
            response.cuts,
        )
    }
}

/// 選択組合せと同じ符号・層順の地震応答を用いて割増しと伝達を照査する。
/// 層数・上端階の順序・層せん断力から求まる割増率が一致しない場合は算定しない。
pub fn amplified_demand(
    model: &Model,
    stories: Vec<SteelRouteTwoStory>,
    combination: ShortTermComponentSolution,
) -> Result<SteelRouteTwoDemand, String> {
    let layers = model.layers();
    validate_story_factors(&layers, &stories)?;
    let [gravity, earthquake] = combination.components.as_slice() else {
        return Err("長期・地震の応力分解を確認できません".into());
    };
    let inactive_braces: HashSet<_> = combination.inactive_braces.iter().copied().collect();
    let total_index = force_index(&combination.total);
    let gravity_index = force_index(&gravity.response);
    let earthquake_index = force_index(&earthquake.response);

    let mut demand = SteelRouteTwoDemand {
        member_forces: Vec::new(),
        column_transfer: Vec::new(),
        stories,
        factor_by_member: HashMap::new(),
        unconfirmed: HashMap::new(),
        direction_issue: None,
    };
    let mut transfer_members = Vec::new();
    for elem in model.elements.iter().filter(|e| is_frame(e.kind)) {
        let inactive = inactive_braces.contains(&elem.id);
        let active_tension_brace = is_tension_only(elem) && !inactive;
        let result = (|| {
            let usage = model
                .element_section(elem)
                .and_then(|sec| sec.frame_use)
                .ok_or("断面用途を確認できません")?;
            let factor = member_factor(model, elem, usage, &layers, &demand.stories)?;
            let total = required_response(&total_index, elem.id)?;
            let gravity = required_response(&gravity_index, elem.id)?;
            let seismic = required_response(&earthquake_index, elem.id)?;
            let amplified = amplified_member_forces(total, gravity, seismic, factor, inactive)?;
            if active_tension_brace {
                if let Some((_, f)) = amplified.at.iter().find(|(_, f)| f[0] < -1e-6) {
                    let reason = format!(
                        "引張専用筋かい {} の割増し後軸力が圧縮 {:.3} N です。伝達を別途照査してください",
                        elem.id.0, f[0].abs(),
                    );
                    demand.unconfirmed.insert(elem.id, reason.clone());
                    demand.direction_issue.get_or_insert(reason);
                    return Ok((factor, None));
                }
            }
            if usage == FrameSectionUse::Column {
                transfer_members.push(elem.id);
            }
            Ok((factor, Some(amplified)))
        })();
        match result {
            Ok((factor, amplified)) => {
                demand.factor_by_member.insert(elem.id, factor);
                if let Some(amplified) = amplified {
                    demand.member_forces.push((elem.id, amplified));
                }
            }
            Err(reason) => {
                let reason = if active_tension_brace {
                    let reason = format!(
                        "引張専用筋かい {} の割増し後の軸力を確認できません（{reason}）",
                        elem.id.0
                    );
                    demand.direction_issue.get_or_insert_with(|| reason.clone());
                    reason
                } else {
                    reason
                };
                demand.unconfirmed.insert(elem.id, reason);
            }
        }
    }
    if demand.stories.iter().all(|story| story.factor == 1.0) {
        return Ok(demand);
    }
    let transfers = column_transfers(
        model,
        &transfer_members,
        &demand.factor_by_member,
        &earthquake.end_vertical_forces,
    );
    if let Some(reason) = transfers.direction_issue {
        demand.direction_issue.get_or_insert(reason);
    }
    for id in transfer_members {
        let Some(delta) = transfers.by_column.get(&id) else {
            continue;
        };
        let delta = match delta {
            Ok(value) => *value,
            Err(reason) => {
                demand.unconfirmed.insert(id, reason.clone());
                continue;
            }
        };
        let Some(short) = demand.member_forces.iter().find(|(elem, _)| *elem == id) else {
            continue;
        };
        let gravity = required_response(&gravity_index, id)?;
        let seismic = required_response(&earthquake_index, id)?;
        let mut force = short.1.clone();
        for (((_, value), (_, gravity)), (_, seismic)) in
            force.at.iter_mut().zip(&gravity.at).zip(&seismic.at)
        {
            value[0] = gravity[0] + seismic[0] + delta;
        }
        if force.at.iter().any(|(_, value)| !value[0].is_finite()) {
            demand
                .unconfirmed
                .insert(id, "伝達後の軸力が非有限です".into());
        } else {
            demand.column_transfer.push((id, force));
        }
    }
    Ok(demand)
}

fn is_frame(kind: ElementKind) -> bool {
    matches!(kind, ElementKind::Beam | ElementKind::Brace { .. })
}

fn is_tension_only(elem: &ElementData) -> bool {
    matches!(elem.kind, ElementKind::Brace { tension_only: true })
}

fn story_factors(
    model: &Model,
    case: &LoadCase,
    axis: usize,
    sign: f64,
    layers: &[Layer],
    inactive_braces: &[ElemId],
    cuts: Vec<StoryElementForces>,
) -> Result<Vec<SteelRouteTwoStory>, String> {
    let inactive_braces: HashSet<_> = inactive_braces.iter().copied().collect();
    let mut cuts: HashMap<_, _> = cuts.into_iter().collect();
    let mut resultants: HashMap<_, _> = seismic_layer_resultants(model, case)
        .into_iter()
        .map(|row| (row.story_id, row.resultant))
        .collect();
    layers
        .iter()
        .map(|layer| {
            let cut = cuts
                .remove(&layer.top)
                .ok_or("層切断力の結果がありません")??;
            let total_n = resultants
                .remove(&layer.top)
                .ok_or("Ai 層せん断力がありません")??
                .total_force_kn
                * 1000.0
                * sign;
            let mut brace_n = 0.0;
            for (id, force) in cut {
                let elem = model.element(id).ok_or("層切断力の要素がありません")?;
                if matches!(elem.kind, ElementKind::Brace { .. }) && !inactive_braces.contains(&id)
                {
                    brace_n += force[axis];
                }
            }
            let factor = story_factor(layer, brace_n, total_n).ok_or_else(|| {
                format!("層「{}」の筋かい水平力分担率を確認できません", layer.name)
            })?;
            Ok(SteelRouteTwoStory {
                top: layer.top,
                total_n,
                brace_n,
                factor,
            })
        })
        .collect()
}

fn validate_story_factors(layers: &[Layer], stories: &[SteelRouteTwoStory]) -> Result<(), String> {
    if layers.is_empty() || layers.len() != stories.len() {
        return Err("S造ルート2の全層の割増率を確認できません".into());
    }
    for (layer, story) in layers.iter().zip(stories) {
        if layer.top != story.top
            || story_factor(layer, story.brace_n, story.total_n) != Some(story.factor)
        {
            return Err(format!(
                "層「{}」の上端階または割増率が一致しません",
                layer.name
            ));
        }
    }
    Ok(())
}

fn story_factor(layer: &Layer, brace_n: f64, total_n: f64) -> Option<f64> {
    if !brace_n.is_finite() || !total_n.is_finite() {
        return None;
    }
    if matches!(layer.level_kind, StoryLevelKind::Basement { .. }) {
        return Some(1.0);
    }
    amplification_factor(brace_n, total_n)
}

fn amplification_factor(brace_n: f64, total_n: f64) -> Option<f64> {
    let ratio = brace_n / total_n;
    if !ratio.is_finite() || ratio < -1e-8 {
        return None;
    }
    Some((1.0 + 0.7 * ratio.max(0.0)).min(1.5))
}

fn member_factor(
    model: &Model,
    elem: &ElementData,
    usage: FrameSectionUse,
    layers: &[Layer],
    factors: &[SteelRouteTwoStory],
) -> Result<f64, String> {
    let bad = || format!("部材 {} の所属層を一意に確認できません", elem.id.0);
    let [i, j] = elem.nodes.as_slice() else {
        return Err(bad());
    };
    let i = model.node(*i).ok_or_else(bad)?.coord[2];
    let j = model.node(*j).ok_or_else(bad)?.coord[2];
    if usage == FrameSectionUse::Girder {
        let on_floor: Vec<_> = model
            .stories
            .iter()
            .filter(|story| {
                model.on_diaphragm_level(story.id, i) && model.on_diaphragm_level(story.id, j)
            })
            .collect();
        if let [story] = on_floor.as_slice() {
            let mut adjacent = layers
                .iter()
                .zip(factors)
                .filter(|(layer, _)| layer.bottom == story.id || layer.top == story.id)
                .map(|(_, factor)| factor.factor);
            let first = adjacent.next().ok_or_else(bad)?;
            return Ok(adjacent.next().map_or(first, |next| (first + next) / 2.0));
        }
    }
    let (bottom, top) = (i.min(j), i.max(j));
    let matching: Vec<_> = layers
        .iter()
        .zip(factors)
        .filter(|(layer, _)| {
            (bottom >= layer.bottom_sl_mm || model.on_diaphragm_level(layer.bottom, bottom))
                && (top <= layer.top_sl_mm || model.on_diaphragm_level(layer.top, top))
        })
        .collect();
    if let [(_, factor)] = matching.as_slice() {
        Ok(factor.factor)
    } else {
        Err(bad())
    }
}

fn force_index(response: &StaticOnce) -> HashMap<ElemId, &MemberForces> {
    response
        .member_forces
        .iter()
        .map(|(id, force)| (*id, force))
        .collect()
}

fn required_response<'a>(
    forces: &HashMap<ElemId, &'a MemberForces>,
    id: ElemId,
) -> Result<&'a MemberForces, String> {
    forces
        .get(&id)
        .copied()
        .filter(|force| !force.at.is_empty())
        .ok_or_else(|| format!("部材 {} の断面力がありません", id.0))
}

fn amplified_member_forces(
    total: &MemberForces,
    gravity: &MemberForces,
    seismic: &MemberForces,
    factor: f64,
    inactive: bool,
) -> Result<MemberForces, String> {
    if total.at.len() != gravity.at.len() || total.at.len() != seismic.at.len() {
        return Err("組合せと成分の評価位置数が一致しません".into());
    }
    let mut at = Vec::with_capacity(total.at.len());
    for (((pos, total), (g_pos, g)), (e_pos, e)) in
        total.at.iter().zip(&gravity.at).zip(&seismic.at)
    {
        if pos != g_pos
            || pos != e_pos
            || (0..6).any(|d| {
                let scale = total[d].abs().max(g[d].abs()).max(e[d].abs()).max(1.0);
                let residual = (total[d] - g[d] - e[d]).abs();
                !residual.is_finite() || residual > scale * 1e-7
            })
        {
            return Err("組合せ応力と同剛性で解いた長期・地震応力の和が一致しません".into());
        }
        let mut forces = std::array::from_fn(|d| g[d] + factor * e[d]);
        if inactive {
            forces[0] = 0.0;
        }
        if forces.iter().any(|value| !value.is_finite()) {
            return Err("割増し後の応力が非有限です".into());
        }
        at.push((*pos, forces));
    }
    Ok(MemberForces { at })
}

#[derive(Default)]
struct Transfers {
    by_column: HashMap<ElemId, Result<f64, String>>,
    direction_issue: Option<String>,
}

fn column_transfers(
    model: &Model,
    columns: &[ElemId],
    factors: &HashMap<ElemId, f64>,
    end_forces: &[(ElemId, [f64; 2])],
) -> Transfers {
    let mut nodes: HashMap<NodeId, Vec<(&ElementData, usize)>> = HashMap::new();
    for elem in &model.elements {
        for (end, &node) in elem.nodes.iter().enumerate() {
            nodes.entry(node).or_default().push((elem, end));
        }
    }
    let columns: HashSet<_> = columns.iter().copied().collect();
    let end_forces: HashMap<_, _> = end_forces.iter().copied().collect();
    let mut result = Transfers::default();
    let mut ordered: Vec<_> = nodes
        .into_iter()
        .filter_map(|(node, members)| Some((model.node(node)?, members)))
        .collect();
    ordered.sort_unstable_by(|(a, _), (b, _)| {
        b.coord[2]
            .total_cmp(&a.coord[2])
            .then_with(|| a.id.0.cmp(&b.id.0))
    });
    for (node, members) in ordered {
        let mut below = Vec::new();
        let mut above = Vec::new();
        for &(elem, end) in &members {
            if columns.contains(&elem.id) {
                if let Some(other) = model.node(elem.nodes[1 - end]) {
                    let list = if other.coord[2] > node.coord[2] {
                        &mut above
                    } else {
                        &mut below
                    };
                    list.push(elem);
                }
            }
        }
        if below.is_empty() {
            let supported = node.restraint.is_fixed(Dof::Uz)
                || node.support_spring.as_ref().is_some_and(|s| s[2] > 0.0);
            if !above.is_empty() && !supported {
                let reason = format!(
                    "節点 {} で上柱からの鉛直力の伝達先を確認できません",
                    node.id.0
                );
                result.direction_issue.get_or_insert(reason);
            }
            continue;
        }
        let delta = (|| {
            let failed = || {
                format!(
                    "節点 {} で上下の柱と鉛直力伝達を一意に確認できません",
                    node.id.0
                )
            };
            if below.len() != 1
                || above.len() > 1
                || node.restraint.is_fixed(Dof::Uz)
                || node.support_spring.as_ref().is_some_and(|s| s[2] != 0.0)
            {
                return Err(failed());
            }
            let below = below[0];
            let below_nodes = [
                model.node(below.nodes[0]).ok_or_else(failed)?,
                model.node(below.nodes[1]).ok_or_else(failed)?,
            ];
            if (0..2)
                .any(|axis| (below_nodes[0].coord[axis] - below_nodes[1].coord[axis]).abs() > 1e-6)
                || (below.end_offsets_mm[0][0] - below.end_offsets_mm[1][0]).abs() > 1e-6
                || (below.end_offsets_mm[0][1] - below.end_offsets_mm[1][1]).abs() > 1e-6
            {
                return Err(failed());
            }
            let mut residual = 0.0;
            let mut scale: f64 = 0.0;
            let mut increment = 0.0;
            for &(elem, end) in &members {
                if elem.kind == ElementKind::PanelZone {
                    continue;
                }
                let factor = factors.get(&elem.id).ok_or_else(failed)?;
                let force = end_forces.get(&elem.id).ok_or_else(failed)?[end];
                residual += force;
                scale += force.abs();
                if elem.id == below.id {
                    continue;
                }
                increment += (factor - 1.0) * force;
                if above.iter().any(|upper| upper.id == elem.id) {
                    let upper = result
                        .by_column
                        .get(&elem.id)
                        .ok_or_else(failed)?
                        .as_ref()
                        .map_err(Clone::clone)?;
                    increment += -upper - (factor - 1.0) * force;
                }
            }
            if !residual.is_finite()
                || residual.abs() > 1e-7 * scale.max(1.0)
                || !increment.is_finite()
            {
                return Err(failed());
            }
            Ok(-increment)
        })();
        for column in below {
            result.by_column.insert(column.id, delta.clone());
        }
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_core::model::Story;

    #[test]
    fn story_factors_require_every_layer_in_model_order_and_its_exact_amplification() {
        let model = Model {
            stories: (0..3)
                .map(|i| {
                    Story::new(
                        StoryId(i),
                        format!("{}F", i + 1),
                        Some(3000.0 * i as f64),
                        Some(0.0),
                    )
                })
                .collect(),
            ..Default::default()
        };
        let mut layers = model.layers();
        let mut stories = [
            SteelRouteTwoStory {
                top: StoryId(1),
                total_n: 100.0,
                brace_n: 0.0,
                factor: 1.0,
            },
            SteelRouteTwoStory {
                top: StoryId(2),
                total_n: 100.0,
                brace_n: 90.0,
                factor: 1.5,
            },
        ];
        assert!(validate_story_factors(&layers, &stories).is_ok());
        assert!(validate_story_factors(&[], &[]).is_err());
        assert!(validate_story_factors(&layers, &stories[..1]).is_err());
        assert!(validate_story_factors(&layers[..1], &stories).is_err());
        stories.swap(0, 1);
        assert!(validate_story_factors(&layers, &stories).is_err());
        stories.swap(0, 1);
        for factor in [f64::NAN, f64::INFINITY, 0.99, 1.0, 1.51] {
            stories[1].factor = factor;
            assert!(validate_story_factors(&layers, &stories).is_err());
        }
        stories[1].factor = 1.5;
        layers[0].level_kind = StoryLevelKind::Basement { depth_mm: 3000.0 };
        stories[0].brace_n = 90.0;
        assert!(validate_story_factors(&layers, &stories).is_ok());
        stories[0].factor = 1.5;
        assert!(validate_story_factors(&layers, &stories).is_err());
        stories[0].factor = 1.0;
        stories[0].total_n = f64::INFINITY;
        assert!(validate_story_factors(&layers, &stories).is_err());
    }

    #[test]
    fn amplification_follows_the_signed_fraction_and_the_notice_boundary() {
        assert!((amplification_factor(50.0, 100.0).unwrap() - 1.35).abs() < 1e-12);
        assert!((amplification_factor(-50.0, -100.0).unwrap() - 1.35).abs() < 1e-12);
        assert_eq!(amplification_factor(5.0, 7.0), Some(1.5));
        assert_eq!(amplification_factor(120.0, 100.0), Some(1.5));
        assert_eq!(amplification_factor(0.0, 0.0), None);
        assert_eq!(amplification_factor(-1.0, 100.0), None);
        assert_eq!(amplification_factor(-1e-6, 100.0), Some(1.0));
    }
}
