use super::{DsInput, ElemId, ElementData, MemberRank, Model};
use crate::{
    secondary::{
        holding_members::is_rc_wall_girder, member_rank::worst_rank, steel_ds::mixed_joint_rank,
    },
    MemberKind,
};
use sepika_core::{
    adjacency::NodeAdjacency,
    ids::NodeId,
    structure_kind::{member_structure_kind, StructureKind},
};
use sepika_solver::nonlinear::pushover::HingeLevel;
use std::collections::HashMap;

pub(in crate::secondary) fn foundation_beam(
    model: &Model,
    column: &ElementData,
    beam: &ElementData,
) -> bool {
    let Some(first) = model
        .layers()
        .into_iter()
        .find(crate::secondary::story_metrics::is_above_ground)
    else {
        return false;
    };
    let story = |id| model.node(id).and_then(|n| n.story);
    column.nodes.iter().any(|&n| story(n) == Some(first.top))
        && column.nodes.iter().any(|n| beam.nodes.contains(n))
        && beam.nodes.iter().all(|&n| story(n) == Some(first.bottom))
        && member_structure_kind(model, beam) == StructureKind::Rc
        && MemberKind::try_of_element(beam, model) == Ok(MemberKind::Girder)
        && !is_rc_wall_girder(model, beam)
}

pub(super) fn convert(rank: MemberRank) -> Option<MemberRank> {
    match rank {
        MemberRank::FA => Some(MemberRank::FB),
        MemberRank::FB => Some(MemberRank::FC),
        MemberRank::FC => Some(MemberRank::FD),
        MemberRank::FD => None,
    }
}

impl DsInput<'_> {
    pub(super) fn hinge(&self, e: &ElementData, node: NodeId) -> bool {
        let end = usize::from(e.nodes[0] != node);
        self.run.hinges.iter().any(|h| {
            h.step == self.point.step
                && h.elem == e.id
                && h.level >= HingeLevel::Yield
                && h.pos == end as f64
        })
    }

    fn active_end(&self, e: &ElementData, node: NodeId) -> Option<bool> {
        if self.hinge(e, node) {
            return Some(true);
        }
        if self.failure_step == Some(self.point.step)
            && self
                .run
                .rc_wall_shear
                .as_ref()
                .is_some_and(|r| r.brittle_members.contains(&e.id))
        {
            return self
                .run
                .shear_yields
                .iter()
                .find(|r| r.elem == e.id && r.step == self.point.step)
                .and_then(|r| r.detail)
                .map(|d| d.at_i == (e.nodes[0] == node));
        }
        Some(false)
    }

    pub(super) fn rc_joints(
        &self,
        adjacency: &NodeAdjacency,
        raw: &HashMap<ElemId, MemberRank>,
        collapse_layers: &[usize],
        holds: &mut Vec<String>,
        details: &mut Vec<String>,
    ) -> HashMap<ElemId, MemberRank> {
        let mut ranks = raw.clone();
        let model = self.model;
        let axis = match self.point.direction {
            sepika_solver::statics::analysis::SeismicDir::X => 0,
            _ => 1,
        };
        let active = |e: &ElementData| {
            e.kind == sepika_core::model::ElementKind::Beam
                && member_structure_kind(model, e) == StructureKind::Rc
                && !is_rc_wall_girder(model, e)
        };
        let mut joint_ranks = HashMap::new();
        for node in &model.nodes {
            let mut members = Vec::new();
            let mut missing = Vec::new();
            for e in adjacency.elements_at(model, node.id).filter(|e| active(e)) {
                match self.active_end(e, node.id) {
                    Some(false) => continue,
                    Some(true) if raw.contains_key(&e.id) => members.push((e.id, raw[&e.id])),
                    _ => missing.push(e.id.0),
                }
            }
            if !missing.is_empty() {
                holds.push(format!(
                    "接合部 節点 ID {} 部材 ID {missing:?} の破壊端・種別を確認してください",
                    node.id.0
                ))
            }
            let selected = members.iter().map(|m| m.1).collect::<Vec<_>>();
            if selected.iter().skip(1).any(|r| *r != selected[0]) {
                if let Some(rank) = mixed_joint_rank(&selected) {
                    for (id, _) in members {
                        let current = ranks[&id];
                        ranks.insert(id, worst_rank(&[rank, current]).unwrap());
                    }
                    joint_ranks.insert(node.id, rank);
                    details.push(format!(
                        "RC接合部 節点 ID {} ヒンジ・脆性破壊端の最低種別 {rank:?}",
                        node.id.0
                    ));
                }
            }
        }
        for (e, layer) in
            super::holding_rank_members(model, &model.layers()).filter(|(e, _)| active(e))
        {
            if MemberKind::try_of_element(e, model) != Ok(MemberKind::Column)
                || !raw.contains_key(&e.id)
                || raw[&e.id] == MemberRank::FD
                || e.nodes
                    .iter()
                    .any(|&n| self.active_end(e, n) != Some(false))
            {
                continue;
            }
            let collapse = self.other_collapse && collapse_layers.contains(&layer)
                || self
                    .wall_break
                    .is_some_and(|w| w.step == self.point.step && w.layers.contains(&layer));
            let mut beams = Vec::new();
            let mut missing = false;
            for &node in &e.nodes {
                for beam in adjacency.elements_at(model, node).filter(|b| {
                    active(b) && MemberKind::try_of_element(b, model) == Ok(MemberKind::Girder)
                }) {
                    if model
                        .node(beam.nodes[0])
                        .zip(model.node(beam.nodes[1]))
                        .is_some_and(|(i, j)| i.coord[axis] == j.coord[axis])
                    {
                        continue;
                    }
                    if let Some(&rank) = ranks.get(&beam.id) {
                        beams.push(rank)
                    } else {
                        missing = true
                    }
                }
                beams.extend(joint_ranks.get(&node).copied());
            }
            let history = self.run.confirmed_history.as_ref().is_some_and(|h| {
                h.get(..=self.point.step as usize).is_some_and(|steps| {
                    steps.iter().enumerate().all(|(i, r)| {
                        r.run_id == self.point.run_id
                            && r.step as usize == i
                            && r.members.iter().any(|m| m.elem == e.id)
                    })
                })
            });
            let previous = self.run.hinges.iter().any(|h| {
                h.step < self.point.step && h.elem == e.id && h.level >= HingeLevel::Yield
            });
            if let Some(rank) =
                worst_rank(&beams).filter(|_| !missing && history && collapse && !previous)
            {
                ranks.insert(e.id, rank);
                details.push(format!(
                    "RC非ヒンジ柱 ID {} 計算方向の接続梁による種別 {rank:?}",
                    e.id.0
                ));
            } else if missing || worst_rank(&beams) != Some(raw[&e.id]) {
                holds.push(format!("第{}層 RC非ヒンジ柱種別 柱 ID {} の崩壊時両端・計算方向の接続梁種別を確認してください",layer+1,e.id.0));
            }
        }
        ranks
    }
}

#[test]
fn 基礎梁は一段低下し既にfdなら換算しない() {
    use MemberRank::*;
    assert_eq!(
        [FA, FB, FC, FD].map(convert),
        [Some(FB), Some(FC), Some(FD), None]
    );
}
