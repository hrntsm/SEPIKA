use super::{beam_elem_map, floor, slab_load_case_content, transfer_loads};
use crate::cascade::{self, PrimaryReceiver, SupportAt};
use sepika_core::{
    ids::{ElemId, NodeId, SecondaryMemberId, SlabId},
    model::{LoadCase, LoadCaseKind, LoadPurpose, Model, SupportMemberId},
};
use std::collections::BTreeMap;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FloorAction {
    SelfWeight,
    Finish,
    Dead,
    Live,
}

impl FloorAction {
    pub fn label(self) -> &'static str {
        match self {
            Self::SelfWeight => "版自重",
            Self::Finish => "仕上げ等",
            Self::Dead => "固定 DL",
            Self::Live => "架構用 LL",
        }
    }
}

#[derive(Debug)]
pub enum TransferTarget {
    Node(NodeId),
    Member(SupportMemberId, f64),
}

/// 二次部材端から受け側への荷重 [N、下向き正]。位置は受け側の始端から [mm]。
#[derive(Debug)]
pub struct TransferEnd {
    pub sender: SecondaryMemberId,
    pub end: usize,
    pub target: TransferTarget,
    pub down_n: f64,
}

/// 床板一枚の中継反力と主架構への入力 [N、下向き正]。両者は加算しない。
#[derive(Debug)]
pub struct FloorTrace {
    pub slab: SlabId,
    pub action: FloorAction,
    pub area_mm2: f64,
    pub intensity_n_mm2: f64,
    pub ends: Vec<TransferEnd>,
    pub members_n: BTreeMap<ElemId, f64>,
    pub nodes_n: BTreeMap<NodeId, f64>,
    pub total_n: f64,
}

/// 準備済みモデルの全周支持床板一枚だけを載荷する。二次部材自身の自重・壁自重を含めない。
pub fn trace_slab(
    model: &Model,
    id: SlabId,
    action: FloorAction,
) -> Result<(LoadCase, FloorTrace), String> {
    let slab = model
        .slab(id)
        .ok_or_else(|| format!("床板 {} がありません", id.0))?;
    model.validate_slab_design_self_weight(slab, "荷重伝達")?;
    let intensity_n_mm2 = match action {
        FloorAction::SelfWeight => model
            .slab_self_weight_intensity(slab)
            .ok_or("版自重が未確定です")?,
        FloorAction::Finish => slab.plate.finish_intensity(),
        FloorAction::Dead => model.slab_dead_intensity(slab),
        FloorAction::Live => slab.live_intensity(LoadPurpose::Frame),
    };
    if intensity_n_mm2 == 0. {
        return Err(format!("床板 {} の{}は 0 です", id.0, action.label()));
    }
    let area_mm2 = floor::plan_area_mm2(model, slab).map_err(|e| e.to_string())?;
    let transfer = cascade::solve(
        model,
        |s| if s.id == id { intensity_n_mm2 } else { 0. },
        false,
    )
    .map_err(|e| e.to_string())?;
    transfer.validate_resolved_reactions()?;
    let mut ends = Vec::new();
    for (&sender, member) in &transfer.members {
        for (end, down_n) in member.reactions.into_iter().enumerate() {
            if down_n == 0. {
                continue;
            }
            let target = match member.supports[end] {
                SupportAt::Secondary { key, a } => {
                    TransferTarget::Member(SupportMemberId::Secondary(key), a)
                }
                _ => match transfer.primary_receivers(sender)[end] {
                    Some(PrimaryReceiver::Node { node, .. }) => TransferTarget::Node(node),
                    Some(PrimaryReceiver::Span { elem, a, .. }) => {
                        TransferTarget::Member(SupportMemberId::Primary(elem), a)
                    }
                    None => {
                        return Err(format!(
                            "二次部材 {} の端 {} の伝達先が未解決です",
                            sender.0, end
                        ))
                    }
                },
            };
            ends.push(TransferEnd {
                sender,
                end,
                target,
                down_n,
            });
        }
    }
    ends.sort_by_key(|e| (e.sender, e.end));
    let loads = transfer_loads(model, transfer, &beam_elem_map(model));
    let (nodal, member) = slab_load_case_content(model, &loads);
    let case = LoadCase {
        id: model
            .next_load_case_id()
            .ok_or("荷重ケース ID が不足しています")?,
        name: format!("S{} のみ・{}", id.0, action.label()),
        kind: if action == FloorAction::Live {
            LoadCaseKind::Live
        } else {
            LoadCaseKind::Dead
        },
        origin: sepika_core::model::LoadCaseOrigin::Generated,
        nodal,
        member,
    };
    let mut members_n = BTreeMap::<_, f64>::new();
    let mut nodes_n = BTreeMap::<_, f64>::new();
    for load in &case.member {
        *members_n.entry(load.elem).or_default() -= crate::resultant::member_force_n(load)[2];
    }
    for load in &case.nodal {
        *nodes_n.entry(load.node).or_default() -= load.values[2];
    }
    members_n.retain(|_, v| *v != 0.);
    nodes_n.retain(|_, v| *v != 0.);
    let total_n = -crate::resultant::total_force_n(&case)[2];
    Ok((
        case,
        FloorTrace {
            slab: id,
            action,
            area_mm2,
            intensity_n_mm2,
            ends,
            members_n,
            nodes_n,
            total_n,
        },
    ))
}
