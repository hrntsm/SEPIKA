//! 準備済み架構で、選択した鉛直荷重の伝達経路と単独載荷用ケースを取り出す。
use crate::cascade::{self, PrimaryReceiver, SupportAt};
use crate::edge_slab::{self, EdgeAction, EdgeCase};
use crate::floor;
use crate::slab_load::{beam_elem_map, slab_load_case_content, transfer_loads};
use crate::wall_plate_load::{self, EnclosedWallLoads, PostWallLoad, WallEdgeShare};
use sepika_core::model::SecondaryMemberKind;
use sepika_core::{
    ids::{ElemId, NodeId, SecondaryMemberId, SlabId, WallPlateId},
    model::{LoadCase, LoadCaseKind, LoadPurpose, Model, SupportMemberId},
};
use std::collections::{BTreeMap, HashMap};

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

/// 二次部材端から受け側への荷重 [N、下向き正]。位置は受け側の始端から \[mm\]。
#[derive(Debug)]
pub struct TransferEnd {
    pub sender: SecondaryMemberId,
    pub end: usize,
    pub target: TransferTarget,
    pub down_n: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GravitySource {
    Slab(SlabId, FloorAction),
    Edge(usize, EdgeAction),
    Wall(WallPlateId),
    Post(SecondaryMemberId),
    FramePost(ElemId),
}

impl GravitySource {
    pub fn name(self) -> String {
        match self {
            Self::Slab(id, a) => format!("S{} のみ・{}", id.0, a.label()),
            Self::Edge(i, a) => format!("CS{} のみ・{}", i.saturating_add(1), a.label()),
            Self::Wall(id) => format!("壁版 #{} のみ・自重", id.0),
            Self::Post(id) => format!("間柱 P{} の通過分・DL", id.0),
            Self::FramePost(id) => format!("間柱 #{} のみ・自重", id.0),
        }
    }
    fn kind(self) -> LoadCaseKind {
        match self {
            Self::Slab(_, FloorAction::Live) | Self::Edge(_, EdgeAction::Live) => {
                LoadCaseKind::Live
            }
            _ => LoadCaseKind::Dead,
        }
    }
}

#[derive(Debug)]
pub enum GravityBasis {
    Surface {
        area_mm2: f64,
        intensity_n_mm2: f64,
        tip_mm: f64,
        tip_n_mm: f64,
    },
    Wall {
        net_area_mm2: f64,
        body_n: f64,
        finish_n: f64,
        opening_n: f64,
        shares: Vec<WallEdgeShare>,
    },
    Post,
    FramePost,
}

/// 中継反力と主架構への入力 [N、下向き正]。両者は加算しない。中継反力は送出元と端の順。
#[derive(Debug)]
pub struct GravityTrace {
    pub source: GravitySource,
    pub basis: GravityBasis,
    pub source_n: f64,
    pub ends: Vec<TransferEnd>,
    pub members_n: BTreeMap<ElemId, f64>,
    pub nodes_n: BTreeMap<NodeId, f64>,
    pub total_n: f64,
}

/// 準備済みモデルの指定した鉛直荷重のみを集計する。対象・伝達先の未解決時はエラー。
pub fn trace_gravity(
    model: &Model,
    source: GravitySource,
) -> Result<(LoadCase, GravityTrace), String> {
    let mut case = LoadCase {
        id: model
            .next_load_case_id()
            .ok_or("荷重ケース ID が不足しています")?,
        name: source.name(),
        kind: source.kind(),
        origin: sepika_core::model::LoadCaseOrigin::Generated,
        nodal: vec![],
        member: vec![],
    };
    let mut ends = vec![];
    let (basis, source_n) = assemble(model, source, &mut case, &mut ends)?;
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

    if case.member.is_empty() && case.nodal.is_empty() {
        return Err(format!("{}の荷重は 0 です", case.name));
    }
    if !source_n.is_finite()
        || !total_n.is_finite()
        || (source_n - total_n).abs() > 1e-6 * source_n.abs().max(1.)
    {
        return Err(format!(
            "{}の鉛直荷重 {source_n} N と主架構への入力計 {total_n} N が一致しません",
            case.name
        ));
    }
    Ok((
        case,
        GravityTrace {
            source,
            basis,
            source_n,
            ends,
            members_n,
            nodes_n,
            total_n,
        },
    ))
}

fn assemble(
    model: &Model,
    source: GravitySource,
    case: &mut LoadCase,
    ends: &mut Vec<TransferEnd>,
) -> Result<(GravityBasis, f64), String> {
    Ok(match source {
        GravitySource::Slab(id, action) => {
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

            append_transfer(model, transfer, case, ends)?;
            (
                GravityBasis::Surface {
                    area_mm2,
                    intensity_n_mm2,
                    tip_mm: 0.,
                    tip_n_mm: 0.,
                },
                area_mm2 * intensity_n_mm2,
            )
        }
        GravitySource::Edge(i, action) => {
            let slab = model.edge_slabs.get(i).ok_or("張出し床板がありません")?;
            let shapes = model.resolve_edge_slabs()?;
            let shape = shapes.get(i).ok_or("張出し床板の支持形状がありません")?;
            let edge_slab::EdgeBasis {
                area_mm2,
                intensity_n_mm2,
                tip_mm,
                tip_n_mm,
                total_n,
            } = edge_slab::append_loads(
                model,
                slab,
                shape,
                &EdgeCase::Selected(action),
                &mut case.member,
            )?;
            (
                GravityBasis::Surface {
                    area_mm2,
                    intensity_n_mm2,
                    tip_mm,
                    tip_n_mm,
                },
                total_n,
            )
        }
        GravitySource::Wall(id) => {
            let plate = model.wall_plate(id).ok_or("壁版がありません")?;
            let mut wall = EnclosedWallLoads::default();
            let wall_plate_load::WallDistribution { weight: w, shares } =
                wall_plate_load::append_wall(
                    model,
                    plate,
                    cascade::SelfWeightBasis::Design,
                    &mut Default::default(),
                    &mut wall,
                )
                .map_err(|e| e.to_string())?
                .ok_or("壁版の支持先が未解決です")?;
            case.member = crate::self_weight::wall_member_loads(model, &wall.primary)?;
            if !wall.posts.is_empty() {
                let transfer =
                    cascade::transfer_post_loads(model, wall.posts).map_err(|e| e.to_string())?;
                append_transfer(model, transfer, case, ends)?;
            }
            for load in &mut case.member {
                load.source = sepika_core::model::LoadSource::WallSelfWeight;
            }
            for load in &mut case.nodal {
                load.source = sepika_core::model::LoadSource::WallSelfWeight;
            }
            (
                GravityBasis::Wall {
                    net_area_mm2: w.net_area_mm2,
                    body_n: w.design_body_n,
                    finish_n: w.finish_n,
                    opening_n: w.opening_n,
                    shares,
                },
                w.totals.design_n,
            )
        }
        GravitySource::Post(id) => {
            model
                .secondary_member(id)
                .filter(|m| m.kind == SecondaryMemberKind::Post)
                .ok_or("荷重のみ伝達する間柱がありません")?;
            let mut full = cascade::solve(model, |s| model.slab_dead_intensity(s), true)
                .map_err(|e| e.to_string())?;
            full.validate_resolved_reactions()?;
            let post = full.members.remove(&id).ok_or("間柱の伝達先が未解決です")?;
            let selected = HashMap::from([(
                id,
                PostWallLoad {
                    member_loads: post.member_loads,
                },
            )]);
            let transfer =
                cascade::transfer_post_loads(model, selected).map_err(|e| e.to_string())?;
            append_transfer(model, transfer, case, ends)?;
            (GravityBasis::Post, post.reactions.iter().sum())
        }
        GravitySource::FramePost(id) => {
            model
                .post_restraints(id)
                .ok_or("柱として解析する間柱がありません")?;
            let (nodal, member) = crate::self_weight::frame_weights(
                model,
                &model.load_cfg.clone().unwrap_or_default(),
                None,
                Some(id),
            )?;
            (case.nodal, case.member) = (nodal, member);
            (
                GravityBasis::FramePost,
                -crate::resultant::total_force_n(case)[2],
            )
        }
    })
}

fn append_transfer(
    model: &Model,
    transfer: cascade::SecondaryTransfer,
    case: &mut LoadCase,
    ends: &mut Vec<TransferEnd>,
) -> Result<(), String> {
    transfer.validate_resolved_reactions()?;

    for (&sender, member) in &transfer.members {
        for (end, down_n) in member.reactions.into_iter().enumerate() {
            if down_n.abs() <= 1e-9 {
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

    case.nodal.extend(nodal);
    case.member.extend(member);
    Ok(())
}
