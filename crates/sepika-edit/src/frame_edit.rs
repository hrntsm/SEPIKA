//! 主架構の節点をまとめて変更し、取付先と荷重位置を最終形状で検証する。
use crate::{
    node_member::{refresh_full_length_loads, validate_coordinate_loads},
    ApplyPreparedModel, EditCommand, RejectedEdit,
};
use sepika_core::{
    dof::Dof6Mask,
    geom::vec3::{add, dist},
    ids::{ElemId, NodeId},
    model::{
        collinear_overlap_midpoint, AttachmentPosition, ElementKind, FrameConnection, LoadPosition,
        Model, Node,
    },
};
use std::collections::{BTreeMap, BTreeSet};

type Point = [f64; 3];

mod placement;
pub use placement::PlacementDirection;

pub enum EditFrameMembers {
    /// 既存階の範囲に直交架構を追加する。新規節点の支点は未指定。
    Extend {
        origin_mm: [f64; 2],
        x_spans_mm: Vec<f64>,
        y_spans_mm: Vec<f64>,
        levels: [sepika_core::ids::StoryId; 2],
        marks: [String; 2],
        keep_existing: bool,
    },
    /// 格子上の独立した柱・大梁を一括配置する。座標は全体座標系 [mm]。
    Place {
        corners_mm: [Point; 2],
        direction: PlacementDirection,
        section: Option<sepika_core::ids::SectionId>,
    },
    Layout(crate::LayoutEdit),
    /// 指定した節点の移動先 [mm]。取付節点は元材の変更に追従する場合だけ指定できる。
    Move(BTreeMap<NodeId, Point>),
    /// 同じ選択範囲から各変位 [mm] へ平行移動して複写する。
    Copy {
        members: BTreeSet<ElemId>,
        offsets_mm: Vec<Point>,
        member_loads: bool,
    },
}

impl EditCommand for EditFrameMembers {
    fn changes_assignment_boundaries(&self) -> bool {
        true
    }
    fn label(&self) -> &str {
        match self {
            Self::Extend { .. } => "架構追加",
            Self::Place { .. } => "範囲一括配置",
            Self::Layout(_) => "通り芯・作図拘束",
            Self::Move(_) => "主架構の節点移動",
            Self::Copy { .. } => "主架構の複写",
        }
    }
    fn apply(&self, m: &mut Model) -> Box<dyn EditCommand> {
        match self.candidate(m) {
            Ok(next) => Box::new(ApplyPreparedModel {
                prepared: std::mem::replace(m, next),
            }),
            Err(e) => Box::new(RejectedEdit(e)),
        }
    }
}
impl EditFrameMembers {
    fn candidate(&self, before: &Model) -> Result<Model, String> {
        let mut m = before.clone();
        match self {
            Self::Extend {
                origin_mm,
                x_spans_mm,
                y_spans_mm,
                levels,
                marks,
                keep_existing,
            } => placement::extend(
                &mut m,
                *origin_mm,
                x_spans_mm,
                y_spans_mm,
                *levels,
                marks,
                *keep_existing,
            )?,
            Self::Place {
                corners_mm,
                direction,
                section,
            } => placement::range(&mut m, *corners_mm, *direction, *section)?,
            Self::Layout(edit) => {
                let targets = edit.prepare(&mut m)?;
                relocate(before, &mut m, &targets, true)?;
            }
            Self::Move(targets) => relocate(before, &mut m, targets, false)?,
            Self::Copy {
                members,
                offsets_mm,
                member_loads,
            } => {
                if members.is_empty() || offsets_mm.is_empty() {
                    return Err("複写する部材と複写先を指定してください".into());
                }
                for &delta in offsets_mm {
                    copy_group(before, &mut m, members, delta, *member_loads)?;
                }
            }
        }
        check_axes(before, &m)?;
        m.validate_frame_connections()?;
        m.validate_section_uses().map_err(|e| e.to_string())?;
        m.refresh_load_positions()?;
        m.validate_member_load_extents()?;
        m.validate_member_load_directions()?;
        let r = m.rebuild_assignment_regions_dropping_orphan_plates();
        if let Some(reason) = r.floor.rejection.or(r.wall.rejection) {
            return Err(reason);
        }
        let loss = before.assignment_plate_loss(&m);
        if !loss.is_empty() {
            return Err(loss.description());
        }
        Ok(m)
    }
}

fn check_axes(before: &Model, m: &Model) -> Result<(), String> {
    let lines = || {
        m.elements.iter().filter_map(|e| {
            if !matches!(e.kind, ElementKind::Beam | ElementKind::Brace) {
                return None;
            }
            let [a, b] = e.nodes[..] else { return None };
            Some((e, m.node(a)?.coord, m.node(b)?.coord))
        })
    };
    for (e, a, b) in lines() {
        if before.element(e.id).is_some() && e.nodes.iter().all(|&n| before.node(n) == m.node(n)) {
            continue;
        }
        if e.section.is_some() {
            m.validate_element_local_frame(e)?
        }
        for (other, c, d) in lines() {
            if other.id != e.id && collinear_overlap_midpoint(a, b, c, d).is_some() {
                return Err(format!(
                    "部材 #{} と #{} の材軸が重なります",
                    e.id.0, other.id.0
                ));
            }
        }
    }
    Ok(())
}

fn relocate(
    before: &Model,
    m: &mut Model,
    targets: &BTreeMap<NodeId, Point>,
    layout: bool,
) -> Result<(), String> {
    let bound: BTreeSet<_> = m
        .frame_connections
        .iter()
        .filter_map(|c| match c {
            FrameConnection::Attachment { node, .. } => Some(*node),
            _ => None,
        })
        .collect();
    for (&id, &q) in targets {
        if !q.into_iter().all(f64::is_finite)
            || m.node(id).is_none()
            || m.generated_masters.contains(&id)
        {
            return Err(format!("節点 #{} の移動先を確認してください", id.0));
        }
        if !bound.contains(&id) {
            m.nodes[id.index()].coord = q;
        }
    }
    m.follow_attachments()?;
    for (&id, &q) in targets {
        if dist(q, m.nodes[id.index()].coord) > 1e-6 {
            return Err(format!(
                "節点 #{} は指定位置に追従しません。作図拘束または取付基準を変更・解除してください",
                id.0
            ));
        }
    }
    let changed: BTreeSet<_> = m
        .nodes
        .iter()
        .zip(&before.nodes)
        .filter_map(|(n, o)| (dist(n.coord, o.coord) > 1e-6).then_some(n.id))
        .collect();
    if changed.is_empty() && !layout {
        return Err("移動量がありません".into());
    }
    for &id in &changed {
        let q = m.nodes[id.index()].coord;
        if let Some(n) = m
            .nodes
            .iter()
            .find(|n| n.id != id && !m.generated_masters.contains(&n.id) && dist(q, n.coord) <= 1.)
        {
            return Err(format!(
                "移動先で節点 #{} と #{} が重なります。自動統合は行いません",
                id.0, n.id.0
            ));
        }
    }
    refresh_full_length_loads(m, |n| changed.contains(&n));
    validate_coordinate_loads(before, m)
}

fn destination(m: &mut Model, coord: Point) -> Result<NodeId, String> {
    if !coord.into_iter().all(f64::is_finite) {
        return Err("配置先が有限座標ではありません".into());
    }
    let mut hits = m.nodes.iter().filter(|n| dist(n.coord, coord) <= 1.);
    if let Some(n) = hits.next() {
        if hits.next().is_some()
            || dist(n.coord, coord) > 1e-6
            || m.generated_masters.contains(&n.id)
            || m.elements
                .iter()
                .any(|e| e.kind == ElementKind::NodalSpring && e.nodes.contains(&n.id))
        {
            return Err(format!(
                "配置先の節点 #{} に近接・重複または特殊な接続があります",
                n.id.0
            ));
        }
        return Ok(n.id);
    }
    let id = NodeId(m.nodes.len() as u32);
    m.nodes.push(Node {
        id,
        coord,
        restraint: Dof6Mask::FREE,
        story: None,
        mass: None,
        support_spring: None,
    });
    Ok(id)
}

fn copy_group(
    before: &Model,
    m: &mut Model,
    members: &BTreeSet<ElemId>,
    delta: Point,
    loads: bool,
) -> Result<(), String> {
    let first_node = m.nodes.len();
    let mut nodes = BTreeMap::new();
    let mut ids = BTreeMap::new();
    for &src in members {
        let mut e = before
            .element(src)
            .filter(|e| {
                matches!(e.kind, ElementKind::Beam | ElementKind::Brace) && e.nodes.len() == 2
            })
            .ok_or("複写には主架構の線材を指定してください")?
            .clone();
        for n in &mut e.nodes {
            let q = add(
                before.node(*n).ok_or("複写元の節点がありません")?.coord,
                delta,
            );
            *n = match nodes.entry(*n) {
                std::collections::btree_map::Entry::Occupied(v) => *v.get(),
                std::collections::btree_map::Entry::Vacant(v) => *v.insert(destination(m, q)?),
            };
        }
        if e.nodes[0] == e.nodes[1]
            || m.elements.iter().any(|a| {
                a.nodes.len() == 2 && a.nodes.contains(&e.nodes[0]) && a.nodes.contains(&e.nodes[1])
            })
        {
            return Err(format!("部材 #{} の複写先が重複しています", src.0));
        }
        let id = ElemId(m.elements.len() as u32);
        ids.insert(src, id);
        e.id = id;
        m.elements.push(e);
        let attrs = m.take_elem_attrs(src);
        m.restore_elem_attrs(src, attrs.clone());
        m.restore_elem_attrs(id, attrs);
    }
    if nodes.values().collect::<BTreeSet<_>>().len() != nodes.len() {
        return Err("複写元の別々の節点が同一の節点になる配置には複写できません".into());
    }
    for c in &before.frame_connections {
        match *c {
            FrameConnection::Post { member, restrained } if ids.contains_key(&member) => {
                m.frame_connections.push(FrameConnection::Post {
                    member: ids[&member],
                    restrained,
                });
            }
            FrameConnection::Crossing {
                members: [a, b], ..
            }
            | FrameConnection::BracePair {
                members: [a, b], ..
            } if ids.contains_key(&a) || ids.contains_key(&b) => {
                let (Some(&i), Some(&j)) = (ids.get(&a), ids.get(&b)) else {
                    return Err("組になったブレースは2本とも選択してください".into());
                };
                let mut pair = c.clone();
                if let FrameConnection::Crossing { members, .. }
                | FrameConnection::BracePair { members, .. } = &mut pair
                {
                    *members = [i, j]
                }
                m.frame_connections.push(pair);
            }
            _ => {}
        }
    }
    for (&src, &node) in &nodes {
        let q = m.nodes[node.index()].coord;
        let original = before.frame_connections.iter().find_map(|c| match c {
            FrameConnection::Attachment {
                node: n,
                host,
                position,
                ..
            } if *n == src => Some((*host, position)),
            _ => None,
        });
        let mut hosts = m
            .elements
            .iter()
            .filter_map(|e| Some((e.id, m.interior_fraction(e.id, q)?)));
        let target = hosts.next();
        if hosts.next().is_some() {
            return Err(format!("節点 #{} の複写先で取付先が競合しています", src.0));
        }
        if let Some((host, t)) = target {
            let position = if let Some((old, pos)) = original {
                if ids.get(&old).is_some_and(|&new| new != host)
                    || dist(m.attachment_point(host, pos, q)?, q) > 1e-6
                {
                    return Err(format!("節点 #{} の取付基準が複写先と一致しません", src.0));
                }
                pos.clone()
            } else if node.index() < first_node {
                AttachmentPosition::Fixed
            } else {
                AttachmentPosition::Ratio(t)
            };
            if let Some((old, pos)) = m.frame_connections.iter().find_map(|c| match c {
                FrameConnection::Attachment {
                    node: n,
                    host,
                    position,
                    ..
                } if *n == node => Some((*host, position)),
                _ => None,
            }) {
                if old != host || (original.is_some() && *pos != position) {
                    return Err("複写先に異なる取付条件があります".into());
                }
            } else {
                m.frame_connections.push(FrameConnection::Attachment {
                    host,
                    node,
                    position,
                    generated: node.index() >= first_node,
                });
            }
        } else if original.is_some() {
            return Err(format!("節点 #{} の取付先が複写先にありません", src.0));
        } else if !m
            .elements
            .iter()
            .any(|e| e.kind == ElementKind::Beam && e.nodes.contains(&node))
            && m.elements
                .iter()
                .any(|e| e.kind == ElementKind::Brace && e.nodes.contains(&node))
        {
            return Err("ブレースの複写先に支持する柱・大梁がありません".into());
        }
    }
    crate::layout::copy_rules(before, m, &nodes, &ids)?;
    if loads {
        for (case, from) in m.load_cases.iter_mut().zip(&before.load_cases) {
            for (_, load) in from.manual_member() {
                let Some(&id) = ids.get(&load.elem) else {
                    continue;
                };
                let mut copy = load.clone();
                copy.elem = id;
                for pos in copy.extent.positions_mut() {
                    match pos {
                        LoadPosition::Node(n) => {
                            *n = *nodes
                                .get(n)
                                .ok_or("荷重位置が参照する節点を一緒に複写してください")?
                        }
                        LoadPosition::Member(e) => {
                            *e = *ids
                                .get(e)
                                .ok_or("荷重位置が参照する部材を一緒に複写してください")?
                        }
                        _ => {}
                    }
                }
                case.member.push(copy);
            }
        }
    }
    Ok(())
}
