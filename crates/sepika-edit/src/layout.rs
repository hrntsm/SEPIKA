//! 通り芯の追従対象と作図拘束の編集。座標の確定は主架構の編集と共通。
use sepika_core::{
    geom::vec3::dist,
    ids::{ElemId, NodeId},
    model::{AttachmentPosition, AxisSource, FrameConnection, LayoutRule, Model},
};
use std::collections::{BTreeMap, BTreeSet};

pub enum LayoutEdit {
    Shift {
        name: String,
        delta_mm: f64,
        selected: BTreeSet<NodeId>,
    },
    Set {
        index: Option<usize>,
        rule: LayoutRule,
    },
    Attachment {
        node: NodeId,
        position: AttachmentPosition,
    },
    Release(usize),
    Regenerate,
}

/// 所属と線上の一致を区別する。作図拘束と取付条件が決める点は直接移動しない。
#[derive(Default)]
pub struct AxisFollowers {
    pub members: BTreeSet<NodeId>,
    pub candidates: BTreeSet<NodeId>,
    pub driven: BTreeSet<NodeId>,
    pub explicit: BTreeSet<NodeId>,
}
impl AxisFollowers {
    pub fn for_axis(m: &Model, name: &str) -> Result<Self, String> {
        let (g, i) = m.layout_axis(name)?;
        let group = &m.axes[g];
        let axis = &group.axes[i];
        let mut controlled = BTreeSet::new();
        let mut out = Self::default();
        for r in &m.layout_rules {
            controlled.extend(r.targets(m)?);
            if let LayoutRule::Axes { node, offsets_mm } = r {
                if offsets_mm.iter().any(|(a, _)| a == name) {
                    out.explicit.insert(*node);
                }
            }
        }
        for c in &m.frame_connections {
            if let FrameConnection::Attachment { node, position, .. } = c {
                controlled.insert(*node);
                if matches!(position,AttachmentPosition::Axis(a) if a==name) {
                    out.explicit.insert(*node);
                }
            }
        }
        let listed: BTreeSet<_> = axis.nodes.iter().copied().collect();
        for n in &m.nodes {
            if m.generated_masters.contains(&n.id) {
                continue;
            }
            let member = listed.contains(&n.id);
            let on_line = (group.kind.distance_of(n.coord[0], n.coord[1]).unwrap()
                - axis.distance.unwrap())
            .abs()
                <= 1e-6;
            if !member && !on_line {
                continue;
            }
            if controlled.contains(&n.id) {
                out.driven.insert(n.id);
            } else if member {
                out.members.insert(n.id);
            } else {
                out.candidates.insert(n.id);
            }
        }
        Ok(out)
    }
}
impl LayoutEdit {
    /// 新設端の取付先がある場合はその位置指定を使い、作図拘束との二重指定を避ける。
    pub fn retain_end(
        m: &Model,
        node: NodeId,
        follow: bool,
        explicit: bool,
    ) -> Result<Self, String> {
        let q = m.node(node).ok_or("新設節点を確認してください")?.coord;
        let axes = m.layout_axes_at(q);
        for c in &m.frame_connections {
            let FrameConnection::Attachment {
                node: id,
                host,
                position,
                ..
            } = c
            else {
                continue;
            };
            if *id != node {
                continue;
            }
            let position = if !follow {
                AttachmentPosition::Fixed
            } else if !explicit
                && matches!(position, AttachmentPosition::Ratio(t) if (*t-0.5).abs()>1e-9)
            {
                axes.into_iter()
                    .map(|name| AttachmentPosition::Axis(name.into()))
                    .find(|pos| {
                        m.attachment_point(*host, pos, q)
                            .is_ok_and(|p| dist(p, q) < 1e-6)
                    })
                    .unwrap_or_else(|| position.clone())
            } else {
                position.clone()
            };
            return Ok(Self::Attachment { node, position });
        }
        let rule = if follow {
            if !(1..=2).contains(&axes.len()) {
                return Err(format!(
                    "節点 #{} の基準通りが決まりません。既定または絶対を選択してください",
                    node.0
                ));
            }
            LayoutRule::hold_axes(m, node, &axes)?
        } else {
            LayoutRule::Absolute { node, point_mm: q }
        };
        Ok(Self::Set { index: None, rule })
    }

    pub(super) fn prepare(&self, m: &mut Model) -> Result<BTreeMap<NodeId, [f64; 3]>, String> {
        let mut targets = BTreeMap::new();
        match self {
            Self::Set { index, rule } => {
                if let Some(i) = index {
                    *m.layout_rules
                        .get_mut(*i)
                        .ok_or("拘束を選び直してください")? = rule.clone();
                } else {
                    m.layout_rules.push(rule.clone())
                }
            }
            Self::Release(i) => {
                if *i >= m.layout_rules.len() {
                    return Err("拘束を選び直してください".into());
                }
                m.layout_rules.remove(*i);
            }
            Self::Attachment { node, position } => {
                let current = m
                    .frame_connections
                    .iter_mut()
                    .find_map(|c| match c {
                        FrameConnection::Attachment {
                            node: id, position, ..
                        } if id == node => Some(position),
                        _ => None,
                    })
                    .ok_or("取付節点を確認してください")?;
                current.clone_from(position);
            }
            Self::Regenerate => {}
            Self::Shift {
                name,
                delta_mm,
                selected,
            } => {
                if !delta_mm.is_finite() || delta_mm.abs() <= 1e-6 {
                    return Err("通り芯の移動量を mm で指定してください".into());
                }
                let followers = AxisFollowers::for_axis(m, name)?;
                let (g, i) = m.layout_axis(name)?;
                let group = &m.axes[g];
                let [x, y] = group.kind.offset_dir().unwrap();
                let delta = if x.abs() > 1. - 1e-12 {
                    x.signum() * delta_mm
                } else if y.abs() > 1. - 1e-12 {
                    y.signum() * delta_mm
                } else {
                    *delta_mm
                };
                let old = group.axes[i].distance.unwrap();
                let next = old + delta;
                if !next.is_finite()
                    || group.axes.iter().enumerate().any(|(j, a)| {
                        j != i
                            && a.distance.is_some_and(|v| {
                                (v - next).abs() <= 1e-6
                                    || (v - old).signum() != (v - next).signum()
                            })
                    })
                {
                    return Err(format!(
                        "通り {name} の移動先が他の通りと重なるか順序が入れ替わります"
                    ));
                }
                for id in selected {
                    if !followers.members.contains(id) && !followers.candidates.contains(id) {
                        return Err(format!(
                            "節点 #{} の取付基準または拘束を確認してください",
                            id.0
                        ));
                    }
                    let [a, b, z] = m.nodes[id.index()].coord;
                    targets.insert(*id, [a + x * delta, b + y * delta, z]);
                }
                let axis = &mut m.axes[g].axes[i];
                axis.distance = Some(next);
                axis.source = AxisSource::Manual;
                axis.nodes
                    .retain(|n| !followers.members.contains(n) || selected.contains(n));
                axis.nodes
                    .extend(selected.intersection(&followers.candidates).copied());
            }
        }
        Ok(targets)
    }
}

pub(super) fn copy_rules(
    before: &Model,
    m: &mut Model,
    nodes: &BTreeMap<NodeId, NodeId>,
    members: &BTreeMap<ElemId, ElemId>,
) -> Result<(), String> {
    let mapped = |n: &NodeId| {
        nodes
            .get(n)
            .copied()
            .ok_or_else(|| format!("作図拘束が参照する節点 #{} も一緒に複写してください", n.0))
    };
    for r in &before.layout_rules {
        if let LayoutRule::Direction { target, .. } = r {
            if !members.contains_key(target) {
                continue;
            }
        } else if !r.targets(before)?.iter().any(|n| nodes.contains_key(n)) {
            continue;
        }
        let mut copy = r.clone();
        match &mut copy {
            LayoutRule::Absolute { node, point_mm } => {
                *node = mapped(node)?;
                *point_mm = m.nodes[node.index()].coord;
            }
            LayoutRule::Axes { node, offsets_mm } => {
                *node = mapped(node)?;
                let q = m.nodes[node.index()].coord;
                for (name, offset) in offsets_mm {
                    let (g, _) = m.layout_axis(name)?;
                    let group = &m.axes[g];
                    let distance = group.kind.distance_of(q[0], q[1]).unwrap() - *offset;
                    let mut matches = group
                        .axes
                        .iter()
                        .filter(|a| a.distance.is_some_and(|d| (d - distance).abs() < 1e-6));
                    let axis = matches.next().ok_or_else(|| {
                        format!("通り {name} と同じ離れを保てる通りが複写先にありません")
                    })?;
                    if matches.next().is_some() {
                        return Err("複写先の通りが一意に決まりません".into());
                    }
                    name.clone_from(&axis.name);
                }
            }
            LayoutRule::Relative { node, base, .. } => {
                *node = mapped(node)?;
                *base = mapped(base)?;
            }
            LayoutRule::Span { node, ends, .. } => {
                *node = mapped(node)?;
                for end in ends {
                    *end = mapped(end)?;
                }
            }
            LayoutRule::Equal { nodes } => {
                for n in nodes {
                    *n = mapped(n)?;
                }
            }
            LayoutRule::Direction {
                reference, target, ..
            } => {
                *reference = *members
                    .get(reference)
                    .ok_or("平行・直交の基準材も一緒に複写してください")?;
                *target = members[target];
            }
        }
        if !m.layout_rules.contains(&copy) {
            m.layout_rules.push(copy);
        }
    }
    Ok(())
}
