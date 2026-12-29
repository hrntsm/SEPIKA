//! 建物の入力材を保持したまま、接続条件から節点と区間の対応を生成する。
use super::*;
use crate::geom::vec3::{add, cross, dist, dot, scale, sub};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

pub(super) const EPS_MM: f64 = 1e-6;

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum AttachmentPosition {
    Ratio(f64),
    FromI(f64),
    FromJ(f64),
    Axis(String),
    Level(String),
    /// 既存節点または直接指定した座標を動かさない。
    Fixed,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum BraceShape {
    V,
    InvertedV,
    KLeft,
    KRight,
}

impl BraceShape {
    pub fn label(self) -> &'static str {
        match self {
            Self::V => "V形",
            Self::InvertedV => "逆V形",
            Self::KLeft => "K型＜",
            Self::KRight => "K型＞",
        }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum FrameConnection {
    /// 柱として解く間柱。i・j 端の局所 x,y,z 並進と同順の回転。true は接続。
    Post {
        member: ElemId,
        restrained: [[bool; 6]; 2],
    },
    /// 2 本の j 端を同じ取付節点とする。
    BracePair {
        members: [ElemId; 2],
        shape: BraceShape,
    },
    Attachment {
        host: ElemId,
        node: NodeId,
        position: AttachmentPosition,
        generated: bool,
    },
    Crossing {
        members: [ElemId; 2],
        transfer: bool,
        buckling_restraint: bool,
    },
}

/// 建物の一本に対する i 端からの区間。内部端に元材の端部条件を引き継がない。
#[derive(Clone, Debug)]
pub struct FrameSegment {
    pub member: ElemId,
    pub nodes: [NodeId; 2],
    pub range_mm: [f64; 2],
    pub original_ends: [bool; 2],
    /// 分割壁が取り付く局所 y・z 方向。
    pub wall_planes: [bool; 2],
}

/// 節点番号は入力節点に続いて交差節点を採番。区間は元材の i 端からの順。
#[derive(Default, Debug)]
pub struct FrameTopology {
    pub nodes_mm: Vec<[f64; 3]>,
    pub segments: BTreeMap<ElemId, Vec<FrameSegment>>,
    /// 接続するX形の交差節点と構面の単位法線。
    pub brace_normals: BTreeMap<NodeId, [f64; 3]>,
    /// 全幅にわたって梁だけに取り付く矩形の腰壁・垂れ壁の軸基準高さ [mm]。
    pub full_strips_mm: BTreeMap<ElemId, [f64; 2]>,
}

/// 同じ入力の表示・接続確認・準備計算で共有する解析区間と線形解析の可否。
pub struct FrameInspection<'a> {
    input: &'a Model,
    pub topology: Result<FrameTopology, String>,
    pub conflicts: Vec<FrameWallConflict>,
    pub profiles: BTreeMap<ElemId, [Option<ResolvedGirderEnd>; 2]>,
    linear_status: Result<(), String>,
}

impl<'a> FrameInspection<'a> {
    /// 線形解析の条件を満たした場合だけ、検査した元の入力を返す。
    pub fn linear_input(&self) -> Result<&'a Model, String> {
        self.linear_status.clone().map(|()| self.input)
    }
}

fn fraction(a: [f64; 3], b: [f64; 3], q: [f64; 3]) -> Option<f64> {
    let v = sub(b, a);
    let t = dot(sub(q, a), v) / dot(v, v);
    let l = dist(a, b);
    (t * l > EPS_MM && (1. - t) * l > EPS_MM && dist(add(a, scale(v, t)), q) <= EPS_MM).then_some(t)
}

impl Model {
    pub(super) fn axis_fraction(
        &self,
        host: ElemId,
        name: &str,
        a: [f64; 3],
        b: [f64; 3],
    ) -> Result<f64, String> {
        let mut axes = self.axes.iter().flat_map(|g| {
            g.axes
                .iter()
                .filter(|axis| axis.name == name)
                .map(move |axis| (&g.kind, axis))
        });
        let err = || format!("通り {name} と部材 #{} の交点が一意に定まりません", host.0);
        let (kind, axis) = axes.next().ok_or_else(err)?;
        if axes.next().is_some() {
            return Err(err());
        }
        let da = kind.distance_of(a[0], a[1]).ok_or_else(err)?;
        let db = kind.distance_of(b[0], b[1]).ok_or_else(err)?;
        if da == db {
            return Err(err());
        }
        Ok((axis.distance.ok_or_else(err)? - da) / (db - da))
    }
    fn input_line(&self, id: ElemId, kind: ElementKind) -> Result<[[f64; 3]; 2], String> {
        let err = || format!("接続先 #{} の種別または両端節点が不正です", id.0);
        let e = self
            .element(id)
            .filter(|e| e.kind == kind && e.nodes.len() == 2)
            .ok_or_else(err)?;
        let a = self.node(e.nodes[0]).ok_or_else(err)?.coord;
        let b = self.node(e.nodes[1]).ok_or_else(err)?.coord;
        if !dist(a, b).is_finite() || dist(a, b) <= EPS_MM {
            return Err(err());
        }
        Ok([a, b])
    }

    /// 基準線上の内部点だけを対象とする。実断面の接触・表示座標は用いない。
    pub fn interior_fraction(&self, host: ElemId, mm: [f64; 3]) -> Option<f64> {
        let [a, b] = self.input_line(host, ElementKind::Beam).ok()?;
        fraction(a, b, mm)
    }

    pub fn attachment_point(
        &self,
        host: ElemId,
        position: &AttachmentPosition,
        fixed_mm: [f64; 3],
    ) -> Result<[f64; 3], String> {
        let [a, b] = self.input_line(host, ElementKind::Beam)?;
        let len = dist(a, b);
        let invalid = || {
            format!(
                "部材 #{} の取付位置が材内にありません。位置を再指定するか移動を取り消してください",
                host.0
            )
        };
        let t = match position {
            AttachmentPosition::Ratio(t) => *t,
            AttachmentPosition::FromI(mm) => mm / len,
            AttachmentPosition::FromJ(mm) => 1. - mm / len,
            AttachmentPosition::Fixed => {
                return fraction(a, b, fixed_mm)
                    .map(|_| fixed_mm)
                    .ok_or_else(invalid)
            }
            AttachmentPosition::Level(name) => {
                (self
                    .auxiliary_level_mm(name)
                    .ok_or_else(|| format!("補助レベル {name} の高さが未設定です"))?
                    - a[2])
                    / (b[2] - a[2])
            }
            AttachmentPosition::Axis(name) => self.axis_fraction(host, name, a, b)?,
        };
        if !t.is_finite() || t * len <= EPS_MM || (1. - t) * len <= EPS_MM {
            return Err(invalid());
        }
        Ok(add(a, scale(sub(b, a), t)))
    }

    /// 2本の入力材の基準線が三次元で材内交差するときのみ返す。
    pub fn member_intersection(&self, members: [ElemId; 2]) -> Result<[f64; 3], String> {
        let line = |id| match self.element(id).map(|e| e.kind) {
            Some(k @ (ElementKind::Beam | ElementKind::Brace)) => self.input_line(id, k),
            _ => Err("交差部は柱・梁・ブレースを選択してください".into()),
        };
        let [a, b] = line(members[0])?;
        let [c, d] = line(members[1])?;
        let u = sub(b, a);
        let v = sub(d, c);
        let normal = cross(u, v);
        let t = dot(cross(sub(c, a), v), normal) / dot(normal, normal);
        let q = add(a, scale(u, t));
        if fraction(a, b, q).is_none() || fraction(c, d, q).is_none() {
            return Err(format!(
                "部材 #{} と #{} は空間内の一点で材内交差していません",
                members[0].0, members[1].0
            ));
        }
        Ok(q)
    }

    /// 取付きの依存順に座標を更新し、変更前の座標を返す。編集候補に対して使う。
    pub fn follow_attachments(&mut self) -> Result<Vec<(NodeId, [f64; 3])>, String> {
        let mut pending = BTreeMap::new();
        for c in &self.frame_connections {
            let FrameConnection::Attachment {
                host,
                node,
                position,
                ..
            } = c
            else {
                continue;
            };
            if pending.insert(*node, (*host, position.clone())).is_some() {
                return Err(format!("節点 #{} の取付基準が競合しています", node.0));
            }
        }
        let mut changed = Vec::new();
        while !pending.is_empty() {
            let before = pending.len();
            let keys = pending.keys().copied().collect::<Vec<_>>();
            for n in keys {
                let (host, pos) = &pending[&n];
                if self
                    .element(*host)
                    .is_some_and(|e| e.nodes.iter().any(|id| pending.contains_key(id)))
                {
                    continue;
                }
                let old = self.node(n).ok_or("取付節点がありません")?.coord;
                let next = self.attachment_point(*host, pos, old)?;
                if dist(old, next) > EPS_MM {
                    changed.push((n, old));
                    self.nodes[n.index()].coord = next;
                }
                pending.remove(&n);
            }
            if before == pending.len() {
                return Err("取付位置の参照が循環しています".into());
            }
        }
        self.follow_post_distances()?;
        Ok(changed)
    }

    pub fn post_restraints(&self, id: ElemId) -> Option<[[bool; 6]; 2]> {
        self.frame_connections.iter().find_map(|c| match c {
            FrameConnection::Post { member, restrained } if *member == id => Some(*restrained),
            _ => None,
        })
    }

    /// 建物を変更せずに、入力節点と交差節点を共有する線材の接続関係を返す。
    pub fn frame_topology(&self) -> Result<FrameTopology, String> {
        let mut result = FrameTopology {
            nodes_mm: self.nodes.iter().map(|n| n.coord).collect(),
            ..Default::default()
        };
        let mut cuts: BTreeMap<ElemId, Vec<NodeId>> = BTreeMap::new();
        let mut posts = BTreeSet::new();
        let mut paired = BTreeSet::new();
        let mut pairs = BTreeSet::new();
        let mut attached = BTreeSet::new();
        let mut crossings = Vec::new();
        let mut separate = Vec::new();
        for c in &self.frame_connections {
            match c {
                FrameConnection::Post {
                    member,
                    restrained: [i, j],
                } => {
                    let [a, b] = self.input_line(*member, ElementKind::Beam)?;
                    let e = &self.elements[member.index()];
                    if !posts.insert(*member)
                        || (a[0] - b[0]).hypot(a[1] - b[1]) > EPS_MM
                        || a[2] >= b[2]
                        || e.end_offsets_mm != [[0.; 3]; 2]
                        || e.end_cond != [EndCondition::Fixed; 2]
                        || self
                            .element_section(e)
                            .is_some_and(|s| s.frame_use != Some(FrameSectionUse::Column))
                    {
                        return Err(format!("間柱 #{} は下端から上端へ向かう偏心のない柱とし、材端条件は間柱の接続で指定してください",member.0));
                    }
                    // 曲げの各面で剛体の並進と回転をともに拘束する。両端自由ねじりは独立に処理する。
                    if !(i[0] || j[0])
                        || [(1, 5), (2, 4)]
                            .into_iter()
                            .any(|(v, r)| !(i[v] || j[v]) || !(i[v] && j[v] || i[r] || j[r]))
                    {
                        return Err(format!(
                            "間柱 #{} の端部拘束では剛体移動が残ります",
                            member.0
                        ));
                    }
                }
                FrameConnection::BracePair { members, .. } => {
                    for &m in members {
                        self.input_line(m, ElementKind::Brace)?;
                        if !paired.insert(m) {
                            return Err(format!("ブレース #{} の組が重複しています", m.0));
                        }
                    }
                    let [a, b] = members.map(|m| &self.elements[m.index()].nodes);
                    if a[1] != b[1] || a[0] == b[0] {
                        return Err(
                            "V形・逆V形・K型は異なる始点から同じ取付節点に接続してください".into(),
                        );
                    }
                }
                FrameConnection::Attachment {
                    host,
                    node,
                    position,
                    ..
                } => {
                    if !attached.insert(*node) {
                        return Err(format!("節点 #{} の取付先が重複しています", node.0));
                    }
                    let q = self.node(*node).ok_or("取付節点がありません")?.coord;
                    let requested = self.attachment_point(*host, position, q)?;
                    if dist(q, requested) > EPS_MM || self.interior_fraction(*host, q).is_none() {
                        return Err(format!(
                            "節点 #{} と部材 #{} の取付位置が一致しません",
                            node.0, host.0
                        ));
                    }
                    cuts.entry(*host).or_default().push(*node);
                }
                FrameConnection::Crossing {
                    members,
                    transfer,
                    buckling_restraint,
                } => {
                    let q = self.member_intersection(*members)?;
                    let mut pair = *members;
                    pair.sort();
                    if !pairs.insert(pair) {
                        return Err("同じ組の交差部指定が重複しています".into());
                    }
                    let braces = members.iter().all(|&m| {
                        self.element(m)
                            .is_some_and(|e| e.kind == ElementKind::Brace)
                    });
                    if braces {
                        for &m in members {
                            if !paired.insert(m) {
                                return Err(format!("ブレース #{} の組が重複しています", m.0));
                            }
                        }
                    } else if *buckling_restraint {
                        return Err("交差部の座屈拘束はX形ブレースに指定してください".into());
                    }
                    if !*transfer {
                        separate.push(*members);
                    } else if !braces {
                        crossings.push((*members, q));
                    } else {
                        let id = NodeId(result.nodes_mm.len() as u32);
                        result.nodes_mm.push(q);
                        {
                            let [u, v] = members.map(|m| {
                                let e = &self.elements[m.index()];
                                sub(
                                    self.nodes[e.nodes[1].index()].coord,
                                    self.nodes[e.nodes[0].index()].coord,
                                )
                            });
                            let n = cross(u, v);
                            result
                                .brace_normals
                                .insert(id, scale(n, 1. / dot(n, n).sqrt()));
                        }
                        for &m in members {
                            cuts.entry(m).or_default().push(id)
                        }
                    }
                }
            }
        }
        // 同じ位置でも共通の入力材を持たない組は別節点。明示的な接続だけをたどる。
        let mut points = BTreeMap::<ElemId, Vec<usize>>::new();
        for (i, (members, _)) in crossings.iter().enumerate() {
            for &m in members {
                points.entry(m).or_default().push(i);
            }
        }
        let mut visited = BTreeSet::new();
        for (i, &(_, q)) in crossings.iter().enumerate() {
            if !visited.insert(i) {
                continue;
            }
            let mut members = BTreeSet::new();
            let mut pending = vec![i];
            while let Some(k) = pending.pop() {
                for m in crossings[k].0 {
                    if !members.insert(m) {
                        continue;
                    }
                    for &j in &points[&m] {
                        if dist(q, crossings[j].1) <= EPS_MM && visited.insert(j) {
                            pending.push(j);
                        }
                    }
                }
            }
            if separate
                .iter()
                .any(|pair| pair.iter().all(|m| members.contains(m)))
            {
                return Err("同じ交点に接続と非接続の矛盾があります".into());
            }
            let existing = members
                .iter()
                .filter_map(|m| cuts.get(m))
                .flatten()
                .copied()
                .filter(|n| dist(result.nodes_mm[n.index()], q) <= EPS_MM)
                .collect::<BTreeSet<_>>();
            if existing.len() > 1
                || existing
                    .iter()
                    .any(|id| result.brace_normals.contains_key(id))
            {
                return Err("交差位置に異なる取付節点またはX形ブレースの交差節点があります。接続条件を確認してください".into());
            }
            let node = existing.first().copied().unwrap_or_else(|| {
                let id = NodeId(result.nodes_mm.len() as u32);
                result.nodes_mm.push(q);
                id
            });
            for m in members {
                let ids = cuts.entry(m).or_default();
                if !ids.contains(&node) {
                    ids.push(node);
                }
            }
        }
        let mut attachments: BTreeMap<ElemId, Vec<(usize, [f64; 2])>> = BTreeMap::new();
        for row in self.wall_layouts.iter().filter(|row| row.divided()) {
            let plate = self.wall_plate(row.id).ok_or("壁版がありません")?;
            let g = self.wall_diagram(plate)?;
            let region = self
                .wall_plate_assignment_region(row.id)
                .ok_or("壁の割当先がありません")?;
            for side in 0..4 {
                let intervals = g
                    .parts
                    .iter()
                    .flat_map(|p| g.contacts_mm(p, side))
                    .collect::<Vec<_>>();
                if intervals.is_empty() {
                    continue;
                }
                let edge = region.boundary[g.boundary_indices[side]];
                let SupportMemberId::Primary(id) = edge.support else {
                    return Err(format!(
                        "壁版 #{} の分割壁は柱・大梁へ取り付けてください",
                        row.id.0
                    ));
                };
                let [a, b] = self.input_line(id, ElementKind::Beam)?;
                let e = self.element(id).ok_or("取付部材がありません")?;
                let axes = crate::geom::vec3::local_frame_axes(a, b, e.local_axis.ref_vector)?;
                let direction = if side < 2 {
                    [g.normal[1], -g.normal[0], 0.]
                } else {
                    [0., 0., 1.]
                };
                let plane = (0..2)
                    .find(|&k| dot(axes[1 + k], direction).abs() > 1. - 1e-10)
                    .ok_or_else(|| {
                        format!("部材 #{} の局所軸が分割壁の面内方向と一致しません", id.0)
                    })?;
                if side >= 2
                    && plane == 0
                    && g.offset_mm == 0.
                    && intervals == [[0., g.width_mm]]
                    && (dist(a, b) - g.width_mm).abs() < EPS_MM
                    && e.end_offsets_mm == [[0.; 3]; 2]
                    && self.element_section(e).is_some_and(|s| {
                        matches!(
                            s.shape,
                            Some(crate::section_shape::SectionShape::RcBeamRect { .. })
                        )
                    })
                {
                    if let Some(part) = g.parts.iter().find(|p| {
                        p.connected[side] && p.connected.iter().filter(|&&x| x).count() == 1
                    }) {
                        let height_mm = part
                            .cells_mm
                            .iter()
                            .map(|&[_, z, _, t]| if side == 2 { t } else { g.height_mm - z })
                            .fold(0., f64::max);
                        if (height_mm * g.width_mm - part.area_mm2).abs() < EPS_MM {
                            result.full_strips_mm.entry(id).or_default()[side - 2] = height_mm;
                        }
                    }
                }
                let base = g.corners[[0, 1, 0, 3][side]];
                let base = sub(base, scale(g.normal, g.offset_mm));
                let along = if side < 2 {
                    [0., 0., 1.]
                } else {
                    [g.normal[1], -g.normal[0], 0.]
                };
                for span in intervals {
                    let mut range = span.map(|v| dot(sub(add(base, scale(along, v)), a), axes[0]));
                    range.sort_by(f64::total_cmp);
                    attachments.entry(id).or_default().push((plane, range));
                    for x in range {
                        if x <= EPS_MM || x >= dist(a, b) - EPS_MM {
                            continue;
                        }
                        let q = add(a, scale(axes[0], x));
                        let ids = cuts.entry(id).or_default();
                        if ids
                            .iter()
                            .any(|n| dist(result.nodes_mm[n.index()], q) <= EPS_MM)
                        {
                            continue;
                        }
                        ids.push(NodeId(result.nodes_mm.len() as u32));
                        result.nodes_mm.push(q);
                    }
                }
            }
        }
        result
            .full_strips_mm
            .retain(|id, h| attachments[id].len() == h.iter().filter(|&&v| v > 0.).count());
        for e in &self.elements {
            if !matches!(e.kind, ElementKind::Beam | ElementKind::Brace) || e.nodes.len() != 2 {
                continue;
            }
            let [i, j] = [e.nodes[0], e.nodes[1]];
            let a = self.node(i).ok_or("始端節点がありません")?.coord;
            let mut ids = cuts.remove(&e.id).unwrap_or_default();
            ids.push(i);
            ids.push(j);
            let at = |n: NodeId| {
                result
                    .nodes_mm
                    .get(n.index())
                    .map(|&p| dist(a, p))
                    .unwrap_or(f64::NAN)
            };
            ids.sort_by(|&l, &r| at(l).total_cmp(&at(r)));
            let mut parts = Vec::new();
            for span in ids.windows(2) {
                let [first, last] = [span[0], span[1]];
                let range_mm = [at(first), at(last)];
                if !range_mm[1].is_finite() || range_mm[1] - range_mm[0] <= EPS_MM {
                    return Err(format!(
                        "部材 #{} に重複した分割点または零長の区間があります",
                        e.id.0
                    ));
                }
                parts.push(FrameSegment {
                    member: e.id,
                    nodes: [first, last],
                    range_mm,
                    original_ends: [first == i, last == j],
                    wall_planes: std::array::from_fn(|k| {
                        attachments.get(&e.id).is_some_and(|rows| {
                            rows.iter().any(|&(p, [a, b])| {
                                p == k && a <= range_mm[0] + EPS_MM && b >= range_mm[1] - EPS_MM
                            })
                        })
                    }),
                });
            }
            result.segments.insert(e.id, parts);
        }
        Ok(result)
    }

    pub fn validate_frame_connections(&self) -> Result<(), String> {
        self.validate_post_distances()?;
        self.resolve_girder_profiles()?;
        if self.frame_connections.is_empty() {
            return Ok(());
        }
        self.frame_topology().map(|_| ())
    }

    /// 分割区間を従来の独立部材として計算すると荷重・材端条件・検定長が変わるため止める。
    pub fn check_frame_analysis(&self) -> Result<(), String> {
        if !self.elastic_members.is_empty() {
            return Err(
                "個別の回転条件・剛性倍率は区間対応の線形応力解析を使用してください".into(),
            );
        }
        if self.has_column_base_springs() {
            return Err("柱脚ばねを含む場合は区間対応の線形応力解析を使用してください".into());
        }
        self.check_wall_layout_analysis()?;
        if self.needs_wall_segments() {
            return Err("分割壁・偏心壁は区間対応の線形応力解析を使用してください".into());
        }
        if !self.edge_slabs.is_empty() {
            return Err(
                "張出し床板を含む場合は新UIの区間対応の線形応力解析を使用してください".into(),
            );
        }
        self.check_girder_profiles_for_analysis()?;
        if self.frame_connections.is_empty() {
            return Ok(());
        }
        let topology = self.linear_frame_topology()?;
        if self
            .frame_connections
            .iter()
            .any(|c| matches!(c, FrameConnection::Post { .. }))
        {
            return Err("間柱の材端拘束には区間対応の線形応力解析を使用してください".into());
        }
        if topology.segments.values().any(|parts| parts.len() > 1) {
            return Err("中間節点を含むモデルは一本単位の検定・非線形応答が未検証です。区間対応の線形応力解析を使用してください".into());
        }
        Ok(())
    }

    /// 線形解析で共有する節点と区間。座屈拘束の指定は弾性剛性を変更しない。
    pub fn linear_frame_topology(&self) -> Result<FrameTopology, String> {
        let inspection = self.inspect_frame();
        inspection.linear_status?;
        inspection.topology
    }

    /// 解析できない場合も、生成できた区間と競合する全ての壁を確認できる。
    pub fn inspect_frame(&self) -> FrameInspection<'_> {
        let layout = self.check_wall_layout_analysis();
        let profiles = self.resolve_girder_profiles();
        let topology = self.frame_topology();
        let conflicts = match &topology {
            Ok(parts) => self.frame_wall_conflicts(parts),
            Err(_) => Ok(Vec::new()),
        };
        let linear_status = layout.and_then(|()| {
            profiles.as_ref().map_err(Clone::clone)?;
            self.check_strip_factors(topology.as_ref().map_err(Clone::clone)?)?;
            if let Some(problem) = conflicts.as_ref().map_err(Clone::clone)?.first() {
                return Err(problem.to_string());
            }
            Ok(())
        });
        FrameInspection {
            input: self,
            topology,
            conflicts: conflicts.unwrap_or_default(),
            profiles: profiles.unwrap_or_default(),
            linear_status,
        }
    }

    fn check_strip_factors(&self, topology: &FrameTopology) -> Result<(), String> {
        if self.stress_cfg.rc_frame_stiffness.slit != SlitStiffness::WeightOnly {
            for (&id, segments) in &topology.segments {
                for (plane, axis) in ["y", "z"].into_iter().enumerate() {
                    if segments.iter().any(|s| s.wall_planes[plane])
                        && !(plane == 0
                            && topology.full_strips_mm.contains_key(&id)
                            && self.slit_factors(id)[plane].is_none())
                        && self.slit_factors(id)[plane]
                            .is_none_or(|v| v.iter().any(|x| !x.is_finite() || *x <= 0.))
                    {
                        return Err(format!("開口際・直接配置の分割壁　部材 #{} 局所{axis}方向のEI・GA倍率に正の有限値を指定してください",id.0));
                    }
                }
            }
        }
        Ok(())
    }

    /// 現在の入力から生成した区間について、耐震壁を要素化できない全ての取付位置を返す。
    pub fn frame_wall_conflicts(
        &self,
        topology: &FrameTopology,
    ) -> Result<Vec<FrameWallConflict>, String> {
        let mut conflicts = Vec::new();
        if self.wall_plates.is_empty()
            || !self.wall_layouts.iter().any(WallLayout::divided)
                && self.frame_connections.iter().all(|c| {
                    matches!(
                        c,
                        FrameConnection::Crossing {
                            transfer: false,
                            buckling_restraint: false,
                            ..
                        }
                    )
                })
        {
            return Ok(conflicts);
        }
        // 入力直後は壁版の割当だけがあり、壁領域の所属は準備計算前のことがある。
        let mut work;
        let source = if !self.wall_plates.is_empty() && self.generated_wall_origins.is_empty() {
            work = self.clone();
            crate::wall_region_rebuild::rebuild_wall_regions(&mut work);
            &work
        } else {
            self
        };
        let (expanded, index) = crate::wall_expand::with_wall_index(source);
        let seismic = index
            .iter()
            .flat_map(|idx| {
                idx.generated_elem_ids().filter_map(|id| {
                    let e = expanded.element(id)?;
                    if wall_is_seismic(e, &expanded) {
                        idx.plate_of(id)
                    } else {
                        None
                    }
                })
            })
            .collect::<BTreeSet<_>>();
        let mut boundaries = BTreeMap::<[NodeId; 2], Vec<_>>::new();
        for w in self.wall_plates.iter().filter(|w| seismic.contains(&w.id)) {
            if let Some(ns) = w.boundary_nodes(self) {
                for i in 0..ns.len() {
                    let mut edge = [ns[i], ns[(i + 1) % ns.len()]];
                    edge.sort();
                    boundaries.entry(edge).or_default().push(w.id);
                }
            }
        }
        if boundaries.is_empty() {
            return Ok(conflicts);
        }
        let mut connected = BTreeMap::<NodeId, BTreeSet<ElemId>>::new();
        for (&id, spans) in &topology.segments {
            for node in spans.iter().flat_map(|s| s.nodes) {
                connected.entry(node).or_default().insert(id);
            }
        }
        for (&host, parts) in &topology.segments {
            if parts.len() < 2 {
                continue;
            }
            let e = self.element(host).ok_or("取付先がありません")?;
            let mut edge = [e.nodes[0], e.nodes[1]];
            edge.sort();
            for &wall in boundaries.get(&edge).into_iter().flatten() {
                for part in &parts[..parts.len() - 1] {
                    let node = part.nodes[1];
                    let sources = connected[&node]
                        .iter()
                        .copied()
                        .filter(|&id| id != host)
                        .collect();
                    conflicts.push(FrameWallConflict {
                        wall,
                        host,
                        node,
                        at_mm: part.range_mm[1],
                        sources,
                    });
                }
            }
        }
        Ok(conflicts)
    }
}

#[derive(Clone, Debug)]
pub struct FrameWallConflict {
    pub wall: crate::ids::WallPlateId,
    pub host: ElemId,
    pub node: NodeId,
    pub at_mm: f64,
    pub sources: Vec<ElemId>,
}
impl std::fmt::Display for FrameWallConflict {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let sources = self
            .sources
            .iter()
            .map(|id| format!("#{}", id.0))
            .collect::<Vec<_>>()
            .join("・");
        let reason = if sources.is_empty() {
            "取付条件を確認".to_owned()
        } else {
            format!("取付材 {sources}")
        };
        write!(f,"耐震壁 W{} の周辺部材 #{} に中間節点 #{}（i端から {:.1} mm、{}）があり、四隅の壁エレメントに接続できません",self.wall.0,self.host.0,self.node.0,self.at_mm,reason)
    }
}
