//! 作図関係と取付節点を同じ依存順で解決する。
use super::*;
use crate::geom::vec3::{add, cross, dist, dot, lerp, scale, sub, unit};
use std::collections::{BTreeMap, BTreeSet};

type Point = [f64; 3];
use super::frame_connections::EPS_MM;

/// 座標の再生成条件。等間隔は両端を含む順序、方向は固定端から移動端への向き。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum LayoutRule {
    Absolute {
        node: NodeId,
        point_mm: Point,
    },
    Axes {
        node: NodeId,
        offsets_mm: Vec<(String, f64)>,
    },
    Relative {
        node: NodeId,
        base: NodeId,
        offset_mm: Point,
    },
    Span {
        node: NodeId,
        ends: [NodeId; 2],
        position: AttachmentPosition,
    },
    Equal {
        nodes: Vec<NodeId>,
    },
    Direction {
        reference: ElemId,
        target: ElemId,
        move_i: bool,
        normal: Option<Point>,
        signed_length_mm: f64,
    },
}

impl LayoutRule {
    /// 節点の現在位置から、指定した通りごとの離れ \[mm\] を記録する。
    pub fn hold_axes(m: &Model, node: NodeId, names: &[&str]) -> Result<Self, String> {
        let q = m.node(node).ok_or("節点番号を確認してください")?.coord;
        let offsets_mm = names
            .iter()
            .map(|name| m.axis_offset_mm(name, q).map(|d| (name.to_string(), d)))
            .collect::<Result<Vec<_>, _>>()?;
        m.on_axes(q, &offsets_mm)?;
        Ok(Self::Axes { node, offsets_mm })
    }

    pub(super) fn visit_nodes(&mut self, mut f: impl FnMut(&mut NodeId)) {
        match self {
            Self::Absolute { node, .. } | Self::Axes { node, .. } => f(node),
            Self::Relative { node, base, .. } => {
                f(node);
                f(base);
            }
            Self::Span { node, ends, .. } => {
                f(node);
                ends.iter_mut().for_each(f);
            }
            Self::Equal { nodes } => nodes.iter_mut().for_each(f),
            Self::Direction { .. } => {}
        }
    }
    pub fn references_node(&self, id: NodeId) -> bool {
        match self {
            Self::Absolute { node, .. } | Self::Axes { node, .. } => id == *node,
            Self::Relative { node, base, .. } => id == *node || id == *base,
            Self::Span { node, ends, .. } => id == *node || ends.contains(&id),
            Self::Equal { nodes } => nodes.contains(&id),
            Self::Direction { .. } => false,
        }
    }
    pub fn targets(&self, m: &Model) -> Result<Vec<NodeId>, String> {
        Ok(match self {
            Self::Absolute { node, .. }
            | Self::Axes { node, .. }
            | Self::Relative { node, .. }
            | Self::Span { node, .. } => vec![*node],
            Self::Equal { nodes } => {
                if nodes.len() < 3 || nodes.iter().collect::<BTreeSet<_>>().len() != nodes.len() {
                    return Err("等間隔には順に異なる3点以上を指定してください".into());
                }
                nodes[1..nodes.len() - 1].to_vec()
            }
            Self::Direction { target, move_i, .. } => {
                vec![m.layout_line(*target)?[usize::from(!move_i)]]
            }
        })
    }
    /// 法線を省略すると平行。作業平面内の直交では正負を指定できる。
    pub fn direction(
        m: &Model,
        reference: ElemId,
        target: ElemId,
        move_i: bool,
        normal: Option<Point>,
        positive: Option<bool>,
    ) -> Result<Self, String> {
        let [a, b] = m.layout_line(target)?.map(|n| m.nodes[n.index()].coord);
        let v = if move_i { sub(a, b) } else { sub(b, a) };
        let dir = m.layout_direction(reference, normal)?;
        let sign = if positive.unwrap_or(dot(dir, v) >= 0.) {
            1.
        } else {
            -1.
        };
        Ok(Self::Direction {
            reference,
            target,
            move_i,
            normal,
            signed_length_mm: sign * dist(a, b),
        })
    }
}

#[derive(Clone, Copy)]
pub(super) enum Source {
    Attachment(usize),
    Rule(usize, usize),
}

impl Model {
    fn layout_line(&self, id: ElemId) -> Result<[NodeId; 2], String> {
        let err = || format!("作図拘束の部材 #{} を確認してください", id.0);
        let e = self
            .element(id)
            .filter(|e| matches!(e.kind, ElementKind::Beam | ElementKind::Brace))
            .ok_or_else(err)?;
        let [a, b] = e.nodes[..] else {
            return Err(err());
        };
        if self.node(a).is_none() || self.node(b).is_none() || a == b {
            return Err(err());
        }
        Ok([a, b])
    }
    fn layout_direction(&self, id: ElemId, normal: Option<Point>) -> Result<Point, String> {
        let [a, b] = self.layout_line(id)?.map(|n| self.nodes[n.index()].coord);
        let u = unit(sub(b, a)).ok_or("基準材の長さがありません")?;
        if let Some(n) = normal {
            let n = unit(n).ok_or("作業平面の法線が不正です")?;
            if dot(n, u).abs() > 1e-8 {
                return Err(format!("基準材 #{} を作業平面に平行にしてください", id.0));
            }
            unit(cross(n, u)).ok_or_else(|| "直交方向を決定できません".into())
        } else {
            Ok(u)
        }
    }
    /// 名前が一意で位置を持つ平行芯のグループ番号と通り番号。
    pub fn layout_axis(&self, name: &str) -> Result<(usize, usize), String> {
        let mut hits = self.axes.iter().enumerate().flat_map(|(g, group)| {
            group
                .axes
                .iter()
                .enumerate()
                .filter(move |(_, a)| a.name == name)
                .map(move |(i, _)| (g, i))
        });
        let err = || format!("通り {name} の重複・位置・方向を確認してください");
        let (g, i) = hits.next().ok_or_else(err)?;
        if hits.next().is_some()
            || self.axes[g].kind.offset_dir().is_none()
            || !self.axes[g].axes[i].distance.is_some_and(f64::is_finite)
        {
            return Err(err());
        }
        Ok((g, i))
    }
    /// 指定座標 \[mm\] を通る位置の確定した通りをモデルの順に返す。
    pub fn layout_axes_at(&self, q: Point) -> Vec<&str> {
        self.axes
            .iter()
            .flat_map(|g| {
                let distance = g.kind.distance_of(q[0], q[1]);
                g.axes.iter().filter_map(move |axis| {
                    ((distance? - axis.distance?).abs() <= EPS_MM).then_some(axis.name.as_str())
                })
            })
            .collect()
    }

    pub fn axis_offset_mm(&self, name: &str, q: Point) -> Result<f64, String> {
        let (g, i) = self.layout_axis(name)?;
        let group = &self.axes[g];
        Ok(group.kind.distance_of(q[0], q[1]).unwrap() - group.axes[i].distance.unwrap())
    }
    fn on_axes(&self, old: Point, offsets: &[(String, f64)]) -> Result<Point, String> {
        let equation = |(name, offset): &(String, f64)| -> Result<_, String> {
            let (g, _) = self.layout_axis(name)?;
            Ok((
                self.axes[g].kind.offset_dir().unwrap(),
                offset - self.axis_offset_mm(name, old)?,
            ))
        };
        let [x, y] = match offsets {
            [one] => {
                let ([a, b], d) = equation(one)?;
                [a * d, b * d]
            }
            [one, two] => {
                let ([a, b], d) = equation(one)?;
                let ([c, e], f) = equation(two)?;
                let det = a * e - b * c;
                if det.abs() < 1e-9 {
                    return Err("平行な2通りでは交点を決められません".into());
                }
                [(e * d - b * f) / det, (a * f - c * d) / det]
            }
            _ => return Err("通りは1本または交わる2本を指定してください".into()),
        };
        Ok(add(old, [x, y, 0.]))
    }
    pub(super) fn layout_order(&self) -> Result<Vec<(NodeId, Source)>, String> {
        let mut sources = BTreeMap::new();
        let mut dependents = BTreeMap::<NodeId, Vec<NodeId>>::new();
        let mut add = |node: NodeId, source: Source, parents: &[NodeId]| -> Result<(), String> {
            if self.node(node).is_none() || self.generated_masters.contains(&node) {
                return Err(format!("作図対象の節点 #{} が不正です", node.0));
            }
            if sources.insert(node, (source, parents.to_vec())).is_some() {
                return Err(format!(
                    "節点 #{} の作図拘束・取付基準が競合しています。変更または解除してください",
                    node.0
                ));
            }
            for &p in parents {
                if self.node(p).is_none() || self.generated_masters.contains(&p) {
                    return Err(format!("基準節点 #{} が不正です", p.0));
                }
                dependents.entry(p).or_default().push(node);
            }
            Ok(())
        };
        for (i, c) in self.frame_connections.iter().enumerate() {
            if let FrameConnection::Attachment { node, host, .. } = c {
                add(*node, Source::Attachment(i), &self.layout_line(*host)?)?
            }
        }
        for (i, r) in self.layout_rules.iter().enumerate() {
            let targets = r.targets(self)?;
            let parents = match r {
                LayoutRule::Direction {
                    reference,
                    target,
                    move_i,
                    ..
                } => {
                    let [a, b] = self.layout_line(*reference)?;
                    vec![a, b, self.layout_line(*target)?[usize::from(*move_i)]]
                }
                LayoutRule::Equal { nodes } => vec![nodes[0], nodes[nodes.len() - 1]],
                LayoutRule::Span { ends, .. } => ends.to_vec(),
                LayoutRule::Relative { base, .. } => vec![*base],
                _ => vec![],
            };
            for (k, n) in targets.into_iter().enumerate() {
                add(n, Source::Rule(i, k), &parents)?
            }
        }
        let mut degree: BTreeMap<_, _> = sources
            .iter()
            .map(|(&n, (_, parents))| {
                (
                    n,
                    parents.iter().filter(|p| sources.contains_key(p)).count(),
                )
            })
            .collect();
        let mut ready: Vec<_> = degree
            .iter()
            .filter_map(|(&n, &d)| (d == 0).then_some(n))
            .collect();
        let mut order = vec![];
        while let Some(n) = ready.pop() {
            order.push((n, sources[&n].0));
            for child in dependents.get(&n).into_iter().flatten() {
                let d = degree.get_mut(child).unwrap();
                *d -= 1;
                if *d == 0 {
                    ready.push(*child)
                }
            }
        }
        if let Some((n, _)) = degree.iter().find(|(_, d)| **d > 0) {
            return Err(format!(
                "節点 #{} の作図拘束・取付位置の参照が循環しています",
                n.0
            ));
        }
        Ok(order)
    }
    fn layout_point(&self, n: NodeId, source: Source) -> Result<Point, String> {
        let point = |id: NodeId| self.nodes[id.index()].coord;
        let old = point(n);
        let (i, k) = match source {
            Source::Attachment(j) => {
                let FrameConnection::Attachment { host, position, .. } = &self.frame_connections[j]
                else {
                    unreachable!()
                };
                return self.attachment_point(*host, position, old);
            }
            Source::Rule(i, k) => (i, k),
        };
        match &self.layout_rules[i] {
            LayoutRule::Absolute { point_mm, .. } => Ok(*point_mm),
            LayoutRule::Axes { offsets_mm, .. } => self.on_axes(old, offsets_mm),
            LayoutRule::Relative {
                base, offset_mm, ..
            } => Ok(add(point(*base), *offset_mm)),
            LayoutRule::Equal { nodes } => {
                let a = point(nodes[0]);
                let b = point(nodes[nodes.len() - 1]);
                if dist(a, b) <= EPS_MM {
                    return Err("等間隔の両端が重なっています".into());
                }
                Ok(lerp(a, b, (k + 1) as f64 / (nodes.len() - 1) as f64))
            }
            LayoutRule::Span { ends, position, .. } => {
                let [a, b] = ends.map(point);
                let l = dist(a, b);
                let t = position
                    .span_fraction(l)
                    .ok_or("距離または比率を指定してください")?;
                if !t.is_finite() || l * t <= EPS_MM || l * (1. - t) <= EPS_MM {
                    return Err("基準区間の内側に収まりません".into());
                }
                Ok(lerp(a, b, t))
            }
            LayoutRule::Direction {
                reference,
                target,
                move_i,
                normal,
                signed_length_mm,
            } => {
                if signed_length_mm.abs() <= EPS_MM {
                    return Err("対象材の長さがありません".into());
                }
                let base = point(self.layout_line(*target)?[usize::from(*move_i)]);
                Ok(add(
                    base,
                    scale(
                        self.layout_direction(*reference, *normal)?,
                        *signed_length_mm,
                    ),
                ))
            }
        }
    }
    pub(super) fn validate_layout(&self) -> Result<(), String> {
        if self.layout_rules.is_empty() {
            return Ok(());
        }
        for (n, src) in self.layout_order()? {
            let p = self
                .layout_point(n, src)
                .map_err(|e| format!("節点 #{}　{e}", n.0))?;
            let delta = dist(p, self.nodes[n.index()].coord);
            if !delta.is_finite() || delta > EPS_MM {
                return Err(format!(
                    "節点 #{} の作図拘束と座標が一致しません。再生成してください",
                    n.0
                ));
            }
        }
        Ok(())
    }
    /// 作図拘束と取付位置を依存順に更新し、変更前の節点座標 \[mm\] を返す。破棄可能な編集候補用。
    pub fn follow_attachments(&mut self) -> Result<Vec<(NodeId, Point)>, String> {
        let mut changed = vec![];
        for (n, src) in self.layout_order()? {
            let p = self
                .layout_point(n, src)
                .map_err(|e| format!("節点 #{}　{e}", n.0))?;
            let old = self.nodes[n.index()].coord;
            if !p.into_iter().all(f64::is_finite) {
                return Err(format!("節点 #{} の作図位置が不正です", n.0));
            }
            if dist(p, old) > EPS_MM {
                changed.push((n, old));
                self.nodes[n.index()].coord = p;
            }
        }
        self.follow_post_distances()?;
        Ok(changed)
    }
}
