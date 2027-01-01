use super::*;
use crate::geom::vec3::{add, dist, dot, scale, sub};
use std::collections::{BTreeMap, BTreeSet};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EndCandidate {
    pub source: ElemId,
    pub node: NodeId,
    pub host: ElemId,
    pub old_mm: [f64; 3],
    pub new_mm: [f64; 3],
    pub ratio: f64,
    pub exclusion: Option<&'static str>,
}

#[derive(Default)]
pub struct ConnectionReview {
    pub ends: Vec<EndCandidate>,
    pub intersections: Vec<[ElemId; 2]>,
    pub duplicates: Vec<[ElemId; 2]>,
}

struct Line {
    id: ElemId,
    nodes: [NodeId; 2],
    points: [[f64; 3]; 2],
    lo: [f64; 3],
    hi: [f64; 3],
    beam: bool,
}

impl Model {
    /// 入力基準線上の未指定交点と、指定距離 \[mm\] 内の材内への取付候補。位置・接続条件は変更しない。
    pub fn review_connections(
        &self,
        topology: &FrameTopology,
        scope: Option<&BTreeSet<ElemId>>,
        limit_mm: f64,
    ) -> Result<ConnectionReview, String> {
        if !limit_mm.is_finite() || limit_mm < 0. {
            return Err("探索距離を0以上の有限値で指定してください".into());
        }
        let selected = |id| scope.is_none_or(|s| s.contains(&id));
        let mut specified = BTreeSet::new();
        let mut attached = BTreeSet::new();
        for c in &self.frame_connections {
            match c {
                FrameConnection::Crossing { members, .. } => {
                    let mut pair = *members;
                    pair.sort();
                    specified.insert(pair);
                }
                FrameConnection::Attachment { node, host, .. } => {
                    attached.insert((*node, *host));
                }
                _ => (),
            }
        }
        let mut cuts = BTreeMap::<NodeId, Vec<ElemId>>::new();
        for (&host, spans) in &topology.segments {
            for part in spans.iter().skip(1) {
                let node = part.nodes[0];
                attached.insert((node, host));
                let others = cuts.entry(node).or_default();
                for &other in others.iter() {
                    specified.insert([other, host]);
                }
                others.push(host);
            }
        }
        let mut lines = Vec::new();
        for e in &self.elements {
            if !matches!(e.kind, ElementKind::Beam | ElementKind::Brace) {
                continue;
            }
            let [i, j] = e.nodes[..] else {
                return Err(format!("部材 #{} の両端節点を確認してください", e.id.0));
            };
            let [Some(a), Some(b)] = [i, j].map(|n| self.node(n).map(|v| v.coord)) else {
                return Err(format!("部材 #{} の節点参照を確認してください", e.id.0));
            };
            lines.push(Line {
                id: e.id,
                nodes: [i, j],
                points: [a, b],
                lo: std::array::from_fn(|k| a[k].min(b[k])),
                hi: std::array::from_fn(|k| a[k].max(b[k])),
                beam: e.kind == ElementKind::Beam,
            });
        }
        let mut review = ConnectionReview::default();
        let mut by_node = BTreeMap::<NodeId, Vec<EndCandidate>>::new();
        // 基準線の包絡直方体で絞り、実際の距離と交点は三次元で判定する。
        let margin = limit_mm.max(frame_connections::EPS_MM);
        let local = scope.is_some_and(|s| s.len() <= 16);
        if !local {
            lines.sort_by(|a, b| a.lo[0].total_cmp(&b.lo[0]));
        }
        for (index, a) in lines.iter().enumerate() {
            if local && !selected(a.id) {
                continue;
            }
            let rest = if local {
                &lines[..]
            } else {
                &lines[index + 1..]
            };
            for b in rest {
                if !local && b.lo[0] > a.hi[0] + margin {
                    break;
                }
                if (0..3).any(|k| a.lo[k] > b.hi[k] + margin || b.lo[k] > a.hi[k] + margin) {
                    continue;
                }
                if local && a.id >= b.id && selected(b.id) || !selected(a.id) && !selected(b.id) {
                    continue;
                }
                let mut pair = [a.id, b.id];
                pair.sort();
                if a.nodes.iter().all(|n| b.nodes.contains(n)) {
                    review.duplicates.push(pair);
                    continue;
                }
                if a.nodes.iter().any(|n| b.nodes.contains(n)) || specified.contains(&pair) {
                    continue;
                }
                if (a.beam || b.beam) && self.member_intersection(pair).is_ok() {
                    review.intersections.push(pair);
                    continue;
                }
                for (source, host) in [(a, b), (b, a)] {
                    if !host.beam || !selected(source.id) {
                        continue;
                    }
                    let [start, end] = host.points;
                    let v = sub(end, start);
                    for (node, p) in source.nodes.into_iter().zip(source.points) {
                        if attached.contains(&(node, host.id)) {
                            continue;
                        }
                        let t = dot(sub(p, start), v) / dot(v, v);
                        if !(0.0..1.).contains(&t) {
                            continue;
                        }
                        let q = add(start, scale(v, t));
                        if dist(p, q) > limit_mm || self.interior_fraction(host.id, q).is_none() {
                            continue;
                        }
                        by_node.entry(node).or_default().push(EndCandidate {
                            source: source.id,
                            node,
                            host: host.id,
                            old_mm: p,
                            new_mm: q,
                            ratio: t,
                            exclusion: None,
                        });
                    }
                }
            }
        }
        if !by_node.is_empty() {
            let mut refs = vec![0usize; self.nodes.len()];
            self.clone().visit_node_ids(|id| {
                if let Some(n) = refs.get_mut(id.index()) {
                    *n += 1;
                }
            });
            let mut ordered = self.nodes.iter().collect::<Vec<_>>();
            ordered.sort_by(|a, b| a.coord[0].total_cmp(&b.coord[0]));
            for (node, options) in by_node {
                let n = &self.nodes[node.index()];
                let multiple = options.len() > 1;
                for mut item in options {
                    let q = item.new_mm;
                    let first = ordered.partition_point(|p| p.coord[0] < q[0] - 1.);
                    item.exclusion = if refs[node.index()] != 2
                        || n.restraint != crate::dof::Dof6Mask::FREE
                        || n.support_spring.is_some()
                        || n.mass.is_some()
                    {
                        Some("共有・拘束・ばね・荷重などの参照あり")
                    } else if multiple {
                        Some("取付先が複数")
                    } else if ordered[first..]
                        .iter()
                        .take_while(|p| p.coord[0] <= q[0] + 1.)
                        .any(|p| p.id != node && dist(p.coord, q) <= 1.)
                    {
                        Some("移動先に別節点あり")
                    } else {
                        None
                    };
                    review.ends.push(item);
                }
            }
        }
        Ok(review)
    }
}
