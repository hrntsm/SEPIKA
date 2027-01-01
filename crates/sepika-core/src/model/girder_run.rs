use super::*;
use crate::geom::vec3::{dist, dot, norm, sub};
use std::collections::{BTreeMap, BTreeSet};

/// i端からj端の順に並べた大梁。軸圧縮座屈長さ \[mm\] は強軸・弱軸の順、None は全長。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GirderRun {
    pub members: Vec<ElemId>,
    pub buckling_mm: [Option<f64>; 2],
}

impl GirderRun {
    pub fn outer_ends(&self, id: ElemId) -> [bool; 2] {
        [
            self.members.first() == Some(&id),
            self.members.last() == Some(&id),
        ]
    }

    pub fn length_mm(&self, m: &Model) -> f64 {
        self.members
            .iter()
            .filter_map(|&id| m.element(id))
            .map(|e| m.member_length(e))
            .sum()
    }

    pub fn node_span_mm(&self, m: &Model) -> Option<f64> {
        let a = m.element(*self.members.first()?)?.nodes.first()?;
        let b = m.element(*self.members.last()?)?.nodes.last()?;
        Some(dist(m.node(*a)?.coord, m.node(*b)?.coord))
    }
}

impl Model {
    pub fn girder_run(&self, id: ElemId) -> Option<&GirderRun> {
        self.girder_runs.iter().find(|r| r.members.contains(&id))
    }

    /// 選択順によらず、同じ向きに連続する大梁をi端から並べる。
    pub fn order_girders(&self, ids: &[ElemId]) -> Result<Vec<ElemId>, String> {
        if ids.len() < 2 {
            return Err("一本材にする大梁を2本以上選択してください".into());
        }
        let mut starts = BTreeMap::new();
        let mut ends = BTreeSet::new();
        for &id in ids {
            let e = self
                .element(id)
                .filter(|_| self.is_girder(id))
                .ok_or_else(|| format!("#{} は断面を割り当てた大梁ではありません", id.0))?;
            let [i, j] = e.nodes[..] else {
                return Err("大梁の両端が不明です".into());
            };
            if starts.insert(i, (id, j)).is_some() || !ends.insert(j) {
                return Err("大梁の分岐・重複またはi端とj端の向きを確認してください".into());
            }
        }
        let mut node = *starts
            .keys()
            .find(|i| !ends.contains(i))
            .ok_or("閉じた範囲は一本材にできません")?;
        let mut ordered = Vec::new();
        while let Some((id, j)) = starts.remove(&node) {
            ordered.push(id);
            node = j;
        }
        if !starts.is_empty() {
            return Err("同じ向きで節点を共有する連続した大梁を選択してください".into());
        }
        Ok(ordered)
    }

    pub fn validate_girder_runs(&self) -> Result<(), String> {
        if self.girder_runs.is_empty() {
            return Ok(());
        }
        let mut seen = BTreeSet::new();
        let stories = self.node_stories();
        for r in &self.girder_runs {
            if self.order_girders(&r.members)? != r.members {
                return Err("一本材の部材順が接続と一致しません".into());
            }
            if r.buckling_mm
                .iter()
                .flatten()
                .any(|v| !v.is_finite() || *v <= 0.)
            {
                return Err("一本材の軸圧縮座屈長さは正の有限値を指定してください".into());
            }
            let first = &self.elements[r.members[0].index()];
            let story = self
                .input_member_story(first, &stories)
                .ok_or("一本材の所属階が不明です")?;
            let mut previous = None;
            let mut direction = None;
            for &id in &r.members {
                if !seen.insert(id) {
                    return Err(format!("#{} は複数の一本材に含まれています", id.0));
                }
                let e = &self.elements[id.index()];
                if self.input_member_story(e, &stories) != Some(story) || e.section != first.section
                {
                    return Err(format!(
                        "#{} の階・梁符号・中央断面が一致しません。先に割当をそろえてください",
                        id.0
                    ));
                }
                let [a, b] = self
                    .primary_frame_axis_end_positions(e)?
                    .ok_or("大梁の実材軸が不明です")?;
                let axis = sub(b, a);
                if norm(axis) <= 1e-6 || e.local_axis.ref_vector != first.local_axis.ref_vector {
                    return Err("一本材の長さと局所軸の向きを確認してください".into());
                }
                if let Some(d) = direction {
                    if dot(axis, d) <= 0.
                        || norm(crate::geom::vec3::cross(axis, d)) > 1e-6 * norm(d)
                    {
                        return Err("一直線で同じ向きの大梁を選択してください".into());
                    }
                } else {
                    direction = Some(axis)
                }
                if let Some(end) = previous {
                    let node = e.nodes[0];
                    if dist(end, a) > 1e-6 {
                        return Err("中間節点で実材軸が連続しません".into());
                    }
                    let vertical = self.elements.iter().any(|c| {
                        if c.kind != ElementKind::Beam || !c.nodes.contains(&node) {
                            return false;
                        }
                        let [i, j] = c.nodes[..] else { return false };
                        self.node(i)
                            .zip(self.node(j))
                            .is_some_and(|(n, p)| crate::geom::is_vertical_pair(n.coord, p.coord))
                    });
                    if vertical || self.connected_column_other_nodes(node).next().is_some() {
                        return Err(format!(
                            "節点 #{} に柱があります。柱の両側は別の梁です",
                            node.0
                        ));
                    }
                }
                previous = Some(b);
                for (side, outer) in r.outer_ends(id).into_iter().enumerate() {
                    if !outer
                        && (0..3).any(|axis| {
                            self.rotation_condition(e, side, axis) != EndCondition::Fixed
                        })
                    {
                        return Err(format!("#{} の内側に回転解放またはばねがあります", id.0));
                    }
                }
            }
        }
        Ok(())
    }
}
