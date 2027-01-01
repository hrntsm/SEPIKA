//! 支持部材の材軸・取付き位置・境界の座標解決。

use super::*;
use crate::geom::vec3;
use std::collections::HashMap;

type AxisMm = ([f64; 3], [f64; 3]);

pub(super) fn closed_in_xy(segments_mm: &[AxisMm]) -> bool {
    let tol_mm = crate::geom::MEMBER_AXIS_TOL_MM;
    !segments_mm.is_empty()
        && segments_mm.iter().enumerate().all(|(i, (_, end))| {
            let next = segments_mm[(i + 1) % segments_mm.len()].0;
            (next[0] - end[0]).abs() <= tol_mm && (next[1] - end[1]).abs() <= tol_mm
        })
}

pub(super) struct SupportAxes<'a> {
    model: &'a Model,
    secondary: HashMap<SecondaryMemberId, Option<AxisMm>>,
}

impl<'a> SupportAxes<'a> {
    pub(super) fn new(model: &'a Model) -> Self {
        Self {
            model,
            secondary: HashMap::new(),
        }
    }

    pub(super) fn axis(&mut self, support: SupportMemberId) -> Option<AxisMm> {
        match support {
            SupportMemberId::Primary(id) => {
                let e = self.model.element(id)?;
                e.validate_frame_node_count().ok()?;
                if e.nodes.len() < 2 {
                    return None;
                }
                let a = self.model.node(*e.nodes.first()?)?.coord;
                let b = self.model.node(*e.nodes.last()?)?.coord;
                Some((a, b))
            }
            SupportMemberId::Secondary(id) => {
                if let Some(&axis) = self.secondary.get(&id) {
                    return axis;
                }
                let member = self.model.secondary_member(id)?;
                // 解決途中の ID に戻る経路は循環。別経路から解決済みの ID に達するのは許す。
                self.secondary.insert(id, None);
                let axis = self.end_points(member)?;
                self.secondary.insert(id, Some(axis));
                Some(axis)
            }
        }
    }

    fn anchor_point(&mut self, anchor: SecondaryMemberAnchor) -> Option<[f64; 3]> {
        let (a, b) = self.axis(anchor.support)?;
        Some(vec3::lerp(a, b, anchor.position))
    }

    pub(super) fn end_points(&mut self, sm: &SecondaryMember) -> Option<AxisMm> {
        match sm.ends {
            SecondaryMemberEnds::Supported([a, b]) => {
                Some((self.anchor_point(a)?, self.anchor_point(b)?))
            }
            SecondaryMemberEnds::Cantilever {
                support,
                free_end_vector,
            } => {
                let p = self.anchor_point(support)?;
                let q = self
                    .model
                    .cantilever_free_point(sm.kind, p, free_end_vector)?;
                Some((p, q))
            }
            SecondaryMemberEnds::Detached([p0, p1]) => Some((p0, p1)),
        }
    }

    pub(super) fn boundary_segments(
        &mut self,
        boundary: &[SupportBoundary],
    ) -> Option<Vec<AxisMm>> {
        boundary
            .iter()
            .map(|edge| {
                let (a, b) = self.axis(edge.support)?;
                let at = |t| vec3::lerp(a, b, t);
                Some((at(edge.span[0]), at(edge.span[1])))
            })
            .collect()
    }

    pub(super) fn member_axis(
        &mut self,
        sm: &SecondaryMember,
    ) -> Option<([f64; 3], [f64; 3], f64)> {
        let (a, b) = self.end_points(sm)?;
        let len_mm = vec3::dist(a, b);
        (len_mm > vec3::ZERO_TOL).then_some((a, b, len_mm))
    }
}

impl Model {
    /// 支持部材の材軸を `(始端座標, 終端座標)` `[mm]` で返す。
    /// 片持ち小梁・間柱は、支持端と自由端ベクトルを解決できれば `(支持端座標, 自由端座標)` を返す。
    /// 支持部材・アンカー・必要な構面方向が解決できない場合や、支持参照が循環する場合は `None`。
    pub fn support_member_axis(&self, id: SupportMemberId) -> Option<([f64; 3], [f64; 3])> {
        SupportAxes::new(self).axis(id)
    }

    /// アンカーが指す支持部材材軸上の点 `[mm]` を返す。支持部材が引けない場合は `None`。
    pub fn anchor_point(&self, anchor: SecondaryMemberAnchor) -> Option<[f64; 3]> {
        SupportAxes::new(self).anchor_point(anchor)
    }

    /// 二次部材の両端座標 `[mm]` を端番号順に返す。片持ちは支持端（0）と自由端（1）。
    /// 支持端アンカーや片持ち自由端の構面が解決できなければ `None`。
    pub fn secondary_member_end_points(
        &self,
        sm: &SecondaryMember,
    ) -> Option<([f64; 3], [f64; 3])> {
        SupportAxes::new(self).end_points(sm)
    }

    /// 二次部材の材軸 `(始端座標, 終端座標, 材軸長さ)` `[mm]`。解決できない端や縮退した材軸は `None`。
    pub fn secondary_member_axis(&self, sm: &SecondaryMember) -> Option<([f64; 3], [f64; 3], f64)> {
        SupportAxes::new(self).member_axis(sm)
    }

    /// 支持部材の両端に一致するモデル節点を返す。対応する節点が無ければ `None`。
    pub fn support_member_nodes(&self, id: SupportMemberId) -> Option<[NodeId; 2]> {
        let (a, b) = self.support_member_axis(id)?;
        Some([
            self.node_at_boundary_point(a)?,
            self.node_at_boundary_point(b)?,
        ])
    }

    /// 支持境界の各辺を辺順の `(始点, 終点)` \[mm\] に変換する。支持部材を解決できない場合は `None`。
    /// 辺どうしの接続と区間の範囲は呼出側で検査する。
    pub fn support_boundary_segments(
        &self,
        boundary: &[SupportBoundary],
    ) -> Option<Vec<([f64; 3], [f64; 3])>> {
        SupportAxes::new(self).boundary_segments(boundary)
    }
}
