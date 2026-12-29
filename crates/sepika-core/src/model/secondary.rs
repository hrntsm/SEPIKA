//! 二次部材（小梁・間柱）。全体解析（剛性行列）には算入しない。

use super::*;

#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum BeamDirection {
    X,
    Y,
    Parallel(SupportMemberId),
    Perpendicular(SupportMemberId),
    Angle(f64),
    Free([f64; 2]),
}

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct BeamLayout {
    pub boundary: Vec<SupportBoundary>,
    pub direction: BeamDirection,
    /// 等分点順。個別解除した位置は None。
    pub slots: Vec<Option<SecondaryMemberId>>,
}

impl BeamLayout {
    pub fn supports(&self) -> impl Iterator<Item = SupportMemberId> + '_ {
        let reference = match self.direction {
            BeamDirection::Parallel(s) | BeamDirection::Perpendicular(s) => Some(s),
            _ => None,
        };
        self.boundary.iter().map(|b| b.support).chain(reference)
    }
}
use crate::geom::same_member_endpoint;

/// 二次部材を新規に配置する親（作業範囲）。
///
/// [`SecondaryParent::Unassigned`] はどの床領域・壁領域にも入れず未割当へ置く。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SecondaryParent {
    Floor(FloorRegionId),
    Wall(WallRegionId),
    Unassigned,
}

impl SecondaryParent {
    pub fn accepts(self, kind: SecondaryMemberKind) -> bool {
        match self {
            SecondaryParent::Floor(_) => kind == SecondaryMemberKind::Beam,
            SecondaryParent::Wall(_) => kind == SecondaryMemberKind::Post,
            SecondaryParent::Unassigned => true,
        }
    }

    /// 点 `p` [mm] が親領域（床領域・壁領域）の内部または境界上にあるか。
    /// 親を持たない [`SecondaryParent::Unassigned`] は常に `true`。
    pub fn contains_point(self, model: &Model, p: [f64; 3]) -> bool {
        match self {
            SecondaryParent::Floor(id) => {
                model.floor_region_contains_point_including_boundary(id, p)
            }
            SecondaryParent::Wall(id) => model.wall_region_contains_point_including_boundary(id, p),
            SecondaryParent::Unassigned => true,
        }
    }

    /// 配置先に選べる支持部材。主架構の有効な 2 節点支持材と、同じ種別の既存二次部材のうち、
    /// 材軸の両端が親領域（作業範囲）の内側または境界上にあるもの。
    pub fn support_candidates(
        self,
        model: &Model,
        kind: SecondaryMemberKind,
    ) -> Vec<SupportMemberId> {
        let mut out = Vec::new();
        for e in &model.elements {
            if e.kind.is_primary_frame_support() && e.nodes.len() == 2 {
                out.push(SupportMemberId::Primary(e.id));
            }
        }
        match kind {
            SecondaryMemberKind::Beam => {
                out.extend(model.beams().map(|sm| SupportMemberId::Secondary(sm.id)));
            }
            SecondaryMemberKind::Post => {
                out.extend(model.posts().map(|sm| SupportMemberId::Secondary(sm.id)));
            }
        }
        out.retain(|support| {
            model.support_member_axis(*support).is_some_and(|(a, b)| {
                self.contains_point(model, a) && self.contains_point(model, b)
            })
        });
        out
    }
}

/// 二次部材の種別。
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub enum SecondaryMemberKind {
    /// 小梁。
    Beam,
    /// 間柱。
    Post,
}

impl SecondaryMemberKind {
    pub fn section_use(self) -> FrameSectionUse {
        match self {
            Self::Beam => FrameSectionUse::Beam,
            Self::Post => FrameSectionUse::Post,
        }
    }
}

/// 二次部材の端部支持条件。
#[derive(
    Clone, Copy, Debug, Default, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize,
)]
pub enum EndSupport {
    /// 主架構または他の二次部材に支持される（既定）。
    #[default]
    Supported,
    /// 自由端。荷重はこの端から出ていかない。
    Free,
}

/// 間柱の取付位置を支持材の i 端または j 端からの距離 [mm] で保持する。
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PostDistance {
    pub from_j: bool,
    pub mm: f64,
}

impl PostDistance {
    /// 支持材の両端のうち全体 X、Y の順で小さい側を距離の基準にする。
    pub fn from_anchor(a: [f64; 3], b: [f64; 3], position: f64) -> Self {
        let from_j = a > b;
        let ratio = if from_j { 1. - position } else { position };
        Self {
            from_j,
            mm: ratio * crate::geom::vec3::dist(a, b),
        }
    }

    pub fn attachment(self) -> AttachmentPosition {
        if self.from_j {
            AttachmentPosition::FromJ(self.mm)
        } else {
            AttachmentPosition::FromI(self.mm)
        }
    }
}

/// 二次部材（小梁・間柱）。全体解析の対象外。
///
/// 実体は床領域（[`super::FloorRegion::secondary_beams`]）または壁領域
/// （[`super::WallRegion::posts`]）が保持する。所属未割当の小梁・間柱だけ
/// [`super::Model::unassigned_beams`] / [`super::Model::unassigned_posts`] に置く。
///
/// 両端は [`SecondaryMemberEnds`] の支持部材アンカーで表し、モデル節点を持たない。
/// 既定の `ends` は生座標が原点の退化した [`SecondaryMemberEnds::Detached`]。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SecondaryMember {
    /// 安定 ID。モデル内の全二次部材で一意。
    pub id: SecondaryMemberId,
    /// 鉛直材の重力荷重を両端へ渡す負担率（[`SecondaryMemberEnds`] の端の順）。既定の `None` は未指定。
    #[serde(default)]
    pub gravity_end_shares: Option<[f64; 2]>,
    /// 小梁の各支持端の取付きを大梁の横補剛から除外するか。未指定は両端を候補にする。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lateral_bracing_exclusions: Option<[bool; 2]>,
    /// 両支持端の距離指定。省略時はアンカーの比率を保持する。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub post_distances: Option<[PostDistance; 2]>,
    pub kind: SecondaryMemberKind,
    /// 両端の支持部材への取付き位置（片持ちは支持端と自由端ベクトル）。
    pub ends: SecondaryMemberEnds,
    /// 断面参照。
    pub section: Option<SectionId>,
    /// 表示名。
    pub name: String,
    /// 基準端からの全体座標XYZ偏心 `[mm]`。i端・j端の順で、各成分は有限値を要する。
    #[serde(deserialize_with = "super::beam_placement::deserialize_end_offsets")]
    pub end_offsets_mm: [[f64; 3]; 2],
    /// 表示断面の参照方向。省略時は小梁が全体Z、間柱が検定入力の強軸方向を用いる。
    /// 力学計算には適用しない。
    #[serde(default)]
    pub display_local_axis: Option<SecondaryDisplayAxis>,
}

/// 可視化専用の断面参照方向と幅向き。力学配置・検定には適用しない。
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SecondaryDisplayAxis {
    pub ref_vector: [f64; 3],
    /// 材軸と参照方向の外積に対して断面幅方向を反転する。
    pub reverse_width: bool,
}

impl Default for SecondaryMember {
    fn default() -> Self {
        Self {
            id: SecondaryMemberId(0),
            end_offsets_mm: [[0.0; 3]; 2],
            display_local_axis: None,
            gravity_end_shares: None,
            post_distances: None,
            lateral_bracing_exclusions: None,
            kind: SecondaryMemberKind::Beam,
            ends: SecondaryMemberEnds::Detached([[0.0; 3]; 2]),
            section: None,
            name: String::new(),
        }
    }
}

impl SecondaryMember {
    /// 端順序を反転した後、偏心・負担率・表示断面を同じ物理端へ対応づける。
    pub fn reverse_end_attributes(&mut self) {
        self.end_offsets_mm.reverse();
        if let Some(distances) = &mut self.post_distances {
            distances.reverse();
        }
        self.gravity_end_shares = self.gravity_end_shares.map(|mut shares| {
            shares.reverse();
            shares
        });
        if let Some(exclusions) = &mut self.lateral_bracing_exclusions {
            exclusions.reverse();
        }
        if let Some(axis) = &mut self.display_local_axis {
            axis.reverse_width = !axis.reverse_width;
        }
    }
    /// 片持ち（片端が自由端）か。
    pub fn is_cantilever(&self) -> bool {
        matches!(self.ends, SecondaryMemberEnds::Cantilever { .. })
    }

    /// 支持部材アンカーへ解決できなかった生座標表現か。
    pub fn is_detached(&self) -> bool {
        matches!(self.ends, SecondaryMemberEnds::Detached(_))
    }
}

/// 点 `p` が線分 `a`–`b` の材軸上（距離 `tol` [mm] 以内）にあり、両端から `tol` を
/// 超えた内法にあるか。
fn point_in_segment_interior(p: [f64; 3], a: [f64; 3], b: [f64; 3], tol: f64) -> bool {
    let Some(projection) = crate::geom::project_to_axis(p, a, b) else {
        return false;
    };
    let len = projection.length_mm;
    let s = projection.fraction * len;
    len > 1.0 && s > tol && s < len - tol && projection.distance_mm <= tol
}

/// 点 `p` が線分 `a`–`b` の材軸上（距離 `tol` [mm] 以内、端点を含む）にあるとき、
/// 材軸位置 `t`（0..1）と材軸からの距離 [mm] を返す。
fn point_on_axis(p: [f64; 3], a: [f64; 3], b: [f64; 3], tol: f64) -> Option<(f64, f64)> {
    let projection = crate::geom::project_to_axis(p, a, b)?;
    let t = projection.fraction;
    (projection.length_mm > 1.0
        && (-1e-9..=1.0 + 1e-9).contains(&t)
        && projection.distance_mm <= tol)
        .then_some((t.clamp(0.0, 1.0), projection.distance_mm))
}

/// [`point_on_axis`] の両端 `tol` を超えた内法だけを返す版。
fn point_on_axis_interior(p: [f64; 3], a: [f64; 3], b: [f64; 3], tol: f64) -> Option<(f64, f64)> {
    let (t, d) = point_on_axis(p, a, b, tol)?;
    let ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let len = (ab[0] * ab[0] + ab[1] * ab[1] + ab[2] * ab[2]).sqrt();
    let s = t * len;
    (s > tol && s < len - tol).then_some((t, d))
}

/// 二次部材小梁の材軸。
#[derive(Clone, Copy, Debug)]
pub struct SecondaryBeamAxis {
    /// 対応する二次部材の安定 ID。
    pub member: SecondaryMemberId,
    /// 材軸始端の座標 `[mm]`。
    pub a: [f64; 3],
    /// 材軸終端の座標 `[mm]`。
    pub b: [f64; 3],
    /// 材軸長さ `[mm]`。
    pub len: f64,
    /// 端部支持条件（`a`→`b` の順）。
    pub end_support: [EndSupport; 2],
    /// 支持部材アンカーへ解決できていない（[`SecondaryMemberEnds::Detached`]）か。
    pub detached: bool,
}

impl SecondaryMemberEnds {
    /// 実際の端部支持条件。片持ちは終端が自由端、支持未解決なら None。
    pub fn resolved_support(&self) -> Option<[EndSupport; 2]> {
        use EndSupport::{Free, Supported};
        match self {
            Self::Supported(_) => Some([Supported, Supported]),
            Self::Cantilever { .. } => Some([Supported, Free]),
            Self::Detached(_) => None,
        }
    }

    /// 片持ちの支持条件は端の入れ替えを許し、支持未解決なら一致しない。
    pub fn matches_support(&self, candidate: [EndSupport; 2]) -> bool {
        self.resolved_support()
            .is_some_and(|ends| candidate == ends || candidate == [ends[1], ends[0]])
    }

    /// 未解決の端も含め、端点の数値と取付き位置だけを検証する。支持部材の存在は問わない。
    pub fn validate_geometry(&self) -> Result<(), &'static str> {
        if self
            .anchors()
            .iter()
            .any(|a| !(0.0..=1.0).contains(&a.position))
        {
            return Err("取付き位置が範囲外");
        }
        match self {
            Self::Supported([a, b]) if a == b => Err("両端が同じ取付き位置"),
            Self::Cantilever {
                free_end_vector, ..
            } if !free_end_vector.iter().all(|v| v.is_finite())
                || *free_end_vector == [0.0, 0.0] =>
            {
                Err("自由端ベクトルが不正")
            }
            Self::Detached(coords) if !coords.iter().flatten().all(|v| v.is_finite()) => {
                Err("端点座標が不正")
            }
            _ => Ok(()),
        }
    }
}

/// 未解決の端は荷重伝達用の既定値として両端支持にする。
fn ends_end_support(ends: &SecondaryMemberEnds) -> [EndSupport; 2] {
    ends.resolved_support()
        .unwrap_or([EndSupport::Supported; 2])
}

impl Model {
    fn post_anchors(
        &self,
        post: &SecondaryMember,
        distances: [PostDistance; 2],
    ) -> Result<[SecondaryMemberAnchor; 2], String> {
        let SecondaryMemberEnds::Supported(mut ends) = post.ends else {
            return Err("間柱の距離指定には上下の支持材が必要です".into());
        };
        if post.kind != SecondaryMemberKind::Post {
            return Err("取付距離は間柱だけに指定できます".into());
        }
        for (anchor, distance) in ends.iter_mut().zip(distances) {
            let (a, b) = self
                .support_member_axis(anchor.support)
                .ok_or("間柱の支持材がありません")?;
            let len_mm = crate::geom::vec3::dist(a, b);
            let ratio = distance.mm / len_mm;
            if !(ratio > 0. && ratio < 1.) {
                return Err(format!(
                    "間柱 #{} の取付距離が支持材の内側に収まりません",
                    post.id.0
                ));
            }
            anchor.position = if distance.from_j { 1. - ratio } else { ratio };
        }
        Ok(ends)
    }

    pub(super) fn validate_post_distances(&self) -> Result<(), String> {
        for post in self.posts().chain(self.beams()) {
            if let Some(distances) = post.post_distances {
                let ends = self.post_anchors(post, distances)?;
                if ends.iter().zip(post.ends.anchors()).any(|(a, b)| {
                    !b.position.is_finite() || (a.position - b.position).abs() > 1e-10
                }) {
                    return Err(format!(
                        "間柱 #{} の取付距離と支持位置が一致しません",
                        post.id.0
                    ));
                }
            }
        }
        Ok(())
    }

    pub(super) fn follow_post_distances(&mut self) -> Result<(), String> {
        let mut updates = std::collections::HashMap::new();
        for post in self.posts() {
            if let Some(distances) = post.post_distances {
                updates.insert(post.id, self.post_anchors(post, distances)?);
            }
        }
        if !updates.is_empty() {
            for post in self
                .unassigned_posts
                .iter_mut()
                .chain(self.wall_regions.iter_mut().flat_map(|r| &mut r.posts))
            {
                if let Some(&ends) = updates.get(&post.id) {
                    post.ends = SecondaryMemberEnds::Supported(ends);
                }
            }
        }
        Ok(())
    }

    /// 表示参照方向を返す。未指定の小梁は全体Z、間柱は検定入力の強軸方向（省略0度）とする。
    pub fn secondary_display_axis(&self, member: &SecondaryMember) -> SecondaryDisplayAxis {
        member.display_local_axis.unwrap_or_else(|| {
            let ref_vector = if member.kind == SecondaryMemberKind::Post {
                let angle = self
                    .post_design_inputs
                    .iter()
                    .find(|input| input.member == member.id)
                    .and_then(|input| input.strong_direction_deg)
                    .unwrap_or(0.0)
                    .to_radians();
                [angle.cos(), angle.sin(), 0.0]
            } else {
                [0.0, 0.0, 1.0]
            };
            SecondaryDisplayAxis {
                ref_vector,
                reverse_width: false,
            }
        })
    }
    /// 点 `p` が主架構の幾何にあるか（要素が接続する節点、または水平大梁の材軸上）。
    fn point_on_primary_geometry(&self, p: [f64; 3]) -> bool {
        if self.nodes.iter().any(|n| {
            same_member_endpoint(n.coord, p)
                && self.elements.iter().any(|e| e.nodes.contains(&n.id))
        }) {
            return true;
        }
        self.elements.iter().any(|e| {
            if !e.kind.is_primary_frame_support() || e.nodes.len() != 2 {
                return false;
            }
            let (Some(a), Some(b)) = (self.node(e.nodes[0]), self.node(e.nodes[1])) else {
                return false;
            };
            point_in_segment_interior(p, a.coord, b.coord, crate::geom::MEMBER_AXIS_TOL_MM)
        })
    }

    /// 二次部材小梁の基準材軸を集める。
    pub fn secondary_beam_axes(&self) -> Vec<SecondaryBeamAxis> {
        let mut out = Vec::new();
        for sm in self.beams() {
            if sm.kind != SecondaryMemberKind::Beam {
                continue;
            }
            let Some((a, b, len)) = self.secondary_member_axis(sm) else {
                continue;
            };
            out.push(SecondaryBeamAxis {
                member: sm.id,
                a,
                b,
                len,
                end_support: ends_end_support(&sm.ends),
                detached: sm.is_detached(),
            });
        }
        out
    }

    /// 二次部材の両端座標 `[mm]` を端番号順に返す。片持ちは支持端（0）と自由端（1）。
    /// 支持端アンカーや片持ち自由端の構面が解決できなければ `None`。
    pub fn secondary_member_end_points(
        &self,
        sm: &SecondaryMember,
    ) -> Option<([f64; 3], [f64; 3])> {
        match sm.ends {
            SecondaryMemberEnds::Supported([a, b]) => {
                Some((self.anchor_point(a)?, self.anchor_point(b)?))
            }
            SecondaryMemberEnds::Cantilever {
                support,
                free_end_vector,
            } => {
                let p = self.anchor_point(support)?;
                let q = self.cantilever_free_point(sm.kind, p, free_end_vector)?;
                Some((p, q))
            }
            SecondaryMemberEnds::Detached([p0, p1]) => Some((p0, p1)),
        }
    }

    /// 片持ち自由端を支持端基準の構面内ベクトル [mm] から 3 次元座標へ解決する。
    ///
    /// 小梁は水平面（全体 XY）、間柱は鉛直構面の局所座標 `(s, z)` を基底とする。
    /// 間柱は鉛直のため `s` 成分は 0 になる（0 でない場合は支持端を通る構面方向を
    /// [`crate::region_gen::wall::wall_planes`] から一意に取れるときに限り解決する）。
    pub(crate) fn cantilever_free_point(
        &self,
        kind: SecondaryMemberKind,
        support: [f64; 3],
        vector: [f64; 2],
    ) -> Option<[f64; 3]> {
        match kind {
            SecondaryMemberKind::Beam => {
                Some([support[0] + vector[0], support[1] + vector[1], support[2]])
            }
            SecondaryMemberKind::Post => {
                if vector[0].abs() <= crate::geom::MEMBER_AXIS_TOL_MM {
                    Some([support[0], support[1], support[2] + vector[1]])
                } else {
                    let direction = self.wall_plane_direction_at(support)?;
                    Some([
                        support[0] + vector[0] * direction[0],
                        support[1] + vector[0] * direction[1],
                        support[2] + vector[1],
                    ])
                }
            }
        }
    }

    /// 座標 `p` を通る鉛直構面の方向単位ベクトル [mm]。候補が 1 つに定まらない場合は
    /// `None`。
    fn wall_plane_direction_at(&self, p: [f64; 3]) -> Option<[f64; 2]> {
        let mut found = None;
        for (origin, direction) in crate::region_gen::wall::wall_planes(self) {
            let v = [p[0] - origin[0], p[1] - origin[1]];
            if (v[0] * direction[1] - v[1] * direction[0]).abs() <= crate::geom::MEMBER_AXIS_TOL_MM
            {
                if found.is_some() {
                    return None;
                }
                found = Some(direction);
            }
        }
        found
    }

    /// 二次部材の材軸 `(始端座標, 終端座標, 材軸長さ)` `[mm]` を返す。
    ///
    /// [`SecondaryMember::ends`] の支持部材アンカー（片持ちは支持端と自由端ベクトル）
    /// から解決する。
    pub fn secondary_member_axis(&self, sm: &SecondaryMember) -> Option<([f64; 3], [f64; 3], f64)> {
        let (p0, p1) = self.secondary_member_end_points(sm)?;
        let len = crate::geom::vec3::dist(p0, p1);
        (len > 1e-9).then_some((p0, p1, len))
    }

    /// 二次部材と実材軸の両端 [mm] が一致する主架構曲げ線材。両端の順序と表示専用偏心は問わない。
    pub fn secondary_primary_overlap(&self, sm: &SecondaryMember) -> Option<ElemId> {
        self.secondary_primary_overlap_where(sm, |_| true)
    }

    /// 二次部材と両端の実位置が一致する、対応する版の主架構境界。
    pub fn secondary_boundary_overlap(&self, sm: &SecondaryMember) -> Option<ElemId> {
        self.secondary_primary_overlap_where(sm, |id| {
            let support = SupportMemberId::Primary(id);
            let Some(element) = self.element(id) else {
                return false;
            };
            let on_boundary = |nodes: &[NodeId]| {
                nodes
                    .iter()
                    .zip(nodes.iter().cycle().skip(1))
                    .any(|(a, b)| {
                        element.nodes.as_slice() == [*a, *b] || element.nodes.as_slice() == [*b, *a]
                    })
            };
            match sm.kind {
                SecondaryMemberKind::Beam => {
                    self.floor_assignment_regions
                        .regions
                        .iter()
                        .any(|r| r.boundary.iter().any(|e| e.support == support))
                        || self.floor_regions.iter().any(|r| on_boundary(&r.boundary))
                }
                SecondaryMemberKind::Post => {
                    self.wall_assignment_regions
                        .regions
                        .iter()
                        .any(|r| r.boundary.iter().any(|e| e.support == support))
                        || self.wall_regions.iter().any(|r| on_boundary(&r.boundary))
                }
            }
        })
    }

    fn secondary_primary_overlap_where(
        &self,
        sm: &SecondaryMember,
        includes: impl Fn(ElemId) -> bool,
    ) -> Option<ElemId> {
        use crate::geom::vec3::{add, dist};
        let (a, b, _) = self.secondary_member_axis(sm)?;
        let equal = |p, q| dist(p, q) <= 1e-6;
        self.elements.iter().find_map(|element| {
            if !element.kind.is_primary_frame_support() || element.nodes.len() != 2 {
                return None;
            }
            let p = add(
                self.node(element.nodes[0])?.coord,
                element.end_offsets_mm[0],
            );
            let q = add(
                self.node(element.nodes[1])?.coord,
                element.end_offsets_mm[1],
            );
            ((equal(a, p) && equal(b, q) || equal(a, q) && equal(b, p)) && includes(element.id))
                .then_some(element.id)
        })
    }

    /// 二次部材を主架構と別に計上できない場合は、両方の ID と理由を返す。
    pub fn validate_secondary_primary_overlap(&self, sm: &SecondaryMember) -> Result<(), String> {
        if let Some(id) = self.secondary_primary_overlap(sm) {
            return Err(format!(
                "二次部材 {} と主架構部材 {} は両端の実位置が完全に重複しています",
                sm.id.0, id.0
            ));
        }
        Ok(())
    }

    /// 点 `p` が主架構または他の二次部材の内法に幾何的に載るか。`exclude` の部材は除く。
    fn point_has_geometric_support(
        &self,
        p: [f64; 3],
        exclude: SecondaryMemberId,
        members: &[(SecondaryMemberId, SecondaryMemberKind, [f64; 3], [f64; 3])],
    ) -> bool {
        if self.point_on_primary_geometry(p) {
            return true;
        }
        let tol = crate::geom::MEMBER_AXIS_TOL_MM;
        members
            .iter()
            .any(|(id, _, a, b)| *id != exclude && point_in_segment_interior(p, *a, *b, tol))
    }

    /// 節点 `node` が主架構または他の二次部材の内法に幾何的に載るか。`exclude` の部材は除く。
    /// 他の二次部材の端点と一致するだけの端は支持に数えない。
    pub fn node_has_geometric_support(&self, node: NodeId, exclude: &SecondaryMember) -> bool {
        if self.elements.iter().any(|e| e.nodes.contains(&node)) {
            return true;
        }
        let Some(p) = self.nodes.get(node.index()).map(|n| n.coord) else {
            return false;
        };
        let members: Vec<_> = self
            .beams()
            .chain(self.posts())
            .filter_map(|sm| {
                let (a, b) = self.secondary_member_end_points(sm)?;
                Some((sm.id, sm.kind, a, b))
            })
            .collect();
        self.point_has_geometric_support(p, exclude.id, &members)
    }

    /// 幾何的に支持のない二次部材の端を自由端と推定する（`members` の並びで返す）。
    ///
    /// 端が主架構にも他の二次部材の内法にも載らず、他の二次部材の端点とも一致しない場合は
    /// 自由端とする。端点が一致する場合（先端リブの端が片持ち小梁の先端に載るなど）は、
    /// 自分の反対側の端が主架構に載り、かつ相手の材軸が自分の材軸と連続していないときだけ
    /// 自由端とする。材軸が連続する端（分割された小梁の継ぎ目）はどちらも自由端にしない。
    /// 両端が自由端になる推定もしない。
    fn infer_free_ends(
        &self,
        members: &[(SecondaryMemberId, SecondaryMemberKind, [f64; 3], [f64; 3])],
    ) -> Vec<[bool; 2]> {
        let mut free_flags = vec![[false; 2]; members.len()];
        for i in 0..members.len() {
            for (end, flag) in free_flags[i].iter_mut().enumerate() {
                let p = if end == 0 { members[i].2 } else { members[i].3 };
                if self.point_has_geometric_support(p, members[i].0, members) {
                    continue;
                }
                let tied: Vec<usize> = members
                    .iter()
                    .enumerate()
                    .filter(|(j, (_, _, a, b))| {
                        *j != i && (same_member_endpoint(*a, p) || same_member_endpoint(*b, p))
                    })
                    .map(|(j, _)| j)
                    .collect();
                let other_end = if end == 0 { members[i].3 } else { members[i].2 };
                let is_free = if tied.is_empty() {
                    true
                } else {
                    self.point_on_primary_geometry(other_end)
                        && !tied
                            .iter()
                            .any(|&j| axes_are_collinear(members[i], members[j]))
                };
                if is_free {
                    *flag = true;
                }
            }
            if free_flags[i] == [true, true] {
                free_flags[i] = [false, false];
            }
        }
        free_flags
    }

    /// 節点 `node` が取り付く支持部材と材軸位置を解決する。`exclude` の二次部材は除く。
    ///
    /// 主架構支持材（Beam）の2節点材を要素 ID 昇順で調べ、材軸上（端点を含む）にあれば
    /// その要素を優先する。無ければ他の二次部材の内法に載るものを安定 ID 昇順で調べる。
    /// いずれも距離 `MEMBER_AXIS_TOL_MM` `[mm]` 以内で最も近い候補を採る。
    pub fn resolve_point_anchor(
        &self,
        p: [f64; 3],
        exclude: Option<SecondaryMemberId>,
    ) -> Option<SecondaryMemberAnchor> {
        let tol = crate::geom::MEMBER_AXIS_TOL_MM;
        let mut primary: Option<(f64, SecondaryMemberAnchor)> = None;
        for e in &self.elements {
            if !e.kind.is_primary_frame_support() || e.nodes.len() != 2 {
                continue;
            }
            let (Some(a), Some(b)) = (self.node(e.nodes[0]), self.node(e.nodes[1])) else {
                continue;
            };
            let Some((t, d)) = point_on_axis(p, a.coord, b.coord, tol) else {
                continue;
            };
            if primary.map(|(best, _)| d < best).unwrap_or(true) {
                primary = Some((
                    d,
                    SecondaryMemberAnchor {
                        support: SupportMemberId::Primary(e.id),
                        position: t,
                    },
                ));
            }
        }
        if let Some((_, anchor)) = primary {
            return Some(anchor);
        }
        let mut secondary: Option<(f64, SecondaryMemberAnchor)> = None;
        for sm in self.beams().chain(self.posts()) {
            if Some(sm.id) == exclude {
                continue;
            }
            let Some((a, b)) = self.support_member_axis(SupportMemberId::Secondary(sm.id)) else {
                continue;
            };
            let Some((t, d)) = point_on_axis_interior(p, a, b, tol) else {
                continue;
            };
            let anchor = SecondaryMemberAnchor {
                support: SupportMemberId::Secondary(sm.id),
                position: t,
            };
            if secondary.map(|(best, _)| d < best).unwrap_or(true) {
                secondary = Some((d, anchor));
            }
        }
        secondary.map(|(_, anchor)| anchor)
    }

    /// 端点座標 `[mm]` と端部支持条件から、両端を取付き位置表現へ解決する。支持端は
    /// [`Self::resolve_point_anchor`] でアンカーへ、自由端は支持端を基準とした親構面内
    /// ベクトル（[`SecondaryMemberEnds::Cantilever`]）へ変換する。支持端のアンカーを
    /// 解決できない部材は生座標の [`SecondaryMemberEnds::Detached`] を返す
    /// （片持ちへの読み替えはしない）。
    pub fn secondary_ends_from_coords(
        &self,
        id: SecondaryMemberId,
        kind: SecondaryMemberKind,
        coords: [[f64; 3]; 2],
        supported: [bool; 2],
    ) -> SecondaryMemberEnds {
        let a0 = if supported[0] {
            self.resolve_point_anchor(coords[0], Some(id))
        } else {
            None
        };
        let a1 = if supported[1] {
            self.resolve_point_anchor(coords[1], Some(id))
        } else {
            None
        };
        let cantilever = |anchor: SecondaryMemberAnchor, free: [f64; 3]| {
            let support = self.anchor_point(anchor)?;
            let vector = self.free_end_vector(kind, support, free)?;
            Some(SecondaryMemberEnds::Cantilever {
                support: anchor,
                free_end_vector: vector,
            })
        };
        match (a0, a1) {
            (Some(a), Some(b)) if a != b => SecondaryMemberEnds::Supported([a, b]),
            (Some(a), None) if !supported[1] => {
                cantilever(a, coords[1]).unwrap_or(SecondaryMemberEnds::Detached(coords))
            }
            (None, Some(b)) if !supported[0] => {
                cantilever(b, coords[0]).unwrap_or(SecondaryMemberEnds::Detached(coords))
            }
            _ => SecondaryMemberEnds::Detached(coords),
        }
    }

    /// 支持端 `support` と自由端 `free` の座標 [mm] から、親構面内の自由端ベクトル [mm]
    /// を返す。小梁は水平面（XY）、間柱は鉛直構面の局所座標 `(s, z)`。
    fn free_end_vector(
        &self,
        kind: SecondaryMemberKind,
        support: [f64; 3],
        free: [f64; 3],
    ) -> Option<[f64; 2]> {
        let ds = [free[0] - support[0], free[1] - support[1]];
        match kind {
            SecondaryMemberKind::Beam => Some(ds),
            SecondaryMemberKind::Post => {
                let horiz = (ds[0] * ds[0] + ds[1] * ds[1]).sqrt();
                if horiz <= crate::geom::MEMBER_AXIS_TOL_MM {
                    Some([0.0, free[2] - support[2]])
                } else {
                    let direction = self.wall_plane_direction_at(support)?;
                    Some([
                        ds[0] * direction[0] + ds[1] * direction[1],
                        free[2] - support[2],
                    ])
                }
            }
        }
    }

    /// 全二次部材の両端を支持部材アンカー（片持ちは支持端＋自由端ベクトル）へ
    /// 一括で解決する。幾何的に支持のない端は自由端と推定する。アンカーへ解決できない
    /// 部材は生座標の [`SecondaryMemberEnds::Detached`] として残し、重量・荷重の欠落を
    /// 避けつつ解析前チェックでエラーにする（片持ちへの読み替えはしない）。
    pub fn anchorize_secondary_members(&mut self) -> SecondaryAnchorizeReport {
        let display_axes: std::collections::HashMap<_, _> = self
            .beams()
            .chain(self.posts())
            .map(|member| (member.id, self.secondary_display_axis(member)))
            .collect();
        let members: Vec<(SecondaryMemberId, SecondaryMemberKind, [f64; 3], [f64; 3])> = self
            .beams()
            .chain(self.posts())
            .filter_map(|sm| {
                let (a, b) = self.secondary_member_end_points(sm)?;
                Some((sm.id, sm.kind, a, b))
            })
            .collect();
        let free_flags = self.infer_free_ends(&members);

        let mut resolved: std::collections::HashMap<
            SecondaryMemberId,
            (SecondaryMemberEnds, bool),
        > = std::collections::HashMap::new();
        let mut unresolved = Vec::new();
        let mut inferred_free_ends = Vec::new();
        for (i, (id, kind, a, b)) in members.iter().enumerate() {
            for (end, free) in free_flags[i].iter().enumerate() {
                if *free {
                    inferred_free_ends.push((*id, end));
                }
            }
            let supported = [!free_flags[i][0], !free_flags[i][1]];
            let ends = self.secondary_ends_from_coords(*id, *kind, [*a, *b], supported);
            if matches!(ends, SecondaryMemberEnds::Detached(_)) {
                unresolved.push(*id);
            }
            resolved.insert(
                *id,
                (
                    ends,
                    free_flags[i] == [true, false]
                        && !matches!(ends, SecondaryMemberEnds::Detached(_)),
                ),
            );
        }
        let apply = |sm: &mut SecondaryMember| {
            if let Some((ends, reversed)) = resolved.get(&sm.id) {
                sm.ends = *ends;
                if *reversed {
                    sm.display_local_axis.get_or_insert(display_axes[&sm.id]);
                    sm.reverse_end_attributes();
                }
            }
        };
        for sm in &mut self.unassigned_beams {
            apply(sm);
        }
        for sm in &mut self.unassigned_posts {
            apply(sm);
        }
        for region in &mut self.floor_regions {
            for sm in &mut region.secondary_beams {
                apply(sm);
            }
        }
        for region in &mut self.wall_regions {
            for sm in &mut region.posts {
                apply(sm);
            }
        }

        SecondaryAnchorizeReport {
            resolved: members.len() - unresolved.len(),
            inferred_free_ends,
            unresolved,
        }
    }
}

/// [`Model::anchorize_secondary_members`] の結果。
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct SecondaryAnchorizeReport {
    /// 支持部材アンカーへ解決できた部材数。
    pub resolved: usize,
    /// 自由端と推定した端 `(部材 ID, 端番号)`。
    pub inferred_free_ends: Vec<(SecondaryMemberId, usize)>,
    /// アンカーへ解決できなかった部材 ID（[`SecondaryMemberEnds::Detached`] として残る）。
    pub unresolved: Vec<SecondaryMemberId>,
}

/// 2 本の二次部材の材軸が連続しているか。共有端点から遠い方の端点が、相手の
/// 材軸直線から [`crate::geom::MEMBER_AXIS_TOL_MM`] 以内にあることで判定する。
fn axes_are_collinear(
    a: (SecondaryMemberId, SecondaryMemberKind, [f64; 3], [f64; 3]),
    b: (SecondaryMemberId, SecondaryMemberKind, [f64; 3], [f64; 3]),
) -> bool {
    let (a0, a1) = (a.2, a.3);
    let (b0, b1) = (b.2, b.3);
    let same = |p: [f64; 3], q: [f64; 3]| {
        (p[0] - q[0]).powi(2) + (p[1] - q[1]).powi(2) + (p[2] - q[2]).powi(2) <= 1.0
    };
    let b_far = if same(b0, a0) || same(b0, a1) { b1 } else { b0 };
    let d = [a1[0] - a0[0], a1[1] - a0[1], a1[2] - a0[2]];
    let len2 = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
    if len2 <= 1.0 {
        return false;
    }
    let ap = [b_far[0] - a0[0], b_far[1] - a0[1], b_far[2] - a0[2]];
    let cross = [
        ap[1] * d[2] - ap[2] * d[1],
        ap[2] * d[0] - ap[0] * d[2],
        ap[0] * d[1] - ap[1] * d[0],
    ];
    let dist =
        (cross[0] * cross[0] + cross[1] * cross[1] + cross[2] * cross[2]).sqrt() / len2.sqrt();
    dist <= crate::geom::MEMBER_AXIS_TOL_MM
}

/// 二次部材の安定 ID 重複・アンカー参照・材軸位置範囲・支持グラフ循環・片持ち自由端を
/// 検証する。各端は [`SecondaryMemberEnds`] の支持部材アンカーまたは生座標で表す。
pub fn validate_secondary_members(
    members: &[&SecondaryMember],
) -> Result<(), crate::error::CoreError> {
    use crate::error::CoreError;
    let mut attest: Vec<(SecondaryMemberId, SecondaryMemberEnds)> = Vec::new();
    for sm in members {
        if sm
            .display_local_axis
            .is_some_and(|axis| axis.ref_vector.iter().any(|value| !value.is_finite()))
        {
            return Err(CoreError::DanglingRef(format!(
                "二次部材 ID {} の表示断面参照方向が非有限です",
                sm.id.0
            )));
        }
        if !sm.end_offsets_mm.iter().flatten().all(|v| v.is_finite()) {
            return Err(CoreError::DanglingRef(format!(
                "二次部材 ID {} のXYZ偏心が非有限または非対応です",
                sm.id.0
            )));
        }
        attest.push((sm.id, sm.ends));
    }
    let mut ids = std::collections::HashSet::new();
    for (id, ends) in &attest {
        if !ids.insert(*id) {
            return Err(CoreError::DuplicateId(format!(
                "SecondaryMemberId({})",
                id.0
            )));
        }
        ends.validate_geometry().map_err(|reason| {
            CoreError::DanglingRef(format!("SecondaryMember {} の{reason}", id.0))
        })?;
    }
    for (id, ends) in &attest {
        for anchor in ends.anchors() {
            if let SupportMemberId::Secondary(target) = anchor.support {
                if target == *id || !ids.contains(&target) {
                    return Err(CoreError::DanglingRef(format!(
                        "SecondaryMember {} -> SecondaryMember {}",
                        id.0, target.0
                    )));
                }
            }
        }
    }
    reject_support_cycles(&attest)
}

/// 支持グラフ（二次部材 → 支持する二次部材）に閉路があれば拒否する。
fn reject_support_cycles(
    members: &[(SecondaryMemberId, SecondaryMemberEnds)],
) -> Result<(), crate::error::CoreError> {
    use crate::error::CoreError;
    #[derive(Clone, Copy, PartialEq)]
    enum Mark {
        Visiting,
        Done,
    }
    let index_of: std::collections::HashMap<SecondaryMemberId, usize> =
        members.iter().enumerate().map(|(i, m)| (m.0, i)).collect();
    fn visit(
        i: usize,
        members: &[(SecondaryMemberId, SecondaryMemberEnds)],
        index_of: &std::collections::HashMap<SecondaryMemberId, usize>,
        marks: &mut [Option<Mark>],
    ) -> Result<(), CoreError> {
        match marks[i] {
            Some(Mark::Done) => return Ok(()),
            Some(Mark::Visiting) => {
                return Err(CoreError::DanglingRef(format!(
                    "二次部材の支持グラフが循環しています（SecondaryMemberId({})）",
                    members[i].0 .0
                )));
            }
            None => {}
        }
        marks[i] = Some(Mark::Visiting);
        for anchor in members[i].1.anchors() {
            if let SupportMemberId::Secondary(id) = anchor.support {
                if let Some(&j) = index_of.get(&id) {
                    visit(j, members, index_of, marks)?;
                }
            }
        }
        marks[i] = Some(Mark::Done);
        Ok(())
    }
    let mut marks = vec![None; members.len()];
    for i in 0..members.len() {
        visit(i, members, &index_of, &mut marks)?;
    }
    Ok(())
}

impl SecondaryMember {
    /// 鉛直間柱の下端の添字（始端 0、終端 1）。端点未確定または傾斜している場合は None。
    pub fn vertical_post_lower_end(&self, model: &Model) -> Option<usize> {
        if self.kind != SecondaryMemberKind::Post {
            return None;
        }
        let (a, b) = model.secondary_member_end_points(self)?;
        if (a[0] - b[0]).hypot(a[1] - b[1]) > crate::geom::MEMBER_AXIS_TOL_MM {
            return None;
        }
        Some(usize::from(a[2] > b[2]))
    }

    /// 非負・有限で総和1、自由端への負担が0の端部負担率だけを返す。
    pub fn valid_gravity_end_shares(&self) -> Option<[f64; 2]> {
        let end_support = ends_end_support(&self.ends);
        self.gravity_end_shares.filter(|r| {
            r.iter().all(|v| v.is_finite() && *v >= 0.0)
                && (r[0] + r[1] - 1.0).abs() <= 1e-9
                && (0..2).all(|i| end_support[i] != EndSupport::Free || r[i] == 0.0)
        })
    }
}

#[cfg(test)]
#[allow(clippy::items_after_test_module)]
mod tests {
    use super::*;
    use crate::model::{
        ElementData, ElementKind, EndCondition, ForceRegime, LocalAxis, Node, SecondaryMemberKind,
    };

    #[test]
    fn 局部横荷重の正の方向角は全体_xから_yへ向く() {
        let mut load = PostLateralLoad {
            case: LoadCaseId(0),
            direction: [0.0, -1.0],
            load: MemberLoadKind::Point { a: 100.0, p: 20.0 },
        };
        assert_eq!(load.direction_deg(), -90.0);
        load.set_direction_deg(90.0);
        assert!(load.direction[0].abs() < 1e-12);
        assert_eq!(load.direction[1], 1.0);
    }

    fn anchor() -> SecondaryMemberAnchor {
        SecondaryMemberAnchor {
            support: SupportMemberId::Primary(ElemId(0)),
            position: 0.5,
        }
    }

    #[test]
    fn 支持未解決はどの端部候補にも一致しない() {
        let ends = SecondaryMemberEnds::Detached([[0.0, 0.0, 0.0], [1000.0, 0.0, 0.0]]);
        for candidate in [
            [EndSupport::Supported, EndSupport::Supported],
            [EndSupport::Supported, EndSupport::Free],
            [EndSupport::Free, EndSupport::Supported],
        ] {
            assert!(!ends.matches_support(candidate), "{candidate:?}");
        }
    }

    #[test]
    fn 片持ちは正規化後の組合せの両方に一致する() {
        let ends = SecondaryMemberEnds::Cantilever {
            support: anchor(),
            free_end_vector: [0.0, 1000.0],
        };
        assert!(ends.matches_support([EndSupport::Supported, EndSupport::Free]));
        assert!(ends.matches_support([EndSupport::Free, EndSupport::Supported]));
        assert!(!ends.matches_support([EndSupport::Supported, EndSupport::Supported]));
    }

    #[test]
    fn 両端支持は支持支持にのみ一致する() {
        let ends = SecondaryMemberEnds::Supported([anchor(), anchor()]);
        assert!(ends.matches_support([EndSupport::Supported, EndSupport::Supported]));
        assert!(!ends.matches_support([EndSupport::Supported, EndSupport::Free]));
        assert!(!ends.matches_support([EndSupport::Free, EndSupport::Supported]));
    }

    #[test]
    fn 取付き位置は両端を含み範囲外と非有限値を拒否する() {
        let ends = |position| {
            SecondaryMemberEnds::Supported([
                SecondaryMemberAnchor {
                    position: 0.0,
                    ..anchor()
                },
                SecondaryMemberAnchor {
                    position,
                    ..anchor()
                },
            ])
        };
        assert!(ends(1.0).validate_geometry().is_ok());
        for position in [0.0, -0.01, 1.01, f64::NAN, f64::INFINITY] {
            assert!(ends(position).validate_geometry().is_err());
        }
    }

    #[test]
    fn anchorizing_a_free_start_preserves_physical_offsets_shares_and_asymmetric_section() {
        let mut model = Model {
            nodes: vec![
                node(0, [0.0, -1000.0, 3000.0]),
                node(1, [0.0, 1000.0, 3000.0]),
            ],
            ..Default::default()
        };
        let mut support = element_beam(0, 0, 1);
        support.section = Some(SectionId(0));
        model.elements.push(support);
        let mut section = crate::section_shape::SectionShape::SteelChannel {
            height: 100.0,
            width: 80.0,
            web_thick: 8.0,
            flange_thick: 10.0,
        }
        .to_section(SectionId(0), "C".into());
        section.frame_use = Some(FrameSectionUse::Girder);
        model.sections.push(section);
        model.unassigned_beams.push(SecondaryMember {
            id: SecondaryMemberId(0),
            ends: SecondaryMemberEnds::Detached([[3000.0, 0.0, 3000.0], [0.0, 0.0, 3000.0]]),
            section: Some(SectionId(0)),
            end_offsets_mm: [[10.0, 20.0, 30.0], [-40.0, 20.0, 30.0]],
            gravity_end_shares: Some([0.0, 1.0]),
            post_distances: None,
            lateral_bracing_exclusions: None,
            display_local_axis: Some(SecondaryDisplayAxis {
                ref_vector: [0.0, 0.0, 1.0],
                reverse_width: false,
            }),
            ..Default::default()
        });
        let report = model.anchorize_secondary_members();
        assert_eq!(report.inferred_free_ends, [(SecondaryMemberId(0), 0)]);
        let member = &model.unassigned_beams[0];
        assert_eq!(
            member.end_offsets_mm,
            [[-40.0, 20.0, 30.0], [10.0, 20.0, 30.0]]
        );
        assert_eq!(member.valid_gravity_end_shares(), Some([1.0, 0.0]));
        let target = SupportMemberId::Secondary(member.id);
        let display = model.beam_placement(target).unwrap();
        assert_eq!(
            display.actual_ends,
            [[-40.0, 20.0, 3030.0], [3010.0, 20.0, 3030.0]]
        );
        assert_eq!(
            display.axes,
            [[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 1.0, 0.0]]
        );
        let calculation = model.calculation_beam_placement(target).unwrap();
        assert_eq!(
            calculation.actual_ends,
            [[0.0, 0.0, 3000.0], [3000.0, 0.0, 3000.0]]
        );
        assert_eq!(calculation.axes[2], [0.0, -1.0, 0.0]);
        let encoded = serde_json::to_string(&model).unwrap();
        let mut decoded: Model = serde_json::from_str(&encoded).unwrap();
        decoded.anchorize_secondary_members();
        assert_eq!(
            decoded.beam_placement(target).unwrap().actual_ends,
            display.actual_ends
        );
        assert_eq!(decoded.beam_placement(target).unwrap().axes, display.axes);
    }

    fn node(id: u32, coord: [f64; 3]) -> Node {
        Node {
            id: NodeId(id),
            coord,
            restraint: Default::default(),
            mass: None,
            story: None,
            support_spring: None,
        }
    }

    fn element_beam(id: u32, a: u32, b: u32) -> ElementData {
        ElementData {
            id: ElemId(id),
            kind: ElementKind::Beam,
            nodes: [NodeId(a), NodeId(b)].into_iter().collect(),
            section: None,
            local_axis: LocalAxis {
                ref_vector: [0.0, 0.0, 1.0],
            },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        }
    }

    #[test]
    fn 支持部材候補は親領域内の材軸に絞る() {
        let mut model = two_girder_model();
        model
            .nodes
            .extend([node(6, [-4000., 0., 0.]), node(7, [-4000., 4000., 0.])]);
        model.elements.push(element_beam(2, 6, 7));
        model.floor_regions.push(FloorRegion::new(
            FloorRegionId(0),
            vec![NodeId(0), NodeId(1), NodeId(3), NodeId(2)],
        ));
        let parent = SecondaryParent::Floor(FloorRegionId(0));
        assert_eq!(
            parent.support_candidates(&model, SecondaryMemberKind::Beam),
            [
                SupportMemberId::Primary(ElemId(0)),
                SupportMemberId::Primary(ElemId(1))
            ]
        );
    }

    #[test]
    fn 支持候補は解析方式によらず有効な主架構だけを含む() {
        for secondary_kind in [SecondaryMemberKind::Beam, SecondaryMemberKind::Post] {
            let mut model = two_girder_model();
            model.floor_regions.push(FloorRegion::new(
                FloorRegionId(0),
                vec![NodeId(0), NodeId(1), NodeId(3), NodeId(2)],
            ));
            let parent = match secondary_kind {
                SecondaryMemberKind::Beam => SecondaryParent::Floor(FloorRegionId(0)),
                SecondaryMemberKind::Post => {
                    for node in &mut model.nodes {
                        node.coord = [node.coord[0], 0.0, node.coord[1]];
                    }
                    let boundary = model.floor_regions.remove(0).boundary;
                    model
                        .wall_regions
                        .push(WallRegion::new(WallRegionId(0), boundary));
                    SecondaryParent::Wall(WallRegionId(0))
                }
            };
            let support = SupportMemberId::Primary(ElemId(0));
            assert!(parent
                .support_candidates(&model, secondary_kind)
                .contains(&support));
            for nodes in [
                vec![],
                vec![NodeId(0)],
                vec![NodeId(0), NodeId(1), NodeId(2)],
                vec![NodeId(0), NodeId(0)],
                vec![NodeId(0), NodeId(99)],
            ] {
                model.elements[0].nodes = nodes.into_iter().collect();
                assert!(!parent
                    .support_candidates(&model, secondary_kind)
                    .contains(&support));
            }
            model.nodes[4].coord = [-1000., 0., 0.];
            model.elements[0].nodes = [NodeId(4), NodeId(1)].into_iter().collect();
            assert!(SecondaryParent::Unassigned
                .support_candidates(&model, secondary_kind)
                .contains(&support));
            assert!(!parent
                .support_candidates(&model, secondary_kind)
                .contains(&support));
        }
        for kind in [
            ElementKind::Wall,
            ElementKind::PanelZone,
            ElementKind::Brace,
            ElementKind::NodalSpring,
            ElementKind::Damper,
        ] {
            let mut model = two_girder_model();
            for member in &mut model.elements {
                member.kind = kind;
            }
            assert!(
                SecondaryParent::Unassigned
                    .support_candidates(&model, SecondaryMemberKind::Beam)
                    .is_empty(),
                "{kind:?}"
            );
        }
    }

    fn two_girder_model() -> Model {
        Model {
            nodes: vec![
                node(0, [0.0, 0.0, 0.0]),
                node(1, [4000.0, 0.0, 0.0]),
                node(2, [0.0, 4000.0, 0.0]),
                node(3, [4000.0, 4000.0, 0.0]),
                node(4, [2000.0, 0.0, 0.0]),
                node(5, [2000.0, 4000.0, 0.0]),
            ],
            elements: vec![element_beam(0, 0, 1), element_beam(1, 2, 3)],
            ..Default::default()
        }
    }

    fn secondary_beam(id: u32, coords: [[f64; 3]; 2]) -> SecondaryMember {
        SecondaryMember {
            display_local_axis: None,
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            gravity_end_shares: None,
            post_distances: None,
            lateral_bracing_exclusions: None,
            id: SecondaryMemberId(id),
            kind: SecondaryMemberKind::Beam,
            ends: SecondaryMemberEnds::Detached(coords),
            section: None,
            name: format!("J{id}"),
        }
    }

    #[test]
    fn 節点を支持部材の材軸位置へ解決する() {
        let model = two_girder_model();
        let a = model
            .resolve_point_anchor([2000.0, 0.0, 0.0], None)
            .expect("大梁 0 の材軸上");
        assert_eq!(a.support, SupportMemberId::Primary(ElemId(0)));
        assert!((a.position - 0.5).abs() < 1e-9, "{a:?}");
        let b = model
            .resolve_point_anchor([2000.0, 4000.0, 0.0], None)
            .expect("大梁 1 の材軸上");
        assert_eq!(b.support, SupportMemberId::Primary(ElemId(1)));
    }

    #[test]
    fn 両端節点から両端アンカーを得る() {
        let mut model = two_girder_model();
        model.unassigned_beams.push(secondary_beam(
            0,
            [[2000.0, 0.0, 0.0], [2000.0, 4000.0, 0.0]],
        ));

        let report = model.anchorize_secondary_members();
        assert_eq!((report.resolved, report.unresolved.len()), (1, 0));
        assert_eq!(
            model.unassigned_beams[0].ends,
            SecondaryMemberEnds::Supported([
                SecondaryMemberAnchor {
                    support: SupportMemberId::Primary(ElemId(0)),
                    position: 0.5,
                },
                SecondaryMemberAnchor {
                    support: SupportMemberId::Primary(ElemId(1)),
                    position: 0.5,
                },
            ])
        );
        assert!(model.validate().is_ok());
    }

    #[test]
    fn 自由端は支持端基準のベクトルになる() {
        let mut model = two_girder_model();
        model.unassigned_beams.push(secondary_beam(
            0,
            [[2000.0, 0.0, 0.0], [2000.0, 1000.0, 0.0]],
        ));

        let report = model.anchorize_secondary_members();
        assert_eq!((report.resolved, report.unresolved.len()), (1, 0));
        assert_eq!(
            model.unassigned_beams[0].ends,
            SecondaryMemberEnds::Cantilever {
                support: SecondaryMemberAnchor {
                    support: SupportMemberId::Primary(ElemId(0)),
                    position: 0.5,
                },
                free_end_vector: [0.0, 1000.0],
            }
        );
        assert!(model.validate().is_ok());
    }

    #[test]
    fn 支持のない端は生座標のまま残す() {
        let mut model = two_girder_model();
        model.unassigned_posts.push(SecondaryMember {
            display_local_axis: None,
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            gravity_end_shares: None,
            post_distances: None,
            lateral_bracing_exclusions: None,
            id: SecondaryMemberId(0),
            kind: SecondaryMemberKind::Post,
            ends: SecondaryMemberEnds::Detached([[0.0, 0.0, 3000.0], [2000.0, 0.0, 3000.0]]),
            section: None,
            name: "P0".into(),
        });

        let report = model.anchorize_secondary_members();
        assert_eq!(report.resolved, 0);
        assert_eq!(report.unresolved, vec![SecondaryMemberId(0)]);
        assert!(model.unassigned_posts[0].is_detached());
    }
}

/// 二次部材の単体梁としての曲げ支持。始端と終端は材軸順。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum BeamSupport {
    #[default]
    Pinned,
    FixedStart,
    FixedEnd,
}

/// 間柱検定専用の局部横荷重。主架構へは転送しない。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PostLateralLoad {
    pub case: LoadCaseId,
    /// 全体X/Y方向の単位ベクトル。
    pub direction: [f64; 2],
    /// 材軸始端からの位置 `[mm]`、集中荷重 `[N]`、分布荷重 `[N/mm]`。
    pub load: MemberLoadKind,
}

impl PostLateralLoad {
    /// 全体 X 軸から反時計回りの方向角 [度]。
    pub fn direction_deg(&self) -> f64 {
        self.direction[1].atan2(self.direction[0]).to_degrees()
    }

    /// 全体 X 軸から反時計回りの方向角 [度] を指定する。
    pub fn set_direction_deg(&mut self, angle_deg: f64) {
        let rad = angle_deg.to_radians();
        self.direction = [rad.cos(), rad.sin()];
    }
}

/// 間柱の独立検定条件。未指定の設計長さ・向き・限界は未検定。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PostDesignInput {
    /// 両端共通の強軸方向の高力ボルト接合。未指定時は母材のみを検定。
    #[serde(default)]
    pub web_bolts: Option<super::SecondaryBoltConnection>,
    pub member: SecondaryMemberId,
    pub lateral_support: BeamSupport,
    /// 強軸曲げを生じる横力方向の全体X軸からの角度 `[度]`。
    pub strong_direction_deg: Option<f64>,
    /// 強軸・弱軸の軸圧縮座屈長さ `[mm]`。
    pub buckling_lengths_mm: Option<[f64; 2]>,
    /// 圧縮フランジの横補剛間隔 `[mm]`。
    pub lateral_buckling_length_mm: Option<f64>,
    /// たわみ限界 L/分母。未指定は変位のみ算定。
    pub deflection_limit_denom: Option<f64>,
    pub lateral_loads: Vec<PostLateralLoad>,
    /// 検定対象の保存荷重組合せと短期指定。falseは長期。
    pub combinations: Vec<(usize, bool)>,
}

impl Default for PostDesignInput {
    fn default() -> Self {
        Self {
            member: SecondaryMemberId(0),
            lateral_support: BeamSupport::Pinned,
            web_bolts: None,
            strong_direction_deg: None,
            buckling_lengths_mm: None,
            lateral_buckling_length_mm: None,
            deflection_limit_denom: None,
            lateral_loads: Vec::new(),
            combinations: Vec::new(),
        }
    }
}

/// 小梁の支持点間で i 端から測る下向きの付加線重量。終点省略時は j 端まで。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SecondaryLineWeight {
    /// 階高全体の壁なら長期は小梁へ全量、地震用重量と物理質量は上下階へ等分する。
    #[serde(default)]
    pub full_height_wall: bool,
    pub member: SecondaryMemberId,
    pub name: String,
    pub start_mm: f64,
    pub end_mm: Option<f64>,
    pub weight_n_per_mm: f64,
}
impl super::Model {
    /// 階帯に独立して計上する壁を取り除き、支持反力由来の重量との重複を防ぐ。
    pub fn clear_story_weight_walls(&mut self) {
        self.wall_plates.clear();
        self.secondary_line_weights.retain(|w| !w.full_height_wall);
    }
}
impl SecondaryLineWeight {
    pub fn distributed(&self, span_mm: f64) -> Result<super::MemberLoadKind, String> {
        let a = self.start_mm;
        let b = self.end_mm.unwrap_or(span_mm);
        let w = self.weight_n_per_mm;
        if ![a, b, w, span_mm].into_iter().all(f64::is_finite)
            || a < 0.
            || b <= a
            || b > span_mm
            || w < 0.
        {
            return Err(format!(
                "小梁 {} の付加線重量「{}」の区間 [mm] または線重量 [N/mm] が不正です",
                self.member.0, self.name
            ));
        }
        Ok(super::MemberLoadKind::Distributed { a, b, w1: w, w2: w })
    }
}
