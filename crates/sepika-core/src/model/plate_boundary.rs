//! 床板・壁版の境界節点と支持部材の対応。

use super::*;
use crate::geom::{vec3::dist, MEMBER_AXIS_TOL_MM};

// 許容差付近では距離を二乗したまま比べると丸めで一致判定が変わる。
fn same_boundary_point(a_mm: [f64; 3], b_mm: [f64; 3]) -> bool {
    dist(a_mm, b_mm) <= MEMBER_AXIS_TOL_MM
}

#[derive(Clone, Copy)]
pub(super) enum PlateKind {
    Floor,
    Wall,
}

impl PlateKind {
    fn secondary_support(
        self,
        model: &Model,
        predicate: impl Fn(&SecondaryMember) -> bool,
    ) -> Option<&SecondaryMember> {
        let supported = |member: &&SecondaryMember| {
            matches!(member.ends, SecondaryMemberEnds::Supported(_)) && predicate(member)
        };
        match self {
            Self::Floor => model.beams().find(supported),
            Self::Wall => model.posts().chain(model.beams()).find(supported),
        }
    }

    pub(super) fn accepts_support(self, model: &Model, support: SupportMemberId) -> bool {
        match support {
            SupportMemberId::Primary(id) => model
                .element(id)
                .is_some_and(|e| e.kind.is_primary_frame_support()),
            SupportMemberId::Secondary(id) => {
                self.secondary_support(model, |m| m.id == id).is_some()
            }
        }
    }
}

pub(super) fn matching_region<Id>(
    boundary: &[NodeId],
    mut candidates: impl Iterator<Item = (Id, Option<Vec<NodeId>>)>,
) -> Option<Id> {
    let mut key = boundary.to_vec();
    key.sort_unstable();
    candidates.find_map(|(id, nodes)| {
        let mut nodes = nodes?;
        nodes.sort_unstable();
        (nodes == key).then_some(id)
    })
}

pub(super) fn edge_nodes(boundary: &[NodeId], k: usize) -> Option<[NodeId; 2]> {
    let n = boundary.len();
    (n >= 3 && k < n).then(|| [boundary[k], boundary[(k + 1) % n]])
}

impl Model {
    pub(super) fn region_boundary_coords(&self, boundary: &[NodeId]) -> Option<Vec<[f64; 3]>> {
        boundary
            .iter()
            .map(|n| self.nodes.get(n.index()).map(|n| n.coord))
            .collect()
    }

    pub(super) fn node_at_boundary_point(&self, point_mm: [f64; 3]) -> Option<NodeId> {
        self.nodes
            .iter()
            .find(|n| same_boundary_point(n.coord, point_mm))
            .map(|n| n.id)
    }

    /// 複数の境界で使う節点検索。許容差内に複数あるときは入力順で最初の節点を返す。
    pub(super) fn boundary_node_finder(&self) -> impl Fn([f64; 3]) -> Option<NodeId> + '_ {
        let mut by_x_mm: Vec<_> = self
            .nodes
            .iter()
            .enumerate()
            .filter(|(_, node)| node.coord[0].is_finite())
            .collect();
        by_x_mm.sort_unstable_by(|(_, a), (_, b)| a.coord[0].total_cmp(&b.coord[0]));
        move |point_mm| {
            let start = by_x_mm
                .partition_point(|(_, node)| node.coord[0] - point_mm[0] < -MEMBER_AXIS_TOL_MM);
            by_x_mm[start..]
                .iter()
                .take_while(|(_, node)| node.coord[0] - point_mm[0] <= MEMBER_AXIS_TOL_MM)
                .filter(|(_, node)| same_boundary_point(node.coord, point_mm))
                .min_by_key(|(index, _)| *index)
                .map(|(_, node)| node.id)
        }
    }

    pub(super) fn support_boundary_from_nodes(
        &mut self,
        boundary: &[NodeId],
        kind: PlateKind,
    ) -> Vec<SupportBoundary> {
        let mut edges = Vec::with_capacity(boundary.len());
        for i in 0..boundary.len() {
            let a = boundary[i];
            let b = boundary[(i + 1) % boundary.len()];
            let support = self.resolve_boundary_support(a, b, kind);
            let span = if self.support_member_nodes(support) == Some([b, a]) {
                [1.0, 0.0]
            } else {
                [0.0, 1.0]
            };
            edges.push(SupportBoundary { support, span });
        }
        edges
    }

    fn resolve_boundary_support(
        &mut self,
        a: NodeId,
        b: NodeId,
        kind: PlateKind,
    ) -> SupportMemberId {
        if let Some(e) = self.elements.iter().find(|e| {
            e.kind.is_primary_frame_support()
                && (e.nodes.as_slice() == [a, b] || e.nodes.as_slice() == [b, a])
        }) {
            return SupportMemberId::Primary(e.id);
        }
        if let (Some(start), Some(end)) = (self.node(a), self.node(b)) {
            if let Some(member) = kind.secondary_support(self, |m| {
                self.secondary_member_end_points(m).is_some_and(|(p, q)| {
                    (same_boundary_point(p, start.coord) && same_boundary_point(q, end.coord))
                        || (same_boundary_point(p, end.coord)
                            && same_boundary_point(q, start.coord))
                })
            }) {
                return SupportMemberId::Secondary(member.id);
            }
        }
        SupportMemberId::Primary(self.push_boundary_beam(a, b))
    }

    /// 境界辺の支持部材が無いときに 2 節点梁を新設して返す。
    fn push_boundary_beam(&mut self, a: NodeId, b: NodeId) -> ElemId {
        let id = ElemId(
            self.elements
                .iter()
                .map(|e| e.id.0)
                .max()
                .map_or(0, |m| m + 1),
        );
        self.elements.push(ElementData {
            id,
            kind: ElementKind::Beam,
            nodes: [a, b].into_iter().collect(),
            section: None,
            local_axis: LocalAxis {
                ref_vector: [0.0, 0.0, 1.0],
            },
            end_cond: [EndCondition::Fixed; 2],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        });
        id
    }
}
