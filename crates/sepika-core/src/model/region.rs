//! 床領域（[`FloorRegion`]）。大梁の 1 スパン区画。
//!
//! 版の仕様は持たない（[`Slab`] が持つ）。

use super::*;

/// 床領域。大梁が囲む 1 スパン区画。版の仕様は持たない（[`Slab`] が持つ）。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct FloorRegion {
    /// 床領域 ID（`Model::floor_regions` の配列インデックスと一致すること）。
    pub id: FloorRegionId,
    /// 表示名。空文字は名前なし。
    #[serde(default)]
    pub name: String,
    /// 境界の節点列（大梁の閉路。反時計回り、始点は繰り返さない）。
    pub boundary: Vec<NodeId>,
    /// この床領域に属する小梁の実体。順序は任意。
    #[serde(default)]
    pub secondary_beams: Vec<SecondaryMember>,
    /// この床領域に属する床板の ID リスト。順序は任意。重複・他領域との共有は許さない。
    #[serde(default)]
    pub slab_ids: Vec<SlabId>,
}

impl Model {
    /// 床領域の境界節点がすべて同一の剛床に属するか。
    pub fn floor_region_on_single_diaphragm(&self, region: &FloorRegion) -> bool {
        if region.boundary.is_empty() {
            return false;
        }
        self.constraints.iter().any(|c| match c {
            Constraint::RigidDiaphragm { master, slaves, .. } => region
                .boundary
                .iter()
                .all(|n| n == master || slaves.contains(n)),
            _ => false,
        })
    }

    /// 二次部材（安定 ID）が属する床領域。どこにも属さなければ `None`。
    pub fn floor_region_of_beam(&self, id: SecondaryMemberId) -> Option<&FloorRegion> {
        self.floor_regions
            .iter()
            .find(|r| r.secondary_beams.iter().any(|j| j.id == id))
    }

    /// 床領域の境界多角形の内側（境界を除く）に点 `p` `[mm]` があるか。
    /// 境界座標やレベルが引けない場合は `false`。
    pub fn floor_region_contains_point(&self, id: FloorRegionId, p: [f64; 3]) -> bool {
        self.floor_region_polygon_at(id, p[2]).is_some_and(|poly| {
            crate::geom::polygon::contains_excluding_boundary(&poly, [p[0], p[1]])
        })
    }

    /// 床領域の境界多角形の内側または境界上（[`crate::geom::MEMBER_AXIS_TOL_MM`] 以内）に
    /// 点 `p` `[mm]` があるか。境界座標やレベルが引けない場合は `false`。
    pub fn floor_region_contains_point_including_boundary(
        &self,
        id: FloorRegionId,
        p: [f64; 3],
    ) -> bool {
        self.floor_region_polygon_at(id, p[2]).is_some_and(|poly| {
            crate::geom::polygon::contains_within_tol(
                &poly,
                [p[0], p[1]],
                crate::geom::MEMBER_AXIS_TOL_MM,
            )
        })
    }

    fn floor_region_polygon_at(&self, id: FloorRegionId, z_mm: f64) -> Option<Vec<[f64; 2]>> {
        let region = self.floor_regions.iter().find(|r| r.id == id)?;
        let (poly, level_mm) =
            crate::geom::polygon::floor_projection(&region.boundary_coords(self)?)?;
        if (z_mm - level_mm).abs() > crate::geom::LEVEL_TOL_MM {
            return None;
        }
        Some(poly)
    }
}

impl FloorRegion {
    /// 床領域を作る（版なし・小梁なし）。
    pub fn new(id: FloorRegionId, boundary: Vec<NodeId>) -> Self {
        FloorRegion {
            id,
            name: String::new(),
            boundary,
            secondary_beams: Vec::new(),
            slab_ids: Vec::new(),
        }
    }

    /// 境界多角形の座標列 `[mm]`。節点が引けない場合は `None`。
    pub fn boundary_coords(&self, model: &Model) -> Option<Vec<[f64; 3]>> {
        model.region_boundary_coords(&self.boundary)
    }

    /// 境界の辺 `k` の両端節点。
    pub fn edge_nodes(&self, k: usize) -> Option<[NodeId; 2]> {
        plate_boundary::edge_nodes(&self.boundary, k)
    }

    /// 領域を代表する節点（境界の先頭）。
    pub fn reference_node(&self) -> Option<NodeId> {
        self.boundary.first().copied()
    }

    /// 領域のレベル Z `[mm]`（境界座標の Z の平均）。境界が引けなければ `None`。
    pub fn level(&self, model: &Model) -> Option<f64> {
        crate::geom::polygon::mean_level_mm(&self.boundary_coords(model)?)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ids::{FloorRegionId, NodeId};

    use crate::model::assignment_fixture::model_with_nodes;

    #[test]
    fn test_boundary_coords() {
        let coords_mm = [
            [0.0, 0.0, 0.0],
            [4000.0, 0.0, 0.0],
            [4000.0, 4000.0, 0.0],
            [0.0, 4000.0, 0.0],
        ];
        let mut m = model_with_nodes(&coords_mm);
        let id = FloorRegionId(0);
        let r = FloorRegion::new(id, vec![NodeId(0), NodeId(1), NodeId(2), NodeId(3)]);
        assert_eq!(r.boundary_coords(&m).unwrap(), coords_mm);
        assert_eq!(r.level(&m), Some(0.0));
        assert_eq!(r.reference_node(), Some(NodeId(0)));
        assert_eq!(r.edge_nodes(0), Some([NodeId(0), NodeId(1)]));
        assert_eq!(r.edge_nodes(3), Some([NodeId(3), NodeId(0)]));
        assert_eq!(r.edge_nodes(4), None);

        m.floor_regions.push(r);
        let edge = [0.0, 2000.0, 0.0];
        assert!(!m.floor_region_contains_point(id, edge));
        assert!(m.floor_region_contains_point_including_boundary(id, edge));
        assert!(m.floor_region_contains_point(id, [2000.0, 2000.0, 1.0]));
        assert!(!m.floor_region_contains_point_including_boundary(id, [2000.0, 2000.0, 1.01]));
    }
}
