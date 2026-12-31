//! 壁領域の作り直し（取り込み後・解析前・荷重同期前）。`region_rebuild.rs`（床側）の
//! 壁側版。
//!
//! 柱・梁が囲む鉛直構面内の閉領域（[`crate::region_gen::wall::WallRegionBoundary`]）
//! から壁領域（[`WallRegion`]）を再生成し、既存の壁領域と構面・重心・面積で
//! 対応付けて名前を引き継ぐ。構面判定は候補の全頂点で行い、内包判定には
//! 局所座標の多角形重心を用いる。**壁版（[`crate::model::WallPlate`]）は畳まない**。柱・梁で
//! 囲まれた壁版の帰属（どの壁領域に属すか）を、
//! 壁版の重心が入る壁領域へ付け替えるだけである（`rebuild_floor_regions` と同じ方針）。
//!
//! **床側との違い**: 床は「同じレベル Z」で新旧の床領域を対応付けるが、壁は構面
//! （直線）ごとに閉領域が現れるため、候補の全頂点が「同じ構面上にあるか」
//! （[`WallRegionBoundary::is_same_plane`]）で絞り込んでから、構面内の局所座標 `(s, z)`
//! で多角形重心・内包を判定する。間柱は毎回入れ直す。

use crate::geom::polygon;
use crate::ids::WallRegionId;
use crate::model::{Model, WallRegion};
use crate::region_gen::wall::{scan_wall_region_boundaries, WallRegionBoundary};
use crate::region_rebuild::matches_area;
pub use crate::region_rebuild::CENTROID_MATCH_AREA_REL;

/// [`rebuild_wall_regions`] の件数報告。
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct WallRegionRebuildReport {
    /// 検出した壁領域（柱・梁が囲む鉛直構面内の閉領域）の数。
    pub regions: usize,
    /// 旧壁領域から名前を引き継いだ数。
    pub inherited: usize,
    /// 名前を引き継がなかった新しい壁領域の数。
    pub new_regions: usize,
    /// 新しい壁領域との対応が付かなかった旧壁領域の数。
    pub unmatched_old_regions: usize,
    /// 壁領域へ帰属し直した壁版の数。
    pub wall_plates_assigned: usize,
    /// どの壁領域にも収まらなかった囲まれた壁版の数（警告対象。削除しない）。
    pub unassigned_wall_plates: usize,
    /// 中点がちょうど 1 つの壁領域に厳密内包されなかった間柱（Post）の本数。
    pub unassigned_posts: usize,
}

/// 現状の壁領域で、中点がちょうど 1 領域に厳密内包されない間柱の本数。
pub fn unassigned_post_count(model: &Model) -> usize {
    model.unassigned_posts.len()
}

/// 壁領域を柱・梁が囲む鉛直構面内の閉領域から作り直し、名前を引き継ぎ、
/// 壁版の帰属を付け替える。
/// 割当境界と壁版の仕様を保持し、壁領域に収まらない壁版も削除しない。
pub fn rebuild_wall_regions(model: &mut Model) -> WallRegionRebuildReport {
    let scan = scan_wall_region_boundaries(model);
    for r in &mut model.wall_regions {
        model.unassigned_posts.append(&mut r.posts);
    }
    let mut old_regions = std::mem::take(&mut model.wall_regions);
    let mut report = WallRegionRebuildReport {
        regions: scan.boundaries.len(),
        unmatched_old_regions: old_regions.len(),
        ..Default::default()
    };
    let mut old_coords: Vec<_> = old_regions
        .iter()
        .map(|r| r.boundary_coords(model))
        .collect();
    let mut plates: Vec<_> = model
        .wall_plates
        .iter()
        .filter_map(|plate| {
            let coords_mm = plate
                .boundary_nodes(model)?
                .iter()
                .map(|id| model.nodes.get(id.index()).map(|node| node.coord))
                .collect::<Option<Vec<_>>>()?;
            Some((plate.id, coords_mm))
        })
        .collect();

    let mut new_regions = Vec::with_capacity(report.regions);
    // 同じ構面でも原点や方向が異なると、投影した座標を共有できない。
    for plane in scan
        .boundaries
        .chunk_by(|a, b| a.plane_origin == b.plane_origin && a.plane_direction == b.plane_direction)
    {
        let centers: Vec<_> = old_coords
            .iter()
            .enumerate()
            .filter_map(|(i, coords)| {
                let coords_mm = coords.as_deref()?;
                let center_mm = local_center(&plane[0], coords_mm)?;
                Some((i, center_mm, polygon::area_3d(coords_mm)))
            })
            .collect();
        let polygons: Vec<_> = plane
            .iter()
            .map(|rb| rb.local_polygon(model).unwrap_or_default())
            .collect();
        let first = new_regions.len();
        for (rb, outline_mm) in plane.iter().zip(&polygons) {
            let id = WallRegionId(new_regions.len() as u32);
            let mut region = WallRegion::new(id, rb.boundary.clone());
            let best = centers
                .iter()
                .filter(|(i, center_mm, _)| {
                    old_coords[*i].is_some()
                        && polygon::contains_excluding_boundary(outline_mm, *center_mm)
                })
                .min_by(|a, b| a.2.total_cmp(&b.2));
            if let Some(&(i, _, area_mm2)) = best {
                old_coords[i] = None;
                report.unmatched_old_regions -= 1;
                if matches_area(area_mm2, rb.area(model)) {
                    region.name = std::mem::take(&mut old_regions[i].name);
                    report.inherited += 1;
                }
            }
            new_regions.push(region);
        }

        // 壁版の実面積は候補の構面によらないので、同順位の先頭を採る。
        plates.retain(|(id, coords_mm)| {
            let Some(center_mm) = local_center(&plane[0], coords_mm) else {
                return true;
            };
            let Some(i) = polygons
                .iter()
                .position(|outline| polygon::contains_excluding_boundary(outline, center_mm))
            else {
                return true;
            };
            new_regions[first + i].wall_plate_ids.push(*id);
            report.wall_plates_assigned += 1;
            false
        });
    }
    report.new_regions = report.regions - report.inherited;
    report.unassigned_wall_plates = model.wall_plates.len() - report.wall_plates_assigned;
    model.wall_regions = new_regions;
    report.unassigned_posts = assign_posts(model, &scan.boundaries);

    report
}

fn local_center(rb: &WallRegionBoundary, coords_mm: &[[f64; 3]]) -> Option<[f64; 2]> {
    if coords_mm.len() < 3 || !coords_mm.iter().all(|p| rb.is_same_plane([p[0], p[1]])) {
        return None;
    }
    let projected_mm: Vec<_> = coords_mm.iter().map(|&p| rb.project(p)).collect();
    Some(polygon::centroid(&projected_mm))
}

fn assign_posts(model: &mut Model, boundaries: &[WallRegionBoundary]) -> usize {
    let posts = std::mem::take(&mut model.unassigned_posts);
    let mut unassigned = 0;
    for sm in posts {
        let Some((a, b)) = model.secondary_member_end_points(&sm) else {
            model.unassigned_posts.push(sm);
            unassigned += 1;
            continue;
        };
        let midpoint = [(a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5];
        let coord = [midpoint[0], midpoint[1], (a[2] + b[2]) * 0.5];
        let mut hits = boundaries
            .iter()
            .enumerate()
            .filter(|(_, rb)| rb.is_same_plane(midpoint) && rb.contains(model, rb.project(coord)));
        if let (Some((i, _)), None) = (hits.next(), hits.next()) {
            model.wall_regions[i].posts.push(sm);
        } else {
            model.unassigned_posts.push(sm);
            unassigned += 1;
        }
    }
    unassigned
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ids::{ElemId, NodeId, WallPlateId};
    use crate::model::{
        ElementData, ElementKind, EndCondition, ForceRegime, LocalAxis, Node, WallPlate,
    };

    fn node(id: u32, x: f64, y: f64, z: f64) -> Node {
        Node {
            id: NodeId(id),
            coord: [x, y, z],
            restraint: Default::default(),
            mass: None,
            story: None,
            support_spring: None,
        }
    }

    fn beam(id: u32, i: u32, j: u32) -> ElementData {
        ElementData {
            id: ElemId(id),
            kind: ElementKind::Beam,
            nodes: [NodeId(i), NodeId(j)].into_iter().collect(),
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

    /// 境界節点で囲まれた壁版を割当領域へ割り当てる（テスト用）。
    fn push_enclosed(model: &mut Model, boundary: &[u32]) {
        let nodes: Vec<NodeId> = boundary.iter().map(|i| NodeId(*i)).collect();
        model.add_enclosed_wall_plate_from_nodes(
            &nodes,
            WallPlate {
                opening_height_uses_beam_tops: false,
                dl_support: None,
                self_weight_shares: Vec::new(),
                id: WallPlateId(0),
                section: None,
                opening_weight: 0.0,
                openings: vec![],
                loads: vec![],
                slit: Default::default(),
            },
        );
    }

    /// 柱 2 本・梁 2 本（頂部・柱脚）で閉じた矩形（4m×3m、Y=0 面）を持つ最小モデル。
    fn one_bay_wall_model() -> Model {
        let mut model = Model::default();
        model.nodes.push(node(0, 0.0, 0.0, 0.0));
        model.nodes.push(node(1, 4000.0, 0.0, 0.0));
        model.nodes.push(node(2, 4000.0, 0.0, 3000.0));
        model.nodes.push(node(3, 0.0, 0.0, 3000.0));
        model.elements.push(beam(0, 0, 3));
        model.elements.push(beam(1, 1, 2));
        model.elements.push(beam(2, 3, 2));
        model.elements.push(beam(3, 0, 1));
        model
    }

    fn post(x_mm: f64) -> crate::model::SecondaryMember {
        crate::model::SecondaryMember {
            display_local_axis: None,
            id: crate::ids::SecondaryMemberId(0),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            gravity_end_shares: None,
            post_distances: None,
            lateral_bracing_exclusions: None,
            kind: crate::model::SecondaryMemberKind::Post,
            ends: crate::model::SecondaryMemberEnds::Detached([
                [x_mm, 0.0, 0.0],
                [x_mm, 0.0, 3000.0],
            ]),
            section: None,
            name: "P1".into(),
        }
    }

    #[test]
    fn 矩形の壁領域は再構築で名前を引き継ぎ境界上の間柱を未所属にする() {
        let mut model = one_bay_wall_model();
        let first = rebuild_wall_regions(&mut model);
        assert_eq!(
            (first.regions, first.new_regions, first.inherited),
            (1, 1, 0)
        );
        assert_eq!(model.wall_regions.len(), 1);
        assert_eq!(model.wall_regions[0].id, WallRegionId(0));
        assert_eq!(model.wall_regions[0].boundary.len(), 4);
        assert!(model.validate().is_ok(), "{:?}", model.validate());

        model.wall_regions[0].name = "西面耐震壁".into();
        model.unassigned_posts.push(post(0.0));
        let next = rebuild_wall_regions(&mut model);
        assert_eq!(
            (next.inherited, next.new_regions, next.unmatched_old_regions),
            (1, 0, 0)
        );
        assert_eq!(model.wall_regions[0].name, "西面耐震壁");
        assert!(model.wall_regions[0].posts.is_empty());
        assert_eq!(next.unassigned_posts, 1);
        assert_eq!(model.unassigned_posts, [post(0.0)]);
    }

    #[test]
    fn 旧壁領域の頂点が一つでも構面から外れたら未対応に数える() {
        let mut model = one_bay_wall_model();
        model.nodes.push(node(4, 4000.0, 3000.0, 3000.0));
        model.wall_regions.push(WallRegion::new(
            WallRegionId(0),
            vec![NodeId(0), NodeId(1), NodeId(4), NodeId(3)],
        ));
        let report = rebuild_wall_regions(&mut model);
        assert_eq!((report.new_regions, report.unmatched_old_regions), (1, 1));
    }

    #[test]
    fn l形の壁領域は頂点平均が辺上でも面積重心で名前を引き継ぐ() {
        let mut model = Model::default();
        for (id, (s, z)) in [
            (0, (0.0, 0.0)),
            (1, (4000.0, 0.0)),
            (2, (4000.0, 1500.0)),
            (3, (2000.0, 1500.0)),
            (4, (2000.0, 4000.0)),
            (5, (0.0, 4000.0)),
        ] {
            model.nodes.push(node(id, s, 0.0, z));
        }
        for i in 0..6 {
            model.elements.push(beam(i, i, (i + 1) % 6));
        }
        let mut old = WallRegion::new(WallRegionId(0), (0..6).map(NodeId).collect());
        old.name = "段差壁".into();
        model.wall_regions.push(old);

        let report = rebuild_wall_regions(&mut model);
        assert_eq!(report.inherited, 1);
        assert_eq!(model.wall_regions[0].name, "段差壁");
    }

    #[test]
    fn test_rebuild_assigns_internal_post_only() {
        let mut model = one_bay_wall_model();
        model.nodes.push(node(4, 2000.0, 0.0, 0.0));
        model.nodes.push(node(5, 2000.0, 0.0, 3000.0));
        model.unassigned_posts.push(post(2000.0));

        let report = rebuild_wall_regions(&mut model);

        assert_eq!(report.unassigned_posts, 0);
        assert_eq!(model.wall_regions.len(), 1);
        assert_eq!(model.wall_regions[0].posts.len(), 1);
        assert_eq!(
            model.wall_regions[0].posts[0].id,
            crate::ids::SecondaryMemberId(0)
        );
    }

    #[test]
    fn 壁版の重心を含む壁領域が増えても先頭の一つだけに割り当てる() {
        let mut model = one_bay_wall_model();
        push_enclosed(&mut model, &[0, 1, 2, 3]);
        let report = rebuild_wall_regions(&mut model);
        assert_eq!(report.wall_plates_assigned, 1);
        assert_eq!(report.unassigned_wall_plates, 0);
        assert_eq!(model.wall_regions[0].wall_plate_ids, vec![WallPlateId(0)]);
        assert!(model.validate().is_ok(), "{:?}", model.validate());

        for (id, x_mm, z_mm) in [
            (4, 1000.0, 500.0),
            (5, 3000.0, 500.0),
            (6, 3000.0, 2500.0),
            (7, 1000.0, 2500.0),
        ] {
            model.nodes.push(node(id, x_mm, 0.0, z_mm));
            model.elements.push(beam(id, id, 4 + (id + 1) % 4));
        }
        let next = rebuild_wall_regions(&mut model);
        assert_eq!(
            (next.regions, next.inherited, next.wall_plates_assigned),
            (2, 1, 1)
        );
        assert!(model.wall_regions[0].boundary.contains(&NodeId(0)));
        assert_eq!(model.wall_regions[0].wall_plate_ids, [WallPlateId(0)]);
        assert!(model.wall_regions[1].wall_plate_ids.is_empty());
    }
}
