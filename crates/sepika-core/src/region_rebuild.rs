//! 床領域の作り直し（取り込み後・解析前・荷重同期前）。
//!
//! 大梁の区画（[`crate::region_gen::RegionBoundary`]）から床領域（[`FloorRegion`]、
//! 大梁の 1 スパン区画）を再生成し、既存の床領域と重心・レベルで対応付けて
//! 名前を引き継ぐ。**床板（[`crate::model::Slab`]）は畳まない**。
//! 各床板の帰属（どの床領域に属すか）を、床板の重心が入る床領域へ付け替えるだけである。
//! 部材がない隣り合う床板は統合する。

use crate::geom::polygon;
use crate::geom::LEVEL_TOL_MM;
use crate::ids::FloorRegionId;
use crate::model::{FloorRegion, Model, SecondaryMember, Slab};
use crate::region_gen::{generate_region_boundaries, scan_region_boundaries};
use std::collections::HashMap;

/// 重心照合で名前を引き継ぐ新旧領域の面積差の相対許容値。
pub const CENTROID_MATCH_AREA_REL: f64 = 1e-3;

pub(crate) fn matches_area(old_mm2: f64, new_mm2: f64) -> bool {
    (old_mm2 - new_mm2).abs() / new_mm2.abs().max(f64::EPSILON) < CENTROID_MATCH_AREA_REL
}

/// [`rebuild_floor_regions`] の件数報告。
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct FloorRegionRebuildReport {
    /// 検出した床領域（大梁の区画）の数。
    pub regions: usize,
    /// 旧床領域から名前を引き継いだ数。
    pub inherited: usize,
    /// 名前を引き継がなかった新しい床領域の数。
    pub new_regions: usize,
    /// 新しい床領域との対応が付かなかった旧床領域の数。
    pub unmatched_old_regions: usize,
    /// 床領域へ帰属し直した床板の数。
    pub slabs_assigned: usize,
    /// どの床領域にも収まらなかった床板の数（警告対象。削除しない）。
    pub unassigned_slabs: usize,
    /// 中点がちょうど 1 つの床領域に厳密内包されなかった小梁の本数。
    pub unassigned_beams: usize,
}

/// 床領域を大梁の区画から作り直し、名前を引き継ぎ、床板の帰属を
/// 付け替え、小梁を入れ直す。
///
/// 床板そのもの（`model.slabs`）は畳まない。どの床領域にも収まらない床板は帰属なしの
/// まま残す（警告）。
pub fn rebuild_floor_regions(model: &mut Model) -> FloorRegionRebuildReport {
    let scan = scan_region_boundaries(model);
    for r in &mut model.floor_regions {
        model.unassigned_beams.append(&mut r.secondary_beams);
    }
    let mut old_regions = std::mem::take(&mut model.floor_regions);
    let mut report = FloorRegionRebuildReport {
        regions: scan.boundaries.len(),
        unmatched_old_regions: old_regions.len(),
        ..Default::default()
    };
    let mut old_centers: Vec<_> = old_regions
        .iter()
        .map(|r| {
            let outline = FloorOutline::new(&r.boundary_coords(model)?)?;
            Some((
                polygon::centroid(&outline.xy_mm),
                outline.level_mm,
                outline.area_mm2,
            ))
        })
        .collect();

    let mut new_regions = Vec::with_capacity(report.regions);
    let mut outlines = Vec::with_capacity(report.regions);
    let mut by_boundary = HashMap::new();
    for (i, rb) in scan.boundaries.iter().enumerate() {
        let mut region = FloorRegion::new(FloorRegionId(i as u32), rb.boundary.clone());
        let outline = region
            .boundary_coords(model)
            .as_deref()
            .and_then(FloorOutline::new);
        if let Some(new) = &outline {
            let best = old_centers
                .iter()
                .enumerate()
                .filter_map(|(j, &old)| {
                    let (center_mm, level_mm, area_mm2) = old?;
                    (rb.is_same_level(level_mm) && new.contains(center_mm)).then_some((j, area_mm2))
                })
                .min_by(|(_, a), (_, b)| a.total_cmp(b));
            if let Some((j, area_mm2)) = best {
                old_centers[j] = None;
                report.unmatched_old_regions -= 1;
                if matches_area(area_mm2, new.area_mm2) {
                    region.name = std::mem::take(&mut old_regions[j].name);
                    report.inherited += 1;
                }
            }
        }
        by_boundary.entry(rb.boundary.as_slice()).or_insert(i);
        new_regions.push(region);
        outlines.push(outline);
    }
    report.new_regions = report.regions - report.inherited;

    let mut previous = HashMap::new();
    for region in &old_regions {
        for &id in &region.slab_ids {
            previous.entry(id).or_insert(region.boundary.as_slice());
        }
    }
    for slab in &model.slabs {
        let Some((center_mm, level_mm)) = slab_center(model, slab) else {
            continue;
        };
        // 同じ境界に残る床板は、段差のある床でも従来の帰属を優先する。
        let owner = previous
            .get(&slab.id)
            .and_then(|boundary| by_boundary.get(boundary))
            .copied()
            .filter(|&i| outlines[i].as_ref().is_some_and(|r| r.contains(center_mm)))
            .or_else(|| {
                regions_containing(&outlines, center_mm, level_mm)
                    .min_by(|(_, a), (_, b)| a.area_mm2.total_cmp(&b.area_mm2))
                    .map(|(i, _)| i)
            });
        if let Some(i) = owner {
            new_regions[i].slab_ids.push(slab.id);
            report.slabs_assigned += 1;
        }
    }
    report.unassigned_slabs = model.slabs.len() - report.slabs_assigned;
    model.floor_regions = new_regions;
    report.unassigned_beams = assign_beams(model, &scan.boundaries, &outlines);

    report
}

/// 現状の床領域で、中点がちょうど 1 領域に厳密内包されない小梁の本数
/// 片持ち小梁は数えない。
pub fn unassigned_beam_count(model: &Model) -> usize {
    model
        .unassigned_beams
        .iter()
        .filter(|sm| !sm.is_cantilever())
        .count()
}

/// 大梁または小梁で囲まれた床板（`Enclosed`）で、重心がどの床領域にも入らないものの件数。
pub fn floating_slab_count(model: &Model) -> usize {
    let regions = generate_region_boundaries(model);
    model
        .slabs
        .iter()
        .filter(|s| {
            let Some((cxy, z)) = slab_center(model, s) else {
                return true;
            };
            !regions
                .iter()
                .any(|r| r.is_same_level(z) && r.contains(model, cxy))
        })
        .count()
}

struct FloorOutline {
    xy_mm: Vec<[f64; 2]>,
    level_mm: f64,
    area_mm2: f64,
}

impl FloorOutline {
    fn new(coords_mm: &[[f64; 3]]) -> Option<Self> {
        if coords_mm.len() < 3 {
            return None;
        }
        let xy_mm: Vec<_> = coords_mm.iter().map(|c| [c[0], c[1]]).collect();
        Some(Self {
            area_mm2: polygon::area(&xy_mm),
            xy_mm,
            level_mm: coords_mm.iter().map(|c| c[2]).sum::<f64>() / coords_mm.len() as f64,
        })
    }

    fn contains(&self, xy_mm: [f64; 2]) -> bool {
        polygon::contains_excluding_boundary(&self.xy_mm, xy_mm)
    }
}

fn slab_center(model: &Model, slab: &Slab) -> Option<([f64; 2], f64)> {
    let outline = FloorOutline::new(&slab.boundary_coords(model)?)?;
    Some((polygon::centroid(&outline.xy_mm), outline.level_mm))
}

fn beam_midpoint(model: &Model, sm: &SecondaryMember) -> Option<([f64; 2], f64)> {
    let (a, b) = model.secondary_member_end_points(sm)?;
    Some((
        [(a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5],
        (a[2] + b[2]) * 0.5,
    ))
}

fn regions_containing(
    outlines: &[Option<FloorOutline>],
    xy_mm: [f64; 2],
    level_mm: f64,
) -> impl Iterator<Item = (usize, &FloorOutline)> {
    outlines.iter().enumerate().filter_map(move |(i, outline)| {
        let r = outline.as_ref()?;
        ((r.level_mm - level_mm).abs() <= LEVEL_TOL_MM && r.contains(xy_mm)).then_some((i, r))
    })
}

fn assign_beams(
    model: &mut Model,
    boundaries: &[crate::region_gen::RegionBoundary],
    outlines: &[Option<FloorOutline>],
) -> usize {
    // 他の小梁を支持する小梁も全て参照できる間に位置を解決する。
    let midpoints: Vec<_> = model
        .unassigned_beams
        .iter()
        .map(|sm| beam_midpoint(model, sm))
        .collect();
    let beams = std::mem::take(&mut model.unassigned_beams);
    let mut unassigned = 0;
    for (sm, midpoint) in beams.into_iter().zip(midpoints) {
        let edge = crate::model::SupportMemberId::Secondary(sm.id);
        if let Some(owner) = boundaries
            .iter()
            .position(|region| region.edges.contains(&edge))
        {
            model.floor_regions[owner].secondary_beams.push(sm);
            continue;
        }
        let counted = !sm.is_cantilever();
        let Some((xy, z)) = midpoint else {
            if counted {
                unassigned += 1;
            }
            model.unassigned_beams.push(sm);
            continue;
        };
        let mut hits = regions_containing(outlines, xy, z);
        if let (Some((i, _)), None) = (hits.next(), hits.next()) {
            model.floor_regions[i].secondary_beams.push(sm);
        } else {
            if counted {
                unassigned += 1;
            }
            model.unassigned_beams.push(sm);
        }
    }
    unassigned
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ids::{ElemId, FloorRegionId, NodeId, SectionId, SlabId};
    use crate::model::{
        AreaLoad, DistributionMethod, ElementData, ElementKind, EndCondition, ForceRegime,
        LocalAxis, Node, SecondaryMember, SecondaryMemberKind, Slab, SlabPlate,
    };
    use crate::region_gen::generate_region_boundaries;
    use crate::section_shape::SectionShape;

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

    fn element_beam(id: u32, i: u32, j: u32) -> ElementData {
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

    fn plate(section: Option<SectionId>, loads: Vec<AreaLoad>) -> SlabPlate {
        SlabPlate {
            datum: Default::default(),
            fixed_reinforcement: None,
            top_reinforcement: None,
            section,
            loads,
            usage: None,
            method: DistributionMethod::TriTrapezoid,
            one_way: None,
        }
    }

    /// 境界節点列で囲まれた床板と割当領域を追加する（テスト用）。
    fn push_enclosed(model: &mut Model, boundary: &[u32], plate: SlabPlate) -> SlabId {
        let nodes: Vec<NodeId> = boundary.iter().map(|i| NodeId(*i)).collect();
        model.add_enclosed_slab_from_nodes(&nodes, plate)
    }

    fn push_slab_section(model: &mut Model, thickness: f64) -> SectionId {
        let id = SectionId(model.sections.len() as u32);
        model.sections.push(crate::model::Section {
            frame_use: Some(crate::model::FrameSectionUse::Slab),
            ..SectionShape::RcSlab { thickness }.to_section(id, format!("S{thickness:.0}"))
        });
        id
    }

    fn secondary_beam(id: u32, coords: [[f64; 3]; 2]) -> SecondaryMember {
        SecondaryMember {
            display_local_axis: None,
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            gravity_end_shares: None,
            post_distances: None,
            lateral_bracing_exclusions: None,
            kind: SecondaryMemberKind::Beam,
            ends: crate::model::SecondaryMemberEnds::Detached(coords),
            section: None,
            name: format!("J{id}"),
            id: crate::ids::SecondaryMemberId(id),
        }
    }

    fn beam_of(model: &Model, id: u32, i: u32, j: u32) -> SecondaryMember {
        secondary_beam(
            id,
            [model.nodes[i as usize].coord, model.nodes[j as usize].coord],
        )
    }

    /// 4 辺の大梁で閉じた 1 面。上下辺の中間節点に小梁 1 本、床板 2 枚（両方とも保たれる）。
    fn two_piece_square() -> Model {
        let mut model = Model::default();
        for (i, (x, y)) in [
            (0.0, 0.0),
            (2000.0, 0.0),
            (4000.0, 0.0),
            (4000.0, 4000.0),
            (2000.0, 4000.0),
            (0.0, 4000.0),
        ]
        .into_iter()
        .enumerate()
        {
            model.nodes.push(node(i as u32, x, y, 0.0));
        }
        model.elements.extend([
            element_beam(0, 0, 1),
            element_beam(1, 1, 2),
            element_beam(2, 2, 3),
            element_beam(3, 3, 4),
            element_beam(4, 4, 5),
            element_beam(5, 5, 0),
        ]);
        let sid = push_slab_section(&mut model, 150.0);
        // 中央小梁は割当領域の境界支持部材になるため、両端を大梁へアンカーした
        // `Supported` で持つ（`Detached` は境界支持部材にしない）。
        let mut central = secondary_beam(0, [[2000.0, 0.0, 0.0], [2000.0, 4000.0, 0.0]]);
        central.ends = crate::model::SecondaryMemberEnds::Supported([
            crate::model::SecondaryMemberAnchor {
                support: crate::model::SupportMemberId::Primary(ElemId(0)),
                position: 1.0,
            },
            crate::model::SecondaryMemberAnchor {
                support: crate::model::SupportMemberId::Primary(ElemId(3)),
                position: 1.0,
            },
        ]);
        model.unassigned_beams.push(central);
        push_enclosed(&mut model, &[0, 1, 4, 5], plate(Some(sid), Vec::new()));
        push_enclosed(&mut model, &[1, 2, 3, 4], plate(Some(sid), Vec::new()));
        model
    }

    #[test]
    fn 大梁の途中に小梁を掛けて分割した床板は中間節点がなくても浮かない() {
        use crate::model::{
            PlateAssignment, SecondaryMemberAnchor, SecondaryMemberEnds, SupportMemberId,
        };
        let mut model = Model::default();
        for (i, (x, y)) in [(0., 0.), (6000., 0.), (6000., 5400.), (0., 5400.)]
            .into_iter()
            .enumerate()
        {
            let id = i as u32;
            model.nodes.push(node(id, x, y, 0.));
            model.elements.push(element_beam(id, id, (id + 1) % 4));
        }
        let mut beam = secondary_beam(0, [[0.; 3]; 2]);
        beam.ends = SecondaryMemberEnds::Supported([0, 2].map(|id| SecondaryMemberAnchor {
            support: SupportMemberId::Primary(ElemId(id)),
            position: 0.5,
        }));
        model.unassigned_beams.push(beam);
        model.rebuild_floor_assignment_regions();
        assert_eq!(model.floor_assignment_regions.regions.len(), 2);
        for region in &mut model.floor_assignment_regions.regions {
            let id = SlabId(model.slabs.len() as u32);
            model.slabs.push(Slab {
                id,
                plate: plate(None, Vec::new()),
                reference_story: None,
                vertical_eccentricity_mm: None,
            });
            region.assignment = PlateAssignment::Plate(id);
        }
        assert_eq!(floating_slab_count(&model), 0);
        model.unassigned_beams.clear();
        assert_eq!(floating_slab_count(&model), 2);
    }

    #[test]
    fn test_two_piece_square_keeps_both_slabs_in_one_region() {
        let mut model = two_piece_square();
        assert_eq!(generate_region_boundaries(&model).len(), 1);
        let report = rebuild_floor_regions(&mut model);
        assert_eq!(model.floor_regions.len(), 1, "床領域は 1 つ");
        assert_eq!(model.slabs.len(), 2, "床板は畳まず 2 枚のまま");
        assert_eq!(model.floor_regions[0].slab_ids, [SlabId(0), SlabId(1)]);
        assert_eq!(
            model.floor_regions[0].secondary_beams.len(),
            1,
            "中央小梁が属する"
        );
        assert_eq!(
            model.floor_regions[0].secondary_beams[0].id,
            crate::ids::SecondaryMemberId(0)
        );
        assert_eq!(report.regions, 1);
        assert_eq!(report.slabs_assigned, 2);
        let first_regions = model.floor_regions.clone();
        let first_slabs = model.slabs.clone();
        let first_nodes = model.nodes.len();
        assert_eq!(model.beams().count(), 1, "小梁は未割当と床領域で重複しない");
        rebuild_floor_regions(&mut model);
        assert_eq!(model.floor_regions, first_regions);
        assert_eq!(model.slabs, first_slabs);
        assert_eq!(model.nodes.len(), first_nodes);
        assert_eq!(model.beams().count(), 1, "再実行でも小梁は重複しない");
    }

    #[test]
    fn 外周と中庭に重なる床板は既存境界を優先し新規なら面積の小さい側に割り当てる() {
        let mut model = Model::default();
        let outer = [(0.0, 0.0), (8000.0, 0.0), (8000.0, 8000.0), (0.0, 8000.0)];
        let inner = [
            (2000.0, 2000.0),
            (6000.0, 2000.0),
            (6000.0, 6000.0),
            (2000.0, 6000.0),
        ];
        for (i, (x, y)) in outer.into_iter().enumerate() {
            model.nodes.push(node(i as u32, x, y, 0.0));
        }
        for (i, (x, y)) in inner.into_iter().enumerate() {
            model.nodes.push(node(4 + i as u32, x, y, 0.0));
        }
        model.elements.extend([
            element_beam(0, 0, 1),
            element_beam(1, 1, 2),
            element_beam(2, 2, 3),
            element_beam(3, 3, 0),
            element_beam(4, 4, 5),
            element_beam(5, 5, 6),
            element_beam(6, 6, 7),
            element_beam(7, 7, 4),
        ]);
        assert_eq!(generate_region_boundaries(&model).len(), 2);
        let slab = push_enclosed(&mut model, &[4, 5, 6, 7], plate(None, vec![]));
        model.unassigned_beams.push(secondary_beam(
            0,
            [[3000.0, 4000.0, 0.0], [5000.0, 4000.0, 0.0]],
        ));

        let first = rebuild_floor_regions(&mut model);
        assert_eq!(model.floor_regions.len(), 2);
        assert_eq!((first.regions, first.new_regions), (2, 2));
        assert_eq!((first.slabs_assigned, first.unassigned_beams), (1, 1));
        assert!(model.floor_regions[0].boundary.contains(&NodeId(0)));
        assert!(model.floor_regions[0].slab_ids.is_empty());
        assert_eq!(model.floor_regions[1].slab_ids, [slab]);

        model.floor_regions[1].slab_ids.clear();
        model.floor_regions[0].slab_ids.push(slab);
        model.floor_regions.reverse();
        let next = rebuild_floor_regions(&mut model);
        assert_eq!(
            (next.regions, next.slabs_assigned, next.unassigned_beams),
            (2, 1, 1)
        );
        assert_eq!(model.floor_regions[0].slab_ids, [slab]);
        assert!(model.floor_regions[1].slab_ids.is_empty());
    }

    #[test]
    fn 重心が内部にあっても面積差が新領域の千分の一に達したら名前を引き継がない() {
        for (depth_mm, name) in [(3997.0, "事務室"), (3996.0, "")] {
            let mut model = two_piece_square();
            model.nodes.push(node(6, 4000.0, depth_mm, 0.0));
            model.nodes.push(node(7, 0.0, depth_mm, 0.0));
            let mut old = FloorRegion::new(
                FloorRegionId(0),
                vec![NodeId(0), NodeId(2), NodeId(6), NodeId(7)],
            );
            old.name = "事務室".into();
            model.floor_regions.push(old);
            let report = rebuild_floor_regions(&mut model);
            assert_eq!(report.unmatched_old_regions, 0);
            assert_eq!(model.floor_regions[0].name, name, "{depth_mm}");
        }
    }

    #[test]
    fn 境界の節点が増えても床領域の名前と床板の荷重を引き継ぐ() {
        let mut model = Model::default();
        for (i, (x, y)) in [(0.0, 0.0), (4000.0, 0.0), (4000.0, 4000.0), (0.0, 4000.0)]
            .into_iter()
            .enumerate()
        {
            model.nodes.push(node(i as u32, x, y, 0.0));
        }
        model.elements.extend([
            element_beam(0, 0, 1),
            element_beam(1, 1, 2),
            element_beam(2, 2, 3),
            element_beam(3, 3, 0),
        ]);
        let sid = push_slab_section(&mut model, 150.0);
        push_enclosed(
            &mut model,
            &[0, 1, 2, 3],
            plate(
                Some(sid),
                vec![AreaLoad {
                    kind: "仕上げ".into(),
                    value: 0.001,
                }],
            ),
        );
        let mut r = FloorRegion::new(
            FloorRegionId(0),
            vec![NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
        );
        r.name = "階段室".into();
        model.floor_regions.push(r);

        model.nodes.push(node(4, 2000.0, 0.0, 0.0));
        model.elements[0] = element_beam(0, 0, 4);
        model.elements.push(element_beam(4, 4, 1));

        rebuild_floor_regions(&mut model);
        assert_eq!(model.floor_regions.len(), 1);
        assert_eq!(model.floor_regions[0].name, "階段室");
        assert_eq!(model.slabs.len(), 1, "床板は畳まずそのまま残る");
        assert_eq!(
            model.slabs[0].plate.loads,
            vec![AreaLoad {
                kind: "仕上げ".into(),
                value: 0.001,
            }]
        );
    }

    #[test]
    fn test_beam_outside_building_is_unassigned() {
        let mut model = two_piece_square();
        model.nodes.push(node(6, 10000.0, 0.0, 0.0));
        model.nodes.push(node(7, 10000.0, 4000.0, 0.0));
        model.unassigned_beams.push(beam_of(&model, 1, 6, 7));
        let report = rebuild_floor_regions(&mut model);
        assert_eq!(
            model.floor_regions[0].secondary_beams.len(),
            1,
            "領域内小梁"
        );
        assert_eq!(
            model.unassigned_beams.len(),
            1,
            "所属なし小梁は unassigned へ"
        );
        assert_eq!(report.unassigned_beams, 1);
    }

    #[test]
    fn test_unreferenced_enclosed_slab_stays_unassigned_with_zero_or_two_girders() {
        for two_girders in [false, true] {
            let mut model = Model::default();
            for (i, (x, y)) in [(0.0, 0.0), (4000.0, 0.0), (4000.0, 4000.0), (0.0, 4000.0)]
                .into_iter()
                .enumerate()
            {
                model.nodes.push(node(i as u32, x, y, 0.0));
            }
            if two_girders {
                model.elements.push(element_beam(0, 0, 1));
                model.elements.push(element_beam(1, 0, 3));
            }
            let sid = push_slab_section(&mut model, 150.0);
            model.slabs.push(Slab {
                id: SlabId(0),
                plate: plate(Some(sid), Vec::new()),
                reference_story: None,
                vertical_eccentricity_mm: None,
            });
            let report = rebuild_floor_regions(&mut model);
            assert_eq!(model.floor_regions.len(), 0, "two_girders={two_girders}");
            assert_eq!(model.slabs.len(), 1, "床板は削除しない");
            assert_eq!(report.unassigned_slabs, 1);
        }
    }

    #[test]
    fn 張出し二本の先端を結ぶ小梁と中間小梁は同じ床領域に属する() {
        use crate::model::{
            SecondaryMemberAnchor as Anchor,
            SecondaryMemberEnds::Supported,
            SupportMemberId::{Primary, Secondary},
        };
        let mut m = Model::default();
        for (i, (x, y)) in [(0., 0.), (0., 4000.), (-1400., 0.), (-1400., 4000.)]
            .into_iter()
            .enumerate()
        {
            m.nodes.push(node(i as u32, x, y, 0.));
        }
        m.elements.extend([
            element_beam(0, 0, 1),
            element_beam(1, 0, 2),
            element_beam(2, 3, 1),
        ]);
        let mut tie = secondary_beam(0, [[0.; 3]; 2]);
        tie.ends = Supported([
            Anchor {
                support: Primary(ElemId(1)),
                position: 1.,
            },
            Anchor {
                support: Primary(ElemId(2)),
                position: 0.,
            },
        ]);
        let mut rib = secondary_beam(1, [[0.; 3]; 2]);
        rib.ends = Supported([
            Anchor {
                support: Secondary(tie.id),
                position: 0.5,
            },
            Anchor {
                support: Primary(ElemId(0)),
                position: 0.5,
            },
        ]);
        m.unassigned_beams.extend([rib, tie]);
        for _ in 0..2 {
            let report = rebuild_floor_regions(&mut m);
            assert_eq!((report.regions, report.unassigned_beams), (1, 0));
            assert_eq!(m.floor_regions[0].secondary_beams.len(), 2);
        }
        m.floor_regions[0].secondary_beams.retain(|v| v.id.0 != 0);
        assert_eq!(rebuild_floor_regions(&mut m).regions, 0);
    }
}
