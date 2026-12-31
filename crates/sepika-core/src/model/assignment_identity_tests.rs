use super::*;
use crate::model::assignment_fixture as fixture;

#[test]
fn 版の未割当は参照検査を通ってもモデル全体の検証では拒否する() {
    let mut floor = fixture::with_plate(false);
    floor.floor_assignment_regions.regions.clear();
    let mut wall = fixture::with_plate(true);
    wall.wall_assignment_regions.regions.clear();
    for (model, reason) in [
        (floor, "Slab 0 はどの床板割当領域にも割り当てられていない"),
        (
            wall,
            "WallPlate 0 はどの壁版割当領域にも割り当てられていない",
        ),
    ] {
        model.validate_reference_ids().unwrap();
        assert_eq!(model.validate(), Err(CoreError::DanglingRef(reason.into())));
    }
}

#[test]
fn 壁版は節点の順序が違っても未設定だけに割り当てる() {
    let mut model = fixture::with_plate(true);
    let mut plate = model.wall_plates[0].clone();
    plate.id = WallPlateId(8);
    plate.opening_height_uses_beam_tops = true;
    model.retain_wall_plates(|_| false);
    let nodes = [NodeId(2), NodeId(1), NodeId(0), NodeId(3)];
    model.wall_assignment_regions.regions[0].assignment = PlateAssignment::NoPlate;
    assert_eq!(
        model.assign_enclosed_wall_plate_to_matching_region(&nodes, plate.clone()),
        None
    );
    assert!(model.wall_plates.is_empty());
    model.wall_assignment_regions.regions[0].assignment = PlateAssignment::Unset;
    assert_eq!(
        model.assign_enclosed_wall_plate_to_matching_region(&nodes, plate),
        Some(WallPlateId(0))
    );
    assert_eq!(model.wall_plates[0].id, WallPlateId(0));
    assert!(!model.wall_plates[0].opening_height_uses_beam_tops);
    assert_eq!(model.wall_plates[0].opening_weight, 1234.);
    model.validate().unwrap();
}

#[test]
fn 壁版の水平辺は両端支持の小梁を逆向きにも使う() {
    let mut model = fixture::with_plate(true);
    let plate = model.wall_plates.remove(0);
    model.wall_assignment_regions.regions.clear();
    model.elements[2].kind = crate::model::ElementKind::Brace;
    let mut beam = fixture::divider(false);
    beam.ends = SecondaryMemberEnds::Supported([
        SecondaryMemberAnchor {
            support: SupportMemberId::Primary(ElemId(3)),
            position: 0.,
        },
        SecondaryMemberAnchor {
            support: SupportMemberId::Primary(ElemId(1)),
            position: 1.,
        },
    ]);
    model.unassigned_beams.push(beam);
    model.add_enclosed_wall_plate_from_nodes(&[NodeId(0), NodeId(1), NodeId(2), NodeId(3)], plate);
    let edge = &model.wall_assignment_regions.regions[0].boundary[2];
    assert_eq!(
        edge.support,
        SupportMemberId::Secondary(SecondaryMemberId(0))
    );
    assert_eq!(edge.span, [1., 0.]);
    assert_eq!(model.elements.len(), 4);
    model.validate().unwrap();
}

#[test]
fn 版の所属は領域内の重複と他の領域からの重複参照を区別する() {
    use crate::ids::{FloorRegionId, WallRegionId};
    use crate::model::{FloorRegion, WallRegion};

    let mut floor = fixture::with_plate(false);
    let mut wall = fixture::with_plate(true);
    floor.floor_regions[0].slab_ids.push(SlabId(0));
    wall.wall_regions[0].wall_plate_ids.push(WallPlateId(0));
    assert_eq!(
        floor.validate(),
        Err(CoreError::DuplicateId(
            "FloorRegion 0 slab_ids has SlabId(0)".into()
        ))
    );
    assert_eq!(
        wall.validate(),
        Err(CoreError::DuplicateId(
            "WallRegion 0 wall_plate_ids has WallPlateId(0)".into()
        ))
    );

    floor.floor_regions[0].slab_ids.pop();
    wall.wall_regions[0].wall_plate_ids.pop();
    floor.floor_regions.push(FloorRegion {
        slab_ids: vec![SlabId(0)],
        ..FloorRegion::new(FloorRegionId(1), vec![])
    });
    wall.wall_regions.push(WallRegion {
        wall_plate_ids: vec![WallPlateId(0)],
        ..WallRegion::new(WallRegionId(1), vec![])
    });
    assert_eq!(
        floor.validate(),
        Err(CoreError::DuplicateId(
            "Slab 0 は複数の FloorRegion（0・1）から参照されている".into()
        ))
    );
    assert_eq!(
        wall.validate(),
        Err(CoreError::DuplicateId(
            "WallPlate 0 は複数の WallRegion（0・1）から参照されている".into()
        ))
    );
}

#[test]
fn 別の版を割り当てても同じ支持境界の割当領域を拒否する() {
    let mut floor = fixture::with_plate(false);
    floor.validate().unwrap();
    let mut second = floor.floor_assignment_regions.regions[0].clone();
    second.id = FloorPlateAssignmentRegionId(99);
    second.assignment = PlateAssignment::Plate(SlabId(1));
    floor.floor_assignment_regions.regions.push(second);
    floor.slabs.push(crate::model::Slab {
        id: SlabId(1),
        ..floor.slabs[0].clone()
    });
    assert_eq!(
        floor.validate(),
        Err(CoreError::DuplicateId(
            "FloorPlateAssignmentRegion 99 は他の割当領域と同じ境界を持つ".into()
        ))
    );

    let mut wall = fixture::with_plate(true);
    wall.validate().unwrap();
    let nodes = wall.wall_plates[0].boundary_nodes(&wall).unwrap();
    wall.add_enclosed_wall_plate_from_nodes(&nodes, wall.wall_plates[0].clone());
    assert_eq!(
        wall.validate(),
        Err(CoreError::DuplicateId(
            "WallPlateAssignmentRegion 1 は他の割当領域と同じ境界を持つ".into()
        ))
    );
}

#[test]
fn 壁版の境界は距離の許容差内で入力順が先の節点を採る() {
    for (dx_mm, dy_mm, duplicate) in [
        (0., 0., true),
        (-10., 0., true),
        (10., 0., true),
        (6., 8., true),
        (8., 8., false),
        (10.001, 0., false),
    ] {
        let mut model = fixture::with_plate(true);
        let nodes = [4, 5, 6, 7].map(NodeId);
        for (i, id) in nodes.into_iter().enumerate() {
            let mut node = model.nodes[i].clone();
            node.id = id;
            node.coord[0] += dx_mm;
            node.coord[1] += dy_mm;
            model.nodes.push(node);
        }
        model.add_enclosed_wall_plate_from_nodes(&nodes, model.wall_plates[0].clone());
        model.wall_assignment_regions.regions.reverse();
        let expected = if duplicate {
            [0, 1, 2, 3].map(NodeId)
        } else {
            nodes
        };
        assert_eq!(
            model.wall_plates[1].boundary_nodes(&model).unwrap(),
            expected
        );
        let result = if duplicate {
            Err(CoreError::DuplicateId(
                "WallPlate 1 は他の壁版と同じ境界を持つ".into(),
            ))
        } else {
            Ok(())
        };
        assert_eq!(model.validate(), result, "変位 [{dx_mm}, {dy_mm}, 0] mm");
    }
}

#[test]
fn 基準梁は検証前に割当が重複していても床板を最初に参照する領域で照合する() {
    let mut model = fixture::with_plate(false);
    let mut other = model.floor_assignment_regions.regions[0].clone();
    other.id = FloorPlateAssignmentRegionId(42);
    model.slabs[0].plate.datum = crate::model::SlabDatum::Beam(other.boundary[0].support);
    other.boundary.remove(0);
    model.floor_assignment_regions.regions.push(other);
    model.validate_reference_ids().unwrap();
    model.floor_assignment_regions.regions.reverse();
    assert_eq!(
        model.validate_reference_ids(),
        Err(CoreError::DanglingRef(
            "床板 0 の基準梁が支持辺にありません".into()
        ))
    );
}

fn boundary() -> Vec<SupportBoundary> {
    (0..4)
        .map(|id| SupportBoundary {
            support: SupportMemberId::Primary(ElemId(id)),
            span: [0., 1.],
        })
        .collect()
}

#[test]
fn 巡回逆順と符号付きゼロは同じ領域で隣接bitのspanは別領域() {
    let mut floor = FloorPlateAssignmentRegions::default();
    let mut walls = WallPlateAssignmentRegions::default();
    for report in [
        floor.replace_boundaries(vec![boundary()], 0),
        walls.replace_boundaries(vec![boundary()], 0),
    ] {
        assert!(report.rejection.is_none());
        assert_eq!((report.created_unset, report.preserved), (1, 0));
    }
    floor.regions[0].assignment = PlateAssignment::NoPlate;
    walls.regions[0].assignment = PlateAssignment::NoPlate;

    let mut cyclic = boundary();
    cyclic.rotate_left(2);
    let mut backwards = boundary();
    backwards.reverse();
    for edge in &mut backwards {
        edge.span.reverse();
    }
    let mut zero = boundary();
    zero[0].span[0] = -0.;
    for b in [cyclic, backwards, zero] {
        for report in [
            floor.replace_boundaries(vec![b.clone()], 0),
            walls.replace_boundaries(vec![b], 0),
        ] {
            assert!(report.rejection.is_none());
            assert_eq!((report.created_unset, report.preserved), (0, 1));
        }
        assert_eq!(floor.regions[0].id, FloorPlateAssignmentRegionId(0));
        assert_eq!(walls.regions[0].id, WallPlateAssignmentRegionId(0));
        assert_eq!(floor.regions[0].assignment, PlateAssignment::NoPlate);
        assert_eq!(walls.regions[0].assignment, PlateAssignment::NoPlate);
    }

    let mut half = boundary();
    half[0].span[1] = 0.5;
    let mut adjacent = half.clone();
    adjacent[0].span[1] = 0.5000000000000001;
    for (id, b) in [(1, half), (2, adjacent)] {
        for report in [
            floor.replace_boundaries(vec![b.clone()], 0),
            walls.replace_boundaries(vec![b], 0),
        ] {
            assert_eq!(
                (report.created_unset, report.preserved, report.removed),
                (1, 0, 1)
            );
        }
        assert_eq!(floor.regions[0].id, FloorPlateAssignmentRegionId(id));
        assert_eq!(walls.regions[0].id, WallPlateAssignmentRegionId(id));
        assert!(floor.regions[0].assignment.is_unset());
        assert!(walls.regions[0].assignment.is_unset());
    }
}

#[test]
fn 候補順が変わっても支持境界ごとに版とidを引き継ぐ() {
    let mut floor = FloorPlateAssignmentRegions::default();
    let mut left = boundary();
    left[0].span[1] = 0.5;
    let mut right = boundary();
    right[0].span[0] = 0.5;
    floor.replace_boundaries(vec![left.clone(), right.clone(), boundary()], 0);
    floor.regions[0].assignment = PlateAssignment::Plate(SlabId(7));
    floor.regions[1].assignment = PlateAssignment::NoPlate;

    right.rotate_left(1);
    let mut added = boundary();
    added[0].support = SupportMemberId::Secondary(SecondaryMemberId(0));
    let report = floor.replace_boundaries(vec![right, added, left], 3);
    assert_eq!(
        report,
        PlateAssignmentRegionRebuildReport {
            regions: 3,
            preserved: 2,
            created_unset: 1,
            removed: 1,
            unclosed: 3,
            rejection: None,
        }
    );
    assert_eq!(
        floor
            .regions
            .iter()
            .map(|r| (r.id.0, r.assignment))
            .collect::<Vec<_>>(),
        [
            (1, PlateAssignment::NoPlate),
            (3, PlateAssignment::Unset),
            (0, PlateAssignment::Plate(SlabId(7)))
        ]
    );
}

#[test]
fn 候補キー衝突と既存重複版は次idを含め原子的に拒否する() {
    let mut floor = FloorPlateAssignmentRegions::default();
    floor.replace_boundaries(vec![boundary()], 0);
    let before = floor.clone();
    let mut rotated = boundary();
    rotated.rotate_left(1);
    assert!(floor
        .replace_boundaries(vec![boundary(), rotated], 0)
        .rejection
        .unwrap()
        .contains("境界キー"));
    assert_eq!(floor, before);
    let mut other = boundary();
    for edge in &mut other {
        edge.support = SupportMemberId::Secondary(SecondaryMemberId(10));
    }
    floor.replace_boundaries(vec![boundary(), other.clone()], 0);
    for r in &mut floor.regions {
        r.assignment = PlateAssignment::Plate(SlabId(0));
    }
    let before = floor.clone();
    assert!(floor
        .replace_boundaries(vec![boundary()], 0)
        .rejection
        .unwrap()
        .contains("重複割当"));
    assert_eq!(floor, before);
    let mut walls = WallPlateAssignmentRegions::default();
    walls.replace_boundaries(vec![boundary(), other], 0);
    for r in &mut walls.regions {
        r.assignment = PlateAssignment::Plate(WallPlateId(0));
    }
    let before = walls.clone();
    assert!(walls
        .replace_boundaries(vec![], 0)
        .rejection
        .unwrap()
        .contains("重複割当"));
    assert_eq!(walls, before);
}

#[test]
fn 一般再構築は孤立版を診断し明示再構築だけが旧版を除去する() {
    for wall in [false, true] {
        let mut model = fixture::with_plate(wall);
        if wall {
            model.unassigned_posts.push(fixture::divider(true));
        } else {
            model.unassigned_beams.push(fixture::divider(false));
        }
        let before = model.clone();
        let reason = model.rebuild_assignment_regions().unwrap_err();
        assert!(reason.contains("孤立版"));
        assert!(reason.contains("0.0025"));
        assert!(reason.contains("1 件"));
        fixture::assert_inputs_eq(&model, &before);
        let report = model.rebuild_assignment_regions_dropping_orphan_plates();
        assert!(report.floor.rejection.is_none() && report.wall.rejection.is_none());
        assert_eq!(
            (report.removed_slabs, report.removed_wall_plates),
            if wall { (0, 1) } else { (1, 0) }
        );
        assert!(report.loss.description().contains("0.0025"));
        assert_eq!(report.loss.slabs, before.slabs);
        assert_eq!(report.loss.wall_plates, before.wall_plates);
        if wall {
            assert_eq!(
                model
                    .wall_assignment_regions
                    .regions
                    .iter()
                    .map(|r| r.id.0)
                    .collect::<Vec<_>>(),
                vec![1, 2]
            );
            assert!(model
                .wall_assignment_regions
                .regions
                .iter()
                .all(|r| r.assignment.is_unset()));
        } else {
            assert_eq!(
                model
                    .floor_assignment_regions
                    .regions
                    .iter()
                    .map(|r| r.id.0)
                    .collect::<Vec<_>>(),
                vec![1, 2]
            );
            assert!(model
                .floor_assignment_regions
                .regions
                .iter()
                .all(|r| r.assignment.is_unset()));
        }
    }
}

#[test]
fn 編集で消える割当の後に除去される既存孤立版だけを報告する() {
    let mut model = fixture::with_plate(false);
    let mut assigned = model.slabs[0].clone();
    assigned.id = SlabId(1);
    assigned.plate.loads[0].value = 0.004;
    model.slabs.push(assigned.clone());
    model.floor_assignment_regions.regions[0].assignment = PlateAssignment::Plate(assigned.id);
    model.floor_regions[0].slab_ids.push(assigned.id);
    let orphan = model.slabs[0].clone();
    let mut candidate = model.clone();
    candidate.floor_assignment_regions.regions[0].assignment = PlateAssignment::NoPlate;
    assert_eq!(
        model.assignment_plate_loss(&candidate).slabs,
        [assigned.clone()]
    );
    candidate.slabs.clear();
    assert_eq!(
        model.assignment_plate_loss(&candidate).slabs,
        [assigned.clone(), orphan.clone()]
    );

    let report = model.rebuild_assignment_regions_dropping_orphan_plates();
    assert_eq!(report.loss.slabs, [orphan]);
    assert_eq!(report.removed_slabs, 1);
    assigned.id = SlabId(0);
    assert_eq!(model.slabs, [assigned]);
    assert_eq!(model.floor_regions[0].slab_ids, [SlabId(0)]);
    assert!(model.slab_assignment_region(SlabId(0)).is_some());
}

#[test]
fn 同じ支持の節点移動は版と荷重を保持して新しい幾何を返す() {
    for wall in [false, true] {
        let mut model = fixture::with_plate(wall);
        model.nodes[1].coord[0] = 5000.;
        model.nodes[2].coord[0] = 5000.;
        model.rebuild_assignment_regions().unwrap();
        if wall {
            assert_eq!(
                model.wall_assignment_regions.regions[0].id,
                WallPlateAssignmentRegionId(0)
            );
            assert_eq!(
                model.wall_assignment_regions.regions[0].assignment,
                PlateAssignment::Plate(WallPlateId(0))
            );
            assert_eq!(model.wall_plates[0].loads[0].value, 0.0025);
            assert!(model
                .wall_assignment_region_coords(WallPlateAssignmentRegionId(0))
                .unwrap()
                .iter()
                .any(|p| p[0] == 5000.));
        } else {
            assert_eq!(
                model.floor_assignment_regions.regions[0].id,
                FloorPlateAssignmentRegionId(0)
            );
            assert_eq!(
                model.floor_assignment_regions.regions[0].assignment,
                PlateAssignment::Plate(SlabId(0))
            );
            assert_eq!(model.slabs[0].plate.loads[0].value, 0.0025);
            assert!(model
                .floor_assignment_region_coords(FloorPlateAssignmentRegionId(0))
                .unwrap()
                .iter()
                .any(|p| p[0] == 5000.));
        }
        for _ in 0..5 {
            let before = model.clone();
            model.rebuild_assignment_regions().unwrap();
            fixture::assert_inputs_eq(&model, &before);
        }
    }
}

#[test]
fn 同重心同面積同親名でも別支持境界へ版を移さない() {
    for wall in [false, true] {
        let mut model = fixture::rectangle(wall);
        if wall {
            model.wall_regions[0].name = "共通名".into();
            model.wall_assignment_regions.regions[0].assignment = PlateAssignment::NoPlate;
        } else {
            model.floor_regions[0].name = "共通名".into();
            model.floor_assignment_regions.regions[0].assignment = PlateAssignment::NoPlate;
        }
        model.elements.swap(0, 1);
        for (i, elem) in model.elements.iter_mut().enumerate() {
            elem.id = ElemId(i as u32);
        }
        model.rebuild_assignment_regions().unwrap();
        if wall {
            crate::wall_region_rebuild::rebuild_wall_regions(&mut model);
            assert_eq!(model.wall_regions[0].name, "共通名");
            assert_eq!(
                model.wall_assignment_regions.regions[0].id,
                WallPlateAssignmentRegionId(1)
            );
            assert!(model.wall_assignment_regions.regions[0]
                .assignment
                .is_unset());
        } else {
            crate::region_rebuild::rebuild_floor_regions(&mut model);
            assert_eq!(model.floor_regions[0].name, "共通名");
            assert_eq!(
                model.floor_assignment_regions.regions[0].id,
                FloorPlateAssignmentRegionId(1)
            );
            assert!(model.floor_assignment_regions.regions[0]
                .assignment
                .is_unset());
        }
    }
}

#[test]
fn 正常な面走査重複は一領域にまとめ既存衝突は修復せず拒否する() {
    let coords = [[0., 0.], [4., 0.], [4., 3.], [0., 3.]];
    let segments: Vec<_> = (0..4)
        .map(|i| SupportMemberSegment {
            support: SupportMemberId::Primary(ElemId(i as u32)),
            axis_span: [0., 1.],
            start: coords[i],
            end: coords[(i + 1) % 4],
        })
        .collect();
    let duplicated: Vec<_> = segments.iter().chain(&segments).copied().collect();
    let mut floor = FloorPlateAssignmentRegions::default();
    let report = floor.rebuild(&duplicated, &[]);
    assert!(report.rejection.is_none());
    assert_eq!(report.regions, 1);
    assert_eq!(floor.regions[0].id.0, 0);
    let mut corrupt = floor.regions[0].clone();
    corrupt.id = FloorPlateAssignmentRegionId(9);
    floor.regions.push(corrupt);
    let before = floor.clone();
    assert!(floor
        .rebuild(&segments, &[])
        .rejection
        .unwrap()
        .contains("境界キー"));
    assert_eq!(floor, before);
    let mut walls = WallPlateAssignmentRegions::default();
    walls.replace_boundaries(vec![boundary()], 0);
    let before = walls.clone();
    assert!(walls
        .replace_boundaries(vec![boundary(), boundary()], 0)
        .rejection
        .unwrap()
        .contains("境界キー"));
    assert_eq!(walls, before);
}

#[test]
fn 壁候補で孤立版が出ると床候補の新idも確定しない() {
    let mut model = fixture::with_plate(true);
    let mut floor = fixture::rectangle(false);
    for node in &mut floor.nodes {
        node.id.0 += 4;
        node.coord[0] += 10000.;
        node.coord[2] = 6000.;
    }
    for elem in &mut floor.elements {
        elem.id.0 += 4;
        for node in &mut elem.nodes {
            node.0 += 4;
        }
    }
    model.nodes.extend(floor.nodes);
    model.elements.extend(floor.elements);
    assert!(model.rebuild_floor_assignment_regions().rejection.is_none());
    assert_eq!(model.floor_assignment_regions.regions[0].id.0, 0);
    model.floor_assignment_regions.regions[0].assignment = PlateAssignment::NoPlate;
    model.elements.swap(4, 5);
    for (i, e) in model.elements.iter_mut().enumerate() {
        e.id = ElemId(i as u32);
    }
    model.unassigned_posts.push(fixture::divider(true));
    let before = model.clone();
    assert!(model
        .rebuild_assignment_regions()
        .unwrap_err()
        .contains("孤立版"));
    fixture::assert_inputs_eq(&model, &before);
    let report = model.rebuild_assignment_regions_dropping_orphan_plates();
    assert!(report.floor.rejection.is_none() && report.wall.rejection.is_none());
    assert_eq!(model.floor_assignment_regions.regions[0].id.0, 1);
    assert!(model.floor_assignment_regions.regions[0]
        .assignment
        .is_unset());
}
