use super::*;
use sepika_core::frame_gen::{frame_model, FrameSpec};
use sepika_core::model::{
    ElementKind, EndCondition, FrameConnection, MemberLoad, MemberLoadKind, StoryLinkItem,
};

fn empty_top() -> Model {
    let mut m = frame_model(&FrameSpec {
        story_heights: vec![4000., 3500.],
        sl_offsets_mm: vec![Some(0.); 3],
        with_slabs: false,
        ..Default::default()
    })
    .unwrap();
    m.stories.push(sepika_core::model::Story::new(
        StoryId(3),
        "4F".into(),
        Some(11000.),
        Some(0.),
    ));
    m.rebuild_assignment_regions().unwrap();
    m
}
fn placement() -> StoryTransfer {
    StoryTransfer::new(StoryId(2), vec![StoryId(3)], CopyModes::default()).with_placement(true)
}

#[test]
fn 上階に柱梁と共有節点を一度だけ作り支点と質量を転写しない() {
    let mut m = empty_top();
    m.nodes[2].restraint = sepika_core::dof::Dof6Mask::FIXED;
    m.nodes[2].mass = Some([1.; 6]);
    let old = m.clone();
    let op = placement();
    let r = op.preview(&m);
    assert_eq!((r.nodes_created, r.members_created), (6, 13), "{r:?}");
    assert_eq!(m.nodes.len(), 18);
    let mut stack = UndoStack::new();
    assert!(stack.run(&mut m, Box::new(op)), "{:?}", stack.last_error());
    assert_eq!(m.nodes.len(), 24);
    for n in &m.nodes[18..] {
        assert_eq!(n.coord[2], 11000.);
        assert_eq!(n.restraint, sepika_core::dof::Dof6Mask::FREE);
        assert_eq!(n.mass, None);
        assert!(m
            .axes
            .iter()
            .all(|g| g.axes.iter().any(|a| a.nodes.contains(&n.id))));
    }
    assert!(!placement().preview(&m).changed());
    stack.undo(&mut m);
    assert!(old.eq_ignoring_dofmap(&m));
    stack.redo(&mut m);
    assert_eq!(m.nodes.len(), 24);
}

#[test]
fn 重複節点のある端は保留し反対端も新設しない() {
    let mut m = empty_top();
    let e = m
        .elements
        .iter()
        .find(|e| e.nodes[0] == NodeId(2) && e.nodes[1] == NodeId(8))
        .unwrap()
        .id;
    for i in 18..20 {
        m.nodes.push(sepika_core::model::Node {
            id: NodeId(i),
            coord: [6000., 0., 11000.],
            ..m.nodes[13].clone()
        });
    }
    let r = placement().only_members([e]).preview(&m);
    assert!(!r.changed());
    assert!(r.details.iter().any(|d| d.reason.contains("重複")), "{r:?}");
}

#[test]
fn 交差部の力伝達と座屈拘束を一組で複製し片方だけなら保留() {
    let mut m = empty_top();
    let ids = [[1, 8], [7, 2]].map(|ends| {
        let id = ElemId(m.elements.len() as u32);
        m.elements.push(sepika_core::model::ElementData {
            id,
            nodes: ends.map(NodeId).into_iter().collect(),
            kind: ElementKind::Brace,
            ..m.elements[0].clone()
        });
        id
    });
    m.frame_connections.push(FrameConnection::Crossing {
        members: ids,
        transfer: true,
        buckling_restraint: false,
    });
    let r = placement().only_members([ids[1]]).preview(&m);
    assert!(!r.changed());
    assert!(
        r.details.iter().any(|d| d.reason.contains("選択範囲")),
        "{r:?}"
    );
    let r = placement().preview(&m);
    assert_eq!(r.members_created, 15, "{r:?}");
    let mut stack = UndoStack::new();
    assert!(stack.run(&mut m, Box::new(placement())));
    assert!(
        matches!(m.frame_connections.last(),Some(FrameConnection::Crossing{members,transfer:true,buckling_restraint:false}) if *members!=ids)
    );
    assert_eq!(m.nodes.len(), 24);
    let mut partial = placement().only_members([ids[1]]);
    partial.modes.loads = CopyMode::Link;
    let report = partial.preview(&m);
    assert_eq!(report.links_changed, 0, "{report:?}");
    assert!(!report.changed());
    let before = m.clone();
    assert!(!stack.run(&mut m, Box::new(partial)));
    assert!(m.eq_ignoring_dofmap(&before));
    let FrameConnection::Crossing {
        members: targets, ..
    } = m.frame_connections.last().unwrap()
    else {
        unreachable!()
    };
    let target = targets[1];
    let load = MemberLoad::manual(
        target,
        [0., 0., -1.],
        MemberLoadKind::Point { a: 1000., p: 120. },
    );
    m.load_cases[0].member.push(load);
    let mut mirror = placement().only_members([ids[1]]);
    mirror.modes.loads = CopyMode::Mirror;
    let held = mirror.preview(&m);
    assert_eq!(held.rejection, None);
    assert!(!held.changed(), "{held:?}");
    let existing = mirror.with_placement(false).preview(&m);
    assert_eq!(existing.loads_removed, 1, "{existing:?}");
}

fn beam(m: &Model, story: u32) -> ElemId {
    m.elements
        .iter()
        .find(|e| e.nodes.as_slice() == [NodeId(story), NodeId(story + 8)])
        .unwrap()
        .id
}

#[test]
fn 逆向きの梁へ端部条件を新設し登録済みの階別定義は維持する() {
    use sepika_core::model::{
        GirderEnd, GirderEndProfile, ProfileAlignment, ProfileLength, Section,
    };
    let mut m = frame_model(&FrameSpec {
        with_slabs: false,
        ..Default::default()
    })
    .unwrap();
    let [a, b, c] = [1, 2, 3].map(|story| beam(&m, story));
    let mut section = Section::zero(SectionId(0), "G1".into());
    section.frame_use = Some(FrameSectionUse::Girder);
    section.floor = Some(m.stories[1].name.clone());
    m.sections.push(section.clone());
    section.id = SectionId(1);
    section.floor = Some(m.stories[3].name.clone());
    m.sections.push(section);
    m.elements[a.index()].section = Some(SectionId(0));
    m.elements[b.index()].nodes.reverse();
    m.girder_profiles.push(GirderEndProfile {
        story: StoryId(1),
        symbol: "G1".into(),
        end: GirderEnd::I,
        from_face: false,
        constant: ProfileLength::Mm(800.),
        haunch: ProfileLength::Ratio(0.1),
        alignment: ProfileAlignment::OffsetMm(50.),
        shape: None,
        splice: None,
    });
    let op = StoryTransfer::new(
        StoryId(1),
        vec![StoryId(2), StoryId(3)],
        CopyModes {
            sections: CopyMode::Update,
            ..Default::default()
        },
    )
    .only_members([a]);
    let (after, report) = op.copied_model(&m).unwrap();
    assert_eq!(report.sections_created, 1);
    assert_eq!(after.elements[c.index()].section, Some(SectionId(1)));
    assert_eq!(after.girder_profiles.len(), 2);
    let profile = &after.girder_profiles[1];
    assert_eq!(profile.story, StoryId(2));
    assert_eq!(profile.end, GirderEnd::J);
    let resolved = after.resolve_girder_profiles().unwrap();
    assert!(resolved[&b][0].is_none());
    assert_eq!(resolved[&b][1].unwrap().extent_mm(), 1400.);
    assert!(!resolved.contains_key(&c));
}

fn link(id: ElemId) -> StoryTransfer {
    StoryTransfer::new(
        StoryId(1),
        vec![StoryId(2), StoryId(3)],
        CopyModes {
            ends: CopyMode::Link,
            loads: CopyMode::Link,
            ..Default::default()
        },
    )
    .only_members([id])
}

#[test]
fn 先の一部材の回転だけ独立し荷重と他階は連動して明示的に再連動できる() {
    let mut m = frame_model(&FrameSpec::default()).unwrap();
    let [a, b, c] = [1, 2, 3].map(|i| beam(&m, i));
    let mut stack = UndoStack::new();
    assert!(
        stack.run(&mut m, Box::new(link(a))),
        "{:?}",
        stack.last_error()
    );
    assert_eq!(m.story_links.len(), 4);
    let pin = |m: &Model, elem| {
        let mut list = m.elastic_members.clone();
        let mut e = m.elastic_member(elem);
        e.rotations[0][2] = Some(EndCondition::Pinned);
        list.push(e);
        Box::new(SetElasticMembers(list))
    };
    let op = pin(&m, b);
    assert!(stack.run(&mut m, op));
    assert!(m
        .story_links
        .iter()
        .all(|l| l.active == (l.target != b || l.item != StoryLinkItem::Rotations)));
    stack.undo(&mut m);
    assert!(m.story_links.iter().all(|l| l.active));
    stack.redo(&mut m);
    assert_eq!(m.story_links.iter().filter(|l| l.active).count(), 3);
    let lc = m.load_cases[0].id;
    let load = |id| {
        MemberLoad::manual(
            id,
            [0., 0., -1.],
            MemberLoadKind::Point { a: 1000., p: 120. },
        )
    };
    assert!(
        stack.run(&mut m, Box::new(AddMemberLoad { lc, load: load(a) })),
        "{:?}",
        stack.last_error()
    );
    assert_eq!(m.load_cases[0].member, vec![load(a), load(b), load(c)]);
    stack.undo(&mut m);
    assert!(m.load_cases[0].member.is_empty());
    stack.redo(&mut m);
    assert_eq!(m.load_cases[0].member.len(), 3);
    assert!(stack.run(&mut m, Box::new(link(a))));
    assert_eq!(m.elastic_member(b).rotations, [[None; 3]; 2]);
    let op = pin(&m, a);
    assert!(stack.run(&mut m, op));
    for id in [b, c] {
        assert_eq!(
            m.elastic_member(id).rotations[0][2],
            Some(EndCondition::Pinned)
        );
    }
    assert!(!link(a).preview(&m).changed());
    let reverse = StoryTransfer::new(
        StoryId(2),
        vec![StoryId(1)],
        CopyModes {
            ends: CopyMode::Link,
            ..Default::default()
        },
    )
    .only_members([b]);
    assert!(reverse.preview(&m).rejection.is_some());
    assert!(stack.run(&mut m, Box::new(DeleteMember { id: a })));
    assert!(m.story_links.is_empty());
    stack.undo(&mut m);
    assert_eq!(m.story_links.len(), 4);
}

#[test]
fn 連動先に載らない荷重は元の入力も履歴も変更しない() {
    let mut m = frame_model(&FrameSpec::default()).unwrap();
    let a = ElemId(0);
    let mut stack = UndoStack::new();
    assert!(stack.run(&mut m, Box::new(link(a))));
    let lc = m.load_cases[0].id;
    let load = MemberLoad::manual(a, [1., 0., 0.], MemberLoadKind::Point { a: 3800., p: 10. });
    assert!(!stack.run(&mut m, Box::new(AddMemberLoad { lc, load })));
    assert!(stack.last_error().unwrap().contains("連動"));
    assert!(m.load_cases[0].member.is_empty());
    assert_eq!(stack.revision(), 1);
}

#[test]
fn 大梁中央の小梁を対応する支持材に載せて分割後の床を複製する() {
    let mut m = empty_top();
    use sepika_core::model::{BeamDirection, BeamLayout, FixedSlabReinforcement, SlabBars};
    let boundary = m
        .floor_assignment_regions
        .regions
        .iter()
        .find(|r| {
            m.floor_assignment_region_coords(r.id)
                .unwrap()
                .iter()
                .all(|p| p[2] == 7500. && p[0] <= 6000.)
        })
        .unwrap()
        .boundary
        .clone();
    let anchors = [0., 6000.].map(|y| m.resolve_point_anchor([3000., y, 7500.], None).unwrap());
    let id = m.alloc_secondary_member_id();
    m.unassigned_beams.push(SecondaryMember {
        id,
        section: None,
        kind: SecondaryMemberKind::Beam,
        name: "B1".into(),
        ends: SecondaryMemberEnds::Supported(anchors),
        display_local_axis: None,
        end_offsets_mm: [[0.; 3]; 2],
        gravity_end_shares: None,
        post_distances: None,
        lateral_bracing_exclusions: None,
    });
    m.rebuild_assignment_regions().unwrap();
    let ids = m
        .floor_assignment_regions
        .regions
        .iter()
        .filter(|reg| {
            m.floor_assignment_region_coords(reg.id)
                .unwrap()
                .iter()
                .all(|p| p[2] == 7500. && p[0] <= 6000.)
        })
        .map(|reg| reg.id)
        .collect::<Vec<_>>();
    assert_eq!(ids.len(), 2);
    for region in ids {
        let op = AssignSlabToFloorPlateRegion {
            region,
            plate: SlabPlate::default(),
        };
        assert!(!op.apply(&mut m).is_noop());
    }
    m.beam_layouts.push(BeamLayout {
        boundary,
        direction: BeamDirection::Y,
        slots: vec![Some(id)],
    });
    let rebar = FixedSlabReinforcement {
        span_basis: Default::default(),
        bars: [SlabBars::choices().next().unwrap(); 6],
    };
    m.slabs[0].plate.fixed_reinforcement = Some(rebar);
    let mut op = placement();
    op.modes.secondary = CopyMode::Empty;
    op.modes.slabs = CopyMode::Empty;
    let mut scope = StoryScope::default();
    scope
        .floors
        .insert(m.slab_assignment_region(SlabId(0)).unwrap().id);
    let held = op.clone().only_selected(scope.clone()).preview(&m);
    assert!(
        !held.changed()
            && held.skipped == 1
            && held.details.iter().any(|d| d.notice == CopyNotice::Held),
        "{held:?}"
    );
    scope.primary.extend(m.elements.iter().map(|e| e.id));
    let mut region_op = op.clone().only_selected(scope);
    region_op.modes.secondary = CopyMode::Off;
    let scoped = region_op.preview(&m);
    assert!(
        scoped
            .details
            .iter()
            .any(|d| d.points_mm.len() == 5 && d.points_mm.iter().all(|p| p[2] == 11000.)),
        "{scoped:?}"
    );
    assert_eq!(
        (scoped.secondary_created, scoped.slabs_created),
        (1, 2),
        "{scoped:?}"
    );
    let r = op.preview(&m);
    assert_eq!((r.secondary_created, r.slabs_created), (1, 2), "{r:?}");
    let mut stack = UndoStack::new();
    assert!(stack.run(&mut m, Box::new(op)), "{:?}", stack.last_error());
    let sm = m.beams().find(|sm| sm.id != id).unwrap();
    assert_eq!(
        m.secondary_member_end_points(sm),
        Some(([3000., 0., 11000.], [3000., 6000., 11000.]))
    );
    assert_eq!(m.slabs.len(), 4);
    assert_eq!(m.beam_layouts.len(), 2);
    assert_eq!(m.beam_layouts[1].slots, [Some(sm.id)]);
    assert_eq!(
        m.slabs[2..]
            .iter()
            .filter(|s| s.plate.fixed_reinforcement == Some(rebar))
            .count(),
        1
    );
    assert_eq!(m.nodes.len(), 24);
    assert!(!region_op.preview(&m).changed());
}

#[test]
fn 壁版と開口際スリットは支持四辺に対応させて複製する() {
    use sepika_core::model::{OpeningLayout, WallLayout, WallOpening};
    let mut m = empty_top();
    let region = m
        .wall_assignment_regions
        .regions
        .iter()
        .find(|reg| {
            m.wall_assignment_region_coords(reg.id)
                .unwrap()
                .iter()
                .all(|p| p[2] >= 4000. && p[1] == 0.)
        })
        .unwrap()
        .id;
    let op = AssignWallPlateToRegion {
        region,
        section: None,
        opening_weight: 500.,
    };
    assert!(!op.apply(&mut m).is_noop());
    let plate = &mut m.wall_plates[0];
    plate.openings.push(WallOpening {
        width: 900.,
        height: 1200.,
        offset: Some([1600., 800.]),
        reinforcement: None,
    });
    let mut layout = WallLayout::new(plate.id);
    layout.openings.push(OpeningLayout {
        mark: "窓".into(),
        cuts: [true, false, true, false, false, false, false, false],
    });
    m.put_wall_layout(layout);
    let mut scope = StoryScope::default();
    scope.walls.insert(WallPlateId(0));
    let (frame_only, _) = placement()
        .only_members(m.elements.iter().map(|e| e.id))
        .copied_model(&m)
        .unwrap();
    let floor_only = StoryTransfer::new(
        StoryId(2),
        vec![StoryId(3)],
        CopyModes {
            slabs: CopyMode::Empty,
            ..Default::default()
        },
    )
    .only_selected(scope.clone())
    .preview(&frame_only);
    assert!(
        !floor_only.changed() && floor_only.rejection.is_none(),
        "{floor_only:?}"
    );
    let held = placement().only_selected(scope.clone()).preview(&m);
    assert!(
        !held.changed()
            && held.skipped == 1
            && held.details.iter().any(|d| d.notice == CopyNotice::Held),
        "{held:?}"
    );
    scope.primary.extend(m.elements.iter().map(|e| e.id));
    let scoped = placement().only_selected(scope).preview(&m);
    assert_eq!(scoped.walls_created, 1, "{scoped:?}");
    let r = placement().preview(&m);
    assert_eq!(r.walls_created, 1, "{r:?}");
    let mut stack = UndoStack::new();
    assert!(stack.run(&mut m, Box::new(placement())));
    assert_eq!(m.wall_plates[1].openings, m.wall_plates[0].openings);
    assert_eq!(m.wall_plates[1].opening_weight, 500.);
    assert_eq!(m.wall_layouts[1].openings, m.wall_layouts[0].openings);
    assert!(!placement().preview(&m).changed());
    stack.undo(&mut m);
    assert_eq!(m.wall_layouts.len(), 1);
}

#[test]
fn 逆向きの大梁でもブレースの取付基準を実端に合わせる() {
    use sepika_core::model::{AttachmentPosition, BraceShape};
    let mut m = frame_model(&FrameSpec {
        with_slabs: false,
        ..Default::default()
    })
    .unwrap();
    let host = beam(&m, 1);
    let dst = beam(&m, 2);
    m.elements[dst.index()].nodes.reverse();
    let n = NodeId(m.nodes.len() as u32);
    m.nodes.push(sepika_core::model::Node {
        id: n,
        coord: [1800., 0., 4000.],
        ..m.nodes[1].clone()
    });
    m.frame_connections.push(FrameConnection::Attachment {
        host,
        node: n,
        position: AttachmentPosition::FromI(1800.),
        generated: true,
    });
    let members = [NodeId(0), NodeId(8)].map(|a| {
        let id = ElemId(m.elements.len() as u32);
        m.elements.push(sepika_core::model::ElementData {
            id,
            nodes: [a, n].into_iter().collect(),
            kind: ElementKind::Brace,
            ..m.elements[0].clone()
        });
        id
    });
    m.frame_connections.push(FrameConnection::BracePair {
        members,
        shape: BraceShape::InvertedV,
    });
    let op = StoryTransfer::new(StoryId(1), vec![StoryId(2)], CopyModes::default())
        .with_placement(true)
        .only_members(members);
    let r = op.preview(&m);
    assert_eq!((r.nodes_created, r.members_created), (1, 2), "{r:?}");
    let mut stack = UndoStack::new();
    assert!(stack.run(&mut m, Box::new(op)));
    assert!(m.frame_connections.iter().any(|c|matches!(c,FrameConnection::Attachment{host,node,position:AttachmentPosition::FromJ(1800.),..} if *host==dst&&m.nodes[node.index()].coord==[1800.,0.,7500.])));
    assert_eq!(
        m.elements.last().unwrap().nodes[1],
        m.elements[m.elements.len() - 2].nodes[1]
    );
}

#[test]
fn 階高が変わるとき柱下端からの距離でブレースを対応させ再実行で増やさない() {
    use sepika_core::model::{AttachmentPosition, BraceShape};
    let mut m = frame_model(&FrameSpec {
        with_slabs: false,
        ..Default::default()
    })
    .unwrap();
    let n = NodeId(m.nodes.len() as u32);
    m.nodes.push(sepika_core::model::Node {
        id: n,
        coord: [0., 0., 1800.],
        ..m.nodes[1].clone()
    });
    m.frame_connections.push(FrameConnection::Attachment {
        host: ElemId(0),
        node: n,
        position: AttachmentPosition::FromI(1800.),
        generated: true,
    });
    let members = [NodeId(8), NodeId(9)].map(|a| {
        let id = ElemId(m.elements.len() as u32);
        m.elements.push(sepika_core::model::ElementData {
            id,
            nodes: [a, n].into_iter().collect(),
            kind: ElementKind::Brace,
            ..m.elements[0].clone()
        });
        id
    });
    m.frame_connections.push(FrameConnection::BracePair {
        members,
        shape: BraceShape::KLeft,
    });
    let op = || {
        StoryTransfer::new(
            StoryId(1),
            vec![StoryId(2)],
            CopyModes {
                sections: CopyMode::Link,
                ..Default::default()
            },
        )
        .with_placement(true)
        .only_members(members)
    };
    let mut stack = UndoStack::new();
    assert!(
        stack.run(&mut m, Box::new(op())),
        "{:?}",
        stack.last_error()
    );
    assert_eq!(m.nodes.last().unwrap().coord, [0., 0., 5800.]);
    assert_eq!(m.story_links.len(), 2);
    let r = op().preview(&m);
    assert!(r.rejection.is_none() && !r.changed(), "{r:?}");
}

#[test]
fn 一本材の両外端と直接指定を保ち一部だけの配置は保留する() {
    use sepika_core::model::{GirderRun, LayoutRule};
    let mut m = empty_top();
    let mut right = m
        .elements
        .iter()
        .find(|e| {
            e.nodes.iter().all(|n| {
                let [x, y, z] = m.nodes[n.index()].coord;
                x <= 6000. && y == 0. && z == 7500.
            })
        })
        .unwrap()
        .clone();
    let left = right.id;
    let mut section = Section::zero(SectionId(0), "G1".into());
    section.frame_use = Some(FrameSectionUse::Girder);
    section.floor = Some(m.stories[2].name.clone());
    m.sections.push(section);
    m.elements[left.index()].section = Some(SectionId(0));
    right.section = Some(SectionId(0));
    let mid = NodeId(m.nodes.len() as u32);
    let mut n = m.nodes[right.nodes[0].index()].clone();
    n.id = mid;
    n.coord[0] = 3000.;
    m.nodes.push(n);
    let ends = [right.nodes[0], right.nodes[1]];
    m.elements[left.index()].nodes[1] = mid;
    right.nodes[0] = mid;
    let last = ElemId(m.elements.len() as u32);
    right.id = last;
    m.elements.push(right);
    m.girder_runs.push(GirderRun {
        members: vec![left, last],
        buckling_mm: [None, Some(4300.)],
    });
    m.layout_rules.push(LayoutRule::Equal {
        nodes: vec![ends[0], mid, ends[1]],
    });
    m.rebuild_assignment_regions().unwrap();
    m.validate_girder_runs().unwrap();
    let partial = placement().only_members([left]).preview(&m);
    assert!(!partial.changed() && partial.skipped == 1, "{partial:?}");
    let mut op = placement().only_members([left, last]);
    op.modes.sections = CopyMode::Empty;
    let report = op.preview(&m);
    assert!(
        report
            .details
            .iter()
            .any(|d| d.notice == CopyNotice::DirectBuckling
                && d.after.contains("強軸 全長・弱軸 直接 4300 mm")),
        "{report:?}"
    );
    let mut stack = UndoStack::new();
    assert!(
        stack.run(&mut m, Box::new(op.clone())),
        "{:?}",
        stack.last_error()
    );
    assert_eq!(m.girder_runs.len(), 2);
    assert_eq!(m.girder_runs[1].node_span_mm(&m), Some(6000.));
    assert_eq!(m.girder_runs[1].buckling_mm, [None, Some(4300.)]);
    assert!(
        matches!(&m.layout_rules[1],LayoutRule::Equal{nodes} if nodes.iter().all(|n|m.nodes[n.index()].coord[2]==11000.))
    );
    assert!(!op.preview(&m).changed());
    stack.undo(&mut m);
    assert_eq!(m.girder_runs.len(), 1);
    assert_eq!(m.layout_rules.len(), 1);
}

#[test]
fn 選択外と共有する断面は保留し全体変更と別符号を区別する() {
    let mut m = frame_model(&FrameSpec {
        with_slabs: false,
        ..Default::default()
    })
    .unwrap();
    let (a, b, c) = (beam(&m, 1), beam(&m, 2), beam(&m, 3));
    for (i, height) in [400., 300.].into_iter().enumerate() {
        let command = AddSectionShape {
            new_id: SectionId(i as u32),
            name: "G1".into(),
            floor: Some(m.stories[i + 1].name.clone()),
            frame_use: Some(FrameSectionUse::Girder),
            shape: sepika_core::section_shape::SectionShape::SteelH {
                height,
                width: 150.,
                web_thick: 6.5,
                flange_thick: 9.,
                root_r: Some(0.),
            },
        };
        assert!(!command.apply(&mut m).is_noop());
    }
    m.elements[a.index()].section = Some(SectionId(0));
    for id in [b, c] {
        m.elements[id.index()].section = Some(SectionId(1));
    }
    let op = |shared| {
        StoryTransfer::new(StoryId(1), vec![StoryId(2)], CopyModes::default())
            .only_members([a])
            .with_attributes(StoryAttributes {
                dimensions: CopyMode::Update,
                shared,
                ..Default::default()
            })
    };
    let held = op(SharedSection::Hold).preview(&m);
    assert!(
        !held.changed()
            && held.skipped == 1
            && held.details.iter().any(|d| d.notice == CopyNotice::Held),
        "{held:?}"
    );
    assert!(held.details[0].reason.contains(&format!("#{}", c.0)));
    let (all, _) = op(SharedSection::All).copied_model(&m).unwrap();
    assert_eq!(all.sections[1].depth, 400.);
    assert_eq!(all.elements[c.index()].section, Some(SectionId(1)));
    let (split, _) = op(SharedSection::Separate("G2".into()))
        .copied_model(&m)
        .unwrap();
    assert_eq!(split.elements[b.index()].section, Some(SectionId(2)));
    assert_eq!(split.sections[2].name, "G2");
    assert_eq!(split.sections[2].depth, 400.);
    assert_eq!(split.elements[c.index()].section, Some(SectionId(1)));
    assert_eq!(split.sections[1].depth, 300.);
    assert!(op(SharedSection::Separate("G1".into()))
        .copied_model(&m)
        .is_err());
}

#[test]
fn 逆向きの基本材端と剛域は実端に対応し空きだけでは固定と明示ゼロを維持する() {
    use sepika_core::model::ZoneSource;
    let mut m = frame_model(&FrameSpec {
        with_slabs: false,
        ..Default::default()
    })
    .unwrap();
    let (a, b) = (beam(&m, 1), beam(&m, 2));
    let source = &mut m.elements[a.index()];
    source.end_cond[0] = EndCondition::Pinned;
    source.rigid_zone.source_i = ZoneSource::Manual;
    source.rigid_zone.length_i = 250.;
    source.rigid_zone.local_z_mm = Some([100., 0.]);
    let target = &mut m.elements[b.index()];
    target.nodes.reverse();
    target.rigid_zone.source_j = ZoneSource::Manual;
    target.rigid_zone.length_j = 0.;
    let op = |mode| {
        StoryTransfer::new(StoryId(1), vec![StoryId(2)], CopyModes::default())
            .only_members([a])
            .with_attributes(StoryAttributes {
                zones: mode,
                conditions: mode,
                ..Default::default()
            })
    };
    let (empty, _) = op(CopyMode::Empty).copied_model(&m).unwrap();
    assert_eq!(empty.elements[b.index()].end_cond[1], EndCondition::Fixed);
    assert_eq!(empty.elements[b.index()].rigid_zone.length_j, 0.);
    let (updated, _) = op(CopyMode::Update).copied_model(&m).unwrap();
    let dest = &updated.elements[b.index()];
    assert_eq!(dest.end_cond, [EndCondition::Fixed, EndCondition::Pinned]);
    assert_eq!(dest.rigid_zone.length_j, 250.);
    assert_eq!(dest.rigid_zone.local_z_lengths_mm(), [0., 100.]);
    assert!(!op(CopyMode::Update).preview(&updated).changed());
}

#[test]
fn 配筋と寸法を分けて反映し標準参照だけ変わるときも変更として扱う() {
    use sepika_core::ids::MaterialId;
    use sepika_core::model::{
        Material, MaterialCategory, MaterialLink, MaterialRule, MaterialScope, SectionMaterialRole,
    };
    use sepika_core::section_shape::{BeamStirrup, RcBeamRebar, RebarSize, SectionShape};
    let mut m = frame_model(&FrameSpec {
        with_slabs: false,
        ..Default::default()
    })
    .unwrap();
    let (a, b) = (beam(&m, 1), beam(&m, 2));
    let role = SectionMaterialRole::Main;
    let category = MaterialCategory::Concrete;
    for (i, e) in [a, b].into_iter().enumerate() {
        let id = SectionId(i as u32);
        let mat = MaterialId(i as u32);
        let shape = SectionShape::RcBeamRect {
            b: 400.,
            d: [700., 600.][i],
            rebar: RcBeamRebar {
                main_dia: RebarSize::DiameterMm(22.),
                top: vec![[4, 3][i]],
                bottom: vec![3],
                cover: 40.,
                stirrup: BeamStirrup {
                    dia: RebarSize::DiameterMm(10.),
                    pitch: 150.,
                    legs: 2,
                },
            },
        };
        let mut sec = shape.to_section(id, "G1".into());
        sec.floor = Some(m.stories[i + 1].name.clone());
        sec.frame_use = Some(FrameSectionUse::Girder);
        sec.material = Some(mat);
        m.materials.push(Material {
            id: mat,
            name: format!("Fc{}", 24 + i * 3),
            category,
            young: 21000.,
            poisson: 0.2,
            density: 2.4e-9,
            shear: None,
            fc: Some(24. + 3. * i as f64),
            fy: None,
            approved_rebar: Default::default(),
            strength_factor: None,
            concrete_class: Default::default(),
        });
        m.material_plan.rules.push(MaterialRule {
            scope: MaterialScope {
                role,
                category,
                floor: sec.floor.clone(),
                usage: None,
                size: None,
            },
            material: mat,
        });
        m.sections.push(sec);
        m.elements[e.index()].section = Some(id);
    }
    m.material_plan.links.push(MaterialLink {
        section: SectionId(0),
        role,
        category,
    });
    let transfer = |attrs| {
        StoryTransfer::new(StoryId(1), vec![StoryId(2)], CopyModes::default())
            .only_members([a])
            .with_attributes(attrs)
    };
    let run = |attrs| transfer(attrs).copied_model(&m).unwrap();
    let (bars, _) = run(StoryAttributes {
        reinforcement: CopyMode::Update,
        ..Default::default()
    });
    let (size, _) = run(StoryAttributes {
        dimensions: CopyMode::Update,
        ..Default::default()
    });
    let top = |m: &Model| {
        m.sections[1]
            .shape
            .as_ref()
            .unwrap()
            .beam_rebar()
            .unwrap()
            .top[0]
    };
    assert_eq!((bars.sections[1].depth, top(&bars)), (600., 4));
    assert_eq!((size.sections[1].depth, top(&size)), (700., 3));
    let (material, report) = run(StoryAttributes {
        materials: CopyMode::Update,
        ..Default::default()
    });
    assert!(report.changed());
    assert_eq!(material.sections[1].material, Some(MaterialId(1)));
    assert!(material.material_plan.link(SectionId(1), role).is_some());
    assert_eq!(material.sections[1], m.sections[1]);
}

#[test]
fn 平行の基準材がない組を保留し両材があれば上階の参照へ付け替える() {
    use sepika_core::model::LayoutRule;
    let mut m = empty_top();
    let ids: Vec<_> = m
        .elements
        .iter()
        .filter(|e| {
            e.nodes.iter().all(|n| {
                let [x, _, z] = m.nodes[n.index()].coord;
                z == 7500. && x <= 6000.
            }) && m.nodes[e.nodes[0].index()].coord[0] != m.nodes[e.nodes[1].index()].coord[0]
        })
        .map(|e| e.id)
        .collect();
    assert_eq!(ids.len(), 2);
    let rule = LayoutRule::direction(&m, ids[0], ids[1], false, None, None).unwrap();
    m.layout_rules.push(rule);
    let held = placement().only_members([ids[1]]).preview(&m);
    assert!(
        !held.changed()
            && held.skipped == 1
            && held.details.iter().any(|d| d.notice == CopyNotice::Held),
        "{held:?}"
    );
    let (after, _) = placement().only_members(ids).copied_model(&m).unwrap();
    assert!(
        matches!(after.layout_rules[1],LayoutRule::Direction{reference,target,..} if reference.index()>=m.elements.len() && target.index()>=m.elements.len())
    );
}
