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
    let mut op = placement();
    op.modes.secondary = CopyMode::Empty;
    op.modes.slabs = CopyMode::Empty;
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
    assert_eq!(m.nodes.len(), 24);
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
