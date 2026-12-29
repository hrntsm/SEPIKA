use super::*;
use crate::{
    scene::{Key, Sheet},
    state::{Layer, Rect, Selection},
};
use sepika_app::app::frame_review::{PreparedTarget, RelatedConstraint};

const RECT: Rect = Rect {
    x: 0.,
    y: 0.,
    w: 1100.,
    h: 700.,
};

fn prepare(s: &mut State) {
    let report = s.project.session.frame_review_task(None, 1., true)();
    assert!(
        report.prepared.as_ref().is_some_and(Result::is_ok),
        "{:?}",
        report.findings
    );
    s.project.review = Some(report);
    s.stage = 2;
    s.layer = Layer::Prepared;
}

#[test]
fn 準備後の壁は四隅の節点を保ち偏心した壁面から元の壁版を選べる() {
    let mut s = bay();
    omit_plates(&mut s);
    use sepika_app::model::{
        BeamStirrup, RcBeamRebar, RcRectColumnRebar, RebarSize, RectColumnHoop,
    };
    let mut model = s.project.model().clone();
    let main_dia = RebarSize::DiameterMm(22.);
    let dia = RebarSize::DiameterMm(10.);
    for (i, shape) in [
        SectionShape::RcBeamRect {
            b: 350.,
            d: 600.,
            rebar: RcBeamRebar {
                main_dia,
                top: vec![4],
                bottom: vec![4],
                cover: 40.,
                stirrup: BeamStirrup {
                    dia,
                    pitch: 150.,
                    legs: 2,
                },
            },
        },
        SectionShape::RcColumnRect {
            b: 600.,
            d: 600.,
            rebar: RcRectColumnRebar {
                main_dia,
                x: vec![4],
                y: vec![4],
                cover: 40.,
                hoop: RectColumnHoop {
                    dia,
                    pitch: 100.,
                    legs_x: 2,
                    legs_y: 2,
                },
            },
        },
    ]
    .into_iter()
    .enumerate()
    {
        let old = &model.sections[i];
        let mut rc = shape.input_section(old.id, old.name.clone()).unwrap();
        rc.frame_use = old.frame_use;
        rc.material = model.sections[7].material;
        rc.rebar_material = model.sections[7].rebar_material;
        rc.shear_rebar_material = model.sections[7].shear_rebar_material;
        model.sections[i] = rc;
    }
    assert!(s.project.session.load_model(model));
    s.project.refresh();
    let region = regions(&s, View::Elevation).remove(0);
    let op = plate(s.project.model(), &region, Some(SectionId(7)), 0).unwrap();
    s.project.commit(vec![op], "壁").unwrap();
    let i = s
        .project
        .members
        .iter()
        .position(|m| m.wall.is_some())
        .unwrap();
    s.select([i], Selection::Replace);
    wall_edit(&mut s, Property::Weight, 1, &[], "");
    wall_edit(&mut s, Property::Alignment, 1, &[], "125");
    prepare(&mut s);
    s.select([i], Selection::Segment(0));
    assert!(!s.segment);
    s.locate(i);
    let frame = s.prepared().unwrap();
    assert_eq!(frame.walls.len(), 1);
    let w = &frame.walls[&WallPlateId(0)];
    assert_eq!(w.id.index(), s.project.model().elements.len());
    assert_eq!(w.arm_mm, [0., 125., 0.]);
    let wall_rows = s
        .project
        .review
        .as_ref()
        .unwrap()
        .related_constraints(PreparedTarget::Wall(WallPlateId(0)));
    for point in [[0., 0., 3500.], [9000., 0., 3500.]] {
        assert!(wall_rows.iter().any(|row| matches!(row,
            RelatedConstraint::Diaphragm { node, .. } if frame.nodes_mm[node.index()] == point)));
    }
    for p in [
        [0., 0., 0.],
        [9000., 0., 0.],
        [0., 0., 3500.],
        [9000., 0., 3500.],
    ] {
        assert!(w.nodes.iter().any(|n| frame.nodes_mm[n.index()] == p));
    }
    for view in View::ALL {
        let mut sheet = Sheet::new(&s, Key::new(&s, view, RECT, 0), 0);
        sheet.highlight(&s);
        let wall = sheet.shapes.iter().find(|sh| sh.id == i).unwrap();
        assert!(wall.plate);
        assert_eq!(wall.edges().count(), 4);
        assert!(wall.points.contains(&sheet.map([9000., 125., 3500.])));
        let center = sheet.map([4500., 125., 1750.]);
        assert!(crate::pick::point(&sheet.shapes, center, true).contains(&i));
        if view == View::Elevation {
            assert_eq!(crate::pick::point(&sheet.shapes, center, false), [i].into());
            assert!(
                sheet
                    .notes
                    .iter()
                    .any(|n| n.name == format!("壁要素#{}", w.id.0))
            );
        }
        assert!(sheet.sites.is_empty());
    }
}

#[test]
fn 多点拘束は縮約後の参照先だけを描き部材選択と図の切替で強調を残さない() {
    use sepika_app::app::frame_review::MpcSource;
    use sepika_app::model::{Constraint, Dof};
    let mut s = bay();
    omit_plates(&mut s);
    let mut model = s.project.model().clone();
    let [a, b, c] = [[0., 0., 3500.], [9000., 0., 3500.], [9000., 6000., 3500.]]
        .map(|p| point_at(&model, p).unwrap().node_id().unwrap());
    model.constraints.extend([
        Constraint::Mpc {
            master: b,
            terms: vec![(a, Dof::Uz, -0.5)],
        },
        Constraint::Mpc {
            master: c,
            terms: vec![(b, Dof::Uz, 3.), (b, Dof::Ux, 2.)],
        },
    ]);
    assert!(s.project.session.load_model(model));
    s.project.refresh();
    assert!(s.show_mpc(0).contains("準備計算"));
    prepare(&mut s);
    s.set_level(1);
    let rows = &s.prepared().unwrap().mpcs;
    assert_eq!(rows.len(), 3);
    assert_eq!(rows[1].source, MpcSource::Diaphragm);
    assert_eq!(rows[2].specified, [(b, 3.)]);
    assert_eq!(rows[2].reduced, [(a, Dof::Uz, -1.5)]);
    let model = s.project.model();
    let column = |n| {
        model
            .elements
            .iter()
            .find(|e| {
                e.nodes.contains(&n)
                    && e.nodes
                        .iter()
                        .any(|id| model.nodes[id.index()].coord[2] == 0.)
            })
            .unwrap()
            .id
    };
    for node in [a, b, c] {
        let rows = s
            .project
            .review
            .as_ref()
            .unwrap()
            .related_constraints(PreparedTarget::Member(column(node)));
        assert!(rows.contains(&RelatedConstraint::Mpc(2)));
    }
    s.layer = Layer::Building;
    s.show_mpc(2);
    assert_eq!(s.mpc, Some(2));
    assert!(s.prepared().is_some());
    s.begin_pick();
    s.select([0], Selection::Replace);
    assert!(s.mpc.is_none());
    assert!(s.cancel_pick());
    assert_eq!(s.mpc, Some(2));
    assert!(s.show_mpc(3).contains("番号"));
    assert_eq!(s.mpc, Some(2));
    let mut plan = Sheet::new(&s, Key::new(&s, View::Plan, RECT, 0), 0);
    let count = plan.lines.len();
    plan.highlight(&s);
    let note = |sheet: &Sheet, name: &str| sheet.notes.iter().any(|n| n.name == name);
    assert!(note(&plan, &format!("参照#{}", a.0)));
    assert!(!note(&plan, &format!("参照#{}", b.0)));
    assert!(note(&plan, &format!("対象#{} Uz", c.0)));
    assert!(crate::pick::point(&plan.shapes, plan.map([4500., 3000., 3500.]), true).is_empty());
    for view in [View::Orbit, View::Elevation] {
        let mut sheet = Sheet::new(&s, Key::new(&s, view, RECT, 0), 0);
        sheet.highlight(&s);
        assert_eq!(note(&sheet, &format!("参照#{}", a.0)), view == View::Orbit);
    }
    s.set_level(0);
    let mut lower = Sheet::new(&s, Key::new(&s, View::Plan, RECT, 0), 0);
    lower.highlight(&s);
    assert!(!note(&lower, &format!("対象#{} Uz", c.0)));
    s.set_level(1);
    s.select([], Selection::Replace);
    plan.highlight(&s);
    assert!(s.mpc.is_none());
    assert_eq!(plan.lines.len(), count);
    assert!(!note(&plan, &format!("参照#{}", a.0)));
}

#[test]
fn 剛床が全成分を上書きした剛体連結は指定を参照でき対応線を描かない() {
    use sepika_app::model::{Constraint, Dof, Dof6Mask};
    let mut s = bay();
    omit_plates(&mut s);
    let mut model = s.project.model().clone();
    let [a, b] = [[0., 0., 3500.], [9000., 6000., 3500.]]
        .map(|p| point_at(&model, p).unwrap().node_id().unwrap());
    let member = model
        .elements
        .iter()
        .find(|e| e.nodes.contains(&b))
        .unwrap()
        .id;
    let mut ux = Dof6Mask::FREE;
    ux.set_fixed(Dof::Ux);
    model.constraints.push(Constraint::RigidLink {
        master: a,
        slaves: vec![b],
        dofs: ux,
    });
    assert!(s.project.session.load_model(model));
    s.project.refresh();
    prepare(&mut s);
    s.set_level(1);
    let rows = s
        .project
        .review
        .as_ref()
        .unwrap()
        .related_constraints(PreparedTarget::Member(member));
    assert!(rows.contains(&RelatedConstraint::Link {
        master: a,
        node: b,
        specified: ux,
        adopted: Dof6Mask::FREE
    }));
    let sheet = Sheet::new(&s, Key::new(&s, View::Plan, RECT, 0), 0);
    let [x, y] = sheet.map([0., 0., 3500.]);
    let [u, v] = sheet.map([9000., 6000., 3500.]);
    assert!(
        !sheet
            .lines
            .iter()
            .any(|line| line.vertices([RECT.w, RECT.h])[..4] == [x, y, u, v])
    );
}

#[test]
fn 支点は柱芯または偏心した実支点に表示し三図と選択材で一致する() {
    use foundation::{Form, Pick};
    for rigid in [false, true] {
        let mut s = bay();
        omit_plates(&mut s);
        let center = point_at(s.project.model(), [0.; 3])
            .unwrap()
            .node_id()
            .unwrap();
        let member = s
            .project
            .members
            .iter()
            .position(|m| m.kind == "柱" && m.reference.contains(&[0.; 3]))
            .unwrap();
        s.select([member], Selection::Replace);
        let (mut form, _) = Form::begin(&s);
        form.pick(&s, Pick::Fixed(3)).unwrap();
        let op = foundation::edit(&s, &form, "P1 0,0,50000,0,200000000,0").unwrap();
        s.project.commit(op.ops, "支点条件").unwrap();
        form.pick(&s, Pick::Mark(0)).unwrap();
        form.pick(&s, Pick::Node(center)).unwrap();
        form.pick(&s, Pick::Kind(FoundationKind::Pile)).unwrap();
        form.pick(&s, Pick::Rigid(rigid)).unwrap();
        let op = foundation::edit(&s, &form, "200,-100").unwrap();
        s.project.commit(op.ops, "杭基礎").unwrap();
        let id = s.project.model().foundations.sites[0].support;
        let column = ElemId(s.project.members[member].element.unwrap() as u32);
        prepare(&mut s);
        s.set_level(0);
        let frame = s.prepared().unwrap();
        assert_eq!(frame.supports.len(), 4);
        assert!(
            frame
                .diaphragms
                .iter()
                .all(|d| !frame.supports.contains_key(&d.master))
        );
        let support = &frame.supports[&id];
        assert_eq!(support.fixed, Dof6Mask(3));
        assert_eq!(support.spring, [0., 0., 50000., 0., 2e8, 0.]);
        assert_eq!(support.foundation.as_ref().unwrap().mark, "P1");
        let expected = if rigid { [200., -100., 0.] } else { [0.; 3] };
        assert_eq!(frame.nodes_mm[id.index()], expected);
        let report = s.project.review.as_ref().unwrap();
        for target in [
            PreparedTarget::Member(column),
            PreparedTarget::Segment(column, 0),
        ] {
            let ids: Vec<_> = report
                .related_constraints(target)
                .into_iter()
                .filter_map(|row| match row {
                    RelatedConstraint::Support(n) => Some(n),
                    _ => None,
                })
                .collect();
            assert_eq!(ids, [id]);
        }
        for view in View::ALL {
            let sheet = Sheet::new(&s, Key::new(&s, view, RECT, 0), 0);
            let [x, y] = sheet.map(expected);
            assert!(
                sheet
                    .notes
                    .iter()
                    .any(|n| n.name == format!("支点#{}", id.0) && n.point == [x + 15., y + 11.])
            );
            assert!(sheet.sites.is_empty());
            if rigid {
                let [u, v] = sheet.map([0.; 3]);
                assert!(
                    sheet
                        .lines
                        .iter()
                        .any(|line| line.vertices([RECT.w, RECT.h])[..4] == [x, y, u, v])
                );
            }
        }
        let key = Key::new(&s, View::Plan, RECT, 0);
        let on = Sheet::new(&s, key, 0);
        s.show_supports = false;
        let off = Sheet::new(&s, Key::new(&s, View::Plan, RECT, 0), 0);
        assert!(on.key != off.key);
        assert_eq!(on.shapes.len(), off.shapes.len());
        // 4 支点の三角と、ばねを持つ 1 支点の折れ線。
        assert_eq!(on.lines.len() - off.lines.len(), 4 * 3 + 3);
        assert!(!off.notes.iter().any(|n| n.name.starts_with("支点#")));
        s.show_supports = true;
        s.show_constraints = false;
        let supports_only = Sheet::new(&s, Key::new(&s, View::Plan, RECT, 0), 0);
        assert_eq!(
            supports_only
                .notes
                .iter()
                .filter(|note| note.name.starts_with("支点#"))
                .count(),
            4
        );
        s.set_level(1);
        let upper = Sheet::new(&s, Key::new(&s, View::Plan, RECT, 0), 0);
        assert!(!upper.notes.iter().any(|n| n.name.starts_with("支点#")));
    }
}

#[test]
fn 準備後の剛床は表示階の所属節点だけを結び対応線は選択されない() {
    let mut s = bay();
    omit_plates(&mut s);
    prepare(&mut s);
    s.set_level(1);
    let frame = s.prepared().unwrap();
    let d = frame
        .diaphragms
        .iter()
        .find(|d| d.story == s.project.model().stories[1].id)
        .unwrap();
    assert_eq!(d.slaves.len(), 4);
    assert!(
        d.slaves
            .iter()
            .all(|n| frame.nodes_mm[n.node.index()][2] == 3500.)
    );
    let key = Key::new(&s, View::Plan, RECT, 0);
    let sheet = Sheet::new(&s, key, 0);
    let master = frame.nodes_mm[d.master.index()];
    let slave = frame.nodes_mm[d.slaves[0].node.index()];
    let mid = sheet.map(sepika_app::geometry::vec3::midpoint(master, slave));
    assert!(crate::pick::point(&sheet.shapes, mid, true).is_empty());
    assert_eq!(
        sheet
            .notes
            .iter()
            .filter(|n| n.name.starts_with("代表#"))
            .count(),
        1
    );
    s.show_constraints = false;
    let off = Sheet::new(&s, Key::new(&s, View::Plan, RECT, 0), 0);
    assert!(sheet.key != off.key);
    assert_eq!(sheet.shapes.len(), off.shapes.len());
    let connected = |drawing: &Sheet, target| {
        let [x, y] = drawing.map(master);
        let [u, v] = drawing.map(target);
        drawing
            .lines
            .iter()
            .any(|line| line.vertices([RECT.w, RECT.h])[..4] == [x, y, u, v])
    };
    for target in [
        [0., 0., 3500.],
        [0., 6000., 3500.],
        [9000., 0., 3500.],
        [9000., 6000., 3500.],
    ] {
        assert!(connected(&sheet, target));
        assert!(!connected(&off, target));
    }
}

#[test]
fn 準備後の梁の偏心は接続節点を移動せず実材軸を選択できる() {
    let mut s = bay();
    omit_plates(&mut s);
    let i = s
        .project
        .members
        .iter()
        .position(|m| m.reference == [[0., 0., 3500.], [9000., 0., 3500.]])
        .unwrap();
    s.select([i], Selection::Replace);
    let draft = selected(&s, Tool::Offset, None, 2, "0,0,-300").unwrap();
    s.project.commit(draft.ops, "偏心").unwrap();
    prepare(&mut s);
    let m = &s.project.members[i];
    let part = &s.prepared_parts(m).unwrap()[0];
    let frame = s.prepared().unwrap();
    assert_eq!(
        part.segment.nodes.map(|n| frame.nodes_mm[n.index()]),
        [[0., 0., 3500.], [9000., 0., 3500.]]
    );
    assert_eq!(
        s.displayed_segment(m, 0),
        Some([[0., 0., 3200.], [9000., 0., 3200.]])
    );
    let sheet = Sheet::new(&s, Key::new(&s, View::Elevation, RECT, 0), 0);
    let hit = |z| crate::pick::point(&sheet.shapes, sheet.map([4500., 0., z]), true).contains(&i);
    assert!(hit(3200.));
    assert!(!hit(3500.));
}
#[test]
fn 分割梁は外端だけに方向別剛域とばねを残し選択区間のアームを三図に描く() {
    use sepika_app::model::{ElasticMember, EndCondition::*, PanelZoneMode, ZoneSource};
    let (mut s, host, _, _) = branch_without_plates();
    let mut model = s.project.model().clone();
    model.panel_zone = PanelZoneMode::None;
    model.stress_cfg.consider_rigid_zones = true;
    let zone = &mut model.elements[host.index()].rigid_zone;
    zone.length_i = 150.;
    zone.length_j = 120.;
    zone.local_z_mm = Some([210., 180.]);
    zone.set_sources([[ZoneSource::Manual; 2]; 2]);
    let mut elastic = ElasticMember::new(host);
    elastic.rotations[0][1] = Some(SemiRigid { k_theta: 1.2e9 });
    elastic.rotations[1][2] = Some(Pinned);
    model.elastic_members.push(elastic);
    assert!(s.project.session.load_model(model));
    s.project.refresh();
    prepare(&mut s);
    s.set_level(1);
    s.set_axis(s.axis);
    let member = s
        .project
        .members
        .iter()
        .position(|m| m.element == Some(host.index()))
        .unwrap();
    s.select([member], Selection::Segment(1));
    let frame = s.prepared().unwrap();
    assert!(frame.panels.is_empty());
    let parts = frame.segments(host).unwrap();
    let first = parts[0].beam.as_ref().unwrap();
    let last = parts[1].beam.as_ref().unwrap();
    assert_eq!(first.arms_mm, [[150., 0.], [210., 0.]]);
    assert_eq!(first.flexible_mm, [2250., 2190.]);
    assert_eq!(last.arms_mm, [[0., 120.], [0., 180.]]);
    assert_eq!(last.flexible_mm, [6480., 6420.]);
    assert!(first.automatic_torsion_release);
    assert_eq!(first.rotations[0][0], Some(Pinned));
    assert!(!last.automatic_torsion_release);
    assert_eq!(first.rotations[0][1], Some(SemiRigid { k_theta: 1.2e9 }));
    assert_eq!(last.rotations[1][2], Some(Pinned));
    assert_eq!(first.rotations[1], [Some(Fixed); 3]);
    assert_eq!(last.rotations[0], [Some(Fixed); 3]);
    for view in View::ALL {
        let mut sheet = Sheet::new(&s, Key::new(&s, view, RECT, 0), 0);
        let count = sheet.lines.len();
        sheet.highlight(&s);
        let [x, y] = sheet.map([9000., 0., 3500.]);
        let arms: Vec<_> = sheet.lines[count..]
            .iter()
            .map(|l| l.vertices([RECT.w, RECT.h]))
            .filter(|v| v[6] == 3.)
            .collect();
        assert_eq!(arms.len(), 2);
        for (line, tip) in arms.iter().zip([8880., 8820.]) {
            let [u, v] = sheet.map([tip, 0., 3500.]);
            assert!(((line[0] - x).hypot(line[1] - y) - 4.).abs() < 0.001);
            assert!((line[2] - line[0] - (u - x)).abs() < 0.001);
            assert!((line[3] - line[1] - (v - y)).abs() < 0.001);
        }
        assert!(sheet.sites.is_empty());
    }
}

#[test]
fn 仕口パネルの生成を節点別に区別し剛域なしでも仕口偏心を残す() {
    use sepika_app::model::PanelZoneMode;
    let mut s = bay();
    omit_plates(&mut s);
    let mut model = s.project.model().clone();
    let girder = s
        .project
        .members
        .iter()
        .find(|m| m.reference == [[0., 0., 3500.], [9000., 0., 3500.]])
        .unwrap();
    let e = &model.elements[girder.element.unwrap()];
    let (host, i, j) = (e.id, e.nodes[0], e.nodes[1]);
    model.panel_zone = PanelZoneMode::Model;
    model.panel_overrides = vec![(i, PanelZoneMode::None)];
    model.stress_cfg.consider_rigid_zones = false;
    assert!(s.project.session.load_model(model));
    s.project.refresh();
    prepare(&mut s);
    let frame = s.prepared().unwrap();
    assert!(!frame.panels.contains_key(&i));
    assert!(frame.panels.contains_key(&j));
    assert!(!frame.consider_rigid_zones);
    let beam = frame.segments(host).unwrap()[0].beam.as_ref().unwrap();
    assert_eq!(beam.arms_mm, [[0., 200.]; 2]);
    assert_eq!(beam.flexible_mm, [8800.; 2]);
    let sheet = Sheet::new(&s, Key::new(&s, View::Elevation, RECT, 0), 0);
    let square = |point| {
        let [x, y] = sheet.map(point);
        sheet
            .lines
            .iter()
            .any(|line| line.vertices([RECT.w, RECT.h])[..4] == [x - 6., y - 6., x + 6., y - 6.])
    };
    assert!(!square([0., 0., 3500.]));
    assert!(square([9000., 0., 3500.]));
}

#[test]
fn 準備後の軸材は三図で取付区間を元材に対応させ取消後は入力表示に戻る() {
    let (mut s, host, child, node) = branch_without_plates();
    s.stage = 2;
    s.layer = Layer::Prepared;
    assert_eq!(s.view_layer(), Layer::Input);
    prepare(&mut s);
    let member = s
        .project
        .members
        .iter()
        .position(|m| m.element == Some(host.index()))
        .unwrap();
    s.set_level(1);
    let axis = s
        .project
        .axes
        .iter()
        .position(|a| s.project.on_axis(&s.project.members[member], a))
        .unwrap();
    s.set_axis(axis);
    s.select([member], Selection::Segment(1));
    let frame = s.prepared().unwrap();
    assert_eq!(frame.diaphragms.len(), 2);
    assert_eq!(frame.segments(child).unwrap()[0].segment.nodes[0], node);
    let part = &frame.segments(host).unwrap()[1];
    assert_eq!(part.segment.nodes[0], node);
    assert_eq!(part.segment.range_mm, [2400., 9000.]);
    let review = s.project.review.as_ref().unwrap();
    let end = part.segment.nodes[1];
    let at_end = |target| {
        review
            .related_constraints(target)
            .iter()
            .any(|row| matches!(row, RelatedConstraint::Diaphragm {node, ..} if *node == end))
    };
    assert!(at_end(PreparedTarget::Member(host)));
    assert!(!at_end(PreparedTarget::Segment(host, 0)));
    assert!(at_end(PreparedTarget::Segment(host, 1)));
    for view in View::ALL {
        let mut sheet = Sheet::new(&s, Key::new(&s, view, RECT, 0), 0);
        sheet.highlight(&s);
        let shape = sheet.shapes.iter().find(|sh| sh.id == member).unwrap();
        assert_eq!(shape.edges().count(), 2);
        assert_eq!(shape.points[1], sheet.map([2400., 0., 3500.]));
        let at = sheet.map([5700., 0., 3500.]);
        assert!(crate::pick::point(&sheet.shapes, at, true).contains(&member));
        assert_eq!(sheet.nearest_part(&s, member, at), 1);
        assert!(
            sheet
                .notes
                .iter()
                .any(|n| n.name == format!("要素#{}", part.id.0))
        );
        assert!(sheet.sites.is_empty());
    }
    let key = Key::new(&s, View::Orbit, RECT, 0);
    s.layer = Layer::Input;
    assert!(key != Key::new(&s, View::Orbit, RECT, 0));
    s.layer = Layer::Prepared;
    s.project.history(false).unwrap();
    assert!(s.project.prepared().is_none());
    assert_eq!(s.view_layer(), Layer::Input);
}

#[test]
fn 準備後の交差ブレースは剛床の代表節点と異なる解析節点を共有する() {
    let mut s = bay();
    omit_plates(&mut s);
    let model = s.project.model();
    let first = model.elements.len();
    let ends = [[0., 0., 0.], [9000., 0., 3500.]].map(|q| (point_at(model, q).unwrap(), None));
    let draft = brace::cross(
        &s.project,
        ends,
        Some(SectionId(4)),
        [true, false, false, false],
    )
    .unwrap();
    s.project.commit(draft.ops, "X形").unwrap();
    let id = ElemId(first as u32);
    let input_node = s.project.topology.segments[&id][0].nodes[1];
    prepare(&mut s);
    let frame = s.prepared().unwrap();
    assert!(
        frame
            .segments(id)
            .unwrap()
            .iter()
            .all(|part| part.beam.is_none())
    );
    let crossing = frame.segments(id).unwrap()[0].segment.nodes[1];
    assert_ne!(input_node, crossing);
    assert!(!frame.supports.contains_key(&crossing));
    assert_eq!(
        frame.segments(ElemId(id.0 + 1)).unwrap()[1].segment.nodes[0],
        crossing
    );
    assert!(
        frame
            .diaphragms
            .iter()
            .all(|d| d.master != crossing && !d.slaves.iter().any(|s| s.node == crossing))
    );
    assert_eq!(frame.nodes_mm[crossing.index()], [4500., 0., 1750.]);
    assert_eq!(
        s.displayed_segment(&s.project.members[first], 0).unwrap()[1],
        [4500., 0., 1750.]
    );
    assert!(s.project.linear.is_none());
}

fn seismic(s: &State) -> &sepika_app::app::frame_review::PreparedSeismic {
    s.project
        .review
        .as_ref()
        .unwrap()
        .seismic
        .as_ref()
        .unwrap()
        .as_ref()
        .unwrap()
}

#[test]
fn 地震力は上端床の採用重量と実際の載荷節点を示し方向変更や編集で旧表示を残さない() {
    use sepika_app::analysis::SeismicDir;
    let mut s = bay();
    omit_plates(&mut s);
    prepare(&mut s);
    let weights = |s: &State| {
        s.project
            .review
            .as_ref()
            .unwrap()
            .weights
            .as_ref()
            .unwrap()
            .as_ref()
            .unwrap()
            .floors[1]
            .clone()
    };
    let original_weight = weights(&s);
    let original = seismic(&s);
    let auto_n = original.table.rows[0].weight;
    assert!(auto_n > 0. && !original.floors[0].manual);
    s.project
        .commit(
            vec![Box::new(SetStoryWeight {
                story: StoryId(1),
                weight: Some(1_000_000.),
            })],
            "階重量",
        )
        .unwrap();
    assert!(s.project.review.is_none());
    let cases = s.project.model().load_cases.clone();
    prepare(&mut s);
    s.set_level(1);
    let data = seismic(&s);
    let r = &data.table.rows[0];
    let f = &data.floors[0];
    assert_eq!(f.top, StoryId(1));
    assert_eq!(f.name, s.project.model().stories[1].name);
    assert_eq!(r.name, s.project.model().stories[0].name);
    assert!(f.manual);
    assert_eq!(f.calculated_weight_n, Some(auto_n));
    assert_eq!((r.weight, r.cumulative_weight), (1_000_000., 1_000_000.));
    assert_eq!((r.ai, r.alpha, r.ci), (1., 1., 0.2));
    assert_eq!((r.qi, r.pi), (200_000., 200_000.));
    let master = s
        .prepared()
        .unwrap()
        .diaphragms
        .iter()
        .find(|d| d.story == f.top)
        .unwrap()
        .master;
    assert_eq!(f.loads_n, [(master, 200_000.)]);
    for (axis, m) in [3., 4.5].into_iter().enumerate() {
        let v = f.resultants[axis].as_ref().unwrap();
        assert!((v.total_force_kn - 200.).abs() < 1e-8);
        assert!((v.transverse_coordinate_m - m).abs() < 1e-8);
    }
    let mut sheet = Sheet::new(&s, Key::new(&s, View::Plan, RECT, 0), 0);
    sheet.highlight(&s);
    let base = sheet.lines.len();
    for dir in [SeismicDir::X, SeismicDir::Y] {
        sheet.highlight(&s);
        sheet.seismic_loads(&s, dir);
        assert_eq!(sheet.lines.len(), base + 4);
        let v = sheet.lines[base + 1].vertices([RECT.w, RECT.h]);
        let delta = [v[2] - v[0], v[3] - v[1]];
        assert_eq!(
            delta,
            if dir == SeismicDir::X {
                [32., 0.]
            } else {
                [0., -32.]
            }
        );
        assert!(
            sheet
                .notes
                .iter()
                .any(|n| n.name == format!("E{dir:?} #{}  200.000 kN", master.0))
        );
    }
    assert_eq!(s.project.model().load_cases, cases);
    s.project
        .commit(
            vec![Box::new(SetStoryLevelKind {
                story: StoryId(1),
                level_kind: StoryLevelKind::Penthouse { k: 0.5 },
            })],
            "PH",
        )
        .unwrap();
    prepare(&mut s);
    let failed = s
        .project
        .review
        .as_ref()
        .unwrap()
        .seismic
        .as_ref()
        .unwrap()
        .as_ref()
        .unwrap_err();
    assert!(failed.contains("PH"), "{failed}");
    let after = weights(&s);
    assert_eq!(after.override_n, Some(1_000_000.));
    assert_eq!(after.automatic, original_weight.automatic);
    assert_eq!(after.automatic.design_n, auto_n);
    assert_eq!(after.entries, original_weight.entries);
    sheet.highlight(&s);
    sheet.seismic_loads(&s, SeismicDir::X);
    assert_eq!(sheet.lines.len(), base);
}

#[test]
fn 二層の応答を床外力の累計と柱の節点変位に照合し伏図を更新する() {
    use sepika_app::{
        analysis::SeismicDir,
        app::frame_review::{ReviewMode, drift_target},
    };
    let mut s = State::default();
    s.load(frame("9000 / 6000 / 3500,3500", 0).unwrap());
    omit_plates(&mut s);
    let ops = [1, 2].map(|i| {
        Box::new(SetStoryWeight {
            story: StoryId(i),
            weight: Some(500_000.),
        }) as Edit
    });
    s.project.commit(ops.into(), "階重量").unwrap();
    let report = s
        .project
        .session
        .review_task(None, 1., ReviewMode::StoryResponse)();
    s.project.review = Some(report);
    s.stage = 2;
    s.layer = Layer::Prepared;
    for (axis, dir) in [SeismicDir::X, SeismicDir::Y].into_iter().enumerate() {
        let run = s.project.session.linear_preview_task(format!("E{dir:?}"))().unwrap();
        let disp = &run.single.response.disp;
        for level in [1, 2] {
            s.set_level(level);
            let data = seismic(&s);
            let rows = data.response(dir).unwrap().unwrap();
            let r = &rows[level - 1];
            assert_eq!(r.record.top.index(), level);
            let q_n = if level == 1 {
                200_000.
            } else {
                data.table.rows[1].pi
            };
            assert!((r.shear_n - q_n).abs() < 1e-4, "{} / {}", r.shear_n, q_n);
            let d = r.record.drift.as_ref().unwrap().as_ref().unwrap();
            let Some((_, PreparedTarget::Member(id))) = drift_target(r) else {
                panic!()
            };
            let m = s.project.model();
            let col = &m.elements[id.index()];
            let diff = |x, y, z| {
                let node = m.nodes.iter().find(|n| n.coord == [x, y, z]).unwrap();
                disp[node.id.index()][axis]
            };
            let delta = |x, y| {
                let z = level as f64 * 3500.;
                (diff(x, y, z) - diff(x, y, z - 3500.)).abs()
            };
            let expected = [
                delta(0., 0.),
                delta(9000., 0.),
                delta(0., 6000.),
                delta(9000., 6000.),
            ]
            .into_iter()
            .fold(0., f64::max);
            assert!((d.member.drift - expected).abs() < 1e-8 && expected > 0.);
            assert!((d.angle - expected / 3500.).abs() < 1e-10);
            let [x, y] = d.member.pos;
            assert!(
                col.nodes
                    .iter()
                    .any(|n| m.nodes[n.index()].coord == [x, y, level as f64 * 3500.])
            );
            let mut sheet = Sheet::new(&s, Key::new(&s, View::Plan, RECT, 0), 0);
            sheet.highlight(&s);
            let base = sheet.lines.len();
            sheet.story_response(&s, dir);
            assert!(sheet.lines.len() > base);
            assert!(
                sheet
                    .notes
                    .iter()
                    .any(|n| n.name.starts_with(&format!("E{dir:?}　Δ")))
            );
            sheet.highlight(&s);
            assert_eq!(sheet.lines.len(), base);
            assert!(!sheet.notes.iter().any(|n| n.name.contains('Δ')));
        }
    }
    s.project.history(false).unwrap();
    assert!(s.project.review.is_none());
}

#[test]
fn 剛床なしの階では層せん断力と上端床の水平外力を区別し四節点の負担を示す() {
    let mut s = State::default();
    s.load(frame("9000 / 6000 / 3500,3500", 0).unwrap());
    omit_plates(&mut s);
    let mut ops: Vec<Edit> = Vec::new();
    for i in [1, 2] {
        ops.push(Box::new(SetStoryWeight {
            story: StoryId(i),
            weight: Some(500_000.),
        }));
    }
    s.project.commit(ops, "上下とも500 kN").unwrap();
    prepare(&mut s);
    let data = seismic(&s);
    let [lower, upper] = &data.table.rows[..] else {
        panic!()
    };
    assert_eq!(
        (
            lower.weight,
            lower.cumulative_weight,
            upper.cumulative_weight
        ),
        (500_000., 1_000_000., 500_000.)
    );
    assert_eq!(lower.qi, 200_000.);
    assert!(upper.pi > 0. && lower.pi < lower.qi);
    assert!((lower.pi + upper.pi - 200_000.).abs() < 0.01);
    let mut f = levels::Form::begin(1);
    f.field = levels::Field::Free;
    let ops = levels::edit(&s, &f, "").unwrap().ops;
    s.project.commit(ops, "剛床なし").unwrap();
    let invalid = s.project.session.frame_review_task(None, 1., true)();
    assert!(invalid.seismic.is_none());
    assert!(
        invalid
            .prepared
            .unwrap()
            .unwrap_err()
            .contains("採用した階重量が一致しません")
    );
    s.project
        .commit(
            vec![Box::new(SetStoryWeight {
                story: StoryId(1),
                weight: None,
            })],
            "下層は自動算定",
        )
        .unwrap();
    prepare(&mut s);
    let data = seismic(&s);
    let lower = &data.table.rows[0];
    assert!(!data.floors[0].manual && data.floors[1].manual);
    assert!(lower.qi > lower.pi && lower.pi > 0.);
    let nodes = s.project.model().floor_nodes(StoryId(1));
    let loads = &data.floors[0].loads_n;
    assert_eq!(loads.len(), 4);
    for &(id, n) in loads {
        assert!(nodes.contains(&id));
        assert!((n - lower.pi / 4.).abs() < 0.01);
    }
    assert_eq!(data.floors[1].loads_n.len(), 1);
}
