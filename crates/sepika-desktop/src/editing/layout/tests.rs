use super::*;
use sepika_app::geometry::vec3::dist;
fn state(mode: usize) -> State {
    let mut s = State::default();
    s.load(frame("6000,6000 / 4000 / 3500", mode).unwrap());
    s.view = View::Plan;
    s
}
fn n(s: &State, x: f64, y: f64) -> u32 {
    s.project
        .model()
        .nodes
        .iter()
        .find(|p| p.coord == [x, y, 3500.])
        .unwrap()
        .id
        .0
}
fn coord(s: &State, id: u32) -> Coord {
    s.project.model().node(NodeId(id)).unwrap().coord
}
fn form(s: &State) -> Form {
    Form::begin(
        s,
        s.project.axes.iter().position(|a| a.name == "X2").unwrap(),
    )
}
fn apply(s: &mut State, cmd: &str) {
    let d = form(s)
        .prepare(s, cmd)
        .unwrap_or_else(|e| panic!("{cmd} {e}"));
    s.project.commit(d.ops, "作図").unwrap()
}

#[test]
fn 通り芯移動の追従範囲を選び事前確認と取消を行う() {
    let mut s = state(0);
    let (a, b) = (n(&s, 6000., 0.), n(&s, 6000., 4000.));
    let mut f = form(&s);
    assert!(f.selected.contains(&NodeId(a)));
    f.pick(&s, Pick::Toggle(NodeId(b)), &mut String::new())
        .unwrap();
    let d = f.prepare(&s, "300").unwrap();
    assert!(d.lines.contains(&vec![[6300., 0., 3500.]]));
    assert!(!d.lines.contains(&vec![[6300., 4000., 3500.]]));
    assert_eq!(coord(&s, a)[0], 6000.);
    s.project.commit(d.ops, "通り").unwrap();
    assert_eq!(coord(&s, a)[0], 6300.);
    assert_eq!(coord(&s, b)[0], 6000.);
    assert!(f.prepare(&s, "200").is_err());
    assert_eq!(
        s.project
            .model()
            .axis_offset_mm("X2", [6300., 0., 0.])
            .unwrap(),
        0.
    );
    s.project.history(false).unwrap();
    assert_eq!(coord(&s, a)[0], 6000.);
    s.project.history(true).unwrap();
    assert_eq!(coord(&s, a)[0], 6300.);
    assert!(form(&s).prepare(&s, "shift X2 5700").is_err());
}

#[test]
fn 通りの離れを保持する点と絶対座標を保存し解除後も戻せる() {
    let mut s = state(2);
    let (a, b) = (n(&s, 6000., 0.), n(&s, 6000., 4000.));
    apply(&mut s, &format!("axis {a} X2 Y1"));
    apply(&mut s, &format!("fixed {b}"));
    let path = std::env::temp_dir().join(format!("sepika-layout-{}.ovika", std::process::id()));
    s.project.save(path.clone()).unwrap();
    s.load(Project::open(path.clone()).unwrap());
    std::fs::remove_file(path).unwrap();
    assert_eq!(s.project.model().layout_rules.len(), 2);
    apply(&mut s, "shift X2 500");
    assert_eq!(coord(&s, a), [6500., 0., 3500.]);
    assert_eq!(coord(&s, b), [6000., 4000., 3500.]);
    apply(&mut s, "shift Y1 200");
    assert_eq!(coord(&s, a), [6500., 200., 3500.]);
    apply(&mut s, "release 2");
    assert_eq!(s.project.model().layout_rules.len(), 1);
    s.project.history(false).unwrap();
    assert_eq!(s.project.model().layout_rules.len(), 2);
}

#[test]
fn 等間隔と節点基準を依存順に再生成し距離指定へ変更する() {
    let mut s = state(2);
    let (a, b, c, d) = (
        n(&s, 0., 0.),
        n(&s, 6000., 0.),
        n(&s, 12000., 0.),
        n(&s, 6000., 4000.),
    );
    apply(&mut s, &format!("relative {d} {b}"));
    apply(&mut s, &format!("equal {a} {b} {c}"));
    apply(&mut s, "shift X3 2000");
    assert_eq!(coord(&s, b), [7000., 0., 3500.]);
    assert_eq!(coord(&s, d), [7000., 4000., 3500.]);
    apply(&mut s, &format!("edit 2 span {b} {a} {c} j2500"));
    assert_eq!(coord(&s, b), [11500., 0., 3500.]);
    apply(&mut s, "shift X3 -1000");
    assert_eq!(coord(&s, d), [10500., 4000., 3500.]);
    apply(&mut s, &format!("edit 2 span {b} {a} {c} 1/4"));
    assert_eq!(coord(&s, b), [3250., 0., 3500.]);
    let stale = form(&s);
    assert!(
        stale
            .prepare(&s, &format!("relative {c} {d}"))
            .err()
            .unwrap()
            .to_string()
            .contains("循環")
    );
    assert!(
        stale
            .prepare(&s, &format!("fixed {b}"))
            .err()
            .unwrap()
            .to_string()
            .contains("競合")
    );
    assert!(
        stale
            .prepare(&s, &format!("edit 2 span {b} {a} {c} i14000"))
            .is_err()
    );
    assert_eq!(s.project.model().layout_rules.len(), 2);
    assert_eq!(coord(&s, b), [3250., 0., 3500.]);
    apply(&mut s, "regen");
    assert_eq!(coord(&s, d), [3250., 4000., 3500.]);
}

#[test]
fn 直交と平行は対象材の反対端と長さを保ち基準材の変更に追従する() {
    let mut s = state(2);
    let a = n(&s, 0., 0.);
    let b = n(&s, 6000., 0.);
    let c = n(&s, 6000., 4000.);
    let d = n(&s, 12000., 4000.);
    for (u, v) in [(a, b), (c, d)] {
        let p = &s.project;
        let [start, end] = [u, v].map(|id| point_at(p.model(), coord(&s, id)).unwrap());
        let draft = line_at(
            p,
            Tool::Girder,
            start,
            end,
            Some(SectionId(0)),
            [None, None],
        )
        .unwrap();
        s.project.commit(draft.ops, "梁").unwrap();
    }
    apply(&mut s, "perp 0 1 j +");
    assert_eq!(coord(&s, d), [6000., 10000., 3500.]);
    assert_eq!(coord(&s, c), [6000., 4000., 3500.]);
    apply(&mut s, "edit 1 parallel 0 1 j +");
    assert_eq!(coord(&s, d), [12000., 4000., 3500.]);
    s.project
        .commit(
            vec![Box::new(SetNodeCoord {
                node: NodeId(b),
                coord: [3000., 4000., 3500.],
            })],
            "節点移動",
        )
        .unwrap();
    assert!(dist(coord(&s, d), [9600., 8800., 3500.]) < 1e-6);
    assert!(
        s.project
            .commit(
                vec![Box::new(SetNodeCoord {
                    node: NodeId(d),
                    coord: [1., 2., 3500.]
                })],
                "競合"
            )
            .is_err()
    );
    s.project.history(false).unwrap();
    assert_eq!(coord(&s, d), [12000., 4000., 3500.]);
}

#[test]
fn 線上だけの点と明示した離れの追従点を区別する() {
    let mut s = state(2);
    let a = NodeId(n(&s, 6000., 0.));
    let b = NodeId(n(&s, 12000., 4000.));
    apply(&mut s, &format!("axis {} X2", b.0));
    let mut m = s.project.model().clone();
    let (g, i) = m.layout_axis("X2").unwrap();
    m.axes[g].axes[i].nodes.retain(|&id| id != a);
    let f = AxisFollowers::for_axis(&m, "X2").unwrap();
    assert!(f.candidates.contains(&a));
    assert!(!f.members.contains(&a));
    assert!(f.explicit.contains(&b));
    assert!(!f.members.contains(&b));
    apply(&mut s, "shift X2 300");
    assert_eq!(coord(&s, b.0), [12300., 4000., 3500.]);
}

#[test]
fn 新設端ごとに追従と絶対を選び複写先の通りへ引き継ぐ() {
    let mut s = state(2);
    let p = &s.project;
    let [a, b] =
        [[0., 1200., 3500.], [3000., 1200., 3500.]].map(|q| point_at(p.model(), q).unwrap());
    let mut d = line_at(p, Tool::Girder, a, b, Some(SectionId(0)), [None, None]).unwrap();
    retain_ends(&s, &mut d, [a, b], [Some(true), Some(false)], [false; 2]).unwrap();
    s.project.commit(d.ops, "梁").unwrap();
    let copy = |x| EditFrameMembers::Copy {
        members: [ElemId(0)].into_iter().collect(),
        offsets_mm: vec![[x, 0., 0.]],
        member_loads: false,
    };
    assert!(
        s.project
            .commit(vec![Box::new(copy(4500.))], "通りなし")
            .is_err()
    );
    s.project
        .commit(vec![Box::new(copy(6000.))], "複写")
        .unwrap();
    assert_eq!(s.project.model().layout_rules.len(), 4);
    apply(&mut s, "shift X2 200");
    let m = s.project.model();
    let ends = |i: usize| {
        m.elements[i]
            .nodes
            .iter()
            .map(|&id| m.node(id).unwrap().coord)
            .collect::<Vec<_>>()
    };
    assert_eq!(ends(0), [a.mm, b.mm]);
    assert_eq!(ends(1), [[6200., 1200., 3500.], [9000., 1200., 3500.]]);
    s.project.history(false).unwrap();
    s.project.history(false).unwrap();
    assert_eq!(s.project.model().layout_rules.len(), 2);
}

#[test]
fn 取付節点と作図拘束が連鎖し競合したときは元の接続を維持する() {
    let mut s = state(0);
    let p = &s.project;
    let [a, b] =
        [[3000., 0., 3500.], [3000., 4000., 3500.]].map(|q| point_at(p.model(), q).unwrap());
    let d = line_at(p, Tool::Girder, a, b, Some(SectionId(0)), [None, None]).unwrap();
    s.project.commit(d.ops, "途中取付").unwrap();
    let id = point_at(s.project.model(), a.mm)
        .unwrap()
        .node_id()
        .unwrap();
    let base = n(&s, 0., 0.);
    let other = n(&s, 12000., 0.);
    apply(&mut s, &format!("relative {other} {}", id.0));
    assert!(
        form(&s)
            .prepare(&s, &format!("relative {base} {}", id.0))
            .is_err()
    );
    assert!(form(&s).prepare(&s, &format!("fixed {}", id.0)).is_err());
    apply(&mut s, "shift X2 1000");
    assert_eq!(coord(&s, id.0), [3500., 0., 3500.]);
    assert_eq!(coord(&s, other), [12500., 0., 3500.]);
}

#[test]
fn 絶対座標の保持は解析支点を増やさず変位と反力を変えない() {
    let mut s = State::default();
    let solve = |s: &State| {
        s.project.session.linear_preview_task("DL".into())()
            .unwrap()
            .single
            .response
    };
    let before = solve(&s);
    let node = before
        .disp
        .iter()
        .take(s.project.model().nodes.len())
        .position(|d| d[2].abs() > 1e-6)
        .unwrap();
    let d = Form::begin(&s, 0)
        .prepare(&s, &format!("fixed {node}"))
        .unwrap();
    s.project.commit(d.ops, "絶対座標").unwrap();
    let after = solve(&s);
    assert!((before.disp[node][2] - after.disp[node][2]).abs() < 1e-8);
    assert!(
        (before.support_reactions.unwrap().total_n[2]
            - after.support_reactions.unwrap().total_n[2])
            .abs()
            < 1e-5
    );
}

#[test]
fn 取付位置の明示比率は通りと一致しても比率を保持し自動時だけ通りに追従する() {
    for (explicit, x_mm) in [(true, 6000.), (false, 6400.)] {
        let mut s = state(2);
        let [a, b] = [[0., 1200., 3500.], [9000., 1200., 3500.]]
            .map(|q| point_at(s.project.model(), q).unwrap());
        let host = line_at(
            &s.project,
            Tool::Girder,
            a,
            b,
            Some(SectionId(0)),
            [None, None],
        )
        .unwrap();
        s.project.commit(host.ops, "取付先").unwrap();
        let [a, b] = [[6000., 1200., 3500.], [6000., 3200., 3500.]]
            .map(|q| point_at(s.project.model(), q).unwrap());
        let binding = explicit.then_some((ElemId(0), AttachmentPosition::Ratio(2. / 3.)));
        let mut d = line_at(
            &s.project,
            Tool::Girder,
            a,
            b,
            Some(SectionId(0)),
            [binding, None],
        )
        .unwrap();
        retain_ends(&s, &mut d, [a, b], [Some(true), None], [explicit, false]).unwrap();
        s.project.commit(d.ops, "取付材").unwrap();
        apply(&mut s, "shift X2 400");
        let m = s.project.model();
        let node = m.elements[1].nodes[0];
        assert_eq!(m.node(node).unwrap().coord, [x_mm, 1200., 3500.]);
        assert!(m.layout_rules.is_empty());
    }
}
