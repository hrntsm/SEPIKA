use super::*;
use crate::state::Selection;
use sepika_app::geometry::vec3::dist;

fn preview(s: &State, k: Kind, delta: Coord) -> Result<Draft> {
    let mut f = Form::default();
    let q = f.arm(s, k)?.map_or([0.; 3], |q| q.mm);
    f.prepare(s, k, View::Plan, q, add(q, delta))
}

#[test]
fn 端部移動は他端を維持して共有節点に接続する部材も一括で戻す() {
    let mut s = State::default();
    let a = endpoint(&s, 0).unwrap();
    let b = endpoint(&s, 1).unwrap();
    let d = preview(&s, Kind::End(0), [200., 0., 0.]).unwrap();
    let n = a.node_id().unwrap();
    let count = s
        .project
        .model()
        .elements
        .iter()
        .filter(|e| e.nodes.contains(&n))
        .count();
    assert!(count > 1);
    assert_eq!(d.lines.len(), count);
    assert_eq!(endpoint(&s, 0).unwrap().mm, a.mm);
    s.project.commit(d.ops, "端部移動").unwrap();
    assert_eq!(endpoint(&s, 0).unwrap().mm, [6200., 12000., 7200.]);
    assert_eq!(endpoint(&s, 1).unwrap().mm, b.mm);
    s.project.history(false).unwrap();
    assert_eq!(endpoint(&s, 0).unwrap().mm, a.mm);
    s.project.history(true).unwrap();
    assert_eq!(endpoint(&s, 0).unwrap().mm[0], 6200.);
}
#[test]
fn 共有節点を二重に動かさず複数の大梁を一括で平行移動する() {
    let mut s = State::default();
    let before = s.project.model();
    let n = endpoint(&s, 0).unwrap().node_id().unwrap();
    let beams = s
        .project
        .members
        .iter()
        .enumerate()
        .filter(|(_, m)| m.kind == "大梁" && before.elements[m.element.unwrap()].nodes.contains(&n))
        .map(|(i, _)| i)
        .collect::<Vec<_>>();
    assert!(beams.len() >= 2);
    s.select(beams, Selection::Replace);
    let d = preview(&s, Kind::Translate, [120., 30., 0.]).unwrap();
    s.project.commit(d.ops, "平行移動").unwrap();
    assert_eq!(
        s.project.model().node(n).unwrap().coord,
        [6120., 12030., 7200.]
    );
}

#[test]
fn 任意の平面で正負の角度と方向点が同じ軸を使い面外距離を維持する() {
    let mut s = State::default();
    cad::command(&mut s, "plane 3p 0,0,0 0,1,0 0,0,1").unwrap();
    let (_, plane) = cad::active(&s, View::Plan).unwrap();
    let center = [10., 20., 30.];
    for (angle, z) in [(90., 130.), (-90., -70.)] {
        let target = angle_point(&s, View::Plan, center, angle).unwrap();
        let r = Rotation::from_target(plane, center, target).unwrap();
        assert!(dist(r.apply([50., 120., 30.]), [50., 20., z]) < 1e-8);
    }
    assert!(Rotation::from_target(plane, center, [25., 20., 30.]).is_err());
}
#[test]
fn 回転は元の長さと材端の順序を維持する() {
    let mut s = State::default();
    let mut f = Form::default();
    f.arm(&s, Kind::Rotate).unwrap();
    let d = f
        .prepare(
            &s,
            Kind::Rotate,
            View::Plan,
            [10500., 12000., 7200.],
            [10500., 13000., 7200.],
        )
        .unwrap();
    s.project.commit(d.ops, "回転").unwrap();
    assert!(dist(endpoint(&s, 0).unwrap().mm, [10500., 7500., 7200.]) < 1e-6);
    assert!(dist(endpoint(&s, 1).unwrap().mm, [10500., 16500., 7200.]) < 1e-6);
}

#[test]
fn 連続複写は指定済みの複写先を保ち全て一回で取り消せる() {
    let mut s = State::default();
    let d = splice::edit(&s, 0, "i600").unwrap();
    s.project.commit(d.ops, "継手").unwrap();
    let before = s.project.model().elements.len();
    let mut f = Form::default();
    f.arm(&s, Kind::Copy).unwrap();
    let mut copy = |y| f.prepare(&s, Kind::Copy, View::Plan, [0.; 3], [0., y, 0.]);
    assert_eq!(copy(2000.).unwrap().lines.len(), 1);
    assert!(copy(2000.).is_err());
    assert!(copy(-6000.).is_err());
    let d = copy(4000.).unwrap();
    assert_eq!(d.lines.len(), 2);
    assert_eq!(s.project.model().elements.len(), before);
    s.project.commit(d.ops, "連続複写").unwrap();
    assert_eq!(s.project.model().elements.len(), before + 2);
    assert_eq!(s.project.model().member_splices.len(), 3);
    for e in &s.project.model().elements[before..] {
        assert_eq!(e.section, Some(SectionId(0)));
        assert_eq!(s.project.splice_mm[&e.id].as_deref().unwrap(), [600.]);
    }
    s.project.history(false).unwrap();
    assert_eq!(s.project.model().elements.len(), before);
    assert_eq!(s.project.model().member_splices.len(), 1);
    s.project.history(true).unwrap();
    assert_eq!(s.project.model().elements.len(), before + 2);
}

#[test]
fn 配列は元を含む行列数で同一位置を二重に新設しない() {
    let mut s = State::default();
    assert!(preview(&s, Kind::Copy, [9000., 0., 0.]).is_err());
    let outer = s
        .project
        .members
        .iter()
        .position(|m| m.reference == [[15000., 12000., 7200.], [21000., 12000., 7200.]])
        .unwrap();
    s.select([outer], Selection::Replace);
    let mut f = Form {
        counts: Some([3, 2]),
        ..Default::default()
    };
    f.arm(&s, Kind::Array).unwrap();
    let n = s.project.model().nodes.len();
    let draft = f
        .prepare(&s, Kind::Array, View::Plan, [0.; 3], [6000., 3000., 0.])
        .unwrap();
    assert_eq!(draft.lines.len(), 5);
    assert!(
        draft
            .lines
            .contains(&vec![[27000., 15000., 7200.], [33000., 15000., 7200.]])
    );
    s.project.commit(draft.ops, "配列").unwrap();
    assert_eq!(s.project.model().nodes.len(), n + 6);
    assert!(array([0., 1., 0.], [2, 2], &s, View::Plan).is_err());
    assert!(array([20., 20., 20.], [2, 2], &s, View::Plan).is_err());
}
#[test]
fn 既存の梁途中への複写は両端の取付を作り基準外への単独移動を拒否する() {
    let mut s = State::default();
    let d = preview(&s, Kind::Copy, [0., -3000., 0.]).unwrap();
    s.project.commit(d.ops, "複写").unwrap();
    assert_eq!(s.project.model().frame_connections.len(), 2);
    let id = s.project.model().elements.last().unwrap().id;
    let index = s
        .project
        .members
        .iter()
        .position(|m| m.element == Some(id.index()))
        .unwrap();
    s.select([index], Selection::Replace);
    assert!(preview(&s, Kind::End(0), [0., 50., 0.]).is_err());
    assert_eq!(endpoint(&s, 0).unwrap().mm, [6000., 9000., 7200.]);
}
#[test]
fn 柱の複写では元の脚部の拘束を維持し新設節点を自由にする() {
    let mut s = State::default();
    s.load(frame("9000 / 6000 / 3500", 0).unwrap());
    let i = s
        .project
        .members
        .iter()
        .position(|m| m.kind == "柱")
        .unwrap();
    s.select([i], Selection::Replace);
    let n = endpoint(&s, 0).unwrap().node_id().unwrap();
    let original = s.project.model().node(n).unwrap().restraint;
    assert_ne!(original, Dof6Mask::FREE);
    let d = preview(&s, Kind::Copy, [18000., 0., 0.]).unwrap();
    s.project.commit(d.ops, "柱複写").unwrap();
    let m = s.project.model();
    assert_eq!(m.node(n).unwrap().restraint, original);
    for &id in &m.elements.last().unwrap().nodes {
        let node = m.node(id).unwrap();
        assert_eq!(node.restraint, Dof6Mask::FREE);
        assert!(node.support_spring.is_none());
    }
}
#[test]
fn x形ブレースは一組で複写し力の伝達と座屈拘束を区別して保存する() {
    let mut s = State::default();
    s.load(frame("9000 / 6000 / 3500", 0).unwrap());
    let m = s.project.model();
    let ends = [[0., 0., 0.], [9000., 0., 3500.]].map(|q| (point_at(m, q).unwrap(), None));
    let d = brace::cross(
        &s.project,
        ends,
        Some(SectionId(4)),
        [true, false, false, false],
    )
    .unwrap();
    s.project.commit(d.ops, "X形").unwrap();
    let braces = s
        .project
        .members
        .iter()
        .enumerate()
        .filter_map(|(i, m)| (m.kind == "ブレース").then_some(i))
        .collect::<Vec<_>>();
    s.select([braces[0]], Selection::Replace);
    let offset = [0., 6000., 0.];
    assert!(preview(&s, Kind::Copy, offset).is_err());
    s.select(braces, Selection::Replace);
    let first = s.project.model().elements.len() as u32;
    let d = preview(&s, Kind::Copy, offset).unwrap();
    s.project.commit(d.ops, "X形複写").unwrap();
    let path = std::env::temp_dir().join(format!("sepika-copy-x-{}.ovika", std::process::id()));
    s.project.save(path.clone()).unwrap();
    let saved = Project::open(path.clone()).unwrap();
    std::fs::remove_file(path).unwrap();
    assert!(
        saved
            .model()
            .frame_connections
            .contains(&FrameConnection::Crossing {
                members: [ElemId(first), ElemId(first + 1)],
                transfer: true,
                buckling_restraint: false,
            })
    );
}
#[test]
fn 手入力部材荷重は選択を必須とし節点荷重を増やさない() {
    let mut s = State::default();
    let src = *members(&s).unwrap().first().unwrap();
    let lc = s.project.model().load_cases[0].id;
    let node = endpoint(&s, 0).unwrap().node_id().unwrap();
    let cmd = |input| {
        Box::new(EditManualLoad {
            lc,
            target: LoadEditTarget::New,
            name: "設備".into(),
            input,
        }) as Edit
    };
    s.project
        .commit(
            vec![
                cmd(ManualLoadInput::Member {
                    elem: src,
                    direction: MemberLoadDirection::Global([0., 0., -1.]),
                    loading: MemberLoading::Fixed(MemberLoadKind::Point { a: 2000., p: 5000. }),
                }),
                cmd(ManualLoadInput::Nodal {
                    node,
                    values: [0., 0., -500., 0., 0., 0.],
                }),
            ],
            "荷重",
        )
        .unwrap();
    assert!(preview(&s, Kind::Copy, [0., 2000., 0.]).is_err());
    for copy in [true, false] {
        let mut f = Form {
            loads: Some(copy),
            ..Default::default()
        };
        f.arm(&s, Kind::Copy).unwrap();
        let d = f
            .prepare(&s, Kind::Copy, View::Plan, [0.; 3], [0., 2000., 0.])
            .unwrap();
        s.project.commit(d.ops, "複写").unwrap();
        let case = &s.project.model().load_cases[0];
        assert_eq!(case.manual_nodal().count(), 1);
        assert_eq!(case.manual_member().count(), if copy { 2 } else { 1 });
        s.project.history(false).unwrap();
    }
}
