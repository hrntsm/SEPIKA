use super::*;
use crate::{
    editing::Tool,
    scene::Key,
    state::{Rect, View},
};
use sepika_app::ids::SectionId;

fn sheet(s: &State, v: View) -> Sheet {
    let r = Rect {
        x: 30.,
        y: 20.,
        w: 1400.,
        h: 950.,
    };
    Sheet::new(s, Key::new(s, v, r, 0), 0)
}
#[test]
fn 視線から三図の座標を復元し平行な平面は拒否する() {
    let mut s = State::default();
    s.cad.mode = Mode::Free;
    for v in View::ALL {
        s.cameras[v as usize].pan = [19., -32.];
        s.cameras[v as usize].zoom_log = 0.25;
        let sh = sheet(&s, v);
        let q = cad::active(&s, v).unwrap().1.point([2345., 4521.]);
        let (got, kind) = sh.drawing_point(&s, sh.map(q), None).unwrap();
        assert_eq!(kind, Mode::Free);
        assert!(dist(got.mm, q) < 0.01, "{v:?} {:?} → {:?}", q, got.mm);
    }
    cad::command(&mut s, "plane axis").unwrap();
    assert!(
        sheet(&s, View::Plan)
            .drawing_point(&s, [400., 400.], None)
            .is_err()
    );
}

#[test]
fn 立体図のキャッシュを再利用しても自由点は選択階の高さになる() {
    let mut s = State::default();
    s.cad.mode = Mode::Free;
    let sh = sheet(&s, View::Orbit);
    let screen = sh.map([3100., 4300., 7200.]);
    for (level, z) in [(2, 7200.), (1, 3600.)] {
        s.set_level(level);
        let (point, _) = sh.drawing_point(&s, screen, None).unwrap();
        assert!((point.mm[2] - z).abs() < 1e-6);
    }
}

#[test]
fn 立体図で格子点を指定して同位置の既存節点を再利用する() {
    let mut s = State::default();
    s.cad.mode = Mode::Grid;
    let sh = sheet(&s, View::Orbit);
    let (q, kind) = sh
        .drawing_point(&s, sh.map([6000., 6000., 3600.]), None)
        .unwrap();
    assert_eq!(kind, Mode::Grid);
    assert_eq!(q.mm, [6000., 6000., 3600.]);
    assert!(matches!(q.point, SnapPoint::Node(_)));
}

#[test]
fn 中心合わせのハンチ途中で梁上端は端部と中央の間にある() {
    let mut s = State::default();
    let (d, _) = editing::profile::edit(&s, 0, false, 1, "900 600 700,200,10,16,13").unwrap();
    s.project.commit(d.ops, "端部").unwrap();
    let sh = sheet(&s, View::Plan);
    s.cad.mode = Mode::Top;
    let (q, _) = sh
        .drawing_point(&s, sh.map([7200., 12000., 7200.]), None)
        .unwrap();
    assert!(dist(q.mm, [7200., 12000., 7500.]) < 0.01);
}
#[test]
fn 投影上の交差や延長線は実交点にならず垂線の足は三次元で決まる() {
    let line = [[0.; 3], [100., 0., 100.]];
    assert_eq!(
        crossing(line, [[50., -2., 50.], [50., 2., 50.]]),
        Some([50., 0., 50.])
    );
    assert!(crossing(line, [[50., -2., 49.], [50., 2., 49.]]).is_none());
    assert!(crossing(line, [[150., -2., 150.], [150., 2., 150.]]).is_none());
    assert!(crossing(line, line).is_none());
    assert_eq!(foot(line, [100., 20., 0.]), Some([50., 0., 50.]));
    assert!(foot(line, [300., 20., 0.]).is_none());
}
#[test]
fn 自動は既存節点を優先し面内限定では別の高さの節点を使わない() {
    let mut s = State::default();
    let sh = sheet(&s, View::Plan);
    let pt = sh.map([6000., 6000., 7200.]);
    let (node, mode) = sh.drawing_point(&s, pt, None).unwrap();
    assert_eq!(mode, Mode::End);
    assert!(matches!(node.point, SnapPoint::Node(_)));
    cad::command(&mut s, "plane 3p 0,0,7700 1,0,7700 0,1,7700").unwrap();
    cad::command(&mut s, "plane lock").unwrap();
    let (point, mode) = sh.drawing_point(&s, pt, None).unwrap();
    assert_eq!(mode, Mode::Free);
    assert_eq!(point.mm[2], 7700.);
    cad::command(&mut s, "snap end").unwrap();
    assert!(sh.drawing_point(&s, pt, None).is_err());
}
#[test]
fn 柱面と継手と梁上端は同じ大梁でも異なる実位置を返す() {
    let mut s = State::default();
    let d = editing::splice::edit(&s, 0, "fi600").unwrap();
    s.project.commit(d.ops, "継手").unwrap();
    let sh = sheet(&s, View::Plan);
    for (mode, x, z) in [
        (Mode::Face, 6200., 7200.),
        (Mode::Splice, 6800., 7200.),
        (Mode::Top, 10500., 7450.),
        (Mode::Axis, 10500., 7200.),
    ] {
        s.cad.mode = mode;
        let expected = [x, 12000., z];
        let (q, kind) = sh.drawing_point(&s, sh.map(expected), None).unwrap();
        assert_eq!(kind, mode);
        assert!(dist(q.mm, expected) < 0.01, "{mode:?} {:?}", q.mm);
    }
    s.cad.mode = Mode::Splice;
    assert!(
        sh.drawing_point(&s, sh.map([9000., 12000., 7200.]), None)
            .is_err()
    );
}
#[test]
fn 中点から垂線の足へ引いた大梁は両端を既存大梁に取り付ける() {
    let mut s = State::default();
    let sh = sheet(&s, View::Plan);
    s.cad.mode = Mode::Mid;
    let a = sh
        .drawing_point(&s, sh.map([10500., 12000., 7200.]), None)
        .unwrap()
        .0;
    s.cad.mode = Mode::Foot;
    let p = sh.map([10500., 6000., 7200.]);
    assert!(sh.drawing_point(&s, p, None).is_err());
    let b = sh.drawing_point(&s, p, Some(a.mm)).unwrap().0;
    assert_eq!(b.mm, [10500., 6000., 7200.]);
    let before = s.project.model().nodes.len();
    let d = editing::line_at(
        &s.project,
        Tool::Girder,
        a,
        b,
        Some(SectionId(0)),
        [None, None],
    )
    .unwrap();
    assert_eq!(s.project.model().nodes.len(), before);
    s.project.commit(d.ops, "大梁").unwrap();
    let model = s.project.model();
    assert_eq!(model.nodes.len(), before + 2);
    assert_eq!(model.frame_connections.len(), 2);
}

#[test]
fn 透視でも作業平面と奥行きの異なる材軸上の点を復元する() {
    let mut s = State::default();
    let plan = sheet(&s, View::Plan).map([2100., 4100., 0.]);
    let c = &mut s.cameras[View::Orbit as usize];
    c.perspective = true;
    c.drag(View::Orbit, [36., 18.], false, false, [0.; 2]);
    c.scale_at([40., -20.], 0.2);
    let sh = sheet(&s, View::Orbit);
    assert_eq!(sheet(&s, View::Plan).map([2100., 4100., 0.]), plan);
    s.cad.mode = Mode::Free;
    let q = cad::active(&s, View::Orbit)
        .unwrap()
        .1
        .point([2345., 4521.]);
    assert!(dist(sh.drawing_point(&s, sh.map(q), None).unwrap().0.mm, q) < 0.01);
    s.cad.restrict = false;
    s.cad.mode = Mode::Axis;
    let q = [6000., 12000., 7200.];
    let p = [7600., 12000., 7200.];
    assert!((sh.projection.weight(q) - sh.projection.weight(p)).abs() > 0.001);
    assert!(dist(sh.drawing_point(&s, sh.map(p), None).unwrap().0.mm, p) < 0.02);
}
