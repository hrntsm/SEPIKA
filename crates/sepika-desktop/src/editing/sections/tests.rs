use super::*;
use crate::state::Selection;
fn third() -> State {
    let mut s = State::default();
    let i = s
        .project
        .members
        .iter()
        .position(|m| m.kind == "大梁" && s.project.story(m) == "3階")
        .unwrap();
    s.select([i], Selection::Replace);
    s
}
fn select_h(f: &mut Form, s: &State) -> String {
    let mut input = f.field(f.focus).to_owned();
    f.pick(s, Pick::Catalog(CatalogShape::H), &mut input)
        .unwrap();
    let i = catalog::families(CatalogShape::H)
        .iter()
        .position(|n| *n == "H(const)")
        .unwrap();
    f.pick(s, Pick::Family(i), &mut input).unwrap();
    input = "400×200 9x12".into();
    let index = f
        .matches(&input)
        .into_iter()
        .find(|(_, n)| *n == "H-400x200x9x12x13")
        .unwrap()
        .0;
    f.pick(s, Pick::Entry(index), &mut input).unwrap();
    input
}
fn check_h(sec: &Section) {
    assert_eq!(sec.depth, 400.);
    assert!((sec.area - 8329.070842).abs() < 1e-6);
    assert!((sec.iy - 225549508.6).abs() < 1e-5);
    assert!((sec.iz - 16031656.8).abs() < 1e-5);
    assert_eq!(sec.as_y, 4000.);
    assert!((sec.as_z - 3290.892368).abs() < 1e-6);
    assert_eq!(sec.property_basis.as_y, PropertyBasis::Supplied);
    assert_eq!(sec.property_basis.as_z, PropertyBasis::Supplied);
    assert!((sec.j - 363853.9238).abs() < 1e-6);
    assert_eq!(sec.property_basis.j, PropertyBasis::Supplied);
}
#[test]
fn 規格表値を三階だけに使い符号と他階と材料を保ち保存後も再検定する() {
    let mut s = third();
    let old = s
        .project
        .section(&s.project.members[s.selected.unwrap()], 1)
        .unwrap()
        .clone();
    let before = s.project.session.ratio_preview_task()().unwrap();
    s.project.ratios = Some(Ok(before));
    let mut f = Form::change(&s).unwrap();
    let input = select_h(&mut f, &s);
    let d = f.prepare(&s, &input).unwrap();
    assert_eq!(d.lines.len(), 17);
    check_h(f.preview.as_ref().unwrap());
    assert!(s.project.ratios.is_some());
    s.project.commit(d.ops, "規格").unwrap();
    assert!(s.project.ratios.is_none());
    assert!(f.prepare(&s, &input).is_err());
    let verify = |p: &Project| {
        for m in p.members.iter().filter(|m| m.kind == "大梁") {
            let sec = p.section(m, 1).unwrap();
            if p.story(m) == "3階" {
                assert_eq!(sec.name, "G1");
                assert_eq!(sec.material, old.material);
                check_h(sec)
            } else {
                assert_eq!(sec, &old)
            }
        }
    };
    verify(&s.project);
    s.project.history(false).unwrap();
    assert_eq!(
        s.project
            .section(&s.project.members[s.selected.unwrap()], 1),
        Some(&old)
    );
    s.project.history(true).unwrap();
    let path = std::env::temp_dir().join(format!("catalog-{}.ovika", std::process::id()));
    s.project.save(path.clone()).unwrap();
    let p = Project::open(path.clone()).unwrap();
    std::fs::remove_file(path).unwrap();
    verify(&p);
    p.session.ratio_preview_task()().unwrap();
}
#[test]
fn 同寸法の規格を選び直すと指定と自動の両方向のせん断有効断面積が表値に戻る() {
    let mut s = third();
    let mut f = Form::change(&s).unwrap();
    let input = select_h(&mut f, &s);
    let d = f.prepare(&s, &input).unwrap();
    let id = f.preview.as_ref().unwrap().id;
    s.project.commit(d.ops, "規格").unwrap();
    for (mode, input) in [(0, "3000"), (1, "")] {
        let d = attributes::edit(&s, Property::ShearArea, mode, [false; 8], input).unwrap();
        assert_eq!(d.lines.len(), 17);
        s.project.commit(d.ops, "せん断有効断面積").unwrap();
    }
    let old = s.project.model().section(id).unwrap().clone();
    assert_eq!(old.as_z, 3000.);
    assert_eq!(old.property_basis.as_z, PropertyBasis::Supplied);
    assert_eq!(old.property_basis.as_y, PropertyBasis::Shape);

    let mut f = Form::change(&s).unwrap();
    let input = select_h(&mut f, &s);
    let d = f.prepare(&s, &input).unwrap();
    let preview = f.preview.as_ref().unwrap();
    assert_eq!(preview.shape, old.shape);
    check_h(preview);
    s.project.commit(d.ops, "規格の再選択").unwrap();
    check_h(s.project.model().section(id).unwrap());
    s.project.history(false).unwrap();
    assert_eq!(s.project.model().section(id), Some(&old));
}
#[test]
fn 登録と配置は独立し重複と変更後の古い規格選択を拒否する() {
    let mut s = third();
    let mut f = Form::new(&s, Some(FrameSectionUse::Girder));
    let mut input = select_h(&mut f, &s);
    assert_eq!(input, "");
    assert!(f.prepare(&s, "G1").is_err());
    let d = f.prepare(&s, "G71").unwrap();
    let n = s.project.model().sections.len();
    assert_eq!(f.preview.as_ref().unwrap().id.index(), n);
    s.project.commit(d.ops, "登録").unwrap();
    check_h(&s.project.model().sections[n]);
    let mut f = Form::new(&s, None);
    input = select_h(&mut f, &s);
    f.pick(&s, Pick::Focus(Field::Search), &mut input).unwrap();
    assert!(f.prepare(&s, "9999999").is_err());
    assert!(f.entry.is_none());
    s.project.history(false).unwrap();
    assert_eq!(s.project.model().sections.len(), n);
}
#[test]
fn 詳細断面と実配筋を往復し不成立の鉄筋配置を拒否する() {
    for (k, input) in [
        (Kind::H, "400 200 9 12 13"),
        (Kind::Box, "400 400 16 16 40"),
        (Kind::Round, "30"),
        (Kind::Pipe, "200 9"),
        (Kind::Flat, "100 12"),
        (Kind::Tee, "150 100 6 9"),
        (Kind::Channel, "200 80 8 12"),
        (Kind::Slab, "150"),
        (Kind::Column, "800 800 D25 5 5 40 D13 100 2 2"),
        (Kind::Beam, "500 700 D19 4,2 4 40 D13 100 2"),
        (Kind::Circle, "800 19 12 40 D13 100 溶接閉鎖型"),
    ] {
        let values = input
            .split_whitespace()
            .map(str::to_owned)
            .collect::<Vec<_>>();
        let shape = k.parse(&values).unwrap();
        assert_eq!(Kind::from_shape(&shape).unwrap(), (k, values));
    }
    let bad = "200 600 D25 20 4 40 D13 100 2"
        .split_whitespace()
        .map(str::to_owned)
        .collect::<Vec<_>>();
    assert!(Kind::Beam.parse(&bad).is_err());
}

#[test]
fn 鉄筋コンクリート梁の主筋だけ変更し断面性能を保持して数値径と呼び名を保存する() {
    let mut s = third();
    let mut f = Form::new(&s, None);
    let mut input = "RG1".to_string();
    f.pick(&s, Pick::Shape(Kind::Beam), &mut input).unwrap();
    f.values = "500 700 D19 4,2 4 40 D13 100 2"
        .split_whitespace()
        .map(str::to_owned)
        .collect();
    let d = f.prepare(&s, "500").unwrap();
    let mut expected = f.preview.take().unwrap();
    let id = expected.id;
    s.project.commit(d.ops, "RC梁登録").unwrap();
    let mut f = Form::new(&s, None);
    f.pick(&s, Pick::Registered(id), &mut input).unwrap();
    f.pick(&s, Pick::Focus(Field::Value(2)), &mut input)
        .unwrap();
    assert_eq!(input, "D19");
    let d = f.prepare(&s, "19").unwrap();
    s.project.commit(d.ops, "配筋変更").unwrap();
    if let Some(SectionShape::RcBeamRect { rebar, .. }) = &mut expected.shape {
        assert_eq!(rebar.bar_positions(500., 700.).unwrap().len(), 10);
        rebar.main_dia = RebarSize::DiameterMm(19.);
    } else {
        panic!("RC梁がありません")
    }
    assert_eq!(s.project.model().section(id), Some(&expected));
    let path = std::env::temp_dir().join(format!("rcbars-{}.ovika", std::process::id()));
    s.project.save(path.clone()).unwrap();
    let project = Project::open(path.clone()).unwrap();
    std::fs::remove_file(path).unwrap();
    assert_eq!(project.model().section(id), Some(&expected));
}
#[test]
fn 共有先の規格を変更しても通り側の端部断面とハンチを維持する() {
    let mut s = third();
    let i = s
        .project
        .members
        .iter()
        .position(|m| {
            m.kind == "大梁"
                && s.project.story(m) == "3階"
                && m.reference[0][0] == 6000.
                && m.reference[1][0] == 15000.
        })
        .unwrap();
    s.select([i], Selection::Replace);
    let axis = 3 + s.project.axes.iter().position(|a| a.name == "X2").unwrap();
    let (draft, _) = profile::edit(&s, axis, true, 0, "900 600 650,200,10,16,13").unwrap();
    s.project.commit(draft.ops, "端部").unwrap();
    let before = s.project.model().girder_profiles.clone();
    let mut f = Form::change(&s).unwrap();
    let mut input = select_h(&mut f, &s);
    f.pick(&s, Pick::Story(false), &mut input).unwrap();
    let d = f.prepare(&s, &input).unwrap();
    assert!(d.lines.len() > 17);
    s.project.commit(d.ops, "規格変更").unwrap();
    assert_eq!(s.project.model().girder_profiles, before);
    let m = &s.project.members[i];
    assert!(s.project.size(m, 0).contains("650"));
    assert!(s.project.size(m, 1).contains("400"));
    assert_eq!(s.project.size(m, 1), s.project.size(m, 2));
    let summary = s.project.section_summary(m);
    assert!(summary.contains("650") && summary.contains("400"));
}

#[test]
fn 不正な板厚や半径と過大な主筋本数は登録前に拒否する() {
    let s = third();
    for (kind, input) in [
        (Kind::Box, "400 400 16 16 -"),
        (Kind::Channel, "100 90 6 60"),
        (Kind::Tee, "150 100 120 9"),
        (Kind::Pipe, "60 31"),
        (Kind::Beam, "500 700 D19 4294967295 4 40 D13 100 2"),
    ] {
        let mut f = Form::new(&s, None);
        f.kind = kind;
        f.catalog = None;
        f.values = input.split_whitespace().map(str::to_string).collect();
        if kind == Kind::Box {
            f.values[4].clear();
        }
        assert!(f.prepare(&s, "G90").is_err(), "{kind:?}");
        assert!(f.preview.is_none());
    }
}

#[test]
fn 簡易寸法変更と詳細編集で階別と共有の対象と確定結果が一致する() {
    for story in [true, false] {
        let mut simple = third();
        let mut detailed = third();
        let mut f = Form::change(&detailed).unwrap();
        f.story_only = story;
        let draft = f.prepare(&detailed, "600").unwrap();
        let quick = resize(&simple, "600,200,10,16,13", story).unwrap();
        assert_eq!(quick.lines, draft.lines);
        assert_eq!(quick.select, draft.select);
        simple.project.commit(quick.ops, "簡易").unwrap();
        detailed.project.commit(draft.ops, "詳細").unwrap();
        assert_eq!(
            simple.project.model().sections,
            detailed.project.model().sections
        );
        for (a, b) in simple.project.members.iter().zip(&detailed.project.members) {
            assert_eq!(a.sections, b.sections);
        }
    }
}
