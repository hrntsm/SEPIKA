//! 床入力の列は種別（1小梁・2床板）、階、始端XY、終端XY、符号番号。床板は左下座標を使う。
//! 同一床板内の補助格子点を重複させず、支持辺で囲まれた領域ごとに1枚を割り当てる。
//! 照合データは i, j (0始まり)、原条件の Ci, Cj, M0 [kN·m], Qi, Qj [kN]、
//! 床荷重だけを倍にした増分の同じ5列、標準厚変更時の同じ5列（対象梁のみ）。
use super::*;
use sepika_load::floor::{fixed_end_moments, simple_beam_moment_at, simple_reactions};
fn base(m: &mut Model) {
    m.visit_story_ids(|s| s.0 += 1);
    let last = m.stories.len();
    for s in &mut m.stories {
        s.seismic_weight = None;
        s.name = if s.id.index() == last {
            "RF".into()
        } else {
            format!("{}F", s.id.0 + 1)
        };
    }
    let mut base = Story::new(StoryId(0), "1F".into(), Some(0.), Some(0.));
    for n in &mut m.nodes {
        if n.coord[2] == 0. {
            n.story = Some(base.id);
            base.node_ids.push(n.id);
        }
    }
    m.stories.insert(0, base);
    m.materials[0].density = 24e-6 / 9806.65;
}
fn properties(s: bool, t: usize) -> (StandardFloorLoad, f64, usize) {
    let [dl, ll, f, se, th, dir] = if !s {
        [
            [4.4, 2.9, 1.8, 0.8, 150., 0.],
            [6.2, 0.9, 0.7, 0.3, 150., 0.],
            [4.4, 2.9, 1.8, 0.8, 150., 0.],
            [6.8, 2.9, 1.8, 0.8, 240., 0.],
        ][t - 1]
    } else {
        [
            [4.2, 1.8, 1.3, 0.6, 150., 0.],
            [3.2, 1.8, 1.3, 0.6, 90., 1.],
            [3.1, 1.8, 1.3, 0.6, 90., 1.],
            [3.3, 0.9, 0.7, 0.3, 90., 1.],
            [1.4, 1.8, 1.3, 0.6, 0., 2.],
        ][t - 1]
    };
    (
        StandardFloorLoad {
            dead: dl / 1000.,
            floor: ll / 1000.,
            beam: ll / 1000.,
            frame: f / 1000.,
            seismic: se / 1000.,
        },
        th,
        dir as usize,
    )
}
fn anchor(m: &Model, p: [f64; 3], axis: usize) -> SecondaryMemberAnchor {
    let check = |a: [f64; 3], b: [f64; 3], support| {
        let k = 1 - axis;
        if a[2] == p[2]
            && b[2] == p[2]
            && (a[axis] - p[axis]).abs() < 0.001
            && (b[axis] - p[axis]).abs() < 0.001
            && (b[k] - a[k]).abs() > 1.
        {
            let pos = (p[k] - a[k]) / (b[k] - a[k]);
            if (-1e-7..=1.0000001).contains(&pos) {
                return Some(SecondaryMemberAnchor {
                    support,
                    position: pos.clamp(0., 1.),
                });
            }
        }
        None
    };
    for e in &m.elements {
        if let Some(x) = check(
            m.nodes[e.nodes[0].index()].coord,
            m.nodes[e.nodes[1].index()].coord,
            SupportMemberId::Primary(e.id),
        ) {
            return x;
        }
    }
    for e in m.beams() {
        let (a, b) = m.secondary_member_end_points(e).unwrap();
        if let Some(x) = check(a, b, SupportMemberId::Secondary(e.id)) {
            return x;
        }
    }
    panic!("支持点がありません {p:?}")
}
fn model_for(s: bool) -> Model {
    let mut m = if s { steel_example().0 } else { rc_example().0 };
    base(&mut m);
    if s {
        for i in 1..=3 {
            for y in 0..2 {
                let id = NodeId(m.nodes.len() as u32);
                let n = i * 9 + y;
                let z = m.nodes[n].coord[2];
                push_node(&mut m, [0., 4900. * y as f64, z], false);
                m.nodes[id.index()].story = Some(StoryId(i as u32));
                m.stories[i].node_ids.push(id);
                let Constraint::RigidDiaphragm { story, slaves, .. } = &mut m.constraints[i - 1]
                else {
                    unreachable!()
                };
                assert_eq!(*story, m.stories[i].id);
                slaves.push(id);
                member(
                    &mut m,
                    n as u32,
                    id.0,
                    if i == 3 { 250. } else { 300. },
                    true,
                );
            }
        }
    }
    let corners = if s {
        include_str!("s_floor.txt")
    } else {
        include_str!("rc_floor.txt")
    };
    let mut slabs = vec![];
    let mut ids = std::collections::HashMap::new();
    for line in corners.lines() {
        let v: Vec<f64> = line
            .split_whitespace()
            .map(|x| x.parse().unwrap())
            .collect();
        let i = v[1] as usize;
        let z = m.stories[i].elevation.unwrap();
        let t = v[6] as usize;
        if v[0] == 2. {
            slabs.push((i, [v[2], v[3], z], t));
            continue;
        }
        let sid = if let Some(id) = ids.get(&t) {
            *id
        } else {
            let (sh, mat) = if s && t <= 3 {
                let [height, width, web_thick, flange_thick] = [
                    [250., 125., 6., 9.],
                    [200., 100., 5.5, 8.],
                    [150., 75., 5., 7.],
                ][t - 1];
                (
                    SectionShape::SteelH {
                        height,
                        width,
                        web_thick,
                        flange_thick,
                        root_r: Some(8.),
                    },
                    2,
                )
            } else {
                let mut sh =
                    rc_beam_shape(&m, 0, if s { 2 } else { 3 }, 500., MemberPosition::Center);
                if let SectionShape::RcBeamRect { ref mut b, .. } = sh {
                    *b = 300.;
                }
                (sh, 0)
            };
            let sid = SectionId(m.sections.len() as u32);
            let mut sec = sh.to_section(sid, format!("小梁{t}"));
            sec.frame_use = Some(FrameSectionUse::Beam);
            sec.material = Some(MaterialId(mat));
            if mat == 0 {
                sec.rebar_material = Some(MaterialId(3));
                sec.shear_rebar_material = Some(MaterialId(4));
            } else {
                m.secondary_beam_bolts.insert(
                    sec.name.clone(),
                    SecondaryBeamBoltConnection {
                        count: 2,
                        ..Default::default()
                    },
                );
            }
            m.sections.push(sec);
            ids.insert(t, sid);
            sid
        };
        let k = if v[2] == v[4] { 1 } else { 0 };
        let ends = SecondaryMemberEnds::Supported([
            anchor(&m, [v[2], v[3], z], k),
            anchor(&m, [v[4], v[5], z], k),
        ]);
        let id = SecondaryMemberId(m.beams().count() as u32);
        let dz = if s {
            [500., 150., 150., 125.][i]
        } else {
            [500., 350., 325.][i]
        } - m.sections[sid.index()].depth / 2.;
        m.unassigned_beams.push(SecondaryMember {
            id,
            end_offsets_mm: [[0., 0., dz]; 2],
            section: Some(sid),
            name: if t >= 4 {
                format!("FB{}", t - 3)
            } else {
                format!("B{t}")
            },
            ends,
            kind: SecondaryMemberKind::Beam,
            ..Default::default()
        });
    }
    m.rebuild_assignment_regions().unwrap();
    for reg in &mut m.wall_assignment_regions.regions {
        if reg.assignment.is_unset() {
            reg.assignment = PlateAssignment::NoPlate
        }
    }
    for reg in &mut m.floor_assignment_regions.regions {
        reg.assignment = PlateAssignment::NoPlate
    }

    let mut plates = std::collections::HashMap::new();
    for (i, p, t) in slabs {
        let (st, th, dir) = properties(s, t);
        let id = SlabId(m.slabs.len() as u32);
        let j = m
            .floor_assignment_regions
            .regions
            .iter()
            .position(|r| {
                let Some(pts) = m.floor_assignment_region_coords(r.id) else {
                    return false;
                };
                (0..3).all(|k| {
                    (pts.iter().map(|p| p[k]).fold(f64::INFINITY, f64::min) - p[k]).abs() < 0.01
                })
            })
            .unwrap_or_else(|| panic!("床板の領域がありません {p:?}"));
        let reg = &mut m.floor_assignment_regions.regions[j];
        assert_eq!(reg.assignment, PlateAssignment::NoPlate);
        reg.assignment = PlateAssignment::Plate(id);
        let sid = *plates.entry(t).or_insert_with(|| {
            let sid = SectionId(m.sections.len() as u32);
            let mut sec = SectionShape::RcSlab {
                thickness: if th == 0. { 0.8 / 78.5 * 1000. } else { th },
            }
            .to_section(sid, format!("S{t}"));
            sec.frame_use = Some(FrameSectionUse::Slab);
            sec.material = Some(MaterialId(0));
            if th == 0. {
                sec.material = Some(MaterialId(2));
                sec.shape = None;
                sec.property_basis.area = PropertyBasis::Supplied;
                sec.name = "S5 階段鉄骨0.8kN毎平米の等価板厚（荷重専用）".into();
            }
            m.sections.push(sec);
            sid
        });
        let plate = SlabPlate {
            section: Some(sid),
            loads: vec![AreaLoad {
                kind: "床固定荷重の自重以外".into(),
                value: st.dead - if th == 0. { 0.0008 } else { th * 24e-6 },
            }],
            usage: Some(SlabUsage::Custom {
                floor: st.floor,
                beam: st.beam,
                frame: st.frame,
                seismic: st.seismic,
            }),
            method: if dir == 0 {
                DistributionMethod::TwoWayGrid
            } else {
                DistributionMethod::OneWay
            },
            one_way: match dir {
                1 => Some(OneWayDir::X),
                2 => Some(OneWayDir::Y),
                _ => None,
            },
            ..Default::default()
        };
        m.slabs.push(Slab {
            id,
            plate,
            reference_story: Some(StoryId(i as u32)),
            vertical_eccentricity_mm: Some(0.),
        });
    }
    sepika_core::region_rebuild::rebuild_floor_regions(&mut m);
    for (i, story) in m.stories.iter_mut().enumerate() {
        let t = if s { [1, 2, 2, 4][i] } else { [0, 1, 2][i] };
        if t > 0 {
            story.standard_floor_load = Some(properties(s, t).0)
        }
    }
    for w in &mut m.wall_plates {
        w.loads = vec![AreaLoad {
            kind: "仕上げ".into(),
            value: 0.0008,
        }];
        w.dl_support = Some(WallDlSupport::HeightMidpoint);
    }
    input_loads(&mut m, s);
    let cfg = m.load_cfg.get_or_insert_with(Default::default);
    cfg.ground_elevation_mm = Some(if s { 100. } else { 500. });
    if s {
        cfg.finish_area_weight = m
            .elements
            .iter()
            .filter(|e| {
                e.section.is_some_and(|id| {
                    m.sections[id.index()].frame_use == Some(FrameSectionUse::Column)
                })
            })
            .map(|e| (e.id, 0.0008))
            .collect();
    } else {
        for st in &mut m.stories[1..] {
            st.column_finish_area_weight = 0.0004;
        }
    }
    m
}
fn input_loads(m: &mut Model, s: bool) {
    m.load_cases = default_load_cases();
    for (floor, st) in m.stories.iter_mut().enumerate() {
        let dz = if s {
            [500., 150., 150., 125.][floor]
        } else {
            [500., 350., 325.][floor]
        };
        st.elevation = Some(st.elevation.unwrap() + dz);
        st.sl_offset_mm = Some(-dz);
    }
    let mut extra = vec![];
    for sm in m.beams() {
        let ([x, y, z], [xx, yy, _]) = m.secondary_member_end_points(sm).unwrap();
        let mut push = |name: &str, full_height_wall, start_mm: f64, end_mm, weight_n_per_mm| {
            extra.push(SecondaryLineWeight {
                full_height_wall,
                member: sm.id,
                name: name.into(),
                start_mm,
                end_mm,
                weight_n_per_mm,
            })
        };
        if s {
            if x == 6300. && xx == 9200. && y == 2450. {
                if z == 9475. {
                    push("パラペット", false, 0., None, 2.);
                } else {
                    push(
                        "小梁上の壁",
                        true,
                        0.,
                        None,
                        0.8 * if z == 0. { 3.1 } else { 3. },
                    );
                }
            }
            if z == 0. && x == 11100. && xx == x {
                push("小梁上の壁", true, 0., None, 0.8 * 3.1);
            }
            if x == 0. && xx == 0. {
                push(
                    if z == 9475. {
                        "パラペット"
                    } else {
                        "手すり"
                    },
                    false,
                    0.,
                    None,
                    if z == 9475. { 2. } else { 0.5 },
                );
            }
        } else if z != 7975. {
            let w = 4.4 * if z == 0. { 4. } else { 3.8 };
            if (y == 9800. || y == 12300.) && yy == y {
                push("小梁上の壁", true, 0., None, w);
            }
            if x == 11500. && xx == x {
                push("小梁上の壁", true, 1000., Some(2500.), w);
            }
        }
    }
    m.secondary_line_weights = extra;
    for e in &m.elements {
        let [x, y, z] = m.nodes[e.nodes[0].index()].coord;
        let [xx, yy, zz] = m.nodes[e.nodes[1].index()].coord;
        if z != zz {
            continue;
        }
        let length = (xx - x).hypot(yy - y);
        let mut push = |name: &str, a: f64, b: f64, w: f64| {
            let mut load = MemberLoad::manual(
                e.id,
                [0., 0., -1.],
                MemberLoadKind::Distributed { a, b, w1: w, w2: w },
            );
            load.name = name.into();
            m.load_cases[0].member.push(load);
        };
        let mut setting = GirderSlabSetting {
            bending_factor: None,
            elem: e.id,
            sides: None,
            perimeter: PerimeterMode::Auto,
        };
        if !s {
            let exterior = if x == xx {
                x == 0. || x == 15000.
            } else {
                y == 0. || y == 14000.
            };
            if exterior && z == 7975. {
                push("パラペット", 0., length, 3.8);
            }
            if z > 0. {
                setting.sides = Some(if exterior {
                    SlabAttachment::OneSide
                } else {
                    SlabAttachment::BothSides
                });
            }
        } else {
            let floor = [0., 3450., 6450., 9475.]
                .iter()
                .position(|&v| v == z)
                .unwrap();
            let edge = x == xx && (x == 6300. || x == 9200.);
            let opening = y == yy && y == 0. && x == 6300.;
            if edge {
                setting.perimeter = PerimeterMode::Off;
            }
            if opening && floor == 3 {
                setting.perimeter = PerimeterMode::FullRight;
            }
            if floor == 3 && edge {
                push("パラペット", 0., 2450., 2.);
            }
            if floor == 3 && ((y == yy && x > 0. && xx > 0.) || x == 14100. && xx == x) {
                push("パラペット", 0., length, 2.);
            }
            if xx == 0. && x != xx {
                push(
                    if floor == 3 {
                        "パラペット"
                    } else {
                        "手すり"
                    },
                    0.,
                    length,
                    if floor == 3 { 2. } else { 0.5 },
                );
            }
            if !opening && xx != 0. {
                for j in 0..3 {
                    if j != floor && j + 1 != floor {
                        continue;
                    }
                    if j == 0 && x == 14100. && xx == x {
                        continue;
                    }
                    let len = if edge {
                        2450.
                    } else if j == 0 && x == 9200. && y == 0. && yy == y {
                        1900.
                    } else {
                        length
                    };
                    push(
                        if j == floor {
                            "階高中央より下の壁"
                        } else {
                            "階高中央より上の壁"
                        },
                        0.,
                        len,
                        0.8 * [3.1, 3., 3.][j] / 2.,
                    );
                }
            }
        }
        if setting.sides.is_some() || setting.perimeter != PerimeterMode::Auto {
            m.girder_slabs.push(setting);
        }
    }
}

// XMLの節点番号を0始まりに変換。Ci、Cj、中央M0 [kN·m]、単純支持Qi、Qj [kN]。
// 6～10列は床の固定荷重に架構用の床総荷重を加えた再計算と原条件の差。S造の1階は末尾に控除厚150 mmの別計算を付す。
fn prepared_cmq(mut m: Model) -> std::collections::BTreeMap<(u32, u32), [f64; 5]> {
    let settings = AnalysisSettings::default();
    let report = prepare_model_for_analysis(&mut m, &settings, None).unwrap();
    build_preparation_result(&m, &settings, &report.panels, Ok(0.2), (0, 0)).unwrap();
    let cases: Vec<_> = m
        .load_cases
        .iter()
        .filter(|case| matches!(case.name.as_str(), "DL" | "LL(架構用)"))
        .collect();
    assert_eq!(cases.len(), 2);
    let mut rows = std::collections::BTreeMap::new();
    for element in &m.elements {
        let [a, b] = [element.nodes[0], element.nodes[1]];
        if !m.is_girder(element.id) {
            continue;
        }
        let length_mm = m.member_length(element);
        let mut result = [0.; 5];
        let mut kinds = vec![];
        for load in cases
            .iter()
            .flat_map(|c| &c.member)
            .filter(|l| l.elem == element.id)
        {
            assert_eq!(load.dir, [0., 0., -1.]);
            let (ci, cj) = fixed_end_moments(&load.kind, length_mm);
            let (qi, qj) = simple_reactions(&load.kind, length_mm).unwrap();
            result[0] -= ci / 1e6;
            result[1] -= cj / 1e6;
            result[3] += qi / 1e3;
            result[4] += qj / 1e3;
            kinds.push(load.kind.clone());
        }
        result[2] = simple_beam_moment_at(&kinds, length_mm, length_mm / 2.) / 1e6;
        assert!(rows.insert((a.0, b.0), result).is_none());
    }
    rows
}

#[test]
fn 床板と小梁を含む両例題の準備計算で床荷重増分と総荷重を別々に照合する() {
    for steel in [false, true] {
        let model = model_for(steel);
        assert_eq!(
            (
                model.slabs.len(),
                model.beams().count(),
                model.wall_plates.len()
            ),
            if steel { (53, 45, 0) } else { (27, 18, 24) }
        );
        let mut plus = model.clone();
        for slab in &mut plus.slabs {
            let original = model.slab(slab.id).unwrap();
            let value =
                model.slab_dead_intensity(original) + original.live_intensity(LoadPurpose::Frame);
            slab.plate.loads.push(AreaLoad {
                kind: "床荷重の分離用".into(),
                value,
            });
        }
        for floor in &mut plus.stories {
            if let Some(st) = floor.standard_floor_load.as_mut() {
                st.dead = 2. * st.dead + st.frame;
            }
        }
        let baseline = prepared_cmq(model);
        let higher = prepared_cmq(plus);
        let expected = if steel {
            include_str!("s_cmq.txt")
        } else {
            include_str!("rc_cmq.txt")
        };
        assert_eq!(expected.lines().count(), if steel { 40 } else { 51 });
        assert_eq!(baseline.len(), if steel { 46 } else { 51 });
        let mut compared = std::collections::BTreeSet::new();
        for line in expected.lines() {
            let mut fields = line.split_whitespace();
            let nodes = (
                fields.next().unwrap().parse::<u32>().unwrap(),
                fields.next().unwrap().parse::<u32>().unwrap(),
            );
            assert!(compared.insert(nodes));
            let reference: Vec<_> = fields.map(|f| f.parse::<f64>().unwrap()).collect();
            assert_eq!(
                reference.len(),
                if (steel && nodes.0 < 8) || (!steel && nodes == (20, 23)) {
                    15
                } else {
                    10
                }
            );
            let actual = baseline[&nodes];
            let changed = higher[&nodes];
            for i in 0..5 {
                let delta = changed[i] - actual[i];
                assert!(
                    (delta - reference[i + 5]).abs() < 0.012,
                    "床荷重 {nodes:?} 列{i} {delta} / {}",
                    reference[i + 5]
                );
                // 標準厚を150 mmにした別計算でも、床板のない3–5梁には控除がかかる。
                if reference.len() == 15 {
                    let gap = actual[i] - reference[10 + i];
                    if !steel {
                        // 階段と一般床の両側平均厚 195 mm での別計算。
                        assert!(gap.abs() < [0.13, 0.13, 0.005, 0.003, 0.003][i]);
                    } else if nodes == (2, 4) {
                        let difference = [-0.89, 0.89, 1.32, 1.83, 1.83];
                        assert!((gap - difference[i]).abs() < 0.012);
                    } else {
                        assert!(
                            gap.abs() < [0.11, 0.11, 0.2, 0.1, 0.24][i],
                            "標準厚150 mm {nodes:?} 列{i} 差{gap}"
                        );
                    }
                }
                // 原条件の総荷重。標準厚と実厚の差がある階・開口のある壁の差を床分配の誤差に含めない。
                let tolerance = match (steel, nodes) {
                    (true, (0..=7, _)) => [4.4, 4.1, 6.8, 4.7, 4.4],
                    (
                        true,
                        (13, 15) | (11, 12) | (20, 21) | (29, 30) | (13, 14) | (22, 23) | (31, 32),
                    ) => [0.4, 0.55, 0.7, 0.35, 0.9],
                    (true, _) => [0.08; 5],
                    (false, (20, 23) | (20, 21) | (10, 11) | (23, 24)) => {
                        [2.35, 1., 1.9, 2.15, 0.85]
                    }
                    (false, _) => [0.2; 5],
                };
                assert!(
                    (actual[i] - reference[i]).abs() < tolerance[i],
                    "総荷重 {nodes:?} 列{i} {} / {}",
                    actual[i],
                    reference[i]
                );
            }
        }
    }
}

#[test]
fn 上端の揃ったrc小梁は床板厚だけ控除し下げた場合は控除しない() {
    let mut model = model_for(false);
    let id = SecondaryMemberId(3);
    let reactions = |m: &Model| {
        let transfer = sepika_load::cascade::solve(m, |_| 0., true).unwrap();
        transfer.members[&id].reactions
    };
    // 300×500、内法4650、床厚150。梁上端と床板下面を揃えた場合との比較。
    use sepika_job::{prepare::prepare_model, weight_preparation::weights_are_current};
    let settings = AnalysisSettings::default();
    prepare_model(&mut model, &settings, None, true).unwrap();
    assert!(weights_are_current(&model, settings.mass_method));
    let aligned = reactions(&model);
    assert!((aligned[0] - 5859.).abs() < 1e-6);
    assert!((aligned[1] - 5859.).abs() < 1e-6);
    let member = model
        .floor_regions
        .iter_mut()
        .flat_map(|f| &mut f.secondary_beams)
        .chain(&mut model.unassigned_beams)
        .find(|m| m.id == id)
        .unwrap();
    member.end_offsets_mm = [[0., 0., -50.]; 2];
    assert!(!weights_are_current(&model, settings.mass_method));
    prepare_model(&mut model, &settings, None, false).unwrap();
    assert!(weights_are_current(&model, settings.mass_method));
    let lowered = reactions(&model);
    assert!((lowered[0] - 8370.).abs() < 1e-6);
    assert!((lowered[1] - 8370.).abs() < 1e-6);
}

#[test]
fn 鉄骨柱脚に取り付く床のない基礎梁も柱芯間の自重を載せる() {
    let m = model_for(true);
    let beam = m
        .elements
        .iter()
        .find(|e| e.nodes.as_slice() == [NodeId(2), NodeId(4)])
        .unwrap();
    assert_eq!(
        sepika_core::face_distance::girder_self_weight_interval(&m, beam).unwrap(),
        [0., 2900.]
    );
    let summary = sepika_load::self_weight::girder_self_weight_breakdown(&m, beam)
        .unwrap()
        .unwrap();
    assert!((summary.body_weight_n - 24360.).abs() < 1e-6);
    assert_eq!(summary.slab_overlap_weight_n, 0.);
}

#[test]
fn 外周の自動判定は片側に床板が接する区間に限り開口の個別指定を優先する() {
    let mut m = model_for(true);
    let edge = |i, j| {
        m.elements
            .iter()
            .find(|e| e.nodes.as_slice() == [NodeId(i), NodeId(j)])
            .unwrap()
            .id
    };
    let opening = edge(2, 3);
    let roof = edge(29, 31);
    let specified = perimeter_slabs(&m).unwrap();
    assert!(!specified.iter().any(|p| p.beam == opening));
    let full = specified.iter().find(|p| p.beam == roof).unwrap();
    assert_eq!(full.span, [0., 1.]);
    assert_eq!(full.boundary[2][1], -125.);
    m.girder_slabs.clear();
    let auto = perimeter_slabs(&m).unwrap();
    assert!(!auto.iter().any(|p| p.beam == roof));
    let partial: Vec<_> = auto.iter().filter(|p| p.beam == opening).collect();
    assert_eq!(partial.len(), 1);
    assert_eq!(partial[0].span, [0., 0.5]);
    assert_eq!(partial[0].extent_mm, 125.);
    assert_eq!(partial[0].boundary[2], [6425., 2450., 0.]);
    let cantilevers: Vec<_> = auto
        .iter()
        .filter(|p| p.boundary[..2].iter().any(|p| p[0] == 0.))
        .collect();
    assert_eq!(cantilevers.len(), 6);
    assert!(cantilevers
        .iter()
        .all(|p| p.span == [0., 1.] && p.extent_mm == 125.));
}

// 床板上面は FL に保つ。階段と一般床を両側に持つ小梁では、全長で両側の平均控除を150 mmとする。
pub(super) fn seismic_example(steel: bool) -> Model {
    let mut m = model_for(steel);
    let ids: Vec<_> = m
        .secondary_beam_axes()
        .into_iter()
        .filter_map(|ax| {
            if steel && ax.a[2] == 0. {
                Some((ax.member, 150.))
            } else if !steel && ax.a == [10000., 9800., 4150.] {
                Some((ax.member, 45.))
            } else {
                None
            }
        })
        .collect();
    assert_eq!(ids.len(), if steel { 3 } else { 1 });
    for sm in m
        .floor_regions
        .iter_mut()
        .flat_map(|f| &mut f.secondary_beams)
        .chain(&mut m.unassigned_beams)
    {
        if let Some((_, dz)) = ids.iter().find(|(id, _)| *id == sm.id) {
            for end in &mut sm.end_offsets_mm {
                end[2] -= dz;
            }
        }
    }
    if steel {
        for e in &mut m.elements {
            if e.nodes.iter().all(|n| m.nodes[n.index()].coord[2] == 0.) {
                e.end_offsets_mm = [[0., 0., -150.]; 2];
            }
        }
    }
    m
}

#[test]
fn 階別の地震用重量と設計地震力() {
    for steel in [false, true] {
        let mut m = seismic_example(steel);
        let settings = AnalysisSettings::default();
        assert!(m
            .stories
            .iter()
            .all(|s| s.seismic_weight.is_none() && s.weight_override.is_none()));
        let r = prepare_model_for_analysis(&mut m, &settings, None).unwrap();
        assert_eq!(r.frame_preparation.weight_failure(), None);
        let t = sepika_solver::statics::analysis::approximate_period_s(&m);
        let p = build_preparation_result(&m, &settings, &r.panels, Ok(t), (0, 0)).unwrap();
        let seismic = p.seismic.expect("標準地震力を自動算定できる");
        // 重量表の Wi [kN]・Ai・Ci と骨組 XML の水平力 Pi [kN]、その上階からの累積 Qi [kN]。
        let expected: &[[f64; 5]] = if steel {
            &[
                [407., 1., 0.2, 53.39, 246.23],
                [405., 1.170, 0.234, 73.63, 192.84],
                [419., 1.422, 0.284, 119.21, 119.21],
            ]
        } else {
            &[
                [2849., 1., 0.2, 461.42, 1104.91],
                [2676., 1.202, 0.240, 643.49, 643.49],
            ]
        };
        assert_eq!(p.summary.height_mm, if steel { 9500. } else { 7800. });
        assert!((seismic.t - if steel { 0.285 } else { 0.156 }).abs() < 1e-10);
        assert_eq!(seismic.rows.len(), expected.len());
        let base_kn = m.stories[0].seismic_weight.unwrap() / 1000.;
        assert!((base_kn - if steel { 771. } else { 1518. }).abs() < if steel { 0.6 } else { 3. });
        assert!(
            (p.summary.total_seismic_weight / 1000. - if steel { 1231. } else { 5525. }).abs()
                < if steel { 4.5 } else { 3. }
        );
        for (row, &[wi, ai, ci, pi, qi]) in seismic.rows.iter().zip(expected) {
            assert!((row.weight / 1000. - wi).abs() < 3., "{row:?}");
            assert!((row.ai - ai).abs() < 0.001, "{row:?}");
            assert!((row.ci - ci).abs() < 0.0005, "{row:?}");
            assert!((row.pi / 1000. - pi).abs() < 0.5, "{row:?}");
            assert!((row.qi / 1000. - qi).abs() < 1., "{row:?}");
        }
    }
}

#[test]
fn s例題の床入力から自動剛域と五組合せの全鋼柱梁を検定する() {
    use sepika_design_jp::{CheckKind, CheckOutcome};
    use sepika_job::member_design::{check_frames, DesignTargets, VerifiedFrame};
    use sepika_solver::statics::linear::superpose_static;
    let mut m = seismic_example(true);
    m.constraints.clear();
    m.generated_masters.clear();
    let masters = [8, 17, 26];
    for s in &mut m.stories {
        s.node_ids.retain(|n| !masters.contains(&n.0));
    }
    m.nodes.retain(|n| !masters.contains(&n.id.0));
    m.visit_node_ids(|n| n.0 -= masters.iter().filter(|&&i| n.0 > i).count() as u32);
    m.combinations = default_combinations();
    m.girder_torsion = GirderTorsionMode::ReleaseIEnd;
    m.stress_cfg.consider_rigid_zones = true;
    let settings = AnalysisSettings::default();
    assert!(m.steel_design_attrs.is_empty());
    prepare_model_for_analysis(&mut m, &settings, None).unwrap();
    assert!(m.unassigned_beams.is_empty());
    assert_eq!(
        (m.slabs.len(), m.beams().count(), m.nodes.len()),
        (53, 45, 42)
    );
    assert_eq!(m.elements[0].rigid_zone.length_i, 350.);
    let (beams, _, errors) = sepika_design_jp::floor::floor_design_checks(&m).unwrap();
    assert!(errors.is_empty(), "{errors:?}");
    assert_eq!(beams.len(), 45);
    assert_eq!(
        beams
            .iter()
            .filter(|(_, _, r)| r.web_shear.is_some() && r.bending_ratio > 0. && r.deflection > 0.)
            .count(),
        42
    );
    let joints: Vec<_> = beams
        .iter()
        .filter_map(|(_, _, r)| r.bolts.as_ref())
        .collect();
    assert_eq!(joints.len(), 42);
    assert!(joints.iter().all(|b| b.complete() && b.axial_n == [0.; 2]));
    let mut direct = m.clone();
    for (grade, capacity_n, expected_max) in [
        (HighStrengthBolt::F10T, 94247.78, 0.22073),
        (HighStrengthBolt::F8TGalvanized, 70800., 0.29383),
    ] {
        for input in direct.secondary_beam_bolts.values_mut() {
            input.bolt = grade;
        }
        let (rows, _, errors) = sepika_design_jp::floor::floor_design_checks(&direct).unwrap();
        assert!(errors.is_empty(), "{errors:?}");
        let checked: Vec<_> = rows
            .iter()
            .filter_map(|(_, _, r)| r.bolts.as_ref())
            .collect();
        assert_eq!(checked.len(), 42);
        let mut max_ratio = 0.0_f64;
        for (before, after) in joints.iter().zip(checked) {
            assert_eq!(before.q_n, after.q_n);
            assert!(after.complete());
            assert!((after.qa_n.unwrap() - capacity_n).abs() < 0.01);
            max_ratio = max_ratio.max(after.max_ratio().unwrap());
        }
        assert!((max_ratio - expected_max).abs() < 1e-5, "{max_ratio}");
    }
    let slab13 =
        sepika_load::cascade::solve(&m, |s| if s.id.0 == 13 { 0.0045 } else { 0. }, false).unwrap();
    let entry = &slab13.members[&sepika_core::ids::SecondaryMemberId(10)];
    // 1.45 m × 2.45 mの半分を小梁11が受け、片端反力が小梁10へ渡る。
    assert!((entry.reactions.iter().sum::<f64>() - 3996.5625).abs() < 1e-6);
    assert!(entry.distribution_ready);
    let cases: std::collections::HashMap<_, _> = m
        .load_cases
        .iter()
        .map(|c| {
            (
                c.id,
                sepika_job::compute::compute_linear_static(m.clone(), c.id).unwrap(),
            )
        })
        .collect();
    let checks = check_frames(&m, &settings, DesignTargets::All, |_, terms| {
        let responses: Vec<_> = terms.iter().map(|(id, k)| (&cases[id], *k)).collect();
        Ok(VerifiedFrame {
            selected: std::borrow::Cow::Owned(superpose_static(&responses).unwrap()),
            cases: terms.iter().map(|(id, _)| (*id, &cases[id])).collect(),
        })
    });
    assert_eq!(checks.len(), 5);
    for (i, row) in checks.iter().enumerate() {
        let frame = row.checks().expect("組合せ検定");
        let mut count = 0;
        for member in &frame.member_checks {
            let id = member.elem.index();
            if id < 18 && m.elements[id].nodes[1].index() < 8 {
                continue;
            }
            count += 1;
            assert!(member.positions.len() >= 3);
            for position in &member.positions {
                let CheckOutcome::Checked(check) = &position.outcome else {
                    panic!("{i} {id} {:?}", position.outcome)
                };
                assert!(check.ok(), "{i} {id} {check:?}");
                if i == 0 && id == 0 {
                    assert!(check
                        .components
                        .iter()
                        .any(|c| c.kind == CheckKind::Shear && c.detail.contains("直線部2面")));
                }
                if id == 19 && i == 0 && position.xi != 0.5 {
                    // 2階端部の長期曲げ比は左0.24、右0.25。
                    let expected = if position.xi == 0. { 0.24 } else { 0.25 };
                    let component = check
                        .components
                        .iter()
                        .find(|c| c.kind == CheckKind::Bending)
                        .unwrap();
                    assert!((component.ratio - expected).abs() < 0.005, "{component:?}");
                }
                if id >= 64 {
                    assert!(check.detail.contains("片持ち梁"));
                }
            }
        }
        assert_eq!(count, 60);
    }
}
