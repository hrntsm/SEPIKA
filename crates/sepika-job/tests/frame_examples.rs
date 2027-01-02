//! RC造とS造の架構例題。準備計算と弾性応力・断面算定を照合する。節点番号は 0 始まり。剛域の期待値はフレーム XML の表示方向順。
use sepika_core::{dof::Dof6Mask, ids::*, model::*};
use sepika_job::{
    preparation_result::build_preparation_result, prepare_model_for_analysis, AnalysisSettings,
};

const RC_LOAD_POINTS_MM: [(usize, [f64; 2]); 2] = [(12, [8008.9, 7439.1]), (25, [7588., 7128.2])];
const STEEL_LOAD_POINTS_MM: [(usize, [f64; 2]); 3] = [
    (8, [7060.3, 2551.7]),
    (17, [7181.5, 2535.7]),
    (26, [7212.5, 2509.1]),
];

fn set_comparison_load_points(m: &mut Model, points_mm: &[(usize, [f64; 2])]) {
    // 静的応答の照合では、準備計算で求めた重心と例題の加力位置の差によるねじりを除く。
    for &(index, point_mm) in points_mm {
        assert!(m.generated_masters.contains(&m.nodes[index].id));
        m.nodes[index].coord[..2].copy_from_slice(&point_mm);
    }
}

fn grid(xs: &[f64], ys: &[f64], levels: &[f64]) -> Model {
    let mut m = Model {
        wall_weight_generation: Some(WallWeightGenerationMode::GravityCasesOnly),
        panel_zone: PanelZoneMode::None,
        ..Model::default()
    };
    for (floor, &z) in levels.iter().enumerate() {
        let start = m.nodes.len();
        if floor != 0 {
            let (index, [cx, cy]) = if ys.len() == 3 {
                RC_LOAD_POINTS_MM[floor - 1]
            } else {
                STEEL_LOAD_POINTS_MM[floor - 1]
            };
            assert_eq!(start, index);
            push_node(&mut m, [cx, cy, z], false);
            m.nodes[start].restraint = Dof6Mask(28);
        }
        for &x in xs {
            for &y in ys {
                push_node(&mut m, [x, y, z], floor == 0);
            }
        }
        if floor > 0 {
            let id = StoryId((floor - 1) as u32);
            let mut ids = vec![];
            for node in &mut m.nodes[start..] {
                node.story = Some(id);
                ids.push(node.id);
            }
            // 例題の節点番号を保ったまま、専用代表を準備計算で再生成する。
            m.generated_masters.push(ids[0]);
            m.constraints
                .push(Constraint::rigid_diaphragm(id, ids[0], ids[1..].to_vec()));
            m.stories.push(Story {
                id,
                name: format!("{floor}F"),
                wall_weights: vec![],
                level_kind: Default::default(),
                structure: Default::default(),
                elevation: Some(z),
                sl_offset_mm: Some(0.),
                node_ids: ids[1..].to_vec(),
                seismic_weight: Some(if ys.len() == 3 {
                    [2849000., 2676000.][floor - 1]
                } else {
                    [407000., 405000., 419000.][floor - 1]
                }),
                weight_override: None,
                dynamic_mass: None,
                standard_floor_load: None,
                column_finish_area_weight: 0.,
                fireproof: Default::default(),
            });
        }
    }
    for steel in [false, true] {
        m.materials.push(Material {
            id: MaterialId(steel as u32),
            category: if steel {
                MaterialCategory::Steel
            } else {
                MaterialCategory::Concrete
            },
            name: if steel { "BCR295" } else { "Fc21" }.into(),
            young: if steel { 205000. } else { 21689.7 },
            poisson: if steel { 0.3 } else { 0.2 },
            density: if steel { 7.85e-9 } else { 2.4e-9 },
            fc: (!steel).then_some(21.),
            fy: steel.then_some(295.),
            approved_rebar: Default::default(),
            strength_factor: None,
            concrete_class: Default::default(),
            shear: None,
        });
    }
    m.materials.push(Material {
        id: MaterialId(2),
        name: "SS400".into(),
        fy: Some(235.),
        ..m.materials[1].clone()
    });
    for (id, name, fy) in [(3, "SD345", 345.), (4, "SD295", 295.)] {
        m.materials.push(Material {
            id: MaterialId(id),
            category: MaterialCategory::Rebar,
            name: name.into(),
            fy: Some(fy),
            ..m.materials[2].clone()
        });
    }
    m
}
fn push_node(m: &mut Model, coord: [f64; 3], fixed: bool) {
    m.nodes.push(Node {
        id: NodeId(m.nodes.len() as u32),
        coord,
        restraint: if fixed { Dof6Mask(39) } else { Dof6Mask::FREE },
        story: None,
        mass: None,
        support_spring: None,
    });
}

use sepika_core::section_shape::{
    BeamStirrup, RcBeamRebar, RcRectColumnRebar, RebarSize, RectColumnHoop, SectionShape,
    StandardRebar::{D13, D22, D25},
};

fn rc_beam_shape(
    model: &Model,
    i: u32,
    j: u32,
    depth: f64,
    station: MemberPosition,
) -> SectionShape {
    let [x, y, z] = model.nodes[i as usize].coord;
    let y_span = model.nodes[j as usize].coord[1] != y;
    let steel_example = model.stories.len() == 3;
    let outside = x == 0. || x == 15000.;
    let two_layers = z == 4150. && y_span && x >= 10000. && y == 7000.;
    let main = if steel_example || (z == 4150. && y_span) {
        D25
    } else {
        D22
    };
    let (top, bottom) = if steel_example {
        if station == MemberPosition::Center {
            (vec![3], 2)
        } else {
            (vec![2], 3)
        }
    } else if station == MemberPosition::Center {
        (vec![if two_layers { 3 } else { 2 }], 3)
    } else if two_layers {
        (vec![4, 2], 4)
    } else if y_span && z == 4150. {
        (if outside { vec![3, 2] } else { vec![4] }, 2)
    } else if y_span && z == 7975. {
        let inner = (station == MemberPosition::J) == (y == 0.);
        match (outside, inner) {
            (true, false) => (vec![3], 2),
            (true, true) => (vec![4], 3),
            (false, false) => (vec![4], 2),
            (false, true) => (vec![5], 4),
        }
    } else {
        (vec![3], 2)
    };
    SectionShape::RcBeamRect {
        b: 350.,
        d: depth,
        rebar: RcBeamRebar {
            main_dia: RebarSize::Standard(main),
            top,
            bottom: vec![bottom],
            cover: if z == 0. { 50. } else { 40. },
            stirrup: BeamStirrup {
                dia: RebarSize::Standard(D13),
                pitch: if two_layers { 100. } else { 200. },
                legs: 2,
            },
        },
    }
}

fn member(m: &mut Model, i: u32, j: u32, depth: f64, steel: bool) {
    let id = m.elements.len() as u32;
    let level = m.nodes[i as usize].coord[2];
    let col = level != m.nodes[j as usize].coord[2];
    let width = if col {
        depth
    } else if steel {
        depth / 2.
    } else {
        350.
    };
    let shift_mm = if col || steel || level == 0. {
        0.
    } else {
        (if level == 4150. { 700. } else { 650. } - depth) / 2.
    };
    let sid = SectionId(m.sections.len() as u32);
    let shape = if !col && steel {
        SectionShape::SteelH {
            height: depth,
            width,
            web_thick: if depth == 250. { 6. } else { 6.5 },
            flange_thick: 9.,
            root_r: Some(if depth == 250. { 8. } else { 13. }),
        }
    } else if !col {
        rc_beam_shape(m, i, j, depth, MemberPosition::Center)
    } else if steel {
        SectionShape::SteelBox {
            height: depth,
            width,
            thick: if level > 6000. { 9. } else { 12. },
            horizontal_thick: if level > 6000. { 9. } else { 12. },
            corner_r: Some(if level > 6000. { 22.5 } else { 30. }),
        }
    } else {
        let counts = [
            [4, 5, 4, 5, 3, 5, 5, 6, 5, 4, 5, 4],
            [4, 3, 4, 4, 3, 4, 4, 3, 4, 4, 3, 4],
        ];
        SectionShape::RcColumnRect {
            b: width,
            d: depth,
            rebar: RcRectColumnRebar {
                main_dia: RebarSize::Standard(D22),
                x: vec![3],
                y: vec![counts[(i / 13) as usize][(i % 13) as usize]],
                cover: 40.,
                hoop: RectColumnHoop {
                    dia: RebarSize::Standard(D13),
                    pitch: 100.,
                    legs_x: 2,
                    legs_y: 2,
                },
            },
        }
    };
    let mut section = shape.to_section(sid, format!("断面{id}"));
    section.frame_use = Some(if col {
        FrameSectionUse::Column
    } else {
        FrameSectionUse::Girder
    });
    section.material = Some(MaterialId(if steel && !col { 2 } else { steel as u32 }));
    if !steel {
        section.rebar_material = Some(MaterialId(3));
        section.shear_rebar_material = Some(MaterialId(4));
    }
    m.sections.push(section);
    if !col && !steel {
        let ends = [MemberPosition::I, MemberPosition::J].map(|position| {
            let shape = rc_beam_shape(m, i, j, depth, position);
            if let Some(s) = m.sections[sid.index()..]
                .iter()
                .find(|s| s.shape.as_ref() == Some(&shape))
            {
                return Some(s.id);
            }
            let end = SectionId(m.sections.len() as u32);
            m.sections.push(Section {
                id: end,
                name: format!("断面{id}{position:?}"),
                shape: Some(shape),
                ..m.sections[sid.index()].clone()
            });
            Some(end)
        });
        m.set_member_end_sections(ElemId(id), ends);
    }
    m.elements.push(ElementData {
        id: ElemId(id),
        kind: ElementKind::Beam,
        nodes: [NodeId(i), NodeId(j)].into_iter().collect(),
        section: Some(sid),
        local_axis: LocalAxis {
            ref_vector: if col { [1., 0., 0.] } else { [0., 0., 1.] },
        },
        end_cond: if col && steel && level == 0. {
            [
                EndCondition::SemiRigid { k_theta: 40e9 },
                EndCondition::Fixed,
            ]
        } else {
            [EndCondition::Fixed; 2]
        },
        force_regime: Default::default(),
        rigid_zone: Default::default(),
        end_offsets_mm: [[0., 0., shift_mm]; 2],
        plastic_zone: None,
        spring: None,
    });
}

const POSITIONS: [MemberPosition; 3] =
    [MemberPosition::I, MemberPosition::Center, MemberPosition::J];

fn prepare_example(model: &mut Model) -> sepika_job::preparation_result::PreparationResult {
    model.rebuild_assignment_regions().unwrap();
    for region in &mut model.floor_assignment_regions.regions {
        region.assignment = PlateAssignment::NoPlate;
    }
    for region in &mut model.wall_assignment_regions.regions {
        if region.assignment.is_unset() {
            region.assignment = PlateAssignment::NoPlate;
        }
    }
    let settings = AnalysisSettings::default();
    let report = prepare_model_for_analysis(model, &settings, None).unwrap();
    build_preparation_result(model, &settings, &report.panels, Ok(0.2), (0, 0)).unwrap()
}

fn check_preparation(model: &mut Model, expected: &[[f64; 4]], count: usize) {
    let result = prepare_example(model);
    assert_eq!(result.rigid_zone_candidates, expected.len());
    let mut checked = 0;
    for (i, values) in expected.iter().enumerate() {
        let e = &model.elements[i];
        let column =
            model.nodes[e.nodes[0].index()].coord[2] != model.nodes[e.nodes[1].index()].coord[2];
        for (plane, direction) in ['y', 'z'].into_iter().enumerate() {
            if !column && plane == 1 {
                continue;
            }
            let pair = [values[plane * 2], values[plane * 2 + 1]];
            let row = result
                .rigid_zones
                .iter()
                .find(|r| r.elem == e.id && r.direction == direction)
                .unwrap();
            assert_eq!([row.zone_i, row.zone_j], pair, "{:?} {direction}", e.nodes);
            assert_eq!([row.source_i, row.source_j], [ZoneSource::Auto; 2]);
            checked += 2;
        }
    }
    assert_eq!(checked, count);
}

#[test]
fn rc例題の二層架構で壁と梁天端を含めた剛域と応力と位置別の検定比を照合する() {
    let (mut m, expected) = rc_example();
    m.stress_cfg.wall_shear_area_method = WallShearAreaMethod::RectangularPlate;
    check_preparation(&mut m, &expected, 198);
    rc_frame::check_frame(m);
}

#[test]
fn rc例題の耐震壁の有効せん断断面積を準備計算で照合する() {
    let (mut model, _) = rc_example();
    let areas = |m: &mut Model| {
        let prep = prepare_example(m);
        assert_eq!(
            prep.wall_shear_area_method,
            m.stress_cfg.wall_shear_area_method
        );
        let mut values: Vec<_> = prep
            .wall_shear_areas_mm2
            .into_iter()
            .map(|(_, area)| area)
            .collect();
        values.sort_by(|a, b| b.total_cmp(a));
        assert_eq!(values.len(), 2, "{values:?}");
        values
    };
    // 建築研究資料197の評価式Ⅰ、次いで例題のフレーム出力値 [mm²]。
    for (actual, expected) in areas(&mut model.clone())
        .into_iter()
        .zip([944_085.015_132, 796_683.381_092])
    {
        assert!((actual - expected).abs() < 1e-6, "{actual}");
    }
    model.stress_cfg.wall_shear_area_method = WallShearAreaMethod::RectangularPlate;
    for (actual, expected) in areas(&mut model).into_iter().zip([750_000.0, 625_000.0]) {
        assert!((actual - expected).abs() < 1e-6, "{actual}");
    }
}

fn rc_example() -> (Model, Vec<[f64; 4]>) {
    let mut m = grid(
        &[0., 5000., 10000., 15000.],
        &[0., 7000., 14000.],
        &[0., 4150., 7975.],
    );
    let mut expected = vec![];
    // i, j, せい, [y_i, y_j, z_i, z_j]。梁の面外は照合対象外。
    for (i, j, d, values) in [
        (0, 3, 1000., [0., 0., 0., 0.]),
        (3, 6, 1000., [0., 0., 0., 0.]),
        (6, 9, 1000., [0., 0., 0., 0.]),
        (13, 16, 650., [0., 0., 0., 0.]),
        (16, 19, 650., [0., 0., 0., 0.]),
        (19, 22, 650., [0., 0., 0., 0.]),
        (26, 29, 600., [75., 75., 0., 0.]),
        (29, 32, 600., [75., 75., 0., 0.]),
        (32, 35, 600., [75., 75., 0., 0.]),
        (0, 13, 600., [850., 450., 850., 700.]),
        (3, 16, 600., [850., 450., 350., 250.]),
        (6, 19, 600., [850., 450., 350., 250.]),
        (9, 22, 600., [850., 450., 150., 800.]),
        (13, 26, 600., [700., 425., 700., 525.]),
        (16, 29, 600., [700., 425., 200., 225.]),
        (19, 32, 600., [700., 425., 200., 225.]),
        (22, 35, 600., [700., 425., 700., 525.]),
        (1, 4, 1000., [50., 50., 0., 0.]),
        (4, 7, 1000., [50., 50., 0., 0.]),
        (7, 10, 1000., [0., 0., 0., 0.]),
        (14, 17, 650., [137.5, 137.5, 0., 0.]),
        (17, 20, 650., [137.5, 137.5, 0., 0.]),
        (20, 23, 650., [0., 0., 0., 0.]),
        (27, 30, 600., [150., 150., 0., 0.]),
        (30, 33, 600., [150., 150., 0., 0.]),
        (33, 36, 600., [0., 0., 0., 0.]),
        (1, 14, 600., [350., 150., 850., 700.]),
        (4, 17, 600., [350., 150., 350., 250.]),
        (7, 20, 600., [0., 0., 350., 1500.]),
        (10, 23, 600., [0., 0., 237.5, 987.5]),
        (14, 27, 600., [200., 125., 700., 525.]),
        (17, 30, 600., [200., 125., 200., 225.]),
        (20, 33, 600., [0., 0., 200., 1325.]),
        (23, 36, 600., [0., 0., 587.5, 812.5]),
        (2, 5, 1000., [0., 0., 0., 0.]),
        (5, 8, 1000., [0., 0., 0., 0.]),
        (8, 11, 1000., [350., 350., 0., 0.]),
        (15, 18, 650., [0., 0., 0., 0.]),
        (18, 21, 650., [0., 0., 0., 0.]),
        (21, 24, 650., [100., 100., 0., 0.]),
        (28, 31, 600., [75., 75., 0., 0.]),
        (31, 34, 600., [75., 75., 0., 0.]),
        (34, 37, 600., [350., 350., 0., 0.]),
        (2, 15, 600., [850., 450., 850., 700.]),
        (5, 18, 600., [850., 450., 350., 250.]),
        (8, 21, 600., [1025., 1375., 350., 1500.]),
        (11, 24, 600., [1025., 1375., 275., 1025.]),
        (15, 28, 600., [700., 425., 700., 525.]),
        (18, 31, 600., [700., 425., 200., 225.]),
        (21, 34, 600., [875., 1200., 200., 1325.]),
        (24, 37, 600., [875., 1200., 125., 850.]),
        (0, 1, 1000., [0., 0., 0., 0.]),
        (1, 2, 1000., [0., 0., 0., 0.]),
        (13, 14, 750., [0., 0., 0., 0.]),
        (14, 15, 750., [0., 0., 0., 0.]),
        (26, 27, 700., [50., 50., 0., 0.]),
        (27, 28, 700., [50., 50., 0., 0.]),
        (3, 4, 1000., [50., 50., 0., 0.]),
        (4, 5, 1000., [50., 50., 0., 0.]),
        (16, 17, 750., [112.5, 112.5, 0., 0.]),
        (17, 18, 750., [112.5, 112.5, 0., 0.]),
        (29, 30, 700., [125., 125., 0., 0.]),
        (30, 31, 700., [125., 125., 0., 0.]),
        (6, 7, 1000., [50., 50., 0., 0.]),
        (7, 8, 1000., [50., 50., 0., 0.]),
        (19, 20, 750., [112.5, 112.5, 0., 0.]),
        (20, 21, 750., [0., 0., 0., 0.]),
        (32, 33, 700., [125., 125., 0., 0.]),
        (33, 34, 700., [0., 0., 0., 0.]),
        (9, 10, 1000., [850., 50., 0., 0.]),
        (10, 11, 1000., [500., 350., 0., 0.]),
        (22, 23, 750., [600., 0., 0., 0.]),
        (23, 24, 750., [350., 200., 0., 0.]),
        (35, 36, 700., [50., 50., 0., 0.]),
        (36, 37, 700., [400., 250., 0., 0.]),
    ] {
        member(&mut m, i, j, d, false);
        expected.push(values);
    }
    // 壁の四隅、厚さ、開口の左下座標と幅・高さ [mm]。
    for (nodes, t, holes) in [
        ([0, 3, 16, 13], 150., vec![[300., 1000., 4400., 2550.]]),
        (
            [0, 1, 14, 13],
            150.,
            vec![[300., 1000., 1100., 2300.], [5600., 1000., 1100., 2300.]],
        ),
        (
            [1, 2, 15, 14],
            150.,
            vec![[300., 1000., 1100., 2300.], [5600., 1000., 1100., 2300.]],
        ),
        ([2, 5, 18, 15], 150., vec![[300., 1000., 4400., 2550.]]),
        ([3, 6, 19, 16], 150., vec![[300., 1000., 4400., 2550.]]),
        ([5, 8, 21, 18], 150., vec![[300., 1000., 4400., 2550.]]),
        ([6, 9, 22, 19], 150., vec![[300., 1000., 4400., 2550.]]),
        ([7, 10, 23, 20], 180., vec![]),
        (
            [7, 8, 21, 20],
            150.,
            vec![[300., 500., 4500., 2000.], [5700., 500., 1000., 2000.]],
        ),
        ([8, 11, 24, 21], 150., vec![[800., 1300., 3400., 1200.]]),
        (
            [9, 10, 23, 22],
            150.,
            vec![[1100., 1300., 1200., 1200.], [4200., 500., 2500., 2500.]],
        ),
        (
            [10, 11, 24, 23],
            150.,
            vec![[750., 500., 1200., 1500.], [2900., 1700., 3500., 1200.]],
        ),
        ([13, 16, 29, 26], 150., vec![[300., 850., 4400., 2400.]]),
        (
            [13, 14, 27, 26],
            150.,
            vec![[300., 850., 1100., 2300.], [5600., 850., 1100., 2300.]],
        ),
        (
            [14, 15, 28, 27],
            150.,
            vec![[300., 850., 1100., 2300.], [5600., 850., 1100., 2300.]],
        ),
        ([15, 18, 31, 28], 150., vec![[300., 850., 4400., 2400.]]),
        ([16, 19, 32, 29], 150., vec![[300., 850., 4400., 2400.]]),
        ([18, 21, 34, 31], 150., vec![[300., 850., 4400., 2400.]]),
        ([19, 22, 35, 32], 150., vec![[300., 850., 4400., 2400.]]),
        ([20, 23, 36, 33], 150., vec![]),
        (
            [20, 21, 34, 33],
            150.,
            vec![[300., 350., 4500., 2000.], [5700., 350., 1000., 2000.]],
        ),
        ([21, 24, 37, 34], 150., vec![[800., 1150., 3400., 1200.]]),
        ([22, 23, 36, 35], 150., vec![[300., 850., 6400., 2300.]]),
        (
            [23, 24, 37, 36],
            150.,
            vec![[750., 350., 1200., 1500.], [2900., 1550., 3500., 1200.]],
        ),
    ] {
        let sid = SectionId(m.sections.len() as u32);
        m.sections.push(Section {
            shape: Some({
                use sepika_core::section_shape::{SectionShape, StandardRebar, WallBar, WallBars};
                let bar = WallBar {
                    dia: StandardRebar::D10,
                    pitch_mm: if t == 180. { 200. } else { 150. },
                    double: t == 180.,
                };
                SectionShape::rc_wall(
                    t,
                    WallBars {
                        vertical: bar,
                        horizontal: bar,
                    },
                )
            }),
            thickness: Some(t),
            width: t,
            frame_use: Some(FrameSectionUse::Wall),
            material: Some(MaterialId(0)),
            rebar_material: Some(MaterialId(4)),
            shear_rebar_material: Some(MaterialId(4)),
            ..Section::zero(sid, format!("壁{}", sid.0))
        });
        let openings: Vec<_> = holes
            .into_iter()
            .map(|[x, y, width, height]| WallOpening {
                reinforcement: None,
                width,
                height,
                offset: Some([x, y]),
            })
            .collect();
        let boundary = nodes.map(NodeId);
        m.add_enclosed_wall_plate_from_nodes(
            &boundary,
            WallPlate {
                opening_height_uses_beam_tops: false,
                dl_support: Some(WallDlSupport::LowerBeam),
                self_weight_shares: vec![],
                id: WallPlateId(0),
                section: Some(sid),
                opening_weight: 0.,
                openings,
                loads: vec![],
                slit: Default::default(),
            },
        );
    }
    (m, expected)
}

#[path = "frame_examples/s_beam.rs"]
mod s_beam;
#[path = "frame_examples/s_column.rs"]
mod s_column;

fn steel_example() -> (Model, Vec<[f64; 4]>) {
    let mut m = grid(
        &[1400., 6300., 9200., 14100.],
        &[0., 4900.],
        &[0., 3450., 6450., 9475.],
    );
    let mut expected = vec![];
    for floor in 0..4 {
        for n in 0..8 {
            let i = floor * 9 + n;
            if floor < 3 {
                member(&mut m, i, i + 9, 250., true);
                expected.push(if floor == 0 {
                    [500., 0., 500., 0.]
                } else {
                    [0.; 4]
                });
            }
            for step in [1, 2] {
                if (step == 1 && n % 2 == 1) || (step == 2 && n >= 6) {
                    continue;
                }
                member(
                    &mut m,
                    i,
                    i + step,
                    [1000., 300., 300., 250.][floor as usize],
                    floor > 0,
                );
                expected.push([0.; 4]);
            }
        }
    }
    (m, expected)
}

#[test]
fn s例題の三層架構の剛域と地震時の柱梁応力と層間変形角を照合する() {
    let (mut m, expected) = steel_example();
    use sepika_design_jp::secondary::{
        holding_capacity::MemberRank,
        width_thickness::{s_member_rank_by_kihon, SteelMemberUse},
    };
    check_preparation(&mut m, &expected, 176);
    let mut counts = [0; 2];
    for e in &m.elements {
        let s = m.element_section(e).unwrap();
        if !matches!(s.material, Some(MaterialId(1 | 2))) {
            continue;
        }
        let column = s.frame_use == Some(FrameSectionUse::Column);
        let (member_use, grade) = if column {
            (SteelMemberUse::Column, "BCR295")
        } else {
            (SteelMemberUse::Beam, "SS400")
        };
        for position in POSITIONS {
            let section = m.member_section_at(e, position).unwrap();
            assert_eq!(
                s_member_rank_by_kihon(section.shape.as_ref().unwrap(), member_use, grade),
                Ok(MemberRank::FA)
            );
        }
        counts[usize::from(!column)] += 1;
    }
    assert_eq!(counts, [24, 30]);
    check_steel_elastic_frame(m);
}

fn check_steel_elastic_frame(mut m: Model) {
    use sepika_solver::statics::linear::linear_static_once;
    set_comparison_load_points(&mut m, &STEEL_LOAD_POINTS_MM);
    // 水平静荷重のフレーム出力値。剛床内の梁の軸伸縮・弱軸曲げは拘束され、ねじりは対象外。
    for s in &mut m.sections {
        let (area_mm2, shear_mm2, inertia_mm4) = match s.shape.as_ref().unwrap() {
            SectionShape::SteelBox { thick: 12., .. } => (10930., 4560., 100500000.),
            SectionShape::SteelBox { thick: 9., .. } => (8400., 3690., 79800000.),
            SectionShape::SteelH { height: 300., .. } => (4680., 1950., 72100000.),
            SectionShape::SteelH { height: 250., .. } => (3700., 1500., 39600000.),
            SectionShape::RcBeamRect { .. } => (350000., 233330., 29166700000.),
            _ => panic!("例題の対応外の断面"),
        };
        s.property_basis.area = PropertyBasis::Supplied;
        s.property_basis.as_z = PropertyBasis::Supplied;
        s.property_basis.iy = PropertyBasis::Supplied;
        s.area = area_mm2;
        s.as_z = shear_mm2;
        s.iy = inertia_mm4;
        if s.frame_use == Some(FrameSectionUse::Column) {
            s.property_basis.as_y = PropertyBasis::Supplied;
            s.property_basis.iz = PropertyBasis::Supplied;
            s.as_y = shear_mm2;
            s.iz = inertia_mm4;
        }
        s.j = 0.;
        s.property_basis.j = PropertyBasis::Supplied;
    }
    m.load_cases.clear();
    for (direction, denominators) in [[332., 307., 381.], [243., 200., 236.]]
        .into_iter()
        .enumerate()
    {
        let id = LoadCaseId(direction as u32);
        let nodal = [(8, 53390.), (17, 73630.), (26, 119210.)]
            .map(|(node, force_n)| {
                let mut v = [0.; 6];
                v[direction] = force_n;
                NodalLoad::manual(NodeId(node), v)
            })
            .to_vec();
        m.load_cases.push(LoadCase {
            id,
            name: format!("E{direction}"),
            nodal,
            member: vec![],
            origin: Default::default(),
            kind: Default::default(),
        });
        let result = linear_static_once(&m, id).unwrap();
        // X1・Y1 の1階柱と、同じ位置から加力方向に伸びる2階梁の節点位置。
        let (column, beam) = if direction == 0 {
            ([62., -27., -26., 39.], [46., -41., -18.])
        } else {
            ([85., -34., -34., 65.], [71., -71., -29.])
        };
        for (i, j, reference) in [(0, 9, &column[..]), (9, 11 - direction as u32, &beam[..])] {
            let elem = m
                .elements
                .iter()
                .find(|e| e.nodes.as_slice() == [NodeId(i), NodeId(j)])
                .unwrap();
            let forces = &result
                .member_forces
                .iter()
                .find(|(eid, _)| *eid == elem.id)
                .unwrap()
                .1
                .at;
            let left = forces.first().unwrap();
            let right = forces.last().unwrap();
            assert_eq!((left.0, right.0), (0., 1.));
            let (moment, shear, sign) = if i == 0 && direction == 1 {
                (4, 2, -1.)
            } else {
                (5, 1, 1.)
            };
            let actual = [
                sign * left.1[moment] / 1e6,
                sign * right.1[moment] / 1e6,
                left.1[shear] / 1e3,
                left.1[0] / 1e3,
            ];
            for (value, expected) in actual.iter().zip(reference) {
                assert!(
                    (value - expected).abs() <= 0.5 + 0.02 * expected.abs(),
                    "{i}-{j} {actual:?} / {reference:?}"
                );
            }
        }
        for (story, height_mm) in [3100., 3000., 3000.].into_iter().enumerate() {
            let displacement_mm = (0..8)
                .map(|n| {
                    let base = story * 9 + n;
                    (result.disp[base + 9][direction] - result.disp[base][direction]).abs()
                })
                .fold(0., f64::max);
            let ratio = displacement_mm * denominators[story] / height_mm;
            assert!((ratio - 1.).abs() < 0.02);
        }
    }
}

#[path = "frame_examples/rc_frame.rs"]
mod rc_frame;

#[test]
fn 例題の階別耐力内訳から群種別と構造特性係数の差を区別する() {
    use sepika_design_jp::secondary::ds_group::{ds_rc, ds_steel, member_group, GroupType};
    // X正・X負・Y正・Y負、各方向の上階から下階の順。壁・筋かい負担率は全て0。
    for fa_kn in [
        463., 749., 956., 462., 747., 954., 364., 588., 751., 364., 588., 751.,
    ] {
        let group = member_group(&[(0, fa_kn * 1e3)]).unwrap();
        assert_eq!(group, GroupType::A);
        assert_eq!(ds_steel(GroupType::A, 0., group), 0.25);
    }
    for (fa_kn, fd_kn) in [
        (863., 592.),
        (2146., 1002.),
        (925., 593.),
        (2240., 952.),
        (576., 1659.),
        (1623., 2214.),
        (1166., 1011.),
        (1805., 1934.),
    ] {
        let group = member_group(&[(0, fa_kn * 1e3), (3, fd_kn * 1e3)]).unwrap();
        assert_eq!(group, GroupType::D);
        assert_eq!(ds_rc(GroupType::A, 0., group), 0.45);
        // 比較元の既定は FD の耐力を除外する。
        let reference = member_group(&[(0, fa_kn * 1e3)]).unwrap();
        assert_eq!(reference, GroupType::A);
        assert_eq!(ds_rc(GroupType::A, 0., reference), 0.30);
    }
}

#[path = "frame_examples/cmq.rs"]
mod cmq;
