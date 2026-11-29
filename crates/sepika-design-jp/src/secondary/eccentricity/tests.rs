use super::*;
use test_support::build_symmetric_frame;

#[test]
fn d_values_follow_eccentric_physical_beam_direction_and_length() {
    for (length_mm, expected_y_factor) in [(6000.0, 1.0 / 3.0), (9000.0, 4.0 / 13.0)] {
        let (mut model, story) = build_symmetric_frame(None);
        model.elements.truncate(5);
        model.sections[2].iy = 1.0e6;
        model.elements[4].end_offsets_mm = [[0.0; 3], [-6000.0, length_mm, 0.0]];
        let columns = column_stiffnesses(&model, story).unwrap();
        assert_eq!(columns.len(), 4);
        for column in &columns {
            assert!((column.dx - 820.0 / 36.0).abs() < 1e-9);
            let expected_y = if column.pos[1] == 0.0 {
                820.0 / 9.0 * expected_y_factor
            } else {
                820.0 / 36.0
            };
            assert!((column.dy - expected_y).abs() < 1e-9);
        }
    }
}

#[test]
fn test_d_value_formula_and_degenerate() {
    // 一般階: kc = Ic/h = 1, ΣKb = 4 → k̄ = 2 → a = 2/(2+2) = 0.5 → D = 0.5·12 = 6
    assert!((d_value(1.0, 1.0, 1.0, 4.0, false) - 6.0).abs() < 1e-9);
    // 最下階: a = (0.5+2)/(2+2) = 0.625 → D = 7.5
    assert!((d_value(1.0, 1.0, 1.0, 4.0, true) - 7.5).abs() < 1e-9);
    // 梁が十分剛（ΣKb 大）→ k̄ 大 → a → 1 → D → Kc0 = 12·E·Ic/h³
    let kc0 = 12.0;
    let d = d_value(1.0, 1.0, 1.0, 1e9, false);
    assert!((d - kc0).abs() / kc0 < 1e-6, "a→1 で D→Kc0, got {d}");
    assert_eq!(d_value(1.0, 0.0, 1.0, 4.0, false), 0.0);
    assert_eq!(d_value(1.0, 1.0, 0.0, 4.0, false), 0.0);
}

#[test]
fn test_center_of_rigidity_and_eccentricity_known_values() {
    // 確定値: Dy=[100,300] @ x=[0,6000] → Xs = 4500
    let cols = vec![
        ColumnStiffness {
            pos: [0.0, 0.0],
            dx: 1.0,
            dy: 100.0,
        },
        ColumnStiffness {
            pos: [6000.0, 0.0],
            dx: 1.0,
            dy: 300.0,
        },
    ];
    let cr = center_of_rigidity(&cols).unwrap();
    assert!((cr[0] - 4500.0).abs() < 1e-9, "Xs got {}", cr[0]);

    // 上の剛心に重心 Xg=3000 → ex = 1500
    let ecc = eccentricity(&cols, [3000.0, 0.0], cr).unwrap();
    assert!((ecc.ex - 1500.0).abs() < 1e-9, "ex got {}", ecc.ex);
}

#[test]
fn test_eccentricity_hand_calc() {
    let cols = vec![
        ColumnStiffness {
            pos: [0.0, 0.0],
            dx: 100.0,
            dy: 100.0,
        },
        ColumnStiffness {
            pos: [0.0, 6000.0],
            dx: 100.0,
            dy: 100.0,
        },
        ColumnStiffness {
            pos: [6000.0, 0.0],
            dx: 100.0,
            dy: 300.0,
        },
        ColumnStiffness {
            pos: [6000.0, 6000.0],
            dx: 100.0,
            dy: 300.0,
        },
    ];
    let cr = center_of_rigidity(&cols).unwrap();
    // Xs=(100×0+100×0+300×6000+300×6000)/800=4500 mm。
    assert!((cr[0] - 4500.0).abs() < 1e-9, "Xs {}", cr[0]);
    // Ys = (Σ Dx·y)/ΣDx = 100·(0+6000+0+6000)/400 = 3000
    assert!((cr[1] - 3000.0).abs() < 1e-9, "Ys {}", cr[1]);

    // 重心は幾何中央 (3000, 3000) とする → ex = 1500, ey = 0
    let ecc = eccentricity(&cols, [3000.0, 3000.0], cr).unwrap();
    assert!((ecc.ex - 1500.0).abs() < 1e-9);
    assert!(ecc.ey.abs() < 1e-9);

    // KR = Σ Dx·ȳ² + Σ Dy·x̄²
    //   x̄ = x-4500 = [-4500,-4500,1500,1500], ȳ = y-3000 = [-3000,3000,-3000,3000]
    //   Σ Dx·ȳ² = 100·(3000²·4) = 100·4·9e6 = 3.6e9
    //   Σ Dy·x̄² = 100·4500² + 100·4500² + 300·1500² + 300·1500²
    //           = 2·100·2.025e7 + 2·300·2.25e6 = 4.05e9 + 1.35e9 = 5.4e9
    //   KR = 3.6e9 + 5.4e9 = 9.0e9
    assert!((ecc.kr - 9.0e9).abs() / 9.0e9 < 1e-12, "KR {}", ecc.kr);
    // ΣDx = 400 → rex = √(9.0e9/400) = √2.25e7 = 4743.416...
    let rex = (9.0e9_f64 / 400.0).sqrt();
    assert!((ecc.rex - rex).abs() < 1e-6);
    // Rex = ey/rex = 0（ey=0）, Rey = ex/rey
    assert!(ecc.re_x.as_ref().unwrap().abs() < 1e-12);
    let sum_dy = 800.0;
    let rey = (9.0e9_f64 / sum_dy).sqrt();
    assert!(
        (ecc.re_y.as_ref().unwrap() - 1500.0 / rey).abs() < 1e-9,
        "Rey {}",
        ecc.re_y.as_ref().unwrap()
    );
}

/// テスト1: 対称フレーム → 偏心率 ≈ 0、剛心 ≈ [3000, 3000]。
#[test]
fn test_story_eccentricity_symmetric_zero() {
    let (model, s0) = build_symmetric_frame(None);
    let ecc = story_eccentricity(&model, s0).unwrap();
    assert!(
        ecc.re_x.as_ref().unwrap().abs() < 1e-6,
        "re_x={} (should be ~0)",
        ecc.re_x.as_ref().unwrap()
    );
    assert!(
        ecc.re_y.as_ref().unwrap().abs() < 1e-6,
        "re_y={} (should be ~0)",
        ecc.re_y.as_ref().unwrap()
    );
    let sc = story_centers(&model, s0).unwrap();
    assert!(
        (sc.center_of_rigidity[0] - 3000.0).abs() < 1.0,
        "Xs={}",
        sc.center_of_rigidity[0]
    );
    assert!(
        (sc.center_of_rigidity[1] - 3000.0).abs() < 1.0,
        "Ys={}",
        sc.center_of_rigidity[1]
    );
}

#[test]
fn story_centers_and_eccentricity_ignore_unused_girder_reference() {
    let (mut model, story) = build_symmetric_frame(None);
    let expected_centers = story_centers(&model, story).unwrap();
    let expected_eccentricity = story_eccentricity(&model, story).unwrap();
    model.elements[4].local_axis.ref_vector = [f64::NAN, 0.0, 0.0];
    assert_eq!(story_centers(&model, story).unwrap(), expected_centers);
    assert_eq!(
        story_eccentricity(&model, story).unwrap(),
        expected_eccentricity
    );
}

#[test]
fn d_value_rejects_only_selected_column_with_member_id_and_reason() {
    let (mut model, story) = build_symmetric_frame(None);
    model.elements[0].local_axis.ref_vector = [f64::NAN, 0.0, 0.0];
    for error in [
        story_centers(&model, story).unwrap_err(),
        story_eccentricity(&model, story).unwrap_err(),
    ] {
        assert!(
            error.contains("部材 ID 0") && error.contains("非有限"),
            "{error}"
        );
    }

    model.nodes[4].coord = [3000.0, 3000.0, 3000.0];
    model.elements[0].local_axis.ref_vector = [1e308, 1e308, 1e308 - 1e292];
    let error = story_centers(&model, story).unwrap_err();
    assert!(
        error.contains("部材 ID 0") && error.contains("単位直交基底"),
        "{error}"
    );
}

/// テスト2: 右側柱 iy を 3 倍 → 剛心 x ≈ 4500、偏心距離 ex ≈ 1500。
/// 軸整合フレーム（柱軸=Z・ref=[0,1,0]）では、クロス変換後 I_globalY = sec.iy
/// なので Dy ∝ iy。梁は全柱で対称なので a 補正は全柱一致 → Dy 比 = iy 比。
/// Xs = (1·0 + 1·0 + 3·6000 + 3·6000)/(1+1+3+3) = 4500。重心 = 3000 → ex=1500。
#[test]
fn test_story_eccentricity_biased_rigidity() {
    let (model, s0) = build_symmetric_frame(Some(3.0e6));
    let sc = story_centers(&model, s0).unwrap();
    let xs = sc.center_of_rigidity[0];
    assert!((xs - 4500.0).abs() < 1.0, "Xs={} (expected ≈4500)", xs);
    let ecc = story_eccentricity(&model, s0).unwrap();
    // 重心 x = 3000（等質量 4 点の中央）→ ex = |3000 - 4500| = 1500
    assert!(
        (ecc.ex - 1500.0).abs() < 1.0,
        "ex={} (expected ≈1500)",
        ecc.ex
    );
}

/// テスト3: 柱がない層（story=S1 が存在するが柱の上端は S0）→ 空 Vec、剛心 [0,0]。
#[test]
fn test_story_eccentricity_empty_story() {
    let (mut model, _s0) = build_symmetric_frame(None);
    let s1 = StoryId(2);
    model.stories.push(sepika_core::model::Story::new(
        s1,
        "上階".into(),
        Some(6000.0),
        Some(0.0),
    ));
    let cols = column_stiffnesses(&model, s1).unwrap();
    assert!(cols.is_empty(), "S1 に柱がないはず、got {} 本", cols.len());
    let cor = center_of_rigidity(&cols).unwrap();
    assert_eq!(cor, [0.0, 0.0], "空時の剛心は [0,0]");
}

#[test]
fn test_misc_wall_stiffness() {
    // Kw' = n·Aw'·ΣKc/ΣAc = 2·1000·400/400 = 2000
    assert!((misc_wall_stiffness(2.0, 1000.0, 400.0, 400.0).unwrap() - 2000.0).abs() < 1e-12);
    assert!(misc_wall_stiffness(2.0, 1000.0, 400.0, 0.0).is_err());
}

/// 壁厚 100mm の壁用断面を末尾に足し、その `SectionId` を返す。
fn push_wall_section(model: &mut sepika_core::Model) -> sepika_core::ids::SectionId {
    let id = sepika_core::ids::SectionId(model.sections.len() as u32);
    let mut sec = model.sections[0].clone();
    sec.id = id;
    sec.name = "wall".to_string();
    sec.thickness = Some(100.0);
    sec.frame_use = Some(sepika_core::model::FrameSectionUse::Wall);
    let mut material = model.materials[0].clone();
    material.id = sepika_core::ids::MaterialId(model.materials.len() as u32);
    material.category = sepika_core::model::MaterialCategory::Concrete;
    sec.material = Some(material.id);
    model.materials.push(material);
    model.sections.push(sec);
    id
}

/// 自立壁を 1 枚足す。`extent` が `None` なら高さは階高いっぱい。
fn push_self_standing(
    model: &mut sepika_core::Model,
    nodes: [sepika_core::ids::NodeId; 2],
    extent: Option<[f64; 2]>,
    section: Option<sepika_core::ids::SectionId>,
) {
    use sepika_core::model::{RegionAnchor, WallPlate, WallPlateShape};
    let id = sepika_core::ids::WallPlateId(model.wall_plates.len() as u32);
    model.wall_plates.push(WallPlate {
        src_wall_detailing_confirmed: false,
        src_steel_plate: None,
        dl_support: None,
        self_weight_shares: Vec::new(),
        id,
        shape: WallPlateShape::Attached {
            anchor: RegionAnchor::FloorRegion { nodes },
            extent,
        },
        section,
        opening_area: 0.0,
        opening_weight: 0.0,
        openings: vec![],
        loads: vec![],
        slit: Default::default(),
    });
}

#[test]
fn test_append_misc_wall_stiffnesses() {
    use sepika_core::ids::{NodeId, WallPlateId};
    use sepika_core::model::{LoadTransfer, RegionAnchor, WallPlate, WallPlateShape};

    let (mut model, s0) = build_symmetric_frame(None);
    model.stress_cfg.misc_wall_n = Some(2.0);
    let wall_sec = push_wall_section(&mut model);
    assert!((sum_column_area(&model, s0).unwrap() - 400.0).abs() < 1e-12);

    // 長さ 6000 × 厚 100 → Aw' = 6e5、z_mid = 1500 → S0 帰属。
    push_self_standing(&mut model, [NodeId(1), NodeId(3)], None, Some(wall_sec));
    push_self_standing(
        &mut model,
        [NodeId(0), NodeId(2)],
        Some([1500.0, 1500.0]),
        Some(wall_sec),
    );
    model.wall_plates.push(WallPlate {
        src_wall_detailing_confirmed: false,
        src_steel_plate: None,
        dl_support: None,
        self_weight_shares: Vec::new(),
        id: WallPlateId(model.wall_plates.len() as u32),
        shape: WallPlateShape::Attached {
            anchor: RegionAnchor::Line {
                nodes: [NodeId(2), NodeId(3)],
                span: [0.0, 1.0],
                transfer: LoadTransfer::Anchor,
            },
            extent: Some([3000.0, 3000.0]),
        },
        section: Some(wall_sec),
        opening_area: 0.0,
        opening_weight: 0.0,
        openings: vec![],
        loads: vec![],
        slit: Default::default(),
    });
    assert!(model.validate().is_ok(), "{:?}", model.validate());

    let mut cols = vec![
        ColumnStiffness {
            pos: [0.0, 0.0],
            dx: 100.0,
            dy: 100.0,
        },
        ColumnStiffness {
            pos: [6000.0, 0.0],
            dx: 100.0,
            dy: 100.0,
        },
        ColumnStiffness {
            pos: [0.0, 6000.0],
            dx: 100.0,
            dy: 100.0,
        },
        ColumnStiffness {
            pos: [6000.0, 6000.0],
            dx: 100.0,
            dy: 100.0,
        },
    ];
    append_misc_wall_stiffnesses(&model, s0, &mut cols).unwrap();
    assert_eq!(cols.len(), 5, "上階まで届く断面付きの自立壁 1 枚のみ追加");
    let wall = cols[4];
    // Kw'y = n·Aw'·ΣKy/ΣAc = 2·6e5·400/400 = 1.2e6（cy=1 なので dy へ全量）
    assert!((wall.dy - 1.2e6).abs() < 1e-6, "Kw'y={}", wall.dy);
    assert!(wall.dx.abs() < 1e-12, "cx=0 なので dx は 0");
    assert_eq!(wall.pos, [6000.0, 3000.0]);

    let cor = center_of_rigidity(&cols).unwrap();
    assert!(cor[0] > 3000.0, "Xs={} は壁側へ寄る", cor[0]);

    let mut model2 = model.clone();
    model2.stress_cfg.misc_wall_n = None;
    let mut cols2 = cols[..4].to_vec();
    append_misc_wall_stiffnesses(&model2, s0, &mut cols2).unwrap();
    assert_eq!(cols2.len(), 4);
}

/// 中間節点で 2 分割した柱は、未分割の柱と同じ D 値になる（h は層高）。
#[test]
fn test_column_stiffnesses_merges_split_column() {
    use sepika_core::dof::Dof6Mask;
    use sepika_core::ids::{ElemId, NodeId};
    use sepika_core::model::Node;

    let (mut model, s0) = build_symmetric_frame(None);
    let before = column_stiffnesses(&model, s0).unwrap();
    assert_eq!(before.len(), 4);
    let d0 = before
        .iter()
        .find(|c| c.pos[0].abs() < 1.0 && c.pos[1].abs() < 1.0)
        .expect("原点の柱");

    model.nodes.push(Node {
        id: NodeId(8),
        coord: [0.0, 0.0, 1500.0],
        restraint: Dof6Mask::FREE,
        mass: None,
        story: None,
        support_spring: None,
    });
    let mut bot_seg = model
        .elements
        .iter()
        .find(|e| e.id == ElemId(0))
        .expect("柱 0")
        .clone();
    let top_seg = model
        .elements
        .iter_mut()
        .find(|e| e.id == ElemId(0))
        .expect("柱 0");
    top_seg.nodes.clear();
    top_seg.nodes.push(NodeId(8));
    top_seg.nodes.push(NodeId(4));
    bot_seg.id = ElemId(8);
    bot_seg.nodes.clear();
    bot_seg.nodes.push(NodeId(0));
    bot_seg.nodes.push(NodeId(8));
    model.elements.push(bot_seg);

    let after = column_stiffnesses(&model, s0).unwrap();
    assert_eq!(after.len(), 4, "分割柱は 1 本のまま");
    let d1 = after
        .iter()
        .find(|c| c.pos[0].abs() < 1.0 && c.pos[1].abs() < 1.0)
        .expect("原点の柱");
    assert!(
        (d1.dx - d0.dx).abs() / d0.dx < 1e-9,
        "分割後の Dx が変わる: before={} after={}",
        d0.dx,
        d1.dx
    );
    assert!(
        (d1.dy - d0.dy).abs() / d0.dy < 1e-9,
        "分割後の Dy が変わる: before={} after={}",
        d0.dy,
        d1.dy
    );
    model.stress_cfg.misc_wall_n = Some(1.0);
    let wall_section = push_wall_section(&mut model);
    push_self_standing(&mut model, [NodeId(0), NodeId(1)], None, Some(wall_section));
    assert_eq!(sum_column_area(&model, s0).unwrap(), 400.0);
    assert!(story_eccentricity(&model, s0).is_ok());
    model.elements.last_mut().unwrap().section = Some(sepika_core::ids::SectionId(1));
    let error = story_eccentricity(&model, s0).unwrap_err();
    assert!(
        error.contains("階1") && error.contains("柱0") && error.contains("断面が変わる"),
        "{error}"
    );
    model.stress_cfg.misc_wall_n = None;
    assert!(story_eccentricity(&model, s0).is_ok());
    model.stress_cfg.misc_wall_n = Some(1.0);
    model.wall_plates.clear();
    assert!(story_eccentricity(&model, s0).is_ok());
}

#[test]
fn fes718_zero_radius_is_unavailable_even_with_zero_eccentric_distance() {
    let ecc = eccentricity(&[], [0.0; 2], [0.0; 2]).unwrap();
    assert!(ecc.re_x.is_err());
    assert!(ecc.re_y.is_err());
    let one = [ColumnStiffness {
        pos: [0.0; 2],
        dx: 100.0,
        dy: 100.0,
    }];
    let ecc = eccentricity(&one, [0.0; 2], [0.0; 2]).unwrap();
    assert!(ecc.re_x.is_err());
    assert!(ecc.re_y.is_err());
}

#[test]
fn fes718_mass_center_preserves_zero_mass_geometry_and_rejects_invalid_inputs() {
    let (mut model, story) = build_symmetric_frame(None);
    for node in &mut model.nodes {
        node.mass = None;
    }
    assert_eq!(center_of_mass(&model, story).unwrap(), [3000.0, 3000.0]);
    for invalid in [f64::NAN, f64::INFINITY, -1.0] {
        model.nodes[4].mass = Some([invalid; 6]);
        assert!(center_of_mass(&model, story).is_err());
    }
    model.nodes[4].mass = None;
    for node in &mut model.nodes {
        node.coord[0] = f64::MAX;
    }
    assert!(center_of_mass(&model, story).is_err());
}

#[test]
fn fes718_rigidity_sum_overflow_cannot_generate_normal_re() {
    let cols: Vec<_> = [0.0, 0.5, 0.0, 0.5]
        .into_iter()
        .map(|x| ColumnStiffness {
            pos: [x, 0.0],
            dx: 1.0,
            dy: 1e308,
        })
        .collect();
    assert!(center_of_rigidity(&cols).is_err());
    assert!(eccentricity(&cols, [0.25, 7e152], [0.0; 2]).is_err());
}

#[test]
fn misc620_scalar_contract_and_independent_values() {
    assert_eq!(
        misc_wall_stiffness(1.0, 200000.0, 10000.0, 160000.0).unwrap(),
        12500.0
    );
    assert!((misc_wall_stiffness(1.0, 1.0, 500.0, 300.0).unwrap() - 5.0 / 3.0).abs() < 1e-12);
    assert_eq!(misc_wall_stiffness(1.0, 1.0, 0.0, 1.0).unwrap(), 0.0);
    for bad in [0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert!(misc_wall_stiffness(bad, 1.0, 1.0, 1.0).is_err());
        assert!(misc_wall_stiffness(1.0, bad, 1.0, 1.0).is_err());
        assert!(misc_wall_stiffness(1.0, 1.0, 1.0, bad).is_err());
        if bad != 0.0 {
            assert!(misc_wall_stiffness(1.0, 1.0, bad, 1.0).is_err());
        }
    }
    assert!(misc_wall_stiffness(f64::MAX, 2.0, 1.0, 1.0).is_err());
}

fn misc620_model() -> (sepika_core::Model, StoryId) {
    use sepika_core::ids::NodeId;
    let (mut model, story) = build_symmetric_frame(None);
    model.stress_cfg.misc_wall_n = Some(1.0);
    let section = push_wall_section(&mut model);
    push_self_standing(&mut model, [NodeId(0), NodeId(3)], None, Some(section));
    (model, story)
}

#[test]
fn misc620_wall_material_opening_and_slit_are_distinct() {
    use sepika_core::model::MaterialCategory;
    let (model, story) = misc620_model();
    let wall_section = model.wall_plates[0].section.unwrap().index();
    let wall_material = model.sections[wall_section].material.unwrap().index();
    for category in [MaterialCategory::Steel, MaterialCategory::Concrete] {
        let mut changed = model.clone();
        changed.materials[wall_material].category = category;
        let mut cols = column_stiffnesses(&changed, story).unwrap();
        append_misc_wall_stiffnesses(&changed, story, &mut cols).unwrap();
        assert_eq!(
            cols.len(),
            if category == MaterialCategory::Concrete {
                5
            } else {
                4
            }
        );
    }
    for variant in 0..3 {
        let mut changed = model.clone();
        match variant {
            0 => changed.wall_plates[0].slit.beam_face[0] = true,
            1 => changed.wall_plates[0].opening_area = 100.0,
            _ => {
                changed.wall_plates[0]
                    .openings
                    .push(sepika_core::model::WallOpening {
                        width: 100.0,
                        height: 100.0,
                        offset: None,
                    });
                changed.wall_plates[0].opening_area = f64::NAN;
            }
        }
        let mut cols = column_stiffnesses(&changed, story).unwrap();
        append_misc_wall_stiffnesses(&changed, story, &mut cols).unwrap();
        assert_eq!(cols.len(), 4);
    }
    for missing_section in [false, true] {
        let mut changed = model.clone();
        if missing_section {
            changed.wall_plates[0].section = None;
        } else {
            changed.sections[wall_section].material = None;
        }
        let error = story_eccentricity(&changed, story).unwrap_err();
        assert!(error.contains("壁0"), "{error}");
    }
}

#[test]
fn misc740_diagonal_wall_uses_one_projected_in_plane_stiffness() {
    let (mut model, story) = misc620_model();
    let sid = model.wall_plates[0].section.unwrap();
    model.sections[sid.index()].thickness = Some(200000.0 / 6000.0_f64.hypot(6000.0));
    for sec in &mut model.sections[..2] {
        sec.area = 40000.0;
    }
    let mut cols = vec![
        ColumnStiffness {
            pos: [0.0, 0.0],
            dx: 2500.0,
            dy: 5000.0
        };
        4
    ];
    append_misc_wall_stiffnesses(&model, story, &mut cols).unwrap();
    assert!((cols[4].dx - 9375.0).abs() < 1e-9);
    assert!((cols[4].dy - 9375.0).abs() < 1e-9);
}

#[test]
fn misc620_missing_other_column_material_cannot_dilute_wall_stiffness() {
    let (mut model, story) = misc620_model();
    assert_eq!(sum_column_area(&model, story).unwrap(), 400.0);
    model.elements[1].section = Some(sepika_core::ids::SectionId(1));
    model.sections[1].material = None;
    assert!(
        sepika_solver::statics::analysis::precheck::model_issues(&model)
            .iter()
            .any(|issue| issue.message.contains("材料が未割当"))
    );
    assert!(column_stiffnesses(&model, story).unwrap().len() < 4);
    let error = story_eccentricity(&model, story).unwrap_err();
    assert!(error.contains("柱") && error.contains("材料"), "{error}");
}

#[test]
fn misc620_invalid_coefficient_is_rejected_even_without_walls() {
    let (mut model, story) = build_symmetric_frame(None);
    for n in [0.5, 0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        model.stress_cfg.misc_wall_n = Some(n);
        assert!(story_eccentricity(&model, story)
            .unwrap_err()
            .contains("係数n"));
    }
    model.stress_cfg.misc_wall_n = None;
    assert!(story_eccentricity(&model, story).is_ok());
}

#[test]
fn misc620_invalid_area_and_directional_stiffness_stop_before_append() {
    let (model, story) = misc620_model();
    for bad in [0.0, -1.0, f64::NAN, f64::INFINITY, f64::MAX] {
        let mut changed = model.clone();
        changed.sections[0].area = bad;
        assert!(sum_column_area(&changed, story).is_err());
    }
    for bad in [-1.0, f64::NAN, f64::INFINITY, f64::MAX] {
        let mut cols = vec![
            ColumnStiffness {
                pos: [0.0; 2],
                dx: bad,
                dy: 1.0
            };
            4
        ];
        assert!(append_misc_wall_stiffnesses(&model, story, &mut cols).is_err());
        assert_eq!(cols.len(), 4);
    }
    let mut cols = vec![
        ColumnStiffness {
            pos: [0.0; 2],
            dx: 0.0,
            dy: 0.0
        };
        4
    ];
    append_misc_wall_stiffnesses(&model, story, &mut cols).unwrap();
    assert_eq!((cols[4].dx, cols[4].dy), (0.0, 0.0));
    let mut changed = model.clone();
    let section = changed.wall_plates[0].section.unwrap();
    changed.sections[section.index()].thickness = Some(f64::MAX);
    assert!(story_eccentricity(&changed, story)
        .unwrap_err()
        .contains("壁0"));
}

#[test]
fn misc620_wall_follows_only_supporting_story_after_edits() {
    use sepika_core::ids::{ElemId, NodeId};
    use sepika_core::model::{RegionAnchor, Story, WallPlateShape};
    let (mut model, story) = misc620_model();
    model
        .stories
        .push(Story::new(StoryId(2), "3F".into(), Some(6000.0), Some(0.0)));
    model
        .stories
        .push(Story::new(StoryId(3), "4F".into(), Some(9000.0), Some(0.0)));
    for i in 0..4 {
        let mut node = model.nodes[4 + i].clone();
        node.id = NodeId(8 + i as u32);
        node.coord[2] = 6000.0;
        node.story = Some(StoryId(2));
        model.nodes.push(node);
        let mut col = model.elements[i].clone();
        col.id = ElemId(8 + i as u32);
        col.nodes = [NodeId(4 + i as u32), NodeId(8 + i as u32)]
            .into_iter()
            .collect();
        model.elements.push(col);
    }
    for (i, original) in [0, 3].into_iter().enumerate() {
        let mut node = model.nodes[original].clone();
        node.id = NodeId(12 + i as u32);
        model.nodes.push(node);
    }
    model.wall_plates[0].shape = WallPlateShape::Attached {
        anchor: RegionAnchor::FloorRegion {
            nodes: [NodeId(12), NodeId(13)],
        },
        extent: Some([6500.0; 2]),
    };
    let added = |model: &sepika_core::Model, story| {
        let mut cols = column_stiffnesses(model, story).unwrap();
        let before = cols.len();
        append_misc_wall_stiffnesses(model, story, &mut cols).unwrap();
        cols.len() - before
    };
    assert_eq!(added(&model, story), 1);
    assert_eq!(added(&model, StoryId(2)), 0);
    assert_eq!(added(&model, StoryId(3)), 0);
    model.stories[1].elevation = Some(4000.0);
    for node in &mut model.nodes[4..8] {
        node.coord[2] = 4000.0;
    }
    assert_eq!(added(&model, story), 1);
    for node in &mut model.nodes[12..14] {
        node.coord[2] = 4000.0;
    }
    assert_eq!(added(&model, story), 0);
    assert_eq!(added(&model, StoryId(2)), 1);
    model.wall_plates.clear();
    assert_eq!(added(&model, StoryId(2)), 0);
}

#[test]
fn misc620_roof_parapet_is_excluded_but_undefined_story_height_is_an_error() {
    use sepika_core::ids::NodeId;
    use sepika_core::model::{RegionAnchor, WallPlateShape};
    let (mut model, story) = misc620_model();
    model.wall_plates[0].shape = WallPlateShape::Attached {
        anchor: RegionAnchor::FloorRegion {
            nodes: [NodeId(4), NodeId(7)],
        },
        extent: Some([1000.0; 2]),
    };
    let mut cols = column_stiffnesses(&model, story).unwrap();
    append_misc_wall_stiffnesses(&model, story, &mut cols).unwrap();
    assert_eq!(cols.len(), 4);
    if let WallPlateShape::Attached { extent, .. } = &mut model.wall_plates[0].shape {
        *extent = None;
    }
    assert!(append_misc_wall_stiffnesses(&model, story, &mut cols)
        .unwrap_err()
        .contains("壁0"));
    if let WallPlateShape::Attached { extent, .. } = &mut model.wall_plates[0].shape {
        *extent = Some([1000.0; 2]);
    }
    model.stories[0].elevation = None;
    assert!(append_misc_wall_stiffnesses(&model, story, &mut cols).is_err());
}

#[test]
fn misc889_coefficient_lower_bound() {
    assert_eq!(misc_wall_stiffness(1.0, 2.0, 3.0, 4.0).unwrap(), 1.5);
    assert_eq!(misc_wall_stiffness(2.0, 2.0, 3.0, 4.0).unwrap(), 3.0);
    for n in [
        f64::MIN_POSITIVE,
        0.5,
        1.0 - f64::EPSILON,
        0.0,
        -1.0,
        f64::NAN,
        f64::INFINITY,
        f64::NEG_INFINITY,
    ] {
        assert!(misc_wall_stiffness(n, 2.0, 3.0, 4.0).is_err(), "{n}");
    }
}

#[test]
fn misc889_wall_coefficient_can_increase_or_decrease_re_and_fes() {
    use crate::secondary::holding_capacity::fes;
    use sepika_core::ids::NodeId;
    let (mut model, story) = build_symmetric_frame(None);
    let section = push_wall_section(&mut model);
    model.sections[section.index()].thickness = Some(100.0 / 6000.0);
    push_self_standing(&mut model, [NodeId(0), NodeId(1)], None, Some(section));
    let mut observed = Vec::new();
    for (n, expected_y, expected_kr, expected_re) in [
        (
            1.0,
            2400.0,
            79200000.0,
            [1.0 / (2.0 * 11.0_f64.sqrt()), 7.0 / (6.0 * 11.0_f64.sqrt())],
        ),
        (
            2.0,
            2000.0,
            84000000.0,
            [1.0 / 14.0_f64.sqrt(), 1.0 / 14.0_f64.sqrt()],
        ),
    ] {
        model.stress_cfg.misc_wall_n = Some(n);
        let mut cols: Vec<_> = model.nodes[..4]
            .iter()
            .map(|node| ColumnStiffness {
                pos: [node.coord[0], node.coord[1]],
                dx: 1.0,
                dy: 1.0,
            })
            .collect();
        append_misc_wall_stiffnesses(&model, story, &mut cols).unwrap();
        assert!((cols[4].dx - n).abs() < 1e-12);
        assert_eq!(cols[4].dy, 0.0);
        let cr = center_of_rigidity(&cols).unwrap();
        assert_eq!(cr, [3000.0, expected_y]);
        let mut factors = Vec::new();
        for (yg, expected) in [3000.0, 1000.0].into_iter().zip(expected_re) {
            let ecc = eccentricity(&cols, [3000.0, yg], cr).unwrap();
            assert!((ecc.kr - expected_kr).abs() < 1e-6);
            let re = ecc.re_x.unwrap();
            assert!((re - expected).abs() < 1e-12);
            factors.push(fes(1.0, re).unwrap());
        }
        observed.push(factors);
    }
    assert!(observed[0][0] < observed[1][0]);
    assert!(observed[0][1] > observed[1][1]);
    model.stress_cfg.misc_wall_n = Some(0.5);
    let mut cols = column_stiffnesses(&model, story).unwrap();
    let before = cols.clone();
    assert!(append_misc_wall_stiffnesses(&model, story, &mut cols)
        .unwrap_err()
        .contains("係数n"));
    assert_eq!(cols, before);
}

#[test]
fn misc740_representative_column_and_story_sum_are_distinct_choices() {
    use sepika_core::model::{MiscWallRepresentativeColumn, MiscWallStiffnessMethod};
    let (mut model, story) = misc620_model();
    let sid = model.wall_plates[0].section.unwrap();
    model.sections[sid.index()].thickness = Some(200000.0 / 6000.0_f64.hypot(6000.0));
    for section in &mut model.sections[..2] {
        section.area = 40000.0;
    }
    let cols: Vec<_> = [100.0, 200.0, 300.0, 400.0]
        .into_iter()
        .map(|dx| ColumnStiffness {
            pos: [0.0; 2],
            dx,
            dy: dx * 2.0,
        })
        .collect();
    let aggregate = misc_wall_stiffnesses(&model, story, &cols).unwrap();
    assert!((aggregate[0].kx - 1250.0).abs() < 1e-9);
    assert!((aggregate[0].ky - 2500.0).abs() < 1e-9);
    model.stress_cfg.misc_wall_method = MiscWallStiffnessMethod::RepresentativeColumn;
    assert!(misc_wall_stiffnesses(&model, story, &cols)
        .unwrap_err()
        .contains("1本指定"));
    let column = crate::secondary::story_columns::story_columns(&model, story)[0].top_elem;
    model
        .stress_cfg
        .misc_wall_representatives
        .push(MiscWallRepresentativeColumn { story, column });
    let representative = misc_wall_stiffnesses(&model, story, &cols).unwrap();
    assert!((representative[0].kx - 500.0).abs() < 1e-9);
    assert!((representative[0].ky - 1000.0).abs() < 1e-9);
    model
        .stress_cfg
        .misc_wall_representatives
        .push(model.stress_cfg.misc_wall_representatives[0]);
    assert!(misc_wall_stiffnesses(&model, story, &cols).is_err());
    model.stress_cfg.misc_wall_representatives.pop();
    model.stress_cfg.misc_wall_representatives[0].column = sepika_core::ids::ElemId(9999);
    assert!(misc_wall_stiffnesses(&model, story, &cols)
        .unwrap_err()
        .contains("対象層の柱ではありません"));
}
