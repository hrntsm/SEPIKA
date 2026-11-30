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
