use super::*;
use sepika_core::ids::{MaterialId, SectionId};
use sepika_core::model::MaterialCategory;
use sepika_core::section_shape::{
    BeamStirrup, CircleColumnHoop, RcBeamRebar, RcCircleColumnRebar, RcRectColumnRebar,
    RectColumnHoop, SectionShape,
};

pub(crate) fn make_material(fc: f64, grade: &str) -> Material {
    Material {
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
        id: MaterialId(0),
        name: grade.to_string(),
        category: MaterialCategory::Concrete,
        young: 205000.0,
        poisson: 0.3,
        density: 0.0,
        shear: None,
        fc: Some(fc),
        fy: None,
    }
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn rc_rect_shape(
    b: f64,
    d: f64,
    main_count: u32,
    main_dia: f64,
    main_layers: u32,
    cover: f64,
    shear_dia: f64,
    shear_pitch: f64,
    shear_legs: u32,
) -> SectionShape {
    SectionShape::RcColumnRect {
        b,
        d,
        rebar: RcRectColumnRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(main_dia),
            x: vec![main_count / 2; main_layers as usize],
            y: vec![main_count / 2; main_layers as usize],
            cover,
            hoop: RectColumnHoop {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(shear_dia),
                pitch: shear_pitch,
                legs_x: shear_legs,
                legs_y: shear_legs,
            },
        },
    }
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn rc_beam_shape(
    b: f64,
    d: f64,
    main_count: u32,
    main_dia: f64,
    main_layers: u32,
    cover: f64,
    shear_dia: f64,
    shear_pitch: f64,
    shear_legs: u32,
) -> SectionShape {
    SectionShape::RcBeamRect {
        b,
        d,
        rebar: RcBeamRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(main_dia),
            top: vec![main_count; main_layers as usize],
            bottom: vec![main_count; main_layers as usize],
            cover,
            stirrup: BeamStirrup {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(shear_dia),
                pitch: shear_pitch,
                legs: shear_legs,
            },
        },
    }
}

pub(crate) fn make_section(shape: SectionShape) -> Section {
    shape.to_section(SectionId(0), "test".to_string())
}

/// 鉄筋の材料（材料名がグレード名、`fy` が降伏点）。
pub(crate) fn make_rebar_material(grade: &str, fy: f64) -> Material {
    Material {
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
        id: MaterialId(1),
        name: grade.to_string(),
        category: MaterialCategory::Rebar,
        young: 205000.0,
        poisson: 0.3,
        density: 0.0,
        shear: None,
        fc: None,
        fy: Some(fy),
    }
}

/// RC 検定の標準の材料構成（主筋 SD345・せん断補強筋 SD295A）。
/// 材料は断面が持つため、検定コンテキストへ渡して解決させる。
fn ctx_materials(ctx: DesignCtx) -> DesignCtx {
    DesignCtx {
        rebar_material: Some(make_rebar_material("SD345", 345.0)),
        shear_rebar_material: Some(make_rebar_material("SD295A", 295.0)),
        ..ctx
    }
}

pub(crate) fn ctx_beam(term: LoadTerm) -> DesignCtx {
    ctx_materials(DesignCtx {
        term,
        kind: MemberKind::Girder,
        clear_length: Some(3_000.0),
        ..Default::default()
    })
}

pub(crate) fn ctx_column(term: LoadTerm) -> DesignCtx {
    ctx_materials(DesignCtx {
        term,
        kind: MemberKind::Column,
        ..Default::default()
    })
}

#[test]
fn legacy_column_design_shear_uses_min_and_fallbacks() {
    use crate::{QdMethod, SeismicQd};
    let mut ctx = DesignCtx {
        seismic_qd: Some(SeismicQd {
            long_at: vec![(
                0.0,
                [
                    Some(0.0),
                    Some(50_000.0),
                    Some(0.0),
                    Some(0.0),
                    Some(0.0),
                    Some(0.0),
                ],
            )],
            n_factor: 1.5,
            n_mechanism: 1.0,
            q_simple: None,
            clear_length: 4000.0,
            method: QdMethod::Min,
        }),
        ..Default::default()
    };
    // 当該組合せ Q=150kN、QL=50kN → QE=100kN、QD2 = 50+1.5×100 = 200kN。
    // 柱 QD1 = ΣcMy/h′ = 100kN（Q0/QL を加算しない）→ min(100, 200) = 100kN。
    let q_col = legacy_column_design_shear(&ctx, 0.0, Some(150_000.0), 1, 400.0e6).unwrap();
    assert!((q_col - 100_000.0).abs() < 1e-6, "q_col={q_col}");
    ctx.seismic_qd.as_mut().unwrap().method = QdMethod::Qd2;
    let q2 = legacy_column_design_shear(&ctx, 0.0, Some(150_000.0), 1, 400.0e6).unwrap();
    assert!((q2 - 200_000.0).abs() < 1e-6, "q2={q2}");
    ctx.seismic_qd.as_mut().unwrap().method = QdMethod::Min;
    let q_no_mu = legacy_column_design_shear(&ctx, 0.0, Some(150_000.0), 1, 0.0).unwrap();
    assert!((q_no_mu - 200_000.0).abs() < 1e-6);
    let q_missing = legacy_column_design_shear(&ctx, 0.5, Some(150_000.0), 1, 400.0e6);
    assert_eq!(q_missing, None);
    ctx.seismic_qd = None;
    let q_none = legacy_column_design_shear(&ctx, 0.0, Some(150_000.0), 1, 400.0e6).unwrap();
    assert!((q_none - 150_000.0).abs() < 1e-6);
}

#[test]
fn test_rebar_allowable_tension_table() {
    for grade in ["SR235", "SR295", "SRR235"] {
        for long in [true, false] {
            assert_eq!(rebar_allowable_tension(grade, 16.0, long), None);
            assert_eq!(rebar_allowable_shear(grade, long), None);
        }
    }
    assert_eq!(rebar_allowable_tension("SD295A", 16.0, true), Some(195.0));
    assert_eq!(rebar_allowable_tension("SD390", 22.0, true), Some(215.0));
    assert_eq!(rebar_allowable_tension("SD390", 32.0, true), Some(195.0));
    assert_eq!(rebar_allowable_tension("SD390", 22.0, false), Some(390.0));
    assert_eq!(rebar_allowable_tension("SD490", 22.0, false), Some(490.0));
    assert_eq!(rebar_allowable_tension("UNKNOWN", 22.0, true), Some(195.0));
    assert_eq!(rebar_allowable_tension("UNKNOWN", 22.0, false), Some(295.0));
}

#[test]
fn test_rebar_allowable_shear_table() {
    for (grade, short) in [
        ("SD295A", 295.0),
        ("SD345", 345.0),
        ("SD390", 390.0),
        ("SD490", 490.0),
    ] {
        assert_eq!(rebar_allowable_shear(grade, true), Some(195.0));
        assert_eq!(rebar_allowable_shear(grade, false), Some(short));
    }
    assert_eq!(rebar_allowable_shear("UNKNOWN", false), None);
}

#[test]
fn test_shear_alpha_formula_and_clamps() {
    let d = 500.0;
    let q = 100_000.0;
    // (M/(Q・d), max_alpha, 期待 α)。M/(Q・d)=1 は上限、3 は下限に一致。
    let cases = [
        (1.0, 2.0, 2.0),
        (2.0, 2.0, 4.0 / 3.0),
        (3.0, 2.0, 1.0),
        (0.0, 2.0, 2.0),
        (10.0, 2.0, 1.0),
        (0.0, 1.5, 1.5),
    ];
    for (mqd, max_alpha, expected) in cases {
        let alpha = shear_alpha(q * d * mqd, q, d, max_alpha);
        assert!(
            (alpha - expected).abs() < 1e-9,
            "M/(Q・d)={mqd}, max={max_alpha}: alpha={alpha}, expected={expected}"
        );
    }
}

#[test]
fn test_pw_ratio_capped_long_term() {
    let shape = rc_rect_shape(300.0, 600.0, 4, 19.0, 1, 40.0, 13.0, 30.0, 4);
    let props = axis_props_from_shape(&shape, crate::ultimate::rc_props::RcDirection::Strong, true)
        .unwrap();
    assert!(props.pw > 0.006, "テストの前提として pw > 0.6% が必要");

    let allow = rc_allow(24.0, ConcreteClass::Normal, Some("SD345"), true);
    let alpha = 1.5;
    let qa_capped =
        shear_capacity(&props, &allow, Some(alpha), LoadTerm::Long, true, false).unwrap();

    // 有効せい537.5 mm、長期の上限pw=0.6%。
    let expected_n = 209_524.218_75;
    assert!((qa_capped - expected_n).abs() / expected_n < 1e-6);
}

#[test]
fn test_beam_shear_damage_control_vs_safety() {
    let shape = rc_rect_shape(300.0, 600.0, 4, 19.0, 1, 40.0, 10.0, 100.0, 2);
    let props = axis_props_from_shape(&shape, crate::ultimate::rc_props::RcDirection::Strong, true)
        .unwrap();
    let allow = rc_allow(24.0, ConcreteClass::Normal, Some("SD345"), false);
    let alpha = 1.4;

    let qa_damage =
        shear_capacity(&props, &allow, Some(alpha), LoadTerm::Short, true, false).unwrap();
    let qa_safety =
        shear_capacity(&props, &allow, Some(alpha), LoadTerm::Short, false, false).unwrap();

    // 有効せい540.5 mm、pw≈0.5236%、短期の許容せん断応力度1.095 N/mm²。
    let expected_damage_n = 224_201.870_396_114_3;
    let expected_safety_n = 296_703.189_146_114_34;
    assert!((qa_damage - expected_damage_n).abs() / expected_damage_n < 1e-9);
    assert!((qa_safety - expected_safety_n).abs() / expected_safety_n < 1e-9);
    assert!(
        qa_damage < qa_safety,
        "損傷制御式は安全確保式より小さいはず"
    );
}

#[test]
fn test_beam_shear_damage_control_wft_cap_sd490() {
    let shape = rc_rect_shape(300.0, 600.0, 4, 19.0, 1, 40.0, 10.0, 100.0, 2);
    let props = axis_props_from_shape(&shape, crate::ultimate::rc_props::RcDirection::Strong, true)
        .unwrap();
    assert!(props.pw > 0.002, "テストの前提として pw > 0.002 が必要");

    let allow = rc_allow(24.0, ConcreteClass::Normal, Some("SD490"), false);
    assert!((allow.w_ft.unwrap() - 490.0).abs() < 1e-9);

    let alpha = 1.4;
    let qa_damage =
        shear_capacity(&props, &allow, Some(alpha), LoadTerm::Short, true, false).unwrap();
    let qa_safety =
        shear_capacity(&props, &allow, Some(alpha), LoadTerm::Short, false, false).unwrap();

    // 補強筋の許容応力度は損傷制御で390、安全確保で490 N/mm²。
    let expected_damage_n = 234_532.205_121_694_45;
    let expected_safety_n = 329_989.823_261_872_6;
    assert!((qa_damage - expected_damage_n).abs() / expected_damage_n < 1e-9);
    assert!((qa_safety - expected_safety_n).abs() / expected_safety_n < 1e-9);

    assert!(
        qa_damage < qa_safety,
        "損傷制御（w_ft=390）は安全確保（w_ft=490）より小さいはず"
    );
}

#[test]
fn test_column_safety_check_excludes_alpha() {
    let shape = rc_rect_shape(400.0, 400.0, 8, 22.0, 2, 40.0, 10.0, 100.0, 2);
    let props = axis_props_from_shape(&shape, crate::ultimate::rc_props::RcDirection::Strong, true)
        .unwrap();

    let pw = props.pw;
    assert!(pw > 0.002, "テストの前提として pw > 0.002 が必要: pw={pw}");
    let allow = rc_allow(24.0, ConcreteClass::Normal, Some("SD345"), false);
    // 最外段の主筋による有効せい339 mm、pw≈0.3927%。
    let expected_n = 169_361.711_925_13;
    let qa_alpha_1 =
        shear_capacity(&props, &allow, Some(1.0), LoadTerm::Short, false, true).unwrap();
    let qa_alpha_1_5 =
        shear_capacity(&props, &allow, Some(1.5), LoadTerm::Short, false, true).unwrap();
    assert!(
        (qa_alpha_1 - expected_n).abs() / expected_n < 1e-9,
        "QA={qa_alpha_1}, expected={expected_n}"
    );
    assert!(
        (qa_alpha_1 - qa_alpha_1_5).abs() < 1e-6,
        "α を変えても安全確保式は変化しない"
    );

    let qa_damage_1 =
        shear_capacity(&props, &allow, Some(1.0), LoadTerm::Short, true, true).unwrap();
    let qa_damage_1_5 =
        shear_capacity(&props, &allow, Some(1.5), LoadTerm::Short, true, true).unwrap();
    assert!((qa_damage_1 - qa_damage_1_5).abs() > 1e-6);
}

#[test]
fn test_column_long_term_shear_has_no_rebar_term() {
    let shape = rc_rect_shape(400.0, 400.0, 8, 22.0, 2, 40.0, 10.0, 60.0, 4);
    let props = axis_props_from_shape(&shape, crate::ultimate::rc_props::RcDirection::Strong, true)
        .unwrap();
    let allow = rc_allow(24.0, ConcreteClass::Normal, Some("SD345"), true);
    let alpha = 1.3;
    let qal = shear_capacity(&props, &allow, Some(alpha), LoadTerm::Long, true, true).unwrap();
    // 有効せい339 mm、長期の許容せん断応力度0.73 N/mm²。
    let expected_n = 112_598.85;
    assert!((qal - expected_n).abs() / expected_n < 1e-9);
}

#[test]
fn test_fc_missing_fallback() {
    let shape = rc_rect_shape(300.0, 600.0, 4, 19.0, 1, 40.0, 10.0, 100.0, 2);
    let sec = make_section(shape);
    let mat = Material {
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
        id: MaterialId(0),
        name: "SD345".to_string(),
        category: MaterialCategory::Rebar,
        young: 205000.0,
        poisson: 0.3,
        density: 0.0,
        shear: None,
        fc: None,
        fy: None,
    };
    let ctx = ctx_beam(LoadTerm::Long);
    let forces = MemberForcesAt {
        pos: 0.0,
        n: Some(0.0),
        qy: Some(0.0),
        qz: Some(0.0),
        mx: Some(0.0),
        my: Some(0.0),
        mz: Some(0.0),
    };
    let design = RcDesign;
    let outcome = design.check(&forces, &sec, &mat, &ctx);
    match outcome {
        CheckOutcome::Skipped { reason } => assert!(reason.contains("Fc")),
        CheckOutcome::Checked(_) => panic!("Fc 未設定は検定不能(Skipped)のはず"),
    }
}

#[test]
fn test_shape_missing_fallback() {
    let sec = Section {
        frame_use: Some(sepika_core::model::FrameSectionUse::Column),
        id: SectionId(0),
        name: "no-shape".to_string(),
        area: 300.0 * 600.0,
        iy: 1.0,
        iz: 1.0,
        j: 1.0,
        depth: 600.0,
        width: 300.0,
        as_y: 0.0,
        as_z: 0.0,
        floor: None,
        panel_thickness: None,
        thickness: None,
        shape: None,
        material: Some(MaterialId(0)),
        rebar_material: None,
        shear_rebar_material: None,
        property_basis: Default::default(),
    };
    let mat = make_material(24.0, "SD345");
    let ctx = ctx_beam(LoadTerm::Long);
    let forces = MemberForcesAt {
        pos: 0.0,
        n: Some(0.0),
        qy: Some(0.0),
        qz: Some(0.0),
        mx: Some(0.0),
        my: Some(0.0),
        mz: Some(0.0),
    };
    let design = RcDesign;
    let outcome = design.check(&forces, &sec, &mat, &ctx);
    match outcome {
        CheckOutcome::Skipped { reason } => assert!(reason.contains("配筋情報なし")),
        CheckOutcome::Checked(_) => panic!("配筋情報なしは検定不能(Skipped)のはず"),
    }
}

#[test]
fn test_rc_unsupported_shear_rebar_grade_skip() {
    let sec = make_section(rc_rect_shape(
        300.0, 600.0, 4, 19.0, 1, 40.0, 10.0, 100.0, 2,
    ));
    let mat = make_material(24.0, "SD345");
    let forces = MemberForcesAt {
        pos: 0.0,
        n: Some(0.0),
        qy: Some(0.0),
        qz: Some(0.0),
        mx: Some(0.0),
        my: Some(0.0),
        mz: Some(0.0),
    };
    let ctx = DesignCtx {
        shear_rebar_material: Some(make_rebar_material("KH785", 785.0)),
        ..ctx_beam(LoadTerm::Short)
    };
    let design = RcDesign;
    let outcome = design.check(&forces, &sec, &mat, &ctx);
    match outcome {
        CheckOutcome::Skipped { reason } => {
            assert!(reason.contains("KH785"), "{reason}");
            assert!(reason.contains("SD295・SD345・SD390・SD490"), "{reason}");
        }
        CheckOutcome::Checked(_) => panic!("未対応グレードは検定不能(Skipped)のはず"),
    }
}

#[test]
fn test_rc_supported_shear_rebar_fy_missing_skip() {
    let sec = make_section(rc_beam_shape(
        300.0, 600.0, 4, 19.0, 1, 40.0, 10.0, 100.0, 2,
    ));
    let mat = make_material(24.0, "SD345");
    let forces = MemberForcesAt {
        pos: 0.0,
        n: Some(0.0),
        qy: Some(0.0),
        qz: Some(0.0),
        mx: Some(0.0),
        my: Some(0.0),
        mz: Some(0.0),
    };
    let mut shear_mat = make_rebar_material("SD295", 295.0);
    shear_mat.fy = None;
    let ctx = DesignCtx {
        shear_rebar_material: Some(shear_mat),
        ..ctx_beam(LoadTerm::Short)
    };
    let design = RcDesign;
    match design.check(&forces, &sec, &mat, &ctx) {
        CheckOutcome::Skipped { reason } => {
            assert!(
                reason.contains("SD295") && reason.contains("fy"),
                "{reason}"
            );
        }
        CheckOutcome::Checked(_) => panic!("fy 未設定は検定不能(Skipped)のはず"),
    }

    let ctx = DesignCtx {
        shear_rebar_material: Some(make_rebar_material("SD295", 295.0)),
        ..ctx_beam(LoadTerm::Short)
    };
    match design.check(&forces, &sec, &mat, &ctx) {
        CheckOutcome::Checked(_) => {}
        CheckOutcome::Skipped { reason } => panic!("fy 設定時は検定するはず: {reason}"),
    }
}

#[test]
fn test_rc_circle_beam_and_column_smoke() {
    let shape = SectionShape::RcColumnCircle {
        d: 600.0,
        rebar: RcCircleColumnRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
            count: 12,
            cover: 40.0,
            hoop: CircleColumnHoop {
                kind: sepika_core::section_shape::CircleColumnHoopKind::Other,
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
            },
        },
    };
    let sec = make_section(shape);
    let mat = make_material(24.0, "SD345");
    let design = RcDesign;

    let forces = MemberForcesAt {
        pos: 0.0,
        n: Some(-200_000.0),
        qy: Some(30_000.0),
        qz: Some(20_000.0),
        mx: Some(0.0),
        my: Some(10_000_000.0),
        mz: Some(20_000_000.0),
    };

    let ctx_col = ctx_column(LoadTerm::Short);
    let r_col = design.check(&forces, &sec, &mat, &ctx_col).unwrap_checked();
    assert!(r_col.ratio().is_finite() && r_col.ratio() >= 0.0);
    assert!(r_col.basis.contains("円形柱"));

    let ctx_b = ctx_beam(LoadTerm::Short);
    match design.check(&forces, &sec, &mat, &ctx_b) {
        CheckOutcome::Skipped { reason } => assert!(reason.contains("用途不一致"), "{reason}"),
        CheckOutcome::Checked(_) => panic!("柱用断面の梁割当は検定不能(Skipped)のはず"),
    }
}

fn rc_beam_rect_shape() -> SectionShape {
    SectionShape::RcBeamRect {
        b: 400.0,
        d: 600.0,
        rebar: RcBeamRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
            top: vec![4, 2],
            bottom: vec![2, 1],
            cover: 40.0,
            stirrup: BeamStirrup {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs: 2,
            },
        },
    }
}

pub(crate) fn rc_column_rect_shape() -> SectionShape {
    SectionShape::RcColumnRect {
        b: 400.0,
        d: 400.0,
        rebar: RcRectColumnRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
            x: vec![3],
            y: vec![3],
            cover: 40.0,
            hoop: RectColumnHoop {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs_x: 2,
                legs_y: 2,
            },
        },
    }
}

fn rc_column_circle_shape() -> SectionShape {
    SectionShape::RcColumnCircle {
        d: 600.0,
        rebar: RcCircleColumnRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
            count: 8,
            cover: 40.0,
            hoop: CircleColumnHoop {
                kind: sepika_core::section_shape::CircleColumnHoopKind::Other,
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
            },
        },
    }
}

#[test]
fn test_rc_column_rect_check_components_axial_bending_and_shear() {
    let sec = make_section(rc_column_rect_shape());
    let mat = make_material(24.0, "SD345");
    let ctx = ctx_column(LoadTerm::Long);
    let forces = MemberForcesAt {
        pos: 0.0,
        n: Some(-200_000.0),
        qy: Some(50_000.0),
        qz: Some(30_000.0),
        mx: Some(0.0),
        my: Some(10.0e6),
        mz: Some(20.0e6),
    };
    let result = RcDesign.check(&forces, &sec, &mat, &ctx).unwrap_checked();
    assert!(result
        .components
        .iter()
        .any(|c| c.kind == crate::CheckKind::AxialBending));
    assert!(result
        .components
        .iter()
        .any(|c| c.kind == crate::CheckKind::Shear));
    assert!(result.basis.contains("柱"), "basis={}", result.basis);
}

#[test]
fn test_rc_column_circle_check_checked() {
    let sec = make_section(rc_column_circle_shape());
    let mat = make_material(24.0, "SD345");
    let ctx = ctx_column(LoadTerm::Long);
    let forces = MemberForcesAt {
        pos: 0.0,
        n: Some(-200_000.0),
        qy: Some(30_000.0),
        qz: Some(20_000.0),
        mx: Some(0.0),
        my: Some(10.0e6),
        mz: Some(20.0e6),
    };
    let result = RcDesign.check(&forces, &sec, &mat, &ctx).unwrap_checked();
    assert!(result
        .components
        .iter()
        .any(|c| c.kind == crate::CheckKind::AxialBending));
    assert!(result.basis.contains("円形柱"), "basis={}", result.basis);
}

#[test]
fn single_column_uses_approved_fy_only_for_directions_requiring_a_qd1_fallback() {
    use crate::{CheckKind, QdMethod, SectionComparison, SeismicQd};

    let mat = make_material(24., "Fc24");
    let forces = MemberForcesAt {
        pos: 0.,
        n: Some(-100_000.),
        qy: Some(1_000_000.),
        qz: Some(800_000.),
        mx: Some(0.),
        my: Some(0.),
        mz: Some(1e9),
    };
    let shear = |result: &crate::CheckResult| {
        result
            .components
            .iter()
            .find_map(|c| match &c.section.as_ref()?.comparison {
                SectionComparison::RcShear { demand_n, .. } => Some(*demand_n),
                _ => None,
            })
    };
    for shape in [rc_column_rect_shape(), rc_column_circle_shape()] {
        let sec = make_section(shape);
        let mut ctx = ctx_column(LoadTerm::Short);
        ctx.rc_damage_control = false;
        ctx.seismic_qd = Some(SeismicQd {
            long_at: vec![(0., [Some(0.); 6])],
            n_factor: 1.5,
            n_mechanism: 1.,
            q_simple: None,
            clear_length: 3000.,
            method: QdMethod::Min,
        });
        let mut main = make_rebar_material("USD685B", 685.);
        main.approved_rebar.short_term_n_mm2 = Some(685.);
        main.fy = None;
        ctx.rebar_material = Some(main);
        for method in [QdMethod::Qd1, QdMethod::Min] {
            ctx.seismic_qd.as_mut().unwrap().method = method;
            let row = RcDesign.check(&forces, &sec, &mat, &ctx);
            assert!(
                matches!(&row, CheckOutcome::Skipped { reason }
                if reason.contains("Qy方向") && reason.contains("Qz方向") && reason.contains("降伏強度 Fy")),
                "{row:?}"
            );
            let rows: Vec<_> = RcDesign.check_outcomes(&forces, &sec, &mat, &ctx).collect();
            assert!(rows.iter().any(|row| matches!(row, CheckOutcome::Skipped { reason } if reason.contains("降伏強度 Fy"))), "{rows:?}");
            assert!(rows.iter().any(|row| matches!(row, CheckOutcome::Checked(r)
                if shear(r).is_none() && r.components.iter().any(|c| c.kind == CheckKind::AxialBending && c.ratio > 1.))), "{rows:?}");
        }

        ctx.seismic_qd.as_mut().unwrap().method = QdMethod::Qd2;
        let qd2 = RcDesign.check(&forces, &sec, &mat, &ctx).unwrap_checked();
        assert_eq!(shear(&qd2), Some([Some(1_500_000.), Some(1_200_000.)]));

        ctx.seismic_qd.as_mut().unwrap().method = QdMethod::Min;
        ctx.column_sum_my = Some(ColumnMechanism {
            qy: Ok(Some(3e9)),
            qz: Ok(None),
            girder_yield_holds: [None, None],
            excluded_girder_axes: [false; 2],
        });
        let rows: Vec<_> = RcDesign.check_outcomes(&forces, &sec, &mat, &ctx).collect();
        assert!(
            rows.iter()
                .any(|row| matches!(row, CheckOutcome::Skipped { reason }
            if reason.contains("Qz方向") && !reason.contains("Qy方向"))),
            "{rows:?}"
        );
        assert!(rows.iter().any(|row| matches!(row, CheckOutcome::Checked(r) if shear(r) == Some([Some(1_000_000.), None]))), "{rows:?}");

        ctx.column_sum_my.as_mut().unwrap().qz = Ok(Some(180e6));
        let explicit = RcDesign.check(&forces, &sec, &mat, &ctx).unwrap_checked();
        assert_eq!(shear(&explicit), Some([Some(1_000_000.), Some(60_000.)]));
    }
}

#[test]
fn test_rc_column_circle_hoop_pw_provision_ok() {
    use crate::ultimate::rc_props::RcDirection;

    let shape = rc_column_circle_shape();
    let info = rebar_info_from_shape(&shape, true).unwrap();
    let props = axis_props_from_shape(&shape, RcDirection::Strong, true).unwrap();
    let d = 600.0;
    let gross = std::f64::consts::PI * d * d / 4.0;
    assert!(props.pw > 0.002, "pw={}", props.pw);

    let prov = super::provisions::column_provisions_info(
        &info,
        d,
        3000.0,
        ConcreteClass::Normal,
        gross,
        props.pw,
    );
    assert!(
        !prov.warnings.iter().any(|w| w.starts_with("pw=")),
        "pw 警告が出た: {:?}",
        prov.warnings
    );
}

#[test]
fn test_rc_beam_rect_bending_depends_on_tension_side() {
    let sec = make_section(rc_beam_rect_shape());
    let mat = make_material(24.0, "SD345");
    let ctx = ctx_beam(LoadTerm::Short);
    let forces_pos = MemberForcesAt {
        pos: 0.0,
        n: Some(0.0),
        qy: Some(0.0),
        qz: Some(0.0),
        mx: Some(0.0),
        my: Some(0.0),
        mz: Some(40_000_000.0),
    };
    let forces_neg = MemberForcesAt {
        pos: forces_pos.pos,
        n: forces_pos.n,
        qy: forces_pos.qy,
        qz: forces_pos.qz,
        mx: Some(0.0),
        my: forces_pos.my,
        mz: Some(-40_000_000.0),
    };
    let r_pos = RcDesign
        .check(&forces_pos, &sec, &mat, &ctx)
        .unwrap_checked();
    let r_neg = RcDesign
        .check(&forces_neg, &sec, &mat, &ctx)
        .unwrap_checked();
    let bend = |r: &crate::CheckResult| {
        r.components
            .iter()
            .find(|c| c.kind == crate::CheckKind::Bending)
            .expect("Bending component")
            .ratio
    };
    assert!(
        (bend(&r_pos) - bend(&r_neg)).abs() > 1e-9,
        "mz の符号で引張側が変わり曲げ検定比が変わるはず: pos={}, neg={}",
        bend(&r_pos),
        bend(&r_neg)
    );
}

#[test]
fn circular_column_stress_ratio_scales_with_moment() {
    let shape = SectionShape::RcColumnCircle {
        d: 600.0,
        rebar: RcCircleColumnRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
            count: 12,
            cover: 40.0,
            hoop: CircleColumnHoop {
                kind: sepika_core::section_shape::CircleColumnHoopKind::Other,
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
            },
        },
    };
    let sec = make_section(shape);
    let mat = make_material(24.0, "SD345");
    let ctx = ctx_column(LoadTerm::Short);
    let forces_at = |mz: f64| MemberForcesAt {
        pos: 0.0,
        n: Some(0.0),
        qy: Some(0.0),
        qz: Some(0.0),
        mx: Some(0.0),
        my: Some(0.0),
        mz: Some(mz),
    };
    let axial_bending = |mz: f64| {
        RcDesign
            .check(&forces_at(mz), &sec, &mat, &ctx)
            .unwrap_checked()
            .components
            .iter()
            .find(|c| c.kind == crate::CheckKind::AxialBending)
            .expect("AxialBending component")
            .ratio
    };

    let r20 = axial_bending(20_000_000.0);
    let r40 = axial_bending(40_000_000.0);
    assert!(r20 > 0.0 && r20.is_finite(), "r20={r20}");
    assert!(
        (r40 / r20 - 2.0).abs() < 1e-9,
        "曲げが2倍なら応力度比も2倍: r20={r20}, r40={r40}"
    );
}

#[test]
fn test_rc_beam_rect_unset_rebar_skipped() {
    let shape = SectionShape::RcBeamRect {
        b: 400.0,
        d: 600.0,
        rebar: RcBeamRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
            top: vec![],
            bottom: vec![],
            cover: 40.0,
            stirrup: BeamStirrup {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs: 2,
            },
        },
    };
    let sec = make_section(shape);
    let mat = make_material(24.0, "SD345");
    let ctx = ctx_beam(LoadTerm::Short);
    let forces = MemberForcesAt {
        pos: 0.0,
        n: Some(0.0),
        qy: Some(0.0),
        qz: Some(0.0),
        mx: Some(0.0),
        my: Some(0.0),
        mz: Some(10_000_000.0),
    };
    match RcDesign.check(&forces, &sec, &mat, &ctx) {
        CheckOutcome::Skipped { reason } => assert!(reason.contains("配筋が未入力"), "{reason}"),
        CheckOutcome::Checked(_) => panic!("配筋未入力は検定不能(Skipped)のはず"),
    }
}

#[test]
fn test_rc_inconsistent_column_rebar_skipped() {
    let shape = SectionShape::RcColumnRect {
        b: 600.0,
        d: 700.0,
        rebar: RcRectColumnRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
            x: vec![4, 2],
            y: vec![3],
            cover: 40.0,
            hoop: RectColumnHoop {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs_x: 2,
                legs_y: 3,
            },
        },
    };
    let sec = make_section(shape);
    let mat = make_material(24.0, "SD345");
    let forces = MemberForcesAt {
        pos: 0.0,
        n: Some(-100_000.0),
        qy: Some(0.0),
        qz: Some(0.0),
        mx: Some(0.0),
        my: Some(0.0),
        mz: Some(10_000_000.0),
    };
    match RcDesign.check(&forces, &sec, &mat, &ctx_column(LoadTerm::Short)) {
        CheckOutcome::Skipped { reason } => assert!(reason.contains("配筋が不整合"), "{reason}"),
        CheckOutcome::Checked(_) => panic!("配筋不整合は検定不能(Skipped)のはず"),
    }
}

#[test]
fn test_rc_beam_shape_on_column_skipped() {
    let sec = make_section(rc_beam_rect_shape());
    let mat = make_material(24.0, "SD345");
    let forces = MemberForcesAt {
        pos: 0.0,
        n: Some(-100_000.0),
        qy: Some(0.0),
        qz: Some(0.0),
        mx: Some(0.0),
        my: Some(0.0),
        mz: Some(10_000_000.0),
    };
    match RcDesign.check(&forces, &sec, &mat, &ctx_column(LoadTerm::Short)) {
        CheckOutcome::Skipped { reason } => {
            assert!(reason.contains("用途不一致"), "{reason}");
            assert!(reason.contains("梁用断面"), "{reason}");
        }
        CheckOutcome::Checked(_) => panic!("用途不一致は検定不能(Skipped)のはず"),
    }
}

#[test]
fn test_rc_column_shape_on_beam_skipped() {
    let sec = make_section(rc_column_rect_shape());
    let mat = make_material(24.0, "SD345");
    let forces = MemberForcesAt {
        pos: 0.0,
        n: Some(0.0),
        qy: Some(0.0),
        qz: Some(0.0),
        mx: Some(0.0),
        my: Some(0.0),
        mz: Some(10_000_000.0),
    };
    match RcDesign.check(&forces, &sec, &mat, &ctx_beam(LoadTerm::Short)) {
        CheckOutcome::Skipped { reason } => {
            assert!(reason.contains("用途不一致"), "{reason}");
            assert!(reason.contains("柱用断面"), "{reason}");
        }
        CheckOutcome::Checked(_) => panic!("用途不一致は検定不能(Skipped)のはず"),
    }
}

#[test]
fn direct_rc_beam_qd1_rejects_missing_q0_without_reviving_ql_and_accepts_valid_zero() {
    use crate::{QdMethod, SeismicQd};
    let section = make_section(rc_beam_shape(
        300.0, 600.0, 4, 19.0, 1, 40.0, 10.0, 100.0, 2,
    ));
    let material = make_material(24.0, "Fc24");
    let forces = MemberForcesAt {
        pos: 0.0,
        n: Some(0.0),
        qy: Some(20_000.0),
        qz: Some(0.0),
        mx: Some(0.0),
        my: Some(0.0),
        mz: Some(30_000_000.0),
    };
    let mut ctx = ctx_beam(crate::LoadTerm::Short);
    ctx.rc_damage_control = false;
    ctx.length = 6000.0;
    for method in [QdMethod::Qd1, QdMethod::Min] {
        ctx.seismic_qd = Some(SeismicQd {
            long_at: vec![(0.0, [Some(0.0); 6])],
            n_factor: 1.5,
            n_mechanism: 1.0,
            q_simple: None,
            clear_length: 6000.0,
            method,
        });
        for q0 in [
            None,
            Some(1000.0),
            None,
            Some(0.0),
            Some(f64::NAN),
            Some(f64::INFINITY),
            Some(-1.0),
        ] {
            ctx.seismic_qd.as_mut().unwrap().q_simple = q0;
            let outcome = RcDesign.check(&forces, &section, &material, &ctx);
            if q0.is_some_and(|q| q.is_finite() && q >= 0.0) {
                assert!(matches!(outcome, CheckOutcome::Checked(_)));
            } else {
                assert!(
                    matches!(outcome, CheckOutcome::Skipped { reason } if reason.contains("Q0"))
                );
            }
        }
    }
    ctx.seismic_qd.as_mut().unwrap().q_simple = Some(1000.0);
    for method in [QdMethod::Qd1, QdMethod::Min, QdMethod::Qd2] {
        ctx.seismic_qd.as_mut().unwrap().method = method;
        ctx.seismic_qd.as_mut().unwrap().long_at = vec![(0.0, [None; 6]), (0.0, [Some(0.0); 6])];
        assert!(matches!(RcDesign.check(&forces, &section, &material, &ctx),
            CheckOutcome::Skipped { reason } if reason.contains("重力参照")));
    }
    for missing_long in [vec![], vec![(0.5, [Some(0.0); 6])], vec![(0.0, [None; 6])]] {
        ctx.seismic_qd.as_mut().unwrap().long_at = missing_long;
        assert!(matches!(RcDesign.check(&forces, &section, &material, &ctx),
            CheckOutcome::Skipped { reason } if reason.contains("重力参照")));
        ctx.seismic_qd.as_mut().unwrap().long_at = vec![(0.0, [Some(0.0); 6])];
        assert!(matches!(
            RcDesign.check(&forces, &section, &material, &ctx),
            CheckOutcome::Checked(_)
        ));
    }
    ctx.seismic_qd.as_mut().unwrap().method = QdMethod::Qd2;
    ctx.seismic_qd.as_mut().unwrap().q_simple = None;
    assert!(matches!(
        RcDesign.check(&forces, &section, &material, &ctx),
        CheckOutcome::Checked(_)
    ));
    ctx.seismic_qd = None;
    ctx.term = crate::LoadTerm::Long;
    assert!(matches!(
        RcDesign.check(&forces, &section, &material, &ctx),
        CheckOutcome::Checked(_)
    ));
}

#[cfg(test)]
mod rc_gravity_contract_tests {
    use crate::member_design_check::*;
    use crate::rc::tests::{make_material, make_rebar_material, make_section, rc_beam_shape};
    use crate::{CheckOutcome, LoadTerm, QdMethod};
    use sepika_core::ids::{ElemId, NodeId};
    use sepika_core::ids::{MaterialId, SectionId};
    use sepika_core::model::Model;
    use sepika_core::model::{
        ElementData, ElementKind, EndCondition, ForceRegime, FrameSectionUse, LocalAxis, Node,
    };
    use sepika_element::frame::beam::MemberForces;
    use std::collections::HashMap;

    fn rc_girder_fixture() -> (Model, Vec<(ElemId, MemberForces)>) {
        use sepika_core::section_shape::{RebarSize, SectionShape, StandardRebar};

        let mut model = Model {
            nodes: [0.0, 6000.0]
                .into_iter()
                .enumerate()
                .map(|(i, x)| Node {
                    id: NodeId(i as u32),
                    coord: [x, 0.0, 0.0],
                    restraint: sepika_core::dof::Dof6Mask::FIXED,
                    mass: None,
                    story: None,
                    support_spring: None,
                })
                .collect(),
            materials: vec![
                make_material(24.0, "Fc24"),
                make_rebar_material("SD345", 345.0),
            ],
            ..Default::default()
        };
        let mut shape = rc_beam_shape(300.0, 600.0, 4, 19.0, 1, 40.0, 10.0, 100.0, 2);
        let SectionShape::RcBeamRect { rebar, .. } = &mut shape else {
            unreachable!();
        };
        rebar.main_dia = RebarSize::Standard(StandardRebar::D19);
        rebar.stirrup.dia = RebarSize::Standard(StandardRebar::D10);
        let mut section = make_section(shape);
        section.material = Some(MaterialId(0));
        section.rebar_material = Some(MaterialId(1));
        section.shear_rebar_material = Some(MaterialId(1));
        section.frame_use = Some(FrameSectionUse::Girder);
        model.sections.push(section);
        model.elements.push(ElementData {
            id: ElemId(0),
            kind: ElementKind::Beam,
            nodes: [NodeId(0), NodeId(1)].into_iter().collect(),
            section: Some(SectionId(0)),
            local_axis: LocalAxis {
                ref_vector: [0.0, 0.0, 1.0],
            },
            end_cond: [EndCondition::Fixed; 2],
            force_regime: ForceRegime::default(),
            rigid_zone: sepika_core::model::RigidZone {
                face_i: Some(0.0),
                face_j: Some(0.0),
                ..Default::default()
            },
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        });
        let forces = vec![(
            ElemId(0),
            MemberForces {
                at: [0.0, 0.5, 1.0]
                    .into_iter()
                    .map(|p| (p, [0.0, 20_000.0, 0.0, 0.0, 0.0, 30_000_000.0]))
                    .collect(),
            },
        )];
        (model, forces)
    }

    #[test]
    fn 柱端外形の異なる一般大梁は実柱面と内法中央で検定する() {
        use crate::design_position::{CheckPosition, CheckPositions};
        use sepika_core::section_shape::SectionShape;
        let (mut model, mut forces) = rc_girder_fixture();
        for id in [0, 1] {
            let mut base = model.nodes[id].clone();
            base.id = NodeId(id as u32 + 2);
            model.nodes.push(base);
            model.nodes[id].coord[2] = 3000.;
            let mut column = model.elements[0].clone();
            column.id = ElemId(id as u32 + 1);
            column.nodes = [NodeId(id as u32 + 2), NodeId(id as u32)]
                .into_iter()
                .collect();
            column.local_axis.ref_vector = [1., 0., 0.];
            column.section = Some(SectionId(1));
            model.elements.push(column);
            let mut shape = super::rc_column_rect_shape();
            if let SectionShape::RcColumnRect { b, d, .. } = &mut shape {
                *b = [400., 1000.][id];
                *d = *b;
            }
            let mut sec = shape.to_section(SectionId(id as u32 + 1), format!("C{id}"));
            sec.frame_use = Some(FrameSectionUse::Column);
            sec.material = Some(MaterialId(0));
            sec.rebar_material = Some(MaterialId(1));
            sec.shear_rebar_material = Some(MaterialId(1));
            model.sections.push(sec);
        }
        model.set_member_end_sections(ElemId(2), [None, Some(SectionId(2))]);
        let mut end = model.sections[0].clone();
        end.id = SectionId(3);
        model.sections.push(end);
        model.set_member_end_sections(ElemId(0), [Some(SectionId(3)), None]);
        let positions = CheckPositions::new(&model);
        let stations = [200. / 6000., 2850. / 6000., 5500. / 6000.];
        assert_eq!(
            stations.map(|xi| positions.classify(ElemId(0), xi)),
            [
                Some(CheckPosition::IEnd),
                Some(CheckPosition::Center),
                Some(CheckPosition::JEnd)
            ]
        );
        assert_eq!(positions.classify(ElemId(0), 0.5), None);
        assert_eq!(
            stations.map(|xi| positions.section_at(ElemId(0), xi).unwrap().id),
            [SectionId(3), SectionId(0), SectionId(0)]
        );
        for ((xi, _), station) in forces[0].1.at.iter_mut().zip(stations) {
            *xi = station;
        }
        let report = run_member_design_checks(&model, &forces, &[], &Default::default()).unwrap();
        let checked:Vec<_>=report.member_checks.iter().filter_map(|(id,xi,outcome)|{
            (*id==ElemId(0) && matches!(outcome,CheckOutcome::Checked(r) if r.components.iter().any(|c| c.kind==crate::CheckKind::Bending))).then_some(*xi)
        }).collect();
        assert_eq!(checked, stations, "{:?}", report.member_checks);
    }

    #[test]
    fn 柱の純引張許容軸力は各断面の主筋全本数に対応する() {
        use sepika_core::section_shape::{RebarSize, SectionShape, StandardRebar};
        let (mut model, mut forces) = rc_girder_fixture();
        model.nodes[1].coord = [0., 0., 3000.];
        model.elements[0].local_axis.ref_vector = [1., 0., 0.];
        model.sections.clear();
        for (id, count) in [(0, 4), (1, 3), (2, 5)] {
            let mut shape = super::rc_column_rect_shape();
            let SectionShape::RcColumnRect { rebar, .. } = &mut shape else {
                unreachable!()
            };
            rebar.x = vec![count];
            rebar.y = vec![count];
            rebar.main_dia = RebarSize::Standard(StandardRebar::D19);
            rebar.hoop.dia = RebarSize::Standard(StandardRebar::D10);
            let mut sec = shape.to_section(SectionId(id), format!("C{id}"));
            sec.frame_use = Some(FrameSectionUse::Column);
            sec.material = Some(MaterialId(0));
            sec.rebar_material = Some(MaterialId(1));
            sec.shear_rebar_material = Some(MaterialId(1));
            model.sections.push(sec);
        }
        model.set_member_end_sections(ElemId(0), [Some(SectionId(1)), Some(SectionId(2))]);
        for (_, force) in &mut forces[0].1.at {
            *force = [100000., 0., 0., 0., 0., 0.];
        }
        let report = run_member_design_checks(&model, &forces, &[], &Default::default()).unwrap();
        let mut limits = Vec::new();
        for (_, xi, outcome) in &report.member_checks {
            if let CheckOutcome::Checked(result) = outcome {
                for section in result.components.iter().filter_map(|c| c.section.as_ref()) {
                    if let crate::SectionComparison::RcAxial { allowable_n, .. } =
                        &section.comparison
                    {
                        limits.push((*xi, *allowable_n));
                    }
                }
            }
        }
        // D19の断面積286.5 mm²、長期215 N/mm²。隅筋を一度だけ含む8・12・16本。
        assert_eq!(
            limits,
            [(0., 492780.), (0.5, 739170.), (1., 985560.)],
            "{:?}",
            report.member_checks
        );
    }

    #[test]
    fn 梁の両端を別配筋にしたとき同一作用曲げの許容耐力が三断面で異なる() {
        let (mut model, forces) = rc_girder_fixture();
        for (id, count) in [(1, 2), (2, 3)] {
            let mut section = model.sections[0].clone();
            section.id = SectionId(id);
            let Some(sepika_core::section_shape::SectionShape::RcBeamRect { rebar, .. }) =
                section.shape.as_mut()
            else {
                unreachable!()
            };
            rebar.bottom = vec![count];
            model.sections.push(section);
        }
        model.set_member_end_sections(ElemId(0), [Some(SectionId(1)), Some(SectionId(2))]);
        let unavailable = run_member_design_checks(
            &model,
            &forces,
            &[],
            &crate::MemberDesignCheckOptions {
                rc_beam_checks: crate::RcBeamChecks {
                    average_only: true,
                    ..Default::default()
                },
                ..Default::default()
            },
        )
        .unwrap();
        assert!(unavailable.member_checks.iter().any(|(_,xi,row)|*xi==0.5 && matches!(row,CheckOutcome::Skipped{reason} if reason.contains("打切り筋の実長"))));
        model.set_rc_girder_cutoff_lengths(
            ElemId(0),
            [[None; 2], [None, Some(1600.)], [Some(1600.); 2]],
        );
        let report = run_member_design_checks(&model, &forces, &[], &Default::default()).unwrap();
        let limits: Vec<_> = report
            .member_checks
            .iter()
            .flat_map(|(_, xi, outcome)| {
                let CheckOutcome::Checked(result) = outcome else {
                    return vec![];
                };
                result
                    .components
                    .iter()
                    .filter_map(|component| {
                        if let crate::SectionComparison::RcBeamBending {
                            demand_nmm,
                            allowable_nmm: Some(limit),
                            ..
                        } = &component.section.as_ref()?.comparison
                        {
                            assert_eq!(*demand_nmm, 30_000_000.);
                            return Some((*xi, *limit));
                        }
                        None
                    })
                    .collect()
            })
            .collect();
        assert_eq!(
            limits.iter().map(|p| p.0).collect::<Vec<_>>(),
            [0., 0.5, 1.],
            "{:?}",
            report.member_checks
        );
        assert!(
            limits[0].1 < limits[2].1 && limits[2].1 < limits[1].1,
            "{limits:?}"
        );
        let [[top_i, bottom_i], [top_j, bottom_j]] =
            crate::rc::beam_end_yield_nmm(&model, &model.elements[0]).unwrap();
        assert_eq!(top_i, top_j);
        assert!((bottom_i / bottom_j - 2. / 3.).abs() < 1e-12);
    }

    #[test]
    fn attached_girder_yield_uses_registered_fy_independently_of_approved_limits() {
        use crate::rc::attached::{end_yield, AttachedSection, Strip};

        let (mut model, _) = rc_girder_fixture();
        let mut wall = AttachedSection::default();
        wall.strips.push(Strip {
            plane: 0,
            start_mm: 300.,
            end_mm: 600.,
            thickness_mm: 150.,
            longitudinal: Some(0.002),
            transverse: Some(0.002),
            long_ft: Some(195.),
            short_ft: Some(345.),
            shear_ft: Some(345.),
        });
        let moments = |model: &Model| end_yield(model, &model.sections[0], &wall, 0, 0.);
        let standard = moments(&model).unwrap();
        let main = &mut model.materials[1];
        main.name = "USD685B".into();
        main.approved_rebar.short_term_n_mm2 = Some(685.);
        main.fy = Some(345.);
        assert_eq!(moments(&model).unwrap(), standard);
        model.materials[1].fy = Some(685.);
        let registered = moments(&model).unwrap();
        assert!(registered[0] > standard[0] || registered[1] > standard[1]);
        model.materials[1].fy = None;
        assert!(moments(&model).is_err());
    }

    #[test]
    fn public_runner_rc_requested_gravity_never_falls_back_to_ordinary_check() {
        let (model, forces) = rc_girder_fixture();
        let complete = forces.clone();
        let absent = vec![(ElemId(99), complete[0].1.clone())];
        let empty = vec![];
        let q0 = HashMap::from([(ElemId(0), 0.0)]);
        for method in [QdMethod::Qd1, QdMethod::Min, QdMethod::Qd2] {
            for (long, expected_checked) in [
                (&empty, false),
                (&absent, false),
                (&complete, true),
                (&empty, false),
            ] {
                let report = run_member_design_checks(
                    &model,
                    &forces,
                    &[],
                    &MemberDesignCheckOptions {
                        term: LoadTerm::Short,
                        qd_method: method,
                        long_member_forces: Some(long),
                        q_simple_by_elem: (method != QdMethod::Qd2).then_some(&q0),
                        ..Default::default()
                    },
                )
                .unwrap();
                assert!(!report.member_checks.is_empty());
                for (_, _, outcome) in report.member_checks {
                    if expected_checked {
                        assert!(matches!(outcome, CheckOutcome::Checked(_)), "{outcome:?}");
                    } else {
                        assert!(
                            matches!(outcome, CheckOutcome::Skipped { reason } if reason.contains("重力参照"))
                        );
                    }
                }
            }
            let ordinary = run_member_design_checks(
                &model,
                &forces,
                &[],
                &MemberDesignCheckOptions {
                    term: LoadTerm::Short,
                    qd_method: method,
                    ..Default::default()
                },
            )
            .unwrap();
            assert!(!ordinary.member_checks.is_empty());
            assert!(ordinary
                .member_checks
                .iter()
                .all(|(_, _, outcome)| matches!(outcome, CheckOutcome::Checked(_))));
        }
    }
}

#[test]
fn concrete_shear_922_rc_beam_and_column_reject_old_passing_shear() {
    for (shape, mut ctx, q_n, expected_ratio) in [
        (
            rc_beam_shape(400.0, 700.0, 4, 20.0, 1, 40.0, 10.0, 100.0, 0),
            ctx_beam(LoadTerm::Long),
            329280.0,
            1.0068493150684932,
        ),
        (
            rc_rect_shape(400.0, 700.0, 8, 20.0, 1, 40.0, 10.0, 100.0, 0),
            ctx_column(LoadTerm::Long),
            246960.0,
            1.0068493150684932,
        ),
    ] {
        let section = make_section(shape);
        let mat = make_material(24.0, "Fc24");
        let forces = MemberForcesAt {
            pos: 0.0,
            n: Some(0.0),
            qy: Some(q_n),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(0.0),
        };
        for term in [LoadTerm::Long, LoadTerm::Short] {
            ctx.term = term;
            let result = RcDesign
                .check(&forces, &section, &mat, &ctx)
                .unwrap_checked();
            let shear = result
                .components
                .iter()
                .find(|c| c.kind == crate::CheckKind::Shear)
                .unwrap();
            assert!(
                (shear.ratio - expected_ratio).abs() < 1e-12,
                "{term:?}: {shear:?}"
            );
            assert!(!result.ok());
        }
    }
}
