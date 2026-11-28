use super::*;
use crate::steel::steel_f_value_prefix;
use sepika_core::ids::{MaterialId, SectionId};
use sepika_core::model::MaterialCategory;
use sepika_core::section_shape::concrete_young_modulus;
use sepika_core::units::ConcreteClass;

fn make_material(fc: f64, grade: &str) -> Material {
    Material {
        strength_factor: None,
        concrete_class: Default::default(),
        id: MaterialId(0),
        name: grade.to_string(),
        category: MaterialCategory::Concrete,
        young: concrete_young_modulus(fc),
        poisson: 0.3,
        density: 0.0,
        shear: None,
        fc: Some(fc),
        fy: None,
    }
}

fn make_material_no_fc(grade: &str) -> Material {
    Material {
        strength_factor: None,
        concrete_class: Default::default(),
        id: MaterialId(0),
        name: grade.to_string(),
        category: MaterialCategory::Steel,
        young: 205000.0,
        poisson: 0.3,
        density: 0.0,
        shear: None,
        fc: None,
        fy: None,
    }
}

fn make_section(shape: SectionShape) -> Section {
    shape.to_section(SectionId(0), "test".to_string())
}

fn zero_forces() -> MemberForcesAt {
    MemberForcesAt {
        pos: 0.0,
        n: 0.0,
        qy: 0.0,
        qz: 0.0,
        mx: 0.0,
        my: 0.0,
        mz: 0.0,
    }
}

fn ctx_column(term: LoadTerm) -> DesignCtx {
    DesignCtx {
        term,
        kind: crate::MemberKind::Column,
        steel_material: Some(make_material_no_fc("SN400B")),
        ..Default::default()
    }
}

fn cft_box_section(height: f64, width: f64, thick: f64) -> Section {
    make_section(SectionShape::CftBox {
        corner_r: Some(0.0),
        height,
        width,
        thick,
        horizontal_thick: thick,
    })
}

fn cft_pipe_section(outer_dia: f64, thick: f64) -> Section {
    make_section(SectionShape::CftPipe { outer_dia, thick })
}

#[test]
fn rounded_cft_calculates_allowable_and_all_qd_methods() {
    for (height, width) in [(400.0, 400.0), (500.0, 300.0)] {
        for r in [0.0, 8.0, 16.0, 40.0] {
            let shape = SectionShape::CftBox {
                height,
                width,
                thick: 16.0,
                horizontal_thick: 16.0,
                corner_r: Some(r),
            };
            let section = shape
                .input_section(SectionId(0), "test".into())
                .expect("J未算定でもCFT耐力検定用の幾何を入力できる");
            let mat = make_material(24.0, "Fc24");
            for method in [
                crate::QdMethod::Qd1,
                crate::QdMethod::Qd2,
                crate::QdMethod::Min,
            ] {
                let mut ctx = ctx_column(LoadTerm::Short);
                ctx.seismic_qd = Some(crate::SeismicQd {
                    long_at: vec![(0.0, [0.0; 6])],
                    n_factor: 1.5,
                    n_mechanism: 1.0,
                    q_simple: None,
                    clear_length: 3000.0,
                    method,
                });
                let outcome = CftDesign.check(&zero_forces(), &section, &mat, &ctx);
                assert!(matches!(outcome, CheckOutcome::Checked(_)), "{outcome:?}");
            }
            let outcome =
                CftDesign.check(&zero_forces(), &section, &mat, &ctx_column(LoadTerm::Long));
            assert!(matches!(outcome, CheckOutcome::Checked(_)));
            assert!(
                crate::ultimate::cft_mu_nm(&shape, 24.0, 235.0, 0.0, 3000.0, false).unwrap() > 0.0
            );
            {
                let mut forces = zero_forces();
                forces.mz = 1.0e6;
                let cr = CftDesign
                    .check(&forces, &section, &mat, &ctx_column(LoadTerm::Long))
                    .unwrap_checked();
                let expected_ma = shape.calc_iy() * 2.0 / height * steel_ft(235.0, LoadTerm::Long);
                assert!((cr.ratio() / (forces.mz / expected_ma) - 1.0).abs() < 1.0e-12);
            }
        }
    }
}

#[test]
fn test_cft_rect_cn_cm_closed_form() {
    // (xr, cN/(cb·cd·fc), cM/(cb·cd²·fc))。値は三角形応力分布の積分から
    // 独立に導出した定数。
    let cases = [
        (0.5, 0.25, 1.0 / 12.0),
        (1.0, 0.5, 1.0 / 12.0),
        (2.0, 0.75, 1.0 / 24.0),
    ];
    let (cb, cd, fc) = (400.0, 400.0, 8.0);
    for (xr, cn_ratio, cm_ratio) in cases {
        let (cn, cm) = cft_rect_cn_cm(cb, cd, fc, xr * cd);
        let expected_cn = cb * cd * fc * cn_ratio;
        let expected_cm = cb * cd * cd * fc * cm_ratio;
        assert!(
            (cn - expected_cn).abs() / expected_cn < 1e-9,
            "xr={xr}: cn={cn}, expected={expected_cn}"
        );
        assert!(
            (cm - expected_cm).abs() / expected_cm < 1e-9,
            "xr={xr}: cm={cm}, expected={expected_cm}"
        );
    }
}

#[test]
fn test_cft_rect_matches_numeric_integration() {
    let (cb, cd, fc) = (350.0, 500.0, 10.0);
    for &xr in &[0.3, 0.8, 1.0, 1.5, 3.0] {
        let xn = xr * cd;
        let (cn_closed, cm_closed) = cft_rect_cn_cm(cb, cd, fc, xn);
        let (cn_num, cm_num) = numeric_cn_cm(cd, fc, xn, |_| cb);
        assert!(
            (cn_closed - cn_num).abs() / cn_closed.max(1.0) < 5e-3,
            "xr={xr}: cn_closed={cn_closed}, cn_num={cn_num}"
        );
        assert!(
            (cm_closed - cm_num).abs() / cm_closed.max(1.0) < 5e-3,
            "xr={xr}: cm_closed={cm_closed}, cm_num={cm_num}"
        );
    }
}

#[test]
fn test_cft_circle_partial_compression_with_neutral_axis_at_center() {
    let pi = std::f64::consts::PI;
    let (axial_ratio, lever_ratio) = cft_circle_axial_ratio_and_lever(0.5);
    // 半円の断面一次モーメントと断面二次モーメントから求めた比。
    assert!((axial_ratio - 2.0 / (3.0 * pi)).abs() < 1e-14);
    assert!((lever_ratio - 3.0 * pi / 32.0).abs() < 1e-14);
}

#[test]
fn test_cft_box_n0_ma_equals_sm0() {
    let sec = cft_box_section(400.0, 300.0, 9.0);
    let mat = make_material(24.0, "SN400B");
    let ctx = ctx_column(LoadTerm::Long);
    let design = CftDesign;

    let forces = MemberForcesAt {
        mz: 1.0,
        ..zero_forces()
    };
    let r = design.check(&forces, &sec, &mat, &ctx).unwrap_checked();
    let ma_z = 1.0 / r.ratio();

    let (_sa, sz_z, _sz_y) = cft_box_steel_props(400.0, 300.0, 9.0);
    let f_value = steel_f_value_prefix("SN400B", 9.0).unwrap();
    let s_ft = steel_ft(f_value, LoadTerm::Long);
    let s_mo = sz_z * s_ft;
    assert!(
        (ma_z - s_mo).abs() / s_mo < 1e-6,
        "ma_z={ma_z}, s_mo={s_mo}"
    );
}

#[test]
fn test_cft_uses_steel_material_grade_for_f_value() {
    let sec = cft_box_section(400.0, 300.0, 16.0);
    let concrete = make_material(24.0, "Fc24");
    let mut ctx = ctx_column(LoadTerm::Long);
    ctx.steel_material = Some(make_material_no_fc("SN490B"));
    let result = CftDesign
        .check(
            &MemberForcesAt {
                mz: 1.0,
                ..zero_forces()
            },
            &sec,
            &concrete,
            &ctx,
        )
        .unwrap_checked();
    let (_, sz, _) = cft_box_steel_props(400.0, 300.0, 16.0);
    let expected = sz
        * steel_ft(
            steel_f_value_prefix("SN490B", 16.0).unwrap(),
            LoadTerm::Long,
        );
    assert!((1.0 / result.ratio() - expected).abs() / expected < 1e-9);
}

#[test]
fn test_cft_without_steel_material_is_unverifiable() {
    let sec = cft_box_section(400.0, 300.0, 9.0);
    let outcome = CftDesign.check(
        &zero_forces(),
        &sec,
        &make_material(24.0, "Fc24"),
        &DesignCtx::default(),
    );
    assert!(matches!(outcome, CheckOutcome::Skipped { reason } if reason.contains("鋼管材料")));
}

#[test]
fn test_cft_steel_f_requires_valid_direct_fy_or_known_grade() {
    let sec = cft_box_section(400.0, 300.0, 16.0);
    let concrete = make_material(24.0, "Fc24");
    let forces = zero_forces();

    for fy in [Some(0.0), Some(f64::NAN)] {
        let mut steel = make_material_no_fc("未知鋼種");
        steel.fy = fy;
        let mut ctx = ctx_column(LoadTerm::Long);
        ctx.steel_material = Some(steel);
        assert!(matches!(
            CftDesign.check(&forces, &sec, &concrete, &ctx),
            CheckOutcome::Skipped { reason } if reason.contains("鋼管材料")
        ));
    }

    let mut unknown = make_material_no_fc("未知鋼種");
    unknown.fy = Some(325.0);
    let mut ctx = ctx_column(LoadTerm::Long);
    ctx.steel_material = Some(unknown);
    assert!(matches!(
        CftDesign.check(&forces, &sec, &concrete, &ctx),
        CheckOutcome::Checked(_)
    ));
}

/// 断片が意図した component に配置されていることの確認
/// （AxialBending の detail に "cNc=" が含まれ、Shear の detail には
/// 含まれない。逆に Shear 固有の "sQAy=" は AxialBending に含まれない）。
#[test]
fn test_cft_box_detail_fragments_assigned_to_intended_components() {
    let sec = cft_box_section(400.0, 300.0, 9.0);
    let mat = make_material(24.0, "SN400B");
    let ctx = ctx_column(LoadTerm::Long);
    let design = CftDesign;

    let forces = MemberForcesAt {
        n: -500_000.0,
        mz: 1_000_000.0,
        qy: 20_000.0,
        ..zero_forces()
    };
    let r = design.check(&forces, &sec, &mat, &ctx).unwrap_checked();
    let axial_bending = r
        .components
        .iter()
        .find(|c| c.kind == crate::CheckKind::AxialBending)
        .expect("AxialBending component が存在するはず");
    let shear = r
        .components
        .iter()
        .find(|c| c.kind == crate::CheckKind::Shear)
        .expect("Shear component が存在するはず");
    assert!(axial_bending.detail.contains("cNc="));
    assert!(!shear.detail.contains("cNc="));
    assert!(shear.detail.contains("sQAy="));
    assert!(!axial_bending.detail.contains("sQAy="));
}

#[test]
fn test_cft_pipe_biaxial_smoke() {
    let sec = cft_pipe_section(400.0, 12.0);
    let mat = make_material(24.0, "STKR400");
    let ctx = ctx_column(LoadTerm::Short);
    let design = CftDesign;

    let forces = MemberForcesAt {
        pos: 0.0,
        n: -500_000.0,
        qy: 30_000.0,
        qz: 20_000.0,
        mx: 0.0,
        my: 8_000_000.0,
        mz: 15_000_000.0,
    };
    let r = design.check(&forces, &sec, &mat, &ctx).unwrap_checked();
    assert!(r.ratio().is_finite() && r.ratio() >= 0.0);
    assert!(r.basis.contains("円形"));

    assert_eq!(r.components.len(), 2);
    assert!(r
        .components
        .iter()
        .any(|c| c.kind == crate::CheckKind::AxialBending));
    assert!(r
        .components
        .iter()
        .any(|c| c.kind == crate::CheckKind::Shear));
}

/// 軽量コンクリート1種でも充填 CFT の許容圧縮応力度は普通コンクリートと同じ
/// ため、cNc は低減されず圧縮軸力超過時の検定比も一致する
/// （基準資料 表2.1.1-2 では 0.9 低減は許容せん断応力度のみ）。
#[test]
fn test_cft_box_lightweight_compression_matches_normal() {
    let sec = cft_box_section(400.0, 300.0, 9.0);
    let mut mat_n = make_material(24.0, "SN400B");
    mat_n.concrete_class = ConcreteClass::Normal;
    let mut mat_l = make_material(24.0, "SN400B");
    mat_l.concrete_class = ConcreteClass::Lightweight1;
    let ctx = ctx_column(LoadTerm::Long);
    let design = CftDesign;

    let forces = MemberForcesAt {
        n: -50_000_000.0,
        ..zero_forces()
    };
    let r_n = design.check(&forces, &sec, &mat_n, &ctx).unwrap_checked();
    let r_l = design.check(&forces, &sec, &mat_l, &ctx).unwrap_checked();
    assert!(
        (r_l.ratio() - r_n.ratio()).abs() < 1e-12,
        "軽量1種でも cNc は普通と同じはず: normal={}, light={}",
        r_n.ratio(),
        r_l.ratio()
    );
}

#[test]
fn test_cft_fc_missing_skip() {
    let sec = cft_box_section(400.0, 300.0, 9.0);
    let mat = make_material_no_fc("SN400B");
    let ctx = ctx_column(LoadTerm::Long);
    let design = CftDesign;
    let outcome = design.check(&zero_forces(), &sec, &mat, &ctx);
    match outcome {
        CheckOutcome::Skipped { reason } => assert!(reason.contains("Fc")),
        CheckOutcome::Checked(_) => panic!("Fc 未設定は検定不能(Skipped)のはず"),
    }
}

#[test]
fn test_cft_shape_mismatch_skip() {
    let sec = Section {
        frame_use: Some(sepika_core::model::FrameSectionUse::Column),
        id: SectionId(0),
        name: "no-shape".to_string(),
        area: 1.0,
        iy: 1.0,
        iz: 1.0,
        j: 1.0,
        depth: 400.0,
        width: 400.0,
        as_y: 0.0,
        as_z: 0.0,
        floor: None,
        panel_thickness: None,
        thickness: None,
        shape: None,
        material: Some(MaterialId(0)),
        rebar_material: None,
        shear_rebar_material: None,
        steel_material: None,
        property_basis: Default::default(),
    };
    let mat = make_material(24.0, "SN400B");
    let ctx = ctx_column(LoadTerm::Long);
    let design = CftDesign;
    let outcome = design.check(&zero_forces(), &sec, &mat, &ctx);
    match outcome {
        CheckOutcome::Skipped { reason } => assert!(reason.contains("断面形状不一致")),
        CheckOutcome::Checked(_) => panic!("断面形状不一致は検定不能(Skipped)のはず"),
    }
}

/// CFT 柱の設計用せん断力を QD2 = |QL| + n・|Q−QL| に置き換えると
/// （QL=0 のとき）せん断検定比が n 倍になることを確認する（method=Qd2）。
#[test]
fn test_cft_box_seismic_qd2_scales_shear_ratio_by_n() {
    use crate::{QdMethod, SeismicQd};

    let sec = cft_box_section(400.0, 300.0, 9.0);
    let mat = make_material(24.0, "SN400B");
    let design = CftDesign;

    let (_sa, _, _) = cft_box_steel_props(400.0, 300.0, 9.0);
    let f_value = steel_f_value_prefix("SN400B", 9.0).unwrap();
    let s_fs = steel_fs(f_value, LoadTerm::Short);
    let dw = 400.0 - 2.0 * 9.0;
    let s_aw = 2.0 * 9.0 * dw;
    let s_qa = s_aw * s_fs;

    let q_test = s_qa * 0.2;
    let forces = MemberForcesAt {
        qy: q_test,
        ..zero_forces()
    };

    let ctx_none = ctx_column(LoadTerm::Short);
    let r_none = design
        .check(&forces, &sec, &mat, &ctx_none)
        .unwrap_checked();

    let n_factor = 1.5;
    let ctx_qd = DesignCtx {
        term: LoadTerm::Short,
        kind: crate::MemberKind::Column,
        steel_material: Some(make_material_no_fc("SN400B")),
        seismic_qd: Some(SeismicQd {
            long_at: vec![(0.0, [0.0, 0.0, 0.0, 0.0, 0.0, 0.0])],
            n_factor,
            n_mechanism: 1.0,
            q_simple: None,
            clear_length: 4000.0,
            method: QdMethod::Qd2,
        }),
        ..Default::default()
    };
    let r_qd = design.check(&forces, &sec, &mat, &ctx_qd).unwrap_checked();

    assert!(
        (r_qd.ratio() - n_factor * r_none.ratio()).abs() / r_none.ratio() < 1e-6,
        "ratio_none={}, ratio_qd={}, n={}",
        r_none.ratio(),
        r_qd.ratio(),
        n_factor
    );
}

/// QD1 = ΣcMy/h′（cMy = N-M 相互作用の Mu(N)、ΣcMy=2·Mu）が QD2 より
/// 小さい場合、method=Min では QD1 が設計用せん断力として採用される。
#[test]
fn test_cft_box_seismic_qd1_governs_when_smaller() {
    use crate::{QdMethod, SeismicQd};

    let (height, width, thick) = (400.0, 300.0, 9.0);
    let sec = cft_box_section(height, width, thick);
    let mat = make_material(24.0, "SN400B");
    let design = CftDesign;

    let f_value = steel_f_value_prefix("SN400B", thick).unwrap();
    let s_fs = steel_fs(f_value, LoadTerm::Short);
    let s_aw = 2.0 * thick * (height - 2.0 * thick);
    let s_qa = s_aw * s_fs;

    let q_test = s_qa * 0.6;
    let forces = MemberForcesAt {
        qy: q_test,
        ..zero_forces()
    };

    let n_factor = 1.5;
    let h_clear = 4000.0;
    let length = 4000.0;
    let ctx_qd = DesignCtx {
        term: LoadTerm::Short,
        kind: crate::MemberKind::Column,
        steel_material: Some(make_material_no_fc("SN400B")),
        length,
        seismic_qd: Some(SeismicQd {
            long_at: vec![(0.0, [0.0, 0.0, 0.0, 0.0, 0.0, 0.0])],
            n_factor,
            n_mechanism: 1.0,
            q_simple: None,
            clear_length: h_clear,
            method: QdMethod::Min,
        }),
        ..Default::default()
    };
    let r_qd = design.check(&forces, &sec, &mat, &ctx_qd).unwrap_checked();

    // 期待値: QD1 = 2·Mu(N=0)/h′（強軸。qy に対応）。
    let shape = SectionShape::CftBox {
        corner_r: Some(0.0),
        height,
        width,
        thick,
        horizontal_thick: thick,
    };
    let mu = crate::ultimate::cft_mu_nm(&shape, 24.0, f_value, 0.0, length, false).unwrap();
    let qd1 = 2.0 * mu / h_clear;
    assert!(
        qd1 < n_factor * q_test,
        "前提: QD1({qd1}) < QD2({})",
        n_factor * q_test
    );
    let expected_ratio = qd1 / s_qa;
    assert!(
        (r_qd.ratio() - expected_ratio).abs() / expected_ratio < 1e-6,
        "ratio={}, expected={}",
        r_qd.ratio(),
        expected_ratio
    );
}

#[test]
fn square_long_case2_qd1_min_use_independent_moments_and_ignore_analysis_concrete_e() {
    let sec = cft_box_section(150.0, 150.0, 4.5);
    let mut mat = make_material(30.0, "Fc30");
    let forces = MemberForcesAt {
        n: -774319.9534426274,
        qy: 7500.0,
        qz: 7500.0,
        ..zero_forces()
    };
    let mut ctx = ctx_column(LoadTerm::Short);
    ctx.length = 2700.0;
    ctx.seismic_qd = Some(crate::SeismicQd {
        long_at: vec![(0.0, [0.0, 5000.0, 5000.0, 0.0, 0.0, 0.0])],
        n_factor: 1.5,
        n_mechanism: 1.0,
        q_simple: None,
        clear_length: 3000.0,
        method: crate::QdMethod::Qd1,
    });
    // 独立断面fixtureのMu=12313672.630184587 NmmからQD1=8209.115086789725 N。
    // QD2=8750 Nなので、この入力ではQD1が小さい。
    let s_qa = 1269.0 * steel_fs(235.0, LoadTerm::Short);
    for (method, expected_q) in [
        (crate::QdMethod::Qd1, 8209.115086789725),
        (crate::QdMethod::Min, 8209.115086789725),
        (crate::QdMethod::Qd2, 8750.0),
    ] {
        ctx.seismic_qd.as_mut().unwrap().method = method;
        for e in [1000.0, 30000.0, 100000.0] {
            mat.young = e;
            let r = CftDesign.check(&forces, &sec, &mat, &ctx).unwrap_checked();
            let shear = r
                .components
                .iter()
                .find(|c| c.kind == CheckKind::Shear)
                .unwrap();
            assert!((shear.ratio - expected_q / s_qa).abs() < 1e-12);
        }
    }
    ctx.seismic_qd.as_mut().unwrap().method = crate::QdMethod::Qd1;
    for (ly, lz) in [(2700.0, 3600.0), (3600.0, 2700.0)] {
        ctx.lk_y = Some(ly);
        ctx.lk_z = Some(lz);
        let forces = MemberForcesAt {
            n: -800000.0,
            ..forces
        };
        let r = CftDesign.check(&forces, &sec, &mat, &ctx).unwrap_checked();
        let shear = r
            .components
            .iter()
            .find(|c| c.kind == CheckKind::Shear)
            .unwrap();
        assert!((shear.ratio - (11042494.831563761 / 1500.0) / s_qa).abs() < 1e-12);
    }
    for (ly, lz) in [(2700.0, 4500.001), (4500.001, 2700.0)] {
        ctx.lk_y = Some(ly);
        ctx.lk_z = Some(lz);
        assert!(
            matches!(CftDesign.check(&forces, &sec, &mat, &ctx), CheckOutcome::Skipped { reason } if reason.contains("適用域外"))
        );
    }
}

#[test]
fn square_long_case2_compression_end_does_not_fall_back_from_qd1_or_min() {
    let sec = cft_box_section(150.0, 150.0, 4.5);
    let mat = make_material(30.0, "Fc30");
    let inp = crate::ultimate::CftAxialInput {
        circular: false,
        d_section: 150.0,
        c_area: 19881.0,
        s_area: 2619.0,
        c_inertia: 32937846.75,
        s_inertia: 9249653.25,
        fc: 30.0,
        fy: 235.0,
        s_young: 205000.0,
        lk: 2700.0,
    };
    let ncu = crate::ultimate::cft_axial_ultimate(&inp).ncu;
    for method in [crate::QdMethod::Qd1, crate::QdMethod::Min] {
        let mut ctx = ctx_column(LoadTerm::Short);
        ctx.length = 2700.0;
        ctx.seismic_qd = Some(crate::SeismicQd {
            long_at: vec![(0.0, [0.0; 6])],
            n_factor: 1.5,
            n_mechanism: 1.0,
            q_simple: None,
            clear_length: 3000.0,
            method,
        });
        for (n, reason) in [(ncu, "Mu=0"), (ncu + 1.0, "軸NG")] {
            let forces = MemberForcesAt {
                n: -n,
                qy: 7500.0,
                ..zero_forces()
            };
            let outcome = CftDesign.check(&forces, &sec, &mat, &ctx);
            assert!(
                matches!(&outcome, CheckOutcome::Skipped { reason:r } if r.contains(reason)),
                "N={n}, {outcome:?}"
            );
        }
    }
}

#[test]
fn circular_cft_qd1_and_min_require_interior_axial_demand_at_the_longer_length() {
    use crate::ultimate::{cft_axial_ultimate, CftAxialInput};
    use crate::{QdMethod, SeismicQd};

    let sec = cft_pipe_section(400.0, 16.0);
    let shape = sec.shape.as_ref().unwrap();
    let mat = make_material(30.0, "Fc30");
    let mut ctx = ctx_column(LoadTerm::Short);
    ctx.length = 3000.0;
    ctx.steel_material = Some(make_material_no_fc("SN490B"));
    ctx.seismic_qd = Some(SeismicQd {
        long_at: vec![(0.0, [0.0; 6])],
        n_factor: 1.5,
        n_mechanism: 1.0,
        q_simple: None,
        clear_length: 3000.0,
        method: QdMethod::Qd1,
    });
    let core = shape.try_cft_core_props().unwrap().unwrap();
    let axial = CftAxialInput {
        circular: true,
        d_section: 400.0,
        c_area: core.area,
        s_area: shape.try_calc_area().unwrap(),
        c_inertia: core.iy,
        s_inertia: shape.try_calc_iy().unwrap(),
        fc: 30.0,
        fy: 325.0,
        s_young: 205000.0,
        lk: 7200.0,
    };
    for (shorter, longer, compression_connection) in [
        (1000.0, 1600.0, "Mu=0"),
        (1600.0, 3600.0, "Mu=0"),
        (1600.0, 7200.0, "接続"),
    ] {
        let limits = cft_axial_ultimate(&CftAxialInput {
            lk: longer,
            ..axial
        });
        let tension_connection = if longer == 1600.0 { "接続" } else { "Mu=0" };
        for (ly, lz) in [(shorter, longer), (longer, shorter)] {
            ctx.lk_y = Some(ly);
            ctx.lk_z = Some(lz);
            for (n, expected_skip) in [
                (limits.ncu - 1.0, None),
                (limits.ncu, Some(compression_connection)),
                (limits.ncu + 1.0, Some("軸圧縮終局耐力")),
                (-limits.ntu + 1.0, None),
                (-limits.ntu, Some(tension_connection)),
                (-limits.ntu - 1.0, Some("軸引張終局耐力")),
            ] {
                let forces = MemberForcesAt {
                    n: -n,
                    qy: 200_000.0,
                    ..zero_forces()
                };
                for method in [QdMethod::Qd1, QdMethod::Min, QdMethod::Qd2] {
                    ctx.seismic_qd.as_mut().unwrap().method = method;
                    match (
                        CftDesign.check(&forces, &sec, &mat, &ctx),
                        expected_skip,
                        method,
                    ) {
                        (
                            CheckOutcome::Skipped { reason },
                            Some(message),
                            QdMethod::Qd1 | QdMethod::Min,
                        ) => {
                            assert!(reason.contains(message), "{reason}");
                        }
                        (CheckOutcome::Checked(result), _, QdMethod::Qd2) => {
                            let shear = result
                                .components
                                .iter()
                                .find(|c| c.kind == CheckKind::Shear)
                                .unwrap();
                            // QD2は300 kN。円環面積の半分に325/√3を乗じて許容せん断力を求める。
                            assert!((shear.ratio - 0.165_663_731).abs() < 1e-9);
                        }
                        (CheckOutcome::Checked(_), None, _) => {}
                        (outcome, _, _) => panic!("Lk={ly}/{lz}, N={n}, {method:?}: {outcome:?}"),
                    }
                }
            }
        }
    }
}

/// ctx.seismic_qd が None のときは CFT も解析せん断力の
/// ままとなる（回帰確認）。
#[test]
fn test_cft_box_seismic_qd_none_uses_raw_shear() {
    let sec = cft_box_section(400.0, 300.0, 9.0);
    let mat = make_material(24.0, "SN400B");
    let ctx = ctx_column(LoadTerm::Long);
    let design = CftDesign;

    let (_sa, _, _) = cft_box_steel_props(400.0, 300.0, 9.0);
    let f_value = steel_f_value_prefix("SN400B", 9.0).unwrap();
    let s_fs = steel_fs(f_value, LoadTerm::Long);
    let dw = 400.0 - 2.0 * 9.0;
    let s_aw = 2.0 * 9.0 * dw;
    let s_qa = s_aw * s_fs;

    let forces = MemberForcesAt {
        qy: s_qa * 0.4,
        ..zero_forces()
    };
    let r = design.check(&forces, &sec, &mat, &ctx).unwrap_checked();
    assert!((r.ratio() - 0.4).abs() < 1e-3, "ratio={}", r.ratio());
}

#[test]
fn sm520_out_of_range_cft_primary_and_direct_checks_keep_reason_for_every_fy() {
    let material = make_material(24.0, "Fc24");
    for name in ["SM520", "SM520B", "SM520C"] {
        for fy in [None, Some(177.0), Some(235.0), Some(335.0), Some(999.0)] {
            let mut ctx = ctx_column(LoadTerm::Long);
            let steel = ctx.steel_material.as_mut().unwrap();
            steel.name = name.into();
            steel.fy = fy;
            for sec in [
                cft_box_section(1000.0, 1000.0, 100.001),
                cft_pipe_section(1000.0, 100.001),
            ] {
                assert!(
                    matches!(CftDesign.check(&zero_forces(), &sec, &material, &ctx), CheckOutcome::Skipped { reason } if reason.contains("適用範囲"))
                );
            }
            let steel = ctx.steel_material.as_ref().unwrap();
            assert!(cft_box_check(
                &zero_forces(),
                steel,
                &ctx,
                &SectionShape::CftBox {
                    height: 1000.0,
                    width: 1000.0,
                    thick: 100.001,
                    horizontal_thick: 100.001,
                    corner_r: Some(0.0)
                },
                24.0,
                false,
                &mut None,
            )
            .unwrap_err()
            .contains("適用範囲"));
            assert!(cft_pipe_check(
                &zero_forces(),
                steel,
                &ctx,
                1000.0,
                100.001,
                24.0,
                false,
                &mut None
            )
            .unwrap_err()
            .contains("適用範囲"));
        }
    }
}

#[test]
fn sm520_cft_public_precheck_weight_and_ultimate_entries_reject_every_explicit_fy() {
    use sepika_core::dof::Dof6Mask;
    use sepika_core::ids::{ElemId, NodeId};
    use sepika_core::model::{
        ElementData, ElementKind, EndCondition, ForceRegime, FrameSectionUse, LocalAxis, Model,
        Node,
    };
    for name in ["SM520", "SM520B", "SM520C"] {
        for fy in [None, Some(177.0), Some(235.0), Some(335.0), Some(999.0)] {
            for shape in [
                SectionShape::CftBox {
                    height: 1000.0,
                    width: 1000.0,
                    thick: 100.001,
                    horizontal_thick: 100.001,
                    corner_r: Some(0.0),
                },
                SectionShape::CftPipe {
                    outer_dia: 1000.0,
                    thick: 100.001,
                },
            ] {
                let mut steel = make_material_no_fc(name);
                steel.id = MaterialId(1);
                steel.fy = fy;
                let mut sec = make_section(shape);
                sec.frame_use = Some(FrameSectionUse::Column);
                sec.material = Some(MaterialId(0));
                sec.steel_material = Some(MaterialId(1));
                let model = Model {
                    materials: vec![make_material(24.0, "Fc24"), steel],
                    sections: vec![sec],
                    nodes: [
                        ([0.0, 0.0, 0.0], Dof6Mask::FIXED),
                        ([0.0, 0.0, 3000.0], Dof6Mask::FREE),
                    ]
                    .into_iter()
                    .enumerate()
                    .map(|(i, (coord, restraint))| Node {
                        id: NodeId(i as u32),
                        coord,
                        restraint,
                        mass: None,
                        story: None,
                        support_spring: None,
                    })
                    .collect(),
                    elements: vec![ElementData {
                        id: ElemId(0),
                        kind: ElementKind::Beam,
                        nodes: smallvec::smallvec![NodeId(0), NodeId(1)],
                        section: Some(SectionId(0)),
                        local_axis: LocalAxis {
                            ref_vector: [1.0, 0.0, 0.0],
                        },
                        end_cond: [EndCondition::Fixed; 2],
                        force_regime: ForceRegime::default(),
                        rigid_zone: Default::default(),
                        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
                        plastic_zone: None,
                        spring: None,
                    }],
                    ..Default::default()
                };
                assert!(sepika_solver::statics::analysis::Analysis::prepare(&model)
                    .err()
                    .unwrap()
                    .to_string()
                    .contains("適用範囲"));
                assert!(sepika_load::story_gen::validate_cft_steel_materials(&model)
                    .unwrap_err()
                    .contains("適用範囲"));
                assert!(crate::ultimate::collect_cft_ultimate_checks(&model, &[])
                    .unwrap_err()
                    .contains("適用範囲"));
            }
        }
    }
}

#[test]
fn rounded_allowable_core_matches_rectangular_solution_and_printed_equations() {
    for (h, b) in [(368.0, 368.0), (568.0, 368.0), (368.0, 568.0)] {
        let core = RoundedRectangle::new(h, b, 0.0).unwrap();
        for ratio in [1e-4, 0.1, 0.25, 0.5, 0.75, 0.999999] {
            let n = b * h * 10.0 * ratio;
            let expected = cft_rect_ma(b, h, 10.0, n);
            assert!(
                (cft_rounded_ma(core, h, 10.0, n) - expected).abs() < 1e-8 * expected.max(1.0),
                "h={h},b={b},ratio={ratio},actual={},expected={expected}",
                cft_rounded_ma(core, h, 10.0, n)
            );
        }
    }
    let core = RoundedRectangle::new(368.0, 368.0, 24.0).unwrap();
    let ma = cft_rounded_ma(core, 368.0, 10.0, 181660.31800017736);
    assert!((ma - 27304207.159748003).abs() < 1e-5);
    let core = RoundedRectangle::new(568.0, 368.0, 24.0).unwrap();
    let p = core.properties();
    assert!((cft_rounded_ma(core, 568.0, 10.0, p.area * 5.0) - 10.0 * p.iy / 568.0).abs() < 1e-5);
    assert_eq!(cft_rounded_ma(core, 568.0, 10.0, p.area * 10.0), 0.0);
}

#[test]
fn rounded_allowable_bending_converges_at_radius_boundaries() {
    let ma = |h, b, r: f64| {
        let shape = SectionShape::CftBox {
            height: h,
            width: b,
            thick: 16.0,
            horizontal_thick: 16.0,
            corner_r: Some(r),
        };
        let p = shape.rounded_steel_properties().unwrap().unwrap();
        let core = RoundedRectangle::new(h - 32.0, b - 32.0, (r - 16.0).max(0.0)).unwrap();
        cft_axis_capacity(
            5e5,
            core.properties().area * 10.0,
            p.area,
            235.0,
            200.0,
            p.iy * 2.0 / h,
            |n| cft_rounded_ma(core, h - 32.0, 10.0, n),
        )
    };
    for (h, b) in [(400.0, 400.0), (600.0, 400.0), (400.0, 600.0)] {
        for boundary in [0.0, 16.0] {
            let at = ma(h, b, boundary);
            let mut previous = f64::INFINITY;
            for eps in [0.1_f64, 0.01, 0.001] {
                let error = (ma(h, b, (boundary - eps).max(0.0)) - at)
                    .abs()
                    .max((ma(h, b, boundary + eps) - at).abs());
                assert!(error < previous * 0.2);
                previous = error;
            }
            assert!(previous / at < 1e-5);
        }
    }
}

#[test]
fn rounded_cft_qd1_min_use_calculated_moment_on_the_same_axis() {
    use crate::{QdMethod, SeismicQd};

    let (height, width, thick) = (400.0, 300.0, 9.0);
    let sec = cft_box_section(height, width, thick)
        .with_surface_radius(Some(40.0))
        .unwrap();
    let mat = make_material(24.0, "SN400B");
    let design = CftDesign;

    let f_value = steel_f_value_prefix("SN400B", thick).unwrap();
    let s_fs = steel_fs(f_value, LoadTerm::Short);
    let s_aw = 2.0 * thick * (height - 2.0 * thick);
    let s_qa = s_aw * s_fs;

    let q_test = s_qa * 0.6;
    let forces = MemberForcesAt {
        qy: q_test,
        ..zero_forces()
    };

    let n_factor = 1.5;
    let h_clear = 4000.0;
    let length = 4000.0;
    let ctx_qd = DesignCtx {
        term: LoadTerm::Short,
        kind: crate::MemberKind::Column,
        steel_material: Some(make_material_no_fc("SN400B")),
        length,
        seismic_qd: Some(SeismicQd {
            long_at: vec![(0.0, [0.0, 0.0, 0.0, 0.0, 0.0, 0.0])],
            n_factor,
            n_mechanism: 1.0,
            q_simple: None,
            clear_length: h_clear,
            method: QdMethod::Min,
        }),
        ..Default::default()
    };
    let r_qd = design.check(&forces, &sec, &mat, &ctx_qd).unwrap_checked();

    // 期待値: QD1 = 2·Mu(N=0)/h′（強軸。qy に対応）。
    let shape = SectionShape::CftBox {
        corner_r: Some(40.0),
        height,
        width,
        thick,
        horizontal_thick: thick,
    };
    let mu = crate::ultimate::cft_mu_nm(&shape, 24.0, f_value, 0.0, length, false).unwrap();
    let qd1 = 2.0 * mu / h_clear;
    assert!(
        qd1 < n_factor * q_test,
        "前提: QD1({qd1}) < QD2({})",
        n_factor * q_test
    );
    let expected_ratio = qd1 / s_qa;
    assert!(
        (r_qd.ratio() - expected_ratio).abs() / expected_ratio < 1e-6,
        "ratio={}, expected={}",
        r_qd.ratio(),
        expected_ratio
    );
    let mut qd1_ctx = ctx_qd;
    qd1_ctx.seismic_qd.as_mut().unwrap().method = QdMethod::Qd1;
    let direct_qd1 = design.check(&forces, &sec, &mat, &qd1_ctx).unwrap_checked();
    let mu_weak = crate::ultimate::cft_mu_nm(&shape, 24.0, f_value, 0.0, length, true).unwrap();
    let s_qa_weak = 2.0 * thick * (width - 2.0 * thick) * s_fs;
    let expected_qd1 = expected_ratio.max((2.0 * mu_weak / h_clear) / s_qa_weak);
    assert!((direct_qd1.ratio() - expected_qd1).abs() / expected_qd1 < 1e-6);
}
