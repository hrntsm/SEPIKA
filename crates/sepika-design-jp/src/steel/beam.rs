//! 鉄骨造梁の許容応力度検定。
//!
//! 検定比には含まれない参考情報として、大梁の必要横補剛数とたわみ
//! （長期のみ）も併せて算定する。

use crate::material_strength::{steel_fs, steel_ft};
use crate::{CheckComponent, CheckKind, CheckResult, DesignCtx, LoadTerm, MemberForcesAt};
use sepika_core::model::{Material, Section};

use super::section::{
    effective_h::{resolved_lateral_buckling_j, EffectiveHSection},
    steel_beam_lateral_parameters, steel_fb_h_asd2019, steel_warping_constant,
};
use super::{
    nonzero, safe_denom, section_modulus, shape_of, shear_component, strong_axis_h_tension,
    strong_axis_tension_bending_ratios, ShapeCategory,
};

/// 鉄骨造梁の軸力・曲げと適用範囲内の独立せん断の検定比を返す。
#[allow(clippy::too_many_arguments)]
pub(crate) fn check_beam(
    forces: &MemberForcesAt,
    sec: &Section,
    mat: &Material,
    ctx: &DesignCtx,
    f: f64,
    fc_val: f64,
    incomplete: &mut Option<String>,
    effective: Option<&EffectiveHSection>,
) -> Result<CheckResult, String> {
    let n = forces.n.ok_or("断面力Nが欠落しています")?;
    let my = forces.my.ok_or("断面力MYが欠落しています")?;
    let mz = forces.mz.ok_or("断面力MZが欠落しています")?;
    let term = ctx.term;
    let h = sec.depth;
    let b = sec.width;
    let area = nonzero(sec.area);
    let (shape, tf, _) = shape_of(sec);

    let z_strong = nonzero(section_modulus(sec.iy, h / 2.0));
    let z_weak = nonzero(section_modulus(sec.iz, b / 2.0));

    let sigma_ax = n.abs() / area;
    let bending = super::BendingStresses::new(mz, my, z_strong, z_weak);
    let super::BendingStresses {
        strong: sigma_by,
        weak: sigma_bz,
        pipe: sigma_b_pipe,
    } = bending;

    let ft_val = steel_ft(f, term);
    let fs_val = steel_fs(f, term);

    let fb_weak = ft_val;
    let mut fb_label = "fb";
    let mut moment_parameters = None;
    let (fb_strong, lateral_length_mm) = match shape {
        ShapeCategory::H => {
            let lb = ctx.lb.unwrap_or(ctx.length);
            if !lb.is_finite() || lb < 0.0 {
                return Err("横座屈長さが負または非有限です".into());
            }
            let parameters = steel_beam_lateral_parameters(ctx);
            if (ctx.lb.is_some() || parameters.is_some()) && lb <= 1e-9 {
                return Err("補剛区間の横座屈長さが有限な正値でありません".into());
            }
            let stress = if let Some((c, p_lambda_b)) = parameters {
                moment_parameters = Some((c, p_lambda_b));
                let iz = sec.iz;
                let iw = steel_warping_constant(sec, tf);
                let j = resolved_lateral_buckling_j(sec, effective.is_some() && mz != 0.0)?;
                let e = mat.young;
                let g = mat.shear_modulus();
                steel_fb_h_asd2019(f, term, lb, iz, iw, j, e, g, z_strong, c, p_lambda_b)
            } else {
                if mz != 0.0 {
                    let reason =
                        "補剛区間の強軸曲げ分布を確認できず、横座屈を考慮した強軸曲げは未算定です";
                    *incomplete = crate::member_design_check::combine_incomplete_reasons(
                        incomplete.take(),
                        Some(reason),
                    );
                    fb_label = "fb上限";
                }
                ft_val
            };
            (stress, moment_parameters.is_some().then_some(lb))
        }
        _ => (ft_val, None),
    };

    let (ratio_my, ratio_mz) = bending.ratios(shape, fb_strong, fb_weak);
    let tension_with_strong_bending = strong_axis_h_tension(forces, sec);
    let (ratio_comb, axial_basis) = if n < 0.0 {
        let ratio = sigma_ax / safe_denom(fc_val) + ratio_my + ratio_mz;
        (ratio, "圧縮+曲げ: σc/fc(座屈考慮)+ΣσB/fb")
    } else if tension_with_strong_bending {
        (
            strong_axis_tension_bending_ratios(sigma_ax, sigma_by, ft_val, fb_strong).governing(),
            "引張+強軸曲げ: 式(6.3)・(6.4)",
        )
    } else {
        let ratio = match shape {
            ShapeCategory::Pipe => (sigma_ax + sigma_b_pipe) / safe_denom(ft_val),
            _ => (sigma_ax + sigma_by + sigma_bz) / safe_denom(ft_val),
        };
        (ratio, "引張+曲げ: (σt+ΣσB)/ft")
    };

    let term_label = match term {
        LoadTerm::Long => "長期",
        LoadTerm::Short => "短期",
    };
    let mut basis = format!(
        "鋼構造 梁: 軸力+二軸曲げ ({}, {}, fb=鋼構造許容応力度設計規準2019年版)",
        term_label, axial_basis
    );
    if n < 0.0 {
        basis.push_str("。許容圧縮応力度は");
        basis.push_str(ctx.steel_compression_method.label());
    }
    let axial_limit = if n < 0.0 {
        format!("fc={fc_val:.4} N/mm²")
    } else {
        format!("ft={ft_val:.4} N/mm²")
    };
    let mut bending_detail = format!(
        "σax={:.4} N/mm², σby={:.4} N/mm², σbz={:.4} N/mm², {axial_limit}, {fb_label}={:.4} N/mm², \
組合せ比={:.4}",
        sigma_ax, sigma_by, sigma_bz, fb_strong, ratio_comb
    );
    let effective_edges_mpa = effective.map(|e| e.bending_stresses_mpa(n, mz));
    let ratio = if let Some([compression, tension]) = effective_edges_mpa {
        let effective = effective.unwrap();
        let ratio = (compression / safe_denom(fb_strong)).max(tension / safe_denom(ft_val));
        bending_detail = format!(
            "{}。曲げ圧縮縁={compression:.4} N/mm², 曲げ引張縁={tension:.4} N/mm², {fb_label}={fb_strong:.4} N/mm², ft={ft_val:.4} N/mm², 曲げ検定比={ratio:.4}",
            effective.detail(n, mz),
        );
        ratio
    } else if tension_with_strong_bending {
        ratio_comb
    } else {
        bending_detail.push_str(&format!(", My比={ratio_my:.4}, Mz比={ratio_mz:.4}"));
        ratio_comb.max(ratio_my).max(ratio_mz)
    };
    if let Some(lb) = lateral_length_mm {
        bending_detail.push_str(&format!(", 採用横座屈長さ lb={lb} mm"));
    }
    if let Some((c, p_lambda_b)) = moment_parameters {
        bending_detail.push_str(&format!(", C={c:.4}, 塑性限界細長比={p_lambda_b:.4}"));
    }
    let mut components = vec![CheckComponent {
        section: crate::SectionCheck::at(
            forces,
            crate::SectionComparison::SteelInteraction {
                axial_mpa: sigma_ax,
                strong_mpa: sigma_by,
                weak_mpa: sigma_bz,
                compression_limit_mpa: (n < 0.0).then_some(fc_val),
                tension_limit_mpa: ft_val,
                strong_limit_mpa: Some(fb_strong),
                weak_limit_mpa: fb_weak,
                effective_edges_mpa,
            },
        ),
        kind: CheckKind::Bending,
        ratio,
        detail: bending_detail,
    }];
    components.extend(shear_component(forces, sec, ctx, fs_val));

    Ok(CheckResult {
        basis: if effective.is_some() {
            format!("{basis}。9.1(3)の有効断面による強軸曲げ")
        } else {
            basis
        },
        detail: super::lateral_bracing::UNCONFIRMED_DETAIL.to_string(),
        components,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::material_strength::steel_fc;
    use crate::steel::section::end_and_mid_parameters;
    use crate::steel::test_support::{h_section, mat, rect_section};
    use crate::steel::{SteelBeamMomentDiagram, SteelDesign};
    use crate::{DesignCheck, MemberKind};

    #[test]
    fn strong_axis_bending_with_tension_uses_both_edges_without_a_pure_bending_failure() {
        let sec = h_section(400.0, 200.0, 8.0, 13.0);
        let forces = MemberForcesAt {
            pos: 0.5,
            n: Some(163_840.0),
            qy: Some(0.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(223_907_465.6),
        };
        let ctx = DesignCtx {
            kind: MemberKind::Girder,
            steel_beam_moment_diagram: SteelBeamMomentDiagram::InteriorMaximum,
            term: LoadTerm::Short,
            length: 3000.0,
            ..Default::default()
        };
        let result = SteelDesign
            .check(&forces, &sec, &mat("SN400B"), &ctx)
            .unwrap_checked();
        assert!(result.ok(), "{result:?}");
        assert!(
            (result.ratio() - 0.914_893_617_021_276_6).abs() < 1e-12,
            "{result:?}"
        );
        let pure_bending = SteelDesign
            .check(
                &MemberForcesAt {
                    n: Some(0.0),
                    ..forces
                },
                &sec,
                &mat("SN400B"),
                &ctx,
            )
            .unwrap_checked();
        assert!(!pure_bending.ok(), "{pure_bending:?}");
    }

    /// Bending の detail に "組合せ比=" が含まれ、Shear の detail には
    /// 含まれない。逆に Shear 固有の "せん断比=" は Bending に含まれない。
    #[test]
    fn test_check_beam_detail_fragments_assigned_to_intended_components() {
        let sec = h_section(400.0, 200.0, 8.0, 13.0);
        let m = mat("SN400B");
        let forces = MemberForcesAt {
            pos: 0.0,
            n: Some(0.0),
            qy: Some(10_000.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(1.0e8),
        };
        let ctx = DesignCtx {
            kind: MemberKind::Girder,
            steel_beam_moment_diagram: SteelBeamMomentDiagram::InteriorMaximum,
            length: 4000.0,
            ..Default::default()
        };
        let result = SteelDesign.check(&forces, &sec, &m, &ctx).unwrap_checked();
        let bending = result
            .components
            .iter()
            .find(|c| c.kind == crate::CheckKind::Bending)
            .expect("Bending component が存在するはず");
        let shear = result
            .components
            .iter()
            .find(|c| c.kind == crate::CheckKind::Shear)
            .expect("Shear component が存在するはず");
        assert!(bending.detail.contains("組合せ比="));
        assert!(!shear.detail.contains("組合せ比="));
        assert!(shear.detail.contains("せん断比="));
        assert!(!bending.detail.contains("せん断比="));
    }

    /// 矩形断面の検算例（手計算照合）。
    /// 矩形 B=200, D=400 ⇒ Z=B·D²/6=5.3333e6 mm³, M=1e8 N·mm
    /// σ=18.75 N/mm², fb=F/1.5=156.6667 N/mm²（矩形は横座屈対象外＝fb=ft）,
    /// 検定比=0.1197（相対 1e-9）。
    #[test]
    fn test_beam_check_bending_rect_section_hand_calc() {
        let mut sec = rect_section(200.0, 400.0, "矩形200x400");
        sec.thickness = Some(20.0);
        let mat_v = mat("SN400");
        let forces = MemberForcesAt {
            pos: 0.5,
            n: Some(0.0),
            qy: Some(0.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(1e8),
        };
        let ctx = DesignCtx {
            term: LoadTerm::Long,
            kind: MemberKind::Girder,
            length: 0.0,
            ..Default::default()
        };
        let result = SteelDesign
            .check(&forces, &sec, &mat_v, &ctx)
            .unwrap_checked();

        let expected_sigma = 18.75;
        let expected_fb = 235.0 / 1.5;
        let expected_ratio = expected_sigma / expected_fb;
        assert!(
            (result.ratio() - expected_ratio).abs() < 1e-9,
            "ratio {} != {}",
            result.ratio(),
            expected_ratio
        );
        assert!(result.ok());
        assert!(crate::full_detail(&result).contains("18.7500"));
        assert_eq!(result.components.len(), 1);
        assert!(result
            .components
            .iter()
            .any(|c| c.kind == crate::CheckKind::Bending));
    }

    /// `Section.shape` がある場合は実寸の tw でウェブせん断面積を計算する
    /// （名前推定＋単一板厚近似ではなく、tw=10 が使われること）。
    #[test]
    fn test_beam_check_uses_shape_tw_for_web_shear() {
        let sec = h_section(400.0, 200.0, 10.0, 15.0);
        let mat_v = mat("SN400");
        let forces = MemberForcesAt {
            pos: 0.5,
            n: Some(0.0),
            qy: Some(100_000.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(0.0),
        };
        let ctx = DesignCtx {
            term: LoadTerm::Long,
            kind: MemberKind::Girder,
            length: 0.0,
            ..Default::default()
        };
        let result = SteelDesign
            .check(&forces, &sec, &mat_v, &ctx)
            .unwrap_checked();
        let ay = 10.0 * 400.0;
        let tau = 100_000.0 / ay;
        let fs = 235.0 / (1.5 * 3.0_f64.sqrt());
        let expected = tau / fs;
        assert!(
            (result.ratio() - expected).abs() < 1e-9,
            "ratio={} expected={}",
            result.ratio(),
            expected
        );
    }

    /// F 値の板厚区分は shape の最大板厚で判定する（tf=45 → 40mm 超区分）。
    #[test]
    fn test_f_value_bucket_uses_shape_max_thickness() {
        let sec = h_section(900.0, 400.0, 20.0, 45.0);
        let mat_v = mat("SN400");
        let forces = MemberForcesAt {
            pos: 0.5,
            n: Some(0.0),
            qy: Some(0.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(1e6),
        };
        let ctx = DesignCtx {
            term: LoadTerm::Long,
            kind: MemberKind::Girder,
            length: 1000.0,
            steel_beam_moment_diagram: SteelBeamMomentDiagram::Monotonic([1e6, 1e6]),
            ..Default::default()
        };
        let result = SteelDesign
            .check(&forces, &sec, &mat_v, &ctx)
            .unwrap_checked();
        // 40mm超のF=215が使われると、長期許容応力度は143.33 N/mm²以下となる。
        assert!(
            crate::full_detail(&result).contains("fb=143."),
            "detail should show fb from F=215: {}",
            crate::full_detail(&result)
        );
    }

    /// 圧縮軸力+二軸曲げ（H形）: σc/fc+σby/fb+σbz/ft を手計算照合する。
    #[test]
    fn test_beam_check_compression_biaxial_bending_hand_calc() {
        let mut sec = h_section(400.0, 200.0, 8.0, 13.0);
        sec.j = 356_762.666_666_666_7;
        sec.property_basis.j = sepika_core::model::PropertyBasis::Supplied;
        let mat_v = mat("SN400B");
        let forces = MemberForcesAt {
            pos: 0.5,
            n: Some(-200_000.0),
            qy: Some(0.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(5e6),
            mz: Some(8e7),
        };
        let ctx = DesignCtx {
            term: LoadTerm::Long,
            kind: MemberKind::Girder,
            steel_beam_moment_diagram: SteelBeamMomentDiagram::InteriorMaximum,
            length: 4000.0,
            lk_y: Some(4000.0),
            lk_z: Some(4000.0),
            ..Default::default()
        };
        let result = SteelDesign
            .check(&forces, &sec, &mat_v, &ctx)
            .unwrap_checked();

        let f = 235.0;
        let area = sec.area;
        let z_strong = sec.iy / (sec.depth / 2.0);
        let z_weak = sec.iz / (sec.width / 2.0);
        let sigma_c = 200_000.0 / area;
        let sigma_by = 8e7_f64 / z_strong;
        let sigma_bz = 5e6_f64 / z_weak;

        let i_min = (sec.iy.min(sec.iz) / area).sqrt();
        let lambda = 4000.0 / i_min;
        let fc = steel_fc(f, mat_v.young, lambda, LoadTerm::Long);
        let ft = steel_ft(f, LoadTerm::Long);
        // この圧縮・二軸曲げ入力では、座屈を反映したfc・fbにより組合せ式が支配する。
        let fb_strong = 112.370_663_594_579_03;
        let expected_comb = sigma_c / fc + sigma_by / fb_strong + sigma_bz / ft;
        assert!(
            (result.ratio() - expected_comb).abs() < 1e-9,
            "ratio={} expected_comb={}",
            result.ratio(),
            expected_comb
        );
    }

    /// 引張軸力+二軸曲げ: (σt+σby+σbz)/ft を手計算照合する。
    #[test]
    fn test_beam_check_tension_biaxial_bending_hand_calc() {
        let sec = h_section(400.0, 200.0, 8.0, 13.0);
        let mat_v = mat("SN400B");
        let forces = MemberForcesAt {
            pos: 0.5,
            n: Some(200_000.0),
            qy: Some(0.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(5e6),
            mz: Some(8e7),
        };
        let ctx = DesignCtx {
            term: LoadTerm::Long,
            kind: MemberKind::Girder,
            steel_beam_moment_diagram: SteelBeamMomentDiagram::InteriorMaximum,
            length: 4000.0,
            ..Default::default()
        };
        let result = SteelDesign
            .check(&forces, &sec, &mat_v, &ctx)
            .unwrap_checked();

        let f = 235.0;
        let area = sec.area;
        let z_strong = sec.iy / (sec.depth / 2.0);
        let z_weak = sec.iz / (sec.width / 2.0);
        let sigma_t = 200_000.0 / area;
        let sigma_by = 8e7_f64 / z_strong;
        let sigma_bz = 5e6_f64 / z_weak;
        let ft = steel_ft(f, LoadTerm::Long);
        let expected_comb = (sigma_t + sigma_by + sigma_bz) / ft;
        assert!(
            (result.ratio() - expected_comb).abs() < 1e-9,
            "ratio={} expected_comb={}",
            result.ratio(),
            expected_comb
        );
    }

    /// 円形鋼管の合成曲げ: mz 単独と mz/my 分配で検定比がほぼ一致する
    /// （σb=√(mz²+my²)/Z強軸に一本化されるため、合成モーメントの大きさが
    /// 同じであれば分配方法によらず一致するはず）。
    #[test]
    fn test_beam_check_pipe_combines_biaxial_bending() {
        let mut sec = rect_section(300.0, 300.0, "PIPE-300x12");
        sec.iz = sec.iy;
        sec.thickness = Some(12.0);
        let mat_v = mat("SN400");
        let forces_mz_only = MemberForcesAt {
            pos: 0.5,
            n: Some(-50_000.0),
            qy: Some(0.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(30e6),
        };
        let forces_split = MemberForcesAt {
            pos: 0.5,
            n: Some(-50_000.0),
            qy: Some(0.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(30e6 / std::f64::consts::SQRT_2),
            mz: Some(30e6 / std::f64::consts::SQRT_2),
        };
        let ctx = DesignCtx {
            term: LoadTerm::Long,
            kind: MemberKind::Girder,
            length: 3000.0,
            lk_y: Some(3000.0),
            lk_z: Some(3000.0),
            ..Default::default()
        };
        let r1 = SteelDesign
            .check(&forces_mz_only, &sec, &mat_v, &ctx)
            .unwrap_checked();
        let r2 = SteelDesign
            .check(&forces_split, &sec, &mat_v, &ctx)
            .unwrap_checked();
        assert!(
            (r1.ratio() - r2.ratio()).abs() < 1e-6,
            "pipe combined bending mismatch: {} vs {}",
            r1.ratio(),
            r2.ratio()
        );
    }

    #[test]
    fn test_beam_check_bending_uses_asd2019() {
        let sec = h_section(400.0, 200.0, 8.0, 13.0);
        let mat_v = mat("SN400B");
        let forces = MemberForcesAt {
            pos: 0.5,
            n: Some(0.0),
            qy: Some(0.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(5e7),
        };
        let ctx = DesignCtx {
            term: LoadTerm::Long,
            kind: MemberKind::Girder,
            steel_beam_moment_diagram: SteelBeamMomentDiagram::InteriorMaximum,
            length: 6000.0,
            ..Default::default()
        };
        let result = SteelDesign
            .check(&forces, &sec, &mat_v, &ctx)
            .unwrap_checked();

        let f = 235.0;
        let iz = sec.iz;
        let iw = steel_warping_constant(&sec, 13.0);
        let g = 79_000.0;
        let fb_expected = steel_fb_h_asd2019(
            f,
            LoadTerm::Long,
            6000.0,
            iz,
            iw,
            sec.j,
            mat_v.young,
            g,
            sec.iy / (sec.depth / 2.0),
            1.0,
            end_and_mid_parameters(&ctx).1,
        );
        assert!(
            crate::full_detail(&result).contains(&format!("fb={:.4}", fb_expected)),
            "detail={}",
            crate::full_detail(&result)
        );
    }

    /// AIJ-ASD19 fb: λb ≤ pλb（横座屈長さが短い）では fb=F/ν（全塑性域）。
    #[test]
    fn test_beam_check_fb_basis_asd2019_plastic_region() {
        let sec = h_section(400.0, 200.0, 8.0, 13.0);
        let mat_v = mat("SN400B");
        let forces = MemberForcesAt {
            pos: 0.5,
            n: Some(0.0),
            qy: Some(0.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(5e7),
        };
        let ctx = DesignCtx {
            term: LoadTerm::Long,
            kind: MemberKind::Girder,
            steel_beam_moment_diagram: SteelBeamMomentDiagram::InteriorMaximum,
            length: 300.0,
            ..Default::default()
        };
        let result = SteelDesign
            .check(&forces, &sec, &mat_v, &ctx)
            .unwrap_checked();

        let f = 235.0;
        let z_strong = sec.iy / (sec.depth / 2.0);
        let iw = steel_warping_constant(&sec, 13.0);
        let e = mat_v.young;
        let g = 79_000.0;
        let p_lambda_b = end_and_mid_parameters(&ctx).1;
        let lb = 300.0_f64;

        let my = f * z_strong;
        let pi2 = std::f64::consts::PI.powi(2);
        let pi4 = std::f64::consts::PI.powi(4);
        let me = (pi4 * e * sec.iz * e * iw / lb.powi(4)
            + pi2 * e * sec.iz * g * sec.j / lb.powi(2))
        .sqrt();
        let lambda_b = (my / me).sqrt();
        assert!(
            lambda_b <= p_lambda_b,
            "lambda_b={} p_lambda_b={} 全塑性域前提",
            lambda_b,
            p_lambda_b
        );
        let e_lambda_b = 1.0 / 0.6_f64.sqrt();
        let nu = 1.5 + (2.0 / 3.0) * (lambda_b / e_lambda_b).powi(2);
        let expected = f / nu;

        let fb_expected = steel_fb_h_asd2019(
            f,
            LoadTerm::Long,
            lb,
            sec.iz,
            iw,
            sec.j,
            e,
            g,
            z_strong,
            1.0,
            p_lambda_b,
        );
        assert!(
            (fb_expected - expected).abs() < 1e-6,
            "fb_expected={} expected={}",
            fb_expected,
            expected
        );
        assert!(
            crate::full_detail(&result).contains(&format!("fb={:.4}", fb_expected)),
            "detail={}",
            crate::full_detail(&result)
        );
    }

    #[test]
    fn beam_uses_confirmed_interval_length_and_internal_maximum() {
        let sec = h_section(400.0, 200.0, 8.0, 13.0);
        let mat_v = mat("SN400B");
        let forces = MemberForcesAt {
            pos: 0.5,
            n: Some(0.0),
            qy: Some(0.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(5e7),
        };
        let ctx = DesignCtx {
            term: LoadTerm::Long,
            kind: MemberKind::Girder,
            length: 6000.0,
            end_moments_z: Some((100.0, -100.0)),
            lb: Some(3000.0),
            steel_beam_moment_diagram: SteelBeamMomentDiagram::InteriorMaximum,
            ..Default::default()
        };
        let result = SteelDesign
            .check(&forces, &sec, &mat_v, &ctx)
            .unwrap_checked();
        let iw = steel_warping_constant(&sec, 13.0);
        let e = mat_v.young;
        let g = 79_000.0;
        let fb_expected = steel_fb_h_asd2019(
            235.0,
            LoadTerm::Long,
            3000.0,
            sec.iz,
            iw,
            sec.j,
            e,
            g,
            sec.iy / (sec.depth / 2.0),
            1.0,
            0.3,
        );
        assert!(
            crate::full_detail(&result).contains(&format!("fb={fb_expected:.4}")),
            "detail={}",
            crate::full_detail(&result)
        );
    }

    /// AIJ-ASD19 fb: eλb < λb（横座屈長さが長い）では弾性域式 fb=F/(2.17λb²)。
    #[test]
    fn test_beam_check_fb_basis_asd2019_elastic_region() {
        let f = 235.0;
        let sec = h_section(400.0, 200.0, 8.0, 13.0);
        let mat_v = mat("SN400B");
        let z_strong = sec.iy / (sec.depth / 2.0);
        let iw = steel_warping_constant(&sec, 13.0);
        let g = 79_000.0;
        let ctx = DesignCtx {
            term: LoadTerm::Long,
            kind: MemberKind::Girder,
            length: 20_000.0,
            ..Default::default()
        };
        let p_lambda_b = end_and_mid_parameters(&ctx).1;
        let lb = 20_000.0;
        let fb = steel_fb_h_asd2019(
            f,
            LoadTerm::Long,
            lb,
            sec.iz,
            iw,
            sec.j,
            mat_v.young,
            g,
            z_strong,
            1.0,
            p_lambda_b,
        );

        let my = f * z_strong;
        let e = mat_v.young;
        let pi2 = std::f64::consts::PI.powi(2);
        let pi4 = std::f64::consts::PI.powi(4);
        let me = (pi4 * e * sec.iz * e * iw / lb.powi(4)
            + pi2 * e * sec.iz * g * sec.j / lb.powi(2))
        .sqrt();
        let lambda_b = (my / me).sqrt();
        let e_lambda_b = 1.0 / 0.6_f64.sqrt();
        assert!(lambda_b > e_lambda_b, "lambda_b={} 弾性域前提", lambda_b);
        let expected = f / (2.17 * lambda_b * lambda_b);
        assert!(
            (fb - expected).abs() < 1e-6,
            "fb={} expected={}",
            fb,
            expected
        );
    }

    #[test]
    fn beam_peak_at_any_interior_section_sets_the_interior_maximum_coefficients() {
        let ctx = DesignCtx {
            steel_beam_moment_diagram: SteelBeamMomentDiagram::InteriorMaximum,
            ..Default::default()
        };
        assert_eq!(steel_beam_lateral_parameters(&ctx), Some((1.0, 0.3)));
    }

    /// 単曲率・等曲げ（M2/M1=−1）→ pλb=0.6−0.3=0.3。
    #[test]
    fn test_p_lambda_b_single_curvature_uniform_is_0_3() {
        let ctx = DesignCtx {
            end_moments_z: Some((100.0, 100.0)),
            ..Default::default()
        };
        let p = end_and_mid_parameters(&ctx).1;
        assert!((p - 0.3).abs() < 1e-9, "p={}", p);
    }

    /// 複曲率・等曲げ（M2/M1=+1）→ pλb=0.6+0.3=0.9。
    #[test]
    fn test_p_lambda_b_double_curvature_uniform_is_0_9() {
        let ctx = DesignCtx {
            end_moments_z: Some((100.0, -100.0)),
            ..Default::default()
        };
        let p = end_and_mid_parameters(&ctx).1;
        assert!((p - 0.9).abs() < 1e-9, "p={}", p);
    }

    #[test]
    fn end_and_center_samples_alone_do_not_verify_beam_coefficients() {
        let ctx = DesignCtx {
            end_moments_z: Some((100.0, -100.0)),
            mid_moment_z: Some(0.0),
            ..Default::default()
        };
        assert_eq!(steel_beam_lateral_parameters(&ctx), None);
    }

    /// 梁検定 detail 末尾に必要横補剛数が出力されることを確認する。
    #[test]
    fn test_beam_check_without_model_reports_unconfirmed_reference() {
        let sec = h_section(400.0, 200.0, 10.0, 15.0);
        let mat_v = mat("SN400");
        let forces = MemberForcesAt {
            pos: 0.5,
            n: Some(0.0),
            qy: Some(0.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(1e7),
        };
        let ctx = DesignCtx {
            term: LoadTerm::Long,
            kind: MemberKind::Girder,
            steel_beam_moment_diagram: SteelBeamMomentDiagram::InteriorMaximum,
            length: 9000.0,
            ..Default::default()
        };
        let result = SteelDesign
            .check(&forces, &sec, &mat_v, &ctx)
            .unwrap_checked();
        assert!(
            crate::full_detail(&result).contains("柱間全長・端条件未確認"),
            "detail={}",
            crate::full_detail(&result)
        );
    }
}
