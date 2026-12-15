//! 鉄骨の断面検定に用いる断面性能と横座屈。
//!
//! 横座屈を考慮した許容曲げ応力度 fb、
//! 解決を扱う。

use crate::material_strength::steel_ft;
use crate::{DesignCtx, LoadTerm};
use sepika_core::model::Section;
use sepika_core::section_shape::SectionShape;
use sepika_section::steel_buckling::{self, moment_coefficient, plastic_lateral_limit};

pub(super) mod effective_h;

fn bending_parameters(ratio: f64) -> (f64, f64) {
    (moment_coefficient(ratio), plastic_lateral_limit(ratio))
}

fn monotonic_bending_parameters(ends: [f64; 2]) -> Option<(f64, f64)> {
    if !ends.into_iter().all(f64::is_finite) {
        return None;
    }
    Some(
        steel_buckling::end_moment_ratio(ends)
            .map(bending_parameters)
            .unwrap_or((1.0, 0.3)),
    )
}

pub(crate) fn column_span_parameters(
    interior_maximum: bool,
    monotonic: bool,
    end_moments_nmm: [f64; 2],
) -> Option<(f64, f64)> {
    if interior_maximum {
        Some((1.0, 0.3))
    } else if monotonic {
        monotonic_bending_parameters(end_moments_nmm)
    } else {
        None
    }
}

pub(super) fn steel_beam_lateral_parameters(ctx: &DesignCtx) -> Option<(f64, f64)> {
    use super::SteelBeamMomentDiagram;
    match ctx.steel_beam_moment_diagram {
        SteelBeamMomentDiagram::Monotonic(ends) => monotonic_bending_parameters(ends),
        SteelBeamMomentDiagram::InteriorMaximum => Some((1.0, 0.3)),
        SteelBeamMomentDiagram::Unverified => None,
    }
}

pub(super) fn end_and_mid_parameters(ctx: &DesignCtx) -> (f64, f64) {
    let Some((i, j)) = ctx.end_moments_z else {
        return (1.0, 0.3);
    };
    let max = i.abs().max(j.abs());
    if ctx.mid_moment_z.is_some_and(|mid| mid.abs() > max + 1e-9) {
        return (1.0, 0.3);
    }
    if max <= 1e-9 {
        return bending_parameters(0.0);
    }
    bending_parameters(steel_buckling::end_moment_ratio([i, j]).unwrap_or(0.0))
}

/// 2019年版のH形鋼強軸の許容曲げ応力度 `[N/mm²]` を返す。
/// F・E・GはN/mm²、lbはmm、Iz・Jはmm⁴、Iwはmm⁶、Zはmm³、C・pλbは無次元。
/// 長期の上限はF/1.5、短期は長期の1.5倍で上限F。lbが0以下なら許容引張応力度を返す。
#[allow(clippy::too_many_arguments)]
pub fn steel_fb_h_asd2019(
    f: f64,
    term: LoadTerm,
    lb: f64,
    iz: f64,
    iw: f64,
    j: f64,
    e: f64,
    g: f64,
    z_strong: f64,
    c: f64,
    p_lambda_b: f64,
) -> f64 {
    if lb <= 1e-9 {
        return steel_ft(f, term);
    }
    let c = if c > 1e-9 { c } else { 1.0 };

    let my = f * z_strong;
    let me = steel_buckling::elastic_lateral_moment_nmm(lb, e * iz, g * j, e * iw, c).max(1e-9);

    let lambda_b = (my / me).max(0.0).sqrt();
    let e_lambda_b = steel_buckling::elastic_limit();
    let nu = 1.5 + (2.0 / 3.0) * (lambda_b / e_lambda_b).powi(2);

    let fb_long = if lambda_b <= p_lambda_b {
        f / nu
    } else if lambda_b <= e_lambda_b {
        let gap = (e_lambda_b - p_lambda_b).max(1e-9);
        (1.0 - 0.4 * (lambda_b - p_lambda_b) / gap) * f / nu
    } else {
        f / (2.17 * lambda_b.powi(2))
    };
    let cap_long = f / 1.5;
    let fb_long = fb_long.min(cap_long).max(0.0);

    match term {
        LoadTerm::Long => fb_long,
        LoadTerm::Short => (fb_long * 1.5).min(f),
    }
}

/// H形鋼の曲げねじり定数Iw `[mm⁶]` を返す。tfはmm。
pub(crate) fn steel_warping_constant(sec: &Section, tf: f64) -> f64 {
    let flange_centroid_distance_mm = match sec.shape {
        Some(SectionShape::SteelH {
            height,
            flange_thick,
            ..
        }) => height - flange_thick,
        _ => sec.depth - tf,
    };
    steel_buckling::warping_mm6(sec.iz, flange_centroid_distance_mm)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn verified_zero_diagram_and_zero_end_samples_keep_their_respective_limits() {
        assert_eq!(monotonic_bending_parameters([0.0, 0.0]), Some((1.0, 0.3)));
        let ctx = DesignCtx {
            end_moments_z: Some((0.0, 0.0)),
            ..Default::default()
        };
        assert_eq!(end_and_mid_parameters(&ctx), (1.75, 0.6));
    }

    #[test]
    fn symmetric_h_warping_uses_full_weak_axis_inertia_and_flange_centroid_distance() {
        for root_r in [None, Some(0.0), Some(13.0)] {
            let mut section = SectionShape::SteelH {
                height: 400.0,
                width: 200.0,
                web_thick: 8.0,
                flange_thick: 13.0,
                root_r,
            }
            .to_section(sepika_core::ids::SectionId(0), "H-400x200x8x13".into());
            section.iz = 17_400_000.0;
            section.property_basis.iz = sepika_core::model::PropertyBasis::Supplied;
            section.depth = 450.0;
            let iw_mm6 = steel_warping_constant(&section, 13.0);
            assert!((iw_mm6 - 651_495_150_000.0).abs() < 0.01, "{iw_mm6}");
        }
    }

    #[test]
    fn a_sharp_symmetric_h_uses_aij_torsion_in_the_lateral_buckling_allowable() {
        let section = SectionShape::SteelH {
            height: 600.0,
            width: 180.0,
            web_thick: 16.0,
            flange_thick: 18.0,
            root_r: None,
        }
        .to_section(sepika_core::ids::SectionId(0), "H-600x180x16x18".into());
        let fb_mpa = steel_fb_h_asd2019(
            235.0,
            LoadTerm::Long,
            6500.0,
            section.iz,
            steel_warping_constant(&section, 18.0),
            section.resolved_j().unwrap(),
            205_000.0,
            79_000.0,
            section.iy / 300.0,
            1.0,
            0.3,
        );
        assert!((fb_mpa - 68.886_921_214_189_61).abs() < 1e-9, "{fb_mpa}");
    }

    #[test]
    fn asd2019_fb_uses_the_unrounded_elastic_limit_in_both_load_terms() {
        // 独立計算で λb = 0.29、1.2905、1.2911 に対応する lb と許容値を求めた。
        for (lb_mm, long_mpa, short_mpa) in [
            (1_516.566_835_334, 153.230_223_521, 229.845_335_281),
            (7_037.978_070_644, 65.113_913_326, 97.670_869_989),
            (7_041.539_016_985, 64.966_334_840, 97.449_502_261),
        ] {
            for (term, expected_mpa) in [(LoadTerm::Long, long_mpa), (LoadTerm::Short, short_mpa)] {
                let actual_mpa = steel_fb_h_asd2019(
                    235.0, term, lb_mm, 1.0e7, 1.0e12, 1.0e5, 205_000.0, 79_000.0, 1.0e6, 1.0, 0.3,
                );
                assert!(
                    (actual_mpa - expected_mpa).abs() < 1e-8,
                    "lb={lb_mm} mm, {term:?}: fb={actual_mpa}, expected={expected_mpa}"
                );
            }
        }
    }

    #[test]
    fn asd2019_fb_at_the_elastic_limit_uses_the_inelastic_branch() {
        // 等号の数値照査用に Me=1、My=235/141 とし、λb²=1/0.6 となるようにした。
        let lb_mm = std::f64::consts::PI;
        for (term, expected_mpa) in [
            (LoadTerm::Long, 65.076_923_077),
            (LoadTerm::Short, 97.615_384_615),
        ] {
            let actual_mpa = steel_fb_h_asd2019(
                235.0,
                term,
                lb_mm,
                1.0,
                0.0,
                1.0,
                1.0,
                1.0,
                1.0 / 141.0,
                1.0,
                0.3,
            );
            assert!(
                (actual_mpa - expected_mpa).abs() < 1e-8,
                "{term:?}: fb={actual_mpa}"
            );
        }
    }

    #[test]
    fn test_asd2019_fixed_values_cover_elastic_inelastic_and_caps() {
        let f = 235.0;
        let iz = 1.0e7;
        let iw = 1.0e12;
        let j = 1.0e5;
        let e = 205_000.0;
        let g = 79_000.0;
        let z = 1.0e6;
        let c = 1.0;
        let p_lambda_b = 0.3;
        let fb_elastic = steel_fb_h_asd2019(
            f,
            LoadTerm::Long,
            20_000.0,
            iz,
            iw,
            j,
            e,
            g,
            z,
            c,
            p_lambda_b,
        );
        assert!((fb_elastic - 11.798015111900156).abs() < 1e-12);

        let fb_inelastic = steel_fb_h_asd2019(
            f,
            LoadTerm::Long,
            5_000.0,
            iz,
            iw,
            j,
            e,
            g,
            z,
            c,
            p_lambda_b,
        );
        assert!((fb_inelastic - 94.37818672317051).abs() < 1e-12);

        let fb_cap_long =
            steel_fb_h_asd2019(f, LoadTerm::Long, 0.0, iz, iw, j, e, g, z, c, p_lambda_b);
        let fb_cap_short =
            steel_fb_h_asd2019(f, LoadTerm::Short, 0.0, iz, iw, j, e, g, z, c, p_lambda_b);
        assert!((fb_cap_long - 156.66666666666666).abs() < 1e-9);
        assert!((fb_cap_short - 235.0).abs() < 1e-9);
    }

    /// 複曲率（端部モーメント異符号＝反曲点あり）・等モーメント逆向き相当
    /// （M2/M1=+1）で C=1.75+1.05+0.3=3.1 → 上限 2.3 にクランプされる。
    #[test]
    fn test_c_factor_double_curvature_equal_clamps_to_2_3() {
        let ctx = DesignCtx {
            end_moments_z: Some((100.0, -100.0)),
            ..Default::default()
        };
        let c = end_and_mid_parameters(&ctx).0;
        assert!((c - 2.3).abs() < 1e-9, "c={}", c);
    }

    /// 単曲率（端部モーメント同符号＝反曲点なし）・一様分布相当（M2/M1=-1）で
    /// C=1.75-1.05+0.3=1.0。
    #[test]
    fn test_c_factor_single_curvature_uniform_is_1_0() {
        let ctx = DesignCtx {
            end_moments_z: Some((100.0, 100.0)),
            ..Default::default()
        };
        let c = end_and_mid_parameters(&ctx).0;
        assert!((c - 1.0).abs() < 1e-9, "c={}", c);
    }

    /// 片端モーメントが 0（M2=0）の場合は M2/M1=0 なので C=1.75。
    #[test]
    fn test_c_factor_m2_zero_is_1_75() {
        let ctx = DesignCtx {
            end_moments_z: Some((100.0, 0.0)),
            ..Default::default()
        };
        let c = end_and_mid_parameters(&ctx).0;
        assert!((c - 1.75).abs() < 1e-9, "c={}", c);
    }

    /// 座屈区間中央の曲げが両端部より大きい場合は安全側 C=1.0。
    #[test]
    fn test_c_factor_mid_moment_dominant_is_1_0() {
        let ctx = DesignCtx {
            end_moments_z: Some((50.0, 50.0)),
            mid_moment_z: Some(200.0),
            ..Default::default()
        };
        let c = end_and_mid_parameters(&ctx).0;
        assert!((c - 1.0).abs() < 1e-9, "c={}", c);
    }

    /// end_moments_z が None の場合は C=1.0。
    #[test]
    fn test_c_factor_none_end_moments_is_1_0() {
        let ctx = DesignCtx {
            end_moments_z: None,
            ..Default::default()
        };
        let c = end_and_mid_parameters(&ctx).0;
        assert!((c - 1.0).abs() < 1e-9, "c={}", c);
    }

    /// 符号判定の検証: SEPIKA の内力（断面力）符号規約では mz(0)/mz(1) が
    /// 異符号なら複曲率扱い（C が大きくなる）、同符号なら単曲率扱い
    /// （C が小さくなる）。|M2/M1| が同じでも符号が異なれば C の値が変わる
    /// ことを確認する。
    #[test]
    fn test_c_factor_diff_sign_gt_same_sign_for_same_ratio() {
        let ctx_diff = DesignCtx {
            end_moments_z: Some((100.0, -30.0)),
            ..Default::default()
        };
        let ctx_same = DesignCtx {
            end_moments_z: Some((100.0, 30.0)),
            ..Default::default()
        };
        let c_diff = end_and_mid_parameters(&ctx_diff).0;
        let c_same = end_and_mid_parameters(&ctx_same).0;
        assert!(
            c_diff > c_same,
            "異符号(複曲率)の方が C が大きいはず: c_diff={} c_same={}",
            c_diff,
            c_same
        );
    }
}
