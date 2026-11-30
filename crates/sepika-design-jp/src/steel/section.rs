//! 鉄骨の断面検定に用いる断面性能と横座屈。
//!
//! 横座屈を考慮した許容曲げ応力度 fb、
//! 解決を扱う。

use crate::material_strength::steel_ft;
use crate::{DesignCtx, LoadTerm};
use sepika_core::model::Section;
use sepika_core::section_shape::SectionShape;

/// 座屈区間の強軸モーメントから横座屈修正係数Cを返す。自動算定の上限は2.3。
/// 端部モーメントが未設定、または中央の絶対値が両端より大きい場合は1。
pub(crate) fn steel_lateral_buckling_c(ctx: &DesignCtx) -> f64 {
    let Some(m2_over_m1) = end_moment_ratio_m2_m1(ctx) else {
        return 1.0;
    };
    moment_ratio_c(m2_over_m1)
}

fn moment_ratio_c(ratio: f64) -> f64 {
    (1.75 + 1.05 * ratio + 0.3 * ratio * ratio).min(2.3)
}

pub(super) fn monotonic_bending_parameters([i, j]: [f64; 2]) -> Option<(f64, f64)> {
    if !i.is_finite() || !j.is_finite() {
        return None;
    }
    let max = i.abs().max(j.abs());
    let min = i.abs().min(j.abs());
    let magnitude = if max == 0.0 { 1.0 } else { min / max };
    let ratio = if i.is_sign_positive() != j.is_sign_positive() && min > 0.0 {
        magnitude
    } else {
        -magnitude
    };
    Some((moment_ratio_c(ratio), 0.6 + 0.3 * ratio))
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
    let (c, p_lambda_b) = match ctx.steel_beam_moment_diagram {
        SteelBeamMomentDiagram::Monotonic(ends) => monotonic_bending_parameters(ends)?,
        SteelBeamMomentDiagram::InteriorMaximum => (1.0, 0.3),
        _ => return None,
    };
    let direct_c = ctx
        .steel_attr
        .as_ref()
        .and_then(|a| a.c_direct)
        .filter(|&v| v > 1e-9);
    Some((direct_c.unwrap_or(c), p_lambda_b))
}

/// 端部強軸モーメントの絶対値が大きい方をM1、小さい方をM2とした比を返す。
/// 両端異符号なら正、同符号なら負。端部未設定・中央の絶対値が両端より大きい場合はNone。
/// 両端とも微小な場合は `Some(0.0)`。
fn end_moment_ratio_m2_m1(ctx: &DesignCtx) -> Option<f64> {
    let (m_i, m_j) = ctx.end_moments_z?;
    let abs_i = m_i.abs();
    let abs_j = m_j.abs();
    let m1 = abs_i.max(abs_j);
    let m2 = abs_i.min(abs_j);

    if let Some(mid) = ctx.mid_moment_z {
        if mid.abs() > m1 + 1e-9 {
            return None;
        }
    }
    if m1 <= 1e-9 {
        return Some(0.0);
    }
    let ratio_abs = m2 / m1;
    let double_curvature = m_i * m_j < 0.0;
    Some(if double_curvature {
        ratio_abs
    } else {
        -ratio_abs
    })
}

/// 有効なC直接入力を最優先し、自動算定の上限を適用せず返す。
/// 直接入力が無効または未設定なら、部分座屈区間は1、それ以外は端部モーメントから自動算定する。
pub(crate) fn steel_c_factor(ctx: &DesignCtx, lb_is_partial: bool) -> f64 {
    if let Some(c) = ctx.steel_attr.as_ref().and_then(|a| a.c_direct) {
        if c > 1e-9 {
            return c;
        }
    }
    if lb_is_partial {
        return 1.0;
    }
    steel_lateral_buckling_c(ctx)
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
    let pi2 = std::f64::consts::PI.powi(2);
    let pi4 = std::f64::consts::PI.powi(4);
    let me_sq = pi4 * e * iz * e * iw / lb.powi(4) + pi2 * e * iz * g * j / lb.powi(2);
    let me = (c * me_sq.max(0.0).sqrt()).max(1e-9);

    let lambda_b = (my / me).max(0.0).sqrt();
    let e_lambda_b = 1.0 / 0.6_f64.sqrt();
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

/// 2019年版の塑性限界細長比pλbを返す。端部比は両端異符号で正、同符号で負。
/// 部分座屈区間・端部モーメント未設定・中央の絶対値が両端より大きい場合は0.3。
/// 両端とも微小な場合は0.6。
pub(crate) fn steel_p_lambda_b(ctx: &DesignCtx, lb_is_partial: bool) -> f64 {
    if lb_is_partial {
        return 0.3;
    }
    let Some(m2_over_m1) = end_moment_ratio_m2_m1(ctx) else {
        return 0.3;
    };
    0.6 + 0.3 * m2_over_m1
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
    sec.iz * flange_centroid_distance_mm.powi(2) / 4.0
}

/// 横座屈長さ `[mm]` を、直接入力・等間隔横補剛・部材長の優先順で返す。
/// 直接入力tupleは始端・中央・終端の順。無次元位置posが0.25未満は始端、0.75未満は中央、それ以外は終端。
/// 直接入力も補剛本数もなければlength `[mm]` を用いる。
pub fn resolve_lb(
    pos: f64,
    length: f64,
    lb_direct: Option<(f64, f64, f64)>,
    brace_count: Option<u32>,
) -> f64 {
    if let Some((start, mid, end)) = lb_direct {
        return if pos < 0.25 {
            start
        } else if pos < 0.75 {
            mid
        } else {
            end
        };
    }
    if let Some(n) = brace_count {
        return length / (n as f64 + 1.0);
    }
    length
}
#[cfg(test)]
mod tests {
    use super::*;
    use sepika_core::ids::ElemId;
    use sepika_core::model::SteelDesignAttr;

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
        let c = steel_lateral_buckling_c(&ctx);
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
        let c = steel_lateral_buckling_c(&ctx);
        assert!((c - 1.0).abs() < 1e-9, "c={}", c);
    }

    /// 片端モーメントが 0（M2=0）の場合は M2/M1=0 なので C=1.75。
    #[test]
    fn test_c_factor_m2_zero_is_1_75() {
        let ctx = DesignCtx {
            end_moments_z: Some((100.0, 0.0)),
            ..Default::default()
        };
        let c = steel_lateral_buckling_c(&ctx);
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
        let c = steel_lateral_buckling_c(&ctx);
        assert!((c - 1.0).abs() < 1e-9, "c={}", c);
    }

    /// end_moments_z が None の場合は C=1.0。
    #[test]
    fn test_c_factor_none_end_moments_is_1_0() {
        let ctx = DesignCtx {
            end_moments_z: None,
            ..Default::default()
        };
        let c = steel_lateral_buckling_c(&ctx);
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
        let c_diff = steel_lateral_buckling_c(&ctx_diff);
        let c_same = steel_lateral_buckling_c(&ctx_same);
        assert!(
            c_diff > c_same,
            "異符号(複曲率)の方が C が大きいはず: c_diff={} c_same={}",
            c_diff,
            c_same
        );
    }

    /// c_direct（正値）があれば、自動算定結果や上限 2.3 を無視してその値を
    /// そのまま採用する（自動算定なら異符号端モーメントで C=2.3 になる状況
    /// でも、c_direct=1.5 が優先されること）。
    #[test]
    fn test_c_factor_direct_input_overrides_auto() {
        let ctx = DesignCtx {
            end_moments_z: Some((100.0, -100.0)),
            steel_attr: Some(SteelDesignAttr {
                elem: ElemId(0),
                lb_direct: None,
                lateral_brace_count: None,
                column_lateral_buckling_end_supports: None,
                lk_y_direct: None,
                lk_z_direct: None,
                c_direct: Some(1.5),
            }),
            ..Default::default()
        };
        let auto = steel_lateral_buckling_c(&ctx);
        assert!((auto - 2.3).abs() < 1e-9, "auto={auto}");
        assert_eq!(steel_c_factor(&ctx, false), 1.5);
        assert_eq!(steel_c_factor(&ctx, true), 1.5);
    }

    /// c_direct がない場合、部分区間（lb_is_partial=true。横補剛により座屈
    /// 区間が部材の部分区間となり区間端モーメント比が不明）では安全側の
    /// C=1.0 とする（自動算定なら異なる値になる状況でも 1.0 に落ちること）。
    #[test]
    fn test_c_factor_partial_lb_without_direct_is_1_0() {
        let ctx = DesignCtx {
            end_moments_z: Some((100.0, -100.0)),
            ..Default::default()
        };
        assert_eq!(steel_c_factor(&ctx, true), 1.0);
        let auto = steel_c_factor(&ctx, false);
        assert!((auto - 2.3).abs() < 1e-9, "auto={auto}");
    }

    /// c_direct ≤ 0 は無効な入力（未入力相当）として無視し、2./3. の規定へ
    /// フォールバックすること。
    #[test]
    fn test_c_factor_direct_non_positive_falls_back() {
        let ctx_zero = DesignCtx {
            steel_attr: Some(SteelDesignAttr {
                elem: ElemId(0),
                lb_direct: None,
                lateral_brace_count: None,
                column_lateral_buckling_end_supports: None,
                lk_y_direct: None,
                lk_z_direct: None,
                c_direct: Some(0.0),
            }),
            ..Default::default()
        };
        assert_eq!(steel_c_factor(&ctx_zero, true), 1.0);
        assert_eq!(steel_c_factor(&ctx_zero, false), 1.0);

        let ctx_neg = DesignCtx {
            steel_attr: Some(SteelDesignAttr {
                elem: ElemId(0),
                lb_direct: None,
                lateral_brace_count: None,
                column_lateral_buckling_end_supports: None,
                lk_y_direct: None,
                lk_z_direct: None,
                c_direct: Some(-1.5),
            }),
            ..Default::default()
        };
        assert_eq!(steel_c_factor(&ctx_neg, true), 1.0);
    }

    /// resolve_lb: 直接入力があれば位置に応じて始端/中央/終端を返す。
    #[test]
    fn test_resolve_lb_direct_input_priority() {
        let direct = Some((1000.0, 2000.0, 3000.0));
        assert_eq!(resolve_lb(0.0, 9000.0, direct, Some(2)), 1000.0);
        assert_eq!(resolve_lb(0.24, 9000.0, direct, Some(2)), 1000.0);
        assert_eq!(resolve_lb(0.25, 9000.0, direct, Some(2)), 2000.0);
        assert_eq!(resolve_lb(0.5, 9000.0, direct, Some(2)), 2000.0);
        assert_eq!(resolve_lb(0.74, 9000.0, direct, Some(2)), 2000.0);
        assert_eq!(resolve_lb(0.75, 9000.0, direct, Some(2)), 3000.0);
        assert_eq!(resolve_lb(1.0, 9000.0, direct, Some(2)), 3000.0);
    }

    /// resolve_lb: 直接入力がなく等間隔横補剛の本数があれば L/(n+1)。
    #[test]
    fn test_resolve_lb_brace_count_when_no_direct() {
        assert_eq!(resolve_lb(0.5, 9000.0, None, Some(2)), 3000.0);
        assert_eq!(resolve_lb(0.0, 9000.0, None, Some(2)), 3000.0);
    }

    /// resolve_lb: どちらもなければ部材長そのまま。
    #[test]
    fn test_resolve_lb_falls_back_to_length() {
        assert_eq!(resolve_lb(0.5, 9000.0, None, None), 9000.0);
    }
}
