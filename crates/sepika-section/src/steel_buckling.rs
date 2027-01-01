//! H形鋼の横座屈。曲げ分布に対する各式の適用可否は呼出側で確認する。

/// 有限の両端曲げ [N·mm] から絶対値の大きい方を分母とする比を返す。
/// 複曲率を正とし、両端ともゼロなら比を定義できない。
pub fn end_moment_ratio([i, j]: [f64; 2]) -> Option<f64> {
    let (major, minor) = if i.abs() >= j.abs() { (i, j) } else { (j, i) };
    (major != 0.0).then_some(-minor / major)
}

/// 複曲率を正とする端部曲げモーメント比に対する修正係数。
pub fn moment_coefficient(kappa: f64) -> f64 {
    (1.75 + 1.05 * kappa + 0.3 * kappa.powi(2)).min(2.3)
}

/// 複曲率を正とする端部曲げモーメント比に対する塑性限界細長比。
pub fn plastic_lateral_limit(kappa: f64) -> f64 {
    0.6 + 0.3 * kappa
}

/// 弾性限界細長比。
pub fn elastic_limit() -> f64 {
    1.0 / 0.6_f64.sqrt()
}

/// 上下対称H形鋼の弱軸断面二次モーメント \[mm⁴\] とフランジ重心間距離 \[mm\] に対する曲げねじり定数 \[mm⁶\]。
pub fn warping_mm6(iz_mm4: f64, flange_spacing_mm: f64) -> f64 {
    iz_mm4 * flange_spacing_mm.powi(2) / 4.0
}

/// 弾性横座屈モーメント [N·mm]。補剛間長さ \[mm\]、弱軸曲げ剛性・ねじり剛性 [N·mm²]、
/// 曲げねじり剛性 [N·mm⁴] と正の修正係数を用いる。
pub fn elastic_lateral_moment_nmm(
    length_mm: f64,
    e_iz_nmm2: f64,
    g_j_nmm2: f64,
    e_iw_nmm4: f64,
    c: f64,
) -> f64 {
    let wave_number_sq = std::f64::consts::PI.powi(2) / length_mm.powi(2);
    c * (wave_number_sq * e_iz_nmm2).sqrt() * (g_j_nmm2 + wave_number_sq * e_iw_nmm4).sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn moment_gradient_uses_the_larger_magnitude_and_caps_double_curvature() {
        assert_eq!(end_moment_ratio([0.0, 0.0]), None);
        for (ends, ratio, c, p) in [
            ([1.0, 1.0], -1.0, 1.0, 0.3),
            ([0.0, 1.0], 0.0, 1.75, 0.6),
            ([1.0, -2.0], 0.5, 2.3, 0.75),
            ([-2.0, 1.0], 0.5, 2.3, 0.75),
            ([1.0, 2.0], -0.5, 1.3, 0.45),
        ] {
            let k = end_moment_ratio(ends).unwrap();
            assert_eq!(k, ratio);
            assert!((moment_coefficient(k) - c).abs() < 1e-12);
            assert!((plastic_lateral_limit(k) - p).abs() < 1e-12);
        }
    }
}
