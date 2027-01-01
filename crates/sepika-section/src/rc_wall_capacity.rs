//! RC壁の終局せん断耐力と開口低減率。

use sepika_core::model::{wall_opening_ratio_r0, RcWallShearMethod};
use sepika_material::newrc::N_PER_MM2_PER_KGF_PER_CM2;

/// 無開口壁のせん断ひび割れ強度 `[N]`。Fc [N/mm²]、実壁厚・柱心距離 `[mm]`。
pub fn wall_shear_crack(fc: f64, thickness_mm: f64, wall_length_mm: f64) -> Result<f64, String> {
    if [fc, thickness_mm, wall_length_mm]
        .iter()
        .any(|v| !v.is_finite() || *v <= 0.0)
    {
        return Err("Qc用のFc・実壁厚・柱心距離は有限の正値が必要です".into());
    }
    if fc > 360.0 * N_PER_MM2_PER_KGF_PER_CM2 {
        return Err("Qcの算定はFcが360 kgf/cm²（約35.3 N/mm²）以下の範囲です".into());
    }
    let tau_cr = (fc / 20.0).min(1.5 * (5.0 * N_PER_MM2_PER_KGF_PER_CM2 + fc / 100.0));
    let crack_n = tau_cr * thickness_mm * wall_length_mm;
    if !crack_n.is_finite() || crack_n <= 0.0 {
        return Err("Qc用壁板面積・ひび割れ耐力を有限の正値として算定できません".into());
    }
    Ok(crack_n)
}

/// 両側柱付き壁の全長 D と等価壁厚 te \[mm\]。面積は断面の重複控除後の物理面積 \[mm²\]。
pub fn wall_shear_dimensions_mm(
    length_mm: f64,
    column_depths_mm: [f64; 2],
    area_mm2: f64,
    thickness_mm: f64,
) -> (f64, f64) {
    let d_mm = length_mm + column_depths_mm.iter().sum::<f64>() / 2.0;
    (d_mm, (area_mm2 / d_mm).min(1.5 * thickness_mm))
}

/// 壁の終局せん断耐力に用いるせん断スパン比を 1〜3 に制限します。
///
/// 呼出側は有限な非負値を渡します。負値・非有限値の適用可否は
/// [`wall_shear_ultimate`] が検査します。
pub fn wall_shear_span_ratio(ratio: f64) -> f64 {
    ratio.clamp(1.0, 3.0)
}

/// 壁脚断面の平均圧縮応力度の適用範囲 [N/mm²]。圧縮を正とします。
pub fn wall_compression_range_mpa(fc_mpa: f64) -> std::ops::RangeInclusive<f64> {
    0.0..=0.4 * fc_mpa
}

/// 終局割線剛性比の適用範囲にある壁高さ・壁長 \[mm\] かを返す。
pub fn wall_shear_beta_s_geometry_supported(height_mm: f64, length_mm: f64) -> bool {
    height_mm > 0.0 && length_mm > 0.0 && (0.33..=1.63).contains(&(height_mm / length_mm))
}

/// 無開口壁の終局割線剛性比。Fc・横筋強度 [N/mm²]、横筋比は実壁厚基準。
pub fn wall_shear_beta_s(fc: f64, sigma_wh: f64, pwh_ratio: f64) -> Result<f64, String> {
    if !fc.is_finite()
        || !(170.0 * N_PER_MM2_PER_KGF_PER_CM2..=280.0 * N_PER_MM2_PER_KGF_PER_CM2).contains(&fc)
    {
        return Err("Fc が剛性低下率の原研究範囲（170〜280 kgf/cm²）外です".into());
    }
    if !sigma_wh.is_finite() || sigma_wh <= 0.0 {
        return Err("横筋の降伏強度 fy は有限の正値が必要です".into());
    }
    if !pwh_ratio.is_finite() || !(0.0..=0.015).contains(&pwh_ratio) {
        return Err("横筋比 pwh_ratio は有限かつ 0〜0.015 が必要です".into());
    }
    let beta = 0.46 * pwh_ratio * sigma_wh / fc + 0.14;
    if !(0.0..1.0).contains(&beta) {
        return Err("横筋による剛性低下率が 0〜1 の適用域を満たしません".into());
    }
    Ok(beta)
}

/// 両側柱付き耐震壁の終局せん断強度算定の入力（SI 系: 長さ `[mm]`・面積 `[mm²]`・応力 [N/mm²]）。
#[derive(Clone, Copy, Debug)]
pub struct RcWallShearInput {
    /// 採用する終局せん断耐力の算定方式。
    pub method: RcWallShearMethod,
    /// コンクリート設計基準強度 Fc [N/mm²]。
    pub fc: f64,
    /// 等価壁厚 te `[mm]`（I 形断面を等価長方形に置換した幅。壁厚 t の 1.5 倍以下）。
    pub te: f64,
    /// 壁厚 t `[mm]`（pwh = Pwh·t/te の換算に用いる）。
    pub t: f64,
    /// 付帯柱を含めた耐震壁の全長 D `[mm]`。
    pub d_wall: f64,
    /// 圧縮側柱のせい Dc `[mm]`（有効せい d = D − Dc/2）。有限の正値が必須。
    pub dc_compression: f64,
    /// 引張側柱の主筋断面積 at `[mm²]`（pte = 100·at/(te·d) の分子）。
    pub tension_column_at: f64,
    /// 水平せん断補強筋（横筋）の材料強度 σwh [N/mm²]。
    pub sigma_wh: f64,
    /// 実壁厚基準の横筋比 Pwh（小数）。
    pub pwh_ratio: f64,
    /// 壁板の実壁厚基準の鉛直せん断補強筋比（小数）。
    pub pwv_ratio: f64,
    /// 全断面積に対する平均軸方向応力度 σ0 = N/A [N/mm²]（圧縮正）。
    pub sigma_0: f64,
    /// せん断スパン比 M/(Q·D)。耐力式は有限な非負値（0を含む）を1.0〜3.0に制限する。
    /// 負値・非有限値は拒否する。
    pub shear_span_ratio: f64,
    /// 開口（`(l0, h0, h, lw)`。l0・h0: 開口幅・高さ、h: 壁の上下梁中心間高さ、
    /// lw: 付帯柱中心間距離）。`None` は無開口（r=1）。
    pub opening: Option<(f64, f64, f64, f64)>,
}

/// 耐震壁の**耐力**用開口低減率 r2（無次元）。
///
/// ```text
/// r2 = 1 − max(r0, l0/lw, h0/h),   r0 = √(h0·l0/(h·lw))
/// ```
///
/// 平19国交告第594号第1 の「耐力壁のせん断耐力の低減率」。一次設計（許容応力度）
/// の開口低減にも同一式を用いる（参照実装マニュアルの係数 1.1 は採らない）。
/// **剛性**の低減率 `r1 = 1 − 1.25·r0`
/// （`sepika_element::factory::wall_opening_reduction`）とは**別式**であり、
/// 取り違えてはならない（耐力側に r1 を使うと開口の影響を過小評価する＝危険側）。
///
/// 無開口（`opening == None`）は 1.0。極端な開口では 0 にクランプする。
pub fn wall_opening_reduction_strength(opening: Option<(f64, f64, f64, f64)>) -> f64 {
    match opening {
        Some((l0, h0, h, lw)) if h > 0.0 && lw > 0.0 => {
            let r0 = wall_opening_ratio_r0(h0, l0, h, lw);
            let reduce = r0.max(l0 / lw).max(h0 / h);
            (1.0 - reduce).clamp(0.0, 1.0)
        }
        _ => 1.0,
    }
}

/// 耐震壁の**剛性**用開口低減率 r1 = 1 − 1.25·r0（平19国交告第594号第1）。
///
/// **耐力**用の r2 = 1−max(r0, l0/lw, h0/h)（[`wall_opening_reduction_strength`]）
/// とは別式。剛性側に r2 を、耐力側に r1 を使う取り違えをしないこと。
/// 負になる場合は 0 にクランプする。
pub fn wall_opening_reduction_stiffness(r0: f64) -> f64 {
    (1.0 - 1.25 * r0.max(0.0)).max(0.0)
}

/// 指定方式によるRC壁の終局せん断耐力 Qu `[N]`。
/// せん断スパン比は有限な非負値（0を含む）を1.0〜3.0に制限して用いる。
/// 横筋比は等価壁厚換算後、1.2%と実壁厚基準の壁板縦筋比の2倍以下に制限する。
/// 両側柱付き壁が前提で、圧縮側柱せいが非有限・非正ならエラー。
/// せん断スパン比が負値または非有限ならエラー。
/// Fc・te・D・主筋面積・有効せいが非正の場合は `Ok(0)`。他の適用条件は呼出側で検査する。
pub fn wall_shear_ultimate(inp: &RcWallShearInput) -> Result<f64, String> {
    wall_shear_ultimate_at_stress(inp, inp.sigma_0.max(0.0), effective_horizontal_ratio(inp))
}

/// 増分解析の壁脚用終局せん断耐力 \[N\]。引張は負のまま用い、圧縮上限超過の試行は上限値で評価する。
pub fn wall_shear_ultimate_pushover(inp: &RcWallShearInput) -> Result<f64, String> {
    wall_shear_ultimate_at_stress(inp, inp.sigma_0, effective_horizontal_ratio(inp))
}

fn effective_horizontal_ratio(inp: &RcWallShearInput) -> f64 {
    (inp.pwh_ratio.max(0.0) * inp.t / inp.te)
        .min(0.012)
        .min(2.0 * inp.pwv_ratio.max(0.0))
}

/// 無開口の両側柱付き耐力壁の保証設計用せん断耐力 \[N\]。平均軸応力度は圧縮正、横筋比は等価壁厚に換算する。
pub fn wall_shear_guarantee(inp: &RcWallShearInput) -> Result<f64, String> {
    let pwh = inp.pwh_ratio * inp.t / inp.te;
    if inp.opening.is_some()
        || !pwh.is_finite()
        || pwh < 0.
        || !inp.sigma_wh.is_finite()
        || inp.sigma_wh <= 0.
    {
        return Err("無開口壁の横筋比・強度を確認できません".into());
    }
    let mean = RcWallShearInput {
        method: RcWallShearMethod::ArakawaMean,
        ..*inp
    };
    let capacity_n = wall_shear_ultimate_at_stress(&mean, inp.sigma_0, pwh)?;
    if !capacity_n.is_finite() || capacity_n <= 0. {
        return Err("耐力壁の保証設計用せん断耐力が非正または非有限です".into());
    }
    Ok(capacity_n)
}

fn wall_shear_ultimate_at_stress(
    inp: &RcWallShearInput,
    sigma_0: f64,
    pwh: f64,
) -> Result<f64, String> {
    if !inp.sigma_0.is_finite() || !inp.fc.is_finite() {
        return Err("壁脚の平均軸方向応力度またはFcが非有限です".into());
    }
    let sigma_0 = sigma_0.min(*wall_compression_range_mpa(inp.fc).end());
    if !inp.dc_compression.is_finite() || inp.dc_compression <= 0.0 {
        return Err("両側柱付きRC壁の耐力には有限正値の圧縮側柱せいが必要です".into());
    }
    if !inp.shear_span_ratio.is_finite() || inp.shear_span_ratio < 0.0 {
        return Err("せん断スパン比 M/(QD) は有限の非負値が必要です".into());
    }
    let d = inp.d_wall - inp.dc_compression / 2.0;
    if inp.fc <= 0.0
        || inp.te <= 0.0
        || inp.d_wall <= 0.0
        || inp.tension_column_at <= 0.0
        || d <= 0.0
    {
        return Ok(0.0);
    }
    let pte = 100.0 * inp.tension_column_at / (inp.te * d);
    let j = 7.0 / 8.0 * d;
    let shear_span_ratio = wall_shear_span_ratio(inp.shear_span_ratio);
    let (k, denom) = match inp.method {
        RcWallShearMethod::ArakawaMin => (0.053, shear_span_ratio + 0.12),
        RcWallShearMethod::ArakawaMean => (0.068, (shear_span_ratio + 0.12).sqrt()),
    };
    let concrete_term = k * pte.powf(0.23) * (inp.fc + 18.0) / denom;
    let hoop_term = 0.85 * (pwh * inp.sigma_wh).max(0.0).sqrt();
    let axial_term = 0.1 * sigma_0;
    let r = wall_opening_reduction_strength(inp.opening);
    Ok((concrete_term + hoop_term + axial_term) * inp.te * j * r)
}

#[cfg(test)]
mod tests {
    #[test]
    fn wall_equivalent_thickness_has_only_an_upper_bound() {
        assert_eq!(
            super::wall_shear_dimensions_mm(4000.0, [600.0; 2], 1_332_000.0, 180.0),
            (4600.0, 270.0)
        );
        let (d, te) = super::wall_shear_dimensions_mm(4000.0, [200.0; 2], 1_240_000.0, 300.0);
        assert_eq!(d, 4200.0);
        assert!((te - 295.238_095_238_095_24).abs() < 1e-10);
    }
    #[test]
    fn beta_s_includes_both_aspect_ratio_limits_and_requires_positive_dimensions() {
        for h in [330.0, 1630.0] {
            assert!(super::wall_shear_beta_s_geometry_supported(h, 1000.0));
        }
        for (h, l) in [
            (329.0, 1000.0),
            (1631.0, 1000.0),
            (-1.0, -1.0),
            (1.0, 0.0),
            (f64::NAN, 1.0),
        ] {
            assert!(!super::wall_shear_beta_s_geometry_supported(h, l));
        }
    }

    use super::*;

    fn sample() -> RcWallShearInput {
        RcWallShearInput {
            method: RcWallShearMethod::ArakawaMin,
            fc: 24.0,
            te: 200.0,
            t: 200.0,
            d_wall: 4000.0,
            dc_compression: 600.0,
            tension_column_at: 1000.0,
            sigma_wh: 295.0,
            pwh_ratio: 0.0025,
            pwv_ratio: 0.006,
            sigma_0: 0.0,
            shear_span_ratio: 1.0,
            opening: None,
        }
    }

    #[test]
    fn vertical_limit_and_one_point_two_percent_intersection_match_independent_values() {
        let mut input = sample();
        input.t = 300.0;
        input.te = 300.0;
        input.d_wall = 4300.0;
        input.dc_compression = 300.0;
        input.tension_column_at = 10.0 * std::f64::consts::PI * 121.0;
        input.shear_span_ratio = 1.5;
        for (t, horizontal, vertical, min_n, mean_n) in [
            (
                300.0,
                0.003999,
                0.002,
                2_145_153.437283912,
                2_866_424.779967747,
            ),
            (
                300.0,
                0.004,
                0.002,
                2_145_279.177584084,
                2_866_550.520267919,
            ),
            (
                300.0,
                0.004001,
                0.002,
                2_145_279.177584084,
                2_866_550.520267919,
            ),
            (
                300.0,
                0.012,
                0.002,
                2_145_279.177584084,
                2_866_550.520267919,
            ),
            (
                300.0,
                0.02,
                0.005999,
                2_881_474.267475025,
                3_602_745.610_158_86,
            ),
            (300.0, 0.02, 0.006, 2_881_619.456842047, 3_602_890.799525881),
            (
                300.0,
                0.02,
                0.006001,
                2_881_619.456842047,
                3_602_890.799525881,
            ),
            (
                200.0,
                0.012,
                0.002,
                2_145_279.177584084,
                2_866_550.520267919,
            ),
            (
                200.0,
                0.005,
                0.002,
                2_057_639.571590579,
                2_778_910.914274414,
            ),
            (200.0, 0.02, 0.006, 2_881_619.456842047, 3_602_890.799525881),
        ] {
            input.t = t;
            input.pwh_ratio = horizontal;
            input.pwv_ratio = vertical;
            for (method, expected) in [
                (RcWallShearMethod::ArakawaMin, min_n),
                (RcWallShearMethod::ArakawaMean, mean_n),
            ] {
                input.method = method;
                assert!((wall_shear_ultimate(&input).unwrap() - expected).abs() < 1e-6);
            }
        }
    }

    #[test]
    fn independent_600_by_180_capacity_arithmetic_is_distinct_from_square_column_entry() {
        let mut input = RcWallShearInput {
            method: RcWallShearMethod::ArakawaMin,
            fc: 24.0,
            te: 180.0,
            t: 180.0,
            d_wall: 4600.0,
            dc_compression: 600.0,
            tension_column_at: 3097.0,
            sigma_wh: 295.0,
            pwh_ratio: 0.004,
            pwv_ratio: 0.006,
            sigma_0: 1.0,
            shear_span_ratio: 6450.0 / 4600.0,
            opening: None,
        };
        assert!((wall_shear_ultimate(&input).unwrap() - 1_495_316.044904383).abs() < 1e-6);
        assert!((wall_shear_guarantee(&input).unwrap() - 1_962_988.493518).abs() < 1e-6);
        input.method = RcWallShearMethod::ArakawaMean;
        assert!((wall_shear_ultimate(&input).unwrap() - 1_962_988.493518).abs() < 1e-6);
    }

    #[test]
    fn test_opening_reduction_strength_uses_max_rule() {
        // r0 = √(1000·1000/(3000·4000)) = √0.08333 = 0.288675
        // l0/lw = 0.25、h0/h = 0.33333 → max = 0.33333
        let r = wall_opening_reduction_strength(Some((1000.0, 1000.0, 3000.0, 4000.0)));
        assert!((r - (1.0 - 1.0 / 3.0)).abs() < 1e-9, "r={}", r);
        let r1 = 1.0 - 1.25 * (1.0f64 / 12.0).sqrt();
        assert!((r - r1).abs() > 1e-3, "耐力用 r2 と剛性用 r1 は別式");
    }

    #[test]
    fn test_opening_reduction_none_is_one() {
        assert!((wall_opening_reduction_strength(None) - 1.0).abs() < 1e-12);
    }

    #[test]
    fn test_opening_ratio_r0_and_stiffness_reduction() {
        // r0 = √(200·200/(1000·1000)) = 0.2、r1 = 1 − 1.25·0.2 = 0.75
        let r0 = wall_opening_ratio_r0(200.0, 200.0, 1000.0, 1000.0);
        assert!((r0 - 0.2).abs() < 1e-9, "r0={r0}");
        assert!((wall_opening_reduction_stiffness(r0) - 0.75).abs() < 1e-9);

        assert_eq!(wall_opening_ratio_r0(0.0, 0.0, 3000.0, 6000.0), 0.0);
        assert_eq!(wall_opening_reduction_stiffness(0.0), 1.0);

        assert_eq!(wall_opening_ratio_r0(100.0, 100.0, 0.0, 1000.0), 0.0);
        assert_eq!(wall_opening_ratio_r0(100.0, 100.0, 1000.0, 0.0), 0.0);

        let r0_big = wall_opening_ratio_r0(1000.0, 1000.0, 100.0, 100.0);
        assert!(r0_big > 0.8, "r0={r0_big}");
        assert_eq!(wall_opening_reduction_stiffness(r0_big), 0.0);
    }

    #[test]
    fn test_qu_scales_with_opening_reduction() {
        let mut inp = sample();
        let qu0 = wall_shear_ultimate(&inp).unwrap();
        inp.opening = Some((1000.0, 1000.0, 3000.0, 4000.0));
        let r = wall_opening_reduction_strength(inp.opening);
        let qu1 = wall_shear_ultimate(&inp).unwrap();
        assert!(
            (qu1 - qu0 * r).abs() < 1e-6,
            "qu1={} qu0*r={}",
            qu1,
            qu0 * r
        );
    }

    #[test]
    fn pushover_tension_reduces_both_wall_strengths_without_changing_initial_capacity() {
        for method in [
            RcWallShearMethod::ArakawaMin,
            RcWallShearMethod::ArakawaMean,
        ] {
            let mut inp = sample();
            inp.method = method;
            let zero = wall_shear_ultimate(&inp).unwrap();
            inp.sigma_0 = -2.0;
            assert_eq!(wall_shear_ultimate(&inp).unwrap(), zero);
            // 等価せん断面積647,500 mm²に対する0.2 N/mm²の低下。
            assert!((wall_shear_ultimate_pushover(&inp).unwrap() - zero + 129_500.0).abs() < 1e-7);
            inp.sigma_0 = f64::NAN;
            assert!(wall_shear_ultimate_pushover(&inp).is_err());
        }
    }

    #[test]
    fn test_compression_increases_qu_only_up_to_four_tenths_fc() {
        let mut inp = sample();
        let q0 = wall_shear_ultimate(&inp).unwrap();
        inp.sigma_0 = 5.0;
        let q1 = wall_shear_ultimate(&inp).unwrap();
        assert!(q1 > q0);
        inp.sigma_0 = 100.0;
        let q2 = wall_shear_ultimate(&inp).unwrap();
        let mut inp_c = sample();
        inp_c.sigma_0 = 0.4 * 24.0;
        assert!((q2 - wall_shear_ultimate(&inp_c).unwrap()).abs() < 1e-9);
    }

    #[test]
    fn test_qu_invalid_inputs_are_zero() {
        let mut inp = sample();
        inp.tension_column_at = 0.0;
        assert_eq!(wall_shear_ultimate(&inp).unwrap(), 0.0);
        let mut inp = sample();
        inp.fc = 0.0;
        assert_eq!(wall_shear_ultimate(&inp).unwrap(), 0.0);
    }

    #[test]
    fn supported_wall_capacity_matches_independent_values() {
        let mut input = sample();
        for (method, expected_n) in [
            (RcWallShearMethod::ArakawaMin, 1_284_776.426863849),
            (RcWallShearMethod::ArakawaMean, 1_575_371.113062248),
        ] {
            input.method = method;
            assert!((wall_shear_ultimate(&input).unwrap() - expected_n).abs() < 1e-6);
        }
    }

    #[test]
    fn absent_or_invalid_compression_column_is_rejected() {
        for method in [
            RcWallShearMethod::ArakawaMin,
            RcWallShearMethod::ArakawaMean,
        ] {
            for depth_mm in [0.0, -600.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
                let mut input = sample();
                input.method = method;
                input.dc_compression = depth_mm;
                assert!(wall_shear_ultimate(&input)
                    .unwrap_err()
                    .contains("圧縮側柱せい"));
            }
        }
    }

    #[test]
    fn test_qu_matches_handcalc_with_dc_and_axial() {
        let inp = RcWallShearInput {
            method: RcWallShearMethod::ArakawaMin,
            fc: 24.0,
            te: 180.0,
            t: 180.0,
            d_wall: 4600.0,
            dc_compression: 600.0,
            tension_column_at: 3097.0,
            sigma_wh: 295.0,
            pwh_ratio: 0.004,
            pwv_ratio: 0.006,
            sigma_0: 1.0,
            shear_span_ratio: 1.5,
            opening: None,
        };
        let d = 4600.0 - 600.0 / 2.0;
        let pte: f64 = 100.0 * 3097.0 / (180.0 * d);
        let j = 7.0 / 8.0 * d;
        let ssr: f64 = 1.5_f64.clamp(1.0, 3.0);
        let pwh = (0.004_f64 * 180.0 / 180.0).min(0.012);
        let concrete = 0.053 * pte.powf(0.23) * (24.0 + 18.0) / (ssr + 0.12);
        let hoop = 0.85 * (pwh * 295.0_f64).sqrt();
        let axial = 0.1 * 1.0_f64.clamp(0.0, 0.4 * 24.0);
        let expect = (concrete + hoop + axial) * 180.0 * j;
        assert!(
            (wall_shear_ultimate(&inp).unwrap() - expect).abs() < 1e-3,
            "{} vs {}",
            wall_shear_ultimate(&inp).unwrap(),
            expect
        );
    }

    #[test]
    fn zero_shear_span_has_same_capacity_as_lower_bound_for_both_methods() {
        for method in [
            RcWallShearMethod::ArakawaMin,
            RcWallShearMethod::ArakawaMean,
        ] {
            let mut input = sample();
            input.method = method;
            input.shear_span_ratio = 1.0;
            let lower_bound = wall_shear_ultimate(&input).unwrap();
            input.shear_span_ratio = 0.0;
            assert!(lower_bound.is_finite() && lower_bound > 0.0);
            assert_eq!(wall_shear_ultimate(&input).unwrap(), lower_bound);
        }
    }

    #[test]
    fn shear_span_ratio_rejects_negative_and_nonfinite_values_for_both_methods() {
        for method in [
            RcWallShearMethod::ArakawaMin,
            RcWallShearMethod::ArakawaMean,
        ] {
            for ratio in [-1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
                let mut input = sample();
                input.method = method;
                input.shear_span_ratio = ratio;
                assert!(
                    matches!(wall_shear_ultimate(&input), Err(reason)
                        if reason.contains("せん断スパン比") && reason.contains("有限の非負")),
                    "{method:?}, {ratio}"
                );
            }
        }
    }

    #[test]
    fn test_qu_clamps_shear_span_ratio_and_pwh() {
        let mut low = sample();
        low.shear_span_ratio = 0.2;
        let mut at_1 = sample();
        at_1.shear_span_ratio = 1.0;
        assert!(
            (wall_shear_ultimate(&low).unwrap() - wall_shear_ultimate(&at_1).unwrap()).abs() < 1e-6
        );

        let mut high = sample();
        high.shear_span_ratio = 9.0;
        let mut at_3 = sample();
        at_3.shear_span_ratio = 3.0;
        assert!(
            (wall_shear_ultimate(&high).unwrap() - wall_shear_ultimate(&at_3).unwrap()).abs()
                < 1e-6
        );

        let mut over = sample();
        over.pwh_ratio = 0.05;
        let mut capped = sample();
        capped.pwh_ratio = 0.012;
        assert!(
            (wall_shear_ultimate(&over).unwrap() - wall_shear_ultimate(&capped).unwrap()).abs()
                < 1e-6
        );
    }
    #[test]
    fn horizontal_term_matches_independent_force_and_single_thickness_conversion() {
        let mut input = sample();
        input.te = 200.0;
        input.t = 200.0;
        input.d_wall = 4000.0;
        input.dc_compression = 600.0;
        input.pwh_ratio = 0.002;
        input.sigma_wh = 0.0;
        let concrete = wall_shear_ultimate(&input).unwrap();
        for (ratio, fy, force_n) in [
            (0.002, 295.0, 422751.059098319),
            (0.006, 295.0, 732226.313311841),
            (0.002, 345.0, 457175.810855354),
        ] {
            input.pwh_ratio = ratio;
            input.sigma_wh = fy;
            assert!((wall_shear_ultimate(&input).unwrap() - concrete - force_n).abs() < 1e-8);
        }
        input.pwh_ratio = 0.002;
        input.sigma_wh = 0.0;
        input.te = 300.0;
        let concrete = wall_shear_ultimate(&input).unwrap();
        input.sigma_wh = 295.0;
        assert!((wall_shear_ultimate(&input).unwrap() - concrete - 517762.1915060282).abs() < 1e-8);
    }
}
