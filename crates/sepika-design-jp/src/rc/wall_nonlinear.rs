//! RC 造耐震壁の**せん断非線形特性（トリリニア）**。
//!
//! 実解析要素へ接続されない純せん断参考骨格を算定する。
//! 長さ `[mm]`、面積 `[mm²]`、応力 `[N/mm²]`、力 `[N]` を用いる。

use sepika_section::rc_wall_capacity::{wall_shear_ultimate, RcWallShearInput};

/// RC 造耐震壁のせん断トリリニア算定の入力。
#[derive(Clone, Copy, Debug)]
pub struct WallShearTrilinearInput {
    /// 壁高さ（上下梁中心間）[mm]。
    pub wall_height_mm: f64,
    /// 壁長さ（側柱中心間）[mm]。
    pub wall_length_mm: f64,
    /// 断面耐力の入力。参考骨格には無開口かつ有限な非負のせん断スパン比が必要。
    /// 比0は耐力式で1として扱う。負値・非有限値は拒否する。
    pub capacity: RcWallShearInput,
}

/// 純せん断のひび割れ・終局点の耐力と終局割線剛性比。
#[derive(Clone, Copy, Debug)]
pub struct WallShearTrilinear {
    /// ひび割れ耐力 `[N]`。
    pub qc: f64,
    /// 終局耐力 `[N]`。
    pub qu: f64,
    /// 終局点の割線剛性/純せん断初期剛性。
    pub beta_s: f64,
    /// 開口低減率。無開口では 1。
    pub r_opening: f64,
}

impl WallShearTrilinear {
    /// 純せん断の初期剛性 `[N]` に対する (せん断角, Q `[N]`)。不正な剛性・骨格はエラー。
    pub fn skeleton_points(&self, k_elastic: f64) -> Result<[(f64, f64); 3], String> {
        if !k_elastic.is_finite() || k_elastic <= 0.0 {
            return Err("純せん断初期剛性は有限の正値が必要です".into());
        }
        if !self.qc.is_finite()
            || !self.qu.is_finite()
            || !self.beta_s.is_finite()
            || self.qc <= 0.0
            || self.qu <= self.qc
            || !(0.0..1.0).contains(&self.beta_s)
        {
            return Err("ひび割れ点・終局点・剛性低下率が骨格の適用条件を満たしません".into());
        }
        let gamma_c = self.qc / k_elastic;
        let gamma_u = self.qu / (self.beta_s * k_elastic);
        if !gamma_c.is_finite() || gamma_c <= 0.0 || !gamma_u.is_finite() || gamma_u <= gamma_c {
            return Err("終局せん断変形を有限かつひび割れ変形より大きく算定できません".into());
        }
        Ok([(0.0, 0.0), (gamma_c, self.qc), (gamma_u, self.qu)])
    }

    /// G `[N/mm²]`・せん断有効面積 `[mm²]`・高さ `[mm]` に対する (せん断変位 `[mm]`, Q `[N]`)。
    /// 面積は形状係数を反映済みの純せん断成分。曲げ柔性を含めない。不正入力はエラー。
    pub fn displacement_points(
        &self,
        shear_mpa: f64,
        shear_area_mm2: f64,
        height_mm: f64,
    ) -> Result<[(f64, f64); 3], String> {
        if [shear_mpa, shear_area_mm2, height_mm]
            .iter()
            .any(|v| !v.is_finite() || *v <= 0.0)
        {
            return Err("G・せん断有効面積・高さは有限の正値が必要です".into());
        }
        self.skeleton_points(shear_mpa * shear_area_mm2 / height_mm)
    }
}

/// 無開口壁のせん断ひび割れ耐力 `[N]`。Fc `[N/mm²]`・実壁厚/柱心距離 `[mm]` を用いる。
/// 有開口、Fcが360 kgf/cm²相当を超える場合、入力・面積・耐力が非有限または非正の場合はエラー。
pub fn wall_shear_crack(inp: &WallShearTrilinearInput) -> Result<f64, String> {
    if inp.capacity.opening.is_some() {
        return Err("有開口壁のQc用開口低減率が未確定のため参考骨格は未対応です".into());
    }
    sepika_section::rc_wall_capacity::wall_shear_crack(
        inp.capacity.fc,
        inp.capacity.t,
        inp.wall_length_mm,
    )
}

/// 横筋比（実壁厚基準）・横筋降伏強度/Fc `[N/mm²]` から終局割線剛性比を求める。
/// 強度は有限正、比は有限かつ 0〜0.015。Fc の原研究範囲外はエラー。
pub fn wall_shear_beta_s(inp: &WallShearTrilinearInput) -> Result<f64, String> {
    sepika_section::rc_wall_capacity::wall_shear_beta_s(
        inp.capacity.fc,
        inp.capacity.sigma_wh,
        inp.capacity.pwh_ratio,
    )
}

/// 無開口壁の Qc・βs・Qu を算定する。不正入力・Qc≥Qu はエラー。
/// せん断スパン比は有限な非負値（0を含む）を受理し、耐力式で1〜3に制限する。
pub fn wall_shear_trilinear(inp: &WallShearTrilinearInput) -> Result<WallShearTrilinear, String> {
    let qc = wall_shear_crack(inp)?;
    let beta_s = wall_shear_beta_s(inp)?;
    if !sepika_section::rc_wall_capacity::wall_shear_beta_s_geometry_supported(
        inp.wall_height_mm,
        inp.wall_length_mm,
    ) {
        return Err("壁高さ/壁長が原研究範囲 0.33〜1.63 外です".into());
    }
    if [
        inp.capacity.te,
        inp.capacity.t,
        inp.capacity.d_wall,
        inp.capacity.dc_compression,
        inp.capacity.tension_column_at,
    ]
    .iter()
    .any(|v| !v.is_finite() || *v <= 0.0)
        || !inp.capacity.sigma_0.is_finite()
    {
        return Err("せん断耐力の断面・材料入力が有限の有効値ではありません".into());
    }
    if !inp.capacity.shear_span_ratio.is_finite() || inp.capacity.shear_span_ratio < 0.0 {
        return Err("せん断スパン比 M/(QD) が有限の非負値ではありません".into());
    }
    if !inp.capacity.pwv_ratio.is_finite() || inp.capacity.pwv_ratio < 0.0 {
        return Err("縦筋比 pwv_ratio は有限の非負値が必要です".into());
    }
    let qu = wall_shear_ultimate(&inp.capacity)?;
    if !qu.is_finite() || !qc.is_finite() || qc <= 0.0 || qu <= qc {
        return Err("Qc < Qu を満たさないためせん断トリリニア骨格を算定できません".into());
    }
    Ok(WallShearTrilinear {
        qc,
        qu,
        beta_s,
        r_opening: 1.0,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    fn base_input() -> WallShearTrilinearInput {
        WallShearTrilinearInput {
            wall_height_mm: 3000.0,
            wall_length_mm: 4000.0,
            capacity: RcWallShearInput {
                method: sepika_core::model::RcWallShearMethod::ArakawaMin,
                fc: 24.0,
                te: 180.0,
                t: 180.0,
                d_wall: 4600.0,
                dc_compression: 600.0,
                tension_column_at: 3097.0,
                sigma_wh: 295.0,
                pwh_ratio: 0.002,
                pwv_ratio: 0.006,
                sigma_0: 1.0,
                shear_span_ratio: 1.5,
                opening: None,
            },
        }
    }
    #[test]
    fn ultimate_capacity_rejects_missing_compression_column() {
        let mut input = base_input();
        input.capacity.dc_compression = 0.0;
        assert!(wall_shear_ultimate(&input.capacity)
            .unwrap_err()
            .contains("圧縮側柱せい"));
        assert!(wall_shear_trilinear(&input).is_err());
    }

    #[test]
    fn reference_skeleton_caps_horizontal_reinforcement_contribution() {
        let mut input = base_input();
        input.capacity.t = 300.0;
        input.capacity.te = 300.0;
        input.capacity.d_wall = 4300.0;
        input.capacity.dc_compression = 300.0;
        input.capacity.tension_column_at = 10.0 * std::f64::consts::PI * 121.0;
        input.capacity.pwh_ratio = 0.012;
        input.capacity.pwv_ratio = 0.002;
        input.capacity.sigma_0 = 0.0;
        for (method, expected) in [
            (
                sepika_core::model::RcWallShearMethod::ArakawaMin,
                2_145_279.177584084,
            ),
            (
                sepika_core::model::RcWallShearMethod::ArakawaMean,
                2_866_550.520267919,
            ),
        ] {
            input.capacity.method = method;
            assert!((wall_shear_ultimate(&input.capacity).unwrap() - expected).abs() < 1e-6);
            let skeleton = wall_shear_trilinear(&input).unwrap();
            assert!((skeleton.qu - expected).abs() < 1e-6);
        }
        for invalid in [f64::NAN, f64::INFINITY, -0.001] {
            input.capacity.pwv_ratio = invalid;
            assert!(wall_shear_trilinear(&input).unwrap_err().contains("縦筋比"));
        }
    }

    #[test]
    fn horizontal_rebar_beta_matches_independent_expected_values() {
        let mut input = base_input();
        assert!((wall_shear_beta_s(&input).unwrap() - 0.1513083333333333).abs() < 1e-12);
        input.capacity.pwh_ratio = 0.006;
        assert!((wall_shear_beta_s(&input).unwrap() - 0.173925).abs() < 1e-12);
        input.capacity.pwh_ratio = 0.004;
        input.capacity.sigma_wh = 345.0;
        assert!((wall_shear_beta_s(&input).unwrap() - 0.16645).abs() < 1e-12);
        input.capacity.te = 270.0;
        assert!((wall_shear_beta_s(&input).unwrap() - 0.16645).abs() < 1e-12);
    }
    #[test]
    fn invalid_horizontal_strength_and_ratio_are_errors() {
        for strength in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            let mut input = base_input();
            input.capacity.sigma_wh = strength;
            assert!(wall_shear_beta_s(&input).is_err());
        }
        for ratio in [-0.001, f64::NAN, f64::INFINITY, 0.016] {
            let mut input = base_input();
            input.capacity.pwh_ratio = ratio;
            assert!(wall_shear_beta_s(&input).is_err());
        }
    }
    #[test]
    fn skeleton_secant_and_interval_stiffness_are_distinct() {
        let tri = WallShearTrilinear {
            qc: 100_000.0,
            qu: 600_000.0,
            beta_s: 0.15,
            r_opening: 1.0,
        };
        // 矩形の As=A/1.2=600000 mm²、G=10000、h=3000。K0=2000000 N/mm。
        let points = tri
            .displacement_points(10_000.0, 600_000.0, 3000.0)
            .unwrap();
        assert_eq!(points, [(0.0, 0.0), (0.05, 100_000.0), (2.0, 600_000.0)]);
        let angle = tri.skeleton_points(6_000_000_000.0).unwrap();
        assert!((angle[2].0 - 0.0006666666666666666).abs() < 1e-15);
        assert!(
            ((points[2].1 - points[1].1) / (points[2].0 - points[1].0) - 256410.2564102564).abs()
                < 1e-8
        );
        for stiffness in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            assert!(tri.skeleton_points(stiffness).is_err());
        }
    }
    #[test]
    fn crack_force_uses_real_wall_thickness_and_column_center_length() {
        let mut input = base_input();
        input.capacity.t = 200.0;
        input.wall_length_mm = 4200.0;
        assert!((wall_shear_crack(&input).unwrap() - 920_218.95).abs() < 1e-6);
        input.capacity.te = 300.0;
        input.capacity.tension_column_at = 100_000.0;
        input.capacity.sigma_0 = 5.0;
        input.capacity.pwh_ratio = 0.015;
        assert!((wall_shear_crack(&input).unwrap() - 920_218.95).abs() < 1e-6);
        input.wall_length_mm = 2100.0;
        assert!((wall_shear_crack(&input).unwrap() - 460_109.475).abs() < 1e-6);
    }
    #[test]
    fn full_shear_skeleton_matches_independent_hand_calculation() {
        let mut input = base_input();
        input.capacity.fc = 17.0;
        input.capacity.te = 270.0;
        input.capacity.pwh_ratio = 0.015;
        let properties = sepika_core::section_shape::wall_rectangular_section_properties(
            4000.0,
            180.0,
            [Some([600.0, 600.0]); 2],
        )
        .unwrap();
        assert_eq!(properties.area, 1_332_000.0);
        assert!((properties.shear_area - 783_187.0050213936).abs() < 1e-6);
        let tri = wall_shear_trilinear(&input).unwrap();
        assert!((tri.qc - 612_000.0).abs() < 1e-6);
        assert!((tri.qu - 2_443_056.1431899336).abs() < 1e-6);
        assert!((tri.beta_s - 0.25973529411764706).abs() < 1e-12);
        let points = tri
            .displacement_points(10_000.0, properties.shear_area, 3000.0)
            .unwrap();
        assert!((points[1].0 - 0.23442677013644364).abs() < 1e-12);
        assert!((points[2].0 - 3.602950218988746).abs() < 1e-12);
    }

    #[test]
    fn invalid_crack_inputs_and_overflow_are_reasoned_errors() {
        for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            for field in 0..3 {
                let mut input = base_input();
                match field {
                    0 => input.capacity.fc = bad,
                    1 => input.capacity.t = bad,
                    _ => input.wall_length_mm = bad,
                }
                assert!(
                    matches!(wall_shear_crack(&input), Err(reason) if reason.contains("有限の正値"))
                );
                assert!(wall_shear_trilinear(&input).is_err());
            }
        }
        for (t, l, fc) in [(f64::MAX, 2.0, 24.0), (1e200, 1e200, 1.0)] {
            let mut input = base_input();
            input.capacity.t = t;
            input.wall_length_mm = l;
            input.capacity.fc = fc;
            assert!(
                matches!(wall_shear_crack(&input), Err(reason) if reason.contains("算定できません"))
            );
        }
        let mut input = base_input();
        input.capacity.opening = Some((200.0, 200.0, 3000.0, 4000.0));
        assert!(
            matches!(wall_shear_crack(&input), Err(reason) if reason.contains("Qc用開口低減率が未確定"))
        );
    }

    #[test]
    fn crack_force_accepts_exact_fc_limit_but_not_the_next_value() {
        let mut input = base_input();
        input.capacity.t = 200.0;
        input.wall_length_mm = 4200.0;
        input.capacity.fc = 35.30394;
        // 原式の単位で 12.9 kgf/cm² × 20 cm × 420 cm を N に換算した値。
        assert!((wall_shear_crack(&input).unwrap() - 1_062_648.594).abs() < 1e-6);
        assert!(wall_shear_trilinear(&input)
            .unwrap_err()
            .contains("剛性低下率の原研究範囲"));

        input.capacity.fc = input.capacity.fc.next_up();
        assert!(wall_shear_crack(&input)
            .unwrap_err()
            .contains("360 kgf/cm²"));
    }

    #[test]
    fn invalid_capacity_stiffness_and_reversed_points_have_no_zero_skeleton() {
        let valid = WallShearTrilinear {
            qc: 2_016_000.0,
            qu: 4_000_000.0,
            beta_s: 0.15130833333333333,
            r_opening: 1.0,
        };
        for qu in [0.0, 2_016_000.0, 1_000_000.0, f64::NAN, f64::INFINITY] {
            assert!(WallShearTrilinear { qu, ..valid }
                .skeleton_points(3e9)
                .is_err());
        }
        for beta_s in [0.0, -0.1, 1.0, 2.0, f64::NAN, f64::INFINITY] {
            assert!(WallShearTrilinear { beta_s, ..valid }
                .skeleton_points(3e9)
                .is_err());
        }
        for stiffness in [0.0, -1.0, f64::NAN, f64::INFINITY, f64::MIN_POSITIVE] {
            assert!(valid.skeleton_points(stiffness).is_err());
        }
        assert!(valid.displacement_points(f64::MAX, 2.0, 1.0).is_err());
    }

    #[test]
    fn unsupported_skeleton_is_not_rounded_into_success() {
        let mut input = base_input();
        input.capacity.opening = Some((200.0, 200.0, 3000.0, 4000.0));
        assert!(wall_shear_ultimate(&input.capacity).unwrap() > 0.0);
        assert!(wall_shear_trilinear(&input)
            .unwrap_err()
            .contains("有開口壁"));
        input.capacity.opening = None;
        input.capacity.t = 1e6;
        assert!(wall_shear_trilinear(&input).is_err());
    }

    #[test]
    fn zero_span_skeleton_matches_lower_bound_for_both_methods() {
        for method in [
            sepika_core::model::RcWallShearMethod::ArakawaMin,
            sepika_core::model::RcWallShearMethod::ArakawaMean,
        ] {
            let mut input = base_input();
            input.capacity.method = method;
            input.capacity.fc = 17.0;
            input.capacity.te = 270.0;
            input.capacity.pwh_ratio = 0.015;
            input.capacity.shear_span_ratio = 1.0;
            let accepted = wall_shear_trilinear(&input).unwrap();
            input.capacity.shear_span_ratio = 0.0;
            let at_zero = wall_shear_trilinear(&input).unwrap();
            assert!(at_zero.qc.is_finite() && at_zero.qc > 0.0);
            assert!(at_zero.qu.is_finite() && at_zero.qu > 0.0);
            assert_eq!(at_zero.qc, accepted.qc);
            assert_eq!(at_zero.qu, accepted.qu);
            assert_eq!(at_zero.beta_s, accepted.beta_s);
            assert_eq!(at_zero.r_opening, accepted.r_opening);
        }
    }

    #[test]
    fn skeleton_rejects_negative_and_nonfinite_ratio_and_limits_finite_values() {
        let mut input = base_input();
        input.capacity.fc = 17.0;
        input.capacity.te = 270.0;
        input.capacity.pwh_ratio = 0.015;
        assert!(wall_shear_trilinear(&input).is_ok());
        for ratio in [-1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            input.capacity.shear_span_ratio = ratio;
            assert!(matches!(wall_shear_trilinear(&input), Err(reason)
                if reason.contains("せん断スパン比") && reason.contains("有限の非負")));
        }
        input.capacity.shear_span_ratio = 0.5;
        let below_range = wall_shear_trilinear(&input).unwrap();
        input.capacity.shear_span_ratio = 1.0;
        let lower_bound = wall_shear_trilinear(&input).unwrap();
        assert_eq!(below_range.qu, lower_bound.qu);
        input.capacity.shear_span_ratio = 9.0;
        let above_range = wall_shear_trilinear(&input).unwrap();
        input.capacity.shear_span_ratio = 3.0;
        let upper_bound = wall_shear_trilinear(&input).unwrap();
        assert_eq!(above_range.qu, upper_bound.qu);
    }
}
