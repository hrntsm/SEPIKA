//! 断面幾何量のヘルパ関数。
//!
//! - [`rect_torsion_j`] — 矩形断面の St.Venant ねじり定数
//! - [`h_web_shear_area`] — H 形のウェブせん断断面積
//! - [`angle_centroid`] — 山形鋼の図心
//! - [`tee_centroid`] — T 形鋼の図心

/// 矩形断面の St.Venant ねじり定数（材料力学）。
///
/// J = (b³·h/16)·[16/3 − 3.36·(b/h)·(1 − (1/12)(b/h)⁴)]（b: 短辺, h: 長辺）
///
/// アスペクト比によらず同一式を適用する（b/h→0 で β→1/3 に漸近）。
pub(crate) fn rect_torsion_j(b: f64, d: f64) -> f64 {
    let bs = b.min(d);
    let h = b.max(d);
    if bs <= 0.0 || h <= 0.0 {
        return 0.0;
    }
    let c = bs / h;
    bs.powi(3) * h / 16.0 * (16.0 / 3.0 - 3.36 * c * (1.0 - c.powi(4) / 12.0))
}

/// H 形の剛性用ウェブせん断断面積 [mm²]。
/// 寸法は mm。検定用のネットウェブ面積とは区別する。
pub(crate) fn h_web_shear_area(height: f64, web_thick: f64) -> f64 {
    (height * web_thick).max(0.0)
}

pub(crate) fn angle_centroid(leg_a: f64, leg_b: f64, thick: f64) -> (f64, f64, f64) {
    let a1 = leg_a * thick;
    let a2 = (leg_b - thick) * thick;
    let a_total = a1 + a2;
    if a_total < 1e-30 {
        return (0.0, 0.0, 0.0);
    }
    let cy = (a1 * leg_a / 2.0 + a2 * thick / 2.0) / a_total;
    let cx = (a1 * thick / 2.0 + a2 * (thick + (leg_b - thick) / 2.0)) / a_total;
    (cx, cy, a_total)
}

pub(crate) fn tee_centroid(height: f64, width: f64, web_thick: f64, flange_thick: f64) -> f64 {
    let a_f = width * flange_thick;
    let a_w = (height - flange_thick) * web_thick;
    let a_total = a_f + a_w;
    if a_total < 1e-30 {
        return 0.0;
    }
    (a_f * (height - flange_thick / 2.0) + a_w * (height - flange_thick) / 2.0) / a_total
}

/// 水平な帯（`(y下端, y上端, 幅)`）の集合から、強軸まわりの塑性断面係数 Zp [mm³]
/// を求める。
///
/// 帯は **z 方向（幅方向）に重ならない**分解であること（y 方向の重なりは許す。
/// 同じ y での幅は合算される）。塑性中立軸は**等面積軸**（断面積を上下 2 等分する
/// 水平軸）で、弾性図心とは一般に一致しない。
///
/// `Zp = ∫|y − y_p| dA`（y_p は等面積軸）。矩形 b×d で `b·d²/4`、H 形で
/// `B·tf·(H−tf) + tw·(H−2tf)²/4` に一致する。
///
/// 退化した入力（総面積 0）は 0.0 を返す。
pub(crate) fn plastic_modulus_strips(strips: &[(f64, f64, f64)]) -> f64 {
    let mut ys: Vec<f64> = strips
        .iter()
        .flat_map(|&(lo, hi, _)| [lo, hi])
        .filter(|v| v.is_finite())
        .collect();
    ys.sort_by(f64::total_cmp);
    ys.dedup_by(|a, b| (*a - *b).abs() < 1e-12);

    let bands: Vec<(f64, f64, f64)> = ys
        .windows(2)
        .filter_map(|w| {
            let (lo, hi) = (w[0], w[1]);
            if hi <= lo {
                return None;
            }
            let mid = 0.5 * (lo + hi);
            let width: f64 = strips
                .iter()
                .filter(|&&(a, b, _)| a <= mid && mid <= b)
                .map(|&(_, _, wd)| wd)
                .sum();
            (width > 0.0).then_some((lo, hi, width))
        })
        .collect();

    let total: f64 = bands.iter().map(|&(lo, hi, w)| (hi - lo) * w).sum();
    if total <= 0.0 {
        return 0.0;
    }

    let half = total / 2.0;
    let mut acc = 0.0;
    let mut y_p = bands[0].0;
    for &(lo, hi, w) in &bands {
        let a = (hi - lo) * w;
        if acc + a >= half {
            y_p = lo + (half - acc) / w;
            break;
        }
        acc += a;
        y_p = hi;
    }

    bands
        .iter()
        .map(|&(lo, hi, w)| {
            if hi <= y_p {
                w * ((y_p - lo).powi(2) - (y_p - hi).powi(2)) / 2.0
            } else if lo >= y_p {
                w * ((hi - y_p).powi(2) - (lo - y_p).powi(2)) / 2.0
            } else {
                w * ((y_p - lo).powi(2) + (hi - y_p).powi(2)) / 2.0
            }
        })
        .sum()
}
