//! 両端固定梁の固定端モーメント・せん断（CMQ）の閉形式公式。
//!
//! - [`fem_uniform`] — 等分布荷重の CMQ
//! - [`fem_linear`] — 線形変化分布（始端 w_i → 終端 w_j）の CMQ
//! - [`fem_triangle`] — 対称三角形荷重の CMQ
//! - [`fem_trapezoid`] — 対称台形荷重の CMQ（閉形式評価）
//! - [`simple_reactions`] — `MemberLoadKind` の単純梁反力
//! - [`simple_beam_moment_at`] — `MemberLoadKind` 列の単純梁曲げモーメント M(x)
//! - [`fixed_end_moments`] — `MemberLoadKind` の両端固定端モーメント（点は閉形式、
//!   分布は Gauss-Legendre 3点で厳密積分）

use super::types::Cmq;
use sepika_core::model::MemberLoadKind;

pub(crate) fn fem_uniform(w: f64, l: f64) -> Cmq {
    Cmq {
        c_i: w * l * l / 12.0,
        c_j: -w * l * l / 12.0,
        q_i: w * l / 2.0,
        q_j: w * l / 2.0,
    }
}

pub(crate) fn fem_triangle(w0: f64, l: f64) -> Cmq {
    Cmq {
        c_i: 5.0 * w0 * l * l / 96.0,
        c_j: -5.0 * w0 * l * l / 96.0,
        q_i: w0 * l / 4.0,
        q_j: w0 * l / 4.0,
    }
}

/// 対称台形荷重（両端 a 区間で 0→w0 に線形立上り、中央 L−2a 区間は等高 w0）の
/// 両端固定梁の固定端モーメント・せん断。
/// 固定端モーメントは閉形式 FEM = (1/L²)∫₀ᴸ w(x)·x·(L−x)² dx を評価して求める。
/// 検算: a→L/2 で対称三角形 5w0L²/96、a→0 で等分布 w0L²/12 に一致する。
#[allow(unused_variables)]
pub(crate) fn fem_trapezoid(w0: f64, a: f64, b: f64, l: f64) -> Cmq {
    let g = |x: f64| l * l * x * x / 2.0 - 2.0 * l * x * x * x / 3.0 + x.powi(4) / 4.0;
    let i_ends = w0 * l * a * a * (l / 3.0 - a / 4.0);
    let i_mid = w0 * (g(l - a) - g(a));
    let fem = (i_ends + i_mid) / (l * l);
    let total = w0 * (l - a);
    Cmq {
        c_i: fem,
        c_j: -fem,
        q_i: total / 2.0,
        q_j: total / 2.0,
    }
}

/// 単純梁の符号付き反力 `[N]` を (i端, j端) の順で返す。位置・支間は `[mm]`。
/// 点位置は支間内へ制限し、分布は原区間を用いる。区間長≤1e−9は0。
/// 反力比は制限しない。正常域外の物理的妥当性は保証しない。
/// 支間は非負を前提とし、1e−9以下なら合力を半分ずつ返す。負支間の点荷重はpanicする。
pub fn simple_reactions(load: &MemberLoadKind, l: f64) -> (f64, f64) {
    match *load {
        MemberLoadKind::Point { a, p } => {
            let a = a.clamp(0.0, l);
            let r_j = if l > 1e-9 { p * (a / l) } else { p / 2.0 };
            (p - r_j, r_j)
        }
        MemberLoadKind::Distributed { a, b, w1, w2 } => {
            if b - a <= 1e-9 {
                return (0.0, 0.0);
            }
            let [r_i, r_j] = linear_load_reactions(a, b, w1, w2, l);
            (r_i, r_j)
        }
    }
}

pub(super) fn linear_load_reactions(a: f64, b: f64, w1: f64, w2: f64, span_mm: f64) -> [f64; 2] {
    let width_mm = b - a;
    let total_n = width_mm * (w1 / 2.0 + w2 / 2.0);
    if span_mm <= 1e-9 {
        return [total_n / 2.0; 2];
    }
    let right_n =
        (a / span_mm) * total_n + (width_mm / span_mm) * (width_mm * (w1 / 6.0 + w2 / 3.0));
    [total_n - right_n, right_n]
}

/// 単純梁の位置 x [mm] の曲げ [N·mm]。
/// 点荷重の位置は支間内に制限し、分布荷重は支間外を含む原区間で評価する。
pub fn simple_beam_moment_at(loads: &[MemberLoadKind], l: f64, x: f64) -> f64 {
    loads
        .iter()
        .map(|load| single_load_moment_at(load, l, x))
        .sum()
}

fn single_load_moment_at(load: &MemberLoadKind, l: f64, x: f64) -> f64 {
    match *load {
        MemberLoadKind::Point { a, p } => {
            let a = a.clamp(0.0, l);
            if x <= a {
                p * (l - a) / l * x
            } else {
                p * a / l * (l - x)
            }
        }
        MemberLoadKind::Distributed { a, b, w1, w2 } => {
            if b <= a {
                return 0.0;
            }
            let (r_i, _) = simple_reactions(load, l);
            let slope = (w2 - w1) / (b - a);
            let intercept = w1 - slope * a;
            let integral_at = |s: f64| {
                slope * x * s * s / 2.0 - slope * s * s * s / 3.0 + intercept * x * s
                    - intercept * s * s / 2.0
            };
            let loaded_end = x.min(b).max(a);
            r_i * x - (integral_at(loaded_end) - integral_at(a))
        }
    }
}

/// [-1,1] 上の Gauss-Legendre 3点則の節点・重み。
const GAUSS3_X: [f64; 3] = [-0.774_596_669_241_483_4, 0.0, 0.774_596_669_241_483_4];
const GAUSS3_W: [f64; 3] = [5.0 / 9.0, 8.0 / 9.0, 5.0 / 9.0];

/// Gauss-Legendre 3点則による [a,b] 区間の定積分（被積分関数が5次以下なら厳密）。
fn gauss3(f: impl Fn(f64) -> f64, a: f64, b: f64) -> f64 {
    let mid = (a + b) / 2.0;
    let half = (b - a) / 2.0;
    GAUSS3_X
        .iter()
        .zip(GAUSS3_W.iter())
        .map(|(&xi, &wi)| wi * f(mid + half * xi))
        .sum::<f64>()
        * half
}

/// `MemberLoadKind` 1件の両端固定端モーメント (c_i, c_j)（符号規約は [`Cmq`] と同一。
/// 等分布のように i 端寄りが正曲げなら c_i が正・c_j が負になる）。
///
/// 集中荷重は閉形式 `C_i = P·a·b²/L²`、`C_j = −P·a²·b/L²`。線形分布区間は
/// `FEM_i = ∫w(x)·x·(L−x)²/L² dx`、`FEM_j = −∫w(x)·x²·(L−x)/L² dx` を
/// Gauss-Legendre 3点で区間積分する（被積分関数は x の4次式なので厳密）。
pub fn fixed_end_moments(load: &MemberLoadKind, l: f64) -> (f64, f64) {
    if l <= 1e-9 {
        return (0.0, 0.0);
    }
    match *load {
        MemberLoadKind::Point { a, p } => {
            let a = a.clamp(0.0, l);
            let b = l - a;
            let c_i = p * a * b * b / (l * l);
            let c_j = -p * a * a * b / (l * l);
            (c_i, c_j)
        }
        MemberLoadKind::Distributed { a, b, w1, w2 } => {
            if b <= a {
                return (0.0, 0.0);
            }
            let w = |s: f64| {
                let t = (s - a) / (b - a);
                w1 + (w2 - w1) * t
            };
            let f_i = |s: f64| w(s) * s * (l - s).powi(2) / (l * l);
            let f_j = |s: f64| -w(s) * s * s * (l - s) / (l * l);
            (gauss3(f_i, a, b), gauss3(f_j, a, b))
        }
    }
}
