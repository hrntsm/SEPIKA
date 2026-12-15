//! 質点系（串団子）の固有値解析（せん断型多質点系、構造力学）。
//!
//! 初期剛性 K1・質量から一般化固有値問題 Kx = ω²Mx を解く。
//!
//! - [`LumpedMassModal`] — 固有値解析の結果（周期・モード形状）。
//! - [`lumped_mass_eigen`] — 串団子モデルの固有値解析。
//! - [`planar_omega1`] — 平面せん断型の減衰算定用の1次固有円振動数。

use super::model::LumpedMassModel;
use faer::Side;
use sepika_math::solver::SolveError;

/// 串団子モデルの固有値解析結果。
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
pub struct LumpedMassModal {
    /// 固有値 ω²（昇順、1次から）。
    pub omega2: Vec<f64>,
    /// 固有周期 T=2π/ω `[s]`（降順、`omega2` と同順で1次から）。
    pub period: Vec<f64>,
    /// モード形状（各層の相対変位、下層→上層。最上階の値を 1.0 に正規化）。
    /// 2 次元は加力方向変位。3 次元は頂部水平ノルムで正規化した水平合成。
    pub shapes: Vec<Vec<f64>>,
    /// 3 次元のモード形状（各層 [Ux, Uy, θz]。2 次元では空）。
    #[serde(default)]
    pub shapes_xyz: Vec<Vec<[f64; 3]>>,
    /// 各モードの各階曲げ回転 [θx, θy] `[rad]`。
    pub bending_rotations: Vec<Vec<[f64; 2]>>,
}

/// 正の質量・剛性を持つ質点系の固有値とモードを返す。不正入力は `InvalidInput`。
/// モード数の上限は、せん断型が層数（3次元は3倍）、曲げせん断型が層数の2倍（3次元は5倍）。
pub fn lumped_mass_eigen(
    lm: &LumpedMassModel,
    n_modes: usize,
) -> Result<LumpedMassModal, SolveError> {
    let n = lm.stories.len();
    if lm.model_type == super::model::LumpedMassType::EquivalentBendingShear {
        return super::bending::eigen(lm, n_modes);
    }
    if n == 0 || n_modes == 0 {
        return Ok(LumpedMassModal::default());
    }
    if lm.is_spatial() {
        return super::spatial::lumped_mass_eigen_spatial(lm, n_modes);
    }

    validate_story_mass(lm)?;
    let mass: Vec<f64> = lm.stories.iter().map(|s| s.mass).collect();
    let k1: Vec<f64> = lm.stories.iter().map(|s| s.skeleton.k1.max(0.0)).collect();
    eigen_from_arrays(&mass, &k1, n_modes)
}

pub(super) fn validate_story_mass(lm: &LumpedMassModel) -> Result<(), SolveError> {
    if let Some(bad) = lm.stories.iter().find(|s| s.mass <= 0.0) {
        return Err(SolveError::InvalidInput(format!(
            "層 {:?} の質量が 0 以下のため固有値解析できません",
            bad.story
        )));
    }

    Ok(())
}

/// せん断型多質点系の固有値解析の計算コア（質量・初期剛性の配列を直接受け取る）。
/// `mass` は全要素が正であることを呼び出し側が保証すること（0 以下は
/// `sqrt_m` を経て NaN／発散を生む）。
fn eigen_from_arrays(
    mass: &[f64],
    k1: &[f64],
    n_modes: usize,
) -> Result<LumpedMassModal, SolveError> {
    let n = mass.len();
    let mut modes = diagonal_mass_modes(mass, n_modes, "串団子モデル", |sqrt_m| {
        let mut a = faer::Mat::zeros(n, n);
        for i in 0..n {
            let [lower, diag, _] = super::shear_stiffness_row(k1, i);
            a[(i, i)] = diag / (sqrt_m[i] * sqrt_m[i]);
            if i > 0 {
                a[(i, i - 1)] = lower / (sqrt_m[i] * sqrt_m[i - 1]);
            }
        }
        a
    })?;
    for shape in &mut modes.shapes {
        let top = shape[n - 1];
        if top.abs() > 1e-30 {
            for v in shape {
                *v /= top;
            }
        }
    }
    Ok(modes)
}

pub(super) fn diagonal_mass_modes(
    mass: &[f64],
    n_modes: usize,
    model_name: &str,
    normalized_lower: impl FnOnce(&[f64]) -> faer::Mat<f64>,
) -> Result<LumpedMassModal, SolveError> {
    let n = mass.len();
    let sqrt_m: Vec<_> = mass.iter().map(|m| m.sqrt()).collect();
    let a = normalized_lower(&sqrt_m);
    let eig = a
        .self_adjoint_eigen(Side::Lower)
        .map_err(|e| SolveError::NonConvergence(format!("{model_name}の固有値分解: {e:?}")))?;
    let s = eig.S();
    let u = eig.U();

    let take = n_modes.min(n);
    let mut omega2 = Vec::with_capacity(take);
    let mut period = Vec::with_capacity(take);
    let mut shapes = Vec::with_capacity(take);
    for j in 0..take {
        let w2 = s[j].max(0.0);
        let w = w2.sqrt();
        omega2.push(w2);
        period.push(if w > 0.0 {
            2.0 * std::f64::consts::PI / w
        } else {
            f64::INFINITY
        });

        shapes.push((0..n).map(|i| u[(i, j)] / sqrt_m[i]).collect());
    }
    Ok(LumpedMassModal {
        bending_rotations: Vec::new(),
        omega2,
        period,
        shapes,
        shapes_xyz: Vec::new(),
    })
}

/// 減衰算定用の1次固有円振動数 ω1。
///
/// 質量 0 以下の層は他層の正の質量の平均で置き換えてから固有値分解する。
/// 全層の質量が 0 以下、固有値分解自体が収束しない、または 1 次モードが特異のときのみ逆反復法へフォールバックする。
pub(super) fn planar_omega1(lm: &LumpedMassModel) -> f64 {
    let mass: Vec<f64> = lm.stories.iter().map(|s| s.mass).collect();
    let k1: Vec<f64> = lm.stories.iter().map(|s| s.skeleton.k1.max(0.0)).collect();

    let (pos_sum, pos_count) = mass
        .iter()
        .filter(|&&m| m > 0.0)
        .fold((0.0, 0usize), |(s, c), &m| (s + m, c + 1));
    if pos_count > 0 {
        let substitute = pos_sum / pos_count as f64;
        let repaired_mass: Vec<f64> = mass
            .iter()
            .map(|&m| if m > 0.0 { m } else { substitute })
            .collect();
        if let Ok(modal) = eigen_from_arrays(&repaired_mass, &k1, 1) {
            if let Some(&w2) = modal.omega2.first() {
                if w2 > 0.0 {
                    return w2.sqrt();
                }
            }
        }
    }

    let mass_clamped: Vec<f64> = mass.iter().map(|&m| m.max(1e-9)).collect();
    let k1_clamped: Vec<f64> = k1.iter().map(|&k| k.max(1e-9)).collect();
    super::time_history::fundamental_omega(&mass_clamped, &k1_clamped)
}
