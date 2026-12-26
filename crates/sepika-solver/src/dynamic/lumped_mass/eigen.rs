//! 質点系（串団子）の固有値解析（せん断型多質点系、構造力学）。
//!
//! 初期剛性 K1・質量から一般化固有値問題 Kx = ω²Mx を解く。
//!
//! - [`LumpedMassModal`] — 固有値解析の結果（周期・モード形状）。
//! - [`lumped_mass_eigen`] — 串団子モデルの固有値解析。

use super::model::LumpedMassModel;
use faer::Side;
use sepika_math::solver::SolveError;

/// 一様な水平地動に対する各次の寄与。質量比は全質量基準で 1 が 100 %。
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ModalParticipation {
    pub factor: f64,
    pub effective_mass_t: f64,
    pub mass_ratio: f64,
    pub cumulative_mass_ratio: f64,
}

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
    /// X・Y 入力順、各方向は 1 次から。平面の直交方向は空。
    pub participation: [Vec<ModalParticipation>; 2],
}

impl LumpedMassModal {
    /// 入力軸（X=0、Y=1）、次数と階の添字（0 始まり）に対する水平刺激関数 [X, Y]。
    pub fn stimulus(&self, axis: usize, mode: usize, floor: usize) -> Option<[f64; 2]> {
        let factor = self.participation.get(axis)?.get(mode)?.factor;
        if let Some(xyz) = self.shapes_xyz.get(mode) {
            let v = xyz.get(floor)?;
            Some([factor * v[0], factor * v[1]])
        } else {
            let mut v = [0.0; 2];
            v[axis] = factor * self.shapes.get(mode)?.get(floor)?;
            Some(v)
        }
    }
}

pub(super) fn record_participation(
    rows: &mut [Vec<ModalParticipation>; 2],
    axes: &[usize],
    stride: usize,
    phi: &[f64],
    m_phi: &[f64],
    total_mass_t: f64,
) -> Result<(), SolveError> {
    // 回転自由度も一般化質量に寄与する。地動の影響ベクトルは並進成分のみ。
    let generalized = phi.iter().zip(m_phi).map(|(u, p)| u * p).sum::<f64>();
    if !generalized.is_finite()
        || generalized <= 0.0
        || !total_mass_t.is_finite()
        || total_mass_t <= 0.0
    {
        return Err(SolveError::InvalidInput(
            "質点系の一般化質量と総質量には正の有限値が必要です".into(),
        ));
    }
    for (offset, &axis) in axes.iter().enumerate() {
        let coupling = m_phi.iter().skip(offset).step_by(stride).sum();
        let (factor, effective_mass_t) =
            super::super::eigen::participation_and_mass(generalized, coupling);
        let mass_ratio = effective_mass_t / total_mass_t;
        let modes = &mut rows[axis];
        let cumulative_mass_ratio =
            modes.last().map_or(0.0, |m| m.cumulative_mass_ratio) + mass_ratio;
        if ![factor, effective_mass_t, mass_ratio, cumulative_mass_ratio]
            .iter()
            .all(|x| x.is_finite())
        {
            return Err(SolveError::NonConvergence(
                "質点系の刺激係数または有効質量が非有限です".into(),
            ));
        }
        modes.push(ModalParticipation {
            factor,
            effective_mass_t,
            mass_ratio,
            cumulative_mass_ratio,
        });
    }
    Ok(())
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
    if lm.dim == super::StickDim::Spatial {
        return super::spatial::lumped_mass_eigen_spatial(lm, n_modes);
    }

    validate_story_mass(lm)?;
    let mass: Vec<f64> = lm.stories.iter().map(|s| s.mass).collect();
    let k1: Vec<f64> = lm.stories.iter().map(|s| s.skeleton.k1.max(0.0)).collect();
    eigen_from_arrays(&mass, &k1, n_modes, lm.dir.horizontal_index())
}

pub(super) fn validate_story_mass(lm: &LumpedMassModel) -> Result<(), SolveError> {
    let spatial = lm.dim == super::StickDim::Spatial;
    if spatial && lm.spatial.len() != lm.stories.len() {
        return Err(SolveError::InvalidInput(
            "3次元質点系の層数と回転慣性のデータ数が一致しません".into(),
        ));
    }
    for (i, story) in lm.stories.iter().enumerate() {
        let require_positive = |name: &str, value: f64| {
            if value.is_finite() && value > 0.0 {
                Ok(())
            } else {
                Err(SolveError::InvalidInput(format!(
                    "層 {:?} の{name}には正の有限値を指定してください: {value}",
                    story.story
                )))
            }
        };
        require_positive("質量", story.mass)?;
        if spatial {
            require_positive("回転慣性 J", lm.spatial[i].j)?;
        }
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
    axis: usize,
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
    let total_mass_t = mass.iter().sum();
    for shape in &mut modes.shapes {
        let top = shape[n - 1];
        if top.abs() > 1e-30 {
            for v in shape.iter_mut() {
                *v /= top;
            }
        }
        let m_phi: Vec<_> = mass.iter().zip(shape.iter()).map(|(m, u)| m * u).collect();
        record_participation(
            &mut modes.participation,
            &[axis],
            1,
            shape,
            &m_phi,
            total_mass_t,
        )?;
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
        omega2.push(w2);
        period.push(super::super::period_s(w2).unwrap_or(f64::INFINITY));

        shapes.push((0..n).map(|i| u[(i, j)] / sqrt_m[i]).collect());
    }
    Ok(LumpedMassModal {
        participation: Default::default(),
        bending_rotations: Vec::new(),
        omega2,
        period,
        shapes,
        shapes_xyz: Vec::new(),
    })
}

pub(super) fn damping_omega(lm: &LumpedMassModel, modal: &LumpedMassModal) -> f64 {
    let w2 = modal.omega2[0];
    if w2 > 0.0 {
        return w2.sqrt();
    }
    let mass: Vec<_> = lm.stories.iter().map(|s| s.mass).collect();
    let k1: Vec<_> = lm.stories.iter().map(|s| s.skeleton.k1.max(1e-9)).collect();
    super::time_history::fundamental_omega(&mass, &k1)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dynamic::lumped_mass::{LumpedMassType, StoryStick, StoryTrilinear};
    use crate::statics::analysis::SeismicDir;
    use sepika_core::ids::StoryId;

    fn close(a: f64, b: f64) {
        assert!((a - b).abs() < 1e-9 * b.abs().max(1.), "{a} != {b}");
    }

    fn layer(i: u32, mass: f64, height: f64, k: f64) -> StoryStick {
        StoryStick {
            story: StoryId(i),
            mass,
            height,
            skeleton: StoryTrilinear::elastic(k),
        }
    }

    #[test]
    fn 不等質量二層で負の刺激係数と全質量基準の打切り比を保つ() {
        let mut lm = LumpedMassModel::from_stories(
            LumpedMassType::EquivalentShear,
            vec![layer(0, 2., 4800., 200.), layer(1, 1., 3000., 100.)],
        );
        lm.dir = SeismicDir::Y;
        // det(K−λM)=2(λ−50)(λ−200)、頂部を 1 とした固有ベクトルは [1/2,1] と [−1,1]。
        let r = lumped_mass_eigen(&lm, 2).unwrap();
        assert!(r.participation[0].is_empty());
        let p = &r.participation[1];
        close(r.omega2[0], 50.);
        close(r.omega2[1], 200.);
        close(p[0].factor, 4. / 3.);
        close(p[1].factor, -1. / 3.);
        close(p[0].effective_mass_t, 8. / 3.);
        close(p[1].effective_mass_t, 1. / 3.);
        close(p[1].mass_ratio, 1. / 9.);
        close(p[1].cumulative_mass_ratio, 1.);
        let one = lumped_mass_eigen(&lm, 1).unwrap();
        close(one.participation[1][0].cumulative_mass_ratio, 8. / 9.);
        close(r.stimulus(1, 0, 0).unwrap()[1], 2. / 3.);
        close(r.stimulus(1, 1, 1).unwrap()[1], -1. / 3.);
        assert_eq!(r.stimulus(0, 0, 0), None);
        assert_eq!(one.stimulus(1, 1, 0), None);
        assert_eq!(r.stimulus(1, 0, 2), None);
        assert_eq!(lumped_mass_eigen(&lm, 0).unwrap().participation[1].len(), 0);
    }

    #[test]
    fn 等質量等剛性の固定自由せん断鎖は全次数で正弦形になり刺激関数の和は一様() {
        use std::f64::consts::PI;
        for n in [5, 10, 20, 30] {
            let stories = (0..n)
                .map(|i| layer(i as u32, 100., 3000., 40000.))
                .collect();
            let lm = LumpedMassModel::from_stories(LumpedMassType::EquivalentShear, stories);
            let r = lumped_mass_eigen(&lm, n).unwrap();
            for j in 0..n {
                let angle = (2 * j + 1) as f64 * PI / (2 * n + 1) as f64;
                close(r.omega2[j], 1600. * (angle / 2.).sin().powi(2));
                for i in 0..n {
                    close(
                        r.shapes[j][i],
                        ((i + 1) as f64 * angle).sin() / (n as f64 * angle).sin(),
                    );
                }
            }
            close(r.participation[0][n - 1].cumulative_mass_ratio, 1.);
            for i in 0..n {
                close((0..n).map(|j| r.stimulus(0, j, i).unwrap()[0]).sum(), 1.);
            }
        }
    }
}
