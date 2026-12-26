//! 要素内の独立な変形方向ごとに減衰用の剛性差を求める。

use faer::{Mat, Side};
use sepika_element::behavior::LocalMat;
use std::sync::OnceLock;

pub(in crate::dynamic) struct ElementStiffness {
    initial: LocalMat,
    basis: OnceLock<Result<Basis, String>>,
}

struct Basis {
    displacement: Mat<f64>,
    force: Mat<f64>,
}

impl ElementStiffness {
    pub(in crate::dynamic) fn new(initial: LocalMat) -> Self {
        Self {
            initial,
            basis: OnceLock::new(),
        }
    }

    pub(in crate::dynamic) fn delta(&self, tangent: &LocalMat) -> Result<Option<LocalMat>, String> {
        if tangent.data == self.initial.data {
            return Ok(None);
        }
        let basis = self
            .basis
            .get_or_init(|| Basis::new(&self.initial))
            .as_ref()
            .map_err(Clone::clone)?;
        basis.delta(tangent)
    }
}

impl Basis {
    fn new(initial: &LocalMat) -> Result<Self, String> {
        let n = initial.n;
        // 並進と回転の単位や部材長で、初期の剛体運動・解放の判定が変わらないようにする。
        let mut scale = Vec::with_capacity(n);
        for i in 0..n {
            let k = initial.get(i, i);
            if !k.is_finite() || k < 0.0 {
                return Err("減衰用の初期剛性の対角成分が不正です".into());
            }
            scale.push(if k > 0.0 { 1.0 / k.sqrt() } else { 1.0 });
        }
        let scaled = Mat::from_fn(n, n, |i, j| scale[i] * initial.get(i, j) * scale[j]);
        let eig = scaled
            .self_adjoint_eigen(Side::Lower)
            .map_err(|e| format!("減衰用の初期剛性の分解失敗: {e:?}"))?;
        let tol = n as f64 * f64::EPSILON * (0..n).map(|i| eig.S()[i].abs()).fold(1., f64::max);
        if (0..n).any(|i| !eig.S()[i].is_finite() || eig.S()[i] < -tol) {
            return Err("減衰用の初期剛性が半正定値ではありません".into());
        }
        let active: Vec<_> = (0..n).filter(|&i| eig.S()[i] > tol).collect();
        let displacement = Mat::from_fn(n, active.len(), |i, j| {
            let a = active[j];
            scale[i] * eig.U()[(i, a)] / eig.S()[a].sqrt()
        });
        let force = Mat::from_fn(n, active.len(), |i, j| {
            let a = active[j];
            eig.U()[(i, a)] * eig.S()[a].sqrt() / scale[i]
        });
        Ok(Self {
            displacement,
            force,
        })
    }

    fn delta(&self, tangent: &LocalMat) -> Result<Option<LocalMat>, String> {
        let n = tangent.n;
        let z = &self.displacement;
        if z.ncols() == 0 {
            return Ok(None);
        }
        let k = Mat::from_fn(n, n, |i, j| tangent.get(i, j));
        let relative = z.transpose() * &k * z;
        let eig = relative
            .self_adjoint_eigen(Side::Lower)
            .map_err(|e| format!("減衰用の接線剛性の分解失敗: {e:?}"))?;
        let spectral_scale = (0..z.ncols()).map(|i| eig.S()[i].abs()).fold(0., f64::max);
        let mut delta = None;
        for j in 0..z.ncols() {
            let ratio = eig.S()[j];
            if !ratio.is_finite() {
                return Err("減衰用の接線剛性比が非有限です".into());
            }
            // 回転したゼロ勾配は固有値の丸めで正にもなる。正の微小剛性を一律にゼロとみなさない。
            let ratio = if ratio.abs() <= n as f64 * f64::EPSILON * spectral_scale {
                let v = z * eig.U().col(j);
                let mut work = 0.;
                let mut magnitude = 0.;
                for a in 0..n {
                    for b in 0..n {
                        let term = v[a] * k[(a, b)] * v[b];
                        work += term;
                        magnitude += term.abs();
                    }
                }
                if work.abs() <= (n * n) as f64 * f64::EPSILON * magnitude {
                    0.
                } else {
                    work
                }
            } else {
                ratio
            };
            let Some(change) = super::stiffness_delta(1., ratio) else {
                continue;
            };
            let f = &self.force * eig.U().col(j);
            let dk = delta.get_or_insert_with(|| LocalMat::zeros(n));
            for row in 0..n {
                for col in 0..=row {
                    let value = dk.get(row, col) + change * f[row] * f[col];
                    dk.set(row, col, value);
                    dk.set(col, row, value);
                }
            }
        }
        Ok(delta)
    }
}
