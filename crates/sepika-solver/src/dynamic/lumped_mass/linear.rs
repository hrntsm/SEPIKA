//! 線形弾性の Newmark 法。隣接階間の全成分を含む対称帯行列を扱う。
use super::{energy, StickResponse};
use crate::dynamic::damping::stiffness_proportional_coefficient;
use crate::dynamic::timehistory::NewmarkMethod;
use sepika_math::solver::SolveError;

// 下三角を行別に対角から左へ格納する。W は対角を含む帯幅。
struct Band<const W: usize>(Vec<[f64; W]>);

impl<const W: usize> Band<W> {
    fn new(n: usize, value: impl Fn(usize, usize) -> f64) -> Self {
        Self(
            (0..n)
                .map(|i| std::array::from_fn(|d| if d <= i { value(i, i - d) } else { 0. }))
                .collect(),
        )
    }

    fn mul(&self, x: &[f64], y: &mut [f64]) {
        for (i, row) in self.0.iter().enumerate() {
            y[i] = row[0] * x[i];
            for d in 1..=i.min(W - 1) {
                y[i] += row[d] * x[i - d];
                y[i - d] += row[d] * x[i];
            }
        }
    }

    fn cholesky(mut self) -> Result<Self, SolveError> {
        for i in 0..self.0.len() {
            let start = i.saturating_sub(W - 1);
            for j in start..=i {
                let mut v = self.0[i][i - j];
                for k in start..j {
                    v -= self.0[i][i - k] * self.0[j][j - k];
                }
                if i == j {
                    if !v.is_finite() || v <= 0. {
                        return Err(SolveError::NonConvergence(format!(
                            "線形質点系の有効行列が正定値ではありません（自由度 {}）",
                            i + 1
                        )));
                    }
                    self.0[i][0] = v.sqrt();
                } else {
                    self.0[i][i - j] = v / self.0[j][0];
                }
            }
        }
        Ok(self)
    }

    fn solve(&self, x: &mut [f64]) {
        for (i, row) in self.0.iter().enumerate() {
            for d in 1..=i.min(W - 1) {
                x[i] -= row[d] * x[i - d];
            }
            x[i] /= row[0];
        }
        for (i, row) in self.0.iter().enumerate().rev() {
            x[i] /= row[0];
            for d in 1..=i.min(W - 1) {
                x[i - d] -= row[d] * x[i];
            }
        }
    }
}

pub(super) struct Linear<const W: usize> {
    mass: Band<W>,
    stiffness: Band<W>,
    factor: Band<W>,
    dt: f64,
    beta_dt2: f64,
    gamma_dt: f64,
    damping_s: f64,
    prev: Vec<f64>,
    temp: Vec<f64>,
    ma: Vec<f64>,
    cv: Vec<f64>,
    force: Vec<f64>,
}

impl<const W: usize> Linear<W> {
    pub fn new(
        n: usize,
        mass: impl Fn(usize, usize) -> f64,
        stiffness: impl Fn(usize, usize) -> f64,
        dt: f64,
        method: NewmarkMethod,
        h: f64,
        omega1: f64,
    ) -> Result<Self, SolveError> {
        let cfg = method.config();
        let beta_dt2 = cfg.beta * dt * dt;
        let gamma_dt = cfg.gamma * dt;
        let damping_s = stiffness_proportional_coefficient(h, omega1);
        let factor = Band::new(n, |i, j| {
            mass(i, j) + (beta_dt2 + gamma_dt * damping_s) * stiffness(i, j)
        })
        .cholesky()?;
        Ok(Self {
            mass: Band::new(n, mass),
            stiffness: Band::new(n, stiffness),
            factor,
            dt,
            beta_dt2,
            gamma_dt,
            damping_s,
            prev: vec![0.; n],
            temp: vec![0.; n],
            ma: vec![0.; n],
            cv: vec![0.; n],
            force: vec![0.; n],
        })
    }

    pub fn advance(
        &mut self,
        [u, v, a]: [&mut [f64]; 3],
        p: &[f64],
        step: usize,
        peak: &mut f64,
        work: &mut energy::Work,
        out: &mut StickResponse,
    ) -> Result<(), SolveError> {
        self.prev.copy_from_slice(u);
        for i in 0..p.len() {
            u[i] += self.dt * v[i] + (0.5 * self.dt * self.dt - self.beta_dt2) * a[i];
            v[i] += (self.dt - self.gamma_dt) * a[i];
            self.temp[i] = u[i] + self.damping_s * v[i];
        }
        self.stiffness.mul(&self.temp, a);
        for (ai, pi) in a.iter_mut().zip(p) {
            *ai = pi - *ai;
        }
        self.factor.solve(a);
        for i in 0..p.len() {
            u[i] += self.beta_dt2 * a[i];
            v[i] += self.gamma_dt * a[i];
        }
        self.stiffness.mul(u, &mut self.force);
        self.stiffness.mul(v, &mut self.cv);
        self.mass.mul(a, &mut self.ma);
        for (i, pi) in p.iter().enumerate() {
            self.cv[i] *= self.damping_s;
            self.temp[i] = pi - self.ma[i] - self.cv[i] - self.force[i];
        }
        if !super::check_residual(&self.temp, p, &self.ma, &self.cv, peak, step, self.dt)?.0 {
            return Err(SolveError::NonConvergence(format!(
                "線形質点系のステップ {step}・時刻 {} s で釣合い残差が許容値を超えました",
                step as f64 * self.dt
            )));
        }
        self.mass.mul(v, &mut self.temp);
        let kinetic_n_mm = 0.5
            * self
                .temp
                .iter()
                .zip(v.iter())
                .map(|(mv, v)| mv * v)
                .sum::<f64>();
        work.record(
            out,
            energy::Step {
                previous: &self.prev,
                displacement: u,
                input: p,
                damping: &self.cv,
                restoring: &self.force,
                kinetic_n_mm,
            },
            std::iter::empty(),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::super::{
        lumped_mass_response_with_modes, LumpedMassModel, LumpedMassType, StoryStick,
        StoryTrilinear,
    };
    use super::NewmarkMethod;
    use sepika_core::ids::StoryId;

    #[test]
    fn 二層の平均加速度法で層間変位と絶対加速度と層せん断力を解く() {
        let stories = [(2., 4.), (1., 2.)]
            .into_iter()
            .enumerate()
            .map(|(i, (mass, k))| StoryStick {
                story: StoryId(i as u32),
                mass,
                height: 3000.,
                skeleton: StoryTrilinear::elastic(k),
            })
            .collect();
        let mut lm = LumpedMassModel::from_stories(LumpedMassType::EquivalentShear, stories);
        lm.nonlinear = false;
        let (_, out) =
            lumped_mass_response_with_modes(&lm, 2, &[0., -10.], 1., NewmarkMethod::Average, 0.)
                .unwrap();
        // 初回の釣合い [14, -2; -2, 6] u = [20, 10] より u = [7/4, 9/4]。
        for (i, (drift, accel, shear)) in [(1.75, -3., 7.), (0.5, -1., 1.)].into_iter().enumerate()
        {
            let s = out.directional[0][i].samples[1];
            assert!((s.drift_mm - drift).abs() < 1e-12);
            assert!((s.absolute_accel_mm_s2 - accel).abs() < 1e-12);
            assert!((s.inertia_shear_n - shear).abs() < 1e-12);
            assert!((s.restoring_shear_n - shear).abs() < 1e-12);
        }
        assert!(out.energy_residual_ratio().unwrap() < 1e-12);
    }
}
