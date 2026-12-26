//! 相対運動の仕事とエネルギー。収束した試行状態だけを記録する。
use super::StickResponse;
use sepika_material::HysteresisMaterial;
use sepika_math::solver::SolveError;

/// 初期静止からの累積仕事と現在のエネルギー [N·mm]。正の入力は系に流入する向き。
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct EnergySample {
    pub input_n_mm: f64,
    pub kinetic_n_mm: f64,
    pub damping_n_mm: f64,
    pub restoring_n_mm: f64,
    /// 除荷で回収できるひずみエネルギー。ゼロ点を定められない場合は None。
    pub elastic_n_mm: Option<f64>,
}

impl EnergySample {
    /// 復元力仕事に含まれる履歴吸収分 [N·mm]。離散化誤差も含め、負値も保つ。
    pub fn hysteretic_n_mm(&self) -> Option<f64> {
        self.elastic_n_mm.map(|e| self.restoring_n_mm - e)
    }

    /// 入力仕事から運動エネルギー、減衰仕事と復元力仕事を引いた符号付き残差 [N·mm]。
    pub fn residual_n_mm(&self) -> f64 {
        self.input_n_mm - self.kinetic_n_mm - self.damping_n_mm - self.restoring_n_mm
    }
}

impl StickResponse {
    /// 最大絶対収支残差 / 最大絶対入力仕事。無入力・未収束時は None。
    pub fn energy_residual_ratio(&self) -> Option<f64> {
        let mut input = 0.0_f64;
        let mut residual = 0.0_f64;
        for e in &self.energy {
            input = input.max(e.input_n_mm.abs());
            residual = residual.max(e.residual_n_mm().abs());
        }
        if input > 0. {
            Some(residual / input)
        } else {
            None
        }
    }
}

pub(super) struct Work {
    input: Vec<f64>,
    damping: Vec<f64>,
    restoring: Vec<f64>,
}

pub(super) struct Step<'a> {
    pub previous: &'a [f64],
    pub displacement: &'a [f64],
    pub input: &'a [f64],
    pub damping: &'a [f64],
    pub restoring: &'a [f64],
    pub kinetic_n_mm: f64,
}

pub(super) fn kinetic_diagonal(mass: &[f64], v: &[f64]) -> f64 {
    0.5 * mass.iter().zip(v).map(|(m, v)| m * v * v).sum::<f64>()
}

impl Work {
    pub fn new(input: Vec<f64>) -> Self {
        Self {
            damping: vec![0.; input.len()],
            restoring: vec![0.; input.len()],
            input,
        }
    }

    pub fn record<'a>(
        &mut self,
        out: &mut StickResponse,
        s: Step<'_>,
        springs: impl Iterator<Item = &'a HysteresisMaterial>,
    ) -> Result<(), SolveError> {
        let Some(mut e) = out.energy.last().copied() else {
            return Ok(());
        };
        let mut elastic = 0.;
        for i in 0..s.displacement.len() {
            let du = s.displacement[i] - s.previous[i];
            e.input_n_mm += 0.5 * (self.input[i] + s.input[i]) * du;
            e.damping_n_mm += 0.5 * (self.damping[i] + s.damping[i]) * du;
            e.restoring_n_mm += 0.5 * (self.restoring[i] + s.restoring[i]) * du;
            elastic += 0.5 * s.displacement[i] * s.restoring[i];
        }
        self.input.copy_from_slice(s.input);
        self.damping.copy_from_slice(s.damping);
        self.restoring.copy_from_slice(s.restoring);
        e.kinetic_n_mm = s.kinetic_n_mm;
        // 全自由度の uᵀf/2 に含まれるせん断ばねの Qδ/2 だけを、除荷三角形 Q(δ−δ₀)/2 に置換。
        e.elastic_n_mm = springs
            .map(|spring| spring.trial_peak_unloading())
            .try_fold(elastic, |sum, point| {
                let (q, zero) = point?;
                Some(sum - 0.5 * q * zero)
            });
        if ![
            e.input_n_mm,
            e.damping_n_mm,
            e.kinetic_n_mm,
            e.restoring_n_mm,
            e.residual_n_mm(),
            e.elastic_n_mm.unwrap_or_default(),
            e.hysteretic_n_mm().unwrap_or_default(),
        ]
        .iter()
        .all(|x| x.is_finite())
        {
            return Err(SolveError::NonConvergence(format!(
                "質点系のエネルギーがステップ {} で非有限です。",
                out.energy.len()
            )));
        }
        out.energy.push(e);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::super::{
        lumped_mass_response_with_modes, LumpedMassModel, LumpedMassType, StoryStick,
        StoryTrilinear,
    };
    use crate::dynamic::timehistory::NewmarkMethod::{Average, Linear};
    use sepika_core::ids::StoryId;

    fn model(mk: &[(f64, f64)]) -> LumpedMassModel {
        let stories = mk
            .iter()
            .enumerate()
            .map(|(i, &(mass, k))| StoryStick {
                story: StoryId(i as u32),
                mass,
                height: 3000.,
                skeleton: StoryTrilinear::elastic(k),
            })
            .collect();
        LumpedMassModel::from_stories(LumpedMassType::EquivalentShear, stories)
    }

    fn close(x: f64, y: f64) {
        assert!((x - y).abs() < 1e-8 * y.abs().max(1.), "{x} != {y}");
    }

    #[test]
    fn 終端を延長しても共通部分の応答と仕事は不変で最終点を落とさない() {
        let lm = model(&[(1., 100.)]);
        for method in [Linear, Average] {
            let run = |g: &[f64]| {
                lumped_mass_response_with_modes(&lm, 1, g, 0.1, method, 0.)
                    .unwrap()
                    .1
            };
            let short = run(&[0., 0., -700.]);
            let long = run(&[0., 0., -700., 0., 0.]);
            assert_eq!(short.time, [0., 0.1, 0.2]);
            assert_eq!(short.energy, long.energy[..3]);
            assert_eq!(short.roof_disp, long.roof_disp[..3]);
            let v = short.directional[0][0].velocity_mm_s;
            close(v.time_s, 0.2);
            let e = short.energy[2];
            if matches!(method, Linear) {
                close(v.magnitude, 30.);
                close(e.input_n_mm, 350.);
                close(e.kinetic_n_mm, 450.);
                close(e.elastic_n_mm.unwrap(), 50.);
                close(e.residual_n_mm(), -150.);
                close(short.energy_residual_ratio().unwrap(), 3. / 7.);
                close(run(&[-700., 0.]).energy[1].input_n_mm, 700.);
            } else {
                close(v.magnitude, 28.);
                close(e.residual_n_mm(), 0.);
            }
            assert_eq!(run(&[0., 0.]).energy_residual_ratio(), None);
        }
    }

    #[test]
    fn 平均加速度法で減衰仕事と運動とひずみの配分を検算する() {
        // 変位 0,1,0、速度 0,20,−40、c=1。
        let lm = model(&[(1., 100.)]);
        let (_, r) =
            lumped_mass_response_with_modes(&lm, 1, &[0., -520., 1640.], 0.1, Average, 0.05)
                .unwrap();
        for (e, [input, kinetic, damping, strain]) in r.energy.iter().zip([
            [0., 0., 0., 0.],
            [260., 200., 10., 50.],
            [820., 800., 20., 0.],
        ]) {
            close(e.input_n_mm, input);
            close(e.kinetic_n_mm, kinetic);
            close(e.damping_n_mm, damping);
            close(e.elastic_n_mm.unwrap(), strain);
            close(e.hysteretic_n_mm().unwrap(), 0.);
            close(e.residual_n_mm(), 0.);
        }
    }

    #[test]
    fn 最大点指向の除荷で回収できる仕事を履歴吸収に含めない() {
        let mut lm = model(&[(1., 10.)]);
        lm.stories[0].skeleton = StoryTrilinear {
            k1: 10.,
            d1: 1.,
            q1: 10.,
            d2: 3.,
            q2: 20.,
            d3: 7.,
            q3: 30.,
        };
        // 変位 0,1,3,1、復元力 0,10,20,5。除荷線は 1/3 mm で力がゼロ。
        let (_, r) =
            lumped_mass_response_with_modes(&lm, 1, &[0., -14., -16., 7.], 1., Average, 0.)
                .unwrap();
        let peak = r.energy[2];
        let end = r.energy[3];
        close(peak.restoring_n_mm, 35.);
        close(peak.elastic_n_mm.unwrap(), 80. / 3.);
        close(end.restoring_n_mm, 10.);
        close(end.elastic_n_mm.unwrap(), 5. / 3.);
        for e in [peak, end] {
            close(e.hysteretic_n_mm().unwrap(), 25. / 3.);
            close(e.residual_n_mm(), 0.);
        }
    }

    #[test]
    fn 線形加速度法の多質点の収支残差は端点の相対加速度で決まる() {
        let lm = model(&[(200., 40000.), (100., 20000.)]);
        let wave = [100., -700., 200., -300., 0., 0.];
        for dt in [0.02, 0.01] {
            let (_, r) = lumped_mass_response_with_modes(&lm, 2, &wave, dt, Linear, 0.02).unwrap();
            // Δu−平均速度×Δt = −Δa×Δt²/12。慣性力の仕事と運動エネルギー差を全区間で相殺。
            for (i, g) in wave.iter().enumerate() {
                let a = |j: usize| r.directional[0][j].samples[i].absolute_accel_mm_s2 - g;
                let expected = dt * dt / 24.
                    * (300. * 100_f64.powi(2) - 200. * a(0).powi(2) - 100. * a(1).powi(2));
                close(r.energy[i].residual_n_mm(), expected);
            }
        }
    }

    #[test]
    fn 二質点の剛性比例減衰を二つの自由振動の対数減衰率で検算する() {
        // 固有円振動数10,20、モード [1/2,1] と [−1,1]。短い入力後に質量直交分解する。
        let lm = model(&[(200., 40000.), (100., 20000.)]);
        let mut g = vec![0.; 3401];
        g[1] = -1000.;
        for h in [0., 0.01, 0.02, 0.03, 0.05, 0.1] {
            for method in [Linear, Average] {
                let (_, r) =
                    lumped_mass_response_with_modes(&lm, 2, &g, 0.0005, method, h).unwrap();
                for (j, expected) in [h, 2. * h].into_iter().enumerate() {
                    close(r.initial_modal_damping[j], expected);
                    let q: Vec<_> = r
                        .floor_disp
                        .iter()
                        .map(|u| {
                            if j == 0 {
                                u[0][0] + u[1][0]
                            } else {
                                2. * u[0][0] - u[1][0]
                            }
                        })
                        .collect();
                    let peaks: Vec<_> = q[2..]
                        .windows(3)
                        .filter(|p| p[1] > 0. && p[0] < p[1] && p[1] >= p[2])
                        .map(|p| p[1])
                        .collect();
                    let delta = (peaks[0] / peaks[1]).ln();
                    let measured = delta / delta.hypot(std::f64::consts::TAU);
                    assert!(
                        (measured - expected).abs() < 1e-5,
                        "{measured} != {expected}"
                    );
                }
            }
        }
    }
}
