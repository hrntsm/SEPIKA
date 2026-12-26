use super::model::LumpedMassModel;
use super::StickResponse;
use sepika_core::units::to_internal::mass_to_weight_n;
use sepika_math::solver::SolveError;

/// 絶対値最大と最初の発生時刻 [s]。単位は各応答量に従う。
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ResponsePeak {
    pub magnitude: f64,
    pub time_s: f64,
}

impl ResponsePeak {
    fn observe(&mut self, value: f64, time_s: f64) {
        if value.abs() > self.magnitude {
            self.magnitude = value.abs();
            self.time_s = time_s;
        }
    }
}

/// 一方向の符号付き応答。階は質量重心、層間変位は剛心位置。
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct StorySample {
    pub velocity_mm_s: f64,
    pub absolute_accel_mm_s2: f64,
    pub drift_mm: f64,
    pub restoring_shear_n: f64,
    pub inertia_shear_n: f64,
    /// 当該層下端まわりの層復元力による転倒モーメント [N·mm]。
    pub overturning_n_mm: f64,
}

/// 層・方向別の応答。初期点から全積分点を時刻列と同順に格納する。
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct StoryResponse {
    pub samples: Vec<StorySample>,
    pub displacement_mm: ResponsePeak,
    pub velocity_mm_s: ResponsePeak,
    pub absolute_accel_mm_s2: ResponsePeak,
    pub drift_mm: ResponsePeak,
    pub drift_angle_rad: ResponsePeak,
    pub restoring_shear_n: ResponsePeak,
    pub inertia_shear_n: ResponsePeak,
    /// 層復元力を当該層以上の質量相当重量で除した係数。
    pub shear_coefficient: ResponsePeak,
    pub overturning_n_mm: ResponsePeak,
}

impl StoryResponse {
    pub(super) fn initial(count: usize) -> Self {
        let mut samples = Vec::with_capacity(count);
        samples.push(StorySample::default());
        Self {
            samples,
            ..Self::default()
        }
    }

    pub(super) fn start_sample(&mut self, drift_mm: f64, restoring_shear_n: f64) {
        self.samples.push(StorySample {
            drift_mm,
            restoring_shear_n,
            ..Default::default()
        });
    }
}

impl StickResponse {
    pub(super) fn record_frame(
        &mut self,
        lm: &LumpedMassModel,
        time_s: f64,
        frame: Vec<[f64; 3]>,
        velocity: &[f64],
        acceleration: &[f64],
        ground_mm_s2: f64,
    ) -> Result<(), SolveError> {
        let input_axis = lm.dir.horizontal_index();
        let stride = velocity.len() / lm.stories.len();
        for (axis, rows) in self.directional.iter_mut().enumerate() {
            let mut total_weight_n = 0.0;
            let mut inertia_n = 0.0;
            let mut moment_n_mm = 0.0;
            for (i, row) in rows.iter_mut().enumerate().rev() {
                let story = &lm.stories[i];
                let dof = i * stride + if lm.is_spatial() { axis } else { 0 };
                let s = row.samples.last_mut().expect("層応答の記録先");
                s.velocity_mm_s = velocity[dof];
                s.absolute_accel_mm_s2 = acceleration[dof]
                    + if axis == input_axis {
                        ground_mm_s2
                    } else {
                        0.0
                    };
                total_weight_n += mass_to_weight_n(story.mass);
                inertia_n -= story.mass * s.absolute_accel_mm_s2;
                // 層ごとの最大値を足すと、異なる時刻の力を重ねることになる。
                moment_n_mm += s.restoring_shear_n * story.height;
                s.inertia_shear_n = inertia_n;
                s.overturning_n_mm = moment_n_mm;
                let angle = s.drift_mm / story.height;
                let coefficient = s.restoring_shear_n / total_weight_n;
                if ![
                    frame[i][axis],
                    s.velocity_mm_s,
                    s.absolute_accel_mm_s2,
                    inertia_n,
                    moment_n_mm,
                    angle,
                    coefficient,
                    total_weight_n,
                ]
                .iter()
                .all(|x| x.is_finite())
                {
                    return Err(SolveError::NonConvergence(format!(
                        "質点系時刻歴の第{}層・時刻 {time_s} s で応答が非有限です。",
                        i + 1
                    )));
                }
                row.displacement_mm.observe(frame[i][axis], time_s);
                row.velocity_mm_s.observe(s.velocity_mm_s, time_s);
                row.absolute_accel_mm_s2
                    .observe(s.absolute_accel_mm_s2, time_s);
                row.drift_mm.observe(s.drift_mm, time_s);
                row.drift_angle_rad.observe(angle, time_s);
                row.restoring_shear_n.observe(s.restoring_shear_n, time_s);
                row.inertia_shear_n.observe(inertia_n, time_s);
                row.shear_coefficient.observe(coefficient, time_s);
                row.overturning_n_mm.observe(moment_n_mm, time_s);
            }
        }
        self.time.push(time_s);
        self.roof_disp.push(frame[frame.len() - 1][input_axis]);
        self.floor_disp.push(frame);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dynamic::lumped_mass::{
        lumped_mass_time_history, LumpedMassType, StoryStick, StoryTrilinear,
    };
    use crate::statics::analysis::SeismicDir;
    use sepika_core::ids::StoryId;

    fn story(i: u32, mass: f64, height: f64, k: f64) -> StoryStick {
        StoryStick {
            story: StoryId(i),
            mass,
            height,
            skeleton: StoryTrilinear::elastic(k),
        }
    }
    fn close(x: f64, y: f64) {
        assert!((x - y).abs() <= 1e-10 * y.abs().max(1.), "{x} != {y}");
    }

    #[test]
    fn 線形加速度法は初期地動と自由振動と終端の荷重を別々に扱う() {
        use crate::dynamic::timehistory::NewmarkMethod;
        let lm = LumpedMassModel::from_stories(
            LumpedMassType::EquivalentShear,
            vec![story(0, 1., 3000., 100.)],
        );
        // m=1、k=100、dt=0.1 の変位更新式で初期相対加速度 700 と終端荷重 700 を区別する。
        for (ag, u, v) in [
            ([-700., 0., 0.], [0., 2., 23. / 7.], [0., 25., -10. / 7.]),
            ([0., 0., -700.], [0., 0., 1.], [0., 0., 30.]),
        ] {
            let (_, r) = super::super::lumped_mass_response_with_modes(
                &lm,
                1,
                &ag,
                0.1,
                NewmarkMethod::Linear,
                0.0,
            )
            .unwrap();
            assert_eq!(r.time, [0., 0.1, 0.2]);
            for (i, s) in r.directional[0][0].samples.iter().enumerate() {
                close(s.drift_mm, u[i]);
                close(s.velocity_mm_s, v[i]);
                close(s.absolute_accel_mm_s2, -100. * u[i]);
            }
        }
    }

    #[test]
    fn 無減衰の正弦波共振は一周期で解析解に近づく() {
        use crate::dynamic::timehistory::NewmarkMethod;
        use std::f64::consts::PI;
        let lm = LumpedMassModel::from_stories(
            LumpedMassType::EquivalentShear,
            vec![story(0, 1., 3000., 100.)],
        );
        // u'' + 100u = −100 sin(10t) の静止解は (10t cos(10t) − sin(10t))/2。
        for method in [NewmarkMethod::Linear, NewmarkMethod::Average] {
            let mut errors = Vec::new();
            for n in [80, 320] {
                let ag: Vec<_> = (0..=n)
                    .map(|i| 100. * (2. * PI * i as f64 / n as f64).sin())
                    .collect();
                let (_, r) = super::super::lumped_mass_response_with_modes(
                    &lm,
                    1,
                    &ag,
                    PI / (5. * n as f64),
                    method,
                    0.0,
                )
                .unwrap();
                assert_eq!(r.non_converged_steps, 0);
                errors.push((r.roof_disp[n] - PI).abs());
            }
            assert!(
                errors[1] < 0.001 && errors[1] < errors[0] / 10.,
                "{errors:?}"
            );
        }
    }

    #[test]
    fn 不整形五層の一歩応答は一次だけを表示しても全層の釣合いを満たす() {
        use crate::dynamic::timehistory::NewmarkMethod;
        let lm = LumpedMassModel::from_stories(
            LumpedMassType::EquivalentShear,
            vec![
                story(0, 1., 4800., 1900.),
                story(1, 2., 3600., 5600.),
                story(2, 1., 3100., 2400.),
                story(3, 1., 3600., 1200.),
                story(4, 1., 3100., 400.),
            ],
        );
        // (K+400M)u = 3600M1 の解は下層から 4,5,6,7,8 mm。
        for count in [1, 5] {
            let (m, r) = super::super::lumped_mass_response_with_modes(
                &lm,
                count,
                &[0., -3600.],
                0.1,
                NewmarkMethod::Average,
                0.,
            )
            .unwrap();
            assert_eq!(m.period.len(), count);
            assert_eq!(r.non_converged_steps, 0);
            for (i, q) in [7600., 5600., 2400., 1200., 400.].into_iter().enumerate() {
                close(r.floor_disp[1][i][0], 4. + i as f64);
                close(r.directional[0][i].samples[1].restoring_shear_n, q);
                close(r.directional[0][i].samples[1].inertia_shear_n, q);
            }
            close(r.directional[0][0].overturning_n_mm.magnitude, 69640000.);
        }
    }

    #[test]
    fn 線形加速度法の減衰付き共振変位は二パーセントと五パーセントの解析解を区別する() {
        use crate::dynamic::timehistory::NewmarkMethod;
        use std::f64::consts::TAU;
        let lm = LumpedMassModel::from_stories(
            LumpedMassType::EquivalentShear,
            vec![story(0, 1., 3000., 100.)],
        );
        let ag: Vec<_> = (0..=400)
            .map(|i| 1000. * (TAU * i as f64 / 400.).sin())
            .collect();
        // 減衰付き一自由度系の正弦波強制振動解。初期静止から固有周期 1 周期後。
        for (h, expected_mm) in [(0.02, 29.52787241666), (0.05, 26.99072289279)] {
            let (_, r) = super::super::lumped_mass_response_with_modes(
                &lm,
                1,
                &ag,
                TAU / 4000.,
                NewmarkMethod::Linear,
                h,
            )
            .unwrap();
            assert!((r.roof_disp[400] - expected_mm).abs() < 0.002);
        }
    }

    #[test]
    fn 減衰力を層復元力と区別し速度と絶対加速度の符号と発生時刻を保つ() {
        let mut lm = LumpedMassModel::from_stories(
            LumpedMassType::EquivalentShear,
            vec![story(0, 1., 3000., 100.)],
        );
        lm.dir = SeismicDir::Y;
        // c=1、変位 0→1→0 mm。平均加速度法の各時刻で慣性力と復元力、減衰力を釣り合わせる。
        let r = lumped_mass_time_history(&lm, &[0., -520., 1640.], 0.1, 0.05).unwrap();
        assert_eq!(r.non_converged_steps, 0);
        assert!(r.directional[0].is_empty());
        let y = &r.directional[1][0];
        assert_eq!(y.samples.len(), 3);
        assert_eq!(y.samples[0], StorySample::default());
        for (s, [v, a, q, qi]) in y
            .samples
            .iter()
            .skip(1)
            .zip([[20., -120., 100., 120.], [-40., 40., 0., -40.]])
        {
            close(s.velocity_mm_s, v);
            close(s.absolute_accel_mm_s2, a);
            close(s.restoring_shear_n, q);
            close(s.inertia_shear_n, qi);
            close(s.inertia_shear_n, s.restoring_shear_n + s.velocity_mm_s);
        }
        close(y.velocity_mm_s.magnitude, 40.);
        close(y.velocity_mm_s.time_s, 0.2);
        close(y.absolute_accel_mm_s2.magnitude, 120.);
        close(y.absolute_accel_mm_s2.time_s, 0.1);
        close(y.shear_coefficient.magnitude, 100. / 9806.65);
        close(y.overturning_n_mm.magnitude, 300000.);
        close(y.drift_angle_rad.magnitude, 1. / 3000.);
    }

    #[test]
    fn 一歩で第一折点を越えても同じ時刻の復元力と絶対加速度が釣り合う() {
        let mut layer = story(0, 1., 3000., 100.);
        layer.skeleton = StoryTrilinear {
            k1: 100.,
            d1: 1.,
            q1: 100.,
            d2: 3.,
            q2: 150.,
            d3: 8.,
            q3: 155.,
        };
        let mut lm = LumpedMassModel::from_stories(LumpedMassType::EquivalentShear, vec![layer]);
        lm.nonlinear = true;
        // 第二勾配上の変位 2 mm で復元力 125 N、平均加速度法の相対加速度 800 mm/s²。
        let r = lumped_mass_time_history(&lm, &[0., -925.], 0.1, 0.).unwrap();
        assert_eq!(r.non_converged_steps, 0);
        let s = r.directional[0][0].samples[1];
        close(s.drift_mm, 2.);
        close(s.velocity_mm_s, 40.);
        close(s.absolute_accel_mm_s2, -125.);
        close(s.restoring_shear_n, 125.);
        close(s.inertia_shear_n, 125.);
        close(s.overturning_n_mm, 375000.);
    }

    #[test]
    fn 不等質量と不等階高の各層下端で上層を含めて集計する() {
        let lm = LumpedMassModel::from_stories(
            LumpedMassType::EquivalentShear,
            vec![story(0, 2., 3000., 700.), story(1, 1., 4000., 200.)],
        );
        // dt=0.1 s の有効剛性 [[1700,-200],[-200,600]]、外力 [1400,700]、変位 [1,1.5]。
        let r = lumped_mass_time_history(&lm, &[0., -700.], 0.1, 0.).unwrap();
        let [lower, upper] = r.directional[0].as_slice() else {
            panic!()
        };
        close(lower.samples[1].absolute_accel_mm_s2, -300.);
        close(upper.samples[1].absolute_accel_mm_s2, -100.);
        close(lower.inertia_shear_n.magnitude, 700.);
        close(upper.inertia_shear_n.magnitude, 100.);
        close(lower.shear_coefficient.magnitude, 700. / 29419.95);
        close(upper.shear_coefficient.magnitude, 100. / 9806.65);
        close(lower.overturning_n_mm.magnitude, 2_500_000.);
        close(upper.overturning_n_mm.magnitude, 400_000.);
        close(upper.drift_angle_rad.magnitude, 0.000125);
    }

    #[test]
    fn 転倒モーメントは同時刻の符号付き層せん断力を積算し同値なら初回を採る() {
        let lm = LumpedMassModel::from_stories(
            LumpedMassType::EquivalentShear,
            vec![story(0, 1., 3000., 1.), story(1, 1., 4000., 1.)],
        );
        let modal = super::super::lumped_mass_eigen(&lm, 1).unwrap();
        let mut r = StickResponse::with_initial_frame(&lm, 4, &modal, 0.);
        for (i, [a, b]) in [[100., -50.], [20., 60.], [-20., -60.]]
            .into_iter()
            .enumerate()
        {
            r.record_story_peaks(0, [a, 0.], [a, 0.]);
            r.record_story_peaks(1, [b, 0.], [b, 0.]);
            r.record_frame(
                &lm,
                (i + 1) as f64,
                vec![[a, 0., 0.], [a + b, 0., 0.]],
                &[0.; 2],
                &[0.; 2],
                0.,
            )
            .unwrap();
        }
        let x = &r.directional[0][0];
        close(x.samples[1].overturning_n_mm, 100_000.);
        close(x.samples[3].overturning_n_mm, -300_000.);
        close(x.overturning_n_mm.magnitude, 300_000.);
        close(x.overturning_n_mm.time_s, 2.);
        close(x.restoring_shear_n.time_s, 1.);
    }

    #[test]
    fn 初期点だけなら非零の地動でも絶対加速度はゼロで不正な階高は拒否する() {
        let mut lm = LumpedMassModel::from_stories(
            LumpedMassType::EquivalentShear,
            vec![story(0, 1., 3000., 100.)],
        );
        let r = lumped_mass_time_history(&lm, &[80.], 0.01, 0.).unwrap();
        assert_eq!(r.directional[0][0].samples, [StorySample::default()]);
        for h in [0., -1., f64::NAN, f64::INFINITY] {
            lm.stories[0].height = h;
            assert!(lumped_mass_time_history(&lm, &[0., 1.], 0.01, 0.).is_err());
        }
    }
}
