//! 質点系（串団子）モデルの生成（せん断型多質点系、構造力学）。
//!
//! 立体フレームのプッシュオーバー結果から層ごとの Q-δ 関係を等包絡面積則でトリリニア骨格へ縮約する。

mod bending;
mod eigen;
mod energy;
mod identification;
mod linear;
mod model;
pub mod reduction;
mod response;
mod spatial;
mod time_history;

pub use bending::{bending_drifts, bending_shear_element, bending_shear_time_history};
pub use eigen::{lumped_mass_eigen, LumpedMassModal, ModalParticipation};
pub use energy::EnergySample;
pub use identification::{
    identify_story_trilinear, StoryFit, StoryFitError, StoryFitMethod, StoryFitOptions,
    ThirdStiffness,
};
pub use model::{
    build_lumped_mass_model, LumpedMassModel, LumpedMassType, LumpedStiffnessSource, StickDim,
    StoryBending, StoryIdentification, StorySpatial, StoryStick, StoryTrilinear,
};
pub use response::{ResponsePeak, StoryResponse, StorySample};
pub use time_history::{
    lumped_mass_response_with_modes, lumped_mass_time_history, StickDirPeaks, StickResponse,
    STICK_NEWTON,
};

/// 下層から並ぶ層剛性のせん断型剛性行列の第 i 行を [下対角, 主対角, 上対角] で返す。
fn shear_stiffness_row(k: &[f64], i: usize) -> [f64; 3] {
    shear_row(i, k[i], k.get(i + 1).copied().unwrap_or(0.0))
}

fn shear_row(i: usize, current: f64, above: f64) -> [f64; 3] {
    [if i == 0 { 0.0 } else { -current }, current + above, -above]
}

fn add_outer(k: &mut [f64], nd: usize, b: &[(usize, f64)], c: f64) {
    for &(i, x) in b {
        for &(j, y) in b {
            k[i * nd + j] += c * x * y;
        }
    }
}

fn modal_stiffness(k: &[f64], mode: &[f64]) -> f64 {
    k.chunks_exact(mode.len())
        .zip(mode)
        .map(|(row, u)| u * row.iter().zip(mode).map(|(k, v)| k * v).sum::<f64>())
        .sum()
}

fn dynamic_residual(p: &[f64], ma: &[f64], cv: &[f64], internal: &[f64]) -> Vec<f64> {
    (0..p.len())
        .map(|i| p[i] - ma[i] - cv[i] - internal[i])
        .collect()
}

fn check_residual(
    r: &[f64],
    p: &[f64],
    ma: &[f64],
    cv: &[f64],
    peak_scale: &mut f64,
    step: usize,
    dt: f64,
) -> Result<(bool, f64), sepika_math::solver::SolveError> {
    use crate::common::newton::{dynamic_force_scale, dynamic_reference_norm};
    let scale = dynamic_force_scale(p, ma, cv);
    *peak_scale = peak_scale.max(scale);
    let reference = dynamic_reference_norm(scale, *peak_scale);
    let norm = crate::common::newton::l2_norm(r);
    if !norm.is_finite() || !reference.is_finite() {
        return Err(sepika_math::solver::SolveError::NonConvergence(format!("質点系時刻歴 step {step}・時刻 {} s の釣合い残差または基準値が非有限です。積分法と時間刻みを確認してください。", step as f64*dt)));
    }
    Ok((
        STICK_NEWTON.converged(norm, reference),
        STICK_NEWTON.tol * reference,
    ))
}

/// 質点系解析の保存用結果（モデル・固有値・時刻歴）。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct LumpedMassResult {
    pub model: LumpedMassModel,
    pub modal: LumpedMassModal,
    #[serde(default)]
    pub response: Option<StickResponse>,
}

/// 非線形質点系を成立させられなかった診断。解析モデル・応答値を含まない。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct LumpedMassIdentificationFailure {
    pub reason: String,
    pub model_type: LumpedMassType,
    pub dim: StickDim,
    /// 同定に失敗した対象方向。入力の加振方向とは独立。
    pub dir: crate::statics::analysis::SeismicDir,
    pub fit_method: StoryFitMethod,
    pub manual_intervals: Vec<sepika_core::model::LumpedSkeletonInterval>,
    pub source_targets: Vec<(
        crate::statics::analysis::SeismicDir,
        Option<crate::nonlinear::pushover::PushoverTarget>,
    )>,
}

impl std::fmt::Display for LumpedMassIdentificationFailure {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.reason)
    }
}

#[cfg(test)]
use sepika_core::ids::StoryId;
#[cfg(test)]
use time_history::fundamental_omega;

#[cfg(test)]
fn elastic_story(id: u32, mass_t: f64, height_mm: f64, k_n_per_mm: f64) -> StoryStick {
    StoryStick {
        story: StoryId(id),
        mass: mass_t,
        height: height_mm,
        skeleton: StoryTrilinear::elastic(k_n_per_mm),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::statics::analysis::SeismicDir;

    #[test]
    fn zero_increment_actual_planar_and_spatial_xy_solvers_report_independent_shear() {
        let sk = StoryTrilinear {
            k1: 1000.0,
            d1: 0.01,
            q1: 10.0,
            d2: 0.02,
            q2: 20.0,
            d3: 0.04,
            q3: 30.0,
        };
        // m=1、dt=1、減衰0のNewmark釣合いで、変位[-.03,-.03,-.04]に対応する加速度。
        let acceleration = [0.0, 25.12, 24.64, 30.64];
        for dim in [StickDim::Planar, StickDim::Spatial] {
            for dir in [SeismicDir::X, SeismicDir::Y] {
                let lm = LumpedMassModel {
                    identifications: Vec::new(),
                    bending: Vec::new(),
                    model_type: LumpedMassType::EquivalentShear,
                    stories: vec![StoryStick {
                        story: StoryId(0),
                        mass: 1.0,
                        height: 3000.0,
                        skeleton: sk,
                    }],
                    dim,
                    stiffness_source: LumpedStiffnessSource::StoryQd,
                    dir,
                    nonlinear: true,
                    spatial: if dim == StickDim::Spatial {
                        vec![StorySpatial {
                            j: 1.0,
                            mass_xy: [0.0, 0.0],
                            rigidity_xy: [0.0, 0.0],
                            k1_x: 1000.0,
                            k1_y: 1000.0,
                            kr: 1.0,
                            skeleton_x: sk,
                            skeleton_y: sk,
                        }]
                    } else {
                        vec![]
                    },
                };
                let response = lumped_mass_time_history(&lm, &acceleration, 1.0, 0.0).unwrap();
                assert_eq!(response.non_converged_steps, 0);
                assert_eq!(response.roof_disp.len(), 4);
                for (got, expected) in response.roof_disp.iter().zip([0.0, -0.03, -0.03, -0.04]) {
                    assert!((got - expected).abs() < 1e-10, "{dim:?}/{dir:?}: {got}");
                }
                assert!((response.story_peak_shear[0] - 30.0).abs() < 1e-8);
                let (active, inactive) = match dir {
                    SeismicDir::X => (&response.shear_dir.x, &response.shear_dir.y),
                    SeismicDir::Y => (&response.shear_dir.y, &response.shear_dir.x),
                };
                assert!((active[0] - 30.0).abs() < 1e-8);
                assert_eq!(inactive[0], 0.0);
            }
        }
    }

    #[test]
    fn instantaneous_samples_match_independent_newmark_in_planar_spatial_and_xy() {
        for dim in [StickDim::Planar, StickDim::Spatial] {
            for dir in [SeismicDir::X, SeismicDir::Y] {
                let mut lm = LumpedMassModel::from_stories(
                    LumpedMassType::EquivalentShear,
                    vec![elastic_story(0, 1.0, 3000.0, 40.0)],
                );
                lm.dir = dir;
                lm.dim = dim;
                if dim == StickDim::Spatial {
                    lm.spatial = vec![StorySpatial {
                        j: 1.0,
                        mass_xy: [0.0; 2],
                        rigidity_xy: [0.0; 2],
                        k1_x: 40.0,
                        k1_y: 40.0,
                        kr: 40.0,
                        skeleton_x: StoryTrilinear::elastic(40.0),
                        skeleton_y: StoryTrilinear::elastic(40.0),
                    }];
                }
                // m=1、k=40、刻み0.1秒、線形加速度法の初回の有効剛性は640 N/mm。
                let (modes, linear) = lumped_mass_response_with_modes(
                    &lm,
                    1,
                    &[0., 640., 0.],
                    0.1,
                    crate::dynamic::timehistory::NewmarkMethod::Linear,
                    0.,
                )
                .unwrap();
                let axis = dir.horizontal_index();
                let first = linear.directional[axis][0].samples[1];
                for (c, rows) in modes.participation.iter().enumerate() {
                    if dim == StickDim::Planar && c != axis {
                        assert!(rows.is_empty());
                    } else if dim == StickDim::Planar {
                        assert!((rows[0].factor - 1.).abs() < 1e-10);
                    } else {
                        let all = lumped_mass_eigen(&lm, 3).unwrap();
                        assert!((all.participation[c][2].cumulative_mass_ratio - 1.).abs() < 1e-10);
                        assert!(
                            (all.participation[c][0].mass_ratio - rows[0].mass_ratio).abs() < 1e-10
                        );
                    }
                }
                assert!((first.velocity_mm_s + 30.).abs() < 1e-9);
                assert!((first.absolute_accel_mm_s2 - 40.).abs() < 1e-9);
                assert!((first.restoring_shear_n + 40.).abs() < 1e-9);
                if dim == StickDim::Spatial {
                    assert_eq!(
                        linear.directional[1 - axis][0]
                            .absolute_accel_mm_s2
                            .magnitude,
                        0.
                    );
                }
                for (actual, expected) in linear.roof_disp.iter().zip([0., -1., -5.625]) {
                    assert!(
                        (actual - expected).abs() < 1e-10,
                        "{dim:?}/{dir:?}: {actual}"
                    );
                }
                for (input, expected) in [
                    (
                        vec![0.0, 100.0, 0.0],
                        vec![0.0, -100.0 / 440.0, -0.8264462809917356],
                    ),
                    (vec![100.0, 0.0], vec![0.0, -100.0 / 440.0]),
                    (vec![100.0], vec![0.0]),
                    (vec![0.0, 0.0], vec![0.0, 0.0]),
                ] {
                    let result = lumped_mass_time_history(&lm, &input, 0.1, 0.0).unwrap();
                    assert_eq!(result.time.len(), input.len());
                    assert_eq!(result.non_converged_steps, 0);
                    for (i, &u) in expected.iter().enumerate() {
                        assert_eq!(result.time[i], i as f64 * 0.1);
                        assert!(
                            (result.roof_disp[i] - u).abs() <= 1e-9,
                            "{dim:?}/{dir:?}: {i}"
                        );
                        let d = if dir == SeismicDir::X { 0 } else { 1 };
                        assert!((result.floor_disp[i][0][d] - u).abs() <= 1e-9);
                    }
                }
                assert!(lumped_mass_time_history(&lm, &[], 0.1, 0.0)
                    .unwrap()
                    .time
                    .is_empty());
            }
        }
    }

    #[test]
    fn 降伏前の反転で反対側の第1折点を指向する一質点応答() {
        let lm = LumpedMassModel::from_stories(
            LumpedMassType::EquivalentShear,
            vec![stick(1., 8., 1., 3., 12., 4., 13.)],
        );
        // 変位 0, 2, 0 mm に対し、相対加速度は 0, 8, −32 mm/s²、復元力は 0, 10, −2 N。
        let response = lumped_mass_time_history(&lm, &[0., -18., 34.], 1., 0.).unwrap();
        assert_eq!(response.non_converged_steps, 0);
        assert!((response.roof_disp[1] - 2.).abs() < 1e-9);
        assert!(response.roof_disp[2].abs() < 1e-9);
        assert!((response.story_peak_shear[0] - 10.).abs() < 1e-9);
    }

    #[test]
    fn 降伏後に反対側の降伏前の経験点を指向する一質点応答() {
        let lm = LumpedMassModel::from_stories(
            LumpedMassType::EquivalentShear,
            vec![stick(1., 8., 1., 3., 12., 10., 19.)],
        );
        // 相対加速度 0, −8, 48, −128 mm/s² と復元力 0, −10, 13, −7/3 N の釣合い。
        let response = lumped_mass_time_history(&lm, &[0., 18., -61., 391. / 3.], 1., 0.).unwrap();
        assert_eq!(response.non_converged_steps, 0);
        assert!((response.roof_disp[1] + 2.).abs() < 1e-9);
        assert!((response.roof_disp[2] - 4.).abs() < 1e-9);
        assert!(response.roof_disp[3].abs() < 1e-9);
        assert!((response.story_peak_shear[0] - 13.).abs() < 1e-9);
    }

    #[test]
    fn 降伏後に経験点への勾配が第2勾配を下回る一質点は降伏点を指向する() {
        let lm = LumpedMassModel::from_stories(
            LumpedMassType::EquivalentShear,
            vec![stick(1., 8., 1., 3., 12., 17., 14.)],
        );
        // (10 mm, 13 N) から (−3 mm, −12 N) へ戻ると変位ゼロで −81/13 N、相対加速度 −224 mm/s²。
        let response =
            lumped_mass_time_history(&lm, &[0., 18., -85., 2993. / 13.], 1., 0.).unwrap();
        assert_eq!(response.non_converged_steps, 0);
        assert!((response.roof_disp[1] + 2.).abs() < 1e-9);
        assert!((response.roof_disp[2] - 10.).abs() < 1e-9);
        assert!(response.roof_disp[3].abs() < 1e-9);
        assert!((response.story_peak_shear[0] - 13.).abs() < 1e-9);
    }

    #[test]
    fn zero_increment_planar_story_spring_preserves_negative_peak_and_next_response() {
        use sepika_material::UniaxialMaterial;
        let sk = StoryTrilinear {
            k1: 1000.0,
            d1: 0.01,
            q1: 10.0,
            d2: 0.02,
            q2: 20.0,
            d3: 0.04,
            q3: 30.0,
        };
        let mut direct = time_history::story_spring(&sk);
        assert_eq!(direct.probe(0.0), (0.0, 1000.0));
        assert_eq!(direct.trial(-0.03), (-25.0, 500.0));
        direct.commit();
        let mut repeated = direct.clone();
        let before = repeated.serialize_state();
        assert_eq!(repeated.probe(-0.03), (-25.0, 500.0));
        assert_eq!(before, repeated.serialize_state());
        repeated.trial(-0.03);
        repeated.commit();
        assert_eq!(direct.serialize_state(), repeated.serialize_state());
        assert_eq!(direct.trial(-0.04), (-30.0, 500.0));
        assert_eq!(repeated.trial(-0.04), (-30.0, 500.0));
        direct.revert();
        assert_eq!(before, direct.serialize_state());
        for theta in [-0.04, -0.039, 0.01, 0.03, 0.029, -0.02] {
            assert_eq!(direct.trial(theta), repeated.trial(theta));
            direct.commit();
            repeated.commit();
            repeated.trial(theta);
            repeated.commit();
            assert_eq!(direct.serialize_state(), repeated.serialize_state());
        }
    }

    fn stick(mass: f64, k1: f64, d1: f64, d2: f64, q2: f64, d3: f64, q3: f64) -> StoryStick {
        StoryStick {
            story: StoryId(0),
            mass,
            height: 3000.0,
            skeleton: StoryTrilinear {
                k1,
                d1,
                q1: k1 * d1,
                d2,
                q2,
                d3,
                q3,
            },
        }
    }

    #[test]
    fn 線形加速度法で非有限の残差を未収束の参考値として返さない() {
        let lm = LumpedMassModel::from_stories(
            LumpedMassType::EquivalentShear,
            vec![stick(1., 4., 1., 2., 5., 3., 5.1)],
        );
        let err = lumped_mass_response_with_modes(
            &lm,
            1,
            &[0., 1e200],
            0.1,
            crate::dynamic::timehistory::NewmarkMethod::Linear,
            0.,
        )
        .unwrap_err()
        .to_string();
        assert!(err.contains("非有限") && err.contains("step 1"), "{err}");
    }

    #[test]
    fn せん断型は降伏をまたぐ未収束の時刻を記録し診断点を採用しない() {
        use crate::dynamic::damping::{StiffnessDamping, StiffnessKind};
        let story = stick(1., 4., 1., 2., 5., 3., 5.1);
        let mut lm = LumpedMassModel::from_stories(LumpedMassType::EquivalentShear, vec![story]);
        lm.nonlinear = true;
        for dim in [StickDim::Planar, StickDim::Spatial] {
            lm.dim = dim;
            if dim == StickDim::Spatial {
                lm.spatial = vec![StorySpatial {
                    j: 1.,
                    mass_xy: [0.; 2],
                    rigidity_xy: [0.; 2],
                    k1_x: 4.,
                    k1_y: 4.,
                    kr: 8.,
                    skeleton_x: story.skeleton,
                    skeleton_y: story.skeleton,
                }];
            }
            // 初回 u=1.5、v=3。次の u=2 で v=-2、必要外力は -11.20 N と -11.02 N。
            let r = lumped_mass_time_history(
                &lm,
                &[0., -10.8, 11.1],
                1.,
                StiffnessDamping {
                    h: 0.1,
                    basis: StiffnessKind::Tangent,
                },
            )
            .unwrap();
            assert_eq!(r.non_converged_steps, 1, "{r:?}");
            assert!(r.energy.is_empty());
            assert_eq!(r.energy_residual_ratio(), None);
            assert_eq!(r.first_damping_gap_step, Some(2));
            assert!(r.damping_gap_message().unwrap().contains("時刻 2 s"));
            assert!((r.roof_disp[2] - 2.).abs() > 0.01);
        }
    }

    #[test]
    fn 第三勾配が非正のとき減衰をゼロにし反転後は正の接線に戻す() {
        use crate::dynamic::damping::{StiffnessDamping, StiffnessKind};
        let wave = [0., 0., -4500., 0., 4500., 0.];
        // 独立した 1 質点解析の 0.15、0.20、0.25 秒の変位 [mm]。
        for (q3_n, expected) in [
            (20000., [9.24277526, 13.88391888, 10.81466946]),
            (100000., [9.23349057, 13.77948113, 10.44054687]),
            (100016., [9.23348658, 13.77945187, 10.44045668]),
        ] {
            let story = stick(100., 40000., 1., 8.5, 100000., 48.5, q3_n);
            let lm = LumpedMassModel::from_stories(LumpedMassType::EquivalentShear, vec![story]);
            let damping = StiffnessDamping {
                h: 0.05,
                basis: StiffnessKind::Tangent,
            };
            let r = lumped_mass_time_history(&lm, &wave, 0.05, damping).unwrap();
            assert_eq!(r.non_converged_steps, 0);
            for (&u_mm, ref_mm) in r.roof_disp[3..=5].iter().zip(expected) {
                assert!((u_mm - ref_mm).abs() < 4e-6, "{q3_n}: {u_mm} != {ref_mm}");
            }
        }
    }

    #[test]
    fn せん断型のひび割れをまたぐステップで減衰を更新し反転後も追従する() {
        use crate::dynamic::damping::{StiffnessDamping, StiffnessKind::*};
        let story = stick(100., 40000., 1., 8.5, 100000., 1008.5, 140000.);
        let mut lm = LumpedMassModel::from_stories(LumpedMassType::EquivalentShear, vec![story]);
        lm.nonlinear = true;
        let mut wave = [0.; 21];
        wave[2] = -3000.;
        wave[4] = 3000.;
        for dim in [StickDim::Planar, StickDim::Spatial] {
            lm.dim = dim;
            for dir in [SeismicDir::X, SeismicDir::Y] {
                lm.dir = dir;
                if dim == StickDim::Spatial {
                    // 水平の重根では初期 1 次モードが加振方向に定まらない。
                    let other = StoryTrilinear::elastic(60000.);
                    let (x, y) = if dir == SeismicDir::X {
                        (story.skeleton, other)
                    } else {
                        (other, story.skeleton)
                    };
                    lm.spatial = vec![StorySpatial {
                        j: 100.,
                        mass_xy: [0.; 2],
                        rigidity_xy: [0.; 2],
                        k1_x: x.k1,
                        k1_y: y.k1,
                        kr: 80000.,
                        skeleton_x: x,
                        skeleton_y: y,
                    }];
                }
                // 初回の釣合いは (1680 + 40 C/m) u = 2680。以降の期待値は外部解析で得た節点変位。
                for (basis, expected) in [
                    (Initial, 1.52272727272727),
                    (Tangent, 1.58018867924528),
                    (TangentConstantH, 1.56197446585924),
                ] {
                    let damping = StiffnessDamping { h: 0.05, basis };
                    let r = lumped_mass_time_history(&lm, &wave, 0.05, damping).unwrap();
                    assert_eq!(r.non_converged_steps, 0);
                    assert!(
                        (r.roof_disp[2] - expected).abs() < 1e-10,
                        "{dim:?} {dir:?} {basis:?} {:?}",
                        r.roof_disp
                    );
                    if basis == Tangent {
                        for (step, expected) in [(5, 4.69560036), (9, -10.27809177), (15, 7.76543)]
                        {
                            assert!((r.roof_disp[step] - expected).abs() < 5e-6);
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn test_lumped_mass_eigen_two_dof_analytic() {
        let lm = LumpedMassModel {
            identifications: Vec::new(),
            bending: Vec::new(),
            model_type: LumpedMassType::EquivalentShear,
            dim: StickDim::Planar,
            stiffness_source: LumpedStiffnessSource::StoryQd,
            dir: SeismicDir::X,
            nonlinear: true,
            spatial: Vec::new(),
            stories: vec![
                stick(1.0, 1.0, 0.1, 0.3, 0.7, 1.0, 0.8),
                stick(1.0, 1.0, 0.1, 0.3, 0.7, 1.0, 0.8),
            ],
        };
        let modal = lumped_mass_eigen(&lm, 2).expect("固有値分解に成功する");
        assert_eq!(modal.omega2.len(), 2);
        let expected = [(3.0 - 5.0_f64.sqrt()) / 2.0, (3.0 + 5.0_f64.sqrt()) / 2.0];
        assert!(
            (modal.omega2[0] - expected[0]).abs() < 1e-9,
            "1次: {} vs {}",
            modal.omega2[0],
            expected[0]
        );
        assert!(
            (modal.omega2[1] - expected[1]).abs() < 1e-9,
            "2次: {} vs {}",
            modal.omega2[1],
            expected[1]
        );
        assert_eq!(modal.period.len(), 2);
        for (period, omega2) in modal.period.iter().zip(expected) {
            assert!((period - 2.0 * std::f64::consts::PI / omega2.sqrt()).abs() < 1e-9);
        }
    }

    #[test]
    fn test_lumped_mass_eigen_matches_power_iteration_omega1() {
        let lm = LumpedMassModel {
            identifications: Vec::new(),
            bending: Vec::new(),
            model_type: LumpedMassType::EquivalentShear,
            dim: StickDim::Planar,
            stiffness_source: LumpedStiffnessSource::StoryQd,
            dir: SeismicDir::X,
            nonlinear: true,
            spatial: Vec::new(),
            stories: vec![
                stick(2.0, 2000.0, 0.1, 0.3, 250.0, 1.0, 300.0),
                stick(1.5, 1500.0, 0.1, 0.3, 200.0, 1.0, 260.0),
                stick(1.0, 900.0, 0.1, 0.3, 150.0, 1.0, 200.0),
            ],
        };
        let modal = lumped_mass_eigen(&lm, 1).expect("固有値分解に成功する");
        let mass: Vec<f64> = lm.stories.iter().map(|s| s.mass).collect();
        let k1: Vec<f64> = lm.stories.iter().map(|s| s.skeleton.k1).collect();
        let w_power = fundamental_omega(&mass, &k1);
        let w_eigen = modal.omega2[0].sqrt();
        assert!(
            (w_eigen - w_power).abs() < 1e-6 * w_power,
            "eigen={w_eigen}, power_iteration={w_power}"
        );
    }

    #[test]
    fn planar_modal_and_transient_reject_invalid_mass() {
        let mut lm = LumpedMassModel {
            identifications: Vec::new(),
            bending: Vec::new(),
            model_type: LumpedMassType::EquivalentShear,
            dim: StickDim::Planar,
            stiffness_source: LumpedStiffnessSource::StoryQd,
            dir: SeismicDir::X,
            nonlinear: true,
            spatial: Vec::new(),
            stories: vec![stick(0.0, 1000.0, 0.1, 0.3, 250.0, 1.0, 300.0)],
        };
        for mass in [0., -1., f64::NAN, f64::INFINITY] {
            lm.stories[0].mass = mass;
            assert!(matches!(
                lumped_mass_eigen(&lm, 1),
                Err(sepika_math::solver::SolveError::InvalidInput(_))
            ));
            assert!(matches!(
                lumped_mass_time_history(&lm, &[0., 1.], 0.01, 0.02),
                Err(sepika_math::solver::SolveError::InvalidInput(_))
            ));
        }
    }

    #[test]
    fn test_stick_omega1_survives_zero_stiffness_story_without_blowing_up() {
        let healthy = LumpedMassModel {
            identifications: Vec::new(),
            bending: Vec::new(),
            model_type: LumpedMassType::EquivalentShear,
            dim: StickDim::Planar,
            stiffness_source: LumpedStiffnessSource::StoryQd,
            dir: SeismicDir::X,
            nonlinear: true,
            spatial: Vec::new(),
            stories: vec![
                stick(2.0, 2000.0, 0.1, 0.3, 250.0, 1.0, 300.0),
                stick(1.5, 1500.0, 0.1, 0.3, 200.0, 1.0, 260.0),
            ],
        };
        let frequency =
            |lm: &LumpedMassModel| eigen::damping_omega(lm, &lumped_mass_eigen(lm, 1).unwrap());
        let w_healthy = frequency(&healthy);

        let mut with_zero_stiffness_story = healthy;
        with_zero_stiffness_story.stories[0].skeleton.k1 = 0.0;

        let w_zero_k1 = frequency(&with_zero_stiffness_story);

        assert!(
            w_zero_k1.is_finite() && w_zero_k1 > 0.0,
            "K1=0 の層があると ω1 が 0 に潰れ、a1=2h/ω1 が無条件にゼロになる: w_zero_k1={w_zero_k1}"
        );
        assert!(
            w_zero_k1 < w_healthy * 10.0,
            "ω1 が異常に大きい（クランプ後の逆反復法へのフォールバックが桁違いになっていないか）: \
             zero_k1={w_zero_k1}, healthy={w_healthy}"
        );
    }

    #[test]
    fn test_lumped_mass_eigen_truncates_to_story_count() {
        let lm = LumpedMassModel {
            identifications: Vec::new(),
            bending: Vec::new(),
            model_type: LumpedMassType::EquivalentShear,
            dim: StickDim::Planar,
            stiffness_source: LumpedStiffnessSource::StoryQd,
            dir: SeismicDir::X,
            nonlinear: true,
            spatial: Vec::new(),
            stories: vec![stick(1.0, 1000.0, 0.1, 0.3, 250.0, 1.0, 300.0)],
        };
        let modal = lumped_mass_eigen(&lm, 5).expect("固有値分解に成功する");
        assert_eq!(modal.omega2.len(), 1);
        assert_eq!(modal.shapes.len(), 1);
        assert!((modal.shapes[0][0] - 1.0).abs() < 1e-12);
    }

    #[test]
    fn test_stick_th_zero_input_zero_response() {
        let lm = LumpedMassModel {
            identifications: Vec::new(),
            bending: Vec::new(),
            model_type: LumpedMassType::EquivalentShear,
            dim: StickDim::Planar,
            stiffness_source: LumpedStiffnessSource::StoryQd,
            dir: SeismicDir::X,
            nonlinear: true,
            spatial: Vec::new(),
            stories: vec![stick(1.0, 1000.0, 0.1, 0.3, 140.0, 1.0, 160.0)],
        };
        let res = lumped_mass_time_history(&lm, &vec![0.0; 200], 0.01, 0.02).unwrap();
        assert!(res.roof_disp.iter().all(|&v| v.abs() < 1e-9));
        assert_eq!(res.story_ductility[0], 0.0);
    }

    #[test]
    fn test_stick_th_responds_and_bounded() {
        let lm = LumpedMassModel {
            identifications: Vec::new(),
            bending: Vec::new(),
            model_type: LumpedMassType::EquivalentShear,
            dim: StickDim::Planar,
            stiffness_source: LumpedStiffnessSource::StoryQd,
            dir: SeismicDir::X,
            nonlinear: true,
            spatial: Vec::new(),
            stories: vec![
                stick(1.0, 2000.0, 0.1, 0.3, 250.0, 1.0, 300.0),
                stick(1.0, 1500.0, 0.1, 0.3, 200.0, 1.0, 260.0),
            ],
        };
        let dt = 0.01;
        let accel: Vec<f64> = (0..300)
            .map(|i| 2000.0 * (2.0 * std::f64::consts::PI * 1.5 * i as f64 * dt).sin())
            .collect();
        let res = lumped_mass_time_history(&lm, &accel, dt, 0.03).unwrap();
        assert_eq!(res.time.len(), 300);
        assert!(res.roof_disp.iter().all(|v| v.is_finite()));
        assert!(
            res.roof_disp.iter().any(|&v| v.abs() > 1e-3),
            "should show nonzero roof response"
        );
        assert_eq!(res.story_peak_drift.len(), 2);
        assert_eq!(res.drift_dir.x.len(), 2);
        assert!(
            (res.drift_dir.x[0] - res.story_peak_drift[0]).abs() < 1e-12
                && res.drift_dir.y[0].abs() < 1e-12,
            "2 次元 X 加振の層間は X=最大・Y=0"
        );
        let s2 = std::f64::consts::FRAC_1_SQRT_2;
        assert!((res.drift_dir.deg45[0] - res.story_peak_drift[0] * s2).abs() < 1e-9);
    }

    #[test]
    fn test_stick_th_yields_under_strong_input() {
        let lm = LumpedMassModel {
            identifications: Vec::new(),
            bending: Vec::new(),
            model_type: LumpedMassType::EquivalentShear,
            dim: StickDim::Planar,
            stiffness_source: LumpedStiffnessSource::StoryQd,
            dir: SeismicDir::X,
            nonlinear: true,
            spatial: Vec::new(),
            stories: vec![stick(2.0, 1000.0, 0.5, 2.0, 700.0, 8.0, 800.0)],
        };
        let dt = 0.01;
        let accel: Vec<f64> = (0..400)
            .map(|i| {
                let t = i as f64 * dt;
                3000.0 * (2.0 * std::f64::consts::PI * 0.8 * t).sin()
            })
            .collect();
        let res = lumped_mass_time_history(&lm, &accel, dt, 0.02).unwrap();
        assert!(res.roof_disp.iter().all(|v| v.is_finite()));
        assert!(
            res.story_ductility[0] > 1.0,
            "strong input should yield the story: μ={}",
            res.story_ductility[0]
        );
    }
}
