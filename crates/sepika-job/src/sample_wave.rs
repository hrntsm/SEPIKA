//! 地動加速度の方向割当と正弦減衰のサンプル地震波。

use crate::settings::{AnalysisSettings, ThDir};
use sepika_solver::dynamic::timehistory::GroundMotion;
use sepika_solver::statics::analysis::SeismicDir;

/// 時間刻み \[s\] と加速度列 [mm/s²] を指定方向へ割り当てる。Xy は両方向へ同一波形を入れる。
pub fn build_ground_motion(dt: f64, dir: ThDir, accel: Vec<f64>) -> GroundMotion {
    match dir {
        ThDir::X => GroundMotion {
            dt,
            accel_x: accel,
            accel_y: None,
        },
        ThDir::Y => build_xy_ground_motion(dt, [vec![0.0; accel.len()], accel]),
        ThDir::Xy => build_xy_ground_motion(dt, [accel.clone(), accel]),
    }
}

/// 時間刻み \[s\] が共通で点数が等しい X・Y の加速度列 [mm/s²] を順に受け取る。
pub fn build_xy_ground_motion(dt: f64, [accel_x, accel_y]: [Vec<f64>; 2]) -> GroundMotion {
    GroundMotion {
        dt,
        accel_x,
        accel_y: Some(accel_y),
    }
}

/// 正弦減衰のサンプル地震波を `cfg` から組み立てる。
/// 正の有限な継続時間・刻み `[s]` を要求し、ceil(duration/dt)+1 点を返す。
pub fn sample_ground_motion(cfg: &AnalysisSettings) -> crate::JobResult<GroundMotion> {
    damped_sine_wave(
        cfg.th_duration,
        cfg.th_dt,
        cfg.th_period,
        cfg.th_amp,
        cfg.th_dir,
    )
}

fn damped_sine_wave(
    duration_s: f64,
    dt_s: f64,
    period_s: f64,
    amplitude: f64,
    dir: ThDir,
) -> crate::JobResult<GroundMotion> {
    let n = sample_point_count(duration_s, dt_s)?;
    let omega = std::f64::consts::TAU / period_s.max(1e-6);
    let accel = (0..n)
        .map(|i| {
            let t = i as f64 * dt_s;
            amplitude * (omega * t).sin() * (-0.3 * t).exp()
        })
        .collect();
    Ok(build_ground_motion(dt_s, dir, accel))
}

/// 質点系時刻歴用の正弦減衰サンプル波。
/// 正の有限な継続時間・刻み `[s]` を要求し、ceil(duration/dt)+1 点を返す。
pub fn sample_lumped_ground_motion(cfg: &AnalysisSettings) -> crate::JobResult<GroundMotion> {
    let dir = match cfg.lumped_dir {
        SeismicDir::X => ThDir::X,
        SeismicDir::Y => ThDir::Y,
    };
    damped_sine_wave(
        cfg.lumped_th_duration,
        cfg.lumped_th_dt,
        cfg.lumped_th_period,
        cfg.lumped_th_amp,
        dir,
    )
}

fn sample_point_count(duration_s: f64, dt_s: f64) -> crate::JobResult<usize> {
    if !duration_s.is_finite() || duration_s <= 0.0 || !dt_s.is_finite() || dt_s <= 0.0 {
        return Err(crate::JobError::InvalidInput(
            "サンプル波の継続時間と時間刻みには正の有限値を指定してください。".into(),
        ));
    }
    let intervals = (duration_s / dt_s).ceil().max(1.0);
    if !intervals.is_finite() || intervals >= (isize::MAX as usize / size_of::<f64>()) as f64 {
        return Err(crate::JobError::InvalidInput(
            "サンプル波の点数が大きすぎます。".into(),
        ));
    }
    Ok(intervals as usize + 1)
}

/// 質点系時刻歴に渡す地動加速度列（加振方向の成分）。
/// Y 加振で `accel_y` が無い波形はエラーにする。
pub fn lumped_accel_from_wave(wave: &GroundMotion, dir: SeismicDir) -> Result<Vec<f64>, String> {
    match dir {
        SeismicDir::X => Ok(wave.accel_x.clone()),
        SeismicDir::Y => wave.accel_y.clone().ok_or_else(|| {
            "Y 方向の加速度列がありません。Y 加振用の波形を選ぶか、加振方向を X にしてください。"
                .into()
        }),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::settings::AnalysisSettings;
    use sepika_solver::statics::analysis::SeismicDir;

    #[test]
    fn build_ground_motion_routes_by_direction() {
        let accel = vec![1.0, 2.0, 3.0];
        let wave_x = build_ground_motion(0.01, ThDir::X, accel.clone());
        assert_eq!(wave_x.accel_x, accel);
        assert!(wave_x.accel_y.is_none());

        let wave_y = build_ground_motion(0.01, ThDir::Y, accel.clone());
        assert_eq!(wave_y.accel_x, vec![0.0; 3]);
        assert_eq!(wave_y.accel_y.as_deref(), Some(accel.as_slice()));

        let wave_xy = build_ground_motion(0.01, ThDir::Xy, accel.clone());
        assert_eq!(wave_xy.accel_x, accel);
        assert_eq!(wave_xy.accel_y.as_deref(), Some(accel.as_slice()));
    }

    #[test]
    fn sample_wave_matches_at_quarter_period_in_both_models() {
        let cfg = AnalysisSettings {
            th_duration: 1.0,
            th_dt: 0.25,
            th_period: 1.0,
            th_amp: 100.0,
            th_dir: ThDir::Y,
            lumped_th_duration: 1.0,
            lumped_th_dt: 0.25,
            lumped_th_period: 1.0,
            lumped_th_amp: 100.0,
            lumped_dir: SeismicDir::Y,
            ..Default::default()
        };
        for wave in [
            sample_ground_motion(&cfg).unwrap(),
            sample_lumped_ground_motion(&cfg).unwrap(),
        ] {
            assert_eq!(wave.accel_x, vec![0.0; 5]);
            let y = wave.accel_y.unwrap();
            assert!((y[1] - 92.774_348_632_86).abs() < 1e-10);
            assert!((y[3] + 79.851_621_875_94).abs() < 1e-10);
        }
    }

    #[test]
    fn sample_ground_motion_uses_cfg() {
        let cfg = AnalysisSettings {
            th_dt: 0.02,
            th_duration: 0.04,
            th_period: 0.5,
            th_amp: 10.0,
            th_dir: ThDir::Y,
            ..Default::default()
        };
        let wave = sample_ground_motion(&cfg).unwrap();
        assert_eq!(wave.dt, 0.02);
        assert_eq!(wave.accel_x, vec![0.0; 3]);
        assert_eq!(wave.accel_y.as_ref().map(|v| v.len()), Some(3));
    }

    #[test]
    fn sample_duration_rounds_up_intervals_and_includes_both_endpoints() {
        for (duration, points) in [(0.04, 3), (0.05, 4), (0.01, 2)] {
            let cfg = AnalysisSettings {
                th_duration: duration,
                th_dt: 0.02,
                lumped_th_duration: duration,
                lumped_th_dt: 0.02,
                ..Default::default()
            };
            for wave in [
                sample_ground_motion(&cfg).unwrap(),
                sample_lumped_ground_motion(&cfg).unwrap(),
            ] {
                assert_eq!(wave.accel_x.len(), points);
                assert!((points - 1) as f64 * wave.dt >= duration);
                assert_eq!(wave.accel_x[0], 0.0);
            }
        }
    }

    #[test]
    fn sample_rejects_invalid_duration_and_dt_before_generation() {
        for invalid in [0.0, -0.01, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            for invalid_dt in [false, true] {
                let mut cfg = AnalysisSettings::default();
                if invalid_dt {
                    cfg.th_dt = invalid;
                    cfg.lumped_th_dt = invalid;
                } else {
                    cfg.th_duration = invalid;
                    cfg.lumped_th_duration = invalid;
                }
                assert!(matches!(
                    sample_ground_motion(&cfg),
                    Err(crate::JobError::InvalidInput(_))
                ));
                assert!(matches!(
                    sample_lumped_ground_motion(&cfg),
                    Err(crate::JobError::InvalidInput(_))
                ));
            }
        }
    }

    #[test]
    fn lumped_accel_from_wave_rejects_missing_y() {
        let wave = build_ground_motion(0.01, ThDir::X, vec![1.0, 2.0]);
        let err = lumped_accel_from_wave(&wave, SeismicDir::Y).unwrap_err();
        assert!(err.contains("Y 方向"), "{err}");
        assert_eq!(
            lumped_accel_from_wave(&wave, SeismicDir::X).unwrap(),
            vec![1.0, 2.0]
        );
    }
}
