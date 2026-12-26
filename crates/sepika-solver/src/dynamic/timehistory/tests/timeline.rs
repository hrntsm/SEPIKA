use super::*;

fn model() -> Model {
    let mut model = sdof_model();
    model.materials[0].young = 40_000.0;
    model.stories = fiber_column_model(1e10).stories;
    model.nodes[1].story = Some(sepika_core::ids::StoryId(1));
    model.stories[1].node_ids = vec![NodeId(1)];
    model
}

fn wave(accel: &[f64]) -> GroundMotion {
    GroundMotion {
        dt: 0.1,
        accel_x: accel.to_vec(),
        accel_y: None,
    }
}

fn damping() -> Damping {
    Damping::MassProportional { h: 0.0, omega: 1.0 }
}

#[test]
fn concrete_compression_limit_rejects_incomplete_nonlinear_time_history() {
    let mut model = model();
    model.materials[0].category = sepika_core::model::MaterialCategory::Concrete;
    model.materials[0].name = "Fc24".into();
    model.materials[0].fc = Some(24.0);
    model.materials[0].fy = None;
    model.materials[0].young = 23_000.0;
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);
    let error = nonlinear_time_history_analysis(
        &model,
        &dofmap,
        &reducer,
        &wave(&[0.0, 0.0, 10_000.0]),
        &NewmarkCfg::average_accel(),
        &damping(),
        DampingAccumulation::Cumulative,
        &[0.0],
        &[0.0],
        NonlinearThCfg {
            apply_long_term: false,
            ..Default::default()
        },
    )
    .expect_err("適用範囲を超えた実行は完了しない")
    .to_string();
    assert!(
        error.contains("step 2") && error.contains("圧縮強度時ひずみ"),
        "{error}"
    );
}

#[test]
fn instantaneous_samples_match_independent_newmark_displacements_and_initial_equilibrium() {
    let model = model();
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);
    for (input, expected, record_every, frame_steps) in [
        (
            vec![0.0, 100.0, 0.0],
            vec![0.0, -100.0 / 440.0, -0.8264462809917356],
            1,
            &[0, 1, 2][..],
        ),
        (
            vec![0.0, 100.0, -400.0],
            vec![0.0, -100.0 / 440.0, 10.0 / 121.0],
            2,
            &[0, 2][..],
        ),
        (vec![100.0, 0.0], vec![0.0, -100.0 / 440.0], 1, &[0, 1][..]),
        (vec![100.0], vec![0.0], 1, &[0][..]),
        (vec![0.0, 0.0], vec![0.0, 0.0], 1, &[0, 1][..]),
    ] {
        let wave = wave(&input);
        let linear = linear_time_history_analysis(
            &model,
            &dofmap,
            &reducer,
            &wave,
            &NewmarkCfg::average_accel(),
            &damping(),
            &[0.0],
            &[0.0],
            Some(record_every),
        )
        .unwrap();
        let nonlinear = nonlinear_time_history_analysis(
            &model,
            &dofmap,
            &reducer,
            &wave,
            &NewmarkCfg::average_accel(),
            &damping(),
            DampingAccumulation::Cumulative,
            &[0.0],
            &[0.0],
            NonlinearThCfg {
                apply_long_term: false,
                record_every: Some(record_every),
                ..Default::default()
            },
        )
        .unwrap();
        for result in [linear, nonlinear] {
            assert_eq!(result.time.len(), input.len());
            assert_eq!(result.history.node_disp.len(), input.len());
            assert_eq!(result.history.base_shear.len(), input.len());
            assert_eq!(result.non_converged_steps, 0);
            let rec = result.recording.unwrap();
            let expected_times: Vec<_> =
                frame_steps.iter().map(|&step| result.time[step]).collect();
            assert_eq!(rec.frame_time, expected_times);
            for (i, &u) in expected.iter().enumerate() {
                assert_eq!(result.time[i], i as f64 * 0.1);
                assert!((result.history.node_disp[i] - u).abs() <= 1e-9);
                assert!((result.history.base_shear[i] - 40.0 * u).abs() < 1e-8);
            }
            let expected_peak = expected.iter().map(|u| u.abs()).fold(0.0, f64::max);
            assert!((result.peak_disp[1][0] - expected_peak).abs() <= 1e-9);
            assert!((rec.story_x.peak_floor_disp[0] - expected_peak).abs() <= 1e-9);
            assert!((rec.story_x.peak_story_shear[0] - 40.0 * expected_peak).abs() < 1e-8);
            for (frame, &step) in frame_steps.iter().enumerate() {
                let u = expected[step];
                assert!((rec.node_disp[frame][1][0] - u).abs() <= 1e-9);
                assert!((rec.story_x.floor_accel[frame][0] + 40.0 * u).abs() < 1e-8);
                assert!((rec.story_x.story_shear[frame][0] - 40.0 * u).abs() < 1e-8);
            }
            assert_eq!(rec.story_x.floor_vel[0], vec![0.0]);
            assert_eq!(rec.story_x.floor_accel[0], vec![0.0]);
            assert_eq!(result.history.base_shear[0], 0.0);
            if input.len() == 2 && input[0] == 100.0 {
                assert!((rec.story_x.floor_accel[1][0] - 100.0 / 11.0).abs() < 1e-9);
            }
        }
    }
}

#[test]
fn subdivision_preserves_knots_duration_and_peaks_between_recorded_frames() {
    let model = model();
    let map = DofMap::build(&model);
    let reducer = Reducer::build(&model, &map);
    let input = GroundMotion {
        dt: 0.2,
        ..wave(&[0., 200., -800.])
    };
    let cfg = NewmarkCfg {
        dt: 0.1,
        ..NewmarkCfg::average_accel()
    };
    let linear = linear_time_history_analysis(
        &model,
        &map,
        &reducer,
        &input,
        &cfg,
        &damping(),
        &[0.0],
        &[0.0],
        Some(2),
    )
    .unwrap();
    let nonlinear = nonlinear_time_history_analysis(
        &model,
        &map,
        &reducer,
        &input,
        &cfg,
        &damping(),
        DampingAccumulation::Cumulative,
        &[0.0],
        &[0.0],
        NonlinearThCfg {
            apply_long_term: false,
            record_every: Some(2),
            ..Default::default()
        },
    )
    .unwrap();
    // m=1、k=40、減衰なし。入力 [0, 100, 200, −300, −800] に対する変位の差分方程式の解。
    for result in [linear, nonlinear] {
        assert_eq!(result.non_converged_steps, 0);
        assert_eq!(result.time.len(), 5);
        assert_eq!(result.time[4], 0.4);
        let rec = result.recording.unwrap();
        assert_eq!(rec.frame_time, [0., 0.2, 0.4]);
        for (actual, expected) in result.history.node_disp.iter().zip([
            0.0,
            -0.22727272727272727,
            -1.28099173553719,
            -2.323441021788129,
            0.20627006352025215,
        ]) {
            assert!((actual - expected).abs() < 1e-9);
        }
        assert!((rec.story_x.peak_floor_disp[0] - 2.323441021788129).abs() < 1e-9);
    }
}

#[test]
fn subdivision_interpolates_both_axes_without_extending_single_samples() {
    let input = GroundMotion {
        accel_y: Some(vec![4., 0., 8.]),
        ..wave(&[0., -4., 4.])
    };
    let fine = input.for_integration(0.025).unwrap();
    assert_eq!(fine.accel_x, [0., -1., -2., -3., -4., -2., 0., 2., 4.]);
    assert_eq!(
        fine.accel_y.as_deref().unwrap(),
        &[4., 3., 2., 1., 0., 2., 4., 6., 8.]
    );
    assert_eq!(wave(&[1.]).for_integration(0.01).unwrap().accel_x, [1.]);
    let uneven = GroundMotion {
        accel_y: Some(vec![0.]),
        ..input
    };
    assert!(uneven.for_integration(0.05).is_err());
    for dt_s in [-0.1, 0.03, 0.2, f64::INFINITY, f64::NAN] {
        assert!(wave(&[1., 2.]).for_integration(dt_s).is_err());
    }
    assert!(wave(&[0., f64::NAN]).for_integration(0.05).is_err());
}

#[test]
fn empty_input_is_rejected_by_both_spatial_solvers() {
    let model = model();
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);
    assert!(linear_time_history_analysis(
        &model,
        &dofmap,
        &reducer,
        &wave(&[]),
        &NewmarkCfg::average_accel(),
        &damping(),
        &[0.0],
        &[0.0],
        None,
    )
    .is_err());
    assert!(nonlinear_time_history_analysis(
        &model,
        &dofmap,
        &reducer,
        &wave(&[]),
        &NewmarkCfg::average_accel(),
        &damping(),
        DampingAccumulation::Cumulative,
        &[0.0],
        &[0.0],
        Default::default(),
    )
    .is_err());
}

#[test]
fn singular_initial_mass_keeps_existing_zero_near_zero_and_error_contract() {
    let mut model = model();
    let mut massless = model.nodes[1].clone();
    massless.id = NodeId(2);
    massless.coord = [2000.0, 0.0, 0.0];
    massless.mass = None;
    massless.story = None;
    massless.support_spring = Some([40.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
    model.nodes[1].support_spring = Some([20.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
    model.nodes.push(massless);
    model.elements[0].nodes = smallvec::smallvec![NodeId(1), NodeId(2)];
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);
    for (input, accepted) in [
        (vec![0.0, 0.0], true),
        (vec![0.0, 100.0, 0.0], true),
        (vec![5e-10, 0.0], true),
        (vec![1e-9, 0.0], false),
        (vec![100.0, 0.0], false),
    ] {
        let wave = wave(&input);
        let linear = linear_time_history_analysis(
            &model,
            &dofmap,
            &reducer,
            &wave,
            &NewmarkCfg::average_accel(),
            &damping(),
            &[0.0; 2],
            &[0.0; 2],
            Some(1),
        );
        let nonlinear = nonlinear_time_history_analysis(
            &model,
            &dofmap,
            &reducer,
            &wave,
            &NewmarkCfg::average_accel(),
            &damping(),
            DampingAccumulation::Cumulative,
            &[0.0; 2],
            &[0.0; 2],
            NonlinearThCfg {
                apply_long_term: false,
                record_every: Some(1),
                ..Default::default()
            },
        );
        for result in [linear, nonlinear] {
            if accepted {
                let result = result.unwrap();
                assert_eq!(result.time.len(), input.len());
                let recording = result.recording.unwrap();
                assert_eq!(recording.story_x.floor_accel[0][0], input[0]);
                if input == [0.0, 100.0, 0.0] {
                    assert!((recording.node_disp[1][1][0] + 100.0 / 440.0).abs() < 1e-9);
                    assert!((recording.node_disp[1][2][0] + 50.0 / 440.0).abs() < 1e-9);
                }
            } else {
                assert!(matches!(
                    result,
                    Err(sepika_math::solver::SolveError::InvalidInput(_))
                ));
            }
        }
    }
}
