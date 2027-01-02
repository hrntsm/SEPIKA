use super::*;
use StoryFitError as E;
use StoryFitMethod::{FixedThird, Joint};
use ThirdStiffness::{EndFraction, Ratio, StoryInterval};

const CURVE: &[Point] = &[(2.0, 20.0), (5.0, 32.0), (10.0, 37.0)];

fn options(method: StoryFitMethod) -> StoryFitOptions {
    StoryFitOptions {
        initial_stiffness: 10.0,
        identification_limit: 10.0,
        method,
        manual_interval: None,
    }
}
fn auto(third: ThirdStiffness) -> StoryFitMethod {
    FixedThird {
        third,
        secant_ratio: None,
    }
}

#[test]
fn both_searches_recover_known_trilinear_including_horizontal_final_branch() {
    for (end, ratio) in [(37.0, 0.1), (32.0, 0.0)] {
        let mut input = CURVE.to_vec();
        input[2].1 = end;
        for method in [
            Joint,
            auto(Ratio(ratio)),
            auto(EndFraction(0.2)),
            auto(StoryInterval),
        ] {
            let mut o = options(method);
            if method == auto(StoryInterval) {
                o.manual_interval = Some([5.0, 9.0]);
            }
            let fit = identify_story_trilinear(&input, o).unwrap();
            let s = fit.skeleton;
            assert!(s.is_valid_spring());
            for (got, want) in [
                (s.d1, 2.0),
                (s.q1, 20.0),
                (s.d2, 5.0),
                (s.q2, 32.0),
                (s.d3, 10.0),
                (s.q3, end),
            ] {
                assert!((got - want).abs() < 1e-9, "{method:?} {s:?}");
            }
            assert!(fit.normalized_rmse < 1e-10 && fit.normalized_absolute_area < 1e-10);
            assert!(!fit.unstable_yield);
        }
    }
}

#[test]
fn secant_projects_force_and_preserves_full_work_and_end_slope() {
    let input = [(1.0, 100.0), (3.0, 140.0), (6.0, 155.0), (10.0, 175.0)];
    let mut o = options(FixedThird {
        third: EndFraction(0.4),
        secant_ratio: Some(0.75),
    });
    o.initial_stiffness = 100.0;
    let fit = identify_story_trilinear(&input, o).unwrap();
    let s = fit.skeleton;
    assert!((s.d1 - 12.0 / 11.0).abs() < 1e-12);
    assert!((s.q1 - 1200.0 / 11.0).abs() < 1e-10);
    assert!((s.d2 - 173.0 / 47.0).abs() < 1e-10);
    assert!((s.k3() - 5.0).abs() < 1e-10);
    let work = 0.5 * (s.q1 * s.d1 + (s.q1 + s.q2) * (s.d2 - s.d1) + (s.q2 + s.q3) * (s.d3 - s.d2));
    assert!((work - 1392.5).abs() < 1e-9);
    assert_eq!(fit.yield_range_mm, [s.d2; 2]);
    assert!(!fit.unstable_yield);
}

#[test]
fn weak_second_kink_returns_best_with_range_and_warning() {
    let fit = identify_story_trilinear(&[(2.0, 20.0), (5.0, 32.0), (10.0, 51.9)], options(Joint))
        .unwrap();
    assert!(fit.unstable_yield);
    assert!((fit.skeleton.d2 - 5.0).abs() < 1e-8);
    assert!(fit.yield_range_mm[0] < 3.0 && fit.yield_range_mm[1] > 8.0);
}

#[test]
fn units_clipping_and_recording_density_do_not_change_breakpoints() {
    let dense = [
        (0.0, 0.0),
        (1.0, 10.0),
        (2.0, 20.0),
        (3.0, 24.0),
        (3.0, 24.0),
        (5.0, 32.0),
        (7.0, 34.0),
        (11.0, 38.0),
        (12.0, 0.0),
    ];
    for method in [Joint, auto(EndFraction(0.1))] {
        for (length, force) in [(1e-3, 1e6), (1e3, 1e-6)] {
            let data = dense.map(|(x, q)| (x * length, q * force));
            let fit = identify_story_trilinear(
                &data,
                StoryFitOptions {
                    initial_stiffness: 10.0 * force / length,
                    identification_limit: 10.0 * length,
                    ..options(method)
                },
            )
            .unwrap();
            assert!((fit.skeleton.d1 / length - 2.0).abs() < 1e-8);
            assert!((fit.skeleton.d2 / length - 5.0).abs() < 1e-8);
            assert!((fit.skeleton.q3 / force - 37.0).abs() < 1e-8);
        }
    }
}

#[test]
fn invalid_or_unidentifiable_inputs_never_fall_back_to_elastic() {
    for (input, error) in [
        (&[(10.0, 100.0)][..], E::DegenerateArea),
        (&[(1.0, 10.0), (10.0, 10.0)], E::DegenerateArea),
        (&[(2.0, 20.0), (6.0, 24.0), (10.0, 28.0)], E::DegenerateArea),
        (&[(2.0, 21.0), (10.0, 40.0)], E::InitialStiffnessMismatch),
        (&[(2.0, 20.0), (10.0, 20.0 - 1e-10)], E::StrengthDegradation),
        (&[(2.0, 20.0), (2.0, 19.0)], E::InvalidInput),
        (&[(2.0, f64::NAN)], E::InvalidInput),
        (&CURVE[..2], E::IdentificationLimitNotReached),
        (
            &[(1.0, 10.0), (4.0, 10.3), (5.0, 40.0), (10.0, 40.1)],
            E::PoorApproximation,
        ),
    ] {
        assert_eq!(identify_story_trilinear(input, options(Joint)), Err(error));
    }
}

#[test]
fn fixed_third_requires_valid_interval_and_feasible_secant() {
    for third in [
        EndFraction(0.09),
        EndFraction(1.01),
        Ratio(-0.1),
        Ratio(1.0),
        StoryInterval,
    ] {
        assert_eq!(
            identify_story_trilinear(CURVE, options(auto(third))),
            Err(E::InvalidThirdStiffness)
        );
    }
    let mut manual = options(auto(StoryInterval));
    manual.manual_interval = Some([5.0, 10.1]);
    assert_eq!(
        identify_story_trilinear(CURVE, manual),
        Err(E::InvalidThirdStiffness)
    );
    for (alpha, error) in [
        (0.0, E::InvalidInput),
        (1.0, E::InvalidInput),
        (0.3, E::FirstBreakpointNotIdentified),
        (0.5, E::NoEqualAreaSolution),
    ] {
        let o = options(FixedThird {
            third: Ratio(0.1),
            secant_ratio: Some(alpha),
        });
        assert_eq!(identify_story_trilinear(CURVE, o), Err(error));
    }
}
