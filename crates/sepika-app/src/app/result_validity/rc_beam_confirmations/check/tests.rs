use super::*;
use sepika_core::section_shape::SectionShape;
use sepika_element::behavior::RcBeamEndState::BeforeYield;
use sepika_solver::nonlinear::pushover::{RcBeamFaceState, ShearYieldEvent};

use super::fixture::*;
fn check(app: &App, sign: PushoverSign) -> Result<RcUltimateBeamHingeShear, String> {
    let beam = &app
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .rc_beam_confirmations[&BEAM];
    let direction = &beam.by_axis[0][usize::from(sign == PushoverSign::Negative)];
    let evidence = app.beam_evidence(BEAM, SeismicDir::X, sign, direction.input.step)?;
    direction.checked(evidence.evaluate(&app.core.model, beam, &direction.input))
}

fn reopen(mut app: App) -> App {
    let path = std::env::temp_dir().join(format!("beam-qd2-{}.ovika", uuid::Uuid::new_v4()));
    app.save_project_to(path.clone());
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let mut loaded = App::default();
    loaded.open_project_from(path.clone());
    std::fs::remove_file(path).unwrap();
    assert!(
        loaded.core.scoped.last_error.is_none(),
        "{:?}",
        loaded.core.scoped.last_error
    );
    loaded
}

#[test]
fn beam_faces_and_first_rc_shear_diagnostics_use_the_selected_member_and_step() {
    let mut app = frame();
    let faces = beam_faces(&app.core.model, BEAM).unwrap();
    assert_eq!(faces.positions_mm, [150., 4150.]);
    assert_eq!(faces.clear_span_mm, 4000.);
    assert_eq!(faces.capacities_nmm[0], faces.capacities_nmm[1]);
    let [top, bottom] = faces.capacities_nmm[0].unwrap();
    assert!(top > bottom && bottom > 0.);
    let run = app
        .core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .rc_beam_opposite_runs[0]
        .as_deref_mut()
        .unwrap();
    let issue = |step, at_i| MemberShearDiagnostic {
        step,
        elem: BEAM,
        at_i,
        is_rc: true,
        reason: String::new(),
    };
    run.shear_diagnostics = vec![
        issue(3, None),
        issue(2, Some(false)),
        MemberShearDiagnostic {
            step: 0,
            elem: BEAM,
            at_i: Some(true),
            is_rc: false,
            reason: String::new(),
        },
        MemberShearDiagnostic {
            step: 0,
            elem: ElemId(1),
            at_i: Some(true),
            is_rc: true,
            reason: String::new(),
        },
        issue(2, Some(true)),
        issue(1, Some(true)),
    ];
    let first = |step| {
        beam_shear_diagnostics(run, BEAM, step)
            .map(|issue| (issue.at_i, issue.step))
            .collect::<Vec<_>>()
    };
    assert_eq!(first(2), [(Some(true), 1), (Some(false), 2)]);
    assert_eq!(first(3), [(Some(true), 1), (Some(false), 2), (None, 3)]);
}

#[test]
fn directional_beam_confirmation_rechecks_each_referenced_run_after_two_saves() {
    use PushoverSign::*;
    let mut app = reopen(reopen(confirmed()));
    let pos = check(&app, Positive).unwrap();
    let neg = check(&app, Negative).unwrap();
    assert_eq!(pos.clear_span_mm, 4000.);
    assert_eq!(pos.qy_at_upper_bound_n, 110_000.);
    assert_eq!(pos.qd2_at_upper_bound_n, [140_000., 20_000.]);
    assert_eq!(pos.max_abs_qd2_bound_n, 140_000.);
    assert_eq!(neg.qy_at_upper_bound_n, -100_000.);
    assert_eq!(neg.qd2_at_upper_bound_n, [-70_000., -190_000.]);
    assert_eq!(neg.max_abs_qd2_bound_n, 190_000.);
    let h = positive_run(&mut app)
        .member_history
        .iter_mut()
        .find(|h| h.elem == BEAM)
        .unwrap();
    h.records[1].rc_beam_faces[1].as_mut().unwrap().mz += 1.;
    let mut app = reopen(app);
    assert!(check(&app, Positive).unwrap_err().contains("確認時"));
    assert_eq!(check(&app, Negative).unwrap(), neg);
    app.core.model.ultimate_gravity_combination = None;
    assert!(check(&app, Negative).is_err());
}

#[test]
fn rerunning_one_sign_expires_only_that_direction() {
    use PushoverSign::*;
    let mut app = confirmed();
    let negative = check(&app, Negative).unwrap();
    app.core.analysis_cfg.push_sign = Positive;
    app.run_pushover();
    assert!(app.core.scoped.last_error.is_none());
    assert!(check(&app, Positive).is_err());
    assert_eq!(check(&app, Negative).unwrap(), negative);
}

#[test]
fn beam_yield_requires_both_faces_in_one_step_within_confirmed_bounds() {
    use PushoverSign::*;
    let mut app = confirmed();
    fn history(app: &mut App) -> &mut MemberHistory {
        positive_run(app)
            .member_history
            .iter_mut()
            .find(|h| h.elem == BEAM)
            .unwrap()
    }
    let original = history(&mut app).records[1].rc_beam_faces[1].unwrap();
    for (face, reason) in [
        (
            RcBeamFaceState {
                state: BeforeYield,
                ..original
            },
            "全主筋",
        ),
        (
            RcBeamFaceState {
                step: 2,
                ..original
            },
            "同じ確定ステップ",
        ),
        (
            RcBeamFaceState {
                position_mm: 4200.,
                ..original
            },
            "両実柱面",
        ),
        (
            RcBeamFaceState {
                mz: -180e6,
                ..original
            },
            "引張側",
        ),
        (
            RcBeamFaceState {
                mz: 191e6,
                ..original
            },
            "上限",
        ),
    ] {
        history(&mut app).records[1].rc_beam_faces[1] = Ok(face);
        let issue = check(&app, Positive).unwrap_err();
        assert!(issue.contains(reason), "{issue}");
        assert!(check(&app, Negative).is_ok());
    }
    history(&mut app).records[1].rc_beam_faces[1] = Ok(original);
    positive_run(&mut app).shear_yields.push(ShearYieldEvent {
        step: 1,
        elem: BEAM,
        detail: None,
    });
    assert!(check(&app, Positive).unwrap_err().contains("せん断降伏"));
    positive_run(&mut app).shear_yields.clear();
    positive_run(&mut app)
        .wall_run
        .as_mut()
        .unwrap()
        .run_id
        .push('x');
    assert!(check(&app, Positive).is_err());
    assert!(check(&app, Negative).is_ok());
}

#[test]
fn beam_confirmation_expires_on_model_or_evidence_changes_without_replacing_total_response() {
    use PushoverSign::*;
    let mut app = confirmed();
    app.core.ultimate_use_pushover = true;
    app.core.ultimate_upper_factor = 1.;
    let prior = app.compute_ultimate_checks().unwrap_err();
    let run = app
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .rc_beam_opposite_runs[0]
        .as_deref()
        .unwrap();
    let adopted = run
        .evaluation_point(
            sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose::HoldingCapacity,
            SeismicDir::X,
            1,
            "既存の採用制限".into(),
        )
        .unwrap();
    assert!(
        sepika_design_jp::secondary::holding_capacity::confirmed_response(
            run,
            &adopted,
            sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose::HoldingCapacity
        )
        .unwrap_err()
        .reason
        .contains("荒川mean")
    );
    let run = app
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .rc_beam_opposite_runs[0]
        .as_deref()
        .unwrap();
    assert!(
        sepika_design_jp::secondary::holding_capacity::confirmed_response(
            run,
            &adopted,
            sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose::HoldingCapacity
        )
        .unwrap_err()
        .reason
        .contains("荒川mean")
    );
    let bundle = app.core.scoped.results.as_mut().unwrap();
    let beam = bundle.rc_beam_confirmations.get_mut(&BEAM).unwrap();
    beam.by_axis[0][0].input.reference.push('改');
    assert!(check(&app, Positive).unwrap_err().contains("確認時"));
    assert!(check(&app, Negative).is_ok());
    app.core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .rc_beam_confirmations
        .clear();
    assert_eq!(prior, app.compute_ultimate_checks().unwrap_err());
    let mut app = confirmed();
    let Some(SectionShape::RcBeamRect { rebar, .. }) = &mut app.core.model.sections[1].shape else {
        unreachable!();
    };
    rebar.top = vec![4];
    assert!(check(&app, Positive).is_err());
    assert!(check(&app, Negative).is_err());
}
