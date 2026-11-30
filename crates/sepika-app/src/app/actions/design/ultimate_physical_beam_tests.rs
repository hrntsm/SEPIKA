use super::*;
use sepika_core::dof::{Dof, Dof6Mask};
use sepika_core::model::{ForceRegime, GirderTorsionMode, MemberLoad, MemberLoadKind, Model};
use sepika_core::rc_capacity::RcBeamUltimateShearIssue as Issue;
use sepika_core::section_shape::{RebarSize, StandardRebar};
use sepika_design_jp::ultimate::UltimateCheck;
use sepika_solver::nonlinear::pushover::{PushoverMemberResponse, PushoverResult};

fn model(distributed: bool) -> Model {
    let mut model = beam_model(&[4], &[4]);
    model.girder_torsion = GirderTorsionMode::Keep;
    let Some(SectionShape::RcBeamRect { rebar, .. }) = &mut model.sections[1].shape else {
        unreachable!()
    };
    rebar.main_dia = RebarSize::Standard(StandardRebar::D22);
    rebar.stirrup.dia = RebarSize::Standard(StandardRebar::D10);
    model.nodes[3].coord[0] = 4_000.0;
    for index in [2, 3] {
        model.nodes[index].restraint = Dof6Mask::FIXED;
        model.nodes[index].restraint.set_free(Dof::Ry);
    }
    model.nodes[3].restraint.set_free(Dof::Ux);

    model.elements[1].force_regime = ForceRegime::Fiber;
    let case = &mut model.load_cases[0];
    if distributed {
        case.member.push(MemberLoad::full_length_uniform(
            ElemId(1),
            [0.0, 0.0, -1.0],
            4_000.0,
            1.0,
        ));
    } else {
        for a in [1_000.0, 2_000.0, 3_000.0] {
            case.member.push(MemberLoad::manual(
                ElemId(1),
                [0.0, 0.0, -1.0],
                MemberLoadKind::Point { a, p: 40_000.0 },
            ));
        }
    }
    model
}

fn stored_run(app: &mut App) -> &mut PushoverResult {
    app.core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .pushover_y
        .as_mut()
        .unwrap()
}

fn pushed(mut model: Model) -> App {
    // 梁は、増分載荷方向の変位を独立した柱だけで制御する。
    model.nodes[1].restraint.set_fixed(Dof::Ux);
    let mut app = solve_beam_model(model);
    app.generate_stories_action();
    app.run_seismic(SeismicDir::Y);
    app.core.analysis_cfg.push_dir = SeismicDir::Y;
    app.core.analysis_cfg.push_steps = 3;
    app.run_pushover();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    app
}

fn adopted(model: Model) -> App {
    let mut app = pushed(model);
    let run = stored_run(&mut app);
    assert!(run.steps.len() > 2);
    run.capacity_evaluation = Some(
        run.evaluation_point(
            EvaluationPurpose::HoldingCapacity,
            SeismicDir::Y,
            1,
            "等断面RC梁の終局せん断".into(),
        )
        .unwrap(),
    );
    app.core.ultimate_use_pushover = true;
    app.core.ultimate_include_bond = false;
    app
}

fn assert_beam(app: &mut App, count: usize, [m, q, capacity, margin]: [f64; 4]) {
    assert_same_final_proof(stored_run(app));
    let demands = app.ultimate_demand_by_elem().unwrap();
    let mut actions = demands
        .iter()
        .filter_map(|(id, demand)| (id.0 != 0).then_some(demand.rc_beam_ultimate_shear));
    let expected = actions.next().unwrap().unwrap().unwrap();
    assert_eq!(expected.axial_range_n, [0.0; 2]);
    close(expected.max_mq[0].0, m);
    close(expected.max_mq[0].1, q);
    assert!(actions.all(|actions| actions == Some(Ok(expected))));
    let checks = app.compute_ultimate_checks().unwrap();
    assert_eq!(checks.len(), 1 + count);
    for row in checks.iter().filter(|row| row.elem != ElemId(0)) {
        assert!(row.ok, "{row:?}");
        close(row.qmu, q);
        close(row.qsu, capacity);
        close(row.shear_margin, margin);
    }
}

fn assert_same_final_proof(run: &PushoverResult) {
    let evidence = |members: &[PushoverMemberResponse]| {
        members
            .iter()
            .map(|r| (r.elem, r.rc_beam_ultimate_shear))
            .collect::<Vec<_>>()
    };
    let last = &run
        .confirmed_history
        .as_ref()
        .unwrap()
        .last()
        .unwrap()
        .members;
    assert!(last.iter().any(|r| r.rc_beam_ultimate_shear.is_some()));
    assert_eq!(evidence(&run.member_response), evidence(last));
}

fn reopen(app: &mut App, label: &str) -> App {
    let path =
        std::env::temp_dir().join(format!("sepika1889-{label}-{}.ovika", std::process::id()));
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
    loaded.core.ultimate_use_pushover = true;
    loaded
}

#[test]
fn whole_beam_recovery_finds_the_curve_peak_under_uniform_load() {
    // 全長4 m、全区間荷重1 N/mm。左右反力2 kN、中央曲げ2 kN·m。
    let mut app = adopted(model(true));
    let expected = [2e6, 2e3, 417_243.980_291_087_94, 208.621_990_145_54];
    assert_beam(&mut app, 1, expected);
    let mut loaded = reopen(&mut app, "whole");
    assert_beam(&mut loaded, 1, expected);
}

#[test]
fn whole_beam_cannot_be_certified_when_recovery_drops_a_nonzero_load_component() {
    let mut input = model(true);
    input.load_cases[0].member[0].dir[0] = 1e-16;
    assert_unchecked(&mut adopted(input), Issue::Recovery.reason());
}

fn assert_unchecked(app: &mut App, reason: &str) {
    assert_unchecked_rows(&app.compute_ultimate_checks().unwrap(), reason);
}

fn assert_unchecked_rows(checks: &[UltimateCheck], reason: &str) {
    for row in checks.iter().filter(|row| row.elem != ElemId(0)) {
        assert!(
            !row.ok && row.qsu.is_nan() && row.shear_margin.is_nan(),
            "{row:?}"
        );
        assert!(
            row.unchecked_reason
                .as_ref()
                .is_some_and(|r| r.contains(reason)),
            "{row:?}"
        );
    }
}

fn reference_checks(app: &mut App) -> Vec<UltimateCheck> {
    use sepika_design_jp::ultimate::{collect_rc_ultimate_checks, UltimateShearOptions};
    let members = &stored_run(app).confirmed_history.as_ref().unwrap()[1].members;
    let demand = sepika_job::member_demand_from_pushover(members, None).unwrap();
    collect_rc_ultimate_checks(
        &app.core.model,
        &demand,
        &UltimateShearOptions {
            include_bond: false,
            ..Default::default()
        },
    )
    .unwrap()
}

#[test]
fn a_weak_axis_member_load_never_becomes_a_verified_uniaxial_beam() {
    let mut input = model(false);
    input.load_cases[0].member.push(MemberLoad::manual(
        ElemId(1),
        [0.0, 1.0, 0.0],
        MemberLoadKind::Point { a: 500.0, p: 500.0 },
    ));
    let mut app = pushed(input);
    assert!(stored_run(&mut app)
        .shear_design_unavailable_at(1)
        .is_some());
    for row in reference_checks(&mut app)
        .iter()
        .filter(|row| row.elem != ElemId(0))
    {
        assert!(!row.ok);
        assert!(
            row.unchecked_reason
                .as_ref()
                .is_some_and(|r| r.contains("RC梁の弱軸曲げ・せん断")),
            "{row:?}"
        );
    }
}
