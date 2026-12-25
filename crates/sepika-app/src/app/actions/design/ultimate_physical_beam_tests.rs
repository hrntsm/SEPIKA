use super::*;
use sepika_core::dof::{Dof, Dof6Mask};
use sepika_core::model::{ForceRegime, GirderTorsionMode, MemberLoad, MemberLoadKind, Model};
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
    rebar.cover = 37.0;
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
    model.nodes[1].restraint.set_fixed(Dof::Ux);
    let mut app = solve_beam_model(model);
    app.generate_stories_action();
    app.run_seismic(SeismicDir::Y);
    app.core.analysis_cfg.push_dir = SeismicDir::Y;
    app.core.analysis_cfg.push_steps = 3;
    app.core.analysis_cfg.push_use_drift_angle = false;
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
fn isolated_rc_beam_without_axial_load_can_be_adopted_after_initial_gravity() {
    let mut app = adopted(model(false));
    let run = stored_run(&mut app);
    for step in [0, 1] {
        assert_eq!(
            sepika_design_jp::secondary::holding_capacity::design_unavailable_at(run, step),
            None
        );
        let member = run.confirmed_history.as_ref().unwrap()[step as usize]
            .members
            .iter()
            .find(|member| member.elem == ElemId(1))
            .unwrap();
        let actions = member.rc_beam_ultimate_shear.unwrap().unwrap();
        assert_eq!(actions.axial_range_n, [0.0; 2]);
        close(actions.max_mq[0].0, 80e6);
        close(actions.max_mq[0].1, 60e3);
    }
    let checks = app.compute_ultimate_checks().unwrap();
    let beam = checks.iter().find(|row| row.elem == ElemId(1)).unwrap();
    assert!(beam.ok, "{beam:?}");
    close(beam.qmu, 60e3);
}

#[test]
fn actual_axial_load_on_rc_beam_keeps_the_shear_adoption_restriction() {
    let mut input = model(false);
    input.load_cases[0].nodal.push(NodalLoad::manual(
        NodeId(3),
        [-1_000.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    ));
    let mut app = pushed(input);
    let run = stored_run(&mut app);
    let first = &run.confirmed_history.as_ref().unwrap()[0];
    let beam = first
        .members
        .iter()
        .find(|member| member.elem == ElemId(1))
        .unwrap();
    close(beam.axial, 1_000.0);
    let reason =
        sepika_design_jp::secondary::holding_capacity::design_unavailable_at(run, 1).unwrap();
    assert!(reason.contains("RC梁に軸力が作用"), "{reason}");
}

#[test]
fn brittle_beam_does_not_adopt_failure_under_initial_gravity() {
    let mut input = model(false);
    input.nodes[1].restraint.set_fixed(Dof::Ux);
    input.stress_cfg.rc_brittle[2]
        .members
        .push(sepika_core::model::RcBrittleMember {
            elem: ElemId(1),
            layer: 0,
            basis: "梁のせん断先行".into(),
        });
    input.load_cases[0].member = [100., 3900.]
        .map(|a| {
            MemberLoad::manual(
                ElemId(1),
                [0., 0., -1.],
                MemberLoadKind::Point { a, p: 800_000. },
            )
        })
        .to_vec();
    let mut app = solve_beam_model(input);
    app.generate_stories_action();
    app.run_seismic(SeismicDir::Y);
    app.core.analysis_cfg.push_dir = SeismicDir::Y;
    app.run_pushover();
    let error = app.core.scoped.last_error.as_deref().unwrap();
    assert!(error.contains("初期重力"), "{error}");
}

#[test]
fn shear_capacity_reached_by_an_axially_free_rc_beam_prevents_adoption() {
    let mut input = model(false);
    input.load_cases[0].member = [100.0, 3_900.0]
        .map(|a| {
            MemberLoad::manual(
                ElemId(1),
                [0.0, 0.0, -1.0],
                MemberLoadKind::Point { a, p: 800_000.0 },
            )
        })
        .to_vec();
    let mut app = pushed(input);
    let run = stored_run(&mut app);
    let event = run
        .shear_yields
        .iter()
        .find(|event| event.elem == ElemId(1))
        .unwrap();
    let detail = event.detail.unwrap();
    assert!(detail.is_rc);
    close(detail.shear_n[0].abs(), 800e3);
    let reason =
        sepika_design_jp::secondary::holding_capacity::design_unavailable_at(run, event.step + 1)
            .unwrap();
    assert!(reason.contains("終局せん断耐力Quに到達"), "{reason}");
}

fn reference_checks(app: &mut App) -> Vec<UltimateCheck> {
    use sepika_design_jp::ultimate::{collect_rc_ultimate_checks, UltimateShearOptions};
    let members = &stored_run(app).confirmed_history.as_ref().unwrap()[1].members;
    let demand = sepika_design_jp::ultimate::member_demand_from_pushover(members, None).unwrap();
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
    assert!(
        sepika_design_jp::secondary::holding_capacity::design_unavailable_at(
            stored_run(&mut app),
            1
        )
        .is_some()
    );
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
