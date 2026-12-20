use super::*;
use sepika_core::ids::MaterialId;
use sepika_core::model::{
    FrameSectionUse, LoadCase, LoadCaseKind, LoadCombination, MaterialCategory, NodalLoad,
};
use sepika_core::section_shape::{RcRectColumnRebar, RectColumnHoop, SectionShape};
use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;

#[path = "ultimate_physical_beam_tests.rs"]
mod physical_beam;

include!("../../../../tests/support/ultimate565_rc_fixtures.rs");

#[test]
fn review_uses_the_prepared_beam_and_reports_missing_analysis_separately() {
    let mut app = solve_beam_model(beam_model(&[4], &[2]));
    let before = app.core.model.clone();
    let review = app.ultimate_review().unwrap();
    assert!(review.iter().any(|c| c.elem == ElemId(1)));
    assert!(app.core.model.eq_ignoring_dofmap(&before));
    let committed = app.compute_ultimate_checks().unwrap();
    assert_eq!(review.len(), committed.len());
    for (a, b) in review.iter().zip(committed) {
        assert_eq!(a.elem, b.elem);
        assert_eq!(a.unchecked_reason, b.unchecked_reason);
        assert_eq!(a.ok, b.ok);
        assert_eq!(a.mu.to_bits(), b.mu.to_bits());
    }
    app.core.scoped.results = None;
    assert!(app.ultimate_review().unwrap_err().needs_analysis);
}

#[test]
fn actual_rc_beam_reports_reference_strengths_from_signed_gravity_without_passing_a_free_end() {
    // b/D=400/600、dt=61 mm、SD295・Fc24。
    for (direction, top, bottom, expected_mu) in [
        (-1.0, 4, 2, 217_594_806.213),
        (1.0, 4, 2, 108_797_403.107),
        (1.0, 2, 3, 163_196_104.660),
    ] {
        let mut model = beam_model(&[top], &[bottom]);
        for (index, force_n) in [(0, -20_000.0), (2, 30_000.0)] {
            let shear_n = direction * force_n;
            let moment_n_mm = 750.0 * shear_n;
            model.load_cases[index].nodal.push(NodalLoad::manual(
                NodeId(3),
                [0.0, 0.0, shear_n, 0.0, -moment_n_mm, 0.0],
            ));
        }
        let mut app = solve_beam_model(model);
        close(beam_forces(&app, 0).at[0].1[5], -direction * 135e6);
        close(
            beam_forces(&app, 0).at.last().unwrap().1[5],
            -direction * 15e6,
        );
        close(beam_forces(&app, 2).at[0].1[5], direction * 202.5e6);
        close(
            beam_forces(&app, 2).at.last().unwrap().1[5],
            direction * 22.5e6,
        );
        let demand = app
            .ultimate_demand_by_elem()
            .unwrap()
            .into_iter()
            .find(|(elem, _)| *elem == ElemId(1))
            .unwrap()
            .1;
        close(demand.mz, direction * 67.5e6);
        close(demand.q_long.unwrap(), 10_000.0);
        let checks = app.compute_ultimate_checks().unwrap();
        let beam = checks.iter().find(|check| check.elem == ElemId(1)).unwrap();
        close(beam.mu, expected_mu);
        assert!(beam.bond_stress.is_none());
        assert!(!beam.ok);
        let reason = beam.unchecked_reason.as_deref().unwrap();
        assert!(
            reason.contains("ultimate_beam_hinge_free_end: j端"),
            "{reason}"
        );
        assert!(
            reason.contains("ultimate_beam_hinge_shear_upper_bound_unverified:"),
            "{reason}"
        );
        assert!(beam.detail.contains("参考曲げ略算 Mu"));
        assert!(beam.qmu.is_nan() && beam.shear_margin.is_nan() && beam.bond_margin.is_nan());
    }
}

#[test]
fn cantilever_tip_moment_is_zero_only_without_an_applied_couple() {
    use sepika_design_jp::ultimate::StaticBeamBending;

    for (tip_moment_nmm, expected) in [
        (0.0, StaticBeamBending::Signed),
        (-5_000.0, StaticBeamBending::Mixed),
    ] {
        let mut model = beam_model(&[4], &[2]);
        for (case, shear_n, moment_nmm) in [(0, 20_000.0, 0.0), (2, -30_000.0, tip_moment_nmm)] {
            model.load_cases[case].nodal.push(NodalLoad::manual(
                NodeId(3),
                [0.0, 0.0, shear_n, 0.0, moment_nmm, 0.0],
            ));
        }
        let app = solve_beam_model(model);
        let (_, demand) = app
            .ultimate_demand_by_elem()
            .unwrap()
            .into_iter()
            .find(|(elem, _)| *elem == ElemId(1))
            .unwrap();
        close(demand.mz, -60e6 - tip_moment_nmm);
        assert_eq!(demand.static_beam_bending, expected, "{tip_moment_nmm}");
    }
}

#[test]
fn actual_rc_beam_without_static_bending_has_no_tension_side() {
    for bottom_bars in [2, 4] {
        let mut app = solve_beam_model(beam_model(&[4], &[bottom_bars]));
        let checks = app.compute_ultimate_checks().unwrap();
        let beam = checks.iter().find(|check| check.elem == ElemId(1)).unwrap();
        assert!(!beam.ok);
        assert!(beam.mu.is_nan() && beam.bond_stress.is_none());
        let reason = beam.unchecked_reason.as_deref().unwrap();
        assert!(reason.contains("ultimate_beam_mz_zero:"), "{reason}");
    }
}

#[test]
fn public_unsigned_static_forces_leave_only_the_rc_beam_unchecked() {
    use sepika_design_jp::ultimate::collect_rc_ultimate_checks;

    let mut model = beam_model(&[4], &[2]);
    model.load_cases[0].nodal.push(NodalLoad::manual(
        NodeId(3),
        [0.0, 0.0, 0.0, 0.0, 20e6, 0.0],
    ));
    let app = solve_beam_model(model);
    close(beam_forces(&app, 0).at[0].1[5], -20e6);
    let forces = static_case_forces(&app, 0);
    let q_long = sepika_job::q_long_map_from_member_forces(forces);
    let demand = sepika_job::member_demand_from_static_forces(forces, Some(&q_long));
    let checks = collect_rc_ultimate_checks(&app.core.model, &demand, &Default::default()).unwrap();
    let beam = checks.iter().find(|check| check.elem == ElemId(1)).unwrap();
    assert!(!beam.ok);
    assert!(beam.mu.is_nan());
    let reason = beam.unchecked_reason.as_deref().unwrap();
    assert!(reason.contains("ultimate_beam_mz_unverified:"), "{reason}");
    let column = checks.iter().find(|check| check.elem == ElemId(0)).unwrap();
    assert!(column.unchecked_reason.is_some());
    assert!(column.mu > 0.0);
}

#[test]
fn actual_rc_beam_without_reinforcement_on_the_tension_side_leaves_only_the_beam_unchecked() {
    for (top, bottom, moment_n_mm, side) in [
        (&[][..], &[2][..], -20e6, "上端"),
        (&[4][..], &[][..], 20e6, "下端"),
    ] {
        let mut model = beam_model(top, bottom);
        model.load_cases[0].nodal.push(NodalLoad::manual(
            NodeId(3),
            [0.0, 0.0, 0.0, 0.0, -moment_n_mm, 0.0],
        ));
        let mut app = solve_beam_model(model);
        close(beam_forces(&app, 0).at[0].1[5], moment_n_mm);
        let checks = app.compute_ultimate_checks().unwrap();
        let beam = checks.iter().find(|check| check.elem == ElemId(1)).unwrap();
        assert!(!beam.ok);
        assert!(beam.mu.is_nan() && beam.shear_margin.is_nan() && beam.bond_margin.is_nan());
        let reason = beam.unchecked_reason.as_deref().unwrap();
        assert!(
            reason.contains("ultimate_beam_tension_rebar_missing:"),
            "{reason}"
        );
        assert!(reason.contains(side), "{reason}");
        let column = checks.iter().find(|check| check.elem == ElemId(0)).unwrap();
        assert!(column.unchecked_reason.is_some());
        assert!(column.mu > 0.0);
    }
}

#[test]
fn actual_rc_beam_shear_uses_a_valid_physical_span_even_if_legacy_span_is_negative() {
    use sepika_core::dof::{Dof, Dof6Mask};
    use sepika_core::model::{ForceRegime, PanelZoneMode, RcBeamReference, RigidZone, ZoneSource};
    use sepika_core::section_shape::{RebarSize, StandardRebar};

    let mut model = beam_model(&[3], &[3]);
    model.panel_zone = PanelZoneMode::None;
    model.nodes[3].coord[0] = 1_500.0;
    model.nodes[3].restraint = Dof6Mask::FIXED;
    model.nodes[3].restraint.set_free(Dof::Uz);
    let SectionShape::RcBeamRect { rebar, .. } = model.sections[1].shape.clone().unwrap() else {
        unreachable!()
    };
    let mut rebar = rebar;
    rebar.main_dia = RebarSize::Standard(StandardRebar::D19);
    rebar.cover = 37.5;
    rebar.stirrup.dia = RebarSize::Standard(StandardRebar::D10);
    let mut section = SectionShape::RcBeamRect {
        b: 250.0,
        d: 350.0,
        rebar,
    }
    .to_section(SectionId(1), "検定梁".into());
    section.frame_use = Some(FrameSectionUse::Girder);
    section.material = Some(MaterialId(0));
    section.rebar_material = Some(MaterialId(1));
    section.shear_rebar_material = Some(MaterialId(1));
    model.sections[1] = section;
    model.elements[1].force_regime = ForceRegime::ConcentratedSpring;
    model.set_member_rc_beam_reference(
        ElemId(1),
        Some(RcBeamReference::AntisymmetricHalfMemberWithoutAxialForce),
    );

    let mut support = model.sections[0].clone();
    let SectionShape::RcColumnRect { rebar, .. } = support.shape.take().unwrap() else {
        unreachable!()
    };
    let mut rebar = rebar;
    rebar.x = vec![4];
    rebar.y = vec![10];
    let mut section = SectionShape::RcColumnRect {
        b: 400.0,
        d: 2_000.0,
        rebar,
    }
    .to_section(SectionId(2), "幅側で支持する柱".into());
    section.frame_use = Some(FrameSectionUse::Column);
    section.material = support.material;
    section.rebar_material = support.rebar_material;
    section.shear_rebar_material = support.shear_rebar_material;
    model.sections.push(section);
    for i in 0..2_u32 {
        let mut base = model.nodes[2 + i as usize].clone();
        base.id = NodeId(4 + i);
        base.coord[2] = 0.0;
        model.nodes.push(base);
        let mut column = model.elements[0].clone();
        column.id = ElemId(2 + i);
        column.nodes = [NodeId(4 + i), NodeId(2 + i)].into_iter().collect();
        column.section = Some(SectionId(2));
        column.local_axis.ref_vector = [0.0, 1.0, 0.0];
        model.elements.push(column);
    }
    for elem in &mut model.elements {
        elem.rigid_zone = RigidZone {
            source_i: ZoneSource::Manual,
            source_j: ZoneSource::Manual,
            ..Default::default()
        };
    }
    model.load_cases[0].nodal.push(NodalLoad::manual(
        NodeId(3),
        [0.0, 0.0, -10_000.0, 0.0, 0.0, 0.0],
    ));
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
    app.core.ultimate_use_pushover = true;
    let po = app
        .core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .pushover_y
        .as_mut()
        .unwrap();
    let response = &po.confirmed_history.as_ref().unwrap()[1];
    let actions = response
        .members
        .iter()
        .find(|member| member.elem == ElemId(1))
        .unwrap()
        .rc_beam_ultimate_shear
        .unwrap()
        .unwrap();
    assert_eq!(actions.axial_range_n, [0.0; 2]);
    assert_eq!(actions.max_mq[1], (0.0, 0.0));
    // 等断面・両端回転拘束で両端の実柱面まで200 mm。材端から200 mmの最外曲げはQ×550 mm。
    close(actions.max_mq[0].0, 5_500_000.0);
    close(actions.max_mq[0].1, 10_000.0);
    po.capacity_evaluation = Some(
        po.evaluation_point(
            EvaluationPurpose::HoldingCapacity,
            SeismicDir::Y,
            response.step,
            "実柱面間の単軸応答".into(),
        )
        .unwrap(),
    );

    let model = &app.core.model;
    assert!(
        sepika_design_jp::rc::rc_member_clear_span(&model.elements[1], model)
            .unwrap_err()
            .to_string()
            .contains("正の内法長さが成立しません")
    );
    let checks = app.compute_ultimate_checks().unwrap();
    let beam = checks.iter().find(|check| check.elem == ElemId(1)).unwrap();
    assert!(beam.mu.is_nan() && beam.bond_stress.is_none(), "{beam:?}");
    assert!(beam
        .unchecked_reason
        .as_deref()
        .unwrap()
        .contains("ultimate_clear_span_invalid"));
    close(beam.qmu, 10_000.0);
    close(beam.qsu, 163_789.083_862_271);
    close(beam.shear_margin, 16.378_908_386_227);

    let saved = app
        .core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .pushover_y
        .as_mut()
        .unwrap();
    let selected = &mut saved.confirmed_history.as_mut().unwrap()[1];
    let confirmed_members = selected.members.clone();
    selected
        .members
        .iter_mut()
        .find(|member| member.elem == ElemId(1))
        .unwrap()
        .rc_beam_ultimate_shear = None;
    let checks = app.compute_ultimate_checks().unwrap();
    let beam = checks.iter().find(|check| check.elem == ElemId(1)).unwrap();
    assert!(beam.qsu.is_nan() && beam.shear_margin.is_nan(), "{beam:?}");

    for cause in ["confirmed_member_duplicate", "confirmed_member_nonfinite"] {
        let run = app
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .pushover_y
            .as_mut()
            .unwrap();
        let members = &mut run.confirmed_history.as_mut().unwrap()[1].members;
        members.clone_from(&confirmed_members);
        let beam = members.iter().position(|m| m.elem == ElemId(1)).unwrap();
        if cause == "confirmed_member_duplicate" {
            members.push(members[beam]);
        } else {
            members[beam].rp = f64::NAN;
        }
        let error = app.compute_ultimate_checks().unwrap_err();
        assert!(error.contains(cause), "{error}");
        assert_eq!(error.matches("member=").count(), 1, "{error}");
        assert!(error.ends_with("member=1"), "{error}");
    }
}

#[test]
fn actual_rc_fixed_beam_reports_an_unconfirmed_mechanism_or_released_end() {
    use sepika_core::{dof::Dof6Mask, model::EndCondition};

    for (condition, expected) in [
        (
            EndCondition::Fixed,
            "ultimate_beam_hinge_mechanism_unverified:",
        ),
        (
            EndCondition::Pinned,
            "ultimate_beam_hinge_end_released: j端",
        ),
    ] {
        let mut model = beam_model(&[2], &[2]);
        model.nodes[3].restraint = Dof6Mask::FIXED;
        model.elements[1].end_cond[1] = condition;
        let mut app = solve_beam_model(model);
        let checks = app.compute_ultimate_checks().unwrap();
        let beam = checks.iter().find(|check| check.elem == ElemId(1)).unwrap();
        assert!(!beam.ok && beam.qmu.is_nan());
        let reason = beam.unchecked_reason.as_deref().unwrap();
        assert!(reason.contains(expected), "{reason}");
    }
}
