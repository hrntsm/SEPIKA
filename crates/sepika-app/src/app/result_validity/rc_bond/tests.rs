use super::*;
use crate::app::project_file::reopen;
use crate::app::rc_wall_side_column_tests::{fixture::input_model, wall_app};
use PushoverSign::{Negative, Positive};
use RcBondAdoption::{Confirmed, Failed, Pending};
use SeismicDir::{X, Y};

impl RcBondAdoptions<'_> {
    fn beam_check(
        &self,
        id: ElemId,
    ) -> Option<Result<sepika_design_jp::ultimate::RcUltimateBeamThroughBondCheck, &'static str>>
    {
        Some(self.beam_input(id)?.check(&self.app.core.model, id))
    }
}

fn evidence(finding: Finding) -> Evidence {
    Evidence {
        finding: Some(finding),
        reason: match finding {
            Finding::Passed => "全段の応力度、打切り筋の必要延長とも適合",
            Finding::Failed => "付着余裕度0.95",
            Finding::Omitted => "付着割裂を生じないことを別途確認した想定",
        }
        .into(),
        reference: "試験用配筋詳細図 S-21（第3版）".into(),
    }
}

impl App {
    pub(crate) fn confirm_test_rc_bonds(&mut self) {
        let dir = self.core.scoped.pushover_view_dir;
        let sign = self.core.analysis_cfg.push_sign;
        let checks = self.rc_bond_adoptions(dir, sign);
        let records: Vec<_> = self
            .bond_members()
            .filter_map(|(id, _)| {
                checks
                    .record(id, evidence(Finding::Omitted))
                    .map(|r| (id, r))
            })
            .collect();
        for (id, record) in records {
            self.save_bond_record(id, dir, sign, record);
        }
    }

    pub(crate) fn fail_test_rc_bond(&mut self, id: ElemId) {
        let dir = self.core.scoped.pushover_view_dir;
        let sign = self.core.analysis_cfg.push_sign;
        let record = self
            .rc_bond_adoptions(dir, sign)
            .record(id, evidence(Finding::Failed))
            .unwrap();
        self.save_bond_record(id, dir, sign, record);
    }
}

include!("../../../../tests/support/rc_bond_fixtures.rs");

#[test]
fn column_end_reinforcement_and_cutoff_length_invalidate_external_bond_evidence() {
    use sepika_core::ids::SectionId;
    let mut app = wall_app(input_model());
    let id = ElemId(0);
    let model = &mut app.core.model;
    let mut end = model
        .element_section(model.element(id).unwrap())
        .unwrap()
        .clone();
    let end_id = SectionId(model.sections.len() as u32);
    end.id = end_id;
    end.name = "柱脚増筋".into();
    let Some(SectionShape::RcColumnRect { rebar, .. }) = &mut end.shape else {
        unreachable!()
    };
    rebar.x[0] += 1;
    model.sections.push(end);
    model.set_member_end_sections(id, [Some(end_id), None]);
    model.set_rc_column_cutoff_lengths(id, [Some(1600.), None]);
    app.confirm_test_rc_bonds();
    let mut app = reopen(app);
    assert_eq!(app.rc_bond_adoptions(X, Positive).for_member(id), Confirmed);
    app.core
        .model
        .set_rc_column_cutoff_lengths(id, [Some(1599.), None]);
    assert!(matches!(
        app.rc_bond_adoptions(X, Positive).for_member(id),
        Pending(_)
    ));
    app.core
        .model
        .set_rc_column_cutoff_lengths(id, [Some(1600.), None]);
    assert_eq!(app.rc_bond_adoptions(X, Positive).for_member(id), Confirmed);
    let Some(SectionShape::RcColumnRect { rebar, .. }) =
        &mut app.core.model.sections[end_id.index()].shape
    else {
        unreachable!()
    };
    rebar.x[0] += 1;
    assert!(matches!(
        app.rc_bond_adoptions(X, Positive).for_member(id),
        Pending(_)
    ));
}

#[test]
fn external_pass_is_limited_to_confirmed_member_direction_and_conditions_after_reopening() {
    let mut app = wall_app(input_model());
    app.run_seismic(X);
    app.run_pushover();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let id = ElemId(0);
    let checks = app.rc_bond_adoptions(X, Positive);
    let mut missing = evidence(Finding::Omitted);
    missing.reference = "　".into();
    assert!(checks.record(id, missing).is_none());
    let mut missing = evidence(Finding::Passed);
    missing.reason.clear();
    assert!(checks.record(id, missing).is_none());
    let record = checks.record(id, evidence(Finding::Passed)).unwrap();
    app.save_bond_record(id, X, Positive, record);
    let mut app = reopen(reopen(app));
    assert_eq!(app.rc_bond_adoptions(X, Positive).for_member(id), Confirmed);
    let csv = crate::summary::build_report_csv(&app);
    assert!(csv.contains("別途照査で適合") && csv.contains("試験用配筋詳細図 S-21"));
    for (axis, sign, elem) in [
        (X, Negative, id),
        (Y, Positive, id),
        (X, Positive, ElemId(1)),
    ] {
        assert!(matches!(
            app.rc_bond_adoptions(axis, sign).for_member(elem),
            Pending(_)
        ));
    }
    app.core.ultimate_biaxial_shear = true;
    assert!(matches!(
        app.rc_bond_adoptions(X, Positive).for_member(id),
        Pending(_)
    ));
    app.core.ultimate_biaxial_shear = false;
    let section = app.core.model.element(id).unwrap().section.unwrap();
    let Some(SectionShape::RcColumnRect { rebar, .. }) =
        &mut app.core.model.sections[section.index()].shape
    else {
        panic!()
    };
    rebar.cover += 1.0;
    let app = reopen(app);
    assert!(matches!(
        app.rc_bond_adoptions(X, Positive).for_member(id),
        Pending(_)
    ));
    assert!(crate::summary::build_report_csv(&app).contains("再確認が必要"));
}

#[test]
fn external_failure_cannot_be_replaced_by_an_exemption_or_disabling_the_check() {
    let mut app = wall_app(input_model());
    let id = ElemId(0);
    app.confirm_test_rc_bonds();
    assert_eq!(app.rc_bond_adoptions(X, Positive).for_member(id), Confirmed);
    app.fail_test_rc_bond(id);
    app.core.ultimate_include_bond = false;
    app.core.design_rank_auto = false;
    let app = reopen(app);
    let checks = app.rc_bond_adoptions(X, Positive);
    assert!(matches!(checks.for_member(id), Failed(_)));
    assert!(checks.record(id, evidence(Finding::Omitted)).is_none());
    let csv = crate::summary::build_report_csv(&app);
    assert!(
        csv.contains("設計上FD") && csv.contains("Qu採用保留") && csv.contains("付着余裕度0.95")
    );
}

#[test]
fn restoring_the_same_point_after_a_save_preserves_column_bond_failure_over_an_exemption() {
    let mut app = wall_app(input_model());
    app.run_seismic(X);
    app.run_pushover();
    crate::app::tests::select_holding_points(&mut app);
    let elem = ElemId(0);
    let ds = EvaluationPurpose::Ds;
    app.adopt_holding_evaluation(ds).unwrap();
    app.confirm_test_rc_bonds();
    assert_eq!(
        app.rc_bond_adoptions(X, Positive).for_member(elem),
        Confirmed
    );
    let saved = &mut app
        .core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .holding_evaluations[0];
    saved.test_column_bond_failure(elem);
    let original = saved.point.clone();
    let run = app
        .core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .pushover_x
        .as_mut()
        .unwrap();
    let other = run
        .capacity_curve
        .iter()
        .find(|point| point.step != original.step)
        .unwrap()
        .step;
    run.ds_evaluation = Some(
        run.evaluation_point(ds, X, other, "別の評価点".into())
            .unwrap(),
    );
    app.adopt_holding_evaluation(ds).unwrap();
    let mut app = reopen(app);
    assert!(matches!(
        app.rc_bond_adoptions(X, Positive).for_member(elem),
        Pending(_)
    ));
    app.core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .pushover_x
        .as_mut()
        .unwrap()
        .ds_evaluation = Some(original);
    app.adopt_holding_evaluation(ds).unwrap();
    let app = reopen(app);
    let checks = app.rc_bond_adoptions(X, Positive);
    assert!(matches!(checks.for_member(elem), Failed(_)));
    assert!(checks.record(elem, evidence(Finding::Omitted)).is_none());
    let report = crate::summary::build_report_csv(&app);
    assert!(
        report.contains("設計上FD")
            && report.contains("Qu採用保留")
            && report.contains("付着割裂の別途照査表 A-6 不適合")
    );
}

#[test]
fn changing_the_adopted_step_or_local_column_conditions_requires_reconfirmation() {
    let mut app = wall_app(input_model());
    app.run_seismic(X);
    app.run_pushover();
    crate::app::tests::select_holding_points(&mut app);
    app.adopt_holding_evaluation(EvaluationPurpose::Ds).unwrap();
    app.confirm_test_rc_bonds();
    let id = ElemId(0);
    let beam = ElemId(2);
    app.core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .holding_evaluations[0]
        .test_confirm_through_main_bars(id, RcColumnLocalDirection::Y);
    let mut app = reopen(app);
    let checks = app.rc_bond_adoptions(X, Positive);
    assert!(matches!(checks.for_member(id), Pending(_)));
    assert_eq!(checks.for_member(beam), Confirmed);
    app.core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .holding_evaluations[0]
        .point
        .step += 1;
    assert!(matches!(
        app.rc_bond_adoptions(X, Positive).for_member(beam),
        Pending(_)
    ));
}

const BEAM: ElemId = ElemId(2);

#[test]
fn girder_cutoff_and_end_sections_invalidate_saved_bond_after_reopening() {
    use sepika_core::ids::SectionId;
    let mut app = beam_app();
    app.save_beam_bond(BEAM, X, Positive, through()).unwrap();
    let mut app = reopen(app);
    assert!(app
        .rc_bond_adoptions(X, Positive)
        .beam_input(BEAM)
        .is_some());
    app.core
        .model
        .set_rc_girder_cutoff_lengths(BEAM, [[None; 2], [Some(850.), None], [None; 2]]);
    assert!(app
        .rc_bond_adoptions(X, Positive)
        .beam_input(BEAM)
        .is_none());
    app.core
        .model
        .set_rc_girder_cutoff_lengths(BEAM, [[None; 2]; 3]);
    let mut end = app.core.model.sections[1].clone();
    end.id = SectionId(app.core.model.sections.len() as u32);
    let Some(SectionShape::RcBeamRect { rebar, .. }) = &mut end.shape else {
        unreachable!()
    };
    rebar.top = vec![3, 2];
    let id = end.id;
    app.core.model.sections.push(end);
    app.core
        .model
        .set_member_end_sections(BEAM, [None, Some(id)]);
    let app = reopen(app);
    assert!(app
        .rc_bond_adoptions(X, Positive)
        .beam_input(BEAM)
        .is_none());
}

#[test]
fn through_checks_cannot_cover_unchecked_extra_girder_bars_after_reopening() {
    let mut app = beam_app();
    let model = &mut app.core.model;
    let Some(SectionShape::RcBeamRect { rebar, .. }) = &mut model.sections[1].shape else {
        unreachable!()
    };
    rebar.top = vec![4];
    rebar.bottom = vec![2];
    let mut end = model.sections[1].clone();
    end.id = sepika_core::ids::SectionId(model.sections.len() as u32);
    let Some(SectionShape::RcBeamRect { rebar, .. }) = &mut end.shape else {
        unreachable!()
    };
    rebar.top = vec![4, 2];
    let id = end.id;
    model.sections.push(end);
    model.set_member_end_sections(BEAM, [Some(id), None]);
    let mut input = through();
    input.distance_mm = BeamSection::read(model, BEAM, true, 0.).unwrap().span_mm / 2.;
    input.top = Some(true);
    input.mz_kn_m = -49.5;
    input.both_ends = Some(false);
    input.layers[0].count = 4;
    input.layers[0].clear_mm = 90.;
    input.layers[1] = Layer::default();
    let check = input.check(model, BEAM).unwrap();
    assert!(check.controlling_layer().is_some(), "{check:?}");
    assert!(matches!(check.bond_adoption(), Pending(_)), "{check:?}");
    app.save_beam_bond(BEAM, X, Positive, input).unwrap();
    let app = reopen(app);
    let checks = app.rc_bond_adoptions(X, Positive);
    assert!(checks.beam_input(BEAM).is_some());
    assert!(matches!(checks.for_member(BEAM), Pending(_)));
}

#[test]
fn elastic_through_checks_remain_pending_after_reopening_a_girder_with_a_cutoff() {
    use sepika_core::model::{MemberLoad, MemberLoadKind};
    use sepika_design_jp::ultimate::{RcBeamBondLayout, RcUltimateBondMomentDistribution};
    let mut app = beam_app();
    let model = &mut app.core.model;
    let Some(SectionShape::RcBeamRect { rebar, .. }) = &mut model.sections[1].shape else {
        unreachable!()
    };
    rebar.top = vec![2];
    rebar.bottom = vec![2];
    model.set_rc_girder_cutoff_lengths(BEAM, [[Some(850.), None], [None; 2], [None; 2]]);
    model.load_cases[0].nodal.clear();
    model.load_cases[0].member.push(MemberLoad::manual(
        BEAM,
        [0., 0., -1.],
        MemberLoadKind::Distributed {
            a: 0.,
            b: 2400.,
            w1: 10.,
            w2: 10.,
        },
    ));
    let input = ElasticInput {
        nonyielding: true,
        basis: "主筋別付着、端部の打切りは未照査".into(),
        representative: true,
        yield_mpa: 380.,
        factor: 1.5,
        distribution: Some(RcUltimateBondMomentDistribution::NearAntisymmetric),
        layouts: std::array::from_fn(|_| [RcBeamBondLayout::Through, RcBeamBondLayout::Through]),
        layers: [through().layers; 3],
    };
    let preview = app.preview_elastic_bond(BEAM, X, Positive, input).unwrap();
    assert!(
        preview
            .details
            .iter()
            .any(|line| line.contains("部材全体の付着照査を代表できません")),
        "{:?}",
        preview.details
    );
    assert!(matches!(preview.summary.bond_adoption(), Pending(_)));
    let _ = app.run_holding_review();
    let _ = app.run_ultimate_review();
    assert_eq!(app.core.scoped.review_diagnostics.len(), 2);
    app.core.scoped.staleness.unsaved_changes = false;
    app.save_elastic_bond(BEAM, X, Positive, preview).unwrap();
    assert!(app.core.scoped.review_diagnostics.is_empty());
    assert!(app.core.scoped.staleness.unsaved_changes);
    let app = reopen(app);
    let checks = app.rc_bond_adoptions(X, Positive);
    assert!(checks.elastic_record(BEAM).is_some());
    assert!(matches!(checks.for_member(BEAM), Pending(_)));
}

#[test]
fn second_layer_cutoff_controls_design_rank_and_qu_in_both_rank_modes() {
    use crate::app::tests::holding_clear_span;
    use sepika_design_jp::ultimate::{RcSecondLayerBar::Cutoff, RcSecondLayerCutoff};
    let mut model = crate::app::rc_wall_side_column_tests::fixture::expanded_model();
    model.sections[1] = beam_app().core.model.sections[1].clone();
    let mut app = holding_clear_span::rc_rank_portal(model, false, 3000.);
    app.core.ultimate_include_bond = true;
    app.confirm_test_rc_bonds();
    let mut input = BeamInput {
        through: false,
        cutoff: Some(RcSecondLayerCutoff {
            bars: vec![Cutoff { length_mm: 1700. }; 2],
            single_stage_confirmed: true,
            toward_j: Some(true),
            ..Default::default()
        }),
        ..through()
    };
    input.layers[1].plane = Plane::Unconfirmed;
    app.save_beam_bond(BEAM, X, Positive, input.clone())
        .unwrap();
    let reason = app.compute_holding_capacity().err().unwrap();
    assert!(
        reason.contains("付着未確認") && reason.contains("Quの採用保留"),
        "{reason}"
    );
    let _ = app.run_ultimate_review();
    assert_eq!(app.core.scoped.review_diagnostics.len(), 2);
    input.layers[1] = through().layers[1];
    app.save_beam_bond(BEAM, X, Positive, input.clone())
        .unwrap();
    assert_eq!(
        app.rc_bond_adoptions(X, Positive).for_member(BEAM),
        Confirmed
    );
    assert!(app.core.scoped.review_diagnostics.is_empty());
    let _ = app.run_holding_review();
    assert!(app.diagnostic_csv().contains("D08012"));
    for update in 0..5 {
        match update {
            0 => app.set_ultimate_include_bond(false),
            1 => app.set_ultimate_upper_factor(1.3),
            2 => app.set_ultimate_biaxial_bending(!app.core.ultimate_biaxial_bending),
            3 => app.set_ultimate_biaxial_shear(!app.core.ultimate_biaxial_shear),
            _ => app.set_ultimate_use_pushover(!app.core.ultimate_use_pushover),
        }
        assert!(!app.diagnostic_csv().contains("D08012"), "変更 {update}");
        match update {
            0 => app.set_ultimate_include_bond(true),
            1 => app.set_ultimate_upper_factor(1.),
            2 => app.set_ultimate_biaxial_bending(!app.core.ultimate_biaxial_bending),
            3 => app.set_ultimate_biaxial_shear(!app.core.ultimate_biaxial_shear),
            _ => app.set_ultimate_use_pushover(!app.core.ultimate_use_pushover),
        }
        assert!(app.diagnostic_csv().contains("D08012"));
    }
    input.cutoff.as_mut().unwrap().bars[0] = Cutoff { length_mm: 1000. };
    app.save_beam_bond(BEAM, X, Positive, input).unwrap();
    let mut app = reopen(app);
    for auto in [true, false] {
        app.core.design_rank_auto = auto;
        let reason = app.compute_holding_capacity().err().unwrap();
        assert!(
            reason.contains("RC部材 ID 2")
                && reason.contains("設計上FD")
                && reason.contains("延長不足")
                && reason.contains("Quの採用保留"),
            "{reason}"
        );
    }
}

#[test]
fn second_layer_cutoff_records_shortage_even_without_stress_results() {
    use sepika_design_jp::ultimate::{RcSecondLayerBar::Cutoff, RcSecondLayerCutoff};
    let mut app = beam_app();
    let input = BeamInput {
        through: false,
        both_ends: Some(false),
        layers: Default::default(),
        cutoff: Some(RcSecondLayerCutoff {
            bars: vec![Cutoff { length_mm: 1163.50 }, Cutoff { length_mm: 1163.49 }],
            single_stage_confirmed: true,
            toward_j: Some(true),
            ..Default::default()
        }),
        ..through()
    };
    app.save_beam_bond(BEAM, X, Negative, input).unwrap();
    let app = reopen(app);
    let checks = app.rc_bond_adoptions(X, Negative);
    assert!(matches!(checks.for_member(BEAM),Failed(reason) if reason.contains("延長不足")));
    assert!(checks.record(BEAM, evidence(Finding::Passed)).is_none());
    assert!(checks.description(BEAM).contains("打切り筋2番"));
}

#[test]
fn rc_frame_faces_reach_ultimate_checks_for_both_force_regimes() {
    use sepika_core::model::ForceRegime;
    use sepika_design_jp::rc::rc_member_clear_span;

    for regime in [ForceRegime::Fiber, ForceRegime::ConcentratedSpring] {
        let mut app = beam_app();
        for elem in &mut app.core.model.elements {
            elem.force_regime = regime;
            elem.rigid_zone = Default::default();
        }
        let model = &app.core.model;
        assert!(rc_member_clear_span(model.element(BEAM).unwrap(), model).is_err());
        app.run_preparation();
        assert_eq!(app.core.scoped.last_error, None);
        let model = &app.core.model;
        for (id, face, rigid, span) in [(BEAM, 300., 212.5, 1800.), (ElemId(0), 175., 25., 2650.)] {
            let elem = model.element(id).unwrap();
            let zone = elem.rigid_zone;
            assert_eq!(elem.force_regime, regime);
            assert_eq!(
                (zone.face_i, zone.face_j),
                (Some(face), Some(face)),
                "{zone:?}"
            );
            assert_eq!((zone.length_i, zone.length_j), (rigid, rigid));
            assert_eq!(rc_member_clear_span(elem, model).unwrap(), span);
        }
        for i in 0..app.core.model.load_cases.len() {
            app.run_linear_static(sepika_core::ids::LoadCaseId(i as u32));
            assert_eq!(app.core.scoped.last_error, None);
        }
        app.save_beam_bond(BEAM, X, Positive, through()).unwrap();
        let checks = app.compute_ultimate_checks().unwrap();
        let beam = checks.iter().find(|r| r.elem == BEAM).unwrap();
        assert!((beam.bond_margin - 0.970421).abs() < 5e-7, "{beam:?}");
        let column = checks.iter().find(|r| r.elem == ElemId(0)).unwrap();
        assert!((column.qmu - 259277.667).abs() < 0.001, "{column:?}");
        assert!(column.qsu.is_nan() && beam.qsu.is_nan());
        if regime == ForceRegime::ConcentratedSpring {
            for id in [BEAM, ElemId(3)] {
                app.core.model.set_member_rc_beam_reference(id,
                    Some(sepika_core::model::RcBeamReference::AntisymmetricHalfMemberWithoutAxialForce));
            }
        }
        app.core.analysis_cfg.push_apply_long_term = true;
        app.core.analysis_cfg.push_use_max_disp = false;
        app.run_seismic(X);
        app.run_pushover();
        if regime == ForceRegime::ConcentratedSpring {
            assert!(app
                .core
                .scoped
                .last_error
                .as_deref()
                .unwrap()
                .contains("中間部材荷重"));
            app.core.analysis_cfg.push_apply_long_term = false;
            app.run_pushover();
            let reason = app.core.scoped.last_error.as_deref().unwrap();
            assert!(
                reason.contains("柱の曲げひび割れ式の軸応力度範囲"),
                "{reason}"
            );
            // 初期重力なしでは片側の柱が引張になるため、終局判定への採用拒否は柱をファイバーにして確認する。
            for column in &mut app.core.model.elements[..2] {
                column.force_regime = ForceRegime::Fiber;
            }
            app.run_pushover();
        }
        assert_eq!(app.core.scoped.last_error, None);
        let point = app
            .displayed_pushover()
            .unwrap()
            .capacity_curve
            .last()
            .unwrap();
        assert!(point.step > 0 && point.base_shear > 0.);
        if regime == ForceRegime::Fiber {
            let run = app.displayed_pushover().unwrap();
            let adopted = run
                .evaluation_point(
                    EvaluationPurpose::HoldingCapacity,
                    X,
                    point.step,
                    "フェース距離の照合".into(),
                )
                .unwrap();
            let reason = sepika_design_jp::secondary::holding_capacity::confirmed_response(
                run,
                &adopted,
                EvaluationPurpose::HoldingCapacity,
            )
            .unwrap_err()
            .reason;
            assert!(
                reason.contains("部材ID 2") && reason.contains("RC梁に軸力"),
                "{reason}"
            );
        } else {
            app.core.ultimate_use_pushover = true;
            assert!(app
                .compute_ultimate_checks()
                .unwrap_err()
                .contains("ultimate_gravity_missing"));
        }
    }
}

#[test]
fn beam_planes_reach_the_ultimate_table_and_report_only_in_the_recorded_direction() {
    let mut app = beam_app();
    for i in 0..app.core.model.load_cases.len() {
        app.run_linear_static(sepika_core::ids::LoadCaseId(i as u32));
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
    }
    app.save_beam_bond(BEAM, X, Positive, through()).unwrap();
    let mut app = reopen(app);
    let checks = app.compute_ultimate_checks().unwrap();
    let beam = checks.iter().find(|r| r.elem == BEAM).unwrap();
    assert!(matches!(beam.bond_adoption(), Failed(_)), "{beam:?}");
    let layers = beam.beam_through_bond.as_ref().unwrap();
    assert_eq!(layers.controlling_layer().unwrap().0, 2);
    assert!((beam.bond_margin - 0.970421).abs() < 5e-7);
    assert!(beam.detail.contains("2段目") && beam.detail.contains("応力度NG"));
    let report = crate::summary::build_report_csv(&app);
    assert!(report.contains("配筋図S-21") && report.contains("算定済みの最小余裕度は2段目"));
    app.core.analysis_cfg.push_sign = Negative;
    assert!(app
        .compute_ultimate_checks()
        .unwrap()
        .iter()
        .all(|c| c.beam_through_bond.is_none()));
    for (dir, sign, id) in [
        (X, Negative, BEAM),
        (Y, Positive, BEAM),
        (X, Positive, ElemId(3)),
    ] {
        assert!(matches!(
            app.rc_bond_adoptions(dir, sign).for_member(id),
            Pending(_)
        ));
    }
}

#[test]
fn a_partial_beam_failure_survives_disabling_reopening_and_restoring_the_section() {
    let mut app = beam_app();
    let mut partial = through();
    partial.layers[0].plane = Plane::Unconfirmed;
    app.save_beam_bond(BEAM, X, Positive, partial).unwrap();
    let mut passing = through();
    passing.both_ends = Some(false);
    assert!(app
        .save_beam_bond(BEAM, X, Positive, passing.clone())
        .is_err());
    app.core.ultimate_include_bond = false;
    let mut app = reopen(app);
    let checks = app.rc_bond_adoptions(X, Positive);
    assert!(matches!(checks.for_member(BEAM), Failed(_)));
    assert!(checks.record(BEAM, evidence(Finding::Omitted)).is_none());
    app.core.ultimate_include_bond = true;
    app.core.model.materials[0].fc = Some(27.);
    assert!(matches!(
        app.rc_bond_adoptions(X, Positive).for_member(BEAM),
        Pending(_)
    ));
    app.save_beam_bond(BEAM, X, Positive, passing).unwrap();
    assert_eq!(
        app.rc_bond_adoptions(X, Positive).for_member(BEAM),
        Confirmed
    );
    app.core.model.materials[0].fc = Some(24.);
    assert!(matches!(
        app.rc_bond_adoptions(X, Positive).for_member(BEAM),
        Failed(_)
    ));
}

#[test]
fn an_unknown_inner_plane_is_pending_until_separately_confirmed() {
    let mut app = beam_app();
    let mut input = through();
    input.through = false;
    assert!(app
        .save_beam_bond(BEAM, X, Positive, input.clone())
        .is_err());
    input.through = true;
    input.layers[1].plane = Plane::Unconfirmed;
    app.save_beam_bond(BEAM, X, Positive, input.clone())
        .unwrap();
    let mut app = reopen(app);
    let checks = app.rc_bond_adoptions(X, Positive);
    assert!(matches!(checks.for_member(BEAM), Pending(_)));
    assert!(checks.beam_check(BEAM).unwrap().unwrap().layers[1]
        .stress
        .is_err());
    input.layers[1].plane = Plane::Reinforced;
    input.layers[1].area_mm2 = 142.66;
    input.layers[1].spacing_mm = 100.;
    app.save_beam_bond(BEAM, X, Positive, input).unwrap();
    let mut app = reopen(app);
    let checks = app.rc_bond_adoptions(X, Positive);
    assert_eq!(checks.for_member(BEAM), Confirmed);
    let check = checks.beam_check(BEAM).unwrap().unwrap();
    assert_eq!(check.controlling_layer().unwrap().0, 1);
    assert!((check.layers[1].stress.unwrap().capacity_mpa - 2.25).abs() < 1e-12);
    app.core.ultimate_include_bond = false;
    assert!(matches!(
        app.rc_bond_adoptions(X, Positive).for_member(BEAM),
        Pending(_)
    ));
}

#[test]
fn one_layer_through_bond_uses_the_beam_section_with_slab_or_unset_plate() {
    use sepika_core::ids::{MaterialId, NodeId, SectionId};
    use sepika_core::model::{FrameSectionUse, PlateAssignment, SlabPlate};
    let mut app = beam_app();
    let m = &mut app.core.model;
    let Some(SectionShape::RcBeamRect { rebar, .. }) = &mut m.sections[1].shape else {
        unreachable!()
    };
    rebar.top = vec![2];
    rebar.bottom = vec![2];
    let mut input = through();
    input.both_ends = Some(false);
    let reference = input
        .check(m, BEAM)
        .unwrap()
        .controlling_layer()
        .unwrap()
        .1
        .margin();
    let id = SectionId(m.sections.len() as u32);
    let mut section = SectionShape::RcSlab { thickness: 150. }.to_section(id, "S15".into());
    section.frame_use = Some(FrameSectionUse::Slab);
    section.material = Some(MaterialId(0));
    m.sections.push(section);
    for (i, source) in [(4, 3), (5, 2)] {
        let mut node = m.nodes[source].clone();
        node.id = NodeId(i);
        node.coord[1] = 1500.;
        m.nodes.push(node);
    }
    m.add_enclosed_slab_from_nodes(
        &[NodeId(2), NodeId(3), NodeId(4), NodeId(5)],
        SlabPlate {
            section: Some(id),
            ..Default::default()
        },
    );
    let index = m.floor_assignment_regions.regions.len() - 1;
    for unset in [false, true] {
        if unset {
            app.core.model.floor_assignment_regions.regions[index].assignment =
                PlateAssignment::Unset;
            app.core.model.slabs.clear();
        }
        app.save_beam_bond(BEAM, X, Positive, input.clone())
            .unwrap();
        let checks = app.rc_bond_adoptions(X, Positive);
        assert_eq!(checks.for_member(BEAM), Confirmed);
        assert_eq!(
            checks
                .beam_check(BEAM)
                .unwrap()
                .unwrap()
                .controlling_layer()
                .unwrap()
                .1
                .margin(),
            reference
        );
    }
}

#[test]
fn slab_frame_preserves_second_layer_cutoff_adoption_without_slab_reinforcement() {
    use sepika_design_jp::ultimate::{
        RcSecondLayerBar::{Cutoff, Through},
        RcSecondLayerCutoff,
    };
    let mut app = slab_frame(true);
    let mut input = BeamInput {
        through: false,
        both_ends: Some(false),
        cutoff: Some(RcSecondLayerCutoff {
            bars: vec![Cutoff { length_mm: 1400. }, Through],
            single_stage_confirmed: true,
            toward_j: Some(true),
            common_plane_confirmed: true,
            intersections: [None, None],
        }),
        ..through()
    };
    let bare = beam_app();
    let reference = input.check(&bare.core.model, BEAM).unwrap().detail();
    app.save_beam_bond(BEAM, X, Positive, input.clone())
        .unwrap();
    input.cutoff.as_mut().unwrap().bars[1] = Cutoff { length_mm: 1163.49 };
    app.save_beam_bond(BEAM, X, Negative, input).unwrap();
    let app = reopen(app);
    let positive = app.rc_bond_adoptions(X, Positive);
    assert_eq!(positive.for_member(BEAM), Confirmed);
    assert_eq!(
        positive.beam_check(BEAM).unwrap().unwrap().detail(),
        reference
    );
    let negative = app.rc_bond_adoptions(X, Negative);
    assert!(matches!(negative.for_member(BEAM),Failed(reason) if reason.contains("延長不足")));
    let report = crate::summary::build_report_csv(&app);
    assert!(report.contains("負加力　付着不適合・設計上FD") && report.contains("Qu採用保留"));
}
