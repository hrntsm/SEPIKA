#[path = "fixtures/steel_panel_model.rs"]
mod fixture;
use sepika_core::dof::Dof6Mask;
use sepika_core::ids::{NodeId, StoryId};
use sepika_core::model::{default_load_cases, PanelZoneMode};
use sepika_design_jp::secondary::holding_capacity::{FrameType, MemberRank};
use sepika_design_jp::secondary::story_metrics::StoryMetricsCtx;
use sepika_job::compute::{compute_pushover, compute_seismic};
use sepika_job::holding::{HoldingInput, HoldingModel, HoldingRun};
use sepika_job::AnalysisSettings;
use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;
use sepika_solver::statics::analysis::{approximate_period_s, SeismicDir};

#[test]
fn holding_uses_selected_steps_and_rejects_a_different_generation() {
    let mut model = fixture::steel_panel_model();
    model.panel_zone = PanelZoneMode::None;
    model.load_cases = default_load_cases();
    model.stories.truncate(2);
    model.nodes[2].coord = [6000.0, 0.0, 0.0];
    model.elements[1].nodes = [NodeId(2), NodeId(3)].into_iter().collect();
    for i in [1, 2] {
        model.nodes[i].restraint = Dof6Mask::FIXED;
    }
    for (story, ids) in [[1, 2], [0, 3]].into_iter().enumerate() {
        for id in ids {
            model.nodes[id].story = Some(StoryId(story as u32));
            model.stories[story].node_ids.push(NodeId(id as u32));
        }
    }
    model.stories[1].seismic_weight = Some(20_000.0);
    let dir = SeismicDir::X;
    let cfg = AnalysisSettings {
        push_steps: 3,
        push_apply_long_term: false,
        push_use_drift_angle: false,
        push_dir: dir,
        c0: 0.2,
        z: 1.0,
        ..Default::default()
    };
    model
        .constraints
        .push(sepika_core::model::Constraint::rigid_diaphragm(
            StoryId(1),
            NodeId(0),
            vec![NodeId(3)],
        ));
    let loads = sepika_job::compute_seismic_auto_load_cases(&model, &cfg, None);
    sepika_job::apply_auto_load_cases(&mut model, &loads.cases);
    let mut concentrated = compute_pushover(model.clone(), cfg).unwrap();
    let verify_width = |run: &sepika_solver::nonlinear::pushover::PushoverResult| {
        use sepika_design_jp::steel::limits::SteelLimitCriteria;
        use sepika_solver::nonlinear::pushover::SteelLimitKind;
        for (member, kind) in [
            (0, SteelLimitKind::ColumnWidthThickness),
            (2, SteelLimitKind::BeamWidthThickness),
        ] {
            assert!(
                run.steel_limit_checks.iter().any(|event| {
                    event.check.member.0 == member
                        && event.check.kind == kind
                        && event.check.width_thickness_warning().is_some()
                        && !event.check.prevents_design_adoption()
                }),
                "部材 {member} の幅厚比"
            );
        }
    };
    verify_width(&concentrated);
    {
        use sepika_solver::dynamic::lumped_mass::reduction::IdentificationSource;
        use sepika_solver::nonlinear::pushover::{PushoverTarget, SteelLimitKind};
        let points = &concentrated.capacity_curve;
        let second = points[1].roof_disp.abs();
        concentrated.target = Some(PushoverTarget::from_max_disp(second));
        assert_eq!(
            IdentificationSource::new(&model, &concentrated)
                .unwrap()
                .limit()
                .0,
            1
        );
        let unavailable = concentrated
            .steel_limit_checks
            .iter_mut()
            .find(|event| event.check.kind == SteelLimitKind::BeamWidthThickness)
            .unwrap();
        unavailable.step = points[1].step;
        unavailable.check.ratio = None;
        assert!(IdentificationSource::new(&model, &concentrated).is_ok());
        assert_eq!(
            sepika_design_jp::secondary::holding_capacity::design_unavailable_at(
                &concentrated,
                points[1].step
            )
            .as_deref()
            .map(|reason| reason.contains("鋼部材の別途照査")),
            Some(true)
        );
    }
    model.elements[2].force_regime = sepika_core::model::ForceRegime::Fiber;
    let seismic = |d| {
        compute_seismic(
            model.clone(),
            cfg.seismic_cfg(d),
            approximate_period_s(&model),
        )
        .unwrap()
    };
    let x = seismic(dir);
    let y = seismic(SeismicDir::Y);
    let mut run = compute_pushover(model.clone(), cfg).unwrap();
    verify_width(&run);
    run.identify_wall_input(vec![42]);
    let ds = run
        .evaluation_point(
            EvaluationPurpose::Ds,
            dir,
            run.capacity_curve[0].step,
            "初回".into(),
        )
        .unwrap();
    let qu = run
        .evaluation_point(
            EvaluationPurpose::HoldingCapacity,
            dir,
            run.capacity_curve[2].step,
            "最終".into(),
        )
        .unwrap();
    let evaluate = |generation: &[u8], record_history| {
        let source = HoldingRun {
            saved: false,
            run: &run,
            point: Some(&ds),
            conditions: cfg,
            expected_generation: &[42],
        };
        HoldingModel::new(&model)
            .demand(&cfg, dir)
            .unwrap()
            .evaluate(HoldingInput {
                same_loading: true,
                record_history,
                ds: source,
                capacity: Some(HoldingRun {
                    point: Some(&qu),
                    expected_generation: generation,
                    ..source
                }),
                other_collapse: None,
                seismic: StoryMetricsCtx {
                    seismic_x: Some(&x),
                    seismic_y: Some(&y),
                    ..Default::default()
                },
                frame: FrameType::SteelFrame,
                manual_rank: Some(MemberRank::FA),
                steel_checks: None,
                wall_structure: false,
                column_ranks: &Default::default(),
                registered_reviews: &[],
                column_reviews: vec![],
                column_unavailable: &[],
                bond_for: &|_| panic!("鋼部材のみ"),
            })
    };
    let (preview, temporary) = evaluate(&[42], false);
    assert!(temporary.evidence.unwrap().history.is_none());
    let (result, output) = evaluate(&[42], true);
    let (result, ranks) = result.unwrap();
    assert_eq!(preview.unwrap().0.stories[0].qu, result.stories[0].qu);
    assert_eq!(ranks, [MemberRank::FA]);
    assert!((result.stories[0].qud - 20_000.0).abs() < 1e-6);
    assert!((result.stories[0].qu - 4000.0).abs() < 1e-5);
    let e = output.evidence.unwrap();
    assert_eq!(e.groups.len(), 1);
    let group = &e.groups[0];
    assert_eq!(group.layer, 0);
    assert_eq!(group.candidate.as_ref().unwrap().0, MemberRank::FA);
    assert!(group.members.is_empty());
    assert!(matches!(
        group.state,
        sepika_design_jp::secondary::holding_ds::DsCandidateState::Candidate
    ));
    assert_eq!(e.ds.step, 0);
    assert_eq!(e.capacity.step, 2);
    let history = e.history.unwrap();
    assert_eq!(history.series.len(), 1);
    let series = &history.series[0];
    assert_eq!(series.run_id, ds.run_id);
    assert!(series.missing_steps.is_empty());
    assert_eq!(series.steps.len(), 3);
    assert!((series.steps[2].base_n - 4000.).abs() < 1e-5);
    assert!((series.steps[2].stories[0].shear_n.unwrap() - 4000.).abs() < 1e-5);
    let source = output.source.unwrap();
    assert_eq!(source.ds_point.step, ds.step);
    assert_eq!(source.capacity_point.step, qu.step);
    let (invalid, output) = evaluate(&[43], true);
    assert!(invalid.is_err_and(|e| e.contains("生成入力")));
    assert!(output.source.is_none());
    assert!(output.evidence.is_none());
}

#[test]
fn 鉄骨柱脚は未入力だけで採用を保留せず割当後に未確認項目と符号を示す() {
    use sepika_core::ids::SectionId;
    use sepika_core::model::{ColumnBaseKind, ColumnBaseSpec, Model, SectionBase};
    use sepika_design_jp::secondary::adoption::adoption_reasons;

    let reasons =
        |m: &Model| adoption_reasons(m, m, SeismicDir::X, None, false, None, &[]).join("");
    let mut model = fixture::steel_panel_model();
    assert!(!reasons(&model).contains("柱脚"));
    model.column_bases.push(ColumnBaseSpec {
        mark: "B1".into(),
        kind: ColumnBaseKind::Exposed,
        product: None,
        plate_mm: None,
        anchors: None,
        detail_mm: None,
        springs: None,
    });
    for section in [SectionId(0), SectionId(1)] {
        model.section_bases.push(SectionBase {
            section,
            mark: "B1".into(),
        });
    }
    let result = reasons(&model);
    assert!(result.contains("S柱 ID 0: 柱脚 B1"), "{result}");
    assert!(result.contains("耐力・接合部の性能・認定条件等は未確認"));
    assert!(!result.contains("S柱 ID 1: 柱脚 B1"));
}
