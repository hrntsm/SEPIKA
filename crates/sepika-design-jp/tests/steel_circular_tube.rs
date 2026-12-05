#[path = "fixtures/steel_h_column_combined_model.rs"]
mod input;

use sepika_core::dof::{Dof, Dof6Mask};
use sepika_core::ids::{ElemId, LoadCaseId, NodeId, SectionId, StoryId};
use sepika_core::model::{
    Constraint, ElementKind, FrameSectionUse, LoadCaseKind, LoadSource, MemberLoad, MemberLoadKind,
    Model, NodalLoad, Story,
};
use sepika_core::section_shape::SectionShape;
use sepika_design_jp::{
    run_confirmed_static_member_design_checks, run_member_design_checks, CheckKind, CheckOutcome,
    LoadTerm, MemberDesignCheckReport,
};
use sepika_solver::statics::analysis::Analysis;

const PIPE: ElemId = ElemId(0);
const CASE: LoadCaseId = LoadCaseId(0);
const INTERACTION: &str = "局部座屈の相互作用は別途照査";
const NET_SECTION_SCOPE: &str = "無欠損断面が対象。ボルト孔のある断面は別途照査";

fn pipe(kind: FrameSectionUse) -> Model {
    let mut model = input::cantilever(0.0, 0.0, 0.0);
    let old_section = &model.sections[0];
    let mut section = SectionShape::SteelPipe {
        outer_dia: 500.0,
        thick: 2.0,
    }
    .to_section(old_section.id, "円形鋼管 D500×2".into());
    section.material = old_section.material;
    section.frame_use = Some(kind);
    model.sections[0] = section;
    if kind == FrameSectionUse::Brace {
        model.elements[0].kind = ElementKind::Brace {
            tension_only: false,
        };
    }
    model.elements[0].rigid_zone.face_i = Some(0.0);
    model.elements[0].rigid_zone.face_j = Some(0.0);
    model
}

fn assess(model: &Model, term: LoadTerm) -> MemberDesignCheckReport {
    let analysis = Analysis::prepare(model).unwrap();
    let solved = analysis.confirmed_linear_static(CASE).unwrap();
    run_confirmed_static_member_design_checks(
        &solved,
        &sepika_design_jp::MemberDesignCheckOptions {
            term,
            ..Default::default()
        },
    )
    .unwrap()
}

fn check_ratio(
    report: &MemberDesignCheckReport,
    position: f64,
    equation: &str,
    kind: CheckKind,
) -> f64 {
    report
        .member_checks
        .iter()
        .filter(|(id, pos, _)| *id == PIPE && *pos == position)
        .find_map(|(_, _, outcome)| match outcome {
            CheckOutcome::Checked(result) if result.basis.contains(equation) => result
                .components
                .iter()
                .find(|component| component.kind == kind)
                .map(|component| component.ratio),
            _ => None,
        })
        .unwrap_or_else(|| panic!("{position} {equation} {kind:?}: {report:?}"))
}

fn near(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-5, "{actual} != {expected}");
}

#[test]
fn diameter_thickness_is_checked_for_all_steel_frame_uses_without_stresses() {
    for kind in [
        FrameSectionUse::Girder,
        FrameSectionUse::Column,
        FrameSectionUse::Brace,
    ] {
        let report = run_member_design_checks(&pipe(kind), &[], &[], &Default::default()).unwrap();
        near(
            check_ratio(&report, 0.5, "9.6", CheckKind::Provision),
            2.513_907,
        );
        assert!(report
            .member_checks
            .iter()
            .all(|(_, _, outcome)| match outcome {
                CheckOutcome::Checked(result) => result.basis.contains(NET_SECTION_SCOPE),
                CheckOutcome::Skipped { reason } => reason.contains(NET_SECTION_SCOPE),
            }));
    }
}

#[test]
fn a_tube_name_alone_cannot_establish_diameter_thickness() {
    let mut model = pipe(FrameSectionUse::Column);
    let section = &mut model.sections[0];
    section.name = "PIPE-500x2".into();
    section.shape = None;
    section.thickness = Some(2.0);
    section.property_basis = Default::default();
    let report = run_member_design_checks(&model, &[], &[], &Default::default()).unwrap();
    assert!(report.member_checks.iter().any(|(_, _, outcome)| {
        matches!(outcome, CheckOutcome::Skipped { reason }
            if reason.contains("9.6") && reason.contains("外径 D と管厚 t"))
    }));
}

#[test]
fn confirmed_long_and_wind_checks_keep_diameter_compression_shear_and_interaction() {
    let mut model = pipe(FrameSectionUse::Column);
    model.load_cases[0].nodal = vec![NodalLoad::manual(
        NodeId(1),
        [50_000.0, 0.0, -120_000.0, 0.0, 0.0, 0.0],
    )];
    let long = assess(&model, LoadTerm::Long);
    near(
        check_ratio(&long, 0.5, "9.6", CheckKind::Provision),
        2.513_907,
    );
    near(
        check_ratio(&long, 0.5, "4.1.2", CheckKind::AxialBending),
        1.945_318,
    );
    near(
        check_ratio(&long, 0.5, "4.1.5", CheckKind::Shear),
        1.129_870,
    );
    assert!(long.member_checks.iter().any(|(_, pos, outcome)| {
        *pos == 0.5
            && matches!(outcome, CheckOutcome::Skipped { reason } if reason.contains(INTERACTION))
    }));

    model.load_cases[0].kind = LoadCaseKind::Wind;
    let short = assess(&model, LoadTerm::Short);
    near(
        check_ratio(&short, 0.5, "4.1.2", CheckKind::AxialBending),
        1.296_878,
    );
    assert!(
        short.member_checks.iter().any(|(_, pos, outcome)| {
            *pos == 0.5
                && matches!(outcome, CheckOutcome::Skipped { reason }
            if reason.contains("参考") && reason.contains("1.1299"))
        }),
        "{short:?}"
    );
    assert!(!short.member_checks.iter().any(|(_, _, outcome)| {
        matches!(outcome, CheckOutcome::Checked(result) if result.basis.contains("4.1.5"))
    }));
}

#[test]
fn distributed_load_keeps_compression_and_requires_shear_and_interaction_review() {
    let mut model = pipe(FrameSectionUse::Girder);
    model.load_cases[0].member = vec![MemberLoad::manual(
        PIPE,
        [1.0, 0.0, 0.0],
        MemberLoadKind::Distributed {
            a: 0.0,
            b: 3_000.0,
            w1: 20.0,
            w2: 20.0,
        },
    )];
    let report = assess(&model, LoadTerm::Long);
    assert!(check_ratio(&report, 0.5, "4.1.2", CheckKind::AxialBending) > 0.0);
    for text in ["せん断座屈長さ", INTERACTION] {
        assert!(
            report.member_checks.iter().any(|(_, pos, outcome)| {
                *pos == 0.5
                    && matches!(outcome, CheckOutcome::Skipped { reason } if reason.contains(text))
            }),
            "{report:?}"
        );
    }
}

#[test]
fn supported_middle_point_checks_each_physical_shear_span_and_cut_side() {
    let mut model = pipe(FrameSectionUse::Girder);
    for node in &mut model.nodes {
        node.restraint = Dof6Mask::PINNED;
    }
    model.nodes[0].restraint.set_fixed(Dof::Rz);
    model.load_cases[0].member = vec![MemberLoad::manual(
        PIPE,
        [1.0, 0.0, 0.0],
        MemberLoadKind::Point {
            a: 1_500.0,
            p: 50_000.0,
        },
    )];
    let report = assess(&model, LoadTerm::Long);
    let near_load: Vec<_> = report
        .member_checks
        .iter()
        .filter_map(|(_, pos, outcome)| match outcome {
            CheckOutcome::Checked(result) if *pos == 0.5 && result.basis.contains("4.1.5") => {
                Some(result)
            }
            _ => None,
        })
        .collect();
    let [left, right] = near_load.as_slice() else {
        panic!("{report:?}");
    };
    assert!(left.detail.contains("集中荷重の左側"), "{left:?}");
    assert!(right.detail.contains("集中荷重の右側"), "{right:?}");
    near(left.ratio(), 0.397_593);
    near(right.ratio(), 0.397_593);
}

#[test]
fn auto_converted_point_load_does_not_define_a_physical_span() {
    let mut model = pipe(FrameSectionUse::Girder);
    model.nodes[1].restraint = Dof6Mask::PINNED;
    model.load_cases[0].member = vec![MemberLoad::auto(
        PIPE,
        [1.0, 0.0, 0.0],
        MemberLoadKind::Point {
            a: 1_500.0,
            p: 50_000.0,
        },
    )];
    let report = assess(&model, LoadTerm::Long);
    assert!(check_ratio(&report, 0.5, "4.1.2", CheckKind::AxialBending) > 0.0);
    assert!(
        report.member_checks.iter().any(|(_, pos, outcome)| {
            *pos == 0.5
                && matches!(outcome, CheckOutcome::Skipped { reason }
                if reason.contains("自動生成の横集中荷重") && reason.contains("せん断座屈長さ"))
        }),
        "{report:?}"
    );
    assert!(!report.member_checks.iter().any(|(_, _, outcome)| {
        matches!(outcome, CheckOutcome::Checked(result) if result.basis.contains("4.1.5"))
    }));
}

fn inclined_pipe_with_self_weight() -> Model {
    let mut model = pipe(FrameSectionUse::Column);
    model.nodes[1].coord = [0.5, 0.0, 3000.0];
    model.materials[0].density = 7.85e-9;
    let (nodal, member) =
        sepika_load::self_weight::self_weight_case_content(&model, &Default::default()).unwrap();
    assert!(member.is_empty());
    assert_eq!(nodal.len(), 2);
    assert!(nodal.iter().all(|load| load.source == LoadSource::Auto));
    model.load_cases[0].nodal = nodal;
    model
}

fn assert_automatic_load_span_unavailable(report: &MemberDesignCheckReport) {
    assert!(
        report.member_checks.iter().any(|(_, pos, outcome)| {
            *pos == 0.5
                && matches!(outcome, CheckOutcome::Skipped { reason }
                if reason.contains("横等価節点力") && reason.contains("せん断座屈長さ"))
        }),
        "{report:?}"
    );
    assert!(
        !report.member_checks.iter().any(|(_, _, outcome)| {
            matches!(outcome, CheckOutcome::Checked(result) if result.basis.contains("4.1.5"))
        }),
        "{report:?}"
    );
}

#[test]
fn inclined_cantilever_distinguishes_self_weight_from_an_actual_point_load() {
    let mut model = inclined_pipe_with_self_weight();
    let report = assess(&model, LoadTerm::Long);
    assert!(check_ratio(&report, 0.5, "4.1.2", CheckKind::AxialBending) > 0.0);
    assert_automatic_load_span_unavailable(&report);

    let actual_tip_force = model.load_cases[0]
        .nodal
        .iter()
        .find(|load| load.node == NodeId(1))
        .unwrap()
        .values;
    model.load_cases[0].nodal = vec![NodalLoad::manual(NodeId(1), actual_tip_force)];
    let report = assess(&model, LoadTerm::Long);
    assert!(check_ratio(&report, 0.5, "4.1.5", CheckKind::Shear) > 0.0);
}

#[test]
fn inclined_tube_with_two_supports_does_not_treat_self_weight_as_unloaded_span() {
    let mut model = inclined_pipe_with_self_weight();
    model.nodes[1].restraint = Dof6Mask::PINNED;
    model.load_cases[0].nodal.push(NodalLoad::manual(
        NodeId(1),
        [0.0, 0.0, 0.0, 0.0, 55_000_000.0, 0.0],
    ));
    let report = assess(&model, LoadTerm::Long);
    assert_automatic_load_span_unavailable(&report);

    model.load_cases[0]
        .nodal
        .retain(|load| load.source == LoadSource::Manual);
    let report = assess(&model, LoadTerm::Long);
    assert!(check_ratio(&report, 0.5, "4.1.5", CheckKind::Shear) > 0.0);
}

#[test]
fn generated_ai_force_is_used_for_stresses_without_establishing_a_physical_load_point() {
    let mut model = pipe(FrameSectionUse::Column);
    let base_id = StoryId(0);
    let story_id = StoryId(1);
    model
        .stories
        .push(Story::new(base_id, "下階".into(), Some(0.0), Some(0.0)));
    model
        .stories
        .push(Story::new(story_id, "上階".into(), Some(3000.0), Some(0.0)));
    model.nodes[0].story = Some(base_id);
    model.nodes[1].story = Some(story_id);
    model.nodes[1].restraint.set_fixed(Dof::Uy);
    model.load_cases[0].kind = LoadCaseKind::Seismic;
    let force = [50_000.0, 0.0, 0.0, 0.0, 0.0, 0.0];
    model.load_cases[0].nodal = vec![NodalLoad::seismic_ai(story_id, NodeId(1), force)];
    let report = assess(&model, LoadTerm::Short);
    let bending = check_ratio(&report, 0.5, "4.1.2", CheckKind::AxialBending);
    assert!(bending > 0.0);
    assert_automatic_load_span_unavailable(&report);
    assert!(!report.member_checks.iter().any(|(_, _, outcome)| {
        matches!(outcome, CheckOutcome::Skipped { reason } if reason.contains("短期せん断の参考比"))
    }));

    let mut rigid_model = model.clone();
    rigid_model.nodes[1].restraint.set_fixed(Dof::Rz);
    let mut master = rigid_model.nodes[1].clone();
    master.id = NodeId(2);
    master.coord[0] += 2000.0;
    master.restraint = Dof6Mask::FIXED;
    master.restraint.set_free(Dof::Ux);
    rigid_model.nodes.push(master);
    let mut anchor = rigid_model.nodes[1].clone();
    anchor.id = NodeId(3);
    anchor.coord[1] += 3000.0;
    anchor.restraint = Dof6Mask::FIXED;
    rigid_model.nodes.push(anchor);
    let mut brace_section = rigid_model.sections[0].clone();
    brace_section.id = SectionId(1);
    brace_section.frame_use = Some(FrameSectionUse::Brace);
    rigid_model.sections.push(brace_section);
    let mut brace = rigid_model.elements[0].clone();
    brace.id = ElemId(1);
    brace.kind = ElementKind::Brace {
        tension_only: false,
    };
    brace.nodes = [NodeId(1), NodeId(3)].into_iter().collect();
    brace.section = Some(SectionId(1));
    rigid_model.elements.push(brace);
    rigid_model.constraints.push(Constraint::rigid_diaphragm(
        story_id,
        NodeId(2),
        vec![NodeId(1)],
    ));
    rigid_model.load_cases[0].nodal[0].node = NodeId(2);
    let report = assess(&rigid_model, LoadTerm::Short);
    near(
        check_ratio(&report, 0.5, "4.1.2", CheckKind::AxialBending),
        bending,
    );
    assert_automatic_load_span_unavailable(&report);
    assert!(report.member_checks.iter().any(|(id, pos, outcome)| {
        *id == PIPE && *pos == 0.5
            && matches!(outcome, CheckOutcome::Skipped { reason } if reason.contains("剛床を介して受ける地震時の横等価節点力"))
    }));
    rigid_model.load_cases[0].nodal[0].source = LoadSource::Manual;
    let report = assess(&rigid_model, LoadTerm::Short);
    assert!(report.member_checks.iter().any(|(id, pos, outcome)| {
        *id == PIPE && *pos == 0.5
            && matches!(outcome, CheckOutcome::Skipped { reason } if reason.contains("せん断方向の拘束を確認できず"))
    }));

    model.load_cases[0].nodal = vec![NodalLoad::manual(NodeId(1), force)];
    let report = assess(&model, LoadTerm::Short);
    near(
        check_ratio(&report, 0.5, "4.1.2", CheckKind::AxialBending),
        bending,
    );
    assert!(report.member_checks.iter().any(|(_, pos, outcome)| {
        *pos == 0.5
            && matches!(outcome, CheckOutcome::Skipped { reason } if reason.contains("短期せん断の参考比=1.1299"))
    }));
}

#[test]
fn a_real_translation_reaction_can_bound_a_span_without_a_nodal_force() {
    let mut model = pipe(FrameSectionUse::Column);
    model.nodes[1].restraint.set_fixed(Dof::Ux);
    model.load_cases[0].nodal = vec![NodalLoad::manual(
        NodeId(1),
        [0.0, 0.0, 0.0, 0.0, 55_000_000.0, 0.0],
    )];
    let report = assess(&model, LoadTerm::Long);
    assert!(check_ratio(&report, 0.5, "4.1.5", CheckKind::Shear) > 0.0);
}

#[test]
fn short_non_wind_load_reports_shear_reference_without_compression_allowable() {
    let mut model = pipe(FrameSectionUse::Column);
    model.load_cases[0].kind = LoadCaseKind::Snow;
    model.load_cases[0].nodal = vec![NodalLoad::manual(
        NodeId(1),
        [50_000.0, 0.0, -120_000.0, 0.0, 0.0, 0.0],
    )];
    let report = assess(&model, LoadTerm::Short);
    let reasons: Vec<_> = report
        .member_checks
        .iter()
        .filter_map(|(_, pos, outcome)| match outcome {
            CheckOutcome::Skipped { reason } if *pos == 0.5 => Some(reason.as_str()),
            _ => None,
        })
        .collect();
    assert!(reasons
        .iter()
        .any(|reason| reason.contains("短期せん断の参考比=1.1299")));
    assert!(reasons
        .iter()
        .any(|reason| reason.contains("圧縮・曲げ照査は未算定")));
    assert!(reasons.iter().any(|reason| reason.contains(INTERACTION)));
    assert!(!report.member_checks.iter().any(|(_, _, outcome)| {
        matches!(outcome, CheckOutcome::Checked(result) if result.basis.contains("4.1.2"))
    }));
}

#[test]
fn modern_diameter_failure_can_be_outside_the_legacy_excess_range() {
    let mut model = pipe(FrameSectionUse::Column);
    let mut section = SectionShape::SteelPipe {
        outer_dia: 500.0,
        thick: 5.0,
    }
    .to_section(model.sections[0].id, "円形鋼管 D500×5".into());
    section.frame_use = model.sections[0].frame_use;
    section.material = model.sections[0].material;
    model.sections[0] = section;
    let report = assess(&model, LoadTerm::Long);
    assert!(check_ratio(&report, 0.5, "9.6", CheckKind::Provision) > 1.0);
    assert!(report.member_checks.iter().any(|(_, _, outcome)| {
        matches!(outcome, CheckOutcome::Skipped { reason } if reason.contains("式(4.1)の限度") && reason.contains("適用範囲外"))
    }));
}
