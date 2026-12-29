use sepika_core::dof::{Dof, Dof6Mask};
use sepika_core::ids::{ElemId, MaterialId, NodeId, SectionId, StoryId};
use sepika_core::model::{
    default_load_cases, ElementData, ElementKind, EndCondition, ForceRegime, FrameSectionUse,
    LoadCombination, LocalAxis, Material, MaterialCategory, Model, NodalLoad, Node, Story,
};
use sepika_core::section_shape::SectionShape;
use sepika_design_jp::design_load::{DesignLoad, MemberDesignLoad};
use sepika_design_jp::LoadTerm;
use sepika_element::frame::beam::MemberForces;
fn steel_route_two_demand(
    model: &Model,
    combo: &LoadCombination,
) -> Result<sepika_design_jp::steel_route_two::SteelRouteTwoDemand, String> {
    let mut model = model.clone();
    model.combinations = vec![combo.clone()];
    let batch = sepika_job::static_analysis::CombinationJob::new(&model, 0)?.run()?;
    let response = combined(&batch);
    let source = |id| batch.cases.iter().find(|row| row.0 == id).map(|(_, r)| r);
    let load = MemberDesignLoad::resolve(
        &model,
        Ok(DesignLoad::Combination(combo.id)),
        LoadTerm::Short,
    );
    let gravity = sepika_solver::statics::linear::complete_design_gravity_forces(
        &sepika_design_jp::design_load::design_gravity_terms(&model, load.terms()),
        |id| source(id).map(|r| r.member_forces.as_slice()),
    )?;
    sepika_job::steel_route_two::steel_route_two_demand(
        &load,
        &response.member_forces,
        &gravity,
        source,
    )
}

fn braced_upper_story() -> Model {
    let mut elements = Vec::new();
    let mut add = |i, j, section, kind, conditions| {
        elements.push(ElementData {
            id: ElemId(elements.len() as u32),
            nodes: [NodeId(i), NodeId(j)].into_iter().collect(),
            section: Some(SectionId(section)),
            kind,
            end_cond: conditions,
            local_axis: LocalAxis {
                ref_vector: [0.0, 1.0, 0.0],
            },
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0; 3]; 2],
            plastic_zone: None,
            spring: None,
        });
    };
    let fixed = EndCondition::Fixed;
    let pinned = EndCondition::Pinned;
    add(0, 2, 0, ElementKind::Beam, [fixed, pinned]);
    add(1, 3, 0, ElementKind::Beam, [fixed, pinned]);
    add(2, 4, 0, ElementKind::Beam, [pinned; 2]);
    add(3, 5, 0, ElementKind::Beam, [pinned; 2]);
    add(2, 3, 1, ElementKind::Beam, [pinned; 2]);
    add(4, 5, 1, ElementKind::Beam, [pinned; 2]);
    add(2, 5, 2, ElementKind::Brace, [pinned; 2]);
    let stories = (0..3)
        .map(|i| {
            let mut story = Story::new(
                StoryId(i),
                format!("{}F", i + 1),
                Some(3000.0 * i as f64),
                Some(0.0),
            );
            story.node_ids = vec![NodeId(i * 2), NodeId(i * 2 + 1)];
            story
        })
        .collect();
    let nodes = (0..6)
        .map(|i| {
            let mut restraint = Dof6Mask::FIXED;
            if i >= 2 {
                restraint.set(Dof::Ux, false);
                restraint.set(Dof::Uz, false);
            }
            Node {
                id: NodeId(i),
                coord: [4000.0 * (i % 2) as f64, 0.0, 3000.0 * (i / 2) as f64],
                restraint,
                mass: None,
                story: Some(StoryId(i / 2)),
                support_spring: None,
            }
        })
        .collect();
    let h_shape = SectionShape::SteelH {
        height: 300.0,
        width: 200.0,
        web_thick: 8.0,
        flange_thick: 12.0,
        root_r: Some(0.0),
    };
    let sections = [
        (h_shape.clone(), FrameSectionUse::Column),
        (h_shape, FrameSectionUse::Girder),
        (
            SectionShape::SteelFlatBar {
                width: 75.0,
                thick: 10.0,
            },
            FrameSectionUse::Brace,
        ),
    ]
    .into_iter()
    .enumerate()
    .map(|(i, (shape, usage))| {
        let mut section = shape.to_section(SectionId(i as u32), format!("断面 {}", i));
        section.material = Some(MaterialId(0));
        section.frame_use = Some(usage);
        section
    })
    .collect();
    let material = Material {
        id: MaterialId(0),
        name: "SS400".into(),
        category: MaterialCategory::Steel,
        young: 205_000.0,
        poisson: 0.3,
        density: 7.85e-9,
        shear: None,
        fc: None,
        fy: Some(235.0),
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
    };
    let mut load_cases = default_load_cases();
    load_cases[0].nodal.push(NodalLoad::manual(
        NodeId(5),
        [0.0, 0.0, -100.0, 0.0, 0.0, 0.0],
    ));
    for (id, force) in [(2, 0.0), (3, 0.0), (4, 500.0), (5, 500.0)] {
        load_cases[3].nodal.push(NodalLoad::seismic_ai(
            StoryId(id / 2),
            NodeId(id),
            [force, 0.0, 0.0, 0.0, 0.0, 0.0],
        ));
    }
    Model {
        stories,
        nodes,
        elements,
        sections,
        materials: vec![material],
        load_cases,
        ..Default::default()
    }
}

fn combination(model: &Model, sign: f64) -> LoadCombination {
    LoadCombination {
        id: sepika_core::ids::LoadCombinationId(u32::from(sign < 0.)),
        display_only: false,
        name: format!("DL + LL + {sign}EX"),
        terms: vec![
            (model.load_cases[0].id, 1.0),
            (model.load_cases[1].id, 1.0),
            (model.load_cases[3].id, sign),
        ],
    }
}

fn axial(rows: &[(ElemId, MemberForces)], id: u32) -> f64 {
    rows.iter().find(|row| row.0 == ElemId(id)).unwrap().1.at[0].1[0]
}

#[test]
fn route_two_rejects_a_single_earthquake_and_a_nonstandard_axis() {
    use sepika_design_jp::steel_route_two::route_two_cases;
    let mut model = braced_upper_story();
    let load = MemberDesignLoad::resolve(
        &model,
        Ok(DesignLoad::Case(model.load_cases[3].id)),
        LoadTerm::Short,
    );
    assert!(route_two_cases(&load).is_err_and(|reason| reason.contains("地震組合せ")));
    model.load_cases[3].name = "手入力".into();
    model.combinations = vec![combination(&model, 1.0)];
    let load = MemberDesignLoad::resolve(
        &model,
        Ok(DesignLoad::Combination(model.combinations[0].id)),
        LoadTerm::Short,
    );
    assert!(route_two_cases(&load).is_err_and(|reason| reason.contains("自動生成")));
}

#[test]
fn applies_story_and_boundary_factors_then_transfers_the_upper_column_demand() {
    let model = braced_upper_story();
    let result = steel_route_two_demand(&model, &combination(&model, 1.0)).unwrap();
    assert!(result.unconfirmed.is_empty(), "{:?}", result.unconfirmed);
    assert_eq!(result.direction_issue, None);
    assert_eq!(result.stories[0].total_n, 1000.0);
    assert_eq!(result.stories[0].brace_n, 0.0);
    assert!((result.stories[1].brace_n - 1000.0).abs() < 1e-6);
    assert_eq!(result.stories[1].factor, 1.5);
    assert_eq!(result.factor_by_member[&ElemId(4)], 1.25);
    // P=1 kN・3:4:5の斜材。右柱の圧縮成分は地震0.75 kNと重力0.1 kN。
    assert!((axial(&result.member_forces, 1) + 850.0).abs() < 1e-5);
    assert!((axial(&result.column_transfer, 1) + 1225.0).abs() < 1e-5);
    assert!((axial(&result.member_forces, 6) - 1875.0).abs() < 1e-5);
}

#[test]
fn single_and_batch_route_two_keep_the_unamplified_negative_brace_response() {
    use sepika_job::static_analysis::{compute_static_all, CombinationJob};
    let mut model = braced_upper_story();
    model.combinations = vec![combination(&model, -1.0)];
    let single = CombinationJob::new(&model, 0).unwrap().run().unwrap();
    let single = combined(&single);
    let batch = compute_static_all(model).unwrap();
    assert_eq!(batch.combos.len(), 1);
    assert_eq!(combined(&batch).member_forces, single.member_forces);
    assert!((axial(&single.member_forces, 6) + 1250.0).abs() < 1e-5);
}

#[test]
fn negative_earthquake_reverses_the_brace_and_column_forces_but_keeps_gravity() {
    let model = braced_upper_story();
    let demand = steel_route_two_demand(&model, &combination(&model, -1.0)).unwrap();
    assert_eq!(demand.stories[1].factor, 1.5);
    assert!((axial(&demand.member_forces, 6) + 1875.0).abs() < 1e-5);
    assert!((axial(&demand.member_forces, 1) - 650.0).abs() < 1e-5);
    assert!((axial(&demand.column_transfer, 1) - 1025.0).abs() < 1e-5);
}

#[test]
fn negative_earthquake_governs_the_left_column_base_by_axial_transfer() {
    use sepika_design_jp::design_batch::batch_summary;
    use sepika_job::member_design::{check_frames, DesignTargets, VerifiedFrame};
    let mut model = braced_upper_story();
    for column in &mut model.elements[..4] {
        column.local_axis.ref_vector = [1.0, 0.0, 0.0];
    }
    model.combinations = vec![combination(&model, -1.0)];
    let batch = sepika_job::static_analysis::compute_static_all(model.clone()).unwrap();
    let settings = sepika_job::AnalysisSettings {
        steel_route_two: true,
        ..Default::default()
    };
    let rows = check_frames(&model, &settings, DesignTargets::All, |_, _| {
        Ok(VerifiedFrame {
            selected: std::borrow::Cow::Owned(combined(&batch)),
            cases: batch.cases.iter().map(|(id, case)| (*id, case)).collect(),
        })
    });
    let (envelope, _) = batch_summary(&rows);
    let maximum = envelope.position_maximum(ElemId(0), 0.0).unwrap();
    let governing = maximum.governing.unwrap();
    assert!(governing
        .position
        .unwrap()
        .scope_description()
        .unwrap()
        .contains("軸力伝達"));
    let section = governing.component.section.as_ref().unwrap();
    assert!((section.forces[0].unwrap() + 750.0).abs() < 1e-5);
    assert!((section.amplified_forces.unwrap()[0].unwrap() + 1125.0).abs() < 1e-5);
}

#[test]
fn brace_crossing_two_stories_reports_unconfirmed_story() {
    let mut model = braced_upper_story();
    model.elements[6].nodes[0] = NodeId(0);
    let result = steel_route_two_demand(&model, &combination(&model, 1.0)).unwrap();
    assert!(result.stories.iter().all(|story| story.brace_n > 0.0));
    let reason = &result.unconfirmed[&ElemId(6)];
    assert!(reason.contains("所属層"));
}

#[test]
fn dead_and_live_cases_share_the_long_term_stiffness_in_both_directions() {
    let mut model = braced_upper_story();
    model.stress_cfg.no_long_axial_brace = true;
    let mut gravity = model.load_cases[0].nodal.clone();
    gravity[0].values[0] = 250.0;
    model.load_cases[0].nodal.clone_from(&gravity);
    model.load_cases[1].nodal = gravity;
    model.combinations = vec![combination(&model, 1.0), combination(&model, -1.0)];
    let batch = sepika_job::static_analysis::compute_static_all(model.clone()).unwrap();
    let case = |i: usize| {
        &batch
            .cases
            .iter()
            .find(|(id, _)| *id == model.load_cases[i].id)
            .unwrap()
            .1
    };
    assert_eq!(case(0).member_forces, case(1).member_forces);
    let long_n = axial(&case(0).member_forces, 6);
    for sign in [-1.0, 1.0] {
        let demand = steel_route_two_demand(&model, &combination(&model, sign)).unwrap();
        assert!((axial(&demand.member_forces, 6) - 2.0 * long_n - sign * 1875.0).abs() < 1e-5);
    }
}

include!("support/combined.rs");
