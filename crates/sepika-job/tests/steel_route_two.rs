use sepika_core::dof::{Dof, Dof6Mask};
use sepika_core::ids::{ElemId, MaterialId, NodeId, SectionId, StoryId};
use sepika_core::model::{
    default_load_cases, ElementData, ElementKind, EndCondition, ForceRegime, FrameSectionUse,
    LoadCombination, LocalAxis, Material, MaterialCategory, MemberLoad, MemberLoadKind, Model,
    NodalLoad, Node, Story,
};
use sepika_core::section_shape::SectionShape;
use sepika_element::frame::beam::MemberForces;
use sepika_job::steel_route_two::steel_route_two_demand;

fn braced_upper_story(tension_only: bool) -> Model {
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
    add(2, 5, 2, ElementKind::Brace { tension_only }, [pinned; 2]);
    if tension_only {
        add(3, 4, 2, ElementKind::Brace { tension_only }, [pinned; 2]);
    }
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
    let mut model = Model {
        stories,
        nodes,
        elements,
        sections,
        materials: vec![material],
        load_cases,
        ..Default::default()
    };
    model.stress_cfg.tension_only_iteration = tension_only;
    model
}

fn combination(model: &Model, sign: f64) -> LoadCombination {
    LoadCombination {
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
fn applies_story_and_boundary_factors_then_transfers_the_upper_column_demand() {
    let model = braced_upper_story(false);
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
    let mut model = braced_upper_story(true);
    model.combinations = vec![combination(&model, -1.0)];
    let single = CombinationJob::new(&model, 0, true).unwrap().run().unwrap();
    let batch = compute_static_all(model, true).unwrap();
    assert_eq!(batch.combos.len(), 1);
    assert_eq!(batch.combos[0].1.member_forces, single.member_forces);
    assert_eq!(axial(&single.member_forces, 6), 0.0);
    assert!((axial(&single.member_forces, 7) - 1250.0).abs() < 1e-5);
}

#[test]
fn opposite_seismic_direction_uses_its_own_brace_state_and_rejects_new_compression() {
    let mut model = braced_upper_story(true);
    let plus = steel_route_two_demand(&model, &combination(&model, 1.0)).unwrap();
    let minus = steel_route_two_demand(&model, &combination(&model, -1.0)).unwrap();
    assert_eq!(plus.stories[1].factor, 1.5);
    assert_eq!(minus.stories[1].factor, 1.5);
    assert!(plus.stories[1].brace_n > 0.0 && minus.stories[1].brace_n < 0.0);
    assert!(axial(&plus.member_forces, 6) > 1000.0);
    assert_eq!(axial(&plus.member_forces, 7), 0.0);
    assert_eq!(axial(&minus.member_forces, 6), 0.0);
    assert!(axial(&minus.member_forces, 7) > 1000.0);

    model.load_cases[0].nodal[0].values[0] = 1250.0;
    let reversed = steel_route_two_demand(&model, &combination(&model, -1.0)).unwrap();
    assert!(reversed
        .direction_issue
        .as_deref()
        .is_some_and(|reason| reason.contains("筋かい 6") && reason.contains("圧縮")));
    assert!(reversed
        .member_forces
        .iter()
        .all(|(id, _)| *id != ElemId(6)));
}

#[test]
fn slack_diagonal_cannot_stabilize_a_pin_jointed_story() {
    let mut model = braced_upper_story(true);
    model.elements.pop();
    assert!(steel_route_two_demand(&model, &combination(&model, 1.0)).is_ok());
    assert!(steel_route_two_demand(&model, &combination(&model, -1.0)).is_err());
}

#[test]
fn loaded_slack_diagonal_reports_unconfirmed_load_transfer() {
    let mut model = braced_upper_story(true);
    model.load_cases[0].member.push(MemberLoad::manual(
        ElemId(6),
        [0.8, 0.0, 0.6],
        MemberLoadKind::Point { a: 2500.0, p: 2.0 },
    ));
    let result = steel_route_two_demand(&model, &combination(&model, -1.0));
    assert!(
        matches!(result, Err(reason) if reason.contains("無効な引張専用筋かい")
        && reason.contains("部材荷重"))
    );
}

#[test]
fn opposing_axial_point_loads_report_unconfirmed_compression_inside_a_tension_brace() {
    let mut model = braced_upper_story(true);
    for (a, p) in [(1250.0, -40.0), (3750.0, 40.0)] {
        model.load_cases[0].member.push(MemberLoad::manual(
            ElemId(6),
            [0.8, 0.0, 0.6],
            MemberLoadKind::Point { a, p },
        ));
    }
    let result = steel_route_two_demand(&model, &combination(&model, 1.0));
    assert!(
        matches!(result, Err(reason) if reason.contains("筋かいに軸方向の部材荷重")
        && reason.contains("材内の圧縮"))
    );
}

#[test]
fn active_brace_crossing_two_stories_holds_the_direction() {
    let mut model = braced_upper_story(true);
    model.elements[6].nodes[0] = NodeId(0);
    let result = steel_route_two_demand(&model, &combination(&model, 1.0)).unwrap();
    assert!(result.stories.iter().all(|story| story.brace_n > 0.0));
    let reason = &result.unconfirmed[&ElemId(6)];
    assert!(reason.contains("引張専用筋かい 6") && reason.contains("所属層"));
    assert_eq!(result.direction_issue.as_deref(), Some(reason.as_str()));
}
