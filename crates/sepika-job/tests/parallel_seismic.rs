use sepika_core::dof::{Dof, Dof6Mask};
use sepika_core::ids::{ElemId, LoadCaseId, NodeId, StoryId};
use sepika_core::model::{
    Constraint, ElementData, ElementKind, EndCondition, LoadCase, LoadCaseKind, LocalAxis, Model,
    NodalLoad, Node, Story, StoryLevelKind, EX_CASE_NAME,
};
use sepika_job::compute::compute_linear_static;

const EX: LoadCaseId = LoadCaseId(0);

fn two_lines_with_springs(layer_springs_n_per_mm: &[[f64; 2]]) -> Model {
    let mut model = Model::default();
    let mut floor_restraint = Dof6Mask::FREE;
    for dof in [Dof::Uz, Dof::Rx, Dof::Ry] {
        floor_restraint.set_fixed(dof);
    }
    for level in 0..=layer_springs_n_per_mm.len() {
        let story_id = StoryId(level as u32);
        let z = 3000.0 * level as f64;
        let floor_nodes = [NodeId(2 * level as u32), NodeId(2 * level as u32 + 1)];
        let mut story = Story::new(story_id, format!("{}F", level + 1), Some(z), Some(0.0));
        story.node_ids = floor_nodes.to_vec();
        model.stories.push(story);
        for (id, y) in floor_nodes.into_iter().zip([0.0, 2000.0]) {
            model.nodes.push(Node {
                id,
                coord: [0.0, y, z],
                restraint: if level == 0 {
                    Dof6Mask::FIXED
                } else {
                    floor_restraint
                },
                mass: None,
                story: Some(story_id),
                support_spring: None,
            });
        }
        if let Some(stiffnesses) = level.checked_sub(1).map(|idx| layer_springs_n_per_mm[idx]) {
            for (top, stiffness) in floor_nodes.into_iter().zip(stiffnesses) {
                model.elements.push(ElementData {
                    id: ElemId(model.elements.len() as u32),
                    kind: ElementKind::NodalSpring,
                    nodes: [NodeId(top.0 - 2), top].into_iter().collect(),
                    section: None,
                    local_axis: LocalAxis {
                        ref_vector: [1.0, 0.0, 0.0],
                    },
                    end_cond: [EndCondition::Fixed; 2],
                    force_regime: Default::default(),
                    rigid_zone: Default::default(),
                    end_offsets_mm: [[0.0; 3]; 2],
                    plastic_zone: None,
                    spring: Some([0.0, stiffness, stiffness, 1.0e8, 0.0, 0.0]),
                });
            }
            model.constraints.push(Constraint::rigid_diaphragm(
                story_id,
                floor_nodes[0],
                vec![floor_nodes[1]],
            ));
        }
    }
    let top = StoryId(layer_springs_n_per_mm.len() as u32);
    model.load_cases = vec![LoadCase {
        origin: Default::default(),
        id: EX,
        name: EX_CASE_NAME.into(),
        kind: LoadCaseKind::Seismic,
        nodal: vec![NodalLoad::seismic_ai(
            top,
            NodeId(2 * top.0),
            [1000.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        )],
        member: Vec::new(),
    }];
    model
}

#[test]
fn batch_retains_parallel_story_response_and_single_direction_metrics() {
    use sepika_design_jp::secondary::story_metrics::StoryMetricsCtx;
    use sepika_job::compute_story_metrics;
    use sepika_solver::statics::analysis::SeismicDir;

    let model = two_lines_with_springs(&[[150.0, 100.0]]);
    let batch = sepika_job::static_analysis::compute_static_all(model.clone()).unwrap();
    assert!(batch.failures.is_empty(), "{:?}", batch.failures);
    let [(EX, response)] = batch.cases.as_slice() else {
        panic!("EX の応答が必要")
    };
    let parallel = response
        .parallel_seismic
        .as_ref()
        .unwrap()
        .as_ref()
        .unwrap();
    assert!((parallel.story_drifts[0].1 - 4.0).abs() < 1e-9);
    let ctx = StoryMetricsCtx {
        seismic_x: Some(response),
        ..Default::default()
    };
    let metrics = compute_story_metrics(&model, SeismicDir::X, &ctx);
    assert_eq!(metrics[0].rs, Ok(1.0));
    assert_eq!(metrics[0].rs_ok, Some(true));
    assert!(metrics[0].re.is_err() && metrics[0].fes().is_err());
}

#[test]
fn standard_ex_retains_twist_and_records_parallel_drift_and_element_shear_separately() {
    let model = two_lines_with_springs(&[[150.0, 100.0]]);
    let result = compute_linear_static(model, EX).unwrap();
    assert!(result.disp[2][5].abs() > 1e-4);
    assert!(result.disp[2][0] > 4.0);
    assert!(result.disp[3][0] < 4.0);
    let response = result.parallel_seismic.unwrap().unwrap();
    assert_eq!(response.story_drifts[0].0, StoryId(1));
    assert!((response.story_drifts[0].1 - 4.0).abs() < 1e-9);
    let forces = response.story_element_forces[0].1.as_ref().unwrap();
    assert_eq!(forces.len(), 2);
    for ((id, [x, y]), (expected_id, expected_x)) in
        forces.iter().zip([(ElemId(0), 600.0), (ElemId(1), 400.0)])
    {
        assert_eq!(*id, expected_id);
        assert!((*x - expected_x).abs() < 1e-9);
        assert!(y.abs() < 1e-9);
    }
}

#[test]
fn parallel_cut_includes_supported_nodes_within_the_base_level_tolerance() {
    let mut model = two_lines_with_springs(&[[150.0, 100.0]]);
    model.nodes[1].coord[2] = 0.5;
    let response = compute_linear_static(model, EX)
        .unwrap()
        .parallel_seismic
        .unwrap()
        .unwrap();
    let forces = response.story_element_forces[0].1.as_ref().unwrap();
    assert_eq!(forces.len(), 2);
    assert_eq!(forces[1].0, ElemId(1));
    assert!((forces[1].1[0] - 400.0).abs() < 1e-9);
}

#[test]
fn parallel_rotation_constraint_preserves_the_original_member_torsion_stiffness() {
    use sepika_core::ids::{MaterialId, SectionId};
    use sepika_core::model::{
        FrameSectionUse, GirderTorsionMode, Material, MaterialCategory, EY_CASE_NAME,
    };
    use sepika_core::section_shape::SectionShape;
    use sepika_element::frame::beam::i_end_torsion_release;
    use sepika_solver::statics::analysis::Analysis;

    let mut model = two_lines_with_springs(&[[150.0, 100.0]]);
    model.girder_torsion = GirderTorsionMode::ReleaseIEnd;
    model.nodes[2].restraint = Dof6Mask::FREE;
    model.load_cases[0].name = EY_CASE_NAME.into();
    model.load_cases[0].nodal[0].values = [0.0, 1000.0, 0.0, 0.0, 0.0, 0.0];
    model.materials.push(Material {
        id: MaterialId(0),
        name: "鋼材".into(),
        category: MaterialCategory::Steel,
        young: 205000.0,
        poisson: 0.3,
        density: 0.0,
        shear: None,
        fc: None,
        fy: Some(235.0),
        concrete_class: Default::default(),
        approved_rebar: Default::default(),
        strength_factor: None,
    });
    let mut section = SectionShape::SteelBox {
        height: 300.0,
        width: 300.0,
        thick: 12.0,
        horizontal_thick: 12.0,
        corner_r: Some(0.0),
    }
    .to_section(SectionId(0), "鋼管柱".into());
    section.material = Some(MaterialId(0));
    section.frame_use = Some(FrameSectionUse::Column);
    model.sections.push(section);
    let column = &mut model.elements[0];
    column.kind = ElementKind::Beam;
    column.section = Some(SectionId(0));
    column.spring = None;
    column.end_offsets_mm[1] = [900.0, 0.0, 0.0];

    assert!(!i_end_torsion_release(&model.elements[0], &model));
    let mut constrained = model.clone();
    constrained.constraints.push(Constraint::Mpc {
        master: NodeId(2),
        terms: vec![(NodeId(0), Dof::Rz, 1.0)],
    });
    let translation = |model: &Model| {
        Analysis::prepare(model)
            .unwrap()
            .linear_static(EX)
            .unwrap()
            .disp[2][1]
    };
    let expected = translation(&constrained);
    let mut released = model.clone();
    for node in &mut released.nodes[2..] {
        node.restraint.set_fixed(Dof::Rz);
    }
    assert!(i_end_torsion_release(&released.elements[0], &released));
    let incorrectly_released = translation(&released);
    assert!((incorrectly_released - expected).abs() > 1e-6);
    let response = compute_linear_static(model, EX)
        .unwrap()
        .parallel_seismic
        .unwrap()
        .unwrap();
    assert!((response.story_drifts[0].1 - expected).abs() < 1e-9);
}

#[test]
fn parallel_seismic_retains_the_basement_story_and_applied_forces() {
    let mut model = two_lines_with_springs(&[[150.0, 100.0], [75.0, 50.0]]);
    model.stories[1].level_kind = StoryLevelKind::Basement { depth_mm: 0.0 };
    model.load_cases[0].nodal.push(NodalLoad::seismic_ai(
        StoryId(1),
        NodeId(2),
        [500.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    ));
    let response = compute_linear_static(model, EX)
        .unwrap()
        .parallel_seismic
        .unwrap()
        .unwrap();
    assert_eq!(response.story_drifts.len(), 2);
    for ((id, drift), (expected_id, expected_drift)) in response
        .story_drifts
        .iter()
        .zip([(StoryId(1), 6.0), (StoryId(2), 8.0)])
    {
        assert_eq!(*id, expected_id);
        assert!((drift - expected_drift).abs() < 1e-9);
    }
    for ((_, forces), expected) in response.story_element_forces.iter().zip([1500.0, 1000.0]) {
        let shear: f64 = forces
            .as_ref()
            .unwrap()
            .iter()
            .map(|(_, values)| values[0])
            .sum();
        assert!((shear - expected).abs() < 1e-9);
    }
}

#[test]
fn floor_without_one_diaphragm_keeps_the_standard_case_results() {
    let mut missing = two_lines_with_springs(&[[150.0, 100.0]]);
    missing.constraints.clear();
    let mut divided = missing.clone();
    for slave in [NodeId(2), NodeId(3)] {
        let mut master = divided.nodes[slave.index()].clone();
        master.id = NodeId(divided.nodes.len() as u32);
        divided.generated_masters.push(master.id);
        divided.constraints.push(Constraint::rigid_diaphragm(
            StoryId(1),
            master.id,
            vec![slave],
        ));
        divided.nodes.push(master);
    }
    divided.load_cases[0].nodal[0].node = NodeId(4);
    for model in [missing, divided] {
        let result = compute_linear_static(model, EX).unwrap();
        assert!((result.disp[2][0] - 1000.0 / 150.0).abs() < 1e-9);
        let reason = result.parallel_seismic.unwrap().unwrap_err();
        assert!(
            reason.contains("階「2F」を一つの剛床で表せない"),
            "{reason}"
        );
    }
}
