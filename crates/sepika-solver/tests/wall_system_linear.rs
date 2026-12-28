use sepika_core::dof::{Dof, Dof6Mask, DofMap};
use sepika_core::ids::{ElemId, LoadCaseId, NodeId};
use sepika_core::model::*;
use sepika_core::section_shape::SectionShape;
use sepika_element::behavior::{Ctx, LocalVec};
use sepika_element::factory::{build_behavior, StrengthBasis};
use sepika_element::wall::wall_element::WallElement;
use sepika_solver::statics::linear::{linear_static_once, StaticOnce};

#[path = "support/rc_wall_side_column_model.rs"]
mod rc_wall_side_column_model;

const KINDS: [ElementKind; 1] = [ElementKind::Beam];

#[test]
fn static_modal_and_history_solvers_use_the_same_wall_girder_bending_stiffness() {
    use sepika_solver::common::constraint::Reducer;
    use sepika_solver::dynamic::damping::Damping;
    use sepika_solver::dynamic::timehistory::{
        linear_time_history_analysis, GroundMotion, NewmarkCfg,
    };
    use sepika_solver::statics::analysis::Analysis;

    let mut model = fixture(ElementKind::Beam, Dof::Ry, 2_000_000.0);
    model.nodes[3].restraint = Dof6Mask::FIXED;
    model.constraints.clear();
    model.mass_method = MassMethod::LumpedOnly;
    model.nodes[2].mass = Some([0.0, 0.0, 0.0, 0.0, 200_000_000.0, 0.0]);
    let model = with_physical_wall_plate(model);
    // 節点並進を拘束すると、壁柱と回転解放済みの側柱は単独の梁端回転を拘束しない。
    // 一体断面 I = 110311904761.90475 mm⁴ を用いたせん断変形込みの固定端回転ばね。
    let rotational_stiffness = 3_272_937_039_085.606;
    let static_result = linear_static_once(&model, LoadCaseId(0)).unwrap();
    close(
        static_result.disp[2][Dof::Ry as usize],
        1_000_000.0 / rotational_stiffness,
        1e-14,
    );
    let eigen = Analysis::prepare(&model).unwrap().eigen(1).unwrap();
    let omega2 = rotational_stiffness / 200_000_000.0;
    close(eigen.omega2[0], omega2, 1e-6);

    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);
    assert_eq!(reducer.n_indep, 1);
    let wave = GroundMotion {
        dt: 0.01,
        accel_x: vec![0.0; 2],
        accel_y: None,
    };
    let initial_rotation = 0.001;
    let history = linear_time_history_analysis(
        &model,
        &dofmap,
        &reducer,
        &wave,
        &NewmarkCfg::average_accel(),
        &Damping::MassProportional { h: 0.0, omega: 1.0 },
        &[initial_rotation],
        &[0.0],
        Some(1),
    )
    .unwrap();
    let rotation = history.recording.unwrap().node_disp[1][2][Dof::Ry as usize];
    let step_ratio = omega2 * wave.dt.powi(2) / 4.0;
    close(
        rotation,
        initial_rotation * (1.0 - step_ratio) / (1.0 + step_ratio),
        1e-14,
    );
}

#[test]
fn linear_solvers_accept_wall_girder_offsets_and_diagnose_oblique_section_axes() {
    use sepika_math::solver::SolveError;
    use sepika_solver::common::constraint::Reducer;
    use sepika_solver::dynamic::damping::Damping;
    use sepika_solver::dynamic::eigen::solve_eigen;
    use sepika_solver::dynamic::timehistory::{
        linear_time_history_analysis, GroundMotion, NewmarkCfg,
    };

    let mut model = with_physical_wall_plate(fixture(ElementKind::Beam, Dof::Ux, 100_000.0));
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);
    let initial = vec![0.0; reducer.n_indep];
    let wave = GroundMotion {
        dt: 0.01,
        accel_x: vec![0.0, 1.0, 0.0],
        accel_y: None,
    };
    let newmark = NewmarkCfg::average_accel();
    let damping = Damping::MassProportional { h: 0.0, omega: 1.0 };
    for (ref_vector, offsets, oblique) in [
        ([0.0, 1.0, 1.0], [[0.0; 3]; 2], true),
        (
            [0.0, 0.0, 1.0],
            [[1500.0, -400.0, 1000.0], [1500.0, 400.0, 1600.0]],
            false,
        ),
    ] {
        model.elements[2].local_axis.ref_vector = ref_vector;
        model.elements[2].end_offsets_mm = offsets;
        for result in [
            linear_static_once(&model, LoadCaseId(0)).map(|result| {
                // 上梁の両端は同一並進で、偏心があっても壁だけが水平力を負担する。
                check_displacements(&result, Dof::Ux, 0.037_578_397_335_372_87);
            }),
            solve_eigen(&model, &dofmap, &reducer, 1).map(|_| ()),
            linear_time_history_analysis(
                &model, &dofmap, &reducer, &wave, &newmark, &damping, &initial, &initial, None,
            )
            .map(|_| ()),
        ] {
            if oblique {
                let error = result.unwrap_err();
                let SolveError::InvalidInput(reason) = error else {
                    panic!("{error}");
                };
                for expected in ["壁上下梁", "壁 ID 4", "主軸"] {
                    assert!(reason.contains(expected), "{reason}");
                }
            } else {
                result.unwrap();
            }
        }
    }
}

#[test]
fn wall_weight_clips_the_assigned_area_by_the_two_girder_faces() {
    let mut model = with_physical_wall_plate(fixture(ElementKind::Beam, Dof::Ux, 100_000.0));
    // 内法幅3600。3例目は左上の底辺1800・高さ180の三角形だけを控除する。
    for (offsets_mm, area_mm2, center_x_mm) in [
        (
            [[1500., -400., 1000.], [1500., 400., 1600.]],
            10_080_000.,
            2000.,
        ),
        (
            [[0., 0., -100.], [0., 0., 100.]],
            9_360_000.,
            2_020.769_230_769,
        ),
        (
            [[0., 0., 0.], [0., 0., 400.]],
            9_918_000.,
            2_019.600_725_953,
        ),
    ] {
        model.elements[2].end_offsets_mm = offsets_mm;
        let weight = model.wall_weight(&model.wall_plates[0]).unwrap();
        close(weight.net_area_mm2, area_mm2, 1e-6);
        let band = weight.story_band(0., 3000.).unwrap();
        close(band.center_xy_mm[0], center_x_mm, 1e-6);
    }
}

#[test]
fn invalid_generated_wall_weight_reports_the_plate_instead_of_losing_wall_stiffness() {
    let mut model = with_physical_wall_plate(fixture(ElementKind::Beam, Dof::Ux, 100_000.0));
    model.wall_plates[0].opening_weight = -1.0;
    let error = linear_static_once(&model, LoadCaseId(0))
        .unwrap_err()
        .to_string();
    for name in ["壁 ID 4", "壁版 0", "開口部重量"] {
        assert!(error.contains(name), "{error}");
    }
}

fn with_physical_wall_plate(mut model: Model) -> Model {
    model.wall_weight_generation = Some(WallWeightGenerationMode::GravityCasesOnly);
    model.wall_attrs.push(WallAttr {
        elem: ElemId(4),
        opening_area: 0.0,
        opening_weight: 0.0,
        slit: Default::default(),
        openings: Vec::new(),
        finish_intensity: 0.0,
    });
    opening_audit_plate_expansion(&model)
}

#[test]
fn standard_seismic_wall_share_counts_the_wall_across_a_skip_floor() {
    use sepika_core::ids::StoryId;
    use sepika_solver::statics::analysis::{Analysis, SeismicCfg, SeismicDir};

    for (axis, direction, shared_column, off_level_master) in [
        (Dof::Ux, SeismicDir::X, false, false),
        (Dof::Ux, SeismicDir::X, true, false),
        (Dof::Ux, SeismicDir::X, false, true),
        (Dof::Uy, SeismicDir::Y, false, false),
    ] {
        let mut model = fixture(ElementKind::Beam, axis, 0.0);
        let mut base = model.nodes[0].clone();
        base.id = NodeId(4);
        base.coord[0] = 7500.0;
        model.nodes.push(base);
        model.stories[0].node_ids.push(NodeId(4));
        let mut skip_floor_node = model.nodes[2].clone();
        skip_floor_node.id = NodeId(5);
        skip_floor_node.coord = [7500.0, 0.0, 1500.0];
        model.nodes.push(skip_floor_node);
        let mut standalone_column = model.elements[0].clone();
        standalone_column.id = ElemId(5);
        standalone_column.nodes = [NodeId(4), NodeId(5)].into_iter().collect();
        model.elements.push(standalone_column);
        for node in &mut model.nodes[2..4] {
            node.story = Some(StoryId(2));
        }
        model.stories[1].id = StoryId(2);
        model.stories[1].seismic_weight = Some(1_000_000.0);
        model.stories[1].weight_override = Some(1_000_000.0);
        let mut skip_floor = model.stories[1].clone();
        skip_floor.id = StoryId(1);
        skip_floor.name = "中間床".into();
        skip_floor.elevation = Some(1500.0);
        skip_floor.node_ids = vec![NodeId(5)];
        model.stories.insert(1, skip_floor);

        if shared_column {
            for (id, original, story) in [(6, 1, 0), (7, 3, 2)] {
                let mut node = model.nodes[original].clone();
                node.id = NodeId(id);
                node.coord[0] = 8000.0;
                model.nodes.push(node);
                model.stories[story].node_ids.push(NodeId(id));
            }
            if let Constraint::RigidLink { slaves, .. } = &mut model.constraints[0] {
                slaves.push(NodeId(7));
            }
            for (id, original, nodes) in [
                (6, 1, vec![NodeId(6), NodeId(7)]),
                (7, 2, vec![NodeId(3), NodeId(7)]),
                (8, 3, vec![NodeId(1), NodeId(6)]),
                (9, 4, vec![NodeId(1), NodeId(6), NodeId(7), NodeId(3)]),
            ] {
                let mut element = model.elements[original].clone();
                element.id = ElemId(id);
                element.nodes = nodes.into_iter().collect();
                model.elements.push(element);
            }
        }
        if off_level_master {
            for id in [2, 3, 5] {
                model.nodes[id].restraint.set_free(Dof::Uy);
            }
            let mut master = model.nodes[2].clone();
            master.id = NodeId(6);
            master.coord = [2000.0, 0.0, 1200.0];
            master.story = None;
            model.nodes.push(master);
            model.constraints[0] = Constraint::RigidDiaphragm {
                story: StoryId(2),
                master: NodeId(6),
                slaves: vec![NodeId(2), NodeId(3)],
                weight: Some(1_000_000.0),
                ci_override: None,
            };
            let mut middle_master = model.nodes[5].clone();
            middle_master.id = NodeId(7);
            middle_master.story = None;
            model.nodes.push(middle_master);
            model.nodes[5].coord[2] += 0.5;
            model.constraints.push(Constraint::RigidDiaphragm {
                story: StoryId(1),
                master: NodeId(7),
                slaves: vec![NodeId(5)],
                weight: Some(1_000_000.0),
                ci_override: None,
            });
        }

        let cfg = SeismicCfg {
            dir: direction,
            ..Default::default()
        };
        let result = Analysis::prepare(&model)
            .unwrap()
            .seismic_static_with_period(cfg, 0.1)
            .unwrap();
        assert_eq!(result.wall_shares.len(), 2);
        let lower = result.wall_shares[0].result.as_ref().unwrap();
        let upper = result.wall_shares[1].result.as_ref().unwrap();
        let expected_q2 = 228_129.648_073_018;
        close(lower.total_n, 400_000.0, 1e-7);
        close(upper.total_n, expected_q2, 1e-7);
        if direction == SeismicDir::X {
            let column = lower
                .members
                .iter()
                .find(|m| m.element == ElemId(5))
                .unwrap();
            assert!(!column.wall_group);
            close(column.shear_n, 171_870.351_926_982, 1e-7);
            close(column.ratio, 0.429675879817455, 1e-10);
            assert!(upper
                .members
                .iter()
                .all(|m| m.wall_group && m.element != ElemId(5)));
            close(lower.wall_n, expected_q2, 1e-7);
            close(lower.ratio, expected_q2 / 400_000.0, 1e-10);
            close(upper.wall_n, expected_q2, 1e-7);
            close(upper.ratio, 1.0, 1e-10);
        } else {
            assert_eq!((lower.wall_n, upper.wall_n), (0.0, 0.0));
        }
    }
}

#[test]
fn standard_seismic_rejects_a_manual_load_alongside_generated_ai() {
    let mut model = fixture(ElementKind::Beam, Dof::Ux, 100_000.0);
    let case = &mut model.load_cases[0];
    case.name = EX_CASE_NAME.into();
    case.kind = LoadCaseKind::Seismic;
    case.nodal[0].source = LoadSource::Auto;
    let error = linear_static_once(&model, LoadCaseId(0)).unwrap_err();
    assert!(error.to_string().contains("Ai 地震力の自動生成専用"));
}

#[test]
fn standard_seismic_classifies_sleeve_wall_by_its_analysis_representation() {
    use sepika_solver::statics::analysis::Analysis;

    let mut model = fixture(ElementKind::Beam, Dof::Ux, 0.0);
    model.elements.remove(1);
    for (index, element) in model.elements.iter_mut().enumerate() {
        element.id = ElemId(index as u32);
    }
    model.stories[1].seismic_weight = Some(500_000.0);
    model.stories[1].weight_override = Some(500_000.0);
    let ratio = |model: &Model| {
        Analysis::prepare(model)
            .unwrap()
            .seismic_static_with_period(Default::default(), 0.06)
            .unwrap()
            .wall_shares[0]
            .result
            .as_ref()
            .unwrap()
            .ratio
    };
    close(ratio(&model), 1.0, 1e-10);

    assert_eq!(model.elements.pop().unwrap().kind, ElementKind::Wall);
    let original = &model.sections[0];
    let mut shape = original.shape.clone().unwrap();
    let SectionShape::RcColumnRect { b, .. } = &mut shape else {
        unreachable!();
    };
    *b = 800.0;
    let mut widened_column = shape.to_section(original.id, original.name.clone());
    widened_column.frame_use = original.frame_use;
    widened_column.material = original.material;
    widened_column.rebar_material = original.rebar_material;
    widened_column.shear_rebar_material = original.shear_rebar_material;
    model.sections[0] = widened_column;
    assert_eq!(ratio(&model), 0.0);
}

#[test]
fn standard_seismic_ai_for_five_skip_floor_load_levels_matches_unrounded_reference() {
    use sepika_core::ids::StoryId;
    use sepika_solver::statics::analysis::build_seismic_load_case_from_model;

    let template = rc_wall_side_column_model::expanded_model();
    let mut model = Model::default();
    for (index, elevation) in [0.0, 5000.0, 10_000.0, 15_000.0, 20_000.0, 25_000.0]
        .into_iter()
        .enumerate()
    {
        let node_id = NodeId(index as u32);
        let mut node = template.nodes[0].clone();
        node.id = node_id;
        node.coord[2] = elevation;
        node.story = Some(StoryId(index as u32));
        model.nodes.push(node);
        let mut story = template.stories[0].clone();
        story.id = StoryId(index as u32);
        story.name = format!("{index}F");
        story.elevation = Some(elevation);
        story.node_ids = vec![node_id];
        let weight = [0.0, 1e6, 1e6, 1e6, 1e6, 2e6][index];
        story.seismic_weight = Some(weight);
        story.weight_override = Some(weight);
        model.stories.push(story);
    }
    let lc = build_seismic_load_case_from_model(&model, Default::default(), 0.5).unwrap();
    let expected = [
        0.095_155_287_329,
        0.126_259_687_159,
        0.159_173_770_542,
        0.195_616_459_092,
        0.623_794_795_878,
    ];
    assert_eq!(lc.nodal.len(), expected.len());
    for (i, (nodal, expected)) in lc.nodal.iter().zip(expected).enumerate() {
        assert_eq!(nodal.node, NodeId(i as u32 + 1));
        close(nodal.values[0] / 1e6, expected, 1e-10);
    }
    close(
        lc.nodal.iter().map(|n| n.values[0]).sum::<f64>(),
        1.2e6,
        1e-7,
    );
}

#[test]
fn physical_story_shear_includes_wall_brace_and_support_conditions() {
    for brace in [false, true] {
        for spring in [false, true] {
            let mut model = fixture(ElementKind::Beam, Dof::Ux, 100000.0);
            if brace {
                let mut brace_section = model.sections[0].clone();
                brace_section.id = sepika_core::ids::SectionId(model.sections.len() as u32);
                brace_section.shape = None;
                brace_section.property_basis.area = sepika_core::model::PropertyBasis::Supplied;
                brace_section.frame_use = Some(FrameSectionUse::Brace);
                model.sections.push(brace_section);
                let mut diagonal = model.elements[0].clone();
                diagonal.id = ElemId(model.elements.len() as u32);
                diagonal.nodes = [NodeId(0), NodeId(3)].into_iter().collect();
                diagonal.kind = ElementKind::Brace;
                diagonal.section = Some(model.sections.last().unwrap().id);
                model.elements.push(diagonal);
            }
            if spring {
                model.nodes[2].support_spring = Some([10000.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
            }
            let result = linear_static_once(&model, LoadCaseId(0)).unwrap();
            let q = result.story_shears.as_ref().unwrap();
            assert!((q[0][0] - 100000.0).abs() < 1e-6, "{q:?}");
            assert!(q[1][0].abs() < 1e-6);
        }
    }
    let mut fixed = fixture(ElementKind::Beam, Dof::Ux, 100000.0);
    for n in &mut fixed.nodes {
        n.restraint = Dof6Mask::FIXED;
    }
    let result = linear_static_once(&fixed, LoadCaseId(0)).unwrap();
    assert_eq!(result.story_shears.unwrap()[0], vec![0.0]);
}

#[test]
fn direct_wall_solves_reject_invalid_wall_attributes() {
    use sepika_math::solver::SolveError;
    use sepika_solver::common::constraint::Reducer;
    use sepika_solver::dynamic::damping::Damping;
    use sepika_solver::dynamic::eigen::solve_eigen;
    use sepika_solver::dynamic::timehistory::{
        linear_time_history_analysis, GroundMotion, NewmarkCfg,
    };

    let mut model = fixture(ElementKind::Beam, Dof::Ux, 100_000.0);
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);
    let initial = vec![0.0; reducer.n_indep];
    let wave = GroundMotion {
        dt: 0.01,
        accel_x: vec![0.0, 1.0, 0.0],
        accel_y: None,
    };
    let newmark = NewmarkCfg::average_accel();
    let damping = Damping::MassProportional { h: 0.0, omega: 1.0 };
    for id in [ElemId(0), ElemId(99)] {
        model.wall_attrs = vec![WallAttr {
            elem: id,
            opening_area: 100_000.0,
            opening_weight: 0.0,
            slit: Default::default(),
            openings: vec![],
            finish_intensity: 0.0,
        }];
        let static_result = linear_static_once(&model, LoadCaseId(0)).map(|_| ());
        let modal_result = solve_eigen(&model, &dofmap, &reducer, 1).map(|_| ());
        let history_result = linear_time_history_analysis(
            &model, &dofmap, &reducer, &wave, &newmark, &damping, &initial, &initial, None,
        )
        .map(|_| ());
        for (analysis, result) in [
            ("線形静的解析", static_result),
            ("固有値解析", modal_result),
            ("線形時刻歴解析", history_result),
        ] {
            let error = result.expect_err(analysis);
            assert!(
                matches!(&error, SolveError::InvalidInput(_)),
                "{analysis}: {error}"
            );
            assert!(error.to_string().contains("壁属性"), "{analysis}: {error}");
            assert!(
                error.to_string().contains(&format!("部材 {}", id.0)),
                "{analysis}: {error}"
            );
        }
    }
}

#[test]
fn diagonal_opening_pair_changes_static_displacement_at_horizontal_gap_boundary() {
    let solve = |mode, openings| {
        let mut model = fixture(ElementKind::Beam, Dof::Ux, 100_000.0);
        model.multi_opening_mode = mode;
        model.wall_attrs = vec![WallAttr {
            elem: ElemId(4),
            opening_area: 0.0,
            opening_weight: 0.0,
            slit: Default::default(),
            openings,
            finish_intensity: 0.0,
        }];
        let expanded = opening_audit_plate_expansion(&model);
        assert!(wall_is_seismic(&expanded.elements[4], &expanded));
        linear_static_once(&expanded, LoadCaseId(0)).unwrap().disp[2][0]
    };
    let opening = |width, height, x, z| WallOpening {
        reinforcement: None,
        width,
        height,
        offset: Some([x, z]),
    };
    let pair = |right_x_mm| {
        vec![
            opening(300.0, 350.0, 500.0, 700.0),
            opening(300.0, 350.0, right_x_mm, 1150.0),
        ]
    };
    let enveloped = solve(
        MultiOpeningMode::Equivalent,
        vec![opening(1799.0, 800.0, 500.0, 700.0)],
    );
    let auto_enveloped = solve(MultiOpeningMode::Auto, pair(1999.0));
    let equivalent = solve(MultiOpeningMode::Equivalent, pair(2000.0));
    let auto_equivalent = solve(MultiOpeningMode::Auto, pair(2000.0));
    close(auto_enveloped, enveloped, 1e-10);
    close(auto_equivalent, equivalent, 1e-10);
    assert!(auto_enveloped > auto_equivalent);
}

#[test]
fn opening_wall_classification_uses_individual_openings_and_side_columns() {
    let make_opening = |width, height, x, z| WallOpening {
        reinforcement: None,
        width,
        height,
        offset: Some([x, z]),
    };
    let mut input = fixture(ElementKind::Beam, Dof::Ux, 100_000.0);
    input.stories[1].elevation = Some(3400.0);
    input.stories[1].sl_offset_mm = Some(-400.0);
    input.wall_attrs = vec![WallAttr {
        elem: ElemId(4),
        opening_area: 0.0,
        opening_weight: 0.0,
        slit: Default::default(),
        openings: vec![make_opening(1600.0, 1200.0, 500.0, 500.0)],
        finish_intensity: 0.0,
    }];
    let mut expanded = opening_audit_plate_expansion(&input);
    let seismic = |model: &Model| wall_is_seismic(model.element(ElemId(4)).unwrap(), model);
    assert!(seismic(&expanded));
    expanded.wall_attrs[0].openings[0].width += 1.0;
    assert!(!seismic(&expanded));

    expanded.wall_attrs[0].openings = vec![make_opening(500.0, 2600.0, 900.0, 200.0)];
    assert!(!seismic(&expanded));
    expanded.wall_attrs[0].openings[0].height -= 1.0;
    assert!(seismic(&expanded));

    let openings = vec![
        make_opening(300.0, 300.0, 900.0, 600.0),
        make_opening(300.0, 300.0, 1400.0, 600.0),
        make_opening(300.0, 300.0, 1900.0, 600.0),
    ];
    input.wall_attrs[0].openings = openings.clone();
    let mut expanded = opening_audit_plate_expansion(&input);
    assert!(!seismic(&expanded));
    assert_eq!(expanded.wall_plates[0].openings, openings);
    expanded.wall_attrs[0].openings.pop();
    assert!(seismic(&expanded));
    expanded.elements.retain(|element| element.id != ElemId(0));
    assert!(!seismic(&expanded));
}

#[test]
fn rc_opening_area_threshold_changes_the_linear_analysis_wall_model() {
    let mut model = rc_opening_threshold_model(600.0, 1500.0, 1700.0);
    let wall = model.element(ElemId(4)).unwrap();
    let assessment = rc_wall_opening_assessment(wall, &model).unwrap().unwrap();
    close(assessment.r0(), 0.399_217_985_566_782_8, 1e-12);
    close(assessment.r2(), 0.590_500_039_815_259_1, 1e-12);
    close(assessment.standard.wall_length_mm, 4600.0, 1e-9);
    close(assessment.standard.wall_height_mm, 4000.0, 1e-9);
    assert!(assessment
        .exclusion_reason()
        .unwrap()
        .contains("r2=0.59050004"));
    assert!(!wall_is_seismic(wall, &model));
    assert!(WallSideColumnIndex::build(&model)
        .wall_replacement_bindings(ElemId(4))
        .unwrap()
        .is_empty());
    assert_eq!(
        sepika_element::wall::misc_wall::misc_stiffness_wall_plates(&model),
        vec![model.wall_plates[0].id]
    );
    let misc_wall_displacement = linear_static_once(&model, LoadCaseId(0)).unwrap().disp[2][0];

    model.stories[1].elevation = Some(4250.0);
    model.stories[1].sl_offset_mm = Some(-250.0);
    let wall = model.element(ElemId(4)).unwrap();
    assert!(wall_is_seismic(wall, &model));
    assert_eq!(
        WallSideColumnIndex::build(&model)
            .wall_replacement_bindings(ElemId(4))
            .unwrap()
            .len(),
        2
    );
    assert!(sepika_element::wall::misc_wall::misc_stiffness_wall_plates(&model).is_empty());
    let seismic_wall_displacement = linear_static_once(&model, LoadCaseId(0)).unwrap().disp[2][0];
    assert!((misc_wall_displacement - seismic_wall_displacement).abs() > 1e-6);
}

#[test]
fn rc_opening_classification_accepts_equality_at_both_limits() {
    let mut model = rc_opening_threshold_model(840.0, 1600.0, 1600.0);
    let wall = model.element(ElemId(4)).unwrap();
    let assessment = rc_wall_opening_assessment(wall, &model).unwrap().unwrap();
    assert_eq!(assessment.r0(), 0.4);
    assert_eq!(assessment.r2(), 0.6);
    assert!(assessment.exclusion_reason().is_none());
    assert!(wall_is_seismic(wall, &model));

    model.stories[1].elevation = Some(3999.0);
    model.stories[1].sl_offset_mm = Some(1.0);
    let wall = model.element(ElemId(4)).unwrap();
    assert!(!wall_is_seismic(wall, &model));
    let assessment = rc_wall_opening_assessment(wall, &model).unwrap().unwrap();
    assert_eq!(assessment.r0(), 0.4);
    assert!(assessment.r2() < 0.6);
}

#[test]
fn rc_opening_with_an_unresolved_story_level_cannot_use_misc_wall_stiffness() {
    let mut model = rc_opening_threshold_model(600.0, 1500.0, 1600.0);
    assert!(wall_is_seismic(model.element(ElemId(4)).unwrap(), &model));
    model.stories[1].sl_offset_mm = Some(2.0);
    let wall = model.element(ElemId(4)).unwrap();
    assert!(!wall_is_seismic(wall, &model));
    assert!(matches!(
        rc_wall_opening_assessment(wall, &model),
        Err(RcWallOpeningIssue::Unresolved(reason))
            if reason.contains("RC規準 r2 は未算定") && reason.contains("上下階のFL差")
    ));
    assert!(sepika_element::wall::misc_wall::misc_stiffness_wall_plates(&model).is_empty());
    let error = linear_static_once(&model, LoadCaseId(0)).err().unwrap();
    assert!(error.to_string().contains("RC規準 r2 は未算定"), "{error}");

    model.stories[1].sl_offset_mm = Some(0.0);
    model.nodes[2].story = Some(model.stories[0].id);
    let wall = model.element(ElemId(4)).unwrap();
    assert!(matches!(
        rc_wall_opening_assessment(wall, &model),
        Err(RcWallOpeningIssue::Unresolved(reason)) if reason.contains("明示所属")
    ));
    assert!(sepika_element::wall::misc_wall::misc_stiffness_wall_plates(&model).is_empty());
}

fn rc_opening_threshold_model(column_size_mm: f64, width_mm: f64, height_mm: f64) -> Model {
    let mut input = fixture(ElementKind::Beam, Dof::Ux, 100_000.0);
    for node in &mut input.nodes[2..4] {
        node.coord[2] = 4000.0;
    }
    input.stories[1].elevation = Some(4000.0);
    let column = &mut input.sections[0];
    let mut shape = column.shape.clone().unwrap();
    let SectionShape::RcColumnRect { b, d, .. } = &mut shape else {
        unreachable!();
    };
    *b = column_size_mm;
    *d = column_size_mm;
    let mut resized = shape.to_section(column.id, column.name.clone());
    resized.frame_use = column.frame_use;
    resized.material = column.material;
    resized.rebar_material = column.rebar_material;
    resized.shear_rebar_material = column.shear_rebar_material;
    *column = resized;
    input.wall_attrs = vec![WallAttr {
        elem: ElemId(4),
        opening_area: 0.0,
        opening_weight: 0.0,
        slit: Default::default(),
        openings: vec![WallOpening {
            reinforcement: None,
            width: width_mm,
            height: height_mm,
            offset: Some([600.0, 650.0]),
        }],
        finish_intensity: 0.0,
    }];
    opening_audit_plate_expansion(&input)
}

#[test]
fn opening_reaching_the_offset_slab_and_upper_girder_is_misc_wall() {
    let mut input = fixture(ElementKind::Beam, Dof::Ux, 100_000.0);
    input.wall_attrs = vec![WallAttr {
        elem: ElemId(4),
        opening_area: 0.0,
        opening_weight: 0.0,
        slit: Default::default(),
        openings: vec![WallOpening {
            reinforcement: None,
            width: 500.0,
            height: 2450.0,
            offset: Some([900.0, 350.0]),
        }],
        finish_intensity: 0.0,
    }];
    let mut expanded = opening_audit_plate_expansion(&input);
    assert!(wall_is_seismic(&expanded.elements[4], &expanded));
    for (id, x) in [(4, 4000.0), (5, 0.0)] {
        expanded.nodes.push(Node {
            id: NodeId(id),
            coord: [x, 3000.0, 0.0],
            ..expanded.nodes[0].clone()
        });
    }
    let section_id = sepika_core::ids::SectionId(3);
    expanded
        .sections
        .push(SectionShape::RcSlab { thickness: 150.0 }.to_section(section_id, "床版".into()));
    let slab = expanded.add_enclosed_slab_from_nodes(
        &[NodeId(0), NodeId(1), NodeId(4), NodeId(5)],
        SlabPlate {
            section: Some(section_id),
            ..Default::default()
        },
    );
    expanded.slabs[slab.index()].reference_story = Some(expanded.stories[0].id);
    expanded.slabs[slab.index()].vertical_eccentricity_mm = Some(350.0);
    assert_eq!(
        expanded.resolved_slab_placement(slab).unwrap().top_z_mm,
        350.0
    );

    assert!(!wall_is_seismic(&expanded.elements[4], &expanded));
    assert_eq!(
        sepika_element::wall::misc_wall::misc_stiffness_wall_plates(&expanded),
        vec![expanded.wall_plates[0].id]
    );
}

#[test]
fn beam_top_height_uses_the_wall_plates_setting() {
    let mut input = fixture(ElementKind::Beam, Dof::Ux, 100_000.0);
    input.stories[1].elevation = Some(3500.0);
    input.stories[1].sl_offset_mm = Some(-500.0);
    input.wall_attrs = vec![WallAttr {
        elem: ElemId(4),
        opening_area: 0.0,
        opening_weight: 0.0,
        slit: Default::default(),
        openings: vec![WallOpening {
            reinforcement: None,
            width: 1600.0,
            height: 1250.0,
            offset: Some([500.0, 500.0]),
        }],
        finish_intensity: 0.0,
    }];
    let mut upper_girder = input.sections[1].clone();
    upper_girder.id = sepika_core::ids::SectionId(3);
    let Some(SectionShape::RcBeamRect { d, .. }) = &mut upper_girder.shape else {
        panic!("上梁の断面はRC矩形梁");
    };
    *d = 800.0;
    upper_girder.depth = 800.0;
    input.sections.push(upper_girder);
    input.elements[2].section = Some(sepika_core::ids::SectionId(3));
    let mut expanded = opening_audit_plate_expansion(&input);
    let assessment = |model: &Model| {
        rc_wall_opening_assessment(model.element(ElemId(4)).unwrap(), model)
            .unwrap()
            .unwrap()
    };
    close(
        assessment(&expanded).notification.wall_height_mm,
        3000.0,
        1e-9,
    );
    close(assessment(&expanded).standard.wall_height_mm, 3500.0, 1e-9);
    assert!(!wall_is_seismic(&expanded.elements[4], &expanded));
    expanded.wall_plates[0].opening_height_uses_beam_tops = true;
    close(
        assessment(&expanded).notification.wall_height_mm,
        3200.0,
        1e-9,
    );
    close(assessment(&expanded).standard.wall_height_mm, 3500.0, 1e-9);
    assert!(wall_is_seismic(&expanded.elements[4], &expanded));
}

#[test]
#[ignore = "Issue821の現行モデル監査。開口モデルの妥当性を保証する回帰試験ではない"]
fn audit_rc_wall_opening_linear_response() {
    let opening = |width, height, x, z| WallOpening {
        reinforcement: None,
        width,
        height,
        offset: Some([x, z]),
    };
    let cases = [
        ("solid", vec![]),
        ("center", vec![opening(1000.0, 1200.0, 1500.0, 900.0)]),
        ("left", vec![opening(1000.0, 1200.0, 300.0, 900.0)]),
        ("low", vec![opening(1000.0, 1200.0, 1500.0, 300.0)]),
        ("wide", vec![opening(2000.0, 600.0, 1000.0, 1200.0)]),
        ("tall", vec![opening(600.0, 2000.0, 1700.0, 500.0)]),
        (
            "double_close",
            vec![
                opening(500.0, 1200.0, 800.0, 900.0),
                opening(500.0, 1200.0, 1700.0, 900.0),
            ],
        ),
        (
            "double",
            vec![
                opening(500.0, 1200.0, 800.0, 900.0),
                opening(500.0, 1200.0, 2700.0, 900.0),
            ],
        ),
    ];
    for columns in [true, false] {
        for mode in [
            MultiOpeningMode::Equivalent,
            MultiOpeningMode::Envelope,
            MultiOpeningMode::Auto,
        ] {
            for (name, openings) in &cases {
                let mut horizontal = fixture(ElementKind::Beam, Dof::Ux, 100_000.0);
                horizontal.multi_opening_mode = mode;
                horizontal.wall_attrs = vec![WallAttr {
                    elem: ElemId(4),
                    opening_area: 0.0,
                    opening_weight: 0.0,
                    slit: Default::default(),
                    openings: openings.clone(),
                    finish_intensity: 0.0,
                }];
                if !columns {
                    horizontal.elements.retain(|e| e.id.0 >= 2);
                }
                let lateral = linear_static_once(&horizontal, LoadCaseId(0)).unwrap();
                let lateral_wall = wall_nodal_force(&horizontal, &lateral);
                let mut axial = horizontal.clone();
                for node in &mut axial.nodes {
                    node.restraint = Dof6Mask::FIXED;
                    if node.id.0 >= 2 {
                        node.restraint.set_free(Dof::Uz);
                    }
                }
                axial.constraints = vec![Constraint::RigidLink {
                    master: NodeId(2),
                    slaves: vec![NodeId(3)],
                    dofs: Dof6Mask(1 << Dof::Uz as u8),
                }];
                for load in &mut axial.load_cases[0].nodal {
                    load.values = [0.0, 0.0, 50_000.0, 0.0, 0.0, 0.0];
                }
                let vertical = linear_static_once(&axial, LoadCaseId(0)).unwrap();
                if columns {
                    for (direct_model, direct_result, dof) in
                        [(&horizontal, &lateral, 0), (&axial, &vertical, 2)]
                    {
                        let prepared = opening_audit_plate_expansion(direct_model);
                        let actual = linear_static_once(&prepared, LoadCaseId(0)).unwrap();
                        let actual_forces = element_nodal_forces(&prepared, &actual);
                        let wall_force = &actual_forces[4];
                        println!("prepared mode={mode:?}, case={name}, dof={:?}, displacement_mm={:.12}, wall_force_N={:.6}, column_force_N={:.6}",
                            dof,
                            actual.disp[2][dof],
                            wall_force[2][dof] + wall_force[3][dof],
                            actual_forces[0][2][dof] + actual_forces[1][3][dof]);
                        let wall = prepared
                            .elements
                            .iter()
                            .find(|e| e.id == ElemId(4))
                            .unwrap();
                        if !wall_is_seismic(wall, &prepared) {
                            let support_n: f64 = actual_forces
                                .iter()
                                .flat_map(|e| &e[..2])
                                .map(|f| f[dof])
                                .sum();
                            close(support_n, -100_000.0, 0.01);
                            for beam in &actual_forces[2..4] {
                                for node in beam {
                                    for (d, &force) in node.iter().enumerate() {
                                        close(force, 0.0, if d < 3 { 0.01 } else { 0.1 });
                                    }
                                }
                            }
                            continue;
                        }
                        for (actual, expected) in actual.disp.iter().zip(&direct_result.disp) {
                            for (&actual, &expected) in actual.iter().zip(expected) {
                                close(actual, expected, 1e-10);
                            }
                        }
                        let expected_forces = element_nodal_forces(direct_model, direct_result);
                        for (actual, expected) in actual_forces.iter().zip(&expected_forces) {
                            for (actual, expected) in actual.iter().zip(expected) {
                                for (d, (&actual, &expected)) in
                                    actual.iter().zip(expected).enumerate()
                                {
                                    close(actual, expected, if d < 3 { 0.01 } else { 0.1 });
                                }
                            }
                        }
                    }
                }
                let axial_wall = wall_nodal_force(&axial, &vertical);
                let lateral_forces = element_nodal_forces(&horizontal, &lateral);
                let axial_forces = element_nodal_forces(&axial, &vertical);
                let reaction_x_n: f64 = lateral_forces
                    .iter()
                    .flat_map(|e| &e[..2])
                    .map(|f| f[0])
                    .sum();
                let reaction_z_n: f64 = axial_forces
                    .iter()
                    .flat_map(|e| &e[..2])
                    .map(|f| f[2])
                    .sum();
                close(reaction_x_n, -100_000.0, 0.01);
                close(reaction_z_n, -100_000.0, 0.01);
                let column_q_n = lateral_forces[0][2][0] + lateral_forces[1][3][0];
                let column_n_n = axial_forces[0][2][2] + axial_forces[1][3][2];
                let full = DofMap::build(&horizontal).including_restrained_node_dofs();
                let wall = horizontal
                    .elements
                    .iter()
                    .find(|e| e.id == ElemId(4))
                    .unwrap();
                let seismic = wall_is_seismic(wall, &horizontal);
                let behavior = build_behavior(wall, &horizontal);
                let mode_u: Vec<_> = behavior
                    .global_dofs(&full)
                    .iter()
                    .map(|&active| {
                        let g = full.global(active as u32);
                        match (g / 6, g % 6) {
                            (2 | 3, 0) => 0.15,
                            (2, 2) => 0.2,
                            (3, 2) => -0.2,
                            (2 | 3, 4) => 1e-4,
                            _ => 0.0,
                        }
                    })
                    .collect();
                let stiffness = behavior.tangent_stiffness(&Ctx { model: &horizontal });
                let mut bending_work_n_mm = 0.0;
                for (i, &ui) in mode_u.iter().enumerate() {
                    for (j, &uj) in mode_u.iter().enumerate() {
                        bending_work_n_mm += ui * stiffness.get(i, j) * uj;
                    }
                }
                let axial_area_mm2 =
                    (axial_wall[2][2] + axial_wall[3][2]) / vertical.disp[2][2] * 3000.0 / 30_000.0;
                let bending_i_mm4 = bending_work_n_mm * 3000.0 / (30_000.0 * 1e-8);
                println!("plate_expansion_checked={columns}, inferred_wall_A_mm2={axial_area_mm2:.6}, inferred_wall_I_mm4={bending_i_mm4:.6}");
                println!("columns={columns}, mode={mode:?}, case={name}, seismic={seismic}, ux_mm={:.12}, uz_mm={:.12}, wall_Q_N={:.6}, wall_N_N={:.6}, column_Q_N={column_q_n:.6}, column_N_N={column_n_n:.6}, reaction_X_N={reaction_x_n:.6}, reaction_Z_N={reaction_z_n:.6}, axial_K_N_mm={:.6}, bending_uKu_N_mm={:.6}", lateral.disp[2][0], vertical.disp[2][2], lateral_wall[2][0]+lateral_wall[3][0], axial_wall[2][2]+axial_wall[3][2], 100_000.0/vertical.disp[2][2], bending_work_n_mm);
            }
        }
    }
}

fn opening_audit_plate_expansion(direct: &Model) -> Model {
    use sepika_core::ids::{WallPlateId, WallRegionId};
    use sepika_core::wall_expand::expand_wall_elements;

    let mut input = direct.clone();
    let wall = input.elements.pop().unwrap();
    assert_eq!(wall.id, ElemId(4));
    let attr = input.wall_attrs.pop().unwrap();
    let boundary = wall.nodes.to_vec();
    let plate = input.add_enclosed_wall_plate_from_nodes(
        &boundary,
        WallPlate {
            opening_height_uses_beam_tops: false,
            id: WallPlateId(0),
            section: wall.section,
            dl_support: Some(WallDlSupport::LowerBeam),
            self_weight_shares: Vec::new(),
            opening_weight: attr.opening_weight,
            openings: attr.openings,
            loads: Vec::new(),
            slit: attr.slit,
        },
    );
    input.wall_regions.push(WallRegion {
        id: WallRegionId(0),
        name: "開口監査".into(),
        boundary,
        wall_plate_ids: vec![plate],
        posts: Vec::new(),
    });
    assert_eq!(input.elements.len(), 4);
    let (expanded, _, report) = expand_wall_elements(&input);
    assert_eq!(report.generated, 1);
    assert_eq!(
        expanded.generated_wall_origins.get(&ElemId(4)),
        Some(&plate)
    );
    expanded
}

#[test]
fn rc_wall_capacity_uses_both_physical_columns_for_each_representation() {
    for kind in KINDS {
        let mut model = fixture(kind, Dof::Ux, 100_000.0);
        let index = WallSideColumnIndex::build(&model);
        let bindings = index.wall_replacement_bindings(ElemId(4)).unwrap();
        assert_eq!(bindings.len(), 2);
        for side in 0..2 {
            let binding = bindings.iter().find(|b| b.side == side).unwrap();
            assert_eq!(binding.column, ElemId(side as u32));
            assert_eq!(binding.role, WallSideColumnRole::RcReplacement);
            assert_eq!(binding.frame_use, Some(FrameSectionUse::Column));
        }
        // D=4400、d=4200、j=3675、A=1040000、te=236.36363636363637、左右8D20、N=0。
        for (method, expected_n) in [
            (RcWallShearMethod::ArakawaMin, 1_841_981.398_546_544_4),
            (RcWallShearMethod::ArakawaMean, 2_292_376.310_855_940_4),
        ] {
            model.stress_cfg.rc_wall_shear_method = method;
            let qu_n = WallElement::directional_shear_capacity_at_reference(
                &model.elements[4],
                &model,
                StrengthBasis::Nominal,
                0.0,
                [1.0, 1.0],
            )
            .unwrap();
            close(qu_n[0], expected_n, 1e-6);
            close(qu_n[1], expected_n, 1e-6);
        }
    }
}

#[test]
fn rc_wall_capacity_keeps_explicit_local_directional_span_ratios() {
    for kind in KINDS {
        let mut model = fixture(kind, Dof::Ux, 100_000.0);
        for (method, expected_n) in [
            (
                RcWallShearMethod::ArakawaMin,
                [1_841_981.398_546_544_4, 1_248_245.154_081_532],
            ),
            (
                RcWallShearMethod::ArakawaMean,
                [2_292_376.310_855_940_4, 1_825_520.720_255_426],
            ),
        ] {
            model.stress_cfg.rc_wall_shear_method = method;
            let qu_n = WallElement::directional_shear_capacity_at_reference(
                &model.elements[4],
                &model,
                StrengthBasis::Nominal,
                0.0,
                [1.0, 2.0],
            )
            .unwrap();
            close(qu_n[0], expected_n[0], 1e-6);
            close(qu_n[1], expected_n[1], 1e-6);
        }
    }
}

fn fixture(kind: ElementKind, dof: Dof, total_force_n: f64) -> Model {
    let mut model = rc_wall_side_column_model::expanded_model();
    model.materials[0].young = 30_000.0;
    model.materials[0].shear = Some(12_500.0);
    model.materials[1].name = "SD295A".into();
    model.materials[1].fy = Some(295.0);
    for section in &mut model.sections {
        let mut shape = section.shape.clone().unwrap();
        match &mut shape {
            SectionShape::RcColumnRect { b, d, rebar } => {
                *b = 400.0;
                *d = 400.0;
                rebar.main_dia = sepika_core::section_shape::RebarSize::DiameterMm(20.0);
                rebar.x = vec![3];
                rebar.y = vec![3];
            }
            SectionShape::RcBeamRect { b, d, .. } => {
                *b = 400.0;
                *d = 400.0;
            }
            SectionShape::RcWall { thickness, bars } => {
                *thickness = 200.0;

                bars.horizontal.pitch_mm = bars.horizontal.dia.area_mm2() / (*thickness * (0.0025));
                bars.vertical.pitch_mm = bars.vertical.dia.area_mm2() / (*thickness * (0.0025));
            }
            _ => unreachable!(),
        }
        let mut resized = shape.to_section(section.id, section.name.clone());
        resized.frame_use = section.frame_use;
        resized.material = section.material;
        resized.rebar_material = section.rebar_material;
        resized.shear_rebar_material = section.shear_rebar_material;
        *section = resized;
    }
    for element in &mut model.elements {
        if element.id.0 < 2 {
            element.kind = kind;
        }
        element.rigid_zone = RigidZone {
            local_z_mm: None,
            local_z_source: None,
            length_i: 0.0,
            length_j: 0.0,
            source_i: ZoneSource::Manual,
            source_j: ZoneSource::Manual,
            panel_offset_i: 0.0,
            panel_offset_j: 0.0,
            face_i: Some(200.0),
            face_j: Some(200.0),
        };
    }
    for node in &mut model.nodes {
        node.mass = None;
        node.restraint = Dof6Mask::FIXED;
        if node.id.0 >= 2 {
            node.restraint.set_free(dof);
        }
    }
    for story in &mut model.stories {
        story.seismic_weight = None;
        story.weight_override = None;
    }
    model.panel_zone = PanelZoneMode::None;
    model.stress_cfg.no_long_axial_column = false;
    model.stress_cfg.no_long_axial_brace = false;
    model.constraints = vec![Constraint::RigidLink {
        master: NodeId(2),
        slaves: vec![NodeId(3)],
        dofs: Dof6Mask(1 << dof as u8),
    }];
    let mut force = [0.0; 6];
    force[dof as usize] = total_force_n / 2.0;
    model.load_cases = vec![LoadCase {
        origin: Default::default(),
        id: LoadCaseId(0),
        name: "独立1自由度参照".into(),
        kind: LoadCaseKind::Other,
        nodal: vec![
            NodalLoad::manual(NodeId(2), force),
            NodalLoad::manual(NodeId(3), force),
        ],
        member: vec![],
    }];
    model.combinations.clear();
    model
}

fn close(actual: f64, expected: f64, tolerance: f64) {
    assert!(
        actual.is_finite() && (actual - expected).abs() <= tolerance,
        "actual={actual:.16e}, expected={expected:.16e}, tolerance={tolerance:.3e}"
    );
}

fn check_displacements(result: &StaticOnce, dof: Dof, displacement_mm: f64) {
    assert_eq!(result.disp.len(), 4);
    for (node, disp) in result.disp.iter().enumerate() {
        for (component, value) in disp.iter().enumerate() {
            let expected = if node >= 2 && component == dof as usize {
                displacement_mm
            } else {
                0.0
            };
            close(*value, expected, 1e-10);
        }
    }
}

fn projected_stiffness(model: &Model, dof: Dof) -> f64 {
    let full = DofMap::build(model).including_restrained_node_dofs();
    let mut total = 0.0;
    for element in &model.elements {
        let behavior = build_behavior(element, model);
        let global_dofs = behavior.global_dofs(&full);
        let mode: Vec<_> = global_dofs
            .iter()
            .map(|&active| {
                let global = full.global(active as u32);
                f64::from(global / 6 >= 2 && global % 6 == dof as usize)
            })
            .collect();
        let k = behavior.tangent_stiffness(&Ctx { model });
        for (i, &ui) in mode.iter().enumerate() {
            for (j, &uj) in mode.iter().enumerate() {
                total += ui * k.get(i, j) * uj;
            }
        }
    }
    total
}

fn wall_nodal_force(model: &Model, result: &StaticOnce) -> [[f64; 6]; 4] {
    let full = DofMap::build(model).including_restrained_node_dofs();
    let wall = model.elements.iter().find(|e| e.id == ElemId(4)).unwrap();
    let normalized = match wall.nodes.as_slice() {
        [NodeId(0), NodeId(1), NodeId(3), NodeId(2)] => [0, 1, 2, 3],
        [NodeId(1), NodeId(0), NodeId(2), NodeId(3)] => [1, 0, 3, 2],
        other => panic!("未定義の壁周回: {other:?}"),
    };
    let mut behavior = build_behavior(wall, model);
    let global_dofs = behavior.global_dofs(&full);
    let physical: Vec<_> = global_dofs
        .iter()
        .map(|&active| full.global(active as u32))
        .collect();
    let expected: Vec<_> = normalized
        .iter()
        .flat_map(|node| (0..6).map(move |d| node * 6 + d))
        .collect();
    assert_eq!(physical, expected);
    let u = LocalVec {
        data: physical
            .iter()
            .map(|&g| result.disp[g / 6][g % 6])
            .collect(),
    };
    behavior.update_state(&u, false, &Ctx { model }).unwrap();
    let force = behavior.internal_force(&Ctx { model });
    assert_eq!(force.data.len(), physical.len());
    let mut nodal = [[0.0; 6]; 4];
    for (&global, &value) in physical.iter().zip(force.data.iter()) {
        nodal[global / 6][global % 6] += value;
    }
    nodal
}

fn element_nodal_forces(model: &Model, result: &StaticOnce) -> [[[f64; 6]; 4]; 5] {
    let full = DofMap::build(model).including_restrained_node_dofs();
    let mut forces = [[[0.0; 6]; 4]; 5];
    for element in &model.elements {
        if element.id == ElemId(4) {
            forces[4] = wall_nodal_force(model, result);
            continue;
        }
        let mut behavior = build_behavior(element, model);
        let physical: Vec<_> = behavior
            .global_dofs(&full)
            .iter()
            .map(|&active| full.global(active as u32))
            .collect();
        let expected: Vec<_> = element
            .nodes
            .iter()
            .flat_map(|node| (0..6).map(move |d| node.index() * 6 + d))
            .collect();
        assert_eq!(physical, expected);
        let u: Vec<_> = physical
            .iter()
            .map(|&g| result.disp[g / 6][g % 6])
            .collect();
        let nodal_force = if let Some(response) = behavior.frame_load_response(&u, &[]).unwrap() {
            for (i, &global) in physical.iter().enumerate() {
                close(
                    response.nodal_residual.data[i],
                    response.physical_frame_end_force_global[i],
                    if global % 6 < 3 { 1e-5 } else { 0.01 },
                );
            }
            response.physical_frame_end_force_global.to_vec()
        } else {
            behavior
                .update_state(&LocalVec { data: u.into() }, false, &Ctx { model })
                .unwrap();
            behavior.internal_force(&Ctx { model }).data.to_vec()
        };
        for (i, &global) in physical.iter().enumerate() {
            forces[element.id.index()][global / 6][global % 6] += nodal_force[i];
        }
    }
    forces
}

fn check_lateral_reactions(
    model: &Model,
    forces: &[[[f64; 6]; 4]; 5],
    total_force_n: f64,
    wall_force_n: f64,
    column_force_n: f64,
) {
    let mut reactions = [[0.0; 6]; 4];
    for element in forces {
        for (reaction, force) in reactions.iter_mut().zip(element) {
            for (r, f) in reaction.iter_mut().zip(force) {
                *r += f;
            }
        }
    }
    for load in &model.load_cases[0].nodal {
        for (r, value) in reactions[load.node.index()].iter_mut().zip(load.values) {
            *r -= value;
        }
    }
    let mut balance = [total_force_n, 0.0, 0.0, 0.0, total_force_n * 3000.0, 0.0];
    for (node, (reaction, data)) in reactions.iter().zip(&model.nodes).enumerate() {
        let mut expected = [0.0; 6];
        if node < 2 {
            expected[0] = -total_force_n / 2.0;
        }
        expected[2] =
            if node % 2 == 0 { -1.0 } else { 1.0 } * wall_force_n * 3000.0 / (2.0 * 4000.0);
        expected[4] = -column_force_n * 3000.0 / 2.0;
        for d in 0..6 {
            close(reaction[d], expected[d], if d < 3 { 1e-5 } else { 0.01 });
            balance[d] += reaction[d];
        }
        let [x, y, z] = data.coord;
        balance[3] += y * reaction[2] - z * reaction[1];
        balance[4] += z * reaction[0] - x * reaction[2];
        balance[5] += x * reaction[1] - y * reaction[0];
    }
    for (d, value) in balance.iter().enumerate() {
        close(*value, 0.0, if d < 3 { 1e-5 } else { 0.01 });
    }
}

fn lateral_work(kind: ElementKind) -> [f64; 5] {
    let mut previous_disp = [[0.0; 6]; 4];
    let mut previous_forces = [[[0.0; 6]; 4]; 5];
    let mut previous_load = [[0.0; 6]; 4];
    let mut work_n_mm = [0.0; 5];
    let mut external_work_n_mm = 0.0;
    for total_force_n in [0.0, 50_000.0, 100_000.0] {
        let model = fixture(kind, Dof::Ux, total_force_n);
        let result = linear_static_once(&model, LoadCaseId(0)).unwrap();
        let forces = element_nodal_forces(&model, &result);
        let mut nodal_load = [[0.0; 6]; 4];
        for load in &model.load_cases[0].nodal {
            for (value, force) in nodal_load[load.node.index()].iter_mut().zip(load.values) {
                *value += force;
            }
        }
        if total_force_n == 0.0 {
            for element in &forces {
                for node in element {
                    for value in node {
                        close(*value, 0.0, 1e-10);
                    }
                }
            }
        }
        for e in 0..5 {
            for node in 0..4 {
                for d in 0..6 {
                    work_n_mm[e] += 0.5
                        * (previous_forces[e][node][d] + forces[e][node][d])
                        * (result.disp[node][d] - previous_disp[node][d]);
                }
            }
        }
        for node in 0..4 {
            for d in 0..6 {
                external_work_n_mm += 0.5
                    * (previous_load[node][d] + nodal_load[node][d])
                    * (result.disp[node][d] - previous_disp[node][d]);
            }
        }
        previous_disp.copy_from_slice(&result.disp);
        previous_forces = forces;
        previous_load = nodal_load;
    }
    close(work_n_mm.iter().sum(), external_work_n_mm, 1e-6);
    work_n_mm
}

fn steel_fixture(kind: ElementKind, total_force_n: f64) -> Model {
    let mut model = fixture(kind, Dof::Ux, total_force_n);
    let steel = &mut model.materials[0];
    steel.name = "人工鋼材".into();
    steel.category = MaterialCategory::Steel;
    steel.young = 205_000.0;
    steel.shear = Some(80_000.0);
    steel.poisson = 0.28125;
    steel.density = 7.85e-9;
    steel.fc = None;
    steel.fy = Some(235.0);
    for section in &mut model.sections {
        let mut replacement = SectionShape::SteelFlatBar {
            width: 400.0,
            thick: 400.0,
        }
        .to_section(section.id, section.name.clone());
        replacement.frame_use = section.frame_use;
        replacement.material = section.material;
        if section.id.index() == 2 {
            replacement.shape = None;
            replacement.thickness = Some(10.0);
            replacement.width = 10.0;
            replacement.depth = 0.0;
            replacement.area = 0.0;
            replacement.iy = 0.0;
            replacement.iz = 0.0;
            replacement.j = 0.0;
            replacement.as_y = 0.0;
            replacement.as_z = 0.0;
            replacement.property_basis = Default::default();
        }
        *section = replacement;
    }
    model
}

fn rotate_z90(values: [f64; 6], rotated: bool) -> [f64; 6] {
    if rotated {
        [
            -values[1], values[0], values[2], -values[4], values[3], values[5],
        ]
    } else {
        values
    }
}

fn orient_fixture(model: &mut Model, rotated: bool, reversed_wall: bool, reversed_columns: bool) {
    if reversed_wall {
        model
            .elements
            .iter_mut()
            .find(|e| e.id == ElemId(4))
            .unwrap()
            .nodes = [NodeId(1), NodeId(0), NodeId(2), NodeId(3)]
            .into_iter()
            .collect();
        model.elements.swap(0, 1);
    }
    for element in &mut model.elements {
        if reversed_columns && element.id.index() < 2 {
            element.nodes.swap(0, 1);
            element.end_cond.swap(0, 1);
            let zone = &mut element.rigid_zone;
            std::mem::swap(&mut zone.length_i, &mut zone.length_j);
            std::mem::swap(&mut zone.source_i, &mut zone.source_j);
            std::mem::swap(&mut zone.panel_offset_i, &mut zone.panel_offset_j);
            std::mem::swap(&mut zone.face_i, &mut zone.face_j);
        }
        if rotated {
            let [x, y, z] = element.local_axis.ref_vector;
            element.local_axis.ref_vector = [-y, x, z];
        }
    }
    if rotated {
        for node in &mut model.nodes {
            let [x, y, z] = node.coord;
            node.coord = [-y, x, z];
            node.restraint = Dof6Mask::FIXED;
            if node.id.index() >= 2 {
                node.restraint.set_free(Dof::Uy);
            }
        }
        model.constraints = vec![Constraint::RigidLink {
            master: NodeId(2),
            slaves: vec![NodeId(3)],
            dofs: Dof6Mask(1 << Dof::Uy as u8),
        }];
        for case in &mut model.load_cases {
            for load in &mut case.nodal {
                load.values = rotate_z90(load.values, true);
            }
        }
    }
}

#[test]
fn wall_system_signed_rotated_and_reordered_states_match_independent_reference() {
    let mut states = 0;
    let stiffness = 2_661_103.375_631_965_7;
    let displacement = 0.037_578_397_335_372_87;
    let wall_q = 100_000.0;
    let wall_z = 37_500.0;
    for kind in KINDS {
        for sign in [-1.0, 1.0] {
            for rotated in [false, true] {
                for reversed_wall in [false, true] {
                    for reversed_columns in [false, true] {
                        println!("kind={kind:?}, sign={sign}, rotated={rotated}, reversed_wall={reversed_wall}, reversed_columns={reversed_columns}");
                        let mut model = fixture(kind, Dof::Ux, sign * 100_000.0);
                        orient_fixture(&mut model, rotated, reversed_wall, reversed_columns);
                        let dof = if rotated { Dof::Uy } else { Dof::Ux };
                        let result = linear_static_once(&model, LoadCaseId(0)).unwrap();
                        check_displacements(&result, dof, sign * displacement);
                        close(
                            sign * 100_000.0 / result.disp[2][dof as usize],
                            stiffness,
                            0.003,
                        );
                        close(projected_stiffness(&model, dof), stiffness, 0.003);
                        let forces = element_nodal_forces(&model, &result);
                        let mut reactions = [[0.0; 6]; 4];
                        for (e, element) in forces.iter().enumerate() {
                            for (node, force) in element.iter().enumerate() {
                                let mut expected = [0.0; 6];
                                if e == 4 {
                                    expected[0] = if node < 2 { -wall_q } else { wall_q } / 2.0;
                                    expected[2] = if node % 2 == 0 { -wall_z } else { wall_z };
                                }
                                let expected = rotate_z90(expected.map(|v| sign * v), rotated);
                                for d in 0..6 {
                                    close(force[d], expected[d], if d < 3 { 1e-5 } else { 0.01 });
                                    reactions[node][d] += force[d];
                                }
                            }
                        }
                        for load in &model.load_cases[0].nodal {
                            for (reaction, force) in
                                reactions[load.node.index()].iter_mut().zip(load.values)
                            {
                                *reaction -= force;
                            }
                        }
                        let mut balance = [0.0; 6];
                        for (node, reaction) in reactions.iter().enumerate() {
                            let mut expected = [0.0; 6];
                            if node < 2 {
                                expected[0] = -50_000.0;
                            }
                            expected[2] = if node % 2 == 0 { -wall_z } else { wall_z };
                            let expected = rotate_z90(expected.map(|v| sign * v), rotated);
                            for d in 0..6 {
                                close(reaction[d], expected[d], if d < 3 { 1e-5 } else { 0.01 });
                            }
                            let mut net = *reaction;
                            for load in model.load_cases[0]
                                .nodal
                                .iter()
                                .filter(|l| l.node.index() == node)
                            {
                                for (v, p) in net.iter_mut().zip(load.values) {
                                    *v += p;
                                }
                            }
                            for d in 0..6 {
                                balance[d] += net[d];
                            }
                            let [x, y, z] = model.nodes[node].coord;
                            balance[3] += y * net[2] - z * net[1];
                            balance[4] += z * net[0] - x * net[2];
                            balance[5] += x * net[1] - y * net[0];
                        }
                        for (d, value) in balance.into_iter().enumerate() {
                            close(value, 0.0, if d < 3 { 1e-5 } else { 0.01 });
                        }
                        let upper =
                            std::array::from_fn::<_, 3, _>(|d| forces[4][2][d] + forces[4][3][d]);
                        let winding = if reversed_wall { -1.0 } else { 1.0 };
                        let local_q = winding * upper[dof as usize];
                        close(local_q, winding * sign * wall_q, 1e-5);
                        close(upper[0], if rotated { 0.0 } else { sign * wall_q }, 1e-5);
                        close(upper[1], if rotated { sign * wall_q } else { 0.0 }, 1e-5);
                        states += 1;
                    }
                }
            }
        }
    }
    assert_eq!(states, 16);
}

#[test]
fn rc_wall_stiffness_forces_reactions_and_work_match_independent_reference() {
    // 区分多項式のせん断流積分As=785670.7448491786 mm²と壁板の総断面EIから得た閉式基準。
    const STIFFNESS_N_MM: f64 = 2_661_103.375_631_965_7;
    const DISPLACEMENT_MM: f64 = 0.037_578_397_335_372_87;

    for kind in KINDS {
        let model = fixture(kind, Dof::Ux, 100_000.0);
        let result = linear_static_once(&model, LoadCaseId(0)).unwrap();
        let forces = element_nodal_forces(&model, &result);
        for (node, force) in forces[4].iter().enumerate() {
            close(force[0], if node < 2 { -50_000.0 } else { 50_000.0 }, 1e-5);
            close(
                force[2],
                if node % 2 == 0 { -37_500.0 } else { 37_500.0 },
                1e-5,
            );
        }
        for element in &forces[..4] {
            for node in element {
                for (d, value) in node.iter().enumerate() {
                    close(*value, 0.0, if d < 3 { 1e-5 } else { 0.01 });
                }
            }
        }
        check_lateral_reactions(&model, &forces, 100_000.0, 100_000.0, 0.0);
        let work = lateral_work(kind);
        close(work[4], 1_878.919_866_768_643_3, 1e-6);
        for value in &work[..4] {
            close(*value, 0.0, 1e-6);
        }
        println!("{kind:?}: RC wall work={} Nmm", work[4]);
        check_displacements(&result, Dof::Ux, DISPLACEMENT_MM);
        close(100_000.0 / result.disp[2][0], STIFFNESS_N_MM, 0.003);
        close(projected_stiffness(&model, Dof::Ux), STIFFNESS_N_MM, 0.003);
        assert_eq!(result.member_forces.len(), 5);
        for id in [ElemId(0), ElemId(1)] {
            let forces = &result
                .member_forces
                .iter()
                .find(|(i, _)| *i == id)
                .unwrap()
                .1;
            assert!(forces.at.len() >= 2);
            for (_, f) in &forces.at {
                close(f[1], 0.0, 1e-5);
                close(f[5], 0.0, 0.01);
            }
        }
        let virtual_column = &result
            .member_forces
            .iter()
            .find(|(id, _)| *id == ElemId(4))
            .unwrap()
            .1;
        assert!(virtual_column.at.len() >= 2);
        for (xi, f) in &virtual_column.at {
            close(f[0], 0.0, 1e-5);
            close(f[1], -100_000.0, 1e-5);
            close(f[5], 150_000_000.0 - 300_000_000.0 * xi, 0.01);
        }
        let wall_force = wall_nodal_force(&model, &result);
        close(wall_force[2][0] + wall_force[3][0], 100_000.0, 1e-5);
        close(wall_force[0][0] + wall_force[1][0], -100_000.0, 1e-5);
        println!(
            "{kind:?}: lateral K={}, ux={}, Qw={}",
            100_000.0 / result.disp[2][0],
            result.disp[2][0],
            wall_force[2][0] + wall_force[3][0]
        );
    }
}

#[test]
fn steel_walls_are_rejected_before_static_modal_and_incremental_analysis() {
    use sepika_solver::common::constraint::Reducer;
    use sepika_solver::dynamic::eigen::solve_eigen;
    use sepika_solver::nonlinear::pushover::pushover_analysis;
    use sepika_solver::statics::analysis::SeismicDir;

    for kind in KINDS {
        let mut model = steel_fixture(kind, 100_000.0);
        let reason = model.validate_wall_primary_materials().unwrap_err();
        assert!(reason.contains("鋼板壁 ID 4"), "{reason}");
        assert!(reason.contains("重量は荷重として入力"), "{reason}");
        let error = linear_static_once(&model, LoadCaseId(0)).err().unwrap();
        assert!(error.to_string().contains(&reason), "{error}");
        let dofmap = DofMap::build(&model);
        let reducer = Reducer::build(&model, &dofmap);
        let error = solve_eigen(&model, &dofmap, &reducer, 1).unwrap_err();
        assert!(error.to_string().contains(&reason), "{error}");
        let error = pushover_analysis::<mechanics::Mechanics>(
            &model,
            &dofmap,
            &reducer,
            SeismicDir::X,
            1,
            1.0,
            &[],
        )
        .err()
        .unwrap();
        assert!(error.contains(&reason), "{error}");

        model.wall_attrs.push(WallAttr {
            elem: ElemId(4),
            opening_area: 0.0,
            opening_weight: 0.0,
            slit: WallSlit {
                column_face: [true, true],
                beam_face: [true, true],
            },
            openings: vec![],
            finish_intensity: 0.0,
        });
        let error = linear_static_once(&model, LoadCaseId(0)).err().unwrap();
        assert!(error.to_string().contains(&reason), "{error}");
    }
}

#[test]
fn rc_wall_axial_stiffness_and_column_forces_match_independent_reference() {
    // 壁板のEA/H=8000000、側柱各EA/H=1600000 N/mmの並列和。
    const STIFFNESS_N_MM: f64 = 11_200_000.0;
    const TOTAL_FORCE_N: f64 = 112_000.0;
    const VIRTUAL_COLUMN_FORCE_N: f64 = 80_000.0;
    for kind in KINDS {
        let model = fixture(kind, Dof::Uz, TOTAL_FORCE_N);
        let result = linear_static_once(&model, LoadCaseId(0)).unwrap();
        check_displacements(&result, Dof::Uz, 0.01);
        close(TOTAL_FORCE_N / result.disp[2][2], STIFFNESS_N_MM, 0.012);
        close(projected_stiffness(&model, Dof::Uz), STIFFNESS_N_MM, 0.012);
        assert_eq!(result.member_forces.len(), 5);
        for id in [ElemId(0), ElemId(1), ElemId(4)] {
            let forces = &result
                .member_forces
                .iter()
                .find(|(i, _)| *i == id)
                .unwrap()
                .1;
            let expected_n = if id == ElemId(4) {
                VIRTUAL_COLUMN_FORCE_N
            } else {
                16_000.0
            };
            assert!(forces.at.len() >= 2);
            for (_, f) in &forces.at {
                close(f[0], expected_n, 1e-5);
                for &q in &f[1..3] {
                    close(q, 0.0, 1e-5);
                }
                for &moment in &f[3..6] {
                    close(moment, 0.0, 0.01);
                }
            }
        }
        let wall_force = wall_nodal_force(&model, &result);
        close(
            wall_force[2][2] + wall_force[3][2],
            VIRTUAL_COLUMN_FORCE_N,
            1e-5,
        );
        close(
            wall_force[0][2] + wall_force[1][2],
            -VIRTUAL_COLUMN_FORCE_N,
            1e-5,
        );
        println!(
            "{kind:?}: axial K={}, uz={}, wall N={}",
            TOTAL_FORCE_N / result.disp[2][2],
            result.disp[2][2],
            wall_force[2][2] + wall_force[3][2]
        );
    }
}

#[test]
fn rc_opening_reduces_shear_stiffness_while_linear_wall_uses_gross_ea_and_ei() {
    // 水平は総断面EI=3.2e16 N mm²とr1=0.604715292479を用いた両端固定のたわみ。
    // 鉛直は壁板と側柱の総断面EAから算定した変位。
    for (dof, load_n, expected_mm) in [
        (Dof::Ux, 100_000.0, 0.057_546_174_486_445_126),
        (Dof::Uz, 112_000.0, 0.01),
    ] {
        let mut model = fixture(ElementKind::Beam, dof, load_n);
        let Some(SectionShape::RcWall { thickness, bars }) = model.sections[2].shape.as_mut()
        else {
            unreachable!();
        };

        bars.horizontal.pitch_mm = bars.horizontal.dia.area_mm2() / (*thickness * (0.008));
        bars.vertical.pitch_mm = bars.vertical.dia.area_mm2() / (*thickness * (0.01));
        model.wall_attrs.push(WallAttr {
            elem: ElemId(4),
            opening_area: 0.0,
            opening_weight: 0.0,
            slit: Default::default(),
            openings: vec![WallOpening {
                reinforcement: None,
                width: 1000.0,
                height: 1200.0,
                offset: Some([1500.0, 900.0]),
            }],
            finish_intensity: 0.0,
        });
        let model = opening_audit_plate_expansion(&model);
        assert!(wall_is_seismic(&model.elements[4], &model));
        let result = linear_static_once(&model, LoadCaseId(0)).unwrap();
        check_displacements(&result, dof, expected_mm);
    }
}

#[test]
fn rc_opening_without_side_columns_keeps_the_non_seismic_wall_stiffness() {
    let load_n = 0.01;
    let mut model = fixture(ElementKind::Beam, Dof::Uz, load_n);
    model.elements.retain(|element| element.id.0 >= 2);
    model.wall_attrs.push(WallAttr {
        elem: ElemId(4),
        opening_area: 0.0,
        opening_weight: 0.0,
        slit: Default::default(),
        openings: vec![WallOpening {
            reinforcement: None,
            width: 1000.0,
            height: 1200.0,
            offset: Some([1500.0, 900.0]),
        }],
        finish_intensity: 0.0,
    });
    assert!(!wall_is_seismic(model.element(ElemId(4)).unwrap(), &model));
    let result = linear_static_once(&model, LoadCaseId(0)).unwrap();
    // 旧換算のEA/H=8116666.666666667 N/mmを10^-9倍した壁柱のばね。
    close(load_n / result.disp[2][2], 0.008_116_666_666_666_667, 1e-11);
}

#[path = "support/mechanics.rs"]
mod mechanics;
