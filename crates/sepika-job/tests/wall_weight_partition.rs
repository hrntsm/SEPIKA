use sepika_core::dof::Dof6Mask;
use sepika_core::ids::*;
use sepika_core::model::*;
use sepika_core::section_shape::SectionShape;
use sepika_core::units::GRAVITY_MM_S2;
use sepika_job::auto_loads::{apply_auto_load_cases, compute_gravity_auto_load_cases};
use sepika_load::story_gen::{
    generate_stories, generate_stories_with_opts, generate_stories_with_synced_self_weight,
};

#[path = "../../sepika-solver/tests/support/rc_wall_side_column_model.rs"]
mod rc_wall_side_column_model;

#[test]
fn in_memory_inputs_reject_a_wall_attribute_for_a_number_reused_by_expansion() {
    let mut model = rc_wall_side_column_model::input_model();
    let id = ElemId(model.elements.len() as u32);
    let (expanded, index, _) = sepika_core::wall_expand::expand_wall_elements(&model);
    assert!(model.element(id).is_none());
    assert_eq!(expanded.element(id).unwrap().kind, ElementKind::Wall);
    assert!(index.plate_of(id).is_some());

    model.wall_attrs.push(WallAttr {
        elem: id,
        opening_area: 300_000.0,
        opening_weight: 80.0,
        slit: WallSlit {
            beam_face: [true, false],
            ..Default::default()
        },
        openings: vec![],
        finish_intensity: 0.001,
    });
    let expected = format!("壁属性（開口・耐震スリット・仕上げ） -> 部材 {}", id.0);
    let story = model.stories.last().unwrap().id;
    let errors = [
        sepika_job::compute::compute_linear_static(model.clone(), LoadCaseId(0))
            .err()
            .unwrap()
            .to_string(),
        sepika_load::self_weight::self_weight_case_content(&model, &LoadCfg::default())
            .unwrap_err(),
        sepika_design_jp::quantity::try_compute_quantity_takeoff(&model, &model.quantity_cfg)
            .unwrap_err(),
        sepika_design_jp::secondary::story_rigidity::rigid_floor_story_rigidity(&model, story)
            .unwrap_err(),
    ];
    for error in errors {
        assert!(error.contains(&expected), "{error}");
    }
}

#[test]
fn nonlinear_jobs_reject_a_hysteresis_ref_to_an_expanded_wall_number() {
    use sepika_job::compute::{compute_pushover, compute_time_history};
    use sepika_job::{AnalysisSettings, JobError};
    use sepika_solver::dynamic::timehistory::GroundMotion;

    let mut model = rc_wall_side_column_model::input_model();
    let id = ElemId(model.elements.len() as u32);
    let (expanded, index, _) = sepika_core::wall_expand::expand_wall_elements(&model);
    assert!(expanded.element(id).is_some());
    assert!(index.plate_of(id).is_some());
    model.set_member_hysteresis_th(id, Some(HysteresisModel::Retrograde));
    let settings = AnalysisSettings {
        th_nonlinear: true,
        ..AnalysisSettings::default()
    };
    let wave = GroundMotion {
        dt: 0.01,
        accel_x: vec![0.0, 1.0, 0.0],
        accel_y: None,
        accel_theta: None,
    };

    let expected = format!("部材の履歴則指定 -> 部材 {}", id.0);
    for error in [
        compute_pushover(model.clone(), settings).err().unwrap(),
        compute_time_history(model, settings, wave).err().unwrap(),
    ] {
        assert!(
            matches!(&error, JobError::InvalidInput(reason) if reason.contains(&expected)),
            "{error}"
        );
    }
}

#[test]
fn analysis_jobs_reject_a_damper_attr_before_assigning_its_number_to_a_wall() {
    use sepika_job::compute::{
        compute_eigen, compute_linear_static, compute_lumped_mass, compute_pushover,
        compute_seismic, compute_time_history,
    };
    use sepika_job::time_history_restart::compute_checkpoint;
    use sepika_job::{AnalysisSettings, JobError};
    use sepika_solver::dynamic::timehistory::GroundMotion;

    let mut model = rc_wall_side_column_model::input_model();
    let id = ElemId(model.elements.len() as u32);
    let (expanded, index, _) = sepika_core::wall_expand::expand_wall_elements(&model);
    assert!(expanded.element(id).is_some());
    assert!(index.plate_of(id).is_some());
    model.set_damper_props(id, Some(Default::default()));

    let linear = AnalysisSettings {
        th_nonlinear: false,
        ..AnalysisSettings::default()
    };
    let nonlinear = AnalysisSettings {
        th_nonlinear: true,
        ..linear
    };
    let wave = GroundMotion {
        dt: 0.01,
        accel_x: vec![0.0, 1.0, 0.0],
        accel_y: None,
        accel_theta: None,
    };
    let expected = format!("制振ダンパー属性 -> 部材 {}", id.0);
    for error in [
        compute_linear_static(model.clone(), LoadCaseId(0)).err(),
        compute_eigen(model.clone(), 1).err(),
        compute_seismic(model.clone(), Default::default(), 0.1).err(),
        compute_pushover(model.clone(), nonlinear).err(),
        compute_time_history(model.clone(), linear, wave.clone()).err(),
        compute_time_history(model.clone(), nonlinear, wave.clone()).err(),
        compute_lumped_mass(model.clone(), linear, None, None, None, None, None).err(),
        compute_checkpoint(model, linear, wave, 1).err(),
    ] {
        assert!(
            matches!(&error, Some(JobError::InvalidInput(reason)) if reason.contains(&expected)),
            "{error:?}"
        );
    }
}

#[test]
fn preparation_distinguishes_incremental_sd490_wall_diagnostics_from_common_input_errors() {
    use sepika_job::{prepare_model_for_analysis, AnalysisSettings};

    let model = rc_wall_side_column_model::input_model();
    for (fy, factor, expected) in [
        (Some(490.0), None, None),
        (Some(490.0), Some(1.1), Some("増分解析不可:")),
        (None, Some(1.1), Some("非線形解析不可:")),
    ] {
        let mut model = model.clone();
        model.materials[1].name = "SD490".into();
        model.materials[1].fy = fy;
        model.materials[1].strength_factor = factor;
        let report =
            prepare_model_for_analysis(&mut model, &AnalysisSettings::default(), None).unwrap();
        let wall_notices: Vec<_> = report
            .notices
            .iter()
            .filter(|notice| notice.contains("縦筋材料"))
            .collect();
        if let Some(expected) = expected {
            assert_eq!(wall_notices.len(), 1, "{:?}", report.notices);
            assert!(wall_notices[0].starts_with(expected), "{}", wall_notices[0]);
            assert!(wall_notices[0].contains("SD490"), "{}", wall_notices[0]);
        } else {
            assert!(wall_notices.is_empty(), "{wall_notices:?}");
        }
    }
}

#[test]
fn preparation_reports_invalid_native_wall_rebar_strength() {
    use sepika_job::{prepare_model_for_analysis, AnalysisSettings};

    let mut model = rc_wall_side_column_model::input_model();
    model.materials[1].name = "SD490".into();
    model.materials[1].strength_factor = None;
    for (fy, expected) in [(490.0, vec![]), (539.0, vec!["増分解析不可"])] {
        let mut input = model.clone();
        input.materials[1].fy = Some(fy);
        let report =
            prepare_model_for_analysis(&mut input, &AnalysisSettings::default(), None).unwrap();
        let observed: Vec<_> = report
            .notices
            .iter()
            .filter(|notice| notice.contains("縦筋材料") && notice.contains("SD490"))
            .filter_map(|notice| notice.split_once(':').map(|(prefix, _)| prefix))
            .collect();
        assert_eq!(observed, expected, "{:?}", report.notices);
    }
}

const WALL_SYSTEM_KINDS: [ElementKind; 1] = [ElementKind::Beam];

fn wall_system_mass_fixture(kind: ElementKind, generated: bool) -> Model {
    let mut model = if generated {
        rc_wall_side_column_model::input_model()
    } else {
        rc_wall_side_column_model::expanded_model()
    };
    model.materials[0].young = 30_000.0;
    model.materials[0].shear = Some(12_500.0);
    for section in &mut model.sections {
        let mut shape = section.shape.clone().unwrap();
        match &mut shape {
            SectionShape::RcColumnRect { b, d, .. } | SectionShape::RcBeamRect { b, d, .. } => {
                *b = 400.0;
                *d = 400.0;
            }
            SectionShape::RcWall { thickness, .. } => *thickness = 200.0,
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
            source_i: ZoneSource::Manual,
            source_j: ZoneSource::Manual,
            face_i: Some(200.0),
            face_j: Some(200.0),
            ..Default::default()
        };
    }
    for node in &mut model.nodes {
        node.mass = None;
    }
    for story in &mut model.stories {
        story.seismic_weight = None;
        story.weight_override = None;
    }
    model.load_cases.clear();
    model.combinations.clear();
    model
}

fn local_translation_mass(matrix: &sepika_element::behavior::LocalMat, direction: usize) -> f64 {
    let slots: Vec<_> = (0..matrix.n / 6).map(|node| node * 6 + direction).collect();
    slots
        .iter()
        .flat_map(|&i| slots.iter().map(move |&j| (i, j)))
        .map(|(i, j)| matrix.get(i, j))
        .sum()
}

fn wall_mass_close(actual_t: f64, expected_t: f64) {
    assert!(
        actual_t.is_finite() && (actual_t - expected_t).abs() < 1e-10,
        "actual={actual_t:.16e} t expected={expected_t:.16e} t"
    );
}

#[test]
fn direct_wall_factory_keeps_clear_plate_mass_with_beam_and_fiber_boundaries() {
    use sepika_element::behavior::MassOption;
    let expected_plate_t = 4.5813810016672365;
    let expected_matrix_t = 10.06337536263658;
    for kind in WALL_SYSTEM_KINDS {
        for all_boundaries in [false, true] {
            let mut model = wall_system_mass_fixture(kind, false);
            model.nodes[1].coord[0] = 4000.0;
            model.nodes[3].coord[0] = 4000.0;
            if all_boundaries {
                for element in &mut model.elements[..4] {
                    element.kind = kind;
                }
            }
            for option in [MassOption::Lumped, MassOption::Consistent] {
                let mut totals_t = [0.0; 3];
                for element in &model.elements {
                    let behavior = sepika_element::factory::build_behavior(element, &model);
                    let matrix = behavior.try_mass_matrix(option).unwrap();
                    for (direction, total_t) in totals_t.iter_mut().enumerate() {
                        let mass_t = local_translation_mass(&matrix, direction);
                        if element.kind == ElementKind::Wall {
                            wall_mass_close(mass_t, expected_plate_t);
                        }
                        *total_t += mass_t;
                    }
                }
                for total_t in totals_t {
                    wall_mass_close(total_t, expected_matrix_t);
                }
            }
            let map = sepika_core::dof::DofMap::build(&model).including_restrained_node_dofs();
            let error = sepika_solver::common::assemble::assemble_global_m(
                &model,
                &map,
                MassOption::Lumped,
            )
            .unwrap_err()
            .to_string();
            assert!(
                error.contains("解析壁要素 4") && error.contains("物理壁版IDが未定義"),
                "{error}"
            );
        }
    }
}

#[test]
fn prepared_wall_system_mass_separates_plate_matrix_and_base_correction_owners() {
    use sepika_core::dof::{Dof, DofMap};
    use sepika_element::behavior::MassOption;
    let expected_plate_t = 4.5813810016672365;
    let expected_matrix_t = 10.06337536263658;
    let expected_physical_t = 10.376632183263398;
    let expected_extra_t = 0.3132568206268196;
    for kind in WALL_SYSTEM_KINDS {
        for method in [MassMethod::CorrectedLumped, MassMethod::LumpedOnly] {
            let mut model = wall_system_mass_fixture(kind, true);
            let settings = sepika_job::settings::AnalysisSettings {
                mass_method: method,
                ..Default::default()
            };
            sepika_job::prepare::prepare_model_for_analysis(&mut model, &settings, None).unwrap();
            model.validate_wall_weight_generation().unwrap();
            assert_eq!(model.mass_method, method);
            let mut node_totals_t = [0.0; 3];
            for node in &model.nodes {
                let mass = node.mass.unwrap_or([0.0; 6]);
                if !model.generated_masters.contains(&node.id) {
                    assert!(node.mass.is_none());
                    continue;
                }
                let base = node.coord[2] == 0.0;
                let expected_t = match method {
                    MassMethod::CorrectedLumped => {
                        if base {
                            expected_extra_t
                        } else {
                            0.0
                        }
                    }
                    MassMethod::LumpedOnly => {
                        expected_matrix_t / 2.0 + if base { expected_extra_t } else { 0.0 }
                    }
                };
                wall_mass_close(mass[0], expected_t);
                wall_mass_close(mass[1], expected_t);
                wall_mass_close(mass[2], 0.0);
                if base {
                    assert!(node.restraint.is_fixed(Dof::Ux));
                    assert!(node.restraint.is_fixed(Dof::Uy));
                    let active = DofMap::build(&model);
                    assert!(active.active(node.id.index() * 6).is_none());
                }
                for direction in 0..3 {
                    node_totals_t[direction] += mass[direction];
                }
            }
            let expected_node_t = if method == MassMethod::CorrectedLumped {
                expected_extra_t
            } else {
                expected_physical_t
            };
            wall_mass_close(node_totals_t[0], expected_node_t);
            wall_mass_close(node_totals_t[1], expected_node_t);
            let (expanded, index, _) = sepika_core::wall_expand::expand_wall_elements(&model);
            let walls: Vec<_> = expanded
                .elements
                .iter()
                .filter(|e| index.plate_of(e.id) == Some(WallPlateId(0)))
                .collect();
            assert_eq!(walls.len(), 1);
            assert_eq!(
                expanded.generated_wall_origins.get(&walls[0].id),
                Some(&WallPlateId(0))
            );
            let weight = expanded.wall_weight(&expanded.wall_plates[0]).unwrap();
            wall_mass_close(weight.totals.matrix_n / GRAVITY_MM_S2, expected_plate_t);
            wall_mass_close(weight.totals.physical_n / GRAVITY_MM_S2, expected_plate_t);
            let full = DofMap::build(&expanded).including_restrained_node_dofs();
            for option in [MassOption::Lumped, MassOption::Consistent] {
                let wall_matrix = sepika_element::factory::build_behavior(walls[0], &expanded)
                    .try_mass_matrix(option)
                    .unwrap();
                for direction in 0..3 {
                    wall_mass_close(
                        local_translation_mass(&wall_matrix, direction),
                        expected_plate_t,
                    );
                }
                let matrix =
                    sepika_solver::common::assemble::assemble_global_m(&expanded, &full, option)
                        .unwrap()
                        .to_dense();
                for direction in 0..3 {
                    let slots: Vec<_> = (0..expanded.nodes.len())
                        .map(|node| full.active(node * 6 + direction).unwrap() as usize)
                        .collect();
                    let total_t: f64 = slots
                        .iter()
                        .flat_map(|&i| slots.iter().map(move |&j| (i, j)))
                        .map(|(i, j)| matrix[(i, j)])
                        .sum();
                    let expected_t = if direction < 2 {
                        expected_physical_t
                    } else if method == MassMethod::CorrectedLumped {
                        expected_matrix_t
                    } else {
                        0.0
                    };
                    wall_mass_close(total_t, expected_t);
                }
            }
        }
    }
}

#[test]
fn wall_mass_rejects_inertial_torsion_gauge_and_nonlinear_time_history() {
    use sepika_element::behavior::MassOption;
    for kind in WALL_SYSTEM_KINDS {
        let mut model = wall_system_mass_fixture(kind, true);
        sepika_job::prepare::prepare_model_for_analysis(&mut model, &Default::default(), None)
            .unwrap();
        let (mut expanded, _, _) = sepika_core::wall_expand::expand_wall_elements(&model);
        for element in &mut expanded.elements[..2] {
            element.end_cond = [EndCondition::Pinned; 2];
        }
        let full = sepika_core::dof::DofMap::build(&expanded).including_restrained_node_dofs();
        let error = sepika_solver::common::assemble::assemble_global_m(
            &expanded,
            &full,
            MassOption::Consistent,
        )
        .unwrap_err()
        .to_string();
        assert!(
            error.contains("質量行列組立")
                && error.contains("部材 ID 0")
                && error.contains("壁 ID")
                && error.contains("共通ねじり回転は慣性を持つ"),
            "{error}"
        );
        let error = sepika_element::factory::ensure_wall_side_column_analysis(
            &expanded,
            Some(AnalysisKind::TimeHistory),
            "非線形時刻歴解析",
            None,
        )
        .unwrap_err();
        assert!(
            error.contains("非線形時刻歴解析")
                && error.contains("部材 ID 0")
                && error.contains("従属回転の慣性の連成は未定式化"),
            "{error}"
        );
    }
}

fn fixture(top: f64) -> Model {
    let mut model = Model {
        stories: [0.0, 3000.0, 6000.0, 9000.0]
            .into_iter()
            .enumerate()
            .map(|(i, fl)| {
                Story::new(
                    StoryId(i as u32),
                    format!("{}F", i + 1),
                    Some(fl),
                    Some(0.0),
                )
            })
            .collect(),
        ..Default::default()
    };
    for (i, coord) in [
        [0.0, 0.0, 3000.0],
        [4000.0, 0.0, 3000.0],
        [4000.0, 0.0, top],
        [0.0, 0.0, top],
        [0.0, 0.0, 0.0],
        [0.0, 0.0, 9000.0],
        [0.0, 0.0, 6000.0],
    ]
    .into_iter()
    .enumerate()
    {
        model.nodes.push(Node {
            id: NodeId(i as u32),
            coord,
            restraint: if i == 4 {
                Dof6Mask::FIXED
            } else {
                Dof6Mask::FREE
            },
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    let mut section = SectionShape::RcWall {
        thickness: 200.0,
        pwh_ratio: None,
        pwv_ratio: None,
        ps: 0.0025,
    }
    .to_section(SectionId(0), "壁".into());
    section.frame_use = Some(sepika_core::model::FrameSectionUse::Wall);
    section.material = Some(MaterialId(0));
    model.sections.push(section);
    let mut support = model.sections[0].clone();
    support.id = SectionId(1);
    support.name = "支持梁".into();
    support.frame_use = Some(FrameSectionUse::Girder);
    support.shape = None;
    support.property_basis.area = PropertyBasis::Supplied;
    support.property_basis.j = PropertyBasis::Supplied;
    support.area = 0.0;
    support.width = 0.0;
    support.depth = 0.0;
    support.thickness = None;
    model.sections.push(support);
    model.materials.push(Material {
        id: MaterialId(0),
        name: "検証γ24".into(),
        category: MaterialCategory::Concrete,
        young: 24000.0,
        poisson: 0.2,
        density: 24e-6 / GRAVITY_MM_S2,
        shear: None,
        fc: Some(24.0),
        fy: None,
        strength_factor: None,
        concrete_class: Default::default(),
    });
    for (i, [a, b]) in [[0, 1], [1, 2], [2, 3], [3, 0]].into_iter().enumerate() {
        model.elements.push(ElementData {
            id: ElemId(i as u32),
            kind: ElementKind::Beam,
            nodes: [NodeId(a), NodeId(b)].into_iter().collect(),
            section: Some(SectionId(1)),
            local_axis: LocalAxis {
                ref_vector: if a == 1 || a == 3 {
                    [1.0, 0.0, 0.0]
                } else {
                    [0.0, 0.0, 1.0]
                },
            },
            end_cond: [EndCondition::Fixed; 2],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        });
    }
    model.add_enclosed_wall_plate_from_nodes(
        &[NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
        WallPlate {
            src_wall_detailing_confirmed: false,
            src_steel_plate: None,
            id: WallPlateId(0),
            shape: WallPlateShape::Enclosed,
            section: Some(SectionId(0)),
            self_weight_shares: vec![],
            dl_support: Some(WallDlSupport::HeightMidpoint),
            opening_area: 0.0,
            opening_weight: 0.0,
            openings: vec![],
            loads: vec![],
            slit: Default::default(),
        },
    );
    model.wall_regions.push(WallRegion {
        id: WallRegionId(0),
        name: "検証構面".into(),
        boundary: vec![NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
        wall_plate_ids: vec![WallPlateId(0)],
        posts: vec![],
    });
    model
}
fn opening(x: f64, z: f64) -> WallOpening {
    WallOpening {
        width: 2000.0,
        height: 1000.0,
        offset: Some([x, z]),
    }
}
fn close(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-5, "actual {a}, expected {b}");
}
fn bands(model: &Model, expected: &[f64]) {
    let gen = generate_stories(model, None).unwrap();
    for (s, &w) in gen.stories.iter().zip(expected) {
        close(s.seismic_weight.unwrap(), w);
        close(s.dynamic_mass.unwrap().mass_equiv_weight_n, w);
        close(s.wall_weights.iter().map(|w| w.band.design_n).sum(), w);
    }
    assert_eq!(gen.stories.len(), expected.len());
}
#[test]
fn independent_opening_and_multistory_volumes() {
    let mut model = fixture(6000.0);
    bands(&model, &[0.0, 28800.0, 28800.0, 0.0]);
    model.wall_plates[0].openings = vec![opening(1000.0, 2000.0)];
    bands(&model, &[0.0, 28800.0, 19200.0, 0.0]);
    model.wall_plates[0].openings = vec![opening(1000.0, 0.0)];
    bands(&model, &[0.0, 19200.0, 28800.0, 0.0]);
    model.wall_plates[0].openings = vec![opening(1000.0, 1000.0)];
    bands(&model, &[0.0, 24000.0, 24000.0, 0.0]);
    model.wall_plates[0].openings = vec![opening(0.0, 2000.0), opening(1000.0, 2000.0)];
    bands(&model, &[0.0, 28800.0, 14400.0, 0.0]);
    close(
        model
            .wall_weight(&model.wall_plates[0])
            .unwrap()
            .totals
            .design_n,
        43200.0,
    );
    bands(&fixture(9000.0), &[0.0, 28800.0, 57600.0, 28800.0]);
}
#[test]
fn dl_selection_and_double_sync_leave_geometric_story_weight_unchanged() {
    for support in [
        WallDlSupport::LowerBeam,
        WallDlSupport::UpperBeam,
        WallDlSupport::HeightMidpoint,
    ] {
        let mut model = fixture(6000.0);
        model.wall_plates[0].openings = vec![opening(1000.0, 2000.0)];
        model.wall_plates[0].dl_support = Some(support);
        bands(&model, &[0.0, 28800.0, 19200.0, 0.0]);
        let ratio = sepika_load::wall_plate_load::dl_ratios(&model, &model.wall_plates[0]).unwrap();
        close(ratio.iter().sum(), 1.0);
        for _ in 0..2 {
            let auto = compute_gravity_auto_load_cases(&model).unwrap();
            apply_auto_load_cases(&mut model, &auto.cases);
            let dl = model
                .load_cases
                .iter()
                .find(|c| c.kind == LoadCaseKind::Dead)
                .unwrap()
                .id;
            for method in [MassMethod::LumpedOnly, MassMethod::CorrectedLumped] {
                let g = generate_stories_with_synced_self_weight(&model, &[dl], method).unwrap();
                close(g.stories[1].seismic_weight.unwrap(), 28800.0);
                close(g.stories[2].seismic_weight.unwrap(), 19200.0);
                close(
                    g.stories
                        .iter()
                        .map(|s| s.dynamic_mass.as_ref().unwrap().mass_equiv_weight_n)
                        .sum(),
                    48000.0,
                );
            }
        }
        let dl = model
            .load_cases
            .iter()
            .find(|c| c.kind == LoadCaseKind::Dead)
            .unwrap();
        let gravity =
            generate_stories_with_opts(&model, &[dl.id], false, MassMethod::LumpedOnly).unwrap();
        close(
            gravity
                .stories
                .iter()
                .map(|s| s.seismic_weight.unwrap())
                .sum(),
            48000.0,
        );
        let generated = model.clone();
        let auto = compute_gravity_auto_load_cases(&model).unwrap();
        apply_auto_load_cases(&mut model, &auto.cases);
        assert_eq!(model.load_cases, generated.load_cases);
    }
}
#[test]
fn complete_three_side_slit_overrides_dl_but_never_story_bands() {
    let mut model = fixture(6000.0);
    model.wall_plates[0].openings = vec![opening(1000.0, 2000.0)];
    model.wall_plates[0].slit.column_face = [true, true];
    model.wall_plates[0].slit.beam_face = [true, false];
    model.wall_plates[0].dl_support = Some(WallDlSupport::LowerBeam);
    bands(&model, &[0.0, 28800.0, 19200.0, 0.0]);
    let r = sepika_load::wall_plate_load::dl_ratios(&model, &model.wall_plates[0]).unwrap();
    close(r[0], 0.0);
    close(r[2], 1.0);
    let auto = compute_gravity_auto_load_cases(&model).unwrap();
    let dl = auto
        .cases
        .iter()
        .find(|c| c.kind == LoadCaseKind::Dead)
        .unwrap();
    assert!(dl.member.iter().all(|m| m.elem == ElemId(2)));
    close(
        dl.member
            .iter()
            .map(|m| match m.kind {
                MemberLoadKind::Distributed { a, b, w1, w2 } => (b - a) * (w1 + w2) / 2.0,
                MemberLoadKind::Point { p, .. } => p,
            })
            .sum(),
        48000.0,
    );
}
#[test]
fn unknown_positions_keep_totals_and_block_required_partition() {
    for kind in 0..3 {
        let mut model = fixture(6000.0);
        model.wall_plates[0].dl_support = Some(WallDlSupport::LowerBeam);
        match kind {
            0 => model.wall_plates[0].opening_area = 2e6,
            1 => {
                model.wall_plates[0].openings = vec![WallOpening {
                    width: 2000.0,
                    height: 1000.0,
                    offset: None,
                }]
            }
            _ => model.wall_plates[0].opening_weight = 5000.0,
        }
        let weight = model.wall_weight(&model.wall_plates[0]).unwrap();
        close(
            weight.totals.design_n,
            if kind < 2 { 48000.0 } else { 62600.0 },
        );
        assert!(weight.partition_issue.is_some());
        let e = generate_stories(&model, None).unwrap_err();
        assert!(e.contains("壁版 0") && e.contains("未算定"), "{e}");
        let auto = compute_gravity_auto_load_cases(&model).unwrap();
        apply_auto_load_cases(&mut model, &auto.cases);
        let dl = model.load_cases[0].id;
        assert!(
            generate_stories_with_synced_self_weight(&model, &[dl], MassMethod::LumpedOnly)
                .is_err()
        );
        assert!(generate_stories_with_opts(&model, &[dl], false, MassMethod::LumpedOnly).is_ok());
    }
}
#[test]
fn invalid_geometry_and_nonfinite_input_are_diagnostics() {
    for value in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        let mut model = fixture(6000.0);
        model.wall_plates[0].openings = vec![WallOpening {
            width: value,
            height: 1000.0,
            offset: Some([0.0, 0.0]),
        }];
        assert!(model
            .wall_weight(&model.wall_plates[0])
            .unwrap_err()
            .contains("壁版 0"));
        let mut model = fixture(6000.0);
        model.sections[0].thickness = Some(value);
        assert!(model.wall_weight(&model.wall_plates[0]).is_err());
    }
    for value in [-1.0, f64::NAN, f64::INFINITY, f64::MAX] {
        let mut model = fixture(6000.0);
        model.wall_plates[0].loads = vec![AreaLoad {
            kind: "不正仕上げ".into(),
            value,
        }];
        assert!(model.wall_weight(&model.wall_plates[0]).is_err());
    }
    let mut model = fixture(6000.0);
    model.sections[0].material = None;
    assert!(model
        .wall_weight(&model.wall_plates[0])
        .unwrap_err()
        .contains("主材料"));
    let mut model = fixture(6000.0);
    model.wall_plates[0].openings = vec![opening(3000.0, 2000.0)];
    assert!(model
        .wall_weight(&model.wall_plates[0])
        .unwrap_err()
        .contains("外側"));
    let mut model = fixture(6000.0);
    let a = model.nodes[1].coord;
    model.nodes[1].coord = model.nodes[2].coord;
    model.nodes[2].coord = a;
    assert!(model.wall_weight(&model.wall_plates[0]).is_err());
    let mut model = fixture(6000.0);
    model.wall_assignment_regions.regions.clear();
    assert!(generate_stories(&model, None).is_err());
}

#[test]
fn real_assembly_preserves_physical_wall_mass_in_both_routes_and_methods() {
    for slit in [false, true] {
        for generated in [true, false] {
            for method in [MassMethod::CorrectedLumped, MassMethod::LumpedOnly] {
                let mut model = fixture(6000.0);
                let column = SectionId(model.sections.len() as u32);
                let steel = MaterialId(model.materials.len() as u32);
                model.materials.push(Material {
                    id: steel,
                    name: "質量なしの支持鋼材".into(),
                    category: MaterialCategory::Steel,
                    young: 205000.0,
                    poisson: 0.3,
                    density: 0.0,
                    fc: None,
                    fy: Some(235.0),
                    ..model.materials[0].clone()
                });
                let mut section =
                    SectionShape::SteelRoundBar { dia: 200.0 }.to_section(column, "支持柱".into());
                section.frame_use = Some(FrameSectionUse::Column);
                section.material = Some(steel);
                model.sections.push(section);
                for index in [1, 3] {
                    model.elements[index].section = Some(column);
                }
                model.mass_method = method;
                if slit {
                    model.wall_plates[0].slit.column_face = [true, true];
                    model.wall_plates[0].slit.beam_face = [true, false];
                }
                model.wall_plates[0].openings = vec![opening(1000.0, 2000.0)];
                model.wall_plates[0].loads.push(AreaLoad {
                    kind: "仕上げ".into(),
                    value: 0.001,
                });
                if !generated {
                    model.wall_regions.clear();
                }
                let gen = generate_stories_with_opts(&model, &[], true, method).unwrap();
                for (n, story) in model.nodes.iter_mut().zip(&gen.node_story) {
                    n.story = *story;
                }
                model.nodes.extend(gen.rep_nodes);
                model.wall_weight_generation = Some(gen.wall_weight_generation);
                model.stories = gen.stories;
                model.constraints = gen.constraints;
                model.generated_masters = gen.generated_masters;
                model.damper_mass_generation = Some(gen.damper_mass_generation);
                let (expanded, index, _) = sepika_core::wall_expand::expand_wall_elements(&model);
                assert_eq!(
                    expanded
                        .elements
                        .iter()
                        .filter(|e| index.plate_of(e.id).is_some())
                        .count(),
                    usize::from(generated)
                );
                let map = sepika_core::dof::DofMap::build(&expanded);
                let matrix = sepika_solver::common::assemble::assemble_global_m(
                    &expanded,
                    &map,
                    sepika_element::behavior::MassOption::Lumped,
                )
                .unwrap()
                .to_dense();
                let ux: Vec<_> = (0..expanded.nodes.len())
                    .filter_map(|i| map.active(i * 6).map(|v| v as usize))
                    .collect();
                let total: f64 = ux
                    .iter()
                    .flat_map(|&i| ux.iter().map(move |&j| (i, j)))
                    .map(|(i, j)| matrix[(i, j)])
                    .sum();
                assert!(
                    (total * GRAVITY_MM_S2 - 58000.0).abs() < 1e-5,
                    "generated={generated} method={method:?} actual={} wall={:?}",
                    total * GRAVITY_MM_S2,
                    expanded.wall_weight(&expanded.wall_plates[0])
                );
            }
        }
    }
}

#[test]
fn asymmetric_real_faces_separate_wall_midpoint_from_floor_midpoint() {
    use sepika_core::section_shape::{BeamStirrup, RcBeamRebar, RcRectColumnRebar, RectColumnHoop};
    let mut model = fixture(6000.0);
    let mut column = SectionShape::RcColumnRect {
        b: 400.0,
        d: 400.0,
        rebar: RcRectColumnRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
            x: vec![4],
            y: vec![4],
            cover: 40.0,
            hoop: RectColumnHoop {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs_x: 2,
                legs_y: 2,
            },
        },
    }
    .to_section(SectionId(2), "支持柱".into());
    column.frame_use = Some(FrameSectionUse::Column);
    model.sections.push(column);
    for (id, depth) in [(3, 800.0), (4, 400.0)] {
        let mut section = SectionShape::RcBeamRect {
            b: 400.0,
            d: depth,
            rebar: RcBeamRebar {
                main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
                top: vec![4],
                bottom: vec![4],
                cover: 40.0,
                stirrup: BeamStirrup {
                    dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                    pitch: 100.0,
                    legs: 2,
                },
            },
        }
        .to_section(SectionId(id), format!("支持梁{depth}"));
        section.frame_use = Some(FrameSectionUse::Girder);
        model.sections.push(section);
    }
    for e in &mut model.elements {
        e.section = Some(SectionId(match e.id.0 {
            0 => 4,
            2 => 3,
            _ => 2,
        }));
    }
    let mut support_material = model.materials[0].clone();
    support_material.id = MaterialId(1);
    support_material.fc = None;
    model.materials.push(support_material);
    for section in model.sections.iter_mut().skip(2) {
        section.material = Some(MaterialId(1));
    }
    let w = model.wall_weight(&model.wall_plates[0]).unwrap();
    close(w.totals.design_n, 41472.0);
    close(w.band(3000.0, 4500.0).unwrap().design_n, 22464.0);
    close(w.band(4500.0, 6000.0).unwrap().design_n, 19008.0);
    let ratios = sepika_load::wall_plate_load::dl_ratios(&model, &model.wall_plates[0]).unwrap();
    close(ratios[0] * w.totals.design_n, 20736.0);
    close(ratios[2] * w.totals.design_n, 20736.0);
    for section in model.sections.iter_mut().skip(2) {
        section.shape = Some(match section.shape.clone().unwrap() {
            SectionShape::RcColumnRect { b, d, rebar } => SectionShape::SrcColumnRect {
                b,
                d,
                rebar,
                steel_height: 200.0,
                steel_width: 150.0,
                steel_web_thick: 8.0,
                steel_flange_thick: 10.0,
                steel_manufacture: Default::default(),
            },
            SectionShape::RcBeamRect { b, d, rebar } => SectionShape::SrcBeamRect {
                b,
                d,
                rebar,
                steel_height: 200.0,
                steel_width: 150.0,
                steel_web_thick: 8.0,
                steel_flange_thick: 10.0,
                steel_manufacture: Default::default(),
            },
            _ => unreachable!(),
        });
    }
    close(
        model
            .wall_weight(&model.wall_plates[0])
            .unwrap()
            .totals
            .design_n,
        41472.0,
    );
    model.materials[1].category = MaterialCategory::Steel;
    close(
        model
            .wall_weight(&model.wall_plates[0])
            .unwrap()
            .net_area_mm2,
        12000000.0,
    );
}
#[test]
fn wall_support_ratio_uses_geometry_until_a_nonzero_weight_needs_a_receiver() {
    let mut model = fixture(6000.0);
    let mut column = model.sections[1].clone();
    column.id = SectionId(2);
    column.name = "C".into();
    column.frame_use = Some(FrameSectionUse::Column);
    column.shape = Some(SectionShape::SteelFlatBar {
        width: 100.0,
        thick: 100.0,
    });
    let mut steel = model.materials[0].clone();
    steel.id = MaterialId(1);
    steel.name = "SN400".into();
    steel.category = MaterialCategory::Steel;
    steel.fc = None;
    steel.fy = Some(235.0);
    steel.density = 7.85e-9;
    column.material = Some(steel.id);
    model.materials.push(steel);
    model.sections.push(column);
    model.elements[0].section = Some(SectionId(2));
    model.wall_plates[0].dl_support = Some(WallDlSupport::LowerBeam);
    let weight = model.wall_plates[0].section.take();

    let ratios = sepika_load::wall_plate_load::dl_ratios(&model, &model.wall_plates[0]).unwrap();
    assert_eq!(ratios, vec![1.0, 0.0, 0.0, 0.0]);
    let zero = compute_gravity_auto_load_cases(&model).unwrap();
    assert!(zero
        .cases
        .iter()
        .flat_map(|case| &case.member)
        .all(|load| load.source != LoadSource::WallSelfWeight));

    model.wall_plates[0].section = weight;
    let before = model.clone();
    let reason = compute_gravity_auto_load_cases(&model)
        .err()
        .unwrap()
        .to_string();
    assert!(
        reason.contains("壁版 0")
            && reason.contains("Primary(ElemId(0))")
            && reason.contains("用途"),
        "{reason}"
    );
    assert!(before.eq_ignoring_dofmap(&model));
    model.elements[0].section = Some(SectionId(1));
    assert!(compute_gravity_auto_load_cases(&model).is_ok());
}

#[test]
fn rotated_trapezoid_and_arbitrary_edges_keep_independent_geometry() {
    let mut model = fixture(6000.0);
    model.nodes[2].coord[0] = 3000.0;
    model.nodes[3].coord[0] = 1000.0;
    let angle = 0.7_f64;
    for n in &mut model.nodes {
        let x = n.coord[0];
        n.coord[0] = x * angle.cos();
        n.coord[1] = x * angle.sin();
    }
    let w = model.wall_weight(&model.wall_plates[0]).unwrap();
    close(w.totals.design_n, 43200.0);
    close(w.band(3000.0, 4500.0).unwrap().design_n, 25200.0);
    close(w.band(4500.0, 6000.0).unwrap().design_n, 18000.0);
    model.wall_plates[0].dl_support = None;
    model.wall_plates[0].self_weight_shares = vec![0.75, 0.0, 0.25, 0.0];
    assert_eq!(
        sepika_load::wall_plate_load::dl_ratios(&model, &model.wall_plates[0]).unwrap(),
        vec![0.75, 0.0, 0.25, 0.0]
    );
    close(
        model
            .wall_weight(&model.wall_plates[0])
            .unwrap()
            .totals
            .design_n,
        43200.0,
    );
    model.wall_plates[0].dl_support = Some(WallDlSupport::LowerBeam);
    assert!(
        sepika_load::wall_plate_load::dl_ratios(&model, &model.wall_plates[0])
            .unwrap_err()
            .contains("同時")
    );
}

#[test]
fn rc_standard_physical_density_is_not_replaced_by_saved_density() {
    let mut model = fixture(6000.0);
    model.wall_plates[0].openings = vec![opening(1000.0, 2000.0)];
    model.materials[0].density = 1.0e-9;
    let w = model.wall_weight(&model.wall_plates[0]).unwrap();
    close(
        w.totals.design_n,
        200.0 * 10000000.0 * 1.0e-9 * GRAVITY_MM_S2,
    );
    close(w.totals.physical_n, 48000.0);
    close(w.totals.matrix_n, 48000.0);
    let (expanded, index, _) = sepika_core::wall_expand::expand_wall_elements(&model);
    let elem = expanded
        .elements
        .iter()
        .find(|e| index.plate_of(e.id).is_some())
        .unwrap();
    let behavior = sepika_element::factory::build_behavior(elem, &expanded);
    let matrix = behavior.mass_matrix(sepika_element::behavior::MassOption::Lumped);
    let total: f64 = (0..4).map(|i| matrix.get(i * 6, i * 6)).sum();
    close(total * GRAVITY_MM_S2, 48000.0);
}

#[test]
fn equal_dl_total_but_changed_opening_position_requires_fresh_story_bands() {
    let mut model = fixture(6000.0);
    model.wall_plates[0].dl_support = Some(WallDlSupport::LowerBeam);
    model.wall_plates[0].openings = vec![opening(1000.0, 2000.0)];
    assert!(model
        .validate_wall_weight_generation()
        .unwrap_err()
        .contains("未設定"));
    let gen = generate_stories(&model, None).unwrap();
    model.wall_weight_generation = Some(gen.wall_weight_generation);
    model.stories = gen.stories;
    model.validate_wall_weight_generation().unwrap();
    let before = compute_gravity_auto_load_cases(&model).unwrap().cases;
    model.wall_plates[0].openings[0].offset = Some([1000.0, 0.0]);
    let after = compute_gravity_auto_load_cases(&model).unwrap().cases;
    assert_eq!(before.len(), after.len());
    for (a, b) in before.iter().zip(&after) {
        assert_eq!(a.nodal, b.nodal);
        assert_eq!(a.member, b.member);
    }
    assert!(model
        .validate_wall_weight_generation()
        .unwrap_err()
        .contains("壁版 0"));
    let auto =
        sepika_job::auto_loads::compute_seismic_auto_load_cases(&model, &Default::default(), None);
    assert!(auto.cases.is_empty());
    assert!(auto.notices.iter().any(|m| m.contains("壁版 0")));
    let gen = generate_stories(&model, None).unwrap();
    model.stories = gen.stories;
    model.validate_wall_weight_generation().unwrap();
    model.wall_plates[0].opening_weight = 1000.0;
    model.wall_weight_generation = Some(WallWeightGenerationMode::GravityCasesOnly);
    assert!(model
        .validate_wall_weight_generation()
        .unwrap_err()
        .contains("混在"));
    let gen = generate_stories_with_opts(&model, &[], false, model.mass_method).unwrap();
    model.stories = gen.stories;
    model.validate_wall_weight_generation().unwrap();
}

#[test]
fn enclosed_secondary_beam_receives_all_dl_before_reaction_cascade() {
    for mode in [
        WallDlSupport::LowerBeam,
        WallDlSupport::UpperBeam,
        WallDlSupport::HeightMidpoint,
    ] {
        let mut model = fixture(6000.0);
        let mut steel = model.materials[0].clone();
        steel.id = MaterialId(1);
        steel.name = "SN400B".into();
        steel.category = MaterialCategory::Steel;
        steel.young = 205000.0;
        steel.poisson = 0.3;
        steel.density = 7.85e-9;
        steel.fc = None;
        steel.fy = Some(235.0);
        model.materials.push(steel);
        let mut column = SectionShape::SteelFlatBar {
            width: 400.0,
            thick: 400.0,
        }
        .to_section(SectionId(2), "鋼支持柱".into());
        column.frame_use = Some(FrameSectionUse::Column);
        column.material = Some(MaterialId(1));
        model.sections.push(column);
        for index in [1, 3] {
            model.elements[index].section = Some(SectionId(2));
        }
        model.wall_plates[0].dl_support = Some(mode);
        model.wall_plates[0].openings = vec![opening(1000.0, 2000.0)];
        model.nodes.push(Node {
            id: NodeId(7),
            coord: [4000.0, 0.0, 0.0],
            restraint: Dof6Mask::FIXED,
            mass: None,
            story: None,
            support_spring: None,
        });
        model.elements[0].nodes = vec![NodeId(4), NodeId(7)].into();
        let key = SecondaryMemberId(0);
        let mut beam = model.sections[1].clone();
        beam.id = SectionId(model.sections.len() as u32);
        beam.name = "小梁支持".into();
        beam.frame_use = Some(FrameSectionUse::Beam);
        let beam_id = beam.id;
        model.sections.push(beam);
        model.unassigned_beams.push(SecondaryMember {
            display_local_axis: None,
            id: key,
            kind: SecondaryMemberKind::Beam,
            ends: SecondaryMemberEnds::Supported([
                SecondaryMemberAnchor {
                    support: SupportMemberId::Primary(ElemId(3)),
                    position: 1.0,
                },
                SecondaryMemberAnchor {
                    support: SupportMemberId::Primary(ElemId(1)),
                    position: 0.0,
                },
            ]),
            section: Some(beam_id),
            name: "支持小梁".into(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            gravity_end_shares: None,
        });
        model.wall_assignment_regions.regions[0].boundary[0].support =
            SupportMemberId::Secondary(key);
        let ratios =
            sepika_load::wall_plate_load::dl_ratios(&model, &model.wall_plates[0]).unwrap();
        assert_eq!(ratios, vec![1.0, 0.0, 0.0, 0.0]);
        let loads = sepika_load::wall_plate_load::distribute_enclosed_wall_plates(&model).unwrap();
        let MemberLoadKind::Distributed { a, b, w1, w2 } = &loads.posts[&key].member_loads[0]
        else {
            panic!("小梁区間荷重")
        };
        close((b - a) * (w1 + w2) / 2.0, 48000.0);
        let cascade = sepika_load::cascade::solve_with_basis(
            &model,
            |_| 0.0,
            true,
            sepika_load::cascade::SelfWeightBasis::Design,
        )
        .unwrap();
        assert!(cascade.unresolved.is_empty() && cascade.cyclic.is_empty());
        for reaction in cascade.members[&key].reactions {
            close(reaction, 24000.0);
        }
        let (nodes, members) = cascade.primary_loads(&model);
        assert!(members.is_empty());
        assert_eq!(nodes.len(), 2);
        for ((node, load), expected_node) in nodes.iter().zip([NodeId(0), NodeId(1)]) {
            assert_eq!(*node, expected_node);
            close(*load, 24000.0);
        }
        close(
            nodes.iter().map(|(_, w)| w).sum::<f64>()
                + members.iter().map(|p| p.cmq.q_i + p.cmq.q_j).sum::<f64>(),
            48000.0,
        );
        let w = model.wall_weight(&model.wall_plates[0]).unwrap();
        close(w.band(3000.0, 4500.0).unwrap().design_n, 28800.0);
        close(w.band(4500.0, 6000.0).unwrap().design_n, 19200.0);
        model.unassigned_beams[0].ends = SecondaryMemberEnds::Supported([
            SecondaryMemberAnchor {
                support: SupportMemberId::Secondary(key),
                position: 0.0,
            },
            SecondaryMemberAnchor {
                support: SupportMemberId::Secondary(key),
                position: 1.0,
            },
        ]);
        assert!(compute_gravity_auto_load_cases(&model).is_err());
    }
}
#[test]
fn attached_waist_hanging_parapet_and_partial_trapezoid_use_geometry_bands() {
    for (nodes, extent, span, expected) in [
        (
            [NodeId(0), NodeId(1)],
            [1000.0, 1000.0],
            [0.25, 0.75],
            9600.0,
        ),
        (
            [NodeId(0), NodeId(1)],
            [-1000.0, -1000.0],
            [0.25, 0.75],
            9600.0,
        ),
        (
            [NodeId(3), NodeId(2)],
            [1000.0, 1000.0],
            [0.0, 1.0],
            19200.0,
        ),
        (
            [NodeId(0), NodeId(1)],
            [1000.0, 2000.0],
            [0.25, 0.75],
            14400.0,
        ),
    ] {
        let mut model = fixture(6000.0);
        model.wall_plates.clear();
        model.wall_regions.clear();
        model.wall_assignment_regions.regions.clear();
        model.wall_plates.push(WallPlate {
            src_wall_detailing_confirmed: false,
            src_steel_plate: None,
            id: WallPlateId(0),
            shape: WallPlateShape::Attached {
                anchor: RegionAnchor::Line {
                    nodes,
                    span,
                    transfer: LoadTransfer::Anchor,
                },
                extent: Some(extent),
            },
            section: Some(SectionId(0)),
            opening_area: 0.0,
            opening_weight: 0.0,
            openings: vec![],
            loads: vec![],
            slit: Default::default(),
            dl_support: None,
            self_weight_shares: vec![],
        });
        let w = model.wall_weight(&model.wall_plates[0]).unwrap();
        close(w.totals.design_n, expected);
        close(w.totals.physical_n, expected);
        close(w.totals.matrix_n, 0.0);
        let parts = w.projected_design_line_loads().unwrap();
        close(
            parts
                .iter()
                .map(|p| (p[1] - p[0]) * (p[2] + p[3]) / 2.0)
                .sum(),
            expected,
        );
        let gen = generate_stories_with_opts(&model, &[], true, MassMethod::LumpedOnly).unwrap();
        close(
            gen.stories
                .iter()
                .map(|s| s.wall_weights.iter().map(|w| w.band.design_n).sum::<f64>())
                .sum(),
            expected,
        );
        close(
            gen.rep_nodes
                .iter()
                .filter_map(|n| n.mass)
                .map(|m| m[0] * GRAVITY_MM_S2)
                .sum(),
            expected,
        );
        if extent == [1000.0, 2000.0] {
            close(w.band(3000.0, 4500.0).unwrap().design_n, 13200.0);
            close(w.band(4500.0, 6000.0).unwrap().design_n, 1200.0);
        }
    }
}

#[test]
fn generated_wall_origin_preserves_plate_identity_and_deduplicates_assignments() {
    let mut model = fixture(6000.0);
    model.wall_plates[0].openings = vec![opening(1000.0, 2000.0)];
    model.wall_regions[0].wall_plate_ids.push(WallPlateId(0));
    let duplicate = model.wall_regions[0].clone();
    model.wall_regions.push(duplicate);
    let (expanded, index, report) = sepika_core::wall_expand::expand_wall_elements(&model);
    assert_eq!(report.generated, 1);
    assert_eq!(index.len(), 1);
    let id = index.generated_elem_ids().next().unwrap();
    assert_eq!(
        expanded.generated_wall_origins.get(&id),
        Some(&WallPlateId(0))
    );
    let mut second = model.wall_plates[0].clone();
    second.id = WallPlateId(1);
    let mut section = SectionShape::RcWall {
        thickness: 100.0,
        pwh_ratio: None,
        pwv_ratio: None,
        ps: 0.0025,
    }
    .to_section(SectionId(2), model.sections[0].name.clone());
    section.frame_use = Some(sepika_core::model::FrameSectionUse::Wall);
    section.material = model.sections[0].material;
    model.sections.push(section);
    second.section = Some(SectionId(2));
    model.wall_plates.push(second);
    let mut assignment = model.wall_assignment_regions.regions[0].clone();
    assignment.id = WallPlateAssignmentRegionId(1);
    assignment.assignment = PlateAssignment::Plate(WallPlateId(1));
    model.wall_assignment_regions.regions.push(assignment);
    model.wall_regions[0].wall_plate_ids.push(WallPlateId(1));
    let (expanded, index, report) = sepika_core::wall_expand::expand_wall_elements(&model);
    assert_eq!(report.generated, 2);
    for id in index.generated_elem_ids() {
        let plate = index.plate_of(id).unwrap();
        let elem = expanded.element(id).unwrap();
        let behavior = sepika_element::factory::build_behavior(elem, &expanded);
        let matrix = behavior.mass_matrix(sepika_element::behavior::MassOption::Lumped);
        let total: f64 = (0..4).map(|i| matrix.get(i * 6, i * 6)).sum();
        close(
            total * GRAVITY_MM_S2,
            if plate == WallPlateId(0) {
                48000.0
            } else {
                24000.0
            },
        );
        let mut native = expanded.clone();
        native.generated_wall_origins.clear();
        native.wall_plates[0].opening_area = 1.0;
        native.wall_plates[0].openings.clear();
        let native_behavior = sepika_element::factory::build_behavior(elem, &native);
        let native_matrix =
            native_behavior.mass_matrix(sepika_element::behavior::MassOption::Lumped);
        let native_total: f64 = (0..4).map(|i| native_matrix.get(i * 6, i * 6)).sum();
        close(native_total, total);
    }
}

#[test]
fn native_wall_without_physical_plate_is_explicitly_unavailable_for_weight() {
    let model = fixture(6000.0);
    let (mut native, index, _) = sepika_core::wall_expand::expand_wall_elements(&model);
    let wall_id = index.generated_elem_ids().next().unwrap();
    native.generated_wall_origins.clear();
    native.wall_plates.clear();
    native.wall_regions.clear();
    let error = generate_stories(&native, None).unwrap_err();
    assert!(error.contains(&format!("解析壁要素 {}", wall_id.0)) && error.contains("変換"));
    assert!(compute_gravity_auto_load_cases(&native).is_err());
    let map = sepika_core::dof::DofMap::build(&native);
    assert!(sepika_solver::common::assemble::assemble_global_m(
        &native,
        &map,
        sepika_element::behavior::MassOption::Lumped
    )
    .is_err());
}

#[test]
fn enclosed_partial_beam_spans_and_midspan_posts_support_all_dl_modes() {
    use sepika_load::floor::{LoadShape, LoadTarget};
    let mut model = fixture(6000.0);
    // 6m梁の両端に節点、内側の4m壁の左右は梁中間に取付く間柱。
    // 壁の下端3000/上端6000。四隅にはモデル節点を作らない。
    for (id, x) in [(0, -1000.0), (1, 5000.0), (2, 5000.0), (3, -1000.0)] {
        model.nodes[id].coord[0] = x;
    }
    model.nodes[6].coord[0] = -1000.0;
    model.wall_regions[0].wall_plate_ids.clear();
    let mut post = model.sections[1].clone();
    post.id = SectionId(model.sections.len() as u32);
    post.name = "間柱断面".into();
    post.frame_use = Some(FrameSectionUse::Post);
    let post_id = post.id;
    model.sections.push(post);
    for (id, lower_t, upper_t) in [(0, 1.0 / 6.0, 5.0 / 6.0), (1, 5.0 / 6.0, 1.0 / 6.0)] {
        model.unassigned_posts.push(SecondaryMember {
            display_local_axis: None,
            id: SecondaryMemberId(id),
            kind: SecondaryMemberKind::Post,
            ends: SecondaryMemberEnds::Supported([
                SecondaryMemberAnchor {
                    support: SupportMemberId::Primary(ElemId(0)),
                    position: lower_t,
                },
                SecondaryMemberAnchor {
                    support: SupportMemberId::Primary(ElemId(2)),
                    position: upper_t,
                },
            ]),
            section: Some(post_id),
            name: "梁中間の間柱".into(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            gravity_end_shares: Some([1.0, 0.0]),
        });
    }
    let boundary = &mut model.wall_assignment_regions.regions[0].boundary;
    boundary[0].span = [1.0 / 6.0, 5.0 / 6.0];
    boundary[1].support = SupportMemberId::Secondary(SecondaryMemberId(1));
    boundary[2].span = [1.0 / 6.0, 5.0 / 6.0];
    boundary[3].support = SupportMemberId::Secondary(SecondaryMemberId(0));
    model.wall_plates[0].openings = vec![opening(1000.0, 2000.0)];
    for (mode, lower, upper) in [
        (WallDlSupport::LowerBeam, 48000.0, 0.0),
        (WallDlSupport::UpperBeam, 0.0, 48000.0),
        (WallDlSupport::HeightMidpoint, 28800.0, 19200.0),
    ] {
        let mut model = model.clone();
        model.wall_plates[0].dl_support = Some(mode);
        let p = &model.wall_plates[0];
        assert!(p.boundary_nodes(&model).is_none());
        let w = model.wall_weight(p).unwrap();
        close(w.totals.design_n, 48000.0);
        close(w.totals.physical_n, 48000.0);
        close(w.totals.matrix_n, 0.0);
        bands(&model, &[0.0, 28800.0, 19200.0, 0.0]);
        let dl = sepika_load::wall_plate_load::distribute_enclosed_wall_plates(&model).unwrap();
        let mut actual = [0.0, 0.0];
        for load in &dl.primary {
            let LoadTarget::Span { t, .. } = load.target else {
                panic!("支持梁の部分区間")
            };
            close(t[0], 1.0 / 6.0);
            close(t[1], 5.0 / 6.0);
            let LoadShape::Uniform { w } = load.shape else {
                panic!("梁区間DL")
            };
            actual[if load.elem == ElemId(0) {
                0
            } else {
                assert_eq!(load.elem, ElemId(2));
                1
            }] += w * 4000.0;
        }
        close(actual[0], lower);
        close(actual[1], upper);
        assert!(dl.posts.is_empty());
        let auto = compute_gravity_auto_load_cases(&model).unwrap();
        apply_auto_load_cases(&mut model, &auto.cases);
        let dl_id = model
            .load_cases
            .iter()
            .find(|c| c.kind == LoadCaseKind::Dead)
            .unwrap()
            .id;
        let synced =
            generate_stories_with_synced_self_weight(&model, &[dl_id], MassMethod::LumpedOnly)
                .unwrap();
        close(synced.stories[1].seismic_weight.unwrap(), 28800.0);
        close(synced.stories[2].seismic_weight.unwrap(), 19200.0);
    }
    model.wall_plates[0].dl_support = None;
    model.wall_plates[0].self_weight_shares = vec![0.0, 0.0, 0.0, 1.0];
    assert_eq!(
        sepika_load::wall_plate_load::dl_ratios(&model, &model.wall_plates[0]).unwrap(),
        vec![0.0, 0.0, 0.0, 1.0]
    );
    let dl = sepika_load::wall_plate_load::distribute_enclosed_wall_plates(&model).unwrap();
    let total: f64 = dl.posts[&SecondaryMemberId(0)]
        .member_loads
        .iter()
        .map(|l| match l {
            MemberLoadKind::Distributed { a, b, w1, w2 } => (b - a) * (w1 + w2) / 2.0,
            MemberLoadKind::Point { p, .. } => *p,
        })
        .sum();
    close(total, 48000.0);
    assert!(dl.primary.is_empty());
    assert!(compute_gravity_auto_load_cases(&model).is_ok());
    bands(&model, &[0.0, 28800.0, 19200.0, 0.0]);
    model.wall_plates[0].slit.column_face[0] = true;
    assert!(
        sepika_load::wall_plate_load::dl_ratios(&model, &model.wall_plates[0])
            .unwrap_err()
            .contains("スリット対応")
    );
    let error = match compute_gravity_auto_load_cases(&model) {
        Err(error) => error,
        Ok(_) => panic!("対応が未解決のスリットを拒否する"),
    };
    assert!(error.to_string().contains("壁版 0"));
    model.wall_plates[0].dl_support = Some(WallDlSupport::HeightMidpoint);
    model.wall_plates[0].self_weight_shares.clear();
    model.wall_plates[0].section = None;
    assert!(
        sepika_load::wall_plate_load::dl_ratios(&model, &model.wall_plates[0])
            .unwrap_err()
            .contains("スリット対応")
    );
    assert!(compute_gravity_auto_load_cases(&model).is_err());
    model.wall_plates[0].slit = Default::default();
    assert_eq!(
        sepika_load::wall_plate_load::dl_ratios(&model, &model.wall_plates[0]).unwrap(),
        vec![0.0; 4]
    );
}

#[test]
fn attached_sign_reversal_openings_use_all_components_and_union() {
    let mut model = fixture(6000.0);
    model.wall_regions.clear();
    model.wall_assignment_regions.regions.clear();
    let p = &mut model.wall_plates[0];
    p.shape = WallPlateShape::Attached {
        anchor: RegionAnchor::Line {
            nodes: [NodeId(0), NodeId(1)],
            span: [0.0, 1.0],
            transfer: LoadTransfer::Anchor,
        },
        extent: Some([-1000.0, 1000.0]),
    };
    p.dl_support = None;
    for (openings, total, below, above) in [
        (
            vec![WallOpening {
                width: 500.0,
                height: 200.0,
                offset: Some([3000.0, 1250.0]),
            }],
            9120.0,
            4800.0,
            4320.0,
        ),
        (
            vec![WallOpening {
                width: 500.0,
                height: 200.0,
                offset: Some([500.0, 550.0]),
            }],
            9120.0,
            4320.0,
            4800.0,
        ),
        (
            vec![
                WallOpening {
                    width: 500.0,
                    height: 200.0,
                    offset: Some([3000.0, 1250.0]),
                },
                WallOpening {
                    width: 500.0,
                    height: 200.0,
                    offset: Some([3250.0, 1250.0]),
                },
            ],
            8880.0,
            4800.0,
            4080.0,
        ),
        (
            vec![
                WallOpening {
                    width: 500.0,
                    height: 200.0,
                    offset: Some([3000.0, 1250.0]),
                },
                WallOpening {
                    width: 500.0,
                    height: 200.0,
                    offset: Some([500.0, 550.0]),
                },
            ],
            8640.0,
            4320.0,
            4320.0,
        ),
    ] {
        let mut model = model.clone();
        let p = &mut model.wall_plates[0];
        p.openings = openings;
        let w = model.wall_weight(&model.wall_plates[0]).unwrap();
        // 各三角形1m²、γt=4.8kN/m²。単一開口0.1m²、重複和集合0.15m²。
        close(w.totals.design_n, total);
        close(w.totals.physical_n, total);
        close(w.band(2000.0, 3000.0).unwrap().design_n, below);
        close(w.band(3000.0, 4000.0).unwrap().design_n, above);
        close(
            w.projected_design_line_loads()
                .unwrap()
                .iter()
                .map(|p| (p[1] - p[0]) * (p[2] + p[3]) / 2.0)
                .sum(),
            total,
        );
        bands(&model, &[0.0, total, 0.0, 0.0]);
        let loads = sepika_load::wall_attached::attached_wall_beam_loads(&model).unwrap();
        close(
            loads
                .iter()
                .map(|l| match (l.target, l.shape) {
                    (
                        sepika_load::floor::LoadTarget::Span { t, .. },
                        sepika_load::floor::LoadShape::Linear { w_i, w_j },
                    ) => 4000.0 * (t[1] - t[0]).abs() * (w_i + w_j) / 2.0,
                    (
                        sepika_load::floor::LoadTarget::Span { t, .. },
                        sepika_load::floor::LoadShape::Uniform { w },
                    ) => 4000.0 * (t[1] - t[0]).abs() * w,
                    _ => panic!("線アンカー投影DL"),
                })
                .sum(),
            total,
        );
    }
    for opening in [
        WallOpening {
            width: 1000.0,
            height: 100.0,
            offset: Some([1500.0, 950.0]),
        },
        WallOpening {
            width: 500.0,
            height: 200.0,
            offset: Some([3000.0, 1750.0]),
        },
    ] {
        model.wall_plates[0].openings = vec![opening];
        assert!(model
            .wall_weight(&model.wall_plates[0])
            .unwrap_err()
            .contains("外側"));
    }
}

#[test]
fn resolved_arbitrary_dl_rates_obey_slit_edges_and_mode_exclusion() {
    let mut model = fixture(6000.0);
    model.wall_plates[0].openings = vec![opening(1000.0, 2000.0)];
    model.wall_plates[0].dl_support = None;
    model.wall_plates[0].slit.beam_face = [false, true];
    model.wall_plates[0].self_weight_shares = vec![1.0, 0.0, 0.0, 0.0];
    assert_eq!(
        sepika_load::wall_plate_load::dl_ratios(&model, &model.wall_plates[0]).unwrap(),
        vec![1.0, 0.0, 0.0, 0.0]
    );
    assert!(compute_gravity_auto_load_cases(&model).is_ok());
    bands(&model, &[0.0, 28800.0, 19200.0, 0.0]);
    model.wall_plates[0].self_weight_shares = vec![0.0, 0.0, 1.0, 0.0];
    assert!(sepika_load::wall_plate_load::dl_ratios(&model, &model.wall_plates[0]).is_err());
    assert!(compute_gravity_auto_load_cases(&model).is_err());
    for mode in [
        WallDlSupport::LowerBeam,
        WallDlSupport::UpperBeam,
        WallDlSupport::HeightMidpoint,
    ] {
        model.wall_plates[0].dl_support = Some(mode);
        assert!(
            sepika_load::wall_plate_load::dl_ratios(&model, &model.wall_plates[0])
                .unwrap_err()
                .contains("同時指定")
        );
    }
}

#[test]
fn nonrectangular_slits_require_every_specified_role_but_preserve_resolved_beams() {
    let mut model = fixture(6000.0);
    model.nodes[2].coord[0] = 3500.0;
    model.nodes[3].coord[0] = 500.0;
    model.wall_plates[0].dl_support = None;
    model.wall_plates[0].self_weight_shares = vec![0.0, 1.0, 0.0, 0.0];
    let weight = model.wall_weight(&model.wall_plates[0]).unwrap();
    assert!((weight.totals.design_n - 50400.0).abs() < 1e-6);
    bands(&model, &[0.0, 27000.0, 23400.0, 0.0]);
    assert!(compute_gravity_auto_load_cases(&model).is_ok());
    let loads = sepika_load::wall_plate_load::distribute_enclosed_wall_plates(&model).unwrap();
    assert!(
        (loads
            .primary
            .iter()
            .map(|l| l.cmq.q_i + l.cmq.q_j)
            .sum::<f64>()
            - 50400.0)
            .abs()
            < 1e-6
    );
    for mode in [
        WallDlSupport::LowerBeam,
        WallDlSupport::UpperBeam,
        WallDlSupport::HeightMidpoint,
    ] {
        let mut selected = model.clone();
        selected.wall_plates[0].self_weight_shares.clear();
        selected.wall_plates[0].dl_support = Some(mode);
        assert!(compute_gravity_auto_load_cases(&selected).is_ok());
        bands(&selected, &[0.0, 27000.0, 23400.0, 0.0]);
    }
    let mut one_vertical = model.clone();
    one_vertical.nodes[3].coord[0] = 0.0;
    one_vertical.wall_plates[0].slit.column_face = [true, false];
    assert!(
        sepika_load::wall_plate_load::slit_specification_is_reflected(
            &one_vertical,
            &one_vertical.wall_plates[0]
        )
    );
    assert!(compute_gravity_auto_load_cases(&one_vertical).is_ok());
    one_vertical.wall_plates[0].slit.column_face = [true, true];
    assert!(
        !sepika_load::wall_plate_load::slit_specification_is_reflected(
            &one_vertical,
            &one_vertical.wall_plates[0]
        )
    );
    assert!(compute_gravity_auto_load_cases(&one_vertical).is_err());
    let mut rectangle = fixture(6000.0);
    rectangle.wall_plates[0].slit.column_face = [true, true];
    rectangle.wall_plates[0].slit.beam_face = [true, true];
    assert!(
        sepika_load::wall_plate_load::slit_specification_is_reflected(
            &rectangle,
            &rectangle.wall_plates[0]
        )
    );
    assert!(compute_gravity_auto_load_cases(&rectangle).is_err());
    model.wall_plates[0].slit.beam_face = [false, true];
    assert!(
        sepika_load::wall_plate_load::slit_specification_is_reflected(
            &model,
            &model.wall_plates[0]
        )
    );
    assert!(compute_gravity_auto_load_cases(&model).is_ok());
    for columns in [[true, false], [false, true], [true, true]] {
        model.wall_plates[0].slit.column_face = columns;
        assert!(
            !sepika_load::wall_plate_load::slit_specification_is_reflected(
                &model,
                &model.wall_plates[0]
            )
        );
        let error =
            sepika_load::wall_plate_load::dl_ratios(&model, &model.wall_plates[0]).unwrap_err();
        assert!(
            error.contains("壁版") && error.contains("スリット対応"),
            "{error}"
        );
        assert!(compute_gravity_auto_load_cases(&model).is_err());
    }
    model.wall_plates[0].self_weight_shares.clear();
    for mode in [
        WallDlSupport::LowerBeam,
        WallDlSupport::UpperBeam,
        WallDlSupport::HeightMidpoint,
    ] {
        model.wall_plates[0].dl_support = Some(mode);
        assert!(sepika_load::wall_plate_load::dl_ratios(&model, &model.wall_plates[0]).is_err());
        assert!(compute_gravity_auto_load_cases(&model).is_err());
    }
    model.wall_plates[0].section = None;
    assert!(sepika_load::wall_plate_load::dl_ratios(&model, &model.wall_plates[0]).is_err());
    model.wall_plates[0].slit = Default::default();
    assert_eq!(
        sepika_load::wall_plate_load::dl_ratios(&model, &model.wall_plates[0]).unwrap(),
        vec![0.0; 4]
    );
}

#[test]
fn wall_generation_outputs_are_excluded_from_input_key_and_tampering_is_refreshed() {
    use sepika_job::weight_preparation::{
        apply_generated_weights, weight_input_key, weights_are_current,
    };
    let mut model = fixture(6000.0);
    let method = MassMethod::CorrectedLumped;
    let generated = generate_stories_with_opts(&model, &[], true, method).unwrap();
    apply_generated_weights(&mut model, generated, method);
    close(
        model
            .stories
            .iter()
            .flat_map(|s| &s.wall_weights)
            .map(|w| w.band.design_n)
            .sum(),
        57600.0,
    );
    let input = weight_input_key(&model, method);
    assert!(weights_are_current(&model, method));
    model.wall_weight_generation = Some(WallWeightGenerationMode::GravityCasesOnly);
    for story in &mut model.stories {
        story.wall_weights.clear();
    }
    assert_eq!(weight_input_key(&model, method), input);
    assert!(!weights_are_current(&model, method));
    let generated = generate_stories_with_opts(&model, &[], true, method).unwrap();
    apply_generated_weights(&mut model, generated, method);
    assert_eq!(weight_input_key(&model, method), input);
    assert!(weights_are_current(&model, method));
    model.validate_wall_weight_generation().unwrap();
    let record = model.seismic_weight_generation.clone();
    let generated = generate_stories_with_opts(&model, &[], true, method).unwrap();
    apply_generated_weights(&mut model, generated, method);
    assert_eq!(model.seismic_weight_generation, record);
}

#[test]
fn steel_wall_is_rejected_by_automatic_weight_generation() {
    for attached in [false, true] {
        let mut model = fixture(6000.0);
        model.sections[0].shape = None;
        model.sections[0].property_basis.area = PropertyBasis::Supplied;
        model.materials[0].category = MaterialCategory::Steel;
        model.materials[0].fc = None;
        model.materials[0].density = 85e-6 / 9806.65;
        // 支持梁の無重量材料と壁鋼材を共有させない。
        let mut support_material = model.materials[0].clone();
        support_material.id = MaterialId(1);
        support_material.density = 0.0;
        model.materials.push(support_material);
        model.sections[1].material = Some(MaterialId(1));
        if attached {
            model.wall_plates[0].shape = WallPlateShape::Attached {
                anchor: RegionAnchor::Line {
                    nodes: [NodeId(0), NodeId(1)],
                    span: [0.0, 1.0],
                    transfer: LoadTransfer::Anchor,
                },
                extent: Some([3000.0, 3000.0]),
            };
            model.wall_plates[0].dl_support = None;
        }
        let weight = model.wall_weight(&model.wall_plates[0]).unwrap();
        close(weight.totals.physical_n, 204000.0);
        let assert_steel_wall = |error: String| {
            assert!(
                error.contains("鋼板壁版 ID 0") && error.contains("重量は荷重として入力"),
                "{error}"
            );
        };
        for error in [
            compute_gravity_auto_load_cases(&model)
                .err()
                .unwrap()
                .to_string(),
            generate_stories(&model, None).unwrap_err(),
            sepika_load::story_gen::generate_stories_with_opts(
                &model,
                &[],
                false,
                MassMethod::LumpedOnly,
            )
            .unwrap_err(),
            sepika_load::story_gen::generate_stories_with_synced_self_weight(
                &model,
                &[],
                MassMethod::LumpedOnly,
            )
            .unwrap_err(),
            sepika_load::self_weight::self_weight_case_content(&model, &Default::default())
                .unwrap_err(),
            sepika_load::slab_load::physical_self_weight_loads(&model)
                .unwrap_err()
                .to_string(),
            sepika_load::wall_plate_load::distribute_enclosed_wall_plates(&model).unwrap_err(),
            sepika_load::wall_plate_load::distribute_enclosed_wall_plates_with_basis(
                &model,
                sepika_load::cascade::SelfWeightBasis::MassEquiv,
            )
            .unwrap_err(),
        ] {
            assert_steel_wall(error);
        }
        let before = vec![1.0; model.nodes.len()];
        let mut nodes = before.clone();
        assert_steel_wall(
            sepika_load::wall_plate_load::accumulate_wall_and_secondary_dl_weight(
                &model, &mut nodes,
            )
            .unwrap_err(),
        );
        assert_eq!(nodes, before);
        assert_steel_wall(
            sepika_load::wall_plate_load::accumulate_wall_and_secondary_dl_mass_equiv(
                &model, &mut nodes,
            )
            .unwrap_err(),
        );
        assert_eq!(nodes, before);
        if attached {
            assert_steel_wall(
                sepika_load::wall_attached::attached_wall_beam_loads(&model).unwrap_err(),
            );
            let mut nodes = vec![0.0; model.nodes.len()];
            assert_steel_wall(
                sepika_load::wall_attached::accumulate_attached_wall_dl_weight(&model, &mut nodes)
                    .unwrap_err(),
            );
            assert!(nodes.iter().all(|&v| v == 0.0));
        }
    }
}
