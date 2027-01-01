#[path = "fixtures/seismic_freshness_model.rs"]
mod fixture;
use sepika_core::model::*;
use sepika_job::{
    prepare::{load_sync_hash, prepare_model},
    weight_preparation::*,
    AnalysisSettings,
};

#[test]
fn old_calculation_contract_and_unversioned_weight_keys_force_regeneration() {
    let settings = AnalysisSettings::default();
    let mut base = fixture::two_storeys_with_weightless_steel_girders();
    prepare_model(&mut base, &settings, None, true).unwrap();
    let sync = |model: &Model| load_sync_hash(model, &settings, || None);
    let initial = sync(&base);
    let current = &base.seismic_weight_generation.as_ref().unwrap().input_key;
    let mut previous = current.clone();
    previous[..4].copy_from_slice(
        &(sepika_core::result_contract::ANALYSIS_CONTRACT_VERSION - 1).to_le_bytes(),
    );
    for legacy in [current[4..].to_vec(), previous] {
        let mut model = base.clone();
        model.seismic_weight_generation.as_mut().unwrap().input_key = legacy;
        assert!(!weights_are_current(&model, settings.mass_method));
        assert_ne!(sync(&model), initial);
        model.stories[1].seismic_weight = Some(999.);
        let output = weight_output_key(&model);
        model.seismic_weight_generation.as_mut().unwrap().output_key = output;
        assert!(!weights_are_current(&model, settings.mass_method));
        prepare_model(&mut model, &settings, None, false).unwrap();
        assert!(weights_are_current(&model, settings.mass_method));
        assert_eq!(
            model.stories[1].seismic_weight,
            base.stories[1].seismic_weight
        );
        assert_eq!(sync(&model), initial);
    }

    base.seismic_weight_generation
        .as_mut()
        .unwrap()
        .output_key
        .clear();
    assert!(!weights_are_current(&base, settings.mass_method));
    assert_ne!(sync(&base), initial);
    prepare_model(&mut base, &settings, None, false).unwrap();
    assert!(weights_are_current(&base, settings.mass_method));
    assert_eq!(sync(&base), initial);
}

#[test]
fn common_preparation_matches_independent_two_storeys_and_preserves_user_settings() {
    let mut model = fixture::two_storeys_with_manual_floor_weight();
    let settings = AnalysisSettings::default();
    prepare_model(&mut model, &settings, None, true).unwrap();
    assert!(weights_are_current(&model, settings.mass_method));
    let weights: Vec<_> = model.layers().iter().map(|l| l.weight.unwrap()).collect();
    assert!(
        weights
            .iter()
            .all(|weight| (*weight - 100000.0).abs() < 1e-8),
        "{weights:?}"
    );
    for (name, axis) in [(EX_CASE_NAME, 0), (EY_CASE_NAME, 1)] {
        let case = model.load_cases.iter().find(|c| c.name == name).unwrap();
        let forces: Vec<_> = case.nodal.iter().map(|l| l.values[axis]).collect();
        assert!((forces[0] - 12686.2915010152).abs() < 1e-8);
        assert!((forces[1] - 27313.7084989848).abs() < 1e-8);
        assert!((forces.iter().sum::<f64>() - 40000.0).abs() < 1e-8);
    }
    let key = weight_input_key(&model, settings.mass_method);
    let output = weight_output_key(&model);
    let record = model.seismic_weight_generation.clone();
    model.stories[1].name = "任意階名".into();
    model.materials[0].name = "表示名称".into();
    assert_eq!(weight_input_key(&model, settings.mass_method), key);
    prepare_model(&mut model, &settings, None, false).unwrap();
    assert_eq!(weight_output_key(&model), output);
    assert_eq!(model.seismic_weight_generation, record);
    model.materials[0].density = 2.6e-9;
    prepare_model(&mut model, &settings, None, false).unwrap();
    for (layer, expected) in model
        .layers()
        .iter()
        .zip(fixture::expected_weights(2.6e-9, 0.0, 0.0))
    {
        assert!((layer.weight.unwrap() - expected).abs() < 1e-8);
    }
    model.stories[1].weight_override = Some(150000.0);
    let elevation = model.stories[1].elevation;
    prepare_model(&mut model, &settings, None, false).unwrap();
    assert_eq!(model.stories[1].seismic_weight, Some(150000.0));
    assert_eq!(model.stories[1].name, "任意階名");
    assert_eq!(model.stories[1].elevation, elevation);
    assert_ne!(
        model
            .seismic_weight_generation
            .as_ref()
            .unwrap()
            .calculated_weights[1]
            .1,
        150000.0
    );
    model.stories[1].seismic_weight = Some(1.0);
    assert!(!weights_are_current(&model, settings.mass_method));
    prepare_model(&mut model, &settings, None, false).unwrap();
    assert_eq!(model.stories[1].seismic_weight, Some(150000.0));
}

#[test]
fn input_key_excludes_generated_outputs_and_retains_manual_mass_and_section_floor() {
    let mut model = fixture::two_storeys_with_weightless_steel_girders();
    let settings = AnalysisSettings::default();
    prepare_model(&mut model, &settings, None, true).unwrap();
    let key = weight_input_key(&model, settings.mass_method);
    model.stories[1].seismic_weight = Some(123.0);
    model.stories[1].dynamic_mass = None;
    let master = model.generated_masters[0];
    model.nodes[master.index()].mass = Some([987.0; 6]);
    model.nodes[master.index()].coord[0] += 50.0;
    assert_eq!(weight_input_key(&model, settings.mass_method), key);
    assert!(!weights_are_current(&model, settings.mass_method));
    model.nodes[2].mass = Some([10.0; 6]);
    assert_ne!(weight_input_key(&model, settings.mass_method), key);
    let key = weight_input_key(&model, settings.mass_method);
    model.sections[0].floor = Some("材料解決階".into());
    assert_ne!(weight_input_key(&model, settings.mass_method), key);
}

#[test]
fn 架構に接続のない旧代表の入力質量を消さずに準備を止める() {
    let mut model = fixture::two_storeys_with_weightless_steel_girders();
    let settings = AnalysisSettings::default();
    prepare_model(&mut model, &settings, None, true).unwrap();
    let master = model.generated_masters[0];
    model.generated_masters.retain(|id| *id != master);
    model.nodes[master.index()].mass = Some([42.0; 6]);
    let constraint = model
        .constraints
        .iter_mut()
        .find(|c| {
            matches!(c,
        Constraint::RigidDiaphragm { master: id, .. } if *id == master)
        })
        .unwrap();
    if let Constraint::RigidDiaphragm {
        ci_override,
        weight,
        ..
    } = constraint
    {
        *ci_override = Some(0.3);
        *weight = Some(100000.0);
    }
    model.materials[0].density = 2.6e-9;
    let error = prepare_model(&mut model, &settings, None, false)
        .err()
        .expect("旧代表の質量を消さない");
    assert!(error.to_string().contains("旧代表節点"), "{error}");
    assert_eq!(model.nodes[master.index()].mass, Some([42.0; 6]));
    assert!(model.constraints.iter().any(|c| matches!(c,
        Constraint::RigidDiaphragm { master: id, ci_override: Some(0.3), weight: Some(100000.0), .. } if *id == master)));
}

#[test]
fn invalid_seismic_weights_clear_both_auto_directions_without_rejecting_independent_dl() {
    for invalid in [-1.0, 0.0, f64::NAN, f64::INFINITY] {
        let mut model = fixture::two_storeys_with_weightless_steel_girders();
        let settings = AnalysisSettings::default();
        prepare_model(&mut model, &settings, None, true).unwrap();
        let ex = model
            .load_cases
            .iter()
            .find(|case| case.name == EX_CASE_NAME)
            .unwrap()
            .id;
        let manual = NodalLoad::manual(sepika_core::ids::NodeId(2), [1.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
        let dl = model
            .load_cases
            .iter()
            .find(|case| case.name == DL_CASE_NAME)
            .unwrap()
            .id;
        model.load_cases[dl.index()].nodal.push(manual.clone());
        model.stories[1].weight_override = Some(invalid);
        let report = prepare_model(&mut model, &settings, None, false).unwrap();
        assert!(
            report.notices.iter().any(|notice| notice.contains("重量")),
            "{:?}",
            report.notices
        );
        for name in [EX_CASE_NAME, EY_CASE_NAME] {
            let case = model
                .load_cases
                .iter()
                .find(|case| case.name == name)
                .unwrap();
            assert!(sepika_job::compute::missing_seismic_horizontal_load(case));
        }
        assert!(model.load_cases[dl.index()].nodal.contains(&manual));
        assert!(sepika_job::compute::compute_linear_static(model.clone(), ex).is_err());
        assert!(sepika_job::compute::compute_linear_static(model, dl).is_ok());
    }
}

#[test]
fn multiple_diaphragms_with_ambiguous_ownership_reject_both_directions() {
    let mut model = fixture::two_storeys_with_weightless_steel_girders();
    let settings = AnalysisSettings::default();
    prepare_model(&mut model, &settings, None, true).unwrap();
    let mut duplicate = model
        .constraints
        .iter()
        .find(|constraint| {
            matches!(constraint,
        Constraint::RigidDiaphragm { story, .. } if story.0 == 1)
        })
        .unwrap()
        .clone();
    if let Constraint::RigidDiaphragm { ci_override, .. } = &mut duplicate {
        *ci_override = Some(0.3);
    }
    model.constraints.push(duplicate);
    let report = prepare_model(&mut model, &settings, None, false).unwrap();
    assert!(
        report
            .notices
            .iter()
            .any(|notice| notice.contains("一意に帰属できません")),
        "{:?}",
        report.notices
    );
    let error = sepika_job::compute::compute_eigen(model.clone(), 1).unwrap_err();
    assert!(error
        .to_string()
        .contains("物理質量が現在入力と一致しません"));
    let wave = sepika_solver::dynamic::timehistory::GroundMotion {
        dt: 0.01,
        accel_x: vec![0.0; 2],
        accel_y: None,
    };
    let error =
        sepika_job::compute::compute_time_history(model.clone(), settings, wave).unwrap_err();
    assert!(error
        .to_string()
        .contains("物理質量が現在入力と一致しません"));
    let dl = model
        .load_cases
        .iter()
        .find(|case| case.name == DL_CASE_NAME)
        .unwrap()
        .id;
    assert!(sepika_job::compute::compute_linear_static(model.clone(), dl).is_ok());
    for name in [EX_CASE_NAME, EY_CASE_NAME] {
        assert!(sepika_job::compute::missing_seismic_horizontal_load(
            model
                .load_cases
                .iter()
                .find(|case| case.name == name)
                .unwrap()
        ));
    }
}

#[test]
fn legacy_saved_automatic_floor_includes_added_geometry_and_keeps_stable_generation() {
    let mut model = fixture::two_storeys_with_manual_floor_weight();
    let settings = AnalysisSettings::default();
    prepare_model(&mut model, &settings, None, true).unwrap();
    model.seismic_weight_generation = None;
    let mut node = model.nodes[2].clone();
    node.id = sepika_core::ids::NodeId(model.nodes.len() as u32);
    node.coord[1] = 2000.0;
    let added = node.id;
    model.nodes.push(node);
    let mut beam = model.elements[4].clone();
    beam.id = sepika_core::ids::ElemId(model.elements.len() as u32);
    beam.nodes = [sepika_core::ids::NodeId(2), added].into_iter().collect();
    model.elements.push(beam);
    prepare_model(&mut model, &settings, None, false).unwrap();
    assert!(model
        .diaphragms_of(sepika_core::ids::StoryId(1))
        .any(|d| d.slaves.contains(&added)));
    assert!(weights_are_current(&model, settings.mass_method));
    let record = model.seismic_weight_generation.clone();
    prepare_model(&mut model, &settings, None, false).unwrap();
    assert_eq!(model.seismic_weight_generation, record);
}

#[test]
fn generated_master_restraints_follow_released_structure_and_preserve_user_edits() {
    use sepika_core::dof::{Dof, Dof6Mask};
    let mut model = fixture::two_storeys_with_manual_floor_weight();
    let settings = AnalysisSettings::default();
    for node in &mut model.nodes[2..6] {
        node.restraint.set_fixed(Dof::Uy);
    }
    prepare_model(&mut model, &settings, None, true).unwrap();
    let upper = model.generated_masters[2];
    assert!(model.nodes[upper.index()].restraint.is_fixed(Dof::Uy));
    for node in &mut model.nodes[2..6] {
        node.restraint = Dof6Mask::FREE;
    }
    prepare_model(&mut model, &settings, None, false).unwrap();
    assert!(!model.nodes[upper.index()].restraint.is_fixed(Dof::Uy));
    let ey = model
        .load_cases
        .iter()
        .find(|case| case.name == EY_CASE_NAME)
        .unwrap();
    assert!((ey.nodal.iter().map(|load| load.values[1]).sum::<f64>() - 40000.0).abs() < 1e-8);
    let result = sepika_job::compute::compute_linear_static(model.clone(), ey.id).unwrap();
    assert!(result.disp.iter().flatten().any(|value| value.abs() > 1e-8));
    let record = model.seismic_weight_generation.clone();
    prepare_model(&mut model, &settings, None, false).unwrap();
    assert_eq!(model.seismic_weight_generation, record);

    model.nodes[upper.index()].restraint.set_fixed(Dof::Uy);
    let manual_key = weight_input_key(&model, settings.mass_method);
    model.materials[0].density = 2.6e-9;
    prepare_model(&mut model, &settings, None, false).unwrap();
    assert!(model.generated_masters.contains(&upper));
    assert!(model.nodes[upper.index()].restraint.is_fixed(Dof::Uy));
    assert_ne!(weight_input_key(&model, settings.mass_method), manual_key);
    assert!(!model.is_automatic_seismic_master_restraint(upper));
    let ey = model
        .load_cases
        .iter()
        .find(|case| case.name == EY_CASE_NAME)
        .unwrap()
        .id;
    assert!(
        sepika_job::compute::compute_linear_static(model.clone(), ey)
            .unwrap_err()
            .to_string()
            .contains("水平拘束")
    );
    let record = model.seismic_weight_generation.clone();
    prepare_model(&mut model, &settings, None, false).unwrap();
    assert_eq!(model.seismic_weight_generation, record);
}

#[test]
fn edited_generated_diaphragm_weight_and_ci_survive_density_refresh() {
    use sepika_core::dof::{Dof, Dof6Mask};

    for ci in [Some(0.3), None] {
        let mut model = fixture::two_storeys_with_manual_floor_weight();
        for node in &mut model.nodes[2..6] {
            node.restraint.set_fixed(Dof::Uy);
        }
        let settings = AnalysisSettings::default();
        prepare_model(&mut model, &settings, None, true).unwrap();
        let upper = model.generated_masters[2];
        assert!(model.nodes[upper.index()].restraint.is_fixed(Dof::Uy));
        let key = weight_input_key(&model, settings.mass_method);
        let manual_weight = if ci.is_some() { 100000.0 } else { 100100.0 };
        let constraint = model
            .constraints
            .iter_mut()
            .find(|constraint| {
                matches!(constraint,
            Constraint::RigidDiaphragm {master, ..} if *master == upper)
            })
            .unwrap();
        if let Constraint::RigidDiaphragm {
            weight,
            ci_override,
            ..
        } = constraint
        {
            *weight = Some(manual_weight);
            *ci_override = ci;
        }
        assert_ne!(weight_input_key(&model, settings.mass_method), key);
        for node in &mut model.nodes[2..6] {
            node.restraint = Dof6Mask::FREE;
        }
        model.materials[0].density = 2.6e-9;
        let report = prepare_model(&mut model, &settings, None, false).unwrap();
        assert!(model.generated_masters.contains(&upper));
        assert!(!model.nodes[upper.index()].restraint.is_fixed(Dof::Uy));
        assert!(model.is_automatic_seismic_master_restraint(upper));
        assert!(model
            .constraints
            .iter()
            .any(|constraint| matches!(constraint,
            Constraint::RigidDiaphragm {master, weight: Some(weight), ci_override, ..}
            if *master == upper && *weight == manual_weight && *ci_override == ci)));
        let expected = fixture::expected_weights(2.6e-9, 0.0, 0.0);
        for (layer, expected) in model.layers().iter().zip(expected) {
            assert!((layer.weight.unwrap() - expected).abs() < 1e-8);
        }
        if ci.is_some() {
            assert!(
                report
                    .notices
                    .iter()
                    .any(|notice| notice.contains("Ci 直接指定")),
                "{:?}",
                report.notices
            );
            for name in [EX_CASE_NAME, EY_CASE_NAME] {
                let case = model
                    .load_cases
                    .iter()
                    .find(|case| case.name == name)
                    .unwrap();
                assert!(sepika_job::compute::missing_seismic_horizontal_load(case));
            }
            let dl = model
                .load_cases
                .iter()
                .find(|case| case.name == DL_CASE_NAME)
                .unwrap()
                .id;
            sepika_job::compute::compute_linear_static(model.clone(), dl).unwrap();
        } else {
            assert!(
                !report
                    .notices
                    .iter()
                    .any(|notice| notice.contains("Ai 地震力")),
                "{:?}",
                report.notices
            );
            let total = 0.2 * expected.iter().sum::<f64>();
            for (name, axis) in [(EX_CASE_NAME, 0), (EY_CASE_NAME, 1)] {
                let case = model
                    .load_cases
                    .iter()
                    .find(|case| case.name == name)
                    .unwrap();
                assert!(
                    (case.nodal.iter().map(|load| load.values[axis]).sum::<f64>() - total).abs()
                        < 1e-8
                );
            }
        }
        let record = model.seismic_weight_generation.clone();
        prepare_model(&mut model, &settings, None, false).unwrap();
        assert_eq!(model.seismic_weight_generation, record);
    }
}

#[test]
fn added_and_inserted_storeys_reserve_existing_masters_and_keep_independent_resultants() {
    use sepika_core::dof::Dof;
    use sepika_core::ids::{ElemId, NodeId, StoryId};
    use std::collections::HashSet;
    for inserted in [false, true] {
        let mut model = fixture::two_storeys_with_manual_floor_weight();
        let settings = AnalysisSettings {
            soil: sepika_load::ai::SoilClass::III,
            ..Default::default()
        };
        prepare_model(&mut model, &settings, None, true).unwrap();
        for story in &mut model.stories {
            story.weight_override = Some(100000.0);
        }
        let original_masters = model.generated_masters.clone();
        let upper = original_masters[2];
        model.nodes[upper.index()].restraint.set_fixed(Dof::Rz);
        for constraint in &mut model.constraints {
            if let Constraint::RigidDiaphragm { master, weight, .. } = constraint {
                if *master == upper {
                    *weight = Some(100100.0);
                }
            }
        }
        let original: Vec<_> = original_masters
            .iter()
            .map(|id| {
                (
                    *id,
                    model.nodes[id.index()].coord,
                    model.nodes[id.index()].restraint,
                )
            })
            .collect();
        let first = model.nodes.len() as u32;
        let elevation = if inserted { 18750.0 } else { 37500.0 };
        for (offset, template) in [4usize, 5].into_iter().enumerate() {
            let mut node = model.nodes[template].clone();
            node.id = NodeId(first + offset as u32);
            node.coord[2] = elevation;
            node.story = None;
            model.nodes.push(node);
        }
        for (template, bottom, top) in [(2usize, 4u32, first), (3, 5, first + 1)] {
            let mut element = model.elements[template].clone();
            element.id = ElemId(model.elements.len() as u32);
            if inserted {
                model.elements[template].nodes =
                    [NodeId(bottom - 2), NodeId(top)].into_iter().collect();
                element.nodes = [NodeId(top), NodeId(bottom)].into_iter().collect();
            } else {
                element.nodes = [NodeId(bottom), NodeId(top)].into_iter().collect();
            }
            model.elements.push(element);
        }
        let mut beam = model.elements[5].clone();
        beam.id = ElemId(model.elements.len() as u32);
        beam.nodes = [NodeId(first), NodeId(first + 1)].into_iter().collect();
        model.elements.push(beam);
        let mut story = model.stories[2].clone();
        story.id = StoryId(3);
        story.name = "追加階".into();
        story.elevation = Some(elevation);
        story.node_ids.clear();
        story.seismic_weight = None;
        story.dynamic_mass = None;
        story.weight_override = Some(100000.0);
        if inserted {
            model.stories[2].id = StoryId(3);
            for constraint in &mut model.constraints {
                if let Constraint::RigidDiaphragm { story, .. } = constraint {
                    if *story == StoryId(2) {
                        *story = StoryId(3);
                    }
                }
            }
            story.id = StoryId(2);
            model.stories.insert(2, story);
        } else {
            model.stories.push(story);
        }
        let report = prepare_model(&mut model, &settings, None, false).unwrap();
        assert_eq!(
            model.generated_masters.len(),
            4,
            "inserted={inserted} notices={:?}",
            report.notices
        );
        assert_eq!(
            model.generated_masters.iter().collect::<HashSet<_>>().len(),
            4
        );
        for (id, coord, restraint) in original {
            for (actual, expected) in model.nodes[id.index()].coord.iter().zip(coord) {
                assert!((actual - expected).abs() < 1e-9);
            }
            assert_eq!(model.nodes[id.index()].restraint, restraint);
            let diaphragm = model
                .constraints
                .iter()
                .find(|c| matches!(c, Constraint::RigidDiaphragm { master, .. } if *master == id))
                .unwrap();
            if let Constraint::RigidDiaphragm { story, .. } = diaphragm {
                assert_eq!(model.stories[story.index()].sl_mm(), Some(coord[2]));
            }
        }
        assert!(model.constraints.iter().any(|c| matches!(c, Constraint::RigidDiaphragm {master, weight:Some(weight), ci_override:None, ..} if *master==upper && *weight==100100.0)));
        assert_eq!(
            model
                .layers()
                .iter()
                .map(|layer| layer.weight.unwrap())
                .sum::<f64>(),
            300000.0
        );
        for (name, axis) in [(EX_CASE_NAME, 0), (EY_CASE_NAME, 1)] {
            let case = model.load_cases.iter().find(|c| c.name == name).unwrap();
            assert!(
                (case.nodal.iter().map(|load| load.values[axis]).sum::<f64>() - 60000.0).abs()
                    < 1e-8,
                "{inserted} {name}: {:?}",
                case.nodal
            );
            sepika_job::compute::compute_linear_static(model.clone(), case.id).unwrap();
        }
        let record = model.seismic_weight_generation.clone();
        prepare_model(&mut model, &settings, None, false).unwrap();
        assert_eq!(model.seismic_weight_generation, record);
    }
}
use sepika_core::ids::{NodeId, StoryId};
use sepika_solver::statics::analysis::seismic_layer_resultants;

fn 解除検証架構(右端重量_n: f64, 部分解除: bool) -> Model {
    let mut m = fixture::two_storeys_with_manual_floor_weight();
    m.stories.truncate(2);
    m.nodes.truncate(4);
    m.elements.truncate(2);
    m.load_cases[0].nodal.truncate(2);
    // RC柱 300×300×12500 mm の柱頭側自重は各 13,238.9775 N。
    m.load_cases[0].nodal[0].values[2] = -(500000. - 右端重量_n - 13238.9775);
    m.load_cases[0].nodal[1].values[2] = -(右端重量_n - 13238.9775);
    m.story_plans.push(StoryPlan {
        story: StoryId(1),
        levels: vec![],
        groups: Some(if 部分解除 {
            vec![FloorGroup {
                nodes: vec![NodeId(2)],
                weight_n: None,
            }]
        } else {
            vec![]
        }),
    });
    m
}

fn 配分確認(m: &Model, left: NodeId, forces_n: [f64; 2], x_m: f64, moment_kn_m: f64) {
    assert_eq!(m.stories[1].node_ids, [NodeId(2), NodeId(3)]);
    for (name, axis) in [(EX_CASE_NAME, 0), (EY_CASE_NAME, 1)] {
        let case = m.load_cases.iter().find(|case| case.name == name).unwrap();
        assert_eq!(case.nodal.len(), 2, "{case:?}");
        for (id, want) in [left, NodeId(3)].into_iter().zip(forces_n) {
            let actual = case
                .nodal
                .iter()
                .find(|load| load.node == id)
                .unwrap()
                .values[axis];
            assert!((actual - want).abs() < 1e-6, "{name} {id:?} {actual}");
        }
        let r = seismic_layer_resultants(m, case)[0]
            .resultant
            .clone()
            .unwrap();
        assert!((r.total_force_kn - 100.).abs() < 1e-8);
        assert!((r.transverse_coordinate_m - if axis == 1 { x_m } else { 0. }).abs() < 1e-8);
        assert!((r.signed_moment_kn_m - if axis == 1 { moment_kn_m } else { 0. }).abs() < 1e-8);
    }
}

#[test]
fn 同一剛床の重複指定でも解除節点への配分と代表質量を保つ() {
    let mut m = 解除検証架構(100000., true);
    m.story_plans[0].groups.as_mut().unwrap()[0]
        .nodes
        .push(NodeId(2));
    prepare_model(&mut m, &Default::default(), None, true).unwrap();
    let floor = m.diaphragms_of(StoryId(1)).next().unwrap();
    assert_eq!(floor.slaves, [NodeId(2)]);
    配分確認(&m, floor.master, [80000., 20000.], 1.2, 120.);
    let mass_t = m.nodes[floor.master.index()].mass.unwrap()[0];
    assert!((mass_t * 9806.65 - 386761.0225).abs() < 1e-6);
}

#[test]
fn 部分解除で代表節点と解除節点に八対二で載荷し質量を重複させない() {
    use sepika_core::dof::{Dof, DofMap};
    use sepika_element::behavior::MassOption;
    use sepika_solver::common::assemble::assemble_global_m;
    for mass_method in [MassMethod::LumpedOnly, MassMethod::CorrectedLumped] {
        let mut m = 解除検証架構(100000., true);
        let settings = AnalysisSettings {
            mass_method,
            ..Default::default()
        };
        prepare_model(&mut m, &settings, None, true).unwrap();
        let d = m.diaphragms_of(StoryId(1)).next().unwrap();
        let master = d.master;
        assert_eq!(m.nodes[master.index()].coord, [0., 0., 12500.]);
        assert!((d.weight.unwrap() - 400000.).abs() < 1e-6);
        配分確認(&m, master, [80000., 20000.], 1.2, 120.);
        let map = DofMap::build(&m);
        let matrix = assemble_global_m(&m, &map, MassOption::Consistent)
            .unwrap()
            .to_dense();
        let (left_n, right_n) = match mass_method {
            // Fc24 の物理質量は RC 24 kN/m³。柱頭分は各 13,500 N 相当。
            MassMethod::LumpedOnly => (400261.0225, 100261.0225),
            MassMethod::CorrectedLumped => (386761.0225, 86761.0225),
        };
        for dof in [Dof::Ux, Dof::Uy] {
            let i = map.active(master.index() * 6 + dof as usize).unwrap() as usize;
            let j = map.active(3 * 6 + dof as usize).unwrap() as usize;
            assert!(
                (matrix[(i, i)] * 9806.65 - left_n).abs() < 1e-6,
                "{mass_method:?} {} {:?} {:?}",
                matrix[(i, i)] * 9806.65,
                m.nodes[master.index()].mass,
                m.seismic_weight_generation.as_ref().unwrap().released_nodes
            );
            let mut reference = m.clone();
            reference
                .seismic_weight_generation
                .as_mut()
                .unwrap()
                .released_nodes
                .clear();
            assert!(!weights_are_current(&reference, mass_method));
            let base = assemble_global_m(&reference, &map, MassOption::Consistent)
                .unwrap()
                .to_dense();
            assert!(((matrix[(j, j)] - base[(j, j)]) * 9806.65 - right_n).abs() < 1e-6);
        }
        assert!(m.nodes[3].mass.is_none());
        let output = weight_output_key(&m);
        prepare_model(&mut m, &settings, None, false).unwrap();
        assert_eq!(output, weight_output_key(&m));
        m.story_plans.clear();
        prepare_model(&mut m, &settings, None, false).unwrap();
        assert!(m
            .seismic_weight_generation
            .as_ref()
            .unwrap()
            .released_nodes
            .is_empty());
        assert!((m.nodes[master.index()].coord[0] - 1200.).abs() < 1e-7);
    }
}

#[test]
fn 剛床なしは水平質量未入力時のみ地震用重量で配分する() {
    let mut m = 解除検証架構(125000., false);
    let settings = AnalysisSettings::default();
    prepare_model(&mut m, &settings, None, true).unwrap();
    配分確認(&m, NodeId(2), [75000., 25000.], 1.5, 150.);
    assert!(m.nodes[2..4].iter().all(|n| n.mass.is_none()));
    m.nodes[2].mass = Some([1., 1., 0., 0., 0., 0.]);
    m.nodes[3].mass = Some([4., 4., 0., 0., 0., 0.]);
    prepare_model(&mut m, &settings, None, false).unwrap();
    配分確認(&m, NodeId(2), [20000., 80000.], 4.8, 480.);
}

#[test]
fn 解除した階の手入力総重量に内訳が足りなければ停止する() {
    for partial in [false, true] {
        let mut m = 解除検証架構(100000., partial);
        m.stories[1].weight_override = Some(600000.);
        let error = prepare_model(&mut m, &AnalysisSettings::default(), None, true)
            .err()
            .unwrap();
        assert!(error.to_string().contains("一致しません"), "{error}");
    }
}
