use std::f64::consts::TAU;

use sepika_core::dof::{Dof, Dof6Mask, DofMap, DOF_PER_NODE};
use sepika_core::ids::{FloorRegionId, NodeId, StoryId};
use sepika_core::model::{
    Constraint, FloorRegion, LoadCaseKind, Model, Node, EX_CASE_NAME, EY_CASE_NAME,
};
use sepika_core::units::GRAVITY_MM_S2;
use sepika_element::behavior::MassOption;
use sepika_job::compute::{compute_linear_static, compute_lumped_mass};
use sepika_job::prepare::prepare_model_for_analysis;
use sepika_job::weight_preparation::weights_are_current;
use sepika_job::{build_lumped_mass, AnalysisSettings, JobError, LumpedMassBuildInput};
use sepika_solver::common::assemble::assemble_global_m;
use sepika_solver::dynamic::lumped_mass::{LumpedMassType, LumpedStiffnessSource, StickDim};
use sepika_solver::statics::analysis::SeismicDir;

#[allow(dead_code)]
#[path = "../../sepika-design-jp/tests/fixtures/eccentricity_model.rs"]
mod eccentricity_model;
#[path = "../../sepika-design-jp/tests/fixtures/multi_floor_torsional_cancellation_model.rs"]
mod multi_floor_model;
#[path = "../../sepika-design-jp/tests/fixtures/multi_floor_torsional_cancellation_reference.rs"]
mod multi_floor_reference;
use eccentricity_model::{column_model, TOP};
use multi_floor_model::{
    add_head_load_case, model_with_two_diaphragms, scale, HEADS, SMALL_SCALE, UNIFORM_MM, XY_MM,
};
use multi_floor_reference::uniform_displacement_reactions;

fn close(actual: f64, expected: f64, tolerance: f64) {
    assert!(
        (actual - expected).abs() <= tolerance,
        "actual={actual}, expected={expected}"
    );
}

fn add_seismic_live_weight(model: &mut Model) {
    let weight = add_head_load_case(model, "比較用重量", [[0.0; 2]; 4]);
    let case = &mut model.load_cases[weight.index()];
    case.kind = LoadCaseKind::LiveSeismic;
    for load in &mut case.nodal {
        load.values[2] = -GRAVITY_MM_S2;
    }
}

fn prepare_comparison_mass(model: &mut Model) {
    let mut mass_model = column_model(&XY_MM, 0.0, 0.0);
    add_seismic_live_weight(&mut mass_model);
    prepare_model_for_analysis(&mut mass_model, &Default::default(), None).unwrap();
    model.stories[TOP.index()].dynamic_mass = mass_model.stories[TOP.index()].dynamic_mass;
}

#[test]
fn lumped_subdivision_matches_explicit_intermediate_accelerations() {
    let mut model = model_with_two_diaphragms();
    model.constraints.remove(0);
    model.constraints[0] = Constraint::rigid_diaphragm(TOP, HEADS[0], HEADS[1..].to_vec());
    model.constraints.push(Constraint::rigid_diaphragm(
        StoryId(0),
        NodeId(0),
        vec![NodeId(2), NodeId(4), NodeId(6)],
    ));
    prepare_comparison_mass(&mut model);
    let case = add_head_load_case(&mut model, "一様並進", uniform_displacement_reactions()[0]);
    let response = compute_linear_static(model.clone(), case).unwrap();
    let solve = |dt, n: u16, input: &[f64]| {
        let cfg = AnalysisSettings {
            lumped_th_dt: dt,
            th_substeps: n.try_into().unwrap(),
            ..Default::default()
        };
        compute_lumped_mass(
            model.clone(),
            cfg,
            Some(response.clone()),
            None,
            None,
            None,
            Some(input),
        )
        .unwrap()
        .response
        .unwrap()
    };
    let actual = solve(0.02, 4, &[10., -30., 50.]);
    let expected = solve(0.005, 1, &[10., 0., -10., -20., -30., -10., 10., 30., 50.]);
    assert_eq!(actual.time.len(), 9);
    assert_eq!(actual.time[8], 0.04);
    assert_eq!(actual.time, expected.time);
    assert_eq!(actual.floor_disp, expected.floor_disp);
    assert_eq!(actual.story_peak_shear, expected.story_peak_shear);
}

#[test]
fn planar_auto_generation_rejects_nonrigid_floors_without_changing_spatial_static_response() {
    let [uniform_x, _] = uniform_displacement_reactions();
    let shear_n = uniform_x.iter().map(|load| load[0]).sum::<f64>();
    let stiffness_n_per_mm = shear_n / UNIFORM_MM;

    let base = StoryId(0);
    let mut multiple = model_with_two_diaphragms();
    multiple.constraints.push(Constraint::rigid_diaphragm(
        base,
        NodeId(0),
        vec![NodeId(2), NodeId(4), NodeId(6)],
    ));
    prepare_comparison_mass(&mut multiple);
    let case = add_head_load_case(&mut multiple, "一様並進", uniform_x);
    let small_case = add_head_load_case(
        &mut multiple,
        "一様並進（比例小荷重）",
        scale(uniform_x, SMALL_SCALE),
    );

    let mut single = multiple.clone();
    single.constraints.remove(0);
    single.constraints[0] = Constraint::rigid_diaphragm(TOP, HEADS[0], HEADS[1..].to_vec());
    let mut no_base = single.clone();
    no_base.constraints.pop().unwrap();
    let mut no_top = single.clone();
    no_top.constraints.remove(0);
    let mut missing_node = single.clone();
    missing_node.constraints[0] = Constraint::rigid_diaphragm(TOP, HEADS[0], HEADS[1..3].to_vec());
    let mut split_floor = single.clone();
    let boundary = [(100.0, 100.0), (500.0, 100.0), (500.0, 500.0)].map(|(x, y)| {
        let mut node = split_floor.nodes[HEADS[0].index()].clone();
        let id = NodeId(split_floor.nodes.len() as u32);
        node.id = id;
        node.coord = [x, y, 2500.0];
        split_floor.nodes.push(node);
        id
    });
    split_floor
        .floor_regions
        .push(FloorRegion::new(FloorRegionId(0), boundary.to_vec()));

    for model in [&single, &multiple, &no_base, &no_top] {
        for (case, factor) in [(case, 1.0), (small_case, SMALL_SCALE)] {
            let response = compute_linear_static(model.clone(), case).unwrap();
            close(
                response.story_shears.as_ref().unwrap()[0][0],
                shear_n * factor,
                1e-8,
            );
            for head in HEADS {
                close(response.disp[head.index()][0], UNIFORM_MM * factor, 1e-11);
            }
        }
    }

    let response = compute_linear_static(single.clone(), case).unwrap();
    let generated = compute_lumped_mass(
        single.clone(),
        AnalysisSettings {
            spatial_lumped_stiffness: LumpedStiffnessSource::ColumnKi,
            ..Default::default()
        },
        Some(response.clone()),
        None,
        None,
        None,
        Some(&[0.0, 10.0, 0.0]),
    )
    .unwrap();
    assert_eq!(
        generated.model.stiffness_source,
        LumpedStiffnessSource::StoryQd
    );
    let story = &generated.model.stories[0];
    close(story.mass, 4.0, 1e-10);
    close(story.skeleton.k1, stiffness_n_per_mm, 1e-6);
    close(
        generated.modal.period[0],
        TAU * (4.0 / stiffness_n_per_mm).sqrt(),
        1e-10,
    );
    let omega = (stiffness_n_per_mm / 4.0).sqrt();
    let first_step = -10.0 / (40_000.0 + 8.0 * omega + omega * omega);
    close(generated.response.unwrap().roof_disp[1], first_step, 1e-12);

    let input = |model, model_type, nonlinear| LumpedMassBuildInput {
        model_type,
        model,
        dim: StickDim::Planar,
        source: LumpedStiffnessSource::StoryQd,
        dir: SeismicDir::X,
        nonlinear,
        secant_ratio: 0.75,
        target_drift_angle: 1.0 / 200.0,
        res_x: Some(&response),
        res_y: None,
        po_x: None,
        po_y: None,
    };
    for (model, expected) in [
        (&multiple, "階 上階 に剛床が複数あります"),
        (&no_base, "階 基礎 に剛床がありません"),
        (&no_top, "階 上階 に剛床がありません"),
        (&missing_node, "階 上階 の構造節点 7 が剛床に属していません"),
        (&split_floor, "階 上階 の床領域 0 が剛床に属していません"),
    ] {
        for model_type in [
            LumpedMassType::EquivalentShear,
            LumpedMassType::EquivalentBendingShear,
        ] {
            for nonlinear in [false, true] {
                let error = build_lumped_mass(input(model, model_type, nonlinear)).unwrap_err();
                assert!(
                    matches!(&error, JobError::InvalidInput(reason) if reason.contains(expected)),
                    "{error:?}"
                );
            }
        }
    }

    let error = build_lumped_mass(LumpedMassBuildInput {
        source: LumpedStiffnessSource::ColumnKi,
        ..input(&single, LumpedMassType::EquivalentShear, false)
    })
    .unwrap_err();
    assert!(
        matches!(&error, JobError::InvalidInput(reason) if reason.contains("層 Q/δ のみ")),
        "{error:?}"
    );
}

#[test]
fn two_diaphragms_require_unique_ownership_and_explicit_user_weights() {
    let settings = sepika_job::AnalysisSettings::default();
    let mut shared_heads = model_with_two_diaphragms();
    for head in HEADS {
        shared_heads.nodes[head.index()].mass = None;
    }
    add_seismic_live_weight(&mut shared_heads);

    let mut dedicated = shared_heads.clone();
    let reps = [NodeId(8), NodeId(9)];
    let centers = [[0.0, 2_000.0], [2_000.0, 2_000.0]];
    let mut restraint = Dof6Mask::FREE;
    for dof in [Dof::Uz, Dof::Rx, Dof::Ry] {
        restraint.set_fixed(dof);
    }
    for (id, [x, y]) in reps.into_iter().zip(centers) {
        dedicated.nodes.push(Node {
            id,
            coord: [x, y, 3_000.0],
            restraint,
            mass: None,
            story: Some(TOP),
            support_spring: None,
        });
    }
    dedicated.constraints = [
        Constraint::rigid_diaphragm(TOP, reps[0], vec![HEADS[0], HEADS[2]]),
        Constraint::rigid_diaphragm(TOP, reps[1], vec![HEADS[1], HEADS[3]]),
    ]
    .to_vec();

    let mut missing = dedicated.clone();
    let mut overlapping = dedicated.clone();
    for (model, members) in [
        (&mut missing, vec![HEADS[1]]),
        (&mut overlapping, vec![HEADS[1], HEADS[2], HEADS[3]]),
    ] {
        model.constraints[1] = Constraint::rigid_diaphragm(TOP, reps[1], members);
    }
    let mut wrong_weight = dedicated.clone();
    let mut with_weights = dedicated.clone();
    for (model, weights) in [
        (&mut wrong_weight, [19_613.30, 39_226.60]),
        (&mut with_weights, [19_613.30; 2]),
    ] {
        for (constraint, input) in model.constraints.iter_mut().zip(weights) {
            let Constraint::RigidDiaphragm { weight, .. } = constraint else {
                unreachable!();
            };
            *weight = Some(input);
        }
    }
    let mut with_representative_masses = with_weights.clone();
    let rep_mass = [2.0, 2.0, 0.0, 0.0, 0.0, 8_000_000.0];
    for rep in reps {
        with_representative_masses.nodes[rep.index()].mass = Some(rep_mass);
    }
    let mut duplicate_mass = with_representative_masses.clone();
    for head in HEADS {
        duplicate_mass.nodes[head.index()].mass = Some([1.0, 1.0, 0.0, 0.0, 0.0, 0.0]);
    }

    let ownership_notice = "階 上階 の複数剛床へ重量・物理質量を一意に帰属できません";
    for (name, mut model, expected_notice, current, expected_rep_mass, nodal_mass_t) in [
        (
            "柱頭兼用",
            shared_heads,
            Some(ownership_notice),
            false,
            None,
            0.0,
        ),
        (
            "所属不足",
            missing,
            Some(ownership_notice),
            false,
            None,
            0.0,
        ),
        (
            "所属重複",
            overlapping,
            Some(ownership_notice),
            false,
            None,
            0.0,
        ),
        (
            "専用代表のみ",
            dedicated,
            Some("各剛床の有限の正の重量が必要"),
            true,
            None,
            0.0,
        ),
        (
            "過大剛床重量",
            wrong_weight,
            Some("剛床重量合計と採用した階重量が一致しません"),
            true,
            None,
            0.0,
        ),
        ("剛床重量設定", with_weights, None, true, None, 0.0),
        (
            "剛床重量・代表質量設定",
            with_representative_masses,
            None,
            true,
            Some(rep_mass),
            4.0,
        ),
        (
            "節点質量の二重入力",
            duplicate_mass,
            None,
            true,
            Some(rep_mass),
            8.0,
        ),
    ] {
        let input_floors: Vec<_> = model
            .diaphragms_of(TOP)
            .map(|floor| (floor.master, floor.slaves.to_vec(), floor.weight))
            .collect();
        let report = prepare_model_for_analysis(&mut model, &settings, None).unwrap();
        let prepared_floors: Vec<_> = model
            .diaphragms_of(TOP)
            .map(|floor| (floor.master, floor.slaves.to_vec(), floor.weight))
            .collect();
        assert_eq!(prepared_floors, input_floors, "{name}");
        if current {
            assert!(model.diaphragms_of(model.stories[0].id).count() == 1);
        }
        assert_eq!(
            weights_are_current(&model, settings.mass_method),
            current,
            "{name}"
        );
        for (axis, case_name) in [EX_CASE_NAME, EY_CASE_NAME].into_iter().enumerate() {
            let case = model.load_cases.iter().find(|case| case.name == case_name);
            if let Some(detail) = expected_notice {
                assert!(case.is_none(), "{name} {case_name}");
                assert!(
                    report.notices.iter().any(|notice| {
                        notice.starts_with(&format!("{case_name} の Ai 地震力"))
                            && notice.contains(detail)
                    }),
                    "{name}: {:?}",
                    report.notices
                );
            } else {
                assert!(report.notices.is_empty(), "{name}: {:?}", report.notices);
                let case = case.unwrap();
                assert_eq!(case.nodal.len(), 2, "{name} {case_name}");
                for rep in reps {
                    let load = case.nodal.iter().find(|load| load.node == rep).unwrap();
                    assert!(load.source.is_auto(), "{name} {case_name}");
                    for (i, value) in load.values.into_iter().enumerate() {
                        close(value, if i == axis { 3_922.66 } else { 0.0 }, 1e-8);
                    }
                }
            }
        }
        if current {
            let record = model.seismic_weight_generation.as_ref().unwrap();
            for (i, expected_n) in [0.0, 39_226.60].into_iter().enumerate() {
                let story = &model.stories[i];
                assert_eq!(record.calculated_weights[i].0, story.id, "{name}");
                close(record.calculated_weights[i].1, expected_n, 1e-8);
                close(story.seismic_weight.unwrap(), expected_n, 1e-8);
                close(
                    story.dynamic_mass.as_ref().unwrap().mass_equiv_weight_n,
                    expected_n,
                    1e-8,
                );
            }
            let top_mass = model.stories[TOP.index()].dynamic_mass.as_ref().unwrap();
            assert_eq!(top_mass.center_xy_mm, [1_000.0, 2_000.0], "{name}");
            close(top_mass.inertia_t_mm2, 20_000_000.0, 1e-7);
            for (rep, [x, y]) in reps.into_iter().zip(centers) {
                assert_eq!(model.nodes[rep.index()].coord, [x, y, 3_000.0], "{name}");
                assert_eq!(model.nodes[rep.index()].mass, expected_rep_mass, "{name}");
            }
            let dofmap = DofMap::build(&model);
            let mass = assemble_global_m(&model, &dofmap, MassOption::Lumped)
                .unwrap()
                .to_dense();
            for axis in 0..2 {
                let sum_t: f64 = HEADS
                    .into_iter()
                    .chain(reps)
                    .map(|node| {
                        let i = dofmap.active(node.index() * DOF_PER_NODE + axis).unwrap() as usize;
                        mass[(i, i)]
                    })
                    .sum();
                close(sum_t, nodal_mass_t, 1e-10);
            }
        } else {
            for story in &model.stories {
                assert!(story.seismic_weight.is_none(), "{name}");
                assert!(story.dynamic_mass.is_none(), "{name}");
            }
        }
        eprintln!("{name}: {:?}", report.notices);
    }
}
