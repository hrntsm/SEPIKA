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
fn 柱頭と専用代表のどちらからでも剛床ごとに専用代表を再生成する() {
    use sepika_solver::statics::analysis::seismic_layer_resultants;
    for dedicated in [false, true] {
        let mut model = two_floors(dedicated);
        let original_nodes = model.nodes.clone();
        let mut masters = Vec::new();
        for (weights, notice) in [
            ([None; 2], Some("各剛床の有限の正の重量が必要")),
            (
                [Some(19_613.30), Some(39_226.60)],
                Some("剛床重量合計と採用した階重量が一致しません"),
            ),
            ([Some(19_613.30); 2], None),
        ] {
            set_floor_weights(&mut model, weights);
            let report = prepare_model_for_analysis(&mut model, &Default::default(), None).unwrap();
            assert!(weights_are_current(&model, model.mass_method));
            assert_eq!(&model.nodes[..original_nodes.len()], &original_nodes);
            assert_eq!(model.nodes.len(), original_nodes.len() + 3);
            let floors: Vec<_> = model.diaphragms_of(TOP).collect();
            assert_eq!(floors.len(), 2);
            if masters.is_empty() {
                masters.extend(floors.iter().map(|d| d.master));
            }
            for (i, d) in floors.iter().enumerate() {
                assert_eq!(d.master, masters[i]);
                assert!(model.generated_masters.contains(&d.master));
                assert!(d.slaves.contains(&HEADS[i]) && d.slaves.contains(&HEADS[i + 2]));
                assert_eq!(d.weight, weights[i]);
                let rep = &model.nodes[d.master.index()];
                assert_eq!(rep.coord, [[0., 2000., 3000.], [2000., 2000., 3000.]][i]);
                assert_eq!(rep.mass, Some([2., 2., 0., 0., 0., 8_000_000.]));
                assert_mass(&model, d.master, [2., 8_000_000., 0., 0.]);
            }
            let record = model.seismic_weight_generation.as_ref().unwrap();
            close(record.calculated_weights[1].1, 39_226.60, 1e-8);
            let top = &model.stories[TOP.index()];
            close(top.seismic_weight.unwrap(), 39_226.60, 1e-8);
            let mass = top.dynamic_mass.unwrap();
            close(mass.mass_equiv_weight_n, 39_226.60, 1e-8);
            assert_eq!(mass.center_xy_mm, [1000., 2000.]);
            close(mass.inertia_t_mm2, 20_000_000., 1e-7);
            for (axis, case_name) in [EX_CASE_NAME, EY_CASE_NAME].into_iter().enumerate() {
                let case = model.load_cases.iter().find(|c| c.name == case_name);
                if let Some(reason) = notice {
                    assert!(case.is_none());
                    assert!(
                        report.notices.iter().any(|n| n.starts_with(case_name)
                            && n.contains("上階")
                            && n.contains(reason)
                            && !n.contains("基礎")),
                        "{:?}",
                        report.notices
                    );
                    continue;
                }
                let case = case.unwrap();
                assert_eq!(case.nodal.len(), 2);
                for id in &masters {
                    let load = case.nodal.iter().find(|l| l.node == *id).unwrap();
                    assert!(load.source.is_auto());
                    for (j, value) in load.values.into_iter().enumerate() {
                        close(value, if j == axis { 3922.66 } else { 0. }, 1e-8);
                    }
                }
                let r = seismic_layer_resultants(&model, case)[0]
                    .resultant
                    .clone()
                    .unwrap();
                close(r.total_force_kn, 7.84532, 1e-8);
                close(r.signed_moment_kn_m, [-15.69064, 7.84532][axis], 1e-8);
            }
        }
    }
}

fn two_floors(dedicated: bool) -> Model {
    let mut model = model_with_two_diaphragms();
    for id in HEADS {
        model.nodes[id.index()].mass = None;
    }
    add_seismic_live_weight(&mut model);
    if dedicated {
        for (i, id) in [NodeId(8), NodeId(9)].into_iter().enumerate() {
            model.nodes.push(Node {
                id,
                coord: [1500., 500., 3000.],
                restraint: Dof6Mask::FREE,
                mass: None,
                story: Some(TOP),
                support_spring: None,
            });
            model.constraints[i] =
                Constraint::rigid_diaphragm(TOP, id, vec![HEADS[i], HEADS[i + 2]]);
        }
    }
    model
}

fn set_floor_weights(model: &mut Model, weights: [Option<f64>; 2]) {
    let mut values = weights.into_iter();
    for c in &mut model.constraints {
        if let Constraint::RigidDiaphragm {
            story: TOP, weight, ..
        } = c
        {
            *weight = values.next().unwrap();
        }
    }
    assert!(values.next().is_none());
}

fn assert_mass(model: &Model, master: NodeId, [mt, inertia, ux_rz, uy_rz]: [f64; 4]) {
    use sepika_solver::common::constraint::Reducer;
    let map = DofMap::build(model);
    let reducer = Reducer::build(model, &map);
    let matrix = reducer
        .reduce_k(&assemble_global_m(model, &map, MassOption::Lumped).unwrap())
        .to_dense();
    let [x, y, rz] = [Dof::Ux, Dof::Uy, Dof::Rz].map(|d| {
        let free = map
            .active(master.index() * DOF_PER_NODE + d as usize)
            .unwrap() as usize;
        (0..reducer.n_indep)
            .find(|&i| reducer.free_dof_of(i) == Some(free))
            .unwrap()
    });
    for (i, j, expected) in [
        (x, x, mt),
        (y, y, mt),
        (rz, rz, inertia),
        (x, rz, ux_rz),
        (y, rz, uy_rz),
    ] {
        close(matrix[(i, j)], expected, 1e-7);
        close(matrix[(j, i)], expected, 1e-7);
    }
}

#[test]
fn 所属の不足と別剛床との重複は階と節点を示し同一床内の重複は一度だけ数える() {
    for (members, id, reason) in [
        (vec![HEADS[1]], "N7", "不足"),
        (vec![HEADS[0], HEADS[3]], "N1", "重複"),
        (vec![HEADS[2], HEADS[3]], "N5", "重複"),
    ] {
        let mut model = two_floors(false);
        model.constraints[1] = Constraint::rigid_diaphragm(TOP, HEADS[1], members);
        let error = prepare_model_for_analysis(&mut model, &Default::default(), None)
            .err()
            .expect("所属が決まらない")
            .to_string();
        for text in ["上階", "剛床", id, reason] {
            assert!(error.contains(text), "{error}");
        }
    }
    let mut model = two_floors(false);
    model.constraints[0] =
        Constraint::rigid_diaphragm(TOP, HEADS[0], vec![HEADS[0], HEADS[2], HEADS[2]]);
    set_floor_weights(&mut model, [Some(19_613.30); 2]);
    prepare_model_for_analysis(&mut model, &Default::default(), None).unwrap();
    let d = model.diaphragms_of(TOP).next().unwrap();
    assert_eq!(d.slaves, [HEADS[0], HEADS[2]]);
    assert_mass(&model, d.master, [2., 8_000_000., 0., 0.]);
}

#[test]
fn 追加荷重で剛床ごとに重心を更新し保存再準備でも累積しない() {
    let mut model = two_floors(false);
    set_floor_weights(&mut model, [Some(19_613.30); 2]);
    prepare_model_for_analysis(&mut model, &Default::default(), None).unwrap();
    let first = model.diaphragms_of(TOP).next().unwrap().master;
    let count = model.nodes.len();
    let load = add_head_load_case(&mut model, "追加重量", [[0.; 2]; 4]);
    let case = &mut model.load_cases[load.index()];
    case.kind = LoadCaseKind::LiveSeismic;
    case.nodal[0].values[2] = -39_226.60;
    set_floor_weights(&mut model, [Some(58_839.90), Some(19_613.30)]);
    for _ in 0..2 {
        prepare_model_for_analysis(&mut model, &Default::default(), None).unwrap();
        assert_eq!(model.nodes.len(), count);
        assert_eq!(model.diaphragms_of(TOP).count(), 2);
        assert_eq!(model.diaphragms_of(TOP).next().unwrap().master, first);
        close(model.nodes[first.index()].coord[1], 666.666666666667, 1e-8);
        close(
            model.stories[1].dynamic_mass.unwrap().mass_equiv_weight_n,
            78_453.2,
            1e-8,
        );
        assert_mass(&model, first, [6., 13_333_333.333333334, 0., 0.]);
        let bytes = rmp_serde::to_vec_named(&model).unwrap();
        model = rmp_serde::from_slice(&bytes).unwrap();
        assert!(weights_are_current(&model, model.mass_method));
        model
            .seismic_weight_generation
            .as_mut()
            .unwrap()
            .input_key
            .clear();
    }
}

#[test]
fn 利用者剛床が一つでも床面の未所属を暗黙に集計しない() {
    let mut model = two_floors(false);
    model.constraints.truncate(1);
    let error = prepare_model_for_analysis(&mut model, &Default::default(), None)
        .err()
        .expect("柱頭 B・D が未所属")
        .to_string();
    for text in ["上階", "剛床", "N3", "不足"] {
        assert!(error.contains(text), "{error}");
    }
}

#[test]
fn 旧代表の面内拘束を維持できないときは準備を停止する() {
    let mut fixed = two_floors(false);
    fixed.nodes[1].restraint.set_fixed(Dof::Ux);
    let mut link = two_floors(false);
    let mut dofs = Dof6Mask::FREE;
    dofs.set_fixed(Dof::Ux);
    link.constraints.push(Constraint::RigidLink {
        master: NodeId(0),
        slaves: vec![HEADS[0]],
        dofs,
    });
    let mut mpc = two_floors(false);
    mpc.constraints.push(Constraint::Mpc {
        master: HEADS[0],
        terms: vec![(NodeId(0), Dof::Ux, 1.)],
    });
    for (mut model, reason) in [(fixed, "固定支持"), (link, "剛体連結"), (mpc, "MPC")] {
        let original = model.constraints.clone();
        let error = prepare_model_for_analysis(&mut model, &Default::default(), None)
            .err()
            .expect("旧代表の拘束を保持できない")
            .to_string();
        for text in ["上階", "剛床 1", "N1", "Ux", reason] {
            assert!(error.contains(text), "{error}");
        }
        assert_eq!(model.constraints, original);
    }
}

#[test]
fn 固定した柱脚と面外の拘束は専用代表の生成後も維持する() {
    let mut model = two_floors(false);
    model.constraints.push(Constraint::rigid_diaphragm(
        StoryId(0),
        NodeId(0),
        vec![NodeId(2), NodeId(4), NodeId(6)],
    ));
    model.nodes[1].restraint.set_free(Dof::Uz);
    let mpc = Constraint::Mpc {
        master: HEADS[0],
        terms: vec![(NodeId(0), Dof::Uz, 1.)],
    };
    model.constraints.push(mpc.clone());
    let mut pinned = model.clone();
    for i in [0, 2, 4, 6] {
        pinned.nodes[i].restraint.set_free(Dof::Rz);
    }
    let error = prepare_model_for_analysis(&mut pinned, &Default::default(), None)
        .err()
        .expect("柱脚の回転が連動しなくなる")
        .to_string();
    for text in ["基礎", "N0", "Rz"] {
        assert!(error.contains(text), "{error}");
    }
    prepare_model_for_analysis(&mut model, &Default::default(), None).unwrap();
    let d = model.diaphragms_of(StoryId(0)).next().unwrap();
    assert!(model.generated_masters.contains(&d.master));
    assert_eq!(model.nodes[d.master.index()].restraint, Dof6Mask::FIXED);
    assert!(d.slaves.contains(&NodeId(0)));
    assert_eq!(model.nodes[0].restraint, Dof6Mask::FIXED);
    assert!(model.constraints.contains(&mpc));
    model.nodes[2].restraint.set_free(Dof::Ux);
    let error = prepare_model_for_analysis(&mut model, &Default::default(), None)
        .err()
        .expect("旧代表の固定を保持できない")
        .to_string();
    for text in ["基礎", "N0", "Ux", "固定支持"] {
        assert!(error.contains(text), "{error}");
    }
}

#[test]
fn 保存後に旧代表の拘束や接続が変化した場合も再検査する() {
    let mut model = two_floors(false);
    model.nodes[1].mass = Some([1., 1., 0., 0., 0., 0.]);
    prepare_model_for_analysis(&mut model, &Default::default(), None).unwrap();
    let bytes = rmp_serde::to_vec_named(&model).unwrap();
    let mut mpc: Model = rmp_serde::from_slice(&bytes).unwrap();
    mpc.constraints.push(Constraint::Mpc {
        master: HEADS[0],
        terms: vec![(NodeId(0), Dof::Ux, 1.)],
    });
    let mut detached: Model = rmp_serde::from_slice(&bytes).unwrap();
    detached.elements.remove(0);
    for element in &mut detached.elements {
        element.id.0 -= 1;
    }
    for (mut changed, expected) in [(mpc, "MPC"), (detached, "架構に接続していない")] {
        let error = prepare_model_for_analysis(&mut changed, &Default::default(), None)
            .err()
            .expect("再準備でも旧代表の入力を保持できない")
            .to_string();
        for text in ["上階", "剛床 1", "N1", expected] {
            assert!(error.contains(text), "{error}");
        }
        assert_eq!(changed.nodes[1].mass, model.nodes[1].mass);
    }
}

#[test]
fn 未接続の旧代表が面内拘束の従属側なら初回も再準備も停止する() {
    let mut mask = Dof6Mask::FREE;
    mask.set_fixed(Dof::Ux);
    let old = NodeId(8);
    for prepared in [false, true] {
        let mut original = two_floors(true);
        if prepared {
            prepare_model_for_analysis(&mut original, &Default::default(), None).unwrap();
        }
        let mut link = original.clone();
        link.constraints.push(Constraint::RigidLink {
            master: NodeId(0),
            slaves: vec![old],
            dofs: mask,
        });
        let mut mpc = original.clone();
        mpc.constraints.push(Constraint::Mpc {
            master: old,
            terms: vec![(NodeId(0), Dof::Ux, 1.)],
        });
        for n in [HEADS[0], HEADS[2]] {
            original.nodes[n.index()].restraint = Dof6Mask::PINNED;
        }
        for (mut model, reason) in [(link, "剛体連結"), (mpc, "MPC"), (original, "Rz")] {
            let error = prepare_model_for_analysis(&mut model, &Default::default(), None)
                .err()
                .expect("旧代表を介する拘束を保持できない")
                .to_string();
            for text in ["上階", "剛床 1", "N8", reason] {
                assert!(error.contains(text), "{error}");
            }
        }
    }
}

#[test]
fn 集中重量は構造節点に加算し生成代表と未接続の旧代表では停止する() {
    use sepika_core::model::{WeightAssignment, WeightScope, WeightValue};
    let mut model = two_floors(true);
    let add_weight = |m: &mut Model, id| {
        m.weight_settings.assignments.push(WeightAssignment {
            scope: WeightScope::Node(id),
            name: "機器".into(),
            value: WeightValue::Point { weight_n: 39_226.6 },
        });
    };
    let raw = model.clone();
    prepare_model_for_analysis(&mut model, &Default::default(), None).unwrap();
    let master = model.diaphragms_of(TOP).next().unwrap().master;
    for (mut invalid, id) in [
        (raw, NodeId(8)),
        (model.clone(), NodeId(8)),
        (model.clone(), master),
    ] {
        add_weight(&mut invalid, id);
        let error = prepare_model_for_analysis(&mut invalid, &Default::default(), None)
            .err()
            .expect("構造節点への指定が必要")
            .to_string();
        assert!(
            error.contains("集中重量")
                && error.contains("構造節点")
                && error.contains(&format!("N{}", id.0)),
            "{error}"
        );
    }
    add_weight(&mut model, HEADS[0]);
    set_floor_weights(&mut model, [Some(58_839.90), Some(19_613.30)]);
    prepare_model_for_analysis(&mut model, &Default::default(), None).unwrap();
    let top = &model.stories[TOP.index()];
    close(top.seismic_weight.unwrap(), 78_453.2, 1e-8);
    close(
        top.dynamic_mass.unwrap().mass_equiv_weight_n,
        78_453.2,
        1e-8,
    );
    close(model.nodes[master.index()].coord[1], 666.666666666667, 1e-8);
    assert_mass(&model, master, [6., 13_333_333.333333334, 0., 0.]);
}

#[test]
fn 生成代表への直接入力を再準備で消失させない() {
    let mut model = two_floors(false);
    prepare_model_for_analysis(&mut model, &Default::default(), None).unwrap();
    let master = model.diaphragms_of(TOP).next().unwrap().master;
    let mut load_model = model.clone();
    let mut element_model = model.clone();
    load_model.load_cases[0].nodal[0].node = master;
    element_model.elements[0].nodes[1] = master;
    model.constraints.push(Constraint::RigidLink {
        master,
        slaves: vec![HEADS[1]],
        dofs: Dof6Mask::FIXED,
    });
    for mut invalid in [load_model, element_model, model] {
        let initial = invalid.clone();
        let error = prepare_model_for_analysis(&mut invalid, &Default::default(), None)
            .err()
            .expect("生成代表を直接参照")
            .to_string();
        assert!(error.contains("剛床代表節点"), "{error}");
        assert_eq!(invalid.nodes, initial.nodes);
        assert_eq!(invalid.constraints, initial.constraints);
        assert_eq!(invalid.load_cases[0].nodal, initial.load_cases[0].nodal);
    }
}

#[test]
fn 柱頭の手入力質量は自動生成の質量と別に元の位置で一度だけ効く() {
    let mut model = two_floors(false);
    model.nodes[1].mass = Some([4., 4., 0., 0., 0., 0.]);
    model.nodes[1].support_spring = Some([100., 0., 0., 0., 0., 0.]);
    let head = model.nodes[1].clone();
    prepare_model_for_analysis(&mut model, &Default::default(), None).unwrap();
    assert_eq!(model.nodes[1], head);
    let d = model.diaphragms_of(TOP).next().unwrap();
    assert_mass(&model, d.master, [6., 24_000_000., 8000., 0.]);
}

#[test]
fn 補正質点の重心と地震用重量の重心が異なるときの並進回転連成() {
    let mut model = two_floors(false);
    model.constraints.truncate(1);
    model.constraints[0] = Constraint::rigid_diaphragm(TOP, HEADS[0], HEADS[1..].to_vec());
    model.materials[0].density = 7.85e-9;
    let case = &mut model.load_cases[0];
    case.nodal.truncate(1);
    case.nodal[0].values[2] = -471.;
    prepare_model_for_analysis(&mut model, &Default::default(), None).unwrap();
    let master = model.diaphragms_of(TOP).next().unwrap().master;
    let rep = &model.nodes[master.index()];
    // 各柱頭の設計自重235.5 N、Aのみ471 N追加。補正質点は追加分だけ。
    close(rep.coord[0], 666.666666666667, 1e-8);
    close(rep.coord[1], 1333.333333333333, 1e-8);
    let map = DofMap::build(&model);
    let matrix = assemble_global_m(&model, &map, MassOption::Lumped)
        .unwrap()
        .to_dense();
    let [x, y, rz] = [Dof::Ux, Dof::Uy, Dof::Rz]
        .map(|d| map.active(master.index() * 6 + d as usize).unwrap() as usize);
    close(matrix[(x, x)], 0.04802863363126, 1e-10);
    close(matrix[(rz, rz)], 106730.29695835648, 1e-7);
    for (axis, expected) in [(x, 64.0381781750139), (y, -32.01908908750695)] {
        close(matrix[(axis, rz)], expected, 1e-8);
        close(matrix[(rz, axis)], expected, 1e-8);
    }
    model
        .seismic_weight_generation
        .as_mut()
        .unwrap()
        .master_coupling_t_mm
        .clear();
    assert!(!weights_are_current(&model, model.mass_method));
}
