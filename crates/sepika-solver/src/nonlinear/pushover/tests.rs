use super::*;
use crate::common::constraint::Reducer;
use sepika_core::dof::{Dof6Mask, DofMap};
use sepika_core::ids::{ElemId, MaterialId, NodeId, SectionId, StoryId};
use sepika_core::model::{
    Constraint, ElementData, ElementKind, EndCondition, ForceRegime, LocalAxis, Material,
    MaterialCategory, Node, Section, Story,
};
use sepika_core::section_shape::SectionShape;
use std::collections::BTreeMap;

#[path = "../../../tests/support/pushover_column_model.rs"]
mod pushover_column_model;
pub(super) use pushover_column_model::single_column_model;
use pushover_column_model::{base_story, rc_hinge_model};

#[test]
fn steel_fiber_yield_is_recorded_at_the_loaded_end_only() {
    let mut model = single_column_model(235., 80_000.);
    let mut section = SectionShape::SteelPipe {
        outer_dia: 100.,
        thick: 8.,
    }
    .to_section(SectionId(0), "鋼管".into());
    section.material = Some(MaterialId(0));
    section.frame_use = Some(sepika_core::model::FrameSectionUse::Column);
    model.materials[0].name = "STK400".into();
    model.sections[0] = section;
    model.elements[0].force_regime = ForceRegime::Fiber;
    let dofs = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofs);
    let r = pushover_analysis_recording::<crate::mechanics::Mechanics>(
        &model,
        &dofs,
        &reducer,
        SeismicDir::X,
        100,
        PushoverTarget::from_max_disp(140.),
        &model.combinations[0].terms,
        DuctilityMethod::WeightedAverageJm,
    )
    .unwrap();
    let first = r.hinges.first().unwrap();
    let history = r.confirmed_history.as_ref().unwrap();
    assert!(r.hinges.iter().all(|h| h.pos == 0.));
    assert_eq!(first.ductility, 1.);
    let k = first.step as usize;
    let j = |n: usize| {
        history[n].steel_fibers[0].1[0]
            .jm
            .into_iter()
            .fold(0., f64::max)
    };
    assert!(j(k - 1) < 1. && j(k) >= 1.);
    assert!(history[k].steel_fibers[0].1[0].jn.abs() < 1e-6);
}

#[test]
fn test_pushover_single_column_forms_hinge() {
    let model = single_column_model(235.0, 80_000.0);
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);

    let result = pushover_analysis::<crate::mechanics::Mechanics>(
        &model,
        &dofmap,
        &reducer,
        SeismicDir::X,
        20,
        0.0,
        &model.combinations[0].terms,
    )
    .expect("pushover should run end-to-end");

    assert!(
        !result.capacity_curve.is_empty(),
        "capacity curve should have at least one converged step"
    );
    let last = result.capacity_curve.last().unwrap();
    assert!(
        last.roof_disp > 0.0,
        "roof displacement should be positive: {}",
        last.roof_disp
    );
    assert!(
        !result.hinges.is_empty(),
        "at least one hinge should form in the column under lateral push"
    );

    assert_eq!(
        result.steps.len(),
        result.capacity_curve.len(),
        "steps should have one entry per capacity_curve point"
    );
    for s in &result.steps {
        assert_eq!(
            s.story_drifts.len(),
            model.layer_count(),
            "story_drifts length should match number of stories"
        );
    }

    assert_ne!(
        result.termination,
        crate::nonlinear::pushover::PushoverTermination::Unknown,
        "終了理由が記録されるべき: {:?}",
        result.termination
    );

    assert_eq!(
        result.member_response.len(),
        model.elements.len(),
        "member_response should have one entry per element"
    );
    let col = result
        .member_response
        .iter()
        .find(|r| r.elem == model.elements[0].id)
        .expect("column member response");
    assert!(
        col.m_strong > 0.0 && col.shear_strong > 0.0 && col.rp > 0.0,
        "column terminal response should be nonzero: Mz={}, Vy={}, Rp={}",
        col.m_strong,
        col.shear_strong,
        col.rp
    );

    // 片持ち柱の独立期待剛性は3EI/L³≈189.8 N/mm。
    let first = result.capacity_curve.first().unwrap();
    assert!(first.roof_disp > 0.0 && first.base_shear > 0.0);
    let k = first.base_shear / first.roof_disp;
    assert!(
        (150.0..=230.0).contains(&k),
        "first-step stiffness base_shear/roof_disp={k} should be ~3EI/L^3≈189.8"
    );
    for c in &result.capacity_curve {
        assert!(
            result.qu >= c.base_shear - 1e-6,
            "qu {} must be >= {}",
            result.qu,
            c.base_shear
        );
    }
    assert!(result.qu > 0.0);
}

#[test]
fn public_pushover_keeps_transverse_gravity_in_final_physical_member_response() {
    use sepika_core::model::{MemberLoad, MemberLoadKind};
    let kind = ElementKind::Beam;
    let mut model = single_column_model(1e10, 1000.0);
    model.elements[0].kind = kind;
    model.load_cases[0].member.push(MemberLoad::manual(
        ElemId(0),
        [0.0, 1.0, 0.0],
        MemberLoadKind::Distributed {
            a: 0.0,
            b: 3000.0,
            w1: 1.0,
            w2: 1.0,
        },
    ));
    let map = DofMap::build(&model);
    let reducer = Reducer::build(&model, &map);
    let result = pushover_analysis::<crate::mechanics::Mechanics>(
        &model,
        &map,
        &reducer,
        SeismicDir::X,
        2,
        0.0,
        &model.combinations[0].terms,
    )
    .unwrap();
    assert_eq!(result.steps[0].load_factor, 0.0);
    let response = &result.member_response[0];
    assert!(
        (response.m_weak - 4.5e6).abs() < 1e-5,
        "{kind:?}: {response:?}"
    );
    assert!(
        (response.shear_weak - 3000.0).abs() < 1e-7,
        "{kind:?}: {response:?}"
    );
}

#[test]
fn rc_column_records_signed_gravity_shear_and_variable_axial_force_for_the_same_run() {
    use sepika_core::model::{MemberLoad, MemberLoadKind, NodalLoad};
    let (mut model, ..) = rc_hinge_model();
    model.stories[1].seismic_weight = Some(30_000.0);
    model.nodes[1].story = Some(StoryId(1));
    model.elements[0].rigid_zone.face_i = Some(0.0);
    model.elements[0].rigid_zone.face_j = Some(0.0);
    model.load_cases[0].nodal.push(NodalLoad::manual(
        NodeId(1),
        [-3_000.0, 0.0, -25_000.0, 0.0, 0.0, 0.0],
    ));
    model.load_cases[0].member.push(MemberLoad::manual(
        ElemId(0),
        [0.0, 0.0, -1.0],
        MemberLoadKind::Distributed {
            a: 0.0,
            b: 3000.0,
            w1: 1.0,
            w2: 1.0,
        },
    ));
    let run = |model: &Model| {
        let map = DofMap::build(model);
        let reducer = Reducer::build(model, &map);
        pushover_analysis::<crate::mechanics::Mechanics>(
            model,
            &map,
            &reducer,
            SeismicDir::X,
            4,
            0.0,
            &model.combinations[0].terms,
        )
        .unwrap()
    };
    let column_actions = |response: &story_response::ConfirmedStepResponse| {
        response.members[0].rc_column_actions.unwrap()
    };
    let run_without_horizontal_member_load = run(&model);
    let history = run_without_horizontal_member_load
        .confirmed_history
        .as_ref()
        .unwrap();
    assert_eq!(run_without_horizontal_member_load.steps[0].load_factor, 0.0);
    let gravity = column_actions(&history[0]);
    let accepted = column_actions(history.last().unwrap());
    assert_eq!(gravity.face_positions_mm, [0.0, 3000.0]);
    assert_eq!(accepted.face_positions_mm, gravity.face_positions_mm);
    for (actual, expected) in gravity.axial_range_n.into_iter().zip([25_000.0, 28_000.0]) {
        assert!((actual - expected).abs() < 0.01, "{gravity:?}");
    }
    assert!(
        (history[0].members[0].rc_column_table_shear_n.unwrap()[0].unwrap() - 3000.0).abs() < 0.01,
        "{gravity:?}"
    );
    assert!(
        (accepted.path_min_axial_n.unwrap() - 25_000.0).abs() < 0.01,
        "{accepted:?}"
    );
    assert!(
        history.last().unwrap().members[0]
            .rc_column_table_shear_n
            .unwrap()[0]
            .unwrap()
            < 0.0,
        "{accepted:?}"
    );
    assert!((accepted.path_max_axial_n.unwrap() - 28_000.0).abs() < 0.01);
    let gravity_record = &history[0];
    let compression_n = gravity_record.members[0]
        .rc_column_table_compression_n
        .unwrap();
    assert!((compression_n - 28_000.0).abs() < 0.01);
    let (_, profile) = &gravity_record.rc_column_force_profiles[0];
    assert_eq!(profile.intervals.len(), 1);
    let [start_n, slope_n, curvature_n] = profile.intervals[0].coefficients_n[0];
    assert!((start_n + 28_000.0).abs() < 0.01);
    assert!((slope_n - 3_000.0).abs() < 0.01);
    assert_eq!(curvature_n, 0.0);

    for (a, p) in [(1000.0, -20.0), (2000.0, 20.0)] {
        model.load_cases[0].member.push(MemberLoad::manual(
            ElemId(0),
            [1.0, 0.0, 0.0],
            MemberLoadKind::Point { a, p },
        ));
    }
    let with_horizontal_member_load = run(&model);
    let history = with_horizontal_member_load.confirmed_history.unwrap();
    let gravity = column_actions(&history[0]);
    let [in_plane, transverse] = history[0].members[0].rc_column_table_shear_n.unwrap();
    assert!(in_plane.is_none(), "{gravity:?}");
    assert!(transverse.unwrap().abs() < 1e-7, "{gravity:?}");
    assert!(
        (gravity.max_shear_n[0] - 3000.0).abs() < 0.01,
        "{gravity:?}"
    );
    let (_, profile) = &history[0].rc_column_force_profiles[0];
    assert_eq!(
        profile
            .intervals
            .iter()
            .map(|part| part.range_mm)
            .collect::<Vec<_>>(),
        [[0.0, 1000.0], [1000.0, 2000.0], [2000.0, 3000.0]]
    );
    let q_at_starts: Vec<_> = profile
        .intervals
        .iter()
        .map(|part| part.coefficients_n[1][0])
        .collect();
    assert!(((q_at_starts[0] - q_at_starts[1]).abs() - 20.0).abs() < 0.01);
    assert!((q_at_starts[0] - q_at_starts[2]).abs() < 0.01);
}

#[test]
fn rc_column_keeps_transverse_bending_and_torsion_from_intermediate_confirmed_steps() {
    use super::step_record::StepRecorder;
    use sepika_element::behavior::{Ctx, LocalVec};

    let (mut model, ..) = rc_hinge_model();
    model.elements[0].rigid_zone.face_i = Some(0.0);
    model.elements[0].rigid_zone.face_j = Some(0.0);
    let map = DofMap::build(&model);
    let heights = super::response::story_heights(&model);
    let mut recorder = StepRecorder::new(
        &model,
        &map,
        SeismicDir::X,
        &heights,
        DuctilityMethod::default(),
        super::shear_yield::build_shear_yield_thresholds(&model),
        super::loads::PhysicalPushoverLoads::empty(),
    );
    let mut displacement = vec![0.0; map.n_active()];
    for (load_factor, ux, uy, rz) in [
        (0.0, 0.0, 0.0, 0.0),
        (0.5, 0.1, 0.1, 0.0001),
        (1.0, 0.2, 0.0, 0.0),
    ] {
        let mut nodal = [0.0; 12];
        for (axis, value) in [(0, ux), (1, uy), (5, rz)] {
            displacement[map.active(6 + axis).unwrap() as usize] = value;
            nodal[6 + axis] = value;
        }
        let mut behavior = sepika_element::factory::build_behavior(&model.elements[0], &model);
        behavior
            .update_state(
                &LocalVec {
                    data: smallvec::SmallVec::from_slice(&nodal),
                },
                true,
                &Ctx { model: &model },
            )
            .unwrap();
        recorder
            .record(load_factor, &model, &map, &[behavior], &displacement)
            .unwrap();
    }
    let responses = recorder.finish().confirmed_history;
    let [gravity, intervening, adopted] =
        std::array::from_fn(|i| responses[i].members[0].rc_column_actions.unwrap());
    assert_eq!(gravity.max_shear_n[1], 0.0);
    assert_eq!(gravity.max_torsion_nmm, 0.0);
    assert!(intervening.max_moment_nmm[1] > 0.0);
    assert!(intervening.max_shear_n[1] > 0.0);
    assert!(intervening.max_torsion_nmm > 0.0);
    assert!(adopted.max_shear_n[1] < 1e-7);
    assert!(adopted.max_moment_nmm[1] < 1e-7);
    assert_eq!(adopted.max_torsion_nmm, 0.0);
    let path = adopted.path_directions.unwrap();
    assert_eq!(path.bending_or_shear, [true, true]);
    assert!(path.torsion);
}

#[test]
fn test_pushover_load_control_endpoint_is_mesh_independent() {
    // 本モデルは弾性降伏変位 ≈69mm（Qy=My/L≈13.05kN、k=3EI/L³≈189.8N/mm）で、
    // λ=1 の base_shear=16000N は降伏後（塑性域）にあり複数反復ステップを含む。
    let run = |steps: usize| -> (f64, f64) {
        let model = single_column_model(235.0, 80_000.0);
        let dofmap = DofMap::build(&model);
        let reducer = Reducer::build(&model, &dofmap);
        let result = pushover_analysis::<crate::mechanics::Mechanics>(
            &model,
            &dofmap,
            &reducer,
            SeismicDir::X,
            steps,
            0.0,
            &model.combinations[0].terms,
        )
        .expect("pushover should run end-to-end");
        let last = result.capacity_curve.last().unwrap();
        (last.roof_disp, last.base_shear)
    };
    let (roof_20, base_20) = run(20);
    let (roof_80, base_80) = run(80);

    assert!((base_20 - 16_000.0).abs() < 1.0, "base_20={base_20}");
    assert!((base_80 - 16_000.0).abs() < 1.0, "base_80={base_80}");
    assert!(
        roof_20 > 69.0,
        "endpoint must be inelastic: roof_20={roof_20}"
    );

    let rel_diff = (roof_20 - roof_80).abs() / roof_80;
    assert!(
        rel_diff < 1e-3,
        "load-control endpoint roof disp must be mesh-independent: \
         roof(20 steps)={roof_20}, roof(80 steps)={roof_80}, rel_diff={rel_diff:.4}; \
         a step-count dependence indicates dropped Newton corrections in total_disp"
    );
}

#[test]
fn test_pushover_stops_when_concrete_strength_unset() {
    use sepika_core::section_shape::{RcRectColumnRebar, RectColumnHoop, SectionShape};

    let mut model = single_column_model(235.0, 80_000.0);
    model.sections[0].frame_use = Some(sepika_core::model::FrameSectionUse::Column);
    model.sections[0].shape = Some(SectionShape::RcColumnRect {
        b: 400.0,
        d: 400.0,
        rebar: RcRectColumnRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(13.0),
            x: vec![4],
            y: vec![4],
            cover: 20.0,
            hoop: RectColumnHoop {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs_x: 2,
                legs_y: 2,
            },
        },
    });
    model.materials[0].category = sepika_core::model::MaterialCategory::Concrete;
    model.materials[0].density = 2.4e-9;
    model.materials[0].name = "conc".into();
    model.materials[0].fy = None;
    model.materials[0].fc = None;
    model.materials.push(Material {
        id: MaterialId(1),
        name: "SD345".to_string(),
        category: MaterialCategory::Rebar,
        young: 205000.0,
        poisson: 0.3,
        fc: None,
        fy: Some(345.0),
        ..model.materials[0].clone()
    });
    model.sections[0].rebar_material = Some(MaterialId(1));
    model.sections[0].shear_rebar_material = Some(MaterialId(1));

    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);
    let err = pushover_analysis::<crate::mechanics::Mechanics>(
        &model,
        &dofmap,
        &reducer,
        SeismicDir::X,
        10,
        0.0,
        &model.combinations[0].terms,
    )
    .expect_err("Fc 未設定の RC 部材があれば解析を停止すべき");
    assert!(err.contains("Fc"), "{}", err);

    model.materials[0].fc = Some(24.0);
    assert!(
        pushover_analysis::<crate::mechanics::Mechanics>(
            &model,
            &dofmap,
            &reducer,
            SeismicDir::X,
            10,
            0.0,
            &model.combinations[0].terms,
        )
        .is_ok(),
        "Fc を設定すれば解析できるべき"
    );
}

#[test]
fn test_pushover_requires_seismic_weight() {
    let model = single_column_model(235.0, 0.0);
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);
    let result = pushover_analysis::<crate::mechanics::Mechanics>(
        &model,
        &dofmap,
        &reducer,
        SeismicDir::X,
        10,
        0.0,
        &model.combinations[0].terms,
    );
    assert!(
        result.is_err(),
        "should error when no seismic weight defined"
    );
}

#[test]
fn target_qu_uses_last_permitted_lateral_step_for_each_sign() {
    let mut model = spring_column_model(1000.0, None, 100_000.0);
    model.stories[1].elevation = Some(3120.0);
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);
    for sign in [PushoverSign::Positive, PushoverSign::Negative] {
        let solve = |target| {
            pushover_analysis_recording_signed::<crate::mechanics::Mechanics>(
                &model,
                &dofmap,
                &reducer,
                SeismicDir::X,
                sign,
                4,
                target,
                &[],
                DuctilityMethod::default(),
            )
            .unwrap()
        };
        let full = solve(PushoverTarget::from_max_disp(0.0));
        assert!((full.steps[0].top_disp - sign.factor() * 5.0).abs() < 1e-12);
        let exact = solve(PushoverTarget::from_max_disp(full.steps[0].top_disp.abs()));
        assert_eq!(exact.target_qu_step(&model), Ok(Some(0)));
        let (_, description) = exact.target_qu_selection(&model).unwrap().unwrap();
        assert!(description.contains("直後の超過確定点なし"));
        assert!(description.contains(&format!("ベースシア {:.3} kN", sign.factor() * 5.0)));
        let mut recorded = full.clone();
        recorded.termination = PushoverTermination::TargetReached;
        let last = recorded.capacity_curve.last().unwrap().step;
        let previous = last - 1;
        recorded.target = Some(PushoverTarget::from_max_disp(
            recorded.steps[previous as usize].top_disp.abs() + 1.0,
        ));
        let (step, description) = recorded.target_qu_selection(&model).unwrap().unwrap();
        assert_eq!(step, previous);
        assert!(description.contains(&format!("直前（step {previous} ")));
        assert!(description.contains(&format!("直後の超過確定点（step {last} ")));
        assert_eq!(description.matches("ベースシア").count(), 2);
        let drift = solve(PushoverTarget {
            max_disp: None,
            max_drift_angle: Some(1.0 / 50.0),
            min_stiffness_ratio: None,
        });
        assert!(drift.hinges.is_empty());
        let first = solve(PushoverTarget::from_max_disp(4.0));
        let crossed = solve(PushoverTarget {
            max_disp: Some(full.steps[1].top_disp.abs()),
            max_drift_angle: Some(1.0 / 400.0),
            min_stiffness_ratio: None,
        });
        for (result, max_mm) in [(drift, 62.4), (first, 4.0), (crossed, 7.8)] {
            let last = result.capacity_curve.last().unwrap();
            assert_eq!(result.target_qu_step(&model), Ok(Some(last.step)));
            assert!((max_mm * 0.9999..=max_mm).contains(&(sign.factor() * last.roof_disp)));
            assert!(result.steps.iter().all(|s| s.top_disp.abs() <= max_mm));
            assert!((last.story_shear[0].abs() - 1000.0 * max_mm).abs() <= 0.1 * max_mm);
            assert!(result
                .validate_target_qu_step(&model, last.step - 1)
                .is_err());
        }
        assert_eq!(full.target_qu_step(&model), Ok(None));
    }
}

/// 支点ばね（`Node::support_spring`）検証用モデル: 零長節点バネ（軸剛性 `kx`）で
/// 節点0(全固定)-節点1(水平のみ自由)を結ぶ 1 自由度系。節点1 に `support_kx`
/// （`Some` なら水平支点ばね剛性 [N/mm]）を与える。2 節点を同一座標（零長）に
/// 置くことで、`NodalSpringElement` の局所軸＝全体座標系（`spring.rs` の
/// 零長特例）となり、軸バネ `kx` がそのまま水平（全体 X）成分に一致する
/// （局所軸の回転を気にせず手計算と直接比較できる）。
fn spring_column_model(kx: f64, support_kx: Option<f64>, seismic_weight: f64) -> Model {
    Model {
        load_cases: sepika_core::model::default_load_cases(),
        combinations: sepika_core::model::default_combinations(),
        ultimate_gravity_combination: Some(0),
        nodes: vec![
            Node {
                id: NodeId(0),
                coord: [0.0, 0.0, 0.0],
                restraint: Dof6Mask::FIXED,
                mass: None,
                story: None,
                support_spring: None,
            },
            Node {
                id: NodeId(1),
                coord: [0.0, 0.0, 0.0],
                restraint: Dof6Mask(0b111110),
                mass: None,
                story: Some(StoryId(1)),
                support_spring: support_kx.map(|k| [k, 0.0, 0.0, 0.0, 0.0, 0.0]),
            },
        ],
        elements: vec![ElementData {
            id: ElemId(0),
            kind: ElementKind::NodalSpring,
            nodes: smallvec::smallvec![NodeId(0), NodeId(1)],
            section: None,
            local_axis: LocalAxis {
                ref_vector: [0.0, 1.0, 0.0],
            },
            end_cond: [EndCondition::Pinned, EndCondition::Pinned],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: Some([kx, 0.0, 0.0, 0.0, 0.0, 0.0]),
        }],
        stories: vec![
            base_story(vec![]),
            Story {
                wall_weights: Vec::new(),
                level_kind: Default::default(),
                structure: Default::default(),
                id: StoryId(1),
                name: "2F".to_string(),
                elevation: Some(3000.0),
                sl_offset_mm: Some(0.0),
                node_ids: vec![NodeId(1)],
                seismic_weight: Some(seismic_weight),
                weight_override: None,
                dynamic_mass: None,
                standard_floor_load: None,
                column_finish_area_weight: 0.0,
                fireproof: Default::default(),
            },
        ],
        ..Default::default()
    }
}

#[test]
fn pushover_member_frame_uses_nodal_spring_axes_at_short_length_boundary() {
    let mut model = spring_column_model(1000.0, None, 100_000.0);
    for length_mm in [0.0, 0.5e-9, 1e-9, 2e-9] {
        let p_i = model.nodes[0].coord;
        let p_j = [0.0, length_mm, 0.0];
        model.nodes[1].coord = p_j;
        let spring = super::geom::member_local_frame(&model.elements[0], p_i, p_j).unwrap();
        if length_mm < 1e-9 {
            assert_eq!(
                spring.rot,
                [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
            );
        } else {
            assert_eq!(spring.rot[0], [0.0, 1.0, 0.0]);
        }
    }
}

#[test]
fn pushover_accepts_short_nodal_spring_without_using_its_reference_direction() {
    let baseline = spring_column_model(1000.0, None, 100_000.0);
    let mut short = baseline.clone();
    short.nodes[1].coord = [0.5e-9, 0.0, 0.0];
    short.elements[0].local_axis.ref_vector[0] = f64::NAN;
    let run = |model: &Model| {
        let dofmap = DofMap::build(model);
        let reducer = Reducer::build(model, &dofmap);
        pushover_analysis::<crate::mechanics::Mechanics>(
            model,
            &dofmap,
            &reducer,
            SeismicDir::X,
            4,
            0.0,
            &model.combinations[0].terms,
        )
        .unwrap()
    };
    let expected = run(&baseline);
    let actual = run(&short);
    let expected_last = expected.capacity_curve.last().unwrap();
    let actual_last = actual.capacity_curve.last().unwrap();
    assert_eq!(actual_last.base_shear, expected_last.base_shear);
    assert_eq!(actual_last.roof_disp, expected_last.roof_disp);
}

#[test]
fn test_pushover_support_spring_affects_k_and_f_int() {
    let kx = 1000.0;
    let ks = 1000.0;
    let weight = 80_000.0;

    let run = |support_kx: Option<f64>| -> (f64, f64) {
        let model = spring_column_model(kx, support_kx, weight);
        let dofmap = DofMap::build(&model);
        let reducer = Reducer::build(&model, &dofmap);
        let result = pushover_analysis::<crate::mechanics::Mechanics>(
            &model,
            &dofmap,
            &reducer,
            SeismicDir::X,
            4,
            0.0,
            &model.combinations[0].terms,
        )
        .expect("linear spring pushover should converge every step");
        let last = result.capacity_curve.last().expect("at least one step");
        (last.roof_disp, last.base_shear)
    };

    let (roof_baseline, base_baseline) = run(None);
    let (roof_spring, base_spring) = run(Some(ks));
    assert!((base_spring - 16000.).abs() < 1e-6);
    assert!((kx * roof_spring - 8000.).abs() < 1e-6);
    assert!((ks * roof_spring - 8000.).abs() < 1e-6);

    assert!(
        (base_baseline - base_spring).abs() < 1e-6 * base_baseline.abs().max(1.0),
        "base_shear should be identical regardless of support spring: \
         baseline={base_baseline}, spring={base_spring}"
    );

    // 同じ外力に対し、並列ばねを加えた変位の比は kx/(kx+ks)。
    let expected_ratio = kx / (kx + ks);
    let actual_ratio = roof_spring / roof_baseline;
    assert!(
        (actual_ratio - expected_ratio).abs() < 1e-6,
        "roof disp ratio should match combined stiffness kx/(kx+ks)={expected_ratio}, \
         got {actual_ratio} (roof_baseline={roof_baseline}, roof_spring={roof_spring})"
    );

    let mut model_fixed_with_spring = spring_column_model(kx, None, weight);
    model_fixed_with_spring.nodes[0].support_spring = Some([1.0e9, 0.0, 0.0, 0.0, 0.0, 0.0]);
    let dofmap_fixed = DofMap::build(&model_fixed_with_spring);
    assert_eq!(
        dofmap_fixed.n_active(),
        1,
        "restraint で固定した節点の support_spring は活性 DOF に影響しない"
    );
}

#[test]
fn test_pushover_computes_member_ductility() {
    let model = single_column_model(235.0, 80_000.0);
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);
    let result = pushover_analysis_recording::<crate::mechanics::Mechanics>(
        &model,
        &dofmap,
        &reducer,
        SeismicDir::X,
        20,
        PushoverTarget::from_max_disp(300.0),
        &model.combinations[0].terms,
        DuctilityMethod::FirstYield,
    )
    .expect("pushover should run");
    let max_mu = result
        .hinges
        .iter()
        .map(|h| h.ductility)
        .fold(0.0_f64, f64::max);
    assert!(
        max_mu >= 1.0,
        "member ductility should be ≥1 after yielding: {max_mu}"
    );
}

#[test]
fn test_pushover_ductility_method_selection_changes_reference() {
    let run = |method: DuctilityMethod| -> f64 {
        let model = single_column_model(235.0, 80_000.0);
        let dofmap = DofMap::build(&model);
        let reducer = Reducer::build(&model, &dofmap);
        let result = pushover_analysis_recording::<crate::mechanics::Mechanics>(
            &model,
            &dofmap,
            &reducer,
            SeismicDir::X,
            20,
            PushoverTarget::from_max_disp(0.0),
            &model.combinations[0].terms,
            method,
        )
        .expect("pushover should run");
        result
            .hinges
            .iter()
            .map(|h| h.ductility)
            .fold(0.0_f64, f64::max)
    };
    for method in [
        DuctilityMethod::FirstYield,
        DuctilityMethod::ReferenceStrain,
        DuctilityMethod::WeightedAverageJm,
    ] {
        let mu = run(method);
        assert!(
            mu >= 1.0 && mu.is_finite(),
            "{method:?} は降伏後に妥当な塑性率 μ≥1 を算定する: {mu}"
        );
    }
}

#[test]
fn 性能曲線の層間変形角は符号を保ち欠測や無効な階高を補わない() {
    let mut layers = two_story_model().layers();
    let point = CapacityPoint {
        step: 3,
        roof_disp: -15.,
        base_shear: -8000.,
        story_shear: vec![-8000.],
        story_drift: vec![-15.],
    };
    assert_eq!(point.story_angle_rad(&layers[0]), Some(-0.005));
    assert_eq!(point.story_angle_rad(&layers[1]), None);
    layers[0].height = 0.;
    assert_eq!(point.story_angle_rad(&layers[0]), None);
}

/// determine_mechanism / hinge_story 用の2層・柱通り（基礎-1F-2F）モデル。
/// node0=基礎(story None), node1=1F(story0), node2=2F(story1)。
/// elem0=1F柱(0-1), elem1=2F柱(1-2)。
pub(super) fn two_story_model() -> Model {
    let sec = Section {
        frame_use: Some(sepika_core::model::FrameSectionUse::Column),
        id: SectionId(0),
        name: "c".to_string(),
        area: 10000.0,
        iy: 8.333e6,
        iz: 8.333e6,
        j: 1.0e6,
        depth: 100.0,
        width: 100.0,
        as_y: 0.0,
        as_z: 0.0,
        floor: None,
        panel_thickness: None,
        thickness: None,
        shape: None,
        material: Some(MaterialId(0)),
        rebar_material: None,
        shear_rebar_material: None,
        property_basis: Default::default(),
    };
    let mat = Material {
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
        id: MaterialId(0),
        name: "s".to_string(),
        category: MaterialCategory::Steel,
        young: 205000.0,
        poisson: 0.3,
        density: 0.0,
        shear: None,
        fc: None,
        fy: Some(235.0),
    };
    Model {
        load_cases: sepika_core::model::default_load_cases(),
        combinations: sepika_core::model::default_combinations(),
        ultimate_gravity_combination: Some(0),
        nodes: vec![
            Node {
                id: NodeId(0),
                coord: [0.0, 0.0, 0.0],
                restraint: Dof6Mask::FIXED,
                mass: None,
                story: None,
                support_spring: None,
            },
            Node {
                id: NodeId(1),
                coord: [0.0, 0.0, 3000.0],
                restraint: Dof6Mask::FREE,
                mass: None,
                story: Some(StoryId(1)),
                support_spring: None,
            },
            Node {
                id: NodeId(2),
                coord: [0.0, 0.0, 6000.0],
                restraint: Dof6Mask::FREE,
                mass: None,
                story: Some(StoryId(2)),
                support_spring: None,
            },
        ],
        elements: vec![
            ElementData {
                id: ElemId(0),
                kind: ElementKind::Beam,
                nodes: smallvec::smallvec![NodeId(0), NodeId(1)],
                section: Some(SectionId(0)),
                local_axis: LocalAxis {
                    ref_vector: [1.0, 0.0, 0.0],
                },
                end_cond: [EndCondition::Fixed, EndCondition::Fixed],
                force_regime: ForceRegime::default(),
                rigid_zone: Default::default(),
                end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
                plastic_zone: None,
                spring: None,
            },
            ElementData {
                id: ElemId(1),
                kind: ElementKind::Beam,
                nodes: smallvec::smallvec![NodeId(1), NodeId(2)],
                section: Some(SectionId(0)),
                local_axis: LocalAxis {
                    ref_vector: [1.0, 0.0, 0.0],
                },
                end_cond: [EndCondition::Fixed, EndCondition::Fixed],
                force_regime: ForceRegime::default(),
                rigid_zone: Default::default(),
                end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
                plastic_zone: None,
                spring: None,
            },
        ],
        sections: vec![sec],
        materials: vec![mat],
        stories: vec![
            base_story(vec![]),
            Story {
                wall_weights: Vec::new(),
                level_kind: Default::default(),
                structure: Default::default(),
                id: StoryId(1),
                name: "2F".to_string(),
                elevation: Some(3000.0),
                sl_offset_mm: Some(0.0),
                node_ids: vec![NodeId(1)],
                seismic_weight: None,
                weight_override: None,
                dynamic_mass: None,
                standard_floor_load: None,
                column_finish_area_weight: 0.0,
                fireproof: Default::default(),
            },
            Story {
                wall_weights: Vec::new(),
                level_kind: Default::default(),
                structure: Default::default(),
                id: StoryId(2),
                name: "3F".to_string(),
                elevation: Some(6000.0),
                sl_offset_mm: Some(0.0),
                node_ids: vec![NodeId(2)],
                seismic_weight: None,
                weight_override: None,
                dynamic_mass: None,
                standard_floor_load: None,
                column_finish_area_weight: 0.0,
                fireproof: Default::default(),
            },
        ],
        ..Default::default()
    }
}

#[test]
fn axial_zero_for_shear_requires_both_load_patterns_and_no_diaphragm_at_either_end() {
    use super::rc_beam_shear::zero_axial_shear_beams;
    use sepika_core::model::{FrameSectionUse, NodalLoad};
    use sepika_core::section_shape::{BeamStirrup, RcBeamRebar, RebarSize, StandardRebar};

    let mut model = two_story_model();
    model.elements.truncate(1);
    model.elements[0].local_axis.ref_vector = [0.0, 0.0, 1.0];
    model.nodes[0].coord = [0.0, 0.0, 3_000.0];
    model.nodes[1].coord = [4_000.0, 0.0, 3_000.0];
    model.nodes[2].coord = [0.0, 4_000.0, 3_000.0];
    model.sections[0].frame_use = Some(FrameSectionUse::Girder);
    model.sections[0].shape = Some(SectionShape::RcBeamRect {
        b: 400.0,
        d: 600.0,
        rebar: RcBeamRebar {
            main_dia: RebarSize::Standard(StandardRebar::D22),
            top: vec![4],
            bottom: vec![4],
            cover: 40.0,
            stirrup: BeamStirrup {
                dia: RebarSize::Standard(StandardRebar::D10),
                pitch: 100.0,
                legs: 2,
            },
        },
    });
    let gravity = model.load_cases[0].clone();
    let mut reference = gravity.clone();
    reference.nodal.push(NodalLoad::manual(
        NodeId(1),
        [0.0, 1_000.0, 0.0, 0.0, 0.0, 0.0],
    ));
    assert!(zero_axial_shear_beams(&model, &gravity, &reference).contains(&ElemId(0)));

    let mut axial_reference = reference.clone();
    axial_reference.nodal[0].values[0] = 1_000.0;
    assert!(zero_axial_shear_beams(&model, &gravity, &axial_reference).is_empty());

    for end in [NodeId(0), NodeId(1)] {
        model.constraints = vec![Constraint::rigid_diaphragm(
            StoryId(1),
            NodeId(2),
            vec![end],
        )];
        assert!(zero_axial_shear_beams(&model, &gravity, &reference).is_empty());
    }
}

fn hinge(elem: u32, pos: f64, level: HingeLevel) -> HingeEvent {
    HingeEvent {
        step: 0,
        elem: ElemId(elem),
        pos,
        level,
        ductility: 1.0,
    }
}

#[test]
fn test_determine_mechanism_partial_when_insufficient() {
    let model = two_story_model();
    assert!(matches!(
        determine_mechanism(&[hinge(0, 0.0, HingeLevel::Crack)], &model, SeismicDir::X),
        MechanismType::Partial
    ));
}

#[test]
fn test_determine_mechanism_single_yield_establishes_mechanism() {
    let model = two_story_model();
    match determine_mechanism(&[hinge(0, 1.0, HingeLevel::Yield)], &model, SeismicDir::X) {
        MechanismType::StoryCollapse { layer } => assert_eq!(layer, 0),
        other => panic!(
            "expected StoryCollapse{{0}}, got {:?}",
            std::mem::discriminant(&other)
        ),
    }
}

#[test]
fn test_compute_static_indeterminacy_indeterminate_portal() {
    // r = 3*3 - 3*4 + (3+3) = 9 - 12 + 6 = 3（3次不静定）
    let nodes = vec![
        Node {
            id: NodeId(0),
            coord: [0.0, 0.0, 0.0],
            restraint: Dof6Mask::FIXED,
            mass: None,
            story: None,
            support_spring: None,
        },
        Node {
            id: NodeId(1),
            coord: [0.0, 0.0, 3000.0],
            restraint: Dof6Mask::FREE,
            mass: None,
            story: Some(StoryId(1)),
            support_spring: None,
        },
        Node {
            id: NodeId(2),
            coord: [5000.0, 0.0, 3000.0],
            restraint: Dof6Mask::FREE,
            mass: None,
            story: Some(StoryId(1)),
            support_spring: None,
        },
        Node {
            id: NodeId(3),
            coord: [5000.0, 0.0, 0.0],
            restraint: Dof6Mask::FIXED,
            mass: None,
            story: None,
            support_spring: None,
        },
    ];
    let elems = vec![
        ElementData {
            id: ElemId(0),
            kind: ElementKind::Beam,
            nodes: smallvec::smallvec![NodeId(0), NodeId(1)],
            section: Some(SectionId(0)),
            local_axis: LocalAxis {
                ref_vector: [1.0, 0.0, 0.0],
            },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        },
        ElementData {
            id: ElemId(1),
            kind: ElementKind::Beam,
            nodes: smallvec::smallvec![NodeId(1), NodeId(2)],
            section: Some(SectionId(0)),
            local_axis: LocalAxis {
                ref_vector: [1.0, 0.0, 0.0],
            },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        },
        ElementData {
            id: ElemId(2),
            kind: ElementKind::Beam,
            nodes: smallvec::smallvec![NodeId(3), NodeId(2)],
            section: Some(SectionId(0)),
            local_axis: LocalAxis {
                ref_vector: [1.0, 0.0, 0.0],
            },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        },
    ];
    let portal = Model {
        nodes,
        elements: elems,
        sections: vec![Section {
            frame_use: Some(sepika_core::model::FrameSectionUse::Column),
            id: SectionId(0),
            name: "c".to_string(),
            area: 10000.0,
            iy: 8.333e6,
            iz: 8.333e6,
            j: 1.0e6,
            depth: 100.0,
            width: 100.0,
            as_y: 0.0,
            as_z: 0.0,
            floor: None,
            panel_thickness: None,
            thickness: None,
            shape: None,
            material: Some(MaterialId(0)),
            rebar_material: None,
            shear_rebar_material: None,
            property_basis: Default::default(),
        }],
        materials: vec![Material {
            approved_rebar: Default::default(),
            strength_factor: None,
            concrete_class: Default::default(),
            id: MaterialId(0),
            name: "s".to_string(),
            category: MaterialCategory::Steel,
            young: 205000.0,
            poisson: 0.3,
            density: 0.0,
            shear: None,
            fc: None,
            fy: Some(235.0),
        }],
        stories: vec![
            base_story(vec![]),
            Story {
                wall_weights: Vec::new(),
                level_kind: Default::default(),
                structure: Default::default(),
                id: StoryId(1),
                name: "2F".to_string(),
                elevation: Some(3000.0),
                sl_offset_mm: Some(0.0),
                node_ids: vec![NodeId(1), NodeId(2)],
                seismic_weight: None,
                weight_override: None,
                dynamic_mass: None,
                standard_floor_load: None,
                column_finish_area_weight: 0.0,
                fireproof: Default::default(),
            },
        ],
        ..Default::default()
    };
    assert_eq!(compute_static_indeterminacy(&portal, SeismicDir::X), 3);

    // 各方向とも門形の2構面が抵抗し、各構面の不静定次数は3。
    let mut model3d = portal.clone();
    let n_nodes = model3d.nodes.len() as u32;
    for i in 0..n_nodes {
        let mut n = model3d.nodes[i as usize].clone();
        n.id = NodeId(n_nodes + i);
        n.coord[1] += 5000.0;
        model3d.nodes.push(n);
    }
    let n_elems = model3d.elements.len() as u32;
    for i in 0..n_elems {
        let mut e = model3d.elements[i as usize].clone();
        e.id = ElemId(n_elems + i);
        e.nodes = e.nodes.iter().map(|nid| NodeId(nid.0 + n_nodes)).collect();
        model3d.elements.push(e);
    }
    for (k, (a, b)) in [(1u32, 5u32), (2, 6)].iter().enumerate() {
        let mut e = model3d.elements[1].clone();
        e.id = ElemId(2 * n_elems + k as u32);
        e.nodes = smallvec::smallvec![NodeId(*a), NodeId(*b)];
        model3d.elements.push(e);
    }
    assert_eq!(
        compute_static_indeterminacy(&model3d, SeismicDir::X),
        6,
        "X加力の不静定次数はX-Z構面2面ぶん(3+3)であり、直交Y大梁で水増しされない"
    );
    assert_eq!(
        compute_static_indeterminacy(&model3d, SeismicDir::Y),
        6,
        "Y加力の不静定次数はY-Z構面2面ぶんであり、直交X大梁で水増しされない"
    );
}

#[test]
fn test_determine_mechanism_story_collapse() {
    let model = two_story_model();
    let hinges = vec![
        hinge(0, 0.0, HingeLevel::Yield),
        hinge(0, 1.0, HingeLevel::Yield),
    ];
    match determine_mechanism(&hinges, &model, SeismicDir::X) {
        MechanismType::StoryCollapse { layer } => assert_eq!(layer, 0),
        other => panic!(
            "expected StoryCollapse{{0}}, got {:?}",
            std::mem::discriminant(&other)
        ),
    }
}

#[test]
fn test_foundation_girder_hinge_does_not_veto_story_collapse() {
    let mut model = two_story_model();
    let base_beam = ElemId(model.elements.len() as u32);
    model.nodes.push(Node {
        id: NodeId(3),
        coord: [6000.0, 0.0, 0.0],
        restraint: Dof6Mask::FREE,
        mass: None,
        story: Some(StoryId(0)),
        support_spring: None,
    });
    model.nodes[0].story = Some(StoryId(0));
    let template = model.elements[0].clone();
    model.elements.push(ElementData {
        id: base_beam,
        nodes: smallvec::smallvec![NodeId(0), NodeId(3)],
        ..template
    });

    let hinges = vec![
        hinge(0, 0.0, HingeLevel::Yield),
        hinge(0, 1.0, HingeLevel::Yield),
        hinge(base_beam.0, 0.0, HingeLevel::Yield),
    ];
    match determine_mechanism(&hinges, &model, SeismicDir::X) {
        MechanismType::StoryCollapse { layer } => assert_eq!(layer, 0),
        other => panic!(
            "基礎梁の降伏で層崩壊の判定が落ちてはいけない: {:?}",
            std::mem::discriminant(&other)
        ),
    }
}

#[test]
fn test_determine_mechanism_overall() {
    let model = two_story_model();
    let hinges = vec![
        hinge(0, 1.0, HingeLevel::Yield),
        hinge(1, 1.0, HingeLevel::Yield),
    ];
    assert!(matches!(
        determine_mechanism(&hinges, &model, SeismicDir::X),
        MechanismType::Overall
    ));
}

fn portal_frame_model(fy: f64, seismic_weight: f64) -> Model {
    Model {
        load_cases: sepika_core::model::default_load_cases(),
        combinations: sepika_core::model::default_combinations(),
        ultimate_gravity_combination: Some(0),
        nodes: vec![
            Node {
                id: NodeId(0),
                coord: [0.0, 0.0, 0.0],
                restraint: Dof6Mask::FIXED,
                mass: None,
                story: None,
                support_spring: None,
            },
            Node {
                id: NodeId(1),
                coord: [0.0, 0.0, 3000.0],
                restraint: Dof6Mask(0b100000),
                mass: None,
                story: Some(StoryId(1)),
                support_spring: None,
            },
            Node {
                id: NodeId(2),
                coord: [5000.0, 0.0, 3000.0],
                restraint: Dof6Mask(0b100000),
                mass: None,
                story: Some(StoryId(1)),
                support_spring: None,
            },
            Node {
                id: NodeId(3),
                coord: [5000.0, 0.0, 0.0],
                restraint: Dof6Mask::FIXED,
                mass: None,
                story: None,
                support_spring: None,
            },
        ],
        elements: vec![
            ElementData {
                id: ElemId(0),
                kind: ElementKind::Beam,
                nodes: smallvec::smallvec![NodeId(0), NodeId(1)],
                section: Some(SectionId(0)),
                local_axis: LocalAxis {
                    ref_vector: [1.0, 0.0, 0.0],
                },
                end_cond: [EndCondition::Fixed, EndCondition::Fixed],
                force_regime: ForceRegime::default(),
                rigid_zone: Default::default(),
                end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
                plastic_zone: None,
                spring: None,
            },
            ElementData {
                id: ElemId(1),
                kind: ElementKind::Beam,
                nodes: smallvec::smallvec![NodeId(1), NodeId(2)],
                section: Some(SectionId(0)),
                local_axis: LocalAxis {
                    ref_vector: [1.0, 0.0, 0.0],
                },
                end_cond: [EndCondition::Fixed, EndCondition::Fixed],
                force_regime: ForceRegime::default(),
                rigid_zone: Default::default(),
                end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
                plastic_zone: None,
                spring: None,
            },
            ElementData {
                id: ElemId(2),
                kind: ElementKind::Beam,
                nodes: smallvec::smallvec![NodeId(3), NodeId(2)],
                section: Some(SectionId(0)),
                local_axis: LocalAxis {
                    ref_vector: [1.0, 0.0, 0.0],
                },
                end_cond: [EndCondition::Fixed, EndCondition::Fixed],
                force_regime: ForceRegime::default(),
                rigid_zone: Default::default(),
                end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
                plastic_zone: None,
                spring: None,
            },
        ],
        sections: vec![Section {
            frame_use: Some(sepika_core::model::FrameSectionUse::Column),
            id: SectionId(0),
            name: "col".to_string(),
            area: 10000.0,
            iy: 8.333e6,
            iz: 8.333e6,
            j: 1.0e6,
            depth: 100.0,
            width: 100.0,
            as_y: 0.0,
            as_z: 0.0,
            floor: None,
            panel_thickness: None,
            thickness: None,
            shape: None,
            material: Some(MaterialId(0)),
            rebar_material: None,
            shear_rebar_material: None,
            property_basis: Default::default(),
        }],
        materials: vec![Material {
            approved_rebar: Default::default(),
            strength_factor: None,
            concrete_class: Default::default(),
            id: MaterialId(0),
            name: "steel".to_string(),
            category: MaterialCategory::Steel,
            young: 205000.0,
            poisson: 0.3,
            density: 0.0,
            shear: None,
            fc: None,
            fy: Some(fy),
        }],
        stories: vec![
            base_story(vec![]),
            Story {
                wall_weights: Vec::new(),
                level_kind: Default::default(),
                structure: Default::default(),
                id: StoryId(1),
                name: "2F".to_string(),
                elevation: Some(3000.0),
                sl_offset_mm: Some(0.0),
                node_ids: vec![NodeId(1), NodeId(2)],
                seismic_weight: Some(seismic_weight),
                weight_override: None,
                dynamic_mass: None,
                standard_floor_load: None,
                column_finish_area_weight: 0.0,
                fireproof: Default::default(),
            },
        ],
        constraints: vec![Constraint::rigid_diaphragm(
            StoryId(1),
            NodeId(1),
            vec![NodeId(2)],
        )],
        ..Default::default()
    }
}

const PORTAL_COLUMN_ENDS: [(ElemId, u8); 4] = [
    (ElemId(0), 0),
    (ElemId(0), 1),
    (ElemId(2), 0),
    (ElemId(2), 1),
];

fn first_bending_yield_steps(hinges: &[HingeEvent]) -> BTreeMap<(ElemId, u8), u32> {
    let mut first_steps = BTreeMap::new();
    for event in hinges
        .iter()
        .filter(|h| matches!(h.level, HingeLevel::Yield | HingeLevel::Ultimate))
    {
        let end = (event.elem, u8::from(event.pos >= 0.5));
        let first_step = first_steps.entry(end).or_insert(event.step);
        *first_step = (*first_step).min(event.step);
    }
    first_steps
}

#[test]
fn first_yield_steps_keep_simultaneous_ends_and_ignore_repeated_yield_and_cracks() {
    let event = |step, elem, pos, level, ductility| HingeEvent {
        step,
        elem: ElemId(elem),
        pos,
        level,
        ductility,
    };
    let hinges = [
        event(2, 10, 0.0, HingeLevel::Crack, 0.5),
        event(2, 20, 1.0, HingeLevel::Crack, 0.5),
        event(3, 10, 0.0, HingeLevel::Yield, 1.0),
        event(3, 10, 1.0, HingeLevel::Yield, 1.0),
        event(4, 10, 0.0, HingeLevel::Ultimate, 4.0),
        event(4, 10, 1.0, HingeLevel::Ultimate, 4.0),
        event(5, 20, 0.0, HingeLevel::Ultimate, 4.0),
        event(5, 20, 1.0, HingeLevel::Crack, 4.0),
    ];
    assert_eq!(
        first_bending_yield_steps(&hinges),
        BTreeMap::from([
            ((ElemId(10), 0), 3),
            ((ElemId(10), 1), 3),
            ((ElemId(20), 0), 5),
        ])
    );
}

#[test]
fn test_portal_frame_column_bases_yield_before_roof_ends() {
    let model = portal_frame_model(235.0, 600_000.0);
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);

    let result = pushover_analysis::<crate::mechanics::Mechanics>(
        &model,
        &dofmap,
        &reducer,
        SeismicDir::X,
        80,
        0.0,
        &model.combinations[0].terms,
    )
    .expect("pushover should run end-to-end");

    let first_steps = first_bending_yield_steps(&result.hinges);
    let left_base = first_steps[&(ElemId(0), 0)];
    let right_base = first_steps[&(ElemId(2), 0)];
    for end in [
        (ElemId(0), 1),
        (ElemId(1), 0),
        (ElemId(1), 1),
        (ElemId(2), 1),
    ] {
        assert!(
            first_steps[&end] > left_base.max(right_base),
            "上部材端 {end:?} は両柱脚の後に降伏する: {first_steps:?}"
        );
    }
    assert!(matches!(result.mechanism, MechanismType::Overall));
    assert!(result.qu > 0.0, "qu should be positive, got {}", result.qu);
}

#[test]
fn test_portal_frame_collapse_load() {
    let mut model = portal_frame_rigid_zone_model(50.0, 30_000.0, 0.0);
    model.sections[0] = SectionShape::SteelFlatBar {
        width: 100.0,
        thick: 100.0,
    }
    .to_section(SectionId(0), "column".into());
    model.sections[0].material = Some(MaterialId(0));
    for column in [0, 2] {
        model.elements[column].kind = ElementKind::Beam;
        model.elements[column].force_regime = ForceRegime::ConcentratedSpring;
    }
    model.materials[0].shear = Some(78_846.0);
    // 完全塑性の機構形成後も荷重制御できるよう水平ばねを並列に置く。
    let k_n_mm = 100.;
    model.nodes[1].support_spring = Some([k_n_mm, 0., 0., 0., 0., 0.]);
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);
    let result = pushover_analysis::<crate::mechanics::Mechanics>(
        &model,
        &dofmap,
        &reducer,
        SeismicDir::X,
        80,
        100.0,
        &model.combinations[0].terms,
    )
    .expect("pushover should run end-to-end");
    let point = column_sway_mechanism_point(&result);
    let mp_nmm = 50.0 * 100.0 * 100.0_f64.powi(2) / 4.0;
    let theory_n = 4.0 * mp_nmm / 3000.0;
    let frame_n = point.base_shear - k_n_mm * point.roof_disp;
    let rel_err = (frame_n / theory_n - 1.0).abs();
    assert!(
        rel_err < 0.02,
        "柱4材端が降伏したステップ {} のせん断力 {:.1} N が理論値 {theory_n:.1} N から {:.1}% 離れている",
        point.step,
        frame_n,
        rel_err * 100.0,
    );
}

#[test]
fn test_compute_shear_yield_qy_static_formulas_and_guards() {
    let steel = Material {
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
        id: MaterialId(0),
        name: "s".to_string(),
        category: MaterialCategory::Steel,
        young: 205000.0,
        poisson: 0.3,
        density: 0.0,
        shear: None,
        fc: None,
        fy: Some(200.0),
    };
    let qy = compute_shear_yield_qy(
        1000.0,
        SecMaterials {
            material: Some(&steel),
            rebar_mat: None,
            shear_mat: None,
        },
        None,
        ShearDir::Z,
        3000.0,
    );
    assert_eq!(qy, f64::INFINITY);

    // Qy = as・0.7√fc（慣用値へフォールバック）。
    let rc = Material {
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
        id: MaterialId(0),
        name: "rc".to_string(),
        category: MaterialCategory::Concrete,
        young: 23000.0,
        poisson: 0.2,
        density: 0.0,
        shear: None,
        fc: Some(24.0),
        fy: None,
    };
    let qy = compute_shear_yield_qy(
        50000.0,
        SecMaterials {
            material: Some(&rc),
            rebar_mat: None,
            shear_mat: None,
        },
        None,
        ShearDir::Z,
        3000.0,
    );
    let expected = 50000.0 * 0.7 * 24.0_f64.sqrt();
    assert!(
        (qy - expected).abs() < 1e-6,
        "qy={qy} should equal as*0.7*sqrt(fc)={expected}"
    );

    assert_eq!(
        compute_shear_yield_qy(
            0.0,
            SecMaterials {
                material: Some(&steel),
                rebar_mat: None,
                shear_mat: None,
            },
            None,
            ShearDir::Z,
            3000.0,
        ),
        f64::INFINITY
    );
    assert_eq!(
        compute_shear_yield_qy(
            1000.0,
            SecMaterials {
                material: None,
                rebar_mat: None,
                shear_mat: None,
            },
            None,
            ShearDir::Z,
            3000.0,
        ),
        f64::INFINITY
    );
}

#[test]
fn test_compute_shear_yield_qy_real_rebar_beam_uses_unfavorable_top_or_bottom() {
    use sepika_core::section_shape::{BeamStirrup, RcBeamRebar, SectionShape};

    let concrete = Material {
        id: MaterialId(0),
        name: "FC24".into(),
        category: MaterialCategory::Concrete,
        young: 23000.0,
        poisson: 0.2,
        density: 0.0,
        shear: None,
        fc: Some(24.0),
        fy: None,
        concrete_class: Default::default(),
        approved_rebar: Default::default(),
        strength_factor: None,
    };
    let rebar_mat = Material {
        id: MaterialId(1),
        name: "SD345".into(),
        category: MaterialCategory::Rebar,
        fy: Some(345.0),
        ..concrete.clone()
    };
    let shear_mat = Material {
        id: MaterialId(2),
        name: "SD295A".into(),
        category: MaterialCategory::Rebar,
        fy: Some(295.0),
        ..rebar_mat.clone()
    };
    let mats = SecMaterials {
        material: Some(&concrete),
        rebar_mat: Some(&rebar_mat),
        shear_mat: Some(&shear_mat),
    };
    let make = |top, bottom| {
        SectionShape::RcBeamRect {
            b: 600.0,
            d: 700.0,
            rebar: RcBeamRebar {
                main_dia: sepika_core::section_shape::RebarSize::DiameterMm(25.0),
                top: vec![top],
                bottom: vec![bottom],
                cover: 40.0,
                stirrup: BeamStirrup {
                    dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                    pitch: 100.0,
                    legs: 2,
                },
            },
        }
        .to_section(SectionId(0), "rc-beam".into())
    };
    let symmetric = make(4, 4);
    let asymmetric = make(8, 1);
    let qy_symmetric = compute_shear_yield_qy(1.0, mats, Some(&symmetric), ShearDir::Y, 3000.0);
    let qy_asymmetric = compute_shear_yield_qy(1.0, mats, Some(&asymmetric), ShearDir::Y, 3000.0);
    assert!(qy_asymmetric < qy_symmetric);
}

#[test]
fn test_compute_shear_yield_qy_rc_rect_matches_arakawa_handcalc() {
    use sepika_core::rc_rebar_geom::RectEdge;
    use sepika_core::section_shape::{RcRectColumnRebar, RectColumnHoop};
    let rebar = RcRectColumnRebar {
        main_dia: sepika_core::section_shape::RebarSize::DiameterMm(25.0),
        x: vec![5],
        y: vec![3],
        cover: 40.0,
        hoop: RectColumnHoop {
            dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
            pitch: 100.0,
            legs_x: 2,
            legs_y: 2,
        },
    };
    let (b, d) = (400.0, 600.0);
    let shape = SectionShape::RcColumnRect {
        b,
        d,
        rebar: rebar.clone(),
    };
    let mut sec = shape.to_section(SectionId(0), "RC-400x600".into());
    sec.material = Some(MaterialId(0));
    sec.rebar_material = Some(MaterialId(1));
    sec.shear_rebar_material = Some(MaterialId(2));
    let mat = Material {
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
        id: MaterialId(0),
        name: "rc".to_string(),
        category: MaterialCategory::Concrete,
        young: 23000.0,
        poisson: 0.2,
        density: 0.0,
        shear: None,
        fc: Some(24.0),
        fy: None,
    };
    let rebar_mat = Material {
        id: MaterialId(1),
        name: "SD345".to_string(),
        category: MaterialCategory::Rebar,
        young: 205000.0,
        poisson: 0.3,
        fc: None,
        fy: Some(345.0),
        ..mat.clone()
    };
    let shear_mat = Material {
        id: MaterialId(2),
        name: "SD295A".to_string(),
        fy: Some(295.0),
        ..rebar_mat.clone()
    };
    let clear_span = 3000.0;

    // y 方向（強軸曲げのせん断）: b=幅, d=せい, 引張鉄筋は X 方向最外段。
    // しきい値のせん断有効断面積は断面 as_z（ウェブ）由来（クロス変換）。
    // 既定の強度割増1.1は主筋SD345だけに適用され、せん断補強筋は295 N/mm²のまま。
    let edge_y = rebar.edge_steel(RectEdge::Top, b, d);
    let qsu_y_handcalc = rc_qsu_simple(&RcCapacityInput {
        b,
        d,
        at: edge_y.area_mm2,
        d_eff: edge_y.effective_depth_mm,
        sigma_y: 345.0 * 1.1,
        fc: 24.0,
        pw: rebar.aw_x_mm2() / (b * rebar.hoop.pitch),
        sigma_wy: 295.0,
        clear_span,
        sigma_0: 0.0,
    });
    let qy_y = compute_shear_yield_qy(
        sec.as_z,
        SecMaterials {
            material: Some(&mat),
            rebar_mat: Some(&rebar_mat),
            shear_mat: Some(&shear_mat),
        },
        Some(&sec),
        ShearDir::Y,
        clear_span,
    );
    assert!(
        (qy_y - qsu_y_handcalc).abs() < 1e-6,
        "qy_y={qy_y} should equal rc_qsu_simple handcalc={qsu_y_handcalc}"
    );

    // z 方向（弱軸曲げのせん断）: b と d を入れ替え、引張鉄筋は Y 方向最外段。
    let edge_z = rebar.edge_steel(RectEdge::Left, b, d);
    let qsu_z_handcalc = rc_qsu_simple(&RcCapacityInput {
        b: d,
        d: b,
        at: edge_z.area_mm2,
        d_eff: edge_z.effective_depth_mm,
        sigma_y: 345.0 * 1.1,
        fc: 24.0,
        pw: rebar.aw_y_mm2() / (d * rebar.hoop.pitch),
        sigma_wy: 295.0,
        clear_span,
        sigma_0: 0.0,
    });
    sec.shear_rebar_material = None;
    let qy_z = compute_shear_yield_qy(
        sec.as_y,
        SecMaterials {
            material: Some(&mat),
            rebar_mat: Some(&rebar_mat),
            shear_mat: None,
        },
        Some(&sec),
        ShearDir::Z,
        clear_span,
    );
    assert!(
        (qy_z - qsu_z_handcalc).abs() < 1e-6,
        "qy_z={qy_z} should equal rc_qsu_simple handcalc={qsu_z_handcalc}"
    );
    assert!((qy_y - qy_z).abs() > 1.0, "qy_y={qy_y} qy_z={qy_z}");
}

#[test]
fn test_section_rebar_materials_are_reflected_in_capacities() {
    let section = || {
        use sepika_core::section_shape::{RcRectColumnRebar, RectColumnHoop};
        let rebar = RcRectColumnRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(25.0),
            x: vec![5],
            y: vec![3],
            cover: 40.0,
            hoop: RectColumnHoop {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs_x: 2,
                legs_y: 2,
            },
        };
        SectionShape::RcColumnRect {
            b: 400.0,
            d: 600.0,
            rebar,
        }
        .to_section(SectionId(0), "RC-400x600".into())
    };
    let mat = Material {
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
        id: MaterialId(0),
        name: "Fc24".to_string(),
        category: MaterialCategory::Concrete,
        young: 23000.0,
        poisson: 0.2,
        density: 0.0,
        shear: None,
        fc: Some(24.0),
        fy: None,
    };
    let rebar_mat = |grade: &str, fy: f64| Material {
        id: MaterialId(1),
        name: grade.to_string(),
        category: MaterialCategory::Rebar,
        fy: Some(fy),
        fc: None,
        ..mat.clone()
    };

    let sec = section();
    let sd295 = rebar_mat("SD295A", 295.0);
    let sd390 = rebar_mat("SD390", 390.0);
    let sd345 = rebar_mat("SD345", 345.0);
    let qy = |shear_mat: &Material| {
        compute_shear_yield_qy(
            sec.as_z,
            SecMaterials {
                material: Some(&mat),
                rebar_mat: Some(&sd345),
                shear_mat: Some(shear_mat),
            },
            Some(&sec),
            ShearDir::Y,
            3000.0,
        )
    };
    assert!(
        qy(&sd390) > qy(&sd295),
        "せん断補強筋の fy が大きいほど Qy が上がるはず: {} vs {}",
        qy(&sd390),
        qy(&sd295)
    );

    let my_of = |main: Material| {
        let mut model = single_column_model(235.0, 80_000.0);
        let mut sec = section();
        sec.material = Some(MaterialId(0));
        sec.rebar_material = Some(MaterialId(1));
        sec.shear_rebar_material = Some(MaterialId(2));
        model.sections[0] = sec;
        model.materials = vec![
            mat.clone(),
            main,
            Material {
                id: MaterialId(2),
                ..sd295.clone()
            },
        ];
        compute_hinge_thresholds(&model)[0][0].single_yield_nmm()
    };
    let my_sd345 = my_of(sd345.clone());
    let my_sd295 = my_of(Material {
        id: MaterialId(1),
        ..sd295.clone()
    });
    assert!(
        my_sd295 < my_sd345,
        "SD295A の主筋は My を下げるはず: {my_sd295} vs {my_sd345}"
    );
    // 比は σy の比（295/345）に一致する（My = 0.9·at·σy·d の σy 比例）。
    let ratio = my_sd295 / my_sd345;
    assert!(
        (ratio - 295.0 / 345.0).abs() < 1e-9,
        "My は σy に比例するはず: ratio={ratio}"
    );
}

#[test]
fn coupled_steel_portal_continues_after_beam_yield_under_changing_axial_force() {
    use sepika_core::model::FrameSectionUse;
    let mut model = single_column_model(500.0, 1_000_000.0);
    let mut beam_material = model.materials[0].clone();
    beam_material.id = MaterialId(1);
    beam_material.fy = Some(140.0);
    model.materials.push(beam_material);
    for (id, outer_dia, thick, role) in [
        (0, 450.0, 24.0, FrameSectionUse::Column),
        (1, 200.0, 18.0, FrameSectionUse::Girder),
        (2, 400.0, 22.0, FrameSectionUse::Column),
    ] {
        let mut section = SectionShape::SteelPipe { outer_dia, thick }
            .to_section(SectionId(id), format!("{outer_dia}×{thick}"));
        section.frame_use = Some(role);
        section.material = Some(MaterialId(u32::from(id == 1)));
        if id == 0 {
            model.sections[0] = section;
        } else {
            model.sections.push(section);
        }
    }
    model.nodes[1].restraint = Dof6Mask(0b101010);
    for source in 0..2 {
        let mut node = model.nodes[source].clone();
        node.id = NodeId(node.id.0 + 2);
        node.coord[0] = 4500.0;
        model.nodes.push(node);
    }
    model.stories[1].node_ids.push(NodeId(3));
    let column = &mut model.elements[0];
    column.force_regime = ForceRegime::ConcentratedSpring;
    let second_column = ElementData {
        id: ElemId(1),
        nodes: smallvec::smallvec![NodeId(2), NodeId(3)],
        section: Some(SectionId(2)),
        ..column.clone()
    };
    let beam = ElementData {
        id: ElemId(2),
        nodes: smallvec::smallvec![NodeId(1), NodeId(3)],
        section: Some(SectionId(1)),
        local_axis: LocalAxis {
            ref_vector: [0.0, 0.0, 1.0],
        },
        ..column.clone()
    };
    model.elements.extend([second_column, beam]);
    let map = DofMap::build(&model);
    let reducer = Reducer::build(&model, &map);

    for divisions in [20, 50] {
        let result = pushover_analysis::<crate::mechanics::Mechanics>(
            &model,
            &map,
            &reducer,
            SeismicDir::X,
            divisions,
            42.0,
            &model.combinations[0].terms,
        )
        .expect("梁が降伏した後も柱の抵抗が残る");
        assert_eq!(result.termination, PushoverTermination::TargetReached);
        let first_hinge = result
            .hinges
            .iter()
            .find(|hinge| hinge.elem == ElemId(2))
            .unwrap();
        let history = result
            .member_history
            .iter()
            .find(|history| history.elem == ElemId(2))
            .unwrap();
        let first = history.records[first_hinge.step as usize];
        let last = history.records.last().unwrap();
        assert!(first_hinge.step as usize + 1 < history.records.len());
        let qu_step = result.target_qu_step(&model).unwrap().unwrap();
        assert!(
            first_hinge.step < qu_step,
            "梁端降伏={} Qu={qu_step}",
            first_hinge.step
        );
        assert!(last
            .n_ends
            .into_iter()
            .zip(first.n_ends)
            .any(|(last, first)| (last - first).abs() > 100.0));
        assert!(
            last.spring_rz_i.abs() > first.spring_rz_i.abs()
                || last.spring_rz_j.abs() > first.spring_rz_j.abs()
        );
    }
}

#[test]
fn steel_h_web_shear_limit_and_out_of_scope_weak_shear_are_both_recorded() {
    let mut model = single_column_model(235.0, 3_200_000.0);
    model.nodes[1].coord[2] = 900.0;
    model.nodes[1].restraint = Dof6Mask(0b111110);
    model.stories[1].elevation = Some(900.0);
    model.elements[0].local_axis.ref_vector = [1.0, 0.075, 0.0];
    model.sections[0] = SectionShape::SteelH {
        height: 400.0,
        width: 200.0,
        web_thick: 8.0,
        flange_thick: 12.0,
        root_r: Some(0.0),
    }
    .to_section(SectionId(0), "H400×200×8×12".into());
    model.sections[0].material = Some(MaterialId(0));
    model.materials[0].name = "SS400".into();
    let map = DofMap::build(&model);
    let reducer = Reducer::build(&model, &map);
    let result = pushover_analysis_recording::<crate::mechanics::Mechanics>(
        &model,
        &map,
        &reducer,
        SeismicDir::X,
        20,
        PushoverTarget::from_max_disp(0.0),
        &[],
        DuctilityMethod::default(),
    )
    .unwrap();
    assert!(matches!(
        &result.termination,
        PushoverTermination::SteelPlasticNonConvergence { load_factor, reason }
            if *load_factor == result.steps.last().unwrap().load_factor
            && reason.contains("線材せん断ばねの局所釣合い")
    ));
    let (event, detail) = result
        .shear_yields
        .iter()
        .find_map(|event| {
            event
                .detail
                .filter(|detail| detail.at_i)
                .map(|d| (event, d))
        })
        .expect("H形鋼ウェブでせん断耐力に到達");
    assert_eq!(event.elem, ElemId(0));
    assert!(!detail.is_rc);
    assert_eq!(detail.governing_axis, Some(0));
    assert!((detail.limit_n - 448_929.094_113_239).abs() < 1e-6);
    assert!(
        (detail.shear_n[0].abs() - detail.limit_n).abs() < 1e-6,
        "{detail:?}"
    );
    assert_eq!(detail.shear_n[1], 0.0);
    assert!(result.shear_diagnostics.iter().any(|diagnostic| {
        diagnostic.elem == event.elem
            && diagnostic.at_i == Some(true)
            && diagnostic.step <= event.step
            && diagnostic.reason.contains("弱軸せん断")
    }));
    assert!(result
        .confirmed_history
        .as_ref()
        .unwrap()
        .iter()
        .any(|step| step.step == event.step));
}

#[test]
fn concrete_compression_limit_retains_confirmed_pushover_steps() {
    let mut model = single_column_model(235.0, 1_650_000.0);
    model.nodes[0].coord = [3000.0, 0.0, 3000.0];
    let mut base = model.nodes[0].clone();
    base.id = NodeId(2);
    base.coord[2] = 0.0;
    model.nodes.push(base);
    model.nodes[1].restraint = Dof6Mask(0b111110);
    model.elements[0].local_axis.ref_vector = [0.0, 1.0, 0.0];
    let concrete = &mut model.materials[0];
    concrete.name = "Fc24".into();
    concrete.category = MaterialCategory::Concrete;
    concrete.young = 23_000.0;
    concrete.poisson = 0.2;
    concrete.fy = None;
    concrete.fc = Some(24.0);

    let map = DofMap::build(&model);
    let reducer = Reducer::build(&model, &map);
    let result = pushover_analysis::<crate::mechanics::Mechanics>(
        &model,
        &map,
        &reducer,
        SeismicDir::X,
        20,
        0.0,
        &model.combinations[0].terms,
    )
    .unwrap();
    let PushoverTermination::ConcreteCompressionLimit {
        load_factor,
        reason,
    } = &result.termination
    else {
        panic!(
            "圧縮ひずみの適用範囲超過を診断する: {:?}",
            result.termination
        );
    };
    assert!(
        reason.contains("要素 ID 0") && reason.contains("圧縮強度時ひずみ"),
        "{reason}"
    );
    assert!(result.termination.is_premature());
    assert_eq!(*load_factor, result.steps.last().unwrap().load_factor);
    assert!(
        (0.70..=240_000.0 / 330_000.0).contains(load_factor),
        "λ={load_factor}"
    );
    assert_eq!(result.steps.len(), result.capacity_curve.len());
    for (step, point) in result.steps.iter().zip(&result.capacity_curve) {
        assert!((330_000.0 * step.load_factor - point.base_shear).abs() < 0.5);
    }
}

#[test]
fn rc_column_shear_limit_keeps_later_pushover_response_as_reference() {
    let (mut model, _, _, _) = rc_hinge_model();
    model.nodes[1].coord[2] = 1200.0;
    model.nodes[1].restraint = Dof6Mask(0b111110);
    model.stories[1].elevation = Some(1200.0);
    model.stories[1].seismic_weight = Some(4_000_000.0);
    // せん断耐力到達後の荷重増分は並列の水平ばねが負担する。
    model.nodes[1].support_spring = Some([50_000., 0., 0., 0., 0., 0.]);
    let map = DofMap::build(&model);
    let reducer = Reducer::build(&model, &map);
    let result = pushover_analysis_recording::<crate::mechanics::Mechanics>(
        &model,
        &map,
        &reducer,
        SeismicDir::X,
        40,
        PushoverTarget::from_max_disp(0.0),
        &[],
        DuctilityMethod::default(),
    )
    .unwrap();
    let event = result
        .shear_yields
        .iter()
        .find(|event| event.detail.is_some_and(|detail| detail.is_rc))
        .expect("RC柱が終局せん断耐力に到達");
    assert!(event.step > 0);
    assert!(result.capacity_curve.last().unwrap().step > event.step);
}

#[test]
fn test_effective_clear_span_falls_back_when_non_positive() {
    let rz_over = RigidZone {
        length_i: 2000.0,
        length_j: 1500.0,
        ..Default::default()
    };
    assert_eq!(rz_over.flexible_length_from(3000.0), 3000.0);

    let rz_zero = RigidZone {
        length_i: 1500.0,
        length_j: 1500.0,
        ..Default::default()
    };
    assert_eq!(rz_zero.flexible_length_from(3000.0), 3000.0);
}

/// RC矩形断面 + 配筋情報を持つ要素モデル（剛域テスト共通）。
/// 節点間距離3000mm、`rigid_zone` は呼び出し側で差し替える。
pub(super) fn rc_column_model_with_rigid_zone(
    rigid_zone: RigidZone,
) -> (
    Model,
    sepika_core::section_shape::RcRectColumnRebar,
    f64,
    f64,
) {
    use sepika_core::section_shape::{RcRectColumnRebar, RectColumnHoop};
    let rebar = RcRectColumnRebar {
        main_dia: sepika_core::section_shape::RebarSize::DiameterMm(25.0),
        x: vec![5],
        y: vec![3],
        cover: 40.0,
        hoop: RectColumnHoop {
            dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
            pitch: 100.0,
            legs_x: 2,
            legs_y: 2,
        },
    };
    let (b, d) = (400.0, 600.0);
    let shape = SectionShape::RcColumnRect {
        b,
        d,
        rebar: rebar.clone(),
    };
    let mut sec = shape.to_section(SectionId(0), "RC-400x600".into());
    sec.material = Some(MaterialId(0));
    sec.rebar_material = Some(MaterialId(1));
    sec.shear_rebar_material = Some(MaterialId(2));
    let mat = Material {
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
        id: MaterialId(0),
        name: "rc".to_string(),
        category: MaterialCategory::Concrete,
        young: 23000.0,
        poisson: 0.2,
        density: 0.0,
        shear: None,
        fc: Some(24.0),
        fy: None,
    };
    let rebar_mat = Material {
        id: MaterialId(1),
        name: "SD345".to_string(),
        category: MaterialCategory::Rebar,
        young: 205000.0,
        poisson: 0.3,
        fc: None,
        fy: Some(345.0),
        ..mat.clone()
    };
    let shear_mat = Material {
        id: MaterialId(2),
        name: "SD295A".to_string(),
        fy: Some(295.0),
        ..rebar_mat.clone()
    };
    let model = Model {
        nodes: vec![
            Node {
                id: NodeId(0),
                coord: [0.0, 0.0, 0.0],
                restraint: Dof6Mask::FIXED,
                mass: None,
                story: None,
                support_spring: None,
            },
            Node {
                id: NodeId(1),
                coord: [0.0, 0.0, 3000.0],
                restraint: Dof6Mask::FREE,
                mass: None,
                story: Some(StoryId(1)),
                support_spring: None,
            },
        ],
        elements: vec![ElementData {
            id: ElemId(0),
            kind: ElementKind::Beam,
            nodes: smallvec::smallvec![NodeId(0), NodeId(1)],
            section: Some(SectionId(0)),
            local_axis: LocalAxis {
                ref_vector: [1.0, 0.0, 0.0],
            },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime: ForceRegime::default(),
            rigid_zone,
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        }],
        sections: vec![sec],
        materials: vec![mat, rebar_mat, shear_mat],
        ..Default::default()
    };
    (model, rebar, b, d)
}

#[test]
fn test_build_shear_yield_thresholds_rc_rect_uses_rigid_zone_reduced_clear_span() {
    // 剛域: length_i=400, length_j=200 → h0 = 3000-600 = 2400。
    let rigid_zone = RigidZone {
        length_i: 400.0,
        length_j: 200.0,
        ..Default::default()
    };
    let (model, rebar, b, d) = rc_column_model_with_rigid_zone(rigid_zone);
    let thresholds = build_shear_yield_thresholds(&model);
    let th = &thresholds[0];

    let expected_clear_span = 2400.0;

    let edge_y = rebar.edge_steel(sepika_core::rc_rebar_geom::RectEdge::Top, b, d);
    let qsu_y_handcalc = rc_qsu_simple(&RcCapacityInput {
        b,
        d,
        at: edge_y.area_mm2,
        d_eff: edge_y.effective_depth_mm,
        sigma_y: 345.0 * 1.1,
        fc: 24.0,
        pw: rebar.aw_x_mm2() / (b * rebar.hoop.pitch),
        sigma_wy: 295.0,
        clear_span: expected_clear_span,
        sigma_0: 0.0,
    });
    match &th.y {
        DirThreshold::RcArakawa {
            input, gross_area, ..
        } => {
            assert!(
                (input.clear_span - expected_clear_span).abs() < 1e-9,
                "clear_span={} expected={}",
                input.clear_span,
                expected_clear_span
            );
            assert!((gross_area - b * d).abs() < 1e-9);
        }
        DirThreshold::Static(_) => panic!("expected RcArakawa for RcColumnRect with rebar"),
    }
    assert!(
        (th.y.qy(0.0) - qsu_y_handcalc).abs() < 1e-6,
        "qy(0.0)={} handcalc={}",
        th.y.qy(0.0),
        qsu_y_handcalc
    );
}

#[test]
fn test_build_shear_yield_thresholds_rc_rect_falls_back_when_rigid_zone_exceeds_length() {
    let rigid_zone = RigidZone {
        length_i: 2000.0,
        length_j: 1500.0,
        ..Default::default()
    };
    let (model, rebar, b, d) = rc_column_model_with_rigid_zone(rigid_zone);
    let thresholds = build_shear_yield_thresholds(&model);
    let th = &thresholds[0];

    let qsu_y_handcalc = rc_qsu_simple(&RcCapacityInput {
        b,
        d,
        at: rebar
            .edge_steel(sepika_core::rc_rebar_geom::RectEdge::Top, b, d)
            .area_mm2,
        d_eff: rebar
            .edge_steel(sepika_core::rc_rebar_geom::RectEdge::Top, b, d)
            .effective_depth_mm,
        // 主筋SD345の割増が空欄のため345×1.1。
        sigma_y: 345.0 * 1.1,
        fc: 24.0,
        pw: rebar.aw_x_mm2() / (b * rebar.hoop.pitch),
        sigma_wy: 295.0,
        clear_span: 3000.0,
        sigma_0: 0.0,
    });
    assert!((th.y.qy(0.0) - qsu_y_handcalc).abs() < 1e-6);
}

#[test]
fn test_dir_threshold_qy_axial_term_matches_handcalc() {
    let b = 400.0;
    let d = 600.0;
    let d_eff = 530.0;
    let input = RcCapacityInput {
        b,
        d,
        at: 1935.0,
        d_eff,
        sigma_y: 345.0,
        fc: 24.0,
        pw: 0.002,
        sigma_wy: 295.0,
        clear_span: 3000.0,
        sigma_0: 0.0,
    };
    let gross_area = b * d;
    let th = DirThreshold::RcArakawa { input, gross_area };

    let qy_base = th.qy(0.0);
    let qsu_base_handcalc = rc_qsu_simple(&input);
    assert!((qy_base - qsu_base_handcalc).abs() < 1e-6);

    // 圧縮軸力 N_compress = 5.0 * gross_area → σ0 = 5.0 [N/mm²]（適用範囲0〜0.4Fc=9.6内）。
    let sigma_0 = 5.0;
    let n_compress = sigma_0 * gross_area;
    let qy_with_axial = th.qy(n_compress);
    let j = 7.0 * d_eff / 8.0;
    let expected_delta = 0.1 * sigma_0 * b * j;
    assert!(
        (qy_with_axial - qy_base - expected_delta).abs() < 1e-6,
        "delta={} expected={}",
        qy_with_axial - qy_base,
        expected_delta
    );

    assert!((th.qy(0.0) - qy_base).abs() < 1e-9);
}

#[test]
fn test_axial_compression_sign_convention_handcalc() {
    let ex = [0.0, 0.0, 1.0];
    // 圧縮（N<0、|N|=1000）: f_i はコンプレッション側 = +|N|・ex、f_j = -|N|・ex。
    let n_compress_mag = 1000.0;
    let f_i_comp = [0.0, 0.0, n_compress_mag];
    let f_j_comp = [0.0, 0.0, -n_compress_mag];
    assert!(
        (axial_compression(f_i_comp, f_j_comp, ex) - n_compress_mag).abs() < 1e-9,
        "compression should be detected as a positive n_compress"
    );

    let f_i_tension = [0.0, 0.0, -n_compress_mag];
    let f_j_tension = [0.0, 0.0, n_compress_mag];
    assert_eq!(
        axial_compression(f_i_tension, f_j_tension, ex),
        0.0,
        "pure tension must not be treated as compression (sigma_0=0 for tension)"
    );

    let f_i_asym = [0.0, 0.0, n_compress_mag];
    let f_j_asym = [0.0, 0.0, -0.5 * n_compress_mag];
    assert!(
        (axial_compression(f_i_asym, f_j_asym, ex) - n_compress_mag).abs() < 1e-9,
        "should take the larger of the two end-derived compression values"
    );
}

#[test]
fn test_axial_force_signed_preserves_both_end_signs_and_magnitudes() {
    let ex = [0.0, 0.0, 1.0];
    for [i, j] in [
        [1000.0, 1000.0],
        [-1000.0, -1000.0],
        [300.0, 1000.0],
        [-300.0, -500.0],
        [600., -200.],
    ] {
        assert_eq!(axial_force_signed([0., 0., i], [0., 0., -j], ex), [i, j]);
    }
}

#[test]
fn test_member_step_state_requires_spring_rotation_fields_and_rc_beam_faces() {
    let json = serde_json::to_value(MemberStepState {
        spring_rz_i: 0.01,
        spring_rz_j: 0.02,
        ..Default::default()
    })
    .unwrap();
    let state: MemberStepState = serde_json::from_value(json.clone()).unwrap();
    assert_eq!([state.spring_rz_i, state.spring_rz_j], [0.01, 0.02]);

    for field in ["n_ends", "spring_rz_i", "spring_rz_j", "rc_beam_faces"] {
        let mut incomplete = json.clone();
        incomplete.as_object_mut().unwrap().remove(field).unwrap();
        assert!(
            serde_json::from_value::<MemberStepState>(incomplete).is_err(),
            "{field}"
        );
    }
}

/// `ElementBehavior::internal_force` が固定のグローバル材端力を返すだけのテスト
/// スタブ（`track_shear_yield` は `global_dofs`/剛性を使わないため他は無関係）。
struct FixedForceBehavior {
    f: LocalVec,
}

impl ElementBehavior for FixedForceBehavior {
    fn n_dof(&self) -> usize {
        12
    }
    fn global_dofs(&self, _dof: &DofMap) -> SmallVec<[usize; 24]> {
        SmallVec::new()
    }
    fn tangent_stiffness(&self, _ctx: &Ctx) -> sepika_element::behavior::LocalMat {
        sepika_element::behavior::LocalMat::zeros(12)
    }
    fn internal_force(&self, _ctx: &Ctx) -> LocalVec {
        LocalVec {
            data: self.f.data.clone(),
        }
    }
    fn mass_matrix(
        &self,
        _opt: sepika_element::behavior::MassOption,
    ) -> sepika_element::behavior::LocalMat {
        sepika_element::behavior::LocalMat::zeros(12)
    }
}

#[test]
fn shear_recording_matches_each_column_end_with_its_own_force_and_hoops() {
    use sepika_core::model::{MemberLoad, MemberLoadKind};
    let (mut model, _, _, _) = rc_column_model_with_rigid_zone(RigidZone::default());
    let mut end = model.sections[0].clone();
    end.id = SectionId(1);
    let Some(SectionShape::RcColumnRect { rebar, .. }) = &mut end.shape else {
        unreachable!()
    };
    rebar.hoop.pitch = 200.0;
    model.sections.push(end);
    let events = |model: &Model, a_mm: f64| {
        let behavior = sepika_element::factory::build_behavior(&model.elements[0], model);
        let load = MemberLoad {
            elem: ElemId(0),
            dir: [1.0, 0.0, 0.0],
            kind: MemberLoadKind::Point {
                a: a_mm,
                p: 330_000.0,
            },
            wall_arm_mm: [0.; 3],
            extent: Default::default(),
            name: String::new(),
            source: Default::default(),
        };
        let response = behavior
            .frame_load_response(&[0.0; 12], &[load])
            .unwrap()
            .unwrap();
        let mut events = Vec::new();
        track_shear_yield(
            model,
            &[behavior],
            &[Some(response)],
            &build_shear_yield_thresholds(model),
            1,
            &mut events,
        )
        .unwrap();
        events
    };
    // 中央の帯筋間隔100 mmで362.4 kN、片端の200 mmで312.0 kN。
    assert!(events(&model, 100.0).is_empty());
    for (ends, left, right) in [
        ([Some(SectionId(1)), None], 1, 0),
        ([None, Some(SectionId(1))], 0, 1),
    ] {
        model.set_member_end_sections(ElemId(0), ends);
        assert_eq!(events(&model, 100.0).len(), left);
        assert_eq!(events(&model, 2900.0).len(), right);
    }
}

#[test]
fn test_track_shear_yield_axial_compression_raises_qy_end_to_end() {
    let (model, _rebar, b, d) = rc_column_model_with_rigid_zone(RigidZone::default());
    let thresholds = build_shear_yield_thresholds(&model);
    let (input, gross_area) = match &thresholds[0].z {
        DirThreshold::RcArakawa {
            input, gross_area, ..
        } => (*input, *gross_area),
        DirThreshold::Static(_) => panic!("expected RcArakawa"),
    };
    assert!((gross_area - b * d).abs() < 1e-6);

    let qy_base = rc_qsu_simple(&input);
    let sigma_0 = 5.0; // 0〜0.4Fc=9.6 の範囲内
    let n_compress = sigma_0 * gross_area;
    let mut inp_axial = input;
    inp_axial.sigma_0 = sigma_0;
    let qy_boosted = rc_qsu_simple(&inp_axial);
    assert!(qy_boosted > qy_base, "axial term should raise Qy");

    // この鉛直材では局所zが全体Y、材軸が全体Zに対応する。
    let vz_demand = (qy_base + qy_boosted) / 2.0;

    let f_comp = LocalVec {
        data: SmallVec::from_slice(&[
            0.0,
            vz_demand,
            n_compress,
            0.0,
            0.0,
            0.0,
            0.0,
            -vz_demand,
            -n_compress,
            0.0,
            0.0,
            0.0,
        ]),
    };
    let behaviors_comp: Vec<Box<dyn ElementBehavior>> =
        vec![Box::new(FixedForceBehavior { f: f_comp })];
    let mut events_comp = Vec::new();
    track_shear_yield(
        &model,
        &behaviors_comp,
        &[None],
        &thresholds,
        0,
        &mut events_comp,
    )
    .unwrap();
    assert!(
        events_comp.is_empty(),
        "compression should raise Qy above the shear demand, suppressing the event"
    );

    let f_zero = LocalVec {
        data: SmallVec::from_slice(&[
            0.0, vz_demand, 0.0, 0.0, 0.0, 0.0, 0.0, -vz_demand, 0.0, 0.0, 0.0, 0.0,
        ]),
    };
    let behaviors_zero: Vec<Box<dyn ElementBehavior>> =
        vec![Box::new(FixedForceBehavior { f: f_zero })];
    let mut events_zero = Vec::new();
    track_shear_yield(
        &model,
        &behaviors_zero,
        &[None],
        &thresholds,
        0,
        &mut events_zero,
    )
    .unwrap();
    assert!(
        !events_zero.is_empty(),
        "without axial compression the same Vz demand should still trigger the event"
    );
}

/// 鋼材断面1本の片持ち柱モデルを作る。
fn steel_hinge_model(name: &str, fy: f64, strength_factor: Option<f64>) -> Model {
    Model {
        nodes: vec![
            Node {
                id: NodeId(0),
                coord: [0.0, 0.0, 0.0],
                restraint: Dof6Mask::FIXED,
                mass: None,
                story: None,
                support_spring: None,
            },
            Node {
                id: NodeId(1),
                coord: [0.0, 0.0, 3000.0],
                restraint: Dof6Mask::FREE,
                mass: None,
                story: None,
                support_spring: None,
            },
        ],
        elements: vec![ElementData {
            id: ElemId(0),
            kind: ElementKind::Beam,
            nodes: smallvec::smallvec![NodeId(0), NodeId(1)],
            section: Some(SectionId(0)),
            local_axis: LocalAxis {
                ref_vector: [1.0, 0.0, 0.0],
            },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        }],
        sections: vec![Section {
            frame_use: Some(sepika_core::model::FrameSectionUse::Column),
            id: SectionId(0),
            name: "c".to_string(),
            area: 10000.0,
            iy: 8.333e6,
            iz: 8.333e6,
            j: 1.0e6,
            depth: 100.0,
            width: 100.0,
            as_y: 0.0,
            as_z: 0.0,
            floor: None,
            panel_thickness: None,
            thickness: Some(50.0),
            shape: None,
            material: Some(MaterialId(0)),
            rebar_material: None,
            shear_rebar_material: None,
            property_basis: Default::default(),
        }],
        materials: vec![Material {
            approved_rebar: Default::default(),
            strength_factor,
            concrete_class: Default::default(),
            id: MaterialId(0),
            name: name.to_string(),
            category: MaterialCategory::Steel,
            young: 205000.0,
            poisson: 0.3,
            density: 0.0,
            shear: None,
            fc: None,
            fy: Some(fy),
        }],
        ..Default::default()
    }
}

#[test]
fn hinge_thresholds_follow_the_section_at_each_end() {
    let mut model = steel_hinge_model("未知鋼材", 200.0, None);
    model.sections[0].iy = 5_000_000.0;
    model.sections[0].iz = 5_000_000.0;
    let mut end = model.sections[0].clone();
    end.id = SectionId(1);
    end.iz = 10_000_000.0;
    model.sections.push(end);
    model.set_member_end_sections(ElemId(0), [None, Some(SectionId(1))]);
    let [i, j] = compute_hinge_thresholds(&model)[0];
    assert_eq!(i.single_yield_nmm(), 20_000_000.0);
    assert_eq!(j.single_yield_nmm(), 40_000_000.0);
}

#[test]
fn steel_material_strength_agrees_in_spring_and_hinge_consumers() {
    use sepika_element::factory::{build_hinge_view, StrengthBasis};
    for (name, design_strength_mpa) in [
        ("未知鋼材", 200.0),
        ("SN400-custom", 200.0),
        ("SM400YA", 200.0),
        ("sn400b", 200.0),
        ("SS400", 236.5),
        (" \tSN400B\n ", 236.5),
        (" SA440 ", 462.0),
        (" TMCP440 ", 462.0),
    ] {
        for factor in [None, Some(1.07)] {
            let mut model = steel_hinge_model(name, 200.0, factor);
            model.elements[0].kind = ElementKind::Beam;
            model.elements[0].force_regime = ForceRegime::ConcentratedSpring;
            model.sections[0].iy = 5_000_000.0;
            model.sections[0].iz = 5_000_000.0;
            let expected_moment = design_strength_mpa * 100_000.0;
            let hinge = &compute_hinge_thresholds(&model)[0][0];
            assert!(
                (hinge.single_yield_nmm() - expected_moment).abs() < 1e-7,
                "{name:?} {factor:?}"
            );
            for (basis, moment) in [
                (StrengthBasis::Nominal, 20_000_000.0),
                (StrengthBasis::MaterialStrength, expected_moment),
            ] {
                let view = build_hinge_view(
                    &model.elements[0],
                    &model,
                    basis,
                    sepika_core::model::AnalysisKind::Incremental,
                    0.0,
                    8,
                    8,
                )
                .unwrap();
                let points = view.backbone.unwrap();
                assert!(
                    (points[1][1] - moment).abs() < 1e-7,
                    "factory {name:?} {factor:?} {basis:?}"
                );
            }
            assert_eq!(model.materials[0].fy, Some(200.0));
        }
    }
}

#[test]
fn rc_rebar_strength_in_pushover_capacity_and_yield_thresholds() {
    let (mut model, rebar, b, d) = rc_hinge_model();
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);
    let run = |model: &Model| {
        pushover_analysis::<crate::mechanics::Mechanics>(
            model,
            &dofmap,
            &reducer,
            SeismicDir::X,
            40,
            60.0,
            &model.combinations[0].terms,
        )
    };
    let edge = rebar.edge_steel(sepika_core::rc_rebar_geom::RectEdge::Top, b, d);

    for (name, fy, factor, expected_fy) in [
        ("SD490", 490.0, None, 490.0),
        (" SD490 ", 490.0, Some(1.0), 490.0),
        ("SD345", 345.0, None, 379.5),
        ("SD345", 345.0, Some(1.05), 362.25),
    ] {
        model.materials[1].name = name.into();
        model.materials[1].fy = Some(fy);
        model.materials[1].strength_factor = factor;

        let expected_my = 0.9 * edge.area_mm2 * expected_fy * edge.effective_depth_mm;
        let result = run(&model).unwrap();
        assert!(result.qu > 0.0);
        if name.trim() == "SD490" {
            let mut reference = model.clone();
            reference.materials[0].strength_factor = Some(1.0);
            reference.materials[1].name = "比較用鉄筋".into();
            reference.materials[1].fy = Some(490.0);
            reference.materials[1].strength_factor = Some(1.0);
            let reference_result = run(&reference).unwrap();
            assert!(
                (result.qu - reference_result.qu).abs() / reference_result.qu < 1e-8,
                "SD490: {}, 490 N/mm² の比較材: {}",
                result.qu,
                reference_result.qu,
            );
            use sepika_core::model::AnalysisKind;
            use sepika_element::factory::{build_hinge_view, AnalysisHingeModel, StrengthBasis};

            let view = build_hinge_view(
                &model.elements[0],
                &model,
                StrengthBasis::MaterialStrength,
                AnalysisKind::Incremental,
                0.0,
                8,
                8,
            )
            .unwrap();
            let n_tens = view.mn_surface.unwrap().n_tens;
            let expected_n_tens = rebar.total_main_area() * 490.0;
            assert!((n_tens - expected_n_tens).abs() < 1e-6);

            let mut concentrated = model.elements[0].clone();
            concentrated.kind = ElementKind::Beam;
            concentrated.force_regime = ForceRegime::ConcentratedSpring;
            let column_surface = |input: &Model| {
                let view = build_hinge_view(
                    &concentrated,
                    input,
                    StrengthBasis::MaterialStrength,
                    AnalysisKind::Incremental,
                    0.0,
                    8,
                    8,
                )
                .unwrap();
                assert_eq!(view.model, AnalysisHingeModel::RcColumnSpring);
                assert!(view.backbone.is_none());
                view.mn_surface.unwrap()
            };
            let surface = column_surface(&model);
            assert!((surface.n_tens - expected_n_tens).abs() < 1e-6);
            let reference_surface = column_surface(&reference);
            assert_eq!(surface.grid, reference_surface.grid);

            reference.materials[1].fy = Some(539.0);
            let overestimated = run(&reference).unwrap();
            assert!(
                overestimated.qu > result.qu * 1.02,
                "490 N/mm²: {}, 539 N/mm²: {}",
                result.qu,
                overestimated.qu,
            );
        }

        let my = compute_hinge_thresholds(&model)[0][0].single_yield_nmm();
        assert!((my - expected_my).abs() < 1e-6, "{name} {factor:?}");
        let shear = &build_shear_yield_thresholds(&model)[0];
        let DirThreshold::RcArakawa { input, .. } = &shear.y else {
            panic!("RC矩形柱のせん断耐力を算定できません");
        };
        assert!((input.sigma_y - expected_fy).abs() < 1e-10);
        assert_eq!(input.sigma_wy, 295.0);
    }
}

#[test]
fn pushover_uses_input_factor_or_one_for_custom_main_rebar() {
    use sepika_core::model::AnalysisKind;
    use sepika_core::section_shape::{RebarSize, StandardRebar};
    use sepika_element::factory::{build_hinge_view, StrengthBasis};

    let (mut model, mut rebar, _, _) = rc_hinge_model();
    rebar.main_dia = RebarSize::Standard(StandardRebar::D25);
    let Some(SectionShape::RcColumnRect {
        rebar: section_rebar,
        ..
    }) = model.sections[0].shape.as_mut()
    else {
        panic!("RC矩形柱の断面が必要です");
    };
    *section_rebar = rebar.clone();
    model.materials[0].strength_factor = Some(1.2);

    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);
    let run = |model: &Model| {
        pushover_analysis::<crate::mechanics::Mechanics>(
            model,
            &dofmap,
            &reducer,
            SeismicDir::X,
            40,
            60.0,
            &model.combinations[0].terms,
        )
    };
    let hinge = |model: &Model, basis, kind| {
        build_hinge_view(&model.elements[0], model, basis, kind, 0.0, 8, 8).unwrap()
    };

    for (name, fy, factor) in [
        ("USD685A", Some(685.0), Some(0.0)),
        ("USD685", Some(685.0), Some(-0.95)),
        ("USD685B", Some(685.0), Some(f64::NAN)),
        ("USD685B", Some(685.0), Some(f64::MAX)),
        ("USD685B", None, Some(1.0)),
        ("USD685B", Some(f64::INFINITY), Some(1.0)),
        ("USD590", None, Some(1.0)),
        ("USD590A", None, Some(1.0)),
        ("USD590B", None, Some(1.0)),
        ("直接入力の主筋", Some(685.0), Some(f64::INFINITY)),
    ] {
        model.materials[1].name = name.into();
        model.materials[1].fy = fy;
        model.materials[1].strength_factor = factor;
        let diagnostic = run(&model).expect_err("主筋の材料強度の直接入力が必要です");
        assert!(
            diagnostic.contains("部材 ID 0 の主筋の材料 ID 1"),
            "{diagnostic}"
        );
        assert!(
            diagnostic.contains(name) && diagnostic.contains("認定・指定書等"),
            "{diagnostic}"
        );
        let view = hinge(
            &model,
            StrengthBasis::MaterialStrength,
            AnalysisKind::Incremental,
        );
        assert!(view.mn_surface.is_none());
        assert_eq!(
            view.unavailability_reason.as_deref(),
            Some(diagnostic.as_str())
        );
    }

    model.materials[1].name = "USD685B".into();
    model.materials[1].fy = Some(685.0);
    model.materials[1].strength_factor = Some(1.1);
    model.materials[1].category = MaterialCategory::Steel;
    let diagnostic = run(&model).expect_err("鋼材区分では鉄筋の条件を満たしません");
    assert!(diagnostic.contains("材料区分が「鉄筋」"), "{diagnostic}");
    model.materials[1].category = MaterialCategory::Rebar;

    let nominal = hinge(&model, StrengthBasis::Nominal, AnalysisKind::TimeHistory);
    let expected_tension = 12.0 * 506.7 * 685.0;
    assert!((nominal.mn_surface.unwrap().n_tens - expected_tension).abs() < 1e-6);

    let [unscaled_capacity, approved_blank, custom_high_blank, alias_blank, alias_explicit, increased_capacity, reduced_capacity] =
        [
            ("USD685B", 685.0, Some(1.0), 685.0),
            ("USD685B", 685.0, None, 685.0),
            ("SD685", 685.0, None, 685.0),
            ("SD345-別材料", 345.0, None, 345.0),
            ("SD345-別材料", 345.0, Some(1.0), 345.0),
            (" USD685A ", 685.0, Some(1.2), 822.0),
            ("直接入力の主筋", 685.0, Some(0.95), 650.75),
        ]
        .map(|(name, fy, factor, expected_fy)| {
            model.materials[1].name = name.into();
            model.materials[1].fy = Some(fy);
            model.materials[1].strength_factor = factor;
            let view = hinge(
                &model,
                StrengthBasis::MaterialStrength,
                AnalysisKind::Incremental,
            );
            let expected_tension = 12.0 * 506.7 * expected_fy;
            assert!((view.mn_surface.unwrap().n_tens - expected_tension).abs() < 1e-6);
            let shear = build_shear_yield_thresholds(&model);
            let DirThreshold::RcArakawa { input, .. } = &shear[0].y else {
                panic!("RC矩形柱のせん断耐力を算定できません");
            };
            assert_eq!(input.sigma_y, expected_fy);
            assert_eq!(input.sigma_wy, 295.0);
            run(&model).unwrap().qu
        });
    assert_eq!(approved_blank, unscaled_capacity);
    assert_eq!(custom_high_blank, unscaled_capacity);
    assert_eq!(alias_blank, alias_explicit);
    assert!(increased_capacity > unscaled_capacity);
    assert!(unscaled_capacity > reduced_capacity && reduced_capacity > 0.0);

    model.materials[0].strength_factor = Some(1.0);
    assert_eq!(run(&model).unwrap().qu, reduced_capacity);
}

#[test]
fn pushover_withholds_reference_backbone_for_concentrated_rc_beam_with_usd685() {
    use sepika_core::model::{FrameSectionUse, RcBeamReference};
    use sepika_core::section_shape::{BeamStirrup, RcBeamRebar, RebarSize, StandardRebar};

    let (mut model, _, _, _) = rc_hinge_model();
    let shape = SectionShape::RcBeamRect {
        b: 400.0,
        d: 600.0,
        rebar: RcBeamRebar {
            main_dia: RebarSize::Standard(StandardRebar::D25),
            top: vec![4],
            bottom: vec![4],
            cover: 40.0,
            stirrup: BeamStirrup {
                dia: RebarSize::Standard(StandardRebar::D10),
                pitch: 100.0,
                legs: 2,
            },
        },
    };
    let mut section = shape.to_section(SectionId(1), "RC梁".into());
    section.frame_use = Some(FrameSectionUse::Girder);
    section.material = Some(MaterialId(0));
    section.rebar_material = Some(MaterialId(3));
    section.shear_rebar_material = Some(MaterialId(2));
    model.sections.push(section);
    model.materials.push(Material {
        id: MaterialId(3),
        name: "USD685B".into(),
        fy: Some(685.0),
        ..model.materials[1].clone()
    });
    model.nodes.push(Node {
        id: NodeId(2),
        coord: [0.0, 3000.0, 3000.0],
        ..model.nodes[1].clone()
    });
    model.stories[1].node_ids.push(NodeId(2));
    model.nodes.push(Node {
        id: NodeId(3),
        coord: [0.0, 3000.0, 0.0],
        ..model.nodes[0].clone()
    });
    model.stories[0].node_ids = vec![NodeId(0), NodeId(3)];
    model.elements.push(ElementData {
        id: ElemId(1),
        kind: ElementKind::Beam,
        nodes: smallvec::smallvec![NodeId(1), NodeId(2)],
        section: Some(SectionId(1)),
        local_axis: LocalAxis {
            ref_vector: [0.0, 0.0, 1.0],
        },
        force_regime: ForceRegime::ConcentratedSpring,
        ..model.elements[0].clone()
    });
    model.elements.push(ElementData {
        id: ElemId(2),
        nodes: smallvec::smallvec![NodeId(3), NodeId(2)],
        ..model.elements[0].clone()
    });
    model.set_member_rc_beam_reference(
        ElemId(1),
        Some(RcBeamReference::AntisymmetricHalfMemberWithoutAxialForce),
    );

    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);
    let run = |model: &Model| {
        pushover_analysis::<crate::mechanics::Mechanics>(
            model,
            &dofmap,
            &reducer,
            SeismicDir::X,
            40,
            5.0,
            &model.combinations[0].terms,
        )
    };
    for factor in [None, Some(1.05)] {
        model.materials[3].strength_factor = factor;
        let diagnostic = run(&model).expect_err("指定骨格の降伏モーメントを確認できません");
        assert!(diagnostic.contains("降伏モーメント"), "{diagnostic}");
    }
    model.materials[3].name = "SD345".into();
    model.materials[3].fy = Some(345.0);
    assert!(run(&model).unwrap().qu > 0.0);
}

#[test]
fn pushover_uses_sd345_main_rebar_strength_only_within_jis_limits() {
    use sepika_core::model::AnalysisKind;
    use sepika_element::factory::{build_hinge_view, StrengthBasis};

    let (mut model, rebar, _, _) = rc_hinge_model();
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);
    let run = |model: &Model| {
        pushover_analysis::<crate::mechanics::Mechanics>(
            model,
            &dofmap,
            &reducer,
            SeismicDir::X,
            40,
            60.0,
            &model.combinations[0].terms,
        )
    };
    model.materials[0].strength_factor = Some(1.2);
    model.materials[1].strength_factor = Some(1.2);

    for (category, label) in [
        (MaterialCategory::Steel, "鋼材"),
        (MaterialCategory::Concrete, "コンクリート"),
    ] {
        model.materials[1].category = category;
        let diagnostic = run(&model).expect_err("鉄筋以外の区分を主筋に使えません");
        assert!(diagnostic.contains("部材 ID 0 の主筋"), "{diagnostic}");
        assert!(diagnostic.contains("材料 ID 1「SD345」"), "{diagnostic}");
        assert!(
            diagnostic.contains(&format!("区分は「{label}」")),
            "{diagnostic}"
        );
        assert!(
            diagnostic.contains("材料区分が「鉄筋」の材料を割り当て"),
            "{diagnostic}"
        );
    }
    model.materials[1].category = MaterialCategory::Rebar;

    let mut capacities = Vec::new();
    for (factor, expected_fy) in [(Some(1.0), 345.0), (Some(1.1), 379.5), (None, 379.5)] {
        model.materials[1].strength_factor = factor;
        capacities.push(run(&model).unwrap().qu);
        let hinge = build_hinge_view(
            &model.elements[0],
            &model,
            StrengthBasis::MaterialStrength,
            AnalysisKind::Incremental,
            0.0,
            8,
            8,
        )
        .unwrap();
        let n_tens = hinge.mn_surface.unwrap().n_tens;
        assert!((n_tens - rebar.total_main_area() * expected_fy).abs() < 1e-6);
    }
    assert!(capacities[1] > capacities[0] && capacities[0] > 0.0);
    assert_eq!(capacities[1], capacities[2]);

    for (fy, factor) in [
        (Some(345.0), Some(1.2)),
        (Some(345.0), Some(0.95)),
        (Some(345.0), Some(0.0)),
        (Some(345.0), Some(f64::NAN)),
        (Some(345.0), Some(f64::INFINITY)),
        (Some(379.5), Some(1.0)),
        (Some(330.0), None),
        (None, None),
    ] {
        model.materials[1].fy = fy;
        model.materials[1].strength_factor = factor;
        let diagnostic = run(&model).expect_err("SD345の材料入力不備を診断する");
        assert!(diagnostic.contains("部材 ID 0 の主筋"), "{diagnostic}");
        assert!(diagnostic.contains("材料 ID 1"), "{diagnostic}");
        assert!(diagnostic.contains("材種 SD345"), "{diagnostic}");
        assert!(diagnostic.contains("345 N/mm²"), "{diagnostic}");
        assert!(diagnostic.contains("1.0～1.1"), "{diagnostic}");
    }
}

#[test]
fn pushover_and_hinge_view_reject_inconsistent_sd490_main_rebar_input() {
    use sepika_core::model::AnalysisKind;
    use sepika_element::factory::{build_hinge_view, StrengthBasis};

    let (mut model, _, _, _) = rc_hinge_model();
    model.materials[1].name = "SD490".into();
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);

    for (fy, factor) in [
        (Some(490.0), Some(1.1)),
        (Some(490.0), Some(0.95)),
        (Some(539.0), Some(1.0)),
        (Some(460.0), None),
        (None, None),
    ] {
        model.materials[1].fy = fy;
        model.materials[1].strength_factor = factor;
        let diagnostic = pushover_analysis::<crate::mechanics::Mechanics>(
            &model,
            &dofmap,
            &reducer,
            SeismicDir::X,
            40,
            0.0,
            &model.combinations[0].terms,
        )
        .expect_err("SD490の材料入力不備を診断する");
        assert!(diagnostic.contains("部材 ID 0 の主筋"), "{diagnostic}");
        assert!(diagnostic.contains("SD490"), "{diagnostic}");
        assert!(diagnostic.contains("490 N/mm²"), "{diagnostic}");
        let view = build_hinge_view(
            &model.elements[0],
            &model,
            StrengthBasis::MaterialStrength,
            AnalysisKind::Incremental,
            0.0,
            8,
            8,
        )
        .unwrap();
        assert!(view.backbone.is_none() && view.mn_surface.is_none());
        assert_eq!(
            view.unavailability_reason.as_deref(),
            Some(diagnostic.as_str())
        );
    }

    model.materials[1].fy = Some(500.0);
    model.materials[1].strength_factor = Some(1.1);
    assert!(build_hinge_view(
        &model.elements[0],
        &model,
        StrengthBasis::Nominal,
        AnalysisKind::TimeHistory,
        0.0,
        8,
        8,
    )
    .unwrap()
    .mn_surface
    .is_some());
}

#[test]
fn ai_increments_preserve_two_story_force_ratios_and_constant_gravity() {
    use sepika_core::model::NodalLoad;

    let mut model = single_column_model(1e8, 90_000.0);
    model.stories[1].structure = sepika_core::model::StoryStructure::S;
    let mut roof_node = model.nodes[1].clone();
    roof_node.id = NodeId(2);
    roof_node.coord[2] = 6000.0;
    roof_node.story = Some(StoryId(2));
    model.nodes.push(roof_node);
    let mut roof = model.stories[1].clone();
    roof.id = StoryId(2);
    roof.elevation = Some(6000.0);
    roof.node_ids = vec![NodeId(2)];
    roof.seismic_weight = Some(30_000.0);
    model.stories.push(roof);
    let mut upper_column = model.elements[0].clone();
    upper_column.id = ElemId(1);
    upper_column.nodes = smallvec::smallvec![NodeId(1), NodeId(2)];
    model.elements.push(upper_column);
    model.load_cases[0].nodal = vec![
        NodalLoad::manual(NodeId(1), [0.0, 0.0, -20_000.0, 0.0, 0.0, 0.0]),
        NodalLoad::manual(NodeId(2), [0.0, 0.0, -10_000.0, 0.0, 0.0, 0.0]),
    ];
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);
    let result = pushover_analysis::<crate::mechanics::Mechanics>(
        &model,
        &dofmap,
        &reducer,
        SeismicDir::X,
        4,
        0.0,
        &model.combinations[0].terms,
    )
    .unwrap();
    assert_eq!(
        result.termination,
        PushoverTermination::LambdaCap { lambda: 1.0 }
    );
    let history = result.confirmed_history.as_ref().unwrap();
    assert_eq!(history.len(), 5);
    assert_eq!(result.steps.len(), 5);
    let close = |actual: f64, expected: f64| {
        assert!((actual - expected).abs() < 1e-5, "{actual} != {expected}");
    };
    // T=0.18 s・Rt=1、上層の重量比 1/4 で Ai=31/22。λ=1 の層せん断力は 24000 N と 93000/11 N。
    for ((step, point), state) in result.steps.iter().zip(&result.capacity_curve).zip(history) {
        let lambda = step.load_factor;
        close(lambda, f64::from(point.step) / 4.0);
        close(point.base_shear, lambda * 24_000.0);
        close(point.story_shear[1], lambda * (93_000.0 / 11.0));
        close(
            point.story_shear[0] - point.story_shear[1],
            lambda * (171_000.0 / 11.0),
        );
        for (id, expected_n) in [(ElemId(0), 30_000.0), (ElemId(1), 10_000.0)] {
            close(
                state
                    .members
                    .iter()
                    .find(|member| member.elem == id)
                    .unwrap()
                    .axial,
                expected_n,
            );
        }
    }
}

#[test]
fn pushover_retries_near_the_horizontal_force_limit_and_records_only_equilibrium() {
    use sepika_core::model::{DamperAttr, DamperKind, DamperProps};

    let mut model = spring_column_model(1000.0, None, 100_000.0);
    model.nodes[1].coord = [3000.0, 0.0, 3000.0];
    model.elements[0].kind = ElementKind::Damper;
    model.elements[0].spring = None;
    model.damper_attrs.push(DamperAttr {
        elem: ElemId(0),
        props: DamperProps {
            kind: DamperKind::HystereticBilinear,
            kd: 1000.0,
            qy: 12_500.0 * std::f64::consts::SQRT_2,
            k2_ratio: 0.0,
            ..DamperProps::default()
        },
    });
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);
    let result = pushover_analysis_recording::<crate::mechanics::Mechanics>(
        &model,
        &dofmap,
        &reducer,
        SeismicDir::X,
        10,
        PushoverTarget::from_max_disp(1000.0),
        &[],
        DuctilityMethod::default(),
    )
    .unwrap();

    let last = result.steps.last().unwrap();
    // 45°の完全弾塑性軸ばねの水平上限は12.5 kN、λ=1の水平力は20 kN。
    assert!((last.load_factor - 0.625).abs() < 1e-9);
    assert!((last.base_shear - 12_500.0).abs() < 1e-5);
    assert!(last.top_disp < 1000.0);
    assert_eq!(
        result.termination,
        PushoverTermination::NonConvergence {
            load_factor: last.load_factor,
        }
    );
    assert_eq!(result.steps.len(), 7);
    assert!(result.ds_evaluation.is_none() && result.capacity_evaluation.is_none());
}

#[test]
fn default_plastic_zone_reaches_the_target_near_full_plastic_moment() {
    let model = single_column_model(235.0, 80_000.0);
    let dofmap = DofMap::build(&model);
    let result = pushover_analysis_recording::<crate::mechanics::Mechanics>(
        &model,
        &dofmap,
        &Reducer::build(&model, &dofmap),
        SeismicDir::X,
        50,
        PushoverTarget::from_max_disp(200.0),
        &model.combinations[0].terms,
        DuctilityMethod::default(),
    )
    .unwrap();
    assert_eq!(result.termination, PushoverTermination::TargetReached);
    let last = result.steps.last().unwrap();
    assert!((199.98..=200.).contains(&last.top_disp));
    // 100 mm角の全塑性モーメント 58.75 kN·m、柱高 3 m。
    assert!(
        (19_500.0..=19_583.34).contains(&last.base_shear),
        "{last:?}"
    );
}

#[test]
fn pushover_extends_beyond_design_level_to_first_displacement_target() {
    let seismic_weight = 80_000.0;
    let mut model = single_column_model(235.0, seismic_weight);
    // 全塑性耐力に達する前の部分降伏域で目標変位を横切る。
    model.elements[0].plastic_zone = Some(500.0);
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);
    let result = pushover_analysis_recording::<crate::mechanics::Mechanics>(
        &model,
        &dofmap,
        &reducer,
        SeismicDir::X,
        50,
        PushoverTarget::from_max_disp(200.0),
        &model.combinations[0].terms,
        DuctilityMethod::default(),
    )
    .expect("pushover should run");

    assert_eq!(result.termination, PushoverTermination::TargetReached);
    let last = result.steps.last().expect("収束ステップがあること");
    assert!(result.steps[..result.steps.len() - 1]
        .iter()
        .all(|step| step.top_disp < 200.0));
    assert!(
        last.load_factor > 1.0,
        "荷重増分が λ=1 を超えて継続すること: {:.3}",
        last.load_factor
    );
    assert!(
        (199.98..=200.0).contains(&last.top_disp),
        "目標変位 200mm へ到達すること: {:.1}mm",
        last.top_disp
    );
    for w in result.steps.windows(2) {
        assert!(
            w[1].load_factor >= w[0].load_factor - 1e-12,
            "λ が減少しないこと: {:.4} -> {:.4}",
            w[0].load_factor,
            w[1].load_factor
        );
    }
    assert!(
        !result.hinges.is_empty(),
        "降伏（ヒンジ発生）後まで載荷されていること"
    );
    assert!(
        result.qu > 0.2 * seismic_weight * 1.05,
        "Qu={:.1} が設計地震力レベル 0.2W={:.1} を上回ること",
        result.qu,
        0.2 * seismic_weight
    );
}

#[test]
fn test_pushover_long_term_preload_sets_initial_axial_state() {
    use sepika_core::model::NodalLoad;

    let mut model = single_column_model(235.0, 80_000.0);
    let p = 50_000.0;
    model.load_cases[0].nodal = vec![NodalLoad::manual(NodeId(1), [0.0, 0.0, -p, 0.0, 0.0, 0.0])];
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);
    let result = pushover_analysis_recording::<crate::mechanics::Mechanics>(
        &model,
        &dofmap,
        &reducer,
        SeismicDir::X,
        20,
        PushoverTarget::from_max_disp(50.0),
        &model.combinations[0].terms,
        DuctilityMethod::default(),
    )
    .expect("pushover should run");

    let first = result.steps.first().expect("長期載荷ステップがあること");
    assert_eq!(
        first.load_factor, 0.0,
        "最初の記録ステップは長期載荷時点（λ=0）であること"
    );
    assert!(
        first.base_shear.abs() < 1.0,
        "長期載荷時点の水平ベースシアはほぼ 0: {:.3}",
        first.base_shear
    );
    assert!(
        result.steps.len() > 1,
        "長期載荷後に水平増分ステップが続くこと"
    );
    // 単柱の水平載荷では軸力を生じないため、長期軸力Pが終局まで保持される。
    let axial = result
        .member_response
        .first()
        .map(|m| m.axial)
        .unwrap_or(0.0);
    assert!(
        (axial - p).abs() < 0.05 * p,
        "柱軸力に長期軸力が保持されること: axial={:.0}, P={:.0}",
        axial,
        p
    );

    let response = &result.member_response[0];
    assert!(response.m_strong.max(response.m_weak) > 1.0);
    assert!(response.m_strong.is_finite() && response.m_weak.is_finite());

    let model2 = single_column_model(235.0, 80_000.0);
    let dofmap2 = DofMap::build(&model2);
    let reducer2 = Reducer::build(&model2, &dofmap2);
    let result2 = pushover_analysis_recording::<crate::mechanics::Mechanics>(
        &model2,
        &dofmap2,
        &reducer2,
        SeismicDir::X,
        20,
        PushoverTarget::from_max_disp(50.0),
        &[],
        DuctilityMethod::default(),
    )
    .expect("pushover should run");
    assert!(
        result2.steps.first().is_some_and(|s| s.load_factor > 0.0),
        "長期載荷無効時は最初から水平増分であること"
    );
}

#[test]
fn pushover_without_target_stops_at_lambda_1() {
    let model = single_column_model(235.0, 80_000.0);
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);
    let result = pushover_analysis_recording::<crate::mechanics::Mechanics>(
        &model,
        &dofmap,
        &reducer,
        SeismicDir::X,
        20,
        PushoverTarget::from_max_disp(0.0),
        &model.combinations[0].terms,
        DuctilityMethod::default(),
    )
    .expect("pushover should run");
    let last = result.steps.last().expect("収束ステップがあること");
    assert!(
        (last.load_factor - 1.0).abs() < 1e-9,
        "終了目標が無効なら λ=1 で終了すること: {:.4}",
        last.load_factor
    );
}

#[test]
fn test_horizontal_force_sums_wall_bottom_nodes() {
    use sepika_element::behavior::LocalVec;

    let mut data = smallvec::SmallVec::<[f64; 24]>::from_elem(0.0, 24);
    data[0] = 30_000.0;
    data[6] = 70_000.0;
    data[12] = -40_000.0;
    data[18] = -60_000.0;
    let f = LocalVec { data };
    let h = super::member_response::horizontal_force_in_dir(&f, 4, 0);
    assert!(
        (h - 100_000.0).abs() < 1e-6,
        "4 節点壁の水平力は下辺の合計 100kN であるべき（旧実装は max=70kN）。got {}",
        h
    );

    let mut data2 = smallvec::SmallVec::<[f64; 24]>::from_elem(0.0, 12);
    data2[0] = 50_000.0;
    data2[6] = -50_000.0;
    let f2 = LocalVec { data: data2 };
    let h2 = super::member_response::horizontal_force_in_dir(&f2, 2, 0);
    assert!(
        (h2 - 50_000.0).abs() < 1e-6,
        "2 節点は従来どおり。got {}",
        h2
    );
}

/// 剛域検証用の門形フレーム（1層1スパン）。
///
/// 柱は 100×100 のファイバー要素で両端固定、はりは柱より十分強い断面
/// （300×300）として弾性に留め、**柱の両端 4 ヒンジによる崩壊機構**に固定する。
/// 4柱端の曲げ降伏がそろったステップのベースシアを比較する。
/// `rigid` に剛域長 λ [mm] を与えると、柱の上下端に λ の剛域を設定する。
fn portal_frame_rigid_zone_model(fy: f64, seismic_weight: f64, rigid: f64) -> Model {
    let mut model = portal_frame_model(fy, seismic_weight);
    let strong = Section {
        frame_use: Some(sepika_core::model::FrameSectionUse::Girder),
        id: SectionId(1),
        name: "girder".to_string(),
        area: 90000.0,
        iy: 6.75e8,
        iz: 6.75e8,
        j: 1.0e9,
        depth: 300.0,
        width: 300.0,
        as_y: 0.0,
        as_z: 0.0,
        floor: None,
        panel_thickness: None,
        thickness: None,
        shape: None,
        material: Some(MaterialId(0)),
        rebar_material: None,
        shear_rebar_material: None,
        property_basis: Default::default(),
    };
    model.sections.push(strong);
    model.elements[1].section = Some(SectionId(1));
    if rigid > 0.0 {
        for idx in [0usize, 2] {
            model.elements[idx].rigid_zone = RigidZone {
                length_i: rigid,
                length_j: rigid,
                face_i: Some(rigid),
                face_j: Some(rigid),
                ..Default::default()
            };
        }
    }
    model
}

fn column_sway_mechanism_point(result: &PushoverResult) -> &CapacityPoint {
    assert!(matches!(result.mechanism, MechanismType::Overall));
    let first_steps = first_bending_yield_steps(&result.hinges);
    assert_eq!(
        first_steps.keys().copied().collect::<Vec<_>>(),
        PORTAL_COLUMN_ENDS,
        "両柱の両端だけが曲げ降伏すること"
    );
    let step = *first_steps.values().max().expect("両柱の両端が降伏");
    for (elem, end) in PORTAL_COLUMN_ENDS {
        assert!(
            result.hinges.iter().any(|h| h.step == step
                && h.elem == elem
                && u8::from(h.pos >= 0.5) == end
                && matches!(h.level, HingeLevel::Yield | HingeLevel::Ultimate)),
            "ステップ {step} で柱端 ({elem:?}, {end}) が降伏状態にない"
        );
    }
    result
        .capacity_curve
        .iter()
        .find(|point| point.step == step)
        .expect("柱4材端の降伏と同じ確定ステップの性能曲線点")
}

fn run_rigid_zone_pushover(rigid: f64) -> PushoverResult {
    let model = portal_frame_rigid_zone_model(235.0, 600_000.0, rigid);
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);
    pushover_analysis::<crate::mechanics::Mechanics>(
        &model,
        &dofmap,
        &reducer,
        SeismicDir::X,
        100,
        0.0,
        &model.combinations[0].terms,
    )
    .expect("pushover should run end-to-end")
}

#[test]
fn vnv_剛域つき門形フレームの系レベル保証() {
    let h: f64 = 3000.0;
    let lam: f64 = 300.0;
    let l_flex = h - 2.0 * lam;

    let r0 = run_rigid_zone_pushover(0.0);
    let r1 = run_rigid_zone_pushover(lam);

    let q0 = column_sway_mechanism_point(&r0).base_shear;
    let q1 = column_sway_mechanism_point(&r1).base_shear;
    let ratio = q1 / q0;
    let theory = h / l_flex;
    // 荷重ステップの量子化（最大 100 ステップ）で数 % のばらつきが出るため許容 5%。
    assert!(
        (ratio / theory - 1.0).abs() < 0.05,
        "柱4材端の降伏がそろったステップのベースシア比 {ratio:.4}（{q0:.0}→{q1:.0} N）が理論値 H/L'={theory:.4} から外れている"
    );
    assert!(
        ratio > 1.1,
        "剛域を与えたときの柱4材端降伏時のベースシアの増加が不足している（比 {ratio:.4}）"
    );

    // 両端固定柱の曲げ剛性から求めた層剛性の比は (H/L′)³。
    let elastic_k = |r: &PushoverResult| -> f64 {
        let p = &r.capacity_curve[0];
        p.base_shear / p.roof_disp
    };
    let k_ratio = elastic_k(&r1) / elastic_k(&r0);
    let k_theory = (h / l_flex).powi(3);
    // せん断変形・はりの弾性変形の寄与で理論値から数 % ずれる。
    assert!(
        (k_ratio / k_theory - 1.0).abs() < 0.05,
        "層剛性比が (H/L')³ から外れている: 実測 {k_ratio:.4}, 理論 {k_theory:.4}"
    );
}

/// 既定目標（最大層間変形角 1/150）の増分解析で、(1) ヒンジが発生し、
/// (2) ヒンジ形成に伴い剛性が低下し、(3) 層間変形角 1/150 の初回到達で
/// 解析が打ち切られることをエンドツーエンドで確認する。
///
/// 材端集中ばね（一成分系、`ForceRegime::ConcentratedSpring`）の門形ラーメン。
/// 変位法ファイバー要素は端部ガウス点の積分重み（2Lp/L）が小さく部材降伏後も
/// 要素剛性がほとんど低下しないため、ヒンジ形成に伴う剛性低下の系レベル検証は
/// 材端集中ばね経路で行う。
fn portal_frame_spring_model(fy: f64, seismic_weight: f64) -> Model {
    let mut m = portal_frame_model(fy, seismic_weight);
    for e in &mut m.elements {
        e.kind = ElementKind::Beam;
        e.force_regime = ForceRegime::ConcentratedSpring;
    }
    for mat in &mut m.materials {
        mat.shear = Some(78_846.0);
    }
    m
}

#[test]
fn stiffness_stop_uses_confirmed_story_increments_without_certifying_collapse() {
    let model = portal_frame_spring_model(50.0, 30_000.0);
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);
    let solve = |threshold| {
        pushover_analysis_recording::<crate::mechanics::Mechanics>(
            &model,
            &dofmap,
            &reducer,
            SeismicDir::X,
            80,
            PushoverTarget {
                min_stiffness_ratio: Some(threshold),
                ..PushoverTarget::default()
            },
            &model.combinations[0].terms,
            DuctilityMethod::default(),
        )
    };
    for invalid in [0.0, 1.0, f64::NAN] {
        assert!(solve(invalid).is_err());
    }
    let result = solve(0.5).unwrap();
    let PushoverTermination::StiffnessDrop { layer, ratio, .. } = result.termination else {
        panic!("{:?}", result.termination);
    };
    assert_eq!(layer, 0);
    let slopes: Vec<_> = result
        .steps
        .windows(2)
        .map(|pair| {
            (pair[1].base_shear - pair[0].base_shear)
                / (pair[1].story_drifts[0] - pair[0].story_drifts[0])
        })
        .collect();
    assert!(slopes[..slopes.len() - 1]
        .iter()
        .all(|k| k / slopes[0] > 0.5));
    assert!((slopes.last().unwrap() / slopes[0] - ratio).abs() < 1e-5);
    assert!(ratio <= 0.5);
    assert!(result.termination.is_premature());
    assert_eq!(result.target_qu_step(&model), Ok(None));
    assert!(result.ds_evaluation.is_none() && result.capacity_evaluation.is_none());
}

#[test]
fn test_pushover_drift_angle_target_forms_hinge_with_stiffness_reduction() {
    let mut model = portal_frame_spring_model(50.0, 30_000.0);
    // 機構形成後にも目標層間変形角まで載荷するための並列ばね。
    model.nodes[1].support_spring = Some([100., 0., 0., 0., 0., 0.]);
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);
    let target = PushoverTarget::default();
    assert_eq!(target.max_disp, None, "既定は目標変位無効");
    assert_eq!(
        target.max_drift_angle,
        Some(1.0 / 150.0),
        "既定は層間変形角 1/150"
    );
    let result = pushover_analysis_recording::<crate::mechanics::Mechanics>(
        &model,
        &dofmap,
        &reducer,
        SeismicDir::X,
        80,
        target,
        &model.combinations[0].terms,
        DuctilityMethod::default(),
    )
    .expect("pushover should run");

    let height = 3000.0;
    let angle_of = |s: &PushoverStep| s.story_drifts[0].abs() / height;
    let last = result.steps.last().expect("収束ステップがあること");

    assert_eq!(result.termination, PushoverTermination::TargetReached);
    let target_angle = 1.0 / 150.0;
    assert!(
        (target_angle * 0.9999..=target_angle).contains(&angle_of(last)),
        "最終ステップは目標層間変形角 1/150 以下で許容差に入ること: {:.6}",
        angle_of(last)
    );
    for s in &result.steps[..result.steps.len() - 1] {
        assert!(
            angle_of(s) < target_angle,
            "目標到達前のステップは 1/150 未満であること: {:.6}",
            angle_of(s)
        );
    }

    assert!(
        !result.hinges.is_empty(),
        "層間変形角 1/150 到達までにヒンジが発生すること"
    );

    let curve = &result.capacity_curve;
    assert!(curve.len() >= 3, "剛性比較に十分な点数があること");
    assert_eq!(
        result.target_qu_step(&model),
        Ok(Some(curve.last().unwrap().step))
    );
    let first = curve
        .iter()
        .find(|p| p.roof_disp > 1e-9)
        .expect("変位が生じた点");
    let k0 = first.base_shear / first.roof_disp;
    let (p1, p2) = (&curve[curve.len() - 2], &curve[curve.len() - 1]);
    let ddisp = p2.roof_disp - p1.roof_disp;
    assert!(ddisp > 1e-9, "最終区間で変位が進んでいること");
    let kt = (p2.base_shear - p1.base_shear) / ddisp;
    assert!(
        kt < 0.5 * k0,
        "ヒンジ形成後の接線剛性が初期剛性の 1/2 未満へ低下すること: k0={k0:.2}, kt={kt:.2}"
    );
}

#[test]
fn test_pushover_both_targets_stop_at_earlier_one() {
    let model = single_column_model(30.0, 10_000.0);
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);
    let result = pushover_analysis_recording::<crate::mechanics::Mechanics>(
        &model,
        &dofmap,
        &reducer,
        SeismicDir::X,
        20,
        PushoverTarget {
            max_disp: Some(100.0),
            max_drift_angle: Some(1.0 / 150.0),
            min_stiffness_ratio: None,
        },
        &model.combinations[0].terms,
        DuctilityMethod::default(),
    )
    .expect("pushover should run");
    let last = result.steps.last().expect("収束ステップがあること");
    assert!(
        last.story_drifts[0].abs() / 3000.0 >= (1.0 / 150.0) * 0.999,
        "層間変形角 1/150 に到達していること"
    );
    assert!(
        last.top_disp < 100.0,
        "目標変位 100mm より先に層間変形角で打ち切られること: {:.1}mm",
        last.top_disp
    );
}

/// 耐震壁（壁エレメントモデル）1 枚の 1 層モデル。下辺 2 節点固定、
/// 上辺 2 節点を剛床（マスター NodeId(3)）で束ねる。面外・回転自由度は
/// 壁エレメントが剛性を持たないため拘束する。
/// 壁長 lw を指定できる版（曲げ支配の細長壁の検証用）。
///
/// 耐震壁は四周を柱・梁に囲まれた壁を対象とする（`misc_wall::wall_is_seismic`）ため、
/// 四周へ RC 側柱・大梁を配置する。側柱は面内両端ピン化されて面内せん断・曲げを
/// 負担しないため、面内の応答は壁エレメントが支配する。
pub(super) fn wall_story_model_with(lw: f64, seismic_weight: f64) -> Model {
    use sepika_core::section_shape::{RcRectColumnRebar, RectColumnHoop, SectionShape};
    let make_node = |id: u32, coord: [f64; 3], restraint: Dof6Mask, story: Option<StoryId>| Node {
        id: NodeId(id),
        coord,
        restraint,
        mass: None,
        story,
        support_spring: None,
    };
    let top_mask = Dof6Mask(0b111010);
    let shape = SectionShape::RcWall {
        thickness: 150.0,
        bars: {
            use sepika_core::section_shape::{StandardRebar, WallBar, WallBars};
            WallBars::both(WallBar::single(StandardRebar::D10, 190.21333333333334))
        },
    };
    let rebar = RcRectColumnRebar {
        main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
        x: vec![8],
        y: vec![8],
        cover: 50.0,
        hoop: RectColumnHoop {
            dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
            pitch: 100.0,
            legs_x: 2,
            legs_y: 2,
        },
    };
    let frame_shape = SectionShape::RcColumnRect {
        b: 600.0,
        d: 600.0,
        rebar,
    };
    let edge = |id: u32, n0: u32, n1: u32, ref_vector: [f64; 3]| ElementData {
        id: ElemId(id),
        kind: ElementKind::Beam,
        nodes: smallvec::smallvec![NodeId(n0), NodeId(n1)],
        section: Some(SectionId(1)),
        local_axis: LocalAxis { ref_vector },
        end_cond: [EndCondition::Fixed, EndCondition::Fixed],
        force_regime: ForceRegime::default(),
        rigid_zone: Default::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    };
    Model {
        load_cases: sepika_core::model::default_load_cases(),
        combinations: sepika_core::model::default_combinations(),
        ultimate_gravity_combination: Some(0),
        nodes: vec![
            make_node(0, [0.0, 0.0, 0.0], Dof6Mask::FIXED, None),
            make_node(1, [lw, 0.0, 0.0], Dof6Mask::FIXED, None),
            make_node(2, [lw, 0.0, 3000.0], top_mask, Some(StoryId(0))),
            make_node(3, [0.0, 0.0, 3000.0], top_mask, Some(StoryId(0))),
        ],
        elements: vec![
            ElementData {
                id: ElemId(0),
                kind: ElementKind::Wall,
                nodes: smallvec::smallvec![NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
                section: Some(SectionId(0)),
                local_axis: LocalAxis {
                    ref_vector: [0.0, 1.0, 0.0],
                },
                end_cond: [EndCondition::Fixed, EndCondition::Fixed],
                force_regime: ForceRegime::default(),
                rigid_zone: Default::default(),
                end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
                plastic_zone: None,
                spring: None,
            },
            edge(1, 0, 1, [0.0, 0.0, 1.0]),
            edge(2, 3, 2, [0.0, 0.0, 1.0]),
            edge(3, 0, 3, [1.0, 0.0, 0.0]),
            edge(4, 1, 2, [1.0, 0.0, 0.0]),
        ],
        sections: vec![
            Section {
                material: Some(MaterialId(0)),
                rebar_material: Some(MaterialId(1)),
                shear_rebar_material: Some(MaterialId(1)),
                frame_use: Some(sepika_core::model::FrameSectionUse::Wall),
                ..shape.to_section(SectionId(0), "W150".into())
            },
            Section {
                material: Some(MaterialId(0)),
                rebar_material: Some(MaterialId(1)),
                shear_rebar_material: Some(MaterialId(1)),
                ..frame_shape.to_section(SectionId(1), "RC-600x600".into())
            },
        ],
        materials: vec![
            Material {
                approved_rebar: Default::default(),
                strength_factor: None,
                concrete_class: Default::default(),
                id: MaterialId(0),
                name: "FC24".into(),
                category: MaterialCategory::Concrete,
                young: 23000.0,
                poisson: 0.2,
                density: 2.4e-9,
                shear: None,
                fc: Some(24.0),
                fy: None,
            },
            Material {
                approved_rebar: Default::default(),
                strength_factor: None,
                concrete_class: Default::default(),
                id: MaterialId(1),
                name: "SD345".into(),
                category: MaterialCategory::Rebar,
                young: 205000.0,
                poisson: 0.3,
                density: 0.0,
                shear: None,
                fc: None,
                fy: Some(345.0),
            },
        ],
        stories: vec![
            base_story(vec![]),
            Story {
                wall_weights: Vec::new(),
                level_kind: Default::default(),
                structure: Default::default(),
                id: StoryId(1),
                name: "2F".to_string(),
                elevation: Some(3000.0),
                sl_offset_mm: Some(0.0),
                node_ids: vec![NodeId(2), NodeId(3)],
                seismic_weight: Some(seismic_weight),
                weight_override: None,
                dynamic_mass: None,
                standard_floor_load: None,
                column_finish_area_weight: 0.0,
                fireproof: Default::default(),
            },
        ],
        constraints: vec![Constraint::rigid_diaphragm(
            StoryId(1),
            NodeId(3),
            vec![NodeId(2)],
        )],
        ..Default::default()
    }
}

pub(super) fn prepared_wall_story_model_with(lw: f64, seismic_weight: f64) -> Model {
    let mut model = wall_story_model_with(lw, seismic_weight);
    model.stories[0].node_ids = vec![NodeId(0), NodeId(1)];
    for node in &mut model.nodes[..2] {
        node.story = Some(StoryId(0));
    }
    for node in &mut model.nodes[2..] {
        node.story = Some(StoryId(1));
        node.restraint = Dof6Mask(0b111000);
    }
    model.sections[1].frame_use = Some(sepika_core::model::FrameSectionUse::Column);
    let mut girder = model.sections[1].clone();
    girder.id = SectionId(2);
    girder.name = "RC梁600x600".into();
    girder.shape = Some(sepika_core::section_shape::SectionShape::RcBeamRect {
        b: 600.0,
        d: 600.0,
        rebar: sepika_core::section_shape::RcBeamRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
            top: vec![8],
            bottom: vec![8],
            cover: 50.0,
            stirrup: sepika_core::section_shape::BeamStirrup {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs: 2,
            },
        },
    });
    girder.frame_use = Some(sepika_core::model::FrameSectionUse::Girder);
    model.sections.push(girder);
    for id in [ElemId(1), ElemId(2)] {
        let element = model
            .elements
            .iter_mut()
            .find(|element| element.id == id)
            .unwrap();
        element.section = Some(SectionId(2));
        element.force_regime = sepika_core::model::ForceRegime::Fiber;
    }
    sepika_element::frame::beam::apply_auto_rigid_zones(&mut model, &Default::default());
    let face = sepika_core::face_distance::wall_support_face(
        &model,
        sepika_core::model::SupportMemberId::Primary(ElemId(1)),
        [0.0, 0.0, 1.0],
    )
    .unwrap();
    assert!(face > 0.0);
    for id in [ElemId(3), ElemId(4)] {
        assert_eq!(model.element(id).unwrap().rigid_zone.face_i, Some(face));
    }
    model
}

#[test]
fn rc_beam_faces_preserve_gravity_before_horizontal_steps_and_roundtrip() {
    use sepika_core::model::{MemberLoad, MemberLoadKind};
    let mut model = prepared_wall_story_model_with(4000.0, 100_000.0);
    model.elements.remove(0);
    for (i, e) in model.elements.iter_mut().enumerate() {
        e.id = ElemId(i as u32);
        e.rigid_zone = Default::default();
    }
    model.elements[1].rigid_zone.length_j = 300.;
    model.stress_cfg.consider_rigid_zones = true;
    model.load_cases[0].member.push(MemberLoad::manual(
        ElemId(1),
        [0., 0., -1.],
        MemberLoadKind::Distributed {
            a: 0.,
            b: 4000.,
            w1: 2.,
            w2: 2.,
        },
    ));
    let map = DofMap::build(&model);
    let reducer = Reducer::build(&model, &map);
    let result = pushover_analysis_recording::<crate::mechanics::Mechanics>(
        &model,
        &map,
        &reducer,
        SeismicDir::X,
        2,
        PushoverTarget::from_max_disp(0.),
        &model.combinations[0].terms,
        DuctilityMethod::default(),
    )
    .unwrap();
    assert_eq!(result.steps.len(), 3);
    assert_eq!(result.steps[0].load_factor, 0.);
    let records = &result
        .member_history
        .iter()
        .find(|h| h.elem == ElemId(1))
        .unwrap()
        .records;
    let encoded = bincode::serialize(records).unwrap();
    let restored: Vec<MemberStepState> = bincode::deserialize(&encoded).unwrap();
    assert_eq!(bincode::serialize(&restored).unwrap(), encoded);
    assert_eq!(restored.len(), 3);
    for (step, record) in restored.iter().enumerate() {
        let [i, j] = record.rc_beam_faces.map(Result::unwrap);
        assert_eq!((i.step, j.step), (step as u32, step as u32));
        assert_eq!([i.position_mm, j.position_mm], [300., 3700.]);
        assert_eq!(j.state, record.rc_beam_ends[1]);
        assert_eq!(j.mz as f32, record.mz_j);
        if step == 0 {
            assert!(i.mz < 0. && j.mz < 0.);
            assert!(i.mz > -f64::from(record.mz_i));
        }
    }
}

#[test]
fn wall_pushover_reports_lambda_cap_without_claiming_drift_target() {
    let model = prepared_wall_story_model_with(4000.0, 100_000.0);
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);
    let result = pushover_analysis_recording::<crate::mechanics::Mechanics>(
        &model,
        &dofmap,
        &reducer,
        SeismicDir::X,
        20,
        PushoverTarget::default(),
        &model.combinations[0].terms,
        DuctilityMethod::default(),
    )
    .unwrap();
    assert_wall_committed_history(&result);
    assert_eq!(
        result.termination,
        PushoverTermination::LambdaCap { lambda: 10.0 }
    );
    let last = result.steps.last().unwrap();
    assert_eq!(last.load_factor, 10.0);
    assert!(last.story_drifts[0].abs() < 20.0);
    assert!((last.base_shear - 200_000.0).abs() < 0.25);
    let solve = |limit| {
        super::pushover_with_brittle_check::<crate::mechanics::Mechanics>(
            &model,
            &dofmap,
            &reducer,
            SeismicDir::X,
            super::PushoverSign::Positive,
            20,
            limit,
            PushoverTarget::default(),
            &model.combinations[0].terms,
            false,
            DuctilityMethod::default(),
            None,
            None,
        )
    };
    assert!(solve(0).is_err());
    let extended = solve(12).unwrap();
    assert_eq!(
        extended.termination,
        PushoverTermination::LambdaCap { lambda: 12.0 }
    );
    assert_eq!(extended.steps.len(), result.steps.len() + 40);
    assert!((extended.steps.last().unwrap().base_shear - 240_000.).abs() < 0.3);
    assert!((extended.steps[result.steps.len() - 1].load_factor - 10.0).abs() < 1e-10);
}

#[test]
fn test_pushover_fiber_hinge_softens_at_drift_target() {
    let model = single_column_model(30.0, 10_000.0);
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);
    let result = pushover_analysis_recording::<crate::mechanics::Mechanics>(
        &model,
        &dofmap,
        &reducer,
        SeismicDir::X,
        40,
        PushoverTarget::default(),
        &model.combinations[0].terms,
        DuctilityMethod::default(),
    )
    .expect("fiber pushover should run");

    let last = result.steps.last().expect("収束ステップがあること");
    let angle = last.story_drifts[0].abs() / 3000.0;
    assert!(
        angle >= (1.0 / 150.0) * 0.999,
        "層間変形角 1/150 に到達して打ち切られること: {angle:.6}"
    );
    assert!(
        !result.hinges.is_empty(),
        "目標到達までにヒンジが発生すること"
    );

    let curve = &result.capacity_curve;
    let first = curve
        .iter()
        .find(|p| p.roof_disp > 1e-9)
        .expect("変位が生じた点");
    let k0 = first.base_shear / first.roof_disp;
    let (p1, p2) = (&curve[curve.len() - 2], &curve[curve.len() - 1]);
    let ddisp = p2.roof_disp - p1.roof_disp;
    assert!(ddisp > 1e-9, "最終区間で変位が進んでいること");
    let kt = (p2.base_shear - p1.base_shear) / ddisp;
    assert!(
        kt < 0.5 * k0,
        "ファイバー柱でも降伏後の接線剛性が初期剛性の 1/2 未満へ低下すること: k0={k0:.2}, kt={kt:.2}"
    );
    let vp = 1.1 * 30.0 * (100.0 * 100.0 * 100.0 / 4.0) / 3000.0;
    assert!(
        result.qu < vp * 1.3,
        "Qu={:.1} が全塑性崩壊荷重 Vp={:.1} を大きく超えないこと",
        result.qu,
        vp
    );
}

#[test]
fn test_pushover_wall_flexural_yield_softens() {
    let model = prepared_wall_story_model_with(1000.0, 300_000.0);
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);
    let result = pushover_analysis_recording::<crate::mechanics::Mechanics>(
        &model,
        &dofmap,
        &reducer,
        SeismicDir::X,
        40,
        PushoverTarget {
            max_disp: None,
            max_drift_angle: Some(1.0 / 360.0),
            min_stiffness_ratio: None,
        },
        &model.combinations[0].terms,
        DuctilityMethod::default(),
    )
    .expect("細長壁の増分解析が完走すること");
    assert_wall_committed_history(&result);
    let last = result.steps.last().expect("収束ステップがあること");
    assert!(
        last.story_drifts[0].abs() / 3000.0 >= (1.0 / 360.0) * 0.999,
        "層間変形角 1/360 に到達すること: {:.6}",
        last.story_drifts[0].abs() / 3000.0
    );
    let curve = &result.capacity_curve;
    let first = curve
        .iter()
        .find(|p| p.roof_disp > 1e-9)
        .expect("変位が生じた点");
    let k0 = first.base_shear / first.roof_disp;
    let (p1, p2) = (&curve[curve.len() - 2], &curve[curve.len() - 1]);
    let ddisp = p2.roof_disp - p1.roof_disp;
    assert!(ddisp > 1e-9, "最終区間で変位が進んでいること");
    let kt = (p2.base_shear - p1.base_shear) / ddisp;
    assert!(
        kt < 0.5 * k0,
        "細長壁の曲げ降伏で接線剛性が低下すること: k0={k0:.2}, kt={kt:.2}"
    );
    assert!(
        result.qu < 0.7 * k0 * p2.roof_disp,
        "Qu={:.1} が弾性外挿 {:.1} より有意に小さいこと",
        result.qu,
        k0 * p2.roof_disp
    );
}

#[test]
fn test_pushover_singular_tangent_reports_dof_diagnosis() {
    let mut model = single_column_model(235.0, 100_000.0);
    model.sections[0].j = 0.0;
    model.nodes[1].restraint = Dof6Mask::FREE;
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);
    let err = pushover_analysis_recording_signed::<crate::mechanics::Mechanics>(
        &model,
        &dofmap,
        &reducer,
        SeismicDir::X,
        PushoverSign::Positive,
        10,
        PushoverTarget::from_max_disp(50.0),
        &[],
        DuctilityMethod::default(),
    )
    .expect_err("特異なモデルは診断付きで停止する");
    let PushoverError::Analysis(err) = err else {
        panic!("{err}");
    };
    assert!(
        err.contains("初期接線剛性") && err.contains("剛性がありません") && err.contains("節点 1"),
        "自由度を名指しした診断になっていない: {err}"
    );
    assert!(
        !err.contains("NotPositiveDefinite"),
        "ソルバ内部表現がそのまま露出している: {err}"
    );
}

#[test]
fn perfectly_plastic_column_stops_with_equilibrated_steps_below_plastic_capacity() {
    let model = single_column_model(0.5, 100.0);
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);
    let result = pushover_analysis_recording::<crate::mechanics::Mechanics>(
        &model,
        &dofmap,
        &reducer,
        SeismicDir::X,
        20,
        PushoverTarget::from_max_disp(200.0),
        &[],
        DuctilityMethod::default(),
    )
    .unwrap();
    assert!(
        matches!(
            result.termination,
            PushoverTermination::TargetResolutionLimit { .. }
        ),
        "{:?}",
        result.termination
    );
    assert!(result.steps.last().unwrap().top_disp < 200.0);
    let history = result
        .member_history
        .iter()
        .find(|h| h.elem == ElemId(0))
        .unwrap();
    assert_eq!(history.records.len(), result.steps.len());
    let confirmed = result.confirmed_history.as_ref().unwrap();
    for (i, (step, member)) in result.steps.iter().zip(&history.records).enumerate() {
        let applied_shear = 20.0 * step.load_factor;
        assert!((step.base_shear - applied_shear).abs() < 0.01, "{step:?}");
        let base_moment = f64::from(member.my_i).hypot(f64::from(member.mz_i));
        let tip_moment = f64::from(member.my_j).hypot(f64::from(member.mz_j));
        let response = &confirmed[i].members[0];
        let actual_nmm = response.m_strong.hypot(response.m_weak);
        let expected_nmm = applied_shear.abs() * 3000.0;
        assert!(
            (actual_nmm - expected_nmm).abs() < 1.0,
            "{actual_nmm} {expected_nmm}"
        );
        assert!((base_moment - actual_nmm).abs() <= actual_nmm * f64::from(f32::EPSILON));
        assert!(tip_moment < 1.0);
        assert!(member.n_ends.into_iter().all(|n| n.abs() < 0.01));
    }
    assert!(result
        .fiber_states
        .iter()
        .flat_map(|(_, sections)| sections)
        .flat_map(|section| &section.fibers)
        .any(|fiber| fiber.yield_ratio > 1.0));
    // 100 mm角の全塑性曲げ耐力 0.5×100³/4 N·mm を柱高 3000 mm で割る。
    let last = result.steps.last().unwrap().base_shear;
    assert!((41.5..=41.6667).contains(&last), "{last}");
}

#[test]
fn pushover_standard_load_rejects_invalid_weight_and_unverified_penthouse() {
    for weight in [-1.0, f64::NAN, f64::INFINITY] {
        let model = spring_column_model(1000.0, None, weight);
        let dofmap = DofMap::build(&model);
        let reducer = Reducer::build(&model, &dofmap);
        let error = pushover_analysis::<crate::mechanics::Mechanics>(
            &model,
            &dofmap,
            &reducer,
            SeismicDir::X,
            4,
            0.0,
            &model.combinations[0].terms,
        )
        .unwrap_err();
        assert!(error.contains("重量"), "{error}");
    }
    let mut model = spring_column_model(1000.0, None, 100_000.0);
    model.stories[1].level_kind = sepika_core::model::StoryLevelKind::Penthouse { k: 1.0 };
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);
    let error = pushover_analysis::<crate::mechanics::Mechanics>(
        &model,
        &dofmap,
        &reducer,
        SeismicDir::X,
        4,
        0.0,
        &model.combinations[0].terms,
    )
    .unwrap_err();
    assert!(error.contains("未検証"), "{error}");
}

#[test]
fn pushover_standard_basement_load_preserves_hand_resultant() {
    let mut model = spring_column_model(1000.0, None, 100_000.0);
    model.stories[1].level_kind = sepika_core::model::StoryLevelKind::Basement { depth_mm: 0.0 };
    let mut node = model.nodes[1].clone();
    node.id = NodeId(2);
    node.story = Some(StoryId(2));
    model.nodes.push(node);
    let mut story = model.stories[1].clone();
    story.id = StoryId(2);
    story.elevation = Some(6000.0);
    story.node_ids = vec![NodeId(2)];
    story.level_kind = Default::default();
    model.stories.push(story);
    let mut element = model.elements[0].clone();
    element.id = ElemId(1);
    element.nodes = smallvec::smallvec![NodeId(0), NodeId(2)];
    model.elements.push(element);
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);
    let result = pushover_analysis::<crate::mechanics::Mechanics>(
        &model,
        &dofmap,
        &reducer,
        SeismicDir::X,
        4,
        0.0,
        &model.combinations[0].terms,
    )
    .unwrap();
    let last = result.capacity_curve.last().unwrap();
    assert!(
        (last.base_shear - 30_000.0).abs() < 1e-6,
        "{}",
        last.base_shear
    );
    assert!((last.roof_disp - 20.0).abs() < 1e-8, "{}", last.roof_disp);

    let mut node = model.nodes[2].clone();
    node.id = NodeId(3);
    model.nodes.push(node);
    model.stories[2].node_ids.push(NodeId(3));
    let mut spring = model.elements[1].clone();
    spring.id = ElemId(2);
    spring.nodes = smallvec::smallvec![NodeId(0), NodeId(3)];
    model.elements.push(spring);
    for (master, weight, ci_override) in [
        (NodeId(2), 70_000.0, None),
        (NodeId(3), 30_000.0, Some(0.3)),
    ] {
        model
            .constraints
            .push(sepika_core::model::Constraint::RigidDiaphragm {
                story: StoryId(2),
                master,
                slaves: vec![],
                weight: Some(weight),
                ci_override,
            });
    }
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);
    let result = pushover_analysis::<crate::mechanics::Mechanics>(
        &model,
        &dofmap,
        &reducer,
        SeismicDir::X,
        4,
        0.0,
        &model.combinations[0].terms,
    )
    .unwrap();
    // 主系統14kN＋指定Ci副系統9kN＋地下10kN。
    assert!((result.capacity_curve.last().unwrap().base_shear - 33_000.0).abs() < 1e-6);
}

#[test]
fn pushover_rejects_inconsistent_common_ground_from_basement_depths() {
    let mut model = spring_column_model(1000.0, None, 100_000.0);
    let node_template = model.nodes[1].clone();
    let story_template = model.stories[1].clone();
    let spring_template = model.elements[0].clone();
    model.nodes.truncate(1);
    model.stories.truncate(1);
    model.elements.clear();
    model.stories[0].elevation = Some(-9000.0);
    model.nodes[0].coord[2] = -9000.0;
    for (i, elevation) in [-6000.0, -3000.0, 6000.0, 12000.0].into_iter().enumerate() {
        let id = (i + 1) as u32;
        let mut node = node_template.clone();
        node.id = NodeId(id);
        node.story = Some(StoryId(id));
        node.coord[2] = -9000.0;
        model.nodes.push(node);
        let mut story = story_template.clone();
        story.id = StoryId(id);
        story.name = format!("floor{id}");
        story.elevation = Some(elevation);
        story.node_ids = vec![NodeId(id)];
        if i < 2 {
            story.level_kind = sepika_core::model::StoryLevelKind::Basement {
                depth_mm: -elevation,
            };
        }
        model.stories.push(story);
        let mut spring = spring_template.clone();
        spring.id = ElemId(i as u32);
        spring.nodes = smallvec::smallvec![NodeId(0), NodeId(id)];
        model.elements.push(spring);
    }
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);
    let result = pushover_analysis::<crate::mechanics::Mechanics>(
        &model,
        &dofmap,
        &reducer,
        SeismicDir::X,
        4,
        0.0,
        &model.combinations[0].terms,
    )
    .unwrap();
    assert!((result.capacity_curve.last().unwrap().base_shear - 57_750.0).abs() < 1e-6);
    model.stories[1].level_kind = sepika_core::model::StoryLevelKind::Basement { depth_mm: 9000.0 };
    assert!(pushover_analysis::<crate::mechanics::Mechanics>(
        &model,
        &dofmap,
        &reducer,
        SeismicDir::X,
        4,
        0.0,
        &model.combinations[0].terms,
    )
    .unwrap_err()
    .contains("GL"));
    model.stories[1].level_kind = sepika_core::model::StoryLevelKind::Basement { depth_mm: 6000.0 };
    model.stories[3].elevation = Some(15_000.0);
    model.stories[4].elevation = Some(30_000.0);
    model.stories[3].structure = sepika_core::model::StoryStructure::S;
    let result = pushover_analysis::<crate::mechanics::Mechanics>(
        &model,
        &dofmap,
        &reducer,
        SeismicDir::X,
        4,
        0.0,
        &model.combinations[0].terms,
    )
    .unwrap();
    assert!((result.capacity_curve.last().unwrap().base_shear - 57_250.0).abs() < 1e-6);
}

fn assert_wall_committed_history(result: &PushoverResult) {
    let history = result.wall_history.as_ref().expect("壁確定履歴");
    assert_eq!(history.len(), result.steps.len());
    assert!(
        !result.member_response.iter().any(|r| r.elem == ElemId(0)),
        "線材集合へ壁を含めない"
    );
    for (step, record) in history.iter().enumerate() {
        assert_eq!(record.step, step as u32);
        let wall = record.response.as_ref().expect("矩形壁の確定応答");
        assert!(wall.virtual_column.is_some());
        assert!(wall.material_shear_strain.is_none());
        assert!(wall.line_events.is_none());
        for residual in wall.equilibrium_residual.force_n {
            assert!(residual.abs() < 1e-4);
        }
        for residual in wall.equilibrium_residual.moment_nmm {
            assert!(residual.abs() < 0.1);
        }
        assert!(
            (wall.chord_rotation_rad - result.steps[step].story_drifts[0] / 3000.0).abs() < 1e-9
        );
    }
    let first = history.first().unwrap().response.as_ref().unwrap();
    let last = history.last().unwrap().response.as_ref().unwrap();
    assert!(first.qw_n.abs() < 0.5 * last.qw_n.abs());
    assert!(last.qw_n.abs() > 100.0);
    assert!(last.delta_wall_mm > first.delta_wall_mm);
    assert!(result
        .wall_response_at(ElemId(0), result.steps.len() as u32)
        .is_err());
    assert!(result.hinges.iter().all(|h| h.elem != ElemId(0)));
    assert!(result.shear_yields.iter().all(|e| e.elem != ElemId(0)));
}

#[test]
fn checked_fiber_trial_failures_reach_public_pushover_with_element_and_phase() {
    let kind = ElementKind::Beam;
    let mut model = single_column_model(235.0, 1e307);
    model.elements[0].kind = kind;
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);
    let error = pushover_analysis::<crate::mechanics::Mechanics>(
        &model,
        &dofmap,
        &reducer,
        SeismicDir::X,
        2,
        0.0,
        &model.combinations[0].terms,
    )
    .unwrap_err();
    assert!(error.contains("増分解析・荷重制御"), "{kind:?}: {error}");
    assert!(
        error.contains("ElemId(0)") && error.contains("構成則"),
        "{error}"
    );
    assert!(
        !error.contains("NotPositiveDefinite") && !error.contains("factor:"),
        "{error}"
    );
}

#[test]
fn public_pushover_rejects_finite_f64_responses_that_overflow_member_history() {
    let kind = ElementKind::Beam;
    let weight = 1e139;
    // 履歴の数値範囲を調べるので、載荷中に部材耐力で頭打ちにしない。
    let mut model = single_column_model(1.0e150, weight);
    model.elements[0].kind = kind;
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);
    let error = pushover_analysis::<crate::mechanics::Mechanics>(
        &model,
        &dofmap,
        &reducer,
        SeismicDir::X,
        2,
        0.0,
        &model.combinations[0].terms,
    )
    .unwrap_err();
    println!("kind={kind:?} weight={weight:e} status=Err {error}");
    for expected in [
        "増分解析・部材履歴",
        "step=0",
        "ElemId(0)",
        "f32 変換で有限範囲を超えました",
    ] {
        assert!(error.contains(expected), "{kind:?}: {error}");
    }
    assert!(
        [
            "n_i",
            "n_j",
            "my_i",
            "mz_i",
            "my_j",
            "mz_j",
            "ry_i",
            "rz_i",
            "ry_j",
            "rz_j",
            "spring_rz_i",
            "spring_rz_j",
        ]
        .iter()
        .any(|component| error.contains(&format!("の {component}="))),
        "{kind:?}: {error}"
    );
}

#[test]
fn public_pushover_preserves_finite_member_history_and_step_alignment() {
    let kind = ElementKind::Beam;
    let mut model = single_column_model(235.0, 80_000.0);
    model.elements[0].kind = kind;
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);
    let result = pushover_analysis::<crate::mechanics::Mechanics>(
        &model,
        &dofmap,
        &reducer,
        SeismicDir::X,
        2,
        0.0,
        &model.combinations[0].terms,
    )
    .unwrap();
    println!(
        "kind={kind:?} weight=80000 status=Ok termination={:?} history={:?}",
        result.termination, result.member_history
    );
    assert_eq!(
        result.termination,
        PushoverTermination::LambdaCap { lambda: 1.0 }
    );
    assert_eq!(result.steps.len(), 2);
    assert_eq!(result.member_history.len(), 1);
    let history = &result.member_history[0];
    assert_eq!(history.elem, ElemId(0));
    assert_eq!(history.records.len(), result.steps.len());
    for (record, step) in history.records.iter().zip(&result.steps) {
        assert!([
            record.n_ends[0],
            record.n_ends[1],
            record.my_i,
            record.mz_i,
            record.my_j,
            record.mz_j,
            record.ry_i,
            record.rz_i,
            record.ry_j,
            record.rz_j,
            record.spring_rz_i,
            record.spring_rz_j
        ]
        .iter()
        .all(|v| v.is_finite()));
        assert!((f64::from(record.mz_i) + step.base_shear * 3000.0).abs() < 10.0);
        assert_eq!(record.rz_i, (-step.top_disp / 3000.0) as f32);
        assert_eq!([record.spring_rz_i, record.spring_rz_j], [0.0, 0.0]);
    }
}

#[test]
fn invalid_shear_modulus_is_a_public_pushover_input_error_before_factory_construction() {
    let kind = ElementKind::Beam;
    for (shear, poisson) in [
        (Some(f64::NAN), 0.3),
        (Some(f64::INFINITY), 0.3),
        (Some(-1.0), 0.3),
        (Some(0.0), 0.3),
        (None, -1.0),
        (None, -2.0),
    ] {
        let mut model = single_column_model(235.0, 100_000.0);
        model.elements[0].kind = kind;
        model.materials[0].shear = shear;
        model.materials[0].poisson = poisson;
        let dofmap = DofMap::build(&model);
        let reducer = Reducer::build(&model, &dofmap);
        let expected =
            match sepika_element::frame::beam::BeamElement::try_new(&model.elements[0], &model) {
                Ok(_) => panic!("不正Gが受理された"),
                Err(error) => error,
            };
        let error = pushover_analysis::<crate::mechanics::Mechanics>(
            &model,
            &dofmap,
            &reducer,
            SeismicDir::X,
            2,
            0.0,
            &model.combinations[0].terms,
        )
        .unwrap_err();
        assert!(error.contains(&expected), "{error}");
    }
}

#[test]
fn 接線剛性による終了理由は数値的な打切りとして説明する() {
    let termination = PushoverTermination::TangentSingular { load_factor: 1.25 };
    assert_eq!(
        termination.describe(),
        "接線剛性の数値的な特異性・精度限界により打ち切り（最終確定 λ=1.250）"
    );
    assert!(termination.is_premature());
}

#[test]
fn inclined_steel_brace_limits_transmitted_axial_force_in_a_frame() {
    use sepika_core::model::FrameSectionUse;
    for (base_x_mm, expected_n) in [(-4000., 4700.), (4000., -824.5971)] {
        let mut model = single_column_model(235., 80000.);
        let mut base = model.nodes[0].clone();
        base.id = sepika_core::ids::NodeId(2);
        base.coord[0] = base_x_mm;
        let mut brace = model.elements[0].clone();
        brace.id = ElemId(1);
        brace.kind = ElementKind::Brace;
        brace.nodes[0] = base.id;
        brace.local_axis.ref_vector = [0., 1., 0.];
        let mut section = model.sections[0].clone();
        section.id = sepika_core::ids::SectionId(1);
        section.frame_use = Some(FrameSectionUse::Brace);
        section.area = 20.;
        section.iy = 50000.;
        section.iz = 50000.;
        brace.section = Some(section.id);
        model.nodes.push(base);
        model.sections.push(section);
        model.elements.push(brace);
        let map = DofMap::build(&model);
        let reducer = Reducer::build(&model, &map);
        let run = || {
            pushover_analysis_recording::<crate::mechanics::Mechanics>(
                &model,
                &map,
                &reducer,
                SeismicDir::X,
                100,
                PushoverTarget::from_max_disp(12.),
                &[],
                DuctilityMethod::FirstYield,
            )
        };
        let result = run().unwrap();
        let brace = result
            .member_response
            .iter()
            .find(|h| h.elem == ElemId(1))
            .unwrap();
        assert!(matches!(
            result.termination,
            PushoverTermination::TargetReached
        ));
        let expected_horizontal_n = f64::abs(expected_n) * 0.8;
        assert!(
            (brace.horizontal_force - expected_horizontal_n).abs() < 0.01,
            "{brace:?}"
        );
        model.sections[1].iy = 0.;
        let err = pushover_analysis::<crate::mechanics::Mechanics>(
            &model,
            &map,
            &reducer,
            SeismicDir::X,
            2,
            0.,
            &[],
        )
        .unwrap_err();
        assert!(err.contains("Iy"), "{err}");
    }
}

#[test]
fn xyz_brace_public_pushover_rejects_invalid_geometry_without_panicking() {
    for case in 0..5 {
        let mut model = single_column_model(235.0, 80000.0);
        model.elements[0].kind = ElementKind::Brace;
        model.sections[0].frame_use = Some(sepika_core::model::FrameSectionUse::Brace);
        let map = DofMap::build(&model);
        let reducer = Reducer::build(&model, &map);
        match case {
            0 => model.elements[0].nodes[0] = sepika_core::ids::NodeId(99),
            1 => model.elements[0].nodes.clear(),
            2 => model.elements[0].end_offsets_mm[0][0] = f64::NAN,
            3 => {
                model.elements[0].end_offsets_mm[1] =
                    sepika_core::geom::vec3::sub(model.nodes[0].coord, model.nodes[1].coord)
            }
            _ => model.elements[0].local_axis.ref_vector = [f64::INFINITY, 0.0, 0.0],
        }
        let result = pushover_analysis_recording::<crate::mechanics::Mechanics>(
            &model,
            &map,
            &reducer,
            SeismicDir::X,
            1,
            PushoverTarget::from_max_disp(1.0),
            &[],
            DuctilityMethod::FirstYield,
        );
        let error = result.unwrap_err();
        assert!(
            error.contains(["節点", "節点", "偏心", "実材軸長", "局所"][case]),
            "{case}: {error}"
        );
    }
}
