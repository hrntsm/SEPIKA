use super::*;

mod timeline;

use crate::common::constraint::Reducer;
use crate::dynamic::damping::{Damping, DampingAccumulation, StiffnessKind};
use sepika_core::dof::{Dof6Mask, DofMap};
use sepika_core::ids::{ElemId, MaterialId, NodeId, SectionId};
use sepika_core::model::{
    ElementData, ElementKind, EndCondition, ForceRegime, LocalAxis, Material, MaterialCategory,
    Model, Node, Section,
};

/// Ux のみ自由。
const FREE_UX: Dof6Mask = Dof6Mask(0b111110);

/// Uy のみ自由（Y 方向専用モデル用）。
const FREE_UY: Dof6Mask = Dof6Mask(0b111101);

/// SDOF: m=1.0 N·s²/mm, k=1000 N/mm。
/// ω = √(k/m) = 31.6228 rad/s, T = 0.198692 s。
///
/// 弾性ばねを模擬する検証モデルのため、降伏強度は塑性化しない十分大きな値
/// （`fy = 1e10`。`fiber_column_model(1e10)` と同じ扱い）とする。非線形解析は
/// 材料強度が未入力の部材（＝耐力を算定できず降伏しない部材）を
/// `factory::ensure_nonlinear_input` で拒否するため、`fy`・`Fc` のいずれかが要る。
fn sdof_model() -> Model {
    let k = 1000.0_f64;
    let m = 1.0_f64;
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
                coord: [1000.0, 0.0, 0.0],
                restraint: FREE_UX,
                mass: Some([m, 0.0, 0.0, 0.0, 0.0, 0.0]),
                story: None,
                support_spring: None,
            },
        ],
        elements: vec![ElementData {
            id: ElemId(1),
            kind: ElementKind::Beam,
            nodes: smallvec::smallvec![NodeId(0), NodeId(1)],
            section: Some(SectionId(0)),
            local_axis: LocalAxis {
                ref_vector: [0.0, 0.0, 1.0],
            },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime: ForceRegime::Fiber,
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        }],
        sections: vec![Section {
            frame_use: Some(sepika_core::model::FrameSectionUse::Girder),
            id: SectionId(0),
            name: "spring".into(),
            area: 1.0,
            iy: 1.0,
            iz: 1.0,
            j: 1.0,
            depth: 1.0,
            width: 1.0,
            as_y: 1e12,
            as_z: 1e12,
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
            name: "mat".into(),
            category: MaterialCategory::Steel,
            young: k * 1000.0 / 1.0,
            poisson: 0.0,
            density: 0.0,
            shear: None,
            fc: None,
            fy: Some(1e10),
        }],
        ..Default::default()
    }
}

/// SDOF（Y 方向自由度のみ）: `sdof_model()` と同形状・同剛性の梁を、
/// 拘束を Uy のみ自由に変えたもの。Y 方向加振時の記録方向自動選択を
/// 検証するために使う。
fn sdof_model_y() -> Model {
    let mut model = sdof_model();
    model.nodes[1].restraint = FREE_UY;
    model.nodes[1].mass = Some([0.0, 1.0, 0.0, 0.0, 0.0, 0.0]);
    model
}

fn zero_wave(dt: f64, n_steps: usize) -> GroundMotion {
    GroundMotion {
        dt,
        accel_x: vec![0.0; n_steps + 1],
        accel_y: None,
    }
}

/// SDOF 自由振動の解析解: u(t) = e^{−ζωt}(cos ωd t + (ζω/ωd) sin ωd t)
fn sdof_analytical(t: f64, omega: f64, zeta: f64) -> f64 {
    let omega_d = omega * (1.0 - zeta * zeta).sqrt();
    let decay = (-zeta * omega * t).exp();
    decay * ((omega_d * t).cos() + (zeta * omega / omega_d) * (omega_d * t).sin())
}

#[test]
fn 線形加速度法は線形と非線形の両経路で同じ弾性応答になる() {
    let model = sdof_model();
    let map = DofMap::build(&model);
    let reducer = Reducer::build(&model, &map);
    let mut wave = zero_wave(0.02, 2);
    wave.accel_x[1] = -16000.;
    let method = NewmarkMethod::Linear.config();
    let damping = Damping::StiffnessProportional {
        h: 0.,
        omega: 10.,
        basis: StiffnessKind::Initial,
    };
    let linear = linear_time_history_analysis(
        &model,
        &map,
        &reducer,
        &wave,
        &method,
        &damping,
        &[0.],
        &[0.],
        None,
    )
    .unwrap();
    let nonlinear = nonlinear_time_history_analysis(
        &model,
        &map,
        &reducer,
        &wave,
        &method,
        &damping,
        DampingAccumulation::NonCumulative,
        &[],
        &[],
        NonlinearThCfg::new(20, 1e-8),
    )
    .unwrap();
    // t=0.02 s で変位 1 mm、速度 150 mm/s、加速度 15000 mm/s²。
    for response in [linear.history, nonlinear.history] {
        assert!((response.node_disp[1] - 1.).abs() < 1e-10);
        assert!((response.node_disp[2] - 5.625).abs() < 1e-10);
    }
}

#[test]
fn test_sdof_free_vibration_matches_analytical() {
    let model = sdof_model();
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);

    let omega = (1000.0_f64 / 1.0).sqrt();
    let zeta = 0.02;
    let damping = Damping::StiffnessProportional {
        h: zeta,
        omega,
        basis: StiffnessKind::Initial,
    };

    let dt = 0.0002;
    let total_time = 0.2;
    let n_steps = (total_time / dt) as usize;
    let wave = zero_wave(dt, n_steps);
    let newmark = NewmarkCfg {
        beta: 0.25,
        gamma: 0.5,
        dt,
    };

    let result = linear_time_history_analysis(
        &model,
        &dofmap,
        &reducer,
        &wave,
        &newmark,
        &damping,
        &[1.0],
        &[0.0],
        Some(1),
    )
    .expect("time history should converge");

    assert!(!result.nonlinear);
    assert!(!result.applied_long_term);
    assert_eq!(result.time.len(), n_steps + 1);
    assert!((result.time.last().copied().unwrap_or(0.0) - total_time).abs() < 1e-9);

    // 平均加速度法の1周期の積分誤差は10⁻³程度あり、丸め誤差だけでは許容幅が足りない。
    let recording = result.recording.expect("recording");
    assert_eq!(recording.frame_time.len(), n_steps + 1);
    for (frame, &t) in recording.frame_time.iter().enumerate() {
        let u_num = recording.node_disp[frame][1][0];
        let u_ana = sdof_analytical(t, omega, zeta);
        assert!(
            (u_num - u_ana).abs() < 5e-3,
            "t={t}: numerical {u_num} vs analytical {u_ana}"
        );
    }
    assert!((result.peak_disp[1][0] - 1.0).abs() < 1e-9);
}

#[test]
fn test_2dof_mode_superposition_consistency() {
    let k = 1000.0_f64;
    let m = 1.0_f64;
    let mut model = sdof_model();
    model.materials[0].fy = None;
    let mut top = model.nodes[1].clone();
    top.id = NodeId(2);
    top.coord = [2000.0, 0.0, 0.0];
    model.nodes.push(top);
    let mut upper_spring = model.elements[0].clone();
    upper_spring.id = ElemId(2);
    upper_spring.nodes = smallvec::smallvec![NodeId(1), NodeId(2)];
    model.elements.push(upper_spring);
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);

    // 1次モード: λ1 = (k/m)(3-√5)/2, φ2/φ1 = k/(k-λ1) ≈ 1.618
    let lam1 = (k / m) * (3.0 - 5.0_f64.sqrt()) / 2.0;
    let omega1 = lam1.sqrt();
    let phi_ratio = k / (k - lam1);

    let damping = Damping::StiffnessProportional {
        h: 0.02,
        omega: omega1,
        basis: StiffnessKind::Initial,
    };

    let dt = 0.0002;
    let n_steps = 500;
    let wave = zero_wave(dt, n_steps);
    let newmark = NewmarkCfg {
        beta: 0.25,
        gamma: 0.5,
        dt,
    };

    let result = linear_time_history_analysis(
        &model,
        &dofmap,
        &reducer,
        &wave,
        &newmark,
        &damping,
        &[1.0, phi_ratio],
        &[0.0, 0.0],
        None,
    )
    .expect("mode superposition test");

    let peak_ratio = result.peak_disp[2][0] / result.peak_disp[1][0];
    assert!(
        (peak_ratio - phi_ratio).abs() / phi_ratio < 0.01,
        "peak ratio {} should match 1st mode shape ratio {} within 1%",
        peak_ratio,
        phi_ratio
    );

    let recording = result.recording.unwrap();
    let final_disp = recording.node_disp.last().unwrap();
    let final_ratio = final_disp[2][0].abs() / final_disp[1][0].abs();
    assert!(
        (final_ratio - phi_ratio).abs() / phi_ratio < 0.02,
        "final disp ratio {} should match mode shape ratio {} within 2%",
        final_ratio,
        phi_ratio
    );
}

#[test]
fn test_newmark_schemes_in_stable_ranges() {
    let model = sdof_model();
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);
    let damping = Damping::StiffnessProportional {
        h: 0.02,
        omega: 1000.0_f64.sqrt(),
        basis: StiffnessKind::Initial,
    };
    for (beta, dt, n_steps) in [(0.25, 1.0, 10), (1.0 / 6.0, 0.01, 100)] {
        let result = linear_time_history_analysis(
            &model,
            &dofmap,
            &reducer,
            &zero_wave(dt, n_steps),
            &NewmarkCfg {
                beta,
                gamma: 0.5,
                dt,
            },
            &damping,
            &[1.0],
            &[0.0],
            None,
        )
        .expect("Newmark scheme should remain stable in its tested range");
        let peak = result.peak_disp[1][0];
        assert!(
            peak.is_finite() && peak < 1e6,
            "beta={beta}, dt={dt}, peak={peak}"
        );
    }
}

#[test]
fn test_y_direction_wave_selects_y_record_dir() {
    let model = sdof_model_y();
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);

    let omega = (1000.0_f64 / 1.0).sqrt();
    let damping = Damping::StiffnessProportional {
        h: 0.02,
        omega,
        basis: StiffnessKind::Initial,
    };

    let dt = 0.001;
    let n_steps = 500;
    let accel_y: Vec<f64> = (0..n_steps)
        .map(|i| {
            let t = i as f64 * dt;
            500.0 * (2.0 * std::f64::consts::PI * 2.0 * t).sin()
        })
        .collect();
    let wave = GroundMotion {
        dt,
        accel_x: vec![0.0; n_steps],
        accel_y: Some(accel_y),
    };
    let newmark = NewmarkCfg {
        beta: 0.25,
        gamma: 0.5,
        dt,
    };

    let linear = linear_time_history_analysis(
        &model,
        &dofmap,
        &reducer,
        &wave,
        &newmark,
        &damping,
        &[0.0],
        &[0.0],
        None,
    )
    .expect("Y-direction time history should converge");
    let nonlinear = nonlinear_time_history_analysis(
        &model,
        &dofmap,
        &reducer,
        &wave,
        &newmark,
        &damping,
        DampingAccumulation::Cumulative,
        &[0.0],
        &[0.0],
        NonlinearThCfg {
            apply_long_term: false,
            ..Default::default()
        },
    )
    .expect("Y-direction nonlinear time history should converge");

    for result in [linear, nonlinear] {
        assert!(result.history.record_dir_y);
        assert_eq!(result.history.node, Some(NodeId(1)));
        assert!(result.history.node_disp.iter().any(|v| v.abs() > 1e-6));
        assert_eq!(result.peak_disp[1][0], 0.0);
        assert!(result.peak_disp[1][1] > 0.0);
    }
}

use sepika_core::ids::StoryId;
use sepika_core::model::Story;

fn fiber_column_model(fy: f64) -> Model {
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
                restraint: Dof6Mask(0b111110),
                mass: Some([1.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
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
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        }],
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
            Story {
                wall_weights: Vec::new(),
                level_kind: Default::default(),
                structure: Default::default(),
                id: StoryId(0),
                name: "1F".to_string(),
                elevation: Some(0.0),
                sl_offset_mm: Some(0.0),
                node_ids: vec![NodeId(0)],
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
                id: StoryId(1),
                name: "2F".to_string(),
                elevation: Some(3000.0),
                sl_offset_mm: Some(0.0),
                node_ids: vec![NodeId(1)],
                seismic_weight: Some(10000.0),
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
fn test_nonlinear_time_history_sdof_elastic() {
    let model = fiber_column_model(1e10);
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);

    let m_free = assemble_global_m(&model, &dofmap, MassOption::Consistent).unwrap();
    let k_free = assemble_global_k(&model, &dofmap);
    let m_red_lin = reducer.reduce_k(&m_free);
    let k_red_lin = reducer.reduce_k(&k_free);

    let k_val = *k_red_lin.get(0, 0).unwrap_or(&0.0);
    let m_val = *m_red_lin.get(0, 0).unwrap_or(&0.0);
    let omega = (k_val / m_val).sqrt();

    let damping = Damping::StiffnessProportional {
        h: 0.02,
        omega,
        basis: StiffnessKind::Initial,
    };

    let dt = 0.001;
    let n_steps = 100;
    let wave = zero_wave(dt, n_steps);
    let newmark = NewmarkCfg {
        beta: 0.25,
        gamma: 0.5,
        dt,
    };

    let result_nl = nonlinear_time_history_analysis(
        &model,
        &dofmap,
        &reducer,
        &wave,
        &newmark,
        &damping,
        DampingAccumulation::NonCumulative,
        &[1.0],
        &[0.0],
        NonlinearThCfg::new(20, 1e-6),
    )
    .expect("nonlinear elastic should converge");

    let result_lin = linear_time_history_analysis(
        &model,
        &dofmap,
        &reducer,
        &wave,
        &newmark,
        &damping,
        &[1.0],
        &[0.0],
        None,
    )
    .expect("linear should run");

    assert_eq!(result_nl.time.len(), n_steps + 1);
    assert_eq!(result_nl.time, result_lin.time);
    assert_eq!(result_lin.history.node_disp.len(), n_steps + 1);
    assert_eq!(result_nl.history.node_disp.len(), n_steps + 1);
    let peak_nl = result_nl.peak_disp[1][0];
    let peak_lin = result_lin.peak_disp[1][0];
    assert!(
        (peak_nl - peak_lin).abs() / peak_lin.max(1e-6) < 0.05,
        "nonlinear peak={peak_nl}, linear peak={peak_lin}"
    );
    let tolerance = result_lin.peak_disp[1][0].max(1e-6) * 0.05;
    for (&nonlinear, &linear) in result_nl
        .history
        .node_disp
        .iter()
        .zip(&result_lin.history.node_disp)
    {
        assert!(
            (nonlinear - linear).abs() < tolerance,
            "nonlinear={nonlinear}, linear={linear}"
        );
    }
}

#[test]
fn test_nonlinear_time_history_extended_damping_models_run() {
    let base = fiber_column_model(100.0);
    let dofmap0 = DofMap::build(&base);
    let reducer0 = Reducer::build(&base, &dofmap0);
    let m_red =
        reducer0.reduce_k(&assemble_global_m(&base, &dofmap0, MassOption::Consistent).unwrap());
    let k_red = reducer0.reduce_k(&assemble_global_k(&base, &dofmap0));
    let m_val = *m_red.get(0, 0).unwrap_or(&1.0);
    let omega = (*k_red.get(0, 0).unwrap_or(&0.0) / m_val).sqrt();

    let dt = 0.001;
    let n_steps = 30;
    let wave = zero_wave(dt, n_steps);
    let newmark = NewmarkCfg {
        beta: 0.25,
        gamma: 0.5,
        dt,
    };

    let dampings = [
        Damping::StiffnessProportional {
            h: 0.05,
            omega,
            basis: StiffnessKind::Initial,
        },
        Damping::StiffnessProportional {
            h: 0.05,
            omega,
            basis: StiffnessKind::Tangent,
        },
        Damping::StiffnessProportional {
            basis: StiffnessKind::TangentConstantH,
            h: 0.05,
            omega,
        },
        Damping::modal(&[vec![1.0 / m_val.sqrt()]], &[omega], &[0.05]),
    ];

    for (index, damping) in dampings.iter().enumerate() {
        let result = nonlinear_time_history_analysis(
            &base,
            &dofmap0,
            &reducer0,
            &wave,
            &newmark,
            damping,
            DampingAccumulation::NonCumulative,
            &[50.0],
            &[0.0],
            NonlinearThCfg::new(20, 1e-6),
        )
        .expect("extended damping nonlinear TH should converge");
        // 減衰則の共通化前の立体架構で、30 ステップ後に得た節点変位 [mm] とベースシア [N]。
        let (disp_mm, shear_n) = [
            (43.106726628535, 10290.082527),
            (43.106414639348, 10300.579727),
            (43.106570576906, 10295.343048),
            (43.106726628535, 10290.082527),
        ][index];
        assert!((result.history.node_disp[n_steps] - disp_mm).abs() < 1e-7);
        assert!((result.history.base_shear[n_steps] - shear_n).abs() < 1e-3);
        assert_eq!(result.time.len(), n_steps + 1);
        assert_eq!(result.history.node_disp.len(), n_steps + 1);
        assert!(result.peak_disp[1][0].is_finite() && result.peak_disp[1][0] >= 1.0);
        assert!(result
            .history
            .node_disp
            .iter()
            .all(|value| value.is_finite()));
    }
}

#[test]
fn test_nonlinear_time_history_cumulative_vs_noncumulative() {
    let base = fiber_column_model(100.0);
    let dof0 = DofMap::build(&base);
    let red0 = Reducer::build(&base, &dof0);
    let m_red = red0.reduce_k(&assemble_global_m(&base, &dof0, MassOption::Consistent).unwrap());
    let k_red = red0.reduce_k(&assemble_global_k(&base, &dof0));
    let omega = (*k_red.get(0, 0).unwrap_or(&0.0) / *m_red.get(0, 0).unwrap_or(&1.0)).sqrt();
    let dt = 0.001;
    let n_steps = 30;
    let wave = zero_wave(dt, n_steps);
    let newmark = NewmarkCfg {
        beta: 0.25,
        gamma: 0.5,
        dt,
    };

    let run = |damping: &Damping, acc: DampingAccumulation| {
        nonlinear_time_history_analysis(
            &base,
            &dof0,
            &red0,
            &wave,
            &newmark,
            damping,
            acc,
            &[50.0],
            &[0.0],
            NonlinearThCfg::new(20, 1e-6),
        )
        .expect("should converge")
    };

    let const_c = Damping::StiffnessProportional {
        h: 0.05,
        omega,
        basis: StiffnessKind::Initial,
    };
    let non = run(&const_c, DampingAccumulation::NonCumulative);
    assert_eq!(non.non_converged_steps, 0);
    assert!(non.peak_disp[1][0].is_finite() && non.peak_disp[1][0] >= 1.0);
    let cum = run(&const_c, DampingAccumulation::Cumulative);
    let non_peak = non.peak_disp[1][0];
    let cum_peak = cum.peak_disp[1][0];
    assert!(
        (non_peak - cum_peak).abs() < non_peak.abs() * 1e-4 + 1e-6,
        "constant C: non peak={non_peak}, cumulative peak={cum_peak}"
    );
    assert_eq!(non.time.len(), n_steps + 1);
    assert_eq!(non.time, cum.time);
    assert_eq!(non.history.node_disp.len(), n_steps + 1);
    assert_eq!(cum.history.node_disp.len(), n_steps + 1);
    let tolerance = non.peak_disp[1][0].abs() * 1e-4 + 1e-6;
    for (&non, &cum) in non.history.node_disp.iter().zip(&cum.history.node_disp) {
        assert!(
            (non - cum).abs() < tolerance,
            "constant C: non={non}, cum={cum}"
        );
    }

    let tangent_c = Damping::StiffnessProportional {
        h: 0.05,
        omega,
        basis: StiffnessKind::Tangent,
    };
    let cum_t = run(&tangent_c, DampingAccumulation::Cumulative);
    assert_eq!(cum_t.time.len(), n_steps + 1);
    assert_eq!(cum_t.history.node_disp.len(), n_steps + 1);
    assert!(cum_t.peak_disp[1][0].is_finite() && cum_t.peak_disp[1][0] >= 1.0);
    assert!(cum_t
        .history
        .node_disp
        .iter()
        .all(|value| value.is_finite()));
}

#[test]
fn test_nonlinear_time_history_convergence() {
    let model = fiber_column_model(100.0);
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);

    let m_free = assemble_global_m(&model, &dofmap, MassOption::Consistent).unwrap();
    let k_free = assemble_global_k(&model, &dofmap);
    let m_red_lin = reducer.reduce_k(&m_free);
    let k_red_lin = reducer.reduce_k(&k_free);

    let k_val = *k_red_lin.get(0, 0).unwrap_or(&0.0);
    let m_val = *m_red_lin.get(0, 0).unwrap_or(&0.0);
    let omega = (k_val / m_val).sqrt();

    let damping = Damping::StiffnessProportional {
        h: 0.05,
        omega,
        basis: StiffnessKind::Initial,
    };

    let dt = 0.001;
    let n_steps = 30;
    let wave = zero_wave(dt, n_steps);
    let newmark = NewmarkCfg {
        beta: 0.25,
        gamma: 0.5,
        dt,
    };

    let result2 = nonlinear_time_history_analysis(
        &model,
        &dofmap,
        &reducer,
        &wave,
        &newmark,
        &damping,
        DampingAccumulation::NonCumulative,
        &[50.0],
        &[0.0],
        NonlinearThCfg::new(1, 1e-6),
    );

    let error = result2
        .expect_err("有限な未収束応答を確定してはいけない")
        .to_string();
    assert!(error.contains("step 1"), "{error}");
    assert!(error.contains("時刻 0.001 s"), "{error}");
    assert!(error.contains("反復上限 1 回"), "{error}");
    assert!(!error.contains("非有限"), "{error}");
}

fn parallel_damper_model() -> Model {
    use sepika_core::model::{DamperAttr, DamperKind, DamperProps, DamperSpec, LoadCfg};
    let mut model = sdof_model();
    let elem = ElemId(2);
    model.elements.push(ElementData {
        id: elem,
        kind: ElementKind::Damper,
        section: None,
        force_regime: ForceRegime::default(),
        ..model.elements[0].clone()
    });
    model.load_cfg = Some(LoadCfg {
        dampers: vec![DamperSpec {
            elem,
            total_weight: 0.,
        }],
        ..Default::default()
    });
    model.damper_attrs.push(DamperAttr {
        elem,
        props: DamperProps {
            kind: DamperKind::HystereticBilinear,
            kd: 1000.,
            qy: 1000.,
            k2_ratio: 0.,
            ..Default::default()
        },
    });
    model
}

#[test]
fn 降伏境界で減衰力が切り替わる三条件を区別し積分法を自動変更しない() {
    use DampingAccumulation::*;
    use StiffnessKind::*;
    let model = parallel_damper_model();
    let map = DofMap::build(&model);
    let reducer = Reducer::build(&model, &map);
    for (basis, acc, div, stop, peak_mm) in [
        (Tangent, Cumulative, 2, 13, 15.46141770),
        (TangentConstantH, NonCumulative, 2, 33, 15.05337021),
        (TangentConstantH, Cumulative, 1, 7, 14.72328189),
    ] {
        let mut wave = zero_wave(0.02 / div as f64, 100 * div);
        for (n, a) in wave.accel_x.iter_mut().enumerate() {
            let t = n as f64 / div as f64;
            *a = 40000. * ((1. - (t - 3.).abs()).max(0.) - (1. - (t - 1.).abs()).max(0.));
        }
        let run = |method: NewmarkMethod| {
            nonlinear_time_history_analysis(
                &model,
                &map,
                &reducer,
                &wave,
                &method.config(),
                &Damping::StiffnessProportional {
                    h: 0.05,
                    omega: 10.,
                    basis,
                },
                acc,
                &[],
                &[],
                NonlinearThCfg::new(20, 1e-8),
            )
        };
        let msg = run(NewmarkMethod::Average).err().unwrap().to_string();
        assert!(
            msg.contains(&format!("step {stop}・")) && msg.contains("減衰力が不連続"),
            "{msg}"
        );
        let result = run(NewmarkMethod::Linear).unwrap();
        assert_eq!(result.time.len(), 100 * div + 1);
        let peak = result
            .history
            .node_disp
            .iter()
            .map(|u| u.abs())
            .fold(0., f64::max);
        assert!((peak - peak_mm).abs() < 1e-7, "{peak}");
    }
}

#[test]
fn 並列の履歴型ダンパーが降伏した後は弾性部材だけに剛性比例減衰が残る() {
    let model = parallel_damper_model();
    let map = DofMap::build(&model);
    let reducer = Reducer::build(&model, &map);
    let mut wave = zero_wave(0.02, 1);
    wave.accel_x[1] = -40000.;
    // 1 t、初回の釣合いは (11000+100C)u=39000。C は順に 20、10、10√2 N·s/mm。
    for (basis, expected_mm) in [
        (StiffnessKind::Initial, 3.),
        (StiffnessKind::Tangent, 3.25),
        (StiffnessKind::TangentConstantH, 3.1415602610710023),
    ] {
        for acc in [
            DampingAccumulation::NonCumulative,
            DampingAccumulation::Cumulative,
        ] {
            let r = nonlinear_time_history_analysis(
                &model,
                &map,
                &reducer,
                &wave,
                &NewmarkCfg {
                    beta: 0.25,
                    gamma: 0.5,
                    dt: 0.02,
                },
                &Damping::StiffnessProportional {
                    h: 0.05,
                    omega: 10.,
                    basis,
                },
                acc,
                &[],
                &[],
                NonlinearThCfg::new(20, 1e-10),
            )
            .unwrap();
            assert_eq!(r.non_converged_steps, 0);
            assert!(
                (r.history.node_disp[1] - expected_mm).abs() < 1e-9,
                "{basis:?} {acc:?} {:?}",
                r.history.node_disp
            );
        }
    }
}

#[test]
fn test_maxwell_damper_reduces_free_vibration() {
    use sepika_core::model::{DamperAttr, DamperKind, DamperProps};

    let run = |with_damper: bool| -> f64 {
        let mut model = sdof_model();
        if with_damper {
            let did = ElemId(model.elements.len() as u32);
            model.load_cfg = Some(sepika_core::model::LoadCfg {
                dampers: vec![sepika_core::model::DamperSpec {
                    elem: did,
                    total_weight: 0.0,
                }],
                ..Default::default()
            });
            model.elements.push(ElementData {
                id: did,
                kind: ElementKind::Damper,
                nodes: smallvec::smallvec![NodeId(0), NodeId(1)],
                section: None,
                local_axis: LocalAxis {
                    ref_vector: [0.0, 0.0, 1.0],
                },
                end_cond: [EndCondition::Fixed, EndCondition::Fixed],
                force_regime: ForceRegime::default(),
                rigid_zone: Default::default(),
                end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
                plastic_zone: None,
                spring: None,
            });
            model.damper_attrs.push(DamperAttr {
                elem: did,
                props: DamperProps {
                    kind: DamperKind::Maxwell,
                    kd: 1000.0,
                    c0: 30.0,
                    alpha: 1.0,
                    ..Default::default()
                },
            });
        }
        let dofmap = DofMap::build(&model);
        let reducer = Reducer::build(&model, &dofmap);
        let omega = (1000.0_f64 / 1.0).sqrt();
        let damping = Damping::StiffnessProportional {
            h: 0.001,
            omega,
            basis: StiffnessKind::Initial,
        };
        let dt = 0.001;
        let n_steps = 1000;
        let wave = zero_wave(dt, n_steps);
        let newmark = NewmarkCfg {
            beta: 0.25,
            gamma: 0.5,
            dt,
        };
        let result = nonlinear_time_history_analysis(
            &model,
            &dofmap,
            &reducer,
            &wave,
            &newmark,
            &damping,
            DampingAccumulation::NonCumulative,
            &[10.0],
            &[0.0],
            NonlinearThCfg::new(30, 1e-8),
        )
        .expect("should converge");
        let nd = &result.history.node_disp;
        let n = nd.len();
        nd[n * 3 / 4..].iter().fold(0.0f64, |m, &v| m.max(v.abs()))
    };

    let no_damp = run(false);
    let with_damp = run(true);
    assert!(
        no_damp > 1.0,
        "undamped late amplitude should be sizeable: {no_damp}"
    );
    assert!(
        with_damp < no_damp * 0.8,
        "Maxwell damper should reduce late response: no_damp={no_damp}, with_damp={with_damp}"
    );
}

#[test]
fn test_linear_recording_frames_and_stories() {
    let model = fiber_column_model(1e10);
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);

    let damping = Damping::StiffnessProportional {
        h: 0.02,
        omega: 10.0,
        basis: StiffnessKind::Initial,
    };
    let dt = 0.001;
    let n_steps = 50;
    let wave = zero_wave(dt, n_steps);
    let newmark = NewmarkCfg {
        beta: 0.25,
        gamma: 0.5,
        dt,
    };

    let result = linear_time_history_analysis(
        &model,
        &dofmap,
        &reducer,
        &wave,
        &newmark,
        &damping,
        &[10.0],
        &[0.0],
        None,
    )
    .expect("linear recording should run");

    assert!(!result.history.record_dir_y);
    let recording = result.recording.expect("recording should be present");
    assert_eq!(recording.record_every, 1, "n_steps=50 なら間引きなし");
    assert_eq!(recording.frame_time.len(), n_steps + 1);
    assert_eq!(recording.frame_time.first(), Some(&0.0));
    assert_eq!(recording.frame_time.last(), Some(&(n_steps as f64 * dt)));
    assert_eq!(recording.node_disp.len(), n_steps + 1);
    assert_eq!(recording.node_disp[0].len(), model.nodes.len());
    assert_eq!(recording.member_forces.len(), n_steps + 1);
    assert_eq!(recording.peak_member_forces.len(), model.elements.len());
    assert_eq!(recording.story_x.stories.len(), model.layer_count());
    assert_eq!(recording.story_y.stories.len(), model.layer_count());
    assert_eq!(recording.story_x.story_shear.len(), n_steps + 1);
    assert_eq!(recording.story_x.story_weight[0], 10000.0);

    let peak_mf = recording.peak_member_forces[0]
        .as_ref()
        .expect("peak member forces for element 0");
    assert!(
        peak_mf.at.len() >= 3,
        "envelope should keep all evaluation sections, got {}",
        peak_mf.at.len()
    );

    for frame in &recording.member_forces {
        let mf = frame[0]
            .as_ref()
            .expect("frame member forces for element 0");
        assert_eq!(
            mf.at.len(),
            2,
            "frame member_forces should be trimmed to endpoints only"
        );
        assert!((mf.at[0].0 - 0.0).abs() < 1e-9, "min xi should be 0.0");
        assert!((mf.at[1].0 - 1.0).abs() < 1e-9, "max xi should be 1.0");
    }

    let last = recording.story_x.story_shear.len() - 1;
    let total_shear: f64 = recording.story_x.story_shear[last].iter().sum();
    let expected = *result.history.base_shear.last().unwrap();
    assert!(
        (total_shear - expected).abs() < expected.abs().max(1.0) * 1e-6,
        "story shear sum {total_shear} should match base shear {expected}"
    );

    let n_story = recording.story_x.stories.len();
    assert!(n_story > 0);

    let mut expected_peak_shear = vec![0.0f64; n_story];
    let mut expected_peak_accel = vec![0.0f64; n_story];
    let mut expected_peak_vel = vec![0.0f64; n_story];
    let mut expected_peak_disp = vec![0.0f64; n_story];
    for frame in &recording.story_x.story_shear {
        for (p, &v) in expected_peak_shear.iter_mut().zip(frame) {
            *p = p.max(v.abs());
        }
    }
    for frame in &recording.story_x.floor_accel {
        for (p, &v) in expected_peak_accel.iter_mut().zip(frame) {
            *p = p.max(v.abs());
        }
    }
    for frame in &recording.story_x.floor_vel {
        for (p, &v) in expected_peak_vel.iter_mut().zip(frame) {
            *p = p.max(v.abs());
        }
    }
    for frame in &recording.story_x.floor_disp {
        for (p, &v) in expected_peak_disp.iter_mut().zip(frame) {
            *p = p.max(v.abs());
        }
    }

    for (record_every, expected_frames) in [(5, 11), (7, 9)] {
        let result_thin = linear_time_history_analysis(
            &model,
            &dofmap,
            &reducer,
            &wave,
            &newmark,
            &damping,
            &[10.0],
            &[0.0],
            Some(record_every),
        )
        .expect("linear recording with explicit record_every should run");
        let recording_thin = result_thin.recording.expect("recording should be present");
        assert_eq!(recording_thin.record_every, record_every);
        assert_eq!(recording_thin.frame_time.len(), expected_frames);
        assert_eq!(recording_thin.story_x.story_shear.len(), expected_frames);
        assert_eq!(
            recording_thin.frame_time.first(),
            recording.frame_time.first()
        );
        assert_eq!(
            recording_thin.frame_time.last(),
            recording.frame_time.last()
        );
        for i in 0..n_story {
            assert!(
                (recording_thin.story_x.peak_story_shear[i] - expected_peak_shear[i]).abs()
                    < expected_peak_shear[i].abs().max(1.0) * 1e-9,
                "story{i} peak shear: thin={} full-derived={}",
                recording_thin.story_x.peak_story_shear[i],
                expected_peak_shear[i]
            );
            assert!(
                (recording_thin.story_x.peak_floor_accel[i] - expected_peak_accel[i]).abs()
                    < expected_peak_accel[i].abs().max(1.0) * 1e-9
            );
            assert!(
                (recording_thin.story_x.peak_floor_vel[i] - expected_peak_vel[i]).abs()
                    < expected_peak_vel[i].abs().max(1.0) * 1e-9
            );
            assert!(
                (recording_thin.story_x.peak_floor_disp[i] - expected_peak_disp[i]).abs()
                    < expected_peak_disp[i].abs().max(1.0) * 1e-9
            );
        }
        assert_eq!(
            recording_thin.story_x.peak_story_shear,
            recording.story_x.peak_story_shear
        );
        assert_eq!(
            recording_thin.story_x.peak_floor_accel,
            recording.story_x.peak_floor_accel
        );
    }
}

#[test]
fn test_nonlinear_apply_long_term_matches_static_solution() {
    let mut model = fiber_column_model(1e10);
    model.load_cases.push(sepika_core::model::LoadCase {
        origin: Default::default(),
        id: sepika_core::ids::LoadCaseId(0),
        name: "DL".to_string(),
        nodal: vec![sepika_core::model::NodalLoad::manual(
            NodeId(1),
            [1000.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        )],
        member: vec![],
        kind: sepika_core::model::LoadCaseKind::Dead,
    });
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);

    let k_free = assemble_global_k(&model, &dofmap);
    let k_red = reducer.reduce_k(&k_free);
    let f_free = crate::common::assemble::assemble_global_f(
        &model,
        &dofmap,
        sepika_core::ids::LoadCaseId(0),
    );
    let f_red = reducer.reduce_f(&f_free);
    let k_val = *k_red.get(0, 0).unwrap_or(&0.0);
    let expected_u = f_red[0] / k_val;

    let damping = Damping::StiffnessProportional {
        h: 0.02,
        omega: 10.0,
        basis: StiffnessKind::Initial,
    };
    let dt = 0.001;
    let n_steps = 20;
    let wave = zero_wave(dt, n_steps);
    let newmark = NewmarkCfg {
        beta: 0.25,
        gamma: 0.5,
        dt,
    };

    let mut cfg = NonlinearThCfg::new(20, 1e-9);
    cfg.apply_long_term = true;
    let result = nonlinear_time_history_analysis(
        &model,
        &dofmap,
        &reducer,
        &wave,
        &newmark,
        &damping,
        DampingAccumulation::NonCumulative,
        &[0.0],
        &[0.0],
        cfg,
    )
    .expect("apply_long_term should converge");

    assert!(
        (result.peak_disp[1][0] - expected_u).abs() / expected_u.abs() < 0.05,
        "long-term peak {} should match static solution {}",
        result.peak_disp[1][0],
        expected_u
    );
    assert!(
        result.history.base_shear[0].abs() < 1e-6,
        "無地動の長期釣合いで初期慣性力が生じないこと: {}",
        result.history.base_shear[0]
    );
    let recording = result.recording.expect("recording");
    for frame in &recording.node_disp {
        assert!(
            (frame[1][0] - expected_u).abs() / expected_u.abs() < 0.05,
            "should stay at long-term equilibrium: {} vs {}",
            frame[1][0],
            expected_u
        );
    }
}

/// 支点ばね（`Node::support_spring`）のみで水平剛性を与えられる SDOF。
fn support_spring_sdof_model(k: f64, m: f64) -> Model {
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
                coord: [1000.0, 0.0, 0.0],
                restraint: FREE_UX,
                mass: Some([m, 0.0, 0.0, 0.0, 0.0, 0.0]),
                story: None,
                support_spring: Some([k, 0.0, 0.0, 0.0, 0.0, 0.0]),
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
            spring: Some([0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
        }],
        ..Default::default()
    }
}

#[test]
fn test_support_spring_long_term_static_matches_analytical() {
    let k = 500.0_f64;
    let m = 2.0_f64;
    let f_load = 300.0_f64;
    let mut model = support_spring_sdof_model(k, m);
    model.load_cases.push(sepika_core::model::LoadCase {
        origin: Default::default(),
        id: sepika_core::ids::LoadCaseId(0),
        name: "DL".to_string(),
        nodal: vec![sepika_core::model::NodalLoad::manual(
            NodeId(1),
            [f_load, 0.0, 0.0, 0.0, 0.0, 0.0],
        )],
        member: vec![],
        kind: sepika_core::model::LoadCaseKind::Dead,
    });
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);

    let damping = Damping::StiffnessProportional {
        h: 0.02,
        omega: (k / m).sqrt(),
        basis: StiffnessKind::Initial,
    };
    let dt = 0.001;
    let n_steps = 5;
    let wave = zero_wave(dt, n_steps);
    let newmark = NewmarkCfg {
        beta: 0.25,
        gamma: 0.5,
        dt,
    };

    let mut cfg = NonlinearThCfg::new(20, 1e-9);
    cfg.apply_long_term = true;
    let result = nonlinear_time_history_analysis(
        &model,
        &dofmap,
        &reducer,
        &wave,
        &newmark,
        &damping,
        DampingAccumulation::NonCumulative,
        &[0.0],
        &[0.0],
        cfg,
    )
    .expect("支点ばねのみのモデルでも長期荷重の静的載荷が収束するはず（高-1）");

    let expected_u = f_load / k;
    assert!(
        (result.peak_disp[1][0] - expected_u).abs() / expected_u.abs() < 1e-6,
        "long-term disp {} should match analytical F/k={}",
        result.peak_disp[1][0],
        expected_u
    );
}

#[test]
fn test_support_spring_free_vibration_matches_linear() {
    let k = 800.0_f64;
    let m = 1.0_f64;
    let model = support_spring_sdof_model(k, m);
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);

    let omega = (k / m).sqrt();
    let damping = Damping::StiffnessProportional {
        h: 0.03,
        omega,
        basis: StiffnessKind::Initial,
    };
    let dt = 0.001;
    let n_steps = 30;
    let wave = zero_wave(dt, n_steps);
    let newmark = NewmarkCfg {
        beta: 0.25,
        gamma: 0.5,
        dt,
    };

    let mut cfg = NonlinearThCfg::new(20, 1e-10);
    cfg.apply_long_term = false;
    let result_nl = nonlinear_time_history_analysis(
        &model,
        &dofmap,
        &reducer,
        &wave,
        &newmark,
        &damping,
        DampingAccumulation::NonCumulative,
        &[5.0],
        &[0.0],
        cfg,
    )
    .expect("支点ばねのみのモデルで自由振動が解けるはず（高-1）");
    assert!(result_nl.nonlinear);
    assert!(!result_nl.applied_long_term, "apply_long_term=false を反映");

    let result_lin = linear_time_history_analysis(
        &model,
        &dofmap,
        &reducer,
        &wave,
        &newmark,
        &damping,
        &[5.0],
        &[0.0],
        None,
    )
    .expect("linear reference");

    assert_eq!(
        result_nl.history.node_disp.len(),
        result_lin.history.node_disp.len()
    );
    for (u_nl, u_lin) in result_nl
        .history
        .node_disp
        .iter()
        .zip(result_lin.history.node_disp.iter())
    {
        assert!(
            (u_nl - u_lin).abs() < 1e-4 * u_lin.abs().max(1.0),
            "nonlinear {u_nl} should match linear {u_lin}"
        );
    }
}

#[test]
fn test_nonlinear_record_every_thinning() {
    let model = fiber_column_model(1e10);
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);

    let damping = Damping::StiffnessProportional {
        h: 0.02,
        omega: 10.0,
        basis: StiffnessKind::Initial,
    };
    let dt = 0.001;
    let n_steps = 50;
    let wave = zero_wave(dt, n_steps);
    let newmark = NewmarkCfg {
        beta: 0.25,
        gamma: 0.5,
        dt,
    };

    let mut cfg = NonlinearThCfg::new(20, 1e-6);
    cfg.record_every = Some(5);
    let result = nonlinear_time_history_analysis(
        &model,
        &dofmap,
        &reducer,
        &wave,
        &newmark,
        &damping,
        DampingAccumulation::NonCumulative,
        &[10.0],
        &[0.0],
        cfg,
    )
    .expect("should converge");

    assert!(result.nonlinear);
    assert!(
        result.applied_long_term,
        "長期系荷重ケースがなくても apply_long_term=true を反映（載荷有無ではなく設定値）"
    );

    let recording = result.recording.expect("recording");
    assert_eq!(recording.record_every, 5);
    assert_eq!(recording.frame_time.len(), 11, "0,5,..,50 の 11 フレーム");
    assert!(result.peak_disp[1][0] > 0.0);
    assert!(recording.peak_member_forces.iter().any(|f| f.is_some()));
}

#[test]
fn rc_reference_actual_entries_use_material_strength_for_pushover_and_nominal_for_th() {
    use sepika_core::model::{HysteresisModel, RcBeamReference};
    use sepika_core::section_shape::{BeamStirrup, RcBeamRebar, SectionShape};
    let mut model = sdof_model();
    model.nodes[1].coord = [6000.0, 0.0, 0.0];
    let mut section = SectionShape::RcBeamRect {
        b: 300.0,
        d: 600.0,
        rebar: RcBeamRebar {
            main_dia: sepika_core::section_shape::RebarSize::Standard(
                sepika_core::section_shape::StandardRebar::D25,
            ),
            top: vec![3],
            bottom: vec![3],
            cover: 50.0,
            stirrup: BeamStirrup {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs: 2,
            },
        },
    }
    .to_section(SectionId(0), "RC基準".into());
    section.frame_use = Some(sepika_core::model::FrameSectionUse::Girder);
    section.material = Some(MaterialId(0));
    section.rebar_material = Some(MaterialId(1));
    section.shear_rebar_material = Some(MaterialId(1));
    model.sections[0] = section;
    model.materials[0].category = MaterialCategory::Concrete;
    model.materials[0].young = 20000.0;
    model.materials[0].fc = Some(24.0);
    model.materials[0].fy = None;
    model.materials[0].density = 2.4e-9;
    let mut rebar = model.materials[0].clone();
    rebar.id = MaterialId(1);
    rebar.name = "SD345".into();
    rebar.category = MaterialCategory::Rebar;
    rebar.young = 200000.0;
    rebar.fc = None;
    rebar.fy = Some(345.0);
    model.materials.push(rebar);
    model.elements[0].force_regime = ForceRegime::ConcentratedSpring;
    model.set_member_hysteresis(ElemId(1), HysteresisModel::Takeda);
    model.set_member_rc_beam_reference(
        ElemId(1),
        Some(RcBeamReference::AntisymmetricHalfMemberWithoutAxialForce),
    );
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);
    for factor in [0.1, 0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        model.materials[1].strength_factor = Some(factor);
        let reason = crate::nonlinear::pushover::pushover_analysis::<crate::mechanics::Mechanics>(
            &model,
            &dofmap,
            &reducer,
            crate::statics::analysis::SeismicDir::X,
            2,
            0.0,
            &[],
        )
        .unwrap_err();
        assert!(
            reason.contains("材種 SD345") && reason.contains("1.0～1.1"),
            "{reason}"
        );
        let dt = 0.01;
        let response = nonlinear_time_history_analysis(
            &model,
            &dofmap,
            &reducer,
            &zero_wave(dt, 3),
            &NewmarkCfg {
                beta: 0.25,
                gamma: 0.5,
                dt,
            },
            &Damping::StiffnessProportional {
                h: 0.0,
                omega: 1.0,
                basis: StiffnessKind::Initial,
            },
            DampingAccumulation::NonCumulative,
            &[0.0],
            &[0.0],
            NonlinearThCfg::new(20, 1e-6),
        )
        .unwrap();
        assert!(!response.time.is_empty());
        assert_eq!(response.non_converged_steps, 0);
    }
}

mod loaded_recording;

#[test]
fn concrete_auto_time_history_unloads_and_reloads_like_explicit_origin_oriented() {
    use sepika_core::ids::LoadCaseId;
    use sepika_core::model::{HysteresisModel, LoadCase, LoadCaseKind, LoadSource, NodalLoad};
    let mut model = sdof_model();
    model.elements[0].kind = ElementKind::Beam;
    model.elements[0].plastic_zone = Some(400.0);
    model.materials[0].category = MaterialCategory::Concrete;
    model.materials[0].young = 30000.0;
    model.materials[0].fc = Some(30.0);
    model.materials[0].fy = None;
    model.load_cases = vec![LoadCase {
        origin: Default::default(),
        id: LoadCaseId(0),
        name: "圧縮一定荷重".into(),
        kind: LoadCaseKind::Dead,
        nodal: vec![NodalLoad {
            node: NodeId(1),
            values: [-10.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            name: String::new(),
            source: LoadSource::Manual,
        }],
        member: vec![],
    }];
    let run = |model: &Model| {
        let map = DofMap::build(model);
        let reducer = Reducer::build(model, &map);
        let dt = 0.005;
        nonlinear_time_history_analysis(
            model,
            &map,
            &reducer,
            &zero_wave(dt, 300),
            &NewmarkCfg {
                beta: 0.25,
                gamma: 0.5,
                dt,
            },
            &Damping::StiffnessProportional {
                h: 0.0,
                omega: 1.0,
                basis: StiffnessKind::Initial,
            },
            DampingAccumulation::NonCumulative,
            &[],
            &[0.2],
            NonlinearThCfg {
                record_every: Some(1),
                ..NonlinearThCfg::new(50, 1e-8)
            },
        )
        .unwrap()
    };
    let automatic = run(&model);
    model.set_member_hysteresis_th(ElemId(1), Some(HysteresisModel::OriginOriented));
    let explicit = run(&model);
    model.set_member_hysteresis_th(ElemId(1), Some(HysteresisModel::Retrograde));
    let retrograde = run(&model);
    assert_eq!(automatic.non_converged_steps, 0);
    let displacements = |result: &ResponseResult| {
        result
            .recording
            .as_ref()
            .unwrap()
            .node_disp
            .iter()
            .map(|frame| frame[1][0])
            .collect::<Vec<_>>()
    };
    let automatic = displacements(&automatic);
    assert_eq!(automatic, displacements(&explicit));
    assert!(automatic.iter().all(|u| u.is_finite() && *u < 0.0));
    assert!(automatic.windows(2).any(|u| u[1] > u[0] + 1e-5), "圧縮除荷");
    assert!(
        automatic.windows(2).any(|u| u[1] < u[0] - 1e-5),
        "圧縮再載荷"
    );
    assert!(automatic
        .iter()
        .zip(displacements(&retrograde))
        .any(|(a, r)| (a - r).abs() > 1e-5));
}

#[test]
fn xyz_brace_ground_inertia_retains_restrained_translation_moment() {
    let mut model = sdof_model();
    model.elements[0].kind = ElementKind::Brace;
    model.elements[0].end_offsets_mm = [[0.0, 200.0, 300.0]; 2];
    model.materials[0].density = 0.002;
    model.sections[0].area = 1.0;
    model.nodes[0].restraint = Dof6Mask(0b000111);
    model.nodes[1].restraint = Dof6Mask(0b000111);
    model.nodes[1].mass = None;
    let map = DofMap::build(&model);
    let mass = crate::common::assemble::ValidatedMassAssembly::for_linear_dynamics(
        &model,
        "線形時刻歴解析",
    )
    .unwrap();
    let influence = super::common::GroundInfluence::build(&mass, &map).unwrap();
    for node in 0..2 {
        approx::assert_relative_eq!(
            influence.m_r_x[map.active(node * 6 + 4).unwrap() as usize],
            300.0,
            epsilon = 1e-10
        );
        approx::assert_relative_eq!(
            influence.m_r_x[map.active(node * 6 + 5).unwrap() as usize],
            -200.0,
            epsilon = 1e-10
        );
        approx::assert_relative_eq!(
            influence.m_r_y[map.active(node * 6 + 3).unwrap() as usize],
            -300.0,
            epsilon = 1e-10
        );
    }
}

#[test]
fn xyz_brace_public_time_history_entries_reject_invalid_geometry_without_panicking() {
    for case in 0..4 {
        let mut model = sdof_model();
        model.elements[0].kind = ElementKind::Brace;
        let map = DofMap::build(&model);
        let reducer = Reducer::build(&model, &map);
        match case {
            0 => model.elements[0].nodes[0] = NodeId(99),
            1 => model.elements[0].nodes.clear(),
            2 => model.elements[0].end_offsets_mm[0][1] = f64::NAN,
            _ => model.elements[0].end_offsets_mm[1] = [-1000.0, 0.0, 0.0],
        }
        let wave = zero_wave(0.001, 2);
        let mut newmark = NewmarkCfg::average_accel();
        newmark.dt = 0.001;
        let damping = Damping::MassProportional { h: 0.0, omega: 1.0 };
        let zero = vec![0.0; map.n_active()];
        let linear = linear_time_history_analysis(
            &model, &map, &reducer, &wave, &newmark, &damping, &zero, &zero, None,
        );
        let nonlinear = nonlinear_time_history_analysis(
            &model,
            &map,
            &reducer,
            &wave,
            &newmark,
            &damping,
            DampingAccumulation::NonCumulative,
            &zero,
            &zero,
            NonlinearThCfg::default(),
        );
        for result in [linear, nonlinear] {
            let error = result.unwrap_err().to_string();
            assert!(
                error.contains(["節点", "節点", "偏心", "実材軸長"][case]),
                "{case}: {error}"
            );
        }
    }
}

fn corner_frame(rc: bool, regime: ForceRegime) -> Model {
    use sepika_core::model::{FrameSectionUse, HysteresisModel, RcBeamReference};
    use sepika_core::section_shape::{
        BeamStirrup, RcBeamRebar, RcRectColumnRebar, RebarSize, RectColumnHoop, SectionShape,
        StandardRebar,
    };
    let mut m = fiber_column_model(235.);
    let mut support = m.nodes[0].clone();
    support.id = NodeId(2);
    support.coord = [6000., 0., 3000.];
    m.nodes.push(support);
    m.nodes[1].restraint = Dof6Mask(0b101110);
    m.nodes[1].mass = Some([1., 0., 0., 0., 1e6, 0.]);
    m.elements[0].force_regime = regime;
    let mut girder = m.elements[0].clone();
    girder.id = ElemId(1);
    girder.nodes = smallvec::smallvec![NodeId(1), NodeId(2)];
    girder.section = Some(SectionId(1));
    girder.local_axis.ref_vector = [0., 0., 1.];
    m.elements.push(girder);
    for e in &mut m.elements {
        e.rigid_zone.length_i = 175.;
        e.rigid_zone.length_j = 150.;
        e.rigid_zone.local_z_mm = Some([80., 195.]);
    }
    let steel = m.materials[0].clone();
    let shapes = if rc {
        m.materials[0] = Material {
            category: MaterialCategory::Concrete,
            young: 20000.,
            density: 2.4e-9,
            name: "FC24".into(),
            fc: Some(24.),
            fy: None,
            ..steel.clone()
        };
        m.materials.push(Material {
            id: MaterialId(1),
            category: MaterialCategory::Rebar,
            name: "SD345".into(),
            fy: Some(345.),
            ..steel
        });
        m.set_member_rc_beam_reference(
            ElemId(1),
            (regime == ForceRegime::ConcentratedSpring)
                .then_some(RcBeamReference::AntisymmetricHalfMemberWithoutAxialForce),
        );
        for i in [0, 1] {
            m.set_member_hysteresis(
                ElemId(i),
                if regime == ForceRegime::Fiber {
                    HysteresisModel::OriginOriented
                } else {
                    HysteresisModel::Takeda
                },
            );
        }
        let tie = RebarSize::Standard(StandardRebar::D10);
        [
            SectionShape::RcColumnRect {
                b: 550.,
                d: 600.,
                rebar: RcRectColumnRebar {
                    main_dia: RebarSize::Standard(StandardRebar::D25),
                    x: vec![4],
                    y: vec![4],
                    cover: 40.,
                    hoop: RectColumnHoop {
                        dia: tie,
                        pitch: 100.,
                        legs_x: 2,
                        legs_y: 2,
                    },
                },
            },
            SectionShape::RcBeamRect {
                b: 350.,
                d: 650.,
                rebar: RcBeamRebar {
                    main_dia: RebarSize::Standard(StandardRebar::D29),
                    top: vec![3],
                    bottom: vec![3],
                    cover: 40.,
                    stirrup: BeamStirrup {
                        dia: tie,
                        pitch: 100.,
                        legs: 2,
                    },
                },
            },
        ]
    } else {
        m.materials[0].name = "SN400B".into();
        m.materials[0].density = 7.85e-9;
        [
            SectionShape::SteelPipe {
                outer_dia: 318.,
                thick: 12.,
            },
            SectionShape::SteelH {
                height: 400.,
                width: 200.,
                web_thick: 8.,
                flange_thick: 13.,
                root_r: Some(0.),
            },
        ]
    };
    m.sections = shapes
        .into_iter()
        .enumerate()
        .map(|(i, shape)| {
            let mut s = shape.to_section(SectionId(i as u32), format!("S{i}"));
            s.frame_use = Some([FrameSectionUse::Column, FrameSectionUse::Girder][i]);
            s.material = Some(MaterialId(0));
            if rc {
                s.rebar_material = Some(MaterialId(1));
                s.shear_rebar_material = Some(MaterialId(1));
            }
            s
        })
        .collect();
    m
}

#[test]
fn corner_frame_tangent_and_small_sway_match_linear_before_gravity() {
    use crate::common::elem_loop::apply_du_trial;
    use crate::common::tangent::{assemble_k, compute_f_int};
    use sepika_core::model::AnalysisKind;
    use sepika_element::factory::{prepare_nonlinear_elements, StrengthBasis};

    for rc in [true, false] {
        for regime in [ForceRegime::ConcentratedSpring, ForceRegime::Fiber] {
            let model = corner_frame(rc, regime);
            let map = DofMap::build(&model);
            let k = assemble_global_k(&model, &map);
            let du = [1e-5, 2e-9];
            assert_eq!(map.n_active(), du.len());
            for kind in [AnalysisKind::Incremental, AnalysisKind::TimeHistory] {
                let mut elements = prepare_nonlinear_elements(&model, kind, StrengthBasis::Nominal)
                    .unwrap()
                    .build(&[]);
                let initial = assemble_k(&model, &map, &elements);
                apply_du_trial(&model, &map, &mut elements, &du).unwrap();
                let forces = compute_f_int(&model, &map, &elements);
                for (i, force) in forces.iter().enumerate() {
                    let mut expected = 0.;
                    for (j, delta) in du.iter().enumerate() {
                        let kij = *k.get(i, j).unwrap_or(&0.);
                        assert_eq!(*initial.get(i, j).unwrap_or(&0.), kij);
                        expected += kij * delta;
                    }
                    let diff = (force - expected).abs() / expected.abs().max(1.);
                    eprintln!("RC={rc} {regime:?} {kind:?} 自由度{i} 復元力差 {diff:e}");
                    assert!(diff < 1e-5);
                }
            }
        }
    }
}

#[test]
fn corner_frame_small_free_vibration_matches_linear_for_both_materials_and_laws() {
    for rc in [true, false] {
        for regime in [ForceRegime::ConcentratedSpring, ForceRegime::Fiber] {
            let model = corner_frame(rc, regime);
            let dofmap = DofMap::build(&model);
            let reducer = Reducer::build(&model, &dofmap);
            let dt = 0.0005;
            let wave = zero_wave(dt, 60);
            let newmark = NewmarkCfg {
                beta: 0.25,
                gamma: 0.5,
                dt,
            };
            let damping = Damping::StiffnessProportional {
                h: 0.02,
                omega: 100.,
                basis: StiffnessKind::Initial,
            };
            let u0 = [1e-4, 0.];
            let v0 = [0.; 2];
            let a = linear_time_history_analysis(
                &model, &dofmap, &reducer, &wave, &newmark, &damping, &u0, &v0, None,
            )
            .unwrap();
            let b = nonlinear_time_history_analysis(
                &model,
                &dofmap,
                &reducer,
                &wave,
                &newmark,
                &damping,
                DampingAccumulation::NonCumulative,
                &u0,
                &v0,
                NonlinearThCfg::new(30, 1e-10),
            )
            .unwrap();
            assert_eq!(a.time, b.time);
            let x = &a.history.node_disp;
            let y = &b.history.node_disp;
            assert_eq!(x.len(), y.len());
            assert!(x.len() >= 61);
            let err = x
                .iter()
                .zip(y)
                .map(|(a, b)| (a - b).abs())
                .fold(0., f64::max)
                / u0[0];
            eprintln!("RC={rc} {regime:?} 初期振幅に対する最大変位差 {err:e}");
            assert!(err < 1e-4);
        }
    }
}
