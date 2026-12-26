#[path = "fixtures/high_density_steel_model.rs"]
mod fixture;

use sepika_core::{
    dof::{Dof, Dof6Mask, DofMap},
    ids::*,
    model::*,
};
use sepika_element::behavior::MassOption;
use sepika_job::{
    compute::{compute_eigen, compute_linear_static, compute_lumped_mass},
    prepare::prepare_model,
    AnalysisSettings,
};
use sepika_solver::common::assemble::assemble_global_m;

const G: f64 = 9806.65;

fn two_columns(factor: f64, method: MassMethod) -> Model {
    two_columns_with(factor, method, 0.0, 0.0).unwrap()
}

fn two_columns_with(
    factor: f64,
    method: MassMethod,
    extra_line_weight: f64,
    finish_area_weight: f64,
) -> Result<Model, String> {
    two_columns_built(factor, method, extra_line_weight, finish_area_weight)
}

fn two_columns_built(
    factor: f64,
    method: MassMethod,
    extra_line_weight: f64,
    finish_area_weight: f64,
) -> Result<Model, String> {
    let mut model = fixture::steel_frame();
    model.stories.truncate(2);
    model.stories[1].elevation = Some(3000.0);
    model.nodes.truncate(4);
    for node in &mut model.nodes[2..] {
        node.coord[2] = 3000.0;
        node.restraint = Dof6Mask::FIXED;
        node.restraint.set_free(Dof::Ux);
        node.restraint.set_free(Dof::Uy);
    }
    model.elements.truncate(2);
    model.materials.truncate(1);
    model.sections.truncate(1);
    model.sections[0].name = "鋼柱".into();
    model.sections[0].area = 10000.0;
    model.sections[0].width = 300.0;
    model.sections[0].depth = 300.0;
    model.sections[0].iy = 1e6;
    model.sections[0].iz = 1e6;
    model.sections[0].as_y = 10000.0;
    model.sections[0].as_z = 10000.0;
    model.slabs.clear();
    model.load_cases.clear();
    let cfg = model.load_cfg.get_or_insert_with(Default::default);
    cfg.steel_weight_factor = factor;
    if extra_line_weight != 0.0 {
        cfg.extra_line_weight = vec![
            (ElemId(0), extra_line_weight),
            (ElemId(1), extra_line_weight),
        ];
    }
    if finish_area_weight != 0.0 {
        cfg.finish_area_weight = vec![
            (ElemId(0), finish_area_weight),
            (ElemId(1), finish_area_weight),
        ];
    }
    model.load_cases.push(LoadCase {
        origin: Default::default(),
        id: LoadCaseId(0),
        name: "水平単位荷重".into(),
        kind: LoadCaseKind::Other,
        nodal: vec![NodalLoad::manual(
            NodeId(2),
            [1000.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        )],
        member: vec![],
    });
    let report = prepare_model(
        &mut model,
        &AnalysisSettings {
            mass_method: method,
            ..Default::default()
        },
        None,
        false,
    )
    .map_err(|error| error.to_string())?;
    if let Some(reason) = report.frame_preparation.weight_failure() {
        return Err(reason.to_string());
    }
    Ok(model)
}

fn close(actual: f64, expected: f64) {
    assert!(
        (actual - expected).abs() <= 1e-8 * expected.abs().max(1.0),
        "actual={actual}, expected={expected}"
    );
}

fn close_ratio(actual: f64, expected: f64, tolerance: f64, label: &str) {
    assert!(
        (actual - expected).abs() <= tolerance * expected.abs().max(1.0),
        "{label}: actual={actual}, expected={expected}"
    );
}

fn effective(factor: f64) -> f64 {
    if factor > 0.0 {
        factor
    } else {
        1.0
    }
}

/// 公開の質量行列組立から、節点・代表節点の全自由度を含む密行列を得る。
fn dense_mass(model: &Model) -> Vec<Vec<f64>> {
    let dofmap = DofMap::build(model);
    let dense = assemble_global_m(model, &dofmap, MassOption::Consistent)
        .unwrap()
        .to_dense();
    let n = dense.nrows();
    (0..n)
        .map(|i| (0..n).map(|j| dense[(i, j)]).collect())
        .collect()
}

#[test]
fn steel_factor_scales_distributed_mass_and_both_methods_keep_nominal_mass() {
    let rho = 7.85e-9;
    let area = 10000.0;
    let length = 3000.0;
    let inertia = 1e6;
    let mass_t = rho * area * length;
    for method in [MassMethod::LumpedOnly, MassMethod::CorrectedLumped] {
        let reference = two_columns(1.0, method);
        let reference_eigen = compute_eigen(reference.clone(), 1).unwrap();
        let reference_ex = reference
            .load_cases
            .iter()
            .find(|lc| lc.name == EX_CASE_NAME)
            .unwrap();
        let reference_seismic = compute_linear_static(reference.clone(), reference_ex.id).unwrap();
        let reference_dl = reference
            .load_cases
            .iter()
            .find(|lc| lc.name == DL_CASE_NAME)
            .unwrap();
        let reference_gravity = compute_linear_static(reference.clone(), reference_dl.id).unwrap();
        for factor in [0.25, 0.5, 0.980665, 1.0, 1.5, 0.0, -0.5] {
            let scale = effective(factor);
            let model = two_columns(factor, method);

            let raw = model.element_mass_properties(&model.elements[0]).unwrap();
            close(raw.mass_per_length, rho * area);
            close(raw.rotary_inertia_y_per_length, rho * inertia);
            close(raw.rotary_inertia_z_per_length, rho * inertia);
            let mut element_mass_t = 0.0;
            for element in &model.elements {
                let actual = model.analysis_element_mass_properties(element).unwrap();
                close(actual.mass_per_length, rho * area * scale);
                close(actual.rotary_inertia_y_per_length, rho * inertia * scale);
                close(actual.rotary_inertia_z_per_length, rho * inertia * scale);
                element_mass_t += actual.mass_per_length * length;
            }
            close(element_mass_t, 2.0 * mass_t * scale);

            let total_weight: f64 = model
                .stories
                .iter()
                .filter_map(|s| s.dynamic_mass)
                .map(|m| m.mass_equiv_weight_n)
                .sum();
            close(total_weight, 2.0 * mass_t * scale * G);
            let layer_mass: f64 = model
                .layers()
                .iter()
                .filter_map(|l| l.dynamic_mass)
                .map(|m| m.mass_equiv_weight_n / G)
                .sum();
            close(layer_mass, mass_t * scale);
            for story in &model.stories {
                let mass = story.dynamic_mass.unwrap();
                close(mass.mass_equiv_weight_n / G, mass_t * scale);
                close(mass.center_xy_mm[0], 3000.0);
                close(mass.center_xy_mm[1], 0.0);
                close(mass.horizontal_inertia_t_mm2[0], 0.0);
                close(
                    mass.horizontal_inertia_t_mm2[1],
                    mass_t * scale * 3000.0_f64.powi(2),
                );
                close(mass.inertia_t_mm2, mass_t * scale * 3000.0_f64.powi(2));
            }

            let master_mass_t: f64 = model
                .nodes
                .iter()
                .filter_map(|n| n.mass)
                .map(|m| m[0])
                .sum();
            let expected_master_t = match method {
                MassMethod::LumpedOnly => 2.0 * mass_t * scale,
                MassMethod::CorrectedLumped => 0.0,
            };
            close(master_mass_t, expected_master_t);
            let nominal_t = master_mass_t
                + if method == MassMethod::CorrectedLumped {
                    element_mass_t
                } else {
                    0.0
                };
            close(nominal_t, 2.0 * mass_t * scale);
            if method == MassMethod::CorrectedLumped {
                assert!(
                    model.nodes.iter().all(|node| node.mass.is_none()),
                    "躯体分の補正質点は残らない: {:?}",
                    model.nodes.iter().map(|node| node.mass).collect::<Vec<_>>()
                );
            }

            let static_result = compute_linear_static(model.clone(), LoadCaseId(0)).unwrap();
            close(
                static_result.disp[2][0],
                500.0
                    * (3000.0_f64.powi(3) / (12.0 * 205000.0 * 1e6)
                        + 3000.0 / (205000.0 / 2.4 * 10000.0)),
            );
            for (_, forces) in &static_result.member_forces {
                close(forces.at[0].1[1], -500.0);
                close(forces.at[0].1[5], 750000.0);
                close(forces.at[2].1[5], -750000.0);
            }
            let dl = model
                .load_cases
                .iter()
                .find(|lc| lc.name == DL_CASE_NAME)
                .unwrap();
            let gravity = compute_linear_static(model.clone(), dl.id).unwrap();
            for ((_, actual), (_, reference)) in gravity
                .member_forces
                .iter()
                .zip(&reference_gravity.member_forces)
            {
                for ((_, actual), (_, reference)) in actual.at.iter().zip(&reference.at) {
                    for (actual, reference) in actual.iter().zip(reference) {
                        close(*actual, reference * scale);
                    }
                }
            }
            close(
                model.stories.iter().filter_map(|s| s.seismic_weight).sum(),
                0.06 * 78500.0 * scale,
            );
            let ex = model
                .load_cases
                .iter()
                .find(|lc| lc.name == EX_CASE_NAME)
                .unwrap();
            close(
                ex.nodal.iter().map(|n| n.values[0]).sum(),
                reference_ex.nodal.iter().map(|n| n.values[0]).sum::<f64>() * scale,
            );
            let seismic = compute_linear_static(model.clone(), ex.id).unwrap();
            close(seismic.disp[2][0], reference_seismic.disp[2][0] * scale);
            let stick = compute_lumped_mass(
                model.clone(),
                AnalysisSettings {
                    mass_method: method,
                    ..Default::default()
                },
                Some(seismic),
                None,
                None,
                None,
                None,
            )
            .unwrap();
            close(
                stick.model.stories.iter().map(|s| s.mass).sum(),
                mass_t * scale,
            );
            close(
                stick.modal.period[0],
                2.0 * std::f64::consts::PI
                    * (mass_t
                        * scale
                        * (3000.0_f64.powi(3) / (24.0 * 205000.0 * 1e6)
                            + 3000.0 / (2.0 * 205000.0 / 2.4 * 10000.0)))
                        .sqrt(),
            );

            let eigen = compute_eigen(model.clone(), 1).unwrap();
            let period_ratio = eigen.period[0] / reference_eigen.period[0];
            close_ratio(
                period_ratio,
                scale.sqrt(),
                1e-8,
                "全質量一様低減・剛性一定の周期比は√f",
            );
            close(eigen.period[0], reference_eigen.period[0] * scale.sqrt());
            println!(
                "{method:?} f={factor} 採用倍率={scale}: 要素質量行列={element_mass_t:.9} t, \
                 補正質点合計={master_mass_t:.9} t, 公称並進総量={nominal_t:.9} t, \
                 全床物理質量相当={:.9} t, 層質量={layer_mass:.9} t, T={:.10} s, \
                 T/T1={period_ratio:.10}",
                total_weight / G,
                eigen.period[0]
            );
        }
    }
}

#[test]
fn uniform_steel_mass_scaling_scales_full_assembled_mass_matrix() {
    for method in [MassMethod::LumpedOnly, MassMethod::CorrectedLumped] {
        let reference = two_columns(1.0, method);
        let reference_matrix = dense_mass(&reference);
        let dimension = reference_matrix.len();
        assert!(dimension > 0);
        let max_reference = reference_matrix
            .iter()
            .flatten()
            .map(|value| value.abs())
            .fold(0.0_f64, f64::max);
        assert!(max_reference > 0.0);
        for factor in [0.25, 0.5, 0.980665, 1.5] {
            let model = two_columns(factor, method);
            let actual = dense_mass(&model);
            assert_eq!(actual.len(), dimension);
            let mut max_absolute_difference = 0.0_f64;
            let mut max_relative_difference = 0.0_f64;
            for i in 0..dimension {
                assert_eq!(actual[i].len(), dimension);
                for j in 0..dimension {
                    let expected = factor * reference_matrix[i][j];
                    let difference = (actual[i][j] - expected).abs();
                    max_absolute_difference = max_absolute_difference.max(difference);
                    if expected != 0.0 {
                        max_relative_difference =
                            max_relative_difference.max(difference / expected.abs());
                    }
                    assert!(
                        difference <= 1e-11 * max_reference * factor,
                        "{method:?} f={factor}: M[{i},{j}] actual={} expected={expected}",
                        actual[i][j]
                    );
                }
            }
            println!(
                "{method:?} f={factor}: 全質量行列 {dimension}×{dimension}, \
                 最大絶対値={max_reference:.9e}, 最大絶対差={max_absolute_difference:.3e}, \
                 最大相対差={max_relative_difference:.3e}"
            );
        }
    }
}

#[test]
fn steel_factor_below_unity_keeps_additive_weights_in_correction_mass() {
    let rho = 7.85e-9;
    let area = 10000.0;
    let length = 3000.0;
    let mass_t = rho * area * length;
    let line_weight = 5.0;
    let finish_area_weight = 0.002;
    // 鉛直鋼柱は四周仕上げ 2(b+D)。b=D=300 mm。
    let perimeter = 2.0 * (300.0 + 300.0);
    let extra_per_length = line_weight + finish_area_weight * perimeter;
    let extra_per_column = extra_per_length * length;
    let extra_per_story = extra_per_column;
    for factor in [0.25, 0.5, 0.980665, 1.0, 1.5] {
        let scale = effective(factor);
        for method in [MassMethod::LumpedOnly, MassMethod::CorrectedLumped] {
            let model = two_columns_with(factor, method, line_weight, finish_area_weight).unwrap();
            let element_mass_t: f64 = model
                .elements
                .iter()
                .map(|element| {
                    model
                        .analysis_element_mass_properties(element)
                        .unwrap()
                        .mass_per_length
                        * length
                })
                .sum();
            close(element_mass_t, 2.0 * mass_t * scale);
            let body_per_story_t = mass_t * scale;
            let additive_per_story_t = extra_per_story / G;
            for story in &model.stories {
                let dynamic = story.dynamic_mass.unwrap();
                close(
                    dynamic.mass_equiv_weight_n,
                    body_per_story_t * G + extra_per_story,
                );
                close(dynamic.center_xy_mm[0], 3000.0);
                close(dynamic.center_xy_mm[1], 0.0);
                close(
                    dynamic.inertia_t_mm2,
                    (body_per_story_t + additive_per_story_t) * 3000.0_f64.powi(2),
                );
                close(
                    dynamic.horizontal_inertia_t_mm2[1],
                    (body_per_story_t + additive_per_story_t) * 3000.0_f64.powi(2),
                );
            }
            let master_mass_t: f64 = model
                .nodes
                .iter()
                .filter_map(|node| node.mass)
                .map(|mass| mass[0])
                .sum();
            let expected_master_t = match method {
                MassMethod::LumpedOnly => 2.0 * (body_per_story_t + additive_per_story_t),
                MassMethod::CorrectedLumped => 2.0 * additive_per_story_t,
            };
            close(master_mass_t, expected_master_t);
            let nominal_t = master_mass_t
                + if method == MassMethod::CorrectedLumped {
                    element_mass_t
                } else {
                    0.0
                };
            close(nominal_t, 2.0 * (body_per_story_t + additive_per_story_t));
            println!(
                "{method:?} f={factor} 採用倍率={scale}: 付加線重量={line_weight} N/mm, \
                 仕上げ={finish_area_weight} N/mm², 周長={perimeter} mm, \
                 付加分={extra_per_length} N/mm×{length} mm/柱={extra_per_column} N/柱, \
                 補正質点合計={master_mass_t:.9} t, 要素質量行列={element_mass_t:.9} t, \
                 公称並進総量={nominal_t:.9} t"
            );
        }
    }
}

#[test]
fn negative_or_nonfinite_correction_mass_is_reported_instead_of_clipped() {
    let error = two_columns_with(0.5, MassMethod::CorrectedLumped, -10.0, 0.0).unwrap_err();
    assert!(
        error.contains("補正質量相当重量が負") && error.contains("差 -15000"),
        "{error}"
    );
    let error = two_columns_with(0.5, MassMethod::CorrectedLumped, f64::INFINITY, 0.0).unwrap_err();
    assert!(error.contains("非有限") || error.contains("NaN"), "{error}");
    for method in [MassMethod::LumpedOnly, MassMethod::CorrectedLumped] {
        for factor in [f64::INFINITY, f64::MAX, f64::NAN] {
            let error = two_columns_with(factor, method, 0.0, 0.0).unwrap_err();
            assert!(
                error.contains("有限な非負値") || error.contains("非有限") || error.contains("NaN"),
                "{method:?} f={factor}: {error}"
            );
        }
        let mut model = two_columns(1.0, method);
        for factor in [f64::INFINITY, f64::NAN] {
            model.load_cfg.as_mut().unwrap().steel_weight_factor = factor;
            let error = model
                .analysis_element_mass_properties(&model.elements[0])
                .unwrap_err();
            if factor.is_nan() {
                assert!(
                    error.contains("鉄骨重量割増率") && error.contains("非有限"),
                    "{method:?} f={factor}: {error}"
                );
            } else {
                assert!(
                    error.contains("鉄骨重量割増率") && error.contains("有限な非負値"),
                    "{method:?} f={factor}: {error}"
                );
            }
        }
    }
    // 0以下は1.0として扱う既存規則を境界で確認する。
    for factor in [0.0, -0.0, -0.5] {
        for method in [MassMethod::LumpedOnly, MassMethod::CorrectedLumped] {
            let model = two_columns(factor, method);
            let total: f64 = model
                .stories
                .iter()
                .filter_map(|story| story.dynamic_mass)
                .map(|mass| mass.mass_equiv_weight_n / G)
                .sum();
            close(total, 2.0 * 7.85e-9 * 10000.0 * 3000.0);
        }
    }
}
