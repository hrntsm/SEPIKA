use super::*;
use crate::behavior::{Ctx, ElementBehavior};
use crate::factory::StrengthBasis;
use approx::assert_relative_eq;
use sepika_core::ids::{ElemId, MaterialId, NodeId, SectionId};
use sepika_core::model::{
    AnalysisKind, ElementData, ElementKind, EndCondition, ForceRegime, HysteresisModel, LocalAxis,
    Material, MaterialCategory, Model, Node, Section,
};

fn make_test_fiber_beam(shear_mod: Option<f64>) -> FiberBeam {
    let model = build_test_model(shear_mod);
    FiberBeam::with_plastic_zone(
        &model.elements[0],
        &model,
        300.0,
        StrengthBasis::Nominal,
        AnalysisKind::Incremental,
    )
}

#[test]
fn rounded_beam_fiber_mass_and_default_fiber_geometry_follow_independent_properties() {
    use sepika_core::section_shape::SectionShape;
    for (shape, s, c) in [
        (
            SectionShape::SteelH {
                height: 400.0,
                width: 200.0,
                web_thick: 9.0,
                flange_thick: 12.0,
                root_r: Some(0.0),
            },
            [8184.0, 220578432.0, 16022842.0],
            [0.0; 3],
        ),
        (
            SectionShape::SteelH {
                height: 400.0,
                width: 200.0,
                web_thick: 9.0,
                flange_thick: 12.0,
                root_r: Some(13.0),
            },
            [8329.070841543, 225549509.4320, 16031656.18828],
            [0.0; 3],
        ),
        (
            SectionShape::SteelBox {
                height: 500.0,
                width: 300.0,
                thick: 10.0,
                horizontal_thick: 10.0,
                corner_r: Some(30.0),
            },
            [15170.79632679, 517817051.0231, 237343309.2454],
            [0.0; 3],
        ),
        (
            SectionShape::SteelBox {
                height: 500.0,
                width: 300.0,
                thick: 10.0,
                horizontal_thick: 10.0,
                corner_r: Some(0.0),
            },
            [15600.0, 544520000.0, 246920000.0],
            [0.0; 3],
        ),
    ] {
        let mut model = build_test_model(Some(78846.15));
        model.materials[0].category = MaterialCategory::Steel;
        model.materials[0].name = "SN400B".into();
        model.materials[0].young = 205000.0;
        model.materials[0].fc = None;
        model.materials[0].fy = Some(235.0);
        model.materials[0].density = 7.85e-9;
        model.materials.push(Material {
            id: MaterialId(1),
            name: "Fc24".into(),
            category: MaterialCategory::Concrete,
            young: 25000.0,
            poisson: 0.2,
            density: 2.4e-9,
            shear: None,
            fc: Some(24.0),
            fy: None,
            concrete_class: Default::default(),
            approved_rebar: Default::default(),
            strength_factor: None,
        });
        let mut section = shape.to_section(SectionId(0), "角丸断面".into());
        section.frame_use = Some(sepika_core::model::FrameSectionUse::Column);
        section.material = Some(MaterialId(0));
        model.sections[0] = section;
        let beam = crate::frame::beam::BeamElement::try_new(&model.elements[0], &model).unwrap();
        let mut fiber = FiberBeam::with_plastic_zone(
            &model.elements[0],
            &model,
            300.0,
            StrengthBasis::Nominal,
            AnalysisKind::Incremental,
        );
        let rho_c = 23.0e-6 / 9806.65;
        let reference = sepika_core::model::SectionMassProperties {
            mass_per_length: 7.85e-9 * s[0] + rho_c * c[0],
            rotary_inertia_y_per_length: 7.85e-9 * s[1] + rho_c * c[1],
            rotary_inertia_z_per_length: 7.85e-9 * s[2] + rho_c * c[2],
        };
        assert_relative_eq!(
            beam.mass_properties.mass_per_length,
            reference.mass_per_length,
            max_relative = 1.0e-10
        );
        assert_relative_eq!(
            beam.mass_properties.rotary_inertia_y_per_length,
            reference.rotary_inertia_y_per_length,
            max_relative = 1.0e-10
        );
        assert_relative_eq!(
            beam.mass_properties.rotary_inertia_z_per_length,
            reference.rotary_inertia_z_per_length,
            max_relative = 1.0e-10
        );
        assert_eq!(fiber.mass_properties, beam.mass_properties);
        for lumped in [
            beam.mass_matrix(crate::behavior::MassOption::Lumped),
            fiber.mass_matrix(crate::behavior::MassOption::Lumped),
        ] {
            for direction in 0..3 {
                assert_relative_eq!(
                    lumped.get(direction, direction) + lumped.get(direction + 6, direction + 6),
                    reference.mass_per_length * fiber.length,
                    max_relative = 1.0e-10
                );
            }
        }
        let bm = beam.mass_matrix(crate::behavior::MassOption::Consistent);
        let fm = fiber.mass_matrix(crate::behavior::MassOption::Consistent);
        let mut matrix_delta = 0.0_f64;
        for i in 0..12 {
            for j in 0..12 {
                matrix_delta = matrix_delta.max((bm.get(i, j) - fm.get(i, j)).abs());
                assert_relative_eq!(
                    bm.get(i, j),
                    fm.get(i, j),
                    epsilon = 1.0e-11,
                    max_relative = 1.0e-12
                );
            }
        }
        eprintln!("{shape:?}: Beam/Fiber 質量行列の最大絶対差={matrix_delta:.9e}");
        for direction in 0..3 {
            let mass = fm.get(direction, direction)
                + fm.get(direction, direction + 6)
                + fm.get(direction + 6, direction)
                + fm.get(direction + 6, direction + 6);
            assert_relative_eq!(
                mass,
                reference.mass_per_length * fiber.length,
                max_relative = 1.0e-10
            );
            let beam_mass = bm.get(direction, direction)
                + bm.get(direction, direction + 6)
                + bm.get(direction + 6, direction)
                + bm.get(direction + 6, direction + 6);
            assert_relative_eq!(
                beam_mass,
                reference.mass_per_length * beam.length,
                max_relative = 1.0e-10
            );
        }
        let fs = &fiber.gauss_points[0].section.fibers;
        for (tag, expected) in [(2, s), (0, c)] {
            if expected[0] == 0.0 {
                continue;
            }
            let actual = fs
                .iter()
                .filter(|f| f.material == tag)
                .fold([0.0; 3], |mut sum, f| {
                    sum[0] += f.area;
                    sum[1] += f.area * f.y * f.y;
                    sum[2] += f.area * f.z * f.z;
                    sum
                });
            assert_relative_eq!(actual[0], expected[0], max_relative = 1.0e-10);
            eprintln!(
                "要素既定分割: {shape:?}, 材料={tag}, Iy差={:.9e}, Iz差={:.9e}",
                actual[1] / expected[1] - 1.0,
                actual[2] / expected[2] - 1.0
            );
        }
        {
            let gp = &mut fiber.gauss_points[0];
            let (response, _) = sepika_section::fiber::section_response(
                &gp.section,
                sepika_section::fiber::SectionStrain {
                    eps0: 0.0,
                    ky: 1.0e-8,
                    kz: -1.0e-8,
                },
                &mut gp.mats,
            );
            eprintln!(
                "要素の実材料応答: {shape:?}, My差={:.9e}, Mz差={:.9e}",
                response.my / (205000.0 * s[2] * 1.0e-8) - 1.0,
                response.mz / (205000.0 * s[1] * -1.0e-8) - 1.0
            );
        }
    }
}

fn make_test_beam_element(as_val: f64) -> crate::frame::beam::BeamElement {
    crate::frame::beam::BeamElement {
        id: ElemId(0),
        e: 205000.0,
        g: 78846.15,
        a: 20000.0,
        iy: 16666666.66666667,
        iz: 66666666.66666667,
        j: 0.0,
        as_y: as_val,
        as_z: as_val,
        length: 3000.0,
        mass_properties: sepika_core::model::SectionMassProperties::default(),
        mass_properties_error: None,
        nodes: [NodeId(0), NodeId(1)],
        axis: crate::transform::LocalFrame {
            rot: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        },
        rigid: sepika_core::model::RigidZone::default(),
        end_cond: [EndCondition::Fixed, EndCondition::Fixed],
        rotations: [[None; 3]; 2],
        column_base: None,
        post_restraints: None,
        torsion_release: [false, false],
        full_span_girder_loads: false,
        eval_sections: vec![],
        section: None,
        material: None,
        committed_disp: [0.0; 12],
        trial_disp: [0.0; 12],
        committed_member_loads: Vec::new(),
        trial_member_loads: Vec::new(),
        local_stiffness_cache: std::sync::OnceLock::new(),
    }
}

#[test]
fn 非対称断面のbeamとfiberは各曲げブロックが一致する() {
    let density = 2.4e-9;
    let mut model = build_test_model(Some(78846.15));
    model.materials[0].density = density;
    model.sections[0].as_y = 12000.0;
    model.sections[0].as_z = 18000.0;
    model.elements[0].rigid_zone.length_i = 300.0;
    model.elements[0].rigid_zone.length_j = 200.0;

    let fiber = FiberBeam::with_plastic_zone(
        &model.elements[0],
        &model,
        300.0,
        StrengthBasis::Nominal,
        AnalysisKind::Incremental,
    );
    let beam = crate::frame::beam::BeamElement::new(&model.elements[0], &model);
    let mass_beam = beam.mass_matrix(crate::behavior::MassOption::Consistent);
    let mass_fiber = fiber.mass_matrix(crate::behavior::MassOption::Consistent);
    for indices in [[1usize, 5, 7, 11], [2, 4, 8, 10]] {
        for &i in &indices {
            for &j in &indices {
                assert!(
                    (mass_beam.get(i, j) - mass_fiber.get(i, j)).abs() < 1e-10,
                    "非対称断面の曲げブロック M({i},{j}) が Beam/Fiber で不一致: beam={}, fiber={}",
                    mass_beam.get(i, j),
                    mass_fiber.get(i, j)
                );
            }
        }
    }
}

#[test]
fn 端部解放質量はbeamとfiberで一致し剛体並進質量を保存する() {
    for end_condition in [
        EndCondition::Pinned,
        EndCondition::SemiRigid { k_theta: 2.0e8 },
    ] {
        let density = 2.4e-9;
        let mut model = build_test_model(Some(78846.15));
        model.materials[0].density = density;
        model.sections[0].j = 1.0e8;
        model.sections[0].property_basis.j = sepika_core::model::PropertyBasis::Supplied;
        model.sections[0].as_y = 15000.0;
        model.sections[0].as_z = 15000.0;
        model.elements[0].end_cond = [end_condition, EndCondition::Fixed];
        model.elements[0].rigid_zone.length_i = 300.0;
        model.elements[0].rigid_zone.length_j = 200.0;
        let fiber = FiberBeam::with_plastic_zone(
            &model.elements[0],
            &model,
            300.0,
            StrengthBasis::Nominal,
            AnalysisKind::Incremental,
        );
        let beam = crate::frame::beam::BeamElement::new(&model.elements[0], &model);

        let mass_beam = beam.mass_matrix(crate::behavior::MassOption::Consistent);
        let mass_fiber = fiber.mass_matrix(crate::behavior::MassOption::Consistent);
        assert_mass_positive_semidefinite(&mass_beam, "Beam");
        assert_mass_positive_semidefinite(&mass_fiber, "Fiber");
        for i in 0..12 {
            assert!(mass_beam.get(i, i) >= -1.0e-12);
            assert!(mass_fiber.get(i, i) >= -1.0e-12);
            for j in 0..12 {
                assert!((mass_beam.get(i, j) - mass_beam.get(j, i)).abs() < 1.0e-9);
                assert!((mass_fiber.get(i, j) - mass_fiber.get(j, i)).abs() < 1.0e-9);
                assert!(mass_beam.get(i, j).is_finite());
                assert!(mass_fiber.get(i, j).is_finite());
            }
        }
        for translation in 0..3 {
            let mut u = [0.0; 12];
            u[translation] = 1.0;
            u[translation + 6] = 1.0;
            let total = (0..12)
                .flat_map(|i| (0..12).map(move |j| (i, j)))
                .map(|(i, j)| u[i] * mass_beam.get(i, j) * u[j])
                .sum::<f64>();
            assert!((total - beam.mass_properties.total_mass(beam.length)).abs() < 1.0e-8);
            let fiber_total = (0..12)
                .flat_map(|i| (0..12).map(move |j| (i, j)))
                .map(|(i, j)| u[i] * mass_fiber.get(i, j) * u[j])
                .sum::<f64>();
            assert!((fiber_total - fiber.mass_properties.total_mass(fiber.length)).abs() < 1.0e-8);
        }
        for i in [4, 5, 10, 11] {
            assert!(
                mass_fiber.get(i, i) > 1.0e-6,
                "Fiber の回転慣性対角 M({i},{i}) が期待値 1e-6 を下回る"
            );
        }
        for (i, j) in [(1, 5), (5, 7), (7, 11), (2, 4), (4, 8), (8, 10)] {
            assert!(
                mass_fiber.get(i, j).abs() > 1.0e-6,
                "Fiber の並進回転結合 M({i},{j}) が期待値 1e-6 を下回る"
            );
        }
    }
}

fn assert_mass_positive_semidefinite(matrix: &crate::behavior::LocalMat, name: &str) {
    let trace = (0..12).map(|i| matrix.get(i, i)).sum::<f64>();
    let vectors = [
        [1.0; 12],
        [
            1.0, -1.0, 2.0, -2.0, 3.0, -3.0, 4.0, -4.0, 5.0, -5.0, 6.0, -6.0,
        ],
        [
            2.0, 3.0, 5.0, 7.0, 11.0, 13.0, 17.0, 19.0, 23.0, 29.0, 31.0, 37.0,
        ],
        [
            0.0, 1.0, 0.0, -2.0, 3.0, 0.0, -5.0, 7.0, 0.0, -11.0, 13.0, 0.0,
        ],
    ];
    for (vector_index, u) in vectors.iter().enumerate() {
        let quadratic = (0..12)
            .flat_map(|i| (0..12).map(move |j| (i, j)))
            .map(|(i, j)| u[i] * matrix.get(i, j) * u[j])
            .sum::<f64>();
        let norm_squared = u.iter().map(|value| value * value).sum::<f64>();
        assert!(
            quadratic >= -1.0e-10 * trace * norm_squared,
            "{name} 端部解放質量のPSD検証に失敗: vector={vector_index}, uᵀMu={quadratic:e}, trace={trace:e}"
        );
    }
}

#[test]
fn 端部解放質量は独立縮約結果の全成分と一致する() {
    for end_condition in [
        EndCondition::Fixed,
        EndCondition::Pinned,
        EndCondition::SemiRigid { k_theta: 2.0e8 },
    ] {
        let density = 2.4e-9;
        let mut model = build_test_model(Some(78846.15));
        model.materials[0].density = density;
        model.sections[0].as_y = 15000.0;
        model.sections[0].as_z = 15000.0;
        model.elements[0].end_cond = [end_condition, EndCondition::Fixed];

        let beam = crate::frame::beam::BeamElement::new(&model.elements[0], &model);
        let fiber = FiberBeam::with_plastic_zone(
            &model.elements[0],
            &model,
            300.0,
            StrengthBasis::Nominal,
            AnalysisKind::Incremental,
        );
        let actual_beam = beam.mass_matrix(crate::behavior::MassOption::Consistent);
        let actual_fiber = fiber.mass_matrix(crate::behavior::MassOption::Consistent);

        let mut unreleased = model.elements[0].clone();
        unreleased.end_cond = [EndCondition::Fixed, EndCondition::Fixed];
        let base_beam = crate::frame::beam::BeamElement::new(&unreleased, &model);
        let base_mass = base_beam.mass_matrix(crate::behavior::MassOption::Consistent);
        let expected_beam =
            independent_released_mass(&base_beam.local_stiffness_raw(), &base_mass, end_condition);
        let base_fiber = FiberBeam::with_plastic_zone(
            &unreleased,
            &model,
            300.0,
            StrengthBasis::Nominal,
            AnalysisKind::Incremental,
        );
        let base_fiber_mass = base_fiber.mass_matrix(crate::behavior::MassOption::Consistent);
        let expected_fiber = independent_released_mass(
            &base_fiber.initial_elastic_stiffness,
            &base_fiber_mass,
            end_condition,
        );

        for i in 0..12 {
            for j in 0..12 {
                if matches!(end_condition, EndCondition::Fixed) {
                    assert!(
                        (actual_beam.get(i, j) - actual_fiber.get(i, j)).abs() < 1e-10,
                        "M({i},{j}) が Beam/Fiber で不一致: beam={}, fiber={}",
                        actual_beam.get(i, j),
                        actual_fiber.get(i, j)
                    );
                }
                let expected_beam_ij = expected_beam[i][j];
                let expected_fiber_ij = expected_fiber[i][j];
                assert!(
                    (actual_beam.get(i, j) - expected_beam_ij).abs()
                        < 1e-8 * (1.0 + expected_beam_ij.abs()),
                    "beam M({i},{j}) actual={} expected={expected_beam_ij}",
                    actual_beam.get(i, j)
                );
                assert!(
                    (actual_fiber.get(i, j) - expected_fiber_ij).abs()
                        < 1e-8 * (1.0 + expected_fiber_ij.abs()),
                    "fiber M({i},{j}) actual={} expected={expected_fiber_ij}",
                    actual_fiber.get(i, j)
                );
            }
        }
    }
}

fn independent_released_mass(
    k_elem: &crate::behavior::LocalMat,
    m_elem: &crate::behavior::LocalMat,
    end_condition: EndCondition,
) -> [[f64; 12]; 12] {
    let Some(k_spring) = (match end_condition {
        EndCondition::Fixed => None,
        EndCondition::Pinned => Some(0.0),
        EndCondition::SemiRigid { k_theta } => Some(k_theta),
    }) else {
        return std::array::from_fn(|i| std::array::from_fn(|j| m_elem.get(i, j)));
    };

    let released = [4usize, 5usize];
    let mut expanded_k = [[0.0; 14]; 14];
    let mut expanded_m = [[0.0; 14]; 14];
    let expanded_index = |dof: usize| match released.iter().position(|&r| r == dof) {
        Some(index) => 12 + index,
        None => dof,
    };
    for i in 0..12 {
        for j in 0..12 {
            let a = expanded_index(i);
            let b = expanded_index(j);
            expanded_k[a][b] += k_elem.get(i, j);
            expanded_m[a][b] += m_elem.get(i, j);
        }
    }
    for (index, &dof) in released.iter().enumerate() {
        let internal = 12 + index;
        expanded_k[dof][dof] += k_spring;
        expanded_k[internal][internal] += k_spring;
        expanded_k[dof][internal] -= k_spring;
        expanded_k[internal][dof] -= k_spring;
    }

    let kbb = [
        [expanded_k[12][12], expanded_k[12][13]],
        [expanded_k[13][12], expanded_k[13][13]],
    ];
    let determinant = kbb[0][0] * kbb[1][1] - kbb[0][1] * kbb[1][0];
    assert!(determinant.abs() > 1e-12, "独立参照の Kbb が特異");
    let mut r = [[0.0; 12]; 14];
    for i in 0..12 {
        r[i][i] = 1.0;
    }
    for j in 0..12 {
        let rhs = [-expanded_k[12][j], -expanded_k[13][j]];
        r[12][j] = (rhs[0] * kbb[1][1] - kbb[0][1] * rhs[1]) / determinant;
        r[13][j] = (kbb[0][0] * rhs[1] - rhs[0] * kbb[1][0]) / determinant;
    }

    std::array::from_fn(|i| {
        std::array::from_fn(|j| {
            (0..14)
                .flat_map(|a| (0..14).map(move |b| (a, b)))
                .map(|(a, b)| r[a][i] * expanded_m[a][b] * r[b][j])
                .sum()
        })
    })
}

#[test]
#[should_panic(expected = "BeamElement の端部解放質量を縮約できません")]
fn beamはkbb特異時に端部解放質量を明示的に失敗させる() {
    let mut beam = make_test_beam_element(15000.0);
    beam.e = 0.0;
    beam.end_cond = [EndCondition::Pinned, EndCondition::Fixed];
    beam.mass_properties =
        sepika_core::model::SectionMassProperties::uniform(2.4e-9, 20000.0, beam.iz, beam.iy);
    beam.mass_matrix(crate::behavior::MassOption::Consistent);
}

#[test]
#[should_panic(expected = "FiberBeam の端部解放質量を縮約できません")]
fn fiberはkbb特異時に端部解放質量を明示的に失敗させる() {
    let mut model = build_test_model(Some(78846.15));
    model.materials[0].young = 0.0;
    model.elements[0].end_cond = [EndCondition::Pinned, EndCondition::Fixed];
    let fiber = FiberBeam::with_plastic_zone(
        &model.elements[0],
        &model,
        300.0,
        StrengthBasis::Nominal,
        AnalysisKind::Incremental,
    );
    fiber.mass_matrix(crate::behavior::MassOption::Consistent);
}

#[test]
fn fiberは残差ゼロでもkbb特異な試行と縮約を拒否する() {
    let mut model = build_test_model(Some(78846.15));
    model.materials[0].young = 0.0;
    model.elements[0].end_cond = [EndCondition::Pinned, EndCondition::Fixed];
    let mut fiber = FiberBeam::with_plastic_zone(
        &model.elements[0],
        &model,
        300.0,
        StrengthBasis::Nominal,
        AnalysisKind::Incremental,
    );
    let ctx = Ctx { model: &model };
    let before = fiber.serialize_checkpoint();
    let zero = LocalVec {
        data: smallvec::smallvec![0.0;12],
    };
    let error = fiber.update_state(&zero, false, &ctx).unwrap_err();
    assert!(error.to_string().contains("特異"), "{error}");
    assert_eq!(fiber.serialize_checkpoint(), before);
    assert!(fiber
        .condensed_release_tangent(&LocalMat::zeros(12))
        .is_err());
}

pub(super) fn build_test_model(shear_mod: Option<f64>) -> Model {
    Model {
        nodes: vec![
            Node {
                id: NodeId(0),
                coord: [0.0, 0.0, 0.0],
                restraint: Default::default(),
                mass: None,
                story: None,
                support_spring: None,
            },
            Node {
                id: NodeId(1),
                coord: [3000.0, 0.0, 0.0],
                restraint: Default::default(),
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
                ref_vector: [0.0, 1.0, 0.0],
            },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime: ForceRegime::Fiber,
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        }],
        sections: vec![Section {
            frame_use: None,
            id: SectionId(0),
            name: "test".to_string(),
            area: 20000.0,
            iy: 66666666.66666667,
            iz: 16666666.66666667,
            j: 0.0,
            depth: 200.0,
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
            shear: shear_mod,
            fc: None,
            fy: Some(1e20),
        }],
        ..Default::default()
    }
}

/// 指定した2節点座標・参照ベクトルで FiberBeam を生成するヘルパ（座標変換テスト用）。
fn make_oriented_fiber(p0: [f64; 3], p1: [f64; 3], ref_vec: [f64; 3]) -> FiberBeam {
    let mut model = build_test_model(None);
    model.nodes[0].coord = p0;
    model.nodes[1].coord = p1;
    model.elements[0].local_axis.ref_vector = ref_vec;
    model.sections[0].name = "s".into();
    FiberBeam::with_plastic_zone(
        &model.elements[0],
        &model,
        300.0,
        StrengthBasis::Nominal,
        AnalysisKind::Incremental,
    )
}

/// 降伏応力 fy を指定した鋼材ファイバ梁（X 整列・恒等フレーム）を生成するヘルパ。
fn make_steel_fiber_with_fy(fy: Option<f64>) -> FiberBeam {
    let mut model = build_test_model(None);
    model.sections[0].name = "s".into();
    model.materials[0].fy = fy;
    FiberBeam::with_plastic_zone(
        &model.elements[0],
        &model,
        300.0,
        StrengthBasis::Nominal,
        AnalysisKind::Incremental,
    )
}

fn make_torsion_fiber_beam(g: f64, j: f64) -> FiberBeam {
    let mut model = build_test_model(Some(g));
    model.sections[0].j = j;
    model.sections[0].property_basis.j = sepika_core::model::PropertyBasis::Supplied;
    FiberBeam::with_plastic_zone(
        &model.elements[0],
        &model,
        300.0,
        StrengthBasis::Nominal,
        AnalysisKind::Incremental,
    )
}

#[test]
fn test_global_rotation_vertical_column() {
    let l = 3000.0;
    let ctx = Ctx {
        model: &Model::default(),
    };
    let zero_du = LocalVec {
        data: SmallVec::from_elem(0.0, 12),
    };
    let mut fx = make_oriented_fiber([0.0, 0.0, 0.0], [l, 0.0, 0.0], [0.0, 1.0, 0.0]);
    fx.update_state(&zero_du, false, &ctx).unwrap();
    let kx = fx.tangent_stiffness(&ctx);
    let mut fz = make_oriented_fiber([0.0, 0.0, 0.0], [0.0, 0.0, l], [1.0, 0.0, 0.0]);
    fz.update_state(&zero_du, false, &ctx).unwrap();
    let kz = fz.tangent_stiffness(&ctx);

    assert_relative_eq!(kz.get(2, 2), kx.get(0, 0), epsilon = 1.0);
    assert_relative_eq!(kz.get(0, 0), kx.get(1, 1), epsilon = 1.0);
    assert!(
        kz.get(0, 0) < kz.get(2, 2),
        "vertical column horizontal DOF must be bending (small), not axial (large): ux={}, uz={}",
        kz.get(0, 0),
        kz.get(2, 2)
    );
}

#[test]
fn 任意方向材の整合質量は独立な座標変換と一致する() {
    let mut fiber = make_oriented_fiber([0.0, 0.0, 0.0], [3000.0, 1200.0, 2400.0], [0.0, 1.0, 0.0]);
    fiber.mass_properties = SectionMassProperties {
        mass_per_length: 4.8e-5,
        rotary_inertia_y_per_length: 0.16,
        rotary_inertia_z_per_length: 0.04,
    };
    let length_mm = (3000.0_f64.powi(2) + 1200.0_f64.powi(2) + 2400.0_f64.powi(2)).sqrt();
    let shear_modulus = 79_000.0;
    let shear_area_mm2 = 20000.0 / 1.2;
    let phi_xy =
        12.0 * 205000.0 * 66666666.66666667 / (shear_modulus * shear_area_mm2 * length_mm.powi(2));
    let phi_xz =
        12.0 * 205000.0 * 16666666.66666667 / (shear_modulus * shear_area_mm2 * length_mm.powi(2));
    let local = crate::frame::prismatic::consistent_mass_timoshenko(
        fiber.mass_properties,
        length_mm,
        phi_xy,
        phi_xz,
    );
    let expected = {
        let mut result = LocalMat::zeros(12);
        for i in 0..12 {
            for j in 0..12 {
                let mut value = 0.0;
                for a in 0..12 {
                    for b in 0..12 {
                        let ra_i = fiber.axis.rot[a % 3][i % 3];
                        let rb_j = fiber.axis.rot[b % 3][j % 3];
                        if a / 3 == i / 3 && b / 3 == j / 3 {
                            value += ra_i * local.get(a, b) * rb_j;
                        }
                    }
                }
                result.set(i, j, value);
            }
        }
        result
    };
    assert!(expected.get(0, 1).abs() > 1e-10);
    let actual = fiber.mass_matrix(crate::behavior::MassOption::Consistent);
    for i in 0..12 {
        for j in 0..12 {
            assert_relative_eq!(actual.get(i, j), expected.get(i, j), epsilon = 1.0e-10);
        }
    }
}

#[test]
fn test_elastic_stiffness_matches_beam() {
    let mut fiber = make_test_fiber_beam(None);
    let beam = make_test_beam_element(20000.0 / 1.2);

    let ctx = Ctx {
        model: &build_test_model(None),
    };

    let u = [
        1.0, 0.5, 0.3, 0.0, 0.001, 0.002, -0.5, 0.2, -0.1, 0.0, 0.003, -0.001,
    ];
    let du = LocalVec {
        data: SmallVec::from_slice(&u),
    };
    fiber.update_state(&du, true, &ctx).unwrap();

    let k_fiber = fiber.tangent_stiffness(&ctx);
    let k_beam = beam.local_stiffness_raw();

    for i in 0..12 {
        for j in 0..12 {
            let expected = k_beam.get(i, j);
            let actual = k_fiber.get(i, j);
            if expected.abs() > 1e-6 {
                assert_relative_eq!(actual, expected, max_relative = 0.01);
            } else {
                assert!(
                    actual.abs() < 1e-3,
                    "K[{i}][{j}] zero expected, got {actual}"
                );
            }
        }
    }
}

#[test]
fn test_yield_progression() {
    let mut model = build_test_model(None);
    model.sections[0].name = "yield_test".into();
    model.materials[0].fy = Some(235.0);
    let mut fiber = FiberBeam::with_plastic_zone(
        &model.elements[0],
        &model,
        300.0,
        StrengthBasis::Nominal,
        AnalysisKind::Incremental,
    );

    let ctx = Ctx {
        model: &Model::default(),
    };

    let eps_y = 235.0 / 205000.0;
    // My 面（κy）の縁距離はファイバ座標の |z| 最大 = 幅/2 = 50mm
    // （ファイバ格子は y=せい・z=幅で、断面格子を 90° 回転して配置している）。
    let z_max = 50.0;
    let ky_y = eps_y / z_max;

    let iy_nominal = model.sections[0].iz;

    let mut prev_ky = 0.0;
    for ratio in [0.5, 1.0, 2.0, 3.0] {
        let ky = ky_y * ratio;
        let dky = ky - prev_ky;
        prev_ky = ky;
        let du = LocalVec {
            data: SmallVec::from_slice(&[
                0.0,
                0.0,
                0.0,
                0.0,
                dky * 3000.0 / 2.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                -dky * 3000.0 / 2.0,
                0.0,
            ]),
        };
        fiber.update_state(&du, true, &ctx).unwrap();

        let my = fiber.internal_force(&ctx).data[4];
        let elastic_pred = ky * 205000.0 * iy_nominal;
        // 鋼ファイバはなめらか降伏（MenegottoPinto）のため、ratio=1.0 では
        // 最外縁が降伏ひずみの約 0.92 倍に達し、既に弾性予測を下回る。
        // 弾性とみなす境界は section 側（Bilinear の ratio<=1.0）より手前になる。
        if ratio < 1.0 {
            assert_relative_eq!(my, elastic_pred, max_relative = 1e-6);
        } else {
            assert!(
                my < elastic_pred,
                "post-yield My ({}) must be below elastic prediction ({})",
                my,
                elastic_pred
            );
        }
    }
}

#[test]
fn test_commit_revert() {
    let mut fiber = make_test_fiber_beam(None);
    let ctx = Ctx {
        model: &build_test_model(None),
    };

    let du = LocalVec {
        data: SmallVec::from_slice(&[0.0, 0.0, 0.0, 0.0, 0.001, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
    };

    fiber.update_state(&du, false, &ctx).unwrap();
    assert_relative_eq!(fiber.trial_disp[4], 0.001, epsilon = 1e-12);
    assert_relative_eq!(fiber.committed_disp[4], 0.0, epsilon = 1e-12);
    fiber.revert_state();
    assert_relative_eq!(fiber.trial_disp[4], 0.0, epsilon = 1e-12);
    assert_relative_eq!(fiber.committed_disp[4], 0.0, epsilon = 1e-12);

    fiber.update_state(&du, false, &ctx).unwrap();
    fiber.commit_state();
    assert_relative_eq!(fiber.trial_disp[4], 0.001, epsilon = 1e-12);
    assert_relative_eq!(fiber.committed_disp[4], 0.001, epsilon = 1e-12);

    let du2 = LocalVec {
        data: SmallVec::from_slice(&[0.0, 0.0, 0.0, 0.0, 0.002, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
    };
    fiber.update_state(&du2, false, &ctx).unwrap();
    assert_relative_eq!(fiber.trial_disp[4], 0.003, epsilon = 1e-12);
    fiber.revert_state();
    assert_relative_eq!(fiber.trial_disp[4], 0.001, epsilon = 1e-12);
    assert_relative_eq!(fiber.committed_disp[4], 0.001, epsilon = 1e-12);
}

#[test]
fn test_snapshot_restore() {
    let mut fiber = make_test_fiber_beam(None);
    let ctx = Ctx {
        model: &build_test_model(None),
    };

    let du = LocalVec {
        data: SmallVec::from_slice(&[0.0, 0.0, 0.0, 0.0, 0.001, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
    };
    fiber.update_state(&du, true, &ctx).unwrap();
    let snap = fiber.snapshot_state();

    let du2 = LocalVec {
        data: SmallVec::from_slice(&[0.0, 0.0, 0.0, 0.0, 0.002, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
    };
    fiber.update_state(&du2, false, &ctx).unwrap();
    assert_relative_eq!(fiber.trial_disp[4], 0.003, epsilon = 1e-12);

    fiber.restore_state(&*snap);
    assert_relative_eq!(fiber.trial_disp[4], 0.001, epsilon = 1e-12);
    assert_relative_eq!(fiber.committed_disp[4], 0.001, epsilon = 1e-12);
}

#[test]
fn test_torsional_stiffness_and_internal_force() {
    let g = 78846.0;
    let j = 1.0e6;
    let l = 3000.0;
    let expected_kt = g * j / l;

    let mut fiber = make_torsion_fiber_beam(g, j);
    let ctx = Ctx {
        model: &build_test_model(Some(g)),
    };
    let zero_du = LocalVec {
        data: SmallVec::from_elem(0.0, 12),
    };
    fiber.update_state(&zero_du, false, &ctx).unwrap();

    let k = fiber.tangent_stiffness(&ctx);
    assert!(
        (k.get(3, 3) - expected_kt).abs() < 1e-6 * expected_kt.max(1.0),
        "K[3][3] should be G*J/L: expected {}, got {}",
        expected_kt,
        k.get(3, 3)
    );
    assert!(
        (k.get(9, 9) - expected_kt).abs() < 1e-6 * expected_kt.max(1.0),
        "K[9][9] should be G*J/L: expected {}, got {}",
        expected_kt,
        k.get(9, 9)
    );
    assert!(
        (k.get(3, 9) + expected_kt).abs() < 1e-6 * expected_kt.max(1.0),
        "K[3][9] should be -G*J/L: expected {}, got {}",
        -expected_kt,
        k.get(3, 9)
    );
    assert!(
        (k.get(9, 3) + expected_kt).abs() < 1e-6 * expected_kt.max(1.0),
        "K[9][3] should be -G*J/L: expected {}, got {}",
        -expected_kt,
        k.get(9, 3)
    );

    let theta_i = 0.01;
    let theta_j = -0.005;
    let du = LocalVec {
        data: smallvec::smallvec![
            0.0, 0.0, 0.0, theta_i, 0.0, 0.0, 0.0, 0.0, 0.0, theta_j, 0.0, 0.0,
        ],
    };
    fiber.update_state(&du, true, &ctx).unwrap();
    let f = fiber.internal_force(&ctx);

    let expected_mx_i = expected_kt * (theta_i - theta_j);
    assert!(
        (f.data[3] - expected_mx_i).abs() < 1e-6 * expected_mx_i.abs().max(1.0),
        "Mx_i should be kt*(θ_i - θ_j): expected {}, got {}",
        expected_mx_i,
        f.data[3]
    );
    assert!(
        (f.data[9] + expected_mx_i).abs() < 1e-6 * expected_mx_i.abs().max(1.0),
        "Mx_j should be -Mx_i: expected {}, got {}",
        -expected_mx_i,
        f.data[9]
    );
}

#[test]
fn 不正な質量特性でもfiberは静的用に生成でき両質量形式で失敗する() {
    let mut model = build_test_model(Some(78846.15));
    model.materials[0].category = MaterialCategory::Concrete;
    model.materials[0].density = 2.4e-9;
    model.sections[0].shape = Some(sepika_core::section_shape::SectionShape::RcColumnRect {
        b: 400.0,
        d: 400.0,
        rebar: sepika_core::section_shape::RcRectColumnRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
            x: vec![],
            y: vec![],
            cover: 0.0,
            hoop: sepika_core::section_shape::RectColumnHoop {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(0.0),
                pitch: 0.0,
                legs_x: 0,
                legs_y: 0,
            },
        },
    });
    model.materials[0].fc = Some(30.0);
    let mut fiber = FiberBeam::with_plastic_zone(
        &model.elements[0],
        &model,
        300.0,
        StrengthBasis::Nominal,
        AnalysisKind::Incremental,
    );
    fiber.mass_properties_error = Some("断面形状が不正です".into());
    for opt in [
        crate::behavior::MassOption::Lumped,
        crate::behavior::MassOption::Consistent,
    ] {
        let result =
            std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| fiber.mass_matrix(opt)));
        assert!(result.is_err());
    }
}

#[test]
fn fiberの純ねじり行列は質量極二次モーメントを使う() {
    let g = 78846.0;
    let j = 1.0e6;
    let iy = 2.0e8;
    let iz = 5.0e7;
    let density = 7.85e-9;
    let length: f64 = 3000.0;
    let mut model = build_test_model(Some(g));
    model.sections[0].j = j;
    model.sections[0].property_basis.j = sepika_core::model::PropertyBasis::Supplied;
    model.sections[0].iy = iy;
    model.sections[0].iz = iz;
    model.materials[0].density = density;
    let mut fiber = FiberBeam::with_plastic_zone(
        &model.elements[0],
        &model,
        300.0,
        StrengthBasis::Nominal,
        AnalysisKind::Incremental,
    );
    let ctx = Ctx { model: &model };
    let zero_du = LocalVec {
        data: SmallVec::from_elem(0.0, 12),
    };
    fiber.update_state(&zero_du, false, &ctx).unwrap();
    let stiffness = fiber.tangent_stiffness(&ctx);
    let mass = fiber.mass_matrix(crate::behavior::MassOption::Consistent);
    let expected = 3.0 * g * j / (density * (iy + iz) * length.powi(2));
    let actual = stiffness.get(9, 9) / mass.get(9, 9);
    assert_relative_eq!(actual, expected, max_relative = 1e-10);
}

#[test]
fn test_vertical_column_rz_nonsingular() {
    let g = 78846.0;
    let j = 1.0e6;
    let l = 3000.0;

    let model = Model {
        nodes: vec![
            Node {
                id: NodeId(0),
                coord: [0.0, 0.0, 0.0],
                restraint: Default::default(),
                mass: None,
                story: None,
                support_spring: None,
            },
            Node {
                id: NodeId(1),
                coord: [0.0, 0.0, l],
                restraint: Default::default(),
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
            frame_use: None,
            id: SectionId(0),
            name: "col".to_string(),
            area: 10000.0,
            iy: 8.333e6,
            iz: 8.333e6,
            j,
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
            shear: Some(g),
            fc: None,
            fy: Some(1e20),
        }],
        ..Default::default()
    };

    let mut fiber = FiberBeam::with_plastic_zone(
        &model.elements[0],
        &model,
        300.0,
        StrengthBasis::Nominal,
        AnalysisKind::Incremental,
    );
    let ctx = Ctx {
        model: &Model::default(),
    };
    let zero_du = LocalVec {
        data: SmallVec::from_elem(0.0, 12),
    };
    fiber.update_state(&zero_du, false, &ctx).unwrap();

    let k = fiber.tangent_stiffness(&ctx);
    let k55 = k.get(5, 5);
    let k11_11 = k.get(11, 11);
    assert!(
        k55 > 0.0,
        "global rz_i (k[5][5]) must be > 0 with torsion stiffness, got {}",
        k55
    );
    assert!(
        k11_11 > 0.0,
        "global rz_j (k[11][11]) must be > 0 with torsion stiffness, got {}",
        k11_11
    );
}

#[test]
fn 剛体回転で内力が生じない() {
    let mut plain = build_test_model(Some(78846.15));
    set_square500_shear_section(&mut plain);
    let cases = [
        ("固定端", plain),
        ("剛域", build_rigid_zone_model(400.0, 250.0)),
        (
            "i端ピン",
            build_release_model([EndCondition::Pinned, EndCondition::Fixed]),
        ),
    ];
    let theta = 1.0e-4;
    let length_mm = 3000.0;
    let mut displacement = [0.0; 12];
    displacement[5] = theta;
    displacement[7] = theta * length_mm;
    displacement[11] = theta;
    let du = LocalVec {
        data: SmallVec::from_slice(&displacement),
    };

    for (case, model) in cases {
        let ctx = Ctx { model: &model };
        let mut fiber = FiberBeam::with_plastic_zone(
            &model.elements[0],
            &model,
            300.0,
            StrengthBasis::Nominal,
            AnalysisKind::Incremental,
        );
        fiber.update_state(&du, false, &ctx).unwrap();
        let force = fiber.internal_force(&ctx);
        for (i, value) in force.data.iter().enumerate() {
            assert!(
                value.abs() < 1.0,
                "{case}: 剛体回転で内力が発生: dof {i} = {value}"
            );
        }
    }
}

// 片持ち梁の先端柔性は曲げ L³/(3EI) とせん断 L/(GA_s) の和。
#[test]
fn test_fiber_initial_lateral_stiffness_matches_timoshenko_theory() {
    let mut model = build_test_model(Some(78846.15));
    set_square500_shear_section(&mut model);

    let mut fiber = FiberBeam::with_plastic_zone(
        &model.elements[0],
        &model,
        300.0,
        StrengthBasis::Nominal,
        AnalysisKind::Incremental,
    );
    let ctx = Ctx { model: &model };
    let zero = LocalVec {
        data: SmallVec::from_elem(0.0, 12),
    };
    fiber.update_state(&zero, false, &ctx).unwrap();
    let k = fiber.tangent_stiffness(&ctx);

    let a = k.get(7, 7);
    let b = k.get(7, 11);
    let c = k.get(11, 11);
    let k_tip = (a * c - b * b) / c;

    let e = 205000.0;
    let g = 78846.15;
    let l: f64 = 3000.0;
    let ei = e * 5.2083333e9;
    let gas = g * 208333.0;
    let k_timo = 1.0 / (l.powi(3) / (3.0 * ei) + l / gas);
    approx::assert_relative_eq!(k_tip, k_timo, max_relative = 0.01);
}

// ファイバーの図心に面積を集中させるとEIが減るため、連続断面との比較では離散化誤差が混ざる。
#[test]
fn test_fiber_elastic_stiffness_matches_timoshenko_beam_element() {
    let g = 78846.15;
    let (b_w, d_h): (f64, f64) = (300.0, 600.0);
    let (nw, nd) = (12.0, 20.0);
    let area = b_w * d_h;
    let iz_elem = b_w * d_h.powi(3) / 12.0 * (1.0 - 1.0 / (nd * nd));
    let iy_elem = d_h * b_w.powi(3) / 12.0 * (1.0 - 1.0 / (nw * nw));
    let as_y_elem = 120000.0;
    let as_z_elem = 80000.0;
    let j = 1.0e6;

    let mut model = build_test_model(Some(g));
    model.sections[0].depth = d_h;
    model.sections[0].width = b_w;
    model.sections[0].area = area;
    model.sections[0].iy = iz_elem;
    model.sections[0].iz = iy_elem;
    model.sections[0].as_z = as_y_elem;
    model.sections[0].as_y = as_z_elem;
    model.sections[0].j = j;
    model.sections[0].property_basis.j = sepika_core::model::PropertyBasis::Supplied;

    let mut fiber = FiberBeam::with_plastic_zone(
        &model.elements[0],
        &model,
        300.0,
        StrengthBasis::Nominal,
        AnalysisKind::Incremental,
    );
    let ctx = Ctx { model: &model };
    let zero = LocalVec {
        data: SmallVec::from_elem(0.0, 12),
    };
    fiber.update_state(&zero, false, &ctx).unwrap();
    let k_fb = fiber.tangent_stiffness(&ctx);

    let mut be = make_test_beam_element(as_y_elem);
    be.a = area;

    be.iy = iy_elem;
    be.iz = iz_elem;
    be.j = j;
    be.as_y = as_y_elem;
    be.as_z = as_z_elem;
    let k_be = be.tangent_stiffness(&ctx);

    let kmax = (0..12)
        .flat_map(|i| (0..12).map(move |j| (i, j)))
        .map(|(i, j)| k_be.get(i, j).abs())
        .fold(0.0_f64, f64::max);
    for i in 0..12 {
        for j in 0..12 {
            let diff = (k_fb.get(i, j) - k_be.get(i, j)).abs();
            assert!(
                diff <= 1e-9 * kmax,
                "K({i},{j}) が Timoshenko 梁と不一致: fiber={}, beam={}, 差={diff:.3e}",
                k_fb.get(i, j),
                k_be.get(i, j)
            );
        }
    }
}

/// 500角・as_y/as_z 付き（φ>0）の断面パラメータをテストモデルへ設定する。
fn set_square500_shear_section(model: &mut Model) {
    model.sections[0].depth = 500.0;
    model.sections[0].width = 500.0;
    model.sections[0].area = 250000.0;
    model.sections[0].iy = 5.2083333e9;
    model.sections[0].iz = 5.2083333e9;
    model.sections[0].as_y = 208333.0;
    model.sections[0].as_z = 208333.0;
}

// 端部の一点積分で曲げ剛性が数％大きくなるため、片持ち梁の理論値との厳密な一致は求められない。
#[test]
fn test_plastic_zone_phi_positive_timoshenko_behavior() {
    let mut model = build_test_model(Some(78846.15));
    set_square500_shear_section(&mut model);
    model.elements[0].plastic_zone = Some(250.0);
    let ctx = Ctx { model: &model };
    let build = || {
        FiberBeam::with_plastic_zone(
            &model.elements[0],
            &model,
            250.0,
            StrengthBasis::Nominal,
            AnalysisKind::Incremental,
        )
    };

    let theta = 1.0e-4;
    let l = 3000.0;
    let mut fb = build();
    let du = LocalVec {
        data: SmallVec::from_slice(&[
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            theta,
            0.0,
            theta * l,
            0.0,
            0.0,
            0.0,
            theta,
        ]),
    };
    fb.update_state(&du, false, &ctx).unwrap();
    let f = fb.internal_force(&ctx);
    for (i, v) in f.data.iter().enumerate() {
        assert!(v.abs() < 1.0, "塑性化域+φ>0 で客観性違反: dof {i} = {v}");
    }

    let h = 1e-6;
    let u0: [f64; 12] = [
        0.1, 0.2, -0.1, 0.0005, 0.001, -0.0005, -0.05, 0.15, 0.1, -0.0005, 0.0008, 0.0002,
    ];
    let mut b0 = build();
    b0.update_state(
        &LocalVec {
            data: SmallVec::from_slice(&u0),
        },
        false,
        &ctx,
    )
    .unwrap();
    let f0 = b0.internal_force(&ctx);
    let k = b0.tangent_stiffness(&ctx);
    let kmax = (0..12)
        .flat_map(|i| (0..12).map(move |j| (i, j)))
        .map(|(i, j)| k.get(i, j).abs())
        .fold(0.0_f64, f64::max);
    for j in 0..12 {
        let mut up = u0;
        up[j] += h;
        let mut bp = build();
        bp.update_state(
            &LocalVec {
                data: SmallVec::from_slice(&up),
            },
            false,
            &ctx,
        )
        .unwrap();
        let fp = bp.internal_force(&ctx);
        for i in 0..12 {
            let fd = (fp.data[i] - f0.data[i]) / h;
            let err = (fd - k.get(i, j)).abs() / kmax;
            assert!(
                err < 1e-6,
                "塑性化域+φ>0 で K≠∂f/∂u: ({i},{j}) 誤差={err:.3e}"
            );
        }
    }

    let mut fb2 = build();
    let zero = LocalVec {
        data: SmallVec::from_elem(0.0, 12),
    };
    fb2.update_state(&zero, false, &ctx).unwrap();
    let k2 = fb2.tangent_stiffness(&ctx);
    let a = k2.get(7, 7);
    let b = k2.get(7, 11);
    let c = k2.get(11, 11);
    let k_tip = (a * c - b * b) / c;
    let ei = 205000.0 * 5.2083333e9;
    let gas = 78846.15 * 208333.0;
    let k_timo = 1.0 / (l.powi(3) / (3.0 * ei) + l / gas);
    let ratio = k_tip / k_timo;
    assert!(
        (0.95..1.15).contains(&ratio),
        "塑性化域+φ>0 の先端剛性が理論値帯を外れた: ratio={ratio}"
    );
}

#[test]
fn 接線剛性は内力の変位勾配と一致する() {
    let rigid = build_rigid_zone_model(400.0, 250.0);
    let mut released = build_rigid_zone_model(400.0, 250.0);
    released.elements[0].end_cond = [
        EndCondition::SemiRigid { k_theta: 2.0e12 },
        EndCondition::Pinned,
    ];
    let cases = [
        ("剛域なし・固定端", build_test_model(Some(78846.15))),
        ("剛域", rigid),
        ("剛域・i端半剛・j端ピン", released),
    ];
    let h = 1e-6;
    let u0 = [
        0.1, 0.2, -0.1, 0.0005, 0.001, -0.0005, -0.05, 0.15, 0.1, -0.0005, 0.0008, 0.0002,
    ];

    for (case, model) in cases {
        let ctx = Ctx { model: &model };
        let at_displacement = |u: &[f64; 12]| {
            let mut beam = FiberBeam::with_plastic_zone(
                &model.elements[0],
                &model,
                300.0,
                StrengthBasis::Nominal,
                AnalysisKind::Incremental,
            );
            beam.update_state(
                &LocalVec {
                    data: SmallVec::from_slice(u),
                },
                false,
                &ctx,
            )
            .unwrap();
            beam
        };
        let beam = at_displacement(&u0);
        let f0 = beam.internal_force(&ctx);
        let k = beam.tangent_stiffness(&ctx);
        let kmax = (0..12)
            .flat_map(|i| (0..12).map(move |j| (i, j)))
            .map(|(i, j)| k.get(i, j).abs())
            .fold(0.0_f64, f64::max);

        for j in 0..12 {
            let mut up = u0;
            up[j] += h;
            let fp = at_displacement(&up).internal_force(&ctx);
            for i in 0..12 {
                let fd = (fp.data[i] - f0.data[i]) / h;
                let tangent = k.get(i, j);
                let err = (fd - tangent).abs() / kmax;
                assert!(
                    err < 1e-6,
                    "{case}: K({i}, {j})={tangent}, FD={fd}, 相対誤差={err:.3e}"
                );
            }
        }
    }
}

/// plastic_zone 付きのテストモデルから塑性化域考慮 FiberBeam を生成する。
fn make_plastic_zone_fiber(lp: f64, fy: Option<f64>) -> FiberBeam {
    let mut model = build_test_model(None);
    model.elements[0].plastic_zone = Some(lp);
    model.materials[0].fy = fy;
    FiberBeam::with_plastic_zone(
        &model.elements[0],
        &model,
        lp,
        StrengthBasis::Nominal,
        AnalysisKind::Incremental,
    )
}

#[test]
fn test_plastic_zone_elastic_axial_and_timoshenko_stiffness() {
    let model = build_test_model(None);
    let ctx = Ctx { model: &model };
    let pz_axial = make_plastic_zone_fiber(300.0, Some(1e20));
    let k_axial = pz_axial.tangent_stiffness(&ctx);
    let ea_over_l = 205000.0 * 20000.0 / 3000.0;
    assert_relative_eq!(k_axial.get(0, 0), ea_over_l, max_relative = 1e-9);
    let k_el = &pz_axial.hinge.k_el;
    let ratio = k_el.get(1, 1) / k_el.get(2, 2);
    // G=79000、A_s=20000/1.2、L=3000 を Timoshenko の式に代入した値。
    let expected = 3.959_047_777_592_808;
    assert!(
        (ratio - expected).abs() / expected < 1e-12,
        "k_el(1,1)/k_el(2,2)={} expected Timoshenko ratio={}",
        ratio,
        expected
    );
    assert!(k_el.get(1, 1) > k_el.get(2, 2));
}

#[test]
fn test_plastic_zone_yield_reduces_stiffness() {
    let mut fb = make_plastic_zone_fiber(300.0, Some(235.0));
    let model = build_test_model(None);
    let ctx = Ctx { model: &model };
    let k0 = fb.tangent_stiffness(&ctx);

    let du = LocalVec {
        data: SmallVec::from_slice(&[0.0, 0.0, 0.0, 0.0, 0.05, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
    };
    fb.update_state(&du, false, &ctx).unwrap();
    let k1 = fb.tangent_stiffness(&ctx);
    assert!(
        k1.get(4, 4) < 0.9 * k0.get(4, 4),
        "降伏後の回転剛性は低下するはず: k0={}, k1={}",
        k0.get(4, 4),
        k1.get(4, 4)
    );
    assert!(k1.get(4, 4) > 0.0);
}

#[test]
fn test_plastic_zone_snapshot_and_checkpoint_restore_trial_and_committed_state() {
    let mut fb = make_plastic_zone_fiber(300.0, Some(235.0));
    let model = build_test_model(None);
    let ctx = Ctx { model: &model };
    let du = LocalVec {
        data: SmallVec::from_slice(&[0.0, 0.0, 0.0, 0.0, 0.02, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
    };
    fb.update_state(&du, true, &ctx).unwrap();
    let committed = fb.internal_force(&ctx).data;
    let du2 = LocalVec {
        data: SmallVec::from_slice(&[0.0, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
    };
    fb.update_state(&du2, false, &ctx).unwrap();
    let trial = fb.internal_force(&ctx).data;
    assert_ne!(trial, committed);
    let snapshot = fb.snapshot_state();
    let checkpoint = fb.serialize_checkpoint();

    fb.revert_state();
    fb.restore_state(snapshot.as_ref());
    assert_eq!(fb.internal_force(&ctx).data, trial);

    let mut fb2 = make_plastic_zone_fiber(300.0, Some(235.0));
    fb2.deserialize_checkpoint(&checkpoint).unwrap();
    assert_eq!(fb2.internal_force(&ctx).data, trial);

    fb.revert_state();
    fb2.revert_state();
    assert_eq!(fb.internal_force(&ctx).data, committed);
    assert_eq!(fb2.internal_force(&ctx).data, committed);
    fb.update_state(&du2, false, &ctx).unwrap();
    fb2.update_state(&du2, false, &ctx).unwrap();
    let f1 = fb.internal_force(&ctx);
    let f2 = fb2.internal_force(&ctx);
    for i in 0..12 {
        assert_relative_eq!(f1.data[i], f2.data[i], epsilon = 1e-6);
    }
}

/// RC 断面（矩形柱＋配筋）のファイバー柱は、コンクリート格子に加えて主筋が
/// 点ファイバーとして分離配置される。
/// RC 断面（矩形柱＋配筋、500 角・Fc30）のファイバー柱モデル。
pub(super) fn rc_fiber_model() -> Model {
    use sepika_core::section_shape::{RcRectColumnRebar, RectColumnHoop, SectionShape};

    let shape = SectionShape::RcColumnRect {
        b: 500.0,
        d: 500.0,
        rebar: RcRectColumnRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(25.0),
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
    };
    let mut sec = shape.to_section(SectionId(0), "C500".into());
    sec.material = Some(MaterialId(0));
    sec.rebar_material = Some(MaterialId(1));
    sec.shear_rebar_material = Some(MaterialId(1));
    Model {
        nodes: vec![
            Node {
                id: NodeId(0),
                coord: [0.0, 0.0, 0.0],
                restraint: Default::default(),
                mass: None,
                story: None,
                support_spring: None,
            },
            Node {
                id: NodeId(1),
                coord: [0.0, 0.0, 3000.0],
                restraint: Default::default(),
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
            force_regime: ForceRegime::Fiber,
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        }],
        sections: vec![sec],
        materials: vec![
            Material {
                approved_rebar: Default::default(),
                strength_factor: None,
                concrete_class: Default::default(),
                id: MaterialId(0),
                name: "FC30".into(),
                category: MaterialCategory::Concrete,
                young: 25000.0,
                poisson: 0.2,
                density: 2.4e-9,
                shear: None,
                fc: Some(30.0),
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
        ..Default::default()
    }
}

#[test]
fn rc_beam_requires_every_tension_bar_and_checks_the_compressed_corner() {
    let section = FiberSection {
        fibers: [
            (0, 0.0, 0.0),
            (1, 240.0, -120.0),
            (1, 240.0, 120.0),
            (1, -240.0, 0.0),
        ]
        .map(|(material, y, z)| Fiber {
            material,
            y,
            z,
            area: 400.0,
        })
        .into(),
    };
    let steel = || steel_fiber_material(205000.0, Some(345.0));
    let mut gp = GaussPoint::new(
        -1.0,
        section,
        vec![
            concrete_fiber_material(Some(24.0), 23000.0, HysteresisModel::Retrograde),
            steel(),
            steel(),
            steel(),
        ],
    );
    let state = |gp: &GaussPoint, ky| gp.rc_beam_state([0.001, ky, -0.000009], 400.0, 600.0);
    gp.trial_stress = vec![0.0, 350.0, 344.9, -200.0];
    assert_eq!(state(&gp, 0.0), RcBeamEndState::BeforeYield);
    gp.trial_stress[2] = 345.0;
    assert_eq!(state(&gp, 0.0), RcBeamEndState::TopYield);
    // 二軸曲げで圧縮縁の中央は1.70‰、角は2.10‰。Fc24の圧縮強度時は約2.074‰。
    for ky in [-0.000002, 0.000002] {
        assert_eq!(state(&gp, ky), RcBeamEndState::CompressionLimit);
    }
}

#[test]
fn steel_and_rc_bars_share_horizontal_asymptotes_for_both_analysis_kinds() {
    let mut steel = build_test_model(None);
    steel.materials[0].fy = Some(235.0);
    for (model, tag, fy) in [(steel, 2, 235.0), (rc_fiber_model(), 1, 345.0)] {
        for kind in [AnalysisKind::Incremental, AnalysisKind::TimeHistory] {
            let beam = FiberBeam::with_plastic_zone(
                &model.elements[0],
                &model,
                300.0,
                StrengthBasis::Nominal,
                kind,
            );
            for point in &beam.gauss_points {
                let index = point
                    .section
                    .fibers
                    .iter()
                    .position(|f| f.material == tag)
                    .unwrap();
                for sign in [-1.0, 1.0] {
                    let (stress, tangent) = point.mats[index].probe(sign * 0.03);
                    assert_relative_eq!(stress, sign * fy, epsilon = 1e-9);
                    assert!(tangent.abs() < 1e-9);
                }
            }
        }
    }
}

#[test]
fn test_rc_fiber_section_includes_separated_rebar() {
    let model = rc_fiber_model();
    let fb = FiberBeam::with_plastic_zone(
        &model.elements[0],
        &model,
        300.0,
        StrengthBasis::Nominal,
        AnalysisKind::Incremental,
    );
    let gp = &fb.gauss_points[0];
    assert!(
        gp.section.fibers.len() > 240,
        "主筋ファイバーが分離配置されていない: {}",
        gp.section.fibers.len()
    );
    let rebar_count = gp.section.fibers.iter().filter(|f| f.material == 1).count();
    assert_eq!(
        rebar_count, 12,
        "主筋本数（交点を共有して12）: {rebar_count}"
    );
    let max_abs_z = gp
        .section
        .fibers
        .iter()
        .filter(|f| f.material == 1)
        .map(|f| f.z.abs())
        .fold(0.0_f64, f64::max);
    assert!(max_abs_z > 180.0, "主筋が最外縁近くにない: {max_abs_z}");
}

#[test]
fn fc_at_or_below_60_uses_material_young_in_concrete_materials() {
    for fc in [21.0, 60.0] {
        for rule in [HysteresisModel::Retrograde, HysteresisModel::OriginOriented] {
            let young = 30000.0;
            let mut material = concrete_fiber_material(Some(fc), young, rule);
            let (stress, tangent) = material.trial(0.0);
            assert_eq!(stress, 0.0, "rule={rule:?} fc={fc}: ひずみ0の応力");
            assert_relative_eq!(tangent, young, max_relative = 1e-12);

            let eps_c0 = material.reference_strain();
            let (compression_stress, _) = material.trial(-0.5 * eps_c0);
            let mut reference = sepika_material::ConcreteNewRc::new(fc, 2.0);
            reference.set_initial_tangent(young);
            reference.set_concrete_hysteresis(rule == HysteresisModel::OriginOriented);
            assert_relative_eq!(
                compression_stress,
                reference.trial(-0.5 * eps_c0).0,
                max_relative = 1e-12
            );

            let crack_strain = 2.0 / young;
            assert_relative_eq!(material.trial(crack_strain).0, 2.0, max_relative = 1e-12);
        }
    }

    let mut steel = steel_fiber_material(205000.0, Some(345.0));
    let (stress, tangent) = steel.trial(0.0);
    assert_eq!(stress, 0.0);
    assert_relative_eq!(tangent, 205000.0, max_relative = 1e-9);
}

#[test]
fn concrete_fiber_input_limits_strength_class_and_young_modulus() {
    use sepika_core::units::ConcreteClass;

    for (fc, young, class, expected) in [
        (18.0, 24_000.0, ConcreteClass::Normal, None),
        (60.0, 33_500.0, ConcreteClass::Normal, None),
        (17.0, 24_000.0, ConcreteClass::Normal, Some("Fc=18～60")),
        (80.0, 33_500.0, ConcreteClass::Normal, Some("Fc=18～60")),
        (
            24.0,
            27_000.0,
            ConcreteClass::Lightweight1,
            Some("普通コンクリート"),
        ),
        (
            60.0,
            10_000.0,
            ConcreteClass::Normal,
            Some("上昇枝が成立しません"),
        ),
    ] {
        let mut model = rc_fiber_model();
        model.materials[0].fc = Some(fc);
        model.materials[0].young = young;
        model.materials[0].concrete_class = class;
        let result = FiberBeam::try_with_plastic_zone(
            &model.elements[0],
            &model,
            300.0,
            StrengthBasis::Nominal,
            AnalysisKind::Incremental,
        );
        if let Some(expected) = expected {
            let reason = result.err().expect("対象外の材料を受け付けた");
            assert!(reason.contains(expected), "{reason}");
        } else {
            assert!(result.is_ok(), "Fc={fc}, E={young}");
        }
    }
}

#[test]
#[should_panic(expected = "設計基準強度 Fc が未設定です")]
fn concrete_fiber_material_rejects_missing_fc() {
    concrete_fiber_material(None, 30000.0, HysteresisModel::Retrograde);
}

#[test]
fn test_rc_plastic_zone_fiber_tangent_stays_positive_in_elastic_range() {
    let model = rc_fiber_model();
    let ctx = Ctx { model: &model };
    let mut fb = FiberBeam::with_plastic_zone(
        &model.elements[0],
        &model,
        250.0,
        StrengthBasis::Nominal,
        AnalysisKind::Incremental,
    );

    let h = &fb.hinge;
    let d0 = fb.gauss_points[0].cached_stiff;
    assert_relative_eq!(h.d0[0][2][2], d0[2][2], max_relative = 1e-12);
    let nominal_eiz = 25000.0 * model.sections[0].iy;
    assert!(
        d0[2][2] > 0.5 * nominal_eiz && d0[2][2] < 2.0 * nominal_eiz,
        "初期断面剛性が公称 E·I とかけ離れている: EIz_sec={}, E·Iy={}",
        d0[2][2],
        nominal_eiz
    );

    let eps_axial = (25000.0 * model.sections[0].area * 0.2 / 3000.0) / d0[0][0];
    let end_moment_nmm = 6.0 * nominal_eiz * 0.2 / 3000.0_f64.powi(2);
    let original_max_concrete_strain = fb.gauss_points[0]
        .section
        .fibers
        .iter()
        .filter(|fiber| fiber.material == 0)
        .map(|fiber| {
            eps_axial
                + end_moment_nmm / d0[1][1] * fiber.z.abs()
                + end_moment_nmm / d0[2][2] * fiber.y.abs()
        })
        .fold(0.0_f64, f64::max);
    assert!(original_max_concrete_strain > 2.0 / 25000.0);
    assert!(original_max_concrete_strain * 0.1 < 2.0 / 25000.0);
    let du = LocalVec {
        data: SmallVec::from_slice(&[
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.02, 0.02, 0.02, 0.0, 0.0, 0.0,
        ]),
    };
    fb.update_state(&du, false, &ctx).unwrap();
    assert!(fb.ductility_probe().unwrap().max_tension_strain < 2.0 / 25000.0);
    let k = fb.tangent_stiffness(&ctx);
    for i in 0..12 {
        assert!(
            k.get(i, i) >= 0.0,
            "弾性域なのに接線剛性の対角が負: K[{i}][{i}]={}",
            k.get(i, i)
        );
    }
}

/// 剛域長 λi・λj を与えたテストモデル（節点間長 3000mm、500 角・せん断断面付き）。
fn build_rigid_zone_model(li: f64, lj: f64) -> Model {
    let mut model = build_test_model(Some(78846.15));
    set_square500_shear_section(&mut model);
    model.elements[0].rigid_zone = sepika_core::model::RigidZone {
        length_i: li,
        length_j: lj,
        face_i: Some(li),
        face_j: Some(lj),
        ..Default::default()
    };
    model
}

// 軸力と曲げが連成するファイバー要素では、弾性梁のように軸剛性だけを節点間長で補正できない。
#[test]
fn 剛域ありの弾性剛性は軸以外が弾性梁と厳密一致する() {
    let (li, lj) = (400.0, 250.0);
    let (l, l_flex) = (3000.0, 3000.0 - 400.0 - 250.0);
    let g = 78846.15;
    let (b_w, d_h): (f64, f64) = (500.0, 500.0);
    let (nw, nd) = (12.0, 20.0);
    let area = b_w * d_h;
    let iz_elem = b_w * d_h.powi(3) / 12.0 * (1.0 - 1.0 / (nd * nd));
    let iy_elem = d_h * b_w.powi(3) / 12.0 * (1.0 - 1.0 / (nw * nw));
    let as_y_elem = 208333.0;
    let as_z_elem = 150000.0;
    let j = 1.0e6;

    let mut model = build_rigid_zone_model(li, lj);
    model.sections[0].depth = d_h;
    model.sections[0].width = b_w;
    model.sections[0].area = area;
    model.sections[0].iy = iz_elem;
    model.sections[0].iz = iy_elem;
    model.sections[0].as_z = as_y_elem;
    model.sections[0].as_y = as_z_elem;
    model.sections[0].j = j;
    model.sections[0].property_basis.j = sepika_core::model::PropertyBasis::Supplied;

    let ctx = Ctx { model: &model };
    let zero = LocalVec {
        data: SmallVec::from_elem(0.0, 12),
    };
    let mut fiber = FiberBeam::with_plastic_zone(
        &model.elements[0],
        &model,
        300.0,
        StrengthBasis::Nominal,
        AnalysisKind::Incremental,
    );
    assert_relative_eq!(fiber.flex_length, l_flex, max_relative = 1e-12);
    fiber.update_state(&zero, false, &ctx).unwrap();
    let k_fb = fiber.tangent_stiffness(&ctx);

    let mut be = make_test_beam_element(as_y_elem);
    be.a = area;

    be.iy = iy_elem;
    be.iz = iz_elem;
    be.j = j;
    be.as_y = as_y_elem;
    be.as_z = as_z_elem;
    be.rigid = model.elements[0].rigid_zone;
    let k_be = be.tangent_stiffness(&ctx);

    let kmax = (0..12)
        .flat_map(|i| (0..12).map(move |j| (i, j)))
        .map(|(i, j)| k_be.get(i, j).abs())
        .fold(0.0_f64, f64::max);
    for i in 0..12 {
        for j in 0..12 {
            if [0, 6].contains(&i) || [0, 6].contains(&j) {
                continue;
            }
            let diff = (k_fb.get(i, j) - k_be.get(i, j)).abs();
            assert!(
                diff <= 1e-9 * kmax,
                "K({i},{j}) が剛域つき Timoshenko 梁と不一致: fiber={}, beam={}, 差={diff:.3e}",
                k_fb.get(i, j),
                k_be.get(i, j)
            );
        }
    }
    let ea = 205000.0 * area;
    assert_relative_eq!(k_be.get(0, 0), ea / l, max_relative = 1e-9);
    assert_relative_eq!(k_fb.get(0, 0), ea / l, max_relative = 1e-9);
    assert_relative_eq!(k_fb.get(3, 3), g * j / l, max_relative = 1e-9);
    assert_relative_eq!(k_be.get(3, 3), g * j / l, max_relative = 1e-9);
}

#[test]
fn 剛域は片持ち先端の曲げ剛性を増大させる() {
    let ctx_model_none = {
        let mut m = build_test_model(Some(78846.15));
        set_square500_shear_section(&mut m);
        m
    };
    let model_rz = build_rigid_zone_model(400.0, 250.0);

    let tip_stiffness = |model: &Model| -> f64 {
        let ctx = Ctx { model };
        let mut fb = FiberBeam::with_plastic_zone(
            &model.elements[0],
            model,
            300.0,
            StrengthBasis::Nominal,
            AnalysisKind::Incremental,
        );
        fb.update_state(
            &LocalVec {
                data: SmallVec::from_elem(0.0, 12),
            },
            false,
            &ctx,
        )
        .unwrap();
        let k = fb.tangent_stiffness(&ctx);
        let (a, b, c) = (k.get(7, 7), k.get(7, 11), k.get(11, 11));
        (a * c - b * b) / c
    };

    let k_none = tip_stiffness(&ctx_model_none);
    let k_rz = tip_stiffness(&model_rz);
    assert!(
        k_rz > k_none * 1.2,
        "剛域で曲げ剛性が十分に増大していない: 剛域なし={k_none:.3e}, 剛域あり={k_rz:.3e}"
    );
}

#[test]
fn 剛域ありの塑性化域は可撓長基準になる() {
    let (li, lj) = (400.0, 250.0);
    let l_flex = 3000.0 - li - lj;
    let lp = 300.0;
    let mut model = build_rigid_zone_model(li, lj);
    model.elements[0].plastic_zone = Some(lp);
    let fb = FiberBeam::with_plastic_zone(
        &model.elements[0],
        &model,
        lp,
        StrengthBasis::Nominal,
        AnalysisKind::Incremental,
    );

    assert_relative_eq!(fb.flex_length, l_flex, max_relative = 1e-12);
    for value in fb.hinge.lp_mm.into_iter().flatten() {
        assert_relative_eq!(value, lp, max_relative = 1e-12);
    }
    assert_eq!(fb.gauss_points.len(), 2);
    for gp in &fb.gauss_points {
        assert_relative_eq!(gp.xi.abs(), 1.0, max_relative = 1e-12);
    }
}

#[test]
fn 可撓長が残らない剛域は無視される() {
    let model = build_rigid_zone_model(2000.0, 1500.0);
    let fb = FiberBeam::with_plastic_zone(
        &model.elements[0],
        &model,
        300.0,
        StrengthBasis::Nominal,
        AnalysisKind::Incremental,
    );
    assert_eq!(fb.rigid_i, 0.0);
    assert_eq!(fb.rigid_j, 0.0);
    assert_relative_eq!(fb.flex_length, fb.length, max_relative = 1e-12);
}

/// 指定した端条件のテストモデル（節点間長 3000mm、500 角・せん断断面付き）。
pub(super) fn build_release_model(end_cond: [EndCondition; 2]) -> Model {
    let mut model = build_test_model(Some(78846.15));
    set_square500_shear_section(&mut model);
    model.elements[0].end_cond = end_cond;
    model
}

/// 弾性状態で `FiberBeam` を組み、初期接線をキャッシュしたうえで返す。
fn elastic_fiber(model: &Model) -> FiberBeam {
    let ctx = Ctx { model };
    let mut fb = FiberBeam::with_plastic_zone(
        &model.elements[0],
        model,
        300.0,
        StrengthBasis::Nominal,
        AnalysisKind::Incremental,
    );
    fb.update_state(
        &LocalVec {
            data: SmallVec::from_elem(0.0, 12),
        },
        false,
        &ctx,
    )
    .unwrap();
    fb
}

#[test]
fn 材端ピンの弾性剛性が弾性梁と一致する() {
    let (b_w, d_h): (f64, f64) = (500.0, 500.0);
    let (nw, nd) = (12.0, 20.0);
    let area = b_w * d_h;
    let iz_elem = b_w * d_h.powi(3) / 12.0 * (1.0 - 1.0 / (nd * nd));
    let iy_elem = d_h * b_w.powi(3) / 12.0 * (1.0 - 1.0 / (nw * nw));
    let as_y_elem = 208333.0;
    let as_z_elem = 150000.0;
    let j = 1.0e6;

    let mut model = build_release_model([EndCondition::Pinned, EndCondition::Fixed]);
    model.sections[0].depth = d_h;
    model.sections[0].width = b_w;
    model.sections[0].area = area;
    model.sections[0].iy = iz_elem;
    model.sections[0].iz = iy_elem;
    model.sections[0].as_z = as_y_elem;
    model.sections[0].as_y = as_z_elem;
    model.sections[0].j = j;
    model.sections[0].property_basis.j = sepika_core::model::PropertyBasis::Supplied;

    let ctx = Ctx { model: &model };
    let fiber = elastic_fiber(&model);
    let k_fb = fiber.tangent_stiffness(&ctx);

    let mut be = make_test_beam_element(as_y_elem);
    be.a = area;

    be.iy = iy_elem;
    be.iz = iz_elem;
    be.j = j;
    be.as_y = as_y_elem;
    be.as_z = as_z_elem;
    be.end_cond = model.elements[0].end_cond;
    let k_be = be.tangent_stiffness(&ctx);

    let kmax = (0..12)
        .flat_map(|i| (0..12).map(move |j| (i, j)))
        .map(|(i, j)| k_be.get(i, j).abs())
        .fold(0.0_f64, f64::max);
    for i in 0..12 {
        for j in 0..12 {
            if [0, 6].contains(&i) || [0, 6].contains(&j) {
                continue;
            }
            let diff = (k_fb.get(i, j) - k_be.get(i, j)).abs();
            assert!(
                diff <= 1e-9 * kmax,
                "K({i},{j}) が材端ピンの弾性梁と不一致: fiber={}, beam={}, 差={diff:.3e}",
                k_fb.get(i, j),
                k_be.get(i, j)
            );
        }
        for r in [3usize, 4, 5] {
            assert!(
                k_fb.get(r, i).abs() < 1e-6 * kmax.max(1.0),
                "ピン端の回転自由度 {r} に剛性が残っている: K({r},{i})={}",
                k_fb.get(r, i)
            );
        }
    }
    assert!(k_fb.get(11, 11) > 0.0);
}

#[test]
fn 材端ピンでは当該端の曲げモーメントがゼロになる() {
    let mut pinned = build_test_model(None);
    pinned.elements[0].end_cond = [EndCondition::Pinned, EndCondition::Fixed];
    let mut fixed = pinned.clone();
    fixed.elements[0].end_cond = [EndCondition::Fixed; 2];
    let du = |uy: f64| LocalVec {
        data: SmallVec::from_slice(&[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, uy, 0.0, 0.0, 0.0, 0.0]),
    };

    let ctx_p = Ctx { model: &pinned };
    let mut fb_p = FiberBeam::with_plastic_zone(
        &pinned.elements[0],
        &pinned,
        crate::factory::plastic_zone_length(&pinned.elements[0], &pinned),
        StrengthBasis::Nominal,
        AnalysisKind::Incremental,
    );
    fb_p.update_state(&du(1.0), false, &ctx_p).unwrap();
    let f_p = fb_p.internal_force(&ctx_p);

    let ctx_f = Ctx { model: &fixed };
    let mut fb_f = FiberBeam::with_plastic_zone(
        &fixed.elements[0],
        &fixed,
        crate::factory::plastic_zone_length(&fixed.elements[0], &fixed),
        StrengthBasis::Nominal,
        AnalysisKind::Incremental,
    );
    fb_f.update_state(&du(1.0), false, &ctx_f).unwrap();
    let f_f = fb_f.internal_force(&ctx_f);

    assert!(
        f_f.data[5].abs() > 1.0e6,
        "剛接端の Mz が小さすぎる: {}",
        f_f.data[5]
    );
    assert!(
        f_p.data[5].abs() < 1e-9 * f_f.data[5].abs(),
        "ピン端に曲げモーメントが残っている: {}",
        f_p.data[5]
    );
    assert!(
        f_p.data[7].abs() < f_f.data[7].abs(),
        "ピン解放で横剛性が下がっていない"
    );
}

#[test]
fn 半剛端は剛接とピンの中間になる() {
    let rot_stiffness = |end_cond: [EndCondition; 2]| -> f64 {
        let model = build_release_model(end_cond);
        let ctx = Ctx { model: &model };
        let fb = elastic_fiber(&model);
        fb.tangent_stiffness(&ctx).get(11, 11)
    };
    let k_fixed = rot_stiffness([EndCondition::Fixed, EndCondition::Fixed]);
    let k_pin = rot_stiffness([EndCondition::Pinned, EndCondition::Fixed]);
    let k_theta = 6.0 * 205000.0 * 5.2083333e9 / 3000.0;
    let k_semi = rot_stiffness([EndCondition::SemiRigid { k_theta }, EndCondition::Fixed]);

    assert!(
        k_pin < k_semi && k_semi < k_fixed,
        "半剛が剛接とピンの中間になっていない: pin={k_pin:.4e}, semi={k_semi:.4e}, fixed={k_fixed:.4e}"
    );
    assert!(
        (k_pin / k_fixed - 0.75).abs() < 0.05,
        "ピン端の回転剛性比が 3/4 から外れている: {:.4}",
        k_pin / k_fixed
    );
    let k_stiff = rot_stiffness([
        EndCondition::SemiRigid {
            k_theta: k_theta * 1.0e8,
        },
        EndCondition::Fixed,
    ]);
    assert_relative_eq!(k_stiff, k_fixed, max_relative = 1e-6);
    let k_soft = rot_stiffness([
        EndCondition::SemiRigid {
            k_theta: k_theta * 1.0e-8,
        },
        EndCondition::Fixed,
    ]);
    assert_relative_eq!(k_soft, k_pin, max_relative = 1e-6);
}

#[test]
fn 降伏後もピン端のモーメント解放が保たれる() {
    let mut model = build_test_model(None);
    model.elements[0].end_cond = [EndCondition::Pinned, EndCondition::Fixed];
    model.materials[0].fy = Some(235.0);
    postyield_pinned_member(&model);
}

fn postyield_pinned_member(model: &Model) -> FiberBeam {
    let ctx = Ctx { model };
    let mut fb = FiberBeam::with_plastic_zone(
        &model.elements[0],
        model,
        crate::factory::plastic_zone_length(&model.elements[0], model),
        StrengthBasis::Nominal,
        AnalysisKind::Incremental,
    );

    let k0 = fb.tangent_stiffness(&ctx);

    for _ in 0..40 {
        let du = LocalVec {
            data: SmallVec::from_slice(&[
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 2.0, 0.0, 0.0, 0.0, 0.0,
            ]),
        };
        fb.update_state(&du, true, &ctx).unwrap();
    }
    assert!(fb.ductility_probe().unwrap().max_yield_ratio > 1.0);
    let f = fb.internal_force(&ctx);
    let m_fixed = f.data[11].abs().max(1.0);
    assert!(
        f.data[5].abs() < 1e-8 * m_fixed,
        "降伏後にピン端へモーメントが残った: Mz_i={}, Mz_j={}",
        f.data[5],
        f.data[11]
    );
    let k = fb.tangent_stiffness(&ctx);
    assert!(
        k.get(7, 7) < 0.95 * k0.get(7, 7),
        "降伏していない（接線剛性が低下していない）: {} vs {}",
        k.get(7, 7),
        k0.get(7, 7)
    );
    fb
}

#[test]
fn ピン端の500角断面は降伏後の釣合いと接線と履歴を保持する() {
    let mut model = build_release_model([EndCondition::Pinned, EndCondition::Fixed]);
    model.materials[0].fy = Some(235.0);
    let ctx = Ctx { model: &model };
    let mut member = postyield_pinned_member(&model);
    assert_eq!(member.hinge.lp_mm, [[250.; 2]; 2]);
    let mut previous = [0.0; 12];
    previous[7] = 80.0;
    for target_mm in [78.0, 60.0, 0.0, -40.0, -80.0, -60.0, 0.0, 80.0] {
        let committed = member.snapshot_state();
        let checkpoint = member.serialize_checkpoint();
        let committed_u = previous;
        let target = {
            let mut u = previous;
            u[7] = target_mm;
            u
        };
        super::constitutive_tests::set_displacement(
            &mut member,
            target,
            &mut previous,
            false,
            &ctx,
        );
        let force = member.internal_force(&ctx);
        let tangent = member.tangent_stiffness(&ctx);
        let trial = member.serialize_checkpoint();
        let raw = member.elem_internal_force(&member.elem_disp(&member.flex_disp()));
        for (end, point) in member.gauss_points.iter().enumerate() {
            for a in 0..3 {
                let q = HINGE_SIGN[end * 3 + a] * raw[HINGE_SLOTS[end * 3 + a]];
                assert_relative_eq!(
                    q,
                    point.cached_force[a],
                    epsilon = if a == 0 {
                        1e-5
                    } else {
                        1e-10 * raw[11].abs().max(1.0)
                    },
                    max_relative = 1e-10
                );
            }
        }
        assert!(raw[4].abs() < 1e-10 * raw[11].abs().max(1.0));
        assert!(raw[5].abs() < 1e-10 * raw[11].abs().max(1.0));
        assert!(force.data[5].abs() < 1e-5);
        for j in [6, 7, 8, 10, 11] {
            let step = if j < 9 { 1e-4 } else { 1e-7 };
            let mut forces = Vec::new();
            for sign in [-1.0, 1.0] {
                member.restore_state(committed.as_ref());
                previous = committed_u;
                let mut u = target;
                u[j] += sign * step;
                super::constitutive_tests::set_displacement(
                    &mut member,
                    u,
                    &mut previous,
                    false,
                    &ctx,
                );
                forces.push(member.internal_force(&ctx));
            }
            for i in 0..12 {
                let derivative = (forces[1].data[i] - forces[0].data[i]) / (2.0 * step);
                assert_relative_eq!(
                    tangent.get(i, j),
                    derivative,
                    epsilon = 0.5,
                    max_relative = 2e-6
                );
            }
        }
        member.deserialize_checkpoint(&trial).unwrap();
        assert_eq!(member.internal_force(&ctx).data, force.data);
        assert_eq!(member.tangent_stiffness(&ctx).data, tangent.data);
        member.revert_state();
        assert_eq!(member.serialize_checkpoint(), checkpoint);
        previous = committed_u;
        super::constitutive_tests::set_displacement(
            &mut member,
            target,
            &mut previous,
            false,
            &ctx,
        );
        assert_eq!(member.serialize_checkpoint(), trial);
        member.commit_state();
    }
}

#[test]
fn ねじり剛性がない部材はrxを解放しない() {
    let mut model = build_release_model([EndCondition::Pinned, EndCondition::Pinned]);
    model.sections[0].j = 0.0;
    model.sections[0].property_basis.j = sepika_core::model::PropertyBasis::Supplied;
    let fb = FiberBeam::with_plastic_zone(
        &model.elements[0],
        &model,
        300.0,
        StrengthBasis::Nominal,
        AnalysisKind::Incremental,
    );
    assert!(
        fb.releases.iter().all(|r| r.dof != 3 && r.dof != 9),
        "J=0 で rx が解放された: {:?}",
        fb.releases
    );
    assert_eq!(fb.releases.len(), 4);

    model.sections[0].j = 1.0e6;
    let fb = FiberBeam::with_plastic_zone(
        &model.elements[0],
        &model,
        300.0,
        StrengthBasis::Nominal,
        AnalysisKind::Incremental,
    );
    assert_eq!(fb.releases.len(), 6);
}

#[test]
fn 材端解放の内部自由度がチェックポイントで往復する() {
    let model = build_release_model([EndCondition::Pinned, EndCondition::Fixed]);
    let ctx = Ctx { model: &model };
    let mut fb = FiberBeam::with_plastic_zone(
        &model.elements[0],
        &model,
        300.0,
        StrengthBasis::Nominal,
        AnalysisKind::Incremental,
    );
    fb.update_state(
        &LocalVec {
            data: SmallVec::from_slice(&[
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 5.0, 0.0, 0.0, 0.0, 0.001,
            ]),
        },
        true,
        &ctx,
    )
    .unwrap();
    assert!(
        fb.trial_int.iter().any(|v| v.abs() > 1e-12),
        "内部自由度が動いていない"
    );

    let checkpoint = fb.serialize_checkpoint();
    let mut restored = FiberBeam::with_plastic_zone(
        &model.elements[0],
        &model,
        300.0,
        StrengthBasis::Nominal,
        AnalysisKind::Incremental,
    );
    restored.deserialize_checkpoint(&checkpoint).unwrap();
    for (a, b) in fb.trial_int.iter().zip(restored.trial_int.iter()) {
        assert_relative_eq!(a, b, epsilon = 1e-12);
    }
    for (a, b) in fb.committed_int.iter().zip(restored.committed_int.iter()) {
        assert_relative_eq!(a, b, epsilon = 1e-12);
    }
}
#[test]
fn test_state_member_forces_uses_fiber_state_not_tangent() {
    let ctx = Ctx {
        model: &Model::default(),
    };
    let big = 0.2;
    let du = LocalVec {
        data: smallvec::smallvec![0.0, 0.0, 0.0, 0.0, 0.0, big, 0.0, 0.0, 0.0, 0.0, 0.0, -big],
    };
    let mut elem = make_steel_fiber_with_fy(Some(235.0));
    elem.update_state(&du, true, &ctx).unwrap();

    let mf = elem
        .state_member_forces(&ctx)
        .expect("ファイバー梁は状態から内力を返す");
    assert!(mf.at.iter().any(|(xi, _)| xi.abs() < 1e-12));
    assert!(mf.at.iter().any(|(xi, _)| (xi - 0.5).abs() < 1e-12));
    assert!(mf.at.iter().any(|(xi, _)| (xi - 1.0).abs() < 1e-12));

    let f = elem.internal_force(&ctx);
    let mz_i = mf
        .at
        .iter()
        .find(|(xi, _)| xi.abs() < 1e-12)
        .map(|(_, v)| v[5])
        .unwrap();
    assert_relative_eq!(mz_i, -f.data[5], epsilon = 1e-6);
    assert!(f.data[5].abs() > 1.0, "前提: 曲げが有意であること");

    let k = elem.tangent_stiffness(&ctx);
    let mut f_tangent = 0.0;
    for j in 0..12 {
        f_tangent += k.get(5, j) * elem.axis.rotate_to_global(&elem.trial_disp)[j];
    }
    assert!(
        (f_tangent - f.data[5]).abs() > f.data[5].abs() * 0.1,
        "降伏後に接線剛性×全変位と状態由来の内力が一致してしまっている: {} vs {}",
        f_tangent,
        f.data[5]
    );
}

#[test]
fn test_state_member_forces_field_is_continuous() {
    let ctx = Ctx {
        model: &Model::default(),
    };
    let du = LocalVec {
        data: smallvec::smallvec![0.5, 0.0, 0.0, 0.0, 0.05, 0.2, -0.5, 0.0, 0.0, 0.0, -0.03, -0.1],
    };
    let mut elem = make_steel_fiber_with_fy(Some(235.0));
    elem.eval_sections = vec![0.0, 0.25, 0.5, 0.75, 1.0];
    elem.update_state(&du, true, &ctx).unwrap();

    let mf = elem.state_member_forces(&ctx).unwrap();
    let l = elem.length;
    let at = |xi: f64| -> [f64; 6] {
        mf.at
            .iter()
            .find(|(p, _)| (p - xi).abs() < 1e-12)
            .map(|(_, v)| *v)
            .unwrap()
    };

    let a = at(0.0);
    assert!(a[5].abs() > 1.0, "前提: 強軸曲げが有意であること");
    for &xi in &[0.25, 0.5, 0.75, 1.0] {
        let v = at(xi);
        assert_relative_eq!(v[0], a[0], max_relative = 1e-9, epsilon = 1e-6);
        assert_relative_eq!(v[1], a[1], max_relative = 1e-9, epsilon = 1e-6);
        assert_relative_eq!(v[2], a[2], max_relative = 1e-9, epsilon = 1e-6);
        assert_relative_eq!(v[3], a[3], max_relative = 1e-9, epsilon = 1e-6);
        assert_relative_eq!(
            v[5],
            a[5] + a[1] * xi * l,
            max_relative = 1e-9,
            epsilon = 1e-6
        );
        assert_relative_eq!(
            v[4],
            a[4] - a[2] * xi * l,
            max_relative = 1e-9,
            epsilon = 1e-6
        );
    }
}

#[test]
fn test_steel_box_fibers_are_hollow() {
    let shape = sepika_core::section_shape::SectionShape::SteelBox {
        height: 400.0,
        width: 400.0,
        thick: 12.0,
        horizontal_thick: 12.0,
        corner_r: Some(0.0),
    };
    let (sec, mats) = build_gauss_fibers(
        400.0,
        400.0,
        12,
        20,
        Some(&shape),
        None,
        205000.0,
        205000.0,
        FiberYield {
            main: Some(295.0),
            rebar: None,
            steel: Some(295.0),
        },
        1.0,
        StrengthParams {
            steel_fy: 295.0,
            rebar_fy: 295.0,
            concrete_fc: 24.0,
            steel_e: 205000.0,
        },
        HysteresisModel::Retrograde,
    )
    .expect("鋼断面は配筋不要");
    assert_eq!(sec.fibers.len(), mats.len());

    let a_sum: f64 = sec.fibers.iter().map(|f| f.area).sum();
    let a_exact = 400.0_f64 * 400.0 - 376.0 * 376.0;
    assert_relative_eq!(a_sum, a_exact, max_relative = 1e-9);

    let i_sum: f64 = sec.fibers.iter().map(|f| f.area * f.y * f.y).sum();
    let i_exact = (400.0_f64.powi(4) - 376.0_f64.powi(4)) / 12.0;
    assert_relative_eq!(i_sum, i_exact, max_relative = 0.02);

    assert!(sec.fibers.iter().all(|f| f.material == 2));
    assert!(sec
        .fibers
        .iter()
        .all(|f| f.y.abs() > 376.0 / 2.0 - 1e-9 || f.z.abs() > 376.0 / 2.0 - 1e-9));
}

#[test]
fn test_rc_circle_fibers_match_circle_area() {
    let rebar = sepika_core::section_shape::RcCircleColumnRebar {
        main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
        count: 8,
        cover: 40.0,
        hoop: sepika_core::section_shape::CircleColumnHoop {
            kind: sepika_core::section_shape::CircleColumnHoopKind::Other,
            dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
            pitch: 100.0,
        },
    };
    let shape = sepika_core::section_shape::SectionShape::RcColumnCircle { d: 600.0, rebar };
    let (sec, _mats) = build_gauss_fibers(
        600.0,
        600.0,
        12,
        20,
        Some(&shape),
        Some(24.0),
        22000.0,
        22000.0,
        FiberYield {
            main: Some(345.0),
            rebar: Some(345.0),
            steel: None,
        },
        1.0,
        StrengthParams {
            steel_fy: 235.0,
            rebar_fy: 345.0,
            concrete_fc: 24.0,
            steel_e: 22000.0,
        },
        HysteresisModel::Retrograde,
    )
    .expect("RC 円形断面の配筋は妥当");

    let conc_area: f64 = sec
        .fibers
        .iter()
        .filter(|f| f.material == 0)
        .map(|f| f.area)
        .sum();
    let circle = std::f64::consts::PI * 600.0_f64 * 600.0 / 4.0;
    assert_relative_eq!(conc_area, circle, max_relative = 1e-9);

    let n_rebar = sec.fibers.iter().filter(|f| f.material == 1).count();
    assert_eq!(n_rebar, 8);
}

#[test]
fn 方向別の塑性化域は重複を一度だけ数え実位置で釣り合う() {
    use sepika_core::model::MemberLoadKind;
    let mut model = build_rigid_zone_model(100., 50.);
    model.elements[0].rigid_zone.local_z_mm = Some([200., 50.]);
    model.materials[0].fy = Some(235.);
    let ctx = Ctx { model: &model };
    let mut beam = elastic_fiber(&model);
    let mut partitions: Vec<_> = beam
        .hinge
        .stations
        .iter()
        .map(|s| (s.x_mm as i32, s.weight_mm as i32, s.active))
        .collect();
    partitions.sort();
    assert_eq!(
        partitions,
        vec![
            (100, 100, [true, false, true]),
            (200, 200, [true, true, true]),
            (400, 100, [true, true, false]),
            (2950, 300, [true, true, true])
        ]
    );
    let loads = [MemberLoad::manual(
        ElemId(0),
        [0., 0., -1.],
        MemberLoadKind::Distributed {
            a: 0.,
            b: 3000.,
            w1: 10.,
            w2: 20.,
        },
    )];
    let mut du = LocalVec {
        data: SmallVec::from_elem(0., 12),
    };
    du.data[6] = -0.15;
    du.data[7] = 16.;
    du.data[8] = 10.;
    beam.update_state_with_member_loads(&du, &loads, true, &ctx)
        .unwrap();
    let response = beam.state_frame_load_response().unwrap().unwrap();
    for (i, (station, gp)) in beam
        .hinge
        .stations
        .iter()
        .zip(&beam.gauss_points)
        .enumerate()
    {
        let [n, _, _, _, my, mz] = response.section.at(station.x_mm / 3000.).unwrap();
        for (c, expected) in [n, my, mz].into_iter().enumerate() {
            if station.active[c] {
                assert_relative_eq!(
                    gp.cached_force[c],
                    expected,
                    max_relative = 1e-7,
                    epsilon = 0.01
                );
            } else {
                assert_eq!(beam.hinge.trial_eta[3 * i + c], 0.);
            }
        }
    }
    assert!(beam.hinge.trial_plastic.iter().any(|p| p.abs() > 1e-6));
    assert_eq!(beam.fiber_section_states().unwrap().len(), 4);
    let saved = beam.serialize_checkpoint();
    let mut other = elastic_fiber(&model);
    other.deserialize_checkpoint(&saved).unwrap();
    assert_eq!(
        beam.internal_force(&ctx).data,
        other.internal_force(&ctx).data
    );
    du.data.fill(0.);
    du.data[7] = -0.05;
    other
        .update_state_with_member_loads(&du, &loads, false, &ctx)
        .unwrap();
    other.revert_state();
    assert_eq!(
        beam.internal_force(&ctx).data,
        other.internal_force(&ctx).data
    );
}

#[test]
fn 異なる可撓端の初期剛性と降伏後接線が各方向で整合する() {
    let mut model = build_rigid_zone_model(100., 50.);
    model.elements[0].rigid_zone.local_z_mm = Some([200., 450.]);
    model.materials[0].fy = Some(235.);
    let ctx = Ctx { model: &model };
    let mut beam = elastic_fiber(&model);
    let reference = crate::frame::beam::BeamElement::new(&model.elements[0], &model);
    let initial = beam.tangent_stiffness(&ctx);
    let expected = reference.tangent_stiffness(&ctx);
    for i in 0..12 {
        for j in 0..12 {
            assert_relative_eq!(
                initial.get(i, j),
                expected.get(i, j),
                epsilon = 1e-4,
                max_relative = 1e-9
            );
        }
    }
    let mut du = LocalVec {
        data: SmallVec::from_elem(0., 12),
    };
    du.data[7] = 12.;
    du.data[8] = 16.;
    du.data[6] = 0.1;
    beam.update_state(&du, false, &ctx).unwrap();
    let k = beam.tangent_stiffness(&ctx);
    assert!(k.get(7, 7) < 0.9 * initial.get(7, 7));
    for j in [6, 7, 8] {
        let [plus, minus] = [1e-5, -1e-5].map(|delta| {
            let mut inc = LocalVec {
                data: du.data.clone(),
            };
            inc.data[j] += delta;
            beam.revert_state();
            beam.update_state(&inc, false, &ctx).unwrap();
            beam.internal_force(&ctx)
        });
        for i in [6, 7, 8, 10, 11] {
            let numerical = (plus.data[i] - minus.data[i]) / 2e-5;
            assert_relative_eq!(k.get(i, j), numerical, max_relative = 1e-4, epsilon = 0.1);
        }
    }
}

#[test]
fn 一方の柱脚と他方の柱頭の塑性化域が重なっても軸伸縮を二重計上しない() {
    let mut model = build_rigid_zone_model(1200., 0.);
    model.elements[0].rigid_zone.local_z_mm = Some([0., 1400.]);
    let beam = elastic_fiber(&model);
    // 1200〜1500 と 1300〜1600 が重なる。離れた両端には各300 mm。
    let weights: [f64; 3] = std::array::from_fn(|axis| {
        beam.hinge
            .stations
            .iter()
            .filter(|s| s.active[axis])
            .map(|s| s.weight_mm)
            .sum()
    });
    assert_eq!(weights, [1000., 600., 600.]);
    let coupled: Vec<_> = beam
        .hinge
        .stations
        .iter()
        .filter(|s| s.active == [true; 3])
        .map(|s| (s.x_mm, s.weight_mm))
        .collect();
    assert_eq!(coupled, vec![(1300., 100.), (1500., 100.)]);
}

fn member_fiber(model: &Model) -> FiberBeam {
    FiberBeam::try_for_member(
        &model.elements[0],
        model,
        StrengthBasis::Nominal,
        AnalysisKind::Incremental,
    )
    .unwrap()
}

#[test]
fn 両端のせいが違っても中央の弾性剛性と質量を保ち小さい断面から降伏する() {
    let mut model = build_rigid_zone_model(100., 50.);
    model.elements[0].rigid_zone.local_z_mm = Some([200., 150.]);
    model.materials[0].fy = Some(235.);
    model.materials[0].density = 7.85e-9;
    model.sections = [500., 400., 600.]
        .into_iter()
        .enumerate()
        .map(|(i, height)| {
            let mut sec = SectionShape::SteelBox {
                height,
                width: 300.,
                thick: 10.,
                horizontal_thick: 10.,
                corner_r: Some(0.),
            }
            .to_section(SectionId(i as u32), format!("角形{i}"));
            sec.frame_use = Some(sepika_core::model::FrameSectionUse::Girder);
            sec.material = Some(MaterialId(0));
            sec
        })
        .collect();
    let base = member_fiber(&model);
    let initial = base.tangent_stiffness(&Ctx { model: &model });
    let mass = base.mass_matrix(MassOption::Consistent);
    for ends in [[1, 2], [2, 1]] {
        model.set_member_end_sections(ElemId(0), ends.map(|id| Some(SectionId(id))));
        let mut beam = member_fiber(&model);
        let ctx = Ctx { model: &model };
        let lp = ends.map(|id| if id == 1 { 200. } else { 300. });
        assert_eq!(beam.hinge.lp_mm, [lp; 2]);
        let actual = beam.tangent_stiffness(&ctx);
        let actual_mass = beam.mass_matrix(MassOption::Consistent);
        for i in 0..12 {
            for j in 0..12 {
                assert_relative_eq!(
                    actual.get(i, j),
                    initial.get(i, j),
                    max_relative = 1e-10,
                    epsilon = 1e-5
                );
                assert_relative_eq!(actual_mass.get(i, j), mass.get(i, j), epsilon = 1e-10);
            }
        }
        assert_eq!(beam.hinge.stations.len(), 6);
        for (gp, st) in beam.gauss_points.iter().zip(&beam.hinge.stations) {
            let area = gp.section.fibers.iter().map(|f| f.area).sum::<f64>();
            assert_relative_eq!(
                area,
                if ends[st.end] == 1 { 13600. } else { 17600. },
                epsilon = 1e-6
            );
        }
        // 軸力を未知量に、中央の弾性伸びと両端の単調載荷曲線による追加伸び（300・400 mm）を足して求めた。
        let mut u = LocalVec {
            data: SmallVec::from_elem(0., 12),
        };
        u.data[6] = 2.9;
        beam.update_state(&u, false, &ctx).unwrap();
        assert_relative_eq!(
            beam.internal_force(&ctx).data[6],
            3_079_729.076_01,
            max_relative = 1e-6
        );
        beam.revert_state();
        u.data[6] = 3.2;
        beam.update_state(&u, false, &ctx).unwrap();
        assert_relative_eq!(
            beam.internal_force(&ctx).data[6],
            3_195_984.391_82,
            max_relative = 1e-6
        );
        assert_relative_eq!(
            beam.tangent_stiffness(&ctx).get(6, 6),
            571.752_80,
            max_relative = 1e-5
        );
        let probes = beam.end_ductility_probes();
        for (end, probe) in probes.into_iter().enumerate() {
            assert_eq!(probe.unwrap().max_yield_ratio > 1., ends[end] == 1);
        }
        for (k, st) in beam.hinge.stations.iter().enumerate() {
            assert_eq!(
                beam.hinge.trial_eta[3 * k] > 235. / 205000.,
                ends[st.end] == 1
            );
        }
    }
    model.elements[0].plastic_zone = Some(350.);
    assert_eq!(member_fiber(&model).hinge.lp_mm, [[350.; 2]; 2]);
    assert_eq!(
        plastic_zone_lengths_mm(&model.elements[0], &model, [600., 400.], None),
        [[270.; 2], [180.; 2]]
    );
}

#[test]
fn 柱頭のみ主筋を増やした場合に各方向の全積分区間で配筋を選ぶ() {
    let mut model = rc_fiber_model();
    model.elements[0].rigid_zone.length_i = 50.;
    model.elements[0].rigid_zone.local_z_mm = Some([130., 90.]);
    let mut head = model.sections[0].clone();
    head.id = SectionId(1);
    let Some(SectionShape::RcColumnRect { rebar, .. }) = head.shape.as_mut() else {
        unreachable!()
    };
    rebar.x = vec![6];
    model.sections.push(head);
    model.set_member_end_sections(ElemId(0), [None, Some(SectionId(1))]);
    let beam = member_fiber(&model);
    assert_eq!(beam.hinge.stations.len(), 6);
    for (gp, st) in beam.gauss_points.iter().zip(&beam.hinge.stations) {
        assert_eq!(
            gp.section.fibers.iter().filter(|f| f.material == 1).count(),
            [12, 16][st.end]
        );
    }
}
