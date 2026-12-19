use super::*;
use approx::assert_relative_eq;

const UNREDUCED: [[f64; 2]; 2] = [[1.0; 2]; 2];

fn h_shape(root_r: Option<f64>) -> SectionShape {
    SectionShape::SteelH {
        height: 300.0,
        width: 300.0,
        web_thick: 10.0,
        flange_thick: 15.0,
        root_r,
    }
}

fn rhs_shape() -> SectionShape {
    SectionShape::SteelBox {
        height: 300.0,
        width: 200.0,
        thick: 10.0,
        horizontal_thick: 10.0,
        corner_r: Some(0.0),
    }
}

fn pipe() -> SteelYieldSurface {
    SteelYieldSurface::new(
        &SectionShape::SteelPipe {
            outer_dia: 300.0,
            thick: 10.0,
        },
        235.0,
    )
    .unwrap()
}

#[test]
fn h_section_strong_and_weak_axis_capacities_follow_both_axial_branches() {
    let surface = SteelYieldSurface::new(&h_shape(None), 235.0).unwrap();
    assert_eq!(
        surface.capacities(),
        [2_749_500.0, 344_216_250.0, 160_211_250.0]
    );
    let [low_strong, low_weak] = surface.moment_limits(274_950.0);
    assert_relative_eq!(low_strong, 335_785_446.1956522, max_relative = 1e-12);
    assert_eq!(low_weak, 160_211_250.0);
    let [high_strong, high_weak] = surface.moment_limits(-1_099_800.0);
    assert_relative_eq!(high_strong, 233_468_413.04347825, max_relative = 1e-12);
    assert_relative_eq!(high_weak, 152_457_025.5, max_relative = 1e-12);
    assert_eq!(surface.moment_limits(-2_749_500.0), [0.0; 2]);
    assert_eq!(surface.moment_limits(2_749_500.0), [0.0; 2]);
}

#[test]
fn h_section_outside_weak_axis_interaction_range_has_no_yield_surface() {
    let shape = SectionShape::SteelH {
        height: 500.0,
        width: 200.0,
        web_thick: 30.0,
        flange_thick: 12.0,
        root_r: Some(0.0),
    };
    let error = SteelYieldSurface::new(&shape, 235.0).unwrap_err();
    assert!(error.contains("弱軸全塑性相関式の適用範囲外"));
    assert!(error.contains("Af/Aw > 0.5"));
    let capacities = SteelYieldSurface::section_capacities(&shape, 235.0).unwrap();
    assert_eq!(capacities[2], 81_568_500.0);
}

#[test]
fn weak_axis_interaction_excludes_the_exact_flange_web_area_ratio_boundary() {
    let shape = |width| SectionShape::SteelH {
        height: 320.0,
        width,
        web_thick: 10.0,
        flange_thick: 10.0,
        root_r: Some(12.0),
    };
    assert!(SteelYieldSurface::new(&shape(150.0), 235.0).is_err());
    assert!(SteelYieldSurface::new(&shape(150.01), 235.0).is_ok());
}

#[test]
fn rounded_h_capacity_includes_fillet_in_both_bending_axes() {
    let sharp = SteelYieldSurface::new(&h_shape(None), 235.0)
        .unwrap()
        .capacities();
    let rounded = SteelYieldSurface::new(&h_shape(Some(12.0)), 235.0)
        .unwrap()
        .capacities();
    assert_relative_eq!(
        rounded[0] - sharp[0],
        29_048.5046025214,
        max_relative = 1e-12
    );
    assert_relative_eq!(
        rounded[2] - sharp[2],
        223_104.57824286385,
        max_relative = 1e-12
    );
    for i in 0..3 {
        assert!(rounded[i] > sharp[i]);
    }
}

#[test]
fn rectangular_tube_uses_each_plate_direction_and_stricter_biaxial_curve() {
    let surface = SteelYieldSurface::new(&rhs_shape(), 235.0).unwrap();
    assert_eq!(
        surface.capacities(),
        [2_256_000.0, 228_420_000.0, 172_020_000.0]
    );
    let [strong, weak] = surface.moment_limits(1_128_000.0);
    assert_relative_eq!(strong, 159_318_151.2605042, max_relative = 1e-12);
    assert_relative_eq!(weak, 105_858_461.53846154, max_relative = 1e-12);
    assert!(surface.utilization([1_128_000.0, strong * 0.7, weak * 0.63], [1.0; 2]) > 1.0);
    assert!(surface.utilization([-1_128_000.0, -strong * 0.7, weak * 0.62], [1.0; 2]) < 1.0);
}

#[test]
fn circular_tube_interacts_with_resultant_moment() {
    let surface = pipe();
    let [axial, moment, other] = surface.capacities();
    assert_relative_eq!(axial, 2_140_995.39342144, max_relative = 1e-12);
    assert_relative_eq!(moment, 197_713_333.33333334, max_relative = 1e-12);
    assert_eq!(moment, other);
    assert_relative_eq!(
        surface.utilization([-0.4 * axial, 0.45 * moment, -0.60 * moment], [1.0; 2]),
        1.0,
        epsilon = 2e-15
    );
    assert_eq!(surface.utilization([axial, 0.0, 0.0], [1.0; 2]), 1.0);
    assert!(surface
        .utilization([axial, 1.0, 0.0], [1.0; 2])
        .is_infinite());
}

fn scales(surface: &SteelYieldSurface) -> [f64; 5] {
    let [a, b, c] = surface.capacities();
    [a, b, c, b, c]
}

fn diagonal(diagonal: [f64; 5]) -> [[f64; 5]; 5] {
    std::array::from_fn(|i| std::array::from_fn(|j| if i == j { diagonal[i] } else { 0.0 }))
}

fn project_normalized(
    surface: &SteelYieldSurface,
    trial: [f64; 5],
    stiffness: [[f64; 5]; 5],
    offsets: [f64; 2],
    reductions: [[f64; 2]; 2],
) -> SteelProjection {
    let s = scales(surface);
    let projected = SteelYieldSurface::project(
        &[*surface; 2],
        std::array::from_fn(|i| trial[i] * s[i]),
        std::array::from_fn(|i| std::array::from_fn(|j| stiffness[i][j] * s[i] * s[j])),
        &[0, 1].map(|end| super::SteelCut::face(end, offsets[end] * s[0])),
        reductions,
    )
    .unwrap_or_else(|error| panic!("{error}: {trial:?}, {offsets:?}"));
    SteelProjection {
        force: std::array::from_fn(|i| projected.force[i] / s[i]),
        tangent: std::array::from_fn(|i| {
            std::array::from_fn(|j| projected.tangent[i][j] / s[i] / s[j])
        }),
        flex_rotation_increment: std::array::from_fn(|end| {
            std::array::from_fn(|i| projected.flex_rotation_increment[end][i] * s[1 + i])
        }),
        plastic_increment: std::array::from_fn(|end| {
            std::array::from_fn(|i| projected.plastic_increment[end][i] * s[i])
        }),
    }
}

#[test]
fn pipe_corner_returns_on_both_branches_without_hardening() {
    let surface = pipe();
    let elastic = diagonal([1.0; 5]);
    let result = project_normalized(
        &surface,
        [0.4, 1.5, 0.0, 0.1, 0.0],
        elastic,
        [0.0; 2],
        UNREDUCED,
    );
    assert_relative_eq!(
        &result.force[..],
        &[0.2, 1.0, 0.0, 0.1, 0.0][..],
        epsilon = 1e-8
    );
    assert_relative_eq!(result.tangent[0][0], 0.0, epsilon = 1e-8);
    assert_relative_eq!(result.tangent[1][1], 0.0, epsilon = 1e-8);
    assert_relative_eq!(
        &result.plastic_increment[0][..],
        &[0.2, 0.5, 0.0][..],
        epsilon = 1e-8
    );
    assert_relative_eq!(
        &result.plastic_increment[1][..],
        &[0.0, 0.0, 0.0][..],
        epsilon = 1e-8
    );
}

#[test]
fn h_strong_axis_corner_admits_both_signed_weak_direction_normals() {
    let surface = SteelYieldSurface::new(&h_shape(None), 235.0).unwrap();
    let result = project_normalized(
        &surface,
        [0.0, 1.2, 0.03, 0.0, 0.0],
        diagonal([1.0; 5]),
        [0.0; 2],
        UNREDUCED,
    );
    assert_relative_eq!(
        &result.force[..],
        &[0.0, 1.0, 0.0, 0.0, 0.0][..],
        epsilon = 1e-8
    );
    assert_relative_eq!(
        &result.plastic_increment[0][..],
        &[0.0, 0.2, 0.03][..],
        epsilon = 1e-8
    );
    assert_relative_eq!(result.tangent[2][2], 0.0, epsilon = 1e-8);
}

#[test]
fn pure_axial_tip_accepts_mixed_bending_trial_without_residual_strength() {
    let surface = pipe();
    for sign in [1.0_f64, -1.0] {
        let result = project_normalized(
            &surface,
            [1.6 * sign, 0.2, -0.1, -0.1, 0.0],
            diagonal([1.0; 5]),
            [0.0; 2],
            UNREDUCED,
        );
        assert_relative_eq!(
            &result.force[..],
            &[sign, 0.0, 0.0, 0.0, 0.0][..],
            epsilon = 1e-8
        );
        assert_eq!(result.tangent, [[0.0; 5]; 5]);
        assert_relative_eq!(
            result.plastic_increment[0][0] + result.plastic_increment[1][0],
            0.6 * sign,
            epsilon = 1e-8
        );
        assert_relative_eq!(result.plastic_increment[0][1], 0.2, epsilon = 1e-8);
        assert_relative_eq!(result.plastic_increment[0][2], -0.1, epsilon = 1e-8);
    }
}

#[test]
fn one_axial_tip_leaves_the_other_end_at_its_own_bending_capacity() {
    let result = project_normalized(
        &pipe(),
        [1.5, 0.2, 0.0, 0.7, 0.0],
        diagonal([1.0; 5]),
        [0.2, -0.1],
        UNREDUCED,
    );
    assert_relative_eq!(
        &result.force[..],
        &[0.8, 0.0, 0.0, 0.375, 0.0][..],
        epsilon = 1e-8
    );
    assert_relative_eq!(result.plastic_increment[0][0], 0.29375, epsilon = 1e-8);
    assert_relative_eq!(result.plastic_increment[1][0], 0.40625, epsilon = 1e-8);
}

#[test]
fn rectangular_tube_returns_just_inside_the_axial_tip_under_biaxial_bending() {
    let surface = SteelYieldSurface::new(&rhs_shape(), 235.0).unwrap();
    let offsets = [-0.06606, -0.07794];
    let result = project_normalized(
        &surface,
        [1.46617, -0.32121, -0.05516, -0.33841, 0.11771],
        diagonal([0.6, 1.3, 1.2, 1.3, 1.2]),
        offsets,
        UNREDUCED,
    );
    let [a, b, c] = surface.capacities();
    assert!(result.force[0] > 1.0);
    assert!(result.force[0] + offsets[0] < 1.0);
    for (end, offset) in offsets.into_iter().enumerate() {
        let force = [
            a * (result.force[0] + offset),
            b * result.force[1 + 2 * end],
            c * result.force[2 + 2 * end],
        ];
        assert_relative_eq!(surface.utilization(force, [1.0; 2]), 1.0, epsilon = 2e-8);
    }
}

#[test]
fn circular_tube_with_two_active_ends_resolves_near_axial_tip() {
    let surface = pipe();
    let offsets = [0.15459308353126822, -0.19773895246855425];
    let result = project_normalized(
        &surface,
        [
            1.3518650752613006,
            0.37622157949400625,
            0.276250013493991,
            0.8370609092612427,
            0.0347707760601236,
        ],
        diagonal([0.6, 1.3, 1.2, 1.3, 1.2]),
        offsets,
        UNREDUCED,
    );
    let n_i = result.force[0] + offsets[0];
    assert!(n_i > 0.999 && n_i < 1.0);
    for (end, offset) in offsets.into_iter().enumerate() {
        let radius = result.force[1 + 2 * end].hypot(result.force[2 + 2 * end]);
        assert_relative_eq!(
            radius,
            1.25 * (1.0 - (result.force[0] + offset)),
            epsilon = 2e-9
        );
    }
}

#[test]
fn elastic_end_has_exactly_zero_plastic_increment_under_coupled_end_bending() {
    let mut elastic = diagonal([0.7, 1.07, 0.95, 1.2, 1.1]);
    elastic[3][1] = 0.43;
    elastic[1][3] = 0.43;
    let result = project_normalized(
        &pipe(),
        [0.01, 1.2, 0.0, 0.2, 0.0],
        elastic,
        [0.0; 2],
        UNREDUCED,
    );
    assert_relative_eq!(result.force[1], 1.0, epsilon = 1e-10);
    assert_relative_eq!(result.force[3], 0.11962616822429906, epsilon = 1e-10);
    assert_eq!(result.plastic_increment[1], [0.0; 3]);
}

#[test]
fn zero_strength_and_released_moment_dofs_remain_at_zero() {
    let result = project_normalized(
        &pipe(),
        [0.1, 0.0, 0.5, 0.0, 0.0],
        diagonal([1.0, 0.0, 1.0, 0.0, 1.0]),
        [0.0; 2],
        [[1.0, 0.0], [1.0, 1.0]],
    );
    assert_eq!(result.force, [0.1, 0.0, 0.0, 0.0, 0.0]);
    assert_eq!(result.tangent[1], [0.0; 5]);
    assert_eq!(result.tangent[2], [0.0; 5]);
    assert_relative_eq!(
        &result.plastic_increment[0][..],
        &[0.0, 0.0, 0.5][..],
        epsilon = 1e-15
    );
}

#[test]
fn simultaneous_two_end_return_matches_the_force_deformation_tangent() {
    let surface = SteelYieldSurface::new(&h_shape(None), 235.0).unwrap();
    let trial = [0.48, 1.0, 0.5, -1.15, 0.55];
    let offsets = [-0.03, 0.05];
    let mut elastic = diagonal([0.6, 1.3, 1.1, 1.3, 1.1]);
    for (i, j, value) in [(1, 3, 0.45), (2, 4, 0.35)] {
        elastic[i][j] = value;
        elastic[j][i] = value;
    }
    let response = project_normalized(&surface, trial, elastic, offsets, UNREDUCED);
    let [a, b, c] = surface.capacities();
    for (end, offset) in offsets.into_iter().enumerate() {
        let forces = [
            (response.force[0] + offset) * a,
            response.force[1 + 2 * end] * b,
            response.force[2 + 2 * end] * c,
        ];
        assert_relative_eq!(surface.utilization(forces, [1.0; 2]), 1.0, epsilon = 2e-8);
    }
    let h = 1e-5;
    for col in 0..5 {
        let plus = std::array::from_fn(|i| trial[i] + h * elastic[i][col]);
        let minus = std::array::from_fn(|i| trial[i] - h * elastic[i][col]);
        let plus = project_normalized(&surface, plus, elastic, offsets, UNREDUCED);
        let minus = project_normalized(&surface, minus, elastic, offsets, UNREDUCED);
        for row in 0..5 {
            assert_relative_eq!(
                response.tangent[row][col],
                (plus.force[row] - minus.force[row]) / (2.0 * h),
                epsilon = 5e-7
            );
        }
    }
}

#[test]
fn unloading_from_a_committed_plastic_state_recovers_elastic_stiffness() {
    let surface = SteelYieldSurface::new(&h_shape(None), 235.0).unwrap();
    let elastic = diagonal([1.0; 5]);
    let committed = project_normalized(
        &surface,
        [-0.4, 1.0, 0.1, 0.0, 0.0],
        elastic,
        [0.0; 2],
        UNREDUCED,
    );
    assert!(committed.plastic_increment[0][0] < 0.0);
    assert!(committed.plastic_increment[0][1] > 0.0);
    let [n, m, w, _, _] = committed.force;
    let trial = [n + 0.05, m - 0.15, w, 0.0, 0.0];
    let unloaded = project_normalized(&surface, trial, elastic, [0.0; 2], UNREDUCED);
    assert_relative_eq!(&unloaded.force[..], &trial[..], epsilon = 1e-12);
    assert_eq!(unloaded.tangent, elastic);
    assert_eq!(unloaded.plastic_increment, [[0.0; 3]; 2]);
}

#[test]
fn changing_axial_force_with_unloading_and_reloading_tracks_the_surface_at_two_step_sizes() {
    let surface = SteelYieldSurface::new(&h_shape(Some(12.0)), 235.0).unwrap();
    let stiffness = diagonal([0.8, 1.0, 1.2, 1.0, 1.2]);
    let s = scales(&surface);
    let offsets = [0.02, -0.06];
    let points: [[f64; 5]; 5] = [
        [0.0, 0.0, 0.0, 0.0, 0.0],
        [0.25, 1.2, 0.35, -0.2, 0.4],
        [-0.75, 1.85, 0.7, -1.1, 0.8],
        [0.55, 0.25, -0.5, 0.4, -0.1],
        [1.2, 1.8, 1.0, -1.4, 0.8],
    ];
    let responses = |subdivisions: usize| {
        let mut force = [0.0; 5];
        let mut responses = Vec::new();
        for segment in points.windows(2) {
            let increment: [f64; 5] =
                std::array::from_fn(|i| (segment[1][i] - segment[0][i]) / subdivisions as f64);
            for _ in 0..subdivisions {
                let trial = std::array::from_fn(|i| force[i] + stiffness[i][i] * increment[i]);
                let response = project_normalized(&surface, trial, stiffness, offsets, UNREDUCED);
                force = response.force;
                for (end, offset) in offsets.into_iter().enumerate() {
                    let moment = 1 + 2 * end;
                    let combined = [
                        (force[0] + offset) * s[0],
                        force[moment] * s[moment],
                        force[moment + 1] * s[moment + 1],
                    ];
                    assert!(surface.utilization(combined, [1.0; 2]) <= 1.0 + 1e-7);
                }
            }
            responses.push(force);
        }
        responses
    };
    let coarse = responses(12);
    let fine = responses(48);
    for (a, b) in coarse.iter().zip(&fine) {
        assert_relative_eq!(&a[..], &b[..], epsilon = 0.02);
    }
}

#[test]
fn 降伏軸力の大きい側で曲げ降伏するときも共通軸力の連成接線を再現する() {
    let weak = pipe();
    let strong = SteelYieldSurface::new(
        &SectionShape::SteelPipe {
            outer_dia: 300.,
            thick: 10.,
        },
        470.,
    )
    .unwrap();
    let [ny, mp, _] = weak.capacities();
    let scales = [ny, mp, mp, 2. * mp, 2. * mp];
    // 正規化した j 端の降伏直線は 5N + 8M = 10。法線方向に (0.125, 0.2) 進めた点から戻す。
    let result = SteelYieldSurface::project(
        &[weak, strong],
        [0.725 * ny, 0.25 * mp, 0., 1.075 * 2. * mp, 0.],
        diagonal(scales.map(|v| v * v)),
        &[SteelCut::face(0, 0.), SteelCut::face(1, 0.)],
        UNREDUCED,
    )
    .unwrap();
    assert_relative_eq!(result.force[0] / ny, 0.6, epsilon = 1e-8);
    assert_relative_eq!(result.force[1] / mp, 0.25, epsilon = 1e-8);
    assert_relative_eq!(result.force[3] / (2. * mp), 0.875, epsilon = 1e-8);
    assert_relative_eq!(result.plastic_increment[0][0] * ny, 0., epsilon = 1e-8);
    assert_relative_eq!(result.plastic_increment[1][0] * ny, 0.125, epsilon = 1e-8);
    assert_relative_eq!(result.tangent[0][0] / ny.powi(2), 64. / 89., epsilon = 1e-8);
    assert_relative_eq!(
        result.tangent[0][3] / (2. * ny * mp),
        -40. / 89.,
        epsilon = 1e-8
    );
    assert_relative_eq!(
        result.tangent[3][3] / (2. * mp).powi(2),
        25. / 89.,
        epsilon = 1e-8
    );
}
