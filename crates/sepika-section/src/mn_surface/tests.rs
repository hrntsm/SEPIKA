use super::fibers::{mesh_rect, FiberMat};
use super::*;
use approx::assert_relative_eq;
use sepika_core::section_shape::{RcRectColumnRebar, RectColumnHoop, SectionShape};

fn steel_rect_fibers(b: f64, d: f64, fy: f64, n: usize) -> Vec<PlasticFiber> {
    let mut fibers = Vec::new();
    mesh_rect(
        &mut fibers,
        [0.0, 0.0],
        b,
        d,
        d / n as f64,
        FiberMat {
            sigma_t: fy,
            sigma_c: -fy,
            young: 205000.0,
            region: super::types::FiberRegion::Steel,
        },
    );
    fibers
}

#[test]
fn test_axial_capacity_steel_rect() {
    let fibers = steel_rect_fibers(100.0, 200.0, 235.0, 40);
    let (nc, nt) = axial_capacity(&fibers);
    let npl = 100.0 * 200.0 * 235.0;
    assert_relative_eq!(nt, npl, max_relative = 1e-9);
    assert_relative_eq!(nc, -npl, max_relative = 1e-9);
}

#[test]
fn test_mn_interaction_steel_rect() {
    // 矩形鋼断面の厳密解: M/Mp = 1 − (N/Npl)²
    let (b, d, fy) = (100.0, 200.0, 235.0);
    let fibers = steel_rect_fibers(b, d, fy, 400);
    let npl = b * d * fy;
    let mp = fy * b * d * d / 4.0;
    for ratio in [0.0, 0.25, 0.5, 0.75] {
        let m = plastic_moment_at_n(&fibers, 1.0, 0.0, ratio * npl).unwrap();
        let m_exact = mp * (1.0 - ratio * ratio);
        assert_relative_eq!(m[0], m_exact, max_relative = 1e-2);
        if ratio == 0.0 {
            assert_relative_eq!(m[1], 0.0, epsilon = mp * 1e-9);
        }
    }
}

#[test]
fn test_outside_axial_range_returns_none() {
    let fibers = steel_rect_fibers(100.0, 200.0, 235.0, 20);
    let npl = 100.0 * 200.0 * 235.0;
    assert!(plastic_moment_at_n(&fibers, 1.0, 0.0, npl * 1.01).is_none());
    assert!(plastic_moment_at_n(&fibers, 1.0, 0.0, -npl * 1.01).is_none());
    assert!(m_phi_curve(&fibers, 1.0, 0.0, npl * 1.01, 20).is_none());
    assert!(m_phi_curve(&fibers, 1.0, 0.0, -npl * 1.01, 20).is_none());
}

fn sample_rc_shape() -> SectionShape {
    SectionShape::RcColumnRect {
        b: 500.0,
        d: 500.0,
        rebar: RcRectColumnRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
            x: vec![4],
            y: vec![4],
            cover: 50.0,
            hoop: RectColumnHoop {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs_x: 2,
                legs_y: 2,
            },
        },
    }
}

#[test]
fn test_rc_rect_capacity() {
    let strength = StrengthParams::default();
    let fibers = plastic_fibers(&sample_rc_shape(), &strength).expect("配筋は妥当");
    // 引張耐力 = 主筋のみ: (4×2 + 2×2) 本 × a × fy
    let a_bar = std::f64::consts::PI * 22.0 * 22.0 / 4.0;
    let nt_exact = 12.0 * a_bar * strength.rebar_fy;
    let (nc, nt) = axial_capacity(&fibers);
    assert_relative_eq!(nt, nt_exact, max_relative = 1e-9);
    // 圧縮耐力 = コンクリート全断面 + 主筋
    let nc_exact = -(500.0 * 500.0 * strength.concrete_fc + 12.0 * a_bar * strength.rebar_fy);
    assert_relative_eq!(nc, nc_exact, max_relative = 1e-9);
}

#[test]
fn test_rc_moment_increases_with_moderate_compression() {
    let strength = StrengthParams::default();
    let fibers = plastic_fibers(&sample_rc_shape(), &strength).expect("配筋は妥当");
    let (nc, _) = axial_capacity(&fibers);
    let m0 = plastic_moment_at_n(&fibers, 1.0, 0.0, 0.0).unwrap()[0];
    let m_comp = plastic_moment_at_n(&fibers, 1.0, 0.0, 0.3 * nc).unwrap()[0];
    assert!(
        m_comp > m0,
        "M at 0.3Nc ({m_comp}) must exceed M at N=0 ({m0})"
    );
}

#[test]
fn test_simple_spring_surface_linear_interaction_and_poles() {
    let fibers = steel_rect_fibers(100.0, 200.0, 235.0, 40);
    let npl = 100.0 * 200.0 * 235.0;

    let surf = build_surface(&fibers, YieldModelKind::MultiFiber, 16, 32);
    assert_eq!(surf.grid.len(), 17);
    assert!(surf.grid.iter().all(|row| row.len() == 32));
    for p in &surf.grid[0] {
        assert_relative_eq!(p[0], npl, max_relative = 1e-9);
    }
    for p in &surf.grid[16] {
        assert_relative_eq!(p[0], -npl, max_relative = 1e-9);
    }
    assert!(surf
        .grid
        .iter()
        .flatten()
        .all(|p| p.iter().all(|v| v.is_finite())));

    let simp = build_simple_spring_surface(&fibers, 16, 32);
    for p in &simp.grid[0] {
        assert_relative_eq!(p[0], npl, max_relative = 1e-6);
    }
    for p in &simp.grid[16] {
        assert_relative_eq!(p[0], -npl, max_relative = 1e-6);
    }
    assert!(simp
        .grid
        .iter()
        .flatten()
        .all(|p| p.iter().all(|v| v.is_finite())));
    for p in simp.grid.iter().flatten() {
        let n_ref = if p[0] >= 0.0 {
            simp.n_tens
        } else {
            simp.n_comp.abs()
        };
        let f =
            p[0].abs() / n_ref + ((p[1] / simp.mp_y).powi(2) + (p[2] / simp.mp_z).powi(2)).sqrt();
        assert_relative_eq!(f, 1.0, max_relative = 1e-9);
    }
    // 赤道（α=π/2、i=8）は N=0 の全塑性モーメント楕円: β=0 で My = Mp_y
    let equator = &simp.grid[8];
    assert_relative_eq!(equator[0][0], 0.0, epsilon = npl * 1e-12);
    assert_relative_eq!(equator[0][1], simp.mp_y, max_relative = 1e-9);
}

#[test]
fn test_slice_at_n_symmetric() {
    let fibers = steel_rect_fibers(100.0, 200.0, 235.0, 100);
    let pts = slice_at_n(&fibers, 0.0, 16);
    assert_eq!(pts.len(), 16);
    let mp_y = 235.0 * 100.0 * 200.0 * 200.0 / 4.0;
    assert_relative_eq!(pts[0][0], mp_y, max_relative = 1e-2);
    assert_relative_eq!(pts[0][0], -pts[8][0], max_relative = 1e-9);
}

#[test]
fn test_steel_h_plastic_moment() {
    // H-400×200×8×13 の Mp ≈ fy × Zp（Zp = 手計算）
    let shape = SectionShape::SteelH {
        root_r: Some(0.0),
        height: 400.0,
        width: 200.0,
        web_thick: 8.0,
        flange_thick: 13.0,
    };
    let strength = StrengthParams::default();
    let fibers = plastic_fibers(&shape, &strength).expect("鋼断面は配筋不要");
    // Zp = B·tf·(H−tf) + tw·(H−2tf)²/4
    let zp =
        200.0 * 13.0 * (400.0 - 13.0) + 8.0 * (400.0 - 2.0 * 13.0) * (400.0 - 2.0 * 13.0) / 4.0;
    let m = plastic_moment_at_n(&fibers, 1.0, 0.0, 0.0).unwrap();
    assert_relative_eq!(m[0], 235.0 * zp, max_relative = 2e-2);
}

#[test]
fn test_tee_centroid_correction() {
    let shape = SectionShape::SteelTee {
        height: 200.0,
        width: 200.0,
        web_thick: 8.0,
        flange_thick: 12.0,
    };
    let strength = StrengthParams::default();
    let fibers = plastic_fibers(&shape, &strength).expect("鋼断面は配筋不要");
    let a_sum: f64 = fibers.iter().map(|f| f.area).sum();
    let cz: f64 = fibers.iter().map(|f| f.area * f.z).sum::<f64>() / a_sum;
    assert_relative_eq!(cz, 0.0, epsilon = 1e-9);
}

#[test]
fn test_m_phi_initial_stiffness_and_plateau() {
    let (b, d, fy, e) = (100.0, 200.0, 235.0, 205000.0);
    let fibers = steel_rect_fibers(b, d, fy, 200);
    let curve = m_phi_curve(&fibers, 1.0, 0.0, 0.0, 60).unwrap();
    let i_disc: f64 = fibers.iter().map(|f| f.area * f.z * f.z).sum();
    assert_relative_eq!(curve.ei0, e * i_disc, max_relative = 1e-6);
    let mp = fy * b * d * d / 4.0;
    let m_last = curve.points.last().unwrap()[1];
    assert!(
        m_last > 0.99 * mp && m_last <= mp * (1.0 + 1e-9),
        "m_last = {m_last}, mp = {mp}"
    );
    for w in curve.points.windows(2) {
        assert!(w[1][1] >= w[0][1] - 1e-6);
    }
}

#[test]
fn test_m_phi_with_axial_force_reduces_plateau() {
    // N = 0.5·Npl では平坦部が Mp·(1-0.25) に漸近（厳密解 M/Mp = 1-(N/Npl)²）
    let (b, d, fy) = (100.0, 200.0, 235.0);
    let fibers = steel_rect_fibers(b, d, fy, 200);
    let npl = b * d * fy;
    let mp = fy * b * d * d / 4.0;
    let curve = m_phi_curve(&fibers, 1.0, 0.0, 0.5 * npl, 60).unwrap();
    let m_last = curve.points.last().unwrap()[1];
    assert_relative_eq!(m_last, 0.75 * mp, max_relative = 2e-2);
}

#[test]
fn test_m_theta_elastic_slope_and_plastic_rotation() {
    let curve = MPhiCurve {
        points: vec![[0.0, 0.0], [0.001, 1.0], [0.02, 10.0]],
        ei0: 1000.0,
    };
    let actual = m_theta_curve(&curve, 6000.0, 100.0);
    assert_eq!(actual, vec![[0.0, 0.0], [1.0, 1.0], [11.0, 10.0]]);
}

#[test]
fn test_m_phi_rc_section() {
    let strength = StrengthParams::default();
    let fibers = plastic_fibers(&sample_rc_shape(), &strength).expect("配筋は妥当");
    let (nc, _) = axial_capacity(&fibers);
    let curve = m_phi_curve(&fibers, 1.0, 0.0, 0.2 * nc, 40).unwrap();
    assert!(curve.ei0.is_finite() && curve.ei0 > 0.0);
    for w in curve.points.windows(2) {
        assert!(w[1][1].is_finite());
        assert!(w[1][1] >= w[0][1] - 1.0);
    }
    let mp = plastic_moment_at_n(&fibers, 1.0, 0.0, 0.2 * nc).unwrap()[0];
    let m_last = curve.points.last().unwrap()[1];
    assert!(m_last > 0.95 * mp, "m_last = {m_last}, mp = {mp}");
}

#[test]
fn test_inconsistent_column_rebar_returns_err() {
    let shape = SectionShape::RcColumnRect {
        b: 600.0,
        d: 700.0,
        rebar: RcRectColumnRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
            x: vec![4, 2],
            y: vec![3],
            cover: 40.0,
            hoop: RectColumnHoop {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs_x: 2,
                legs_y: 3,
            },
        },
    };
    let result = plastic_fibers(&shape, &StrengthParams::default());
    assert!(result.is_err(), "不正配筋は Err を返す: {result:?}");
}

#[test]
fn comparison_uses_signed_axial_capacity_for_both_bending_axes() {
    let model = MnComparison::new(&sample_rc_shape(), &StrengthParams::default(), 4, 8).unwrap();
    assert_ne!(model.fiber.n_tens, -model.fiber.n_comp);
    for (ratio, capacity) in [(1.0, model.fiber.n_tens), (-1.0, model.fiber.n_comp)] {
        let limit = model.axial_force_n(ratio);
        assert_eq!(limit, capacity);
        assert!(model.simple_limits(limit).is_none());
        assert!(model.simple_slice(limit, 4).is_empty());
        let curves = model.m_theta(limit, 4000.0, 250.0, false);
        assert!(curves.fiber.is_none() && curves.simple.is_none());
        let n = model.axial_force_n(ratio * 0.5);
        let limits = model.simple_limits(n).unwrap();
        assert_eq!(limits, [model.simple.mp_y * 0.5, model.simple.mp_z * 0.5]);
        let slice = model.simple_slice(n, 4);
        assert_eq!(slice.len(), 4);
        assert_eq!(slice[0], [limits[0], 0.0]);
        assert_relative_eq!(slice[1][1], limits[1]);
        assert_relative_eq!(slice[2][0], -limits[0]);
        assert_relative_eq!(slice[3][1], -limits[1]);
        for z in [false, true] {
            let curves = model.m_theta(n, 4000.0, 250.0, z);
            let [origin, yield_point, end] = curves.simple.unwrap();
            assert_eq!(origin, [0.0, 0.0]);
            assert_eq!(yield_point[1], limits[usize::from(z)]);
            assert_eq!(end[1], yield_point[1]);
            assert!(end[0] >= yield_point[0] && yield_point[0] > 0.0);
            assert!(curves.fiber.unwrap().len() > 2);
        }
    }
}

#[test]
fn meridians_use_opposite_columns_and_compression_positive_axial_force() {
    let surface = MnSurface {
        kind: YieldModelKind::MultiFiber,
        grid: vec![
            vec![[12., 2., 0.], [12., 0., 3.], [12., -4., 0.], [12., 0., -5.]],
            vec![[-24., 6., 0.]],
            vec![],
        ],
        n_comp: -30.,
        n_tens: 20.,
        mp_y: 9.,
        mp_z: 10.,
    };
    assert_eq!(
        surface.meridians(false),
        [vec![[2., -12.], [6., 24.]], vec![[-4., -12.]]]
    );
    assert_eq!(
        surface.meridians(true),
        [vec![[3., -12.]], vec![[-5., -12.]]]
    );
}
