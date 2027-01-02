//! 3 次元質点系（各階 Ux, Uy, θz）の固有値と時刻歴。

use super::eigen::{validate_story_mass, LumpedMassModal};
use super::model::{LumpedMassModel, StorySpatial};
use super::time_history::{dir_ductility, story_spring, StickResponse, STICK_NEWTON};
use crate::dynamic::damping::{StiffnessDamping, StiffnessKind};
use crate::dynamic::timehistory::{gap::GapCheck, NewmarkCoeffs, NewmarkMethod};
use sepika_material::{HysteresisMaterial, UniaxialMaterial};
use sepika_math::solver::SolveError;

pub(crate) fn rigidity_translation_coefficients(
    spatial: &[StorySpatial],
    i: usize,
    axis: usize,
    stride: usize,
) -> Vec<(usize, f64)> {
    let point = spatial[i].rigidity_xy;
    let arm = |center| sepika_core::geom::rigid_floor_arm(center, point)[axis];
    let mut coefficients = vec![
        (i * stride + axis, 1.0),
        (i * stride + 2, arm(spatial[i].mass_xy)),
    ];
    if i > 0 {
        coefficients.extend([
            ((i - 1) * stride + axis, -1.0),
            ((i - 1) * stride + 2, -arm(spatial[i - 1].mass_xy)),
        ]);
    }
    coefficients
}

pub(crate) fn rigidity_translation(
    u: &[f64],
    spatial: &[StorySpatial],
    i: usize,
    axis: usize,
    stride: usize,
) -> f64 {
    rigidity_translation_coefficients(spatial, i, axis, stride)
        .iter()
        .map(|&(index, coefficient)| u[index] * coefficient)
        .sum()
}

fn assemble_spatial_k(spatial: &[StorySpatial], k_scale: impl Fn(usize, usize) -> f64) -> Vec<f64> {
    let nd = 3 * spatial.len();
    let mut k = vec![0.0; nd * nd];
    for (i, story) in spatial.iter().enumerate() {
        for axis in 0..3 {
            let stiffness = match axis {
                0 => story.skeleton_x.k1,
                1 => story.skeleton_y.k1,
                _ => story.kr,
            }
            .max(0.0)
                * k_scale(i, axis);
            let mut coefficients = if axis < 2 {
                rigidity_translation_coefficients(spatial, i, axis, 3)
            } else {
                vec![(i * 3 + 2, 1.0)]
            };
            if axis == 2 && i > 0 {
                coefficients.push(((i - 1) * 3 + 2, -1.0));
            }
            for &(a, ca) in &coefficients {
                for &(b, cb) in &coefficients {
                    k[a * nd + b] += stiffness * ca * cb;
                }
            }
        }
    }
    k
}

fn mass_diag(lm: &LumpedMassModel) -> Result<Vec<f64>, SolveError> {
    validate_story_mass(lm)?;
    Ok(lm
        .stories
        .iter()
        .zip(&lm.spatial)
        .flat_map(|(story, spatial)| [story.mass, story.mass, spatial.j])
        .collect())
}

pub(crate) fn lumped_mass_eigen_spatial(
    lm: &LumpedMassModel,
    n_modes: usize,
) -> Result<LumpedMassModal, SolveError> {
    let n = lm.stories.len();
    if n == 0 || n_modes == 0 || lm.dim != super::StickDim::Spatial {
        return Ok(LumpedMassModal::default());
    }
    let mass = mass_diag(lm)?;
    let k = assemble_spatial_k(&lm.spatial, |_, _| 1.0);
    eigen_from_matrices(&mass, &k, n_modes)
}

fn eigen_from_matrices(
    mass: &[f64],
    k: &[f64],
    n_modes: usize,
) -> Result<LumpedMassModal, SolveError> {
    let nd = mass.len();
    let n = nd / 3;
    let LumpedMassModal {
        omega2,
        period,
        shapes: raw_shapes,
        ..
    } = super::eigen::diagonal_mass_modes(mass, n_modes, "3次元質点系", |sqrt_m| {
        faer::Mat::from_fn(nd, nd, |i, j| k[i * nd + j] / (sqrt_m[i] * sqrt_m[j]))
    })?;
    let mut shapes = Vec::with_capacity(raw_shapes.len());
    let mut shapes_xyz = Vec::with_capacity(raw_shapes.len());
    let mut participation = Default::default();
    let total_mass_t = mass.iter().step_by(3).sum();
    for raw in raw_shapes {
        let mut xyz = raw.as_chunks::<3>().0.to_vec();
        let top = xyz[n - 1];
        let h = (top[0] * top[0] + top[1] * top[1]).sqrt();
        let scale = if h > 1e-30 {
            h
        } else if top[2].abs() > 1e-30 {
            top[2].abs()
        } else {
            1.0
        };
        for v in xyz.iter_mut() {
            v[0] /= scale;
            v[1] /= scale;
            v[2] /= scale;
        }
        let phi = xyz.as_flattened();
        let m_phi: Vec<_> = mass.iter().zip(phi).map(|(m, u)| m * u).collect();
        super::eigen::record_participation(
            &mut participation,
            &[0, 1],
            3,
            phi,
            &m_phi,
            total_mass_t,
        )?;
        let planar: Vec<f64> = xyz
            .iter()
            .map(|v| (v[0] * v[0] + v[1] * v[1]).sqrt().copysign(v[0] + v[1]))
            .collect();
        shapes.push(planar);
        shapes_xyz.push(xyz);
    }
    Ok(LumpedMassModal {
        participation,
        bending_rotations: Vec::new(),
        omega2,
        period,
        shapes,
        shapes_xyz,
    })
}

fn k_matvec(k: &[f64], x: &[f64], nd: usize, scale: f64) -> Vec<f64> {
    let mut y = vec![0.0; nd];
    for i in 0..nd {
        let mut s = 0.0;
        for j in 0..nd {
            s += k[i * nd + j] * x[j];
        }
        y[i] = scale * s;
    }
    y
}

fn solve_dense(a: &[f64], b: &[f64], nd: usize) -> Vec<f64> {
    let mut m = vec![0.0; nd * (nd + 1)];
    for i in 0..nd {
        for j in 0..nd {
            m[i * (nd + 1) + j] = a[i * nd + j];
        }
        m[i * (nd + 1) + nd] = b[i];
    }
    for col in 0..nd {
        let mut piv = col;
        let mut best = m[col * (nd + 1) + col].abs();
        for i in (col + 1)..nd {
            let v = m[i * (nd + 1) + col].abs();
            if v > best {
                best = v;
                piv = i;
            }
        }
        if best < 1e-30 {
            continue;
        }
        if piv != col {
            for j in col..=nd {
                m.swap(col * (nd + 1) + j, piv * (nd + 1) + j);
            }
        }
        let diag = m[col * (nd + 1) + col];
        for i in (col + 1)..nd {
            let f = m[i * (nd + 1) + col] / diag;
            for j in col..=nd {
                m[i * (nd + 1) + j] -= f * m[col * (nd + 1) + j];
            }
        }
    }
    let mut x = vec![0.0; nd];
    for i in (0..nd).rev() {
        let mut s = m[i * (nd + 1) + nd];
        for j in (i + 1)..nd {
            s -= m[i * (nd + 1) + j] * x[j];
        }
        let d = m[i * (nd + 1) + i];
        x[i] = if d.abs() > 1e-30 { s / d } else { 0.0 };
    }
    x
}

fn relative_at_rigidity(u: &[f64], i: usize, spatial: &[StorySpatial]) -> [f64; 3] {
    [
        rigidity_translation(u, spatial, i, 0, 3),
        rigidity_translation(u, spatial, i, 1, 3),
        u[i * 3 + 2] - if i > 0 { u[(i - 1) * 3 + 2] } else { 0.0 },
    ]
}

fn add_story_force(f: &mut [f64], i: usize, spatial: &[StorySpatial], fx: f64, fy: f64, mz: f64) {
    for (axis, force) in [fx, fy].into_iter().enumerate() {
        for (index, coefficient) in rigidity_translation_coefficients(spatial, i, axis, 3) {
            f[index] += coefficient * force;
        }
    }
    f[i * 3 + 2] += mz;
    if i > 0 {
        f[(i - 1) * 3 + 2] -= mz;
    }
}

pub(super) fn response_with_modes(
    lm: &LumpedMassModel,
    n_modes: usize,
    accel: &[f64],
    dt: f64,
    method: NewmarkMethod,
    damping: StiffnessDamping,
) -> Result<(LumpedMassModal, StickResponse), SolveError> {
    let n = lm.stories.len();
    let mass = mass_diag(lm)?;
    let nd = mass.len();
    let k_init = assemble_spatial_k(&lm.spatial, |_, _| 1.0);
    let mut springs_x: Vec<HysteresisMaterial> = lm
        .spatial
        .iter()
        .map(|s| story_spring(&s.skeleton_x))
        .collect();
    let mut springs_y: Vec<HysteresisMaterial> = lm
        .spatial
        .iter()
        .map(|s| story_spring(&s.skeleton_y))
        .collect();

    let modal = eigen_from_matrices(&mass, &k_init, n_modes)?;
    let omega1 = super::eigen::damping_omega(lm, &modal);
    let mode = modal.shapes_xyz[0].as_flattened();
    let newmark = NewmarkCoeffs::new(&method.config(), dt);
    let dir_idx = lm.dir.horizontal_index();

    let mut u = vec![0.0; nd];
    let mut v = vec![0.0; nd];
    let mut a = vec![0.0; nd];
    for i in 0..n {
        a[3 * i + dir_idx] = -accel[0];
    }
    let mut out = StickResponse::with_initial_frame(lm, accel.len(), &modal, damping.h);
    let mut work = super::energy::Work::new(mass.iter().zip(&a).map(|(m, a)| m * a).collect());
    let mut peak_force_scale = 0.0_f64;
    let mut linear = if !lm.nonlinear
        && lm
            .spatial
            .iter()
            .all(|s| s.skeleton_x.is_linear_spring() && s.skeleton_y.is_linear_spring())
    {
        Some(super::linear::Linear::<6>::new(
            nd,
            |i, j| if i == j { mass[i] } else { 0. },
            |i, j| k_init[i * nd + j],
            dt,
            method,
            damping.h,
            omega1,
        )?)
    } else {
        None
    };
    let mut p = vec![0.; nd];

    for (step, &ag) in accel.iter().enumerate().skip(1) {
        for i in 0..n {
            p[3 * i + dir_idx] = -mass[3 * i + dir_idx] * ag;
        }
        if let Some(solver) = &mut linear {
            solver.advance(
                [&mut u, &mut v, &mut a],
                &p,
                step,
                &mut peak_force_scale,
                &mut work,
                &mut out,
            )?;
        } else {
            let u_prev = &u;
            let v_prev = &v;
            let a_prev = &a;
            let mut u_tr = u.clone();
            let mut step_converged = false;

            let mut gap: Option<GapCheck> = None;
            let mut iterations = STICK_NEWTON.iters();
            let mut saved = None;
            while iterations.next().is_some() || gap.is_some() {
                let mut f_int = vec![0.0; nd];
                let mut kt_x = vec![0.0; n];
                let mut kt_y = vec![0.0; n];
                for i in 0..n {
                    let rel = relative_at_rigidity(&u_tr, i, &lm.spatial);
                    let (qx, kx) = springs_x[i].trial(rel[0]);
                    let (qy, ky) = springs_y[i].trial(rel[1]);
                    kt_x[i] = kx;
                    kt_y[i] = ky;
                    let mz = lm.spatial[i].kr.max(0.0) * rel[2];
                    add_story_force(&mut f_int, i, &lm.spatial, qx, qy, mz);
                }
                let (a_tr, v_tr) = newmark.update_kinematics(u_prev, v_prev, a_prev, &u_tr);
                let assemble = |for_solve: bool| {
                    assemble_spatial_k(&lm.spatial, |i, c| {
                        let (k, k1) = match c {
                            0 => (kt_x[i], lm.spatial[i].skeleton_x.k1),
                            1 => (kt_y[i], lm.spatial[i].skeleton_y.k1),
                            _ => return 1.0,
                        };
                        (if for_solve { k.max(1e-6) } else { k }) / k1.max(1e-9)
                    })
                };
                let tangent = (damping.basis != StiffnessKind::Initial).then(|| assemble(false));
                let (k_damp, a1) =
                    damping.resolve(omega1, &k_init, tangent.as_ref().unwrap_or(&k_init), |k| {
                        super::modal_stiffness(k, mode)
                    });
                let mut k_damp = std::borrow::Cow::Borrowed(k_damp.as_slice());
                if tangent.is_some() {
                    for i in 0..n {
                        for (axis, kt) in [kt_x[i], kt_y[i]].into_iter().enumerate() {
                            if let Some(delta) = crate::dynamic::damping::stiffness_delta(kt) {
                                let b = rigidity_translation_coefficients(&lm.spatial, i, axis, 3);
                                super::add_outer(k_damp.to_mut(), nd, &b, delta);
                            }
                        }
                    }
                }
                let cv = k_matvec(&k_damp, &v_tr, nd, a1);
                let ma: Vec<_> = mass.iter().zip(&a_tr).map(|(m, a)| m * a).collect();
                let r = super::dynamic_residual(&p, &ma, &cv, &f_int);
                if let Some(check) = &mut gap {
                    if let Some(found) = check.observe(&mut u_tr, &r, &cv) {
                        if found {
                            out.first_damping_gap_step = Some(step);
                        }
                        break;
                    }
                    continue;
                }
                let (balanced, tolerance) =
                    super::check_residual(&r, &p, &ma, &cv, &mut peak_force_scale, step, dt)?;
                if balanced {
                    work.record(
                        &mut out,
                        super::energy::Step {
                            previous: u_prev,
                            displacement: &u_tr,
                            input: &p,
                            damping: &cv,
                            restoring: &f_int,
                            kinetic_n_mm: super::energy::kinetic_diagonal(&mass, &v_tr),
                        },
                        springs_x.iter().chain(&springs_y),
                    )?;
                    step_converged = true;
                    break;
                }
                let kt = match &tangent {
                    Some(k) if kt_x.iter().chain(&kt_y).all(|&k| k >= 1e-6) => k,
                    _ => &assemble(true),
                };
                let mut keff = vec![0.0; nd * nd];
                let cd = newmark.c2 * a1;
                for i in 0..nd {
                    for j in 0..nd {
                        keff[i * nd + j] = kt[i * nd + j] + cd * k_damp[i * nd + j];
                    }
                    keff[i * nd + i] += newmark.c1 * mass[i];
                }
                let du = solve_dense(&keff, &r, nd);
                if iterations.is_empty()
                    && !damping.basis.is_initial()
                    && out.first_damping_gap_step.is_none()
                {
                    gap = GapCheck::new(&u_tr, &du, &r, &cv, tolerance);
                }
                for i in 0..nd {
                    u_tr[i] += du[i];
                }
                if gap.is_some() {
                    saved = Some((u_tr.clone(), springs_x.clone(), springs_y.clone()));
                }
            }
            if let Some(state) = saved {
                (u_tr, springs_x, springs_y) = state;
            }
            if !step_converged {
                out.energy.clear();
                out.non_converged_steps += 1;
            }
            for s in springs_x.iter_mut().chain(springs_y.iter_mut()) {
                s.commit();
            }
            (a, v) = newmark.update_kinematics(u_prev, v_prev, a_prev, &u_tr);
            u = u_tr;
        }

        for i in 0..n {
            let [dx, dy, _] = relative_at_rigidity(&u, i, &lm.spatial);
            let (qx, qy) = if linear.is_some() {
                (
                    lm.spatial[i].skeleton_x.k1 * dx,
                    lm.spatial[i].skeleton_y.k1 * dy,
                )
            } else {
                (springs_x[i].probe(dx).0, springs_y[i].probe(dy).0)
            };
            out.record_story_peaks(i, [dx, dy], [qx, qy]);
        }
        let frame = u.as_chunks::<3>().0.to_vec();
        out.record_frame(lm, step as f64 * dt, frame, &v, &a, ag)?;
    }

    let dyx: Vec<f64> = lm.spatial.iter().map(|s| s.skeleton_x.d2).collect();
    let dyy: Vec<f64> = lm.spatial.iter().map(|s| s.skeleton_y.d2).collect();
    out.set_ductility(dir_ductility(&out.drift_dir, &dyx, &dyy));
    Ok((modal, out))
}

#[cfg(test)]
mod tests {
    use super::super::model::{
        LumpedMassModel, LumpedMassType, LumpedStiffnessSource, StickDim, StorySpatial, StoryStick,
        StoryTrilinear,
    };
    use super::*;
    use crate::statics::analysis::SeismicDir;

    #[test]
    fn different_floor_centers_preserve_rigid_rotation_and_common_point_static_drift() {
        let spatial: Vec<_> = [0.0, 1000.0]
            .into_iter()
            .enumerate()
            .map(|(i, y)| StorySpatial {
                mass_xy: [0.0, y],
                rigidity_xy: [0.0, 500.0],
                j: 1e8,
                kr: 1e6,
                k1_x: 100.0 * (i + 1) as f64,
                k1_y: 100.0,
                skeleton_x: StoryTrilinear::elastic(100.0 * (i + 1) as f64),
                skeleton_y: StoryTrilinear::elastic(100.0),
            })
            .collect();
        let rigid = [0.0, 0.0, 0.001, -1.0, 0.0, 0.001];
        assert_eq!(relative_at_rigidity(&rigid, 1, &spatial), [0.0; 3]);
        let mut internal = vec![0.0; 6];
        add_story_force(&mut internal, 1, &spatial, 100.0, 0.0, 0.0);
        assert_eq!(internal, vec![-100.0, 0.0, 50000.0, 100.0, 0.0, 50000.0]);
        assert_eq!(
            internal.iter().zip(rigid).map(|(f, u)| f * u).sum::<f64>(),
            0.0
        );
        let k = assemble_spatial_k(&spatial, |_, _| 1.0);
        let u = solve_dense(&k, &[100.0, 0.0, -50000.0, 100.0, 0.0, 50000.0], 6);
        for (actual, expected) in u.iter().zip([2.0, 0.0, 0.0, 2.5, 0.0, 0.0]) {
            assert!((actual - expected).abs() < 1e-8, "{u:?}");
        }
        assert!((relative_at_rigidity(&u, 0, &spatial)[0] - 2.0).abs() < 1e-8);
        assert!((relative_at_rigidity(&u, 1, &spatial)[0] - 0.5).abs() < 1e-8);
    }

    #[test]
    fn 偏心の向きで重心変位を保ち降伏と反転を通じてねじりの符号が変わる() {
        let sk = StoryTrilinear {
            k1: 40000.,
            d1: 1.,
            q1: 40000.,
            d2: 8.5,
            q2: 100000.,
            d3: 48.5,
            q3: 101600.,
        };
        let mut lm = LumpedMassModel::from_stories(
            LumpedMassType::EquivalentShear,
            vec![StoryStick {
                story: sepika_core::ids::StoryId(1),
                mass: 100.,
                height: 4000.,
                skeleton: sk,
            }],
        );
        lm.dim = StickDim::Spatial;
        let mut wave = [0.; 10];
        wave[2] = -4500.;
        wave[4] = 4500.;
        for sign in [1., -1.] {
            lm.spatial = vec![StorySpatial {
                j: 3e8,
                mass_xy: [0.; 2],
                rigidity_xy: [0., sign * 1000.],
                kr: 1.6e11,
                k1_x: sk.k1,
                k1_y: 80000.,
                skeleton_x: sk,
                skeleton_y: StoryTrilinear::elastic(80000.),
            }];
            // 75 t と 25 t の 2 質点を独立に解き、重心変位と 4 m 離れた 2 点間の回転に換算した値。
            for (basis, q3_n, expected) in [
                (
                    StiffnessKind::Initial,
                    101600.,
                    [(12.1835021, 0.0010188862), (-11.4411637, -0.0012388555)],
                ),
                (
                    StiffnessKind::Tangent,
                    101600.,
                    [(13.7737701, 0.0008178791), (-13.0871031, -0.0012760665)],
                ),
                (
                    StiffnessKind::Tangent,
                    20000.,
                    [(13.85052825, 0.00080096638), (-12.18375984, -0.00118560710)],
                ),
            ] {
                lm.stories[0].skeleton.q3 = q3_n;
                lm.spatial[0].skeleton_x.q3 = q3_n;
                let (_, r) = response_with_modes(
                    &lm,
                    1,
                    &wave,
                    0.05,
                    NewmarkMethod::Average,
                    StiffnessDamping { h: 0.05, basis },
                )
                .unwrap();
                assert_eq!(r.non_converged_steps, 0);
                assert_eq!(r.energy.len(), wave.len());
                assert!(r.energy_residual_ratio().unwrap() < 1e-6);
                for (step, (u_mm, theta_rad)) in [4, 9].into_iter().zip(expected) {
                    let [x, y, rz] = r.floor_disp[step][0];
                    assert!((x - u_mm).abs() < 4e-6);
                    assert_eq!(y, 0.);
                    assert!((rz - sign * theta_rad).abs() < 6e-10);
                }
            }
        }
    }

    #[test]
    fn spatial_eigen_uses_skeleton_k1_not_stale_field() {
        let mass = 10.0;
        let kx = 100.0;
        let ky = 400.0;
        let j = 1.0e8;
        let kr = 1.0e10;
        let lm = LumpedMassModel {
            identifications: Vec::new(),
            bending: Vec::new(),
            model_type: LumpedMassType::EquivalentShear,
            stories: vec![StoryStick {
                story: sepika_core::ids::StoryId(0),
                mass,
                height: 3000.0,
                skeleton: StoryTrilinear::elastic(kx),
            }],
            dim: StickDim::Spatial,
            stiffness_source: LumpedStiffnessSource::StoryQd,
            dir: SeismicDir::X,
            nonlinear: true,
            spatial: vec![StorySpatial {
                j,
                mass_xy: [0.0, 0.0],
                rigidity_xy: [0.0, 0.0],
                k1_x: 1.0,
                k1_y: 1.0,
                kr,
                skeleton_x: StoryTrilinear::elastic(kx),
                skeleton_y: StoryTrilinear::elastic(ky),
            }],
        };
        let modal = lumped_mass_eigen_spatial(&lm, 3).unwrap();
        assert_eq!(modal.period.len(), 3);
        let expected = [
            2.0 * std::f64::consts::PI * (mass / kx).sqrt(),
            2.0 * std::f64::consts::PI * (mass / ky).sqrt(),
            2.0 * std::f64::consts::PI * (j / kr).sqrt(),
        ];
        for (g, want) in modal.period.iter().zip(expected.iter()) {
            assert!((g - want).abs() / want < 1e-6, "period {g} vs {want}");
        }
        let (modes, response) = super::super::lumped_mass_response_with_modes(
            &lm,
            3,
            &[0., 1.],
            0.01,
            NewmarkMethod::Average,
            0.02,
        )
        .unwrap();
        assert_eq!(modes.period, modal.period);
        assert_eq!(response.time.len(), 2);
        let mut lm = lm;
        for invalid in [0., -1., f64::NAN, f64::INFINITY] {
            lm.spatial[0].j = invalid;
            assert!(lumped_mass_eigen_spatial(&lm, 1).is_err());
            assert!(super::super::lumped_mass_time_history(&lm, &[0., 1.], 0.01, 0.02).is_err());
        }
        lm.spatial.clear();
        assert!(super::super::lumped_mass_eigen(&lm, 1).is_err());
        assert!(super::super::lumped_mass_time_history(&lm, &[0., 1.], 0.01, 0.02).is_err());
    }

    #[test]
    fn spatial_th_x_motion_fills_directional_peaks() {
        let mass = 10.0;
        let k = 100.0;
        let lm = LumpedMassModel {
            identifications: Vec::new(),
            bending: Vec::new(),
            model_type: LumpedMassType::EquivalentShear,
            stories: vec![StoryStick {
                story: sepika_core::ids::StoryId(0),
                mass,
                height: 3000.0,
                skeleton: StoryTrilinear::elastic(k),
            }],
            dim: StickDim::Spatial,
            stiffness_source: LumpedStiffnessSource::StoryQd,
            dir: SeismicDir::X,
            nonlinear: false,
            spatial: vec![StorySpatial {
                j: 1.0e8,
                mass_xy: [0.0, 0.0],
                rigidity_xy: [0.0, 0.0],
                k1_x: k,
                k1_y: k,
                kr: 1.0e10,
                skeleton_x: StoryTrilinear::elastic(k),
                skeleton_y: StoryTrilinear::elastic(k),
            }],
        };
        let dt = 0.01;
        let accel: Vec<f64> = (0..200)
            .map(|i| 500.0 * (2.0 * std::f64::consts::PI * 0.5 * i as f64 * dt).sin())
            .collect();
        let res = super::super::lumped_mass_time_history(&lm, &accel, dt, 0.02).unwrap();
        let dx = res.drift_dir.x[0];
        let dy = res.drift_dir.y[0];
        assert!(dx > 1e-3, "X 加振なのに層間Xがほぼ 0: {dx}");
        assert!(
            dy < 0.05 * dx,
            "偏心なしなら層間Yは X の数%以下: Y={dy} X={dx}"
        );
        let s2 = std::f64::consts::FRAC_1_SQRT_2;
        assert!(
            (res.drift_dir.deg45[0] - dx * s2).abs() / dx < 0.05,
            "45° は X 成分の 1/√2: 45={}, X={dx}",
            res.drift_dir.deg45[0]
        );
        assert!(
            (res.story_peak_drift[0] - dx).abs() / dx < 0.05,
            "合成最大は層間Xに一致: max={} X={dx}",
            res.story_peak_drift[0]
        );
        assert!((res.ductility_dir.x[0] - res.story_ductility[0]).abs() < 1e-12);
        assert!(res.ductility_dir.y[0] < res.ductility_dir.x[0]);
    }
}
