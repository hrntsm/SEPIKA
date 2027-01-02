//! 弾性曲げ要素と履歴せん断ばねの直列接続。

use super::add_outer;
use super::model::{LumpedMassModel, StickDim, StoryTrilinear};
use super::time_history::{
    dir_ductility, story_spring, StickDirPeaks, StickResponse, STICK_NEWTON,
};
use super::LumpedMassModal;
use crate::dynamic::damping::StiffnessDamping;
use crate::dynamic::timehistory::{gap::GapCheck, NewmarkCoeffs, NewmarkMethod};
use crate::statics::analysis::SeismicDir;
use faer::Side;
use sepika_material::{HysteresisMaterial, UniaxialMaterial};
use sepika_math::{dense_lu::CheckedDenseLu, solver::SolveError};

fn invalid(message: impl Into<String>) -> SolveError {
    SolveError::InvalidInput(message.into())
}

/// 層せん断力 `[N]` から基部固定の曲げ層間変位 `[mm]` を下層順に返す。
/// 階高 `[mm]`・EI [N·mm²] は正の有限値、配列長は同一であること。
pub fn bending_drifts(heights: &[f64], ei: &[f64], shear: &[f64]) -> Result<Vec<f64>, SolveError> {
    if heights.len() != ei.len() || ei.len() != shear.len() {
        return Err(invalid("曲げ変形の配列長が一致しません"));
    }
    let mut moment = vec![0.0; ei.len() + 1];
    for i in (0..ei.len()).rev() {
        if !heights[i].is_finite()
            || heights[i] <= 0.0
            || !ei[i].is_finite()
            || ei[i] <= 0.0
            || !shear[i].is_finite()
        {
            return Err(invalid(format!(
                "層 {} の曲げ入力が不正です: h={}, EI={}, Q={}",
                i + 1,
                heights[i],
                ei[i],
                shear[i]
            )));
        }
        moment[i] = moment[i + 1] + shear[i] * heights[i];
    }
    let mut theta = 0.0;
    let mut drift = Vec::with_capacity(ei.len());
    for i in 0..ei.len() {
        let h = heights[i];
        drift.push(h * theta + h * h * (2.0 * moment[i] + moment[i + 1]) / (6.0 * ei[i]));
        theta += h * (moment[i] + moment[i + 1]) / (2.0 * ei[i]);
    }
    if drift.iter().any(|x| !x.is_finite()) {
        return Err(invalid("曲げ変形が非有限です"));
    }
    Ok(drift)
}

/// [ub, θb, ut, θt] の弾性要素剛性。h `[mm]`、EI [N·mm²]、Ks [N/mm] は正の有限値。
pub fn bending_shear_element(h: f64, ei: f64, ks: f64) -> Result<[[f64; 4]; 4], SolveError> {
    if [h, ei, ks].iter().any(|v| !v.is_finite() || *v <= 0.0) {
        return Err(invalid("曲げせん断要素の h・EI・Ks が不正です"));
    }
    let (_, kt) = series_stiffness(h, ei, ks);
    let b = [-1.0, -h / 2.0, 1.0, -h / 2.0];
    let r = [0.0, -1.0, 0.0, 1.0];
    Ok(std::array::from_fn(|i| {
        std::array::from_fn(|j| kt * b[i] * b[j] + ei / h * r[i] * r[j])
    }))
}

fn stride(lm: &LumpedMassModel) -> usize {
    if lm.dim == StickDim::Spatial {
        5
    } else {
        2
    }
}

fn mass(lm: &LumpedMassModel) -> Result<Vec<f64>, SolveError> {
    let n = lm.stories.len();
    let ns = stride(lm);
    let nd = n * ns;
    super::eigen::validate_story_mass(lm)?;
    if lm.bending.len() != n {
        return Err(invalid("曲げせん断型の層諸元が不足しています"));
    }
    let mut m = vec![0.0; nd * nd];
    for i in 0..n {
        let s = &lm.stories[i];
        let b = lm.bending[i];
        let needed = if ns == 5 {
            vec![s.height, b.ei_x, b.ei_y, b.inertia[0], b.inertia[1]]
        } else {
            vec![
                s.height,
                if lm.dir == SeismicDir::X {
                    b.ei_y
                } else {
                    b.ei_x
                },
                if lm.dir == SeismicDir::X {
                    b.inertia[1]
                } else {
                    b.inertia[0]
                },
            ]
        };
        if needed.iter().any(|v| !v.is_finite() || *v <= 0.0) {
            return Err(invalid(format!(
                "層 {:?} の階高・EI・曲げ回転慣性が不正です: {:?}",
                s.story, needed
            )));
        }
        let d = i * ns;
        m[d * nd + d] = s.mass;
        if ns == 2 {
            m[(d + 1) * nd + d + 1] = if lm.dir == SeismicDir::X {
                b.inertia[1]
            } else {
                b.inertia[0]
            };
        } else {
            let [jx, jy, xy] = b.inertia;
            if !xy.is_finite() || jx * jy - xy * xy <= 0.0 {
                return Err(invalid(format!(
                    "層 {:?} の水平軸回転慣性行列が正定値ではありません: {:?}",
                    s.story, b.inertia
                )));
            }
            let jz = lm.spatial[i].j;
            if (jz - jx - jy).abs() > 1e-9 * jz {
                return Err(invalid(format!(
                    "層 {:?} の Jz={} と Jx+Jy={} が整合しません",
                    s.story,
                    jz,
                    jx + jy
                )));
            }
            m[(d + 1) * nd + d + 1] = s.mass;
            m[(d + 2) * nd + d + 2] = jz;
            m[(d + 3) * nd + d + 3] = jx;
            m[(d + 4) * nd + d + 4] = jy;
            m[(d + 3) * nd + d + 4] = -xy;
            m[(d + 4) * nd + d + 3] = -xy;
        }
    }
    Ok(m)
}

fn dot(b: &[(usize, f64)], u: &[f64]) -> f64 {
    b.iter().map(|&(i, x)| x * u[i]).sum()
}

struct Axis {
    b: Vec<(usize, f64)>,
    r: Vec<(usize, f64)>,
    kb_n_per_mm: f64,
    elastic_n_per_mm: f64,
    rotation_n_mm: f64,
    sk: StoryTrilinear,
    spring: HysteresisMaterial,
    shear: f64,
    deformation: f64,
    damping_delta_n_per_mm: Option<f64>,
}
fn axes(lm: &LumpedMassModel) -> Result<Vec<Axis>, SolveError> {
    let ns = stride(lm);
    let mut out = Vec::new();
    for (i, s) in lm.stories.iter().enumerate() {
        for axis in 0..if ns == 5 { 2 } else { 1 } {
            let x = if ns == 5 {
                axis == 0
            } else {
                lm.dir == SeismicDir::X
            };
            let ei = if x {
                lm.bending[i].ei_y
            } else {
                lm.bending[i].ei_x
            };
            let sk = if ns == 2 {
                s.skeleton
            } else if x {
                lm.spatial[i].skeleton_x
            } else {
                lm.spatial[i].skeleton_y
            };
            if !sk.is_valid_spring() {
                return Err(invalid(format!(
                    "層 {:?} のせん断骨格が不正です: {:?}",
                    s.story, sk
                )));
            }
            let t = if ns == 2 { 0 } else { axis };
            let r = if ns == 2 {
                1
            } else if x {
                4
            } else {
                3
            };
            let sign = if ns == 5 && !x { -1.0 } else { 1.0 };
            let mut b = if ns == 5 {
                super::spatial::rigidity_translation_coefficients(&lm.spatial, i, axis, ns)
            } else {
                vec![(i * ns + t, 1.0)]
            };
            b.push((i * ns + r, -s.height / 2.0 * sign));
            let mut rv = vec![(i * ns + r, sign)];
            if i > 0 {
                if ns == 2 {
                    b.push(((i - 1) * ns + t, -1.0));
                }
                b.push(((i - 1) * ns + r, -s.height / 2.0 * sign));
                rv.push(((i - 1) * ns + r, -sign));
            }
            let (kb_n_per_mm, elastic_n_per_mm) = series_stiffness(s.height, ei, sk.k1);
            out.push(Axis {
                b,
                r: rv,
                kb_n_per_mm,
                elastic_n_per_mm,
                rotation_n_mm: ei / s.height,
                sk,
                spring: story_spring(&sk),
                shear: 0.0,
                deformation: 0.0,
                damping_delta_n_per_mm: None,
            });
        }
    }
    Ok(out)
}

fn series_stiffness(h_mm: f64, ei_n_mm2: f64, ks_n_per_mm: f64) -> (f64, f64) {
    let kb = 12.0 * ei_n_mm2 / h_mm.powi(3);
    (kb, 1.0 / (1.0 / kb + 1.0 / ks_n_per_mm))
}

fn restoring(
    lm: &LumpedMassModel,
    axes: &mut [Axis],
    u: &[f64],
    nonlinear: bool,
) -> Result<(Vec<f64>, Vec<f64>), SolveError> {
    let nd = u.len();
    let mut f = vec![0.0; nd];
    let mut k = vec![0.0; nd * nd];
    for (index, a) in axes.iter_mut().enumerate() {
        let d = dot(&a.b, u);
        let kb = a.kb_n_per_mm;
        let (q, kt, s) = if nonlinear {
            // 除荷時の微小な曲げ変位を毎回 d - s で再構成すると、桁落ちで力の釣合いを満たせない。
            let mut s = a.deformation;
            let mut bending_mm = d - s;
            let mut converged = false;
            let mut q = 0.0;
            let mut tangent = 0.0;
            for _ in 0..60 {
                (q, tangent) = a.spring.trial(s);
                let residual = kb * bending_mm - q;
                if residual.abs() <= 1e-10 * (q.abs() + kb * bending_mm.abs()).max(1.0) {
                    converged = true;
                    break;
                }
                if !tangent.is_finite() || kb + tangent <= 0.0 {
                    return Err(invalid(format!(
                        "層要素 {} の内部せん断接線が不正です",
                        index + 1
                    )));
                }
                bending_mm -= residual / (kb + tangent);
                s = d - bending_mm;
            }
            if !converged {
                return Err(SolveError::NonConvergence(format!(
                    "層要素 {} の曲げ・せん断直列釣合いが未収束です",
                    index + 1
                )));
            }
            (q, kb * tangent / (kb + tangent), s)
        } else {
            let kt = a.elastic_n_per_mm;
            (kt * d, kt, kt * d / a.sk.k1)
        };
        a.damping_delta_n_per_mm = crate::dynamic::damping::stiffness_delta(kt);
        a.shear = q;
        a.deformation = s;
        let moment = a.rotation_n_mm * dot(&a.r, u);
        for &(i, v) in &a.b {
            f[i] += q * v;
        }
        for &(i, v) in &a.r {
            f[i] += moment * v;
        }
        add_outer(&mut k, nd, &a.b, kt);
        add_outer(&mut k, nd, &a.r, a.rotation_n_mm);
    }
    if stride(lm) == 5 {
        for (i, s) in lm.spatial.iter().enumerate() {
            if !s.kr.is_finite() || s.kr <= 0.0 {
                return Err(invalid(format!(
                    "層 {} のねじり剛性 KR={} が不正です",
                    i + 1,
                    s.kr
                )));
            }
            let mut b = vec![(i * 5 + 2, 1.0)];
            if i > 0 {
                b.push(((i - 1) * 5 + 2, -1.0));
            }
            let q = s.kr * dot(&b, u);
            for &(j, v) in &b {
                f[j] += v * q;
            }
            add_outer(&mut k, nd, &b, s.kr);
        }
    }
    Ok((f, k))
}

fn mul(a: &[f64], b: &[f64]) -> Vec<f64> {
    a.chunks(b.len())
        .map(|row| row.iter().zip(b).map(|(x, y)| x * y).sum())
        .collect()
}
fn solve(k: &[f64], r: &[f64]) -> Result<Vec<f64>, SolveError> {
    let n = r.len();
    let d: Vec<_> = (0..n).map(|i| k[i * n + i].abs().sqrt()).collect();
    if d.iter().any(|x| !x.is_finite() || *x == 0.0) {
        return Err(invalid("曲げせん断求解行列の対角が不正です"));
    }
    let a: Vec<_> = (0..n * n).map(|i| k[i] / d[i / n] / d[i % n]).collect();
    let b: Vec<_> = r.iter().zip(&d).map(|(v, s)| v / s).collect();
    let y = CheckedDenseLu::factorize(&a, n)
        .and_then(|lu| lu.solve(&b, 1))
        .map_err(|e| SolveError::NonConvergence(format!("曲げせん断型の求解: {e}")))?;
    Ok(y.iter().zip(d).map(|(v, s)| v / s).collect())
}

pub(crate) fn eigen(lm: &LumpedMassModel, n_modes: usize) -> Result<LumpedMassModal, SolveError> {
    let mass = mass(lm)?;
    let ns = stride(lm);
    let n = lm.stories.len();
    let nd = n * ns;
    if nd == 0 || n_modes == 0 {
        return Ok(LumpedMassModal::default());
    }
    let (_, k) = restoring(lm, &mut axes(lm)?, &vec![0.0; nd], false)?;
    eigen_from_matrices(lm, n_modes, &mass, &k).map(|(m, _)| m)
}

fn eigen_from_matrices(
    lm: &LumpedMassModel,
    n_modes: usize,
    mass: &[f64],
    k: &[f64],
) -> Result<(LumpedMassModal, Vec<f64>), SolveError> {
    let ns = stride(lm);
    let n = lm.stories.len();
    let nd = n * ns;
    let m = faer::Mat::from_fn(nd, nd, |i, j| mass[i * nd + j]);
    let me = m
        .self_adjoint_eigen(Side::Lower)
        .map_err(|e| SolveError::NonConvergence(format!("曲げせん断質量行列: {e:?}")))?;
    if (0..nd).any(|i| !me.S()[i].is_finite() || me.S()[i] <= 0.0) {
        return Err(invalid("曲げせん断質量行列が正定値ではありません"));
    }
    let t = faer::Mat::from_fn(nd, nd, |i, j| me.U()[(i, j)] / me.S()[j].sqrt());
    let km = faer::Mat::from_fn(nd, nd, |i, j| k[i * nd + j]);
    let a = t.transpose() * km * &t;
    let eig = a
        .self_adjoint_eigen(Side::Lower)
        .map_err(|e| SolveError::NonConvergence(format!("曲げせん断固有値: {e:?}")))?;
    let modes = &t * eig.U();
    let mut result = LumpedMassModal::default();
    let planar_axis = [lm.dir.horizontal_index()];
    let directions: &[usize] = if ns == 2 { &planar_axis } else { &[0, 1] };
    for j in 0..n_modes.min(nd) {
        let w2 = eig.S()[j];
        let period = super::super::period_s(w2)
            .ok_or_else(|| invalid(format!("曲げせん断の第 {} 固有値が不正です: {}", j + 1, w2)))?;
        let scale = if ns == 2 {
            modes[((n - 1) * ns, j)]
        } else {
            modes[((n - 1) * ns, j)].hypot(modes[((n - 1) * ns + 1, j)])
        };
        let scale = if scale.abs() > 1e-30 {
            scale
        } else {
            (0..nd).map(|i| modes[(i, j)].abs()).fold(0.0, f64::max)
        };
        let phi: Vec<_> = (0..nd).map(|i| modes[(i, j)] / scale).collect();
        super::eigen::record_participation(
            &mut result.participation,
            directions,
            ns,
            &phi,
            &mul(mass, &phi),
            lm.total_mass_t(),
        )?;
        let mut xyz = vec![[0.0; 3]; n];
        let mut rotations = vec![[0.0; 2]; n];
        let mut shape = vec![0.0; n];
        for i in 0..n {
            if ns == 2 {
                let axis = lm.dir.horizontal_index();
                xyz[i][axis] = phi[i * ns];
                rotations[i][1 - axis] = phi[i * ns + 1] * if axis == 1 { -1.0 } else { 1.0 };
                shape[i] = xyz[i][axis];
            } else {
                for c in 0..3 {
                    xyz[i][c] = phi[i * ns + c];
                }
                rotations[i] = [phi[i * ns + 3], phi[i * ns + 4]];
                shape[i] = xyz[i][0].hypot(xyz[i][1]);
            }
        }
        result.omega2.push(w2);
        result.period.push(period);
        result.shapes.push(shape);
        result.shapes_xyz.push(xyz);
        result.bending_rotations.push(rotations);
    }
    let mode = (0..nd).map(|i| modes[(i, 0)]).collect();
    Ok((result, mode))
}

/// 曲げせん断型の時刻歴（平均加速度法）。地動加速度 [mm/s²]、dt `[s]`。不正入力・未収束はエラー。
pub fn bending_shear_time_history(
    lm: &LumpedMassModel,
    accel: &[f64],
    dt: f64,
    damping: impl Into<StiffnessDamping>,
) -> Result<StickResponse, SolveError> {
    if lm.model_type != super::model::LumpedMassType::EquivalentBendingShear {
        return Err(invalid(
            "曲げせん断時刻歴には曲げせん断型の質点系を指定してください",
        ));
    }
    super::lumped_mass_response_with_modes(lm, 1, accel, dt, NewmarkMethod::Average, damping)
        .map(|(_, response)| response)
}

pub(super) fn response_with_modes(
    lm: &LumpedMassModel,
    n_modes: usize,
    accel: &[f64],
    dt: f64,
    method: NewmarkMethod,
    damping: StiffnessDamping,
) -> Result<(LumpedMassModal, StickResponse), SolveError> {
    if lm.dim == StickDim::Planar {
        response_banded::<4>(lm, n_modes, accel, dt, method, damping)
    } else {
        response_banded::<10>(lm, n_modes, accel, dt, method, damping)
    }
}

fn response_banded<const W: usize>(
    lm: &LumpedMassModel,
    n_modes: usize,
    accel: &[f64],
    dt: f64,
    method: NewmarkMethod,
    damping: StiffnessDamping,
) -> Result<(LumpedMassModal, StickResponse), SolveError> {
    let mass = mass(lm)?;
    let ns = stride(lm);
    let n = lm.stories.len();
    let nd = n * ns;
    if nd == 0
        || accel.is_empty()
        || accel.iter().any(|x| !x.is_finite())
        || !dt.is_finite()
        || dt <= 0.0
    {
        return Err(invalid(
            "曲げせん断時刻歴の質点数・加速度・時間刻みが不正です",
        ));
    }
    let mut ax = axes(lm)?;
    let (_, ki) = restoring(lm, &mut ax, &vec![0.0; nd], false)?;
    let (modal, mode) = eigen_from_matrices(lm, n_modes, &mass, &ki)?;
    let omega1 = modal.omega2[0].sqrt();
    let newmark = NewmarkCoeffs::new(&method.config(), dt);
    let mut influence = vec![0.0; nd];
    for i in 0..n {
        influence[i * ns
            + if ns == 5 && lm.dir == SeismicDir::Y {
                1
            } else {
                0
            }] = 1.0;
    }
    let mg = mul(&mass, &influence);
    let mut u = vec![0.0; nd];
    let mut v = u.clone();
    let mut a: Vec<_> = influence.iter().map(|r| -r * accel[0]).collect();
    let mut out = StickResponse::with_initial_frame(lm, accel.len(), &modal, damping.h);
    let mut work = super::energy::Work::new(mg.iter().map(|m| -m * accel[0]).collect());
    out.bending_rotations.push(vec![[0.0; 2]; n]);
    let mut shear_drift = StickDirPeaks::zeros(n);
    let mut peak_scale = 0.0_f64;
    let mut linear = if lm.nonlinear {
        None
    } else {
        Some(super::linear::Linear::<W>::new(
            nd,
            |i, j| mass[i * nd + j],
            |i, j| ki[i * nd + j],
            dt,
            method,
            damping.h,
            omega1,
        )?)
    };
    let mut p = vec![0.; nd];
    for (step, &ag) in accel.iter().enumerate().skip(1) {
        for (p, m) in p.iter_mut().zip(&mg) {
            *p = -m * ag;
        }
        if let Some(solver) = &mut linear {
            solver.advance(
                [&mut u, &mut v, &mut a],
                &p,
                step,
                &mut peak_scale,
                &mut work,
                &mut out,
            )?;
            for x in &mut ax {
                x.shear = x.elastic_n_per_mm * dot(&x.b, &u);
                x.deformation = x.shear / x.sk.k1;
            }
        } else {
            let mut trial = u.clone();
            let mut converged = false;
            let mut gap: Option<GapCheck> = None;
            let mut iterations = STICK_NEWTON.iters();
            let mut detected = false;
            while iterations.next().is_some() || gap.is_some() {
                let (f, kt) = match restoring(lm, &mut ax, &trial, lm.nonlinear) {
                    Ok(state) => state,
                    Err(_) if gap.is_some() => break,
                    Err(error) => return Err(error),
                };
                let (at, vt) = newmark.update_kinematics(&u, &v, &a, &trial);
                let ma = mul(&mass, &at);
                let (k_damp, cc) =
                    damping.resolve(omega1, &ki, &kt, |k| super::modal_stiffness(k, &mode));
                let mut k_damp = std::borrow::Cow::Borrowed(k_damp.as_slice());
                if !damping.basis.is_initial() {
                    for axis in &ax {
                        if let Some(delta) = axis.damping_delta_n_per_mm {
                            add_outer(k_damp.to_mut(), nd, &axis.b, delta);
                        }
                    }
                }
                let cv: Vec<_> = mul(&k_damp, &vt).into_iter().map(|x| cc * x).collect();
                let r = super::dynamic_residual(&p, &ma, &cv, &f);
                if let Some(check) = &mut gap {
                    if let Some(found) = check.observe(&mut trial, &r, &cv) {
                        detected = found;
                        break;
                    }
                    continue;
                }
                let (balanced, tolerance) =
                    super::check_residual(&r, &p, &ma, &cv, &mut peak_scale, step, dt)?;
                if balanced {
                    let kinetic_n_mm = 0.5
                        * mul(&mass, &vt)
                            .iter()
                            .zip(&vt)
                            .map(|(mv, v)| mv * v)
                            .sum::<f64>();
                    work.record(
                        &mut out,
                        super::energy::Step {
                            previous: &u,
                            displacement: &trial,
                            input: &p,
                            damping: &cv,
                            restoring: &f,
                            kinetic_n_mm,
                        },
                        ax.iter().filter(|_| lm.nonlinear).map(|x| &x.spring),
                    )?;
                    converged = true;
                    break;
                }
                let ke: Vec<_> = (0..nd * nd)
                    .map(|i| kt[i] + newmark.c1 * mass[i] + newmark.c2 * cc * k_damp[i])
                    .collect();
                let du = solve(&ke, &r)?;
                if iterations.is_empty() && !damping.basis.is_initial() {
                    gap = GapCheck::new(&trial, &du, &r, &cv, tolerance);
                }
                for i in 0..nd {
                    trial[i] += du[i];
                }
            }
            if !converged {
                return Err(SolveError::NonConvergence(format!(
                    "曲げせん断時刻歴 step {step}・t={} s の釣合いが未収束です。{}",
                    step as f64 * dt,
                    if detected {
                        crate::dynamic::timehistory::gap::GAP_MESSAGE
                    } else {
                        ""
                    }
                )));
            }
            (a, v) = newmark.update_kinematics(&u, &v, &a, &trial);
            u = trial;
            for x in &mut ax {
                x.spring.commit();
            }
        }
        let mut frame = vec![[0.0; 3]; n];
        let mut rot = vec![[0.0; 2]; n];
        for i in 0..n {
            let (dx, dy, qx, qy, sx, sy) = if ns == 2 {
                let d = u[i * ns] - if i > 0 { u[(i - 1) * ns] } else { 0.0 };
                let x = &ax[i];
                let axis = lm.dir.horizontal_index();
                frame[i][axis] = u[i * ns];
                rot[i][1 - axis] = u[i * ns + 1] * if axis == 1 { -1.0 } else { 1.0 };
                if axis == 0 {
                    (d, 0.0, x.shear, 0.0, x.deformation, 0.0)
                } else {
                    (0.0, d, 0.0, x.shear, 0.0, x.deformation)
                }
            } else {
                frame[i].copy_from_slice(&u[i * ns..i * ns + 3]);
                rot[i] = [u[i * ns + 3], u[i * ns + 4]];
                let dx = super::spatial::rigidity_translation(&u, &lm.spatial, i, 0, ns);
                let dy = super::spatial::rigidity_translation(&u, &lm.spatial, i, 1, ns);
                (
                    dx,
                    dy,
                    ax[i * 2].shear,
                    ax[i * 2 + 1].shear,
                    ax[i * 2].deformation,
                    ax[i * 2 + 1].deformation,
                )
            };
            out.record_story_peaks(i, [dx, dy], [qx, qy]);
            shear_drift.accumulate(i, sx, sy);
        }
        out.record_frame(lm, step as f64 * dt, frame, &v, &a, ag)?;
        out.bending_rotations.push(rot);
    }
    let mut dyx = vec![f64::INFINITY; n];
    let mut dyy = dyx.clone();
    for i in 0..n {
        if ns == 5 {
            dyx[i] = ax[i * 2].sk.d2;
            dyy[i] = ax[i * 2 + 1].sk.d2;
        } else if lm.dir == SeismicDir::X {
            dyx[i] = ax[i].sk.d2;
        } else {
            dyy[i] = ax[i].sk.d2;
        }
    }
    out.set_ductility(dir_ductility(&shear_drift, &dyx, &dyy));
    if !lm.identifications.is_empty() {
        let mut total_x = vec![f64::INFINITY; n];
        let mut total_y = total_x.clone();
        for fit in &lm.identifications {
            let i = lm
                .stories
                .iter()
                .position(|s| s.story == fit.story)
                .ok_or_else(|| SolveError::InvalidInput("同定結果の層が一致しません".into()))?;
            let dy = fit.fit.skeleton.d2 + fit.bending_yield_drift;
            if !dy.is_finite() || dy <= 0.0 {
                return Err(SolveError::InvalidInput(
                    "全層間変位基準の等価降伏変位が非正です".into(),
                ));
            }
            match fit.dir {
                SeismicDir::X => total_x[i] = dy,
                SeismicDir::Y => total_y[i] = dy,
            }
        }
        let total = dir_ductility(&out.drift_dir, &total_x, &total_y);
        out.story_total_ductility = Some(total.story_max());
        out.total_ductility_dir = Some(total);
    }

    Ok((modal, out))
}
#[cfg(test)]
mod tests {
    use super::*;
    use crate::dynamic::lumped_mass::{LumpedMassType, StoryBending, StorySpatial, StoryStick};
    use sepika_core::ids::StoryId;

    fn model(spatial: bool) -> LumpedMassModel {
        let mut lm = LumpedMassModel::from_stories(
            LumpedMassType::EquivalentBendingShear,
            vec![StoryStick {
                story: StoryId(0),
                mass: 2.0,
                height: 2.0,
                skeleton: StoryTrilinear::elastic(3.0),
            }],
        );
        lm.nonlinear = false;
        lm.bending = vec![StoryBending {
            ei_x: 16.0,
            ei_y: 8.0,
            inertia: [5.0, 4.0, 1.0],
        }];
        if spatial {
            lm.dim = StickDim::Spatial;
            lm.spatial = vec![StorySpatial {
                j: 9.0,
                mass_xy: [0.0; 2],
                rigidity_xy: [0.0; 2],
                k1_x: 3.0,
                k1_y: 6.0,
                kr: 7.0,
                skeleton_x: StoryTrilinear::elastic(3.0),
                skeleton_y: StoryTrilinear::elastic(6.0),
            }];
        }
        lm
    }
    fn near(a: f64, b: f64) {
        assert!((a - b).abs() < 1e-9 * b.abs().max(1.0), "{a} != {b}");
    }

    #[test]
    fn 線形専用解と弾性域の反復解が多層の両方向で一致する() {
        use crate::dynamic::damping::StiffnessKind;
        for spatial in [false, true] {
            for kind in [
                LumpedMassType::EquivalentShear,
                LumpedMassType::EquivalentBendingShear,
            ] {
                let mut lm = model(spatial);
                lm.model_type = kind;
                lm.stories.push(StoryStick {
                    story: StoryId(1),
                    mass: 1.5,
                    ..lm.stories[0]
                });
                lm.bending.push(lm.bending[0]);
                if spatial {
                    lm.spatial.push(StorySpatial {
                        mass_xy: [0.1, -0.2],
                        rigidity_xy: [-0.1, 0.3],
                        ..lm.spatial[0]
                    });
                }
                for dir in [SeismicDir::X, SeismicDir::Y] {
                    lm.dir = dir;
                    for method in [NewmarkMethod::Average, NewmarkMethod::Linear] {
                        let run = |lm: &LumpedMassModel| {
                            super::super::lumped_mass_response_with_modes(
                                lm,
                                2,
                                &[1., -4., 2., -5., 3., 0.],
                                0.1,
                                method,
                                StiffnessDamping {
                                    h: 0.03,
                                    basis: StiffnessKind::TangentConstantH,
                                },
                            )
                            .unwrap()
                            .1
                        };
                        lm.nonlinear = false;
                        let direct = run(&lm);
                        lm.nonlinear = true;
                        let iterative = run(&lm);
                        assert_eq!(direct.time, iterative.time);
                        assert_eq!(direct.energy.len(), 6);
                        assert_eq!(iterative.energy.len(), 6);
                        for (a, b) in direct.energy.iter().zip(&iterative.energy) {
                            near(a.kinetic_n_mm, b.kinetic_n_mm);
                            near(a.damping_n_mm, b.damping_n_mm);
                            near(a.restoring_n_mm, b.restoring_n_mm);
                        }
                        for (a, b) in direct
                            .directional
                            .iter()
                            .flatten()
                            .zip(iterative.directional.iter().flatten())
                        {
                            for (x, y) in a.samples.iter().zip(&b.samples) {
                                near(x.drift_mm, y.drift_mm);
                                near(x.absolute_accel_mm_s2, y.absolute_accel_mm_s2);
                                near(x.inertia_shear_n, y.inertia_shear_n);
                                near(x.restoring_shear_n, y.restoring_shear_n);
                            }
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn 線形加速度法で平面と立体の曲げせん断型の並進と回転を解く() {
        // 初回の有効剛性 [14.4, -2.4; -2.4, 30.4] と外力 [270, 0]。
        for spatial in [false, true] {
            let mut lm = model(spatial);
            lm.bending[0].inertia[2] = 0.;
            let (_, r) = super::super::lumped_mass_response_with_modes(
                &lm,
                1,
                &[0., -135.],
                1.,
                NewmarkMethod::Linear,
                0.,
            )
            .unwrap();
            near(r.roof_disp[1], 19.);
            near(r.bending_rotations[1][0][1], 1.5);
            // 質量 2、回転慣性 4、速度 57、回転速度 4.5。内力は [42,−36]。
            let energy = r.energy[1];
            near(energy.input_n_mm, 2565.);
            near(energy.kinetic_n_mm, 3289.5);
            near(energy.elastic_n_mm.unwrap(), 372.);
            near(energy.hysteretic_n_mm().unwrap(), 0.);
            near(energy.residual_n_mm(), -1096.5);
            let x = &r.directional[0][0];
            near(x.samples[1].velocity_mm_s, 57.);
            near(x.samples[1].absolute_accel_mm_s2, -21.);
            near(x.inertia_shear_n.magnitude, 42.);
            near(x.restoring_shear_n.magnitude, 42.);
            near(x.overturning_n_mm.magnitude, 84.);
            near(x.drift_angle_rad.magnitude, 9.5);
            if spatial {
                near(r.directional[1][0].absolute_accel_mm_s2.magnitude, 0.);
            }
        }
    }

    #[test]
    fn 曲げせん断型は降伏境界の残差の飛びを時刻とともに報告する() {
        let sk = StoryTrilinear {
            k1: 3.,
            d1: 1.,
            q1: 3.,
            d2: 2.,
            q2: 4.,
            d3: 3.,
            q3: 4.1,
        };
        for spatial in [false, true] {
            let mut lm = model(spatial);
            lm.nonlinear = true;
            lm.stories[0].skeleton = sk;
            lm.bending[0].inertia[2] = 0.;
            if spatial {
                lm.spatial[0].skeleton_x = sk;
            }
            // 2秒の降伏境界 u-θ=7/3 で、回転を消去した加速度は 17.916 と 17.525 mm/s²。
            let error = bending_shear_time_history(
                &lm,
                &[0., -10.207805029048625, 17.7],
                1.,
                StiffnessDamping {
                    h: 0.1,
                    basis: crate::dynamic::damping::StiffnessKind::Tangent,
                },
            )
            .unwrap_err()
            .to_string();
            assert!(
                error.contains("減衰力が不連続") && error.contains("t=2 s"),
                "{error}"
            );
        }
    }

    #[test]
    fn 曲げせん断型のひび割れ後の減衰に曲げ回転を含める() {
        use crate::dynamic::damping::StiffnessKind::*;
        let sk = StoryTrilinear {
            k1: 3.,
            d1: 1.,
            q1: 3.,
            d2: 9.,
            q2: 9.,
            d3: 19.,
            q3: 10.,
        };
        for spatial in [false, true] {
            let mut lm = model(spatial);
            lm.nonlinear = true;
            lm.stories[0].skeleton = sk;
            if spatial {
                lm.spatial[0].skeleton_x = sk;
                lm.bending[0].inertia[2] = 0.;
            }
            // 並進と回転の 2 自由度。せん断力 Q=(12(u-θ)+36)/17 と曲げモーメント 4θ-Q の釣合い。
            for (basis, u, theta) in [
                (Initial, 2.37106427833399, 0.238450743652409),
                (Tangent, 2.478646495884137, 0.197662696647137),
                (TangentConstantH, 2.47318855420708, 0.198573898889706),
            ] {
                let r = bending_shear_time_history(
                    &lm,
                    &[0., -12.],
                    1.,
                    StiffnessDamping { h: 0.05, basis },
                )
                .unwrap();
                near(r.roof_disp[1], u);
                near(r.bending_rotations[1][0][1], theta);
                // せん断ばねは (−1,−3) へ除荷。直列曲げ剛性 12 と回転剛性 4 は弾性。
                let q = (12. * (u - theta) + 36.) / 17.;
                let s = u - theta - q / 12.;
                let e = r.energy[1];
                near(
                    e.elastic_n_mm.unwrap(),
                    q * q * (s + 1.) / (2. * (q + 3.)) + q * q / 24. + 2. * theta * theta,
                );
                near(e.kinetic_n_mm, 4. * u * u + 8. * theta * theta);
                near(e.residual_n_mm(), 0.);
            }
        }
    }

    #[test]
    fn 水平な第三勾配で並進の減衰をゼロにし曲げ回転の減衰を維持する() {
        use crate::dynamic::damping::StiffnessKind::*;
        let sk = StoryTrilinear {
            k1: 3.,
            d1: 1.,
            q1: 3.,
            d2: 9.,
            q2: 9.,
            d3: 19.,
            q3: 9.,
        };
        for spatial in [false, true] {
            let mut lm = model(spatial);
            lm.nonlinear = true;
            lm.stories[0].skeleton = sk;
            if spatial {
                lm.spatial[0].skeleton_x = sk;
                lm.bending[0].inertia[2] = 0.;
            }
            // せん断力 9 N、回転剛性 4 N·mm/rad、減衰用並進剛性 0 N/mm の 2 自由度の釣合い。
            for (basis, u_mm, theta_rad) in [
                (Tangent, 18.875, 0.4265254418978846),
                (TangentConstantH, 18.875, 0.42275695300298927),
            ] {
                let r = bending_shear_time_history(
                    &lm,
                    &[0., -80.],
                    1.,
                    StiffnessDamping { h: 0.05, basis },
                )
                .unwrap();
                assert_eq!(r.non_converged_steps, 0);
                near(r.roof_disp[1], u_mm);
                near(r.bending_rotations[1][0][1], theta_rad);
            }
        }
    }

    #[test]
    fn different_floor_centers_preserve_rigid_rotation_and_bending_shear_static_drift() {
        let mut lm = model(true);
        lm.stories.push(lm.stories[0]);
        lm.bending.push(lm.bending[0]);
        lm.spatial.push(lm.spatial[0]);
        for i in 0..2 {
            lm.stories[i].height = 3000.0;
            lm.bending[i].ei_y = 1e12;
            lm.bending[i].ei_x = 1e12;
            lm.spatial[i].mass_xy = [0.0, 1000.0 * i as f64];
            lm.spatial[i].rigidity_xy = [0.0, 500.0];
            lm.spatial[i].kr = 1e6;
            lm.spatial[i].skeleton_x = StoryTrilinear::elastic(100.0 * (i + 1) as f64);
        }
        let mut ax = axes(&lm).unwrap();
        let rigid = [0.0, 0.0, 0.001, 0.0, 0.0, -1.0, 0.0, 0.001, 0.0, 0.0];
        near(dot(&ax[2].b, &rigid), 0.0);
        let (_, k) = restoring(&lm, &mut ax, &[0.0; 10], false).unwrap();
        let u = solve(
            &k,
            &[
                100.0, 0.0, -50000.0, 0.0, 0.0, 100.0, 0.0, 50000.0, 0.0, 0.0,
            ],
        )
        .unwrap();
        let bending = bending_drifts(&[3000.0; 2], &[1e12; 2], &[200.0, 100.0]).unwrap();
        near(u[0] - 500.0 * u[2], 2.0 + bending[0]);
        near(
            (u[5] + 500.0 * u[7]) - (u[0] - 500.0 * u[2]),
            0.5 + bending[1],
        );
        near(u[2], 0.0);
        near(u[7], 0.0);
        for i in 0..2 {
            lm.spatial[i].j = 1e8;
            lm.bending[i].inertia = [5e7, 5e7, 0.0];
        }
        let accel: Vec<_> = (0..200).map(|i| 500.0 * (i as f64 * 0.03).sin()).collect();
        let response = bending_shear_time_history(&lm, &accel, 0.002, 0.02).unwrap();
        assert_eq!(response.non_converged_steps, 0);
        let peak = response
            .floor_disp
            .iter()
            .map(|floor| {
                ((floor[1][0] + 500.0 * floor[1][2]) - (floor[0][0] - 500.0 * floor[0][2])).abs()
            })
            .fold(0.0, f64::max);
        assert!(peak > 1e-6);
        near(response.drift_dir.x[1], peak);
    }

    #[test]
    fn time_history_entries_reject_wrong_model_and_keep_invalid_input_reason() {
        for spatial in [false, true] {
            let mut lm = model(spatial);
            let error =
                crate::dynamic::lumped_mass::lumped_mass_time_history(&lm, &[0., 1.], 0.01, 0.02)
                    .unwrap_err()
                    .to_string();
            assert!(error.contains("せん断型時刻歴"), "{error}");
            lm.model_type = LumpedMassType::EquivalentShear;
            let error = bending_shear_time_history(&lm, &[0., 1.], 0.01, 0.02)
                .unwrap_err()
                .to_string();
            assert!(error.contains("曲げせん断型"), "{error}");
            lm.model_type = LumpedMassType::EquivalentBendingShear;
            lm.stories[0].mass = f64::NAN;
            let error = bending_shear_time_history(&lm, &[0., 1.], 0.01, 0.02)
                .unwrap_err()
                .to_string();
            assert!(error.contains("質量"), "{error}");
            lm.stories[0].mass = 2.;
            lm.bending.clear();
            let error = bending_shear_time_history(&lm, &[0., 1.], 0.01, 0.02)
                .unwrap_err()
                .to_string();
            assert!(error.contains("不足"), "{error}");
        }
        assert!(serde_json::from_str::<LumpedMassType>(r#""BendingShearSeparated""#).is_err());
    }

    #[test]
    fn element_matches_four_by_four_and_fixed_base_cantilever() {
        let k = bending_shear_element(2.0, 8.0, 3.0).unwrap();
        let expected = [
            [2.4, 2.4, -2.4, 2.4],
            [2.4, 6.4, -2.4, -1.6],
            [-2.4, -2.4, 2.4, -2.4],
            [2.4, -1.6, -2.4, 6.4],
        ];
        for i in 0..4 {
            for j in 0..4 {
                near(k[i][j], expected[i][j]);
            }
        }
        let lm = model(false);
        let (_, k) = restoring(&lm, &mut axes(&lm).unwrap(), &[0.0; 2], false).unwrap();
        let u = solve(&k, &[6.0, 0.0]).unwrap();
        near(u[0], 4.0);
        near(u[1], 1.5);
        near(bending_drifts(&[2.0], &[8.0], &[6.0]).unwrap()[0], 2.0);
        near(u[0] - 2.0, 6.0 / 3.0);
    }

    #[test]
    fn infinite_bending_stiffness_converges_to_shear_displacement() {
        let mut lm = model(false);
        lm.bending[0].ei_y = 8e10;
        let (_, k) = restoring(&lm, &mut axes(&lm).unwrap(), &[0.0; 2], false).unwrap();
        let u = solve(&k, &[6.0, 0.0]).unwrap();
        near(u[0], 2.0);
        assert!(u[1].abs() < 1e-9);
    }

    #[test]
    fn two_layer_bending_integrates_linear_moment_exactly() {
        let d = bending_drifts(&[2.0, 3.0], &[8.0, 12.0], &[7.0, 3.0]).unwrap();
        // 下層 M=[23,9]、上層 M=[9,0]、下層上端回転4 rad。
        near(d[0], 55.0 / 12.0);
        near(d[1], 14.25);
        assert!(bending_drifts(&[2.0], &[0.0], &[1.0]).is_err());
    }

    #[test]
    fn planar_mass_and_eigenvalues_match_independent_two_by_two_problem() {
        let lm = model(false);
        assert_eq!(mass(&lm).unwrap(), vec![2.0, 0.0, 0.0, 4.0]);
        let modal = eigen(&lm, 9).unwrap();
        assert_eq!(modal.period.len(), 2);
        near(modal.omega2[0], (2.8 - 3.04_f64.sqrt()) / 2.0);
        near(modal.omega2[1], (2.8 + 3.04_f64.sqrt()) / 2.0);
        near(modal.participation[0][1].cumulative_mass_ratio, 1.);
        assert!(modal.participation[0][0].effective_mass_t < 2.);
        assert!(modal.participation[1].is_empty());
        let (_, k) = restoring(&lm, &mut axes(&lm).unwrap(), &[0.0; 2], false).unwrap();
        for i in 0..2 {
            let u = modal.shapes[i][0];
            let r = modal.bending_rotations[i][0][1];
            near(u, 1.0);
            near(k[0] * u + k[1] * r, modal.omega2[i] * 2.0 * u);
            near(k[2] * u + k[3] * r, modal.omega2[i] * 4.0 * r);
        }
    }

    #[test]
    fn spatial_inertia_includes_product_and_y_rotation_sign() {
        let lm = model(true);
        let m = mass(&lm).unwrap();
        assert_eq!(m[3 * 5 + 3], 5.0);
        assert_eq!(m[4 * 5 + 4], 4.0);
        assert_eq!(m[3 * 5 + 4], -1.0);
        assert_eq!(m[2 * 5 + 2], 9.0);
        let (_, k) = restoring(&lm, &mut axes(&lm).unwrap(), &[0.0; 5], false).unwrap();
        for i in 0..5 {
            for j in 0..5 {
                near(k[i * 5 + j], k[j * 5 + i]);
            }
        }
        let u = solve(&k, &[6.0, 6.0, 0.0, 0.0, 0.0]).unwrap();
        near(u[0], 4.0);
        near(u[1], 2.0);
        near(u[3], -0.75);
        near(u[4], 1.5);
        let modes = eigen(&lm, 5).unwrap();
        assert_eq!(modes.period.len(), 5);
        for axis in 0..2 {
            near(modes.participation[axis][4].cumulative_mass_ratio, 1.);
            for c in 0..2 {
                let sum: f64 = (0..5).map(|j| modes.stimulus(axis, j, 0).unwrap()[c]).sum();
                near(sum, if axis == c { 1. } else { 0. });
            }
        }
        for j in 0..5 {
            let v = modes.shapes_xyz[j][0];
            let r = modes.bending_rotations[j][0];
            let x = [v[0], v[1], v[2], r[0], r[1]];
            let kx = mul(&k, &x);
            let mx = mul(&m, &x);
            for c in 0..5 {
                near(kx[c], modes.omega2[j] * mx[c]);
            }
        }
    }

    #[test]
    fn 微小な曲げ変位でも直列ばねの力が釣り合う() {
        let mut lm = model(false);
        lm.nonlinear = true;
        lm.bending[0].ei_y = 2.0e12;
        let mut ax = axes(&lm).unwrap();
        let (f, _) = restoring(&lm, &mut ax, &[1.0, 0.0], true).unwrap();
        // せん断剛性 3 N/mm と曲げ剛性 3×10¹² N/mm の直列ばね。
        assert!((f[0] - 2.999_999_999_997).abs() < 1.0e-12);
    }

    #[test]
    fn internal_nonlinear_spring_equilibrium_and_commit_share_state() {
        let mut lm = model(false);
        lm.nonlinear = true;
        lm.stories[0].skeleton = StoryTrilinear {
            k1: 3.0,
            d1: 1.0,
            q1: 3.0,
            d2: 3.0,
            q2: 6.0,
            d3: 6.0,
            q3: 7.5,
        };
        let mut ax = axes(&lm).unwrap();
        let mut reference = story_spring(&lm.stories[0].skeleton);
        for s in [0.5, 2.0, 4.0, 1.0, -2.0, -4.0, 0.0, 3.0] {
            let (q, _) = reference.trial(s);
            let d = s + q / 12.0;
            let (f, k) = restoring(&lm, &mut ax, &[d, 0.0], true).unwrap();
            near(ax[0].deformation, s);
            near(ax[0].shear, q);
            near(f[0], q);
            assert!(k.iter().all(|v| v.is_finite()));
            ax[0].spring.commit();
            reference.commit();
        }
    }

    #[test]
    fn zero_ground_motion_and_nonlinear_response_keep_bending_histories() {
        for spatial in [false, true] {
            let mut lm = model(spatial);
            lm.nonlinear = true;
            let sk = StoryTrilinear {
                k1: 3.0,
                d1: 0.01,
                q1: 0.03,
                d2: 0.03,
                q2: 0.06,
                d3: 0.06,
                q3: 0.075,
            };
            lm.stories[0].skeleton = sk;
            if spatial {
                lm.spatial[0].skeleton_x = sk;
                lm.spatial[0].skeleton_y = sk;
            }
            let zero = bending_shear_time_history(&lm, &[0.0; 10], 0.01, 0.02).unwrap();
            assert!(zero.roof_disp.iter().all(|v| *v == 0.0));
            let wave: Vec<_> = (0..500).map(|i| (i as f64 * 0.03).sin() * 2.0).collect();
            let r = bending_shear_time_history(&lm, &wave, 0.01, 0.02).unwrap();
            assert_eq!(r.time.len(), wave.len());
            assert_eq!(r.bending_rotations.len(), wave.len());
            assert!(r.story_peak_drift[0] > 0.0);
            assert!(r.story_ductility[0] > 1.0);
            assert_eq!(r.non_converged_steps, 0);
        }
    }

    #[test]
    fn invalid_mass_inertia_and_stiffness_are_rejected() {
        let mut lm = model(true);
        lm.bending[0].inertia[2] = 10.0;
        assert!(eigen(&lm, 1).is_err());
        lm = model(false);
        lm.bending[0].inertia[1] = 0.0;
        assert!(eigen(&lm, 1).is_err());
        lm = model(false);
        lm.stories[0].skeleton.k1 = -1.0;
        assert!(eigen(&lm, 1).is_err());
    }
    #[test]
    fn explicitly_specified_coincident_corner_preserves_hysteresis() {
        let sk = StoryTrilinear {
            k1: 50.0,
            d1: 2.0,
            q1: 100.0,
            d2: 2.0,
            q2: 100.0,
            d3: 3.0,
            q3: 105.0,
        };
        assert!(sk.is_valid_spring());
        let mut lm = model(false);
        lm.nonlinear = true;
        lm.stories[0].skeleton = sk;
        let mut axis = axes(&lm).unwrap();
        for s in [0.5_f64, 1.5, 2.0, 2.5, 3.0] {
            let q = 50.0 * s.min(2.0) + 5.0 * (s - 2.0).max(0.0);
            let (f, _) = restoring(&lm, &mut axis, &[s + q / 12.0, 0.0], true).unwrap();
            near(axis[0].deformation, s);
            near(f[0], q);
            axis[0].spring.commit();
        }
        assert_eq!(lm.stories[0].skeleton, sk);
        assert!(eigen(&lm, 2).is_ok());
        assert!(bending_shear_time_history(&lm, &[0.0, 100.0, -100.0, 0.0], 0.1, 0.02).is_ok());
    }

    #[test]
    fn coincident_corners_accept_only_roundoff_equal_force_without_unit_scale_bias() {
        let sk = StoryTrilinear {
            k1: 50.0,
            d1: 2.0,
            q1: 100.0,
            d2: 2.0,
            q2: 100.0 - f64::EPSILON * 100.0,
            d3: 3.0,
            q3: 105.0,
        };
        for force_scale in [1e-9, 1.0, 1e9] {
            for length_scale in [1e-6, 1.0, 1e6] {
                let mut scaled = sk;
                scaled.k1 *= force_scale / length_scale;
                scaled.d1 *= length_scale;
                scaled.d2 *= length_scale;
                scaled.d3 *= length_scale;
                scaled.q1 *= force_scale;
                scaled.q2 *= force_scale;
                scaled.q3 *= force_scale;
                assert!(scaled.is_valid_spring());
                scaled.q2 = scaled.q1 * 0.99;
                assert!(!scaled.is_valid_spring());
                let mut lm = model(false);
                lm.nonlinear = true;
                lm.stories[0].skeleton = scaled;
                assert!(eigen(&lm, 1).is_err());
            }
        }
        let mut bad = sk;
        bad.k1 = -50.0;
        assert!(!bad.is_valid_spring());
        bad = sk;
        bad.k1 = 40.0;
        assert!(!bad.is_valid_spring());
        bad = sk;
        bad.d2 = 1.0;
        assert!(!bad.is_valid_spring());
        bad = sk;
        bad.d2 = 2.5;
        bad.q2 = 90.0;
        assert!(!bad.is_valid_spring());
        bad = sk;
        bad.q2 = f64::NAN;
        assert!(!bad.is_valid_spring());
        bad = sk;
        bad.d1 = f64::MIN_POSITIVE;
        bad.q1 = f64::MAX;
        assert!(!bad.is_valid_spring());
        bad = sk;
        bad.d3 = bad.d2;
        bad.q3 = bad.q2;
        assert!(bad.is_valid_spring());
    }
}
