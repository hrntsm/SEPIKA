//! 線形時刻歴応答解析（Newmark-β 法、基盤一様加振）。
//!
//! - [`linear_time_history_analysis`] — 線形時刻歴応答解析

use super::common::{
    accel_dir_at, accel_xy_at, empty_response, reduced_vec_from, resolve_dt, solve_initial_accel,
    sparse_matvec_into, GroundInfluence, NewmarkCoeffs,
};
use super::config::{GroundMotion, NewmarkCfg};
use super::history::{
    choose_record_dir_y, pick_record_node, record_history_step, total_mass, update_story_drift,
};
use super::recording::{confirmed_full_span, member_forces_linear, ThRecorder};
use super::result::{ResponseHistory, ResponseResult};
use super::CommittedMemberForcesObserver;
use crate::common::assemble::{assemble_global_k, assemble_global_m};
use crate::common::constraint::Reducer;
use crate::dynamic::damping::Damping;
use sepika_core::dof::DofMap;
use sepika_core::model::Model;
use sepika_element::behavior::{ElementBehavior, MassOption};
use sepika_element::factory::build_behavior;
use sepika_math::solver::{make_solver, SolveError, SolverBackend};
use sepika_math::sparse::sparse_matvec;

/// 線形時刻歴応答解析（Newmark-β 法、基盤一様加振）。
///
/// `initial_disp`/`initial_vel` は縮約空間（n_indep 長）の初期値。
/// 自由振動（地震波なし）の場合は `wave.accel_x` をゼロ埋めして呼ぶ。
/// `newmark.dt == 0.0` のときは `wave.dt` を採用する。
/// `record_every` は詳細記録（[`super::ThRecording`]）の間引き係数。`None` は
/// 自動決定（`super::recording::auto_record_every`）。
/// 応答または断面力に非有限値が生じると、そのステップの時刻と理由を返す。
#[allow(clippy::too_many_arguments)]
pub fn linear_time_history_analysis(
    model: &Model,
    dofmap: &DofMap,
    reducer: &Reducer,
    wave: &GroundMotion,
    newmark: &NewmarkCfg,
    damping: &Damping,
    initial_disp: &[f64],
    initial_vel: &[f64],
    record_every: Option<usize>,
) -> Result<ResponseResult, SolveError> {
    linear_time_history_with_force_observer(
        model,
        dofmap,
        reducer,
        wave,
        newmark,
        damping,
        initial_disp,
        initial_vel,
        record_every,
        None,
    )
}

/// 初期点と全区間の各確定ステップの部材応答を、詳細記録の間引き前に観測する。
#[allow(clippy::too_many_arguments)]
pub fn linear_time_history_with_force_observer(
    model: &Model,
    dofmap: &DofMap,
    reducer: &Reducer,
    wave: &GroundMotion,
    newmark: &NewmarkCfg,
    damping: &Damping,
    initial_disp: &[f64],
    initial_vel: &[f64],
    record_every: Option<usize>,
    observer: Option<&mut CommittedMemberForcesObserver<'_>>,
) -> Result<ResponseResult, SolveError> {
    model
        .validate_load_case_ids()
        .map_err(SolveError::InvalidInput)?;
    validate_wall_connection(model)?;
    crate::common::assemble::validate_global_mass_inputs(model)?;
    sepika_math::parallelism::apply_to_faer();

    let dt = resolve_dt(newmark.dt, wave)?;
    let n_indep = reducer.n_indep;
    if n_indep == 0 {
        return Ok(empty_response(model, false, false));
    }

    let mut setup = LinearSetup::build(model, dofmap, reducer, newmark, damping, dt)?;

    let u = reduced_vec_from(n_indep, initial_disp);
    let v = reduced_vec_from(n_indep, initial_vel);

    let p_red_0 = reducer.reduce_f(&setup.infl.force_at(wave, 0));

    let cv0 = sparse_matvec(&setup.c_red, &v);
    let ku0 = sparse_matvec(&setup.k_red, &u);
    let mut rhs_a0 = vec![0.0; n_indep];
    for i in 0..n_indep {
        rhs_a0[i] = p_red_0[i] - cv0[i] - ku0[i];
    }
    if rhs_a0.iter().any(|v| !v.is_finite()) {
        return Err(step_error(0, 0.0, "初期加速度の右辺に非有限値があります"));
    }
    let a = solve_initial_accel(&setup.m_red, &rhs_a0, n_indep)?;

    run_steps(
        model,
        dofmap,
        reducer,
        wave,
        dt,
        &mut setup,
        u,
        v,
        a,
        record_every,
        observer,
    )
}

/// 線形時刻歴の前処理一式。要素の弾性 behavior・質量／減衰行列（縮約空間）・
/// 地動入力の影響ベクトル・Newmark 係数・分解済みの有効剛性ソルバを持つ。
struct LinearSetup {
    /// 部材内力記録用の弾性 behavior。線形なので時刻歴を通じて不変。
    behaviors: Vec<Box<dyn ElementBehavior>>,
    m_free: faer::sparse::SparseColMat<usize, f64>,
    m_red: faer::sparse::SparseColMat<usize, f64>,
    /// 初期加速度の算定（K·u₀）で使う。
    k_red: faer::sparse::SparseColMat<usize, f64>,
    c_red: faer::sparse::SparseColMat<usize, f64>,
    infl: GroundInfluence,
    coeffs: NewmarkCoeffs,
    /// 有効剛性 K^ = K + c2·C + c1·M を分解済みのソルバ。
    solver: Box<dyn sepika_math::solver::LinearSolver>,
}

impl LinearSetup {
    fn build(
        model: &Model,
        dofmap: &DofMap,
        reducer: &Reducer,
        newmark: &NewmarkCfg,
        damping: &Damping,
        dt: f64,
    ) -> Result<Self, SolveError> {
        let m_free = assemble_global_m(model, dofmap, MassOption::Consistent)?;
        let behaviors: Vec<Box<dyn ElementBehavior>> = model
            .elements
            .iter()
            .map(|e| build_behavior(e, model))
            .collect();

        let k_free = assemble_global_k(model, dofmap);
        let m_red = reducer.reduce_k(&m_free);
        let k_red = reducer.reduce_k(&k_free);
        let c_red = damping.assemble_c(&m_red, &k_red);

        let infl = GroundInfluence::build(model, dofmap)?;
        let coeffs = NewmarkCoeffs::new(newmark, dt);

        let k_eff = sepika_math::sparse::weighted_sum_csc(
            reducer.n_indep,
            &[(1.0, &k_red), (coeffs.c2, &c_red), (coeffs.c1, &m_red)],
        );
        let mut solver = make_solver(SolverBackend::DirectSparseCholesky);
        solver.factorize(&k_eff)?;

        Ok(Self {
            behaviors,
            m_free,
            m_red,
            k_red,
            c_red,
            infl,
            coeffs,
            solver,
        })
    }
}

fn validate_wall_connection(model: &Model) -> Result<(), SolveError> {
    sepika_element::factory::ensure_wall_side_column_analysis(
        model,
        None,
        "線形時刻歴解析",
        Some(MassOption::Consistent),
    )
    .map_err(SolveError::InvalidInput)
}

fn step_error(step: u64, time_s: f64, reason: &str) -> SolveError {
    SolveError::Backend(format!(
        "線形時刻歴・step {step}・時刻 {time_s} s: {reason}"
    ))
}

#[allow(clippy::too_many_arguments)]
fn run_steps(
    model: &Model,
    dofmap: &DofMap,
    reducer: &Reducer,
    wave: &GroundMotion,
    dt: f64,
    setup: &mut LinearSetup,
    mut u: Vec<f64>,
    mut v: Vec<f64>,
    mut a: Vec<f64>,
    record_every: Option<usize>,
    observer: Option<&mut CommittedMemberForcesObserver<'_>>,
) -> Result<ResponseResult, SolveError> {
    let LinearSetup {
        behaviors,
        m_free,
        m_red,
        c_red,
        infl,
        coeffs,
        solver,
        ..
    } = setup;
    let NewmarkCoeffs {
        gamma,
        c1,
        c2,
        c3,
        c4,
        c5,
        c6,
        ..
    } = *coeffs;
    let m_r_x: &[f64] = &infl.m_r_x;
    let m_r_y: &[f64] = &infl.m_r_y;

    let n_indep = reducer.n_indep;
    let n_free = dofmap.n_active();

    let mut u_free = vec![0.0f64; n_free];
    let mut v_free = vec![0.0f64; n_free];
    let mut a_free = vec![0.0f64; n_free];
    let mut peak_disp_free = vec![0.0f64; n_free];
    let mut story_drift_angle = vec![0.0f64; model.layer_count()];

    let n_steps = wave.accel_x.len() - 1;
    let mut time = Vec::with_capacity(n_steps + 1);
    let mut ma_free = vec![0.0f64; n_free];

    let mut recorder =
        ThRecorder::new(model, dofmap, n_steps, record_every).with_force_observer(model, observer);

    let record_dir_y = choose_record_dir_y(wave);
    let dir_idx = if record_dir_y { 1 } else { 0 };
    let m_r_record = if record_dir_y { m_r_y } else { m_r_x };
    let mut history = ResponseHistory {
        node: pick_record_node(model, dofmap, dir_idx),
        record_dir_y,
        ..Default::default()
    };
    let rmr_record = total_mass(m_r_record, dofmap, model.nodes.len(), dir_idx);

    let mut p_free_buf = vec![0.0f64; n_free];
    let mut p_red_buf = vec![0.0f64; n_indep];
    let mut mw_buf = vec![0.0f64; n_indep];
    let mut cw_buf = vec![0.0f64; n_indep];
    let mut m_mw_buf = vec![0.0f64; n_indep];
    let mut c_cw_buf = vec![0.0f64; n_indep];
    let mut p_eff_buf = vec![0.0f64; n_indep];
    let mut u_next_buf = vec![0.0f64; n_indep];

    for step in 0..=n_steps as u64 {
        let time_s = step as f64 * dt;
        if !time_s.is_finite() {
            return Err(step_error(step, time_s, "時刻が非有限です"));
        }
        if step > 0 {
            infl.force_at_into(wave, step as usize, &mut p_free_buf);
            reducer.reduce_f_into(&p_free_buf, &mut p_red_buf);

            for i in 0..n_indep {
                mw_buf[i] = c1 * u[i] + c3 * v[i] + c4 * a[i];
                cw_buf[i] = c2 * u[i] + c5 * v[i] + c6 * a[i];
            }
            sparse_matvec_into(m_red, &mw_buf, &mut m_mw_buf);
            sparse_matvec_into(c_red, &cw_buf, &mut c_cw_buf);

            for i in 0..n_indep {
                p_eff_buf[i] = p_red_buf[i] + m_mw_buf[i] + c_cw_buf[i];
            }

            solver.solve_into(&p_eff_buf, &mut u_next_buf)?;

            for i in 0..n_indep {
                let a_new = c1 * (u_next_buf[i] - u[i]) - c3 * v[i] - c4 * a[i];
                let v_new = v[i] + dt * ((1.0 - gamma) * a[i] + gamma * a_new);
                v[i] = v_new;
                a[i] = a_new;
                u[i] = u_next_buf[i];
            }
        }

        if u.iter().chain(&v).chain(&a).any(|value| !value.is_finite()) {
            return Err(step_error(step, time_s, "積分応答に非有限値があります"));
        }
        reducer.expand_u_into(&u, &mut u_free);
        reducer.expand_u_into(&v, &mut v_free);
        reducer.expand_u_into(&a, &mut a_free);
        sparse_matvec_into(m_free, &a_free, &mut ma_free);
        if u_free
            .iter()
            .chain(&v_free)
            .chain(&a_free)
            .chain(&ma_free)
            .any(|value| !value.is_finite())
        {
            return Err(step_error(
                step,
                time_s,
                "自由度の応答または相対慣性力に非有限値があります",
            ));
        }
        let member_forces = member_forces_linear(model, dofmap, behaviors, &u_free)
            .map_err(|reason| step_error(step, time_s, &reason))?;

        recorder.observe(
            step,
            time_s,
            false,
            &member_forces,
            &[],
            &|index, length_mm| {
                let behavior = behaviors
                    .get(index)
                    .ok_or("同じ確定時刻の部材応答がありません")?;
                let forces = member_forces
                    .get(index)
                    .and_then(Option::as_ref)
                    .ok_or("同じ確定時刻の断面力がありません")?;
                let gdofs = behavior.global_dofs(dofmap);
                let u_elem = crate::common::elem_loop::gather_u_elem(&gdofs, &u_free);
                let response = behavior
                    .frame_load_response(&u_elem, &[])?
                    .ok_or("同じ確定時刻の部材応答から強軸曲げ分布を取得できません")?;
                confirmed_full_span(&response.section, length_mm, forces)
            },
        );
        time.push(time_s);
        for i in 0..n_free {
            peak_disp_free[i] = peak_disp_free[i].max(u_free[i].abs());
        }
        update_story_drift(model, dofmap, &u_free, &mut story_drift_angle);
        let xg = accel_dir_at(wave, step as usize, record_dir_y);
        record_history_step(
            &mut history,
            model,
            dofmap,
            dir_idx,
            rmr_record,
            &u_free,
            &ma_free,
            xg,
        );

        let (xg_x, xg_y) = accel_xy_at(wave, step as usize);
        recorder.record_step(
            step,
            time_s,
            model,
            dofmap,
            m_r_x,
            m_r_y,
            &ma_free,
            &u_free,
            &v_free,
            &a_free,
            xg_x,
            xg_y,
            &member_forces,
        );
    }

    let peak_disp = dofmap.expand_to_nodes(&peak_disp_free, model.nodes.len());

    Ok(ResponseResult {
        wall_capacities: Vec::new(),
        rc_wall_shear_method: model.stress_cfg.rc_wall_shear_method,
        non_converged_steps: 0,
        time,
        peak_disp,
        story_drift_angle,
        history,
        recording: Some(recorder.finish()),
        nonlinear: false,
        applied_long_term: false,
    })
}
