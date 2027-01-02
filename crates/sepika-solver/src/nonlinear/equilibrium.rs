//! 初期載荷と水平荷重増分に共通の静的釣合い。試行状態の採否は呼出側で決める。

use crate::common::constraint::Reducer;
use crate::common::csc_cache::CscCache;
use crate::common::elem_loop::apply_du_trial_with_member_loads;
use crate::common::newton::{l2_norm, STATIC_NEWTON};
use crate::common::tangent::{add_support_spring_f_int, assemble_k_cached, compute_f_int};
use sepika_core::dof::DofMap;
use sepika_core::model::{MemberLoad, Model};
use sepika_element::behavior::{ElementBehavior, ElementUpdateError};
use sepika_math::solver::{make_solver, LinearSolver, SolverBackend};

pub(crate) enum StaticStep {
    Gravity,
    Horizontal { resolve_increment: bool },
}

#[derive(Debug, thiserror::Error)]
pub(crate) enum StaticError {
    #[error("{0}")]
    NotConverged(String),
    #[error(transparent)]
    Update(#[from] ElementUpdateError),
}

pub(crate) struct StaticNewton {
    pub(crate) solver: Box<dyn LinearSolver>,
    pub(crate) k_free_cache: CscCache,
    pub(crate) k_red_cache: CscCache,
    pub(crate) r_red: Vec<f64>,
    f_ext_red: Vec<f64>,
    pub(crate) du_red: Vec<f64>,
    pub(crate) du_free: Vec<f64>,
    pub(crate) step_du_red: Vec<f64>,
}

impl StaticNewton {
    pub(crate) fn new(n_active: usize, n_indep: usize, backend: SolverBackend) -> Self {
        Self {
            solver: make_solver(backend),
            k_free_cache: CscCache::new(),
            k_red_cache: CscCache::new(),
            r_red: vec![0.0; n_indep],
            f_ext_red: vec![0.0; n_indep],
            du_red: vec![0.0; n_indep],
            du_free: vec![0.0; n_active],
            step_du_red: vec![0.; n_indep],
        }
    }

    /// 節点外力と部材荷重を全量で与える。成功時に拘束縮約前の変位増分を返す。
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn converge(
        &mut self,
        model: &Model,
        dofmap: &DofMap,
        reducer: &Reducer,
        behaviors: &mut [Box<dyn ElementBehavior>],
        f_ext: &[f64],
        absolute_loads: &[Vec<MemberLoad>],
        phase: &str,
        total_disp_base: &[f64],
        step: StaticStep,
        mut update: impl FnMut(&mut [Box<dyn ElementBehavior>], f64) -> Result<(), ElementUpdateError>,
    ) -> Result<Vec<f64>, StaticError> {
        self.step_du_red.fill(0.);
        let mut refined = false;
        let resolve_increment = matches!(
            step,
            StaticStep::Horizontal {
                resolve_increment: true
            }
        );

        let mut step_du_free = vec![0.0; total_disp_base.len()];
        apply_du_trial_with_member_loads(model, dofmap, behaviors, &step_du_free, absolute_loads)
            .map_err(|e| e.with_context(format!("{phase}・初期荷重更新")))?;
        reducer.reduce_f_into(f_ext, &mut self.f_ext_red);
        let force_scale = l2_norm(&self.f_ext_red).max(1.0);
        let axial_tolerance_n = STATIC_NEWTON.tol * force_scale;
        update(behaviors, axial_tolerance_n)?;
        for iter in STATIC_NEWTON.iters() {
            let k_free = assemble_k_cached(model, dofmap, behaviors, &mut self.k_free_cache);
            let k_red = reducer.reduce_k_cached(&k_free, &mut self.k_red_cache);
            let mut f_int = compute_f_int(model, dofmap, behaviors);
            let u_trial: Vec<f64> = total_disp_base
                .iter()
                .zip(step_du_free.iter())
                .map(|(&t, &s)| t + s)
                .collect();
            add_support_spring_f_int(model, dofmap, &u_trial, &mut f_int);
            let r_free: Vec<f64> = f_ext.iter().zip(f_int.iter()).map(|(e, i)| e - i).collect();
            reducer.reduce_f_into(&r_free, &mut self.r_red);
            let r_norm = l2_norm(&self.r_red);
            // 荷重を二分したとき、外力全体の許容差だけで変位増分ゼロを確定しない。
            if (!resolve_increment || iter > 0 || r_norm == 0.0)
                && STATIC_NEWTON.converged(r_norm, force_scale)
            {
                // 長期荷重基準の残差が無加振時の動的釣合いを乱す場合に備えて一度補正する。
                if !matches!(step, StaticStep::Gravity)
                    || refined
                    || STATIC_NEWTON.converged(r_norm, 1.)
                    || iter + 1 == STATIC_NEWTON.max_iter
                {
                    return Ok(step_du_free);
                }
                refined = true;
            }
            self.solver
                .factorize(&k_red)
                .map_err(|e| StaticError::NotConverged(format!("factor: {e}")))?;
            self.solver
                .solve_into(&self.r_red, &mut self.du_red)
                .map_err(|e| StaticError::NotConverged(e.to_string()))?;
            for (total, du) in self.step_du_red.iter_mut().zip(&self.du_red) {
                *total += du;
            }
            reducer.expand_u_into(&self.du_red, &mut self.du_free);
            if self.du_free.iter().any(|value| !value.is_finite()) {
                return Err(StaticError::NotConverged("非有限の変位増分です".into()));
            }
            for (acc, &d) in step_du_free.iter_mut().zip(self.du_free.iter()) {
                *acc += d;
            }
            if step_du_free.iter().any(|value| !value.is_finite()) {
                return Err(StaticError::NotConverged("非有限の変位増分です".into()));
            }
            apply_du_trial_with_member_loads(
                model,
                dofmap,
                behaviors,
                &self.du_free,
                absolute_loads,
            )
            .map_err(|e| e.with_context(format!("{phase}・Newton={iter}")))?;
            update(behaviors, axial_tolerance_n)?;
        }
        Err(StaticError::NotConverged(
            "Newton反復回数の上限に達しました".into(),
        ))
    }
}
