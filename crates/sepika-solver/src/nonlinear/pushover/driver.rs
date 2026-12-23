//! プッシュオーバー解析の司令塔。
//!
//! 長期荷重を初期載荷し、水平荷重を増分して各確定ステップの応答を記録する。

#[cfg(test)]
#[path = "mixed_load_tests.rs"]
mod mixed_load_tests;

use super::diagnosis::{nonconvergence_detail, tangent_singular_diagnosis};
use super::loads::PhysicalPushoverLoads;
use super::mechanism::mechanism_at_step;
use super::rc_wall_shear::{RcWallShearBreak, RcWallShearSystem, RcWallShearUpper};
use super::response::story_heights;
use super::shear_yield::build_shear_yield_thresholds;
use super::steel_limits::{SteelLimitCheck, SteelLimitKind, SteelLimits};
use super::step_record::StepRecorder;
use super::types::{
    DuctilityMethod, MemberHistory, PushoverResult, PushoverSign, PushoverTarget,
    PushoverTermination,
};
use crate::common::constraint::Reducer;
use crate::common::csc_cache::CscCache;
use crate::common::elem_loop::apply_du_trial_with_member_loads;
use crate::common::linear_load::prepare_nonlinear_loads;
use crate::common::newton::{l2_norm, STATIC_NEWTON};
use crate::common::tangent::{add_support_spring_f_int, assemble_k_cached, compute_f_int};
use crate::common::transaction::StateSnapshot;
use crate::statics::analysis::SeismicDir;
use sepika_core::dof::DofMap;
use sepika_core::model::{MemberLoad, Model};
use sepika_element::behavior::{ElementBehavior, ElementUpdateError};
use sepika_element::factory::{prepare_nonlinear_elements, StrengthBasis};
use sepika_math::solver::{make_solver, LinearSolver, SolverBackend};

/// 増分解析を結果なしで停止した理由。
#[derive(Debug, thiserror::Error)]
pub enum PushoverError {
    /// モデルまたは解析条件が増分解析の前提を満たさない。
    #[error("{0}")]
    InvalidInput(String),
    /// 剛性の分解、応答計算、または結果の記録に失敗した。
    #[error("{0}")]
    Analysis(String),
    /// 長期荷重の初期載荷または水平荷重の増分で釣合いを確認できなかった。
    #[error("{0}")]
    NonConvergence(String),
}

struct SolverState {
    solver: Box<dyn LinearSolver>,
    k_free_cache: CscCache,
    k_red_cache: CscCache,
    r_red: Vec<f64>,
    f_ext_red: Vec<f64>,
    du_red: Vec<f64>,
    du_free: Vec<f64>,
    rc_wall: RcWallShearSystem,
}

enum LoadStepOutcome {
    Confirmed(Vec<SteelLimitCheck>, Option<WallFailure>),
    NotConverged,
    TargetOver,
    SteelLimit(String),
    WallOver(RcWallShearUpper),
    WallOutsideRange(Vec<(sepika_core::ids::ElemId, String)>),
}

struct WallFailure {
    members: Vec<sepika_core::ids::ElemId>,
    event: RcWallShearBreak,
    upper: Option<RcWallShearUpper>,
}

struct RcWallRangeUpper {
    lambda: f64,
    issues: Vec<(sepika_core::ids::ElemId, String)>,
}

struct WallStep<'a, 'b> {
    target: PushoverTarget,
    brittle: Option<(&'a sepika_core::model::RcBrittleSelection, BrittleCheck)>,
    lambda: f64,
    recorder: &'a StepRecorder<'b>,
    upper: Option<&'a RcWallShearUpper>,
}

impl SolverState {
    fn new(n_active: usize, n_indep: usize) -> Self {
        Self {
            solver: make_solver(SolverBackend::DirectSparseCholesky),
            k_free_cache: CscCache::new(),
            k_red_cache: CscCache::new(),
            r_red: vec![0.0; n_indep],
            f_ext_red: vec![0.0; n_indep],
            du_red: vec![0.0; n_indep],
            du_free: vec![0.0; n_active],
            rc_wall: RcWallShearSystem::default(),
        }
    }
}

/// 指定した長期荷重項（空ならなし）を先行載荷して増分解析を行う。`max_disp` は目標変位 [mm]。0 以下なら終了目標なし。
pub fn pushover_analysis(
    model: &Model,
    dofmap: &DofMap,
    reducer: &Reducer,
    dir: SeismicDir,
    max_steps: usize,
    max_disp: f64,
    gravity_terms: &[(sepika_core::ids::LoadCaseId, f64)],
) -> Result<PushoverResult, String> {
    pushover_analysis_recording(
        model,
        dofmap,
        reducer,
        dir,
        max_steps,
        PushoverTarget::from_max_disp(max_disp),
        gravity_terms,
        DuctilityMethod::default(),
    )
}

/// `max_steps` は荷重係数 1 までの基準分割数。終了目標は [`PushoverTarget`] で指定する。
/// 検証済みの長期荷重項を先行載荷する。空なら先行載荷しない。
#[allow(clippy::too_many_arguments)]
pub fn pushover_analysis_recording(
    model: &Model,
    dofmap: &DofMap,
    reducer: &Reducer,
    dir: SeismicDir,
    max_steps: usize,
    target: PushoverTarget,
    gravity_terms: &[(sepika_core::ids::LoadCaseId, f64)],
    ductility_method: DuctilityMethod,
) -> Result<PushoverResult, String> {
    pushover_analysis_recording_signed(
        model,
        dofmap,
        reducer,
        dir,
        PushoverSign::Positive,
        max_steps,
        target,
        gravity_terms,
        ductility_method,
    )
    .map_err(|error| error.to_string())
}

/// 符号付き水平加力で増分解析を実行する。変位目標は指定した加力側への値 [mm]。
#[allow(clippy::too_many_arguments)]
pub fn pushover_analysis_recording_signed(
    model: &Model,
    dofmap: &DofMap,
    reducer: &Reducer,
    dir: SeismicDir,
    sign: PushoverSign,
    max_steps: usize,
    target: PushoverTarget,
    gravity_terms: &[(sepika_core::ids::LoadCaseId, f64)],
    ductility_method: DuctilityMethod,
) -> Result<PushoverResult, PushoverError> {
    pushover_with_brittle_check(
        model,
        dofmap,
        reducer,
        dir,
        sign,
        max_steps,
        target,
        gravity_terms,
        false,
        ductility_method,
        None,
    )
}

/// 指定順に終局せん断耐力に対する需要比を返す。
pub type BrittleCheck = fn(
    &Model,
    &[super::PushoverMemberResponse],
    &sepika_core::model::RcBrittleSelection,
) -> Result<Vec<f64>, String>;

/// 加力軸・符号に対応する脆性部材指定の添字。
pub fn brittle_index(dir: SeismicDir, sign: PushoverSign) -> usize {
    dir.horizontal_index() * 2 + usize::from(sign == PushoverSign::Negative)
}

/// 脆性部材を指定した方向では、収束した試行ごとに終局検定を行う。
#[allow(clippy::too_many_arguments)]
pub fn pushover_with_brittle_check(
    model: &Model,
    dofmap: &DofMap,
    reducer: &Reducer,
    dir: SeismicDir,
    sign: PushoverSign,
    max_steps: usize,
    target: PushoverTarget,
    gravity_terms: &[(sepika_core::ids::LoadCaseId, f64)],
    omit_gravity_bending: bool,
    ductility_method: DuctilityMethod,
    check: Option<BrittleCheck>,
) -> Result<PushoverResult, PushoverError> {
    let selection = &model.stress_cfg.rc_brittle[brittle_index(dir, sign)];
    let brittle = if selection.members.is_empty() {
        None
    } else {
        Some((
            selection,
            check.ok_or_else(|| {
                PushoverError::InvalidInput("指定RC梁・柱のせん断終局照査が必要です".into())
            })?,
        ))
    };
    model
        .validate_load_case_ids()
        .map_err(PushoverError::InvalidInput)?;
    sepika_core::panel_zone::validate_panel_connection_offsets(model)
        .map_err(PushoverError::InvalidInput)?;
    sepika_element::factory::ensure_wall_side_column_analysis(
        model,
        Some(sepika_core::model::AnalysisKind::Incremental),
        "増分解析",
        None,
    )
    .map_err(PushoverError::InvalidInput)?;
    model
        .validate_member_load_directions()
        .map_err(PushoverError::InvalidInput)?;
    model
        .validate_local_frames()
        .map_err(PushoverError::InvalidInput)?;
    model
        .validate_rc_section_usage()
        .map_err(|e| PushoverError::InvalidInput(e.to_string()))?;
    model
        .validate_secondary_section_usage()
        .map_err(|e| PushoverError::InvalidInput(e.to_string()))?;
    let n_active = dofmap.n_active();
    if n_active == 0 {
        return Err(PushoverError::InvalidInput(
            "有効な自由度がありません。節点の拘束条件を確認してください。".into(),
        ));
    }

    let mut st = SolverState::new(n_active, reducer.n_indep);

    let elements = prepare_nonlinear_elements(
        model,
        sepika_core::model::AnalysisKind::Incremental,
        sepika_element::factory::StrengthBasis::MaterialStrength,
    )
    .map_err(PushoverError::InvalidInput)?;
    let active_cases: Vec<_> = gravity_terms.iter().map(|(id, _)| *id).collect();
    sepika_element::factory::ensure_rc_beam_reference_loads(model, &active_cases)
        .map_err(PushoverError::InvalidInput)?;

    let layers = model.layers();
    if layers.is_empty() {
        return Err(PushoverError::InvalidInput(
            "階が定義されていません。増分解析の対象となる階を設定してください。".into(),
        ));
    }
    let [ex, ey] = super::super::seismic_cases(model).map_err(PushoverError::InvalidInput)?;
    let wall_capacities = crate::nonlinear::wall_reference::resolve_with_gravity_terms(
        model,
        gravity_terms,
        StrengthBasis::MaterialStrength,
        [&ex, &ey],
    )
    .map_err(PushoverError::Analysis)?;
    let mut load_case = match dir {
        SeismicDir::X => ex,
        SeismicDir::Y => ey,
    };
    for load in &mut load_case.nodal {
        load.scale(sign.factor());
    }
    let physical_loads = PhysicalPushoverLoads::new(model, gravity_terms, load_case)
        .map_err(PushoverError::InvalidInput)?;
    let gravity_case = &physical_loads.gravity;
    let zero_axial_shear_beams = super::rc_beam_shear::zero_axial_shear_beams(
        model,
        gravity_case,
        &physical_loads.reference,
    );
    let build = |reference: &[Option<[f64; 12]>]| {
        elements.build_with_frame_reference(&wall_capacities, &zero_axial_shear_beams, reference)
    };
    let mut behaviors = build(&[]);
    st.rc_wall = RcWallShearSystem::new(
        model,
        &mut behaviors,
        gravity_case,
        &physical_loads.reference,
        &wall_capacities,
    );
    let backend = crate::common::tangent::tangent_solver_backend(&behaviors);
    if matches!(backend, SolverBackend::DirectSparseLu) {
        st.solver = make_solver(backend);
    }
    let has_gravity = !gravity_case.nodal.is_empty() || !gravity_case.member.is_empty();
    let (f0, gravity_member_loads) =
        prepare_nonlinear_loads(model, dofmap, &behaviors, gravity_case)
            .map_err(PushoverError::Analysis)?;
    let beam_faces =
        super::rc_beam_faces::BeamFaces::unloaded(model, &behaviors, omit_gravity_bending);
    let empty_loads = vec![Vec::new(); behaviors.len()];
    apply_du_trial_with_member_loads(
        model,
        dofmap,
        &mut behaviors,
        &vec![0.0; n_active],
        &empty_loads,
    )
    .map_err(|e| PushoverError::Analysis(format!("増分解析・初期無荷重状態: {e}")))?;
    st.rc_wall
        .update(model, &mut behaviors, 0.0)
        .map_err(|e| PushoverError::Analysis(format!("増分解析・初期無荷重状態: {e}")))?;
    let mut q = vec![0.0; n_active];
    for load in &physical_loads.reference.nodal {
        for (d, value) in load.values.iter().enumerate() {
            let g = load.node.index() * 6 + d;
            if let Some(a) = dofmap.active(g) {
                q[a as usize] += value;
            }
        }
    }

    let mut initial_drifts = Vec::new();
    if target
        .min_stiffness_ratio
        .is_some_and(|v| !(0.0 < v && v < 1.0))
    {
        return Err(PushoverError::InvalidInput(
            "増分剛性比の停止値は0より大きく1未満としてください".into(),
        ));
    }
    if reducer.n_indep > 0 {
        let k_free = assemble_k_cached(model, dofmap, &behaviors, &mut st.k_free_cache);
        let k_red = reducer.reduce_k_cached(&k_free, &mut st.k_red_cache);
        if st.solver.factorize(&k_red).is_err() {
            return Err(PushoverError::Analysis(tangent_singular_diagnosis(
                model,
                dofmap,
                reducer,
                &k_red,
                "増分解析の初期接線剛性",
            )));
        }
        if target.min_stiffness_ratio.is_some() {
            reducer.reduce_f_into(&q, &mut st.r_red);
            st.solver
                .solve_into(&st.r_red, &mut st.du_red)
                .map_err(|e| {
                    PushoverError::Analysis(format!("増分剛性比の初期変位を求められません: {e}"))
                })?;
            reducer.expand_u_into(&st.du_red, &mut st.du_free);
            initial_drifts = super::response::compute_story_drift(model, dofmap, &st.du_free, dir);
        }
    }
    if target.min_stiffness_ratio.is_some()
        && !initial_drifts.iter().any(|v| v.is_finite() && *v != 0.0)
    {
        return Err(PushoverError::InvalidInput(
            "増分剛性比に使える初期層間変位がありません".into(),
        ));
    }

    let reference = if omit_gravity_bending {
        if !has_gravity || !physical_loads.reference.member.is_empty() {
            return Err(PushoverError::InvalidInput(
                "柱・梁の長期曲げ省略には長期荷重の初期載荷と節点への水平加力が必要です".into(),
            ));
        }
        let reference = gravity_bending_reference(
            model,
            dofmap,
            reducer,
            &physical_loads,
            &wall_capacities,
            build,
        )?;
        behaviors = build(&reference);
        st = SolverState::new(n_active, reducer.n_indep);
        st.solver = make_solver(backend);
        st.rc_wall = RcWallShearSystem::new(
            model,
            &mut behaviors,
            gravity_case,
            &physical_loads.reference,
            &wall_capacities,
        );
        reference
    } else {
        Vec::new()
    };
    let heights = story_heights(model);
    let mut recorder = StepRecorder::new(
        model,
        dofmap,
        dir,
        &heights,
        ductility_method,
        build_shear_yield_thresholds(model),
        physical_loads,
    );
    recorder.run.sign = sign;
    recorder.run.gravity_bending_omitted = omit_gravity_bending;
    for (ends, face) in recorder.hinge_thresholds.iter_mut().zip(reference) {
        if let Some(f) = face {
            ends[0].gravity_moments_nmm = [f[4], f[5]];
            ends[1].gravity_moments_nmm = [f[10], f[11]];
        }
    }
    recorder.beam_faces = beam_faces;
    recorder.zero_axial_shear_beams = zero_axial_shear_beams;
    let mut total_disp = vec![0.0; n_active];
    let n_steps = max_steps.clamp(1, 100);
    let dlambda = 1.0 / n_steps as f64;
    let mut lambda = 0.0;
    let lambda_cap = if target.is_enabled() { 10.0 } else { 1.0 };
    let max_load_steps = n_steps * 10;
    let steel_limit_tolerance = dlambda * 1e-4;
    let steel_limit_refinements = 14;
    let wall_limit_refinements = 40;
    let mut termination = None;
    let steel_limits = SteelLimits::new(model);
    let mut steel_upper: Option<(f64, String)> = None;
    let mut wall_upper: Option<RcWallShearUpper> = None;
    let mut range_upper: Option<RcWallRangeUpper> = None;

    recorder.reference_external = q.clone();
    recorder.constant_external = f0.clone();
    if has_gravity {
        let checks = apply_initial_load(
            model,
            dofmap,
            reducer,
            &mut behaviors,
            &f0,
            &gravity_member_loads,
            &mut total_disp,
            &mut st,
            Some(&steel_limits),
        )?;
        recorder
            .record(0.0, model, dofmap, &behaviors, &total_disp)
            .map_err(PushoverError::Analysis)?;
        recorder.record_steel_checks(checks);
        st.rc_wall.commit(&mut recorder);
        if let Some((selection, check)) = brittle {
            let ratios = check(model, recorder.last_members(), selection)
                .map_err(PushoverError::Analysis)?;
            if ratios.iter().any(|r| *r >= 1.0) {
                return Err(PushoverError::Analysis(
                    "初期重力で指定RC梁・柱のせん断終局に到達しました".into(),
                ));
            }
        }
    }

    let mut target_upper: Option<f64> = None;
    let mut target_refinements = 0;
    const MAX_TARGET_REFINEMENTS: usize = 48;
    let mut wall_refinements = 0;
    for step in 0..max_load_steps
        + steel_limit_refinements
        + wall_limit_refinements
        + MAX_TARGET_REFINEMENTS
    {
        if target_upper.is_some() && target_refinements >= MAX_TARGET_REFINEMENTS {
            termination = Some(PushoverTermination::TargetResolutionLimit {
                load_factor: lambda,
            });
            break;
        }
        if step >= max_load_steps
            && target_upper.is_none()
            && steel_upper.is_none()
            && wall_upper.is_none()
            && range_upper.is_none()
        {
            break;
        }
        if wall_upper.is_some() || range_upper.is_some() {
            wall_refinements += 1;
            if wall_refinements > wall_limit_refinements {
                break;
            }
        }
        if let Some((upper, reason)) = &steel_upper {
            if upper - lambda <= steel_limit_tolerance
                && wall_upper.as_ref().is_none_or(|wall| *upper <= wall.lambda)
                && range_upper.as_ref().is_none_or(|wall| *upper < wall.lambda)
            {
                termination = Some(PushoverTermination::SteelMemberLimit {
                    load_factor: lambda,
                    reason: reason.clone(),
                });
                break;
            }
        }
        let upper = steel_upper
            .as_ref()
            .map(|(upper, _)| *upper)
            .into_iter()
            .chain(wall_upper.as_ref().map(|bound| bound.lambda))
            .chain(range_upper.as_ref().map(|bound| bound.lambda))
            .chain(target_upper)
            .min_by(f64::total_cmp);
        let mut current_lambda =
            upper.map_or(lambda + dlambda, |upper| f64::midpoint(lambda, upper));
        if current_lambda <= lambda {
            break;
        }
        if upper.is_none() && current_lambda >= lambda_cap - 1e-12 {
            current_lambda = lambda_cap;
        }
        let mut confirmed_response = None;
        let mut element_failure = None;
        let mut compression_limit = None;
        let mut steel_convergence = None;

        for attempt in 0..=MAX_TARGET_REFINEMENTS {
            if current_lambda <= lambda {
                break;
            }
            if target_upper.is_some() {
                target_refinements += 1;
                if target_refinements > MAX_TARGET_REFINEMENTS {
                    break;
                }
            } else if attempt > steel_limit_refinements {
                break;
            }
            if attempt >= 5
                && target_upper.is_none()
                && steel_convergence.is_none()
                && steel_upper.is_none()
                && wall_upper.is_none()
                && range_upper.is_none()
            {
                break;
            }
            let f_ext: Vec<f64> = f0
                .iter()
                .zip(q.iter())
                .map(|(&f0i, &qi)| f0i + qi * current_lambda)
                .collect();
            match try_load_step(
                model,
                dofmap,
                reducer,
                &mut behaviors,
                &f_ext,
                &gravity_member_loads,
                &format!("増分解析・荷重制御 λ={current_lambda}"),
                &mut total_disp,
                &mut st,
                Some(&steel_limits),
                Some(WallStep {
                    target,
                    brittle,
                    lambda: current_lambda,
                    recorder: &recorder,
                    upper: wall_upper.as_ref().filter(|wall| {
                        steel_upper
                            .as_ref()
                            .is_none_or(|(steel, _)| wall.lambda < *steel)
                            && range_upper
                                .as_ref()
                                .is_none_or(|range| wall.lambda < range.lambda)
                    }),
                }),
            ) {
                Ok(LoadStepOutcome::Confirmed(checks, wall_break)) => {
                    let response = recorder
                        .record(current_lambda, model, dofmap, &behaviors, &total_disp)
                        .map_err(PushoverError::Analysis)?;
                    recorder.record_steel_checks(checks);
                    lambda = current_lambda;
                    st.rc_wall.commit(&mut recorder);
                    if let Some(wall_break) = wall_break {
                        st.rc_wall.history.brittle_members = wall_break.members;
                        st.rc_wall.history.upper = wall_break.upper;
                        termination = Some(if wall_break.event.walls.is_empty() {
                            PushoverTermination::RcBrittleBreak {
                                load_factor: lambda,
                            }
                        } else {
                            st.rc_wall.history.first_break = Some(wall_break.event);
                            PushoverTermination::RcWallShearBreak {
                                load_factor: lambda,
                            }
                        });
                    }
                    confirmed_response = Some(response);
                    break;
                }
                Ok(LoadStepOutcome::TargetOver) => {
                    target_upper = Some(current_lambda);
                    steel_upper = None;
                    wall_upper = None;
                    range_upper = None;
                    steel_convergence = None;
                    compression_limit = None;
                    element_failure = None;
                }
                Ok(LoadStepOutcome::NotConverged) => {}
                Ok(LoadStepOutcome::SteelLimit(reason)) => {
                    steel_upper = Some((current_lambda, reason));
                }
                Ok(LoadStepOutcome::WallOver(bound)) => {
                    wall_upper = Some(bound);
                }
                Ok(LoadStepOutcome::WallOutsideRange(issues)) => {
                    range_upper = Some(RcWallRangeUpper {
                        lambda: current_lambda,
                        issues,
                    });
                }
                Err(ElementUpdateError::ConcreteCompressionLimit(reason)) => {
                    compression_limit = Some(reason);
                }
                Err(ElementUpdateError::SteelPlasticConvergence(reason)) => {
                    steel_convergence = Some(reason);
                }
                Err(ElementUpdateError::Other(reason)) => element_failure = Some(reason),
            }
            current_lambda = f64::midpoint(lambda, current_lambda);
        }
        let Some(response) = confirmed_response else {
            if let Some(error) = element_failure.take() {
                return Err(PushoverError::Analysis(error));
            }
            if let Some(reason) = compression_limit {
                if recorder.is_empty() {
                    return Err(PushoverError::Analysis(reason));
                }
                termination = Some(PushoverTermination::ConcreteCompressionLimit {
                    load_factor: lambda,
                    reason,
                });
                break;
            }
            if range_upper.as_ref().is_some_and(|range| {
                wall_upper
                    .as_ref()
                    .is_none_or(|wall| range.lambda <= wall.lambda)
                    && steel_upper
                        .as_ref()
                        .is_none_or(|(steel, _)| range.lambda <= *steel)
            }) {
                break;
            }
            if let Some(wall) = &wall_upper {
                if steel_upper
                    .as_ref()
                    .is_none_or(|(upper, _)| wall.lambda < *upper)
                {
                    termination = Some(unresolved_wall_break(lambda));
                    break;
                }
            }
            if let Some((_, reason)) = &steel_upper {
                if recorder.is_empty() {
                    return Err(PushoverError::Analysis(reason.clone()));
                }
                termination = Some(PushoverTermination::SteelMemberLimit {
                    load_factor: lambda,
                    reason: reason.clone(),
                });
                break;
            }
            if let Some(reason) = steel_convergence {
                if recorder.is_empty() {
                    return Err(PushoverError::NonConvergence(reason));
                }
                termination = Some(PushoverTermination::SteelPlasticNonConvergence {
                    load_factor: lambda,
                    reason,
                });
                break;
            }
            if target_upper.is_some()
                && (current_lambda <= lambda || target_refinements > MAX_TARGET_REFINEMENTS)
            {
                termination = Some(PushoverTermination::TargetResolutionLimit {
                    load_factor: lambda,
                });
                break;
            }
            termination = Some(PushoverTermination::NonConvergence {
                load_factor: lambda,
            });
            break;
        };
        if termination.is_some() {
            break;
        }
        if let Some(threshold) = target.min_stiffness_ratio {
            if let Some((layer, ratio)) = recorder.minimum_stiffness_ratio(&initial_drifts) {
                if ratio <= threshold {
                    termination = Some(PushoverTermination::StiffnessDrop {
                        layer,
                        ratio,
                        threshold,
                        load_factor: lambda,
                    });
                    break;
                }
            }
        }
        if target.reached(sign.factor() * response.roof, response.drift_angle) {
            termination = Some(PushoverTermination::TargetReached);
            break;
        }
        if lambda == lambda_cap {
            termination = Some(PushoverTermination::LambdaCap { lambda });
            break;
        }
    }

    if termination.is_none() {
        if let Some(range) = range_upper.filter(|range| {
            wall_upper
                .as_ref()
                .is_none_or(|wall| range.lambda <= wall.lambda)
                && steel_upper
                    .as_ref()
                    .is_none_or(|(steel, _)| range.lambda <= *steel)
        }) {
            let reason = wall_range_reason(&range.issues);
            st.rc_wall.history.issues.extend(range.issues);
            if recorder.is_empty() {
                recorder
                    .record(0.0, model, dofmap, &behaviors, &total_disp)
                    .map_err(PushoverError::Analysis)?;
                st.rc_wall.trial.clear();
                st.rc_wall.trial_faces.clear();
                st.rc_wall.commit(&mut recorder);
            }
            termination = Some(PushoverTermination::RcWallShearLimit {
                load_factor: lambda,
                reason,
            });
        }
    }

    if recorder.is_empty() {
        if target_upper.is_some() {
            return Err(PushoverError::NonConvergence(
                "終了目標の精度未達。目標以下の水平加力点がありません".into(),
            ));
        }
        let detail =
            current_failure_detail(model, dofmap, reducer, &behaviors, &mut st, "接線剛性");
        return Err(PushoverError::NonConvergence(format!(
            "水平荷重の増分で確定ステップが得られません。{detail}"
        )));
    }

    let qu = recorder.qu();
    let detail_elems: std::collections::HashSet<sepika_core::ids::ElemId> = recorder
        .hinges()
        .iter()
        .map(|h| h.elem)
        .chain(recorder.shear_yields().iter().map(|s| s.elem))
        .collect();
    let mut recorded = recorder.finish();
    recorded.steel_limit_checks.splice(
        0..0,
        steel_limits
            .uniform
            .into_iter()
            .map(|check| super::types::SteelLimitRecord { step: 0, check }),
    );
    let last = recorded.confirmed_history.last().ok_or_else(|| {
        PushoverError::Analysis("最終確定ステップの部材別応答がありません".into())
    })?;
    let mechanism = mechanism_at_step(&recorded.hinges, model, dir, last);
    let member_response = last.members.clone();
    let member_history: Vec<MemberHistory> = model
        .elements
        .iter()
        .enumerate()
        .filter(|(_, e)| {
            detail_elems.contains(&e.id) || super::rc_beam_shear::beam_section(model, e).is_some()
        })
        .map(|(i, e)| MemberHistory {
            elem: e.id,
            records: recorded
                .member_history_steps
                .iter()
                .map(|s| s.get(i).copied().unwrap_or_default())
                .collect(),
        })
        .collect();
    let fiber_states: Vec<(
        sepika_core::ids::ElemId,
        Vec<sepika_element::behavior::FiberSectionState>,
    )> = model
        .elements
        .iter()
        .zip(&behaviors)
        .filter(|(e, _)| detail_elems.contains(&e.id))
        .filter_map(|(e, b)| b.fiber_section_states().map(|s| (e.id, s)))
        .collect();
    let termination = termination.unwrap_or_else(|| {
        if target_upper.is_some() {
            PushoverTermination::TargetResolutionLimit {
                load_factor: lambda,
            }
        } else if wall_upper.is_some() {
            unresolved_wall_break(lambda)
        } else {
            PushoverTermination::StepLimit {
                steps: max_load_steps,
                load_factor: lambda,
            }
        }
    });
    st.rc_wall.history.selection = brittle.map(|(selection, _)| Box::new(selection.clone()));
    let mut run = recorded.run;
    run.gravity_terms = gravity_terms.to_vec();
    run.gravity_applied = !gravity_terms.is_empty();
    Ok(PushoverResult {
        target: Some(target),
        wall_capacities,
        rc_wall_shear_method: model.stress_cfg.rc_wall_shear_method,
        steps: recorded.steps,
        wall_history: Some(recorded.wall_history),
        wall_run: Some(run),
        confirmed_history: Some(recorded.confirmed_history),
        ds_evaluation: None,
        capacity_evaluation: None,
        capacity_curve: recorded.capacity_curve,
        hinges: recorded.hinges,
        shear_yields: recorded.shear_yields,
        shear_diagnostics: recorded.shear_diagnostics,
        steel_limit_checks: recorded.steel_limit_checks,
        steel_design_issue: sepika_core::material_grade::steel_holding_material_issue(model),
        mechanism,
        qu,
        member_response,
        member_history,
        fiber_states,
        termination,
        rc_wall_shear: Some(st.rc_wall.history),
    })
}

fn gravity_bending_reference(
    model: &Model,
    dofmap: &DofMap,
    reducer: &Reducer,
    loads: &PhysicalPushoverLoads,
    wall_capacities: &[(sepika_core::ids::ElemId, [f64; 2])],
    build: impl Fn(&[Option<[f64; 12]>]) -> Vec<Box<dyn ElementBehavior>>,
) -> Result<Vec<Option<[f64; 12]>>, PushoverError> {
    use sepika_core::model::ElementKind;
    let mut reference = vec![None; model.elements.len()];
    // 長期曲げを含む履歴を残さない。弾性解だけでは軸力・せん断の非線形性による再配分を拾えない。
    for attempt in 0..16 {
        let mut trial = build(&reference);
        if attempt == 0 {
            for (e, b) in model.elements.iter().zip(&mut trial) {
                if e.kind == ElementKind::Beam {
                    *b = sepika_element::factory::build_behavior(e, model);
                }
            }
        }
        let mut state = SolverState::new(dofmap.n_active(), reducer.n_indep);
        state.rc_wall = RcWallShearSystem::new(
            model,
            &mut trial,
            &loads.gravity,
            &loads.reference,
            wall_capacities,
        );
        state.solver = make_solver(crate::common::tangent::tangent_solver_backend(&trial));
        let (external, member_loads) =
            prepare_nonlinear_loads(model, dofmap, &trial, &loads.gravity)
                .map_err(PushoverError::Analysis)?;
        apply_initial_load(
            model,
            dofmap,
            reducer,
            &mut trial,
            &external,
            &member_loads,
            &mut vec![0.; dofmap.n_active()],
            &mut state,
            None,
        )?;
        let responses = super::geom::member_recording_responses(model, &trial)
            .map_err(PushoverError::Analysis)?;
        let mut converged = attempt > 0;
        for ((e, response), previous) in model.elements.iter().zip(responses).zip(&mut reference) {
            if e.kind != ElementKind::Beam {
                continue;
            }
            let face = response
                .map(|r| r.flex_face_force_local)
                .filter(|f| f.iter().all(|value| value.is_finite()))
                .ok_or_else(|| {
                    PushoverError::Analysis(format!(
                        "部材ID {} の長期可撓端力を確認できません",
                        e.id.0
                    ))
                })?;
            if let Some(old) = previous {
                let length_mm = model.member_length(e);
                for j in [1, 2, 4, 5, 7, 8, 10, 11] {
                    let arm_mm = if j % 6 < 3 { length_mm } else { 1. };
                    converged &= (old[j] - face[j]).abs() * arm_mm <= 1e-3;
                }
            }
            *previous = Some(face);
        }
        if converged {
            return Ok(reference);
        }
    }
    Err(PushoverError::NonConvergence(
        "柱・梁の長期曲げ省略時の基準応力が収束しません".into(),
    ))
}

fn unresolved_wall_break(load_factor: f64) -> PushoverTermination {
    PushoverTermination::RcWallShearLimit {
        load_factor,
        reason: "RC部材のせん断終局耐力をまたぎましたが、部材の耐力差と層せん断力差が許容差内となる釣合い点を確認できません".into(),
    }
}

fn wall_range_reason(issues: &[(sepika_core::ids::ElemId, String)]) -> String {
    issues
        .iter()
        .map(|(id, reason)| format!("壁ID {}: {reason}", id.0))
        .collect::<Vec<_>>()
        .join("。")
}

/// 現時点の要素状態における接線剛性を組み立て直し、非収束の原因を切り分けた
/// 診断メッセージを返す。
///
/// エラーを返す直前でのみ呼ぶこと。
fn current_failure_detail(
    model: &Model,
    dofmap: &DofMap,
    reducer: &Reducer,
    behaviors: &[Box<dyn ElementBehavior>],
    st: &mut SolverState,
    phase: &str,
) -> String {
    let k_free = assemble_k_cached(model, dofmap, behaviors, &mut st.k_free_cache);
    let k_red = reducer.reduce_k_cached(&k_free, &mut st.k_red_cache);
    let factorizable = st.solver.factorize(&k_red).is_ok();
    nonconvergence_detail(model, dofmap, reducer, &k_red, factorizable, phase)
}

#[allow(clippy::too_many_arguments)]
fn apply_initial_load(
    model: &Model,
    dofmap: &DofMap,
    reducer: &Reducer,
    behaviors: &mut [Box<dyn ElementBehavior>],
    f0: &[f64],
    gravity_member_loads: &[Vec<MemberLoad>],
    total_disp: &mut [f64],
    st: &mut SolverState,
    steel_limits: Option<&SteelLimits>,
) -> Result<Vec<SteelLimitCheck>, PushoverError> {
    match try_load_step(
        model,
        dofmap,
        reducer,
        behaviors,
        f0,
        gravity_member_loads,
        "増分解析・長期荷重の初期載荷 μ=1",
        total_disp,
        st,
        steel_limits,
        None,
    ) {
        Ok(LoadStepOutcome::Confirmed(checks, _)) => Ok(checks),
        Ok(LoadStepOutcome::SteelLimit(reason)) => Err(PushoverError::Analysis(reason)),
        Ok(LoadStepOutcome::TargetOver | LoadStepOutcome::WallOver(_)) => {
            unreachable!("初期載荷に超過区間はない")
        }
        Ok(LoadStepOutcome::WallOutsideRange(issues)) => {
            Err(PushoverError::Analysis(wall_range_reason(&issues)))
        }
        Err(error) => Err(PushoverError::Analysis(error.to_string())),
        Ok(LoadStepOutcome::NotConverged) => {
            let detail = current_failure_detail(
                model,
                dofmap,
                reducer,
                behaviors,
                st,
                "長期荷重の初期載荷における接線剛性",
            );
            Err(PushoverError::NonConvergence(detail))
        }
    }
}

/// 釣合いと部材の適用条件が成立した場合に変位と要素状態を確定する。
/// 適用限界・未収束・要素更新の失敗時には、試行前の状態を保つ。
#[allow(clippy::too_many_arguments)]
fn try_load_step(
    model: &Model,
    dofmap: &DofMap,
    reducer: &Reducer,
    behaviors: &mut [Box<dyn ElementBehavior>],
    f_ext: &[f64],
    absolute_loads: &[Vec<MemberLoad>],
    phase: &str,
    total_disp: &mut [f64],
    st: &mut SolverState,
    steel_limits: Option<&SteelLimits>,
    wall_step: Option<WallStep<'_, '_>>,
) -> Result<LoadStepOutcome, ElementUpdateError> {
    let snapshot = StateSnapshot::capture(behaviors);
    match newton_converge(
        model,
        dofmap,
        reducer,
        behaviors,
        f_ext,
        absolute_loads,
        phase,
        total_disp,
        st,
        wall_step.as_ref().is_some_and(|step| step.upper.is_none()),
    ) {
        Ok(Some(increment)) => {
            if let Some(step) = wall_step.as_ref().filter(|s| s.target.is_enabled()) {
                let trial: Vec<_> = total_disp
                    .iter()
                    .zip(&increment)
                    .map(|(u, du)| u + du)
                    .collect();
                if step
                    .recorder
                    .exceeds_target(model, dofmap, &trial, step.target)
                {
                    snapshot.restore(behaviors);
                    return Ok(LoadStepOutcome::TargetOver);
                }
            }
            let checks = match steel_checks(model, behaviors, steel_limits) {
                Ok(checks) => checks,
                Err(error) => {
                    snapshot.restore(behaviors);
                    return Err(error);
                }
            };
            if let Some(reason) = steel_limit_reason(behaviors, &checks) {
                snapshot.restore(behaviors);
                return Ok(LoadStepOutcome::SteelLimit(reason));
            }
            if !st.rc_wall.trial_issues.is_empty() {
                snapshot.restore(behaviors);
                return Ok(LoadStepOutcome::WallOutsideRange(std::mem::take(
                    &mut st.rc_wall.trial_issues,
                )));
            }
            let wall_break = match wall_trial_outcome(
                model,
                dofmap,
                behaviors,
                total_disp,
                &increment,
                &st.rc_wall,
                wall_step,
            ) {
                Ok(Ok(wall_break)) => wall_break,
                Ok(Err(upper)) => {
                    snapshot.restore(behaviors);
                    return Ok(LoadStepOutcome::WallOver(upper));
                }
                Err(error) => {
                    snapshot.restore(behaviors);
                    return Err(ElementUpdateError::Other(error));
                }
            };
            for behavior in behaviors.iter_mut() {
                behavior.commit_state();
            }
            for (disp, delta) in total_disp.iter_mut().zip(increment) {
                *disp += delta;
            }
            Ok(LoadStepOutcome::Confirmed(checks, wall_break))
        }
        failed => {
            snapshot.restore(behaviors);
            failed.map(|_| LoadStepOutcome::NotConverged)
        }
    }
}

fn wall_trial_outcome(
    model: &Model,
    dofmap: &DofMap,
    behaviors: &[Box<dyn ElementBehavior>],
    total_disp: &[f64],
    increment: &[f64],
    shear: &RcWallShearSystem,
    step: Option<WallStep<'_, '_>>,
) -> Result<Result<Option<WallFailure>, RcWallShearUpper>, String> {
    let walls = &shear.trial;
    let crossed: Vec<_> = walls
        .iter()
        .filter(|wall| wall.excess_n() > 0.0)
        .map(|wall| wall.wall)
        .collect();
    let Some(step) = step else {
        if walls.iter().any(|wall| wall.excess_n() >= 0.0) {
            return Err("初期載荷でRC耐力壁がせん断終局に到達しました".into());
        }
        return Ok(Ok(None));
    };
    let near: Vec<_> = walls
        .iter()
        .filter(|wall| match step.upper {
            None => wall.excess_n() == 0.0,
            Some(upper) => {
                wall.at_ultimate() && upper.walls.iter().any(|trial| trial.wall == wall.wall)
            }
        })
        .collect();
    if step.brittle.is_none() && crossed.is_empty() && near.is_empty() {
        return Ok(Ok(None));
    }
    let disp: Vec<_> = total_disp
        .iter()
        .zip(increment)
        .map(|(u, du)| u + du)
        .collect();
    let mut members = Vec::new();
    let mut reached = Vec::new();
    let mut member_layers = Vec::new();
    let mut over = false;
    if let Some((selection, check)) = step.brittle {
        members = step
            .recorder
            .trial_members(step.lambda, model, dofmap, behaviors, &disp)?;
        let ratios = check(model, &members, selection)?;
        if ratios.len() != selection.members.len()
            || ratios.iter().any(|r| !r.is_finite() || *r < 0.)
        {
            return Err("指定部材のせん断耐力比が不正です".into());
        }
        over = ratios.iter().any(|r| *r > 1.0);
        if !over && ratios.iter().any(|r| *r >= 1.0 - STATIC_NEWTON.tol) {
            let upper = step
                .upper
                .map(|u| check(model, &u.members, selection))
                .transpose()?;
            for (i, member) in selection.members.iter().enumerate() {
                if reached_brittle(ratios[i], upper.as_ref().and_then(|u| u.get(i).copied())) {
                    reached.push(member.elem);
                    member_layers.push(member.layer);
                }
            }
        }
        if !over && reached.is_empty() && crossed.is_empty() && near.is_empty() {
            return Ok(Ok(None));
        }
    }
    let cuts = step
        .recorder
        .trial_cuts(step.lambda, model, dofmap, behaviors, &disp)?;
    if over || !crossed.is_empty() {
        return Ok(Err(RcWallShearUpper {
            members,
            run_id: step.recorder.run.run_id.clone(),
            lambda: step.lambda,
            axial_tolerance_n: shear.axial_tolerance_n,
            walls: shear
                .trial_faces
                .iter()
                .filter(|trial| crossed.contains(&trial.wall))
                .cloned()
                .collect(),
            cuts,
        }));
    }
    let mut layers = Vec::new();
    for layer in near.iter().map(|wall| wall.layer).chain(member_layers) {
        let (force, tolerance) = cuts
            .get(layer)
            .ok_or("対象層に切断面応答がありません")?
            .balanced_shear()?;
        if let Some(upper) = step.upper {
            let (upper_force, upper_tolerance) = upper
                .cuts
                .get(layer)
                .ok_or("終局超過時の層切断面応答がありません")?
                .balanced_shear()?;
            if (upper_force - force).abs() > tolerance.min(upper_tolerance) {
                return Ok(Ok(None));
            }
        }
    }
    for wall in &near {
        layers.push(wall.layer);
    }
    layers.sort_unstable();
    layers.dedup();
    Ok(Ok(Some(WallFailure {
        members: reached,
        event: RcWallShearBreak {
            step: step.recorder.next_step(),
            layers,
            walls: near.iter().map(|wall| wall.wall).collect(),
        },
        upper: step.upper.cloned(),
    })))
}

pub(super) fn reached_brittle(ratio: f64, upper: Option<f64>) -> bool {
    ratio == 1.0
        || ((1.0 - STATIC_NEWTON.tol..1.0).contains(&ratio) && upper.is_some_and(|r| r > 1.0))
}

fn steel_checks(
    model: &Model,
    behaviors: &[Box<dyn ElementBehavior>],
    limits: Option<&SteelLimits>,
) -> Result<Vec<SteelLimitCheck>, ElementUpdateError> {
    let Some(limits) = limits.filter(|_| {
        behaviors
            .iter()
            .any(|behavior| behavior.steel_end_plasticity().is_some())
    }) else {
        return Ok(Vec::new());
    };
    let responses = super::geom::member_recording_responses(model, behaviors)
        .map_err(ElementUpdateError::Other)?;
    let mut checks = limits.evaluate(&responses);
    for (element, behavior) in model.elements.iter().zip(behaviors) {
        let Some(ends) = behavior.steel_end_shear_bending() else {
            continue;
        };
        let directions = if matches!(
            model
                .element_section(element)
                .and_then(|section| section.shape.as_ref()),
            Some(sepika_core::section_shape::SectionShape::SteelPipe { .. })
        ) {
            ["せん断合力", ""]
        } else {
            ["z曲げ面", "y曲げ面"]
        };
        for (end_name, status) in ["i端", "j端"].into_iter().zip(ends) {
            for ((axis, ratio), factor) in directions
                .into_iter()
                .zip(status.guideline_ratio)
                .zip(status.reduction)
            {
                if ratio.is_some() || factor < 1.0 {
                    let mut detail = format!("{end_name} {axis}");
                    if factor < 1.0 {
                        detail.push_str(&format!(" 曲げ耐力の低減係数 {factor:.3}"));
                    }
                    checks.push(SteelLimitCheck {
                        member: element.id,
                        interval_mm: None,
                        kind: SteelLimitKind::ShearGuidelineRatio,
                        ratio,
                        detail,
                        stop_at_capacity: false,
                        ends: [false; 2],
                    });
                }
            }
            if status.short_span_warning {
                checks.push(SteelLimitCheck {
                    member: element.id,
                    interval_mm: None,
                    kind: SteelLimitKind::ShortShearSpanWarning,
                    ratio: None,
                    detail: format!("{end_name} 強軸曲げ"),
                    stop_at_capacity: false,
                    ends: [false; 2],
                });
            }
            if let Some(reason) = status.issue {
                checks.push(SteelLimitCheck {
                    member: element.id,
                    interval_mm: None,
                    kind: SteelLimitKind::ShearWithBending,
                    ratio: None,
                    detail: format!("{end_name} {reason}"),
                    stop_at_capacity: false,
                    ends: [false; 2],
                });
            }
        }
    }
    Ok(checks)
}

fn steel_limit_reason(
    behaviors: &[Box<dyn ElementBehavior>],
    checks: &[SteelLimitCheck],
) -> Option<String> {
    checks.iter().find_map(|check| {
        if matches!(check.kind, SteelLimitKind::BeamPlasticBracing) {
            return None;
        }
        let plastic_before_limit = behaviors
            .get(check.member.index())
            .and_then(|behavior| behavior.steel_end_plasticity())
            .is_some_and(|ends| {
                ends.iter()
                    .zip(check.ends)
                    .any(|(end, restricted)| restricted && end.has_plastic_rotation_increment())
            });
        let capacity_reached = check.stop_at_capacity && check.ratio.is_some_and(|r| r >= 1.0);
        (capacity_reached || plastic_before_limit).then(|| {
            let label = check.member.0;
            let reason = match check.kind {
                SteelLimitKind::ColumnStrength => "柱の部材耐力への到達",
                SteelLimitKind::ColumnPlasticRotation => "柱の塑性回転条件を満たさない",
                _ => check.kind.label(),
            };
            let interval = check.interval_mm.map_or(String::new(), |[start, end]| {
                format!("（実材軸上 {start:.1}–{end:.1} mm）")
            });
            format!("部材ID {label}{interval} {reason}。{}", check.detail)
        })
    })
}

/// 固定外力 `f_ext` に対する Newton 反復。
///
/// 収束判定は力の相対ノルム r < tol·max(|f_ext|, 1)（規約は [`STATIC_NEWTON`]）。
/// 収束したらステップ内の全 Newton 修正量の累積を `Some` で返し、
/// 収束しなければ `Ok(None)`。要素の更新失敗は原因を含む `Err` を返す。
#[allow(clippy::too_many_arguments)]
fn newton_converge(
    model: &Model,
    dofmap: &DofMap,
    reducer: &Reducer,
    behaviors: &mut [Box<dyn ElementBehavior>],
    f_ext: &[f64],
    absolute_loads: &[Vec<MemberLoad>],
    phase: &str,
    total_disp_base: &[f64],
    st: &mut SolverState,
    resolve_increment: bool,
) -> Result<Option<Vec<f64>>, ElementUpdateError> {
    let mut step_du_free = vec![0.0; total_disp_base.len()];
    apply_du_trial_with_member_loads(model, dofmap, behaviors, &step_du_free, absolute_loads)
        .map_err(|e| e.with_context(format!("{phase}・初期荷重更新")))?;
    reducer.reduce_f_into(f_ext, &mut st.f_ext_red);
    let force_scale = l2_norm(&st.f_ext_red).max(1.0);
    let axial_tolerance_n = STATIC_NEWTON.tol * force_scale;
    st.rc_wall.update(model, behaviors, axial_tolerance_n)?;
    for iter in STATIC_NEWTON.iters() {
        let k_free = assemble_k_cached(model, dofmap, behaviors, &mut st.k_free_cache);
        let k_red = reducer.reduce_k_cached(&k_free, &mut st.k_red_cache);
        let mut f_int = compute_f_int(model, dofmap, behaviors);
        let u_trial: Vec<f64> = total_disp_base
            .iter()
            .zip(step_du_free.iter())
            .map(|(&t, &s)| t + s)
            .collect();
        add_support_spring_f_int(model, dofmap, &u_trial, &mut f_int);
        let r_free: Vec<f64> = f_ext.iter().zip(f_int.iter()).map(|(e, i)| e - i).collect();
        reducer.reduce_f_into(&r_free, &mut st.r_red);
        let r_norm = l2_norm(&st.r_red);
        // 荷重を二分したとき、外力全体の許容差だけで変位増分ゼロを確定しない。
        if (!resolve_increment || iter > 0 || r_norm == 0.0)
            && STATIC_NEWTON.converged(r_norm, force_scale)
        {
            return Ok(Some(step_du_free));
        }
        if st.solver.factorize(&k_red).is_err() {
            return Ok(None);
        }
        if st.solver.solve_into(&st.r_red, &mut st.du_red).is_err() {
            return Ok(None);
        }
        reducer.expand_u_into(&st.du_red, &mut st.du_free);
        if st.du_free.iter().any(|value| !value.is_finite()) {
            return Ok(None);
        }
        for (acc, &d) in step_du_free.iter_mut().zip(st.du_free.iter()) {
            *acc += d;
        }
        if step_du_free.iter().any(|value| !value.is_finite()) {
            return Ok(None);
        }
        apply_du_trial_with_member_loads(model, dofmap, behaviors, &st.du_free, absolute_loads)
            .map_err(|e| e.with_context(format!("{phase}・Newton={iter}")))?;
        st.rc_wall.update(model, behaviors, axial_tolerance_n)?;
    }
    Ok(None)
}
