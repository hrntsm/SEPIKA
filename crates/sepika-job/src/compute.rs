//! 各解析の純粋計算（所有モデル＋解析条件 → 結果）。
//!
//! いずれも `&self` を取らない自由関数で、GUI の状態に触れない。
//! 渡すモデルは [`crate::prepare::prepare_model_for_analysis`] で前処理済み
//! （剛域・仕口パネル・DL/LL/EX/EY 同期）であること。
//! 壁の解析要素は入力の `Model` に存在しない生成物のため、各公開関数は
//! 受け取った `model` を壁展開してから解く（呼び出し側に展開を要求しない）。

use crate::error::{JobError, JobResult};
use crate::settings::{AnalysisSettings, ThDampingModel};
use sepika_core::ids::LoadCaseId;
use sepika_core::model::LoadCaseKind;
use sepika_solver::statics::analysis::Analysis;

/// 壁展開前に壁の主材料・壁属性・ダンパー特性の参照を検査する。
pub(crate) fn expand_walls(
    model: sepika_core::model::Model,
) -> JobResult<(
    sepika_core::model::Model,
    sepika_core::wall_expand::WallExpansionIndex,
)> {
    model
        .validate_wall_primary_materials()
        .map_err(JobError::InvalidInput)?;
    model
        .check_wall_layout_analysis()
        .map_err(JobError::InvalidInput)?;
    model
        .validate_wall_attr_refs()
        .map_err(|e| JobError::InvalidInput(e.to_string()))?;
    model
        .validate_damper_attr_refs()
        .map_err(|e| JobError::InvalidInput(e.to_string()))?;
    let (model, wall_index, _) = sepika_core::wall_expand::expand_wall_elements_owned(model);
    Ok((model, wall_index))
}

pub(crate) fn dynamic_solve_error(error: sepika_math::solver::SolveError) -> JobError {
    match error {
        sepika_math::solver::SolveError::InvalidInput(message) => JobError::InvalidInput(message),
        other => JobError::Solve(other.to_string()),
    }
}

#[cfg(test)]
#[test]
fn 動的solverの入力不備は公開ジョブでも入力不備の分類を維持する() {
    let error = dynamic_solve_error(sepika_math::solver::SolveError::InvalidInput(
        "質量不備".into(),
    ));
    assert!(matches!(error, JobError::InvalidInput(message) if message == "質量不備"));
    assert!(matches!(
        dynamic_solve_error(sepika_math::solver::SolveError::NotPositiveDefinite),
        JobError::Solve(_)
    ));
}

pub use sepika_solver::statics::analysis::missing_seismic_horizontal_load;

/// 線形静的解析。前処理を通したモデルを渡すこと。
pub fn compute_linear_static(
    model: sepika_core::model::Model,
    lc: LoadCaseId,
) -> JobResult<sepika_solver::statics::linear::StaticOnce> {
    model
        .validate_load_case_ids()
        .map_err(JobError::InvalidInput)?;
    if let Some(case) = model.load_cases.iter().find(|case| case.id == lc) {
        case.validate_standard_seismic_loads()
            .map_err(JobError::InvalidInput)?;
        if missing_seismic_horizontal_load(case) {
            sepika_solver::statics::analysis::validate_basement_ground(&model)
                .map_err(dynamic_solve_error)?;
            return Err(JobError::InvalidInput(format!(
                "荷重ケース「{}」の Ai 地震水平力を再生成できていません。準備計算の条件を修正し、Ai 地震力を再生成してください。",
                case.name
            )));
        }
    }
    let (model, _) = expand_walls(model)?;
    match Analysis::prepare(&model) {
        Ok(analysis) => {
            let mut result = analysis
                .linear_static(lc)
                .map_err(|e| JobError::Solve(format!("{e:?}")))?;
            if let Some(case) = model
                .load_cases
                .iter()
                .find(|case| case.id == lc && case.kind == LoadCaseKind::Seismic)
            {
                crate::parallel_seismic::add_seismic_responses(
                    &model,
                    &analysis,
                    std::iter::once((case, &mut result)),
                );
            }
            Ok(result)
        }
        Err(e) => Err(JobError::Prepare(format!("{e:?}"))),
    }
}

/// 固有値解析。前処理を通したモデルを渡すこと。
pub fn compute_eigen(
    model: sepika_core::model::Model,
    n_modes: usize,
) -> JobResult<sepika_solver::dynamic::eigen::ModalResult> {
    model
        .validate_load_case_ids()
        .map_err(JobError::InvalidInput)?;
    model
        .validate_wall_primary_materials()
        .map_err(JobError::InvalidInput)?;
    crate::weight_preparation::require_current_generated_mass(&model)?;
    model
        .validate_wall_weight_generation()
        .map_err(JobError::InvalidInput)?;
    model
        .validate_damper_mass_placement()
        .map_err(JobError::InvalidInput)?;
    let (model, _) = expand_walls(model)?;
    match Analysis::prepare(&model) {
        Ok(analysis) => analysis.eigen(n_modes).map_err(dynamic_solve_error),
        Err(e) => Err(JobError::Prepare(format!("{e:?}"))),
    }
}

/// 地震静的（Ai 分布）解析。前処理を通したモデルを渡すこと。
pub fn compute_seismic(
    model: sepika_core::model::Model,
    cfg: sepika_solver::statics::analysis::SeismicCfg,
    t: f64,
) -> JobResult<sepika_solver::statics::linear::StaticOnce> {
    let model = prepare_seismic_model(model)?;
    seismic_response(&model, cfg, t, true)
}

fn prepare_seismic_model(model: sepika_core::model::Model) -> JobResult<sepika_core::model::Model> {
    model
        .validate_load_case_ids()
        .map_err(JobError::InvalidInput)?;
    expand_walls(model).map(|(model, _)| model)
}

fn seismic_response(
    model: &sepika_core::model::Model,
    cfg: sepika_solver::statics::analysis::SeismicCfg,
    period_s: f64,
    include_story_metrics: bool,
) -> JobResult<sepika_solver::statics::linear::StaticOnce> {
    let analysis = Analysis::prepare(model).map_err(|e| JobError::Prepare(format!("{e:?}")))?;
    let (mut result, case) = analysis
        .seismic_static_with_period_and_case(cfg, period_s)
        .map_err(|e| JobError::Solve(format!("{e:?}")))?;
    if include_story_metrics {
        crate::parallel_seismic::add_seismic_responses(
            model,
            &analysis,
            std::iter::once((&case, &mut result)),
        );
    }
    Ok(result)
}

/// 前処理済みモデルから指定方向の地震静的解析（Ai 用周期 [s]）だけで二次元線形質点系を生成する。
/// 既に EX・EY がある場合は関連する静的結果を [`crate::build_lumped_mass`] に渡して再利用する。
pub fn build_linear_planar_lumped_mass(
    model: sepika_core::model::Model,
    model_type: sepika_solver::dynamic::lumped_mass::LumpedMassType,
    cfg: sepika_solver::statics::analysis::SeismicCfg,
    period_s: f64,
) -> JobResult<sepika_solver::dynamic::lumped_mass::LumpedMassModel> {
    use sepika_solver::dynamic::lumped_mass::{LumpedStiffnessSource, StickDim};
    use sepika_solver::statics::analysis::SeismicDir;
    let model = prepare_seismic_model(model)?;
    let response = seismic_response(&model, cfg, period_s, false)?;
    let defaults = AnalysisSettings::default();
    crate::build_lumped_mass(crate::LumpedMassBuildInput {
        model_type,
        model: &model,
        dim: StickDim::Planar,
        source: LumpedStiffnessSource::StoryQd,
        dir: cfg.dir,
        nonlinear: false,
        secant_ratio: defaults.lumped_secant_ratio,
        target_drift_angle: defaults.lumped_target_drift_angle,
        res_x: (cfg.dir == SeismicDir::X).then_some(&response),
        res_y: (cfg.dir == SeismicDir::Y).then_some(&response),
        po_x: None,
        po_y: None,
    })
}

fn sync_standard_seismic_cases(
    model: &mut sepika_core::model::Model,
    cfg: &AnalysisSettings,
) -> JobResult<()> {
    let seismic = crate::auto_loads::compute_seismic_auto_load_cases(model, cfg, None);
    if seismic.cases.len() != 2 {
        return Err(JobError::InvalidInput(seismic.notices.join("、")));
    }
    crate::auto_loads::apply_auto_load_cases(model, &seismic.cases);
    for expected in &seismic.cases {
        let synced = model.load_cases.iter().any(|case| {
            case.name == expected.name
                && !missing_seismic_horizontal_load(case)
                && case.auto_loads_match(&expected.nodal, &expected.member)
        });
        if !synced {
            return Err(JobError::InvalidInput(format!(
                "標準地震荷重{}を設定できません。",
                expected.name
            )));
        }
    }
    Ok(())
}

/// 鋼断面形状に鋼材以外の主材料を割り当てた線材は、重量や地震力の生成より前に停止する。
fn ensure_steel_section_primary_materials(model: &sepika_core::model::Model) -> JobResult<()> {
    if let Some(reason) = model
        .elements
        .iter()
        .find_map(|element| model.steel_section_primary_material_issue(element))
    {
        return Err(JobError::InvalidInput(reason));
    }
    Ok(())
}

/// 増分解析（プッシュオーバー）。モデルは呼び出し側で複製したものを渡すこと。
/// 剛域・仕口パネルは [`crate::prepare`] で適用済みのモデルを渡すこと。
pub fn compute_pushover(
    model: sepika_core::model::Model,
    cfg: AnalysisSettings,
) -> JobResult<sepika_solver::nonlinear::pushover::PushoverResult> {
    compute_pushover_signed(model, cfg, cfg.push_sign)
}

/// 同じ全体軸の正負加力を独立したrunとして実行する。
pub fn compute_pushover_signed(
    model: sepika_core::model::Model,
    cfg: AnalysisSettings,
    sign: sepika_solver::nonlinear::pushover::PushoverSign,
) -> JobResult<sepika_solver::nonlinear::pushover::PushoverResult> {
    run_pushover(model, cfg, sign, None)
}

pub(crate) fn run_pushover(
    mut model: sepika_core::model::Model,
    cfg: AnalysisSettings,
    sign: sepika_solver::nonlinear::pushover::PushoverSign,
    extension: Option<sepika_solver::nonlinear::pushover::WallShearExtension>,
) -> JobResult<sepika_solver::nonlinear::pushover::PushoverResult> {
    use sepika_solver::nonlinear::pushover::{pushover_with_brittle_check, PushoverError};

    model
        .validate_load_case_ids()
        .map_err(JobError::InvalidInput)?;
    ensure_steel_section_primary_materials(&model)?;
    model
        .validate_member_end_section_refs()
        .map_err(|e| JobError::InvalidInput(e.to_string()))?;
    model
        .validate_member_hysteresis_attr_refs()
        .map_err(|e| JobError::InvalidInput(e.to_string()))?;
    sync_standard_seismic_cases(&mut model, &cfg)?;
    let (work, wall_index) = expand_walls(model)?;
    Analysis::prepare(&work).map_err(|e| JobError::Prepare(e.to_string()))?;
    let dofmap = sepika_core::dof::DofMap::build(&work);
    let reducer = sepika_solver::common::constraint::Reducer::build(&work, &dofmap);
    let target = sepika_solver::nonlinear::pushover::PushoverTarget {
        min_stiffness_ratio: cfg.push_min_stiffness_ratio,
        max_disp: cfg.push_use_max_disp.then_some(cfg.push_max_disp),
        max_drift_angle: cfg
            .push_use_drift_angle
            .then_some(1.0 / cfg.push_drift_denom.max(1.0)),
    };
    let gravity_terms =
        initial_gravity_terms(&work, cfg.push_apply_long_term).map_err(JobError::InvalidInput)?;
    let mut result = pushover_with_brittle_check::<sepika_design_jp::steel::limits::SteelLimits>(
        &work,
        &dofmap,
        &reducer,
        cfg.push_dir,
        sign,
        cfg.push_steps,
        cfg.push_load_factor_limit,
        target,
        &gravity_terms,
        cfg.push_omit_gravity_bending,
        cfg.ductility_method,
        Some(sepika_design_jp::ultimate::brittle_shear_ratios),
        extension,
    )
    .map_err(|error| match error {
        PushoverError::InvalidInput(reason) => JobError::InvalidInput(reason),
        PushoverError::Analysis(reason) => JobError::Solve(reason),
        PushoverError::NonConvergence(reason) => JobError::Convergence(reason),
    })?;
    if let Some(records) = &mut result.wall_history {
        for record in records {
            record.plate = wall_index.plate_of(record.elem);
        }
    }
    Ok(result)
}

pub(crate) fn initial_gravity_terms(
    model: &sepika_core::model::Model,
    enabled: bool,
) -> Result<Vec<(sepika_core::ids::LoadCaseId, f64)>, String> {
    if enabled {
        sepika_design_jp::design_load::ultimate_gravity_terms(model)
    } else {
        Ok(Vec::new())
    }
}

fn first_angular_frequency(analysis: &Analysis<'_>) -> JobResult<f64> {
    let modal = analysis.eigen(1).map_err(dynamic_solve_error)?;
    match modal.omega2.first() {
        Some(&w2) if w2 > 0.0 => Ok(w2.sqrt()),
        _ => Err(JobError::InvalidInput(
            "固有値が得られず減衰を設定できません。".to_string(),
        )),
    }
}

/// 時刻歴応答解析。減衰モデル・積分法は `cfg` に従う。前処理を通したモデルを渡すこと。
pub fn compute_time_history(
    model: sepika_core::model::Model,
    cfg: AnalysisSettings,
    wave: sepika_solver::dynamic::timehistory::GroundMotion,
) -> JobResult<sepika_solver::dynamic::timehistory::ResponseResult> {
    model
        .validate_load_case_ids()
        .map_err(JobError::InvalidInput)?;
    ensure_steel_section_primary_materials(&model)?;
    if cfg.th_nonlinear {
        model
            .validate_member_end_section_refs()
            .map_err(|e| JobError::InvalidInput(e.to_string()))?;
        model
            .validate_member_hysteresis_attr_refs()
            .map_err(|e| JobError::InvalidInput(e.to_string()))?;
    }
    model
        .validate_wall_primary_materials()
        .map_err(JobError::InvalidInput)?;
    crate::weight_preparation::require_current_generated_mass(&model)?;
    model
        .validate_wall_weight_generation()
        .map_err(JobError::InvalidInput)?;
    model
        .validate_damper_mass_placement()
        .map_err(JobError::InvalidInput)?;
    let (mut model, _) = expand_walls(model)?;
    sepika_element::factory::ensure_wall_side_column_analysis(
        &model,
        cfg.th_nonlinear
            .then_some(sepika_core::model::AnalysisKind::TimeHistory),
        if cfg.th_nonlinear {
            "非線形時刻歴解析"
        } else {
            "線形時刻歴解析"
        },
        Some(sepika_element::behavior::MassOption::Consistent),
    )
    .map_err(JobError::InvalidInput)?;
    if cfg.th_nonlinear && sepika_solver::nonlinear::needs_wall_reference(&model) {
        sync_standard_seismic_cases(&mut model, &cfg)?;
    }
    let analysis = Analysis::prepare(&model).map_err(|e| JobError::Prepare(e.to_string()))?;
    let damping = time_history_damping(&analysis, cfg)?;
    let mut newmark = cfg.th_method.config();
    newmark.dt = cfg.integration_dt_s(wave.dt);
    if newmark.dt == 0.0 {
        return Err(JobError::InvalidInput(
            "積分刻みには正の値が必要です。".into(),
        ));
    }
    if cfg.th_nonlinear {
        compute_nonlinear_time_history(&model, cfg, wave, newmark, damping)
    } else {
        let record_every = (cfg.th_record_every > 0).then_some(cfg.th_record_every);
        analysis
            .time_history(&wave, newmark, damping, record_every)
            .map_err(dynamic_solve_error)
    }
}

impl AnalysisSettings {
    fn proportional_basis(&self) -> Option<sepika_solver::dynamic::damping::StiffnessKind> {
        use sepika_solver::dynamic::damping::StiffnessKind;
        match self.th_damping_model {
            ThDampingModel::StiffnessProportional => Some(StiffnessKind::Initial),
            ThDampingModel::TangentAlpha1 => Some(StiffnessKind::Tangent),
            ThDampingModel::TangentH1 => Some(StiffnessKind::TangentConstantH),
            ThDampingModel::Rayleigh | ThDampingModel::Modal => None,
        }
    }

    pub fn damping_diagnostic(&self) -> Option<sepika_core::diagnostic::Diagnostic> {
        self.proportional_basis()?
            .diagnostic(self.th_nonlinear, self.th_damping)
    }
}

pub(crate) fn time_history_damping(
    analysis: &Analysis<'_>,
    cfg: AnalysisSettings,
) -> JobResult<sepika_solver::dynamic::damping::Damping> {
    Ok(match cfg.th_damping_model {
        ThDampingModel::StiffnessProportional
        | ThDampingModel::TangentAlpha1
        | ThDampingModel::TangentH1 => {
            let omega1 = first_angular_frequency(analysis)?;
            sepika_solver::dynamic::damping::Damping::StiffnessProportional {
                h: cfg.th_damping,
                omega: omega1,
                basis: cfg.proportional_basis().expect("剛性比例減衰"),
            }
        }
        ThDampingModel::Rayleigh => {
            let modal = match analysis.eigen(2) {
                Ok(m) => m,
                Err(e) => return Err(dynamic_solve_error(e)),
            };
            let (w1, w2) = match (modal.omega2.first(), modal.omega2.get(1)) {
                (Some(&a), Some(&b)) if a > 0.0 && b > 0.0 => (a.sqrt(), b.sqrt()),
                _ => {
                    return Err(JobError::InvalidInput(
                        "Rayleigh 減衰には 2 次までの固有値が必要です（モード数を確保できませんでした）。"
                            .to_string(),
                    ));
                }
            };
            sepika_solver::dynamic::damping::Damping::Rayleigh {
                h1: cfg.th_damping,
                w1,
                h2: cfg.th_h2,
                w2,
            }
        }
        ThDampingModel::Modal => {
            let mut modal = None;
            for k in (1..=6).rev() {
                if let Ok(m) = analysis.eigen(k) {
                    if !m.shapes.is_empty() {
                        modal = Some(m);
                        break;
                    }
                }
            }
            let modal = modal.ok_or_else(|| {
                JobError::InvalidInput("固有値が得られず減衰を設定できません。".to_string())
            })?;
            let omegas: Vec<f64> = modal
                .omega2
                .iter()
                .map(|&w2| if w2 > 0.0 { w2.sqrt() } else { 0.0 })
                .collect();
            let ratios = vec![cfg.th_damping; modal.shapes.len()];
            sepika_solver::dynamic::damping::Damping::modal(&modal.shapes, &omegas, &ratios)
        }
    })
}

/// 非線形時刻歴応答解析（[`compute_time_history`] の非線形分岐）。
/// `DampingAccumulation` は既定を用いる。
fn compute_nonlinear_time_history(
    model: &sepika_core::model::Model,
    cfg: AnalysisSettings,
    wave: sepika_solver::dynamic::timehistory::GroundMotion,
    newmark: sepika_solver::dynamic::timehistory::NewmarkCfg,
    damping: sepika_solver::dynamic::damping::Damping,
) -> JobResult<sepika_solver::dynamic::timehistory::ResponseResult> {
    let elements = sepika_element::factory::prepare_nonlinear_elements(
        model,
        sepika_core::model::AnalysisKind::TimeHistory,
    )
    .map_err(|e| {
        JobError::InvalidInput(format!("非線形時刻歴（部材耐力を算定できません）:\n{e}"))
    })?;
    let dofmap = sepika_core::dof::DofMap::build(model);
    let reducer = sepika_solver::common::constraint::Reducer::build(model, &dofmap);
    let n_indep = reducer.n_indep;
    let init = vec![0.0; n_indep];
    let record_every = (cfg.th_record_every > 0).then_some(cfg.th_record_every);
    let gravity_terms =
        initial_gravity_terms(model, cfg.th_apply_long_term).map_err(JobError::InvalidInput)?;
    let nl_cfg = sepika_solver::dynamic::timehistory::NonlinearThCfg {
        newton: sepika_solver::common::newton::NewtonCriteria::new(cfg.th_max_iter, cfg.th_tol),

        gravity_terms: &gravity_terms,
        record_every,
    };
    sepika_solver::dynamic::timehistory::nonlinear_time_history_with_prepared_elements(
        elements,
        &dofmap,
        &reducer,
        &wave,
        &newmark,
        &damping,
        sepika_solver::dynamic::damping::DampingAccumulation::default(),
        &init,
        &init,
        nl_cfg,
        None,
    )
    .map_err(|e| match e {
        sepika_math::solver::SolveError::InvalidInput(message) => JobError::InvalidInput(message),
        other => JobError::Convergence(other.to_string()),
    })
}

/// 質点系（固有値。`accel` があれば時刻歴も）。
/// 3 次元は EX と EY の両方が必須。
pub fn compute_lumped_mass(
    model: sepika_core::model::Model,
    cfg: AnalysisSettings,
    res_x: Option<sepika_solver::statics::linear::StaticOnce>,
    res_y: Option<sepika_solver::statics::linear::StaticOnce>,
    po_x: Option<sepika_solver::nonlinear::pushover::PushoverResult>,
    po_y: Option<sepika_solver::nonlinear::pushover::PushoverResult>,
    accel: Option<&[f64]>,
) -> JobResult<sepika_solver::dynamic::lumped_mass::LumpedMassResult> {
    model
        .validate_load_case_ids()
        .map_err(JobError::InvalidInput)?;
    let (model, _) = expand_walls(model)?;
    let lm = crate::lumped_mass::build_lumped_mass(crate::lumped_mass::LumpedMassBuildInput {
        model_type: cfg.lumped_mass_type,
        model: &model,
        dim: cfg.lumped_dim,
        source: cfg.lumped_stiffness_source(),
        dir: cfg.lumped_dir,
        nonlinear: cfg.lumped_nonlinear,
        secant_ratio: cfg.lumped_secant_ratio,
        target_drift_angle: cfg.lumped_target_drift_angle,
        res_x: res_x.as_ref(),
        res_y: res_y.as_ref(),
        po_x: po_x.as_ref(),
        po_y: po_y.as_ref(),
    })?;
    let n_modes = cfg.lumped_n_modes.max(1);
    let (modal, response) = if let Some(a) = accel {
        let dt_s = cfg.integration_dt_s(cfg.lumped_th_dt);
        let accel =
            sepika_solver::dynamic::timehistory::integration_accel(a, cfg.lumped_th_dt, dt_s)
                .map_err(dynamic_solve_error)?;
        let (modal, resp) = sepika_solver::dynamic::lumped_mass::lumped_mass_response_with_modes(
            &lm,
            n_modes,
            &accel,
            dt_s,
            cfg.th_method,
            sepika_solver::dynamic::damping::StiffnessDamping {
                h: cfg.lumped_th_damping,
                basis: cfg.lumped_damping_basis,
            },
        )
        .map_err(|e| JobError::Solve(e.to_string()))?;
        if !lm.stories.is_empty() && resp.time.is_empty() {
            return Err(JobError::Solve(
                "質点系時刻歴を解けませんでした。質量または回転慣性を確認してください".into(),
            ));
        }
        (modal, Some(resp))
    } else {
        (
            sepika_solver::dynamic::lumped_mass::lumped_mass_eigen(&lm, n_modes)
                .map_err(|e| JobError::Solve(e.to_string()))?,
            None,
        )
    };
    Ok(sepika_solver::dynamic::lumped_mass::LumpedMassResult {
        model: lm,
        modal,
        response,
    })
}

#[cfg(test)]
mod static_settings_tests {
    use super::*;
    include!(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../sepika-solver/tests/support/static_analysis_model.rs"
    ));

    #[test]
    fn production_static_job_adopts_column_and_brace_settings() {
        use sepika_core::model::ElementKind;
        for kind in [ElementKind::Beam, ElementKind::Brace] {
            let mut model = scalar_model(kind);
            model.stress_cfg.no_long_axial_column = true;
            model.stress_cfg.no_long_axial_brace = true;
            let factor = 1e-6;
            let expected_u = -1000.0 / (200000.0 + factor * 200000.0);
            let expected_n = factor * 200000.0 * expected_u;
            let result = compute_linear_static(model, LoadCaseId(0)).unwrap();
            assert!((result.disp[1][2] / expected_u - 1.0).abs() < 1e-10);
            assert!((result.member_forces[0].1.at[0].1[0] / expected_n - 1.0).abs() < 1e-10);
        }
    }
}
