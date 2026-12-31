//! 解析前処理（モデルを解ける状態へ整える）。
//!
//! **解析の直前に必ず通すこと。** 前処理を省くと、仕口パネルのない剛性で解いたり、
//! 地震力ゼロで増分解析したりすることになる。

use sepika_core::region_rebuild::rebuild_floor_regions;
use sepika_core::wall_region_rebuild::rebuild_wall_regions;
use sepika_core::{ids::LoadCaseId, model::Model};
use sepika_element::frame::beam::try_apply_auto_rigid_zones;
use sepika_element::springs::panel_gen::{
    apply_auto_panel_zones, validate_panel_generation_references,
};

use crate::auto_loads::{
    apply_auto_load_cases, auto_load_case_index, clear_failed_seismic_cases,
    compute_seismic_auto_load_cases, gravity_with_weights, standard_seismic_case_indices,
    sync_gravity_loads,
};
use crate::error::JobError;
use crate::settings::AnalysisSettings;

pub mod modeling;

type FrameDecision = Result<PreparedFrameMethod, PreparedFrameIssue>;

/// 部材固有の適用外と、解析条件未確定による確認不能を区別する。
#[derive(Debug)]
pub enum PreparedFrameIssue {
    Inapplicable(String),
    Unconfirmed(String),
}

impl PreparedFrameIssue {
    pub fn reason(&self) -> &str {
        match self {
            Self::Inapplicable(reason) | Self::Unconfirmed(reason) => reason,
        }
    }
}

/// 柱・大梁の方式と表示に必要な解析モデルの属性。
#[derive(Clone, Copy)]
pub struct PreparedFrameMethod {
    pub method: sepika_element::factory::FrameAnalysisMethod,
    pub wall_side_release: bool,
    pub elastic_wall_girder: bool,
    pub rigid_lengths_mm: [f64; 2],
    pub rigid_z_mm: [f64; 2],
    /// 塑性化域長 [局所 y・z][i・j 端] [mm]。
    pub plastic_zone_mm: Option<[[f64; 2]; 2]>,
    pub torsion_released: bool,
}

/// 柱・大梁の方式判定。種別間で同じ準備済みモデルを参照する。
pub struct PreparedFrameAnalysis {
    decisions: std::collections::BTreeMap<sepika_core::ids::ElemId, [FrameDecision; 3]>,
    apply_long_term: [bool; 2],
}

impl PreparedFrameAnalysis {
    /// `kind=None` は線形静的。柱・大梁以外は `None`。
    pub fn decision(
        &self,
        id: sepika_core::ids::ElemId,
        kind: Option<sepika_core::model::AnalysisKind>,
    ) -> Option<&FrameDecision> {
        use sepika_core::model::AnalysisKind;
        let i = match kind {
            None => 0,
            Some(AnalysisKind::Incremental) => 1,
            Some(AnalysisKind::TimeHistory) => 2,
        };
        self.decisions.get(&id).map(|row| &row[i])
    }

    pub fn matches_load_settings(&self, settings: &AnalysisSettings) -> bool {
        self.apply_long_term == [settings.push_apply_long_term, settings.th_apply_long_term]
    }
}

fn prepared_frame_analysis(
    model: &Model,
    settings: &AnalysisSettings,
) -> Result<PreparedFrameAnalysis, JobError> {
    use sepika_core::model::{AnalysisKind, ElementKind};
    use sepika_element::factory::{
        nonlinear_frame_analysis_decision, rc_beam_reference_load_issues,
        time_history_long_term_cases, FrameAnalysisMethod, StrengthBasis,
    };
    use sepika_element::frame::{beam, fiber, rigid_arm};
    use sepika_element::wall::side_column::SideColumnEdges;
    crate::weight_preparation::require_current_generated_mass(model)?;
    let (model, _) = crate::compute::expand_walls(model.clone())?;
    let walls = SideColumnEdges::build(&model);
    let mut elastic_issues = std::collections::BTreeMap::new();
    use sepika_solver::statics::analysis::precheck::{elastic_member_issues, IssueTargets};
    for issue in elastic_member_issues(&model) {
        if let IssueTargets::Members(ids) = issue.targets {
            for id in ids {
                elastic_issues.entry(id).or_insert_with(|| {
                    if issue.short == issue.message {
                        issue.short.clone()
                    } else {
                        format!("部材 ID {}: {}", id.0, issue.short)
                    }
                });
            }
        }
    }
    let issues_for = |cases: &[sepika_core::ids::LoadCaseId]| {
        let mut issues = std::collections::BTreeMap::new();
        for (id, reason) in rc_beam_reference_load_issues(&model, cases) {
            issues.entry(id).or_insert(reason);
        }
        issues
    };
    let increment_issues = if settings.push_apply_long_term {
        sepika_design_jp::design_load::ultimate_gravity_terms(&model)
            .map(|terms| issues_for(&terms.into_iter().map(|(id, _)| id).collect::<Vec<_>>()))
    } else {
        Ok(Default::default())
    };
    let history_issues = issues_for(&time_history_long_term_cases(
        &model,
        settings.th_apply_long_term,
    ));
    let decisions = model
        .elements
        .iter()
        .filter(|data| matches!(data.kind, ElementKind::Beam))
        .map(|data| {
            let wall_side_release = walls.release_axis(data, &model).is_some();
            let elastic_wall_girder = beam::is_elastic_wall_girder(&model, data);
            let torsion_released = beam::i_end_torsion_release(data, &model);
            let l = model.member_length(data);
            let rz = model.analysis_rigid_zone(data);
            let arms = rigid_arm::resolved_arms_mm(&rz, l);
            let kinds = [
                (None, StrengthBasis::Nominal),
                (
                    Some(AnalysisKind::Incremental),
                    StrengthBasis::MaterialStrength,
                ),
                (Some(AnalysisKind::TimeHistory), StrengthBasis::Nominal),
            ];
            (
                data.id,
                kinds.map(|(kind, basis)| {
                    if kind == Some(AnalysisKind::TimeHistory) {
                        if let Some(reason) =
                            sepika_element::factory::wall_side_column_input_issue_with_index(
                                data,
                                &model,
                                kind,
                                walls.classification(),
                            )
                        {
                            return Err(PreparedFrameIssue::Inapplicable(reason));
                        }
                    }
                    if let Some(reason) = elastic_issues.get(&data.id) {
                        return Err(PreparedFrameIssue::Inapplicable(reason.clone()));
                    }
                    let method = if let Some(kind) = kind {
                        nonlinear_frame_analysis_decision(
                            data,
                            &model,
                            kind,
                            basis,
                            walls.classification(),
                        )
                        .expect("柱・大梁は方式判定の対象")
                        .map_err(PreparedFrameIssue::Inapplicable)?
                    } else {
                        FrameAnalysisMethod::Elastic
                    };
                    let issue = match kind {
                        None => None,
                        Some(AnalysisKind::Incremental) => match &increment_issues {
                            Ok(issues) => issues.get(&data.id),
                            Err(reason)
                                if method == FrameAnalysisMethod::ConcentratedSpring
                                    && matches!(model.member_rc_beam_reference(data.id),Some(sepika_core::model::RcBeamReference::AntisymmetricHalfMemberWithoutAxialForce)) =>
                            {
                                return Err(PreparedFrameIssue::Unconfirmed(format!(
                                    "RC逆対称基準の適用可否を確認できません: {reason}"
                                )));
                            }
                            Err(_) => None,
                        },
                        Some(AnalysisKind::TimeHistory) => history_issues.get(&data.id),
                    };
                    if let Some(reason) = issue {
                        return Err(PreparedFrameIssue::Inapplicable(reason.clone()));
                    }
                    Ok(PreparedFrameMethod {
                        method,
                        wall_side_release,
                        elastic_wall_girder,
                        rigid_lengths_mm: arms[0],
                        rigid_z_mm: arms[1],
                        torsion_released,
                        plastic_zone_mm: (method == FrameAnalysisMethod::Fiber).then(|| {
                            fiber::plastic_zone_lengths_mm(
                                data,
                                &model,
                                arms.map(|[i, j]| l - i - j),
                                data.plastic_zone,
                            )
                        }),
                    })
                }),
            )
        })
        .collect();
    Ok(PreparedFrameAnalysis {
        decisions,
        apply_long_term: [settings.push_apply_long_term, settings.th_apply_long_term],
    })
}

/// 解析前処理（剛域・仕口パネル・荷重自動同期）の報告。
pub struct PrepareReport {
    pub(crate) story_weights: Result<Vec<sepika_load::story_gen::StoryWeightBreakdown>, String>,
    pub(crate) generated_seismic: Result<crate::auto_loads::GeneratedSeismic, String>,
    pub(crate) member_weights: sepika_load::self_weight::MemberWeights,
    /// 生成した仕口パネル（GUI の準備計算表が表示する）。
    pub panels: Vec<sepika_element::springs::panel_gen::GeneratedPanel>,
    /// 荷重同期で発生した注意事項（SemiPrecise で固有周期未算定など）。
    pub notices: Vec<sepika_core::diagnostic::Diagnostic>,
    /// この準備で得られた柱・大梁の方式確認に必要な共通準備の結果。
    pub frame_preparation: FramePreparation,
    /// 領域再生成で節点が削除され、節点 ID の付け直しが発生した。
    pub nodes_renumbered: bool,
}

/// 柱・大梁の方式確認に用いる共通準備の結果。
pub struct FramePreparation {
    weight_failure: Option<String>,
}

impl FramePreparation {
    /// 必要な地震用重量を再生成できなかった理由。
    pub fn weight_failure(&self) -> Option<&str> {
        self.weight_failure.as_deref()
    }

    /// この準備が出力した未変更のモデルの方式判定を返す。解析は実行しない。
    pub fn analysis(
        &self,
        model: &Model,
        settings: &AnalysisSettings,
    ) -> Result<PreparedFrameAnalysis, JobError> {
        if let Some(reason) = &self.weight_failure {
            return Err(JobError::InvalidInput(reason.clone()));
        }
        prepared_frame_analysis(model, settings)
    }
}

/// 剛域と仕口パネルを自動算定してモデルへ反映する。
/// 剛域算定は壁展開モデルに対して行い、既存要素へ書き戻す。
/// 仕口パネルは壁に依存しないため非展開モデルに対して算定する。
/// 仕口パネル生成前の参照検査に失敗した場合はモデルを変更しない。
pub fn apply_rigid_zones_and_panels(
    model: &mut Model,
) -> Result<Vec<sepika_element::springs::panel_gen::GeneratedPanel>, String> {
    model.validate_wall_primary_materials()?;
    validate_panel_generation_references(model)?;
    let rule = sepika_element::frame::beam::RigidZoneRule {
        consider_walls: model.stress_cfg.rigid_zone_consider_walls,
    };
    if let std::borrow::Cow::Owned(mut expanded) =
        sepika_core::wall_expand::with_wall_elements(model)
    {
        try_apply_auto_rigid_zones(&mut expanded, &rule)?;
        debug_assert!(
            model.elements.len() <= expanded.elements.len()
                && model
                    .elements
                    .iter()
                    .zip(expanded.elements.iter())
                    .all(|(dst, src)| dst.id == src.id),
            "壁展開後の先頭要素列の ElemId が非展開モデルと一致しない。\
             expand_wall_elements が既存要素の途中へ挿入していないか確認すること。"
        );
        for (dst, src) in model.elements.iter_mut().zip(expanded.elements.iter()) {
            dst.rigid_zone = src.rigid_zone;
        }
    } else {
        try_apply_auto_rigid_zones(model, &rule)?;
    }
    if model.stress_cfg.consider_rigid_zones {
        for e in &model.elements {
            let rz = e.rigid_zone;
            for (idx, end) in ["i", "j"].into_iter().enumerate() {
                if rz
                    .sources()
                    .iter()
                    .any(|pair| pair[idx] == sepika_core::model::ZoneSource::RequiresManual)
                {
                    return Err(format!("要素 {} の {end} 端で剛域の方向を決定できません。局所 y・z の剛域長を明示してください。",e.id.0));
                }
            }
        }
    }
    let panels = apply_auto_panel_zones(model)?;
    for e in &model.elements {
        let rz = model.analysis_rigid_zone(e);
        if e.kind == sepika_core::model::ElementKind::Beam {
            rz.validate_bending_arms(model.member_length(e), e.id)?;
        }
    }
    Ok(panels)
}

/// 解析前処理を一括で行う（剛域・仕口パネル・荷重ケースの自動同期）。
/// 失敗時の荷重の扱いは [`prepare_model`] と同じ。
pub fn prepare_model_for_analysis(
    model: &mut Model,
    settings: &AnalysisSettings,
    design_period: Option<f64>,
) -> Result<PrepareReport, JobError> {
    prepare_model(model, settings, design_period, false)
}

/// 階に依存する準備では FL・ΔSL の明示入力を要求し、不足・所属不成立時は停止する。
/// 事前の参照・断面・部材荷重方向の検査で拒否された場合、モデルを変更しない。
/// 算定に失敗した場合はエラーを返し、元モデルに同期できるケースだけを更新する。
pub fn prepare_model(
    model: &mut Model,
    settings: &AnalysisSettings,
    design_period: Option<f64>,
    initialize_stories: bool,
) -> Result<PrepareReport, JobError> {
    prepare_model_for_load_sync(
        model,
        settings,
        design_period,
        initialize_stories,
        None,
        ValidationScope::Analysis,
    )
    .0
}

pub(crate) fn prepare_linear_members(
    model: &mut Model,
    settings: &AnalysisSettings,
    review: bool,
) -> Result<PrepareReport, JobError> {
    model
        .prepare_girder_profiles()
        .map_err(JobError::InvalidInput)?;
    prepare_model_for_load_sync(
        model,
        settings,
        None,
        false,
        None,
        if review {
            ValidationScope::Review
        } else {
            ValidationScope::Segments
        },
    )
    .0
}

/// 荷重同期で割当領域の再構築前に必要な入力を検証する。キャッシュ利用時も必要。
pub fn validate_load_sync_inputs(model: &Model) -> Result<(), String> {
    validate_inputs(model, ValidationScope::LoadSync)
}

enum ValidationScope {
    LoadSync,
    Analysis,
    Segments,
    Review,
}

fn validate_inputs(model: &Model, scope: ValidationScope) -> Result<(), String> {
    if matches!(scope, ValidationScope::Segments | ValidationScope::Review) {
        model.linear_frame_topology()?;
    } else {
        model.check_frame_analysis()?;
    }
    sepika_design_jp::floor_bolt::validate_beam_bolt_inputs(model)?;
    if !matches!(scope, ValidationScope::LoadSync) {
        model.validate_wall_plate_openings()?;
        model.validate_load_case_ids()?;
        model.validate_standard_seismic_cases()?;
        model.validate_wall_primary_materials()?;
    }
    validate_panel_generation_references(model)?;
    if !matches!(scope, ValidationScope::LoadSync) {
        model.validate_member_load_directions()?;
        model
            .validate_frame_node_counts()
            .map_err(|e| e.to_string())?;
        model.validate_section_uses().map_err(|e| e.to_string())?;
    }
    model.validate_local_frames()?;
    if !matches!(scope, ValidationScope::LoadSync) {
        model
            .validate_section_properties()
            .map_err(|e| e.to_string())?;
    }
    Ok(())
}

/// 自動荷重の同期に影響する入力、生成済みの重量と荷重を識別する。
/// 精算時のみ、現在の入力に有効な設計用固有周期 [s] の有無と値を含む。
pub fn load_sync_hash(
    model: &Model,
    settings: &AnalysisSettings,
    design_period_s: impl FnOnce() -> Option<f64>,
) -> u64 {
    use crate::weight_preparation::{weight_input_key, weight_output_key, weights_are_current};
    use sepika_solver::statics::analysis::AiMode;
    use std::hash::{DefaultHasher, Hash, Hasher};

    let mut hasher = DefaultHasher::new();
    weight_input_key(model, settings.mass_method).hash(&mut hasher);
    weight_output_key(model).hash(&mut hasher);
    weights_are_current(model, settings.mass_method).hash(&mut hasher);
    for case in &model.load_cases {
        let generated = (
            case.id,
            &case.name,
            case.kind,
            case.nodal
                .iter()
                .filter(|load| load.source.is_auto())
                .collect::<Vec<_>>(),
            case.member
                .iter()
                .filter(|load| load.source.is_auto())
                .collect::<Vec<_>>(),
        );
        bincode::serialize(&generated)
            .expect("生成荷重の直列化")
            .hash(&mut hasher);
    }
    std::mem::discriminant(&settings.ai_mode).hash(&mut hasher);
    settings.z.to_bits().hash(&mut hasher);
    (settings.soil as u8).hash(&mut hasher);
    settings.c0.to_bits().hash(&mut hasher);
    if settings.ai_mode == AiMode::SemiPrecise {
        design_period_s().map(f64::to_bits).hash(&mut hasher);
    }
    hasher.finish()
}

/// 同期元と、その二次部材の取付位置・割当領域を更新した候補を対にして保持する。
pub struct LoadSync<'a> {
    source: &'a Model,
    assigned: Model,
}

impl<'a> LoadSync<'a> {
    pub fn new(source: &'a Model) -> Result<Self, String> {
        Ok(Self {
            source,
            assigned: model_with_assignments(source)?,
        })
    }

    /// 同期条件が変わらなくても、階が未生成か重量生成に失敗した場合は明示実行で再試行する。
    pub fn needs_story_generation(&self, previous: Option<&FramePreparation>) -> bool {
        self.source.stories.is_empty()
            || previous.is_none_or(|report| report.weight_failure.is_some())
    }

    /// 準備に失敗した場合も、元モデルに対する荷重の更新と拒否理由を返す。
    pub fn prepare(
        self,
        settings: &AnalysisSettings,
        design_period: Option<f64>,
        initialize_stories: bool,
    ) -> LoadSyncResult {
        let mut model = self.source.clone();
        let (report, rejected_cases) = prepare_model_for_load_sync(
            &mut model,
            settings,
            design_period,
            initialize_stories,
            Some(self.assigned),
            ValidationScope::Analysis,
        );
        LoadSyncResult {
            model,
            report,
            rejected_cases,
        }
    }
}

pub struct LoadSyncResult {
    pub model: Model,
    pub report: Result<PrepareReport, JobError>,
    pub rejected_cases: Vec<(LoadCaseId, String)>,
}

fn model_with_assignments(model: &Model) -> Result<Model, String> {
    let mut work = model.clone();
    let _ = work.anchorize_secondary_members();
    work.rebuild_assignment_regions()?;
    Ok(work)
}

fn prepare_model_for_load_sync(
    model: &mut Model,
    settings: &AnalysisSettings,
    design_period: Option<f64>,
    initialize_stories: bool,
    assigned: Option<Model>,
    scope: ValidationScope,
) -> (Result<PrepareReport, JobError>, Vec<(LoadCaseId, String)>) {
    let record_weights = matches!(scope, ValidationScope::Review);
    let record_loads = matches!(scope, ValidationScope::Segments | ValidationScope::Review);
    if let Err(error) = validate_inputs(model, scope).map_err(JobError::InvalidInput) {
        return (Err(error), Vec::new());
    }
    let story_inputs = if initialize_stories || !model.stories.is_empty() {
        model.validate_story_structure_inputs()
    } else {
        Ok(())
    };
    let error = if let Err(error) = story_inputs {
        JobError::InvalidInput(error)
    } else {
        let mut work = match assigned.map_or_else(|| model_with_assignments(model), Ok) {
            Ok(work) => work,
            Err(error) => return (Err(JobError::InvalidInput(error)), Vec::new()),
        };
        match prepare_work_model(
            &mut work,
            settings,
            design_period,
            initialize_stories,
            record_loads,
            record_weights,
        ) {
            Ok(report) => {
                *model = work;
                return (Ok(report), Vec::new());
            }
            Err(error) => {
                let seismic = compute_seismic_auto_load_cases(model, settings, design_period);
                if seismic.notices.is_empty() {
                    error
                } else {
                    JobError::InvalidInput(format!("{error}; {}", seismic.notices.join("; ")))
                }
            }
        }
    };
    invalidate_design_weights(model);
    (Err(error), sync_gravity_loads(model, None))
}

fn prepare_work_model(
    model: &mut Model,
    settings: &AnalysisSettings,
    design_period: Option<f64>,
    initialize_stories: bool,
    record_loads: bool,
    record_weights: bool,
) -> Result<PrepareReport, JobError> {
    if let Some(reason) = model
        .elements
        .iter()
        .find_map(|element| model.steel_section_primary_material_issue(element))
    {
        return Err(JobError::InvalidInput(reason));
    }
    sepika_load::floor::validate_one_way_directions(model)
        .map_err(|e| JobError::InvalidInput(e.to_string()))?;
    model
        .validate_slab_placements()
        .map_err(crate::error::JobError::InvalidInput)?;
    rebuild_floor_regions(model);
    rebuild_wall_regions(model);
    use sepika_core::diagnostic::{DiagTarget, Diagnostic};
    let mut panel_notices = Vec::new();
    {
        let explicit = std::cell::LazyCell::new(|| {
            model
                .elements
                .iter()
                .filter(|e| e.kind == sepika_core::model::ElementKind::PanelZone)
                .filter_map(|e| e.nodes.first().copied())
                .collect::<std::collections::HashSet<_>>()
        });
        let adjacency =
            std::cell::LazyCell::new(|| sepika_core::adjacency::NodeAdjacency::build(model));
        for node in &model.nodes {
            if !model.panel_mode(node.id).is_enabled() && !explicit.contains(&node.id) {
                continue;
            }
            match sepika_core::panel_zone::resolve_panel_joint(
                model,
                node.id,
                adjacency.elements_at(model, node.id),
            ) {
                Err(sepika_core::panel_zone::PanelJointError::BeamInapplicable(reason)) => {
                    let mut notice = Diagnostic::warning(
                        "D00011",
                        format!("{reason}。パネルせん断変形をモデル化できません"),
                    );
                    notice.target = Some(DiagTarget::Node(node.id));
                    panel_notices.push(notice);
                }
                Err(reason) => {
                    return Err(JobError::InvalidInput(reason.to_string()));
                }
                Ok(Some(_)) => {}
                Ok(None) => {}
            }
        }
    }
    let panels = apply_rigid_zones_and_panels(model).map_err(JobError::InvalidInput)?;
    let column_notices = sepika_design_jp::rc::check_rc_column_clear_heights(model)
        .map_err(JobError::InvalidInput)?;
    let mut member_weights = Default::default();
    let gravity = gravity_with_weights(model, record_loads.then_some(&mut member_weights))?;
    apply_auto_load_cases(model, &gravity.cases);
    let mut notices = gravity.notices;
    notices.extend(panel_notices);
    notices.extend(column_notices);
    let mut weight_preparation_failure = None;
    let mut story_weights = Err("階重量の生成記録がありません".to_string());
    let has_stories = !model.stories.is_empty() || initialize_stories;
    let cached =
        has_stories && crate::weight_preparation::weights_are_current(model, settings.mass_method);
    if has_stories && (!cached || record_weights) {
        use sepika_load::story_gen::{generate_stories_with_record, SelfWeightMode};
        let cases = crate::gravity_case_ids_for_seismic_weight(model);
        let mode = if model.load_cases.iter().any(|case| {
            case.kind == sepika_core::model::LoadCaseKind::Dead
                && case.name == sepika_core::model::DL_CASE_NAME
        }) {
            SelfWeightMode::SyncedGravityCases
        } else {
            SelfWeightMode::Density
        };
        match generate_stories_with_record(
            model,
            &cases,
            mode,
            settings.mass_method,
            record_weights,
        ) {
            Ok((generated, entries)) => {
                if !cached {
                    crate::weight_preparation::apply_generated_weights(
                        model,
                        generated,
                        settings.mass_method,
                    );
                }
                if record_weights {
                    story_weights = Ok(entries);
                }
            }
            Err(error) if cached => story_weights = Err(error),
            Err(error) => {
                let reason = format!("地震用重量を再生成できません: {error}");
                story_weights = Err(reason.clone());
                if model.story_plans.iter().any(|p| p.groups.is_some()) {
                    return Err(JobError::InvalidInput(reason));
                }
                invalidate_generated_weights(model);
                for name in [
                    sepika_core::model::EX_CASE_NAME,
                    sepika_core::model::EY_CASE_NAME,
                ] {
                    notices.push(
                        Diagnostic::warning(
                            "D04004",
                            format!("{name} の Ai 地震力を再生成できません: {reason}"),
                        )
                        .at(name),
                    );
                }
                weight_preparation_failure = Some(reason);
            }
        }
    }
    let mut generated_seismic = None;
    let mut seismic = if weight_preparation_failure.is_none() {
        crate::auto_loads::seismic_cases_with_record(model, settings, design_period, |data| {
            if record_loads {
                generated_seismic = Some(data);
            }
        })
    } else {
        crate::auto_loads::AutoLoadComputeResult {
            cases: Vec::new(),
            notices: Vec::new(),
        }
    };
    clear_failed_seismic_cases(model, &mut seismic);
    apply_auto_load_cases(model, &seismic.cases);
    let generated_seismic = generated_seismic.ok_or_else(|| {
        weight_preparation_failure
            .clone()
            .or_else(|| seismic.notices.first().map(|n| n.message.clone()))
            .unwrap_or_else(|| "標準 EX・EY の生成記録がありません".into())
    });
    notices.extend(seismic.notices);
    if let Some(warning) = model.unset_plate_assignment_warning() {
        notices.push(Diagnostic::warning("D00012", warning));
    }
    let expanded = sepika_core::wall_expand::with_wall_elements(model);
    notices.extend(
        expanded
            .elements
            .iter()
            .flat_map(|elem| sepika_element::factory::modeling_diagnostics(elem, &expanded)),
    );
    notices.extend(
        expanded
            .elements
            .iter()
            .filter_map(|elem| sepika_design_jp::steel::limits::brace_diagnostic(&expanded, elem)),
    );
    notices.extend(expanded.elements.iter().flat_map(|elem| {
        let (assumption, sections) =
            sepika_element::factory::beam_reference_diagnostics(elem, &expanded);
        assumption
            .into_iter()
            .chain(sections.into_iter().filter_map(move |section| {
                sepika_design_jp::rc::beam_reference::notice(elem.id, section)
            }))
    }));
    notices.extend(
        expanded
            .elements
            .iter()
            .filter(|elem| elem.kind == sepika_core::model::ElementKind::Wall)
            .flat_map(|elem| {
                use sepika_core::model::AnalysisKind;
                use sepika_element::factory::StrengthBasis;
                use sepika_element::wall::wall_element::WallElement;

                let incremental = WallElement::nonlinear_wall_capacity_issue(
                    elem,
                    &expanded,
                    StrengthBasis::MaterialStrength,
                    AnalysisKind::Incremental,
                );
                let time_history = WallElement::nonlinear_wall_capacity_issue(
                    elem,
                    &expanded,
                    StrengthBasis::Nominal,
                    AnalysisKind::TimeHistory,
                );
                if incremental == time_history {
                    [
                        incremental.map(|reason| {
                            Diagnostic::warning("D03001", format!("非線形解析不可: {reason}"))
                                .member(elem.id)
                                .at("非線形解析")
                        }),
                        None,
                    ]
                } else {
                    [
                        incremental.map(|reason| {
                            Diagnostic::warning("D03001", format!("増分解析不可: {reason}"))
                                .member(elem.id)
                                .at("増分解析")
                        }),
                        time_history.map(|reason| {
                            Diagnostic::warning("D03001", format!("非線形時刻歴解析不可: {reason}"))
                                .member(elem.id)
                                .at("非線形時刻歴解析")
                        }),
                    ]
                }
            })
            .flatten(),
    );
    notices.extend(
        sepika_design_jp::secondary::story_metrics::validate_additional_walls(&expanded)
            .map_err(JobError::InvalidInput)?,
    );
    Ok(PrepareReport {
        story_weights,
        generated_seismic,
        member_weights,
        panels,
        notices,
        frame_preparation: FramePreparation {
            weight_failure: weight_preparation_failure,
        },
        nodes_renumbered: false,
    })
}

/// 設計重量の準備失敗で旧階重量と標準Auto DL/EX/EYを無効化する。手入力は保持する。
pub fn invalidate_design_weights(model: &mut Model) {
    invalidate_generated_weights(model);
    clear_standard_seismic_auto(model);
    if let Some(index) = auto_load_case_index(model, sepika_core::model::DL_CASE_NAME) {
        model.load_cases[index].replace_auto_loads(Vec::new(), Vec::new());
    }
}

fn invalidate_generated_weights(model: &mut Model) {
    if model.generated_masters.is_empty() && model.seismic_weight_generation.is_none() {
        return;
    }
    let record = model.seismic_weight_generation.get_or_insert_with(|| {
        sepika_core::model::SeismicWeightGeneration {
            input_key: Vec::new(),
            output_key: Vec::new(),
            released_nodes: Vec::new(),
            calculated_weights: Vec::new(),
            automatic_node_stories: Vec::new(),
            automatic_diaphragms: Vec::new(),
            automatic_master_restraints: Vec::new(),
        }
    });
    record.input_key.clear();
    record.output_key.clear();
    record.calculated_weights.clear();
    record.released_nodes.clear();
}

/// 失敗した準備で旧自動地震力を使用させない。手入力荷重は保持する。
pub fn clear_standard_seismic_auto(model: &mut Model) {
    for (_, index) in standard_seismic_case_indices(model).into_iter().flatten() {
        let case = &mut model.load_cases[index];
        if case.kind == sepika_core::model::LoadCaseKind::Seismic {
            case.replace_auto_loads(Vec::new(), Vec::new());
        }
    }
}

#[cfg(test)]
#[path = "../tests/fixtures/steel_panel_model.rs"]
pub(crate) mod steel_panel_fixture;

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_core::ids::{ElemId, NodeId, SectionId};
    use sepika_core::model::{
        DistributionMethod, ElementData, ElementKind, EndCondition, ForceRegime, LocalAxis, Node,
        SlabPlate,
    };
    use sepika_core::section_shape::SectionShape;

    use super::steel_panel_fixture::steel_panel_model;

    #[test]
    fn 中間節点を含む大梁を未分割のまま準備計算や検定に渡さない() {
        use sepika_core::model::{AttachmentPosition, FrameConnection};
        let mut model = steel_panel_model();
        let mut point = model.nodes[0].clone();
        point.coord = [2400., 0., 3000.];
        point.id = NodeId(4);
        model.nodes.push(point);
        model.frame_connections.push(FrameConnection::Attachment {
            host: ElemId(2),
            node: NodeId(4),
            position: AttachmentPosition::FromI(2400.),
            generated: true,
        });
        let reason = validate_load_sync_inputs(&model).unwrap_err();
        assert!(reason.contains("未検証"));
        assert_eq!(
            crate::member_design::prepare_design(&mut model, true).unwrap_err(),
            reason
        );
        let err = prepare_model_for_analysis(&mut model, &AnalysisSettings::default(), None);
        assert!(matches!(err,Err(JobError::InvalidInput(s)) if s==reason));
        assert_eq!((model.elements.len(), model.nodes.len()), (3, 5));
        assert_eq!(
            model.frame_topology().unwrap().segments[&ElemId(2)][1].range_mm,
            [2400., 6000.]
        );
    }

    #[test]
    fn load_sync_tracks_manual_and_generated_loads_and_only_uses_the_precise_period() {
        use sepika_core::model::NodalLoad;
        use sepika_solver::statics::analysis::AiMode;

        let mut model = Model::with_default_load_cases();
        let mut settings = AnalysisSettings {
            ai_mode: AiMode::Approx,
            ..Default::default()
        };
        let original = load_sync_hash(&model, &settings, || panic!("略算で固有周期を参照"));
        model.load_cases[0]
            .nodal
            .push(NodalLoad::manual(NodeId(0), [1.0; 6]));
        let manual = load_sync_hash(&model, &settings, || None);
        assert_ne!(manual, original);
        model.load_cases[0]
            .nodal
            .push(NodalLoad::auto(NodeId(0), [2.0; 6]));
        let generated = load_sync_hash(&model, &settings, || None);
        assert_ne!(generated, manual);
        model.load_cases[0].nodal[1].values[2] = 3.0;
        let updated = load_sync_hash(&model, &settings, || None);
        assert_ne!(updated, generated);
        settings.c0 += 0.1;
        let seismic = load_sync_hash(&model, &settings, || None);
        assert_ne!(seismic, updated);
        settings.ai_mode = AiMode::SemiPrecise;
        let missing = load_sync_hash(&model, &settings, || None);
        let precise = load_sync_hash(&model, &settings, || Some(0.5));
        assert_ne!(missing, seismic);
        assert_ne!(precise, missing);
        assert_ne!(precise, load_sync_hash(&model, &settings, || Some(0.6)));
    }

    #[test]
    fn panel_generation_rejects_dangling_attributes_before_numbering_generated_panels() {
        use sepika_core::model::{HysteresisModel, WallAttr};

        let mut model = steel_panel_model();
        let id = ElemId(model.elements.len() as u32);
        assert!(!apply_auto_panel_zones(&mut model.clone())
            .unwrap()
            .is_empty());
        let mut dangling_damper = model.clone();
        dangling_damper.set_damper_props(id, Some(Default::default()));
        let mut dangling_wall = model.clone();
        dangling_wall.wall_attrs.push(WallAttr {
            elem: id,
            opening_area: 100_000.0,
            opening_weight: 0.0,
            slit: Default::default(),
            openings: vec![],
            finish_intensity: 0.0,
        });
        model.set_member_hysteresis(id, HysteresisModel::Retrograde);
        for (mut model, label) in [
            (model, "部材の履歴則指定"),
            (dangling_damper, "制振ダンパー属性"),
            (dangling_wall, "壁属性（開口・耐震スリット・仕上げ）"),
        ] {
            let before = model.clone();
            let expected = format!("{label} -> 部材 {}", id.0);
            for error in [
                apply_auto_panel_zones(&mut model).unwrap_err(),
                apply_rigid_zones_and_panels(&mut model).unwrap_err(),
                prepare_model_for_analysis(&mut model, &AnalysisSettings::default(), None)
                    .err()
                    .unwrap()
                    .to_string(),
            ] {
                assert!(error.contains(&expected), "{error}");
            }
            assert!(model.eq_ignoring_dofmap(&before));
        }
    }

    #[test]
    fn panel_759_public_preparation_uses_directional_column_faces() {
        let mut model = steel_panel_model();
        model.stories.clear();
        let shape = SectionShape::SteelBox {
            height: 400.0,
            width: 200.0,
            thick: 12.0,
            horizontal_thick: 12.0,
            corner_r: Some(0.0),
        };
        for id in 0..2 {
            let mut section = shape.to_section(SectionId(id), "C400x200".into());
            section.frame_use = Some(sepika_core::model::FrameSectionUse::Column);
            section.material = Some(sepika_core::ids::MaterialId(0));
            model.sections[id as usize] = section;
            model.elements[id as usize].local_axis.ref_vector = [1.0, 0.0, 0.0];
        }
        let mut far = model.nodes[3].clone();
        far.id = NodeId(4);
        far.coord = [0.0, 6000.0, 3000.0];
        model.nodes.push(far);
        let mut girder = beam(3, 0, 4);
        girder.section = Some(SectionId(2));
        model.elements.push(girder);
        model.nodes[1].restraint = sepika_core::dof::Dof6Mask::FIXED;
        model.nodes[2].restraint = sepika_core::dof::Dof6Mask::FIXED;
        model.nodes[3].restraint = sepika_core::dof::Dof6Mask::FIXED;
        model.nodes[4].restraint = sepika_core::dof::Dof6Mask::FIXED;
        prepare_model_for_analysis(&mut model, &AnalysisSettings::default(), None).unwrap();
        let actual = [
            model.elements[2].rigid_zone.panel_offset_i,
            model.elements[3].rigid_zone.panel_offset_i,
        ];
        eprintln!("#759 公開準備 C400x200 X/Y 梁 offset [mm] = {actual:?}");
        sepika_solver::statics::analysis::Analysis::prepare(&model).unwrap();
        assert_eq!(actual, [200.0, 100.0]);
        for angle in [0.001_f64, 0.37] {
            let rotate = |v: [f64; 3]| {
                [
                    angle.cos() * v[0] - angle.sin() * v[1],
                    angle.sin() * v[0] + angle.cos() * v[1],
                    v[2],
                ]
            };
            let mut rotated = model.clone();
            for section in &mut rotated.sections[..2] {
                if let Some(SectionShape::SteelBox { corner_r, .. }) = &mut section.shape {
                    *corner_r = None;
                }
            }
            for node in &mut rotated.nodes {
                node.coord = rotate(node.coord);
            }
            for member in &mut rotated.elements {
                member.local_axis.ref_vector = rotate(member.local_axis.ref_vector);
            }
            apply_rigid_zones_and_panels(&mut rotated).unwrap();
            assert!((rotated.elements[2].rigid_zone.panel_offset_i - 200.0).abs() < 1e-9);
            assert!((rotated.elements[3].rigid_zone.panel_offset_i - 100.0).abs() < 1e-9);
        }
        let mut unknown_corner = model.clone();
        for section in &mut unknown_corner.sections[..2] {
            if let Some(SectionShape::SteelBox { corner_r, .. }) = &mut section.shape {
                *corner_r = None;
            }
        }
        unknown_corner.nodes[3].coord[1] = 6e-10;
        let error = apply_rigid_zones_and_panels(&mut unknown_corner)
            .err()
            .unwrap()
            .to_string();
        assert!(error.contains("角Rが未知"), "{error}");
        let mut stale = model.clone();
        stale.elements[3].rigid_zone.panel_offset_i = 200.0;
        let error = sepika_solver::statics::analysis::Analysis::prepare(&stale)
            .err()
            .unwrap()
            .to_string();
        for text in [
            "接合部 ID 0",
            "柱 ID 0",
            "部材 ID 3",
            "必要値 100",
            "再実行",
        ] {
            assert!(error.contains(text), "{error}");
        }
        use sepika_core::dof::DofMap;
        use sepika_solver::common::constraint::Reducer;
        let dofs = DofMap::build(&stale);
        let reducer = Reducer::build(&stale, &dofs);
        let static_error = sepika_solver::statics::linear::linear_static_once(
            &stale,
            sepika_core::ids::LoadCaseId(0),
        )
        .unwrap_err()
        .to_string();
        let eigen_error = sepika_solver::dynamic::eigen::solve_eigen(&stale, &dofs, &reducer, 0)
            .unwrap_err()
            .to_string();
        let push_error = sepika_solver::nonlinear::pushover::pushover_analysis_recording::<
            sepika_design_jp::steel::limits::SteelLimits,
        >(
            &stale,
            &dofs,
            &reducer,
            sepika_solver::statics::analysis::SeismicDir::X,
            0,
            Default::default(),
            &[],
            Default::default(),
        )
        .unwrap_err();
        for error in [static_error, eigen_error, push_error] {
            assert!(error.contains("必要値 100"), "{error}");
        }
        prepare_model_for_analysis(&mut stale, &AnalysisSettings::default(), None).unwrap();
        assert_eq!(stale.elements[3].rigid_zone.panel_offset_i, 100.0);
        sepika_solver::statics::analysis::Analysis::prepare(&stale).unwrap();
        for section in stale.sections.iter_mut().take(2) {
            section.shape = Some(SectionShape::SteelH {
                height: 400.0,
                width: 200.0,
                web_thick: 12.0,
                flange_thick: 20.0,
                root_r: Some(0.0),
            });
            section.property_basis.area = sepika_core::model::PropertyBasis::Supplied;
        }
        let error = sepika_solver::statics::analysis::Analysis::prepare(&stale)
            .err()
            .unwrap()
            .to_string();
        for text in ["接合部 ID 0", "柱 ID 0", "部材 ID 3", "接合詳細"] {
            assert!(error.contains(text), "{error}");
        }
        let before = bincode::serialize(&stale.elements).unwrap();
        let error = prepare_model_for_analysis(&mut stale, &AnalysisSettings::default(), None)
            .err()
            .unwrap()
            .to_string();
        assert!(error.contains("接合詳細"), "{error}");
        assert_eq!(bincode::serialize(&stale.elements).unwrap(), before);
    }

    #[test]
    fn panel_585_invalid_lower_column_stops_public_preparation() {
        let mut model = steel_panel_model();
        model.sections[0].material = None;
        let reason =
            sepika_core::panel_zone::resolve_panel_joint(&model, NodeId(0), &model.elements)
                .unwrap_err()
                .to_string();
        assert!(reason.contains("接合部 ID 0"));
        assert!(reason.contains("柱 ID 0"));
        assert_eq!(
            apply_rigid_zones_and_panels(&mut model.clone()).unwrap_err(),
            reason
        );
        for initialize in [false, true] {
            let error = prepare_model(
                &mut model.clone(),
                &AnalysisSettings::default(),
                None,
                initialize,
            )
            .err()
            .unwrap();
            assert!(error.to_string().contains(&reason), "{error}");
        }
        let error = prepare_model_for_analysis(&mut model, &AnalysisSettings::default(), None)
            .err()
            .unwrap();
        assert!(error.to_string().contains(&reason), "{error}");
    }

    #[test]
    fn panel_728_public_preparation_rejects_invalid_adopted_g_only_when_modeling_panels() {
        use sepika_core::model::PanelZoneMode;
        let invalid_g = Some("せん断弾性係数 G は有限の正値が必要です");
        let overflow_gve = Some("強軸のせん断剛性 G・Ve は有限の正値が必要です");
        for (label, shear, poisson, expected_reason) in [
            ("derived_normal", None, 0.3, None),
            ("explicit_normal", Some(80_000.0), 0.3, None),
            ("explicit_override", Some(80_000.0), f64::NAN, None),
            ("nan", Some(f64::NAN), 0.3, invalid_g),
            ("positive_infinity", Some(f64::INFINITY), 0.3, invalid_g),
            ("negative_infinity", Some(f64::NEG_INFINITY), 0.3, invalid_g),
            ("negative", Some(-1.0), 0.3, invalid_g),
            ("zero", Some(0.0), 0.3, invalid_g),
            ("derived_nan", None, f64::NAN, invalid_g),
            ("derived_infinite", None, -1.0, invalid_g),
            ("derived_negative", None, -2.0, invalid_g),
            ("derived_zero", None, f64::INFINITY, invalid_g),
            (
                "finite_g_overflow_stiffness",
                Some(f64::MAX),
                0.3,
                overflow_gve,
            ),
        ] {
            for mode in [PanelZoneMode::Model, PanelZoneMode::None] {
                let mut model = steel_panel_model();
                let panels = apply_rigid_zones_and_panels(&mut model).unwrap();
                assert_eq!(panels.len(), 1);
                model.materials[0].shear = shear;
                model.materials[0].poisson = poisson;
                model.panel_zone = mode;
                let result =
                    prepare_model_for_analysis(&mut model, &AnalysisSettings::default(), None);
                println!(
                    "{label}/{mode:?}: {:?}",
                    result
                        .as_ref()
                        .map(|r| r.panels.len())
                        .map_err(|e| e.to_string())
                );
                if mode == PanelZoneMode::None {
                    assert!(result.unwrap().panels.is_empty(), "{label}");
                    assert!(!model
                        .elements
                        .iter()
                        .any(|e| e.kind == ElementKind::PanelZone));
                } else if let Some(expected_reason) = expected_reason {
                    let error = result.err().unwrap().to_string();
                    assert!(
                        error.contains("接合部 ID 0")
                            && error.contains("柱 ID 0")
                            && error.contains(expected_reason),
                        "{label}: {error}"
                    );
                } else {
                    assert_eq!(result.unwrap().panels.len(), 1, "{label}");
                }
            }
        }
    }

    #[test]
    fn frame_node_counts_stop_prepare_before_mutating_input() {
        for kind in [ElementKind::Beam, ElementKind::Brace] {
            for nodes in [
                vec![],
                vec![NodeId(0)],
                vec![NodeId(0), NodeId(2), NodeId(1)],
                vec![NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
                vec![NodeId(0), NodeId(0)],
            ] {
                let mut model = Model {
                    nodes: vec![
                        node(0, 0.0, 0.0),
                        node(1, 6000.0, 0.0),
                        node(2, 3000.0, 0.0),
                    ],
                    ..Default::default()
                };
                let mut element = beam(0, 0, 1);
                element.kind = kind;
                element.nodes = nodes.into();
                model.elements.push(element);
                model.load_cases = sepika_core::model::default_load_cases();
                model.load_cases[0]
                    .nodal
                    .push(sepika_core::model::NodalLoad::auto(NodeId(1), [1.0; 6]));
                model.generated_masters.push(NodeId(2));
                model.seismic_weight_generation =
                    Some(sepika_core::model::SeismicWeightGeneration {
                        input_key: vec![1, 2],
                        output_key: vec![3, 4],
                        released_nodes: Vec::new(),
                        calculated_weights: vec![(sepika_core::ids::StoryId(0), 1234.0)],
                        automatic_node_stories: Vec::new(),
                        automatic_diaphragms: vec![],
                        automatic_master_restraints: vec![(NodeId(2), Default::default())],
                    });
                let before = format!("{model:?}");
                let reason = model.validate_frame_node_counts().unwrap_err().to_string();
                let error = prepare_model(&mut model, &AnalysisSettings::default(), None, true)
                    .err()
                    .unwrap();
                assert!(error.to_string().contains(&reason));
                assert_eq!(format!("{model:?}"), before);
            }
        }
    }

    fn node(id: u32, x: f64, y: f64) -> Node {
        Node {
            id: NodeId(id),
            coord: [x, y, 0.0],
            restraint: Default::default(),
            mass: None,
            story: None,
            support_spring: None,
        }
    }

    fn beam(id: u32, i: u32, j: u32) -> ElementData {
        ElementData {
            id: ElemId(id),
            kind: ElementKind::Beam,
            nodes: [NodeId(i), NodeId(j)].into_iter().collect(),
            section: None,
            local_axis: LocalAxis {
                ref_vector: [0.0, 0.0, 1.0],
            },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        }
    }

    #[test]
    fn flexible_span_uses_prepared_lengths_and_ignores_excessive_input_zones() {
        use modeling::flexible_span;
        let mut elem = beam(0, 0, 1);
        elem.rigid_zone.length_i = 400.0;
        elem.rigid_zone.length_j = 200.0;
        let [span, _] = flexible_span(&elem, 3000.0, None);
        assert_eq!(
            span.rigid_ratios,
            [0.13333333333333333, 0.06666666666666667]
        );
        assert_eq!(span.length_mm, 2400.0);
        elem.rigid_zone.length_i = 2000.0;
        elem.rigid_zone.length_j = 1500.0;
        let [span, _] = flexible_span(&elem, 3000.0, None);
        assert_eq!(span.rigid_ratios, [0.0; 2]);
        assert_eq!(span.length_mm, 3000.0);

        let prepared = PreparedFrameMethod {
            method: sepika_element::factory::FrameAnalysisMethod::Fiber,
            wall_side_release: false,
            elastic_wall_girder: false,
            rigid_lengths_mm: [300.0, 600.0],
            rigid_z_mm: [0., 0.],
            plastic_zone_mm: Some([[420.0, 210.0]; 2]),
            torsion_released: false,
        };
        let [span, z] = flexible_span(&elem, 3000.0, Some(&prepared));
        assert_eq!(z.length_mm, 3000.);
        assert_eq!(z.plastic_zone_ratio, Some([0.14, 0.07]));
        assert_eq!(span.rigid_ratios, [0.1, 0.2]);
        assert_eq!(span.length_mm, 2100.0);
        assert_eq!(span.plastic_zone_ratio, Some([0.2, 0.1]));
    }

    #[test]
    fn steel_end_springs_use_coupled_rule_for_both_analyses() {
        use modeling::{adopted_hysteresis, AdoptedHysteresis};
        use sepika_core::model::{AnalysisKind, HysteresisModel, STEEL_NM_END_SPRING_LABEL};
        let mut model = steel_panel_model();
        model.stories.clear();
        model.panel_zone = sepika_core::model::PanelZoneMode::None;
        model.elements[2].force_regime = ForceRegime::ConcentratedSpring;
        model.set_member_hysteresis_th(ElemId(2), Some(HysteresisModel::OriginOriented));
        let settings = AnalysisSettings::default();
        let prepared = prepare_model_for_analysis(&mut model, &settings, None)
            .unwrap()
            .frame_preparation
            .analysis(&model, &settings)
            .unwrap();
        let spring = &model.elements[2];
        let adopted = |kind| adopted_hysteresis(spring, &model, kind, Some(&prepared));
        assert!(matches!(
            adopted(AnalysisKind::Incremental),
            Some(AdoptedHysteresis::SteelNmEndSpring)
        ));
        assert!(matches!(
            adopted(AnalysisKind::TimeHistory),
            Some(AdoptedHysteresis::SteelNmEndSpring)
        ));
        let summary = prepared.incremental_end_springs(&model);
        assert_eq!(summary.counts.get(STEEL_NM_END_SPRING_LABEL), Some(&1));
        assert!(summary.overrides.is_empty());
    }

    #[test]
    fn invalid_local_reference_stops_public_preparation_and_static_analysis_without_mutation() {
        let mut model = Model {
            nodes: vec![node(0, 0.0, 0.0), node(1, 0.0, 0.0)],
            ..Default::default()
        };
        model.nodes[1].coord[2] = 3000.0;
        model.nodes[0].restraint = sepika_core::dof::Dof6Mask::FIXED;
        model.elements.push(beam(0, 0, 1));
        let steel = steel_panel_model();
        model.materials = steel.materials;
        model.sections = steel.sections;
        model.elements[0].section = Some(SectionId(0));
        model.load_cases = sepika_core::model::default_load_cases();
        for component in 0..3 {
            for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
                let mut candidate = model.clone();
                candidate.elements[0].local_axis.ref_vector[component] = value;
                assert!(validate_load_sync_inputs(&candidate)
                    .unwrap_err()
                    .contains("非有限"));
                let before = format!("{candidate:?}");
                let error =
                    prepare_model_for_analysis(&mut candidate, &AnalysisSettings::default(), None)
                        .err()
                        .unwrap()
                        .to_string();
                assert!(
                    error.contains("部材 ID 0") && error.contains("非有限"),
                    "{error}"
                );
                assert_eq!(format!("{candidate:?}"), before);
                let direct = sepika_solver::statics::analysis::Analysis::prepare(&candidate)
                    .err()
                    .unwrap()
                    .to_string();
                assert!(
                    direct.contains("部材 ID 0") && direct.contains("非有限"),
                    "{direct}"
                );
                let static_result = crate::compute::compute_linear_static(
                    candidate,
                    sepika_core::ids::LoadCaseId(0),
                )
                .err()
                .unwrap()
                .to_string();
                assert!(
                    static_result.contains("部材 ID 0") && static_result.contains("非有限"),
                    "{static_result}"
                );
            }
        }
        let mut finite_unresolvable = model.clone();
        finite_unresolvable.nodes[1].coord = [1.0; 3];
        finite_unresolvable.elements[0].local_axis.ref_vector = [1e308, 1e308, 1e308 - 1e292];
        let before = format!("{finite_unresolvable:?}");
        let error = prepare_model_for_analysis(
            &mut finite_unresolvable,
            &AnalysisSettings::default(),
            None,
        )
        .err()
        .unwrap()
        .to_string();
        assert!(
            error.contains("部材 ID 0") && error.contains("単位直交基底"),
            "{error}"
        );
        assert_eq!(format!("{finite_unresolvable:?}"), before);
        let direct = sepika_solver::statics::analysis::Analysis::prepare(&finite_unresolvable)
            .err()
            .unwrap()
            .to_string();
        assert!(
            direct.contains("部材 ID 0") && direct.contains("単位直交基底"),
            "{direct}"
        );
        let static_result = crate::compute::compute_linear_static(
            finite_unresolvable,
            sepika_core::ids::LoadCaseId(0),
        )
        .err()
        .unwrap()
        .to_string();
        assert!(
            static_result.contains("部材 ID 0") && static_result.contains("単位直交基底"),
            "{static_result}"
        );
        for reference in [[0.0; 3], [0.0, 0.0, 1.0], [1e308, 0.0, 0.0]] {
            let mut candidate = model.clone();
            candidate.elements[0].local_axis.ref_vector = reference;
            prepare_model_for_analysis(&mut candidate, &AnalysisSettings::default(), None).unwrap();
            sepika_solver::statics::analysis::Analysis::prepare(&candidate).unwrap();
            crate::compute::compute_linear_static(candidate, sepika_core::ids::LoadCaseId(0))
                .unwrap();
        }
    }

    #[test]
    fn prepare_groups_two_slabs_into_one_region_before_loads() {
        let mut model = Model::default();
        for (i, (x, y)) in [
            (0.0, 0.0),
            (2000.0, 0.0),
            (4000.0, 0.0),
            (4000.0, 4000.0),
            (2000.0, 4000.0),
            (0.0, 4000.0),
        ]
        .into_iter()
        .enumerate()
        {
            model.nodes.push(node(i as u32, x, y));
        }
        model.elements.extend([
            beam(0, 0, 1),
            beam(1, 1, 2),
            beam(2, 2, 3),
            beam(3, 3, 4),
            beam(4, 4, 5),
            beam(5, 5, 0),
        ]);
        let sid = SectionId(0);
        model.sections.push(sepika_core::model::Section {
            frame_use: Some(sepika_core::model::FrameSectionUse::Slab),
            ..SectionShape::RcSlab { thickness: 150.0 }.to_section(sid, "S150".into())
        });
        model.materials.push(sepika_core::model::Material {
            id: sepika_core::ids::MaterialId(0),
            name: "自重除外".into(),
            category: sepika_core::model::MaterialCategory::Steel,
            young: 205000.0,
            poisson: 0.3,
            density: 0.0,
            shear: None,
            fc: None,
            fy: Some(235.0),
            concrete_class: Default::default(),
            approved_rebar: Default::default(),
            strength_factor: None,
        });
        model.sections[0].material = Some(sepika_core::ids::MaterialId(0));
        let mut frame = SectionShape::SteelFlatBar {
            width: 200.,
            thick: 400.,
        }
        .to_section(SectionId(1), "自重除外支持梁".into());
        frame.material = Some(sepika_core::ids::MaterialId(0));
        frame.frame_use = Some(sepika_core::model::FrameSectionUse::Girder);
        let mut beam_section = frame.clone();
        beam_section.id = SectionId(2);
        beam_section.name = "自重除外小梁".into();
        model.secondary_beam_bolts.insert(
            beam_section.name.clone(),
            sepika_core::model::SecondaryBeamBoltConnection {
                count: 2,
                ..Default::default()
            },
        );
        beam_section.frame_use = Some(sepika_core::model::FrameSectionUse::Beam);
        model.sections.push(frame);
        model.sections.push(beam_section);
        for element in &mut model.elements {
            element.section = Some(SectionId(1));
        }
        model
            .unassigned_beams
            .push(sepika_core::model::SecondaryMember {
                display_local_axis: None,
                end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
                gravity_end_shares: None,
                post_distances: None,
                lateral_bracing_exclusions: None,
                id: sepika_core::ids::SecondaryMemberId(0),
                kind: sepika_core::model::SecondaryMemberKind::Beam,
                ends: sepika_core::model::SecondaryMemberEnds::Supported([
                    sepika_core::model::SecondaryMemberAnchor {
                        support: sepika_core::model::SupportMemberId::Primary(ElemId(0)),
                        position: 1.0,
                    },
                    sepika_core::model::SecondaryMemberAnchor {
                        support: sepika_core::model::SupportMemberId::Primary(ElemId(4)),
                        position: 0.0,
                    },
                ]),
                section: Some(SectionId(2)),
                name: "J".into(),
            });
        model.rebuild_floor_assignment_regions();
        let plate = SlabPlate {
            datum: Default::default(),
            fixed_reinforcement: None,
            top_reinforcement: None,
            section: Some(sid),
            loads: Vec::new(),
            usage: None,
            method: DistributionMethod::TriTrapezoid,
            one_way: None,
        };
        model
            .assign_enclosed_slab_to_matching_region(
                &[NodeId(0), NodeId(1), NodeId(4), NodeId(5)],
                plate.clone(),
            )
            .expect("左半分");
        model
            .assign_enclosed_slab_to_matching_region(
                &[NodeId(1), NodeId(2), NodeId(3), NodeId(4)],
                plate,
            )
            .expect("右半分");
        model.stories.push(sepika_core::model::Story::new(
            sepika_core::ids::StoryId(0),
            "基準階".into(),
            Some(0.),
            Some(0.),
        ));
        model.stories.push(sepika_core::model::Story::new(
            sepika_core::ids::StoryId(1),
            "上階".into(),
            Some(3000.),
            Some(0.),
        ));
        for slab in &mut model.slabs {
            slab.reference_story = Some(sepika_core::ids::StoryId(0));
            slab.vertical_eccentricity_mm = Some(0.);
        }
        assert_eq!(model.slabs.len(), 2);
        prepare_model_for_analysis(&mut model, &AnalysisSettings::default(), None).unwrap();
        assert_eq!(model.slabs.len(), 2, "床板は畳まずそのまま残る");
        assert_eq!(
            model.floor_regions.len(),
            1,
            "大梁が囲む区画は 1 つなので床領域も 1 つ"
        );
        assert_eq!(
            model.floor_regions[0].slab_ids.len(),
            2,
            "2 枚とも同じ床領域へ帰属"
        );

        let after_first = model.clone();
        prepare_model_for_analysis(&mut model, &AnalysisSettings::default(), None).unwrap();
        assert!(
            after_first.eq_ignoring_dofmap(&model),
            "前処理が 2 回目で結果を変えている"
        );
    }

    #[test]
    fn prepare_rejects_square_short_direction() {
        let mut model = Model {
            nodes: vec![
                node(0, 0.0, 0.0),
                node(1, 4000.0, 0.0),
                node(2, 4000.0, 4000.0),
                node(3, 0.0, 4000.0),
            ],
            ..Default::default()
        };
        model.add_enclosed_slab_from_nodes(
            &[NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
            SlabPlate {
                method: DistributionMethod::OneWay,
                one_way: Some(sepika_core::model::OneWayDir::Short),
                ..SlabPlate::default()
            },
        );
        let supports = steel_panel_model();
        model.sections = supports.sections;
        model.materials = supports.materials;
        for element in &mut model.elements {
            element.section = Some(SectionId(2));
            element.end_offsets_mm = [[0.0, 0.0, 0.0]; 2];
        }
        let error = match prepare_model_for_analysis(&mut model, &AnalysisSettings::default(), None)
        {
            Ok(_) => panic!("正方形の短辺方向を受け入れた"),
            Err(error) => error,
        };
        assert!(error.to_string().contains("正方形"), "{error}");
    }

    // 鋼部材が集まる仕口には剛域が付かず、壁の有無による差を検出できない。
    #[test]
    fn apply_rigid_zones_considers_wall_plates() {
        use sepika_core::ids::{MaterialId, WallPlateId, WallRegionId};
        use sepika_core::model::{Material, MaterialCategory, WallPlate, WallRegion};
        use sepika_core::section_shape::{RcBeamRebar, RcRectColumnRebar, SectionShape};

        // 剛域長は鉄筋量に依存しないが、実配筋の入力検証では主筋とせん断補強筋が必要になる。
        fn column_rebar() -> RcRectColumnRebar {
            use sepika_core::section_shape::RectColumnHoop;
            RcRectColumnRebar {
                main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
                x: vec![3],
                y: vec![3],
                cover: 40.0,
                hoop: RectColumnHoop {
                    dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                    pitch: 100.0,
                    legs_x: 2,
                    legs_y: 2,
                },
            }
        }

        fn beam_rebar() -> RcBeamRebar {
            use sepika_core::section_shape::BeamStirrup;
            RcBeamRebar {
                main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
                top: vec![3],
                bottom: vec![3],
                cover: 40.0,
                stirrup: BeamStirrup {
                    dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                    pitch: 100.0,
                    legs: 2,
                },
            }
        }

        fn node3(id: u32, x: f64, y: f64, z: f64) -> Node {
            Node {
                id: NodeId(id),
                coord: [x, y, z],
                restraint: Default::default(),
                mass: None,
                story: None,
                support_spring: None,
            }
        }

        fn base_frame() -> Model {
            let mut model = Model::default();
            let base = [
                (0.0, 0.0, 0.0),
                (4000.0, 0.0, 0.0),
                (4000.0, 3000.0, 0.0),
                (0.0, 3000.0, 0.0),
            ];
            let top = [
                (0.0, 0.0, 3000.0),
                (4000.0, 0.0, 3000.0),
                (4000.0, 3000.0, 3000.0),
                (0.0, 3000.0, 3000.0),
            ];
            for (i, &(x, y, z)) in base.iter().enumerate() {
                model.nodes.push(node3(i as u32, x, y, z));
            }
            for (i, &(x, y, z)) in top.iter().enumerate() {
                model.nodes.push(node3(4 + i as u32, x, y, z));
            }
            model.materials.push(Material {
                approved_rebar: Default::default(),
                strength_factor: None,
                concrete_class: Default::default(),
                id: MaterialId(0),
                name: "Fc24".into(),
                category: MaterialCategory::Concrete,
                young: 23000.0,
                poisson: 0.2,
                density: 2.4e-9,
                shear: None,
                fc: Some(24.0),
                fy: None,
            });
            let mut col_sec = SectionShape::RcColumnRect {
                b: 300.0,
                d: 300.0,
                rebar: column_rebar(),
            }
            .to_section(SectionId(0), "柱 RC 300x300".into());
            col_sec.material = Some(MaterialId(0));
            model.sections.push(col_sec);
            let mut beam_sec = SectionShape::RcBeamRect {
                b: 300.0,
                d: 400.0,
                rebar: beam_rebar(),
            }
            .to_section(SectionId(1), "梁 RC 300x400".into());
            beam_sec.material = Some(MaterialId(0));
            model.sections.push(beam_sec);

            let member = |id: u32, i: u32, j: u32, sec: u32| {
                let mut e = beam(id, i, j);
                e.section = Some(SectionId(sec));
                e
            };
            for i in 0..4u32 {
                let mut column = member(i, i, 4 + i, 0);
                column.local_axis.ref_vector = [1., 0., 0.];
                model.elements.push(column);
            }
            let top_pairs = [(4u32, 5u32), (5, 6), (6, 7), (7, 4)];
            for (k, (i, j)) in top_pairs.iter().enumerate() {
                model.elements.push(member(4 + k as u32, *i, *j, 1));
            }
            let base_pairs = [(0u32, 1u32), (1, 2), (2, 3), (3, 0)];
            for (k, (i, j)) in base_pairs.iter().enumerate() {
                model.elements.push(member(8 + k as u32, *i, *j, 1));
            }
            model
        }

        fn wall_section_id() -> SectionId {
            SectionId(2)
        }

        let mut with_wall = base_frame();
        let mut wall_sec = SectionShape::RcWall {
            thickness: 150.0,
            bars: {
                use sepika_core::section_shape::{StandardRebar, WallBar, WallBars};
                WallBars::both(WallBar::single(StandardRebar::D10, 190.21333333333334))
            },
        }
        .to_section(wall_section_id(), "耐震壁 t150".into());
        wall_sec.frame_use = Some(sepika_core::model::FrameSectionUse::Wall);
        wall_sec.material = Some(MaterialId(0));
        with_wall.sections.push(wall_sec);
        with_wall.add_enclosed_wall_plate_from_nodes(
            &[NodeId(0), NodeId(1), NodeId(5), NodeId(4)],
            WallPlate {
                opening_height_uses_beam_tops: false,
                dl_support: None,
                self_weight_shares: Vec::new(),
                id: WallPlateId(0),
                section: Some(wall_section_id()),
                opening_weight: 0.0,
                openings: Vec::new(),
                loads: vec![],
                slit: Default::default(),
            },
        );
        with_wall.wall_regions.push(WallRegion {
            id: WallRegionId(0),
            name: String::new(),
            boundary: vec![NodeId(0), NodeId(1), NodeId(5), NodeId(4)],
            wall_plate_ids: vec![WallPlateId(0)],
            posts: Vec::new(),
        });

        let mut without_wall = base_frame();

        apply_rigid_zones_and_panels(&mut with_wall).unwrap();
        apply_rigid_zones_and_panels(&mut without_wall).unwrap();

        for i in [0, 1] {
            assert_eq!(
                with_wall.elements[i].rigid_zone.bending_arms_mm(),
                [[0., 0.], [125., 125.]]
            );
            assert_eq!(
                without_wall.elements[i].rigid_zone.bending_arms_mm(),
                [[125., 125.]; 2]
            );
        }
        for i in [4, 8] {
            assert_eq!(
                with_wall.elements[i].rigid_zone.bending_arms_mm()[0],
                [0., 0.]
            );
            assert_eq!(
                without_wall.elements[i].rigid_zone.bending_arms_mm()[0],
                [50., 50.]
            );
        }

        assert!(
            with_wall
                .elements
                .iter()
                .all(|e| e.kind != sepika_core::model::ElementKind::Wall),
            "apply_rigid_zones_and_panels は壁要素を model.elements へ残してはならない"
        );
    }
    #[test]
    fn panel_504_prepare_reports_auto_and_disabled_manual_failures() {
        use sepika_core::ids::MaterialId;
        use sepika_core::model::{FrameSectionUse, Material, MaterialCategory, PanelZoneMode};
        for manual in [false, true] {
            let mut model = Model {
                nodes: vec![node(0, 0.0, 0.0), node(1, 6000.0, 0.0), node(2, 0.0, 0.0)],
                ..Model::default()
            };
            model.nodes[0].coord[2] = 3000.0;
            model.nodes[1].coord[2] = 3000.0;
            let h = SectionShape::SteelH {
                height: 400.0,
                width: 400.0,
                web_thick: 13.0,
                flange_thick: 21.0,
                root_r: Some(0.0),
            };
            let mut col = h.to_section(SectionId(0), "C".into());
            col.frame_use = Some(FrameSectionUse::Column);
            col.material = Some(MaterialId(0));
            let mut girder = SectionShape::SteelPipe {
                outer_dia: 600.0,
                thick: 20.0,
            }
            .to_section(SectionId(1), "B".into());
            girder.frame_use = Some(FrameSectionUse::Girder);
            girder.material = Some(MaterialId(0));
            model.sections = vec![col, girder];
            model.materials.push(Material {
                id: MaterialId(0),
                name: "SN400B".into(),
                category: MaterialCategory::Steel,
                young: 205_000.0,
                poisson: 0.3,
                density: 0.0,
                shear: None,
                fc: None,
                fy: Some(235.0),
                approved_rebar: Default::default(),
                strength_factor: None,
                concrete_class: Default::default(),
            });
            let mut col = beam(0, 2, 0);
            col.section = Some(SectionId(0));
            let mut girder = beam(1, 0, 1);
            girder.section = Some(SectionId(1));
            model.elements = vec![col, girder];
            if manual {
                model.panel_zone = PanelZoneMode::None;
                let disabled = prepare_model_for_analysis(
                    &mut model.clone(),
                    &AnalysisSettings::default(),
                    None,
                )
                .unwrap();
                assert!(disabled
                    .notices
                    .iter()
                    .all(|notice| notice.code != "D00011"));
                let mut panel = beam(2, 0, 1);
                panel.kind = ElementKind::PanelZone;
                model.elements.push(panel);
            }
            let report =
                prepare_model_for_analysis(&mut model, &AnalysisSettings::default(), None).unwrap();
            assert!(report.panels.is_empty());
            let notice = report
                .notices
                .iter()
                .find(|notice| notice.code == "D00011")
                .expect("鋼管梁で仕口パネルの未算定を通知");
            assert_eq!(
                notice.target,
                Some(sepika_core::diagnostic::DiagTarget::Node(NodeId(0)))
            );
            assert!(notice.message.contains("梁 ID 1"));
            assert!(notice
                .message
                .contains("梁フランジ対とその板厚中心間距離の定義が未対応"));
            assert!(notice.message.contains("H梁パネル式の適用根拠未確認"));
            if !manual {
                model.sections[1].shape = Some(SectionShape::SteelH {
                    height: 600.0,
                    width: 200.0,
                    web_thick: 11.0,
                    flange_thick: 20.0,
                    root_r: Some(0.0),
                });
                model.sections[1].property_basis.area = sepika_core::model::PropertyBasis::Supplied;
                let mut other = model.sections[1].clone();
                other.id = SectionId(2);
                other.shape = Some(SectionShape::SteelH {
                    height: 500.0,
                    width: 200.0,
                    web_thick: 11.0,
                    flange_thick: 20.0,
                    root_r: Some(0.0),
                });
                model.sections.push(other);
                let mut far = node(3, -6000.0, 0.0);
                far.coord[2] = 3000.0;
                model.nodes.push(far);
                let mut other = beam(2, 3, 0);
                other.section = Some(SectionId(2));
                model.elements.push(other);
                let report =
                    prepare_model_for_analysis(&mut model, &AnalysisSettings::default(), None)
                        .unwrap();
                assert!(report.panels.is_empty());
                assert!(report
                    .notices
                    .iter()
                    .any(|reason| reason.contains("db=480 mm")
                        && reason.contains("上位置差=50 mm")
                        && reason.contains("下位置差=-50 mm")));
            }
        }
    }
    #[test]
    fn rigid_zone_setting_reaches_common_preparation_static_analysis_and_cmq() {
        use sepika_core::ids::LoadCaseId;
        use sepika_core::model::{LoadCase, MemberLoad, MemberLoadKind, ZoneSource};
        let mut input = steel_panel_model();
        input.stories.clear();
        input.panel_zone = sepika_core::model::PanelZoneMode::None;
        for node in &mut input.nodes {
            node.restraint = sepika_core::dof::Dof6Mask::FIXED;
        }
        input.elements[2].rigid_zone.length_i = 500.0;
        input.elements[2].rigid_zone.length_j = 200.0;
        input.elements[2].rigid_zone.source_i = ZoneSource::Manual;
        input.elements[2].rigid_zone.source_j = ZoneSource::Manual;
        input.load_cases.push(LoadCase {
            origin: Default::default(),
            id: LoadCaseId(99),
            name: "剛域切替確認".into(),
            kind: Default::default(),
            nodal: vec![],
            member: vec![MemberLoad::manual(
                ElemId(2),
                [0.0, 0.0, -1.0],
                MemberLoadKind::Distributed {
                    a: 0.0,
                    b: 6000.0,
                    w1: 2.0,
                    w2: 2.0,
                },
            )],
        });
        let mut end_moments = vec![];
        for enabled in [true, false] {
            let mut model = input.clone();
            model.stress_cfg.consider_rigid_zones = enabled;
            prepare_model_for_analysis(&mut model, &AnalysisSettings::default(), None).unwrap();
            let zone = model.elements[2].rigid_zone;
            assert_eq!((zone.length_i, zone.length_j), (500.0, 200.0));
            let loads = &model
                .load_cases
                .iter()
                .find(|case| case.id == LoadCaseId(99))
                .unwrap()
                .member;
            let cmq = sepika_element::frame::member_load::cmq_with_rigid_zone(
                &model,
                &model.elements[2],
                loads,
            )
            .unwrap();
            let result =
                crate::compute::compute_linear_static(model.clone(), LoadCaseId(99)).unwrap();
            let (_, forces) = result
                .member_forces
                .iter()
                .find(|(id, _)| *id == ElemId(2))
                .unwrap();
            for (xi, force) in &forces.at {
                let expected = cmq.section.at(*xi).unwrap();
                for (actual, expected) in force.iter().zip(expected) {
                    assert!(
                        (actual - expected).abs() < 1e-5,
                        "enabled={enabled}, xi={xi}"
                    );
                }
            }
            end_moments.push(cmq.section.at(0.0).unwrap()[5]);
        }
        assert!((end_moments[0] - end_moments[1]).abs() > 1.0);
    }
}
