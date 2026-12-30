use super::*;

use sepika_core::result_contract::{ANALYSIS_CONTRACT_VERSION, DESIGN_CONTRACT_VERSION};
use sepika_design_jp::CheckOutcome;

pub mod rc_beam_confirmations;
pub(crate) use rc_beam_confirmations::RcBeamConfirmation;
pub mod rc_bond;
pub(super) use rc_bond::RcBondRecords;
mod rc_column_confirmations;
mod rc_joint_ds;
use rc_column_confirmations::RcColumnConfirmations;
pub(crate) use rc_column_confirmations::RcColumnLocalDirection;
pub use rc_joint_ds::point_label;
#[cfg(test)]
pub(crate) use sepika_job::holding::confirmation::RcColumnHinges;

#[derive(Clone, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum ResultInputKey {
    Static(StaticCaseKey),
    Combo(sepika_core::ids::LoadCombinationId),
    Pushover(SeismicDir),
    Modal,
    Design,
    TimeHistory(VibrationCaseId),
    LumpedTimeHistory(sepika_core::ids::LumpedVibrationCaseId),
}

#[derive(serde::Serialize, serde::Deserialize)]
struct VibrationResultInput {
    model: sepika_core::model::Model,
    analysis_identity: String,
    identity: String,
}

#[derive(serde::Serialize, serde::Deserialize)]
struct CombinationInputs {
    combinations: Vec<sepika_core::model::LoadCombination>,
    ultimate: Option<usize>,
    posts: Vec<Vec<(usize, bool)>>,
}
impl CombinationInputs {
    fn take(model: &mut sepika_core::model::Model) -> Self {
        Self {
            combinations: std::mem::take(&mut model.combinations),
            ultimate: model.ultimate_gravity_combination.take(),
            posts: model
                .post_design_inputs
                .iter_mut()
                .map(|post| std::mem::take(&mut post.combinations))
                .collect(),
        }
    }
    fn restore(self, model: &mut sepika_core::model::Model) {
        model.combinations = self.combinations;
        model.ultimate_gravity_combination = self.ultimate;
        for (post, terms) in model.post_design_inputs.iter_mut().zip(self.posts) {
            post.combinations = terms;
        }
    }
}
#[derive(serde::Serialize, serde::Deserialize)]
enum DesignModel {
    Analysis {
        key: ResultInputKey,
        digest: String,
        combinations: CombinationInputs,
    },
    Separate(Box<sepika_core::model::Model>),
}

impl DesignModel {
    fn restore(self, bundle: Option<&ResultsBundle>) -> Result<sepika_core::model::Model, String> {
        match self {
            Self::Separate(model) => Ok(*model),
            Self::Analysis {
                key,
                digest,
                combinations,
            } => {
                if !matches!(key, ResultInputKey::Combo(_) | ResultInputKey::Static(_)) {
                    return Err("検定の参照先が不正です".into());
                }
                let bytes = bundle.ok_or("解析結果なし")?.unique_input(&key)?;
                if references::digest(bytes) != digest {
                    return Err("検定時の解析入力が一致しません".into());
                }
                let mut model = decode_recorded_input(&key, bytes, None)?.model;
                if combinations.posts.len() != model.post_design_inputs.len() {
                    return Err("間柱の組合せ入力が一致しません".into());
                }
                combinations.restore(&mut model);
                Ok(model)
            }
        }
    }
}

// RebarSize の数値と文字列を復号するには、入力の型情報を持つ形式が必要。
pub(super) fn decode_recorded_input(
    key: &ResultInputKey,
    bytes: &[u8],
    vibration_cfg: Option<AnalysisSettings>,
) -> Result<references::RecordedCalculationInput, String> {
    decode_bundle_input(key, bytes, vibration_cfg, None, None)
}

type DesignInput = (
    DesignModel,
    bool,
    bool,
    sepika_design_jp::QdMethod,
    [sepika_design_jp::RcShearAmplification; 2],
    sepika_design_jp::RcBeamChecks,
    sepika_design_jp::RcColumnChecks,
    bool,
    bool,
    sepika_design_jp::SteelCompressionMethod,
    bool,
    sepika_design_jp::steel::column_beam::ColumnBeamSettings,
    sepika_design_jp::wall_check::WallSafetySettings,
    Vec<Option<(ResultInputKey, Option<String>)>>,
);

#[derive(serde::Serialize)]
pub(super) struct RecordedDesignSettings {
    rc_damage_control: bool,
    qd_method: sepika_design_jp::QdMethod,
    rc_shear_amplification: [sepika_design_jp::RcShearAmplification; 2],
    rc_beam_checks: sepika_design_jp::RcBeamChecks,
    rc_column_checks: sepika_design_jp::RcColumnChecks,
    heavy_snow_zone: bool,
    rc_attached_shear: bool,
    steel_compression_method: sepika_design_jp::SteelCompressionMethod,
    steel_route_two: bool,
    column_beam: sepika_design_jp::steel::column_beam::ColumnBeamSettings,
    wall_safety: sepika_design_jp::wall_check::WallSafetySettings,
}

pub(super) fn design_snapshot(
    bundle: &ResultsBundle,
) -> Result<(sepika_core::model::Model, RecordedDesignSettings), String> {
    let (
        model,
        _,
        rc_damage_control,
        qd_method,
        rc_shear_amplification,
        rc_beam_checks,
        rc_column_checks,
        heavy_snow_zone,
        rc_attached_shear,
        steel_compression_method,
        steel_route_two,
        column_beam,
        wall_safety,
        _,
    ): DesignInput = rmp_serde::from_slice(bundle.unique_input(&ResultInputKey::Design)?)
        .map_err(|e| e.to_string())?;
    Ok((
        model.restore(Some(bundle))?,
        RecordedDesignSettings {
            rc_damage_control,
            qd_method,
            rc_shear_amplification,
            rc_beam_checks,
            rc_column_checks,
            heavy_snow_zone,
            rc_attached_shear,
            steel_compression_method,
            steel_route_two,
            column_beam,
            wall_safety,
        },
    ))
}

pub(super) fn decode_bundle_input(
    key: &ResultInputKey,
    bytes: &[u8],
    vibration_cfg: Option<AnalysisSettings>,
    bundle: Option<&ResultsBundle>,
    detail: Option<usize>,
) -> Result<references::RecordedCalculationInput, String> {
    use references::{RecordedCalculationInput, RecordedSettings};
    let unavailable =
        |_| "保存された計算条件は取得不能です。現在の設定で補完しません。".to_string();
    match key {
        ResultInputKey::Design => {
            let (
                model,
                short_term,
                rc_damage_control,
                qd_method,
                rc_shear_amplification,
                rc_beam_checks,
                rc_column_checks,
                _heavy_snow_zone,
                rc_attached_shear,
                steel_compression_method,
                steel_route_two,
                column_beam,
                wall_safety,
                sources,
            ): DesignInput = rmp_serde::from_slice(bytes).map_err(unavailable)?;
            let model = model.restore(bundle)?;
            if bundle.is_some_and(|b| {
                b.check_all_combinations && b.design_rows.iter().any(|row| row.checks().is_some())
            }) && detail.is_none()
            {
                return Err("検定対象の選択がありません".into());
            }
            let source = sources.into_iter().nth(detail.unwrap_or(0)).flatten();
            // 同じIDの保存組合せは、検定後の編集で係数・名称が変わり得る。
            let combination = if let Some((ResultInputKey::Combo(id), _)) = &source {
                let combo = sepika_core::load_combo::combination(&model, *id)?;
                Some(sepika_core::model::LoadCombination {
                    id: *id,
                    name: combo.name.clone(),
                    terms: sepika_core::load_combo::effective_combination_terms(
                        combo,
                        &model.load_cases,
                    )?,
                    display_only: false,
                })
            } else {
                None
            };
            let short_term = if let Some(i) = detail {
                let combo = combination.as_ref().ok_or("検定対象がありません")?;
                if model.combinations.get(i).map(|c| c.id) != Some(combo.id) {
                    return Err("検定対象が一致しません".into());
                }
                sepika_design_jp::design_load::effective_design_state(
                    &combo.terms,
                    &model.load_cases,
                )
                .is_ok_and(|s| s.duration == sepika_design_jp::design_load::LoadDuration::Short)
            } else {
                short_term
            };
            let source = source.map(|(key, input)| {
                let input = input
                    .and_then(|digest| {
                        if !matches!(key, ResultInputKey::Static(_) | ResultInputKey::Combo(_)) {
                            return None;
                        }
                        let bytes = bundle?.unique_input(&key).ok()?;
                        if references::digest(bytes) != digest {
                            return None;
                        }
                        let mut analysis = decode_recorded_input(&key, bytes, None).ok()?;
                        analysis.model.combinations.extend(combination);
                        Some(analysis)
                    })
                    .map(Box::new);
                (key, input)
            });
            Ok(RecordedCalculationInput {
                model,
                settings: RecordedSettings::Design {
                    short_term,
                    rc_damage_control,
                    qd_method,
                    rc_shear_amplification,
                    rc_beam_checks,
                    rc_column_checks,
                    rc_attached_shear,
                    steel_compression_method,
                    steel_route_two,
                    column_beam,
                    wall_safety,
                    source,
                },
            })
        }
        ResultInputKey::TimeHistory(_) | ResultInputKey::LumpedTimeHistory(_) => {
            let input: VibrationResultInput = rmp_serde::from_slice(bytes).map_err(unavailable)?;
            Ok(RecordedCalculationInput {
                model: input.model,
                settings: RecordedSettings::Vibration {
                    analysis_identity: input.analysis_identity,
                    identity: input.identity,
                    cfg: vibration_cfg.map(Box::new),
                },
            })
        }
        _ => {
            let (mut model, cfg, period_s): (
                sepika_core::model::Model,
                AnalysisSettings,
                Option<f64>,
            ) = rmp_serde::from_slice(bytes).map_err(unavailable)?;
            if let (ResultInputKey::Combo(id), Some(bundle)) = (key, bundle) {
                let (name, combo) = bundle.recorded_combination(*id)?;
                let terms = combo
                    .terms
                    .iter()
                    .map(|&(key, factor)| {
                        Ok((
                            key.recorded_id(&model)
                                .ok_or("組合せの構成ケースを一意に確認できません")?,
                            factor,
                        ))
                    })
                    .collect::<Result<Vec<_>, String>>()?;
                model
                    .combinations
                    .push(sepika_core::model::LoadCombination {
                        id: *id,
                        name: name.to_owned(),
                        terms,
                        display_only: false,
                    });
            }
            Ok(RecordedCalculationInput {
                model,
                settings: RecordedSettings::Analysis {
                    kind: key.clone(),
                    cfg: Box::new(cfg),
                    period_s,
                },
            })
        }
    }
}

#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct HoldingEvaluationInput {
    pub point: sepika_solver::nonlinear::pushover::story_response::EvaluationPoint,
    pub conditions: AnalysisSettings,
    pub run: sepika_solver::nonlinear::pushover::PushoverResult,
    #[serde(default)]
    rc_column_confirmations: RcColumnConfirmations,
    #[serde(default)]
    pub(crate) member_reviews: Vec<sepika_design_jp::secondary::adoption::MemberReview>,
    #[serde(default)]
    pub other_collapse: Option<OtherCollapseConfirmation>,
    #[serde(default)]
    pub steel_checks: sepika_design_jp::secondary::steel_ds::SteelDsChecks,
    #[serde(default = "rc_joint_ds::default_alpha")]
    pub rc_joint_alpha: f64,
}

mod other_collapse;
pub use other_collapse::OtherCollapseOptions;
use sepika_job::holding::points::{
    holding_analysis_model, holding_point_at_wall_failure, holding_run_sign,
    rc_wall_shear_limit_reason, OtherCollapseConfirmation,
};

pub const INVALID_CHECK_COMPONENTS: &str =
    "未評価: 検定成分が欠落・非有限・負のため、検定比と合否を確定しません。";

impl ResultsBundle {
    fn records_panel_issue(
        &self,
        node: sepika_core::ids::NodeId,
        issue: &sepika_design_jp::joint_wiring::PanelIssue,
    ) -> bool {
        use sepika_design_jp::joint_wiring::JointKind;
        let mut recorded = false;
        for check in &self.joint_checks {
            if check.node != node || check.skipped_panel_issue() != Some(issue) {
                continue;
            }
            let JointKind::Panel { axis, .. } = check.kind else {
                continue;
            };
            if self.joint_checks.iter().any(|other| {
                other.node == node
                    && matches!(other.kind, JointKind::Panel { axis: other_axis, .. }
                        if other_axis.is_none() || other_axis == axis)
                    && matches!(other.outcome, CheckOutcome::Checked(_))
            }) {
                return false;
            }
            recorded = true;
        }
        recorded
    }

    pub(super) fn has_analysis_results(&self) -> bool {
        !self.statics.is_empty()
            || !self.combos.is_empty()
            || self.modal.is_some()
            || self.pushover_x.is_some()
            || self.pushover_y.is_some()
            || !self.holding_evaluations.is_empty()
            || self.time_history.is_some()
            || !self.time_histories.is_empty()
            || self.lumped.is_some()
            || self.lumped_identification_failure.is_some()
            || !self.lumped_results.is_empty()
    }

    pub(super) fn has_design_results(&self) -> bool {
        !self.design_rows.is_empty()
            || !self.member_checks.is_empty()
            || !self.rc_column_ductility_advisories.is_empty()
            || !self.rc_section_references.is_empty()
            || !self.column_beam_ratios.is_empty()
            || !self.joint_checks.is_empty()
            || !self.wall_checks.is_empty()
            || !self.beam_checks.is_empty()
            || !self.slab_checks.is_empty()
    }

    pub(super) fn clear_design_results(&mut self) {
        self.detail_index = None;
        self.design_rows.clear();
        self.unassigned = FrameChecks::default();
        self.beam_checks.clear();
        self.slab_checks.clear();
        self.design_contract_version = None;
        self.remove_inputs(|k| *k == ResultInputKey::Design);
    }

    pub(super) fn remove_inputs(&mut self, remove: impl Fn(&ResultInputKey) -> bool) {
        self.calculation_records.remove(&remove);
        self.input_records.retain(|(key, _)| !remove(key));
        self.reference_runs.retain(|(key, _)| !remove(key));
        self.reference_sources.retain(|(key, _)| !remove(key));
    }

    pub(super) fn unique_input(
        &self,
        key: &ResultInputKey,
    ) -> Result<&std::sync::Arc<Vec<u8>>, String> {
        let mut matches = self.input_records.iter().filter(|(k, _)| k == key);
        let (_, bytes) = matches
            .next()
            .ok_or("生成入力が欠落しています。再解析してください")?;
        if matches.next().is_some() {
            return Err("生成入力が重複しています。再解析してください".into());
        }
        Ok(bytes)
    }

    pub(super) fn record_scoped_input(
        &mut self,
        key: ResultInputKey,
        input: impl Into<std::sync::Arc<Vec<u8>>>,
        source: references::InputReference,
    ) {
        self.reference_sources.retain(|(saved, _)| *saved != key);
        self.reference_sources.push((key.clone(), source));
        self.record_input(key, input);
    }

    pub(in crate::app) fn record_input(
        &mut self,
        key: ResultInputKey,
        input: impl Into<std::sync::Arc<Vec<u8>>>,
    ) {
        self.reference_runs.retain(|(k, _)| *k != key);
        self.reference_runs
            .push((key.clone(), uuid::Uuid::new_v4().to_string()));
        self.input_records.replace(key, input.into());
    }
}

fn contract_reason(category: &str, saved: Option<u32>, current: u32) -> Option<String> {
    if saved == Some(current) {
        return None;
    }
    let reason = match saved {
        None => "版不明",
        Some(version) if version < current => "旧契約",
        Some(_) => "現アプリ未対応の未来版",
    };
    let saved = saved.map_or_else(|| "欠落".into(), |version| version.to_string());
    Some(format!("{category}結果は利用不可です（{reason}: 保存版={saved}, 現行版={current}）。{category}を再実行してください。"))
}

impl App {
    pub(crate) fn validate_restored_results(&mut self) {
        self.core.scoped.diagnostic_revision += 1;
        if self.core.scoped.results.is_none() {
            self.core.scoped.last_static = None;
            self.core.scoped.staleness.results_stale = true;
            self.core.scoped.staleness.design_stale = true;
            return;
        }
        self.clear_result_contract_notice();
        self.core.scoped.staleness.results_stale = false;
        self.core.scoped.staleness.design_stale = false;
        self.reject_result_contracts();
        self.reject_unsupported_panel_results(true);
        if let Some(bundle) = &self.core.scoped.results {
            bundle.prepare_combination_responses();
        }
        if let Some(key) = self.core.scoped.last_static {
            if let Err(reason) = self.require_selected_static_input() {
                let diagnostics = self
                    .core
                    .scoped
                    .results
                    .as_ref()
                    .unwrap()
                    .joint_checks
                    .iter()
                    .filter(|check| {
                        check.is_panel()
                            && matches!(
                                check.outcome,
                                sepika_design_jp::CheckOutcome::Skipped { .. }
                            )
                    })
                    .cloned()
                    .collect();
                match key {
                    StaticKey::Case(key) => self.invalidate_static_key(key),
                    StaticKey::Combo(index) => {
                        let id = self
                            .core
                            .scoped
                            .results
                            .as_ref()
                            .and_then(|bundle| bundle.combos.get(index))
                            .map(|(_, c)| c.id);
                        if let Some(id) = id {
                            self.remove_excluded_static_results(&(Vec::new(), vec![id]));
                        }
                    }
                }
                if let Some(bundle) = self.core.scoped.results.as_mut() {
                    bundle.clear_design_results();
                    bundle.joint_checks = diagnostics;
                }
                self.core.scoped.last_static = None;
                self.core.scoped.staleness.results_stale =
                    !self.core.scoped.results.as_ref().is_some_and(|bundle| {
                        bundle.time_history.is_some()
                            || !bundle.time_histories.is_empty()
                            || bundle.lumped.is_some()
                            || !bundle.lumped_results.is_empty()
                    });
                self.core.scoped.staleness.design_stale = true;
                self.core.scoped.result_contract_notice = Some(reason.clone());
                self.report_notice(reason);
            }
        }
        if self
            .core
            .scoped
            .results
            .as_ref()
            .is_some_and(|b| b.has_design_results())
        {
            self.core.scoped.staleness.design_stale = self.require_design_input().is_err();
            let bundle = self.core.scoped.results.as_ref().unwrap();
            let model = &self.core.model;
            let checked_steel_beam = |check: &MemberChecks| {
                sepika_design_jp::steel::is_saved_steel_beam_target(model, check.elem)
                    && check
                        .positions
                        .iter()
                        .any(|p| matches!(p.outcome, CheckOutcome::Checked(_)))
            };
            if self.core.scoped.staleness.design_stale {
                return;
            }
            let targets: Vec<_> = bundle
                .frames(CheckScope::All)
                .filter_map(|(index, frame)| {
                    if !frame.member_checks.iter().any(checked_steel_beam) {
                        return None;
                    }
                    let key =
                        &ResultInputKey::from(bundle.design_rows.get(index.unwrap_or(0))?.source);
                    Some((index, key.clone()))
                })
                .collect();
            let mut notices = Vec::new();
            for (index, key) in targets {
                let verification = self
                    .restored_response(&key)
                    .map(|r| sepika_design_jp::design_load::saved_steel_beam_errors(model, &r));
                let bundle = self.core.scoped.results.as_mut().unwrap();
                let frame = match index {
                    Some(i) => {
                        let CheckStatus::Checked(frame) = &mut bundle.design_rows[i].status else {
                            continue;
                        };
                        frame
                    }
                    None => &mut **bundle,
                };
                let mut unavailable = None;
                for check in frame
                    .member_checks
                    .iter_mut()
                    .filter(|check| checked_steel_beam(check))
                {
                    let reason = match &verification {
                        Ok(errors) => errors.get(&check.elem).copied(),
                        Err(reason) => Some(reason.as_str()),
                    };
                    let Some(reason) = reason else { continue };
                    for position in &mut check.positions {
                        if matches!(position.outcome, CheckOutcome::Checked(_)) {
                            unavailable.get_or_insert(reason);
                            position.outcome = CheckOutcome::Skipped {
                                reason: reason.into(),
                            };
                        }
                    }
                }
                if let Some(reason) = unavailable {
                    notices.push(format!("保存された鋼梁の検定は未算定です。{reason}"));
                }
            }
            for notice in notices {
                self.report_notice(notice);
            }
        }
    }

    pub(super) fn reject_result_contracts(&mut self) -> bool {
        let Some(bundle) = self.core.scoped.results.as_ref() else {
            return false;
        };
        let analysis = bundle
            .has_analysis_results()
            .then(|| {
                contract_reason(
                    "解析",
                    bundle.analysis_contract_version,
                    ANALYSIS_CONTRACT_VERSION,
                )
            })
            .flatten();
        let design = bundle
            .has_design_results()
            .then(|| {
                contract_reason(
                    "検定",
                    bundle.design_contract_version,
                    DESIGN_CONTRACT_VERSION,
                )
            })
            .flatten();
        if analysis.is_none() && design.is_none() {
            return false;
        }
        let panel_rejected = self.reject_unsupported_panel_results(true);
        if analysis.is_some() {
            let rejected = if panel_rejected {
                self.core
                    .scoped
                    .results
                    .take()
                    .unwrap_or_default()
                    .unassigned
                    .joint_checks
            } else {
                self.core
                    .scoped
                    .results
                    .as_ref()
                    .unwrap()
                    .joint_checks
                    .iter()
                    .filter(|c| c.is_panel() && matches!(c.outcome, CheckOutcome::Skipped { .. }))
                    .cloned()
                    .collect()
            };
            self.core.scoped.results = Some(ResultsBundle {
                unassigned: crate::app::FrameChecks {
                    joint_checks: rejected,
                    ..Default::default()
                },
                ..Default::default()
            });
            self.core.scoped.view_vibration_case = None;
            self.core.scoped.view_lumped_vibration_case = None;
            self.core.scoped.stick_response = None;
            self.hydrate_saved_vibration_views(None, None);
            self.core.scoped.last_static = None;
            self.core.scoped.staleness.results_stale = true;
            self.core.scoped.staleness.last_run = None;
            self.core.scoped.holding_capacity_source = None;
            self.core.scoped.ds_wall_details.clear();
            self.core.scoped.ds_column_details.clear();
        } else if let Some(bundle) = self.core.scoped.results.as_mut() {
            let rejected = bundle
                .joint_checks
                .iter()
                .filter(|c| c.is_panel() && matches!(c.outcome, CheckOutcome::Skipped { .. }))
                .cloned()
                .collect();
            bundle.clear_design_results();
            bundle.joint_checks = rejected;
        }
        self.core.scoped.staleness.design_stale = true;
        let reason = analysis
            .into_iter()
            .chain(design)
            .collect::<Vec<_>>()
            .join(" / ");
        self.core.scoped.result_contract_notice = Some(reason.clone());
        self.report_notice(reason);
        true
    }

    pub(super) fn clear_result_contract_notice(&mut self) {
        if self.core.scoped.last_notice == self.core.scoped.result_contract_notice {
            self.core.scoped.last_notice = None;
        }
        self.core.scoped.result_contract_notice = None;
    }

    pub(super) fn take_results_for_analysis(&mut self) -> ResultsBundle {
        self.reject_result_contracts();
        let mut bundle = self.core.scoped.results.take().unwrap_or_default();
        bundle.analysis_contract_version = Some(ANALYSIS_CONTRACT_VERSION);
        self.clear_result_contract_notice();
        bundle
    }

    pub(super) fn panel_issues(&self) -> Vec<JointCheck> {
        let model = &self.core.model;
        let mut rejected = Vec::new();
        for node in &model.nodes {
            for plane in
                sepika_core::panel_zone::panel_joint_planes(model, node.id, &model.elements)
            {
                let members = model.elements.iter().filter(|e| {
                    e.nodes.contains(&node.id)
                        && (sepika_core::panel_zone::member_orientation(model, e)
                            == Some(sepika_core::panel_zone::MemberOrientation::Column)
                            || plane.beams.iter().any(|b| b.element == e.id))
                });
                if let Err(reason) =
                    sepika_core::panel_zone::resolve_panel_joint(model, node.id, members)
                {
                    use sepika_design_jp::joint_wiring::{JointKind, PanelIssue};
                    let issue = PanelIssue::new(&plane, &reason);
                    rejected.push(JointCheck::new(
                        node.id,
                        JointKind::Panel {
                            axis: None,
                            issue: Some(issue),
                        },
                        format!("パネルゾーン(S) {}", plane.label()),
                        CheckOutcome::Skipped {
                            reason: reason.to_string(),
                        },
                    ));
                }
            }
        }

        rejected
    }

    pub(super) fn reject_unsupported_panel_results(&mut self, allow_recorded_skips: bool) -> bool {
        let Some(saved) = self.core.scoped.results.as_ref() else {
            return false;
        };
        let has_analysis_results = saved.has_analysis_results();
        let has_panel_success = saved
            .joint_checks
            .iter()
            .any(|check| check.is_panel() && matches!(check.outcome, CheckOutcome::Checked(_)));
        // 空の結果容器や床板だけの直接設計には、流用を拒否すべき架構解析応力がない。
        if !has_analysis_results && !has_panel_success {
            return false;
        }
        let mut rejected = self.panel_issues();
        if allow_recorded_skips
            && !rejected.is_empty()
            && self.require_selected_static_input().is_ok()
        {
            rejected.retain(|j| {
                !j.skipped_panel_issue()
                    .is_some_and(|issue| saved.records_panel_issue(j.node, issue))
            });
        }
        if rejected.is_empty() {
            return false;
        }
        let reasons = rejected
            .iter()
            .filter_map(|check| match &check.outcome {
                CheckOutcome::Skipped { reason } => Some(reason.as_str()),
                _ => None,
            })
            .collect::<Vec<_>>()
            .join(" / ");
        // 全体解析の応力は接合部の剛性と連成するため、旧成功成果の他面だけを再認証できない。
        self.core.scoped.results = Some(ResultsBundle {
            unassigned: crate::app::FrameChecks {
                joint_checks: rejected,
                ..Default::default()
            },
            ..Default::default()
        });
        self.core.scoped.last_static = None;
        self.core.scoped.staleness.results_stale = true;
        self.core.scoped.staleness.design_stale = true;
        self.core.scoped.staleness.last_run = None;
        self.report_notice(format!("既存の解析・検定結果は利用不可です。標準パネルの適用条件を再確認して解析を再実行してください: {reasons}"));
        true
    }
    /// 現在runの明示評価点を目的別に保存する。目的別runは次の解析で上書きしない。
    pub fn adopt_holding_evaluation(
        &mut self,
        purpose: sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose,
    ) -> Result<(), String> {
        self.adopt_holding_evaluation_for(
            self.core.scoped.pushover_view_dir,
            self.core.analysis_cfg.push_sign,
            purpose,
        )
    }

    pub(crate) fn adopt_holding_evaluation_for(
        &mut self,
        dir: SeismicDir,
        sign: sepika_solver::nonlinear::pushover::PushoverSign,
        purpose: sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose,
    ) -> Result<(), String> {
        use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;
        self.require_result_input(ResultInputKey::Pushover(dir))?;
        let po = self
            .pushover_for(dir)
            .ok_or("対象方向の増分解析結果がありません")?;
        let conditions = self.core.analysis_cfg;
        if self::holding_run_sign(po) != sign {
            return Err("対象方向・符号の増分解析結果がありません".into());
        }
        if let Some(reason) = rc_wall_shear_limit_reason(po) {
            return Err(reason);
        }
        if purpose == EvaluationPurpose::HoldingCapacity {
            po.target_qu_step(&self.core.model)?;
        }
        let point = if purpose == EvaluationPurpose::Ds {
            &po.ds_evaluation
        } else {
            &po.capacity_evaluation
        }
        .as_ref()
        .ok_or("目的別評価点が未指定です")?;
        if self.result_input_with_settings(&ResultInputKey::Pushover(dir), conditions)
            != point.input_generation
            || point.direction != dir
        {
            return Err("目的別評価点の方向・生成入力が現在のモデルと一致しません".into());
        }
        let model = holding_analysis_model(&self.core.model);
        let point = holding_point_at_wall_failure(&model, po, point, purpose)?.into_owned();
        let mut run = po.clone();
        // 破壊前の評価点でも壁の保証設計には長期載荷直後の応力と評価点までの圧縮履歴が必要。
        let check_walls = run
            .rc_wall_shear
            .as_ref()
            .is_some_and(|h| !h.eligible_walls.is_empty());
        if !check_walls && run.rc_wall_shear_break().is_none() && !run.has_brittle_break() {
            if let Some(history) = &mut run.confirmed_history {
                history.retain(|r| {
                    r.step == point.step
                        || r.step == 0
                            && r.members.iter().any(|member| {
                                member.rc_column_actions.is_some()
                                    || member.rc_column_force_issue.is_some()
                            })
                });
            }
            if let Some(history) = &mut run.wall_history {
                history.retain(|r| r.step == point.step);
            }
            if let Some(history) = &mut run.rc_wall_shear {
                history.checks.retain(|record| record.step == point.step);
            }
        }
        if purpose == EvaluationPurpose::Ds {
            run.ds_evaluation = Some(point.clone());
            run.capacity_evaluation = None;
        } else {
            run.ds_evaluation = None;
            run.capacity_evaluation = Some(point.clone());
        }
        let adoptions = &mut self
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .holding_evaluations;
        let same_purpose_direction = |input: &HoldingEvaluationInput| {
            input.point.direction == dir
                && input.point.purpose == purpose
                && self::holding_run_sign(&input.run) == sign
        };
        let mut existing = adoptions
            .iter()
            .filter(|input| same_purpose_direction(input));
        let same_run = existing
            .next()
            .filter(|_| existing.next().is_none())
            .filter(|input| {
                input.point.run_id == point.run_id
                    && input.point.input_generation == point.input_generation
            });
        let existing = same_run.filter(|input| input.point.step == point.step);
        let rc_column_confirmations = same_run.map_or_else(Default::default, |input| {
            let mut confirmations = input.rc_column_confirmations.clone();
            if existing.is_none() {
                confirmations.retain_bond_inputs(input.column_step());
            }
            confirmations
        });
        let input = HoldingEvaluationInput {
            point,
            conditions,
            run,
            rc_column_confirmations,
            member_reviews: Vec::new(),
            other_collapse: existing.and_then(|input| input.other_collapse.clone()),
            steel_checks: existing
                .map(|input| input.steel_checks.clone())
                .unwrap_or_default(),
            rc_joint_alpha: existing
                .map_or_else(rc_joint_ds::default_alpha, |input| input.rc_joint_alpha),
        };
        adoptions.retain(|input| !same_purpose_direction(input));
        adoptions.push(input);
        self.holding_input_changed(dir, sign, true);
        Ok(())
    }

    pub fn holding_evaluation_is_current(&self, input: &HoldingEvaluationInput) -> bool {
        self.core.scoped.results.as_ref().is_some_and(|bundle| {
            bundle.analysis_contract_version == Some(ANALYSIS_CONTRACT_VERSION)
        }) && holding_run_sign(&input.run) == input.conditions.push_sign
            && input.point.input_generation
                == self.result_input_with_settings(
                    &ResultInputKey::Pushover(input.point.direction),
                    input.conditions,
                )
    }

    fn calculation_model(&self) -> sepika_core::model::Model {
        self.core.model.calculation_model()
    }

    pub fn result_input(&self, key: &ResultInputKey) -> Vec<u8> {
        self.result_input_with_settings(key, self.core.analysis_cfg)
    }

    pub(super) fn relevant_settings(
        key: &ResultInputKey,
        cfg: AnalysisSettings,
    ) -> AnalysisSettings {
        let mut relevant = AnalysisSettings {
            ai_mode: cfg.ai_mode,
            z: cfg.z,
            soil: cfg.soil,
            c0: cfg.c0,
            mass_method: cfg.mass_method,
            heavy_snow_zone: cfg.heavy_snow_zone,
            snow_delta1: cfg.snow_delta1,
            snow_delta3: cfg.snow_delta3,
            threads: cfg.threads,
            ..Default::default()
        };
        if let ResultInputKey::Pushover(dir) = key {
            relevant.push_dir = *dir;
            relevant.push_sign = cfg.push_sign;
            relevant.push_steps = cfg.push_steps;
            relevant.push_load_factor_limit = cfg.push_load_factor_limit;
            relevant.push_max_disp = cfg.push_max_disp;
            relevant.push_use_max_disp = cfg.push_use_max_disp;
            relevant.push_use_drift_angle = cfg.push_use_drift_angle;
            relevant.push_drift_denom = cfg.push_drift_denom;
            relevant.push_min_stiffness_ratio = cfg.push_min_stiffness_ratio;
            relevant.push_apply_long_term = cfg.push_apply_long_term;
            relevant.push_omit_gravity_bending = cfg.push_omit_gravity_bending;
            relevant.ductility_method = cfg.ductility_method;
        }
        relevant
    }

    pub(super) fn input_model_before_auto_loads(
        &self,
        key: &ResultInputKey,
        cfg: AnalysisSettings,
    ) -> sepika_core::model::Model {
        let mut model = self.calculation_model();
        if matches!(key, ResultInputKey::Static(_) | ResultInputKey::Combo(_)) {
            CombinationInputs::take(&mut model);
        } else {
            for combo in &mut model.combinations {
                combo.display_only = false;
            }
        }
        let selected = if let ResultInputKey::Pushover(dir) = key {
            Some(sepika_solver::nonlinear::pushover::brittle_index(
                *dir,
                cfg.push_sign,
            ))
        } else {
            None
        };
        for (i, selection) in model.stress_cfg.rc_brittle.iter_mut().enumerate() {
            if Some(i) != selected {
                *selection = Default::default();
            }
        }
        if !matches!(key, ResultInputKey::LumpedTimeHistory(_)) {
            model.lumped_skeleton_intervals.clear();
        }
        model
    }

    pub(super) fn result_input_with_settings(
        &self,
        key: &ResultInputKey,
        cfg: AnalysisSettings,
    ) -> Vec<u8> {
        let relevant = Self::relevant_settings(key, cfg);
        let mut model = self.input_model_before_auto_loads(key, cfg);
        if matches!(key, ResultInputKey::Pushover(_)) {
            let generated = sepika_job::auto_loads::compute_seismic_auto_load_cases(
                &model,
                &cfg,
                self.result_generation_period(key, cfg),
            );
            sepika_job::auto_loads::apply_auto_load_cases(&mut model, &generated.cases);
        }
        if matches!(key, ResultInputKey::Modal) {
            // 固有周期で再生成する EX/EY を含めると、Ai 更新だけで固有値自身が
            // 陳腐化する。固有値の剛性・質量行列はこれらの水平荷重に依存しない。
            model
                .load_cases
                .retain(|case| !is_standard_seismic_case(case));
        }
        if matches!(
            key,
            ResultInputKey::TimeHistory(_) | ResultInputKey::LumpedTimeHistory(_)
        ) {
            let input = self
                .core
                .scoped
                .results
                .as_ref()
                .and_then(|bundle| bundle.input_records.iter().find(|(saved, _)| saved == key))
                .and_then(|(_, input)| rmp_serde::from_slice::<VibrationResultInput>(input).ok());
            input
                .map(|mut input| {
                    input.model = model;
                    rmp_serde::to_vec_named(&input).expect("時刻歴入力の直列化")
                })
                .unwrap_or_default()
        } else {
            rmp_serde::to_vec_named(&(model, relevant, self.result_generation_period(key, cfg)))
                .expect("計算入力の直列化")
        }
    }

    pub(super) fn result_generation_period(
        &self,
        key: &ResultInputKey,
        cfg: AnalysisSettings,
    ) -> Option<f64> {
        if !matches!(cfg.ai_mode, AiMode::SemiPrecise) {
            return None;
        }
        let depends_on_seismic = match key {
            ResultInputKey::Pushover(_) | ResultInputKey::Static(StaticCaseKey::Seismic(_)) => true,
            ResultInputKey::Static(StaticCaseKey::User(id)) => self
                .core
                .model
                .load_cases
                .iter()
                .any(|case| case.id == *id && is_standard_seismic_case(case)),
            ResultInputKey::Combo(id) => self
                .core
                .model
                .combinations
                .iter()
                .find(|combo| combo.id == *id)
                .is_some_and(|combo| {
                    combo.terms.iter().any(|(id, _)| {
                        self.core
                            .model
                            .load_cases
                            .iter()
                            .any(|case| case.id == *id && is_standard_seismic_case(case))
                    })
                }),
            ResultInputKey::Modal
            | ResultInputKey::Design
            | ResultInputKey::TimeHistory(_)
            | ResultInputKey::LumpedTimeHistory(_) => false,
        };
        depends_on_seismic
            .then(|| {
                self.core
                    .scoped
                    .results
                    .as_ref()
                    .and_then(|r| r.modal.as_ref())
                    .and_then(|m| m.period.first().copied())
            })
            .flatten()
    }

    /// 検定が実際に採用した応力源。表示選択は生成証明として扱わない。
    pub fn selected_design_source(&self) -> Option<ResultInputKey> {
        match self.core.scoped.last_static {
            Some(StaticKey::Case(key)) => Some(ResultInputKey::Static(key)),
            Some(StaticKey::Combo(index)) => self
                .core
                .scoped
                .results
                .as_ref()
                .and_then(|r| r.combos.get(index))
                .map(|(_, c)| ResultInputKey::Combo(c.id)),
            None => None,
        }
    }

    pub(super) fn source_load(
        &self,
        key: &ResultInputKey,
    ) -> Result<sepika_job::member_design::DesignLoad, String> {
        match key {
            ResultInputKey::Static(key) => Ok(key.design_load()),
            ResultInputKey::Combo(id) => {
                Ok(sepika_job::member_design::DesignLoad::Combination(*id))
            }
            _ => Err("架構の検定対象が不正です".into()),
        }
    }

    pub(super) fn design_input(&self, bundle: &ResultsBundle) -> Vec<u8> {
        let term = !bundle.check_all_combinations
            && bundle.design_rows.first().and_then(DesignCheck::term) == Some(LoadTerm::Short);
        let mut seismic_combination = false;
        let mut digests = std::collections::HashMap::new();
        let sources: Vec<_> = bundle
            .design_rows
            .iter()
            .map(|row| {
                row.checks()?;
                let key = ResultInputKey::from(row.source);
                seismic_combination |= row.state.is_some_and(|state| {
                    state.combination
                        && state.action == sepika_design_jp::design_load::LoadAction::Seismic
                });
                let input = bundle.unique_input(&key).ok().map(|input| {
                    digests
                        .entry(std::sync::Arc::as_ptr(input))
                        .or_insert_with(|| references::digest(input))
                        .clone()
                });
                Some((key, input))
            })
            .collect();
        let mut model = self.calculation_model();
        for (slab, input) in model.slabs.iter_mut().zip(&self.core.model.slabs) {
            slab.plate.fixed_reinforcement = input.plate.fixed_reinforcement;
        }
        if seismic_combination
            && !self.core.analysis_cfg.rc_damage_control
            && self.core.analysis_cfg.qd_method != sepika_design_jp::QdMethod::Qd2
        {
            for (slab, input) in model.slabs.iter_mut().zip(&self.core.model.slabs) {
                slab.plate
                    .top_reinforcement
                    .clone_from(&input.plate.top_reinforcement);
            }
        }
        let combinations = CombinationInputs::take(&mut model);
        let shared = sources
            .iter()
            .flatten()
            .find_map(|(key, digest)| Some((key, digest.as_ref()?)))
            .and_then(|(key, digest)| {
                let input = bundle.unique_input(key).ok()?;
                let settings = Self::relevant_settings(key, self.core.analysis_cfg);
                let period = self.result_generation_period(key, self.core.analysis_cfg);
                let candidate = rmp_serde::to_vec_named(&(&model, settings, period)).ok()?;
                (candidate == **input).then(|| (key.clone(), digest.clone()))
            });
        let model = if let Some((key, digest)) = shared {
            DesignModel::Analysis {
                key,
                digest,
                combinations,
            }
        } else {
            combinations.restore(&mut model);
            DesignModel::Separate(Box::new(model))
        };
        rmp_serde::to_vec_named(&(
            model,
            term,
            self.core.analysis_cfg.rc_damage_control,
            self.core.analysis_cfg.qd_method,
            self.core.analysis_cfg.rc_shear_amplification,
            self.core.analysis_cfg.rc_beam_checks,
            self.core.analysis_cfg.rc_column_checks,
            self.core.analysis_cfg.heavy_snow_zone,
            self.core.analysis_cfg.rc_attached_shear,
            self.core.analysis_cfg.steel_compression_method,
            self.core.analysis_cfg.steel_route_two,
            self.core.analysis_cfg.column_beam,
            self.core.analysis_cfg.rc_wall_safety,
            sources,
        ))
        .expect("検定入力の直列化")
    }

    pub(super) fn record_design_input(&mut self) {
        let Some(bundle) = self.core.scoped.results.as_ref() else {
            return;
        };
        let input = self.design_input(bundle);
        let reference_source = self.input_reference();
        if let Some(bundle) = self.core.scoped.results.as_mut() {
            bundle.record_scoped_input(ResultInputKey::Design, input, reference_source);
        }
        self.record_design_assessments();
    }

    #[cfg(any(test, feature = "test-support"))]
    pub fn certify_design_fixture(&mut self) {
        self.core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .design_contract_version = Some(DESIGN_CONTRACT_VERSION);
        self.record_design_input();
    }

    pub fn require_design_input(&self) -> Result<(), String> {
        let bundle = self
            .core
            .scoped
            .results
            .as_ref()
            .ok_or("検定結果がありません")?;
        if let Some(reason) = contract_reason(
            "検定",
            bundle.design_contract_version,
            DESIGN_CONTRACT_VERSION,
        ) {
            return Err(reason);
        }
        if bundle.check_all_combinations {
            if bundle.design_rows.len() != self.core.model.combinations.len()
                || bundle.detail_index.is_some_and(|i| {
                    bundle
                        .design_rows
                        .get(i)
                        .and_then(DesignCheck::checks)
                        .is_none()
                })
                || bundle.detail_index.is_none()
                    && bundle.design_rows.iter().any(|row| row.checks().is_some())
            {
                return Err("検定対象の一覧が一致しません".into());
            }
        } else if bundle.design_rows.len() > 1
            || bundle.detail_index.is_some()
            || bundle
                .design_rows
                .first()
                .is_some_and(|row| row.checks().is_none())
        {
            return Err("個別検定の対象が一致しません".into());
        }
        let mut checked = Default::default();
        for (i, row) in bundle.design_rows.iter().enumerate() {
            let key = ResultInputKey::from(row.source);
            if bundle.check_all_combinations {
                let combo = &self.core.model.combinations[i];
                if key != ResultInputKey::Combo(combo.id)
                    || combo.display_only != matches!(row.status, CheckStatus::DisplayOnly)
                {
                    return Err("検定対象の組合せが一致しません".into());
                }
            }
            let load = sepika_job::member_design::MemberDesignLoad::resolve(
                &self.core.model,
                Ok(row.source),
                LoadTerm::Long,
            );
            if row.state != load.state().ok() {
                return Err("検定対象の荷重状態が一致しません".into());
            }
            if row.checks().is_some() {
                self.verified_design_cases(&key, &mut checked, load.terms())?;
            }
        }
        if **bundle.unique_input(&ResultInputKey::Design)? == self.design_input(bundle) {
            Ok(())
        } else {
            Err("検定結果は利用不可です。生成入力が欠落または現在のモデル・実効設計条件と不一致です。検定を再実行してください。".into())
        }
    }

    pub fn current_design_results(&self) -> Option<&ResultsBundle> {
        self.require_design_input().ok()?;
        self.core.scoped.results.as_ref()
    }

    pub(crate) fn vibration_result_input(&self, source: &TimeHistorySource) -> Vec<u8> {
        rmp_serde::to_vec_named(&VibrationResultInput {
            model: self.calculation_model(),
            analysis_identity: source.analysis_identity.clone(),
            identity: source.identity.clone(),
        })
        .expect("時刻歴生成入力の直列化")
    }

    fn vibration_result_input_is_valid(
        &self,
        bundle: &ResultsBundle,
        key: &ResultInputKey,
        current_model: bool,
    ) -> bool {
        let identity = match key {
            ResultInputKey::TimeHistory(id) => self
                .core
                .model
                .vibration_cases
                .iter()
                .find(|c| c.id == *id)
                .and_then(|c| c.input_identity.as_ref()),
            ResultInputKey::LumpedTimeHistory(id) => self
                .core
                .model
                .lumped_vibration_cases
                .iter()
                .find(|c| c.id == *id)
                .and_then(|c| c.input_identity.as_ref()),
            _ => return false,
        };
        let Some(identity) = identity else {
            return false;
        };
        if bundle.analysis_contract_version != Some(ANALYSIS_CONTRACT_VERSION) {
            return false;
        }
        let Some((_, input_bytes)) = bundle.input_records.iter().find(|(saved, _)| saved == key)
        else {
            return false;
        };
        let Ok(input) = rmp_serde::from_slice::<VibrationResultInput>(input_bytes) else {
            return false;
        };
        rmp_serde::to_vec_named(&input).unwrap() == **input_bytes
            && input.identity == *identity
            && input.identity
                == crate::app::vibration::vibration_identity(&(
                    &input.analysis_identity,
                    &input.model,
                ))
            && (!current_model
                || bincode::serialize(&input.model).unwrap()
                    == bincode::serialize(&self.calculation_model()).unwrap())
    }

    pub(super) fn filter_vibration_results(
        &self,
        bundle: &mut std::borrow::Cow<'_, ResultsBundle>,
    ) -> bool {
        let spatial: Vec<_> = bundle
            .time_histories
            .iter()
            .map(|(id, _)| *id)
            .filter(|id| {
                self.vibration_result_input_is_valid(
                    bundle,
                    &ResultInputKey::TimeHistory(*id),
                    false,
                )
            })
            .collect();
        let lumped: Vec<_> = bundle
            .lumped_results
            .iter()
            .map(|(id, _)| *id)
            .filter(|id| {
                self.vibration_result_input_is_valid(
                    bundle,
                    &ResultInputKey::LumpedTimeHistory(*id),
                    false,
                )
            })
            .collect();
        let rejected = spatial.len() != bundle.time_histories.len()
            || lumped.len() != bundle.lumped_results.len();
        let keep = |key: &ResultInputKey| match key {
            ResultInputKey::TimeHistory(id) => spatial.contains(id),
            ResultInputKey::LumpedTimeHistory(id) => lumped.contains(id),
            _ => true,
        };
        if rejected {
            let saved = bundle.to_mut();
            saved.time_histories.retain(|(id, _)| spatial.contains(id));
            saved.lumped_results.retain(|(id, _)| lumped.contains(id));
        }
        if bundle.input_records.iter().any(|(key, _)| !keep(key)) {
            bundle.to_mut().input_records.retain(|(key, _)| keep(key));
        }
        if bundle.time_history.is_some()
            && self
                .core
                .scoped
                .view_vibration_case
                .is_none_or(|id| !spatial.contains(&id))
        {
            bundle.to_mut().time_history = None;
        }
        if bundle.lumped.as_ref().is_some_and(|r| r.response.is_some())
            && self
                .core
                .scoped
                .view_lumped_vibration_case
                .is_none_or(|id| !lumped.contains(&id))
        {
            bundle.to_mut().lumped = None;
        }
        rejected
    }

    pub(in crate::app) fn job_input(&self) -> Vec<u8> {
        let period = matches!(self.core.analysis_cfg.ai_mode, AiMode::SemiPrecise)
            .then(|| self.design_seismic_period().ok())
            .flatten();
        bincode::serialize(&(self.calculation_model(), self.core.analysis_cfg, period))
            .expect("ジョブ入力の直列化")
    }

    pub fn require_selected_static_input(&self) -> Result<(), String> {
        let key = match self.core.scoped.last_static {
            Some(StaticKey::Case(key)) => Some(ResultInputKey::Static(key)),
            Some(StaticKey::Combo(index)) => self
                .core
                .scoped
                .results
                .as_ref()
                .and_then(|r| r.combos.get(index))
                .map(|(_, c)| ResultInputKey::Combo(c.id)),
            None => None,
        }
        .ok_or_else(|| "参照解析結果の選択がありません。解析を再実行してください。".to_string())?;
        self.require_result_input(key)
    }

    pub fn require_result_input(&self, key: ResultInputKey) -> Result<(), String> {
        if matches!(key, ResultInputKey::Combo(_)) {
            let load = sepika_job::member_design::MemberDesignLoad::resolve(
                &self.core.model,
                self.source_load(&key),
                self.core.design_term,
            );
            return self
                .verified_design_cases(&key, &mut Default::default(), load.terms())
                .map(|_| ());
        }
        self.require_input_record(key)
    }

    pub(super) fn require_input_record(&self, key: ResultInputKey) -> Result<(), String> {
        if key == ResultInputKey::Design {
            return self.require_design_input();
        }
        if let Some(bundle) = self
            .core
            .scoped
            .results
            .as_ref()
            .filter(|b| b.has_analysis_results())
        {
            if let Some(reason) = contract_reason(
                "解析",
                bundle.analysis_contract_version,
                ANALYSIS_CONTRACT_VERSION,
            ) {
                return Err(reason);
            }
        }
        if matches!(
            key,
            ResultInputKey::TimeHistory(_) | ResultInputKey::LumpedTimeHistory(_)
        ) {
            return if self
                .core
                .scoped
                .results
                .as_ref()
                .is_some_and(|bundle| self.vibration_result_input_is_valid(bundle, &key, true))
            {
                Ok(())
            } else {
                Err("時刻歴結果の生成入力が欠落または入力識別・現在のモデルと不一致です。再実行してください。".into())
            };
        }
        let input = self
            .core
            .scoped
            .results
            .as_ref()
            .and_then(|r| r.input_records.iter().find(|(k, _)| *k == key))
            .map(|(_, input)| input);
        if input.is_some_and(|input| **input == self.result_input(&key)) {
            return Ok(());
        }
        let label = match &key {
            ResultInputKey::Static(StaticCaseKey::Seismic(dir)) => format!("地震静的 {dir:?}"),
            ResultInputKey::Static(StaticCaseKey::User(id)) => format!("静的荷重ケース {id:?}"),
            ResultInputKey::Combo(id) => self
                .core
                .scoped
                .results
                .as_ref()
                .and_then(|r| r.combos.iter().find(|(_, c)| c.id == *id))
                .map_or_else(
                    || format!("静的組合せ ID {}", id.0),
                    |(name, _)| format!("静的組合せ「{name}」"),
                ),
            ResultInputKey::Pushover(dir) => format!("増分解析 {dir:?}"),
            ResultInputKey::Modal => "固有値解析".into(),
            ResultInputKey::Design => "検定".into(),
            ResultInputKey::TimeHistory(id) => format!("時刻歴解析 {}", id.0),
            ResultInputKey::LumpedTimeHistory(id) => format!("質点系時刻歴解析 {}", id.0),
        };
        match input {
            Some(_) => Err(format!("解析結果の利用は無効です。{label}の生成入力が現在のモデル・計算設定と一致しません。{label}を再実行してください。")),
            None => Err(format!("解析結果の利用は無効です。{label}の入力識別情報がありません。{label}を再実行してください。")),
        }
    }
}

fn is_standard_seismic_case(case: &sepika_core::model::LoadCase) -> bool {
    SeismicDir::from_standard_case(case).is_some()
}

#[cfg(test)]
mod tests {

    use super::*;
    use sepika_core::{dof::Dof6Mask, ids::StoryId};

    pub(super) fn ready() -> App {
        let mut app = App::default();
        app.load_model(crate::app::tests::with_explicit_pushover_gravity(
            crate::sample::portal_frame(),
        ));
        app.core.analysis_cfg.threads = 1;
        app.core.analysis_cfg.push_steps = 3;
        app.generate_stories_action();
        app.run_seismic(SeismicDir::X);
        app.run_seismic(SeismicDir::Y);
        app.run_pushover();
        super::super::tests::select_holding_points(&mut app);
        assert!(app.compute_unconfirmed_holding_capacity().is_ok());
        app
    }

    #[test]
    fn 採用点は層最大値へ暗黙変換せず同じ確定状態を記録する() {
        let mut app = ready();
        let source = app.core.scoped.holding_capacity_source.as_ref().unwrap();
        let step = source.capacity_point.step;
        assert!(source.qu_steps.iter().all(|s| *s == Some(step)));
        assert_eq!(source.response_step, Some(source.ds_point.step));
        assert!(source
            .ds_forces
            .iter()
            .all(|f| f.residual_n.abs() <= f.tolerance_n));
        app.core.model.materials[0].fy = None;
        assert!(app.compute_holding_capacity().is_err());
        assert!(app.core.scoped.holding_capacity_source.is_none());
    }

    #[test]
    fn 材料編集後に静的解析だけ再実行しても旧増分結果は使えない() {
        let mut app = ready();
        app.core.model.materials[0].fy = None;
        app.core.scoped.staleness.mark_edited();
        app.run_seismic(SeismicDir::X);
        assert!(!app.core.scoped.staleness.results_stale);
        let reason = app.compute_holding_capacity().err().expect("拒否される");
        assert!(
            reason.contains("増分解析 X") && reason.contains("一致しません"),
            "{reason}"
        );
        assert!(app.core.scoped.holding_capacity_source.is_none());
        app.core.model.materials[0].fy = Some(235.0);
        app.run_seismic(SeismicDir::X);
        app.run_seismic(SeismicDir::Y);
        app.run_pushover();
        super::super::tests::select_holding_points(&mut app);
        assert!(app.compute_unconfirmed_holding_capacity().is_ok());
    }

    #[test]
    fn 各計算入力の編集後は保有耐力判定が無効になる() {
        let base = ready();
        let edits: &[fn(&mut App)] = &[
            |a| a.core.model.materials[0].fc = Some(99.0),
            |a| a.core.model.materials[0].fy = None,
            |a| a.core.model.sections[0].area *= 1.1,
            |a| a.core.model.sections[0].shape = None,
            |a| {
                a.core.model.set_member_end_sections(
                    ElemId(0),
                    [Some(sepika_core::ids::SectionId(0)), None],
                )
            },
            |a| {
                a.core.model.wall_attrs.push(sepika_core::model::WallAttr {
                    elem: ElemId(0),
                    opening_area: 1.0,
                    opening_weight: 0.0,
                    slit: Default::default(),
                    openings: Vec::new(),
                    finish_intensity: 0.0,
                })
            },
            |a| a.core.model.load_cases[0].member.clear(),
            |a| {
                a.core
                    .model
                    .combinations
                    .push(sepika_core::model::LoadCombination {
                        id: sepika_core::ids::LoadCombinationId(0),
                        display_only: false,
                        name: "追加".into(),
                        terms: vec![(LoadCaseId(0), 1.0)],
                    })
            },
            |a| a.core.model.stories[0].seismic_weight = Some(1.0),
            |a| a.core.analysis_cfg.z = 0.8,
            |a| a.core.analysis_cfg.push_steps += 1,
            |a| a.core.analysis_cfg.push_load_factor_limit += 1,
            |a| a.core.analysis_cfg.push_omit_gravity_bending = true,
            |a| {
                a.core
                    .model
                    .stress_cfg
                    .rc_frame_stiffness
                    .exclude_wings_from_column_area = true
            },
            |a| {
                a.core.model.stress_cfg.rc_column_shear_method =
                    sepika_core::model::RcColumnShearMethod::PrimaryYield
            },
            |a| {
                a.core.model.stress_cfg.rc_wing_shear_method =
                    sepika_core::model::RcWingShearMethod::Amplified
            },
            |a| {
                a.core.model.stress_cfg.rc_column_rank_method =
                    sepika_core::model::RcColumnRankMethod::OpeningEnvelope
            },
            |a| {
                a.core.model.stress_cfg.wall_shear_area_method =
                    sepika_core::model::WallShearAreaMethod::RectangularPlate
            },
            |a| {
                a.core.model.stress_cfg.consider_rigid_zones =
                    !a.core.model.stress_cfg.consider_rigid_zones
            },
            |a| {
                a.core.model.stress_cfg.rigid_zone_consider_walls =
                    !a.core.model.stress_cfg.rigid_zone_consider_walls
            },
        ];
        for (index, edit) in edits.iter().enumerate() {
            let mut app = App::default();
            app.core.model = base.core.model.clone();
            app.core.analysis_cfg = base.core.analysis_cfg;
            app.core.scoped.results = base.core.scoped.results.clone();
            edit(&mut app);
            assert!(app.compute_holding_capacity().is_err(), "編集 {index}");
        }
    }

    #[test]
    fn 方向不足と他方向の旧結果は代用しない() {
        let mut app = ready();
        app.set_pushover_view_dir(SeismicDir::Y);
        let reason = app.compute_holding_capacity().err().expect("拒否される");
        assert!(reason.contains("増分解析 Y"), "{reason}");
        app.set_pushover_view_dir(SeismicDir::X);
        app.run_seismic(SeismicDir::Y);
        app.core.analysis_cfg.push_dir = SeismicDir::Y;
        app.run_pushover();
        super::super::tests::select_holding_points(&mut app);
        assert!(app.compute_unconfirmed_holding_capacity().is_ok());
        app.core.model.materials[0].fy = Some(345.0);
        app.run_seismic(SeismicDir::X);
        app.run_seismic(SeismicDir::Y);
        app.core.analysis_cfg.push_dir = SeismicDir::X;
        app.run_pushover();
        super::super::tests::select_holding_points(&mut app);
        assert!(app.compute_unconfirmed_holding_capacity().is_ok());
        app.set_pushover_view_dir(SeismicDir::Y);
        let reason = app.compute_holding_capacity().err().expect("拒否される");
        assert!(
            reason.contains("増分解析 Y") && reason.contains("一致しません"),
            "{reason}"
        );
    }

    #[test]
    fn 略算_qudは固有値に依存せず偏心精算の静的結果は入力一致を要求する() {
        let mut app = ready();
        app.run_seismic(SeismicDir::Y);
        app.run_eigen(1);
        assert!(app.compute_unconfirmed_holding_capacity().is_ok());
        app.core.model.materials[0].fy = Some(345.0);
        app.run_seismic(SeismicDir::X);
        app.run_pushover();
        super::super::tests::select_holding_points(&mut app);
        assert!(app
            .compute_holding_capacity()
            .err()
            .expect("拒否される")
            .contains("地震静的 Y"));
        app.run_seismic(SeismicDir::Y);
        assert!(app.compute_unconfirmed_holding_capacity().is_ok());
        app.run_eigen(1);
        assert!(app.compute_unconfirmed_holding_capacity().is_ok());
    }

    #[test]
    fn 精算周期は固有値を再解析しても標準地震結果として採用しない() {
        let mut app = ready();
        app.run_eigen(1);
        app.core.analysis_cfg.ai_mode = AiMode::SemiPrecise;
        app.run_eigen(1);
        app.run_static_all();
        assert!(app.compute_holding_capacity().is_err());
        let old_period = app.design_seismic_period().unwrap();
        app.core.model.materials[0].young *= 0.5;
        app.run_eigen(1);
        assert!(app.design_seismic_period().unwrap() > old_period);
        app.run_static_all();
        assert!(app.compute_holding_capacity().is_err());
        assert!(app
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .seismic(SeismicDir::X)
            .is_none());
        assert!(app
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .seismic(SeismicDir::Y)
            .is_none());
    }

    #[test]
    fn 略算周期での固有値更新は地震結果の入力識別を変えない() {
        let mut app = ready();
        app.run_eigen(1);
        let push_input = app.result_input(&ResultInputKey::Pushover(SeismicDir::X));
        let static_input = app.result_input(&ResultInputKey::Static(StaticCaseKey::Seismic(
            SeismicDir::X,
        )));
        app.run_eigen(3);
        assert_eq!(
            app.result_input(&ResultInputKey::Pushover(SeismicDir::X)),
            push_input
        );
        assert_eq!(
            app.result_input(&ResultInputKey::Static(StaticCaseKey::Seismic(
                SeismicDir::X
            ))),
            static_input
        );
        assert!(app.compute_unconfirmed_holding_capacity().is_ok());
    }

    #[test]
    fn 時刻歴だけ再実行しても旧増分結果を最新にしない() {
        let mut app = ready();
        app.core.model.materials[0].fy = Some(345.0);
        app.run_time_history(sepika_solver::dynamic::timehistory::GroundMotion {
            dt: 0.01,
            accel_x: vec![0.0; 3],
            accel_y: None,
        });
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
        assert!(!app.core.scoped.staleness.results_stale);
        assert!(app
            .compute_holding_capacity()
            .err()
            .expect("拒否される")
            .contains("増分解析 X"));
    }

    #[test]
    fn 長期組合せが旧結果でも現行の地震結果で偏心率と必要耐力を算定できる() {
        let mut app = ready();
        let index = app.core.model.ultimate_gravity_combination.unwrap();
        app.core.model.combinations[index].name = "長期".into();
        app.run_static_all();
        app.run_pushover();
        super::super::tests::select_holding_points(&mut app);
        assert!(app.compute_unconfirmed_holding_capacity().is_ok());
        app.core.model.materials[0].fy = Some(345.0);
        app.run_seismic(SeismicDir::X);
        app.run_seismic(SeismicDir::Y);
        app.run_pushover();
        super::super::tests::select_holding_points(&mut app);
        assert!(app
            .require_result_input(ResultInputKey::Combo(app.core.model.combinations[index].id))
            .is_err());
        let result = app.compute_unconfirmed_holding_capacity().unwrap().0;
        assert!(result.stories[0].qun > 0.0);
        assert!(result.stories[0].re.is_finite());
    }

    #[test]
    fn 剛域反映で変化した入力も判定前に検査する() {
        let mut app = ready();
        app.core.model.elements[2].rigid_zone.face_i = None;
        let input = app.result_input(&ResultInputKey::Pushover(SeismicDir::X));
        app.core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .record_input(ResultInputKey::Pushover(SeismicDir::X), input);
        assert!(app
            .compute_holding_capacity()
            .err()
            .expect("拒否される")
            .contains("一致しません"));
        assert!(app.core.model.elements[2].rigid_zone.face_i.is_some());
    }

    #[test]
    fn 入力識別欠落の復元結果は判定に使えない() {
        let mut app = ready();
        let mut bundle = app.core.scoped.results.take().unwrap();
        bundle.input_records.clear();
        let bytes = rmp_serde::to_vec_named(&bundle).unwrap();
        app.core.scoped.results = Some(rmp_serde::from_slice(&bytes).unwrap());
        let reason = app.compute_holding_capacity().err().expect("拒否される");
        assert!(reason.contains("入力識別情報がありません"));
        app.run_seismic(SeismicDir::X);
        app.run_seismic(SeismicDir::Y);
        app.run_pushover();
        super::super::tests::select_holding_points(&mut app);
        let bytes = rmp_serde::to_vec_named(app.core.scoped.results.as_ref().unwrap()).unwrap();
        app.core.scoped.results = Some(rmp_serde::from_slice(&bytes).unwrap());
        assert!(app.compute_unconfirmed_holding_capacity().is_ok());
    }

    #[test]
    fn 計算中編集の旧ジョブ結果は破棄される() {
        let mut app = ready();
        let old_qu = app.pushover_for(SeismicDir::X).unwrap().qu;
        app.start_pushover_job();
        assert!(app.core.scoped.job.is_some());
        app.core.model.materials[0].fy = Some(345.0);
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(10);
        while !app.poll_job() {
            assert!(std::time::Instant::now() < deadline);
            std::thread::yield_now();
        }
        assert!(app
            .core
            .scoped
            .last_error
            .as_ref()
            .unwrap()
            .contains("旧入力の解析結果を破棄"));
        assert_eq!(app.pushover_for(SeismicDir::X).unwrap().qu, old_qu);
        assert!(app.compute_holding_capacity().is_err());
    }

    #[test]
    fn 略算_qudは固有値の参考周期があっても独立略算値を採用する() {
        let mut app = ready();
        app.core.model.stories[1].weight_override = Some(100_000.0);
        app.run_seismic(SeismicDir::X);
        app.run_seismic(SeismicDir::Y);
        app.run_pushover();
        super::super::tests::select_holding_points(&mut app);
        let baseline = app
            .compute_unconfirmed_holding_capacity()
            .unwrap()
            .0
            .stories[0]
            .qud;
        assert!((baseline - 100_000.0).abs() < 1e-8);
        app.run_eigen(1);
        app.core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .modal
            .as_mut()
            .unwrap()
            .period[0] = 20.0;
        let with_modal = app
            .compute_unconfirmed_holding_capacity()
            .unwrap()
            .0
            .stories[0]
            .qud;
        assert_eq!(baseline, with_modal);
    }

    #[test]
    fn 必要耐力用地震力は未検証精算塔屋と指定_ci副剛床を拒否する() {
        let mut app = ready();
        app.core.analysis_cfg.ai_mode = AiMode::SemiPrecise;
        assert!(app
            .compute_holding_capacity()
            .err()
            .unwrap()
            .contains("未対応"));
        app.core.analysis_cfg.ai_mode = AiMode::Approx;
        app.core.model.stories[1].level_kind =
            sepika_core::model::StoryLevelKind::Penthouse { k: 1.0 };
        assert!(app
            .compute_holding_capacity()
            .err()
            .unwrap()
            .contains("未検証"));
        app.core.model.stories[1].level_kind = Default::default();
        app.core
            .model
            .constraints
            .push(sepika_core::model::Constraint::RigidDiaphragm {
                story: StoryId(1),
                master: NodeId(2),
                slaves: vec![],
                weight: Some(100.0),
                ci_override: Some(0.3),
            });
        let error = app.compute_holding_capacity().err().unwrap();
        assert!(
            error.contains("指定 Ci") && error.contains("未対応"),
            "{error}"
        );
    }

    #[test]
    fn 保有耐力は地下を除いた地上の層番号と必要耐力を返す() {
        use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;

        let mut app = ready();
        let basement_node = NodeId(app.core.model.nodes.len() as u32);
        let spring_id = ElemId(app.core.model.elements.len() as u32);
        let mut basement = app.core.model.stories[1].clone();
        basement.id = StoryId(1);
        basement.name = "B1".into();
        basement.elevation = Some(1000.0);
        basement.node_ids = vec![basement_node];
        basement.weight_override = Some(100_000.0);
        basement.level_kind = sepika_core::model::StoryLevelKind::Basement { depth_mm: 0.0 };
        app.core.model.stories[1].id = StoryId(2);
        app.core.model.stories[1].weight_override = Some(100_000.0);
        for node in &mut app.core.model.nodes {
            if node.story == Some(StoryId(1)) {
                node.story = Some(StoryId(2));
            }
        }
        for constraint in &mut app.core.model.constraints {
            if let sepika_core::model::Constraint::RigidDiaphragm { story, .. } = constraint {
                if *story == StoryId(1) {
                    *story = StoryId(2);
                }
            }
        }
        app.core.model.stories.insert(1, basement);
        let mut node = app.core.model.nodes[0].clone();
        node.id = basement_node;
        node.coord[2] = 1000.0;
        node.story = Some(StoryId(1));
        node.restraint = Dof6Mask(0b111100);
        app.core.model.nodes.push(node);
        let mut spring = app.core.model.elements[0].clone();
        spring.id = spring_id;
        spring.kind = sepika_core::model::ElementKind::NodalSpring;
        spring.nodes = [NodeId(0), basement_node].into_iter().collect();
        spring.section = None;
        spring.spring = Some([1000.0, 1000.0, 0.0, 0.0, 0.0, 0.0]);
        app.core.model.elements.push(spring.clone());
        let mut node = app.core.model.nodes[basement_node.index()].clone();
        node.id = NodeId(app.core.model.nodes.len() as u32);
        node.coord[1] += 6000.0;
        spring.id = ElemId(app.core.model.elements.len() as u32);
        spring.nodes = [NodeId(0), node.id].into_iter().collect();
        app.core.model.nodes.push(node);
        let other = spring.nodes[1];
        app.core.model.elements.push(spring);
        app.core
            .model
            .constraints
            .push(sepika_core::model::Constraint::RigidDiaphragm {
                story: StoryId(1),
                master: basement_node,
                slaves: vec![other],
                weight: Some(100_000.0),
                ci_override: None,
            });
        let mut middle = app.core.model.nodes[basement_node.index()].clone();
        middle.id = NodeId(app.core.model.nodes.len() as u32);
        middle.coord[0] = 6000.0;
        let middle_id = middle.id;
        app.core.model.nodes.push(middle);
        app.core.model.stories[1].node_ids.push(middle_id);
        if let Some(sepika_core::model::Constraint::RigidDiaphragm { slaves, .. }) =
            app.core.model.constraints.last_mut()
        {
            slaves.push(middle_id);
        }
        app.core.model.elements[1].nodes[0] = middle_id;
        app.core.model.elements[0].nodes[0] = basement_node;
        let mut base = app.core.model.nodes[0].clone();
        base.id = NodeId(app.core.model.nodes.len() as u32);
        base.coord[1] += 6000.0;
        let other_base = base.id;
        app.core.model.nodes.push(base);
        for (bottom, top) in [
            (NodeId(0), basement_node),
            (other_base, other),
            (NodeId(1), middle_id),
        ] {
            let mut column = app.core.model.elements[0].clone();
            column.id = ElemId(app.core.model.elements.len() as u32);
            column.nodes = [bottom, top].into_iter().collect();
            app.core.model.elements.push(column);
        }
        let basement_column_id = app.core.model.elements.last().unwrap().id;
        app.run_seismic(SeismicDir::X);
        app.run_seismic(SeismicDir::Y);
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
        app.run_pushover();
        super::super::tests::select_holding_points(&mut app);
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
        let run = app
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .pushover_x
            .as_mut()
            .unwrap();
        let adopted_steps = [
            run.ds_evaluation.as_ref().unwrap().step,
            run.capacity_evaluation.as_ref().unwrap().step,
        ];
        let ds = run.ds_evaluation.as_mut().unwrap();
        ds.member_capacities_n
            .retain(|(id, _)| *id != basement_column_id);
        ds.member_capacities_n.push((basement_column_id, 0.0));
        for response in run
            .confirmed_history
            .as_mut()
            .unwrap()
            .iter_mut()
            .filter(|response| adopted_steps.contains(&response.step))
        {
            let basement = &mut response.cuts[0];
            for force in &mut basement.forces {
                force.force_n = 0.0;
            }
            basement.external_n = 0.0;
            basement.reference_n = 0.0;
            basement.support_n = 0.0;
        }
        for purpose in [EvaluationPurpose::Ds, EvaluationPurpose::HoldingCapacity] {
            app.adopt_holding_evaluation(purpose).unwrap();
        }
        app.core.design_rank_auto = true;
        let result = app.compute_unconfirmed_holding_capacity().unwrap().0;
        assert_eq!(result.stories.len(), 1);
        assert_eq!(result.stories[0].story, StoryId(2));
        assert!((result.stories[0].qud - 100_000.0).abs() < 1e-8);
        assert_eq!(result.stories[0].rs, 1.0);
        let ranked_ids: Vec<_> = result.member_ranks.iter().map(|(id, _)| id.0).collect();
        assert_eq!(ranked_ids, [0, 1, 2]);
        let source = app.core.scoped.holding_capacity_source.as_ref().unwrap();
        for forces in [&source.ds_forces, &source.capacity_forces] {
            assert_eq!(
                forces.iter().map(|force| force.layer).collect::<Vec<_>>(),
                [1]
            );
        }
        let bundle = app.core.scoped.results.as_ref().unwrap();
        for input in &bundle.holding_evaluations {
            let raw = input
                .run
                .reference_response(input.point.direction, input.point.step)
                .unwrap();
            assert_eq!(raw.cuts.len(), 2);
            assert!(raw.cuts[0]
                .evaluate()
                .unwrap_err()
                .contains("βuの分母がゼロ"));
        }
        let csv = crate::summary::build_report_csv(&app);
        for label in ["Ds判定", "保有耐力比較"] {
            assert!(csv.contains(&format!("{label} 層2 符号付き層切断面力[N]")));
            assert!(!csv.contains(&format!("{label} 層1 符号付き層切断面力[N]")));
            assert!(!csv.contains(&format!("{label}集計不能")));
        }
        let metrics = crate::summary::seismic_story_metrics_for_dir(&app, SeismicDir::X);
        assert!(!metrics[0].above_ground);
        assert_eq!(metrics[0].rs_ok, None);
        assert_eq!(metrics[1].rs, Ok(result.stories[0].rs));

        let bundle = app.core.scoped.results.as_mut().unwrap();
        let ds = bundle
            .holding_evaluations
            .iter_mut()
            .find(|input| input.point.purpose == EvaluationPurpose::Ds)
            .unwrap();
        let (_, q) = ds
            .point
            .member_capacities_n
            .iter_mut()
            .find(|(id, _)| id.0 == 0)
            .unwrap();
        let valid_q = std::mem::take(q);
        let reason = app.compute_unconfirmed_holding_capacity().err().unwrap();
        assert!(reason.contains("耐力入力が重複・非有限・非正"), "{reason}");
        let bundle = app.core.scoped.results.as_mut().unwrap();
        let ds = bundle
            .holding_evaluations
            .iter_mut()
            .find(|input| input.point.purpose == EvaluationPurpose::Ds)
            .unwrap();
        ds.point
            .member_capacities_n
            .iter_mut()
            .find(|(id, _)| id.0 == 0)
            .unwrap()
            .1 = valid_q;
        let capacity = bundle
            .holding_evaluations
            .iter_mut()
            .find(|input| input.point.purpose == EvaluationPurpose::HoldingCapacity)
            .unwrap();
        let state = capacity
            .run
            .capacity_curve
            .iter_mut()
            .find(|state| state.step == capacity.point.step)
            .unwrap();
        state.story_drift[0] = f64::NAN;
        let reason = app.compute_unconfirmed_holding_capacity().err().unwrap();
        assert!(reason.contains("層間変位が非有限"), "{reason}");
    }
}

#[cfg(test)]
mod purpose_tests {

    use super::*;
    use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;
    include!("../../tests/support/result_validity_fixtures.rs");

    #[test]
    fn 許容変形量内の終了点で不足を示し途中点への差し替えを拒否する() {
        let mut app = ready();
        app.core.analysis_cfg.push_max_disp = 0.5;
        app.run_pushover();
        let po = app.displayed_pushover().unwrap();
        let point = po.capacity_evaluation.as_ref().unwrap();
        let step = point.step;
        let end = po.capacity_curve.last().unwrap();
        assert_eq!(end.step, step);
        assert!((0.49995..=0.5).contains(&end.roof_disp));
        assert!(po.steps[step as usize].load_factor > 0.0);
        assert!(po.steps[step as usize].top_disp <= 0.5);
        assert!(po.ds_evaluation.is_none());
        assert!(point.selection_reason.contains("最大層間変形角"));
        let held = crate::summary::wall_response_rows(&app.core.model, po, Err("確認待ち".into()));
        let (_, candidate) = held
            .iter()
            .find(|(label, _)| label == "保有耐力比較の候補（参考）")
            .unwrap();
        assert!(candidate.contains(&format!("step {step} ")));
        assert!(candidate.contains("ベースシア"));
        assert!(candidate.contains("直後の超過確定点なし"));
        assert!(!held.iter().any(|(label, _)| label == "保有耐力比較採用点"));
        let end_step = end.step;
        super::super::tests::select_holding_points(&mut app);
        app.core.design_rank_auto = false;
        let (candidate, _) = app.compute_unconfirmed_holding_capacity().unwrap();
        let story = &candidate.stories[0];
        assert!(story.qu < story.qun);
        let reason = app.compute_holding_capacity().err().unwrap();
        let csv = crate::summary::build_report_csv(&app);
        for text in [reason, csv] {
            assert!(text.contains("層1 許容変形量で耐力不足"), "{text}");
            assert!(text.contains(&format!("Qu評価step {step}")));
            assert!(text.contains("不足量="));
        }
        let po = app
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .pushover_x
            .as_mut()
            .unwrap();
        po.capacity_evaluation.as_mut().unwrap().step = end_step - 1;
        assert!(app
            .adopt_holding_evaluation(EvaluationPurpose::HoldingCapacity)
            .unwrap_err()
            .contains("Quに使えません"));
        assert!(app
            .compute_unconfirmed_holding_capacity()
            .err()
            .unwrap()
            .contains("Quに使えません"));
        assert!(crate::summary::build_report_csv(&app).contains("指定点が一致しません"));
    }

    #[test]
    fn 初回超過でも荷重を細分して目標直下の水平加力点を採用する() {
        let mut app = ready();
        app.core.analysis_cfg.push_max_disp = 0.001;
        app.run_pushover();
        let po = app.displayed_pushover().unwrap();
        assert_eq!(po.steps[0].load_factor, 0.0);
        let step = po.capacity_evaluation.as_ref().unwrap().step as usize;
        assert_eq!(step + 1, po.steps.len());
        assert!(po.steps[step].load_factor > 0.0);
        assert!((0.0009999..=0.001).contains(&po.steps[step].top_disp));
        assert!(!crate::summary::build_report_csv(&app).contains("Qu未算定。初回"));
    }

    #[test]
    fn 共通入口は目的別点の未指定を法定既定点で埋めない() {
        let mut app = ready();
        assert!(app
            .compute_holding_capacity()
            .err()
            .unwrap()
            .contains("評価点を明示"));
    }

    #[test]
    fn 手動ランクは未使用の自動耐力入力を検査せず自動ランクは不正入力を拒否する() {
        let mut app = ready();
        super::super::tests::select_holding_points(&mut app);
        app.core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .pushover_x
            .as_mut()
            .unwrap()
            .ds_evaluation
            .as_mut()
            .unwrap()
            .member_capacities_n = vec![
            (sepika_core::ids::ElemId(0), 0.0),
            (sepika_core::ids::ElemId(0), f64::NAN),
        ];
        app.core.design_rank_auto = false;
        assert!(app.compute_unconfirmed_holding_capacity().is_ok());
        app.core.design_rank_auto = true;
        assert!(app
            .compute_holding_capacity()
            .err()
            .unwrap()
            .contains("耐力入力"));
    }

    fn two_purposes() -> App {
        let mut app = ready();
        super::super::tests::select_holding_points(&mut app);
        app.adopt_holding_evaluation(EvaluationPurpose::Ds).unwrap();
        app.core.analysis_cfg.push_max_disp = 2.0;
        app.run_pushover();
        super::super::tests::select_holding_points(&mut app);
        app.adopt_holding_evaluation(EvaluationPurpose::HoldingCapacity)
            .unwrap();
        assert_eq!(
            app.core
                .scoped
                .results
                .as_ref()
                .unwrap()
                .holding_evaluations
                .len(),
            2
        );
        app
    }

    #[test]
    fn rc_shear_reference_step_is_visible_but_cannot_be_adopted() {
        use sepika_core::ids::ElemId;
        use sepika_solver::nonlinear::pushover::{MemberShearYield, ShearYieldEvent};

        let mut app = ready();
        super::super::tests::select_holding_points(&mut app);
        let po = app
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .pushover_x
            .as_mut()
            .unwrap();
        let step = po.capacity_evaluation.as_ref().unwrap().step;
        po.shear_yields.push(ShearYieldEvent {
            step,
            elem: ElemId(0),
            detail: Some(MemberShearYield {
                at_i: true,
                is_rc: true,
                shear_n: [120_000.0, 0.0],
                limit_n: 100_000.0,
                governing_axis: Some(0),
                exactly_at_limit: false,
            }),
        });
        let error = app
            .adopt_holding_evaluation(EvaluationPurpose::HoldingCapacity)
            .unwrap_err();
        assert!(error.contains("参考結果"));
        let error = app.compute_unconfirmed_holding_capacity().err().unwrap();
        assert!(error.contains("終局せん断耐力Qu"));
        let csv = crate::summary::build_report_csv(&app);
        assert!(csv.contains("[線材のせん断応答]"));
        assert!(csv.contains(&format!("RC部材 0 可撓部i端 局所y step {step}")));
        assert!(csv.contains("120.000 kN"));
        assert!(csv.contains("Qu=100.000 kN"));
        assert!(app.core.scoped.holding_capacity_source.is_none());
    }

    #[test]
    fn 目的別run条件の差を許容し同時点の独立期待値と保存帳票を維持する() {
        let mut app = two_purposes();
        let bundle = app.core.scoped.results.as_mut().unwrap();
        let po = bundle.pushover_x.as_mut().unwrap();
        po.qu = 150_000.0;
        let entries = &mut app
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .holding_evaluations;
        for e in entries.iter_mut() {
            let qu = if e.point.purpose == EvaluationPurpose::Ds {
                150_000.0
            } else {
                120_000.0
            };
            let record = e
                .run
                .confirmed_history
                .as_mut()
                .unwrap()
                .first_mut()
                .unwrap();
            for cut in &mut record.cuts {
                let count = cut.forces.len() as f64;
                for f in &mut cut.forces {
                    f.force_n = qu / count;
                }
                cut.external_n = qu;
                cut.reference_n = qu;
                cut.support_n = 0.0;
            }
            for point in &mut e.run.capacity_curve {
                point.story_shear.fill(999_000.0);
            }
        }
        let (result, _) = app.compute_unconfirmed_holding_capacity().unwrap();
        assert_eq!(result.stories[0].qu, 120_000.0);
        let source = app.core.scoped.holding_capacity_source.as_ref().unwrap();
        assert_eq!(source.ds_forces[0].qu_n, 150_000.0);
        assert_eq!(source.capacity_forces[0].qu_n, 120_000.0);
        assert_ne!(source.ds_point.run_id, source.capacity_point.run_id);
        assert_ne!(
            source.ds_point.input_generation,
            source.capacity_point.input_generation
        );
        assert_eq!(source.ds_conditions.push_max_disp, 1.0);
        assert_eq!(source.capacity_conditions.push_max_disp, 2.0);
        let csv = crate::summary::build_report_csv(&app);
        for expected in [
            "解析経過の最大ベースシア[kN],150.00",
            "目的別採用run Ds",
            "目的別採用run HoldingCapacity",
            "Qu=150000",
            "Qu=120000",
            "残差=0",
            "許容差=",
            "generation_sha256=",
        ] {
            assert!(csv.contains(expected), "{expected}");
        }
        assert!(!csv.contains("保有水平耐力Qu[kN]"));
        let dir = std::env::temp_dir().join(format!("sepika-issue442-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("purpose-runs.ovika");
        app.save_project_to(path.clone());
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
        let mut loaded = App::default();
        loaded.open_project_from(path);
        assert!(
            loaded.core.scoped.last_error.is_none(),
            "{:?}",
            loaded.core.scoped.last_error
        );
        assert_eq!(
            loaded
                .core
                .scoped
                .results
                .as_ref()
                .unwrap()
                .holding_evaluations
                .len(),
            2
        );
        assert_eq!(
            loaded
                .compute_unconfirmed_holding_capacity()
                .unwrap()
                .0
                .stories[0]
                .qu,
            120_000.0
        );
        assert!(crate::summary::build_report_csv(&loaded).contains("Qu=150000"));
    }

    #[test]
    fn 目的別外力分布条件差は許容し標準名の手入力地震力と他荷重変更を拒否する() {
        use sepika_core::ids::{LoadCaseId, NodeId};
        use sepika_core::model::{LoadCase, LoadCaseKind, NodalLoad};
        let mut app = ready();
        let id = LoadCaseId(app.core.model.load_cases.len() as u32);
        app.core.model.load_cases.push(LoadCase {
            origin: Default::default(),
            id,
            name: "利用者荷重".into(),
            kind: LoadCaseKind::Dead,
            nodal: vec![NodalLoad::manual(
                NodeId(1),
                [0.0, 0.0, -200.0, 0.0, 0.0, 0.0],
            )],
            member: vec![],
        });
        app.run_seismic(SeismicDir::X);
        app.run_seismic(SeismicDir::Y);
        app.run_pushover();
        super::super::tests::select_holding_points(&mut app);
        app.adopt_holding_evaluation(EvaluationPurpose::Ds).unwrap();
        app.core.analysis_cfg.c0 = 0.3;
        app.core.analysis_cfg.push_max_disp = 2.0;
        app.run_seismic(SeismicDir::X);
        app.run_seismic(SeismicDir::Y);
        app.run_pushover();
        super::super::tests::select_holding_points(&mut app);
        app.adopt_holding_evaluation(EvaluationPurpose::HoldingCapacity)
            .unwrap();
        assert!(app.compute_unconfirmed_holding_capacity().is_ok());
        let ds = app
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .holding_evaluations[0]
            .clone();
        assert_eq!(ds.conditions.c0, 0.2);
        assert!(app.holding_evaluation_is_current(&ds));
        let ex = app
            .core
            .model
            .load_cases
            .iter_mut()
            .find(|c| c.name == "EX")
            .unwrap();
        ex.nodal.push(NodalLoad::manual(
            NodeId(1),
            [100.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        ));
        let ex_id = ex.id;
        let reason = sepika_job::compute::compute_linear_static(app.core.model.clone(), ex_id)
            .unwrap_err()
            .to_string();
        assert!(reason.contains("Ai 地震力の自動生成専用"));
        assert!(!app.holding_evaluation_is_current(&ds));
        assert!(app.compute_holding_capacity().is_err());
        assert!(crate::summary::build_report_csv(&app).contains("生成入力が現在モデルと不一致"));
        let removed = app
            .core
            .model
            .load_cases
            .iter_mut()
            .find(|c| c.name == "EX")
            .unwrap()
            .nodal
            .pop();
        assert!(removed.is_some_and(|nl| nl.source == sepika_core::model::LoadSource::Manual));
        assert!(app.holding_evaluation_is_current(&ds));
        app.core
            .model
            .load_cases
            .iter_mut()
            .find(|c| c.name == "利用者荷重")
            .unwrap()
            .nodal[0]
            .values[2] -= 1.0;
        assert!(!app.holding_evaluation_is_current(&ds));
        assert!(app.compute_holding_capacity().is_err());
    }

    #[test]
    fn 目的別run保持後もモデル材料荷重変更と識別欠落を拒否する() {
        for case in 0..4 {
            let mut mutated = two_purposes();
            match case {
                0 => mutated.core.model.materials[0].fy = Some(999.0),
                1 => mutated.core.model.nodes[0].coord[0] += 10.0,
                2 => mutated.core.model.stories[1].weight_override = Some(123.0),
                _ => {
                    mutated
                        .core
                        .scoped
                        .results
                        .as_mut()
                        .unwrap()
                        .holding_evaluations[0]
                        .run
                        .wall_run
                        .as_mut()
                        .unwrap()
                        .input_generation = None
                }
            }
            assert!(mutated.compute_holding_capacity().is_err(), "case {case}");
            assert!(mutated.core.scoped.holding_capacity_source.is_none());
        }
    }
}
