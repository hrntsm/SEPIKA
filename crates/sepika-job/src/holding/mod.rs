//! 静的応答と増分解析の確定点から、層別の Ds・Qu・Qun を評価する。
mod conditions;
mod history;
pub use history::{HoldingHistory, ResponseSeries, ResponseStep, StoryResponse};
pub mod confirmation;
pub mod points;
pub mod rc_column;

use crate::AnalysisSettings;
use points::{
    holding_point_at_wall_failure, validated_shear_step, HoldingCapacitySource,
    OtherCollapseConfirmation,
};
use sepika_core::{
    ids::ElemId, model::Model, structure_kind::member_structure_kind,
    wall_expand::WallExpansionIndex,
};
use sepika_design_jp::secondary::holding_capacity::{
    self as design, FrameType, HoldingCapacityResult, MemberRank,
};
use sepika_design_jp::secondary::holding_ds::{CapacityLayer, DsInput};
use sepika_design_jp::ultimate::RcBondAdoption;

use crate::compute_story_metrics;
use sepika_design_jp::secondary::story_metrics::{is_above_ground, StoryMetricsCtx};
use sepika_solver::nonlinear::pushover::{story_response::EvaluationPoint, PushoverResult};
use sepika_solver::statics::analysis::{AiMode, SeismicDir};
use std::borrow::Cow;

pub use sepika_design_jp::secondary::holding_ds::{NoncollapsedStoryDs, StoryDsDemand};

pub type HoldingCalculation = Result<(HoldingCapacityResult, Vec<MemberRank>), String>;

use sepika_solver::nonlinear::pushover::{
    story_response::{EvaluationPurpose, StoryForceEvaluation},
    MechanismType, PushoverTermination,
};

/// 同じ増分解析でも目的別に確定した評価点と切断面力を保持する。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct PointRecord {
    pub purpose: EvaluationPurpose,
    pub run_id: String,
    pub step: u32,
    pub selection_reason: String,
    pub member_capacities_n: Vec<(ElemId, f64)>,
    pub conditions: AnalysisSettings,
    pub termination: PushoverTermination,
    pub forces: Vec<Result<StoryForceEvaluation, String>>,
    pub members: Vec<sepika_solver::nonlinear::pushover::PushoverMemberResponse>,
    pub hinges: Vec<sepika_solver::nonlinear::pushover::HingeEvent>,
    /// 評価ステップより前の発生事象。過去の記録で履歴がない場合は None。
    #[serde(default)]
    pub earlier_hinges: Option<Vec<sepika_solver::nonlinear::pushover::HingeEvent>>,
    #[serde(default)]
    pub load_factor: Option<f64>,
    #[serde(default)]
    pub cuts: Option<Vec<sepika_solver::nonlinear::pushover::story_response::StoryCut>>,
}

impl PointRecord {
    fn selected(
        run: HoldingRun<'_>,
        point: &EvaluationPoint,
        response: &sepika_solver::nonlinear::pushover::story_response::ConfirmedStepResponse,
        forces: Vec<Result<StoryForceEvaluation, String>>,
    ) -> Self {
        Self {
            purpose: point.purpose,
            run_id: point.run_id.clone(),
            step: point.step,
            selection_reason: point.selection_reason.clone(),
            member_capacities_n: point.member_capacities_n.clone(),
            conditions: run.conditions,
            termination: run.run.termination.clone(),
            forces,
            members: response.members.clone(),
            load_factor: run
                .run
                .steps
                .get(point.step as usize)
                .map(|s| s.load_factor),
            cuts: Some(response.cuts.clone()),
            earlier_hinges: Some(
                run.run
                    .hinges
                    .iter()
                    .filter(|h| h.step < point.step)
                    .cloned()
                    .collect(),
            ),
            hinges: run
                .run
                .hinges
                .iter()
                .filter(|h| h.step == point.step)
                .cloned()
                .collect(),
        }
    }
}

#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct HoldingEvidence {
    #[serde(default)]
    pub groups: Vec<sepika_design_jp::secondary::holding_ds::DsGroupRecord>,
    #[serde(default)]
    pub history: Option<HoldingHistory>,
    pub ds: PointRecord,
    pub capacity: PointRecord,
    pub ds_mechanism: MechanismType,
    #[serde(default)]
    pub member_ranks: Vec<(ElemId, MemberRank)>,
    #[serde(default)]
    pub manual_rank: Option<MemberRank>,
    pub layers: Vec<sepika_design_jp::secondary::holding_ds::LayerComparison>,
}

#[derive(Default)]
pub struct HoldingOutput {
    pub evidence: Option<HoldingEvidence>,
    pub needs_analysis: bool,
    pub source: Option<HoldingCapacitySource>,
    pub shortfalls: Vec<sepika_core::diagnostic::Diagnostic>,
    pub noncollapsed: Vec<NoncollapsedStoryDs>,
    /// 付着照査又は鋼部材群の未確認による採用保留。保存済み評価点の採用条件と併せて報告する。
    pub adoption_held: bool,
    pub wall_details: Vec<String>,
    pub steel_details: Vec<String>,
}

impl HoldingOutput {
    pub fn noncollapsed_diagnostics(&self) -> Vec<sepika_core::diagnostic::Diagnostic> {
        let mut rows = Vec::new();
        for story in &self.noncollapsed {
            rows.extend(story.caution());
            if let Err(reason) = story
                .design
                .as_ref()
                .and_then(|design| design.qun_n.as_ref())
            {
                let mut d = sepika_core::diagnostic::Diagnostic::warning("D08010", reason)
                    .at(format!("第{}層", story.layer + 1));
                d.step = Some(story.step);
                rows.push(d);
            }
        }
        rows
    }
}

/// 評価に使う増分解析。生成入力は現在のモデルに当該解析条件を適用したもの。
#[derive(Clone, Copy)]
pub struct HoldingRun<'a> {
    pub run: &'a PushoverResult,
    pub point: Option<&'a EvaluationPoint>,
    pub conditions: AnalysisSettings,
    pub expected_generation: &'a [u8],
}

/// Ds と Qu は別々の確定点を指定できる。せん断破壊時は同じ崩壊点を使う。
pub struct HoldingInput<'a> {
    /// 判定の記録時だけ、評価に使った解析の全ステップの応答を保持する。
    pub record_history: bool,
    pub ds: HoldingRun<'a>,
    pub capacity: Option<HoldingRun<'a>>,
    pub other_collapse: Option<&'a OtherCollapseConfirmation>,
    pub seismic: StoryMetricsCtx<'a>,
    pub frame: FrameType,
    /// 自動判定では None。
    pub manual_rank: Option<MemberRank>,
    pub steel_checks: Option<&'a sepika_design_jp::secondary::steel_ds::SteelDsChecks>,
    pub wall_structure: bool,
    pub column_unavailable: &'a [String],
    pub column_ranks: &'a std::collections::HashMap<ElemId, MemberRank>,
    pub bond_for: &'a dyn Fn(ElemId) -> RcBondAdoption,
}

/// 壁展開前の層情報と、同じモデルから展開した壁要素・壁版の対応。
pub struct HoldingModel<'a> {
    original: &'a Model,
    expanded: Cow<'a, Model>,
    wall_index: Option<WallExpansionIndex>,
}

/// 必要保有水平耐力の算定用地震力 [N] と加力条件。
pub struct HoldingDemand<'a> {
    model: HoldingModel<'a>,
    qud: Vec<f64>,
    direction: SeismicDir,
    sign: sepika_solver::nonlinear::pushover::PushoverSign,
}

impl<'a> HoldingModel<'a> {
    pub fn new(model: &'a Model) -> Self {
        let (expanded, wall_index) = sepika_core::wall_expand::with_wall_index(model);
        Self {
            original: model,
            expanded,
            wall_index,
        }
    }

    pub fn expanded(&self) -> &Model {
        &self.expanded
    }

    /// 階、材料、地震力の適用条件を確認し、指定方向の Qud を算定する。
    pub fn demand(
        self,
        settings: &AnalysisSettings,
        view_dir: SeismicDir,
    ) -> Result<HoldingDemand<'a>, String> {
        let model = self.original;
        for elem in &model.elements {
            if !matches!(
                elem.kind,
                sepika_core::model::ElementKind::Beam | sepika_core::model::ElementKind::Brace
            ) {
                continue;
            }
            let Some(sec) = model.element_section(elem) else {
                continue;
            };
            if member_structure_kind(model, elem).is_steel_like() {
                let material = model.element_material(elem);
                sepika_design_jp::material_strength::section_steel_f(sec, material)
                    .map_err(|reason| format!("部材 {:?}・断面 {:?}: {reason}", elem.id, sec.id))?;
            }
        }

        if model.stories.is_empty() {
            return Err("階が未定義です。準備計算で階を生成してください。".to_string());
        }
        if model.constraints.iter().any(|constraint| {
            matches!(
                constraint,
                sepika_core::model::Constraint::RigidDiaphragm {
                    ci_override: Some(_),
                    ..
                }
            )
        }) {
            return Err("指定 Ci の副剛床を含む必要耐力用地震力 Qud は未対応です。副系統の C0=1.0 に対する適用条件を確認していません。".to_string());
        }
        if settings.ai_mode == AiMode::SemiPrecise {
            return Err("精算周期による必要耐力用地震力 Qud は未対応です。Rt ただし書の適用証拠と採用 Rt の検証を保存していません。".to_string());
        }
        let t = sepika_solver::statics::analysis::approximate_period_s(model);
        let qud = sepika_solver::statics::analysis::seismic_distribution_for_model(
            model,
            sepika_solver::statics::analysis::SeismicCfg {
                c0: 1.0,
                ..settings.seismic_cfg(view_dir)
            },
            t,
        )
        .map_err(|e| format!("必要耐力用地震力 Qud を算定できません: {e}"))?
        .qi;
        Ok(HoldingDemand {
            model: self,
            qud,
            direction: view_dir,
            sign: settings.push_sign,
        })
    }
}
impl HoldingDemand<'_> {
    /// 候補が確定しない場合も、独立に確認できた非崩壊階や耐力不足を返す。
    pub fn evaluate(self, input: HoldingInput<'_>) -> (HoldingCalculation, HoldingOutput) {
        let mut output = HoldingOutput::default();
        let result = self.calculate(input, &mut output);
        (result, output)
    }

    fn calculate(self, input: HoldingInput<'_>, output: &mut HoldingOutput) -> HoldingCalculation {
        let HoldingDemand {
            model: holding,
            qud,
            direction: view_dir,
            sign,
        } = self;
        let evaluation_model = holding.expanded();
        let layers = holding.original.layers();
        let n_stories = layers.len();
        let ds = input.ds;
        let po = ds.run;
        let capacity = input.capacity;
        output.needs_analysis = po.confirmed_history.as_ref().is_none_or(Vec::is_empty);
        if let Some(reason) = design::wall_shear_limit_reason(po) {
            return Err(reason);
        }
        let wall_break = po.validated_rc_wall_shear_break(evaluation_model)?;
        let failure_step = validated_shear_step(evaluation_model, po, view_dir)?;
        if failure_step.is_none() {
            if let Some(run) = capacity.map(|e| e.run) {
                run.target_qu_step(evaluation_model)
                    .inspect_err(|_| output.needs_analysis = true)?;
            }
        }
        let earlier_other_collapse = match (input.other_collapse, failure_step, ds.point) {
            (Some(other), Some(step), Some(selected)) => other.earlier_than(
                evaluation_model,
                po,
                selected,
                ds.conditions.push_sign,
                step,
            )?,
            _ => None,
        };
        if po.has_brittle_break() && earlier_other_collapse.is_none() {
            return Err("指定RC梁・柱の初到達だけではDsを算定できません。Ds判定用の解析を保存し、同時点または先行する崩壊形を別途確認してください".into());
        }
        let rc_wall_failure = wall_break.filter(|wall| {
            earlier_other_collapse.is_none_or(|other| other.point.step == wall.step)
        });

        match view_dir {
            SeismicDir::X => input.seismic.seismic_x,
            SeismicDir::Y => input.seismic.seismic_y,
        }
        .ok_or_else(|| {
            output.needs_analysis = true;
            "静的解析結果がありません。地震静的(Ai)を実行してください。"
        })?;

        let include_noncollapsed = sepika_design_jp::secondary::holding_ds::include_noncollapsed(
            input.frame,
            failure_step,
        );
        let above_ground: Vec<_> = layers
            .iter()
            .filter(|layer| is_above_ground(layer))
            .filter(|layer| {
                earlier_other_collapse.map_or_else(
                    || rc_wall_failure.is_none_or(|failure| failure.layers.contains(&layer.index)),
                    |other| other.scope.includes_layer(layer.index),
                )
            })
            .collect();
        if above_ground.is_empty() {
            if rc_wall_failure.is_some() {
                return Err("RC耐力壁のせん断破壊が支配した地上階がありません".into());
            }
            return Err("必要保有水平耐力を評価する地上階がありません".into());
        }
        let above_ground_indices: Vec<_> = above_ground.iter().map(|layer| layer.index).collect();
        let metrics = compute_story_metrics(holding.original, view_dir, &input.seismic);

        if metrics.len() != n_stories || qud.len() != n_stories {
            return Err("評価点の層指標・必要耐力用地震力の層数が現在モデルと一致しません".into());
        }

        if holding.wall_index.is_some() {
            let generation = po
                .wall_run
                .as_ref()
                .and_then(|run| run.input_generation.as_ref())
                .ok_or_else(|| {
                    output.needs_analysis = true;
                    "壁応答の入力識別情報がありません。増分解析を再実行してください".to_string()
                })?;
            if generation.as_slice() != ds.expected_generation {
                output.needs_analysis = true;
                return Err("壁応答の生成入力が現在の計算入力と一致しません".into());
            }
        }
        let selected_ds_point = ds.point.ok_or_else(|| {
            above_ground
                .iter()
                .find_map(|l| metrics[l.index].shape.as_ref().err().cloned())
                .unwrap_or_else(|| "Ds判定用の評価点を明示してください".to_owned())
        })?;
        let ds_selection = if let Some(other) = earlier_other_collapse {
            design::confirmed_response(po, selected_ds_point, EvaluationPurpose::Ds)?;
            let mut point = other.point.clone();
            point
                .member_capacities_n
                .clone_from(&selected_ds_point.member_capacities_n);
            Cow::Owned(point)
        } else {
            holding_point_at_wall_failure(
                evaluation_model,
                po,
                selected_ds_point,
                EvaluationPurpose::Ds,
            )?
        };
        let ds_point = ds_selection.as_ref();
        let (capacity, capacity_selection) = if failure_step.is_some() {
            let mut point = ds_point.clone();
            point.purpose = EvaluationPurpose::HoldingCapacity;
            point.member_capacities_n.clear();
            (ds, Cow::Owned(point))
        } else {
            let capacity = capacity.ok_or_else(|| {
                output.needs_analysis = true;
                "対象方向・符号の保有耐力比較用増分解析結果がありません"
            })?;
            let run = capacity.run;
            if let Some(reason) = design::wall_shear_limit_reason(run) {
                return Err(reason);
            }
            if run.has_brittle_break() {
                return Err("DsとQuに同じ指定RC梁・柱の破壊時のrunを採用してください".into());
            }
            if run
                .validated_rc_wall_shear_break(evaluation_model)?
                .is_some()
            {
                return Err("保有耐力比較用runだけでRC耐力壁がせん断破壊しています。DsとQuに同じ破壊時のrunを採用してください".into());
            }
            let point = capacity
                .point
                .ok_or("保有耐力比較用の評価点を明示してください")?;
            (capacity, Cow::Borrowed(point))
        };
        let capacity_po = capacity.run;
        let capacity_point = capacity_selection.as_ref();
        design::validate_target_qu_step(capacity_po, evaluation_model, capacity_point.step)?;
        for (point, expected) in [
            (ds_point, ds.expected_generation),
            (capacity_point, capacity.expected_generation),
        ] {
            if point.direction != view_dir || point.input_generation != expected {
                return Err("評価点の方向・生成入力が現在の計算入力と一致しません".into());
            }
        }
        if points::holding_run_sign(po) != sign || points::holding_run_sign(capacity_po) != sign {
            return Err("評価点の加力符号が現在の計算入力と一致しません".into());
        }
        let layer_forces = po
            .evaluate_stories_by_layer(ds_point, EvaluationPurpose::Ds)
            .inspect_err(|_| output.needs_analysis = true)?;
        let capacity_layer_forces = capacity_po
            .evaluate_stories_by_layer(capacity_point, EvaluationPurpose::HoldingCapacity)
            .inspect_err(|_| output.needs_analysis = true)?;
        let capacity_record = design::confirmed_response(
            capacity_po,
            capacity_point,
            EvaluationPurpose::HoldingCapacity,
        )
        .map_err(|e| e.reason)?;
        let capacity_curve = capacity_po
            .capacity_curve
            .iter()
            .find(|p| p.step == capacity_record.step)
            .ok_or("比較評価点の変形履歴がありません")?;
        if capacity_curve.story_drift.len() != n_stories {
            return Err("評価点の層力・層間変位の層数が現在モデルと一致しません".into());
        }
        if capacity_curve
            .story_drift
            .iter()
            .any(|drift| !drift.is_finite())
        {
            return Err("選定状態の層間変位が非有限です".into());
        }
        if let Err(reason) = points::validate_story_records(
            evaluation_model,
            n_stories,
            (ds_point, po),
            (capacity_point, capacity_po),
        ) {
            // 履歴の照合も失敗した場合は、荷重内訳と残差を含む層力の理由を先に返す。
            if !include_noncollapsed {
                for &i in &above_ground_indices {
                    if let Some(Err(detail)) = layer_forces.get(i) {
                        return Err(detail.clone());
                    }
                }
            }
            output.needs_analysis = true;
            return Err(reason);
        }
        let ds_record = design::confirmed_response(po, ds_point, EvaluationPurpose::Ds)
            .map_err(|e| e.reason)?;
        let mechanism = po.mechanism_for_record(ds_record, evaluation_model)?;
        let ds_step = ds_point.step;

        let mut evaluated = DsInput {
            model: evaluation_model,
            wall_index: holding.wall_index.as_ref(),
            run: po,
            point: ds_point,
            failure_step,
            wall_break,
            frame: input.frame,
            manual_rank: input.manual_rank,
            steel_checks: input
                .steel_checks
                .filter(|_| ds_point.step == selected_ds_point.step),
            wall_structure: input.wall_structure,
            column_unavailable: input.column_unavailable,
            column_ranks: input.column_ranks,
            bond_for: input.bond_for,
        }
        .evaluate(&layers, &above_ground_indices, &layer_forces)?;
        output.wall_details = std::mem::take(&mut evaluated.wall_details);
        output.steel_details = std::mem::take(&mut evaluated.steel_details);
        output.adoption_held = evaluated.adoption_held();

        if include_noncollapsed {
            for layer in layers.iter().filter(|layer| {
                is_above_ground(layer) && !above_ground_indices.contains(&layer.index)
            }) {
                let i = layer.index;
                let design = evaluated.noncollapsed_demand(
                    i,
                    layer_forces[i]
                        .as_ref()
                        .map(|force| force.beta_u)
                        .map_err(Clone::clone),
                    metrics[i].fes(),
                    qud[i],
                );
                output.noncollapsed.push(NoncollapsedStoryDs {
                    layer: i,
                    step: ds_step,
                    direction: view_dir,
                    sign,
                    run_id: ds_point.run_id.clone(),
                    design,
                });
            }
        }

        let forces_at_selected_layers = |forces: &[Result<StoryForceEvaluation, String>]| {
            above_ground_indices
                .iter()
                .map(|&i| {
                    forces
                        .get(i)
                        .ok_or("評価点の層数が現在モデルと一致しません")?
                        .clone()
                })
                .collect::<Result<Vec<_>, String>>()
        };
        let groups = std::mem::take(&mut evaluated.groups);
        let member_ranks = evaluated.member_ranks().to_vec();
        let assessment = evaluated.compare_layers(
            above_ground.iter().map(|layer| {
                let i = layer.index;
                CapacityLayer {
                    index: i,
                    shape: metrics[i].shape.clone(),
                    qu_n: capacity_layer_forces
                        .get(i)
                        .ok_or_else(|| "評価点の層数が現在モデルと一致しません".to_string())
                        .and_then(|force| force.as_ref().map(|f| f.qu_n).map_err(Clone::clone)),
                    qud_n: qud[i],
                    drift_mm: capacity_curve.story_drift[i],
                    height_mm: layer.height,
                }
            }),
            capacity_point.step,
            &format!("{view_dir:?}{}", sign.label()),
            capacity_po.termination
                == sepika_solver::nonlinear::pushover::PushoverTermination::TargetReached,
        );
        let evidence = output.evidence.insert(HoldingEvidence {
            groups,
            history: input.record_history.then(|| {
                HoldingHistory::collect(
                    evaluation_model,
                    &layers,
                    [(po, ds_point), (capacity_po, capacity_point)],
                )
            }),
            ds: PointRecord::selected(ds, ds_point, ds_record, layer_forces),
            capacity: PointRecord::selected(
                capacity,
                capacity_point,
                capacity_record,
                capacity_layer_forces,
            ),
            ds_mechanism: mechanism.clone(),
            member_ranks,
            manual_rank: input.manual_rank,
            layers: assessment.layers,
        });
        output.shortfalls = assessment.shortfalls;
        let (mut result, story_ranks) = assessment.result?;
        let ds_forces = forces_at_selected_layers(&evidence.ds.forces)?;
        let capacity_forces = forces_at_selected_layers(&evidence.capacity.forces)?;
        for (story, layer) in result.stories.iter_mut().zip(&above_ground) {
            story.story = layer.top;
        }
        output.source = Some(HoldingCapacitySource {
            direction: view_dir,
            qu_steps: vec![Some(capacity_point.step); above_ground.len()],
            response_step: Some(ds_step),
            ds_point: ds_point.clone(),
            capacity_point: capacity_point.clone(),
            ds_forces,
            rc_wall_failure_layers: rc_wall_failure
                .map_or_else(Vec::new, |failure| failure.layers.clone()),
            other_collapse: earlier_other_collapse.cloned(),
            capacity_forces,
            termination: po.termination.clone(),
            capacity_termination: capacity_po.termination.clone(),
            ds_mechanism: mechanism,
            ds_conditions: ds.conditions,
            capacity_conditions: capacity.conditions,
        });
        Ok((result, story_ranks))
    }
}
