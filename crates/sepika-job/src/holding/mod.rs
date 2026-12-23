//! 静的応答と増分解析の確定点から、層別の Ds・Qu・Qun を評価する。
mod conditions;
pub mod confirmation;
pub mod points;
pub mod rc_column;

use crate::AnalysisSettings;
use points::{
    holding_point_at_wall_failure, rc_wall_shear_limit_reason, validated_shear_step,
    HoldingCapacitySource, OtherCollapseConfirmation,
};
use sepika_core::{
    ids::ElemId, model::Model, structure_kind::member_structure_kind,
    wall_expand::WallExpansionIndex,
};
use sepika_design_jp::secondary::holding_capacity::{FrameType, HoldingCapacityResult, MemberRank};
use sepika_design_jp::secondary::holding_ds::{DsEvaluation, DsInput};
use sepika_design_jp::ultimate::RcBondAdoption;

use crate::compute_story_metrics;
use sepika_design_jp::secondary::story_metrics::{is_above_ground, StoryMetricsCtx};
use sepika_solver::nonlinear::pushover::{story_response::EvaluationPoint, PushoverResult};
use sepika_solver::statics::analysis::{AiMode, SeismicDir};
use std::borrow::Cow;

/// 非崩壊階の設計用Dsと必要保有水平耐力。層番号は下から0始まり。
#[derive(Debug)]
pub struct NoncollapsedStoryDs {
    pub layer: usize,
    pub step: u32,
    pub run_id: String,
    pub direction: sepika_solver::statics::analysis::SeismicDir,
    pub sign: sepika_solver::nonlinear::pushover::PushoverSign,
    /// その階の部材種別や負担率が確定できない場合は理由を返す。
    pub design: Result<StoryDsDemand, String>,
}

#[derive(Debug)]
pub struct StoryDsDemand {
    pub beta_u: f64,
    pub ds: f64,
    /// 必要保有水平耐力 [N]。形状係数などの不足はDsと分けて返す。
    pub qun_n: Result<f64, String>,
}

pub type HoldingCalculation = Result<(HoldingCapacityResult, Vec<MemberRank>), String>;

#[derive(Default)]
pub struct HoldingOutput {
    pub needs_analysis: bool,
    pub source: Option<HoldingCapacitySource>,
    pub shortfalls: Vec<String>,
    pub noncollapsed: Vec<NoncollapsedStoryDs>,
    /// 付着照査又は鋼部材群の未確認による採用保留。保存済み評価点の採用条件と併せて報告する。
    pub adoption_held: bool,
    pub wall_details: Vec<String>,
    pub steel_details: Vec<String>,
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
        use sepika_design_jp::secondary::holding_capacity::check_holding_capacity_at_state;

        use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;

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
        if let Some(reason) = rc_wall_shear_limit_reason(po) {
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
        if !include_noncollapsed {
            for layer in &above_ground {
                metrics[layer.index].shape.as_ref().map_err(Clone::clone)?;
            }
        }
        let selected_ds_point = ds.point.ok_or("Ds判定用の評価点を明示してください")?;
        let ds_selection = if let Some(other) = earlier_other_collapse {
            po.confirmed_response(selected_ds_point, EvaluationPurpose::Ds)?;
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
            if let Some(reason) = rc_wall_shear_limit_reason(run) {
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
        capacity_po.validate_target_qu_step(evaluation_model, capacity_point.step)?;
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
        if !include_noncollapsed {
            for &i in &above_ground_indices {
                layer_forces
                    .get(i)
                    .ok_or_else(|| {
                        output.needs_analysis = true;
                        "評価点の層数が現在モデルと一致しません"
                    })?
                    .as_ref()
                    .map_err(Clone::clone)?;
            }
        }
        points::validate_story_records(
            evaluation_model,
            n_stories,
            (ds_point, po),
            (capacity_point, capacity_po),
        )
        .inspect_err(|_| output.needs_analysis = true)?;
        let mechanism = po.mechanism_at(ds_point, evaluation_model)?;
        let capacity_curve = capacity_po
            .capacity_curve
            .iter()
            .find(|p| p.step == capacity_point.step)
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
        let ds_step = ds_point.step;

        let DsEvaluation {
            stories,
            member_ranks,
            wall_details,
            steel_details,
            steel_pending,
            mut qu_holds,
        } = DsInput {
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
        output.wall_details = wall_details;
        output.steel_details = steel_details;
        output.adoption_held |= steel_pending;

        if include_noncollapsed {
            for layer in layers.iter().filter(|layer| {
                is_above_ground(layer) && !above_ground_indices.contains(&layer.index)
            }) {
                let i = layer.index;
                let design = stories[i].candidate.clone().and_then(|(_, ds)| {
                    let force = layer_forces[i].as_ref().map_err(Clone::clone)?;
                    let qun_n = metrics[i].fes().and_then(|fes| {
                        sepika_design_jp::secondary::holding_capacity::required_capacity_n(
                            ds, fes, qud[i],
                        )
                    });
                    Ok(StoryDsDemand {
                        beta_u: force.beta_u,
                        ds,
                        qun_n,
                    })
                });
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

        let shapes = above_ground
            .iter()
            .map(|layer| metrics[layer.index].shape.clone())
            .collect::<Result<Vec<_>, _>>()?;
        use sepika_solver::nonlinear::pushover::story_response::StoryForceEvaluation;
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
        let ds_forces = forces_at_selected_layers(&layer_forces)?;
        let capacity_layers = capacity_po
            .evaluate_stories_by_layer(capacity_point, EvaluationPurpose::HoldingCapacity)
            .inspect_err(|_| output.needs_analysis = true)?;
        let capacity_forces = forces_at_selected_layers(&capacity_layers)?;
        let mut story_ranks = Vec::new();
        let mut ds_vec = Vec::new();
        for (pos, &i) in above_ground_indices.iter().enumerate() {
            let (rank, ds) = match stories[i].candidate.clone() {
                Ok(pair) => pair,
                Err(reason) if qu_holds.is_empty() => return Err(reason),
                Err(reason) => {
                    qu_holds.push(reason);
                    continue;
                }
            };
            if stories[i].bond_pending {
                continue;
            }
            story_ranks.push(rank);
            ds_vec.push(ds);
            if capacity_po.termination
                == sepika_solver::nonlinear::pushover::PushoverTermination::TargetReached
            {
                let qu_n = capacity_forces[pos].qu_n.abs();
                let qun_n = sepika_design_jp::secondary::holding_capacity::required_capacity_n(
                    ds,
                    shapes[pos].fes(),
                    qud[i],
                )?;
                if qu_n < qun_n {
                    output.shortfalls.push(format!(
                        "{view_dir:?}{} 層{} 許容変形量で耐力不足（Qu評価step {}、Qu={:.3} kN、Qun={:.3} kN、不足量={:.3} kN、Ds候補による比較）",
                        sign.label(), i + 1, capacity_point.step, qu_n / 1000.0, qun_n / 1000.0, (qun_n - qu_n) / 1000.0
                    ));
                }
            }
        }
        if !qu_holds.is_empty() {
            output.adoption_held = true;
            return Err(qu_holds.join("\n"));
        }
        let heights: Vec<_> = above_ground.iter().map(|layer| layer.height).collect();
        let qu_n: Vec<_> = capacity_forces.iter().map(|force| force.qu_n).collect();
        let above_ground_values =
            |values: &[f64]| -> Vec<f64> { above_ground.iter().map(|l| values[l.index]).collect() };
        let mut result = check_holding_capacity_at_state(
            &qu_n,
            &above_ground_values(&capacity_curve.story_drift),
            &above_ground_values(&qud),
            &ds_vec,
            &shapes,
            &heights,
            member_ranks,
        )?;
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
