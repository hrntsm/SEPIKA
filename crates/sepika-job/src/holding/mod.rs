//! 静的応答と増分解析の確定点から、層別の Ds・Qu・Qun を評価する。
mod conditions;
mod history;
pub use history::{HoldingHistory, ResponseSeries, ResponseStep, StoryResponse};
pub mod confirmation;
pub mod points;
pub mod rc_column;
pub mod separate;

pub const CONNECTION_ASSUMPTION: &str = concat!(
    "詳細未入力の鉄骨の柱梁仕口・継手と筋かいの端部・接合部は、保有耐力接合の条件を満たすと仮定します。",
    "非崩壊S造階の自動判定では未指定の接合条件にこの仮定を用います。入力済みの不適合はそのまま判定に反映します。",
    "RC造の柱梁接合部は詳細未入力の場合に必要な応力を伝達できると仮定します。",
    "RC規準2024年版17条1項(1)に従い、異形鉄筋の仕口への定着は「必要定着長さ ℓab 以上の定着長さ ℓa を確保する」と仮定し、通し配筋定着は同項(4)によります。",
    "実際の定着、溶接・継手、横補剛は別途確認してください。先行破断するとQuを過大評価します。",
);

use crate::AnalysisSettings;
use points::{
    holding_point_at_wall_failure, validated_shear_step, HoldingCapacitySource,
    OtherCollapseConfirmation,
};
use sepika_core::{
    ids::ElemId, model::Model, structure_kind::member_structure_kind,
    wall_expand::WallExpansionIndex,
};
use sepika_design_jp::secondary::adoption::MemberReview;
use sepika_design_jp::secondary::holding_capacity::{
    self as design, FrameType, HoldingCapacityResult, MemberRank,
};
use sepika_design_jp::secondary::holding_ds::{CapacityLayer, CapacityReview, DsInput};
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
    pub member_reviews: Vec<MemberReview>,
    /// 全地上階の確認耐力と付着を対象とする方向別判定。未指定ならNone。
    #[serde(default)]
    pub capacity_review: Option<CapacityReview>,
    #[serde(default)]
    pub through_bar_results:
        Vec<sepika_design_jp::secondary::rc_column_evaluation::ThroughBarCheck>,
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

impl HoldingEvidence {
    pub fn verdict(&self) -> Option<bool> {
        self.capacity_review.as_ref()?.verdict()
    }
}

#[derive(Default)]
pub struct HoldingOutput {
    pub adoption_status: Option<sepika_design_jp::secondary::adoption::AdoptionStatus>,
    pub adoption_checks: Vec<String>,
    pub evidence: Option<HoldingEvidence>,
    pub needs_analysis: bool,
    pub source: Option<HoldingCapacitySource>,
    pub shortfalls: Vec<sepika_core::diagnostic::Diagnostic>,
    pub group_warnings: Vec<sepika_core::diagnostic::Diagnostic>,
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
    /// 採用点の保存時に部材詳細を間引いた解析。荷重変形履歴は全点を保持する。
    pub saved: bool,
    pub run: &'a PushoverResult,
    pub point: Option<&'a EvaluationPoint>,
    pub conditions: AnalysisSettings,
    pub expected_generation: &'a [u8],
}

/// 壁のせん断破壊に先行する変形目標がある場合は、同じ載荷条件のQu評価点を保持する。
pub struct HoldingInput<'a> {
    /// 層間変形角の終了目標だけを揃えて生成入力を照合した結果。
    pub same_loading: bool,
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
    pub registered_reviews: &'a [MemberReview],
    pub column_reviews: Vec<MemberReview>,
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
        if evaluation_model.elements.iter().any(|e| {
            member_structure_kind(evaluation_model, e).is_steel_like()
                && sepika_design_jp::MemberKind::try_of_element(e, evaluation_model)
                    == Ok(sepika_design_jp::MemberKind::Column)
        }) {
            output.group_warnings.push(sepika_core::diagnostic::Diagnostic::warning(
                "D08014","鉄骨柱脚の耐力・定着は未照査です。詳細未入力時は柱脚が必要な応力を下部構造に伝達できると仮定します。柱脚・アンカーボルトの耐力と定着は別途確認してください。"));
        }
        if let Some(reason) =
            sepika_design_jp::secondary::adoption::foundation_assumption(evaluation_model)
        {
            output
                .group_warnings
                .push(sepika_core::diagnostic::Diagnostic::warning(
                    "D08014", reason,
                ));
        }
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
            point.use_resisting_forces = selected_ds_point.use_resisting_forces;
            point.wall_failure_group_d = selected_ds_point.wall_failure_group_d;
            point.through_bar_bond = selected_ds_point.through_bar_bond;
            point
                .maximum_ds_layers
                .clone_from(&selected_ds_point.maximum_ds_layers);
            point.verified_story_capacity = selected_ds_point.verified_story_capacity;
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
        let earlier_target = match (capacity, rc_wall_failure) {
            (Some(qu), Some(wall)) if input.same_loading && earlier_other_collapse.is_none() => {
                points::earlier_drift_target(evaluation_model, po, qu.run, wall.step)?
            }
            _ => false,
        };
        let (capacity, capacity_selection) = if failure_step.is_some() && !earlier_target {
            let mut point = ds_point.clone();
            point.purpose = EvaluationPurpose::HoldingCapacity;
            point.member_capacities_n.clear();
            point.use_resisting_forces = false;
            point.wall_failure_group_d = false;
            point.through_bar_bond = false;
            point.verified_story_capacity = false;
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
            &[(ds_point, po), (capacity_point, capacity_po)],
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
        if ds_point.use_resisting_forces && input.manual_rank.is_none() {
            for cut in &ds_record.cuts {
                if !is_above_ground(&layers[cut.layer]) || layer_forces[cut.layer].is_err() {
                    continue;
                }
                let reverse = cut
                    .forces
                    .iter()
                    .filter(|f| f.force_n * sign.factor() < 0.)
                    .map(|f| format!("#{} ({:.3} kN)", f.elem.0, f.force_n / 1000.))
                    .collect::<Vec<_>>();
                let mut message = format!("第{}層 Ds用step {ds_step}。群種別の耐力割合に層切断面の加力方向抵抗分を使用。S造・非崩壊階への準用では崩壊時の分担が変わり、Dsが過小になる可能性があります。βuは符号付きで評価。",cut.layer+1);
                if cut.forces.iter().any(|f| {
                    evaluation_model
                        .element(f.elem)
                        .is_some_and(|e| member_structure_kind(evaluation_model, e).is_steel_like())
                }) {
                    message.push_str(" S柱脚で接続RC部材が未降伏の場合は鉄骨架構の種別で判定。載荷継続時のRC側の塑性化、柱脚形式、異種接合部の耐力と定着を別途確認してください。");
                }
                if ds_point.wall_failure_group_d
                    && rc_wall_failure
                        .is_some_and(|w| w.step == ds_step && w.layers.contains(&cut.layer))
                {
                    message.push_str(" WDの壁を除いた架構の局部崩壊を否定できないため、設計指定により壁群D。βuには破壊時の当該壁の負担を含みます。");
                }
                if !reverse.is_empty() {
                    message.push_str(&format!(
                        " 群の重みから除いた逆向きの力　{}",
                        reverse.join("、")
                    ));
                }
                output
                    .group_warnings
                    .push(sepika_core::diagnostic::Diagnostic::warning(
                        "D08013", message,
                    ));
            }
        }

        use sepika_design_jp::secondary::rc_column_evaluation::through_bar_checks;
        let through_bars = if ds_point.through_bar_bond {
            through_bar_checks(evaluation_model, &layers, [ds_record, capacity_record])
        } else {
            Vec::new()
        };
        if ds_point.verified_story_capacity || ds_point.through_bar_bond {
            output
                .group_warnings
                .push(sepika_core::diagnostic::Diagnostic::warning(
                    "D08015",
                    CONNECTION_ASSUMPTION,
                ));
        }
        let steel_checks = input.steel_checks.map(|checks| {
            if ds_point.step == selected_ds_point.step {
                Cow::Borrowed(checks)
            } else {
                Cow::Owned(
                    checks
                        .iter()
                        .map(|(&layer, check)| (layer, check.for_other_point()))
                        .collect(),
                )
            }
        });
        let mut evaluated = DsInput {
            model: evaluation_model,
            wall_index: holding.wall_index.as_ref(),
            run: po,
            point: ds_point,
            failure_step,
            wall_break,
            other_collapse: earlier_other_collapse.is_some(),
            frame: input.frame,
            manual_rank: input.manual_rank,
            steel_checks: steel_checks.as_deref(),
            wall_structure: input.wall_structure,
            registered_reviews: input.registered_reviews,
            column_unavailable: input.column_unavailable,
            column_ranks: input.column_ranks,
            through_bars: &through_bars,
            bond_for: input.bond_for,
        }
        .evaluate(&layers, &above_ground_indices, &layer_forces)?;
        output.wall_details = std::mem::take(&mut evaluated.wall_details);
        output.steel_details = std::mem::take(&mut evaluated.steel_details);
        output.adoption_held = evaluated.adoption_held();
        output.adoption_checks = std::mem::take(&mut evaluated.adoption_checks);
        for group in &evaluated.groups {
            let Some(range) = &group.steel_range else {
                continue;
            };
            if !range.assumptions.is_empty() {
                output.group_warnings.push(sepika_core::diagnostic::Diagnostic::warning(
                    "D08018",
                    format!("{view_dir:?}{} 第{}層 非崩壊S造階のDs判定で未指定の条件を仮定します（{}）。実際に成立しない場合はDs・Qunの過小評価やQuの過大評価のおそれがあります。別途照査してください。",
                        sign.label(), group.layer + 1, range.assumptions.join("、")),
                ));
            }
        }

        if include_noncollapsed {
            for layer in layers.iter().filter(|layer| {
                is_above_ground(layer) && !above_ground_indices.contains(&layer.index)
            }) {
                let i = layer.index;
                let design = evaluated.noncollapsed_demand(i, metrics[i].fes(), qud[i]);
                output.noncollapsed.push(NoncollapsedStoryDs {
                    layer: i,
                    step: ds_step,
                    direction: view_dir,
                    sign,
                    run_id: ds_point.run_id.clone(),
                    steel_range: evaluated.groups[i].steel_range.clone(),
                    design,
                });
            }
        }

        let forces_at_selected_layers =
            |above_ground_indices: &[usize], forces: &[Result<StoryForceEvaluation, String>]| {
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
        let comparison_indices = std::mem::take(&mut evaluated.comparison_indices);
        let review = evaluated.review.take();
        let mut member_reviews = std::mem::take(&mut evaluated.member_reviews);
        member_reviews.extend(input.column_reviews);
        for review in &mut member_reviews {
            review.resolve(input.registered_reviews);
            if let Some(reason) = review.hold() {
                output.adoption_checks.push(reason);
            }
        }
        let groups = std::mem::take(&mut evaluated.groups);
        let member_ranks = evaluated.member_ranks().to_vec();
        let assessment = evaluated.compare_layers(
            comparison_indices.iter().map(|&i| {
                let layer = &layers[i];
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
        let capacity_review = review.map(|r| {
            r.finish(
                &assessment.layers,
                &through_bars,
                [(po, ds_step), (capacity_po, capacity_point.step)],
                input.steel_checks,
            )
        });
        output.adoption_status = Some(
            sepika_design_jp::secondary::adoption::AdoptionStatus::evaluate(
                input.manual_rank.is_none(),
                capacity_review.as_ref(),
                po,
                earlier_other_collapse.map(|other| other.point.step),
            ),
        );
        let evidence = output.evidence.insert(HoldingEvidence {
            member_reviews,
            capacity_review,
            through_bar_results: through_bars,
            groups,
            history: input.record_history.then(|| {
                HoldingHistory::collect(
                    evaluation_model,
                    &layers,
                    [(ds, ds_point), (capacity, capacity_point)],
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
        let ds_forces = forces_at_selected_layers(&comparison_indices, &evidence.ds.forces)?;
        let capacity_forces =
            forces_at_selected_layers(&comparison_indices, &evidence.capacity.forces)?;
        for (story, &i) in result.stories.iter_mut().zip(&comparison_indices) {
            story.story = layers[i].top;
        }
        output.source = Some(HoldingCapacitySource {
            direction: view_dir,
            qu_steps: vec![Some(capacity_point.step); comparison_indices.len()],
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
