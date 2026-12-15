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
use sepika_design_jp::secondary::holding_members::{
    holding_group_for_member, holding_rank_members, rank_new_rc_beam, rc_rank_clear_span,
    rc_wall_ds_geometry,
};
use sepika_design_jp::ultimate::RcBondAdoption;
use sepika_solver::nonlinear::pushover::story_response::ForceGroup;

use crate::compute_story_metrics;
use sepika_design_jp::secondary::story_metrics::{is_above_ground, StoryMetric, StoryMetricsCtx};
use sepika_design_jp::secondary::width_thickness::{s_member_rank_by_kihon, steel_member_use_of};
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
    pub source: Option<HoldingCapacitySource>,
    pub shortfalls: Vec<String>,
    pub noncollapsed: Vec<NoncollapsedStoryDs>,
    /// 付着照査による採用保留。保存済み評価点の採用条件と併せて報告する。
    pub adoption_held: bool,
    pub wall_details: Vec<String>,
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
    pub wall_structure: bool,
    pub column_unavailable: &'a [String],
    pub column_ranks: &'a std::collections::HashMap<ElemId, MemberRank>,
    pub bond_for: &'a dyn Fn(ElemId) -> RcBondAdoption,
}

#[derive(Default)]
struct StoryMembers {
    ranks: Vec<MemberRank>,
    rank_error: Option<String>,
    frame: Vec<(u8, f64)>,
    walls: Vec<(u8, f64)>,
    bond_failed: bool,
    bond_pending: Vec<String>,
}

impl StoryMembers {
    fn rank(&self, manual: Option<MemberRank>) -> Result<MemberRank, String> {
        if let Some(reason) = &self.rank_error {
            return Err(reason.clone());
        }
        if let Some(rank) = manual {
            return Ok(if self.bond_failed {
                MemberRank::FD
            } else {
                rank
            });
        }
        sepika_design_jp::secondary::member_rank::worst_rank(&self.ranks)
            .ok_or_else(|| "自動部材ランクの確定評価データが不足しています".to_string())
    }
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
        let (expanded, wall_index) =
            if sepika_core::wall_expand::model_has_wall_plates_to_expand(model) {
                let (model, index, _) = sepika_core::wall_expand::expand_wall_elements(model);
                (Cow::Owned(model), Some(index))
            } else {
                (Cow::Borrowed(model), None)
            };
        Self {
            original: model,
            expanded,
            wall_index,
        }
    }

    pub fn expanded(&self) -> &Model {
        &self.expanded
    }

    fn rc_wall_rank(
        &self,
        input: &HoldingInput<'_>,
        elem: &sepika_core::model::ElementData,
        mat: &sepika_core::model::Material,
        thickness_mm: f64,
        ds_step: u32,
        brittle: bool,
    ) -> Result<(MemberRank, String), String> {
        use sepika_design_jp::secondary::ds_group::{rc_wall_tau_over_fc, rc_wall_type};
        let po = input.ds.run;
        let model = self.expanded();
        if mat.category != sepika_core::model::MaterialCategory::Concrete {
            return Err(format!("壁要素 {:?}: RC材料を確認できません", elem.id));
        }
        let fc = mat
            .fc
            .filter(|v| v.is_finite() && *v > 0.0)
            .ok_or_else(|| format!("壁要素 {:?}: Fc が未設定または不正です", elem.id))?;
        let wall = po
            .wall_response_at(elem.id, ds_step)
            .map_err(|reason| reason.description().to_string())?;
        let wgeom = sepika_element::wall::wall_element::wall_element_geometry(elem, model)
            .ok_or_else(|| format!("壁要素 {:?}: 壁幾何が不正です", elem.id))?;
        let geometry = rc_wall_ds_geometry(
            elem,
            model,
            self.wall_index
                .as_ref()
                .and_then(|index| index.plate_of(elem.id)),
        )
        .map_err(|reason| format!("壁要素 {:?}: {reason}", elem.id))?;

        let (shear_n, ultimate_n) = match po.validated_rc_wall_shear_at(model, elem.id, ds_step)? {
            Some(check) if brittle || check.shear_n.abs() < check.ultimate_n => {
                (check.shear_n, Some(check.ultimate_n))
            }
            Some(_) => {
                return Err(format!(
                    "壁 ID {}: 壁脚せん断終局照査と破壊時点が不整合です",
                    elem.id.0
                ))
            }
            None => (0.0, None),
        };
        let Some(tau_over_fc) = rc_wall_tau_over_fc(shear_n, thickness_mm, wgeom.lw, fc) else {
            return Err(format!("壁要素 {:?}: τu/Fc の入力が不正です", elem.id));
        };
        let eligible = geometry.columns.map(|(_, area, diameter)| {
            sepika_design_jp::secondary::ds_group::rc_wall_side_column_eligible(
                geometry.clear_length_mm,
                geometry.clear_height_mm,
                thickness_mm,
                area,
                diameter,
            )
            .ok_or_else(|| format!("壁要素 {:?}: 側柱寸法条件の入力が不正です", elem.id))
        });
        let [left, right] = eligible;
        let eligible = [left?, right?];
        let wall_structure = input.wall_structure || eligible.contains(&false);
        let ultimate =
            ultimate_n.map_or_else(|| "—（壁脚Q=0）".into(), |value| format!("{value:.3} N"));
        let detail = format!(
            "壁 ID {} / 壁版 ID {}: Q_Ds={:.3} N, Q_壁脚={:.3} N, Qwsu={ultimate}, {}, t={:.3} mm, l_cc={:.3} mm, Fc={:.3} N/mm², τu/Fc={:.9}; 内法 {:.3}×{:.3} mm; 側柱 ID {} (Ac={:.3} mm², 最小径={:.3} mm): {} / ID {} (Ac={:.3} mm², 最小径={:.3} mm): {}; 適用表: {}。2015年版引用（日本建築防災協会 2024年3月報告書 本文44頁）",
            elem.id.0, geometry.plate.0, wall.qw_n, shear_n,
            if brittle { "せん断破壊" } else { "せん断終局未到達" },
            thickness_mm, wgeom.lw, fc, tau_over_fc,
            geometry.clear_length_mm, geometry.clear_height_mm,
            geometry.columns[0].0.0, geometry.columns[0].1, geometry.columns[0].2,
            if eligible[0] { "適格" } else { "寸法不足" },
            geometry.columns[1].0.0, geometry.columns[1].1, geometry.columns[1].2,
            if eligible[1] { "適格" } else { "寸法不足" },
            if wall_structure { "壁式構造用" } else { "通常" },
        );
        Ok((rc_wall_type(tau_over_fc, wall_structure, brittle), detail))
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
                sepika_core::model::ElementKind::Beam
                    | sepika_core::model::ElementKind::Brace { .. }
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
            return Err(
                "階が未定義です。解析タブの「準備計算 実行」を行ってください。".to_string(),
            );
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
        use sepika_core::section_shape::SectionShape;
        use sepika_design_jp::secondary::ds_group::{
            ds_rc, ds_steel, member_group, rank_index_for_group, steel_brace_type, GroupType,
        };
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
        if let Some(reason) = rc_wall_shear_limit_reason(po) {
            return Err(reason);
        }
        let wall_break = po.validated_rc_wall_shear_break(evaluation_model)?;
        let failure_step = validated_shear_step(evaluation_model, po, view_dir)?;
        if failure_step.is_none() {
            if let Some(run) = capacity.map(|e| e.run) {
                run.target_qu_step(evaluation_model)?;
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
        .ok_or("静的解析結果がありません。地震静的(Ai)を実行してください。")?;

        let is_rc_frame = matches!(input.frame, FrameType::RcFrame | FrameType::RcWall);
        let include_noncollapsed = failure_step.is_some() && is_rc_frame;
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
                    "壁応答の入力識別情報がありません。増分解析を再実行してください".to_string()
                })?;
            if generation.as_slice() != ds.expected_generation {
                return Err("壁応答の生成入力が現在の計算入力と一致しません".into());
            }
        }
        if !include_noncollapsed {
            for layer in &above_ground {
                metrics[layer.index].fes.as_ref().map_err(Clone::clone)?;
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
            let capacity =
                capacity.ok_or("対象方向・符号の保有耐力比較用増分解析結果がありません")?;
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
        let ds_response = po.confirmed_response(ds_point, EvaluationPurpose::Ds)?;
        let layer_forces = po.evaluate_stories_by_layer(ds_point, EvaluationPurpose::Ds)?;
        if !include_noncollapsed {
            for &i in &above_ground_indices {
                layer_forces[i].as_ref().map_err(Clone::clone)?;
            }
        }
        points::validate_story_records(
            evaluation_model,
            n_stories,
            (ds_point, po),
            (capacity_point, capacity_po),
        )?;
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

        let mut stories: Vec<_> = (0..n_stories).map(|_| StoryMembers::default()).collect();
        let mut member_ranks = Vec::new();
        let mut bond_failures = std::collections::HashSet::new();
        let mut qu_holds = Vec::new();
        for (elem, idx) in holding_rank_members(evaluation_model, &layers) {
            if !matches!(
                evaluation_model
                    .element_section(elem)
                    .and_then(|s| s.shape.as_ref()),
                Some(
                    SectionShape::RcBeamRect { .. }
                        | SectionShape::RcColumnRect { .. }
                        | SectionShape::RcColumnCircle { .. }
                )
            ) {
                continue;
            }
            let label = format!(
                "層{} RC部材 ID {} {view_dir:?}{}",
                idx + 1,
                elem.id.0,
                sign.label()
            );
            let reason = match (input.bond_for)(elem.id) {
                RcBondAdoption::Confirmed => continue,
                RcBondAdoption::Pending(reason) => {
                    let hold =
                        format!("{label} 付着未確認のため部材種別・Ds・Qunの採用保留（{reason}）");
                    stories[idx].bond_pending.push(hold.clone());
                    hold
                }
                RcBondAdoption::Failed(reason) => {
                    bond_failures.insert(elem.id);
                    stories[idx].bond_failed = true;
                    format!("{label} 付着不適合・設計上FD（{reason}）。抵抗喪失時点は未確認")
                }
            };
            if above_ground_indices.contains(&idx) {
                qu_holds.push(format!("{reason}。Quの採用保留"));
            }
        }
        if input.manual_rank.is_none() {
            let model = evaluation_model;
            let resp_by_elem: std::collections::HashMap<_, _> =
                ds_response.members.iter().map(|r| (r.elem, *r)).collect();
            let rank_members = holding_rank_members(model, &layers)
                .filter(|(_, layer)| {
                    include_noncollapsed
                        || wall_break.is_none()
                        || above_ground_indices.contains(layer)
                })
                .map(|(elem, layer)| {
                    let cut_group = ds_response
                        .cuts
                        .iter()
                        .flat_map(|cut| &cut.forces)
                        .find(|force| force.elem == elem.id)
                        .map(|force| force.group);
                    (
                        elem,
                        layer,
                        holding_group_for_member(model, elem, cut_group),
                    )
                });
            let mut capacities_by_member = std::collections::HashMap::new();
            for &(elem, q) in &ds_point.member_capacities_n {
                capacities_by_member
                    .entry(elem)
                    .and_modify(|v| *v = None)
                    .or_insert_with(|| (q.is_finite() && q > 0.0).then_some(q));
            }
            let mut computed = std::collections::HashSet::new();
            let mut classify = |elem: &sepika_core::model::ElementData,
                                idx: usize,
                                group: Option<ForceGroup>,
                                story: &mut StoryMembers|
             -> Result<(), String> {
                if group.is_some() && capacities_by_member.get(&elem.id) == Some(&None) {
                    return Err("部材群の耐力入力が重複・非有限・非正です".into());
                }
                let Some(sec) = elem.section.and_then(|sid| model.sections.get(sid.index())) else {
                    if matches!(elem.kind, sepika_core::model::ElementKind::Wall) {
                        return Err(format!("壁要素 {:?}: 断面が未設定です", elem.id));
                    }
                    return Ok(());
                };
                let Some(mat) = model.element_material(elem) else {
                    if matches!(elem.kind, sepika_core::model::ElementKind::Wall) {
                        return Err(format!("壁要素 {:?}: 材料が未設定です", elem.id));
                    }
                    if matches!(
                        sec.shape,
                        Some(
                            SectionShape::RcBeamRect { .. }
                                | SectionShape::RcColumnRect { .. }
                                | SectionShape::RcColumnCircle { .. }
                        )
                    ) {
                        return Err(format!(
                            "部材 {:?}・断面 {:?}: 材料が未設定です",
                            elem.id, sec.id
                        ));
                    }
                    return Ok(());
                };
                let rebar_mat = model.element_rebar_material(elem);
                let shear_mat = model.element_shear_rebar_material(elem);
                let is_brace_elem =
                    matches!(elem.kind, sepika_core::model::ElementKind::Brace { .. })
                        || (!matches!(elem.kind, sepika_core::model::ElementKind::Wall)
                            && sepika_design_jp::MemberKind::of_element(elem, model)
                                == sepika_design_jp::MemberKind::Brace);
                let elem_steel = member_structure_kind(model, elem).is_steel_like();
                if let Some(reason) = sepika_core::model::wall_steel_input_issue(elem, model) {
                    return Err(reason);
                }
                let steel_f = elem_steel
                    .then(|| sepika_design_jp::material_strength::section_steel_f(sec, Some(mat)))
                    .transpose()
                    .map_err(|reason| format!("部材 {:?}・断面 {:?}: {reason}", elem.id, sec.id))?;
                let rank = if bond_failures.contains(&elem.id)
                    || failure_step == Some(ds_step)
                        && po
                            .rc_wall_shear
                            .as_ref()
                            .is_some_and(|history| history.brittle_members.contains(&elem.id))
                {
                    MemberRank::FD
                } else if is_brace_elem && elem_steel {
                    let len = model.member_length(elem);
                    let i_min = sec.iy.min(sec.iz);
                    if sec.area <= 0.0 || i_min <= 0.0 || len <= 0.0 {
                        return Ok(());
                    }
                    let radius = (i_min / sec.area).sqrt();
                    if radius <= 0.0 {
                        return Ok(());
                    }
                    let f_value = steel_f.expect("鋼部材の基準強度を解決済み");
                    steel_brace_type(len / radius, f_value)
                } else if elem_steel {
                    let Some(shape) = sec.shape.as_ref() else {
                        return Ok(());
                    };
                    let member_use = steel_member_use_of(elem, model);
                    let Some(rank) = s_member_rank_by_kihon(shape, member_use, &mat.name) else {
                        return Ok(());
                    };
                    rank
                } else if let Some(SectionShape::RcWall { thickness, .. }) = sec.shape.as_ref() {
                    let brittle =
                        rc_wall_failure.is_some_and(|failure| failure.walls.contains(&elem.id));
                    let (rank, detail) =
                        holding.rc_wall_rank(&input, elem, mat, *thickness, ds_step, brittle)?;
                    output.wall_details.push(detail);
                    rank
                } else if let Some(SectionShape::RcBeamRect { b, d, rebar }) = sec.shape.as_ref() {
                    if sepika_design_jp::MemberKind::of_element(elem, model)
                        != sepika_design_jp::MemberKind::Girder
                    {
                        return Err(format!(
                            "部材 {:?}・断面 {:?}: 新型RC梁断面の用途が梁ではありません",
                            elem.id, sec.id
                        ));
                    }
                    let Some(resp) = resp_by_elem.get(&elem.id) else {
                        return Err(format!(
                            "部材 {:?}・断面 {:?}: 増分解析応答がありません",
                            elem.id, sec.id
                        ));
                    };
                    let clear_span = rc_rank_clear_span(model, elem, sec)?;
                    rank_new_rc_beam(
                        elem.id, sec.id, *b, *d, rebar, mat, rebar_mat, shear_mat, resp, clear_span,
                    )?
                } else if matches!(
                    sec.shape,
                    Some(SectionShape::RcColumnRect { .. } | SectionShape::RcColumnCircle { .. })
                ) {
                    input.column_ranks.get(&elem.id).copied().ok_or_else(|| {
                        let missing = input.column_unavailable.join("\n");
                        format!("柱 ID {}の自動部材種別を保留します。\n{missing}", elem.id.0)
                    })?
                } else {
                    return Ok(());
                };
                story.ranks.push(rank);
                computed.insert(elem.id);
                if above_ground_indices.contains(&idx) {
                    member_ranks.push((elem.id, rank));
                }

                let Some(group) = group else {
                    return Ok(());
                };
                let capacity_n = capacities_by_member
                    .get(&elem.id)
                    .copied()
                    .flatten()
                    .ok_or_else(|| {
                        format!(
                            "部材 {:?}: 群判定用の耐力入力がありません。負担力では代用できません",
                            elem.id
                        )
                    })?;
                let gi = rank_index_for_group(rank);
                if matches!(group, ForceGroup::Wall | ForceGroup::Brace) {
                    story.walls.push((gi, capacity_n));
                } else {
                    story.frame.push((gi, capacity_n));
                }
                Ok(())
            };
            for (elem, idx, group) in rank_members {
                if let Err(reason) = classify(elem, idx, group, &mut stories[idx]) {
                    stories[idx].rank_error.get_or_insert(reason);
                }
            }
            for cut in &ds_response.cuts {
                if let Some(force) = cut
                    .forces
                    .iter()
                    .find(|force| !computed.contains(&force.elem))
                {
                    stories[cut.layer].rank_error.get_or_insert_with(|| {
                        format!(
                            "部材 {:?}: 自動部材ランクの確定評価データが不足しています",
                            force.elem
                        )
                    });
                }
            }
        }
        let story_ds = |i: usize, rep_rank: MemberRank| -> Result<f64, String> {
            let force = layer_forces[i].as_ref().map_err(Clone::clone)?;
            let beta_u = force.beta_u;
            let pure_noncollapsed = include_noncollapsed
                && !above_ground_indices.contains(&i)
                && ds_response.cuts[i]
                    .forces
                    .iter()
                    .all(|f| f.group == ForceGroup::Frame);
            if matches!(input.frame, FrameType::RcWall | FrameType::SteelBrace)
                && force.wall_n == 0.0
                && force.brace_n == 0.0
                && !pure_noncollapsed
            {
                return Err("宣言した壁・筋かい架構の負担力がありません。架構・方向・評価点を確認してください".into());
            }
            let explicit_group = |rank: MemberRank| match rank {
                MemberRank::FA => GroupType::A,
                MemberRank::FB => GroupType::B,
                MemberRank::FC => GroupType::C,
                MemberRank::FD => GroupType::D,
            };
            let cb_group = if input.manual_rank.is_none() {
                member_group(&stories[i].frame).ok_or_else(|| {
                        if ds_response.cuts[i].forces.iter().any(|force| {
                            force.group == ForceGroup::Frame
                                && evaluation_model.element(force.elem).is_some_and(|elem| {
                                    holding_group_for_member(evaluation_model, elem, Some(force.group))
                                        == Some(ForceGroup::Frame)
                                })
                        }) {
                            format!("層{}: 存在する柱梁群の耐力入力が欠損しています", i+1)
                        } else {
                            format!("層{}: 柱梁群を持たない構造の自動Ds判定は未対応です。明示設計入力が必要です", i+1)
                        }
                    })?
            } else {
                explicit_group(rep_rank)
            };
            if beta_u == 0.0 {
                let rank = match cb_group {
                    GroupType::A => MemberRank::FA,
                    GroupType::B => MemberRank::FB,
                    GroupType::C => MemberRank::FC,
                    GroupType::D => MemberRank::FD,
                };
                let frame = if is_rc_frame {
                    FrameType::RcFrame
                } else {
                    FrameType::SteelFrame
                };
                return Ok(sepika_design_jp::secondary::holding_capacity::ds_value(
                    frame, rank,
                ));
            }
            let wall_group = if input.manual_rank.is_none() {
                member_group(&stories[i].walls)
                    .ok_or_else(|| format!("層{}: 壁・筋かい群の耐力入力が欠損しています", i + 1))?
            } else if rc_wall_failure.is_some_and(|failure| failure.layers.contains(&i)) {
                GroupType::D
            } else {
                explicit_group(rep_rank)
            };
            if is_rc_frame {
                Ok(ds_rc(wall_group, beta_u, cb_group))
            } else {
                Ok(ds_steel(wall_group, beta_u, cb_group))
            }
        };

        if include_noncollapsed {
            for layer in layers.iter().filter(|layer| {
                is_above_ground(layer) && !above_ground_indices.contains(&layer.index)
            }) {
                let i = layer.index;
                let design = stories[i].rank(input.manual_rank).and_then(|rank| {
                    if !stories[i].bond_pending.is_empty() {
                        return Err(stories[i].bond_pending.join("\n"));
                    }
                    let ds = story_ds(i, rank)?;
                    let force = layer_forces[i].as_ref().map_err(Clone::clone)?;
                    let qun_n = metrics[i].fes.clone().and_then(|fes| {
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

        let collect_design_values = |value: fn(&StoryMetric) -> &Result<f64, String>| {
            above_ground
                .iter()
                .map(|layer| value(&metrics[layer.index]).clone())
                .collect::<Result<Vec<_>, _>>()
        };
        let fes = collect_design_values(|metric| &metric.fes)?;
        let rs = collect_design_values(|metric| &metric.rs)?;
        let re = collect_design_values(|metric| &metric.re)?;
        let ds_forces = above_ground_indices
            .iter()
            .map(|&i| layer_forces[i].clone())
            .collect::<Result<Vec<_>, _>>()?;
        let capacity_forces = capacity_po.evaluate_stories_in_layers(
            capacity_point,
            EvaluationPurpose::HoldingCapacity,
            &above_ground_indices,
        )?;
        let mut story_ranks = Vec::new();
        let mut ds_vec = Vec::new();
        for (pos, &i) in above_ground_indices.iter().enumerate() {
            let candidate = stories[i]
                .rank(input.manual_rank)
                .and_then(|rank| Ok((rank, story_ds(i, rank)?)));
            let (rank, ds) = match candidate {
                Ok(pair) => pair,
                Err(reason) if qu_holds.is_empty() => return Err(reason),
                Err(reason) => {
                    qu_holds.push(reason);
                    continue;
                }
            };
            if !stories[i].bond_pending.is_empty() {
                continue;
            }
            story_ranks.push(rank);
            ds_vec.push(ds);
            if capacity_po.termination
                == sepika_solver::nonlinear::pushover::PushoverTermination::TargetReached
            {
                let qu_n = capacity_forces[pos].qu_n.abs();
                let qun_n = sepika_design_jp::secondary::holding_capacity::required_capacity_n(
                    ds, fes[pos], qud[i],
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
            &fes,
            &rs,
            &re,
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
