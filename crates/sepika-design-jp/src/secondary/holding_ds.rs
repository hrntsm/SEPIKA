//! Ds判定用の確定応答と部材群の種別。
mod joints;
mod wall;
use super::adoption::{MemberReview, ReviewKind};
use super::ds_group::{
    ds_rc, ds_steel, group_capacity_n, member_group, rank_index_for_group, steel_brace_type,
    GroupType,
};
use super::holding_capacity::{
    finish_capacity, required_capacity_n, FrameType, HoldingCapacityResult, LayerCapacity,
    MemberRank, StoryShape,
};
use super::holding_members::{
    holding_group_for_member, holding_rank_members, rank_new_rc_beam, rc_rank_clear_span,
    rc_rank_hold, rc_wall_ds_geometry,
};
use super::steel_ds::{steel_frame, SteelDsChecks, SteelGroup, SteelJoints};
use super::steel_range::SteelRange;
use super::width_thickness::{s_member_rank_by_kihon, steel_member_use_of};
use crate::ultimate::RcBondAdoption;
pub(super) use joints::foundation_beam;
use sepika_core::diagnostic::Diagnostic;
use sepika_core::{
    ids::ElemId,
    model::{ElementData, Layer, MemberPosition, Model},
    section_shape::SectionShape,
    structure_kind::member_structure_kind,
    wall_expand::WallExpansionIndex,
};
use sepika_solver::nonlinear::pushover::{
    story_response::{
        EvaluationPoint, EvaluationPurpose, ForceGroup, StoryCut, StoryForceEvaluation,
    },
    PushoverMemberResponse, PushoverResult, RcWallShearBreak,
};
pub use wall::WallShearReview;

/// 同一の壁展開済みモデルとDs評価点について照合済みの応答・設計条件。
pub struct DsInput<'a> {
    pub model: &'a Model,
    pub wall_index: Option<&'a WallExpansionIndex>,
    pub run: &'a PushoverResult,
    pub point: &'a EvaluationPoint,
    pub capacity: Option<(&'a PushoverResult, &'a EvaluationPoint)>,
    pub failure_step: Option<u32>,
    pub wall_break: Option<&'a RcWallShearBreak>,
    pub other_collapse: bool,
    pub frame: FrameType,
    pub manual_rank: Option<MemberRank>,
    pub steel_checks: Option<&'a SteelDsChecks>,
    pub wall_structure: bool,
    pub registered_reviews: &'a [MemberReview],
    pub column_unavailable: &'a [String],
    pub column_ranks: &'a std::collections::HashMap<ElemId, MemberRank>,
    pub through_bars: &'a [super::rc_column_evaluation::ThroughBarCheck],
    pub bond_for: &'a dyn Fn(ElemId) -> RcBondAdoption,
}

#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub enum DsCandidateState {
    Candidate,
    /// 非崩壊階の設計用Dsに採用。建物全体の合否は含まない。
    Adopted,
    Held(Vec<String>),
    Unavailable,
}

/// 明示指定によりRC柱・耐力壁のせん断力の割増しを省略した階の表値と設計用Ds。
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct MaximumDs {
    pub table: f64,
    pub design: f64,
}

/// 層ごとの群種別と採用判定前の候補。層番号は下から0始まり。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct DsGroupRecord {
    pub layer: usize,
    pub members: Vec<(ElemId, Option<ForceGroup>)>,
    pub frame: Option<GroupType>,
    pub wall_or_brace: Option<GroupType>,
    /// 柱梁群の全列が同値となる場合の表値。代表種別・合否を補わない。
    #[serde(default)]
    pub invariant_ds: Option<f64>,
    #[serde(default)]
    pub maximum_ds: Option<MaximumDs>,
    #[serde(default)]
    pub wall_shear: Vec<WallShearReview>,
    pub candidate: Result<(MemberRank, f64), String>,
    pub state: DsCandidateState,
    pub noncollapsed: bool,
    #[serde(default)]
    pub steel_range: Option<SteelRange>,
}

/// 別途解析の試算。確認耐力の合否や設計採用を表さない。
#[derive(Debug, serde::Serialize)]
pub struct SeparateSteelAssessment {
    pub group: DsGroupRecord,
    pub member_ranks: Vec<(ElemId, MemberRank)>,
    pub demand: Result<StoryDsDemand, String>,
    pub holds: Vec<String>,
}

pub struct DsEvaluation {
    pub comparison_indices: Vec<usize>,
    pub review: Option<CapacityReview>,
    pub adoption_checks: Vec<String>,
    pub member_reviews: Vec<MemberReview>,
    pub groups: Vec<DsGroupRecord>,
    stories: Vec<StoryDs>,
    member_ranks: Vec<(ElemId, MemberRank)>,
    pub wall_details: Vec<String>,
    pub steel_details: Vec<String>,
    steel_pending: bool,
    qu_holds: Vec<String>,
}

struct StoryDs {
    beta_u: Result<f64, String>,
    /// 層の代表部材ランクとDs。付着未確認の崩壊層では候補を採用しない。
    candidate: Result<(MemberRank, f64), String>,
    bond_pending: bool,
}

/// 非崩壊階の設計用Dsと必要保有水平耐力。層番号は下から0始まり。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct NoncollapsedStoryDs {
    pub layer: usize,
    pub step: u32,
    pub run_id: String,
    pub direction: sepika_solver::statics::analysis::SeismicDir,
    pub sign: sepika_solver::nonlinear::pushover::PushoverSign,
    /// その階の部材種別や負担率が確定できない場合は理由を返す。
    pub design: Result<StoryDsDemand, String>,
    #[serde(default)]
    pub steel_range: Option<SteelRange>,
}

#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct StoryDsDemand {
    pub beta_u: f64,
    pub ds: f64,
    /// 必要保有水平耐力 \[N\]。形状係数などの不足はDsと分けて返す。
    pub qun_n: Result<f64, String>,
}

const NONCOLLAPSED_CAUTION: &str = "非崩壊階の設計用Dsは最初の崩壊時点の応力で算定。追加水平力による別途評価を省いているため、Ds・Qunを過小評価する場合があります。非崩壊階自身の崩壊耐力は未確定です。";

impl NoncollapsedStoryDs {
    /// Dsを算定した場合の注意。形状係数の不足によるQun未算定とは独立して扱う。
    pub fn caution(&self) -> Option<Diagnostic> {
        self.design.as_ref().ok()?;
        if self.steel_range.is_some() {
            return None;
        }
        let mut d = Diagnostic::warning("D07038", NONCOLLAPSED_CAUTION)
            .at(format!("第{}層", self.layer + 1));
        d.step = Some(self.step);
        Some(d)
    }
}

pub struct CapacityLayer {
    pub index: usize,
    pub shape: Result<StoryShape, String>,
    pub qu_n: Result<f64, String>,
    pub qud_n: f64,
    pub drift_mm: f64,
    pub height_mm: f64,
}

/// 採用可否と独立した評価点での層別比較。層番号は下から0始まり。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct LayerComparison {
    pub layer: usize,
    pub comparison: Result<(MemberRank, LayerCapacity), String>,
}

pub struct CapacityAssessment {
    pub layers: Vec<LayerComparison>,
    pub shortfalls: Vec<Diagnostic>,
    pub result: Result<(HoldingCapacityResult, Vec<MemberRank>), String>,
}

/// 確認耐力とRC付着の方向別判定。超過と採用保留は同時に記録する。
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
pub struct CapacityReview {
    pub failures: Vec<String>,
    pub holds: Vec<String>,
}

impl CapacityReview {
    /// 既知のNGを優先する。超過がなく、確認事項が残る場合だけ保留する。
    pub fn verdict(&self) -> Option<bool> {
        if self.failures.is_empty() {
            self.holds.is_empty().then_some(true)
        } else {
            Some(false)
        }
    }

    /// X正負・Y正負の各方向を一度ずつ渡す。記録がない方向は None。
    pub fn overall<'a>(reviews: impl Iterator<Item = Option<&'a Self>>) -> Option<bool> {
        let mut complete = true;
        let mut count = 0;
        for review in reviews {
            count += 1;
            match review.and_then(Self::verdict) {
                Some(false) => return Some(false),
                Some(true) => {}
                None => complete = false,
            }
        }
        (complete && count == 4).then_some(true)
    }

    fn record_layers(&mut self, layers: &[LayerComparison]) {
        if layers.is_empty() {
            self.holds.push("確認耐力の比較対象階がありません".into());
        }
        for layer in layers {
            let story = layer.layer + 1;
            match &layer.comparison {
                Err(reason) => self.holds.push(format!("第{story}層　{reason}")),
                Ok((_, c)) if !c.ok => self.failures.push(format!("第{story}層　QuがQunを下回ります")),
                Ok((_, c)) if c.qu_n == c.qun_n => self.holds.push(format!(
                    "第{story}層　QuとQunが同値です。非崩壊階の確認耐力の採用には全地上階でQu＞Qunが必要です"
                )),
                _ => {}
            }
        }
    }

    pub fn finish(
        mut self,
        layers: &[LayerComparison],
        bars: &[super::rc_column_evaluation::ThroughBarCheck],
        runs: [(&PushoverResult, u32); 2],
        steel: Option<&SteelDsChecks>,
    ) -> Self {
        use sepika_solver::nonlinear::pushover::HingeLevel;
        let loss = runs.iter().any(|(run, step)| {
            run.has_brittle_break()
                || run
                    .hinges
                    .iter()
                    .any(|h| h.step <= *step && h.level == HingeLevel::Ultimate)
        });
        self.record_layers(layers);
        self.record_checks(bars, steel, loss);
        self
    }

    fn record_checks(
        &mut self,
        bars: &[super::rc_column_evaluation::ThroughBarCheck],
        steel: Option<&SteelDsChecks>,
        loss: bool,
    ) {
        for check in bars {
            if let Ok(result) = &check.result {
                if !result.ok {
                    self.failures.push(format!(
                        "部材 ID {} {} 付着検定比 {:.4}",
                        check.member.0, check.side, result.ratio
                    ));
                }
            }
        }
        if bars.is_empty() {
            self.holds.push("通し筋の付着照査の記録がありません".into());
        } else if bars.iter().any(|c| c.result.is_err()) {
            self.holds
                .push("通し筋の付着照査に未算定の部材があります".into());
        }
        for (&layer, check) in steel.into_iter().flatten() {
            if check.failed(true) {
                self.failures.push(format!(
                    "第{}層　鉄骨接合部・横補剛などの確認にNGがあります",
                    layer + 1
                ));
            }
        }
        if loss {
            self.holds
                .push("先行する抵抗喪失の有無を確認してください".into());
        }
    }
}

impl DsEvaluation {
    /// Ds 評価での地上層の部材種別。鋼柱は部材群の補正後、採用保留時も候補を含む。
    pub fn member_ranks(&self) -> &[(ElemId, MemberRank)] {
        &self.member_ranks
    }

    pub fn noncollapsed_demand(
        &self,
        layer: usize,
        fes: Result<f64, String>,
        qud_n: f64,
    ) -> Result<StoryDsDemand, String> {
        let story = self.stories.get(layer).ok_or("非崩壊階のDsがありません")?;
        let (_, ds) = story.candidate.clone()?;
        Ok(StoryDsDemand {
            beta_u: story.beta_u.clone()?,
            ds,
            qun_n: fes.and_then(|fes| required_capacity_n(ds, fes, qud_n)),
        })
    }

    /// 別途解析の対象層を元架構のFes・Qudで試算する。終了目標は崩壊形の証明に使わない。
    pub fn separate_steel_assessment(
        &self,
        layer: usize,
        termination: &sepika_solver::nonlinear::pushover::PushoverTermination,
        original: &LayerCapacity,
    ) -> Result<SeparateSteelAssessment, String> {
        let mut group = self
            .groups
            .get(layer)
            .filter(|g| g.layer == layer)
            .ok_or("対象階の部材群がありません")?
            .clone();
        let member_ranks = self
            .member_ranks
            .iter()
            .copied()
            .filter(|(id, _)| group.members.iter().any(|(i, _)| i == id))
            .collect();
        let mut holds = vec!["別途解析の崩壊形と柱脚・接合部・横補剛は未確認です".to_owned()];
        let demand = if matches!(
            termination,
            sepika_solver::nonlinear::pushover::PushoverTermination::TargetReached
        ) {
            self.noncollapsed_demand(layer, Ok(original.shape.fes()), original.qud_n)
        } else {
            Err(termination.describe())
        };
        if let Err(reason) = &demand {
            holds.push(reason.clone());
        }
        if let Err(reason) = &group.candidate {
            if !holds.contains(reason) {
                holds.push(reason.clone());
            }
        }
        if let DsCandidateState::Held(reasons) = &group.state {
            holds.extend(reasons.iter().cloned());
        }
        if !matches!(group.state, DsCandidateState::Unavailable) {
            group.state = DsCandidateState::Held(holds.clone());
        }
        Ok(SeparateSteelAssessment {
            group,
            member_ranks,
            demand,
            holds,
        })
    }

    pub fn adoption_held(&self) -> bool {
        self.steel_pending || !self.qu_holds.is_empty()
    }

    /// 下階から順に比較する。比較できない層があっても他層の不足を残し、全体の採用は保留する。
    pub fn compare_layers(
        self,
        layers: impl IntoIterator<Item = CapacityLayer>,
        step: u32,
        direction: &str,
        target_reached: bool,
    ) -> CapacityAssessment {
        let mut shortfalls = Vec::new();
        let mut records = Vec::new();
        let mut reasons = self.qu_holds;
        let mut ranks = Vec::new();
        let mut comparisons = Vec::new();
        let mut drifts_mm = Vec::new();
        let mut heights_mm = Vec::new();
        for layer in layers {
            let i = layer.index;
            let compare = || {
                let story = self
                    .stories
                    .get(i)
                    .ok_or("評価点の層数が現在モデルと一致しません")?;
                let shape = layer.shape?;
                let (rank, ds) = story.candidate.clone()?;
                let qu_n = layer.qu_n?;
                if story.bond_pending {
                    return Ok::<_, String>(None);
                }
                let capacity = LayerCapacity::compare(qu_n, layer.qud_n, ds, shape)?;
                Ok(Some((rank, capacity)))
            };
            let result = compare();
            records.push(LayerComparison {
                layer: i,
                comparison: result
                    .clone()
                    .and_then(|v| v.ok_or_else(|| "付着照査が未確認のため比較保留".into())),
            });
            match result {
                Ok(Some((rank, capacity))) => {
                    shortfalls.extend(capacity.shortfall(i, step, direction, target_reached));
                    ranks.push(rank);
                    comparisons.push(capacity);
                    drifts_mm.push(layer.drift_mm);
                    heights_mm.push(layer.height_mm);
                }
                Ok(None) => {}
                Err(reason) => reasons.push(reason),
            }
        }
        let result = if reasons.is_empty() {
            finish_capacity(comparisons, &drifts_mm, &heights_mm, self.member_ranks)
                .map(|result| (result, ranks))
        } else {
            Err(reasons.join("\n"))
        };
        CapacityAssessment {
            layers: records,
            shortfalls,
            result,
        }
    }
}

#[derive(Default)]
struct StoryMembers {
    steel: Option<bool>,
    ids: Vec<(ElemId, Option<ForceGroup>)>,
    ranks: Vec<MemberRank>,
    steel_ids: Vec<ElemId>,
    steel_group: Option<SteelGroup>,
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
        crate::secondary::member_rank::worst_rank(&self.ranks)
            .ok_or_else(|| "自動部材ランクの確定評価データが不足しています".to_string())
    }
}

/// 指定脆性部材の初到達時は、別途確認済みの崩壊点を使う。
pub fn first_collapse_ds(frame: FrameType, run: &PushoverResult, other_step: Option<u32>) -> bool {
    let step = if run.has_brittle_break() {
        other_step
    } else {
        run.rc_wall_shear_break().map(|wall| wall.step)
    };
    include_noncollapsed(frame, step)
}

/// 最初の崩壊時点で非崩壊階の設計用Dsを評価する条件。
pub fn include_noncollapsed(frame: FrameType, failure_step: Option<u32>) -> bool {
    failure_step.is_some() && matches!(frame, FrameType::RcFrame | FrameType::RcWall)
}

pub(super) fn omit_shear_amplification(point: &EvaluationPoint, layer: usize) -> bool {
    point.maximum_ds_layers.contains(&layer)
}

fn maximum_rc_ds(frame: FrameType, wall_structure: bool, steel: Option<bool>) -> Option<f64> {
    match (frame, wall_structure, steel) {
        (FrameType::RcFrame, false, Some(false)) => Some(0.45),
        (FrameType::RcFrame | FrameType::RcWall, _, Some(false)) => Some(0.55),
        _ => None,
    }
}

fn matching_story_order(
    layers: &[Layer],
    cuts: &[StoryCut],
    forces: &[Result<StoryForceEvaluation, String>],
) -> bool {
    layers.len() == cuts.len()
        && layers.len() == forces.len()
        && layers.iter().enumerate().all(|(i, layer)| {
            layer.index == i
                && cuts[i].layer == i
                && !forces[i].as_ref().is_ok_and(|force| force.layer != i)
        })
}

impl DsInput<'_> {
    fn rc_wall_rank(
        &self,
        elem: &sepika_core::model::ElementData,
        mat: &sepika_core::model::Material,
        thickness_mm: f64,
        brittle: bool,
        checks: &mut wall::WallChecks,
    ) -> Result<MemberRank, String> {
        use crate::secondary::ds_group::{rc_wall_tau_over_fc, rc_wall_type};
        let po = self.run;
        let ds_step = self.point.step;
        let model = self.model;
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
            self.wall_index.and_then(|index| index.plate_of(elem.id)),
        )
        .map_err(|reason| format!("壁要素 {:?}: {reason}", elem.id))?;

        let ds_shear = po.validated_rc_wall_shear_at(model, elem.id, ds_step)?;
        let (shear_n, ultimate_n) = match ds_shear {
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
            crate::secondary::ds_group::rc_wall_side_column_eligible(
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
        let wall_structure = self.wall_structure || eligible.contains(&false);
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
        checks.details.push(detail);
        let crushed = checks.check(self, elem, &geometry, ds_shear);
        Ok(rc_wall_type(
            tau_over_fc,
            wall_structure,
            brittle || crushed,
        ))
    }

    fn member_rank(
        &self,
        elem: &ElementData,
        adjacency: &sepika_core::adjacency::NodeAdjacency,
        bond_failed: bool,
        response: Option<&PushoverMemberResponse>,
        wall_checks: &mut wall::WallChecks,
    ) -> Result<Option<MemberRank>, String> {
        if !self.model.has_member_end_sections(elem)
            || !member_structure_kind(self.model, elem).is_steel_like()
        {
            return self.section_rank(elem, adjacency, bond_failed, response, wall_checks);
        }
        let mut ranks = [MemberRank::FA; 3];
        for (rank, (position, label)) in ranks.iter_mut().zip([
            (MemberPosition::I, "i端"),
            (MemberPosition::Center, "中央"),
            (MemberPosition::J, "j端"),
        ]) {
            let local = self.model.member_at_position(elem, position);
            *rank = self
                .section_rank(&local, adjacency, bond_failed, response, wall_checks)?
                .ok_or_else(|| {
                    format!(
                        "部材 ID {} {label}: 自動部材種別を算定できません",
                        elem.id.0
                    )
                })?;
        }
        Ok(super::member_rank::worst_rank(&ranks))
    }

    fn section_rank(
        &self,
        elem: &ElementData,
        adjacency: &sepika_core::adjacency::NodeAdjacency,
        bond_failed: bool,
        response: Option<&PushoverMemberResponse>,
        wall_checks: &mut wall::WallChecks,
    ) -> Result<Option<MemberRank>, String> {
        let model = self.model;
        let Some(sec) = model.element_section(elem) else {
            if matches!(elem.kind, sepika_core::model::ElementKind::Wall) {
                return Err(format!("壁要素 {:?}: 断面が未設定です", elem.id));
            }
            return Ok(None);
        };
        let Some(mat) = model.element_material(elem) else {
            if matches!(elem.kind, sepika_core::model::ElementKind::Wall) {
                return Err(format!("壁要素 {:?}: 材料が未設定です", elem.id));
            }
            if sec
                .shape
                .as_ref()
                .and_then(crate::ultimate::rc_ultimate_kind)
                .is_some()
            {
                return Err(format!(
                    "部材 {:?}・断面 {:?}: 材料が未設定です",
                    elem.id, sec.id
                ));
            }
            return Ok(None);
        };
        let is_brace_elem = matches!(elem.kind, sepika_core::model::ElementKind::Brace)
            || (!matches!(elem.kind, sepika_core::model::ElementKind::Wall)
                && crate::MemberKind::of_element(elem, model) == crate::MemberKind::Brace);
        let elem_steel = member_structure_kind(model, elem).is_steel_like();
        if let Some(reason) = sepika_core::model::wall_steel_input_issue(elem, model) {
            return Err(reason);
        }
        let steel_f = elem_steel
            .then(|| crate::material_strength::section_steel_f(sec, Some(mat)))
            .transpose()
            .map_err(|reason| format!("部材 {:?}・断面 {:?}: {reason}", elem.id, sec.id))?;
        let rank = if bond_failed
            || self.failure_step == Some(self.point.step)
                && self
                    .run
                    .rc_wall_shear
                    .as_ref()
                    .is_some_and(|history| history.brittle_members.contains(&elem.id))
        {
            MemberRank::FD
        } else if is_brace_elem && elem_steel {
            let len = model.member_length(elem);
            let i_min = sec.iy.min(sec.iz);
            if sec.area <= 0.0 || i_min <= 0.0 || len <= 0.0 {
                return Ok(None);
            }
            let radius = (i_min / sec.area).sqrt();
            if radius <= 0.0 {
                return Ok(None);
            }
            let f_value = steel_f.expect("鋼部材の基準強度を解決済み");
            steel_brace_type(len / radius, f_value)
        } else if elem_steel {
            let Some(shape) = sec.shape.as_ref() else {
                return Ok(None);
            };
            let member_use = steel_member_use_of(elem, model)
                .ok_or_else(|| format!("部材 {:?}: 鋼柱・鋼梁の用途を判定できません", elem.id))?;
            s_member_rank_by_kihon(shape, member_use, &mat.name)
                .map_err(|reason| format!("部材 {:?}・断面 {:?}: {reason}", elem.id, sec.id))?
        } else if let Some(SectionShape::RcWall { thickness, .. }) = sec.shape.as_ref() {
            let brittle = self
                .wall_break
                .filter(|event| event.step == self.point.step)
                .is_some_and(|failure| failure.walls.contains(&elem.id));
            self.rc_wall_rank(elem, mat, *thickness, brittle, wall_checks)?
        } else if let Some(SectionShape::RcBeamRect { .. }) = sec.shape.as_ref() {
            if crate::MemberKind::of_element(elem, model) != crate::MemberKind::Girder {
                return Err(format!(
                    "部材 {:?}・断面 {:?}: 新型RC梁断面の用途が梁ではありません",
                    elem.id, sec.id
                ));
            }
            let Some(resp) = response else {
                return Err(format!(
                    "部材 {:?}・断面 {:?}: 増分解析応答がありません",
                    elem.id, sec.id
                ));
            };
            let clear_span_mm = if model.has_member_end_sections(elem)
                && model.is_general_rc_girder(elem)
            {
                let [i, j] = sepika_core::face_distance::rc_girder_faces_mm(model, elem, adjacency)
                    .ok_or_else(|| {
                        format!(
                            "部材 ID {}: RC大梁の実柱面間の内法を確認できません",
                            elem.id.0
                        )
                    })?;
                j - i
            } else {
                rc_rank_clear_span(model, elem, sec)?
            };
            rank_new_rc_beam(model, elem, resp, clear_span_mm)?
        } else if matches!(
            sec.shape,
            Some(SectionShape::RcColumnRect { .. } | SectionShape::RcColumnCircle { .. })
        ) {
            self.column_ranks.get(&elem.id).copied().ok_or_else(|| {
                let key = format!("柱 ID {}・", elem.id.0);
                let reasons = self
                    .column_unavailable
                    .iter()
                    .filter(|s| s.contains(&key) && s.starts_with("Ds部材種別"))
                    .map(String::as_str)
                    .collect::<Vec<_>>();
                rc_rank_hold(elem, sec, reasons.join("\n"))
            })?
        } else {
            return Ok(None);
        };

        Ok(Some(rank))
    }
    /// 層の配列と同順に評価する。部材種別や耐力の不足は当該層の理由として返す。
    pub fn evaluate(
        &self,
        layers: &[Layer],
        above_ground_indices: &[usize],
        layer_forces: &[Result<StoryForceEvaluation, String>],
    ) -> Result<DsEvaluation, String> {
        let ds_response = super::holding_capacity::confirmed_response(
            self.run,
            self.point,
            EvaluationPurpose::Ds,
        )
        .map_err(|error| error.reason)?;
        if !matching_story_order(layers, &ds_response.cuts, layer_forces) {
            return Err("Ds判定の層切断面と層力が現在モデルと一致しません".into());
        }
        let include_noncollapsed = include_noncollapsed(self.frame, self.failure_step);
        let include_all_members = include_noncollapsed || self.wall_break.is_none();
        let evaluation_model = self.model;
        let ds_point = self.point;
        if ds_point
            .maximum_ds_layers
            .iter()
            .any(|&i| i >= layers.len())
        {
            return Err("最大Dsを指定した階が現在のモデルにありません".into());
        }
        let view_dir = ds_point.direction;
        let sign = ds_response.sign;

        let mut review = ds_point
            .verified_story_capacity
            .then(CapacityReview::default);
        let mut comparison_indices = above_ground_indices.to_vec();
        if let Some(review) = &mut review {
            if !include_noncollapsed
                || self.other_collapse
                || self.wall_break.is_none_or(|w| w.step != ds_point.step)
            {
                review
                    .holds
                    .push("壁のせん断破壊時のDs評価点を確認してください".into());
            }
            if self.manual_rank.is_some() {
                review
                    .holds
                    .push("部材種別が手動指定のため、全地上階の確認耐力の採用を保留します".into());
            }
            if !ds_point.use_resisting_forces {
                review
                    .holds
                    .push("加力方向の負担せん断力による部材群の評価が必要です".into());
            }
            if review.holds.is_empty() {
                comparison_indices = layers
                    .iter()
                    .filter(|l| super::story_metrics::is_above_ground(l))
                    .map(|l| l.index)
                    .collect();
            }
            let index = sepika_solver::nonlinear::pushover::brittle_index(view_dir, sign);
            if !evaluation_model.stress_cfg.rc_brittle[index]
                .members
                .is_empty()
            {
                review
                    .holds
                    .push("指定した脆性部材の抵抗を確認してください".into());
            }
        }

        let mut wall_details = Vec::new();
        let mut wall_checks = wall::WallChecks::default();
        let mut steel_details = Vec::new();
        let mut steel_pending = false;
        let mut stories: Vec<_> = (0..layers.len()).map(|_| StoryMembers::default()).collect();
        let mut member_ranks = Vec::new();
        let mut bond_failures = std::collections::HashSet::new();
        let mut qu_holds = Vec::new();
        let mut adoption_checks = Vec::new();
        let mut member_reviews = Vec::new();
        for (elem, idx) in holding_rank_members(evaluation_model, layers) {
            if evaluation_model
                .element_section(elem)
                .and_then(|s| s.shape.as_ref())
                .and_then(crate::ultimate::rc_ultimate_kind)
                .is_none()
            {
                continue;
            }
            let label = format!(
                "層{} RC部材 ID {} {view_dir:?}{}",
                idx + 1,
                elem.id.0,
                sign.label()
            );
            let prior = (self.bond_for)(elem.id);
            if let (Some(review), RcBondAdoption::Failed(reason)) = (&mut review, &prior) {
                review.failures.push(format!("{label} 付着NG（{reason}）"));
            }
            let reason = match super::rc_column_evaluation::through_bar_adoption(
                self.through_bars,
                elem.id,
                prior,
            ) {
                RcBondAdoption::Confirmed => continue,
                RcBondAdoption::Pending(reason) => {
                    let hold =
                        format!("{label} 付着未確認のため部材種別・Ds・Qunの採用保留（{reason}）");
                    if let Some(review) = &mut review {
                        review.holds.push(hold.clone());
                    }
                    stories[idx].bond_pending.push(hold.clone());
                    hold
                }
                RcBondAdoption::Failed(reason) => {
                    bond_failures.insert(elem.id);
                    stories[idx].bond_failed = true;
                    format!("{label} 付着不適合・設計上FD（{reason}）。抵抗喪失時点は未確認")
                }
            };
            if comparison_indices.contains(&idx) {
                qu_holds.push(format!("{reason}。Quの採用保留"));
            }
        }
        if let Some(review) = review.as_mut().filter(|_| !bond_failures.is_empty()) {
            review
                .holds
                .push("付着NGの部材の抵抗喪失時点が未確認のためQuの採用を保留します".into());
        }
        if self.manual_rank.is_none() {
            let model = evaluation_model;
            for (member, layer) in holding_rank_members(model, layers) {
                if !matches!(
                    crate::MemberKind::try_of_element(member, model),
                    Ok(crate::MemberKind::Column | crate::MemberKind::Girder)
                ) {
                    continue;
                }
                let steel = member_structure_kind(model, member).is_steel_like();
                let story = &mut stories[layer];
                if *story.steel.get_or_insert(steel) != steel {
                    story.rank_error = Some(format!(
                        "層{}でRC造とS造の柱梁が混在しています。適用するDsの表を確定できません",
                        layer + 1
                    ));
                }
            }
            let adjacency = sepika_core::adjacency::NodeAdjacency::primary_frame(model);
            let resp_by_elem: std::collections::HashMap<_, _> =
                ds_response.members.iter().map(|r| (r.elem, r)).collect();
            let rank_members = holding_rank_members(model, layers)
                .filter(|(_, layer)| include_all_members || above_ground_indices.contains(layer))
                .map(|(elem, layer)| {
                    let mut cut_group = ds_response
                        .cuts
                        .iter()
                        .flat_map(|cut| &cut.forces)
                        .find(|force| force.elem == elem.id)
                        .map(|force| force.group);
                    if elem.kind == sepika_core::model::ElementKind::Brace
                        || crate::MemberKind::try_of_element(elem, model)
                            == Ok(crate::MemberKind::Brace)
                    {
                        cut_group = Some(ForceGroup::Brace);
                    }
                    (
                        elem,
                        layer,
                        holding_group_for_member(model, elem, cut_group),
                    )
                });
            let mut capacities_by_member = std::collections::HashMap::new();
            if ds_point.use_resisting_forces {
                if !ds_point.member_capacities_n.is_empty() {
                    return Err("群判定用の個別耐力と切断面の抵抗分は併用できません".into());
                }
                for (cut, forces) in ds_response.cuts.iter().zip(layer_forces) {
                    if let Err(reason) = forces {
                        stories[cut.layer].rank_error = Some(reason.clone());
                        continue;
                    }
                    for f in &cut.forces {
                        let weight_n = (sign.factor() * f.force_n).max(0.);
                        capacities_by_member
                            .entry(f.elem)
                            .and_modify(|v| *v = None)
                            .or_insert(Some(weight_n));
                    }
                }
            }
            for &(elem, q) in &ds_point.member_capacities_n {
                capacities_by_member
                    .entry(elem)
                    .and_modify(|v| *v = None)
                    .or_insert_with(|| (q.is_finite() && q > 0.0).then_some(q));
            }
            let side_index = sepika_core::model::WallSideColumnIndex::build(model);
            let mut side_walls = std::collections::BTreeMap::new();
            for cut in &ds_response.cuts {
                for force in &cut.forces {
                    if force.group != ForceGroup::Wall
                        || !model.element(force.elem).is_some_and(|e| {
                            crate::MemberKind::try_of_element(e, model)
                                == Ok(crate::MemberKind::Column)
                        })
                    {
                        continue;
                    }
                    let bindings = side_index
                        .replacement_bindings(force.elem)
                        .unwrap_or_default();
                    let walls: Vec<_> = bindings
                        .iter()
                        .filter(|b| {
                            cut.forces
                                .iter()
                                .any(|f| f.elem == b.wall && f.group == ForceGroup::Wall)
                        })
                        .collect();
                    let [binding] = walls.as_slice() else {
                        stories[cut.layer].rank_error = Some(format!(
                            "側柱 ID {} の負担を帰属させる面内壁を一意に特定できません",
                            force.elem.0
                        ));
                        continue;
                    };
                    side_walls.insert(force.elem, binding.wall);
                }
            }
            let rank_members = rank_members.collect::<Vec<_>>();
            let mut candidates = std::collections::HashMap::new();
            let mut errors = std::collections::HashMap::new();
            let mut foundation = std::collections::BTreeMap::new();
            let mut required = rank_members.iter().map(|m| m.0).collect::<Vec<_>>();
            for &(column, _, _) in &rank_members {
                if crate::MemberKind::try_of_element(column, model) != Ok(crate::MemberKind::Column)
                {
                    continue;
                }
                for &node in &column.nodes {
                    for beam in adjacency.elements_at(model, node) {
                        if !foundation_beam(model, column, beam) {
                            continue;
                        }
                        let steel = member_structure_kind(model, column).is_steel_like();
                        if steel && !self.hinge(beam, node) {
                            continue;
                        }
                        if steel {
                            foundation.insert((beam.id, node), None);
                        }
                        if !required.iter().any(|m| m.id == beam.id) {
                            required.push(beam)
                        }
                    }
                }
            }
            for elem in required {
                if side_walls.contains_key(&elem.id) {
                    continue;
                }
                let rank = self.member_rank(
                    elem,
                    &adjacency,
                    bond_failures.contains(&elem.id),
                    resp_by_elem.get(&elem.id).copied(),
                    &mut wall_checks,
                );
                match rank {
                    Ok(Some(rank)) => {
                        candidates.insert(elem.id, rank);
                        let rc = member_structure_kind(model, elem)
                            == sepika_core::structure_kind::StructureKind::Rc;
                        if rc
                            && crate::MemberKind::try_of_element(elem, model)
                                == Ok(crate::MemberKind::Girder)
                        {
                            let bond = super::rc_column_evaluation::through_bar_adoption(
                                self.through_bars,
                                elem.id,
                                (self.bond_for)(elem.id),
                            );
                            if !matches!(bond, RcBondAdoption::Confirmed) {
                                adoption_checks.push(format!(
                                    "RC梁 ID {} 付着を確認できないため採用保留",
                                    elem.id.0
                                ));
                            } else if rank == MemberRank::FD {
                                member_reviews.push(MemberReview::required(ds_point,sign,elem.id,ReviewKind::BeamResistance,format!("RC梁 ID {} 設計用FD。評価点までの抵抗維持を確認してください",elem.id.0)));
                            }
                            for (&(id, _), mapped) in &mut foundation {
                                if id == elem.id && matches!(bond, RcBondAdoption::Confirmed) {
                                    *mapped = joints::convert(rank);
                                    if let Some(s) = mapped {
                                        steel_details.push(format!(
                                            "RC基礎梁 ID {} ヒンジ端 {rank:?} をS造 {s:?} に換算",
                                            id.0
                                        ));
                                    }
                                }
                            }
                        }
                    }
                    Err(reason) => {
                        errors.insert(elem.id, reason);
                    }
                    Ok(None) => {}
                }
            }
            wall_details.extend(wall_checks.details);
            adoption_checks.extend(wall_checks.holds);
            member_reviews.extend(wall_checks.reviews);
            let adjusted = self.rc_joints(
                &adjacency,
                &candidates,
                above_ground_indices,
                &mut adoption_checks,
                &mut wall_details,
            );
            for (&(id, _), mapped) in &foundation {
                if mapped.is_none() {
                    adoption_checks.push(format!("RC基礎梁 ID {} は種別換算不能。付着・せん断の保証設計とFD回避を確認してください",id.0));
                }
            }
            let mut computed = std::collections::HashSet::new();
            let mut raw = std::collections::HashMap::new();
            let mut classify = |elem: &sepika_core::model::ElementData,
                                idx: usize,
                                group: Option<ForceGroup>,
                                story: &mut StoryMembers|
             -> Result<(), String> {
                story.ids.push((elem.id, group));
                if side_walls.contains_key(&elem.id) {
                    computed.insert(elem.id);
                    return Ok(());
                }
                let steel_member = story.steel.unwrap_or_else(|| steel_frame(self.frame))
                    && group == Some(ForceGroup::Frame)
                    && member_structure_kind(model, elem).is_steel_like();

                if let Some(reason) = errors.remove(&elem.id) {
                    return Err(reason);
                }
                let Some(rank) = adjusted.get(&elem.id).copied() else {
                    if steel_member {
                        return Err(format!(
                            "部材 {:?}: 自動部材ランクの確定評価データが不足しています",
                            elem.id
                        ));
                    }
                    return Ok(());
                };
                if steel_member {
                    raw.insert(elem.id, rank);
                    story.steel_ids.push(elem.id);
                } else {
                    story.ranks.push(rank);
                }
                computed.insert(elem.id);
                if above_ground_indices.contains(&idx) || ds_point.use_resisting_forces {
                    member_ranks.push((elem.id, rank));
                }

                if steel_member {
                    return Ok(());
                }
                let Some(group) = group else {
                    return Ok(());
                };
                if ds_point.use_resisting_forces
                    && group == ForceGroup::Frame
                    && crate::MemberKind::try_of_element(elem, model)
                        == Ok(crate::MemberKind::Girder)
                {
                    return Ok(());
                }
                let mut capacity_n = group_capacity_n(elem.id, &capacities_by_member)?;
                if group == ForceGroup::Wall {
                    for (&column, &wall) in &side_walls {
                        if wall == elem.id
                            && (ds_point.use_resisting_forces
                                || capacities_by_member.contains_key(&column))
                        {
                            capacity_n += group_capacity_n(column, &capacities_by_member)?;
                        }
                    }
                }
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
            for (column, wall) in side_walls {
                wall_details.push(format!(
                    "柱 ID {} は壁 ID {} の面内側柱として壁に含め、単独の柱種別を求めません",
                    column.0, wall.0
                ));
            }
            let rc_base = |id: ElemId| {
                let step = ds_point.step;
                let Some(member) = model.element(id) else {
                    return false;
                };
                model
                    .element_section(member)
                    .and_then(|s| s.shape.as_ref())
                    .and_then(crate::ultimate::rc_ultimate_kind)
                    .is_some()
                    && !bond_failures.contains(&id)
                    && self.run.confirmed_history.as_ref().is_some_and(|history| {
                        history.get(..=step as usize).is_some_and(|records| {
                            records.iter().enumerate().all(|(i, r)| {
                                r.step as usize == i
                                    && r.run_id == ds_point.run_id
                                    && r.members.iter().any(|m| m.elem == id)
                            })
                        })
                    })
                    && !self.run.hinges.iter().any(|h| {
                        h.elem == id
                            && h.step <= step
                            && h.level >= sepika_solver::nonlinear::pushover::HingeLevel::Yield
                    })
                    && !self
                        .run
                        .shear_yields
                        .iter()
                        .any(|s| s.elem == id && s.step <= step)
                    && !self
                        .run
                        .rc_wall_shear
                        .as_ref()
                        .is_some_and(|h| h.brittle_members.contains(&id))
            };
            let base_rank = |id, node| foundation.get(&(id, node)).copied().flatten();
            let joints = SteelJoints {
                model,
                adjacency: &adjacency,
                ranks: &raw,
                rc_base: Some(&rc_base),
                base_rank: Some(&base_rank),
            };
            let unspecified = Default::default();
            let mut corrected = std::collections::HashMap::new();
            for (layer, story) in stories.iter_mut().enumerate() {
                if story.steel_ids.is_empty() || story.rank_error.is_some() {
                    continue;
                }
                if !story.frame.is_empty() {
                    story.rank_error =
                        Some("鋼と他構造の柱梁の混在は自動群判定の対象外です".into());
                    continue;
                }
                let check = self
                    .steel_checks
                    .and_then(|checks| checks.get(&layer))
                    .unwrap_or(&unspecified);
                match joints.evaluate(
                    layer,
                    &story.steel_ids,
                    !story.walls.is_empty(),
                    &capacities_by_member,
                    check,
                ) {
                    Ok(mut result) => {
                        corrected.extend(result.columns.iter().copied());
                        story.ranks.extend(
                            story
                                .steel_ids
                                .iter()
                                .map(|id| corrected.get(id).copied().unwrap_or(raw[id])),
                        );
                        steel_details.extend(std::mem::take(&mut result.details));
                        story.steel_group = Some(result);
                    }
                    Err(reason) => story.rank_error = Some(reason),
                }
            }
            for (id, rank) in &mut member_ranks {
                if let Some(adjusted) = corrected.get(id) {
                    *rank = *adjusted;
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
        let mut groups = Vec::with_capacity(stories.len());
        let stories = stories
            .iter()
            .enumerate()
            .map(|(i, members)| {
                let noncollapsed = include_noncollapsed
                    && super::story_metrics::is_above_ground(&layers[i])
                    && !above_ground_indices.contains(&i);
                let bond_pending = !members.bond_pending.is_empty();
                let mut kinds = None;
                let mut steel_range = None;
                let candidate = members.rank(self.manual_rank).and_then(|rank| {
                    if noncollapsed && bond_pending {
                        return Err(members.bond_pending.join("\n"));
                    }
                    let force = layer_forces[i].as_ref().map_err(Clone::clone)?;
                    self.story_groups(&ds_response.cuts[i], members, rank, force, noncollapsed)
                        .and_then(|(mut frame, mut wall)| {
                            let ds = if members.steel.unwrap_or_else(||steel_frame(self.frame)) {
                                ds_steel(wall, force.beta_u, frame)
                            } else {
                                let original = (frame,wall);
                                for &(id, group) in &members.ids {
                                    if !member_ranks.contains(&(id,MemberRank::FD)) {continue;}
                                    let (kind, initial, class) = if group==Some(ForceGroup::Wall) {
                                        ("WD壁",original.1,&mut wall)
                                    } else {
                                        ("FD柱・梁",original.0,&mut frame)
                                    };
                                    if initial==GroupType::D {continue;}
                                    let mut review=MemberReview::required(ds_point,sign,id,ReviewKind::LocalCollapseOnRemoval,format!("第{}層 {kind} ID {} 除去時に局部崩壊が生じないことを確認してください",i+1,id.0));
                                    review.resolve(self.registered_reviews);
                                    if review.removal_causes_collapse(){
                                        *class=GroupType::D;
                                    }
                                    member_reviews.push(review);
                                }
                                ds_rc(wall,force.beta_u,frame)
                            };
                            kinds = Some((frame, wall));
                            if let Some(steel) =
                                members.steel_group.as_ref().filter(|_| noncollapsed)
                            {
                                let cut = &ds_response.cuts[i];
                                if cut.forces.iter().any(|f| f.group == ForceGroup::Wall)
                                    || members.walls.len()
                                        != cut
                                            .forces
                                            .iter()
                                            .filter(|f| f.group == ForceGroup::Brace)
                                            .count()
                                {
                                    return Err(
                                        "S造非崩壊階の壁または筋かいと層切断面が一致しません"
                                            .into(),
                                    );
                                }
                                let unspecified = Default::default();
                                let check = self
                                    .steel_checks
                                    .and_then(|all| all.get(&i))
                                    .unwrap_or(&unspecified);
                                let range = SteelRange::evaluate(
                                    steel,
                                    &members.walls,
                                    check,
                                    cut.brace_bounds(self.model, view_dir, sign),
                                    ds,
                                )?;
                                let selected =
                                    range.selected().ok_or("該当するDs表値がありません")?;
                                steel_range = Some(range);
                                return Ok((rank, selected));
                            }
                            Ok((rank, ds))
                        })
                });
                let prescribed_wall = self.prescribed_wall_group(i, members);
                let invariant_ds = if !noncollapsed
                    && self.manual_rank.is_none()
                    && self.frame == FrameType::RcWall
                    && members.steel == Some(false)
                    && !ds_response.cuts[i]
                        .forces
                        .iter()
                        .any(|f| f.group == ForceGroup::Brace)
                {
                    prescribed_wall.and_then(|wall| {
                        let force = layer_forces[i].as_ref().ok()?;
                        super::ds_group::invariant_rc_ds(wall, force.beta_u)
                    })
                } else {
                    None
                };

                let mut maximum_ds = None;
                let (candidate, invariant_ds) = if omit_shear_amplification(ds_point, i) {
                    let has_wall = ds_response.cuts[i].forces.iter().any(|f| f.group == ForceGroup::Wall);
                    match maximum_rc_ds(self.frame, self.wall_structure || has_wall, members.steel) {
                        None => (Err("最大Dsによる割増し省略はRC造の階に限ります".into()), None),
                        Some(design) => {
                            if let Some(table) = candidate.as_ref().ok().map(|v| v.1).or(invariant_ds) {
                                maximum_ds = Some(MaximumDs { table, design });
                                wall_details.push(format!("第{}層 RC柱・耐力壁のせん断力割増し省略。部材種別によるDs={table:.2}、設計用Ds={design:.2}", i+1));
                            }
                            (candidate.map(|(rank,_)| (rank, design)), invariant_ds.map(|_| design))
                        }
                    }
                } else { (candidate, invariant_ds) };
                let pending = steel_range.as_ref().map_or_else(
                    || {
                        members
                            .steel_group
                            .as_ref()
                            .is_some_and(|group| group.pending)
                    },
                    |range| !range.holds.is_empty(),
                );
                steel_pending |= pending;
                groups.push(DsGroupRecord {
                    layer: i,
                    members: members.ids.clone(),
                    frame: kinds.map(|k| k.0),
                    wall_or_brace: kinds.map(|k| k.1).or(prescribed_wall),
                    invariant_ds,
                    maximum_ds,
                    wall_shear: wall_checks.shear.remove(&i).unwrap_or_default(),
                    candidate: candidate.clone(),
                    state: if candidate.is_err() && invariant_ds.is_some() {
                        DsCandidateState::Held(vec![
                            "壁群とβuからDsは確定。柱梁群・付着等の確認が残るため合否は保留".into(),
                        ])
                    } else if candidate.is_err() {
                        DsCandidateState::Unavailable
                    } else if bond_pending {
                        DsCandidateState::Held(members.bond_pending.clone())
                    } else if let Some(range) = &steel_range {
                        if pending {
                            DsCandidateState::Held(range.holds.clone())
                        } else {
                            DsCandidateState::Adopted
                        }
                    } else if pending {
                        DsCandidateState::Held(vec![
                            "鉄骨の崩壊形・接合部・横補剛などの確認が未完了です".into(),
                        ])
                    } else {
                        DsCandidateState::Candidate
                    },
                    noncollapsed,
                    steel_range,
                });
                StoryDs {
                    beta_u: layer_forces[i]
                        .as_ref()
                        .map(|force| force.beta_u)
                        .map_err(Clone::clone),
                    candidate,
                    bond_pending,
                }
            })
            .collect();
        Ok(DsEvaluation {
            adoption_checks,
            member_reviews,
            comparison_indices,
            review,
            groups,
            stories,
            member_ranks,
            wall_details,
            steel_details,
            steel_pending,
            qu_holds,
        })
    }

    fn prescribed_wall_group(&self, layer: usize, members: &StoryMembers) -> Option<GroupType> {
        (!members.steel.unwrap_or_else(|| steel_frame(self.frame))
            && self.point.wall_failure_group_d
            && self
                .wall_break
                .is_some_and(|w| w.step == self.point.step && w.layers.contains(&layer)))
        .then_some(GroupType::D)
    }

    fn story_groups(
        &self,
        cut: &StoryCut,
        members: &StoryMembers,
        rep_rank: MemberRank,
        force: &StoryForceEvaluation,
        noncollapsed: bool,
    ) -> Result<(GroupType, GroupType), String> {
        let i = cut.layer;
        let evaluation_model = self.model;
        let beta_u = force.beta_u;
        let steel = members.steel.unwrap_or_else(|| steel_frame(self.frame));
        let pure_noncollapsed =
            noncollapsed && cut.forces.iter().all(|f| f.group == ForceGroup::Frame);
        if steel == steel_frame(self.frame)
            && matches!(self.frame, FrameType::RcWall | FrameType::SteelBrace)
            && force.wall_n == 0.0
            && force.brace_n == 0.0
            && !pure_noncollapsed
        {
            return Err(
                "宣言した壁・筋かい架構の負担力がありません。架構・方向・評価点を確認してください"
                    .into(),
            );
        }
        let explicit_group = |rank: MemberRank| match rank {
            MemberRank::FA => GroupType::A,
            MemberRank::FB => GroupType::B,
            MemberRank::FC => GroupType::C,
            MemberRank::FD => GroupType::D,
        };
        let cb_group = if self.manual_rank.is_some()
            && steel_frame(self.frame)
            && self
                .steel_checks
                .and_then(|v| v.get(&i))
                .is_some_and(|check| {
                    check.failed(cut.forces.iter().any(|f| f.group == ForceGroup::Brace))
                        || check.collapse_without_fd == Some(true)
                }) {
            GroupType::D
        } else if let Some(group) = &members.steel_group {
            group.group
        } else if self.manual_rank.is_none() {
            member_group(&members.frame).ok_or_else(|| {
                let frame_present = cut.forces.iter().any(|force| {
                    force.group == ForceGroup::Frame
                        && evaluation_model.element(force.elem).is_some_and(|elem| {
                            holding_group_for_member(evaluation_model, elem, Some(force.group))
                                == Some(ForceGroup::Frame)
                        })
                });
                if frame_present {
                    format!("層{}: 存在する柱梁群の耐力入力が欠損しています", i + 1)
                } else {
                    format!("層{}: 柱梁群を持たない構造の自動Ds判定は未対応です。明示設計入力が必要です", i + 1)
                }
            })?
        } else {
            explicit_group(rep_rank)
        };
        let wall_group = if beta_u == 0.0 {
            GroupType::A
        } else if let Some(group) = self.prescribed_wall_group(i, members) {
            group
        } else if self.manual_rank.is_none() {
            member_group(&members.walls)
                .ok_or_else(|| format!("層{}: 壁・筋かい群の耐力入力が欠損しています", i + 1))?
        } else if self
            .wall_break
            .filter(|event| event.step == self.point.step)
            .is_some_and(|failure| failure.layers.contains(&i))
        {
            GroupType::D
        } else {
            explicit_group(rep_rank)
        };
        Ok((cb_group, wall_group))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn 柱梁群を問わず同値となる壁群と負担率だけ表値を確定する() {
        use super::super::ds_group::invariant_rc_ds;
        assert_eq!(invariant_rc_ds(GroupType::D, 0.816), Some(0.55));
        assert_eq!(invariant_rc_ds(GroupType::D, 0.7), None);
        assert_eq!(invariant_rc_ds(GroupType::C, 0.9), None);
        assert_eq!(invariant_rc_ds(GroupType::D, f64::NAN), None);
    }

    #[test]
    fn 確認耐力は全層の超過と付着の適合と抵抗の維持を要する() {
        let test = |qu_n, demand_mpa, held, loss| {
            let layers = [31_000., qu_n]
                .into_iter()
                .enumerate()
                .map(|(layer, qu)| LayerComparison {
                    layer,
                    comparison: LayerCapacity::compare(
                        qu,
                        100_000.,
                        0.3,
                        StoryShape::new(1., 0.).unwrap(),
                    )
                    .map(|c| (MemberRank::FA, c)),
                })
                .collect::<Vec<_>>();
            let mut review = CapacityReview::default();
            if held {
                review.holds.push("確認資料なし".into());
            }
            let bars = [super::super::rc_column_evaluation::ThroughBarCheck {
                member: ElemId(1),
                side: "梁上端".into(),
                result: Ok(super::super::rc_column_evaluation::ThroughBarResult::new((
                    3000.,
                    crate::ultimate::RcUltimateBondStress {
                        demand_mpa,
                        capacity_mpa: 2.,
                    },
                ))),
            }];
            review.record_layers(&layers);
            review.record_checks(&bars, None, loss);
            review
        };
        assert_eq!(test(-30_001., 2., false, false).verdict(), Some(true));
        assert_eq!(test(30_000., 2., false, false).verdict(), None);
        assert_eq!(test(31_000., 2., false, true).verdict(), None);
        assert_eq!(test(31_000., 2., true, false).verdict(), None);
        let failed = test(31_000., 2.01, true, true);
        assert_eq!(failed.verdict(), Some(false));
        assert_eq!(failed.holds.len(), 2);
        assert_eq!(test(29_999., 1., false, false).verdict(), Some(false));
    }

    #[test]
    fn 四方向は既知の超過を優先し欠落を合格としない() {
        let ok = CapacityReview::default();
        let held = CapacityReview {
            holds: vec!["未確認".into()],
            ..Default::default()
        };
        let ng = CapacityReview {
            failures: vec!["付着超過".into()],
            ..held.clone()
        };
        let pass = Some(&ok);
        assert_eq!(CapacityReview::overall([pass; 4].into_iter()), Some(true));
        assert_eq!(
            CapacityReview::overall([pass, None, pass, pass].into_iter()),
            None
        );
        assert_eq!(
            CapacityReview::overall([pass, Some(&held), pass, pass].into_iter()),
            None
        );
        assert_eq!(
            CapacityReview::overall([None, Some(&held), pass, Some(&ng)].into_iter()),
            Some(false)
        );
    }

    #[test]
    fn 別途解析の負担率と部材群で試算し目標到達だけでは採用しない() {
        use sepika_solver::nonlinear::pushover::PushoverTermination;
        let original =
            LayerCapacity::compare(500_000., 1_000_000., 0.3, StoryShape::new(1., 0.).unwrap())
                .unwrap();
        let mut evaluated = DsEvaluation {
            comparison_indices: vec![0],
            review: None,
            groups: vec![DsGroupRecord {
                layer: 0,
                members: vec![(ElemId(2), Some(ForceGroup::Brace))],
                frame: None,
                wall_or_brace: None,
                invariant_ds: None,
                maximum_ds: None,
                wall_shear: Vec::new(),
                candidate: Ok((MemberRank::FA, 0.4)),
                state: DsCandidateState::Candidate,
                noncollapsed: false,
                steel_range: None,
            }],
            stories: vec![StoryDs {
                beta_u: Ok(0.62),
                candidate: Ok((MemberRank::FA, 0.4)),
                bond_pending: false,
            }],
            member_ranks: vec![(ElemId(1), MemberRank::FB), (ElemId(2), MemberRank::FA)],
            wall_details: vec![],
            steel_details: vec![],
            steel_pending: false,
            qu_holds: vec![],
            adoption_checks: vec![],
            member_reviews: vec![],
        };
        let assess = |termination| {
            evaluated
                .separate_steel_assessment(0, &termination, &original)
                .unwrap()
        };
        let trial = assess(PushoverTermination::TargetReached);
        assert_eq!(trial.member_ranks, [(ElemId(2), MemberRank::FA)]);
        assert!(matches!(trial.group.state, DsCandidateState::Held(_)));
        let demand = trial.demand.unwrap();
        assert_eq!((demand.beta_u, demand.ds), (0.62, 0.4));
        assert_eq!(demand.qun_n.unwrap(), 400_000.);
        assert_eq!((original.qu_n, original.qun_n), (500_000., 300_000.));
        for stop in [
            PushoverTermination::NonConvergence { load_factor: 1. },
            PushoverTermination::LambdaCap { lambda: 2. },
        ] {
            assert!(assess(stop).demand.is_err());
        }
        assert!(evaluated
            .noncollapsed_demand(1, Ok(1.), 1_000_000.)
            .is_err());
        evaluated.groups[0].candidate = Err("柱脚の個別確認が必要".into());
        evaluated.groups[0].state = DsCandidateState::Unavailable;
        let halted = evaluated
            .separate_steel_assessment(0, &PushoverTermination::LambdaCap { lambda: 2. }, &original)
            .unwrap();
        assert!(halted
            .holds
            .iter()
            .any(|reason| reason.contains("柱脚の個別確認")));
        assert!(halted.demand.is_err());
    }

    #[test]
    fn 算定不能層の上下にかかわらず比較できた層の不足を残す() {
        for missing in [0, 1] {
            let evaluated = DsEvaluation {
                comparison_indices: vec![0, 1],
                review: None,
                groups: vec![],
                stories: (0..2)
                    .map(|i| StoryDs {
                        beta_u: Ok(0.25),
                        candidate: if i == missing {
                            Err("耐力未入力".into())
                        } else {
                            Ok((MemberRank::FA, 0.3))
                        },
                        bond_pending: false,
                    })
                    .collect(),
                member_ranks: vec![],
                wall_details: vec![],
                steel_details: vec![],
                steel_pending: false,
                qu_holds: vec![],
                adoption_checks: vec![],
                member_reviews: vec![],
            };
            let layers = (0..2).map(|index| CapacityLayer {
                index,
                shape: StoryShape::new(1., 0.),
                qu_n: Ok(-29_000.),
                qud_n: 100_000.,
                drift_mm: 10.,
                height_mm: 3000.,
            });
            let result = evaluated.compare_layers(layers, 9, "X負", true);
            assert_eq!(result.result.err().as_deref(), Some("耐力未入力"));
            assert_eq!(result.shortfalls.len(), 1);
            let warning = &result.shortfalls[0];
            assert_eq!(warning.code, "D07042");
            assert_eq!(
                warning.position.as_deref(),
                Some(if missing == 0 { "第2層" } else { "第1層" })
            );
            assert!(warning.message.contains("不足量=1.000 kN"));
        }
    }

    #[test]
    fn 同じ層数でも層と層力が下階順でなければ拒否する() {
        use sepika_core::{ids::StoryId, model::Story};
        use sepika_solver::nonlinear::pushover::story_response::CutForce;

        let model = Model {
            stories: (0..3)
                .map(|i| {
                    Story::new(
                        StoryId(i),
                        i.to_string(),
                        Some(3000.0 * f64::from(i)),
                        Some(0.0),
                    )
                })
                .collect(),
            ..Default::default()
        };
        let mut layers = model.layers();
        let cuts = [0, 1].map(|layer| StoryCut {
            layer,
            elevation_mm: layers[layer].bottom_elevation,
            forces: vec![CutForce {
                elem: ElemId(1),
                group: ForceGroup::Frame,
                force_n: 20.0,
            }],
            external_n: 20.0,
            reference_n: 20.0,
            support_n: 0.0,
            tolerance_n: 0.1,
            unavailable: None,
        });
        let mut forces = cuts.each_ref().map(StoryCut::evaluate);
        assert!(matching_story_order(&layers, &cuts, &forces));
        forces.reverse();
        assert!(!matching_story_order(&layers, &cuts, &forces));
        forces.reverse();
        forces[1] = Err("βu未確定".into());
        assert!(matching_story_order(&layers, &cuts, &forces));
        layers.reverse();
        assert!(!matching_story_order(&layers, &cuts, &forces));
    }

    #[test]
    fn 付着不適合は手動ランクより優先し自動判定の未確認を補わない() {
        let mut story = StoryMembers::default();
        assert_eq!(story.rank(Some(MemberRank::FA)), Ok(MemberRank::FA));
        story.bond_failed = true;
        assert_eq!(story.rank(Some(MemberRank::FA)), Ok(MemberRank::FD));
        assert!(story.rank(None).is_err());
        story.ranks = vec![MemberRank::FA, MemberRank::FD];
        assert_eq!(story.rank(None), Ok(MemberRank::FD));
    }

    #[test]
    fn 割増し省略のdsは架構形式で決まり混在や種別不明には使わない() {
        assert_eq!(
            maximum_rc_ds(FrameType::RcFrame, false, Some(false)),
            Some(0.45)
        );
        assert_eq!(
            maximum_rc_ds(FrameType::RcWall, false, Some(false)),
            Some(0.55)
        );
        assert_eq!(
            maximum_rc_ds(FrameType::RcFrame, true, Some(false)),
            Some(0.55)
        );
        assert_eq!(maximum_rc_ds(FrameType::RcWall, false, Some(true)), None);
        assert_eq!(maximum_rc_ds(FrameType::RcFrame, false, None), None);
    }

    #[test]
    fn 非崩壊階の別途評価は初到達を確認したrc造に限る() {
        assert!(include_noncollapsed(FrameType::RcFrame, Some(0)));
        assert!(include_noncollapsed(FrameType::RcWall, Some(3)));
        assert!(!include_noncollapsed(FrameType::RcWall, None));
        assert!(!include_noncollapsed(FrameType::SteelBrace, Some(3)));
    }
}
