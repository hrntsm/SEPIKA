//! 同じ確定状態の層切断面力と目的別評価点。
use super::{PushoverMemberResponse, PushoverResult, PushoverSign};
use crate::statics::analysis::SeismicDir;
use sepika_core::ids::ElemId;
use sepika_core::model::{ElementKind, Model};
use sepika_element::behavior::{Ctx, ElementBehavior};

#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum EvaluationPurpose {
    Ds,
    HoldingCapacity,
}

/// 採用点は目的・入力・run・方向・確定step・利用者の選定理由を保持する。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct EvaluationPoint {
    pub purpose: EvaluationPurpose,
    pub run_id: String,
    pub input_generation: Vec<u8>,
    pub direction: SeismicDir,
    pub step: u32,
    pub selection_reason: String,
    /// 部材群判定用の耐力 `[N]`。同時点の負担力とは別の設計入力。
    pub member_capacities_n: Vec<(ElemId, f64)>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum ForceGroup {
    Wall,
    Brace,
    Frame,
}

pub(super) fn wall_cut_group(axis_projection: f64) -> ForceGroup {
    if axis_projection.abs() > 1e-6 {
        ForceGroup::Wall
    } else {
        ForceGroup::Frame
    }
}

/// 物理要素を一度だけ計上した切断交点の符号付き合力 `[N]`。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct CutForce {
    pub elem: ElemId,
    pub group: ForceGroup,
    pub force_n: f64,
}

#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct StoryCut {
    pub layer: usize,
    pub elevation_mm: f64,
    pub forces: Vec<CutForce>,
    pub external_n: f64,
    pub reference_n: f64,
    /// 切断面上側の固定支持・厳密ゼロ変位拘束・地盤支持ばねの抵抗 `[N]`。
    pub support_n: f64,
    pub tolerance_n: f64,
    pub unavailable: Option<String>,
}

/// 確定応答を参照・採用できない理由。部材を特定できない場合は `member` が `None`。
#[derive(Debug)]
pub struct ConfirmedResponseError {
    pub member: Option<ElemId>,
    pub reason: String,
}

impl ConfirmedResponseError {
    fn member(id: ElemId, reason: impl Into<String>) -> Self {
        Self {
            member: Some(id),
            reason: reason.into(),
        }
    }

    fn unresolved(reason: impl Into<String>) -> Self {
        Self {
            member: None,
            reason: reason.into(),
        }
    }
}

impl From<ConfirmedResponseError> for String {
    fn from(error: ConfirmedResponseError) -> Self {
        let member = error
            .member
            .map_or_else(|| "unresolved".into(), |id| id.0.to_string());
        format!("{} member={member}", error.reason)
    }
}

/// 確定時の非線形内力。最終変位による過去応力の再計算には使わない。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct ConfirmedStepResponse {
    pub run_id: String,
    pub input_generation: Option<Vec<u8>>,
    pub direction: SeismicDir,
    pub sign: PushoverSign,
    pub step: u32,
    pub members: Vec<PushoverMemberResponse>,
    /// 鋼ファイバーの材端指標（部材ID昇順、i・j端順）。回転増分は前確定点からの差。
    #[serde(default)]
    pub steel_fibers: Vec<(ElemId, [sepika_element::behavior::SteelFiberEnd; 2])>,
    /// 同じ確定ステップにおける実梁面間の RC 柱断面力。
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub rc_column_force_profiles: Vec<(
        ElemId,
        sepika_element::frame::member_load::FrameForceProfile,
    )>,
    /// 同じ確定ステップの壁脚側柱断面力 [N, Nmm]。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rc_wall_faces: Option<super::rc_wall_shear::RcWallSideColumnFaces>,
    pub cuts: Vec<StoryCut>,
}

#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct StoryForceEvaluation {
    pub layer: usize,
    pub qu_n: f64,
    pub wall_n: f64,
    pub brace_n: f64,
    pub frame_n: f64,
    pub external_n: f64,
    pub reference_n: f64,
    pub support_n: f64,
    pub residual_n: f64,
    pub tolerance_n: f64,
    pub beta_u: f64,
}

impl StoryCut {
    pub fn evaluate(&self) -> Result<StoryForceEvaluation, String> {
        self.check_balance()?.evaluate()
    }

    pub(super) fn balanced_shear(&self) -> Result<(f64, f64), String> {
        self.check_balance().map(|cut| (cut.qu, self.tolerance_n))
    }

    fn check_balance(&self) -> Result<BalancedStoryCut<'_>, String> {
        let fail = |s: &str| format!("層 {}: {s}", self.layer + 1);
        if let Some(reason) = &self.unavailable {
            return Err(fail(reason));
        }
        if !self.elevation_mm.is_finite() {
            return Err(fail("切断面高さが非有限です"));
        }
        if [
            self.external_n,
            self.reference_n,
            self.support_n,
            self.tolerance_n,
        ]
        .iter()
        .any(|v| !v.is_finite())
            || self.tolerance_n <= 0.0
        {
            return Err(fail("外力・許容差が不正です"));
        }
        let mut seen = std::collections::HashSet::new();
        let (mut wall, mut brace, mut frame) = (0.0, 0.0, 0.0);
        for force in &self.forces {
            if !seen.insert(force.elem) {
                return Err(fail("物理要素が重複計上されています"));
            }
            if !force.force_n.is_finite() {
                return Err(fail("有限な確定内力がありません"));
            }
            match force.group {
                ForceGroup::Wall => wall += force.force_n,
                ForceGroup::Brace => brace += force.force_n,
                ForceGroup::Frame => frame += force.force_n,
            }
        }
        let qu = wall + brace + frame;
        let residual = qu - self.external_n;
        let balanced = BalancedStoryCut {
            cut: self,
            qu,
            wall,
            brace,
            frame,
            residual,
        };
        if ![wall, brace, frame, qu, residual]
            .into_iter()
            .all(f64::is_finite)
        {
            return Err(fail("層切断面力の集計が非有限です"));
        }
        if residual.abs() > self.tolerance_n {
            return Err(
                balanced.diagnostic("層切断面力と上層外力の釣合い残差が許容差を超えています")
            );
        }
        Ok(balanced)
    }
}

struct BalancedStoryCut<'a> {
    cut: &'a StoryCut,
    qu: f64,
    wall: f64,
    brace: f64,
    frame: f64,
    residual: f64,
}

impl BalancedStoryCut<'_> {
    fn diagnostic(&self, reason: &str) -> String {
        let Self {
            cut,
            qu,
            wall,
            brace,
            frame,
            residual,
        } = self;
        let beta_text = if qu.abs() > cut.tolerance_n {
            ((wall + brace) / qu).to_string()
        } else {
            "未定義".into()
        };
        format!(
            "層 {}: {reason}; Qu={qu} N Wall={wall} N Brace={brace} N Frame={frame} N 上層外力={} N 基準外力={} N 上側支持抵抗={} N 残差={residual} N 許容差={} N βu={beta_text} [-]",
            cut.layer + 1, cut.external_n, cut.reference_n, cut.support_n, cut.tolerance_n
        )
    }

    fn evaluate(&self) -> Result<StoryForceEvaluation, String> {
        let Self {
            cut,
            qu,
            wall,
            brace,
            frame,
            residual,
        } = *self;
        if qu.abs() <= cut.tolerance_n {
            return Err(self.diagnostic("βuの分母がゼロまたは許容差以下です"));
        }
        let beta = (wall + brace) / qu;
        if !(0.0..=1.0).contains(&beta) {
            return Err(self.diagnostic("βuが0〜1の範囲外です"));
        }
        let sign = qu.signum();
        if [wall, brace, frame].iter().any(|v| v * sign < 0.0) {
            return Err(self.diagnostic("負の負担寄与があります"));
        }
        Ok(StoryForceEvaluation {
            layer: cut.layer,
            qu_n: qu,
            wall_n: wall,
            brace_n: brace,
            frame_n: frame,
            external_n: cut.external_n,
            reference_n: cut.reference_n,
            support_n: cut.support_n,
            residual_n: residual,
            tolerance_n: cut.tolerance_n,
            beta_u: beta,
        })
    }
}

impl PushoverResult {
    /// 層間変位 [mm] と層せん断力 [N] の絶対値を確定順で返す。記録のない成分は 0。
    pub fn absolute_story_curve(&self, index: usize) -> impl Iterator<Item = [f64; 2]> + '_ {
        self.capacity_curve.iter().map(move |point| {
            [
                point.story_drift.get(index).copied().unwrap_or(0.0).abs(),
                point.story_shear.get(index).copied().unwrap_or(0.0).abs(),
            ]
        })
    }

    /// 全ヒンジの最大塑性率。ヒンジがない場合は 0。
    pub fn max_member_ductility(&self) -> f64 {
        self.hinges.iter().map(|h| h.ductility).fold(0.0, f64::max)
    }

    /// 下から数えた層（0始まり）の層せん断力絶対値の最大 [N]。記録がなければ 0。
    pub fn max_abs_story_shear_n(&self, index: usize) -> f64 {
        self.capacity_curve
            .iter()
            .filter_map(|p| p.story_shear.get(index).copied())
            .map(f64::abs)
            .fold(0.0, f64::max)
    }

    /// 指定した確定ステップを部材の適用範囲から設計に採用できない理由。
    pub fn member_design_unavailable_at(&self, step: u32) -> Option<String> {
        self.member_design_error(step).map(|error| error.reason)
    }

    fn member_design_error(&self, step: u32) -> Option<ConfirmedResponseError> {
        if self
            .rc_wall_shear
            .as_ref()
            .and_then(|h| h.selection.as_ref())
            .is_some_and(|s| s.coverage.trim().is_empty())
        {
            return Some(ConfirmedResponseError::unresolved(
                "指定範囲の確認根拠がないため、未指定部材の先行破壊を除外できません",
            ));
        }
        self.shear_design_error(step).or_else(|| {
            self.steel_limit_checks
                .iter()
                .find(|record| record.step <= step && record.prevents_adoption)
                .map(|record| {
                    ConfirmedResponseError::member(
                        record.check.member,
                        format!(
                            "鋼部材の別途照査: 部材ID {} step {}（{}）。このstep以降は参考結果です",
                            record.check.member.0, record.step, record.check.detail
                        ),
                    )
                })
        })
    }

    /// RC線材のせん断耐力または適用条件で、指定stepを設計に採用できない理由を返す。
    pub fn shear_design_unavailable_at(&self, step: u32) -> Option<String> {
        self.shear_design_error(step).map(|error| error.reason)
    }

    fn shear_design_error(&self, step: u32) -> Option<ConfirmedResponseError> {
        let reached = self
            .shear_yields
            .iter()
            .filter_map(|event| {
                let detail = event.detail.filter(|detail| detail.is_rc)?;
                let reached_n = detail.shear_n[0].hypot(detail.shear_n[1]);
                let exact = detail.exactly_at_limit
                    && detail.limit_n.is_finite()
                    && detail.limit_n > 0.0
                    && reached_n.is_finite()
                    && (reached_n - detail.limit_n).abs()
                        <= crate::common::newton::STATIC_NEWTON.tol * detail.limit_n;
                (event.step < step || event.step == step && !exact).then_some((event, detail))
            })
            .min_by_key(|(event, _)| event.step);
        let unconfirmed = self
            .shear_diagnostics
            .iter()
            .filter(|diagnostic| diagnostic.is_rc && diagnostic.step <= step)
            .min_by_key(|diagnostic| (diagnostic.step, diagnostic.at_i.is_none()));
        if let Some(diagnostic) =
            unconfirmed.filter(|d| reached.is_none_or(|(e, _)| d.step <= e.step))
        {
            return Some(ConfirmedResponseError::member(diagnostic.elem, format!(
                "RC線材せん断適用範囲外: 部材ID {} {} step {}（{}）。このstep以降は設計に採用できません",
                diagnostic.elem.0,
                diagnostic.location(),
                diagnostic.step,
                diagnostic.reason,
            )));
        }
        reached.map(|(event, detail)| {
            ConfirmedResponseError::member(
                event.elem,
                format!(
                "RC線材の終局せん断耐力Quに到達: 部材ID {} {}端 step {}。指定step {}は参考結果です",
                event.elem.0,
                if detail.at_i { "i" } else { "j" },
                event.step,
                step,
            ),
            )
        })
    }

    /// 終了目標で停止したときのQu評価step。先行する破壊など他の終了理由ではNone。
    /// 水平加力後の許容範囲内の確定点がない場合や記録が不整合の場合はエラー。
    pub fn target_qu_step(&self, model: &Model) -> Result<Option<u32>, String> {
        if self.termination != super::PushoverTermination::TargetReached {
            return Ok(None);
        }
        let invalid = || {
            "Qu未算定。終了目標と変形の確定履歴が不整合です。増分解析を再実行してください。"
                .to_string()
        };
        let target = self.target.filter(|t| t.is_enabled()).ok_or_else(invalid)?;
        let sign = self.wall_run.as_ref().ok_or_else(invalid)?.sign.factor();
        let heights = super::response::story_heights(model);
        if [target.max_disp, target.max_drift_angle]
            .into_iter()
            .flatten()
            .any(|v| !v.is_finite() || v <= 0.0)
            || self.steps.len() != self.capacity_curve.len()
            || heights.is_empty()
            || heights.iter().any(|h| !h.is_finite() || *h <= 0.0)
        {
            return Err(invalid());
        }
        let mut previous = None;
        for (i, (state, point)) in self.steps.iter().zip(&self.capacity_curve).enumerate() {
            if point.step as usize != i
                || !state.load_factor.is_finite()
                || state.load_factor < 0.0
                || (i > 0 && state.load_factor <= self.steps[i - 1].load_factor)
                || !point.roof_disp.is_finite()
                || point.roof_disp != state.top_disp
                || point.story_drift.len() != heights.len()
                || point.story_drift != state.story_drifts
                || point.story_drift.iter().any(|d| !d.is_finite())
            {
                return Err(invalid());
            }
            if state.load_factor == 0.0 {
                continue;
            }
            let roof = sign * point.roof_disp;
            let angle = super::response::max_story_drift_angle(&point.story_drift, &heights);
            if target.reached(roof, angle) {
                if i + 1 != self.steps.len() {
                    return Err(invalid());
                }
                if target.exceeded(roof, angle) {
                    return previous.map(Some).ok_or_else(|| format!(
                        "Qu未算定。初回の水平加力で終了目標を超えました（頂部変位 {:.6} mm、最大層間変形角 {:.8} rad）。地震荷重・基準分割数・終了目標を確認し、再設定してください。",
                        point.roof_disp, angle
                    ));
                }
                return Ok(Some(point.step));
            }
            previous = Some(point.step);
        }
        Err(invalid())
    }

    /// 設計採用の可否にかかわらず、終了目標による候補stepと直後の超過確定点を説明する。
    pub fn target_qu_selection(&self, model: &Model) -> Result<Option<(u32, String)>, String> {
        let Some(step) = self.target_qu_step(model)? else {
            return Ok(None);
        };
        let heights = super::response::story_heights(model);
        let describe = |p: &super::CapacityPoint| {
            format!(
                "step {} 頂部変位 {:.6} mm、最大層間変形角 {:.8} rad、ベースシア {:.3} kN",
                p.step,
                p.roof_disp,
                super::response::max_story_drift_angle(&p.story_drift, &heights),
                p.base_shear / 1000.0
            )
        };
        let selected = &self.capacity_curve[step as usize];
        let reason = match self.capacity_curve.get(step as usize + 1) {
            None => format!(
                "終了目標の許容差内（{}）。直後の超過確定点なし",
                describe(selected)
            ),
            Some(end) => format!(
                "終了目標を超える直前（{}）。直後の超過確定点（{}）",
                describe(selected),
                describe(end)
            ),
        };
        Ok(Some((step, reason)))
    }

    /// 入力識別を付与した解析結果から、終了目標による保有耐力比較用の確定点を作る。
    pub fn target_qu_evaluation(
        &self,
        model: &Model,
        direction: SeismicDir,
    ) -> Result<Option<EvaluationPoint>, String> {
        let Some((step, reason)) = self.target_qu_selection(model)? else {
            return Ok(None);
        };
        self.evaluation_point(EvaluationPurpose::HoldingCapacity, direction, step, reason)
            .map(Some)
    }

    /// 終了目標で決まるQu評価点と保存・指定したstepの一致を検査する。
    pub fn validate_target_qu_step(&self, model: &Model, step: u32) -> Result<(), String> {
        if let Some(expected) = self.target_qu_step(model)? {
            if expected != step {
                return Err(format!("許容変形量内の最後の水平加力点はstep {expected}です。step {step}はQuに使えません。"));
            }
        }
        Ok(())
    }

    /// 明示した採用点を作る。終了理由から法的な評価点を自動推定しない。
    pub fn evaluation_point(
        &self,
        purpose: EvaluationPurpose,
        direction: SeismicDir,
        step: u32,
        reason: String,
    ) -> Result<EvaluationPoint, String> {
        let run = self
            .wall_run
            .as_ref()
            .ok_or("解析runの入力識別情報がありません")?;
        let input = run
            .input_generation
            .as_ref()
            .ok_or("解析runの入力識別情報がありません")?;
        let point = EvaluationPoint {
            purpose,
            run_id: run.run_id.clone(),
            input_generation: input.clone(),
            direction,
            step,
            selection_reason: reason,
            member_capacities_n: vec![],
        };
        self.confirmed_response(&point, purpose)?;
        Ok(point)
    }
    pub fn confirmed_response(
        &self,
        point: &EvaluationPoint,
        purpose: EvaluationPurpose,
    ) -> Result<&ConfirmedStepResponse, ConfirmedResponseError> {
        if let Some(reason) = &self.steel_design_issue {
            return Err(ConfirmedResponseError::unresolved(reason.clone()));
        }
        let run = self.wall_run.as_ref().ok_or_else(|| {
            ConfirmedResponseError::unresolved(
                "confirmed_run_missing: 解析runの入力識別情報がありません",
            )
        })?;
        let point_mismatch = if point.purpose != purpose {
            Some("confirmed_purpose_mismatch")
        } else if point.selection_reason.trim().is_empty() {
            Some("confirmed_selection_reason_missing")
        } else if point.run_id != run.run_id {
            Some("confirmed_run_mismatch")
        } else if Some(&point.input_generation) != run.input_generation.as_ref() {
            Some("confirmed_generation_mismatch")
        } else {
            None
        };
        if let Some(cause) = point_mismatch {
            return Err(ConfirmedResponseError::unresolved(format!(
                "{cause}: 評価目的・run・入力世代・選定理由が不整合です"
            )));
        }
        let record = self.reference_response(point.direction, point.step)?;
        if let Some(reason) = self.member_design_error(point.step) {
            return Err(reason);
        }
        Ok(record)
    }

    /// 同一 run・入力世代・方向・確定 step の応答を参照する。欠落・重複・不整合なら理由を返す。
    /// 設計への採用可否は判定しない。保有耐力比較・Ds 判定には `confirmed_response` を用いる。
    pub fn reference_response(
        &self,
        direction: SeismicDir,
        step: u32,
    ) -> Result<&ConfirmedStepResponse, ConfirmedResponseError> {
        let run = self.wall_run.as_ref().ok_or_else(|| {
            ConfirmedResponseError::unresolved(
                "confirmed_run_missing: 解析runの入力識別情報がありません",
            )
        })?;
        if run.run_id.trim().is_empty() || run.input_generation.is_none() {
            return Err(ConfirmedResponseError::unresolved(
                "confirmed_generation_mismatch: run・入力世代を確認できません",
            ));
        }
        let mut records = self
            .confirmed_history
            .as_ref()
            .ok_or_else(|| ConfirmedResponseError::unresolved("confirmed_history_missing: 線材・層切断面の確定履歴がありません。再解析してください"))?
            .iter()
            .filter(|r| r.step == step);
        let record = records.next().ok_or_else(|| {
            ConfirmedResponseError::unresolved(
                "confirmed_step_missing: 採用stepの確定履歴がありません",
            )
        })?;
        let record_mismatch = if records.next().is_some() {
            Some("confirmed_step_duplicate")
        } else if record.run_id != run.run_id {
            Some("confirmed_run_mismatch")
        } else if record.input_generation != run.input_generation {
            Some("confirmed_generation_mismatch")
        } else if record.direction != direction || record.sign != run.sign {
            Some("confirmed_direction_mismatch")
        } else if self
            .capacity_curve
            .iter()
            .filter(|p| p.step == step)
            .count()
            != 1
            || step as usize >= self.steps.len()
        {
            Some("confirmed_step_mismatch")
        } else {
            None
        };
        if let Some(cause) = record_mismatch {
            return Err(ConfirmedResponseError::unresolved(format!(
                "{cause}: 確定履歴のrun・入力世代・方向・stepが不整合です"
            )));
        }
        let mut seen = std::collections::HashSet::new();
        if let Some(member) = record.members.iter().find(|r| {
            [
                r.m_strong,
                r.m_weak,
                r.shear_strong,
                r.shear_weak,
                r.axial,
                r.rp,
                r.horizontal_force,
            ]
            .iter()
            .any(|v| !v.is_finite())
        }) {
            return Err(ConfirmedResponseError::member(
                member.elem,
                "confirmed_member_nonfinite: 確定部材応答が非有限です",
            ));
        }
        if let Some(member) = record.members.iter().find(|r| !seen.insert(r.elem)) {
            return Err(ConfirmedResponseError::member(
                member.elem,
                "confirmed_member_duplicate: 確定部材応答が重複しています",
            ));
        }
        Ok(record)
    }
    pub fn mechanism_at(
        &self,
        point: &EvaluationPoint,
        model: &Model,
    ) -> Result<super::MechanismType, String> {
        let state = self.confirmed_response(point, EvaluationPurpose::Ds)?;
        Ok(super::mechanism::mechanism_at_step(
            &self.hinges,
            model,
            point.direction,
            state,
        ))
    }
    pub fn evaluate_stories(
        &self,
        point: &EvaluationPoint,
        purpose: EvaluationPurpose,
    ) -> Result<Vec<StoryForceEvaluation>, String> {
        self.confirmed_story_cuts(point, purpose)?
            .iter()
            .map(|cut| {
                cut.evaluate()
                    .map_err(|reason| story_evaluation_diagnostic(point, &reason))
            })
            .collect()
    }

    /// 全層の切断面力の釣合いを確認し、指定した 0 始まりの層番号順に Qu・βu を返す。
    /// βu の適用条件は指定層で確認する。層番号の重複・範囲外は Err。
    pub fn evaluate_stories_in_layers(
        &self,
        point: &EvaluationPoint,
        purpose: EvaluationPurpose,
        layers: &[usize],
    ) -> Result<Vec<StoryForceEvaluation>, String> {
        let results = self.evaluate_stories_by_layer(point, purpose)?;
        let mut selected = std::collections::HashSet::new();
        layers
            .iter()
            .map(|&layer| {
                if !selected.insert(layer) {
                    return Err(format!("指定層番号 {layer} が重複しています"));
                }
                results
                    .get(layer)
                    .ok_or_else(|| format!("指定層番号 {layer} が範囲外です"))?
                    .clone()
            })
            .collect()
    }

    /// 全層の確定状態・釣合いが成立した場合に限り、下階から順に層力とβuを返す。
    /// βuを評価できない場合は該当層の結果だけをエラーとする。
    pub fn evaluate_stories_by_layer(
        &self,
        point: &EvaluationPoint,
        purpose: EvaluationPurpose,
    ) -> Result<Vec<Result<StoryForceEvaluation, String>>, String> {
        let cuts = self.confirmed_story_cuts(point, purpose)?;
        if self
            .capacity_curve
            .iter()
            .find(|state| state.step == point.step)
            .is_none_or(|state| state.story_shear.len() != cuts.len())
        {
            return Err("採用 step の層数と層切断面の記録件数が一致しません".into());
        }
        cuts.iter()
            .map(|cut| {
                let balanced = cut
                    .check_balance()
                    .map_err(|reason| story_evaluation_diagnostic(point, &reason))?;
                Ok(balanced
                    .evaluate()
                    .map_err(|reason| story_evaluation_diagnostic(point, &reason)))
            })
            .collect()
    }

    fn confirmed_story_cuts(
        &self,
        point: &EvaluationPoint,
        purpose: EvaluationPurpose,
    ) -> Result<&[StoryCut], String> {
        let cuts = &self.confirmed_response(point, purpose)?.cuts;
        if cuts.is_empty() {
            return Err("層切断面の確定履歴がありません".into());
        }
        if cuts.iter().enumerate().any(|(i, cut)| cut.layer != i) {
            return Err("層切断面の順序・層識別が不整合です".into());
        }
        Ok(cuts)
    }
}

fn story_evaluation_diagnostic(point: &EvaluationPoint, reason: &str) -> String {
    format!(
        "purpose={:?} run={} direction={:?} step={} reason={}: {reason}",
        point.purpose, point.run_id, point.direction, point.step, point.selection_reason
    )
}

#[cfg(test)]
pub(super) fn record_cuts(
    model: &Model,
    dofmap: &sepika_core::dof::DofMap,
    behaviors: &[Box<dyn ElementBehavior>],
    dir: SeismicDir,
) -> Vec<StoryCut> {
    let responses = super::geom::member_recording_responses(model, behaviors).unwrap();
    let empty = sepika_core::model::LoadCase {
        origin: Default::default(),
        id: sepika_core::ids::LoadCaseId(0),
        name: String::new(),
        nodal: vec![],
        member: vec![],
        kind: Default::default(),
    };
    let physical = super::physical_response::PhysicalStep::recover(
        model,
        dofmap,
        super::physical_response::fixed_dofs(model, dofmap),
        behaviors,
        &responses,
        &vec![0.; dofmap.n_active()],
        empty.clone(),
        empty,
    )
    .unwrap();
    record_cuts_with_responses(model, dofmap, behaviors, dir, &responses, &physical)
}

pub(super) fn record_cuts_with_responses(
    model: &Model,
    dofmap: &sepika_core::dof::DofMap,
    behaviors: &[Box<dyn ElementBehavior>],
    dir: SeismicDir,
    responses: &[Option<sepika_element::behavior::LoadedFrameResponse>],
    physical: &super::physical_response::PhysicalStep,
) -> Vec<StoryCut> {
    let d = dir.horizontal_index();
    let ctx = Ctx { model };
    let index = sepika_core::model::WallSideColumnIndex::build(model);
    model
        .layers()
        .iter()
        .map(|layer| {
            let z = (layer.bottom_sl_mm + layer.top_sl_mm) * 0.5;
            let mut cut = StoryCut {
                layer: layer.index,
                elevation_mm: z,
                forces: vec![],
                external_n: f64::NAN,
                reference_n: f64::NAN,
                support_n: 0.0,
                tolerance_n: f64::NAN,
                unavailable: None,
            };
            for (i, elem) in model.elements.iter().enumerate() {
                // パネルの柱節点参照は軸力追従用であり、独立した層水平力を伝達しない。
                if matches!(elem.kind, ElementKind::PanelZone) {
                    continue;
                }
                let nodes: Option<Vec<_>> = elem
                    .nodes
                    .iter()
                    .map(|n| model.nodes.get(n.index()))
                    .collect();
                let Some(nodes) = nodes else {
                    cut.unavailable = Some("切断要素の節点参照が欠落しています".into());
                    continue;
                };
                let actual_ends = match model.primary_frame_axis_ends(elem) {
                    Ok(ends) => ends,
                    Err(reason) => {
                        cut.unavailable = Some(reason);
                        continue;
                    }
                };
                let crosses = if let Some(ends) = actual_ends {
                    let heights = [nodes[0].coord[2], ends[0][2], ends[1][2], nodes[1].coord[2]];
                    heights.iter().any(|height| *height > z)
                        && heights.iter().any(|height| *height <= z)
                } else {
                    nodes.iter().any(|n| n.coord[2] > z) && nodes.iter().any(|n| n.coord[2] < z)
                };
                if !crosses {
                    continue;
                }
                let Some(b) = behaviors.get(i) else {
                    cut.unavailable = Some("切断要素の確定内力が欠落しています".into());
                    continue;
                };
                let f = b.internal_force(&ctx);
                let global_dofs = b.global_dofs(dofmap);
                if f.data.len() != global_dofs.len() || f.data.iter().any(|v| !v.is_finite()) {
                    cut.unavailable = Some(format!(
                        "切断要素 {:?}の確定内力が不正です（{}成分、{}節点）",
                        elem.id,
                        f.data.len(),
                        nodes.len()
                    ));
                    continue;
                }
                let side_column = match index.replacement_bindings(elem.id) {
                    Ok(bindings) => bindings.iter().any(|binding| {
                        model
                            .element(binding.wall)
                            .and_then(|wall| sepika_core::model::wall_element_geometry(wall, model))
                            .is_some_and(|g| wall_cut_group(g.ex_bottom[d]) == ForceGroup::Wall)
                    }),
                    Err(issues) => {
                        cut.unavailable = Some(
                            issues
                                .iter()
                                .map(|issue| {
                                    sepika_element::factory::wall_side_column_issue_message(
                                        issue,
                                        Some(sepika_core::model::AnalysisKind::Incremental),
                                    )
                                })
                                .collect::<Vec<_>>()
                                .join("; "),
                        );
                        continue;
                    }
                };
                let group = if side_column {
                    ForceGroup::Wall
                } else if matches!(elem.kind, ElementKind::Wall) {
                    sepika_core::model::wall_element_geometry(elem, model)
                        .map_or(ForceGroup::Frame, |g| wall_cut_group(g.ex_bottom[d]))
                } else if matches!(elem.kind, ElementKind::Brace) {
                    ForceGroup::Brace
                } else {
                    ForceGroup::Frame
                };
                let response = responses[i].as_ref();
                let force_n = if let Some(response) = response.filter(|_| actual_ends.is_none()) {
                    let pi = nodes[0].coord;
                    let pj = nodes[1].coord;
                    let xi = (z - pi[2]) / (pj[2] - pi[2]);
                    let section = match response.section.at(xi) {
                        Ok(section) => section,
                        Err(reason) => {
                            cut.unavailable = Some(reason);
                            continue;
                        }
                    };
                    let frame = sepika_element::transform::LocalFrame::from_nodes(
                        pi,
                        pj,
                        elem.local_axis.ref_vector,
                    )
                    .unwrap_or_else(|reason| panic!("部材 ID {} の局所座標: {reason}", elem.id.0));
                    (pj[2] - pi[2]).signum()
                        * (section[0] * frame.rot[0][d]
                            - section[1] * frame.rot[1][d]
                            - section[2] * frame.rot[2][d])
                } else {
                    // 偏心接続腕だけを横切る断面もあるため、単一の材軸交点の断面力では合力を回復できない。
                    let end_force = physical.element_nodal[i]
                        .iter()
                        .filter(|(node, _)| model.nodes[*node].coord[2] > z)
                        .map(|(_, force)| force[d])
                        .sum::<f64>();
                    let source = sepika_core::model::LoadCase {
                        origin: Default::default(),
                        id: physical.source.id,
                        name: String::new(),
                        nodal: vec![],
                        member: physical
                            .source
                            .member
                            .iter()
                            .filter(|load| load.elem == elem.id)
                            .cloned()
                            .collect(),
                        kind: Default::default(),
                    };
                    match super::physical_response::load_above(model, &source, z, d) {
                        Ok(applied) => end_force + applied,
                        Err(reason) => {
                            cut.unavailable = Some(reason);
                            continue;
                        }
                    }
                };
                cut.forces.push(CutForce {
                    elem: elem.id,
                    group,
                    force_n,
                });
            }
            cut
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::super::{CapacityPoint, PushoverStep};
    use super::*;
    fn cut(layer: usize, qu: f64, wall: f64) -> StoryCut {
        StoryCut {
            layer,
            elevation_mm: 1500.0 + 3000.0 * layer as f64,
            forces: vec![
                CutForce {
                    elem: ElemId(0),
                    group: ForceGroup::Wall,
                    force_n: wall,
                },
                CutForce {
                    elem: ElemId(1),
                    group: ForceGroup::Frame,
                    force_n: qu - wall,
                },
            ],
            external_n: qu,
            reference_n: qu,
            support_n: 0.0,
            tolerance_n: 1e-6,
            unavailable: None,
        }
    }
    fn result(run_id: &str, dir: SeismicDir, cuts: Vec<Vec<StoryCut>>) -> PushoverResult {
        let run = super::super::wall_response::WallRunIdentity {
            gravity_terms: Vec::new(),
            gravity_applied: false,
            gravity_bending_omitted: false,
            sign: PushoverSign::Positive,
            run_id: run_id.into(),
            input_generation: Some(vec![42]),
            input_unavailable: None,
        };
        let mut po = PushoverResult {
            target: None,
            wall_capacities: Vec::new(),
            rc_wall_shear_method: sepika_core::model::RcWallShearMethod::default(),
            steps: vec![],
            wall_history: None,
            wall_run: Some(run),
            confirmed_history: Some(vec![]),
            ds_evaluation: None,
            capacity_evaluation: None,
            capacity_curve: vec![],
            hinges: vec![],
            shear_yields: vec![],
            shear_diagnostics: vec![],
            steel_design_issue: None,
            steel_limit_checks: vec![],
            mechanism: super::super::MechanismType::Overall,
            qu: 0.0,
            member_response: vec![],
            member_history: vec![],
            fiber_states: vec![],
            termination: Default::default(),
            rc_wall_shear: None,
        };
        for (step, cuts) in cuts.into_iter().enumerate() {
            let shear: Vec<_> = cuts.iter().map(|c| c.external_n).collect();
            po.capacity_curve.push(CapacityPoint {
                step: step as u32,
                roof_disp: step as f64,
                base_shear: shear[0],
                story_shear: shear,
                story_drift: vec![1.0; cuts.len()],
            });
            po.steps.push(PushoverStep {
                floor_disp: Vec::new(),
                load_factor: 1.0,
                top_disp: step as f64,
                base_shear: 0.0,
                story_drifts: vec![1.0; cuts.len()],
            });
            po.confirmed_history
                .as_mut()
                .unwrap()
                .push(ConfirmedStepResponse {
                    run_id: run_id.into(),
                    input_generation: Some(vec![42]),
                    direction: dir,
                    sign: PushoverSign::Positive,
                    step: step as u32,
                    members: vec![],
                    steel_fibers: vec![],
                    rc_column_force_profiles: vec![],
                    rc_wall_faces: None,
                    cuts,
                });
        }
        po
    }
    fn point(
        po: &PushoverResult,
        purpose: EvaluationPurpose,
        dir: SeismicDir,
        step: u32,
    ) -> EvaluationPoint {
        po.evaluation_point(purpose, dir, step, "独立指定".into())
            .unwrap()
    }

    #[test]
    fn absolute_story_curve_keeps_step_order_and_zero_fills_missing_components() {
        let mut po = result("A", SeismicDir::X, vec![vec![cut(0, 150.0, 90.0)]; 2]);
        po.capacity_curve[0].story_drift[0] = -3.5;
        po.capacity_curve[0].story_shear[0] = -125.0;
        po.capacity_curve[1].story_drift.clear();
        assert_eq!(
            po.absolute_story_curve(0).collect::<Vec<_>>(),
            [[3.5, 125.0], [0.0, 150.0]]
        );
        assert_eq!(po.absolute_story_curve(1).next(), Some([0.0, 0.0]));
    }

    #[test]
    fn rc_shear_reference_steps_cannot_be_adopted_for_design() {
        use super::super::{MemberShearYield, ShearYieldEvent};

        let mut po = result("A", SeismicDir::X, vec![vec![cut(0, 150.0, 90.0)]; 3]);
        let purposes = [EvaluationPurpose::HoldingCapacity, EvaluationPurpose::Ds];
        let points =
            purposes.map(|purpose| [0, 1, 2].map(|step| point(&po, purpose, SeismicDir::X, step)));
        for (is_rc, exactly_at_limit, shear_n, expected) in [
            (true, true, 120.0, [true, true, false]),
            (true, false, 120.1, [true, false, false]),
            (true, true, 120.1, [true, false, false]),
            (false, false, 120.1, [true, true, true]),
        ] {
            po.shear_yields = vec![ShearYieldEvent {
                step: 1,
                elem: ElemId(7),
                detail: Some(MemberShearYield {
                    at_i: false,
                    is_rc,
                    shear_n: [shear_n, 0.0],
                    limit_n: 120.0,
                    governing_axis: Some(0),
                    exactly_at_limit,
                }),
            }];
            for (purpose, points) in purposes.iter().zip(&points) {
                for (point, accepted) in points.iter().zip(expected) {
                    let evaluation = po.evaluate_stories(point, *purpose);
                    assert_eq!(evaluation.is_ok(), accepted);
                    if let Err(reason) = evaluation {
                        assert!(reason.contains("部材ID 7 j端 step 1"));
                    }
                }
            }
            assert_eq!(po.capacity_curve.len(), 3);
        }
    }

    #[test]
    fn exploratory_steel_run_keeps_capacity_curve_without_accepting_design_points() {
        let mut po = result("A", SeismicDir::X, vec![vec![cut(0, 150.0, 90.0)]]);
        let purposes = [EvaluationPurpose::HoldingCapacity, EvaluationPurpose::Ds];
        let points = purposes.map(|purpose| point(&po, purpose, SeismicDir::X, 0));
        po.steel_design_issue = Some("部材 ID 0 の鋼材「試験材」: 対応リスト外".into());
        for (purpose, point) in purposes.into_iter().zip(&points) {
            assert!(po
                .confirmed_response(point, purpose)
                .unwrap_err()
                .reason
                .contains("試験材"));
        }
        assert_eq!(po.capacity_curve[0].base_shear, 150.0);
    }

    #[test]
    fn rc_shear_applicability_diagnostic_preserves_preceding_design_step() {
        use super::super::MemberShearDiagnostic;

        let mut po = result("A", SeismicDir::X, vec![vec![cut(0, 150.0, 90.0)]; 3]);
        po.shear_diagnostics.push(MemberShearDiagnostic {
            step: 1,
            elem: ElemId(4),
            at_i: Some(true),
            is_rc: true,
            reason: "柱の軸力が引張域です".into(),
        });
        let purpose = EvaluationPurpose::HoldingCapacity;
        assert_eq!(point(&po, purpose, SeismicDir::X, 0).step, 0);
        for step in [1, 2] {
            let error = po
                .evaluation_point(purpose, SeismicDir::X, step, "利用者指定".into())
                .unwrap_err();
            assert!(error.contains("せん断適用範囲外"));
            assert!(error.contains("部材ID 4 i端 step 1"));
            assert!(error.contains("引張域"));
        }
    }

    #[test]
    fn 二層外力100と50壁90と30は同時点で両層06() {
        let po = result(
            "A",
            SeismicDir::X,
            vec![vec![
                cut(0, 150_000.0, 90_000.0),
                cut(1, 50_000.0, 30_000.0),
            ]],
        );
        let values = po
            .evaluate_stories(
                &point(&po, EvaluationPurpose::Ds, SeismicDir::X, 0),
                EvaluationPurpose::Ds,
            )
            .unwrap();
        assert_eq!(
            values.iter().map(|v| v.qu_n).collect::<Vec<_>>(),
            [150_000.0, 50_000.0]
        );
        assert_eq!(
            values.iter().map(|v| v.beta_u).collect::<Vec<_>>(),
            [0.6, 0.6]
        );
    }

    #[test]
    fn 指定層の評価は別層の未定義または範囲外の負担率に依存しない() {
        let purpose = EvaluationPurpose::HoldingCapacity;
        for (qu, wall, reason) in [(0.0, 0.0, "分母"), (100.0, 110.0, "範囲外")] {
            let po = result(
                "A",
                SeismicDir::X,
                vec![vec![
                    cut(0, qu, wall),
                    cut(1, 150.0, 90.0),
                    cut(2, 50.0, 20.0),
                ]],
            );
            let point = point(&po, purpose, SeismicDir::X, 0);
            let selected = po
                .evaluate_stories_in_layers(&point, purpose, &[2, 1])
                .unwrap();
            assert_eq!(
                selected
                    .iter()
                    .map(|s| (s.layer, s.qu_n, s.beta_u))
                    .collect::<Vec<_>>(),
                [(2, 50.0, 0.4), (1, 150.0, 0.6)]
            );
            let confirmed = po.confirmed_response(&point, purpose).unwrap();
            assert_eq!(confirmed.cuts[0].external_n, qu);
            assert_eq!(confirmed.cuts[0].forces[0].force_n, wall);
            assert!(po
                .evaluate_stories(&point, purpose)
                .unwrap_err()
                .contains(reason));
            assert!(po
                .evaluate_stories_in_layers(&point, purpose, &[1, 0])
                .unwrap_err()
                .contains(reason));
            assert!(po
                .evaluate_stories_in_layers(&point, purpose, &[1, 1])
                .unwrap_err()
                .contains("重複"));
            assert!(po
                .evaluate_stories_in_layers(&point, purpose, &[3])
                .unwrap_err()
                .contains("範囲外"));
        }
    }

    #[test]
    fn 指定層の評価は別層でも切断力と確定履歴に不備があれば保留する() {
        let purpose = EvaluationPurpose::Ds;
        let balanced = cut(0, 0.0, 0.0);
        let mut imbalance = balanced.clone();
        imbalance.external_n = 1.0;
        let mut nonfinite = balanced.clone();
        nonfinite.forces[0].force_n = f64::NAN;
        let mut duplicate = balanced.clone();
        duplicate.forces.push(duplicate.forces[0].clone());
        let mut mismatched = balanced;
        mismatched.layer = 1;
        for (basement, diagnostic) in [
            (imbalance, "釣合い"),
            (nonfinite, "有限な確定内力"),
            (duplicate, "重複"),
            (mismatched, "層識別"),
        ] {
            let po = result("A", SeismicDir::X, vec![vec![basement, cut(1, 50.0, 20.0)]]);
            let point = point(&po, purpose, SeismicDir::X, 0);
            let error = po
                .evaluate_stories_in_layers(&point, purpose, &[1])
                .unwrap_err();
            assert!(error.contains(diagnostic), "{error}");
        }
        let mut po = result(
            "A",
            SeismicDir::X,
            vec![vec![cut(0, 50.0, 20.0), cut(1, 20.0, 5.0)]],
        );
        let point = point(&po, purpose, SeismicDir::X, 0);
        po.confirmed_history.as_mut().unwrap()[0].cuts.pop();
        let error = po
            .evaluate_stories_in_layers(&point, purpose, &[0])
            .unwrap_err();
        assert!(error.contains("記録件数"), "{error}");
    }

    #[test]
    fn 層ピークが異なっても明示stepの150対90と120対84を混合しない() {
        let po = result(
            "A",
            SeismicDir::X,
            vec![
                vec![cut(0, 150.0, 90.0), cut(1, 50.0, 30.0)],
                vec![cut(0, 120.0, 84.0), cut(1, 80.0, 56.0)],
            ],
        );
        let a = po
            .evaluate_stories(
                &point(&po, EvaluationPurpose::Ds, SeismicDir::X, 0),
                EvaluationPurpose::Ds,
            )
            .unwrap();
        let b = po
            .evaluate_stories(
                &point(&po, EvaluationPurpose::HoldingCapacity, SeismicDir::X, 1),
                EvaluationPurpose::HoldingCapacity,
            )
            .unwrap();
        assert_eq!([a[0].beta_u, b[0].beta_u], [0.6, 0.7]);
        assert_eq!([a[1].qu_n, b[1].qu_n], [50.0, 80.0]);
        assert_ne!(b[0].beta_u, 0.56);
    }
    #[test]
    fn 同stepでも異目的run世代方向の混合は拒否する() {
        let po = result("A", SeismicDir::X, vec![vec![cut(0, 150.0, 90.0)]]);
        let other = result("B", SeismicDir::X, vec![vec![cut(0, 120.0, 84.0)]]);
        let p = point(&po, EvaluationPurpose::Ds, SeismicDir::X, 0);
        assert_eq!(
            other
                .evaluate_stories(
                    &point(&other, EvaluationPurpose::Ds, SeismicDir::X, 0),
                    EvaluationPurpose::Ds
                )
                .unwrap()[0]
                .beta_u,
            0.7
        );
        assert!(other.evaluate_stories(&p, EvaluationPurpose::Ds).is_err());
        for kind in 0..6 {
            let mut invalid = p.clone();
            match kind {
                0 => invalid.purpose = EvaluationPurpose::HoldingCapacity,
                1 => invalid.run_id = "B".into(),
                2 => invalid.input_generation = vec![43],
                3 => invalid.direction = SeismicDir::Y,
                4 => invalid.step = 1,
                _ => invalid.selection_reason.clear(),
            }
            let error = po
                .evaluate_stories(&invalid, EvaluationPurpose::Ds)
                .unwrap_err();
            let cause = [
                "confirmed_purpose_mismatch:",
                "confirmed_run_mismatch:",
                "confirmed_generation_mismatch:",
                "confirmed_direction_mismatch:",
                "confirmed_step_missing:",
                "confirmed_selection_reason_missing:",
            ][kind];
            assert!(error.starts_with(cause), "case {kind}: {error}");
            assert!(error.contains("member=unresolved"), "{error}");
        }
        for kind in 0..5 {
            let mut invalid = po.clone();
            let history = invalid.confirmed_history.as_mut().unwrap();
            match kind {
                0 => history[0].run_id = "B".into(),
                1 => history[0].input_generation = Some(vec![43]),
                2 => history[0].direction = SeismicDir::Y,
                3 => history.push(history[0].clone()),
                _ => history.clear(),
            }
            let error = invalid
                .evaluate_stories(&p, EvaluationPurpose::Ds)
                .unwrap_err();
            let cause = [
                "confirmed_run_mismatch:",
                "confirmed_generation_mismatch:",
                "confirmed_direction_mismatch:",
                "confirmed_step_duplicate:",
                "confirmed_step_missing:",
            ][kind];
            assert!(error.starts_with(cause), "case {kind}: {error}");
        }
        let mut invalid = po.clone();
        invalid.confirmed_history = None;
        assert!(invalid
            .evaluate_stories(&p, EvaluationPurpose::Ds)
            .unwrap_err()
            .contains("確定履歴がありません"));
    }
    #[test]
    fn unverified_steel_interaction_prevents_adoption_from_its_first_confirmed_step() {
        use crate::nonlinear::pushover::{SteelLimitCheck, SteelLimitKind, SteelLimitRecord};

        let mut po = result("A", SeismicDir::X, vec![vec![cut(0, 150.0, 90.0)]; 3]);
        let purpose = EvaluationPurpose::HoldingCapacity;
        let [before, first, after] = [0, 1, 2].map(|step| point(&po, purpose, SeismicDir::X, step));
        let unsupported = SteelLimitCheck {
            at_i: None,
            member: ElemId(7),
            interval_mm: None,
            kind: SteelLimitKind::ShearWithBending,
            ratio: None,
            detail: "二方向せん断を伴う曲げ耐力は未算定です".into(),
            stop_at_capacity: false,
            ends: [false; 2],
        };
        po.steel_limit_checks = vec![
            SteelLimitRecord {
                step: 0,
                prevents_adoption: false,
                check: SteelLimitCheck {
                    kind: SteelLimitKind::ShearGuidelineRatio,
                    ratio: Some(1.1),
                    detail: "曲げ耐力の低減係数 0.8".into(),
                    ..unsupported.clone()
                },
            },
            SteelLimitRecord {
                step: 1,
                prevents_adoption: true,
                check: unsupported,
            },
        ];
        assert!(po.confirmed_response(&before, purpose).is_ok());
        for step in [first, after] {
            let error = po.confirmed_response(&step, purpose).unwrap_err();
            assert_eq!(error.member, Some(ElemId(7)));
            assert!(error.reason.contains("部材ID 7 step 1"), "{error:?}");
        }
    }

    #[test]
    fn 非有限と重複の確定応答は該当する部材を識別する() {
        let mut po = result("A", SeismicDir::X, vec![vec![cut(0, 150.0, 90.0)]]);
        let p = point(&po, EvaluationPurpose::Ds, SeismicDir::X, 0);
        let member = |id| PushoverMemberResponse {
            elem: ElemId(id),
            axial: 0.0,
            m_strong: 0.0,
            m_weak: 0.0,
            shear_strong: 0.0,
            shear_weak: 0.0,
            rp: 0.0,
            horizontal_force: 0.0,
            wall_shear_signed: None,
            member_section_forces: None,
            rc_ultimate_shear: None,
            rc_beam_ultimate_shear: None,
            rc_column_actions: None,
            rc_column_table_compression_n: None,
            rc_column_table_shear_n: None,
            rc_column_force_issue: None,
        };
        let mut invalid = member(17);
        invalid.axial = f64::NAN;
        po.confirmed_history.as_mut().unwrap()[0].members = vec![member(3), invalid];
        let error = po
            .confirmed_response(&p, EvaluationPurpose::Ds)
            .unwrap_err();
        assert_eq!(error.member, Some(ElemId(17)));
        assert!(
            error.reason.starts_with("confirmed_member_nonfinite:"),
            "{error:?}"
        );
        assert!(error.reason.contains("確定部材応答が非有限です"));
        po.confirmed_history.as_mut().unwrap()[0].members = vec![member(3), member(17), member(17)];
        let error = po
            .confirmed_response(&p, EvaluationPurpose::Ds)
            .unwrap_err();
        assert_eq!(error.member, Some(ElemId(17)));
        assert!(
            error.reason.starts_with("confirmed_member_duplicate:"),
            "{error:?}"
        );
    }
    #[test]
    fn 方向反転xyは符号を保持し比率を変えない() {
        for dir in [SeismicDir::X, SeismicDir::Y] {
            for sign in [1.0, -1.0] {
                let po = result("A", dir, vec![vec![cut(0, sign * 150.0, sign * 90.0)]]);
                let v = po
                    .evaluate_stories(
                        &point(&po, EvaluationPurpose::Ds, dir, 0),
                        EvaluationPurpose::Ds,
                    )
                    .unwrap();
                assert_eq!(v[0].qu_n, sign * 150.0);
                assert_eq!(v[0].wall_n, sign * 90.0);
                assert_eq!(v[0].beta_u, 0.6);
            }
        }
    }
    #[test]
    fn ゼロ負寄与範囲外重複不釣合い欠損は補正せず拒否する() {
        for (qu, wall, reason) in [
            (0.0, 0.0, "分母"),
            (150.0, -10.0, "βu"),
            (150.0, 160.0, "βu"),
        ] {
            assert!(cut(0, qu, wall).evaluate().unwrap_err().contains(reason));
        }
        let mut c = cut(0, 150.0, 90.0);
        c.forces.push(c.forces[0].clone());
        assert!(c.evaluate().unwrap_err().contains("重複"));
        let mut c = cut(0, 150.0, 90.0);
        c.external_n = 120.0;
        assert!(c.evaluate().unwrap_err().contains("釣合い"));
        let mut c = cut(0, 150.0, 90.0);
        c.forces[0].force_n = f64::NAN;
        assert!(c.evaluate().is_err());
        let mut c = cut(0, 150.0, 90.0);
        c.unavailable = Some("欠損".into());
        assert!(c.evaluate().unwrap_err().contains("欠損"));
    }
    struct Prescribed {
        nodes: Vec<sepika_core::ids::NodeId>,
        forces: Vec<f64>,
    }
    impl ElementBehavior for Prescribed {
        fn n_dof(&self) -> usize {
            self.forces.len()
        }
        fn global_dofs(&self, map: &sepika_core::dof::DofMap) -> smallvec::SmallVec<[usize; 24]> {
            sepika_element::behavior::node_global_dofs(&self.nodes, map)
        }
        fn tangent_stiffness(&self, _: &Ctx) -> sepika_element::behavior::LocalMat {
            sepika_element::behavior::LocalMat::zeros(self.forces.len())
        }
        fn internal_force(&self, _: &Ctx) -> sepika_element::behavior::LocalVec {
            sepika_element::behavior::LocalVec {
                data: self.forces.iter().copied().collect(),
            }
        }
        fn mass_matrix(
            &self,
            _: sepika_element::behavior::MassOption,
        ) -> sepika_element::behavior::LocalMat {
            sepika_element::behavior::LocalMat::zeros(self.forces.len())
        }
    }
    #[test]
    fn 確定記録は独立外力100と50を上層累積し支持ばねを外部作用として含める() {
        for brace in [false, true] {
            for offsets in [
                [[0.0; 3]; 2],
                [[100.0, 0.0, 2000.0], [-100.0, 0.0, -2000.0]],
            ] {
                for support_n in [0.0, 20.0] {
                    let mut m = super::super::tests::two_story_model();
                    if offsets != [[0.0; 3]; 2] {
                        m.sections[0].frame_use = Some(sepika_core::model::FrameSectionUse::Column);
                    }
                    if brace {
                        m.sections[0].frame_use = Some(sepika_core::model::FrameSectionUse::Brace);
                    }
                    for element in &mut m.elements {
                        if brace {
                            element.kind = ElementKind::Brace;
                        }
                        element.end_offsets_mm = offsets;
                    }
                    m.nodes[1].support_spring = Some([10.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
                    let map = sepika_core::dof::DofMap::build(&m);
                    let mut disp = vec![0.0; map.n_active()];
                    disp[map.active(6).unwrap() as usize] = support_n / 10.0;
                    let behaviors: Vec<Box<dyn ElementBehavior>> = m
                        .elements
                        .iter()
                        .zip([150_000.0 - support_n, 50_000.0])
                        .map(|(e, q)| {
                            let mut forces = vec![0.0; 12];
                            forces[0] = -q;
                            forces[6] = q;
                            Box::new(Prescribed {
                                nodes: e.nodes.to_vec(),
                                forces,
                            }) as Box<dyn ElementBehavior>
                        })
                        .collect();
                    let heights = [3000.0, 3000.0];
                    let mut recorder = super::super::step_record::StepRecorder::new(
                        &m,
                        &map,
                        SeismicDir::X,
                        &heights,
                        Default::default(),
                        crate::nonlinear::pushover::shear_yield::build_shear_yield_thresholds(&m),
                        super::super::loads::PhysicalPushoverLoads::empty(),
                    );
                    recorder.reference_external = vec![0.0; map.n_active()];
                    recorder.reference_external[map.active(6).unwrap() as usize] = 100_000.0;
                    recorder.reference_external[map.active(12).unwrap() as usize] = 50_000.0;
                    recorder.constant_external = vec![0.0; map.n_active()];
                    recorder.physical_loads.reference.nodal =
                        [(m.nodes[1].id, 100_000.), (m.nodes[2].id, 50_000.)]
                            .into_iter()
                            .map(|(node, force)| {
                                sepika_core::model::NodalLoad::manual(
                                    node,
                                    [force, 0., 0., 0., 0., 0.],
                                )
                            })
                            .collect();
                    recorder.record(1.0, &m, &map, &behaviors, &disp).unwrap();
                    let recorded = recorder.finish();
                    let cuts = &recorded.confirmed_history[0].cuts;
                    assert_eq!(cuts[0].reference_n, 150_000.0);
                    assert_eq!(cuts[1].reference_n, 50_000.0);
                    assert_eq!(cuts[0].support_n, support_n);
                    assert_eq!(cuts[0].evaluate().unwrap().qu_n, 150_000.0 - support_n);
                    assert_eq!(cuts[1].evaluate().unwrap().qu_n, 50_000.0);
                    assert_eq!(cuts[0].evaluate().unwrap().residual_n, 0.0);
                }
            }
        }
    }
    #[test]
    fn 開口を持つ隣接壁の共有側柱を壁系へ一度だけ計上する() {
        use sepika_core::ids::{NodeId, SectionId};
        use sepika_core::model::{FrameSectionUse, Section};
        use sepika_core::section_shape::{BeamStirrup, RcBeamRebar, RebarSize, SectionShape};

        let mut m = super::super::tests::wall_story_model_with(4000.0, 100_000.0);
        m.sections[1].frame_use = Some(FrameSectionUse::Column);
        m.elements.retain(|e| [0, 3, 4].contains(&e.id.0));
        for n in &mut m.nodes {
            n.restraint = sepika_core::dof::Dof6Mask::FREE;
            n.story = m
                .stories
                .iter()
                .find(|story| story.sl_mm() == Some(n.coord[2]))
                .map(|story| story.id);
        }
        for (source, id, x) in [(1, 4, 8000.0), (2, 5, 8000.0), (0, 6, 0.0), (3, 7, 0.0)] {
            let mut n = m.nodes[source].clone();
            n.id = NodeId(id);
            n.coord[0] = x;
            m.nodes.push(n);
        }
        let mut wall = m.elements[0].clone();
        wall.id = ElemId(5);
        wall.nodes = smallvec::smallvec![NodeId(1), NodeId(4), NodeId(5), NodeId(2)];
        m.elements.push(wall);
        let mut column = m.elements[1].clone();
        column.id = ElemId(6);
        column.nodes = smallvec::smallvec![NodeId(4), NodeId(5)];
        m.elements.push(column);
        let mut column = m.elements[1].clone();
        column.id = ElemId(7);
        column.nodes = smallvec::smallvec![NodeId(6), NodeId(7)];
        m.elements.push(column);
        let girder_shape = SectionShape::RcBeamRect {
            b: 600.0,
            d: 600.0,
            rebar: RcBeamRebar {
                main_dia: RebarSize::DiameterMm(22.0),
                top: vec![4],
                bottom: vec![4],
                cover: 50.0,
                stirrup: BeamStirrup {
                    dia: RebarSize::DiameterMm(10.0),
                    pitch: 100.0,
                    legs: 2,
                },
            },
        };
        m.sections.push(Section {
            frame_use: Some(FrameSectionUse::Girder),
            material: m.sections[1].material,
            rebar_material: m.sections[1].rebar_material,
            shear_rebar_material: m.sections[1].shear_rebar_material,
            ..girder_shape.to_section(SectionId(2), "G600".into())
        });
        for (id, pair) in [(8, [0, 1]), (9, [3, 2]), (10, [1, 4]), (11, [2, 5])] {
            let mut girder = m.elements[1].clone();
            girder.id = ElemId(id);
            girder.section = Some(SectionId(2));
            girder.nodes = pair.map(NodeId).into_iter().collect();
            girder.local_axis.ref_vector = [0.0, 0.0, 1.0];
            m.elements.push(girder);
        }
        m.wall_attrs.push(sepika_core::model::WallAttr {
            elem: ElemId(5),
            opening_area: 0.0,
            opening_weight: 0.0,
            slit: Default::default(),
            openings: vec![sepika_core::model::WallOpening {
                reinforcement: None,
                width: 1000.0,
                height: 1000.0,
                offset: Some([1500.0, 1000.0]),
            }],
            finish_intensity: 0.0,
        });
        let totals = [40.0, 5.0, 10.0, 30.0, 5.0, 60.0, 0.0, 0.0, 0.0, 0.0];
        let kind = ElementKind::Beam;
        let mut m = m.clone();
        for frame in m
            .elements
            .iter_mut()
            .filter(|e| e.kind.is_primary_frame_support())
        {
            frame.kind = kind;
        }
        for dir in [SeismicDir::X, SeismicDir::Y] {
            let mut m = m.clone();
            if dir == SeismicDir::Y {
                for n in &mut m.nodes {
                    n.coord.swap(0, 1);
                }
            }
            for id in [ElemId(0), ElemId(5)] {
                assert!(sepika_core::model::wall_is_seismic(
                    m.element(id).unwrap(),
                    &m
                ));
            }
            for sign in [1.0, -1.0] {
                let d = usize::from(dir == SeismicDir::Y);
                let behaviors: Vec<Box<dyn ElementBehavior>> = m
                    .elements
                    .iter()
                    .zip(totals)
                    .map(|(e, q)| {
                        let mut forces = vec![0.0; e.nodes.len() * 6];
                        let upper = e
                            .nodes
                            .iter()
                            .filter(|n| m.nodes[n.index()].coord[2] > 1500.0)
                            .count();
                        for (k, n) in e.nodes.iter().enumerate() {
                            forces[k * 6 + d] = sign * q / upper.max(1) as f64
                                * if m.nodes[n.index()].coord[2] > 1500.0 {
                                    1.0
                                } else {
                                    -1.0
                                };
                        }
                        Box::new(Prescribed {
                            nodes: e.nodes.to_vec(),
                            forces,
                        }) as Box<dyn ElementBehavior>
                    })
                    .collect();
                let mut c = record_cuts(&m, &sepika_core::dof::DofMap::build(&m), &behaviors, dir)
                    .remove(0);
                c.external_n = sign * 150.0;
                c.reference_n = sign * 150.0;
                c.tolerance_n = 1e-6;
                let v = c.evaluate().unwrap();
                assert_eq!(v.wall_n, sign * 90.0);
                assert_eq!(v.frame_n, sign * 60.0);
                assert_eq!(v.beta_u, 0.6);
                assert_eq!(c.forces.iter().filter(|f| f.elem == ElemId(4)).count(), 1);
                let mut invalid = m.clone();
                invalid.sections[1].frame_use = None;
                let cut = record_cuts(
                    &invalid,
                    &sepika_core::dof::DofMap::build(&invalid),
                    &behaviors,
                    dir,
                )
                .remove(0);
                let reason = cut.unavailable.unwrap();
                assert!(reason.contains("側柱には柱用断面が必要"), "{reason}");
                assert!(reason.contains("増分解析"), "{reason}");
            }
        }
    }
}
