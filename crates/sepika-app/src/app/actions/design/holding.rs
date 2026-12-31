use super::super::*;
use sepika_design_jp::secondary::adoption::MemberReview;
use sepika_design_jp::secondary::holding_members::holding_rank_members;
use sepika_design_jp::secondary::steel_ds::{self, SteelStoryCheck, SteelStoryScope};
use sepika_job::holding::confirmation::{ColumnInputs, RcColumnConfirmation};
use sepika_job::holding::points::{
    holding_analysis_model, holding_run_sign, rc_wall_shear_limit_reason,
};
use sepika_job::holding::NoncollapsedStoryDs;
use sepika_job::holding::{
    HoldingCalculation, HoldingInput, HoldingModel, HoldingOutput, HoldingRun,
};

use sepika_solver::nonlinear::pushover::{
    story_response::{EvaluationPoint, EvaluationPurpose},
    PushoverResult, PushoverSign,
};

mod rc_column;

#[derive(Default)]
struct HoldingReport {
    output: HoldingOutput,
    column_details: Vec<String>,
    column_unavailable: Vec<String>,
    needs_analysis: bool,
}

pub struct HoldingReview {
    pub member_reviews: Vec<MemberReview>,
    pub calculation: HoldingCalculation,
    pub collapse_details: Vec<String>,
    pub source: Option<HoldingCapacitySource>,
    pub wall_details: Vec<String>,
    pub column_details: Vec<String>,
    pub needs_analysis: bool,
}

pub struct ColumnConfirmationView<'a> {
    model: &'a sepika_core::model::Model,
    pub point: &'a EvaluationPoint,
    pub sign: PushoverSign,
    pub columns: &'a [(
        ElemId,
        &'a str,
        &'a sepika_core::section_shape::SectionShape,
    )],
    pub confirmations: Option<&'a ColumnInputs>,
}

impl<'a> ColumnConfirmationView<'a> {
    pub fn cutoff_layout(
        &self,
        id: ElemId,
    ) -> Result<Option<sepika_design_jp::secondary::rc_column_cutoff::RcColumnCutoffLayout>, String>
    {
        use sepika_core::adjacency::NodeAdjacency;
        let elem = self.model.element(id).ok_or("柱を確認できません")?;
        if !self.model.has_member_end_sections(elem)
            && self.model.rc_column_cutoff_lengths(elem.id) == [None; 2]
        {
            return Ok(None);
        }
        sepika_design_jp::secondary::rc_column_cutoff::rc_column_cutoff_layout(
            self.model,
            elem,
            &NodeAdjacency::primary_frame(self.model),
        )
    }

    pub fn end_shapes(
        &self,
        id: ElemId,
    ) -> [Option<&'a sepika_core::section_shape::SectionShape>; 2] {
        [0, 1].map(|side| {
            self.model
                .member_section_at(
                    self.model.element(id)?,
                    sepika_core::model::MemberPosition::end(side),
                )?
                .shape
                .as_ref()
        })
    }
}

pub enum HoldingInputs<'a> {
    OtherSign,
    Unavailable(String),
    Available(HoldingPointDraft<'a>),
}

/// 表示中の解析で編集できる評価点と入力値を返す。
pub struct HoldingPointDraft<'a> {
    run: &'a PushoverResult,
    model: &'a sepika_core::model::Model,
    wall_failure_step: Option<u32>,
    target_step: Result<Option<u32>, String>,
}

impl HoldingPointDraft<'_> {
    pub fn member_design_warning(&self) -> Option<String> {
        self.run.capacity_curve.last().and_then(|last| {
            sepika_design_jp::secondary::holding_capacity::design_unavailable_at(
                self.run, last.step,
            )
        })
    }

    pub fn has_brittle_break(&self) -> bool {
        self.run.has_brittle_break()
    }

    pub fn wall_failure_step(&self) -> Option<u32> {
        self.wall_failure_step
    }

    pub fn target_step(&self) -> Result<Option<u32>, &str> {
        self.target_step.as_ref().copied().map_err(String::as_str)
    }

    pub fn target_reason(&self) -> Option<&str> {
        let step = self.target_step().ok()??;
        let point = self
            .run
            .capacity_evaluation
            .as_ref()
            .filter(|point| point.step == step)?;
        Some(&point.selection_reason)
    }

    pub fn last_step(&self) -> u32 {
        self.run.steps.len().saturating_sub(1) as u32
    }

    fn editable(&self, purpose: EvaluationPurpose) -> bool {
        purpose == EvaluationPurpose::Ds || matches!(self.target_step, Ok(None))
    }

    /// 自動採用対象の保有耐力比較では、手動入力を返さない。
    pub fn selection(&self, purpose: EvaluationPurpose) -> Option<(&str, SeismicDir, u32, &str)> {
        if !self.editable(purpose) {
            return None;
        }
        let point = match purpose {
            EvaluationPurpose::Ds => self.run.ds_evaluation.as_ref()?,
            EvaluationPurpose::HoldingCapacity => self.run.capacity_evaluation.as_ref()?,
        };
        Some((
            &point.run_id,
            point.direction,
            point.step,
            &point.selection_reason,
        ))
    }

    pub fn ds_capacities_n(&self) -> Vec<(ElemId, f64)> {
        App::holding_ds_capacities(self.model, self.run)
    }
}

impl App {
    fn update_holding_point(
        &mut self,
        purpose: EvaluationPurpose,
        edit: impl FnOnce(&mut PushoverResult, SeismicDir, Option<u32>) -> bool,
    ) {
        let Some(HoldingInputs::Available(view)) = self.holding_inputs() else {
            return;
        };
        if !view.editable(purpose) {
            return;
        }
        let wall_step = view.wall_failure_step;
        let dir = self.core.scoped.pushover_view_dir;
        let Some(bundle) = self.core.scoped.results.as_mut() else {
            return;
        };
        let run = match dir {
            SeismicDir::X => bundle.pushover_x.as_mut(),
            SeismicDir::Y => bundle.pushover_y.as_mut(),
        };
        if let Some(run) = run {
            let sign = holding_run_sign(run);
            if edit(run, dir, wall_step) {
                self.holding_input_changed(
                    dir,
                    sign,
                    purpose == EvaluationPurpose::HoldingCapacity
                        || self.has_beam_inputs(dir, sign),
                );
            }
        }
    }

    pub fn start_holding_point(&mut self, purpose: EvaluationPurpose) {
        self.update_holding_point(purpose, |run, dir, wall_step| {
            let step =
                wall_step.unwrap_or_else(|| run.capacity_curve.first().map_or(0, |p| p.step));
            let Ok(point) = run.evaluation_point(purpose, dir, step, "利用者指定step".into())
            else {
                return false;
            };
            let slot = match purpose {
                EvaluationPurpose::Ds => &mut run.ds_evaluation,
                EvaluationPurpose::HoldingCapacity => &mut run.capacity_evaluation,
            };
            if slot.is_some() {
                return false;
            }
            *slot = Some(point);
            true
        });
    }

    pub fn set_holding_point(&mut self, purpose: EvaluationPurpose, step: u32, reason: String) {
        self.update_holding_point(purpose, |run, _, _| {
            if step as usize >= run.steps.len() {
                return false;
            }
            let Some(point) = (match purpose {
                EvaluationPurpose::Ds => run.ds_evaluation.as_mut(),
                EvaluationPurpose::HoldingCapacity => run.capacity_evaluation.as_mut(),
            }) else {
                return false;
            };
            if point.step == step && point.selection_reason == reason {
                return false;
            }
            point.step = step;
            point.selection_reason = reason;
            true
        });
    }

    /// 現在のDs評価点で切断面の抵抗分を群判定に使う。個別耐力と併用しない。
    pub fn use_holding_ds_resisting_forces(&mut self, wall_failure_group_d: bool) {
        self.update_holding_point(EvaluationPurpose::Ds, |run, _, _| {
            let Some(point) = run.ds_evaluation.as_mut() else {
                return false;
            };
            if (point.use_resisting_forces && point.wall_failure_group_d == wall_failure_group_d)
                || !point.member_capacities_n.is_empty()
            {
                return false;
            }
            point.use_resisting_forces = true;
            point.wall_failure_group_d = wall_failure_group_d;
            true
        });
    }

    /// 現在の加力方向・符号について、最大Dsを採用してRC柱・耐力壁のせん断力の割増しを省く階（下から0始まり）を指定する。
    pub fn set_holding_maximum_ds_layers(&mut self, mut layers: Vec<usize>) {
        layers.sort_unstable();
        layers.dedup();
        self.update_holding_point(EvaluationPurpose::Ds, |run, _, _| {
            let Some(point) = run.ds_evaluation.as_mut() else {
                return false;
            };
            if point.maximum_ds_layers == layers {
                return false;
            }
            point.maximum_ds_layers.clone_from(&layers);
            true
        });
    }

    /// 現在のDs採用点で一段配筋の通し筋照査と非崩壊階の確認耐力比較を指定する。
    pub fn set_holding_review_conditions(
        &mut self,
        through_bar_bond: bool,
        verified_story_capacity: bool,
    ) {
        self.update_holding_point(EvaluationPurpose::Ds, |run, _, _| {
            let Some(point) = run.ds_evaluation.as_mut() else {
                return false;
            };
            if (point.through_bar_bond, point.verified_story_capacity)
                == (through_bar_bond, verified_story_capacity)
            {
                return false;
            }
            point.through_bar_bond = through_bar_bond;
            point.verified_story_capacity = verified_story_capacity;
            true
        });
    }

    pub fn set_holding_ds_capacity_n(&mut self, elem: ElemId, capacity_n: f64) {
        let Some(HoldingInputs::Available(view)) = self.holding_inputs() else {
            return;
        };
        if !capacity_n.is_finite()
            || !view
                .ds_capacities_n()
                .iter()
                .any(|(id, old)| *id == elem && *old != capacity_n)
        {
            return;
        }
        self.update_holding_point(EvaluationPurpose::Ds, |run, _, _| {
            let Some(point) = run.ds_evaluation.as_mut() else {
                return false;
            };
            point.use_resisting_forces = false;
            point.wall_failure_group_d = false;
            if let Some((_, value)) = point
                .member_capacities_n
                .iter_mut()
                .find(|(id, _)| *id == elem)
            {
                *value = capacity_n;
            } else {
                point.member_capacities_n.push((elem, capacity_n));
            }
            true
        });
    }

    /// 現在の採用点ごとに一つの柱の確認内容を受け取り、対象外の部材と確定済みの付着不適合を保護する。
    pub fn edit_column_confirmations(
        &mut self,
        mut edit: impl FnMut(ColumnConfirmationView<'_>) -> Option<(ElemId, [RcColumnConfirmation; 2])>,
    ) {
        use sepika_core::section_shape::SectionShape;
        let model = &self.core.model;
        if !model.sections.iter().any(|section| {
            matches!(
                section.shape,
                Some(SectionShape::RcColumnRect { .. } | SectionShape::RcColumnCircle { .. })
            )
        }) {
            return;
        }
        let points = self.rc_column_points(self.core.scoped.pushover_view_dir);
        let Some(bundle) = self.core.scoped.results.as_mut() else {
            return;
        };
        let mut changed = Vec::new();
        for (index, point) in points {
            let input = &mut bundle.holding_evaluations[index];
            let columns = input.rc_columns(model, &point);
            if columns.is_empty() {
                continue;
            }
            let view = ColumnConfirmationView {
                model,
                point: &point,
                sign: holding_run_sign(&input.run),
                columns: &columns,
                confirmations: input.column_inputs(),
            };
            if let Some((elem, directions)) = edit(view) {
                if columns.iter().any(|(id, _, _)| *id == elem)
                    && input.update_rc_column(point.step, elem, directions)
                {
                    changed.push((point.direction, input.conditions.push_sign));
                }
            }
        }
        for (dir, sign) in changed {
            self.holding_input_changed(dir, sign, true);
        }
    }

    /// 現在の方向・符号で保存したDs判定用の確定評価点だけを編集する。
    pub fn edit_steel_ds_checks(
        &mut self,
        mut edit: impl FnMut(usize, &SteelStoryScope, &mut SteelStoryCheck),
    ) {
        if !self.core.design_rank_auto {
            return;
        }
        let Some(saved) = self
            .selected_holding_ds_adoption()
            .filter(|s| self.holding_evaluation_is_current(s))
        else {
            return;
        };
        let mut checks = saved.steel_checks.clone();
        for (layer, scope) in steel_ds::story_scopes(&self.core.model) {
            let mut check = checks.get(&layer).cloned().unwrap_or_default();
            edit(layer, &scope, &mut check);
            if check == SteelStoryCheck::default() {
                checks.remove(&layer);
            } else {
                checks.insert(layer, check);
            }
        }
        if checks == saved.steel_checks {
            return;
        }
        let dir = saved.point.direction;
        let sign = holding_run_sign(&saved.run);
        let scoped = &mut self.core.scoped;
        if let Some(saved) = scoped.results.as_mut().and_then(|bundle| {
            bundle.holding_evaluations.iter_mut().find(|entry| {
                entry.point.direction == dir
                    && entry.point.purpose == EvaluationPurpose::Ds
                    && holding_run_sign(&entry.run) == sign
            })
        }) {
            saved.steel_checks = checks;
            self.holding_input_changed(dir, sign, false);
        }
    }

    pub fn saved_holding_points(
        &self,
    ) -> impl Iterator<Item = (&EvaluationPoint, &AnalysisSettings, Option<String>)> {
        let dir = self.core.scoped.pushover_view_dir;
        let sign = self.core.analysis_cfg.push_sign;
        self.core
            .scoped
            .results
            .iter()
            .flat_map(|bundle| &bundle.holding_evaluations)
            .filter(move |input| {
                input.point.direction == dir && holding_run_sign(&input.run) == sign
            })
            .map(|input| {
                (
                    &input.point,
                    &input.conditions,
                    rc_wall_shear_limit_reason(&input.run),
                )
            })
    }

    /// 表示方向の増分解析がなければ None。加力符号や適用条件が合わない解析の編集は許さない。
    pub fn holding_inputs(&self) -> Option<HoldingInputs<'_>> {
        let run = self.pushover_for(self.core.scoped.pushover_view_dir)?;
        if holding_run_sign(run) != self.core.analysis_cfg.push_sign {
            return Some(HoldingInputs::OtherSign);
        }
        if let Some(reason) =
            rc_wall_shear_limit_reason(run).or_else(|| run.steel_design_issue.clone())
        {
            return Some(HoldingInputs::Unavailable(reason));
        }
        let model = &self.core.model;
        Some(HoldingInputs::Available(HoldingPointDraft {
            wall_failure_step: Self::holding_wall_failure_step(model, run),
            target_step: run.target_qu_step(model),
            run,
            model,
        }))
    }

    pub(crate) fn rc_column_holding_report(&self) -> Vec<String> {
        use sepika_solver::statics::analysis::SeismicDir;
        let model = holding_analysis_model(&self.core.model);
        [SeismicDir::X, SeismicDir::Y]
            .into_iter()
            .flat_map(|direction| {
                let bonds = self.rc_bond_adoptions(direction, self.core.analysis_cfg.push_sign);
                rc_column::evaluate_columns_for_direction(self, &model, direction, true, &|id| {
                    bonds.for_member(id)
                })
            })
            .flat_map(|checks| checks.details)
            .collect()
    }

    pub(crate) fn holding_rank_member_ids(
        model: &sepika_core::model::Model,
    ) -> std::collections::HashSet<ElemId> {
        let expanded = holding_analysis_model(model);
        let layers = model.layers();
        holding_rank_members(&expanded, &layers)
            .filter(|(elem, _)| !sepika_design_jp::steel::is_steel_girder(&expanded, elem))
            .map(|(elem, _)| elem.id)
            .collect()
    }

    /// Ds 判定に用いる部材群の耐力 [N]。既存入力を保持し、確定履歴の未入力部材を ID 順で末尾に追加する。
    fn holding_ds_capacities(
        model: &sepika_core::model::Model,
        run: &PushoverResult,
    ) -> Vec<(ElemId, f64)> {
        let Some(point) = run.ds_evaluation.as_ref() else {
            return vec![];
        };
        let eligible = Self::holding_rank_member_ids(model);
        let mut values = point
            .member_capacities_n
            .iter()
            .copied()
            .filter(|(id, _)| eligible.contains(id))
            .collect::<Vec<_>>();
        if let Some(record) = run
            .confirmed_history
            .iter()
            .flatten()
            .find(|r| r.step == point.step)
        {
            let ids: std::collections::BTreeSet<_> = record
                .members
                .iter()
                .map(|r| r.elem)
                .chain(record.cuts.iter().flat_map(|c| &c.forces).map(|f| f.elem))
                .filter(|id| eligible.contains(id))
                .collect();
            for id in ids {
                if !values.iter().any(|(elem, _)| *elem == id) {
                    values.push((id, 0.));
                }
            }
        }
        values
    }

    fn holding_wall_failure_step(
        model: &sepika_core::model::Model,
        run: &PushoverResult,
    ) -> Option<u32> {
        run.rc_wall_shear_break()?;
        let evaluation_model = holding_analysis_model(model);
        Some(
            run.validated_rc_wall_shear_break(&evaluation_model)
                .ok()??
                .step,
        )
    }

    /// 保有水平耐力の層別判定と採用ランクを返す。条件未確認時は対象と不足理由を返す。
    pub fn compute_holding_capacity(&mut self) -> HoldingCalculation {
        self.compute_holding_capacity_with_wall_failure().0
    }

    pub(crate) fn holding_report_rows(&self) -> HoldingOutput {
        use sepika_solver::nonlinear::pushover::PushoverTermination;
        let dir = self.core.scoped.pushover_view_dir;
        let steel_report = self.core.design_rank_auto
            && self.selected_holding_ds_adoption().is_some()
            && self.core.model.elements.iter().any(|e| {
                sepika_core::structure_kind::member_structure_kind(&self.core.model, e)
                    .is_steel_like()
            });
        if !steel_report
            && !self.core.scoped.results.as_ref().is_some_and(|bundle| {
                bundle
                    .pushover_for_dir(dir)
                    .into_iter()
                    .chain(bundle.holding_evaluations.iter().map(|e| &e.run))
                    .any(|run| {
                        run.termination == PushoverTermination::TargetReached
                            && run.capacity_evaluation.is_some()
                    })
            })
        {
            return HoldingOutput::default();
        }
        let mut report = HoldingReport::default();
        let candidate = self.evaluate_holding(&mut report, false);
        if let Err(reason) = candidate {
            if steel_report {
                report
                    .output
                    .steel_details
                    .push(format!("Ds判定保留　{reason}"));
            }
        }
        report
            .output
            .adoption_checks
            .extend(report.column_unavailable);
        report.output
    }

    pub fn compute_holding_capacity_with_wall_failure(
        &mut self,
    ) -> (HoldingCalculation, Vec<String>) {
        let preparation = self.apply_rigid_zones_for_analysis();
        let review = self.record_holding_review(preparation);
        let scoped = &mut self.core.scoped;
        scoped.holding_capacity_source = review.source;
        scoped.ds_wall_details = review.wall_details;
        scoped.ds_column_details = review.column_details;
        (review.calculation, review.collapse_details)
    }

    /// 準備済みのモデルと記録済みの解析結果から現在の判定を返し、採用状態を変更しない。
    pub fn holding_review(&self) -> HoldingReview {
        self.review_holding(Ok(()))
    }

    /// 選択方向の非崩壊S造階を別途載荷する。採用点・元架構のQuは変更しない。
    pub fn separate_steel_ds(
        &self,
        settings: sepika_job::holding::separate::SeparateDsSettings,
    ) -> Result<sepika_job::holding::separate::SeparateDsTrial, String> {
        let mut report = HoldingReport::default();
        let calculation = self.evaluate_holding(&mut report, false);
        let base = report.output.evidence.as_ref().ok_or_else(|| {
            calculation
                .err()
                .unwrap_or_else(|| "基本解析の評価点がありません".into())
        })?;
        let saved = self.selected_holding_ds_adoption();
        let source = match saved {
            Some(saved) => &saved.run,
            None => self.current_latest_holding_run()?,
        };
        let check = saved.and_then(|s| s.steel_checks.get(&settings.layer));
        HoldingModel::new(&self.core.model).separate_steel_ds(base, source, check, settings)
    }

    /// 現在の方向・符号の個別確認を置き換える。別の採用点や未記入の根拠、重複を拒否する。
    pub fn set_holding_member_reviews(&mut self, records: Vec<MemberReview>) -> Result<(), String> {
        let current = self.holding_review().member_reviews;
        for (i, check) in records.iter().enumerate() {
            check.validate(&current)?;
            if records[..i]
                .iter()
                .any(|r| r.target == check.target && r.requirement == check.requirement)
            {
                return Err("個別確認の登録が重複しています".into());
            }
        }
        let dir = self.core.scoped.pushover_view_dir;
        let sign = self.core.analysis_cfg.push_sign;
        let selected = self
            .selected_holding_ds_adoption()
            .filter(|v| self.holding_evaluation_is_current(v))
            .ok_or("現在の方向・符号のDs評価点を保存してください")?;
        if selected.member_reviews == records {
            return Ok(());
        }
        self.holding_input_changed(dir, sign, false);
        let saved = self
            .core
            .scoped
            .results
            .as_mut()
            .and_then(|b| {
                b.holding_evaluations.iter_mut().find(|entry| {
                    entry.point.purpose == EvaluationPurpose::Ds
                        && entry.point.direction == dir
                        && holding_run_sign(&entry.run) == sign
                })
            })
            .ok_or("Ds評価点がありません")?;
        saved.member_reviews = records;
        Ok(())
    }

    pub fn run_holding_review(&mut self) -> HoldingReview {
        self.record_holding_review(Ok(()))
    }

    fn record_holding_review(&mut self, preparation: Result<(), String>) -> HoldingReview {
        use crate::app::diagnostics::{DiagnosticSection, Status};
        let dir = self.core.scoped.pushover_view_dir;
        let sign = self.core.analysis_cfg.push_sign;
        let (review, diagnostics, evidence) = self.holding_evaluation(preparation, true);
        let mut row = DiagnosticSection::new(DiagnosticScope::Holding(dir, sign), Status::Current);
        for diagnostic in diagnostics {
            row.add(diagnostic);
        }
        if review.calculation.is_err()
            && !evidence
                .evaluation
                .as_ref()
                .is_some_and(|e| e.verdict().is_some())
        {
            row.status = Status::Failed;
        }
        self.record_holding_evidence(
            dir,
            sign,
            evidence,
            review.calculation.as_ref().err().cloned(),
            review.collapse_details.clone(),
        );
        self.record_review(row);
        review
    }

    fn review_holding(&self, preparation: Result<(), String>) -> HoldingReview {
        self.holding_evaluation(preparation, false).0
    }

    fn holding_evaluation(
        &self,
        preparation: Result<(), String>,
        record_history: bool,
    ) -> (
        HoldingReview,
        Vec<Diagnostic>,
        crate::app::calculation_records::HoldingDetails,
    ) {
        let mut report = HoldingReport::default();
        let candidate =
            preparation.and_then(|()| self.evaluate_holding(&mut report, record_history));
        let (mut calculation, collapse_details) = self.holding_verdict(candidate, &mut report);
        let mut diagnostics = report.output.noncollapsed_diagnostics();
        diagnostics.append(&mut report.output.group_warnings);
        let shortfalls = report.output.shortfalls;
        let review = report
            .output
            .evidence
            .as_ref()
            .and_then(|e| e.capacity_review.as_ref());
        if let Some(review) = review {
            let status = match review.verdict() {
                Some(true) => "OK",
                Some(false) => "NG",
                None => "判定保留",
            };
            let severity = if review.verdict() == Some(true) {
                DiagSeverity::Warning
            } else {
                DiagSeverity::Error
            };
            let adoption = if calculation.is_ok() {
                "この方向の増分解析結果は設計採用の条件を満たしています。"
            } else {
                "この方向の増分解析結果は設計採用を保留します。"
            };
            let mut message = format!("全地上階の確認耐力・RC付着の判定は{status}。{adoption}");
            for failure in &review.failures {
                message.push_str(&format!("\nNG　{failure}"));
            }
            for hold in &review.holds {
                message.push_str(&format!("\n保留理由　{hold}"));
            }
            diagnostics.push(Diagnostic::new("D08016", severity, message));
        }
        if let Err(reason) = &mut calculation {
            if review.and_then(|r| r.verdict()).is_none() {
                diagnostics.push(Diagnostic::new(
                    "D08012",
                    DiagSeverity::Error,
                    reason.as_str(),
                ));
            }
            if !shortfalls.is_empty() {
                *reason = shortfalls
                    .iter()
                    .map(|d| d.message.as_str())
                    .chain([reason.as_str()])
                    .collect::<Vec<_>>()
                    .join("\n");
            }
        }
        diagnostics.extend(shortfalls);
        (
            HoldingReview {
                member_reviews: report
                    .output
                    .evidence
                    .as_ref()
                    .map(|e| e.member_reviews.clone())
                    .unwrap_or_default(),
                calculation,
                collapse_details,
                source: report.output.source,
                wall_details: report.output.wall_details,
                column_details: report.column_details,
                needs_analysis: report.needs_analysis || report.output.needs_analysis,
            },
            diagnostics,
            crate::app::calculation_records::HoldingDetails {
                unevaluated: if record_history && report.output.evidence.is_none() {
                    self.current_latest_holding_run().ok().and_then(|run| {
                        let dir = self.core.scoped.pushover_view_dir;
                        let layers = self.core.model.layers();
                        let mut history =
                            sepika_job::holding::HoldingHistory::unevaluated(run, dir, &layers)?;
                        if let Some(saved) = self
                            .core
                            .scoped
                            .results
                            .as_ref()?
                            .holding_evaluations
                            .iter()
                            .find(|entry| {
                                entry.point.direction == dir
                                    && entry.point.purpose == EvaluationPurpose::HoldingCapacity
                                    && holding_run_sign(&entry.run)
                                        == self.core.analysis_cfg.push_sign
                                    && entry.point.run_id != history.series[0].run_id
                                    && self.holding_evaluation_is_current(entry)
                            })
                        {
                            if let Some(qu) = sepika_job::holding::HoldingHistory::unevaluated(
                                &saved.run, dir, &layers,
                            ) {
                                history.series.extend(qu.series);
                            }
                        }
                        Some(history)
                    })
                } else {
                    None
                },
                evaluation: report.output.evidence,
                noncollapsed: report.output.noncollapsed,
            },
        )
    }

    fn holding_verdict(
        &self,
        candidate: HoldingCalculation,
        report: &mut HoldingReport,
    ) -> (HoldingCalculation, Vec<String>) {
        let stories = &report.output.noncollapsed;
        let mut details = std::mem::take(&mut report.output.steel_details);
        if !stories.is_empty() {
            if let Some(d) = stories.iter().find_map(NoncollapsedStoryDs::caution) {
                details.push(d.message);
            }
            details.extend(stories.iter().map(crate::summary::noncollapsed_description));
        }
        let candidate = match candidate {
            Ok(candidate) => candidate,
            Err(reason) => return (Err(reason), details),
        };
        let same_step = report.output.source.as_ref().is_some_and(|source| {
            source.other_collapse.is_some()
                && self.current_rc_wall_report_run().is_some_and(|run| {
                    run.has_brittle_break() && run.steps.len() == source.ds_point.step as usize + 1
                })
        });
        let wall_failure_ds: Vec<_> = report
            .output
            .source
            .iter()
            .flat_map(|source| {
                candidate
                    .0
                    .stories
                    .iter()
                    .zip(&source.ds_forces)
                    .filter(|(_, force)| {
                        source.other_collapse.is_some()
                            || source.rc_wall_failure_layers.contains(&force.layer)
                    })
                    .map(|(story, force)| {
                        let collapse = match &source.other_collapse {
                            None => "RC耐力壁せん断破壊",
                            Some(_) if same_step => "指定RC部材破壊と同時の崩壊",
                            Some(_) => "別途確認した先行崩壊",
                        };
                        format!(
                            "層{} {collapse} step {}: Qu={:.3} kN、βu={:.6}、Ds候補={:.3}",
                            force.layer + 1,
                            source.ds_point.step,
                            sepika_core::units::to_display::force_kn(force.qu_n.abs()),
                            force.beta_u,
                            story.ds,
                        )
                    })
            })
            .collect();
        details.extend(wall_failure_ds);
        if let Some(evidence) = &report.output.evidence {
            details.extend(
                evidence
                    .member_reviews
                    .iter()
                    .filter(|r| r.hold().is_none())
                    .map(|r| format!("個別確認済み　{}　根拠 {}", r.requirement, r.basis)),
            );
        }
        let mut reasons = self.evaluated_holding_reasons(
            &report.column_unavailable,
            &report.output.noncollapsed,
            Some(&report.output),
        );
        if report.output.adoption_held && reasons.is_empty() {
            reasons.push("S造の柱梁群に未確認事項があるため、Dsの設計採用を保留します。".into());
        }
        if reasons.is_empty() {
            (Ok(candidate), details)
        } else {
            report.output.source = None;
            report.output.wall_details.clear();
            (Err(reasons.join("\n")), details)
        }
    }

    #[cfg(test)]
    pub(crate) fn holding_reasons(
        &self,
        column_unavailable: &[String],
        noncollapsed: &[NoncollapsedStoryDs],
    ) -> Vec<String> {
        self.evaluated_holding_reasons(column_unavailable, noncollapsed, None)
    }

    pub(crate) fn evaluated_holding_reasons(
        &self,
        column_unavailable: &[String],
        noncollapsed: &[NoncollapsedStoryDs],
        output: Option<&HoldingOutput>,
    ) -> Vec<String> {
        let mut reasons = HoldingModel::new(&self.core.model).adoption_reasons(
            self.core.scoped.pushover_view_dir,
            self.current_rc_wall_failure_run(),
            self.uses_first_collapse_ds(),
            self.selected_holding_ds_adoption()
                .filter(|s| self.core.design_rank_auto && self.holding_evaluation_is_current(s))
                .map(|s| &s.steel_checks),
            noncollapsed,
            output,
        );
        if let Some(output) = output {
            reasons.extend_from_slice(&output.adoption_checks);
        }
        reasons.extend_from_slice(column_unavailable);
        reasons
    }

    /// 現在の加力方向・符号で最初の崩壊時の非崩壊階を下階から返す。共通の解析状態が不正なら全体をエラーとする。
    /// 部分・局部崩壊後の追加水平力を仮定しないため、Ds・Qunを過小評価する場合がある。
    pub fn noncollapsed_story_design_ds(&self) -> Result<Vec<NoncollapsedStoryDs>, String> {
        let mut report = HoldingReport::default();
        let candidate = self.evaluate_holding(&mut report, false);
        if report.output.noncollapsed.is_empty() {
            candidate?;
        }
        Ok(report.output.noncollapsed)
    }

    #[cfg(any(test, feature = "test-support"))]
    pub fn compute_unconfirmed_holding_capacity(&mut self) -> HoldingCalculation {
        let mut report = HoldingReport::default();
        let candidate = self
            .apply_rigid_zones_for_analysis()
            .and_then(|()| self.evaluate_holding(&mut report, false));
        let scoped = &mut self.core.scoped;
        scoped.holding_capacity_source = report.output.source;
        scoped.ds_wall_details = report.output.wall_details;
        scoped.ds_column_details = report.column_details;
        candidate
    }

    pub(crate) fn same_holding_loading(
        &self,
        dir: SeismicDir,
        ds_generation: &[u8],
        ds: AnalysisSettings,
        qu: AnalysisSettings,
    ) -> bool {
        self.result_input_with_settings(
            &ResultInputKey::Pushover(dir),
            AnalysisSettings {
                push_drift_denom: ds.push_drift_denom,
                ..qu
            },
        ) == ds_generation
    }

    fn evaluate_holding(
        &self,
        report: &mut HoldingReport,
        record_history: bool,
    ) -> HoldingCalculation {
        use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;

        let view_dir = self.core.scoped.pushover_view_dir;
        let sign = self.core.analysis_cfg.push_sign;
        let bonds = self.rc_bond_adoptions(view_dir, sign);
        let model = HoldingModel::new(&self.core.model);
        let [column_ds, column_qu] = rc_column::evaluate_columns_for_direction(
            self,
            model.expanded(),
            view_dir,
            false,
            &|id| bonds.for_member(id),
        );
        report.column_details = column_ds
            .details
            .into_iter()
            .chain(column_qu.details)
            .collect();
        report.column_unavailable = column_ds
            .unavailable
            .into_iter()
            .chain(column_qu.unavailable)
            .collect();
        report.needs_analysis = self.core.model.stories.is_empty();
        let demand = model.demand(&self.core.analysis_cfg, view_dir)?;
        let results = self.core.scoped.results.as_ref();
        let saved_for = |purpose| {
            results?.holding_evaluations.iter().find(|entry| {
                entry.point.direction == view_dir
                    && entry.point.purpose == purpose
                    && holding_run_sign(&entry.run) == sign
            })
        };
        let saved_ds = saved_for(EvaluationPurpose::Ds);
        let saved_capacity = saved_for(EvaluationPurpose::HoldingCapacity);
        if saved_ds.is_some_and(|entry| !self.holding_evaluation_is_current(entry)) {
            report.needs_analysis = true;
            return Err("Ds判定用の評価点の方向・生成入力が現在の計算入力と一致しません".into());
        }
        let mut dependencies = vec![
            ResultInputKey::Pushover(view_dir),
            ResultInputKey::Static(StaticCaseKey::Seismic(view_dir)),
        ];
        if saved_ds.is_some_and(|ds| {
            saved_capacity.is_some()
                || ds.run.rc_wall_shear_break().is_some()
                || ds.run.has_brittle_break()
        }) {
            dependencies.retain(|key| !matches!(key, ResultInputKey::Pushover(_)));
        }
        let reasons: Vec<_> = dependencies
            .into_iter()
            .filter_map(|key| self.require_result_input(key).err())
            .collect();
        if !reasons.is_empty() {
            report.needs_analysis = true;
            return Err(reasons.join("\n"));
        }
        let latest = results
            .and_then(|r| r.pushover_for_dir(view_dir))
            .filter(|run| holding_run_sign(run) == sign);
        let po = saved_ds.map(|e| &e.run).or(latest).ok_or_else(|| {
            report.needs_analysis = true;
            "対象方向・符号の増分解析結果がありません。増分解析を実行してください"
        })?;
        let ds_conditions = saved_ds.map_or(self.core.analysis_cfg, |e| e.conditions);
        let capacity_conditions = saved_capacity.map_or(self.core.analysis_cfg, |e| e.conditions);
        let key = ResultInputKey::Pushover(view_dir);
        let ds_generation = self.result_input_with_settings(&key, ds_conditions);
        let capacity_generation = (saved_ds.is_some() || saved_capacity.is_some())
            .then(|| self.result_input_with_settings(&key, capacity_conditions));
        let input = HoldingInput {
            same_loading: saved_capacity.is_some()
                && self.same_holding_loading(
                    view_dir,
                    &ds_generation,
                    ds_conditions,
                    capacity_conditions,
                ),
            record_history,
            ds: HoldingRun {
                saved: saved_ds.is_some(),
                run: po,
                point: saved_ds.map(|e| &e.point).or(po.ds_evaluation.as_ref()),
                conditions: ds_conditions,
                expected_generation: &ds_generation,
            },
            capacity: saved_capacity
                .map(|e| &e.run)
                .or(latest)
                .map(|run| HoldingRun {
                    saved: saved_capacity.is_some(),
                    run,
                    point: saved_capacity
                        .map(|e| &e.point)
                        .or(run.capacity_evaluation.as_ref()),
                    conditions: capacity_conditions,
                    expected_generation: capacity_generation.as_deref().unwrap_or(&ds_generation),
                }),
            other_collapse: saved_ds.and_then(|e| e.other_collapse.as_ref()),
            seismic: crate::summary::checked_seismic_context(self, view_dir),
            frame: self.core.design_frame,
            manual_rank: (!self.core.design_rank_auto).then_some(self.core.design_rank),
            steel_checks: saved_ds.map(|entry| &entry.steel_checks),
            wall_structure: self.core.wall_structure,
            column_ranks: &column_ds.candidates,
            registered_reviews: saved_ds.map_or(&[], |input| input.member_reviews.as_slice()),
            column_unavailable: &report.column_unavailable,
            bond_for: &|id| bonds.for_member(id),
        };
        let (candidate, output) = demand.evaluate(input);
        report.output = output;

        candidate.map_err(|reason| {
            if report.output.adoption_held {
                std::iter::once(reason)
                    .chain(self.evaluated_holding_reasons(
                        &report.column_unavailable,
                        &report.output.noncollapsed,
                        Some(&report.output),
                    ))
                    .collect::<Vec<_>>()
                    .join("\n")
            } else {
                reason
            }
        })
    }
}

#[cfg(test)]
use crate::app::tests::holding_clear_span;
#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::holding_column_rank::give_wall_candidate_fixture_independent_column_ranks;
    use sepika_core::section_shape::{BeamStirrup, RcBeamRebar};
    use sepika_design_jp::secondary::holding_capacity::MemberRank;
    use sepika_design_jp::secondary::holding_members::{
        holding_group_for_member, rc_wall_ds_geometry, RcWallDsGeometry,
    };
    use sepika_design_jp::ultimate::RcBondAdoption;
    use sepika_solver::nonlinear::pushover::story_response::ForceGroup;

    #[test]
    fn holding_inputs_restrict_edits_to_the_displayed_sign_and_confirmed_columns() {
        use crate::app::rc_wall_side_column_tests::fixture::expanded_model;
        let mut app = holding_clear_span::rc_rank_portal(expanded_model(), false, 3000.0);
        app.core.analysis_cfg.push_sign = PushoverSign::Negative;
        assert!(matches!(
            app.holding_inputs(),
            Some(HoldingInputs::OtherSign)
        ));
        app.core.analysis_cfg.push_sign = PushoverSign::Positive;
        let Some(HoldingInputs::Available(draft)) = app.holding_inputs() else {
            panic!("正加力の評価点を選べません");
        };
        let (_, direction, step, _) = draft.selection(EvaluationPurpose::Ds).unwrap();
        assert_eq!(direction, SeismicDir::X);
        app.core.scoped.staleness.unsaved_changes = false;
        let _ = app.run_holding_review();
        assert_eq!(app.core.scoped.review_diagnostics.len(), 1);
        app.set_holding_point(EvaluationPurpose::Ds, step, "確認済みの採用理由".into());
        assert!(app.core.scoped.review_diagnostics.is_empty());
        assert!(app.core.scoped.staleness.unsaved_changes);
        app.start_holding_point(EvaluationPurpose::Ds);
        app.adopt_holding_evaluation(EvaluationPurpose::Ds).unwrap();
        let (point, _, restriction) = app.saved_holding_points().next().unwrap();
        assert_eq!(point.selection_reason, "確認済みの採用理由");
        assert!(restriction.is_none());
        app.core.scoped.staleness.unsaved_changes = false;
        let mut directions = <[RcColumnConfirmation; 2]>::default();
        directions[0].through_main_bars = true;
        app.edit_column_confirmations(|_| Some((ElemId(2), directions.clone())));
        assert!(!app.core.scoped.staleness.unsaved_changes);
        app.edit_column_confirmations(|view| {
            assert!(view.columns.iter().any(|(elem, _, _)| *elem == ElemId(0)));
            Some((ElemId(0), directions.clone()))
        });
        assert!(app.core.scoped.staleness.unsaved_changes);
        app.core.scoped.staleness.unsaved_changes = false;
        app.edit_column_confirmations(|view| {
            assert_eq!(view.confirmations.unwrap()[&ElemId(0)], directions);
            Some((ElemId(0), directions.clone()))
        });
        assert!(!app.core.scoped.staleness.unsaved_changes);
    }

    #[test]
    fn orthogonal_rc_wall_rank_does_not_change_the_column_and_beam_group() {
        use sepika_design_jp::secondary::ds_group::{
            ds_rc, member_group, rank_index_for_group, GroupType,
        };
        use MemberRank::{FA, FD};

        let model = crate::app::rc_wall_side_column_tests::fixture::expanded_model();
        let wall = model.element(ElemId(4)).unwrap();
        let capacities = [
            (ElemId(0), FA, 400_000.0),
            (ElemId(2), FA, 500_000.0),
            (wall.id, FD, 900_000.0),
        ];
        let frame: Vec<_> = capacities
            .into_iter()
            .filter(|(id, _, _)| {
                holding_group_for_member(
                    &model,
                    model.element(*id).unwrap(),
                    Some(ForceGroup::Frame),
                ) == Some(ForceGroup::Frame)
            })
            .map(|(_, rank, capacity)| (rank_index_for_group(rank), capacity))
            .collect();

        assert_eq!(frame.len(), 2);
        let group = member_group(&frame).unwrap();
        assert_eq!(group, GroupType::A);
        assert_eq!(ds_rc(GroupType::D, 0.0, group), 0.3);
        assert_eq!(
            holding_group_for_member(&model, wall, Some(ForceGroup::Wall)),
            Some(ForceGroup::Wall)
        );
    }

    #[test]
    fn rc_bond_holds_both_rank_modes_without_changing_the_capacity_step() {
        use super::holding_clear_span::rc_rank_portal;
        use crate::app::rc_wall_side_column_tests::fixture::expanded_model;
        for (id, circular) in [(ElemId(2), false), (ElemId(0), false), (ElemId(0), true)] {
            let mut app = rc_rank_portal(expanded_model(), circular, 3000.0);
            let step = app
                .displayed_pushover()
                .unwrap()
                .capacity_evaluation
                .as_ref()
                .unwrap()
                .step;
            let reason = app.compute_holding_capacity().err().unwrap();
            assert!(
                reason.contains("付着未確認") && reason.contains("部材種別・Ds・Qunの採用保留"),
                "{reason}"
            );
            app.confirm_test_rc_bonds();
            app.compute_unconfirmed_holding_capacity().unwrap();
            app.fail_test_rc_bond(id);
            app.core.ultimate_include_bond = false;
            for auto in [false, true] {
                app.core.design_rank_auto = auto;
                let (result, details) = app.compute_holding_capacity_with_wall_failure();
                let reason = result.err().unwrap();
                assert!(
                    reason.contains(&format!("RC部材 ID {}", id.0))
                        && reason.contains("付着不適合・設計上FD")
                        && reason.contains("Quの採用保留"),
                    "{reason}"
                );
                assert!(app.core.scoped.holding_capacity_source.is_none());
                assert!(details.is_empty());
                assert_eq!(
                    app.displayed_pushover()
                        .unwrap()
                        .capacity_evaluation
                        .as_ref()
                        .unwrap()
                        .step,
                    step
                );
            }
        }
    }

    #[test]
    fn held_qu_source_does_not_promote_ds_column_bond_to_confirmed() {
        use super::holding_clear_span::rc_rank_portal;
        use crate::app::rc_wall_side_column_tests::fixture::expanded_model;
        use sepika_core::section_shape::{RebarSize, SectionShape, StandardRebar};
        use sepika_solver::nonlinear::pushover::SteelLimitKind;
        let mut model = expanded_model();
        let SectionShape::RcColumnRect { rebar, .. } = model.sections[0].shape.as_mut().unwrap()
        else {
            unreachable!();
        };
        rebar.main_dia = RebarSize::Standard(StandardRebar::D22);
        rebar.x = vec![2];
        rebar.y = vec![2];
        let mut app = rc_rank_portal(model, false, 3000.0);
        let column = ElemId(0);
        let qu_step = {
            let run = app
                .core
                .scoped
                .results
                .as_mut()
                .unwrap()
                .pushover_x
                .as_mut()
                .unwrap();
            let qu_step = run.capacity_evaluation.as_ref().unwrap().step;
            assert!(qu_step > 0);
            let ds = run.ds_evaluation.as_mut().unwrap();
            ds.step = 0;
            ds.selection_reason = "Ds側の確定点".into();
            qu_step
        };
        let adoption = |app: &App| {
            app.rc_bond_adoptions(SeismicDir::X, app.core.analysis_cfg.push_sign)
                .for_member(column)
        };
        app.adopt_holding_evaluation(EvaluationPurpose::Ds).unwrap();
        assert!(matches!(adoption(&app), RcBondAdoption::Pending(_)));
        app.adopt_holding_evaluation(EvaluationPurpose::HoldingCapacity)
            .unwrap();
        assert_eq!(adoption(&app), RcBondAdoption::Confirmed);
        let mut held = crate::app::tests::steel_width_record(qu_step, column.0, true, 1.2);
        held.check.kind = SteelLimitKind::MemberUse;
        app.core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .holding_evaluations
            .iter_mut()
            .find(|input| input.point.purpose == EvaluationPurpose::HoldingCapacity)
            .unwrap()
            .run
            .steel_limit_checks
            .push(held);
        assert!(
            sepika_design_jp::secondary::holding_capacity::design_unavailable_at(
                &app.core
                    .scoped
                    .results
                    .as_ref()
                    .unwrap()
                    .holding_evaluations
                    .iter()
                    .find(|input| input.point.purpose == EvaluationPurpose::HoldingCapacity)
                    .unwrap()
                    .run,
                qu_step,
            )
            .is_some()
        );
        assert!(matches!(adoption(&app), RcBondAdoption::Pending(_)));
    }

    #[test]
    fn holding_report_outputs_story_forces_for_every_above_ground_layer_without_wall_break() {
        let mut app = wall_shear_app_with_layers(0.1, true, 2);
        let run = app.displayed_pushover().unwrap();
        assert!(run.rc_wall_shear_break().is_none());
        assert!(!run.has_brittle_break());
        app.adopt_holding_evaluation(EvaluationPurpose::Ds).unwrap();
        app.adopt_holding_evaluation(EvaluationPurpose::HoldingCapacity)
            .unwrap();
        let csv = crate::summary::build_report_csv(&app);
        for layer in 1..=2 {
            let label = format!("層{layer} 符号付き層切断面力[N]");
            assert!(csv.lines().any(|line| line.contains(&label)), "{csv}");
        }
    }

    #[test]
    fn column_bond_needs_both_axes_and_both_points_and_ng_overrides_omission() {
        use super::holding_clear_span::rc_rank_portal;
        use crate::app::rc_wall_side_column_tests::fixture::expanded_model;
        use crate::app::result_validity::{RcColumnHinges::*, RcColumnLocalDirection::*};
        use sepika_core::section_shape::{RebarSize, SectionShape, StandardRebar};
        use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose::{
            Ds, HoldingCapacity,
        };
        let mut model = expanded_model();
        let Some(SectionShape::RcColumnRect { rebar, .. }) = &mut model.sections[0].shape else {
            unreachable!()
        };
        rebar.main_dia = RebarSize::Standard(StandardRebar::D22);
        rebar.x = vec![2];
        rebar.y = vec![2];
        let mut app = rc_rank_portal(model, false, 3000.0);
        let column = ElemId(0);
        let adoption = |app: &App| {
            app.rc_bond_adoptions(SeismicDir::X, app.core.analysis_cfg.push_sign)
                .for_member(column)
        };
        for purpose in [Ds, HoldingCapacity] {
            app.adopt_holding_evaluation(purpose).unwrap();
            if purpose == Ds {
                assert!(matches!(adoption(&app), RcBondAdoption::Pending(_)));
            } else {
                assert_eq!(adoption(&app), RcBondAdoption::Confirmed);
            }
        }
        for saved in &mut app
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .holding_evaluations
        {
            for axis in [Y, Z] {
                saved.test_column_bond_layers(column, axis, OneEndWithOtherElastic, 100.0);
            }
        }
        assert_eq!(
            adoption(&app),
            RcBondAdoption::Confirmed,
            "{:?}",
            app.rc_column_holding_report()
        );
        app.confirm_test_rc_bonds();
        app.compute_unconfirmed_holding_capacity().unwrap();
        app.core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .holding_evaluations[1]
            .test_column_bond_layers(column, Z, BothEnds, 10.0);
        assert!(
            matches!(adoption(&app), RcBondAdoption::Failed(_)),
            "{:?}",
            app.rc_column_holding_report()
        );
        let reason = app.compute_holding_capacity().err().unwrap();
        assert!(
            reason.contains("付着不適合・設計上FD")
                && reason.contains("付着応力度が付着割裂強度を超えています"),
            "{reason}"
        );
        assert!(app
            .rc_column_holding_report()
            .iter()
            .any(|s| s.contains("Ds部材種別") && s.contains("柱 ID 0") && s.contains("設計上FD")));
    }

    #[test]
    fn bond_hold_preserves_target_shortfalls_on_independent_and_fd_stories() {
        use super::holding_clear_span::rc_rank_portal;
        use crate::app::rc_wall_side_column_tests::fixture::expanded_model;
        use sepika_core::ids::{NodeId, StoryId};
        use sepika_core::model::Constraint;
        let mut model = rc_rank_portal(expanded_model(), false, 3000.0).core.model;
        let mut roof = model.stories[1].clone();
        roof.id = StoryId(2);
        roof.name = "3F".into();
        roof.elevation = Some(6000.0);
        roof.node_ids.clear();
        for source in [2, 3, 4] {
            let mut node = model.nodes[source].clone();
            node.id = NodeId(model.nodes.len() as u32);
            node.story = Some(roof.id);
            node.coord[2] = 6000.0;
            if source != 4 {
                roof.node_ids.push(node.id);
            }
            model.nodes.push(node);
        }
        model.constraints.push(Constraint::rigid_diaphragm(
            roof.id,
            model.nodes.last().unwrap().id,
            roof.node_ids.clone(),
        ));
        let shift = roof.node_ids[0].0 - 2;
        model.stories.push(roof);
        for source in [0, 1, 2] {
            let mut member = model.elements[source].clone();
            member.id = ElemId(model.elements.len() as u32);
            for node in &mut member.nodes {
                node.0 += if node.0 < 2 { 2 } else { shift };
            }
            model.elements.push(member);
        }
        let mut app = App::default();
        app.load_model(model);
        app.core.design_frame = sepika_design_jp::secondary::holding_capacity::FrameType::RcFrame;
        app.core.analysis_cfg.push_apply_long_term = true;
        app.core.analysis_cfg.push_use_drift_angle = false;
        app.core.analysis_cfg.threads = 1;
        app.run_preparation();
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
        app.run_seismic(SeismicDir::X);
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
        app.run_seismic(SeismicDir::Y);
        app.core.analysis_cfg.push_use_max_disp = true;
        app.core.analysis_cfg.push_max_disp = 0.5;
        app.core.analysis_cfg.push_steps = 5;
        app.run_pushover();
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
        crate::app::tests::select_holding_points(&mut app);
        app.confirm_test_rc_bonds();
        app.core.scoped.rc_bond_records.remove(&ElemId(2));
        for auto in [true, false] {
            app.core.design_rank_auto = auto;
            let reason = app.compute_holding_capacity().err().unwrap();
            assert!(reason.contains("付着未確認"), "{reason}");
            let report = app.diagnostic_report();
            let rows = &report
                .iter()
                .find(|s| s.stage == crate::app::diagnostics::Stage::Holding)
                .unwrap()
                .rows;
            let deficits: Vec<_> = rows
                .iter()
                .filter(|r| r.diagnostic.code == "D07042")
                .map(|r| r.diagnostic.position.as_deref())
                .collect();
            assert_eq!(deficits, [Some("第2層")]);
            crate::app::report::tests::assert_held_shortfall(&app);
            assert!(rows.iter().any(|r| r.diagnostic.code == "D08012"
                && !r.diagnostic.message.contains("層2 許容変形量で耐力不足")));
            for text in [reason, crate::summary::build_report_csv(&app)] {
                assert!(!text.contains("層1 許容変形量で耐力不足"));
                assert!(text.contains("層2 許容変形量で耐力不足"), "{text}");
            }
            assert!(app.core.scoped.holding_capacity_source.is_none());
        }
        app.fail_test_rc_bond(ElemId(2));
        let reason = app.compute_holding_capacity().err().unwrap();
        assert!(
            reason.contains("設計上FD") && reason.contains("Quの採用保留"),
            "{reason}"
        );
        for text in [reason, crate::summary::build_report_csv(&app)] {
            assert!(text.contains("層1 許容変形量で耐力不足"));
            assert!(text.contains("層2 許容変形量で耐力不足"));
        }
        assert!(app.core.scoped.holding_capacity_source.is_none());
    }

    #[test]
    fn noncollapsed_bond_holds_only_its_story_and_forces_fd_on_failure() {
        let mut app = wall_shear_app_with_layers(500.0, true, 3);
        app.confirm_test_rc_bonds();
        let column = ElemId(8);
        app.core.scoped.rc_bond_records.remove(&column);
        let rows = app.noncollapsed_story_design_ds().unwrap();
        assert!(
            rows[0].design.as_ref().unwrap_err().contains("付着未確認"),
            "{rows:?}"
        );
        assert_eq!(rows[1].design.as_ref().unwrap().ds, 0.30);
        app.fail_test_rc_bond(column);
        let rows = app.noncollapsed_story_design_ds().unwrap();
        assert_eq!(rows[0].design.as_ref().unwrap().ds, 0.45);
        assert_eq!(rows[1].design.as_ref().unwrap().ds, 0.30);
    }

    #[test]
    fn 非崩壊階の既知の付着超過を方向別と四方向の判定に残し採用保留を併記する() {
        let mut app = wall_shear_app_with_layers(500.0, true, 3);
        app.core.design_rank_auto = false;
        app.set_holding_review_conditions(true, true);
        app.confirm_test_rc_bonds();
        app.fail_test_rc_bond(ElemId(8));
        app.run_holding_review();
        let diagnostics = app.diagnostic_report();
        let diagnostic = diagnostics
            .iter()
            .flat_map(|d| &d.rows)
            .find(|r| r.diagnostic.code == "D08016")
            .unwrap();
        assert!(diagnostic.diagnostic.message.contains("判定はNG"));
        assert!(diagnostic.diagnostic.message.contains("手動指定"));
        let path = std::env::temp_dir().join(format!("{}.ovika", uuid::Uuid::new_v4()));
        app.save_project_to(path.clone());
        let mut restored = App::default();
        restored.open_project_from(path.clone());
        restored.save_project_to(path.clone());
        std::fs::remove_file(path).unwrap();
        crate::app::report::tests::assert_held_bond_failure(&mut restored);
    }

    #[test]
    fn rc_rank_candidates_use_both_confirmed_faces() {
        use super::holding_clear_span::rc_rank_portal;
        use crate::app::rc_wall_side_column_tests::fixture::expanded_model;
        use MemberRank::{FA, FB, FD};

        // 柱は両端各 300 mm の控除で内法 1350 mm となり、内法高さ比 2.25 で FB。
        // 梁の内法 300 mm では Qmu 約 1.70 MN が Qsu 約 0.82 MN を上回り FD。
        for (target, circular, height_mm, width_mm, expected) in [
            (ElemId(0), false, 3000.0, 4000.0, FA),
            (ElemId(0), false, 1950.0, 4000.0, FB),
            (ElemId(0), true, 3000.0, 4000.0, FA),
            (ElemId(0), true, 1950.0, 4000.0, FB),
            (ElemId(2), false, 3000.0, 4000.0, FA),
            (ElemId(2), false, 3000.0, 900.0, FD),
        ] {
            let mut model = expanded_model();
            model.nodes[1].coord[0] = width_mm;
            model.nodes[3].coord[0] = width_mm;
            let mut app = rc_rank_portal(model, circular, height_mm);
            let po = app
                .core
                .scoped
                .results
                .as_mut()
                .unwrap()
                .pushover_x
                .as_mut()
                .unwrap();
            let step = po.ds_evaluation.as_ref().unwrap().step;
            let response = po
                .confirmed_history
                .as_mut()
                .unwrap()
                .iter_mut()
                .find(|record| record.step == step)
                .unwrap()
                .members
                .iter_mut()
                .find(|member| member.elem == target)
                .unwrap();
            response.axial = 0.0;
            response.shear_strong = 0.0;
            response.shear_weak = 0.0;
            app.confirm_test_rc_bonds();
            let (candidate, _) = app.compute_unconfirmed_holding_capacity().unwrap();
            let design = if target == ElemId(0) && !circular {
                // 数値径の柱は表の候補があっても圧縮破壊防止の自動確認の対象外。
                assert!(
                    app.core
                        .scoped
                        .ds_column_details
                        .iter()
                        .any(|line| line.contains("柱 ID 0")
                            && line.contains(&format!("破壊形式反映前の表候補 {expected:?}"))),
                    "{:?}",
                    app.core.scoped.ds_column_details
                );
                FD
            } else {
                expected
            };
            assert!(
                candidate.member_ranks.contains(&(target, design)),
                "{:?}",
                candidate.member_ranks
            );
        }
    }

    #[test]
    fn rc_end_section_ranks_use_column_rebar_and_local_beam_shear() {
        use crate::app::rc_wall_side_column_tests::fixture::expanded_model;
        use sepika_core::{ids::SectionId, section_shape::SectionShape};
        use sepika_design_jp::secondary::holding_members::rank_new_rc_beam;
        use sepika_job::holding::rc_column::evaluate_columns;

        let app = holding_clear_span::rc_rank_portal_with_sections(
            expanded_model(),
            false,
            3000.,
            |model| {
                let mut column = model.sections[0].clone();
                column.id = SectionId(2);
                column.name = "柱頭".into();
                let Some(SectionShape::RcColumnRect { rebar, .. }) = &mut column.shape else {
                    unreachable!()
                };
                rebar.x = vec![9];
                model.sections.push(column);
                model.set_member_end_sections(ElemId(0), [None, Some(SectionId(2))]);
                let mut beam = model.sections[1].clone();
                beam.id = SectionId(3);
                beam.name = "梁左端".into();
                let Some(SectionShape::RcBeamRect { rebar, .. }) = &mut beam.shape else {
                    unreachable!()
                };
                rebar.top = vec![5];
                model.sections.push(beam);
                model.set_member_end_sections(ElemId(2), [Some(SectionId(3)), None]);
            },
        );
        let model = &app.core.model;
        let run = app
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .pushover_x
            .as_ref()
            .unwrap();
        let point = run.ds_evaluation.as_ref().unwrap();
        let columns = evaluate_columns(model, run, point, None, true, None, &|_| {
            RcBondAdoption::Confirmed
        })
        .unwrap();
        // 600 角、柱頭の一辺 9-D22 だけが引張鉄筋比 0.95 % で FB。
        assert_eq!(
            columns.candidates.get(&ElemId(0)),
            Some(&MemberRank::FB),
            "{:?}",
            columns.details
        );
        assert!(columns
            .details
            .iter()
            .any(|line| line.contains("柱 ID 1") && line.contains("破壊形式反映前の表候補 FA")));
        assert!(columns
            .details
            .iter()
            .any(|line| line.contains("柱 ID 1") && line.contains("規格主筋の強度が不明")));
        assert_eq!(columns.candidates.get(&ElemId(1)), Some(&MemberRank::FD));
        assert!(columns
            .details
            .iter()
            .any(|line| line.contains("j端・断面 柱頭")));
        let record = run.reference_response(point.direction, point.step).unwrap();
        let mut response = *record.members.iter().find(|r| r.elem == ElemId(2)).unwrap();
        let beam = &model.elements[2];
        assert_eq!(
            rank_new_rc_beam(model, beam, &response, 3400.),
            Ok(MemberRank::FA)
        );
        // 中央だけ 1500 kN。600×600、Fc24 の平均せん断応力度比は 0.174。
        response.member_section_forces.as_mut().unwrap()[1][1] = -1_500_000.0;
        assert_eq!(
            rank_new_rc_beam(model, beam, &response, 3400.),
            Ok(MemberRank::FB)
        );
        response.member_section_forces = None;
        assert!(rank_new_rc_beam(model, beam, &response, 3400.).is_err());
    }

    #[test]
    fn rc_rank_ignores_a_foundation_beam() {
        use super::holding_clear_span::rc_rank_portal;
        use crate::app::rc_wall_side_column_tests::fixture::expanded_model;
        let mut app = rc_rank_portal(expanded_model(), false, 3000.0);
        app.confirm_test_rc_bonds();
        let (candidate, _) = app.compute_unconfirmed_holding_capacity().unwrap();
        let mut members: Vec<_> = candidate.member_ranks.iter().map(|(id, _)| *id).collect();
        members.sort_unstable();
        assert_eq!(members, [ElemId(0), ElemId(1), ElemId(2)]);
        let error = app.compute_holding_capacity().err().expect("保留");
        assert!(
            error.contains("全体・部分・局部崩壊形は採用保留"),
            "{error}"
        );
        assert!(app.core.scoped.holding_capacity_source.is_none());
    }

    #[test]
    fn rc_joint_ds_alpha_and_unavailable_reason_follow_only_the_adopted_run() {
        use super::holding_clear_span::rc_rank_portal;
        use crate::app::rc_wall_side_column_tests::fixture::expanded_model;
        use sepika_core::result_contract::{ANALYSIS_CONTRACT_VERSION, DESIGN_CONTRACT_VERSION};
        use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;

        let mut app = rc_rank_portal(expanded_model(), false, 3000.0);
        app.adopt_holding_evaluation(EvaluationPurpose::HoldingCapacity)
            .unwrap();
        assert!(app.rc_joint_ds_report().is_empty());
        app.adopt_holding_evaluation(EvaluationPurpose::Ds).unwrap();
        let ds = app
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .holding_evaluations
            .iter_mut()
            .find(|input| input.point.purpose == EvaluationPurpose::Ds)
            .unwrap();
        assert_eq!(ds.rc_joint_alpha, 1.1);
        ds.rc_joint_alpha = 1.25;
        app.adopt_holding_evaluation(EvaluationPurpose::Ds).unwrap();
        let (mut restored, path) = crate::app::result_contract_tests::restore(
            &app,
            Some(ANALYSIS_CONTRACT_VERSION),
            Some(DESIGN_CONTRACT_VERSION),
            "rc-joint-ds-alpha",
        );
        std::fs::remove_file(path).unwrap();
        let lines = restored.rc_joint_ds_report();
        assert!(!lines.is_empty());
        assert!(
            lines
                .iter()
                .all(|line| line.contains("α=1.25 未算定") && line.contains("十字形")),
            "{lines:?}"
        );
        assert!(crate::summary::build_report_csv(&restored).contains("α=1.25 未算定"));
        restored.core.model.nodes[0].coord[0] += 1.0;
        assert!(restored.rc_joint_ds_report().is_empty());
    }

    #[test]
    fn rc_column_ds_details_are_available_without_a_holding_capacity_point() {
        use super::holding_clear_span::rc_rank_portal;
        use crate::app::rc_wall_side_column_tests::fixture::expanded_model;
        use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;

        let mut app = rc_rank_portal(expanded_model(), false, 3000.0);
        app.adopt_holding_evaluation(EvaluationPurpose::Ds).unwrap();
        let bundle = app.core.scoped.results.as_mut().unwrap();
        bundle.pushover_x.as_mut().unwrap().capacity_evaluation = None;
        let error = app
            .compute_holding_capacity()
            .err()
            .expect("保有耐力比較の保留");
        assert!(error.contains("保有耐力比較用の評価点"), "{error}");
        assert!(
            app.core.scoped.ds_column_details.iter().any(|line| {
                line.contains("Ds部材種別")
                    && line.contains("柱 ID 0")
                    && line.contains("設計用FD")
                    && line.contains("規格主筋の強度が不明")
            }),
            "{:?}",
            app.core.scoped.ds_column_details
        );
        assert!(app
            .core
            .scoped
            .ds_column_details
            .iter()
            .all(|line| { !line.contains("保有水平耐力の保証設計") }));
    }

    #[test]
    fn rc_column_ds_retains_endpoint_axial_fd_when_beam_face_forces_are_missing() {
        use super::holding_clear_span::rc_rank_portal;
        use crate::app::rc_wall_side_column_tests::fixture::expanded_model;
        use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;
        use sepika_solver::nonlinear::pushover::RcColumnForceIssue;

        let mut app = rc_rank_portal(expanded_model(), false, 3000.0);
        app.adopt_holding_evaluation(EvaluationPurpose::Ds).unwrap();
        let adoption = app
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .holding_evaluations
            .iter_mut()
            .find(|input| input.point.purpose == EvaluationPurpose::Ds)
            .unwrap();
        let target = ElemId(0);
        let record = adoption
            .run
            .confirmed_history
            .as_mut()
            .unwrap()
            .iter_mut()
            .find(|record| record.step == adoption.point.step)
            .unwrap();
        let response = record
            .members
            .iter_mut()
            .find(|member| member.elem == target)
            .unwrap();
        response.axial = 0.0;
        response.rc_column_table_compression_n = Some(20_000_000.0);
        response.rc_column_table_shear_n = Some([None, None]);
        response.rc_column_actions = None;
        response.rc_column_force_issue = Some(RcColumnForceIssue::PointLoadSideUnconfirmed);
        record
            .rc_column_force_profiles
            .retain(|(elem, _)| *elem != target);

        app.confirm_test_rc_bonds();
        let (candidate, _) = app.compute_unconfirmed_holding_capacity().unwrap();
        assert!(candidate.member_ranks.contains(&(target, MemberRank::FD)));
        assert!(
            app.core.scoped.ds_column_details.iter().any(|line| {
                line.contains("柱 ID 0")
                    && line.contains("FD、σ0/Fc=")
                    && line.contains("形状条件 FA")
                    && line.contains("τu/Fc=未算定")
                    && line.contains("集中部材荷重の内外を回復精度内で特定できない")
            }),
            "{:?}",
            app.core.scoped.ds_column_details
        );
    }

    #[test]
    fn 一次地震時の両梁面から採用点の降伏時軸力と参考耐力を表示する() {
        use super::holding_clear_span::rc_rank_portal_with_sections;
        use crate::app::rc_wall_side_column_tests::fixture::expanded_model;
        use crate::app::result_validity::RcColumnLocalDirection;
        use sepika_core::section_shape::{RebarSize, SectionShape, StandardRebar};
        let mut app = rc_rank_portal_with_sections(expanded_model(), false, 3000., |model| {
            model.stress_cfg.rc_column_shear_method =
                sepika_core::model::RcColumnShearMethod::PrimaryYield;
            let Some(SectionShape::RcColumnRect { rebar, .. }) = model.sections[0].shape.as_mut()
            else {
                panic!()
            };
            rebar.main_dia = RebarSize::Standard(StandardRebar::D22);
        });
        for purpose in [EvaluationPurpose::Ds, EvaluationPurpose::HoldingCapacity] {
            app.adopt_holding_evaluation(purpose).unwrap();
        }
        for input in &mut app
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .holding_evaluations
        {
            for dir in [RcColumnLocalDirection::Y, RcColumnLocalDirection::Z] {
                input.test_confirm_through_main_bars(ElemId(0), dir);
            }
        }
        let report = app.rc_column_holding_report();
        for purpose in ["Ds部材種別", "保有水平耐力の保証設計"] {
            assert!(
                report.iter().any(|s| s.contains(purpose)
                    && s.contains("柱 ID 0")
                    && s.contains("両梁面の降伏時軸力")
                    && s.contains("照合式に代入した参考値")),
                "{report:?}"
            );
        }
    }

    #[test]
    fn rc_column_variable_shear_holds_rank_but_uses_adopted_section_forces_for_guarantee() {
        use super::holding_clear_span::rc_rank_portal;
        use crate::app::rc_wall_side_column_tests::fixture::expanded_model;
        use crate::app::result_validity::RcColumnLocalDirection;
        use sepika_core::model::{MemberLoad, MemberLoadKind};
        use sepika_core::section_shape::{RebarSize, SectionShape, StandardRebar};
        use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;
        use sepika_solver::statics::analysis::SeismicDir;

        let mut model = expanded_model();
        let Some(SectionShape::RcColumnRect { rebar, .. }) = model.sections[0].shape.as_mut()
        else {
            panic!("矩形RC柱が必要");
        };
        rebar.main_dia = RebarSize::Standard(StandardRebar::D22);
        let target = ElemId(0);
        model.load_cases[0].member.push(MemberLoad::manual(
            target,
            [1.0, 0.0, 0.0],
            MemberLoadKind::Distributed {
                a: 200.0,
                b: 2_600.0,
                w1: -1.0,
                w2: 2.0,
            },
        ));
        let mut app = rc_rank_portal(model, false, 3000.0);
        let purposes = [EvaluationPurpose::Ds, EvaluationPurpose::HoldingCapacity];
        for purpose in purposes {
            app.adopt_holding_evaluation(purpose).unwrap();
        }
        for input in &mut app
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .holding_evaluations
        {
            assert!(input
                .run
                .confirmed_history
                .as_ref()
                .unwrap()
                .iter()
                .any(|record| record.step == 0));
            for direction in [RcColumnLocalDirection::Y, RcColumnLocalDirection::Z] {
                input.test_confirm_through_main_bars(target, direction);
            }
        }
        let report = app.rc_column_holding_report();
        assert!(
            report.iter().any(|row| row.contains("Ds部材種別")
                && row.contains("柱 ID 0")
                && row.contains("τu/Fc=未算定")
                && row.contains("QD=")
                && row.contains("QG=")),
            "{report:?}"
        );
        assert!(
            report
                .iter()
                .any(|row| row.contains("保有水平耐力の保証設計")
                    && row.contains("柱 ID 0")
                    && row.contains("QD=")
                    && row.contains("実材軸i端から")
                    && row.contains("ΔQ=")
                    && row.contains("実せん断の支配断面")
                    && row.contains("|Q|=")),
            "{report:?}"
        );

        app.core.analysis_cfg.push_dir = SeismicDir::Y;
        app.run_pushover();
        let y = app
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .pushover_y
            .as_mut()
            .unwrap();
        y.ds_evaluation = Some(
            y.evaluation_point(
                EvaluationPurpose::Ds,
                SeismicDir::Y,
                y.capacity_curve.last().unwrap().step,
                "Y方向の採用点".into(),
            )
            .unwrap(),
        );
        app.adopt_holding_evaluation(EvaluationPurpose::Ds).unwrap();
        let csv = crate::summary::build_report_csv(&app);
        let adopted = &app
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .holding_evaluations;
        for direction in [SeismicDir::X, SeismicDir::Y] {
            let point = &adopted
                .iter()
                .find(|input| {
                    input.point.direction == direction
                        && input.point.purpose == EvaluationPurpose::Ds
                })
                .unwrap()
                .point;
            assert!(
                csv.contains(&format!(
                    "全体{direction:?}方向 run ID {} Ds部材種別",
                    point.run_id
                )),
                "{csv}"
            );
        }
    }

    fn single_wall_619_model(clear_height_mm: f64) -> sepika_core::model::Model {
        use sepika_core::section_shape::SectionShape;
        let mut model = crate::app::rc_wall_side_column_tests::fixture::input_model();
        for node in &mut model.nodes {
            if node.coord[0] == 4000.0 {
                node.coord[0] = 3000.0;
            }
            if node.coord[2] == 3000.0 {
                node.coord[2] = clear_height_mm + 400.0;
            }
        }
        model.stories[1].elevation = Some(clear_height_mm + 400.0);
        let column_rebar = match model.sections[0].shape.clone().unwrap() {
            SectionShape::RcColumnRect { rebar, .. } => rebar,
            _ => unreachable!(),
        };
        let shapes = [
            SectionShape::RcColumnRect {
                b: 400.0,
                d: 400.0,
                rebar: column_rebar,
            },
            SectionShape::RcBeamRect {
                b: 400.0,
                d: 400.0,
                rebar: RcBeamRebar {
                    main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
                    top: vec![4],
                    bottom: vec![4],
                    cover: 40.0,
                    stirrup: BeamStirrup {
                        dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                        pitch: 100.0,
                        legs: 2,
                    },
                },
            },
            SectionShape::RcWall {
                thickness: 200.0,
                bars: {
                    use sepika_core::section_shape::{StandardRebar, WallBar, WallBars};
                    WallBars {
                        vertical: WallBar::single(StandardRebar::D10, 178.325),
                        horizontal: WallBar::single(StandardRebar::D10, 89.1625),
                    }
                },
            },
        ];
        for (section, shape) in model.sections.iter_mut().zip(shapes) {
            let old = section.clone();
            *section = shape.to_section(old.id, old.name);
            section.frame_use = old.frame_use;
            section.material = old.material;
            section.rebar_material = old.rebar_material;
            section.shear_rebar_material = old.shear_rebar_material;
        }
        model
    }

    fn wall_619_geometry(model: &sepika_core::model::Model) -> Result<RcWallDsGeometry, String> {
        let (expanded, index, _) = sepika_core::wall_expand::expand_wall_elements(model);
        let id = index.generated_elem_ids().next().unwrap();
        rc_wall_ds_geometry(expanded.element(id).unwrap(), &expanded, index.plate_of(id))
    }

    #[test]
    fn wall_rank_requires_constant_side_column_dimensions() {
        use sepika_core::{ids::SectionId, section_shape::SectionShape};
        let mut model = single_wall_619_model(1500.);
        let mut end = model.sections[0].clone();
        end.id = SectionId(model.sections.len() as u32);
        model.set_member_end_sections(ElemId(0), [Some(end.id), None]);
        let index = end.id.index();
        model.sections.push(end);
        assert!(wall_619_geometry(&model).is_ok());
        let Some(SectionShape::RcColumnRect { d, .. }) = &mut model.sections[index].shape else {
            unreachable!()
        };
        *d = 300.;
        assert!(wall_619_geometry(&model).unwrap_err().contains("側柱寸法"));
    }

    #[test]
    fn rc_wall_619_real_support_faces_and_side_columns_select_table_without_changing_stress() {
        use sepika_design_jp::secondary::ds_group::{
            rc_wall_side_column_eligible, rc_wall_tau_over_fc, rc_wall_type,
        };
        for (height, eligible, rank) in [
            (1500.0, true, MemberRank::FB),
            (1600.0, true, MemberRank::FB),
            (2400.0, false, MemberRank::FD),
        ] {
            let model = single_wall_619_model(height);
            let (expanded, index, _) = sepika_core::wall_expand::expand_wall_elements(&model);
            let id = index.generated_elem_ids().next().unwrap();
            let wall = expanded.element(id).unwrap();
            let center = sepika_core::model::wall_element_geometry(wall, &expanded)
                .unwrap()
                .lw;
            let geometry = rc_wall_ds_geometry(wall, &expanded, index.plate_of(id)).unwrap();
            assert_eq!(center, 3000.0);
            assert_eq!(
                (geometry.clear_length_mm, geometry.clear_height_mm),
                (2600.0, height)
            );
            assert_eq!(
                geometry.columns,
                [(ElemId(0), 160000.0, 400.0), (ElemId(1), 160000.0, 400.0)]
            );
            let eligibility = geometry.columns.map(|(_, area, diameter)| {
                rc_wall_side_column_eligible(2600.0, height, 200.0, area, diameter).unwrap()
            });
            assert_eq!(eligibility, [eligible; 2]);
            let ratio = rc_wall_tau_over_fc(3e6, 200.0, center, 24.0).unwrap();
            assert_eq!(ratio, 5.0 / 24.0);
            assert_eq!(
                rc_wall_type(ratio, eligibility.contains(&false), false),
                rank
            );
        }
        let mut model = single_wall_619_model(1500.0);
        let mut small = model.sections[0].clone();
        small.id = sepika_core::ids::SectionId(3);
        small.shape = Some(sepika_core::section_shape::SectionShape::RcColumnRect {
            b: 390.0,
            d: 400.0,
            rebar: match small.shape.unwrap() {
                sepika_core::section_shape::SectionShape::RcColumnRect { rebar, .. } => rebar,
                _ => unreachable!(),
            },
        });
        small.width = 390.0;
        model.sections.push(small);
        model.elements[1].section = Some(sepika_core::ids::SectionId(3));
        let geometry = wall_619_geometry(&model).unwrap();
        let eligibility = geometry.columns.map(|(_, area, diameter)| {
            rc_wall_side_column_eligible(
                geometry.clear_length_mm,
                geometry.clear_height_mm,
                200.0,
                area,
                diameter,
            )
            .unwrap()
        });
        assert_eq!(eligibility, [true, false]);
        assert_eq!(
            rc_wall_type(5.0 / 24.0, eligibility.contains(&false), false),
            MemberRank::FD
        );
    }

    #[test]
    fn rc_wall_619_rejects_unknown_opening_shared_and_invalid_geometry_with_reason() {
        let mut model = single_wall_619_model(1500.0);
        let (expanded, index, _) = sepika_core::wall_expand::expand_wall_elements(&model);
        let id = index.generated_elem_ids().next().unwrap();
        assert!(
            rc_wall_ds_geometry(expanded.element(id).unwrap(), &expanded, None)
                .unwrap_err()
                .contains("壁版の対応が不明")
        );
        model.wall_plates[0]
            .openings
            .push(sepika_core::model::WallOpening {
                reinforcement: None,
                width: 100.0,
                height: 100.0,
                offset: Some([500.0, 400.0]),
            });
        assert!(wall_619_geometry(&model)
            .unwrap_err()
            .contains("壁版 ID 0: 開口付き"));
        model.wall_plates[0].openings.clear();
        model.sections[0].width = f64::NAN;
        assert!(wall_619_geometry(&model).unwrap_err().contains("不正"));
        let mut model = single_wall_619_model(1500.0);
        model.nodes[3].coord[1] = 1.0;
        assert!(wall_619_geometry(&model)
            .unwrap_err()
            .contains("同一鉛直面"));
        for endpoint in [[6000.0, 0.0], [3000.0, 3000.0]] {
            let mut model = single_wall_619_model(1500.0);
            for (id, z) in [(4, 0.0), (5, 1900.0)] {
                let mut node = model.nodes[if z == 0.0 { 1 } else { 3 }].clone();
                node.id = sepika_core::ids::NodeId(id);
                node.coord = [endpoint[0], endpoint[1], z];
                model.nodes.push(node);
            }
            for (id, source, nodes) in [(4, 1, [4, 5]), (5, 3, [1, 4]), (6, 2, [3, 5])] {
                let mut member = model.elements[source].clone();
                member.id = ElemId(id);
                member.nodes = nodes.map(sepika_core::ids::NodeId).into_iter().collect();
                model.elements.push(member);
            }
            let boundary = [1, 4, 5, 3].map(sepika_core::ids::NodeId).to_vec();
            let plate = model.wall_plates[0].clone();
            let other_plate = model.add_enclosed_wall_plate_from_nodes(&boundary, plate);
            model.wall_regions.push(sepika_core::model::WallRegion {
                id: sepika_core::ids::WallRegionId(1),
                name: "共有側柱を持つ壁".into(),
                boundary,
                wall_plate_ids: vec![other_plate],
                posts: Vec::new(),
            });
            let error = wall_619_geometry(&model).unwrap_err();
            assert!(
                error.contains("側柱 ID 1") && error.contains("共有する側柱"),
                "{error}"
            );
        }
        let mut model = single_wall_619_model(1500.0);
        model.wall_regions[0]
            .wall_plate_ids
            .push(sepika_core::ids::WallPlateId(1));
        assert!(wall_619_geometry(&model)
            .unwrap_err()
            .contains("Qの負担範囲を確認できません"));
    }

    fn wall_with_parallel_frame_model() -> sepika_core::model::Model {
        let mut model = single_wall_619_model(1500.0);
        crate::app::rc_wall_side_column_tests::add_parallel_columns(&mut model);
        model
    }

    fn wall_with_parallel_frame_holding_app(model: sepika_core::model::Model) -> App {
        let mut app = crate::app::rc_wall_side_column_tests::wall_app(model);
        app.run_preparation();
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
        app.run_seismic(SeismicDir::X);
        app.run_seismic(SeismicDir::Y);
        app.run_pushover();
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
        crate::app::tests::select_holding_points(&mut app);
        give_wall_candidate_fixture_independent_column_ranks(&mut app);
        app.confirm_test_rc_bonds();
        app
    }

    #[test]
    fn ds_excludes_both_wall_edges_but_keeps_an_external_girder_on_the_same_node() {
        use sepika_core::ids::NodeId;

        let mut model = crate::app::rc_wall_side_column_tests::fixture::expanded_model();
        model.elements[2].nodes.reverse();
        let mut node = model.nodes[3].clone();
        node.id = NodeId(4);
        node.coord[0] += 3000.0;
        model.stories[1].node_ids.push(node.id);
        let mut external = model.elements[2].clone();
        external.id = ElemId(5);
        external.nodes = [NodeId(3), node.id].into_iter().collect();
        model.nodes.push(node);
        model.elements.push(external);
        let ids = App::holding_rank_member_ids(&model);
        assert!(!ids.contains(&ElemId(2)));
        assert!(ids.contains(&ElemId(5)));
        let mut app = App::default();
        app.core.model = model;
        let reasons = app.holding_reasons(&[], &[]).join("\n");
        assert!(!reasons.contains("RC部材 ID 2:"), "{reasons}");
        assert!(!reasons.contains("RC部材 ID 3:"), "{reasons}");
        assert!(reasons.contains("RC部材 ID 5:"), "{reasons}");
        assert!(reasons.contains("接続梁 ID [5]"), "{reasons}");
        assert!(
            reasons.contains("接合部 節点 ID 3・部材 ID [1、5]"),
            "{reasons}"
        );
    }

    #[test]
    fn ds_capacity_input_keeps_existing_values_and_only_adds_rank_members_once() {
        let mut app = wall_with_parallel_frame_holding_app(wall_with_parallel_frame_model());
        let run = app
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .pushover_x
            .as_mut()
            .unwrap();
        let model = &app.core.model;
        run.ds_evaluation.as_mut().unwrap().member_capacities_n = vec![(ElemId(2), 800.0)];
        let values = App::holding_ds_capacities(model, run);
        assert!(!values.iter().any(|(id, _)| *id == ElemId(2)));
        assert!(values.contains(&(ElemId(4), 0.)));
        assert_eq!(
            run.ds_evaluation.as_ref().unwrap().member_capacities_n,
            [(ElemId(2), 800.)]
        );
        app.core.scoped.staleness.unsaved_changes = false;
        app.set_holding_ds_capacity_n(ElemId(2), 900.);
        assert!(!app.core.scoped.staleness.unsaved_changes);
        app.set_holding_ds_capacity_n(ElemId(4), 1200.);
        assert!(app.core.scoped.staleness.unsaved_changes);
        let Some(HoldingInputs::Available(view)) = app.holding_inputs() else {
            panic!()
        };
        assert!(view.ds_capacities_n().contains(&(ElemId(4), 1200.)));
    }

    #[test]
    fn wall_girder_shear_material_and_saved_weight_do_not_control_ds() {
        use sepika_core::ids::MaterialId;
        use sepika_core::model::MaterialCategory;

        let mut model = wall_with_parallel_frame_model();
        let mut reference = wall_with_parallel_frame_holding_app(model.clone());
        reference.core.design_rank_auto = true;
        let expected = reference.compute_unconfirmed_holding_capacity().unwrap().0;
        let mut unused = model.materials[1].clone();
        unused.id = MaterialId(3);
        unused.category = MaterialCategory::Steel;
        unused.fy = None;
        model.sections[1].shear_rebar_material = Some(unused.id);
        model.materials.push(unused);
        let mut app = wall_with_parallel_frame_holding_app(model);
        app.core.design_rank_auto = true;
        let run = app
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .pushover_x
            .as_mut()
            .unwrap();
        let weights = &mut run.ds_evaluation.as_mut().unwrap().member_capacities_n;
        weights.retain(|(id, _)| *id != ElemId(2));
        weights.push((ElemId(2), 0.0));
        app.confirm_test_rc_bonds();
        let result = app.compute_unconfirmed_holding_capacity().unwrap().0;
        assert!(!result.member_ranks.iter().any(|(id, _)| *id == ElemId(2)));
        assert!(result.member_ranks.iter().any(|(id, _)| *id == ElemId(4)));
        let story = &result.stories[0];
        let baseline = &expected.stories[0];
        assert_eq!(story.ds, baseline.ds);
        assert!((story.qu - baseline.qu).abs() < 1e-6);
        assert!((story.qun - baseline.qun).abs() < 1e-6);
        assert_eq!(
            app.core
                .scoped
                .holding_capacity_source
                .as_ref()
                .unwrap()
                .ds_forces
                .iter()
                .map(|f| f.beta_u)
                .collect::<Vec<_>>(),
            reference
                .core
                .scoped
                .holding_capacity_source
                .as_ref()
                .unwrap()
                .ds_forces
                .iter()
                .map(|f| f.beta_u)
                .collect::<Vec<_>>()
        );
        let csv = crate::summary::build_report_csv(&app);
        let row = csv
            .lines()
            .find(|line| line.contains("Ds判定 群耐力重み"))
            .unwrap();
        assert!(!row.contains("ElemId(2)"), "{row}");
        assert!(row.contains("ElemId(4)"), "{row}");
    }

    #[test]
    fn 最大dsの指定と解除で壁の割増しだけを切り替えせん断終局点と部材種別を保つ() {
        let mut app = wall_with_parallel_frame_holding_app(wall_with_parallel_frame_model());
        app.core.design_rank_auto = true;
        app.core.design_frame = sepika_design_jp::secondary::holding_capacity::FrameType::RcWall;
        let evaluate = |app: &App| {
            let (review, _, details) = app.holding_evaluation(Ok(()), false);
            details
                .evaluation
                .unwrap_or_else(|| panic!("{:?}", review.calculation.err()))
        };
        let base = evaluate(&app);
        let group = &base.groups[0];
        assert!(group.maximum_ds.is_none());
        let default = group
            .wall_shear
            .iter()
            .find(|c| c.wall == ElemId(6))
            .unwrap();
        assert_eq!(default.factor, 1.25);
        assert_eq!(default.purpose, "Ds・Qu");

        app.set_holding_maximum_ds_layers(vec![0, 0]);
        let selected = evaluate(&app);
        let group = &selected.groups[0];
        assert_eq!(group.maximum_ds.map(|s| s.design), Some(0.55), "{group:?}");
        assert_eq!(group.candidate.as_ref().unwrap().1, 0.55);
        let check = group
            .wall_shear
            .iter()
            .find(|c| c.wall == ElemId(6))
            .unwrap();
        assert_eq!(check.factor, 1.);
        assert_eq!(check.capacity_n, default.capacity_n);
        assert_eq!(check.step, default.step);
        assert!((default.required_n / check.required_n - 1.25).abs() < 1e-10);
        assert_eq!(
            base.member_ranks.iter().find(|x| x.0 == ElemId(6)),
            selected.member_ranks.iter().find(|x| x.0 == ElemId(6))
        );
        assert_eq!(base.ds.step, selected.ds.step);
        assert_eq!(base.capacity.step, selected.capacity.step);

        app.set_holding_maximum_ds_layers(Vec::new());
        let restored = evaluate(&app);
        assert!(restored.groups[0].maximum_ds.is_none());
        let again = restored.groups[0]
            .wall_shear
            .iter()
            .find(|c| c.wall == ElemId(6))
            .unwrap();
        assert_eq!(again.required_n, default.required_n);
    }

    #[test]
    fn 材端集中ばねの側柱を同じ載荷経路の軸力と曲げで照査する() {
        let mut model = wall_with_parallel_frame_model();
        for column in &mut model.elements[..2] {
            column.force_regime = sepika_core::model::ForceRegime::ConcentratedSpring;
        }
        let mut app = wall_with_parallel_frame_holding_app(model);
        app.core.design_rank_auto = true;
        app.compute_unconfirmed_holding_capacity().unwrap();
        let details = &app.core.scoped.ds_wall_details;
        for id in [0, 1] {
            assert!(
                details
                    .iter()
                    .any(|s| s.contains(&format!("側柱 ID {id} 軸力・曲げの最大検定比"))),
                "{details:?}"
            );
        }
    }

    fn wall_with_changed_initial_compression(change: impl FnOnce(&mut serde_json::Value)) -> App {
        let mut app = wall_with_parallel_frame_holding_app(wall_with_parallel_frame_model());
        app.core.design_rank_auto = true;
        app.adopt_holding_evaluation(EvaluationPurpose::Ds).unwrap();
        assert!(app.holding_review().member_reviews.is_empty());
        let saved = &mut app
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .holding_evaluations[0];
        let records = saved.run.confirmed_history.as_mut().unwrap();
        assert_eq!(records.len(), saved.run.steps.len());
        let faces = &mut records[0].rc_wall_faces;
        let mut data = serde_json::to_value(faces.as_ref().unwrap()).unwrap();
        change(&mut data);
        *faces = Some(serde_json::from_value(data).unwrap());
        app
    }

    #[test]
    fn 評価点より前の壁板の圧縮限界到達は個別確認で解除できない() {
        let app = wall_with_changed_initial_compression(|data| {
            let wall = data["compression"]
                .as_array_mut()
                .unwrap()
                .iter_mut()
                .find(|entry| entry[0] == 6)
                .unwrap();
            wall[1] = serde_json::json!(1.0);
        });
        let review = app.holding_review();
        let reason = review.calculation.err().unwrap();
        assert!(
            reason.contains("壁板 最大圧縮ひずみ比 1.00000。圧縮限界に到達"),
            "{reason}"
        );
        assert!(review.member_reviews.is_empty());
    }

    #[test]
    fn 壁の根拠は対応する保留だけを解消し評価点の変更で失効する() {
        let mut app = wall_with_changed_initial_compression(|data| {
            data.as_object_mut().unwrap().remove("compression").unwrap();
        });
        let review = app.holding_review();
        let mut wall = review
            .member_reviews
            .into_iter()
            .find(|r| r.requirement.contains("RC壁 ID 6"))
            .unwrap();
        assert!(review
            .calculation
            .err()
            .unwrap()
            .contains(&wall.requirement));
        wall.satisfied = Some(true);
        assert!(app.set_holding_member_reviews(vec![wall.clone()]).is_err());
        wall.basis = "試験用の壁破壊防止照査票6".into();
        assert!(app
            .set_holding_member_reviews(vec![wall.clone(), wall.clone()])
            .is_err());
        app.set_holding_member_reviews(vec![wall.clone()]).unwrap();
        let checked = app.run_holding_review();
        assert!(checked
            .collapse_details
            .iter()
            .any(|s| s.contains(&wall.basis)));
        let remaining = checked.calculation.err().unwrap();
        assert!(!remaining.contains(&wall.requirement));
        assert!(remaining.contains("壁せん断破壊時のβu"));
        assert!(checked.source.is_none());
        app.holding_input_changed(SeismicDir::X, app.core.analysis_cfg.push_sign, false);
        assert!(app
            .holding_review()
            .calculation
            .err()
            .unwrap()
            .contains(&wall.requirement));
    }

    #[test]
    fn rc_wall_619_existing_ds_entry_uses_adopted_run_wall_response_and_reports_inputs() {
        use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;

        let mut app = wall_with_parallel_frame_holding_app(wall_with_parallel_frame_model());
        app.core.design_rank_auto = true;
        let po = app.displayed_pushover().unwrap();
        let point = po.ds_evaluation.as_ref().unwrap_or_else(|| {
            let reason = po.capacity_curve.last().and_then(|last| {
                po.evaluation_point(
                    EvaluationPurpose::Ds,
                    SeismicDir::X,
                    last.step,
                    "Ds 採用点の確認".into(),
                )
                .err()
            });
            panic!("Ds 採用点なし: {:?}, {reason:?}", po.termination);
        });
        let wall_id = po.wall_capacities[0].0;
        let qw_n = po.wall_response_at(wall_id, point.step).unwrap().qw_n;
        assert!(qw_n.is_finite() && qw_n.abs() > 0.0);
        let expected_re = crate::summary::seismic_story_metrics_for_dir(&app, SeismicDir::X)[0]
            .re
            .clone()
            .unwrap();
        let result = app.compute_unconfirmed_holding_capacity().unwrap().0;
        assert_eq!(result.stories[0].re, expected_re);
        assert!(result.member_ranks.iter().any(|(id, _)| *id == wall_id));
        for side in [ElemId(0), ElemId(1)] {
            assert!(!result.member_ranks.iter().any(|(id, _)| *id == side));
            assert!(app
                .core
                .scoped
                .ds_wall_details
                .iter()
                .any(|s| s.contains(&format!("柱 ID {} は壁 ID {}", side.0, wall_id.0))));
        }
        let wall_details = &app.core.scoped.ds_wall_details;
        assert!(wall_details
            .iter()
            .any(|s| s.contains("RC壁 ID 6") && s.contains("設計用せん断力")));
        assert!(wall_details
            .iter()
            .any(|s| s.contains("壁板 最大圧縮ひずみ比")));
        let detail = &app.core.scoped.ds_wall_details[0];
        assert!(detail.contains(&format!("Q_Ds={qw_n:.3}")), "{detail}");
        assert!(
            detail.contains("t=200.000 mm, l_cc=3000.000 mm, Fc=24.000 N/mm²"),
            "{detail}"
        );
        assert!(detail.contains("内法 2600.000×1500.000 mm"), "{detail}");
        assert!(
            detail.contains("適用表: 通常") && detail.contains("2015年版引用"),
            "{detail}"
        );
        assert!(
            detail.contains(&format!("τu/Fc={:.9}", qw_n.abs() / 14_400_000.0)),
            "{detail}"
        );
        for auto in [false, true] {
            app.core.design_rank_auto = auto;
            let reason = app.compute_holding_capacity().err().unwrap();
            assert!(reason.contains("壁せん断破壊時のβuは採用保留"), "{reason}");
            if auto {
                assert!(!reason.contains("RC壁 ID 6"), "{reason}");
                assert!(!reason.contains("RC非ヒンジ柱種別"), "{reason}");
            } else {
                assert!(reason.contains("Ds判定保留"), "{reason}");
                assert!(reason.contains("RC非ヒンジ柱種別"), "{reason}");
                assert!(reason.contains("崩壊時応力・破壊形式"), "{reason}");
            }
            assert!(!reason.contains("接合部 節点 ID"), "{reason}");
            assert!(app.core.scoped.holding_capacity_source.is_none());
        }
        let valid_results = app.core.scoped.results.clone();
        for mismatch in 0..4 {
            app.core.scoped.results = valid_results.clone();
            let bundle = app.core.scoped.results.as_mut().unwrap();
            let po = bundle.pushover_x.as_mut().unwrap();
            let point = po.ds_evaluation.as_mut().unwrap();
            match mismatch {
                0 => point.run_id.push_str("other"),
                1 => point.input_generation.push(0),
                2 => point.direction = SeismicDir::Y,
                _ => point.step = u32::MAX,
            }
            assert!(
                app.compute_holding_capacity().is_err(),
                "mismatch={mismatch}"
            );
            assert!(app.core.scoped.ds_wall_details.is_empty());
        }
        app.core.scoped.results = valid_results;
        app.core.model.materials[0].fc = Some(25.0);
        assert!(app.compute_holding_capacity().is_err());
        assert!(app.core.scoped.ds_wall_details.is_empty());
    }

    fn wall_shear_app(max_disp_mm: f64) -> App {
        wall_shear_app_with_layers(max_disp_mm, true, 1)
    }

    fn wall_shear_app_with_layers(max_disp_mm: f64, gravity: bool, layers: usize) -> App {
        use sepika_core::dof::Dof6Mask;
        use sepika_core::ids::{NodeId, SectionId, StoryId};
        use sepika_core::model::RcWallShearMethod;
        use sepika_core::section_shape::{RebarSize, SectionShape};

        let mut model = crate::app::rc_wall_side_column_tests::fixture::input_model();
        for node in &mut model.nodes[2..] {
            node.coord[2] = 5600.0;
            node.restraint = Dof6Mask::FREE;
        }
        model.stories[1].elevation = Some(5600.0);
        model.stories[1].weight_override = Some(20_000_000.0);
        model.stress_cfg.rc_wall_shear_method = RcWallShearMethod::ArakawaMin;
        model.wall_weight_generation = None;
        for gravity in &mut model.load_cases[0].nodal {
            gravity.values[2] = -1_500_000.0;
        }
        let SectionShape::RcColumnRect { rebar, .. } = model.sections[0].shape.as_mut().unwrap()
        else {
            panic!("RC側柱断面がありません");
        };
        rebar.main_dia = RebarSize::DiameterMm(35.0);
        let SectionShape::RcWall { thickness, bars } = model.sections[2].shape.as_mut().unwrap()
        else {
            panic!("RC耐力壁断面がありません");
        };
        bars.vertical.pitch_mm = bars.vertical.dia.area_mm2() / (*thickness * (0.012));
        for y_mm in [-3000.0, 3000.0] {
            let offset = model.nodes.len() as u32;
            for source in 0..4 {
                let mut node = model.nodes[source].clone();
                node.id = NodeId(offset + source as u32);
                node.coord[1] = y_mm;
                // 鉛直荷重なしの試験では独立柱の伸びを拘束し、自由端の微小な軸力残差で
                // 引張軸力の適用境界をまたがずに、最初の水平加力点の採用を検証する。
                if !gravity && source >= 2 {
                    node.restraint.set(sepika_core::dof::Dof::Uz, true);
                }
                model.stories[node.story.unwrap().index()]
                    .node_ids
                    .push(node.id);
                model.nodes.push(node);
            }
            for source in 0..2 {
                let mut element = model.elements[source].clone();
                element.id = ElemId(model.elements.len() as u32);
                element.nodes.iter_mut().for_each(|node| node.0 += offset);
                model.elements.push(element);
            }
        }
        let mut columns: Vec<_> = [0, 1, 4, 5, 6, 7]
            .iter()
            .map(|&index| model.elements[index].clone())
            .collect();
        let upper_section = SectionId(model.sections.len() as u32);
        if layers > 1 {
            let source = &model.sections[0];
            let SectionShape::RcColumnRect { rebar, .. } = source.shape.clone().unwrap() else {
                unreachable!();
            };
            let mut section = SectionShape::RcColumnRect {
                b: 900.0,
                d: 900.0,
                rebar,
            }
            .to_section(upper_section, "上階柱".into());
            section.frame_use = source.frame_use;
            section.material = source.material;
            section.rebar_material = source.rebar_material;
            section.shear_rebar_material = source.shear_rebar_material;
            model.sections.push(section);
        }
        for layer in 1..layers {
            let mut story = model.stories.last().unwrap().clone();
            story.id = StoryId((layer + 1) as u32);
            story.name = format!("{}F", layer + 2);
            story.elevation = story.elevation.map(|elevation| elevation + 2800.0);
            story.weight_override = Some(500_000.0);
            story.node_ids.clear();
            for column in &mut columns {
                let mut node = model.nodes[column.nodes[1].index()].clone();
                node.id = NodeId(model.nodes.len() as u32);
                node.story = Some(story.id);
                node.coord[2] += 2800.0;
                story.node_ids.push(node.id);
                column.id = ElemId(model.elements.len() as u32);
                column.section = Some(upper_section);
                column.nodes[0] = column.nodes[1];
                column.nodes[1] = node.id;
                model.nodes.push(node);
                model.elements.push(column.clone());
            }
            model.stories.push(story);
        }

        let mut app = App::default();
        app.load_model(crate::app::tests::with_explicit_pushover_gravity(model));
        app.core.analysis_cfg.push_steps = 5;
        app.core.analysis_cfg.push_use_max_disp = true;
        app.core.analysis_cfg.push_use_drift_angle = false;
        app.core.analysis_cfg.push_max_disp = max_disp_mm;
        app.core.analysis_cfg.push_apply_long_term = gravity;
        app.core.design_rank = MemberRank::FA;
        app.core.design_frame = sepika_design_jp::secondary::holding_capacity::FrameType::RcWall;
        app.run_preparation();
        app.run_seismic(SeismicDir::X);
        app.run_seismic(SeismicDir::Y);
        app.run_pushover();
        crate::app::tests::select_holding_points(&mut app);
        app
    }

    #[test]
    fn a_shortened_story_record_requests_analysis_before_selecting_a_layer() {
        let mut app = wall_shear_app_with_layers(500.0, true, 3);
        let review = app.holding_review();
        assert!(!review.needs_analysis, "{:?}", review.calculation.err());
        let run = app
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .pushover_x
            .as_mut()
            .unwrap();
        let step = run.ds_evaluation.as_ref().unwrap().step;
        let record = run
            .confirmed_history
            .as_mut()
            .unwrap()
            .iter_mut()
            .find(|r| r.step == step)
            .unwrap();
        assert_eq!(record.cuts.len(), 3);
        record.cuts.pop();
        run.capacity_curve
            .iter_mut()
            .find(|r| r.step == step)
            .unwrap()
            .story_shear
            .pop()
            .unwrap();
        let review = app.holding_review();
        assert!(
            review.needs_analysis,
            "{:?}",
            review.calculation.as_ref().err()
        );
        assert!(review.calculation.is_err());
    }

    #[test]
    fn 別途解析は崩壊階と古い入力を拒否し元の採用点を保持する() {
        use sepika_job::holding::separate::SeparateDsSettings;
        use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose::Ds;
        let mut app = wall_shear_app(500.);
        app.adopt_holding_evaluation(Ds).unwrap();
        let settings = SeparateDsSettings {
            layer: 0,
            factor: 2.,
            drift_denom: 50.,
            load_factor_limit: 20,
            step: None,
        };
        let point = app.selected_holding_ds_adoption().unwrap().point.clone();
        assert!(app.separate_steel_ds(settings).is_err());
        app.core.model.stories[1].weight_override = Some(20_100_000.);
        assert!(app
            .separate_steel_ds(settings)
            .unwrap_err()
            .contains("生成入力"));
        let saved = &app.selected_holding_ds_adoption().unwrap().point;
        assert_eq!(saved.step, point.step);
        assert_eq!(saved.run_id, point.run_id);
        assert_eq!(saved.input_generation, point.input_generation);
    }

    #[test]
    fn current_wall_failure_csv_holds_when_loading_settings_change() {
        let mut app = wall_shear_app(500.0);
        let csv = crate::summary::build_report_csv(&app);
        assert!(csv.contains("せん断破壊時のQu・βu"));
        assert!(csv.contains("壁脚せん断破壊"));
        app.core.analysis_cfg.push_steps += 1;
        let csv = crate::summary::build_report_csv(&app);
        assert!(csv.contains("Ds・保有耐力の評価は保留"));
        assert!(!csv.contains("せん断破壊時のQu・βu"));
        assert!(!csv.contains("壁脚せん断破壊"));
    }

    #[test]
    fn wall_failure_with_same_step_confirmation_keeps_column_bond_ng() {
        use sepika_job::holding::points::OtherCollapseScope;
        use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose::Ds;
        let mut app = wall_shear_app(500.0);
        app.adopt_holding_evaluation(Ds).unwrap();
        let saved = &mut app
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .holding_evaluations[0];
        let step = saved.point.step;
        saved.test_column_bond_failure(ElemId(0));
        app.fail_test_rc_bond(ElemId(1));
        app.adopt_holding_evaluation(
            sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose::HoldingCapacity,
        )
        .unwrap();
        let capacity = &mut app
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .holding_evaluations[1];
        capacity.point.run_id.push_str("-別のQu用run");
        capacity.test_confirm_through_main_bars(
            ElemId(1),
            crate::app::result_validity::RcColumnLocalDirection::Y,
        );
        app.set_other_collapse(
            0,
            Some((
                step,
                OtherCollapseScope::Stories(vec![0]),
                "壁せん断破壊と同時の崩壊".into(),
            )),
        )
        .unwrap();
        app.confirm_test_rc_bonds();
        let checks = app.rc_bond_adoptions(SeismicDir::X, app.core.analysis_cfg.push_sign);
        assert!(matches!(
            checks.for_member(ElemId(0)),
            RcBondAdoption::Failed(_)
        ));
        assert!(matches!(
            checks.for_member(ElemId(1)),
            RcBondAdoption::Failed(_)
        ));
        for auto in [false, true] {
            app.core.design_rank_auto = auto;
            let reason = app.compute_holding_capacity().err().unwrap();
            for text in [reason, crate::summary::build_report_csv(&app)] {
                assert!(
                    text.contains("付着不適合・設計上FD")
                        && text.contains("付着割裂の別途照査表 A-6 不適合"),
                    "{text}"
                );
            }
            assert!(app.core.scoped.holding_capacity_source.is_none());
        }
    }

    #[test]
    fn removing_earlier_collapse_restores_the_original_column_bond_failure() {
        use sepika_job::holding::points::OtherCollapseScope;
        use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose::Ds;
        let mut app = wall_shear_app(500.0);
        app.adopt_holding_evaluation(Ds).unwrap();
        app.confirm_test_rc_bonds();
        let elem = ElemId(0);
        let saved = &mut app
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .holding_evaluations[0];
        saved.test_column_bond_failure(elem);
        let step = saved.point.step;
        app.set_other_collapse(
            0,
            Some((step - 1, OtherCollapseScope::Whole, "先行崩壊確認表".into())),
        )
        .unwrap();
        let check = |app: &App| {
            app.rc_bond_adoptions(SeismicDir::X, app.core.analysis_cfg.push_sign)
                .for_member(elem)
        };
        assert!(matches!(check(&app), RcBondAdoption::Pending(_)));
        let _ = app.run_holding_review();
        assert_eq!(app.core.scoped.review_diagnostics.len(), 1);
        app.set_other_collapse(0, None).unwrap();
        assert!(app.core.scoped.review_diagnostics.is_empty());
        assert!(matches!(check(&app), RcBondAdoption::Failed(_)));
        let reason = app.compute_holding_capacity().err().unwrap();
        assert!(
            reason.contains("付着不適合・設計上FD") && reason.contains("Quの採用保留"),
            "{reason}"
        );
    }

    #[test]
    fn independently_confirmed_collapse_uses_earlier_same_run_for_both_evaluations() {
        use sepika_job::holding::points::OtherCollapseScope;
        use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose::Ds;
        let mut app = wall_shear_app(500.0);
        app.adopt_holding_evaluation(Ds).unwrap();
        let run = app.current_rc_wall_failure_run().unwrap();
        let failure_step = run.rc_wall_shear_break().unwrap().step;
        assert!(failure_step > 1);
        let (index, saved) = app.other_collapse_target().unwrap();
        assert_eq!(index, 0);
        let options = saved.other_collapse_options(&app.core.model).unwrap();
        assert_eq!(*options.steps.end(), failure_step);
        let run_id = run.wall_run.as_ref().unwrap().run_id.clone();
        let early_step = failure_step - 1;
        let early_force = run.confirmed_history.as_ref().unwrap()[early_step as usize].cuts[0]
            .evaluate()
            .unwrap();
        let apply = |app: &mut App, step| {
            app.set_other_collapse(
                0,
                Some((
                    step,
                    OtherCollapseScope::Stories(vec![0]),
                    "独立照査・層1・表4".into(),
                )),
            )
        };
        assert!(app
            .set_other_collapse(0, Some((early_step, OtherCollapseScope::Whole, " ".into())))
            .is_err());
        assert!(app
            .set_other_collapse(
                0,
                Some((
                    early_step,
                    OtherCollapseScope::Local {
                        layer: 0,
                        member: ElemId(u32::MAX)
                    },
                    "独立照査・範囲外部材".into()
                ))
            )
            .is_err());
        assert!(apply(&mut app, failure_step + 1).is_err());
        assert_eq!(app.displayed_pushover().unwrap().steps[0].load_factor, 0.0);
        let reason = apply(&mut app, 0).unwrap_err();
        assert!(reason.contains("水平加力後の確定ステップ"), "{reason}");
        apply(&mut app, failure_step).unwrap();
        app.confirm_test_rc_bonds();
        app.compute_unconfirmed_holding_capacity().unwrap();
        assert_eq!(
            app.core
                .scoped
                .holding_capacity_source
                .as_ref()
                .unwrap()
                .ds_point
                .step,
            failure_step
        );

        apply(&mut app, early_step).unwrap();
        app.confirm_test_rc_bonds();
        let (candidate, _) = app.compute_unconfirmed_holding_capacity().unwrap();
        let source = app.core.scoped.holding_capacity_source.as_ref().unwrap();
        assert_eq!(source.ds_point.run_id, run_id);
        assert_eq!(source.capacity_point.run_id, run_id);
        assert_eq!(source.ds_point.step, early_step);
        assert_eq!(source.capacity_point.step, early_step);
        assert_eq!(source.ds_forces[0].beta_u, early_force.beta_u);
        assert_eq!(candidate.stories[0].qu, early_force.qu_n.abs());
        assert!(source.rc_wall_failure_layers.is_empty());
        let (overall, details) = app.compute_holding_capacity_with_wall_failure();
        let reason = overall.err().expect("先行崩壊以外の採用条件が未確認");
        assert!(
            !reason.contains("全体・部分・局部崩壊形は採用保留"),
            "{reason}"
        );
        assert!(details
            .iter()
            .any(|detail| detail.contains(&format!("先行崩壊 step {early_step}"))));

        let data = rmp_serde::to_vec_named(app.core.scoped.results.as_ref().unwrap()).unwrap();
        app.core.scoped.results = Some(rmp_serde::from_slice(&data).unwrap());
        let csv = crate::summary::build_report_csv(&app);
        assert!(csv.contains("独立照査・層1・表4"));
        assert!(csv.contains("先行崩壊時のQu・βu"));
        assert!(!csv.contains("せん断破壊時のQu・βu"));

        let saved = &mut app
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .holding_evaluations[0];
        saved
            .other_collapse
            .as_mut()
            .unwrap()
            .point
            .run_id
            .push_str("-別run");
        let error = app.compute_unconfirmed_holding_capacity().err().unwrap();
        assert!(error.contains("confirmed_run_mismatch"), "{error}");
        assert!(app.core.scoped.holding_capacity_source.is_none());
    }

    fn short_column_brittle_app(selected: std::ops::Range<u32>) -> App {
        use sepika_core::model::RcBrittleMember;
        let mut model = crate::app::rc_wall_side_column_tests::fixture::expanded_model();
        model.elements.pop();
        crate::app::rc_wall_side_column_tests::add_parallel_columns(&mut model);
        model
            .elements
            .retain(|e| e.section == Some(sepika_core::ids::SectionId(0)));
        for (i, elem) in model.elements.iter_mut().enumerate() {
            elem.id = ElemId(i as u32);
            elem.rigid_zone = Default::default();
        }
        for node in &mut model.nodes {
            if node.coord[2] > 0. {
                node.coord[2] = 1200.;
                node.restraint = sepika_core::dof::Dof6Mask(0b011100);
            }
        }
        model.stories[1].elevation = Some(1200.);
        model.stories[1].weight_override = Some(24_000_000.);
        let sel = &mut model.stress_cfg.rc_brittle[0];
        sel.coverage = "全柱の照査".into();
        sel.members = selected
            .map(|i| RcBrittleMember {
                elem: ElemId(i),
                layer: 0,
                basis: "柱の破壊形式".into(),
            })
            .collect();
        let mut app = App::default();
        app.load_model(crate::app::tests::with_explicit_pushover_gravity(model));
        app.core.analysis_cfg.push_steps = 10;
        app.core.analysis_cfg.push_apply_long_term = false;
        app.core.design_rank = MemberRank::FD;
        app.core.design_frame = sepika_design_jp::secondary::holding_capacity::FrameType::RcFrame;
        app.run_preparation();
        app.run_seismic(SeismicDir::X);
        app.run_seismic(SeismicDir::Y);
        app.run_pushover();
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
        crate::app::tests::select_holding_points(&mut app);
        let run = app.displayed_pushover().unwrap();
        assert!(run.has_brittle_break(), "{:?}", run.termination);
        app
    }

    #[test]
    fn 短柱のせん断終局が指定脆性破壊に先行すればその後の応答は採用できない() {
        let mut app = short_column_brittle_app(2..4);
        let run = app.displayed_pushover().unwrap();
        assert!(run
            .shear_yields
            .iter()
            .any(|e| e.elem.0 < 2 && e.step < run.steps.len() as u32 - 1));
        assert!(app
            .adopt_holding_evaluation(EvaluationPurpose::Ds)
            .unwrap_err()
            .contains("RC線材の終局せん断耐力Quに到達"));
    }

    #[test]
    fn brittle_qu_needs_a_separate_collapse_for_ds_and_survives_save() {
        use sepika_job::holding::points::OtherCollapseScope;
        use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose::Ds;
        let mut app = short_column_brittle_app(0..4);
        let run = app.displayed_pushover().unwrap();
        assert!(run
            .shear_yields
            .iter()
            .all(|e| e.step >= run.steps.len() as u32 - 1));
        let step = run.steps.len() as u32 - 1;
        app.adopt_holding_evaluation(Ds).unwrap();
        assert!(app
            .compute_unconfirmed_holding_capacity()
            .err()
            .unwrap()
            .contains("崩壊形"));
        app.set_other_collapse(
            0,
            Some((step, OtherCollapseScope::Whole, "全体崩壊の確認".into())),
        )
        .unwrap();
        app.confirm_test_rc_bonds();
        app.compute_unconfirmed_holding_capacity().unwrap();
        let source = app.core.scoped.holding_capacity_source.as_ref().unwrap();
        assert_eq!(source.capacity_point.step, step);
        assert_eq!(source.ds_point.step, step);
        let path =
            std::env::temp_dir().join(format!("sepika-brittle-{}.ovika", std::process::id()));
        app.save_project_to(path.clone());
        let mut restored = App::default();
        restored.open_project_from(path.clone());
        std::fs::remove_file(path).unwrap();
        assert!(crate::summary::build_report_csv(&restored).contains("指定RC部材破壊時のQu"));
        restored.compute_unconfirmed_holding_capacity().unwrap();
        restored
            .set_other_collapse(
                0,
                Some((
                    step - 1,
                    OtherCollapseScope::Whole,
                    "先行する全体崩壊の確認".into(),
                )),
            )
            .unwrap();
        restored.confirm_test_rc_bonds();
        restored.compute_unconfirmed_holding_capacity().unwrap();
        let report = crate::summary::build_report_csv(&restored);
        assert!(report.contains("別途確認した先行崩壊時のQu・βu"));
        assert!(report.contains("指定RC部材破壊時の参考層せん断力"));
        let source = restored
            .core
            .scoped
            .holding_capacity_source
            .as_ref()
            .unwrap();
        assert_eq!(source.capacity_point.step, step - 1);
        assert_eq!(source.ds_point.step, step - 1);
        restored.core.model.stress_cfg.rc_brittle[0]
            .coverage
            .clear();
        assert!(restored.compute_unconfirmed_holding_capacity().is_err());
    }

    #[test]
    fn first_lateral_step_can_be_confirmed_when_gravity_is_omitted() {
        use sepika_job::holding::points::OtherCollapseScope;
        use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose::Ds;
        let mut app = wall_shear_app_with_layers(500.0, false, 1);
        let run = app.displayed_pushover().unwrap();
        assert!(run.steps[0].load_factor > 0.0);
        let failure = run.rc_wall_shear_break().expect("壁のせん断破壊");
        assert!(failure.step > 0);
        assert_eq!(
            sepika_design_jp::secondary::holding_capacity::design_unavailable_at(run, failure.step),
            None
        );
        app.adopt_holding_evaluation(Ds).unwrap();
        app.set_other_collapse(
            0,
            Some((
                0,
                OtherCollapseScope::Whole,
                "別途照査・最初の加力点".into(),
            )),
        )
        .unwrap();
        app.confirm_test_rc_bonds();
        app.compute_unconfirmed_holding_capacity().unwrap();
        let source = app.core.scoped.holding_capacity_source.as_ref().unwrap();
        assert_eq!(source.ds_point.step, 0);
        assert_eq!(source.capacity_point.step, 0);
    }

    #[test]
    fn partial_collapse_report_uses_earlier_step_for_collapsed_and_other_layers() {
        use sepika_job::holding::points::OtherCollapseScope;
        use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose::Ds;
        let mut app = wall_shear_app_with_layers(500.0, true, 3);
        app.adopt_holding_evaluation(Ds).unwrap();
        let run = app.current_rc_wall_failure_run().unwrap_or_else(|| {
            let raw = app.displayed_pushover().unwrap();
            let model = holding_analysis_model(&app.core.model);
            panic!(
                "{:?}; {} steps; {:?}; {:?}",
                raw.termination,
                raw.steps.len(),
                raw.validated_rc_wall_shear_break(&model),
                raw.rc_wall_shear.as_ref().map(|history| &history.issues)
            );
        });
        let step = run.rc_wall_shear_break().unwrap().step - 1;
        let force = run.confirmed_history.as_ref().unwrap()[step as usize].cuts[2]
            .evaluate()
            .unwrap();
        let value = format!(
            "参考層せん断力={:.3} kN βu={:.6}",
            force.qu_n.abs() / 1000.0,
            force.beta_u
        );
        for layers in [vec![], vec![0, 0], vec![0, 3]] {
            assert!(app
                .set_other_collapse(
                    0,
                    Some((
                        step,
                        OtherCollapseScope::Stories(layers),
                        "別途照査・範囲不正".into()
                    ))
                )
                .is_err());
        }
        app.set_other_collapse(
            0,
            Some((
                step,
                OtherCollapseScope::Stories(vec![0, 1]),
                "別途照査・複数層".into(),
            )),
        )
        .unwrap();
        app.confirm_test_rc_bonds();
        let csv = crate::summary::build_report_csv(&app);
        assert!(csv.contains("層1 別途確認した先行崩壊時のQu・βu"));
        assert!(csv.contains("層2 別途確認した先行崩壊時のQu・βu"));
        assert!(csv.lines().any(|line| line
            .contains("層3 先行崩壊時の非崩壊階の参考層せん断力とβu")
            && line.contains(&value)));
        assert!(csv.contains("層3 後行する壁せん断終局の参考値"));
        let rows = app.noncollapsed_story_design_ds().unwrap();
        assert_eq!(rows.len(), 1);
        assert_eq!((rows[0].layer, rows[0].step), (2, step));
        assert!(csv.contains("設計用Ds=0.300"), "{rows:?}");
        assert!(!csv.contains("非崩壊階の別途Ds応力は採用保留"));
    }

    #[test]
    fn first_wall_failure_uses_design_ds_for_upper_floors_without_assigning_qu() {
        let mut app = wall_shear_app_with_layers(500.0, true, 3);
        app.confirm_test_rc_bonds();
        let step = app
            .displayed_pushover()
            .unwrap()
            .rc_wall_shear_break()
            .unwrap()
            .step;
        let rows = app.noncollapsed_story_design_ds().unwrap();
        assert_eq!(rows.len(), 2);
        for (i, row) in rows.iter().enumerate() {
            assert_eq!((row.layer, row.step), (i + 1, step));
            let design = row.design.as_ref().unwrap();
            assert_eq!(design.ds, 0.30);
            assert_eq!(design.beta_u, 0.0);
            let metrics = crate::summary::seismic_story_metrics_for_dir(&app, row.direction);
            match &metrics[row.layer].fes() {
                Ok(_) => assert!(*design.qun_n.as_ref().unwrap() > 0.0),
                Err(reason) => assert_eq!(design.qun_n.as_ref().unwrap_err(), reason),
            }
        }
        assert!(rows[0]
            .design
            .as_ref()
            .unwrap()
            .qun_n
            .as_ref()
            .unwrap_err()
            .contains("Re 算定不能"));
        let (candidate, _) = app.compute_unconfirmed_holding_capacity().unwrap();
        assert_eq!(candidate.stories.len(), 1);
        let (overall, details) = app.compute_holding_capacity_with_wall_failure();
        assert!(overall.is_err());
        assert!(
            details.iter().any(|line| line.contains("層2 非崩壊階")
                && line.contains("Qun未算定")
                && !line.contains("Qu=")),
            "{details:?}"
        );
        let csv = crate::summary::build_report_csv(&app);
        assert!(csv.contains("過小評価") && csv.contains("層3 非崩壊階"));
        app.core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .pushover_x
            .as_mut()
            .unwrap()
            .confirmed_history
            .as_mut()
            .unwrap()[step as usize]
            .cuts[2]
            .external_n += 1.0e9;
        assert!(app.noncollapsed_story_design_ds().is_err());
        assert!(!crate::summary::build_report_csv(&app).contains("設計用Ds=0.300"));
    }

    #[test]
    fn missing_member_capacity_holds_only_its_own_noncollapsed_floor() {
        let mut app = wall_shear_app_with_layers(500.0, true, 3);
        app.core.design_rank_auto = true;
        let run = app
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .pushover_x
            .as_mut()
            .unwrap();
        let step = run.rc_wall_shear_break().unwrap().step;
        let missing = run.confirmed_history.as_ref().unwrap()[step as usize].cuts[2].forces[0].elem;
        run.ds_evaluation
            .as_mut()
            .unwrap()
            .member_capacities_n
            .retain(|(id, _)| *id != missing);
        app.confirm_test_rc_bonds();
        let rows = app.noncollapsed_story_design_ds().unwrap();
        assert_eq!(rows.len(), 2);
        assert!(rows[0].design.is_ok(), "{rows:?}");
        let _ = app.run_holding_review();
        let report = app.diagnostic_report();
        let positions = |code: &str| {
            report
                .iter()
                .flat_map(|s| &s.rows)
                .filter(|r| r.diagnostic.code == code)
                .map(|r| r.diagnostic.position.clone().unwrap())
                .collect::<Vec<_>>()
        };
        assert_eq!(positions("D07038"), ["第2層"]);
        assert!(positions("D08010").contains(&"第3層".to_owned()));
        assert!(
            rows[1].design.as_ref().unwrap_err().contains("耐力入力"),
            "{rows:?}"
        );
    }

    #[test]
    fn unresolved_wall_shear_holds_current_and_previously_saved_purpose_points() {
        use sepika_solver::nonlinear::pushover::{
            story_response::EvaluationPurpose::{Ds, HoldingCapacity},
            PushoverTermination,
        };
        let mut app = wall_shear_app(2.0);
        for purpose in [Ds, HoldingCapacity] {
            app.adopt_holding_evaluation(purpose).unwrap();
        }
        let bundle = app.core.scoped.results.as_mut().unwrap();
        let run = bundle.pushover_x.as_mut().unwrap();
        assert!(run.rc_wall_shear_break().is_none());
        let completed = run.termination.clone();
        let unresolved = PushoverTermination::RcWallShearLimit {
            load_factor: run.steps.last().unwrap().load_factor,
            reason: "壁脚の耐力算定条件を確認できません".into(),
        };
        run.termination = unresolved.clone();
        for input in &mut bundle.holding_evaluations {
            input.run.termination = unresolved.clone();
        }
        let assert_held = |app: &mut App| {
            let reason = app.compute_unconfirmed_holding_capacity().err().unwrap();
            assert!(reason.contains("せん断終局が未確定"), "{reason}");
            let csv = crate::summary::build_report_csv(app);
            assert!(csv.contains("壁脚の耐力算定条件を確認できません"));
            assert!(!csv.contains("Ds判定採用点"));
            assert!(!csv.contains("保有耐力比較採用点"));
            assert!(!csv.contains("層1 符号付き層切断面力[N]"));
        };
        assert_held(&mut app);
        assert!(app
            .adopt_holding_evaluation(Ds)
            .unwrap_err()
            .contains("せん断終局が未確定"));
        assert!(app.adopt_holding_evaluation(HoldingCapacity).is_err());
        let saved = rmp_serde::to_vec_named(app.core.scoped.results.as_ref().unwrap()).unwrap();
        let bundle = app.core.scoped.results.as_mut().unwrap();
        bundle
            .holding_evaluations
            .iter_mut()
            .find(|input| input.point.purpose == Ds)
            .unwrap()
            .run
            .termination = completed;
        let reason = app.compute_unconfirmed_holding_capacity().err().unwrap();
        assert!(reason.contains("せん断終局が未確定"), "{reason}");
        app.core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .holding_evaluations
            .clear();
        assert_held(&mut app);
        app.core.scoped.results = Some(rmp_serde::from_slice(&saved).unwrap());
        app.core.analysis_cfg.push_steps += 1;
        assert_held(&mut app);
        let csv = crate::summary::build_report_csv(&app);
        assert!(csv.contains("目的別参照run"));
        assert!(!csv.contains("目的別採用run"));
    }

    #[test]
    fn 採用した別解析の増分と終局と保有水平耐力の診断が再保存後も一致する() {
        use crate::app::diagnostics::{Stage, Status};
        let mut app = wall_shear_app(500.);
        app.set_ultimate_use_pushover(true);
        app.core.analysis_cfg.push_use_max_disp = false;
        app.core.analysis_cfg.push_use_drift_angle = true;
        let first_drift_mm =
            app.displayed_pushover().unwrap().capacity_curve[1].story_drift[0].abs();
        let qu_denom = 5600. / first_drift_mm;
        app.core.analysis_cfg.push_drift_denom = qu_denom;
        app.run_pushover();
        assert!(app.run_adopted_ultimate_review().is_err());
        app.adopt_holding_evaluation(EvaluationPurpose::HoldingCapacity)
            .unwrap();
        app.core.analysis_cfg.push_drift_denom = 50.;
        app.run_pushover();
        app.start_holding_point(EvaluationPurpose::Ds);
        app.use_holding_ds_resisting_forces(true);
        app.set_holding_review_conditions(true, true);
        app.set_holding_maximum_ds_layers(vec![0]);
        app.core.design_rank_auto = true;
        app.adopt_holding_evaluation(EvaluationPurpose::Ds).unwrap();
        app.confirm_test_rc_bonds();
        let holding = app.run_holding_review();
        assert!(app.run_adopted_ultimate_review().is_err());
        app.core.analysis_cfg.push_drift_denom = qu_denom;
        app.run_adopted_ultimate_review().unwrap();
        let rows = |app: &App| {
            let relevant = |r: &crate::app::diagnostics::DiagnosticSection| {
                matches!(
                    r.scope,
                    Some(
                        DiagnosticScope::Pushover(SeismicDir::X, _)
                            | DiagnosticScope::Ultimate(..)
                            | DiagnosticScope::Holding(..)
                    )
                )
            };
            let current = app
                .diagnostic_report()
                .into_iter()
                .filter(relevant)
                .collect::<Vec<_>>();
            assert_eq!(
                current,
                app.recorded_diagnostics()
                    .into_iter()
                    .filter(relevant)
                    .collect::<Vec<_>>()
            );
            current
        };
        let expected = rows(&app);
        assert_eq!(expected.len(), 4);
        for row in &expected {
            assert_eq!(
                row.status,
                Status::Current,
                "{} {:?}",
                row.label,
                holding.calculation.as_ref().err()
            );
        }
        assert!(expected[0].label.contains("Ds判定用（第"));
        assert!(expected[1].label.contains("保有耐力比較用（第1ステップ）"));
        assert_eq!(expected[2].stage, Stage::Ultimate);
        assert_eq!(expected[3].stage, Stage::Holding);
        for name in ["採用点.ovika", "採用点再保存.ovika"] {
            let path = crate::app::tests::test_tmp().join(name);
            app.save_project_to(path.clone());
            app = App::default();
            app.open_project_from(path);
            assert_eq!(rows(&app), expected);
        }
        app.core.model.nodes[2].coord[2] += 1.;
        assert!(app.run_adopted_ultimate_review().is_err());
        assert!(app
            .diagnostic_report()
            .iter()
            .filter(|r| r.stage == Stage::Pushover && r.scope.is_some())
            .all(|r| r.status == Status::Stale && r.rows.is_empty()));
    }

    #[test]
    fn 壁破壊より先に達した層間変形角でのquを同じ載荷条件で保持する() {
        let mut app = wall_shear_app(500.);
        app.core.analysis_cfg.push_use_max_disp = false;
        app.core.analysis_cfg.push_use_drift_angle = true;
        // 同じ荷重経路の最初の水平加力点をQuの変形目標にする。
        let first_drift_mm =
            app.displayed_pushover().unwrap().capacity_curve[1].story_drift[0].abs();
        let qu_denom = 5600. / first_drift_mm;
        app.core.analysis_cfg.push_drift_denom = qu_denom;
        app.run_pushover();
        let run = app.current_latest_holding_run().unwrap();
        let qu = run
            .capacity_evaluation
            .clone()
            .unwrap_or_else(|| panic!("{:?}", run.termination));
        app.adopt_holding_evaluation(EvaluationPurpose::HoldingCapacity)
            .unwrap();
        app.core.analysis_cfg.push_drift_denom = 50.;
        app.run_pushover();
        app.start_holding_point(EvaluationPurpose::Ds);
        app.use_holding_ds_resisting_forces(true);
        let ds = app
            .current_latest_holding_run()
            .unwrap()
            .ds_evaluation
            .as_ref()
            .unwrap();
        assert!(ds.use_resisting_forces && ds.wall_failure_group_d);
        assert!(!ds.through_bar_bond && !ds.verified_story_capacity);
        let failure = app
            .current_latest_holding_run()
            .unwrap()
            .rc_wall_shear_break()
            .unwrap()
            .step;
        app.confirm_test_rc_bonds();
        app.compute_unconfirmed_holding_capacity().unwrap();
        let source = app.core.scoped.holding_capacity_source.as_ref().unwrap();
        assert_eq!(source.ds_point.step, failure);
        assert_eq!(source.capacity_point.run_id, qu.run_id);
        assert_eq!(source.capacity_point.step, qu.step);
        assert_ne!(source.ds_point.run_id, qu.run_id);
        app.core.design_rank_auto = true;
        app.set_holding_maximum_ds_layers(vec![0]);
        app.run_holding_review();
        let records = &app
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .calculation_records
            .holding;
        let evidence = records.last().unwrap().details.evaluation.as_ref().unwrap();
        let history = evidence.history.as_ref().unwrap();
        let saved = history
            .series
            .iter()
            .find(|run| run.run_id == qu.run_id)
            .unwrap();
        assert!(saved.missing_steps.is_empty());
        assert_eq!(saved.steps.len(), qu.step as usize + 1);
        let wall_shear = &evidence.groups[0].wall_shear;
        // Ds時にせん断終局に達した壁も、先に変形制限に達したQu時は破壊防止の対象。
        let earlier = wall_shear.iter().find(|c| c.purpose == "Qu").unwrap();
        assert_eq!(earlier.step, qu.step);
        assert_eq!(earlier.factor, 1.);
        assert!(wall_shear
            .iter()
            .all(|c| c.wall != earlier.wall || c.purpose == "Qu"));

        let id = app.holding_settings_id(SeismicDir::X, PushoverSign::Positive);
        app.core.analysis_cfg.push_drift_denom = qu_denom;
        assert_eq!(
            id,
            app.holding_settings_id(SeismicDir::X, PushoverSign::Positive)
        );
        app.core.analysis_cfg.push_drift_denom = 100.;
        assert_ne!(
            id,
            app.holding_settings_id(SeismicDir::X, PushoverSign::Positive)
        );
    }

    #[test]
    fn wall_failure_in_one_purpose_cannot_mix_with_another_runs_earlier_response() {
        use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose::{
            Ds, HoldingCapacity,
        };
        for (first, second) in [(Ds, HoldingCapacity), (HoldingCapacity, Ds)] {
            let mut app = wall_shear_app(2.0);
            assert!(app
                .displayed_pushover()
                .unwrap()
                .rc_wall_shear_break()
                .is_none());
            app.adopt_holding_evaluation(first).unwrap();
            let original = app
                .displayed_pushover()
                .unwrap()
                .wall_run
                .as_ref()
                .unwrap()
                .run_id
                .clone();
            app.core.analysis_cfg.push_max_disp = 500.0;
            app.run_pushover();
            crate::app::tests::select_holding_points(&mut app);
            let run = app
                .core
                .scoped
                .results
                .as_mut()
                .unwrap()
                .pushover_x
                .as_mut()
                .unwrap();
            let step = run.rc_wall_shear_break().unwrap().step;
            let failure_run = run.wall_run.as_ref().unwrap().run_id.clone();
            assert_ne!(failure_run, original);
            app.adopt_holding_evaluation(second).unwrap();
            app.confirm_test_rc_bonds();
            let evaluation = app.compute_unconfirmed_holding_capacity();
            if second == Ds {
                evaluation.unwrap();
                let source = app.core.scoped.holding_capacity_source.as_ref().unwrap();
                assert_eq!(source.capacity_point.run_id, failure_run);
                assert_eq!(source.ds_point.run_id, failure_run);
                assert_eq!(source.capacity_point.step, step);
                assert_eq!(source.ds_point.step, step);
            } else {
                let reason = evaluation.err().expect("同一破壊時点での照査が必要");
                assert!(
                    reason.contains("保有耐力比較用runだけでRC耐力壁がせん断破壊"),
                    "{reason}"
                );
                assert!(app.core.scoped.holding_capacity_source.is_none());
            }
        }
    }

    #[test]
    fn negative_pushover_uses_its_own_wall_forces_and_preserves_positive_adoption() {
        use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose::Ds;
        use sepika_solver::nonlinear::pushover::PushoverSign::{Negative, Positive};

        let mut app = wall_shear_app(500.0);
        app.adopt_holding_evaluation(Ds).unwrap();
        app.core.analysis_cfg.push_sign = Negative;
        assert!(app.current_rc_wall_report_run().is_none());
        assert!(app.compute_unconfirmed_holding_capacity().is_err());

        app.run_pushover();
        crate::app::tests::select_holding_points(&mut app);
        let step = app
            .displayed_pushover()
            .unwrap()
            .rc_wall_shear_break()
            .unwrap()
            .step;
        app.adopt_holding_evaluation(Ds).unwrap();
        let signs: Vec<_> = app
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .holding_evaluations
            .iter()
            .map(|entry| entry.conditions.push_sign)
            .collect();
        assert_eq!(signs, vec![Positive, Negative]);
        let run = app.current_rc_wall_failure_run().unwrap();
        assert_eq!(run.wall_run.as_ref().unwrap().sign, Negative);
        let report = crate::summary::rc_wall_shear_failure_rows(&app.core.model, run, None);
        assert!(report
            .iter()
            .any(|(_, value)| value.contains(&format!("加力=Negative step={step}"))));
        assert!(report
            .iter()
            .any(|(_, value)| value.contains("符号付き層切断面力=-")));

        app.confirm_test_rc_bonds();
        let (candidate, _) = app.compute_unconfirmed_holding_capacity().unwrap();
        let source = app.core.scoped.holding_capacity_source.as_ref().unwrap();
        assert_eq!(source.ds_point.run_id, source.capacity_point.run_id);
        assert_eq!(source.ds_point.step, step);
        assert!(source.ds_forces[0].qu_n < 0.0);
        assert_eq!(candidate.stories[0].qu, source.ds_forces[0].qu_n.abs());
        let run_id = source.ds_point.run_id.clone();
        let _ = app.run_holding_review();
        crate::app::report::tests::assert_negative_history(&app, &run_id, step);
        let path = std::env::temp_dir().join(format!("{}.ovika", uuid::Uuid::new_v4()));
        app.save_project_to(path.clone());
        let mut restored = App::default();
        restored.open_project_from(path.clone());
        std::fs::remove_file(path).unwrap();
        crate::app::report::tests::assert_negative_history(&restored, &run_id, step);
    }

    #[test]
    fn wall_failure_overrides_earlier_reference_and_uses_one_state_for_qu_beta_and_ds() {
        use sepika_solver::nonlinear::pushover::story_response::{EvaluationPurpose, ForceGroup};
        let mut app = wall_shear_app(500.0);
        let (step, qu_n, beta_u) = {
            let run = app
                .core
                .scoped
                .results
                .as_mut()
                .unwrap()
                .pushover_x
                .as_mut()
                .unwrap();
            let step = run.rc_wall_shear_break().unwrap().step;
            let cut = &run
                .confirmed_history
                .as_ref()
                .unwrap()
                .iter()
                .find(|r| r.step == step)
                .unwrap()
                .cuts[0];
            let qu_n = cut.forces.iter().map(|force| force.force_n).sum::<f64>();
            let wall_n = cut
                .forces
                .iter()
                .filter(|force| force.group == ForceGroup::Wall)
                .map(|force| force.force_n)
                .sum::<f64>();
            assert!(step > 1);
            run.ds_evaluation.as_mut().unwrap().step = step - 1;
            run.capacity_evaluation = None;
            (step, qu_n, wall_n / qu_n)
        };
        app.confirm_test_rc_bonds();
        let (candidate, _) = app.compute_unconfirmed_holding_capacity().unwrap();
        let source = app.core.scoped.holding_capacity_source.as_ref().unwrap();
        assert_eq!(source.ds_point.step, step);
        assert_eq!(source.capacity_point.step, step);
        assert_eq!(source.ds_point.run_id, source.capacity_point.run_id);
        assert!((candidate.stories[0].qu - qu_n).abs() < 1e-6);
        assert!((source.ds_forces[0].beta_u - beta_u).abs() < 1e-12);
        assert!((0.0..=1.0).contains(&beta_u) && beta_u > 0.0);
        let expected_ds = if beta_u <= 0.3 {
            0.40
        } else if beta_u <= 0.7 {
            0.45
        } else {
            0.55
        };
        assert_eq!(candidate.stories[0].ds, expected_ds);
        app.adopt_holding_evaluation(EvaluationPurpose::Ds).unwrap();
        let saved = &app
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .holding_evaluations[0];
        assert_eq!(saved.point.step, step);
        assert!(saved
            .run
            .confirmed_history
            .as_ref()
            .unwrap()
            .iter()
            .any(|r| r.step == step));
        let report = crate::summary::rc_wall_shear_failure_rows(&app.core.model, &saved.run, None);
        assert!(report
            .iter()
            .any(|(_, text)| text.contains(&format!("Qu={:.3} kN βu={beta_u:.6}", qu_n / 1000.0))));
        app.confirm_test_rc_bonds();
        let (overall, wall_failure) = app.compute_holding_capacity_with_wall_failure();
        let Err(reason) = overall else {
            panic!("壁の破壊時点だけでは全体の採用条件を満たさない");
        };
        assert!(
            reason.contains("全体・部分・局部崩壊形は採用保留"),
            "{reason}"
        );
        assert!(!reason.contains("壁せん断破壊時のβuは採用保留"), "{reason}");
        assert!(wall_failure
            .iter()
            .any(|row| row.contains(&format!("Ds候補={expected_ds:.3}"))));
        let saved = &mut app
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .holding_evaluations[0];
        saved.run.rc_wall_shear.as_mut().unwrap().checks[step as usize].checks[0].ultimate_n *= 1.2;
        assert!(app.current_rc_wall_failure_run().is_none());
        let reason = app.compute_holding_capacity().err().unwrap();
        assert!(
            reason.contains("せん断照査が同じ確定壁応答と不整合"),
            "{reason}"
        );
    }

    #[test]
    fn ds871_diagonal_wall_candidate_uses_local_shear_without_confirming_conditions() {
        use sepika_core::section_shape::SectionShape;
        let mut app = App::default();
        app.load_model(crate::app::tests::with_explicit_pushover_gravity(
            single_wall_619_model(1500.0),
        ));
        app.core.design_frame = sepika_design_jp::secondary::holding_capacity::FrameType::RcWall;
        app.core.analysis_cfg.push_use_drift_angle = false;
        app.core.analysis_cfg.push_use_max_disp = true;
        app.core.analysis_cfg.push_max_disp = 1.0;
        app.core.analysis_cfg.push_steps = 4;
        let section = &mut app.core.model.sections[2];
        section.shape = Some(SectionShape::RcWall {
            thickness: 150.0,
            bars: {
                use sepika_core::section_shape::{StandardRebar, WallBar, WallBars};
                WallBars::both(WallBar::single(StandardRebar::D10, 39.62777777777777))
            },
        });
        section.area = 150.0 * 1000.0;
        let c = std::f64::consts::FRAC_1_SQRT_2;
        for node in &mut app.core.model.nodes {
            let [x, y, z] = node.coord;
            node.coord = [c * (x - y), c * (x + y), z];
        }
        for elem in &mut app.core.model.elements {
            let [x, y, z] = elem.local_axis.ref_vector;
            elem.local_axis.ref_vector = [c * (x - y), c * (x + y), z];
        }
        app.run_preparation();
        app.run_static_all();
        app.run_pushover();
        app.run_seismic(SeismicDir::Y);
        crate::app::tests::select_holding_points(&mut app);
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
        let po = app.displayed_pushover().unwrap();
        let last = po.wall_history.as_ref().unwrap().last().unwrap();
        let wall = po.wall_response_at(last.elem, last.step).unwrap();
        assert!(
            wall.qw_n.abs() > 100.0,
            "実壁の局所せん断は有限非ゼロ: Qw={}, Qdir={}, steps={}",
            wall.qw_n,
            wall.qdir_n,
            po.steps.len()
        );
        assert!((wall.qw_n.abs() - wall.qdir_n.abs()).abs() > 10.0);
        assert!((wall.inplane_axis[0].abs() - c).abs() < 1e-12);
        assert!((wall.inplane_axis[1].abs() - c).abs() < 1e-12);
        let elem_id = last.elem;
        let (expanded, _, _) = sepika_core::wall_expand::expand_wall_elements(&app.core.model);
        let elem = expanded.element(elem_id).unwrap();
        let geom = sepika_core::model::wall_element_geometry(elem, &expanded).unwrap();
        let fc = expanded.element_material(elem).unwrap().fc.unwrap();
        let expected_detail = format!("τu/Fc={:.9}", wall.qw_n.abs() / (fc * 150.0 * geom.lw));
        let projected_detail = format!("τu/Fc={:.9}", wall.qdir_n.abs() / (fc * 150.0 * geom.lw));
        assert_ne!(expected_detail, projected_detail);
        app.core.design_rank_auto = true;
        app.core.wall_structure = true;
        let metric = crate::summary::seismic_story_metrics(&app).remove(0);
        assert!(metric.re.is_ok(), "{:?}", metric.re);
        assert!(metric.fes().is_ok());
        assert!(metric.rigidity_cases.unwrap().coupling_warning.is_some());
        give_wall_candidate_fixture_independent_column_ranks(&mut app);
        let reason = app.compute_unconfirmed_holding_capacity().err().unwrap();
        assert!(reason.contains("柱梁群を持たない構造"), "{reason}");
        assert!(app
            .core
            .scoped
            .ds_wall_details
            .iter()
            .any(|detail| detail.contains(&expected_detail)));
        assert!(app
            .core
            .scoped
            .ds_wall_details
            .iter()
            .all(|detail| !detail.contains(&projected_detail)));
    }
}
