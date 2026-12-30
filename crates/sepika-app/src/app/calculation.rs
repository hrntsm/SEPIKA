//! 作業コピーで準備・応力解析・断面算定を順に実行し、現在入力と一致する一回分だけを採用する。
use super::{
    ratio_preview::RatioPreview, App, DiagSeverity, ElemId, PreparationResult, ResultInputKey,
};
pub use sepika_job::member_design::CalculationStage;
use sepika_job::member_design::{GirderChecks, GirderCuts};
use sepika_job::static_analysis::StaticFailure;
use std::collections::HashMap;

#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub enum CalculationScope {
    Preparation,
    Static,
    #[default]
    Design,
}

#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub(super) struct MemberDetails {
    cuts: GirderCuts,
    attachments: HashMap<ElemId, Vec<f64>>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CalculationStatus {
    Missing,
    RecalculateStatic,
    RecalculateDesign,
    Recorded {
        verdict: &'static str,
        failed: usize,
        beams: usize,
        slabs: usize,
    },
}

pub struct Calculation {
    input: super::references::InputReference,
    conditions: Vec<u8>,
    preparation: PreparationResult,
    analysis: Option<GirderChecks>,
    design: bool,
    pub notices: Vec<(DiagSeverity, String)>,
}

impl App {
    /// 進捗通知が失敗した工程には入らない。計算中は物件の記録を変更しない。
    pub fn calculation_task(
        &self,
        scope: CalculationScope,
        mut advance: impl FnMut(CalculationStage) -> Result<(), String> + Send + 'static,
    ) -> impl FnOnce() -> Result<Calculation, String> + Send + 'static {
        let input = self.input_reference();
        let conditions = self.job_input();
        let model = self.core.model.clone();
        let settings = self.core.analysis_cfg;
        let period = self.design_seismic_period();
        move || {
            advance(CalculationStage::Preparation)?;
            settings.apply_parallelism();
            model.validate_reference_ids().map_err(|e| e.to_string())?;
            model
                .validate_frame_node_counts()
                .map_err(|e| e.to_string())?;
            model.inspect_frame().linear_input()?;
            let segmented = sepika_job::member_design::needs_segments(&model)?;
            let (work, report) = sepika_job::segment_analysis::prepare_segments(&model, &settings)
                .map_err(|e| e.to_string())?;
            let mut diagnostics = Self::diagnose_input(&work);
            diagnostics.extend(report.notices);
            let notices: Vec<_> = diagnostics
                .iter()
                .map(|d| (d.severity, d.message.clone()))
                .collect();
            let counts = |level| notices.iter().filter(|(l, _)| *l == level).count();
            if counts(DiagSeverity::Error) > 0 {
                return Err(notices
                    .into_iter()
                    .filter(|(l, _)| *l == DiagSeverity::Error)
                    .map(|(_, s)| s)
                    .collect::<Vec<_>>()
                    .join(" / "));
            }
            let mut preparation = sepika_job::preparation_result::build_preparation_result(
                &work,
                &settings,
                &report.panels,
                period,
                (0, counts(DiagSeverity::Warning)),
            )?;
            preparation.notices = diagnostics;
            let design = scope == CalculationScope::Design;
            let analysis = if scope == CalculationScope::Preparation {
                None
            } else {
                if !preparation.is_ready() {
                    return Err("準備計算に未解決の項目があります".into());
                }
                if work.load_cases.is_empty() {
                    return Err("荷重ケースがありません".into());
                }
                if design && !work.combinations.iter().any(|c| !c.display_only) {
                    return Err("断面検定対象の荷重組合せがありません".into());
                }
                let mut run = sepika_job::member_design::calculate_members(
                    work,
                    &settings,
                    vec![],
                    segmented,
                    design,
                    advance,
                )?;
                if let Some(StaticFailure::Case(_, s) | StaticFailure::Combination(_, s)) =
                    run.responses.failures.first()
                {
                    return Err(s.clone());
                }
                if !run.support_errors.is_empty() {
                    return Err(run.support_errors.join(" / "));
                }
                if run.responses.cases.len() != model.load_cases.len()
                    || run.responses.combos.len() != model.combinations.len()
                    || run
                        .responses
                        .cases
                        .iter()
                        .any(|(id, _)| model.load_case(*id).is_none())
                    || run.responses.combos.iter().any(|(id, terms)| {
                        sepika_core::load_combo::combination(&model, *id)
                            .and_then(|combo| {
                                sepika_core::load_combo::effective_combination_terms(
                                    combo,
                                    &model.load_cases,
                                )
                            })
                            .as_ref()
                            != Ok(terms)
                    })
                {
                    return Err("準備後の荷重ケース・組合せが入力と対応しません".into());
                }
                for (_, response) in &mut run.responses.cases {
                    if response.disp.len() < model.nodes.len() {
                        return Err(format!(
                            "入力節点 {} 点に対し変位の記録が {} 点です",
                            model.nodes.len(),
                            response.disp.len()
                        ));
                    }
                    let reactions = response
                        .support_reactions
                        .as_mut()
                        .ok_or("支点反力がありません")?;
                    reactions.nodes.retain(|(id, forces)| {
                        id.index() < model.nodes.len()
                            || super::calculation_records::is_recorded_support(
                                &run.prepared,
                                *id,
                                forces,
                            )
                    });
                    if let Some((id, _)) = reactions
                        .nodes
                        .iter()
                        .find(|(id, _)| id.index() >= model.nodes.len())
                    {
                        return Err(format!(
                            "解析節点 #{} の支点反力を入力節点に対応付けられません",
                            id.0
                        ));
                    }
                    response.disp.truncate(model.nodes.len());
                }
                Some(run)
            };
            Ok(Calculation {
                input,
                conditions,
                preparation,
                analysis,
                design,
                notices,
            })
        }
    }

    /// 実行開始後に物件・入力・解析条件が変わっていれば採用しない。
    pub fn apply_calculation(&mut self, calculation: Calculation) -> Result<(), String> {
        if self.input_reference() != calculation.input || self.job_input() != calculation.conditions
        {
            return Err("計算中に入力または条件が変わりました。再計算してください".into());
        }
        use super::diagnostics::DiagnosticScope;
        self.clear_attempt(&DiagnosticScope::Preparation);
        if calculation.analysis.is_some() {
            self.clear_attempt(&DiagnosticScope::StaticBatch);
            self.clear_attempt(&DiagnosticScope::Design);
            self.clear_attempt(&DiagnosticScope::Floor);
        }
        let scoped = &mut self.core.scoped;
        scoped.staleness.unsaved_changes = true;
        scoped.last_error = None;
        scoped.last_notice = None;
        scoped.preparation = Some(calculation.preparation);
        scoped.staleness.preparation_stale = false;
        self.core.scoped.preparation_diagnostics = Some(self.preparation_section());
        if let Some(run) = calculation.analysis {
            if let Some(b) = self.core.scoped.results.as_mut() {
                b.clear_design_results();
            }
            self.core.scoped.staleness.design_stale = true;
            self.store_static_results(run.responses, true, false);
            if calculation.design {
                self.finish_design(
                    true,
                    true,
                    run.rows,
                    (run.beams, run.slabs, run.support_errors),
                );
                if let Some(record) = self
                    .core
                    .scoped
                    .results
                    .as_mut()
                    .and_then(|b| b.calculation_records.design.as_mut())
                {
                    record.details = Some(MemberDetails {
                        cuts: run.cuts,
                        attachments: run.attachments,
                    });
                }
            }
        }
        Ok(())
    }

    pub fn recorded_ratios(&self) -> Result<RatioPreview, String> {
        self.require_design_input()?;
        let bundle = self
            .core
            .scoped
            .results
            .as_ref()
            .ok_or("検定記録がありません")?;
        let record = self.recorded_design(bundle)?;
        let details = record
            .details
            .as_ref()
            .ok_or("計算実行で一括検定してください")?;
        Ok(RatioPreview::with_details(
            &self.core.model,
            bundle,
            vec![],
            &details.cuts,
            &details.attachments,
        ))
    }

    pub fn calculation_status(&self) -> CalculationStatus {
        use CalculationStatus::*;
        let s = &self.core.scoped;
        let Some(b) = s.results.as_ref() else {
            return Missing;
        };
        let complete = !s.staleness.results_stale
            && !self.core.model.load_cases.is_empty()
            && self.core.model.load_cases.iter().all(|c| {
                let k = self.static_case_key(c.id);
                self.unique_case(k).is_ok()
                    && self.require_result_input(ResultInputKey::Static(k)).is_ok()
            })
            && self.core.model.combinations.iter().all(|c| {
                self.require_result_input(ResultInputKey::Combo(c.id))
                    .is_ok()
            });
        if !complete {
            return RecalculateStatic;
        }
        if s.staleness.design_stale
            || self.require_design_input().is_err()
            || !b.check_all_combinations
            || self.recorded_design(b).is_err()
        {
            return RecalculateDesign;
        }
        let (_, overall) =
            sepika_design_jp::design_batch::Envelope::batch_overview(&b.design_rows, |_| {});
        let failed = b
            .design_rows
            .iter()
            .filter(|r| matches!(r.status, super::CheckStatus::Failed(_)))
            .count();
        Recorded {
            verdict: overall.verdict(),
            failed,
            beams: b.beam_checks.len(),
            slabs: b.slab_checks.len(),
        }
    }
}
