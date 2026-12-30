//! 入力と条件を照合し、同じ実行の応答・検定だけを物件の記録に採用する。
use super::{ratio_preview::RatioPreview, App, DiagSeverity, ElemId, ResultInputKey};
use sepika_job::calculation::{self, CalculationResults};
pub use sepika_job::calculation::{CalculationScope, CalculationStage};
use sepika_job::member_design::GirderCuts;
use std::collections::HashMap;

#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub(super) struct MemberDetails {
    #[serde(default)]
    shapes: calculation::CheckedShapes,
    cuts: GirderCuts,
    attachments: HashMap<ElemId, Vec<f64>>,
}

impl MemberDetails {
    pub(super) fn shape_at(
        &self,
        member: ElemId,
        xi: f64,
    ) -> Option<&sepika_core::section_shape::SectionShape> {
        self.shapes
            .get(&member)?
            .iter()
            .find(|(station, _)| *station == xi)?
            .1
            .as_ref()
    }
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
    results: CalculationResults,
}

impl Calculation {
    pub fn notices(&self) -> impl Iterator<Item = (DiagSeverity, &str)> {
        self.results
            .preparation
            .notices
            .iter()
            .map(|d| (d.severity, d.message.as_str()))
    }
}

impl App {
    /// 進捗通知が失敗した工程には入らない。計算中は物件の記録を変更しない。
    pub fn calculation_task(
        &self,
        scope: CalculationScope,
        advance: impl FnMut(CalculationStage) -> Result<(), String> + Send + 'static,
    ) -> impl FnOnce() -> Result<Calculation, String> + Send + 'static {
        let pending = self.pending_calculation();
        let model = self.core.model.clone();
        let settings = self.core.analysis_cfg;
        let period = self.design_seismic_period();
        move || {
            let results = calculation::run(
                &model,
                &settings,
                period,
                scope,
                Self::diagnose_input,
                advance,
            )?;
            Ok(pending.finish(results))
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
        if calculation.results.analysis.is_some() {
            self.clear_attempt(&DiagnosticScope::StaticBatch);
            self.clear_attempt(&DiagnosticScope::Design);
            self.clear_attempt(&DiagnosticScope::Floor);
        }
        let scoped = &mut self.core.scoped;
        scoped.recorded_revision += 1;
        scoped.staleness.unsaved_changes = true;
        scoped.last_error = None;
        scoped.last_notice = None;
        scoped.preparation = Some(calculation.results.preparation);
        scoped.staleness.preparation_stale = false;
        self.core.scoped.preparation_diagnostics = Some(self.preparation_section());
        if let Some(run) = calculation.results.analysis {
            if let Some(b) = self.core.scoped.results.as_mut() {
                b.clear_design_results();
            }
            self.core.scoped.staleness.design_stale = true;
            self.store_static_results(run.responses, true, false);
            if let Some(design) = run.design {
                self.finish_design(true, true, design.rows, design.floor);
                if let Some(record) = self
                    .core
                    .scoped
                    .results
                    .as_mut()
                    .and_then(|b| b.calculation_records.design.as_mut())
                {
                    record.details = Some(MemberDetails {
                        shapes: design.shapes,
                        cuts: design.cuts,
                        attachments: design.attachments,
                    });
                }
            }
        }
        Ok(())
    }

    fn recorded_batch(&self) -> Result<(&super::ResultsBundle, &MemberDetails), String> {
        let scoped = &self.core.scoped;
        if scoped.staleness.results_stale || scoped.staleness.design_stale {
            return Err("応力解析または断面算定の再計算が必要です".into());
        }
        self.require_design_input()?;
        let bundle = self
            .core
            .scoped
            .results
            .as_ref()
            .ok_or("検定記録がありません")?;
        if !bundle.check_all_combinations {
            return Err("計算実行で一括検定してください".into());
        }
        let record = self.recorded_design(bundle)?;
        let details = record
            .details
            .as_ref()
            .ok_or("計算実行で一括検定してください")?;
        Ok((bundle, details))
    }

    pub(super) fn recorded_cuts(&self) -> Result<(&str, &GirderCuts), String> {
        let (bundle, details) = self.recorded_batch()?;
        Ok((bundle.run_id(&ResultInputKey::Design)?, &details.cuts))
    }

    pub fn recorded_ratios(&self) -> Result<RatioPreview, String> {
        let (bundle, details) = self.recorded_batch()?;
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
        if s.results.is_none() {
            return Missing;
        }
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
        let Ok((b, _)) = self.recorded_batch() else {
            return RecalculateDesign;
        };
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

#[derive(serde::Serialize, serde::Deserialize)]
enum WorkerTask {
    Record(CalculationScope),
    Ratios(Box<super::DesignSettings>),
}

/// Worker に渡した入力と戻り値を対応付ける。開始後に生じた編集は適用時に照合する。
pub struct PendingCalculation {
    id: [u8; 16],
    input: super::references::InputReference,
    conditions: Vec<u8>,
}
impl PendingCalculation {
    pub fn complete(self, bytes: &[u8]) -> Result<Calculation, String> {
        let results = self.decode(bytes)?;
        Ok(self.finish(results))
    }

    fn decode<T: serde::de::DeserializeOwned>(&self, bytes: &[u8]) -> Result<T, String> {
        let (id, results): ([u8; 16], T) =
            rmp_serde::from_slice(bytes).map_err(|e| e.to_string())?;
        if self.id != id {
            return Err("別の計算要求への応答のため、記録を更新できません".into());
        }
        Ok(results)
    }

    fn finish(self, results: CalculationResults) -> Calculation {
        Calculation {
            input: self.input,
            conditions: self.conditions,
            results,
        }
    }
}

impl App {
    fn pending_calculation(&self) -> PendingCalculation {
        PendingCalculation {
            id: *uuid::Uuid::new_v4().as_bytes(),
            input: self.input_reference(),
            conditions: self.job_input(),
        }
    }

    pub fn web_request(
        &self,
        scope: CalculationScope,
    ) -> Result<(Vec<u8>, PendingCalculation), String> {
        let pending = self.pending_calculation();
        let bytes = self.worker_request(&pending, WorkerTask::Record(scope))?;
        Ok((bytes, pending))
    }

    /// 計算中に入力が変わった場合に備え、検定比図と開始時の条件を一緒に返す。
    pub fn checked_ratio_task(
        &self,
    ) -> Result<impl FnOnce() -> Result<RatioResponse, String> + Send + 'static + use<>, String>
    {
        let settings = super::DesignSettings::capture(&self.core);
        let pending = self.pending_ratios(&settings)?;
        let compute = self.ratio_preview_with(settings);
        Ok(move || {
            Ok(RatioResponse {
                pending,
                result: compute()?,
            })
        })
    }

    fn pending_ratios(&self, settings: &super::DesignSettings) -> Result<PendingRatios, String> {
        Ok(PendingRatios {
            calculation: self.pending_calculation(),
            design: rmp_serde::to_vec_named(settings).map_err(|e| e.to_string())?,
        })
    }

    /// 検定比図の要求。記録用の計算結果は生成しない。
    pub fn web_ratio_request(&self) -> Result<(Vec<u8>, PendingRatios), String> {
        let settings = super::DesignSettings::capture(&self.core);
        let pending = self.pending_ratios(&settings)?;
        let bytes =
            self.worker_request(&pending.calculation, WorkerTask::Ratios(Box::new(settings)))?;
        Ok((bytes, pending))
    }

    fn worker_request(
        &self,
        pending: &PendingCalculation,
        task: WorkerTask,
    ) -> Result<Vec<u8>, String> {
        rmp_serde::to_vec_named(&(
            pending.id,
            &self.core.model,
            self.core.analysis_cfg,
            self.design_seismic_period(),
            task,
        ))
        .map_err(|e| e.to_string())
    }
    /// 同じ版の計算用 Worker だけで処理する一時データ。物件には保存しない。
    pub fn web_calculate(
        bytes: &[u8],
        advance: impl FnMut(CalculationStage) -> Result<(), String>,
    ) -> Result<Vec<u8>, String> {
        let (id, model, settings, period, task): ([u8; 16], _, _, _, _) =
            rmp_serde::from_slice(bytes).map_err(|e| e.to_string())?;
        let scope = match task {
            WorkerTask::Ratios(design) => {
                let preview = RatioPreview::compute(model, settings, *design)?;
                return rmp_serde::to_vec(&(id, preview)).map_err(|e| e.to_string());
            }
            WorkerTask::Record(scope) => scope,
        };
        let results = calculation::run(
            &model,
            &settings,
            period,
            scope,
            Self::diagnose_input,
            advance,
        )?;
        rmp_serde::to_vec_named(&(id, results)).map_err(|e| e.to_string())
    }
}

pub struct PendingRatios {
    calculation: PendingCalculation,
    design: Vec<u8>,
}

impl PendingRatios {
    pub fn decode(self, bytes: &[u8]) -> Result<RatioResponse, String> {
        let result = self.calculation.decode(bytes)?;
        Ok(RatioResponse {
            pending: self,
            result,
        })
    }
}

pub struct RatioResponse {
    pending: PendingRatios,
    result: RatioPreview,
}

impl RatioResponse {
    /// 開始時と同一の物件・入力・解析条件・設計条件でのみ検定比図を返す。
    pub fn complete(self, app: &App) -> Result<RatioPreview, String> {
        let settings = super::DesignSettings::capture(&app.core);
        if app.input_reference() != self.pending.calculation.input
            || app.job_input() != self.pending.calculation.conditions
            || rmp_serde::to_vec_named(&settings).map_err(|e| e.to_string())? != self.pending.design
        {
            return Err("一括検定中に入力または条件が変わりました。再計算してください".into());
        }
        Ok(self.result)
    }
}
