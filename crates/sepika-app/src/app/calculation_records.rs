//! 実行時に確定した評価と、その実行に使った応力源。
use super::diagnostics::DiagnosticSection;
use super::*;
use sepika_core::model::Model;
use sepika_design_jp::secondary::story_metrics::{story_drifts, DriftRecord};
use sepika_design_jp::{CheckOutcome, CheckRatioFilter};
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct CalculationRecords {
    #[serde(default)]
    pub(super) damping: Vec<(VibrationCaseId, sepika_core::diagnostic::Diagnostic)>,
    pub(super) drift: Vec<(SeismicDir, String, Vec<DriftRecord>)>,
    pub(super) design: Option<DesignRecord>,
    pub(super) pushover: Vec<(
        references::InputReference,
        AnalysisSettings,
        DiagnosticSection,
    )>,
}

impl CalculationRecords {
    pub(super) fn remove(&mut self, remove: &impl Fn(&ResultInputKey) -> bool) {
        self.damping
            .retain(|(id, _)| !remove(&ResultInputKey::TimeHistory(*id)));
        if remove(&ResultInputKey::Design) {
            self.design = None;
        }
        self.drift
            .retain(|(dir, _, _)| !remove(&ResultInputKey::Static(StaticCaseKey::Seismic(*dir))));
        self.pushover.retain(|(_,_,s)| !matches!(s.scope, Some(DiagnosticScope::Pushover(dir,_)) if remove(&ResultInputKey::Pushover(dir))));
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub(super) struct DesignRecord {
    pub run: String,
    pub upstream: Vec<(ResultInputKey, String, String)>,
    pub positions: Vec<PositionRecord>,
    pub diagnostics: Vec<DiagnosticSection>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub(super) struct PositionRecord {
    pub id: String,
    pub load: ResultInputKey,
    pub member: ElemId,
    pub xi: f64,
    pub ratio: Option<f64>,
    pub ok: Option<bool>,
    pub reason: Option<String>,
    pub components: Vec<Option<bool>>,
    pub governing_component: Option<usize>,
    pub incomplete: bool,
}

impl ResultsBundle {
    pub(super) fn run_id(&self, key: &ResultInputKey) -> Result<&str, String> {
        let mut runs = self.reference_runs.iter().filter(|(k, _)| k == key);
        let run = &runs.next().ok_or("実行IDがありません")?.1;
        if run.is_empty() || runs.next().is_some() {
            return Err("実行IDが空または重複しています".into());
        }
        Ok(run)
    }

    pub(super) fn record_drift(
        &mut self,
        model: &Model,
        key: StaticCaseKey,
        response: &sepika_solver::statics::linear::StaticOnce,
    ) {
        let StaticCaseKey::Seismic(dir) = key else {
            return;
        };
        let run = self
            .run_id(&ResultInputKey::Static(key))
            .expect("記録直後の実行ID")
            .to_owned();
        self.calculation_records.drift.retain(|(d, _, _)| *d != dir);
        self.calculation_records
            .drift
            .push((dir, run, story_drifts(model, dir, response)));
    }

    pub(super) fn design_runs(&self) -> Result<Vec<(ResultInputKey, String, String)>, String> {
        let mut sources = Vec::new();
        let mut include = |key: ResultInputKey| -> Result<(), String> {
            if !sources.iter().any(|(k, _, _)| *k == key) {
                let run = self.run_id(&key)?.to_owned();
                let digest = self.reference_digest(&key, self.unique_input(&key)?)?;
                sources.push((key, run, digest));
            }
            Ok(())
        };
        for row in self.design_rows.iter().filter(|r| r.checks().is_some()) {
            let key = ResultInputKey::from(row.source);
            if let ResultInputKey::Combo(id) = key {
                for &(case, _) in &self.recorded_combination(id)?.1.terms {
                    include(ResultInputKey::Static(case))?;
                }
            }
            include(key)?;
        }
        Ok(sources)
    }

    fn position_records(&self, model: &Model) -> Vec<PositionRecord> {
        let envelope = self.envelope(CheckScope::All, CheckRatioFilter::Max);
        let mut records = Vec::new();
        for row in &self.design_rows {
            let Some(frame) = row.checks() else { continue };
            for member in &frame.member_checks {
                let section = model
                    .element(member.elem)
                    .and_then(|e| model.element_section(e));
                if !matches!(
                    section.and_then(|s| s.shape.as_ref()),
                    Some(sepika_core::section_shape::SectionShape::RcBeamRect { .. })
                ) {
                    continue;
                }
                let maximum = envelope
                    .targets
                    .get(&design_batch::CheckTarget::Member(member.elem));
                let governing = maximum.and_then(|m| m.governing);
                for (p, evidence) in references::position_evidence(&member.positions) {
                    let (ratio, ok, reason) = match evidence {
                        references::CheckEvidence::Complete { ratio, ok, .. } => {
                            (Some(ratio), Some(ok), None)
                        }
                        references::CheckEvidence::Incomplete {
                            known_ng, reason, ..
                        } => (known_ng, known_ng.map(|_| false), Some(reason.into_owned())),
                        references::CheckEvidence::Skipped(reason) => {
                            (None, None, Some(reason.to_owned()))
                        }
                    };
                    let mut governing_component = None;
                    let components = match &p.outcome {
                        CheckOutcome::Skipped { .. } => Vec::new(),
                        CheckOutcome::Checked(c) => c
                            .components
                            .iter()
                            .enumerate()
                            .map(|(i, c)| {
                                if governing.is_some_and(|g| std::ptr::eq(g.component, c)) {
                                    governing_component = Some(i);
                                }
                                sepika_design_jp::ratio_verdict(c.ratio)
                            })
                            .collect(),
                    };
                    records.push(PositionRecord {
                        id: uuid::Uuid::new_v4().to_string(),
                        load: row.source.into(),
                        member: member.elem,
                        xi: p.xi,
                        ratio,
                        ok,
                        reason,
                        components,
                        governing_component,
                        incomplete: envelope.failed > 0 || maximum.is_none_or(|m| m.incomplete),
                    });
                }
            }
        }
        records
    }
}

impl App {
    pub(super) fn recorded_design<'a>(
        &self,
        bundle: &'a ResultsBundle,
    ) -> Result<&'a DesignRecord, String> {
        let record = bundle
            .calculation_records
            .design
            .as_ref()
            .ok_or("検定時の判定記録がありません")?;
        let key = ResultInputKey::Design;
        if bundle.design_contract_version
            != Some(sepika_core::result_contract::DESIGN_CONTRACT_VERSION)
            || bundle.run_id(&key)? != record.run
            || **bundle.unique_input(&key)? != self.design_input(bundle)
            || record.upstream != bundle.design_runs()?
        {
            return Err("検定の契約版・入力・応力源が記録と一致しません".into());
        }
        for (key, _, _) in &record.upstream {
            self.require_input_record(key.clone())?;
            if let ResultInputKey::Static(case) = key {
                let response = self.unique_case(*case)?;
                if response.disp.len() != self.core.model.nodes.len() {
                    return Err("節点変位の数が一致しません".into());
                }
            }
        }
        Ok(record)
    }

    pub(super) fn record_design_assessments(&mut self) {
        let Some(bundle) = &self.core.scoped.results else {
            return;
        };
        let mut diagnostics = Vec::new();
        self.design_sections(bundle, &mut diagnostics);
        let record = bundle.design_runs().ok().map(|upstream| DesignRecord {
            run: bundle
                .run_id(&ResultInputKey::Design)
                .expect("記録直後の実行ID")
                .to_owned(),
            upstream,
            positions: bundle.position_records(&self.core.model),
            diagnostics,
        });
        self.core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .calculation_records
            .design = record;
    }
}
