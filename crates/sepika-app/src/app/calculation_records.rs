//! 実行時に確定した評価と、その実行に使った応力源。
use super::diagnostics::DiagnosticSection;
use super::*;
use references::DesignCheckKey;
use sepika_core::model::Model;
use sepika_core::result_contract::DESIGN_CONTRACT_VERSION;
use sepika_design_jp::secondary::story_metrics::{story_drifts, DriftRecord};
use sepika_design_jp::{CheckOutcome, CheckRatioFilter};
use sepika_solver::nonlinear::pushover::PushoverSign;
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct CalculationRecords {
    #[serde(default)]
    pub(super) layouts: Vec<StaticLayout>,
    #[serde(default)]
    pub(super) metrics: Option<MetricRecord>,
    #[serde(default)]
    pub(super) holding: Vec<HoldingRecord>,
    #[serde(default)]
    pub(super) damping: Vec<(VibrationCaseId, sepika_core::diagnostic::Diagnostic)>,
    pub(super) drift: Vec<(SeismicDir, String, Vec<DriftRecord>)>,
    pub(super) design: Option<DesignRecord>,
    pub(super) pushover: Vec<PushoverRecord>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub(super) struct PushoverRecord {
    pub input: references::InputReference,
    pub settings: AnalysisSettings,
    pub section: DiagnosticSection,
    #[serde(default)]
    pub run_id: Option<String>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub(super) struct StaticLayout {
    pub peaks: Option<[f64; 6]>,
    pub key: ResultInputKey,
    pub run: String,
    pub axes: Vec<sepika_core::model::AxisGroup>,
    pub terms: Vec<(StaticCaseKey, f64, String)>,
}

impl CalculationRecords {
    pub(super) fn forget_holding(&mut self, dir: SeismicDir, sign: PushoverSign) {
        self.holding
            .retain(|r| (r.direction, r.sign) != (dir, sign));
    }

    pub(super) fn remove(&mut self, remove: &impl Fn(&ResultInputKey) -> bool) {
        self.layouts.retain(|r| !remove(&r.key));
        if [SeismicDir::X, SeismicDir::Y]
            .into_iter()
            .any(|d| remove(&ResultInputKey::Static(StaticCaseKey::Seismic(d))))
        {
            self.metrics = None;
            self.holding.clear();
        }
        self.holding
            .retain(|r| !remove(&ResultInputKey::Pushover(r.direction)));
        self.damping
            .retain(|(id, _)| !remove(&ResultInputKey::TimeHistory(*id)));
        if remove(&ResultInputKey::Design) {
            self.design = None;
        }
        self.drift
            .retain(|(dir, _, _)| !remove(&ResultInputKey::Static(StaticCaseKey::Seismic(*dir))));
        self.pushover.retain(|r| !matches!(r.section.scope, Some(DiagnosticScope::Pushover(dir,_)) if remove(&ResultInputKey::Pushover(dir))));
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub(super) struct DesignRecord {
    #[serde(default)]
    pub details: Option<super::calculation::MemberDetails>,
    pub run: String,
    pub upstream: Vec<(ResultInputKey, String, String)>,
    pub positions: Vec<PositionRecord>,
    #[serde(default)]
    pub additional: Vec<AdditionalRecord>,
    pub diagnostics: Vec<DiagnosticSection>,
    #[serde(default)]
    pub bars: Vec<SectionBars>,
    #[serde(default)]
    pub axes: Vec<sepika_core::model::AxisGroup>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub(super) struct SectionBars {
    pub section: SectionId,
    pub centers_mm: Vec<[f64; 2]>,
}

fn section_bars(model: &Model) -> Vec<SectionBars> {
    use sepika_core::section_shape::SectionShape::*;
    model
        .sections
        .iter()
        .filter_map(|s| {
            let points = match s.shape.as_ref()? {
                RcBeamRect { b, d, rebar } => rebar.bar_positions(*b, *d),
                RcColumnRect { b, d, rebar } => rebar.bar_positions(*b, *d),
                RcColumnCircle { d, rebar } => rebar.bar_positions(*d),
                _ => return None,
            }
            .ok()?;
            Some(SectionBars {
                section: s.id,
                centers_mm: points.iter().map(|p| [p.x, p.y]).collect(),
            })
        })
        .collect()
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub(super) struct DurationPeak {
    pub component: usize,
    pub incomplete: bool,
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
    #[serde(default)]
    pub duration_peak: Option<DurationPeak>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub(super) struct AdditionalRecord {
    pub evidence_id: String,
    pub load: Option<ResultInputKey>,
    pub target: DesignCheckKey,
    pub label: String,
    pub assessment: Option<sepika_design_jp::CheckAssessment>,
    pub ratio: Option<f64>,
    pub ok: Option<bool>,
}

impl ResultsBundle {
    pub(super) fn checked_frames(
        &self,
    ) -> impl Iterator<Item = (Option<ResultInputKey>, &FrameChecks)> {
        self.design_rows
            .iter()
            .filter_map(|r| Some((Some(r.source.into()), r.checks()?)))
            .chain([(None, &self.unassigned)])
    }

    fn additional_records(&self) -> Vec<AdditionalRecord> {
        let mut records = Vec::new();
        for (load, frame) in self.checked_frames() {
            let mut push =
                |target, label, assessment: Option<sepika_design_jp::CheckAssessment>| {
                    records.push(AdditionalRecord {
                        evidence_id: format!("check-{}", uuid::Uuid::new_v4()),
                        load: load.clone(),
                        target,
                        label,
                        assessment,
                        ratio: assessment.and_then(|a| a.ratio()),
                        ok: assessment.and_then(|a| a.verdict()),
                    });
                };
            for j in &frame.joint_checks {
                push(
                    DesignCheckKey::Joint(j.node, j.kind.clone()),
                    j.label.clone(),
                    Some(j.assessment()),
                );
            }
            for w in &frame.wall_checks {
                push(DesignCheckKey::wall(w), w.label(), w.assessment());
            }
        }
        records
    }

    pub(super) fn run_id(&self, key: &ResultInputKey) -> Result<&str, String> {
        let mut runs = self.reference_runs.iter().filter(|(k, _)| k == key);
        let run = &runs.next().ok_or("実行IDがありません")?.1;
        if run.is_empty() || runs.next().is_some() {
            return Err("実行IDが空または重複しています".into());
        }
        Ok(run)
    }

    pub(super) fn record_layout(
        &mut self,
        model: &Model,
        key: ResultInputKey,
        terms: &[(StaticCaseKey, f64)],
        response: Option<&sepika_solver::statics::linear::StaticOnce>,
    ) {
        self.calculation_records.layouts.retain(|r| r.key != key);
        let Ok(run) = self.run_id(&key) else { return };
        let terms = terms
            .iter()
            .map(|&(case, factor)| {
                self.run_id(&ResultInputKey::Static(case))
                    .map(|id| (case, factor, id.to_owned()))
            })
            .collect::<Result<Vec<_>, _>>();
        if let Ok(terms) = terms {
            self.calculation_records.layouts.push(StaticLayout {
                peaks: response.map(|r| crate::diagram_view::force_peaks(&r.member_forces)),
                key,
                run: run.to_owned(),
                axes: model.axes.clone(),
                terms,
            });
        }
    }

    pub(super) fn record_static_case(
        &mut self,
        model: &Model,
        key: StaticCaseKey,
        response: &sepika_solver::statics::linear::StaticOnce,
    ) {
        self.record_layout(model, ResultInputKey::Static(key), &[], Some(response));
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

    pub(super) fn position_records(&self) -> Vec<PositionRecord> {
        let envelope = self.envelope(CheckScope::All, CheckRatioFilter::Max);
        let by_duration = self.check_all_combinations.then(|| {
            [
                self.envelope(CheckScope::Long, CheckRatioFilter::Max),
                self.envelope(CheckScope::Short, CheckRatioFilter::Max),
            ]
        });
        let mut records = Vec::new();
        for row in &self.design_rows {
            let Some(frame) = row.checks() else { continue };
            for member in &frame.member_checks {
                let maximum = envelope
                    .targets
                    .get(&design_batch::CheckTarget::Member(member.elem));
                let governing = maximum.and_then(|m| m.governing);
                let period = row.state.and_then(|state| {
                    let scope = match state.duration {
                        sepika_design_jp::design_load::LoadDuration::Long => 0,
                        sepika_design_jp::design_load::LoadDuration::Short => 1,
                    };
                    by_duration
                        .as_ref()
                        .map_or(&envelope, |group| &group[scope])
                        .targets
                        .get(&design_batch::CheckTarget::Member(member.elem))
                });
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
                    let mut duration_peak = None;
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
                                if let Some(m) = period.filter(|m| {
                                    m.governing.is_some_and(|g| std::ptr::eq(g.component, c))
                                }) {
                                    duration_peak = Some(DurationPeak {
                                        component: i,
                                        incomplete: m.incomplete,
                                    });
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
                        duration_peak,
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
            details: None,
            run: bundle
                .run_id(&ResultInputKey::Design)
                .expect("記録直後の実行ID")
                .to_owned(),
            upstream,
            positions: bundle.position_records(),
            additional: bundle.additional_records(),
            bars: section_bars(&self.core.model),
            axes: self.core.model.axes.clone(),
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

#[derive(Clone, Debug, Serialize, Deserialize)]
pub(super) struct MetricRecord {
    pub contract: u32,
    pub sources: Vec<String>,
    pub rows: Vec<MetricRow>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub(super) struct MetricRow {
    pub evidence_id: String,
    pub direction: SeismicDir,
    pub bottom: sepika_core::ids::StoryId,
    pub top: sepika_core::ids::StoryId,
    pub metric: MetricValues,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub(super) struct MetricValues {
    pub name: String,
    pub above_ground: bool,
    pub height_mm: f64,
    pub rs: Result<f64, String>,
    pub rs_cases: Option<[f64; 2]>,
    #[serde(default)]
    pub rs_basis: Option<sepika_design_jp::secondary::story_metrics::StiffnessBasis>,
    pub rs_ok: Option<bool>,
    #[serde(default)]
    pub rigid_floor: Option<sepika_design_jp::secondary::story_metrics::RigidFloorCenters>,
    pub rigidity_cases: Option<sepika_design_jp::secondary::story_metrics::RigidityCases>,
    pub re: Result<f64, String>,
    pub re_ok: Option<bool>,
    pub re_reference: Option<f64>,
    #[serde(default)]
    pub factors: Option<[f64; 2]>,
    pub fes: Result<f64, String>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub(super) struct HoldingDetails {
    #[serde(default)]
    pub unevaluated: Option<sepika_job::holding::HoldingHistory>,
    pub evaluation: Option<sepika_job::holding::HoldingEvidence>,
    pub noncollapsed: Vec<sepika_job::holding::NoncollapsedStoryDs>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub(super) struct HoldingRecord {
    pub evidence_id: String,
    pub direction: SeismicDir,
    pub sign: PushoverSign,
    pub contract: u32,
    pub sources: Vec<String>,
    pub input: references::InputReference,
    pub settings_id: String,
    pub details: HoldingDetails,
    pub reason: Option<String>,
    pub notes: Vec<String>,
}

impl HoldingRecord {
    pub(super) fn matches_inputs(&self, app: &App, runs: &[String]) -> bool {
        self.contract == DESIGN_CONTRACT_VERSION
            && self.input.project == app.input_reference().project
            && self.settings_id == app.holding_settings_id(self.direction, self.sign)
            && self.sources == runs
    }
}

impl ResultsBundle {
    pub(super) fn seismic_runs(&self) -> Result<Vec<String>, String> {
        [SeismicDir::X, SeismicDir::Y]
            .into_iter()
            .filter(|&dir| self.seismic(dir).is_some())
            .map(|dir| {
                self.run_id(&ResultInputKey::Static(StaticCaseKey::Seismic(dir)))
                    .map(str::to_owned)
            })
            .collect()
    }
}

impl App {
    pub(super) fn record_story_metrics(&mut self) {
        let Some(bundle) = &self.core.scoped.results else {
            return;
        };
        let layers = self.core.model.layers();
        let mut rows = Vec::new();
        for direction in [SeismicDir::X, SeismicDir::Y] {
            if bundle.seismic(direction).is_none() {
                continue;
            }
            let metrics = crate::summary::seismic_story_metrics_for_dir(self, direction);
            for (layer, metric) in layers.iter().zip(metrics) {
                rows.push(MetricRow {
                    evidence_id: format!("metric-{}", uuid::Uuid::new_v4()),
                    direction,
                    bottom: layer.bottom,
                    top: layer.top,
                    metric: MetricValues {
                        factors: metric.shape.as_ref().ok().and_then(|s| s.factors),
                        fes: metric.fes(),
                        name: metric.name,
                        above_ground: metric.above_ground,
                        height_mm: metric.height,
                        rs: metric.rs,
                        rs_cases: metric.rs_cases,
                        rs_basis: metric.rs_basis,
                        rs_ok: metric.rs_ok,
                        rigidity_cases: metric.rigidity_cases,
                        rigid_floor: metric.rigid_floor,
                        re: metric.re,
                        re_ok: metric.re_ok,
                        re_reference: metric.re_reference,
                    },
                });
            }
        }
        let record = bundle.seismic_runs().ok().map(|sources| MetricRecord {
            contract: DESIGN_CONTRACT_VERSION,
            sources,
            rows,
        });
        self.core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .calculation_records
            .metrics = record;
    }

    pub(super) fn holding_settings_id(&self, direction: SeismicDir, sign: PushoverSign) -> String {
        let settings = self.review_settings(&DiagnosticScope::Holding(direction, sign));
        let cfg = AnalysisSettings {
            push_sign: sign,
            ..self.core.analysis_cfg
        };
        let model = self.input_model_before_auto_loads(&ResultInputKey::Pushover(direction), cfg);
        references::digest(&rmp_serde::to_vec(&(settings, model)).expect("保有水平耐力の記録条件"))
    }

    pub(super) fn record_holding_evidence(
        &mut self,
        direction: SeismicDir,
        sign: PushoverSign,
        details: HoldingDetails,
        reason: Option<String>,
        notes: Vec<String>,
    ) {
        let Some(bundle) = &self.core.scoped.results else {
            return;
        };
        let record = bundle.seismic_runs().ok().map(|sources| HoldingRecord {
            evidence_id: format!("holding-{}", uuid::Uuid::new_v4()),
            direction,
            sign,
            sources,
            contract: DESIGN_CONTRACT_VERSION,
            input: self.input_reference(),
            settings_id: self.holding_settings_id(direction, sign),
            details,
            reason,
            notes,
        });
        let scoped = &mut self.core.scoped;
        let records = &mut scoped.results.as_mut().unwrap().calculation_records;
        records.forget_holding(direction, sign);
        records.holding.extend(record);
        scoped.staleness.unsaved_changes = true;
    }
}
